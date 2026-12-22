// Copyright 2026 ZQU-Foray

#include "localization_node_test_support.hpp"

#include <gtest/gtest.h>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2/buffer_core.h>
#include <tf2_ros/qos.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <thread>

namespace diesel::localization_ros::test_support {
namespace {

using Transform = geometry_msgs::msg::TransformStamped;
using TfMessage = tf2_msgs::msg::TFMessage;
using State = diesel_localization_ros::msg::LocalizationState;
using PublisherId = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

builtin_interfaces::msg::Time stamp(int ms) {
    return rclcpp::Time(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(ms)).count(),
        RCL_ROS_TIME);
}

tf2::TimePoint query_time(int ms) {
    return tf2::TimePoint(std::chrono::milliseconds(ms));
}

// Observe wire messages before BufferCore can collapse conflicting publishers or parents.
class TfObserver {
  public:
    TfObserver(rclcpp::Node& node, const std::string& topic) : node_(node), topic_(topic) {
        dynamic_ = node.create_subscription<TfMessage>(
            topic, tf2_ros::DynamicListenerQoS(),
            [this](const TfMessage& message, const rclcpp::MessageInfo& info) {
                record(message, info, false);
            });
        fixed_ = node.create_subscription<TfMessage>(
            topic + "_static", tf2_ros::StaticListenerQoS(),
            [this](const TfMessage& message, const rclcpp::MessageInfo& info) {
                record(message, info, true);
            });
    }

    std::set<std::string> owners(const std::string& parent, const std::string& child) const {
        std::set<std::string> result;
        for (const auto& endpoint : node_.get_publishers_info_by_topic(topic_)) {
            const auto edge = writers_.find({parent, child});
            if (edge != writers_.end() && edge->second.count(endpoint.endpoint_gid()) != 0) {
                const auto& ns = endpoint.node_namespace();
                result.insert((ns == "/" ? std::string{} : ns) + "/" + endpoint.node_name());
            }
        }
        return result;
    }

    std::size_t writer_count(const std::string& parent, const std::string& child) const {
        const auto edge = writers_.find({parent, child});
        return edge == writers_.end() ? 0U : edge->second.size();
    }

    std::set<std::string> parents(const std::string& child) const {
        std::set<std::string> result;
        for (const auto& [edge, writers] : writers_) {
            if (edge.second == child && !writers.empty()) {
                result.insert(edge.first);
            }
        }
        return result;
    }

    tf2::BufferCore buffer;

  private:
    void record(const TfMessage& message, const rclcpp::MessageInfo& info, bool is_static) {
        PublisherId writer{};
        std::copy_n(info.get_rmw_message_info().publisher_gid.data, writer.size(), writer.begin());
        for (const auto& transform : message.transforms) {
            writers_[{transform.header.frame_id, transform.child_frame_id}].insert(writer);
            buffer.setTransform(transform, "dds_observer", is_static);
        }
    }

    rclcpp::Node& node_;
    std::string topic_;
    std::map<std::pair<std::string, std::string>, std::set<PublisherId>> writers_;
    rclcpp::Subscription<TfMessage>::SharedPtr dynamic_;
    rclcpp::Subscription<TfMessage>::SharedPtr fixed_;
};

class E5TfGraph : public ::testing::Test {
  protected:
    struct Robot {
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom;
        rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr external;
        rclcpp::Subscription<State>::SharedPtr state;
        State observed;
        std::shared_ptr<LocalizationNode> node;
    };

    E5TfGraph() { executor_.add_node(driver_); }

    void start(Robot& robot, const std::string& ns, const std::string& tf_topic) {
        rclcpp::NodeOptions options;
        std::vector<std::string> arguments{"--ros-args",
                                           "-r",
                                           "__ns:=" + ns,
                                           "-r",
                                           "/aft_mapped_to_init:=" + ns + "/wheel",
                                           "-r",
                                           "/localization/external_pose:=" + ns + "/external"};
        if (tf_topic != "/tf") {
            arguments.insert(arguments.end(), {"-r", "/tf:=" + tf_topic, "-r",
                                               "/tf_static:=" + tf_topic + "_static"});
        }
        options.arguments(arguments).parameter_overrides(
            {rclcpp::Parameter("map_manifest", map_.manifest_path()),
             rclcpp::Parameter("use_sim_time", true), rclcpp::Parameter("pose_source", "auto")});
        robot.node = std::make_shared<LocalizationNode>(options);
        executor_.add_node(robot.node);
        robot.odom = driver_->create_publisher<nav_msgs::msg::Odometry>(ns + "/wheel",
                                                                        rclcpp::SensorDataQoS());
        robot.external = driver_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            ns + "/external", 20);
        robot.state = driver_->create_subscription<State>(
            ns + "/localization/state", rclcpp::QoS(10).reliable().transient_local(),
            [&robot](const State& state) { robot.observed = state; });
        ASSERT_TRUE(wait([&] {
            return robot.odom->get_subscription_count() == 1 &&
                   robot.external->get_subscription_count() == 1 &&
                   robot.state->get_publisher_count() == 1;
        }));
    }

    void tick(int ms, const std::vector<Robot*>& robots) {
        rosgraph_msgs::msg::Clock message;
        message.clock = stamp(ms);
        ASSERT_TRUE(wait([&] {
            clock_->publish(message);
            return std::all_of(robots.begin(), robots.end(), [&](const Robot* robot) {
                return robot->node->now().nanoseconds() ==
                       rclcpp::Time(message.clock).nanoseconds();
            });
        }));
    }

    void send(Robot& robot, int ms, double map_x) {
        const auto accepted_stamp = rclcpp::Time(stamp(ms)).nanoseconds();
        robot.odom->publish(make_odom_msg("base_footprint", stamp(ms), 1.0, 0.0));
        ASSERT_TRUE(wait(
            [&] { return robot.node->diagnostics().last_odom_measurement_ns == accepted_stamp; }));
        robot.external->publish(make_external_pose_msg("map", stamp(ms), map_x, 0.0));
        ASSERT_TRUE(wait([&] {
            return robot.node->diagnostics().accepted_correction.sample.stamp_ns == accepted_stamp;
        }));
    }

    void warm(Robot& robot, int start_ms, double map_x, const std::vector<Robot*>& robots) {
        // Three samples at 50 ms spacing exercise the default startup and freshness contract.
        for (int ms : {start_ms, start_ms + 50, start_ms + 100}) {
            ASSERT_NO_FATAL_FAILURE(tick(ms, robots));
            ASSERT_NO_FATAL_FAILURE(send(robot, ms, map_x));
        }
        ASSERT_TRUE(wait([&] {
            return robot.observed.pose_valid &&
                   robot.observed.source == State::SOURCE_EXTERNAL_ODOM;
        }));
    }

    static void publish(const rclcpp::Publisher<TfMessage>::SharedPtr& publisher,
                        const std::string& parent, const std::string& child, int ms, double x) {
        Transform edge;
        edge.header.frame_id = parent;
        edge.child_frame_id = child;
        edge.header.stamp = stamp(ms);
        edge.transform.rotation.w = 1.0;
        edge.transform.translation.x = x;
        TfMessage message;
        message.transforms.push_back(edge);
        publisher->publish(message);
    }

    bool wait(const std::function<bool()>& predicate) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        do {
            executor_.spin_some();
            if (predicate()) {
                return true;
            }
            std::this_thread::sleep_for(2ms);
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    }

    TempMapDir map_;
    rclcpp::Node::SharedPtr driver_{std::make_shared<rclcpp::Node>("e5_graph_observer")};
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_{
        driver_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS())};
};

TEST_F(E5TfGraph, NamespacesAloneLeaveTwoWritersAndCanExposeTwoParents) {
    Robot a, b;
    TfObserver observer(*driver_, "/tf");
    ASSERT_NO_FATAL_FAILURE(start(a, "/e5_shared/alpha", "/tf"));
    ASSERT_NO_FATAL_FAILURE(start(b, "/e5_shared/beta", "/tf"));
    ASSERT_NO_FATAL_FAILURE(warm(a, 10000, 5.0, {&a, &b}));
    const std::set<std::string> alpha{"/e5_shared/alpha/diesel_localization"};
    ASSERT_TRUE(wait([&] { return observer.owners("map", "odom") == alpha; }));
    EXPECT_EQ(observer.writer_count("map", "odom"), 1U);
    EXPECT_EQ(observer.parents("odom"), std::set<std::string>{"map"});
    ASSERT_NO_FATAL_FAILURE(warm(b, 10150, 8.0, {&a, &b}));
    const std::set<std::string> both{"/e5_shared/alpha/diesel_localization",
                                     "/e5_shared/beta/diesel_localization"};
    ASSERT_TRUE(wait([&] { return observer.owners("map", "odom") == both; }));
    EXPECT_EQ(observer.writer_count("map", "odom"), 2U);
    EXPECT_EQ(observer.parents("odom"), std::set<std::string>{"map"});

    const auto conflicting =
        driver_->create_publisher<TfMessage>("/tf", tf2_ros::DynamicBroadcasterQoS());
    ASSERT_TRUE(wait([&] { return conflicting->get_subscription_count() > 0; }));
    publish(conflicting, "alternate_map", "odom", 10250, 99.0);
    const std::set<std::string> two_parents{"alternate_map", "map"};
    ASSERT_TRUE(wait([&] { return observer.parents("odom") == two_parents; }));
    EXPECT_EQ(observer.owners("alternate_map", "odom"),
              std::set<std::string>{"/e5_graph_observer"});
    std::printf("E5_SHARED map_odom_writers=2 parents_for_odom=2\n");
}

TEST_F(E5TfGraph, RemappedTfBusesIsolateIdenticalFramesAndExposeMissingLinks) {
    Robot a, b;
    const std::string topic_a = "/e5_isolated/alpha/tf";
    const std::string topic_b = "/e5_isolated/beta/tf";
    TfObserver global(*driver_, "/tf");
    TfObserver alpha(*driver_, topic_a), beta(*driver_, topic_b);
    ASSERT_NO_FATAL_FAILURE(start(a, "/e5_isolated/alpha", topic_a));
    ASSERT_NO_FATAL_FAILURE(start(b, "/e5_isolated/beta", topic_b));
    // Both nodes warm up against the same ROS clock, with distinct corrections.
    for (int ms : {10000, 10050, 10100}) {
        ASSERT_NO_FATAL_FAILURE(tick(ms, {&a, &b}));
        ASSERT_NO_FATAL_FAILURE(send(a, ms, 5.0));
        ASSERT_NO_FATAL_FAILURE(send(b, ms, 8.0));
        if (ms == 10100) {
            ASSERT_TRUE(wait([&] { return a.observed.pose_valid && b.observed.pose_valid; }));
        }
    }
    const std::set<std::string> owner_a{"/e5_isolated/alpha/diesel_localization"};
    const std::set<std::string> owner_b{"/e5_isolated/beta/diesel_localization"};
    ASSERT_TRUE(wait([&] {
        return alpha.owners("map", "odom") == owner_a && beta.owners("map", "odom") == owner_b;
    }));
    EXPECT_EQ(alpha.writer_count("map", "odom"), 1U);
    EXPECT_EQ(beta.writer_count("map", "odom"), 1U);
    EXPECT_TRUE(global.parents("odom").empty());
    EXPECT_EQ(alpha.parents("odom"), std::set<std::string>{"map"});
    EXPECT_EQ(beta.parents("odom"), std::set<std::string>{"map"});
    EXPECT_DOUBLE_EQ(
        alpha.buffer.lookupTransform("map", "odom", tf2::TimePointZero).transform.translation.x,
        4.0);
    EXPECT_DOUBLE_EQ(
        beta.buffer.lookupTransform("map", "odom", tf2::TimePointZero).transform.translation.x,
        7.0);

    auto dynamic_a =
        driver_->create_publisher<TfMessage>(topic_a, tf2_ros::DynamicBroadcasterQoS());
    auto static_a =
        driver_->create_publisher<TfMessage>(topic_a + "_static", tf2_ros::StaticBroadcasterQoS());
    ASSERT_TRUE(wait([&] {
        return dynamic_a->get_subscription_count() >= 2 && static_a->get_subscription_count() >= 2;
    }));
    publish(static_a, "base_footprint", "lidar", 0, 0.5);
    ASSERT_TRUE(wait(
        [&] { return alpha.buffer.canTransform("base_footprint", "lidar", query_time(10100)); }));
    EXPECT_FALSE(alpha.buffer.canTransform("map", "lidar", tf2::TimePointZero));
    EXPECT_FALSE(beta.buffer.canTransform("base_footprint", "lidar", tf2::TimePointZero));

    // Only the last warmup sample was publishable. Commit two new correction samples,
    // confirming both output stamps before adding the independently owned odom edge.
    for (int ms : {10150, 10200}) {
        ASSERT_NO_FATAL_FAILURE(tick(ms, {&a, &b}));
        ASSERT_NO_FATAL_FAILURE(send(a, ms, 5.0));
        ASSERT_TRUE(wait([&] { return alpha.buffer.canTransform("map", "odom", query_time(ms)); }));
    }
    publish(dynamic_a, "odom", "base_footprint", 10100, 1.0);
    publish(dynamic_a, "odom", "base_footprint", 10150, 1.0);
    ASSERT_TRUE(wait(
        [&] { return alpha.buffer.canTransform("odom", "base_footprint", query_time(10150)); }));
    EXPECT_EQ(alpha.owners("odom", "base_footprint"), std::set<std::string>{"/e5_graph_observer"});
    EXPECT_TRUE(beta.parents("base_footprint").empty());
    ASSERT_TRUE(alpha.buffer.canTransform("map", "lidar", tf2::TimePointZero));
    const auto latest = alpha.buffer.lookupTransform("map", "lidar", tf2::TimePointZero);
    EXPECT_EQ(latest.header.stamp, stamp(10150));
    EXPECT_DOUBLE_EQ(latest.transform.translation.x, 5.5);
    EXPECT_DOUBLE_EQ(
        alpha.buffer.lookupTransform("map", "lidar", query_time(10125)).transform.translation.x,
        5.5);
    ASSERT_THROW(alpha.buffer.lookupTransform("map", "lidar", query_time(10200)),
                 tf2::ExtrapolationException);
    std::printf(
        "E5_ISOLATED alpha_writers=1 beta_writers=1 global_writers=0 missing_edge_recovered=1 "
        "latest_common_ns=%" PRId64 " current_ns=%" PRId64 " current_query_rejected=1\n",
        rclcpp::Time(latest.header.stamp).nanoseconds(), a.node->now().nanoseconds());
}

TEST_F(E5TfGraph, DynamicCacheEvictsOldSamplesWhileStaticLinkRemainsValid) {
    const std::string topic = "/e5_cache/tf";
    TfObserver observer(*driver_, topic);
    const auto dynamic =
        driver_->create_publisher<TfMessage>(topic, tf2_ros::DynamicBroadcasterQoS());
    const auto fixed =
        driver_->create_publisher<TfMessage>(topic + "_static", tf2_ros::StaticBroadcasterQoS());
    ASSERT_TRUE(wait([&] {
        return dynamic->get_subscription_count() == 1 && fixed->get_subscription_count() == 1;
    }));
    constexpr int start_ms = 10000;
    constexpr int window_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(tf2::BUFFER_CORE_DEFAULT_CACHE_TIME)
            .count();
    publish(fixed, "base_footprint", "lidar", 0, 0.5);
    publish(dynamic, "odom", "base_footprint", start_ms, 1.0);
    ASSERT_TRUE(
        wait([&] { return observer.buffer.canTransform("odom", "lidar", query_time(start_ms)); }));
    const int boundary = start_ms + window_ms;
    publish(dynamic, "odom", "base_footprint", boundary, 2.0);
    ASSERT_TRUE(
        wait([&] { return observer.buffer.canTransform("odom", "lidar", query_time(boundary)); }));
    EXPECT_TRUE(observer.buffer.canTransform("odom", "lidar", query_time(start_ms)));
    publish(dynamic, "odom", "base_footprint", boundary + 1, 2.5);
    ASSERT_TRUE(wait(
        [&] { return observer.buffer.canTransform("odom", "lidar", query_time(boundary + 1)); }));
    // Feed a further sample so pruning can run with a prior newest sample beyond the window.
    publish(dynamic, "odom", "base_footprint", boundary + 2, 3.0);
    ASSERT_TRUE(wait(
        [&] { return observer.buffer.canTransform("odom", "lidar", query_time(boundary + 2)); }));
    ASSERT_THROW(observer.buffer.lookupTransform("odom", "lidar", query_time(start_ms)),
                 tf2::ExtrapolationException);
    EXPECT_TRUE(observer.buffer.canTransform("base_footprint", "lidar", query_time(start_ms)));
    const auto latest = observer.buffer.lookupTransform("odom", "lidar", tf2::TimePointZero);
    EXPECT_EQ(latest.header.stamp, stamp(boundary + 2));
    EXPECT_DOUBLE_EQ(latest.transform.translation.x, 3.5);
    std::printf("E5_CACHE window_ms=%d old_stamp_evicted=1 static_link_retained=1\n", window_ms);
}

} // namespace
} // namespace diesel::localization_ros::test_support

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
