// Copyright 2026 ZQU-Foray
//
// 节点级测试：在进程内构造 LocalizationNode，用真实话题喂数据、从真实话题读结果。
// 这里只放「基建可用性」与后续 L1 用例；地图失败、位姿源仲裁等另有
// test_localization_node_map_errors.cpp（decision.md D29）。

#include "localization_node_test_support.hpp"

#include <diesel/localization_map/alignment_metrics.hpp>
#include <diesel/localization_map/observability.hpp>
#include <diesel/localization_map/point_cloud.hpp>
#include <diesel/localization_ros/conversion.hpp>
#include <gtest/gtest.h>
#include <rcl/time.h>
#include <rclcpp/exceptions.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace diesel::localization_ros::test_support {
namespace {

using diesel_localization_ros::msg::LocalizationState;

std::vector<rclcpp::Parameter> map_overrides(const TempMapDir& map) {
    return {rclcpp::Parameter("map_manifest", map.manifest_path())};
}

/// 用独立于输入与执行器的单调时钟驱动被测节点和数据发布端（decision.md D68）。
class SteadyRosClock {
  public:
    explicit SteadyRosClock(NodeHarness& harness, const char* trace_label = nullptr)
        : harness_(harness), trace_label_(trace_label),
          clocks_{harness.node().get_clock(), harness.spy().get_clock()},
          start_wall_(std::chrono::system_clock::now()),
          start_steady_(std::chrono::steady_clock::now()),
          epoch_ns_(clocks_.front()->now().nanoseconds()) {
        for (const auto& clock : clocks_) {
            std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
            auto* handle = clock->get_clock_handle();
            check(rcl_set_ros_time_override(handle, epoch_ns_));
            check(rcl_enable_ros_time_override(handle));
        }
        ticker_ = std::thread([this]() {
            // 时钟采样间隔低于测试输入的 5 ms 节拍，且不受配准执行器阻塞。
            constexpr auto kClockPeriod = 1ms;
            while (!stop_.load(std::memory_order_relaxed)) {
                const auto elapsed = std::chrono::steady_clock::now() - start_steady_;
                const auto now_ns =
                    epoch_ns_ +
                    std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count() +
                    offset_ns_.load(std::memory_order_relaxed);
                for (const auto& clock : clocks_) {
                    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
                    error_ = rcl_set_ros_time_override(clock->get_clock_handle(), now_ns);
                    if (error_ != RCL_RET_OK) {
                        return;
                    }
                }
                std::this_thread::sleep_for(kClockPeriod);
            }
        });
        trace("clock_start");
    }

    /// 在测试驱动线程记录时钟和真实回调证据，避免诊断阻塞独立时钟线程。
    void trace(const char* phase) {
        if (!trace_label_) {
            return;
        }
        const auto wall = std::chrono::system_clock::now();
        const auto steady = std::chrono::steady_clock::now();
        const auto wall_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(wall.time_since_epoch()).count();
        const auto steady_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(steady.time_since_epoch()).count();
        const auto wall_elapsed =
            std::chrono::duration_cast<std::chrono::nanoseconds>(wall - start_wall_).count();
        const auto steady_elapsed =
            std::chrono::duration_cast<std::chrono::nanoseconds>(steady - start_steady_).count();
        const auto node_ns = clocks_[0]->now().nanoseconds();
        const auto spy_ns = clocks_[1]->now().nanoseconds();
        const auto diagnostics = harness_.diagnostics();
        const auto state = harness_.last_state();
        std::printf("CLOCK_TRACE test=%s phase=%s system_wall_ns=%" PRId64 " steady_ns=%" PRId64
                    " node_ros_ns=%" PRId64 " spy_ros_ns=%" PRId64
                    " wall_minus_steady_elapsed_ns=%" PRId64 " ros_minus_steady_elapsed_ns=%" PRId64
                    " spy_minus_node_ros_ns=%" PRId64 " injected_ros_offset_ns=%" PRId64 "\n",
                    trace_label_, phase, wall_ns, steady_ns, node_ns, spy_ns,
                    wall_elapsed - steady_elapsed, node_ns - epoch_ns_ - steady_elapsed,
                    spy_ns - node_ns, offset_ns_.load(std::memory_order_relaxed));
        std::printf(
            "CALLBACK_TRACE test=%s phase=%s cloud_sent_stamp_ns=%" PRId64
            " odom_sent_stamp_ns=%" PRId64 " external_sent_stamp_ns=%" PRId64
            " odom_arrival_steady_ns=%" PRId64 " odom_processed_steady_ns=%" PRId64
            " odom_processed_ros_ns=%" PRId64 " odom_measurement_ns=%" PRId64
            " accepted_measurement_ns=%" PRId64 " accepted_source=%d"
            " state_stamp_ns=%" PRId64 " state_received_steady_ns=%" PRId64
            " state=%u source=%u pose_valid=%d tf_published=%llu reason=%s\n",
            trace_label_, phase, harness_.last_cloud_stamp_ns(), harness_.last_odom_stamp_ns(),
            harness_.last_external_stamp_ns(), diagnostics.last_odom_arrival_steady_ns,
            diagnostics.last_odom_processed_steady_ns, diagnostics.last_odom_processed_ros_ns,
            diagnostics.last_odom_measurement_ns, diagnostics.accepted_correction.sample.stamp_ns,
            static_cast<int>(diagnostics.accepted_correction.source), state.stamp_ns,
            state.received_steady_ns, static_cast<unsigned>(state.state),
            static_cast<unsigned>(state.source), state.pose_valid ? 1 : 0,
            static_cast<unsigned long long>(diagnostics.tf_published), state.reason.c_str());
    }

    void jump_by(std::chrono::nanoseconds offset) {
        offset_ns_.fetch_add(offset.count(), std::memory_order_relaxed);
    }

    ~SteadyRosClock() {
        trace("clock_end");
        stop_.store(true, std::memory_order_relaxed);
        ticker_.join();
        EXPECT_EQ(error_, RCL_RET_OK) << "无法推进节点测试的 ROS 时钟";
    }

  private:
    static void check(rcl_ret_t result) {
        if (result != RCL_RET_OK) {
            rclcpp::exceptions::throw_from_rcl_error(result, "初始化节点测试的 ROS 时钟");
        }
    }

    NodeHarness& harness_;
    const char* trace_label_;
    std::array<rclcpp::Clock::SharedPtr, 2> clocks_;
    std::chrono::system_clock::time_point start_wall_;
    std::chrono::steady_clock::time_point start_steady_;
    std::int64_t epoch_ns_;
    std::atomic_bool stop_{false};
    std::atomic<std::int64_t> offset_ns_{0};
    rcl_ret_t error_{RCL_RET_OK};
    std::thread ticker_;
};

/// 为慢配准与忙等负载测试持续供给里程计和点云，跨预热与观测共用点云截止时刻。
bool publish_alignment_test_inputs(NodeHarness& harness,
                                   std::chrono::steady_clock::time_point& next_cloud) {
    constexpr auto kCloudPeriod = 100ms; // README「接口 / 话题」的点云输入频率。
    harness.publish_odom(0.0, 0.0);
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_cloud) {
        harness.publish_cloud(10);
        // 落后时只发一帧，直接推进到原节拍的下一个未来截止时刻。
        const auto overdue = std::chrono::steady_clock::now() - next_cloud;
        next_cloud += (overdue / kCloudPeriod + 1) * kCloudPeriod;
        return true;
    }
    return false;
}

/// 基建冒烟：节点能在测试进程里被构造、按节拍发状态、收里程计并真的跑配准。
/// 这条用例存在本身就是证据——父提交的节点没有进库，测试根本链接不到它。
TEST(LocalizationNodeTest, HarnessPublishesStateAndRunsAlignment) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness);

    ASSERT_TRUE(harness.wait_until([&harness]() { return harness.state_count() > 5; }, 3000ms))
        << "节点没有按 state_rate_hz 发布状态";
    EXPECT_FALSE(harness.states().empty());

    const auto stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(10, stamp);

    ASSERT_TRUE(harness.wait_until(
        [&harness]() {
            const auto diagnostics = harness.diagnostics();
            return diagnostics.odom_received > 0 && diagnostics.align_runs > 0;
        },
        3000ms))
        << "里程计没进回调或配准定时器没跑起来";

    const auto diagnostics = harness.diagnostics();
    EXPECT_GE(diagnostics.odom_processed, 1U);
    EXPECT_GE(diagnostics.max_align_ms, 0.0);
    EXPECT_GE(diagnostics.max_odom_lag_sec, 0.0);

    const auto state = harness.last_state();
    EXPECT_GT(state.stamp_ns, 0);
}

/// L1（blocker）：注入 200 ms 配准耗时，里程计 200 Hz、状态 50 Hz 连跑 6 s。
///
/// 父提交（单线程 executor + 全部回调挤在默认 MutuallyExclusive 组里）的故障形态是：
/// 配准占满执行线程 → 里程计回调被饿死 → `last_odom_ns_` 不再推进 → 健康状态报
/// "odometry timeout" 转 LOST → TF 停发。本用例要求：不 LOST、reason 里不出现
/// odometry stale、里程计积压峰值远小于 odom_timeout_sec、状态发布频率不受配准影响。
TEST(LocalizationNodeTest, SlowAlignmentKeepsHealthOk) {
    TempMapDir map;
    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter("map_manifest", map.manifest_path()),
        // 200 ms 配准 @ 5 Hz：单线程下配准占满整条执行线程。
        rclcpp::Parameter("align_rate_hz", 5.0),
        rclcpp::Parameter("state_rate_hz", 50.0),
        rclcpp::Parameter("odom_timeout_sec", 0.5),
    };
    NodeHarness harness(overrides, std::chrono::milliseconds(200));
    SteadyRosClock clock(harness);

    // 先喂到 OK（health 要求连续 warmup_frames=3 帧合格配准）。
    bool became_ok = false;
    auto next_cloud = std::chrono::steady_clock::now();
    harness.drive(std::chrono::milliseconds(6000), std::chrono::milliseconds(5), [&](std::int64_t) {
        publish_alignment_test_inputs(harness, next_cloud);
        became_ok = became_ok || harness.last_state().state == LocalizationState::STATE_OK;
    });
    // 预热阶段的计数也要打出来：父提交下本用例的失败点就在这几项上
    // （里程计没被处理、积压爆掉、状态节拍跑不动），不能只报一句「没进 OK」。
    const auto warmup_diagnostics = harness.diagnostics();
    std::printf("L1 预热回执: became_ok=%d odom_received=%llu odom_processed=%llu "
                "max_odom_lag_ms=%.1f align_runs=%llu states=%zu reason=%s\n",
                became_ok ? 1 : 0,
                static_cast<unsigned long long>(warmup_diagnostics.odom_received),
                static_cast<unsigned long long>(warmup_diagnostics.odom_processed),
                1000.0 * warmup_diagnostics.max_odom_lag_sec,
                static_cast<unsigned long long>(warmup_diagnostics.align_runs),
                harness.state_count(), harness.last_state().reason.c_str());
    ASSERT_TRUE(became_ok) << "注入后端没有让健康状态进入 OK，用例前提不成立：odom_received="
                           << warmup_diagnostics.odom_received
                           << " odom_processed=" << warmup_diagnostics.odom_processed
                           << " max_odom_lag_ms=" << 1000.0 * warmup_diagnostics.max_odom_lag_sec
                           << " align_runs=" << warmup_diagnostics.align_runs
                           << " states=" << harness.state_count()
                           << " reason=" << harness.last_state().reason;

    const std::size_t states_before = harness.state_count();
    const auto diagnostics_before = harness.diagnostics();
    harness.drive(std::chrono::milliseconds(6000), std::chrono::milliseconds(5),
                  [&](std::int64_t) { publish_alignment_test_inputs(harness, next_cloud); });
    const auto diagnostics = harness.diagnostics();
    const std::size_t published = harness.state_count() - states_before;
    const double observed_state_hz = static_cast<double>(published) / 6.0;

    std::printf("L1 回执: LOST=%d state_hz=%.1f max_odom_lag_ms=%.1f align_runs=%llu "
                "max_align_ms=%.1f\n",
                harness.has_lost() ? 1 : 0, observed_state_hz,
                1000.0 * diagnostics.max_odom_lag_sec,
                static_cast<unsigned long long>(diagnostics.align_runs), diagnostics.max_align_ms);

    EXPECT_FALSE(harness.has_lost()) << "配准慢不该把健康状态打成 LOST";
    EXPECT_FALSE(harness.has_reason("odometry stale"))
        << "里程计被配准饿死时报了 odometry stale，reason=" << harness.last_state().reason;
    EXPECT_FALSE(harness.has_reason("no odometry received"));
    EXPECT_LT(diagnostics.max_odom_lag_sec, 0.05)
        << "里程计帧在队列里等了 " << 1000.0 * diagnostics.max_odom_lag_sec << " ms";
    EXPECT_GE(published, static_cast<std::size_t>(0.8 * 50.0 * 6.0))
        << "状态发布被配准拖慢到 " << observed_state_hz << " Hz";
    EXPECT_GT(diagnostics.align_runs, diagnostics_before.align_runs);
    // 配准确实在慢，否则本用例什么也没验证。
    EXPECT_GT(diagnostics.max_align_ms, 150.0);
}

/// L16：算法路径（5 Hz 配准 + 聚类 + 可观性）占住 CPU 时，里程计与状态发布不许被饿死。
///
/// 与 L1 的差别在负载形态与对照组：这里用**忙等**占核心（GICP 真在算的样子，不是
/// 睡 200 ms 让出 CPU），并且把同样的负载放到单线程执行器上跑一遍——那一遍必须塌，
/// 否则这条用例证明不了「是执行器与回调组把阻塞解开的」。
TEST(LocalizationNodeTest, AlgorithmPathDoesNotStarveTheOdomPath) {
    struct LoadOutcome {
        double state_hz{0.0};
        double max_odom_lag_sec{0.0};
        std::uint64_t odom_processed{0};
        std::uint64_t align_runs{0};
        bool lost{false};
        bool became_ok{false};
        std::string reason;
    };

    // 跑两遍同一份负载，区别只在执行器线程数。
    auto run = [](std::size_t threads) {
        TempMapDir map;
        std::vector<rclcpp::Parameter> overrides = {
            rclcpp::Parameter("map_manifest", map.manifest_path()),
            rclcpp::Parameter("align_rate_hz", 5.0),
            rclcpp::Parameter("state_rate_hz", 50.0),
            rclcpp::Parameter("odom_timeout_sec", 0.5),
        };
        // 150 ms 忙等 @ 5 Hz：算法路径占掉 75% 的一个核心。
        NodeHarness harness(overrides, std::chrono::milliseconds(150), threads,
                            /*busy_align=*/true);
        SteadyRosClock clock(harness);
        LoadOutcome outcome;
        auto next_cloud = std::chrono::steady_clock::now();
        harness.drive(std::chrono::milliseconds(2000), std::chrono::milliseconds(5),
                      [&](std::int64_t) {
                          publish_alignment_test_inputs(harness, next_cloud);
                          outcome.became_ok = outcome.became_ok || harness.last_state().state ==
                                                                       LocalizationState::STATE_OK;
                      });

        const std::size_t states_before = harness.state_count();
        harness.drive(std::chrono::milliseconds(2000), std::chrono::milliseconds(5),
                      [&](std::int64_t) { publish_alignment_test_inputs(harness, next_cloud); });
        const auto diagnostics = harness.diagnostics();
        outcome.state_hz = static_cast<double>(harness.state_count() - states_before) / 2.0;
        outcome.max_odom_lag_sec = diagnostics.max_odom_lag_sec;
        outcome.odom_processed = diagnostics.odom_processed;
        outcome.align_runs = diagnostics.align_runs;
        outcome.lost = harness.has_lost();
        outcome.reason = harness.last_state().reason;
        return outcome;
    };

    const LoadOutcome multithreaded = run(0);
    std::printf("L16 回执(多线程): became_ok=%d LOST=%d state_hz=%.1f max_odom_lag_ms=%.1f "
                "odom_processed=%llu align_runs=%llu reason=%s\n",
                multithreaded.became_ok ? 1 : 0, multithreaded.lost ? 1 : 0, multithreaded.state_hz,
                1000.0 * multithreaded.max_odom_lag_sec,
                static_cast<unsigned long long>(multithreaded.odom_processed),
                static_cast<unsigned long long>(multithreaded.align_runs),
                multithreaded.reason.c_str());

    ASSERT_TRUE(multithreaded.became_ok)
        << "忙等负载下没进 OK，用例前提不成立：reason=" << multithreaded.reason;
    EXPECT_FALSE(multithreaded.lost) << "reason=" << multithreaded.reason;
    EXPECT_LT(multithreaded.max_odom_lag_sec, 0.05)
        << "里程计帧等了 " << 1000.0 * multithreaded.max_odom_lag_sec << " ms";
    EXPECT_GE(multithreaded.state_hz, 0.8 * 50.0)
        << "状态发布被算法路径拖到 " << multithreaded.state_hz << " Hz";
    EXPECT_GT(multithreaded.align_runs, 0U);

    // 对照组：同样的负载、单线程执行器（L1/L16 之前的产线配置）。它必须塌，否则上面几条
    // 断言什么也没证明——这个负载根本没让执行器成为瓶颈。
    const LoadOutcome single_threaded = run(1);
    std::printf("L16 回执(单线程对照): became_ok=%d LOST=%d state_hz=%.1f max_odom_lag_ms=%.1f "
                "odom_processed=%llu align_runs=%llu reason=%s\n",
                single_threaded.became_ok ? 1 : 0, single_threaded.lost ? 1 : 0,
                single_threaded.state_hz, 1000.0 * single_threaded.max_odom_lag_sec,
                static_cast<unsigned long long>(single_threaded.odom_processed),
                static_cast<unsigned long long>(single_threaded.align_runs),
                single_threaded.reason.c_str());
    EXPECT_TRUE(single_threaded.max_odom_lag_sec > 0.2 || single_threaded.state_hz < 25.0)
        << "单线程对照组没有复现饥饿（lag=" << 1000.0 * single_threaded.max_odom_lag_sec
        << " ms, state_hz=" << single_threaded.state_hz << "），本用例的负载不足";
}

/// 附带 (a)：聚类的新鲜度必须用**节点时钟**上的「收到时刻」判，不能用点云 header 里
/// 的传感器时间戳——两个时钟域相差几秒时，跨域相减得到的是无意义的差值。
TEST(LocalizationNodeTest, ObstacleClusteringUsesReceiveTimeNotSensorStamp) {
    TempMapDir map;
    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter("map_manifest", map.manifest_path()),
        // 聚类跑得比配准快，配准慢一点让「点云被取走」的时刻尽量少影响观测。
        rclcpp::Parameter("obstacle_rate_hz", 50.0),
        rclcpp::Parameter("align_rate_hz", 1.0),
    };
    NodeHarness harness(overrides, std::chrono::milliseconds(20));

    // 传感器时钟比节点时钟慢 10 s：父提交的 `now - header.stamp` 于是恒 > 1 s，
    // 每一帧新鲜点云都被判成过期，`/localization/dynamic_obstacles` 一帧都不发。
    constexpr std::int64_t kSensorClockSkewNs = -10'000'000'000LL;
    int cloud_tick = 0;
    harness.drive(std::chrono::milliseconds(2000), std::chrono::milliseconds(5), [&](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        if (++cloud_tick % 20 == 0) {
            harness.publish_cloud(10, "base_footprint", kSensorClockSkewNs);
        }
    });

    const std::int64_t published_stamp = harness.last_obstacle_stamp_ns();
    const std::int64_t cloud_stamp = harness.last_cloud_stamp_ns();
    std::printf("附带(a) 回执: 传感器时钟偏移 -10s，2000ms 内障碍帧数=%zu 发布戳偏差=%lld ms\n",
                harness.obstacle_count(),
                static_cast<long long>((published_stamp - cloud_stamp) / 1000000LL));

    EXPECT_GT(harness.obstacle_count(), 0U)
        << "点云在新鲜期内到达，聚类却被跨时钟域的比较判成了过期";
    // 发布出去的时间戳仍然是数据自身的时刻（不改消息语义，只改判新鲜度用的时钟）。
    EXPECT_EQ(published_stamp, cloud_stamp);
}

/// L3：`Odometry.pose` 是 `odom → child_frame_id`，不是 `odom → base_footprint`。
/// 上游（point_lio）按 `odom → livox_frame` 发布，两者的差就是雷达外参。
/// 这里给一条 0.11 m 的 `base_footprint → livox_frame` 静态外参，看状态位姿是否按它换算。
TEST(LocalizationNodeTest, OdometryChildFrameIsConvertedThroughTf) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    harness.publish_static_transform("base_footprint", "livox_frame", 0.11, 0.0);

    // 静态外参是异步进 buffer 的：持续发里程计，直到真的有帧被接受。
    harness.drive(1000ms, 10ms,
                  [&harness](std::int64_t) { harness.publish_odom(1.0, 0.0, "livox_frame"); });
    ASSERT_TRUE(harness.wait_until(
        [&harness]() { return harness.diagnostics().odom_processed > 0; }, 3000ms))
        << "odom → livox_frame 的帧全部被丢弃：TF 没接上或子帧校验过严";
    ASSERT_TRUE(harness.wait_until([&harness]() { return harness.state_count() > 3; }, 3000ms));

    const double base_x = harness.last_state().x;
    std::printf("L3 回执: odom→livox_frame x=1.000, base_footprint→livox_frame x=0.110, "
                "state x=%.3f\n",
                base_x);
    // odom → base = odom → livox * (base ← livox) = 1.00 - 0.11。
    EXPECT_NEAR(base_x, 0.89, 0.02)
        << "子帧外参没有被换算进 odom → base（父提交直接当成 odom → base 用，会得到 1.000）";
}

/// L3：子帧对不上又查不到 TF 时必须丢帧。父提交不看子帧，照收不误。
TEST(LocalizationNodeTest, OdometryWithoutChildFrameTfIsDropped) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);

    harness.drive(800ms, 10ms,
                  [&harness](std::int64_t) { harness.publish_odom(1.0, 0.0, "livox_frame"); });

    const auto diagnostics = harness.diagnostics();
    std::printf("L3 回执: odom_received=%llu odom_processed=%llu\n",
                static_cast<unsigned long long>(diagnostics.odom_received),
                static_cast<unsigned long long>(diagnostics.odom_processed));
    EXPECT_GT(diagnostics.odom_received, 0U);
    EXPECT_EQ(diagnostics.odom_processed, 0U)
        << "查不到 base ← livox_frame 却仍然把 odom → livox 当成 odom → base 用了";
    // 一帧都没被接受 ⇒ 从来没有 odom → base，TF 也就一帧都不该发。
    // （「收不到任何里程计」这条路径下状态机目前停在 INITIALIZING 而不会转 LOST，
    //   因为 publish_state() 的各分支都以 `has_odom_` 为前置；这是本轮新发现，另行上报。）
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    harness.drive(600ms, 10ms, [&harness](std::int64_t) { harness.publish_cloud(10); });
    EXPECT_NE(harness.last_state().state, LocalizationState::STATE_OK);
}

/// B6：父系和子系均由独立 TF 变换，不能只换算子系或默认父系为 odom。
TEST(LocalizationNodeTest, OdometryParentAndChildFramesAreConvertedThroughTf) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness);
    harness.publish_static_transform("odom", "camera_init", 0.4, 0.0);
    harness.publish_static_transform("base_footprint", "body", 0.11, 0.0);
    harness.drive(500ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(1.0, 0.0, harness.spy().now(), "body", true, "camera_init");
    });
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    EXPECT_TRUE(
        harness.wait_until([&] { return std::abs(harness.last_state().x - 1.29) < 1e-6; }, 500ms));
}

TEST(LocalizationNodeTest, OdometryAliasRequiresExplicitConfiguration) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("odom_parent_alias", "camera_init");
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    harness.drive(300ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(0.5, 0.0, harness.spy().now(), "base_footprint", true,
                                "camera_init");
    });
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    ASSERT_TRUE(
        harness.wait_until([&] { return std::abs(harness.last_state().x - 0.5) < 1e-6; }, 500ms));
    std::this_thread::sleep_for(100ms);
    const auto before = harness.diagnostics();
    harness.drive(300ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(8.0, 0.0, harness.spy().now(), "base_footprint", true,
                                "unrelated_world");
    });
    const auto after = harness.diagnostics();
    EXPECT_GT(after.odom_received, before.odom_received);
    EXPECT_EQ(after.odom_processed, before.odom_processed);
    EXPECT_NEAR(harness.last_state().x, 0.5, 1e-6);
}

TEST(LocalizationNodeTest, OdometryParentTfTakesPrecedenceOverConfiguredAlias) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("odom_parent_alias", "camera_init");
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    harness.publish_static_transform("odom", "camera_init", 0.4, 0.0);
    harness.drive(500ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(1.0, 0.0, harness.spy().now(), "base_footprint", true,
                                "camera_init");
    });
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    ASSERT_TRUE(
        harness.wait_until([&] { return std::abs(harness.last_state().x - 1.4) < 1e-6; }, 500ms));
}

TEST(LocalizationNodeTest, OdometryUnknownParentWithoutAliasIsDropped) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness);
    harness.drive(300ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(8.0, 0.0, harness.spy().now(), "base_footprint", true,
                                "unrelated_world");
    });
    const auto diagnostics = harness.diagnostics();
    EXPECT_GT(diagnostics.odom_received, 0U);
    EXPECT_EQ(diagnostics.odom_processed, 0U);
}

/// L8：README 把 `/aft_mapped_to_init` 声明为 sensor_data，节点就必须收得下 best_effort 的上游。
///
/// 父提交对里程计用 `rclcpp::QoS(50)`（reliable）：上游按 README 用 best_effort 发布时
/// DDS 判定 QoS 不兼容，回调一帧都收不到，于是「读不到里程计」被误报成上游断流。
TEST(LocalizationNodeTest, BestEffortOdometryUpstreamIsReceived) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);

    harness.drive(1500ms, 10ms, [&harness](std::int64_t) {
        harness.publish_odom(0.5, 0.0, "base_footprint", /*reliable=*/false);
    });

    const auto diagnostics = harness.diagnostics();
    std::printf("L8 回执: best_effort 上游 1500ms → odom_received=%llu odom_processed=%llu\n",
                static_cast<unsigned long long>(diagnostics.odom_received),
                static_cast<unsigned long long>(diagnostics.odom_processed));
    EXPECT_GT(diagnostics.odom_received, 0U)
        << "best_effort 上游的里程计一帧都没进回调：订阅端与 README 的 sensor_data 不兼容";
    EXPECT_GT(diagnostics.odom_processed, 0U);
}

/// 一直喂里程计 + 点云直到健康状态进入 OK（warmup_frames 帧合格配准）。
bool drive_until_ok(NodeHarness& harness, std::chrono::milliseconds timeout,
                    std::size_t cloud_points = 10) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(cloud_points);
        if (harness.last_state().state == LocalizationState::STATE_OK) {
            return true;
        }
        std::this_thread::sleep_for(20ms);
    }
    return false;
}

TEST(LocalizationNodeTest, SparseSourceSkipsAlignmentAndPreservesTfAndRelocalization) {
    TempMapDir map(make_pcd_text(40));
    auto overrides = map_overrides(map);
    overrides.emplace_back("align_rate_hz", 20.0);
    overrides.emplace_back("lost_timeout_sec", 1.5);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("recover_frames", 1);
    auto align_log = std::make_shared<AlignCallLog>();
    NodeHarness harness(overrides, 0ms, 2, false,
                        std::make_unique<FixedDelayAligner>(0ms, align_log, 20));
    SteadyRosClock clock(harness);
    auto drive = [&](std::chrono::milliseconds duration, std::size_t points, double odom_x,
                     float spacing = 0.5F) {
        harness.drive(duration, 20ms, [&](std::int64_t) {
            const auto stamp = harness.spy().now();
            harness.publish_odom_at(odom_x, 0.0, stamp);
            harness.publish_cloud_at(points, stamp, "base_footprint", spacing);
        });
    };

    // 原始 38 点间隔 4 cm，经默认 10 cm 体素降采样后少于 20 点。
    drive(500ms, 38, 0.0, 0.04F);
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    EXPECT_EQ(harness.diagnostics().initialization_first_failure, "insufficient GICP input points");
    EXPECT_EQ(harness.diagnostics().align_runs, 0U);
    EXPECT_TRUE(align_log->source_sizes().empty());
    EXPECT_FALSE(harness.last_state().pose_valid);

    ASSERT_TRUE(drive_until_ok(harness, 3000ms, 40));
    // 消费预热最后一帧并等 TF 出口追上，期间只维持里程计活性。
    harness.drive(200ms, 20ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    geometry_msgs::msg::TransformStamped before_tf;
    ASSERT_TRUE(harness.lookup_map_to_odom(&before_tf));
    const auto before = harness.diagnostics();
    const auto good_runs = before.align_runs;
    ASSERT_GT(good_runs, 0U);
    ASSERT_TRUE(before.last_registration_accepted);
    drive(300ms, 38, 0.0, 0.04F);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto after = harness.diagnostics();
    ASSERT_TRUE(after.registration_attempt);
    EXPECT_EQ(after.registration_attempt->reason, "insufficient GICP input points");
    EXPECT_EQ(after.align_runs, good_runs);
    EXPECT_FALSE(after.last_registration_accepted);
    EXPECT_EQ(after.accepted_correction.sample.stamp_ns,
              before.accepted_correction.sample.stamp_ns);
    EXPECT_EQ(align_log->source_sizes().size(), good_runs);
    geometry_msgs::msg::TransformStamped after_tf;
    ASSERT_TRUE(harness.lookup_map_to_odom(&after_tf));
    EXPECT_EQ(after_tf.header.stamp, before_tf.header.stamp);
    EXPECT_DOUBLE_EQ(after_tf.transform.translation.x, before_tf.transform.translation.x);

    ASSERT_TRUE(drive_until_ok(harness, 1000ms, 40));
    // 断续稀疏允许恢复；持续稀疏则进入既有 LOST，且已经成功过的 LOST 是粘滞的。
    drive(2000ms, 38, 0.0, 0.04F);
    ASSERT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto tf_at_lost = harness.diagnostics().tf_published;
    drive(400ms, 40, 0.0);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_EQ(harness.diagnostics().tf_published, tf_at_lost);
    // 不让重定位请求与上一阶段尚未消费的有效帧竞争。
    harness.drive(150ms, 20ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    harness.publish_odom(0.0, 0.0);

    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(client->wait_for_service(2s));
    auto request = std::make_shared<Relocalize::Request>();
    request->mode = Relocalize::Request::MODE_GEOMETRIC;
    request->initial_pose.pose.position.x = 5.0;
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(2s), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);
    // 先为人工初值提供包围请求时刻的静止里程计，再以 2 m/s 移动 1 m。
    // 稀疏的配对帧不能消费初值，后续有效帧沿用 D78 的传播结果 x=5+1。
    const auto runs_before_sparse = harness.diagnostics().align_runs;
    drive(150ms, 38, 0.0, 0.04F);
    harness.drive(500ms, 20ms, [&](std::int64_t elapsed_ms) {
        const auto stamp = harness.spy().now();
        harness.publish_odom_at(2.0 * static_cast<double>(elapsed_ms) / 1000.0, 0.0, stamp);
        harness.publish_cloud_at(38, stamp, "base_footprint", 0.04F);
    });
    EXPECT_EQ(harness.diagnostics().align_runs, runs_before_sparse);
    EXPECT_FALSE(harness.last_state().pose_valid);
    drive(500ms, 40, 1.0);
    ASSERT_EQ(harness.last_state().state, LocalizationState::STATE_OK);
    EXPECT_NEAR(harness.last_state().x, 6.0, 0.01);
}

TEST(LocalizationNodeTest, SparseTargetSkipsAlignmentAfterMapDownsampling) {
    TempMapDir map(make_pcd_text(38));
    auto overrides = map_overrides(map);
    overrides.emplace_back("map_voxel_leaf_m", 1.0);
    overrides.emplace_back("align_rate_hz", 20.0);
    overrides.emplace_back("lost_timeout_sec", 0.4);
    auto align_log = std::make_shared<AlignCallLog>();
    NodeHarness harness(overrides, 0ms, 2, false,
                        std::make_unique<FixedDelayAligner>(0ms, align_log, 20));
    SteadyRosClock clock(harness);
    harness.drive(1200ms, 20ms, [&](std::int64_t) {
        const auto stamp = harness.spy().now();
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(40, stamp);
    });
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().align_runs, 0U);
    EXPECT_TRUE(align_log->source_sizes().empty());
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
}

TEST(LocalizationNodeTest, InvalidGicpKDisablesOnlyDefaultGicpBackend) {
    TempMapDir map(make_pcd_text(40));
    const auto default_aligner = diesel::localization_map::make_aligner({});
    const bool requires_gicp_k = default_aligner->minimum_input_points() != 0;
    for (const std::int64_t invalid :
         {std::int64_t{2}, static_cast<std::int64_t>(std::numeric_limits<int>::max()) + 1}) {
        auto overrides = map_overrides(map);
        overrides.emplace_back("gicp_k_correspondences", invalid);
        NodeHarness harness(overrides, 0ms, 2, false, nullptr, "", true);
        SteadyRosClock clock(harness);
        ASSERT_TRUE(harness.wait_until([&]() { return harness.state_count() > 3; }, 3000ms));
        if (requires_gicp_k) {
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
            EXPECT_NE(harness.last_state().reason.find("gicp_k_correspondences"),
                      std::string::npos);
            EXPECT_NE(harness.last_state().reason.find(std::to_string(invalid)), std::string::npos);
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.diagnostics().align_runs, 0U);
            EXPECT_EQ(harness.diagnostics().tf_published, 0U);
        } else {
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
            EXPECT_EQ(harness.last_state().reason.find("gicp_k_correspondences"),
                      std::string::npos);
        }
    }

    auto overrides = map_overrides(map);
    overrides.emplace_back("gicp_k_correspondences", 2);
    NodeHarness injected(overrides, 0ms);
    SteadyRosClock clock(injected);
    EXPECT_TRUE(drive_until_ok(injected, 3000ms));
}

/// 一份 ascii PCD：声明 4 行，其中 1 行是 `nan` 点（PCD 里常见的无效回波占位）。
/// 载入后只有 3 个点，跳过 1 行。
std::string pcd_with_one_nan_row() {
    return "VERSION 0.7\n"
           "FIELDS x y z\n"
           "SIZE 4 4 4\n"
           "TYPE F F F\n"
           "COUNT 1 1 1\n"
           "WIDTH 4\n"
           "HEIGHT 1\n"
           "POINTS 4\n"
           "DATA ascii\n"
           "0 0 0\n"
           "0.5 0 0\n"
           "nan 0 0\n"
           "1.0 0 0\n";
}

/// 夹具只读这一段：sentry.yaml 是多节点共用文件，`diesel_map_server` 段与本地化无关。
constexpr const char* kTargetNode = "diesel_localization";

/// 夹具解析失败时抛它：带上行号与原文，gtest 打印 what() 即可定位到 yaml 的哪一行。
struct ProductionConfigError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

/// 生产参数夹具：测试要读的是 sentry.yaml 里的**生产值**，不是抄进测试的常量。
/// 抄进测试的常量会随 yaml 漂移，用例测到的是抄件而不是生产口径（decision.md D64）。
///
/// 也不引 yaml-cpp / rcl_yaml_param_parser：测试期工具不该给包加依赖（D64）。
/// 这个读取器**故意窄**：只认本仓 sentry.yaml 的扁平形态，结构一变就报错，读者立刻知道改哪儿。
/// 路径来自 CMake 注入的 DIESEL_LOCALIZATION_SENTRY_YAML（见 CMakeLists.txt）：

/// sentry.yaml 的权威出处由 CMake 在配置期解析成绝对路径注入（见 CMakeLists.txt）。
std::string sentry_yaml_path() {
    return std::string(DIESEL_LOCALIZATION_SENTRY_YAML);
}

/// 去掉行首空白，用于取缩进。
///
/// 只剥空格与制表符：yaml 里制表符不能用于缩进，但真出现了也要能算出 indent，
/// 让「2 缩进 / 4 缩进」两条判据把它接住，而不是被静默吞掉后当成更浅的一层。
/// 返回值是去掉行首空白后的剩余部分，调用方不必再判一次。
/// 让后面的「缩进不对」分支接住它，而不是在这里静默吞掉——
/// 静默吞掉的后果是行被当成更浅的一层，参数落进错误的段里却不报错。
/// 注意不能复用下面的 trim()：trim 两头都剥，indent 就永远算成 0，
/// 「2 缩进子段」「4 缩进参数」这两条判据会因此集体失效，参数被当成分段。
/// 返回值是**去掉行首空白之后**的剩余部分，而不是被剥掉的那段空白。
/// 别把它和 `std::isspace` 混用：后者会剥掉 `\v`/`\f`，而 yaml 行内不该出现它们，
/// 真出现了也该由「缩进不对」分支报错，不该在这里被悄悄抹平。
std::string ltrim(const std::string& text) {
    const auto first = text.find_first_not_of(" \t");
    return first == std::string::npos ? std::string() : text.substr(first);
}

/// 报错文案：带上行号与原文，读者不必自己回去数行。
///
/// 「原文」是**未去空白**的整行——夹具报错的目的是让人直接改 sentry.yaml。
std::string describe_line(int line_number, const std::string& line) {
    return "第 " + std::to_string(line_number) + " 行：" + line;
}

/// 去掉行尾空白，用于比较键名与值；与下面的 3 参 describe_line 配套。
/// 键与值各自 trim，冒号两侧的空白不承载语义。
/// 行尾空白同样不承载语义，统一收敛后再比较。
/// 行尾空白不承载语义，但会让 `== "ros__parameters:"` 失配。
std::string trim(const std::string& text) {
    const auto left = text.find_first_not_of(" \t");
    if (left == std::string::npos) {
        return std::string();
    }
    const auto last = text.find_last_not_of(" \t");
    return text.substr(left, last - left + 1);
}

/// 带解释的报错文案：`第 N 行：原文（解释）`，解释放括号里。
/// 解释里写明「本读取器只认什么」，读者不必去翻夹具源码就知道该怎么改。
/// 例如「参数段里出现 4 以外缩进」：读到就该去看那一行是不是被多加了一层。
std::string describe_line(int line_number, const std::string& detail, const std::string& line) {
    return "第 " + std::to_string(line_number) + " 行：" + line + "（" + detail + "）";
}

/// 解析 `ros__parameters` 段：返回「参数名 → 值原文」，失败抛 ProductionConfigError。

std::map<std::string, std::string> parse_ros_parameters_section(const std::string& yaml) {
    // values 保留插入顺序无关，读取器只按名字取值；重复键在下面单独报错，
    // 因此这里用 map 的 emplace 返回值判断「是不是第一次见到这个键」。
    std::map<std::string, std::string> values;
    // node 记下顶层节点名，报错文案里要用它区分「没有节点段」与「节点段下没有
    // ros__parameters」两种情形——两者的修法完全不同。
    std::string node;
    bool saw_node = false;
    bool saw_subsection = false;
    bool in_section = false;
    bool in_target = false;
    int line_number = 0;
    std::istringstream stream(yaml);
    std::string line;
    while (std::getline(stream, line)) {
        ++line_number;
        const std::string content = trim(line);
        // 空行与整行注释不参与结构判断：sentry.yaml 里成段的说明文字就靠这一条跳过去。
        // 只认行首 `#`；行尾注释不剥——sentry.yaml 里键值的行尾不许带注释，
        // 带了会被下面的「值不是平铺标量」或 stod 的「带多余字符」接住。
        if (content.empty() || content[0] == '#') {
            continue;
        }
        const std::string stripped = ltrim(line);
        const std::size_t indent = line.size() - stripped.size();
        // 顶层节点段：`diesel_localization:`。节点名在这里记下，后面报错要用到它——
        // 「没有找到节点段」与「节点段下没有 ros__parameters」是两件不同的事。
        if (indent == 0U) {
            const auto colon = content.find(':');
            if (colon == std::string::npos) {
                throw ProductionConfigError(describe_line(line_number, line));
            }
            const std::string name = trim(content.substr(0, colon));
            // 只读 `kTargetNode` 那一段：sentry.yaml 是多节点共用的一个文件，
            // `diesel_map_server` 段与本地化无关，混进来会把两套参数当成一份。
            if (name != kTargetNode) {
                in_target = false;
                in_section = false;
                saw_subsection = false;
                continue;
            }
            in_target = true;
            if (!content.substr(colon + 1).empty() && trim(content.substr(colon + 1)) != "") {
                throw ProductionConfigError(describe_line(line_number, line));
            }
            node = name;
            saw_node = true;
            continue;
        }
        // 非目标节点段整段跳过：`diesel_map_server` 段里的参数与本地化无关。
        if (!in_target) {
            continue;
        }
        // 2 缩进子段：本仓只有 ros__parameters 一个。
        // 出现第二个 2 缩进子段说明有人加了新的段，夹具不知道该不该读，直接报错。
        if (indent == 2U) {
            if (saw_subsection) {
                throw ProductionConfigError(
                    describe_line(line_number, " 段下出现非 ros__parameters 的 2 缩进子段", line));
            }
            const std::string key = trim(content);
            if (key != "ros__parameters:") {
                throw ProductionConfigError(
                    describe_line(line_number, " 段下出现非 ros__parameters 的 2 缩进子段", line));
            }
            saw_subsection = true;
            in_section = true;
            continue;
        }
        // 4 缩进才是参数；其它缩进一律拒绝，免得嵌套结构被误读成扁平键值。
        // 典型陷阱：某个标定参数后来改成了三元组或列表，节点侧照样能读，
        // 夹具却会把它当成「缩进不对」——这正是要的：分叉必须在这里暴露。
        if (!in_section) {
            continue;
        }
        if (indent != 4U) {
            throw ProductionConfigError(describe_line(
                line_number, "参数段里出现 4 以外缩进（嵌套结构），本读取器只认扁平键值", line));
        }
        const auto colon = content.find(':');
        if (colon == std::string::npos) {
            throw ProductionConfigError(describe_line(line_number, "不是 key: value 形状", line));
        }
        const std::string key = trim(content.substr(0, colon));
        const std::string value = trim(content.substr(colon + 1));
        if (key.empty() || key.find(':') != std::string::npos) {
            throw ProductionConfigError(describe_line(line_number, "参数名不是朴素标量：", line));
        }
        // 平铺标量才认：空、null、锚点、流式写法、块标量都说明这份 yaml 结构变了。
        // 尤其 `null`：一个参数被注释成 null 时，节点会退回代码默认值，
        // 而夹具若把它读成字符串 "null" 再 stod，就会在别处以「不是浮点数」报错，
        // 报错位置离真因太远。
        if (value.empty() || value[0] == '[' || value[0] == '{' || value[0] == '&' ||
            value[0] == '*' || value[0] == '|' || value[0] == '>' || value == "null" ||
            value == "~") {
            throw ProductionConfigError(describe_line(
                line_number, "」的值不是平铺标量（空/null/锚点/流式/块标量）：", line));
        }
        // 同名键出现两次时 yaml 语义是后者覆盖前者——但节点读到的可能是前者
        // （不同解析器对重复键的处理不一致），夹具不猜，直接报错。
        if (!values.emplace(key, value).second) {
            throw ProductionConfigError(
                describe_line(line_number, "」重复定义（yaml 后者覆盖前者，读取器拒绝猜）", line));
        }
    }
    if (!saw_node) {
        throw ProductionConfigError(":」下没有 ros__parameters:");
    }
    if (!saw_subsection || !in_section) {
        throw ProductionConfigError("节点段「" + node + ":」下没有 ros__parameters:");
    }
    return values;
}

/// 配准复算口径：一个配准周期内必须攒到足够多帧才轮到下一轮，统计量只能在
/// 「状态采样结束后再等一个周期」时读准。
///
/// 5 Hz 是 README 参数表里 `align_rate_hz` 的默认值，也是 sentry.yaml:18 的生产值，
/// 两帧=400 ms 是一个周期的严格上界（timer 周期即 1/5 s）。
constexpr std::chrono::milliseconds kAlignPeriod(400);

/// 配准上限与判据：两个用例都在 8 s 墙钟里数配准次数，样本够不够要能一眼看懂。
///
/// 上限怎么来：节点用 wall timer 每 1/`align_rate_hz` s 起一轮，5 Hz 即 200 ms；
/// 8000 / 200 = 40 就是墙钟内**最多**能起几轮，取整为样本数上限。
///
/// 门槛怎么来：实测 38 次配准时，L9 的极差 0.0000 m（阈值 5 mm）、D63 的位移
/// 15.92 m（阈值 15.5 m），判据的区分度都远大于一次配准的抖动；门槛取实测的 40% 即 15 次——
/// 低于 15 说明**连八成按时的配准都没有**，那台机器上三条判据都失去了可信度，
/// 该先确认有没有别的重活在抢 CPU，而不是继续看结论。
///
/// 另一条路是「样本不足就延长墙钟续跑」，否决的理由：harness 的 `drive()` 每步
/// elapsed 从 0 重新起算，续跑时若直接接着用，`publish_odom` 的 x 会跳回 0，
/// 被测节点的里程计被凭空倒退十几米；要续跑就得手工接上已过时长，等于在测试里
/// 重算一条里程计轨迹，自引入的噪点比它治的那点抖动更值得怀疑。
constexpr std::size_t kRegistrationCeiling = 40; // 8000 ms / 200 ms = 40，见上方「上限怎么来」

/// 生产口径的统一入口：所有「用例要知道 yaml 里写了什么」都走这里。
///
/// 为什么不缓存：yaml 在进程生命周期内不会变，重读的代价远小于缓存分叉的风险；
/// 也不做静态初始化——静态对象在 gtest 主函数之前构造，那时构建树可能还不存在。
/// 也不在夹具里持有 Node 去 declare_parameter：那会把参数服务器拉进测试进程。
/// 读到的值一律以**字符串**交出，由调用方决定当 double 还是 int 用。
/// 读 sentry.yaml 原文并解析成「参数名 → 生产值」；失败时把原因写进 error 而不抛给调用方，
/// 这样 gtest 能把原因完整打印出来（抛异常时 ASSERT_TRUE 只打印 what()，
/// 而那会丢掉路径上下文，读者要在构建树上自己找是哪个文件）。
/// 所有失败都经由 error 返回，调用方一次就能拿到完整原因——
/// 而不是先抛 FileNotFound、再抛 ParseError，让人一路追栈。
/// error 为 nullptr 时仍然不抛，只是丢弃原因：调用方可能是「只要值」的场景。
std::map<std::string, std::string> production_config_or_fail(std::string* error) {
    const std::string path = sentry_yaml_path();
    std::ifstream file(path);
    if (!file.is_open()) {
        if (error != nullptr) {
            *error = "生产参数夹具：「" + path +
                     "」打不开。该路径由 CMake "
                     "在配置期注入（DIESEL_LOCALIZATION_SENTRY_YAML），相对本包源码"
                     "目录 "
                     "../diesel_localization_bringup/config/"
                     "sentry.yaml；文件不存在说明仓布局变了或构建树是"
                     "旧配置（请重新 colcon build 本包），不是权限问题。";
        }
        return {};
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    try {
        return parse_ros_parameters_section(buffer.str());
    } catch (const ProductionConfigError& failure) {
        if (error != nullptr) {
            *error = "生产参数夹具解析「" + path + "」失败：" + failure.what();
        }
        return {};
    }
}

bool production_value_or_fail(const std::string& name, std::string* value, std::string* error) {
    // 每次调用都重读原文：yaml 在进程生命周期内不会变，重读的代价远小于缓存分叉的风险。
    const std::map<std::string, std::string> values = production_config_or_fail(error);
    const auto found = values.find(name);
    if (found == values.end()) {
        if (error != nullptr && error->empty()) {
            *error =
                "节点段「" + sentry_yaml_path() + ".ros__parameters」下没有参数「" + name + "」";
        }
        return false;
    }
    if (value != nullptr) {
        *value = found->second;
    }
    return true;
}
/// YAML 浮点数 → double；带多余字符（如 `0.05 # 注释`）一律拒绝，不猜。截断会把 `0.05x` 读成 0.05。
/// 拒绝而非截断：截断会把 `0.05x` 读成 0.05，夹具于是读到了不存在的值。
bool to_double_parameter(const char* name, const std::string& text, double* value,
                         std::string* error) {
    std::size_t consumed = 0;
    try {
        const double parsed = std::stod(text, &consumed);
        if (consumed != text.size()) {
            *error = std::string("参数「") + name + "」的值「" + text + "」带多余字符";
            return false;
        }
        *value = parsed;
        return true;
    } catch (const std::exception&) {
        *error = std::string("参数「") + name + "」的值「" + text + "」不是浮点数";
        return false;
    }
}
/// YAML 里的整数 → int，同样拒绝多余字符：截断会把 `3x` 读成 3。
bool to_int_parameter(const char* name, const std::string& text, int* value, std::string* error) {
    std::size_t consumed = 0;
    try {
        const long parsed = std::stol(text, &consumed);
        if (consumed != text.size()) {
            if (error != nullptr) {
                *error = std::string("参数「") + name + "」的值「" + text + "」带多余字符";
            }
            return false;
        }
        if (value != nullptr) {
            *value = static_cast<int>(parsed);
        }
        return true;
    } catch (const std::exception&) {
        if (error != nullptr) {
            *error = std::string("参数「") + name + "」的值「" + text + "」不是整数";
        }
        return false;
    }
}

/// L18：地图里夹着坏行时，装载照旧成功、定位照旧进 OK——但「丢了几行」必须有出口。
/// 父提交的节点对 NaN 行只是 `continue`：点数比声明少、日志里一个字都没有。
TEST(LocalizationNodeTest, MapWithSkippedRowsStillLocalizes) {
    TempMapDir map(pcd_with_one_nan_row());
    NodeHarness harness(map_overrides(map), 5ms);

    ASSERT_TRUE(drive_until_ok(harness, 5000ms)) << "带坏行的地图不该阻止定位进入 OK";
    // 进入 OK 之后再多跑几拍：`/tf` 有自己的节拍，闸门也只放行 OK/DEGRADED。
    harness.drive(300ms, 10ms, [&harness](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(10);
    });
    const auto diagnostics = harness.diagnostics();
    printf("L18 回执(节点): state=%d tf_published=%zu 跳过行数=%zu\n", harness.last_state().state,
           diagnostics.tf_published, diagnostics.skipped_pcd_lines);
    // 计数本身由 map 包的 `SkipsInvalidPoints` / `CountsRowsWithMissingFields` 钉死；
    // 这里补的是「装载成功后节点不会因此罢工」+「节点自己也拿得到这个数字」。
    EXPECT_GT(diagnostics.tf_published, 0U);
    EXPECT_EQ(diagnostics.skipped_pcd_lines, 1U) << "节点必须能报出地图丢了几行";
}

void print_source_receipt(const char* label, const StateRecord& state) {
    std::printf("L4 回执(%s): state=%u source=%u pose_valid=%d x=%.3f reason=%s\n", label,
                static_cast<unsigned>(state.state), static_cast<unsigned>(state.source),
                state.pose_valid ? 1 : 0, state.x, state.reason.c_str());
}

/// L4 用例一：`pose_source: auto` + 雷达位姿新鲜时，外部位姿必须被忽略。
/// 父提交只挡了 `kLidar`，于是三份兵种配置的 `auto` 里外部位姿会把配准结果整条盖掉。
TEST(LocalizationNodeTest, AutoPolicyIgnoresExternalPoseWhileLidarIsFresh) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "AutoPolicyIgnoresExternalPoseWhileLidarIsFresh");
    ASSERT_TRUE(drive_until_ok(harness, 5000ms)) << "雷达链路没有进入 OK";

    // 雷达始终新鲜，同时持续灌外部位姿（x = 5.0，与配准结果明显不同）。
    harness.drive(1000ms, 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(10);
        harness.publish_external_pose(5.0, 0.0);
        clock.trace("input");
    });

    clock.trace("observed");
    const auto state = harness.last_state();
    print_source_receipt("auto+雷达新鲜", state);
    EXPECT_EQ(state.state, LocalizationState::STATE_OK);
    EXPECT_EQ(state.source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_LT(state.x, 1.0) << "外部位姿把 map → base 直接盖掉了雷达结果";
}

/// L4 用例二：雷达断流超过 `lidar_timeout_sec` 后，`auto` 允许外部位姿接管。
TEST(LocalizationNodeTest, AutoPolicyAcceptsExternalPoseWhenLidarStalls) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "AutoPolicyAcceptsExternalPoseWhenLidarStalls");
    ASSERT_TRUE(drive_until_ok(harness, 5000ms)) << "雷达链路没有进入 OK";

    // 停发点云，只留里程计与外部位姿：雷达位姿超时 → 外部位姿接管。
    harness.drive(800ms, 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_external_pose(5.0, 0.0);
        clock.trace("input");
    });

    clock.trace("observed");
    const auto state = harness.last_state();
    print_source_receipt("auto+雷达断流", state);
    EXPECT_EQ(state.source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    EXPECT_NEAR(state.x, 5.0, 0.05);
    EXPECT_EQ(state.state, LocalizationState::STATE_OK) << "外部位姿新鲜却被判成不可用";
    EXPECT_TRUE(state.pose_valid);
}

/// L4 用例三：雷达恢复后位姿源必须翻回雷达。
/// 父提交把 active_source_ 写死在收外部位姿那一刻，此用例永远是 EXTERNAL_ODOM。
TEST(LocalizationNodeTest, AutoPolicySwitchesBackToLidarWhenItReturns) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "AutoPolicySwitchesBackToLidarWhenItReturns");
    ASSERT_TRUE(drive_until_ok(harness, 5000ms)) << "雷达链路没有进入 OK";

    harness.drive(600ms, 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_external_pose(5.0, 0.0);
        clock.trace("input");
    });
    clock.trace("external_takeover");
    const auto taken_over = harness.last_state();
    print_source_receipt("雷达断流接管", taken_over);
    ASSERT_EQ(taken_over.source, LocalizationState::SOURCE_EXTERNAL_ODOM);

    harness.drive(600ms, 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(10);
        harness.publish_external_pose(5.0, 0.0);
        clock.trace("input");
    });
    clock.trace("observed");
    const auto state = harness.last_state();
    print_source_receipt("雷达恢复", state);
    EXPECT_EQ(state.source, LocalizationState::SOURCE_SENTRY_LIDAR);
}

// E2: 同戳插值后补 TF，不重复接纳外部帧，也不能使用最新里程计冒充量测时刻。
TEST(LocalizationNodeTest, ExternalHandoverWaitsForBracketingOdometry) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 2.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness, "ExternalHandoverWaitsForBracketingOdometry");
    const auto stamp = harness.node().now();
    const auto before = stamp - rclcpp::Duration(100ms);
    const auto after = stamp + rclcpp::Duration(100ms);
    harness.drive(150ms, 20ms, [&](std::int64_t) { harness.publish_odom_at(1.0, 0.0, before); });
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    harness.drive(150ms, 20ms, [&](std::int64_t) {
        harness.publish_external_pose_at(5.0, 0.0, stamp);
        clock.trace("external_input");
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.pose_valid && state.source == LocalizationState::SOURCE_EXTERNAL_ODOM;
        },
        500ms));
    EXPECT_NEAR(harness.last_state().x, 5.0, 1e-6);
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    harness.drive(150ms, 20ms, [&](std::int64_t) { harness.publish_odom_at(1.2, 0.0, after); });
    geometry_msgs::msg::TransformStamped tf;
    ASSERT_TRUE(harness.wait_until([&] { return harness.lookup_map_to_odom(&tf); }, 500ms));
    EXPECT_EQ(rclcpp::Time(tf.header.stamp), stamp);
    EXPECT_NEAR(tf.transform.translation.x, 3.9, 1e-6);
    EXPECT_NEAR(harness.last_state().x, 5.0, 1e-6);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, stamp.nanoseconds());
}

TEST(LocalizationNodeTest, ExternalHandoverDiscardsAlignmentStartedBeforeTakeover) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 3.0);
    overrides.emplace_back("lidar_timeout_sec", 0.2);
    NodeHarness harness(overrides, 1200ms, 4);
    SteadyRosClock clock(harness, "ExternalHandoverDiscardsAlignmentStartedBeforeTakeover");
    const auto cloud_stamp = harness.node().now();
    harness.drive(150ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, cloud_stamp);
        harness.publish_cloud_at(10, cloud_stamp);
    });
    ASSERT_TRUE(
        harness.wait_until([&] { return !harness.align_log()->source_sizes().empty(); }, 1000ms));
    std::this_thread::sleep_for(250ms);
    const auto external_stamp = harness.node().now();
    harness.drive(100ms, 20ms, [&](std::int64_t) {
        harness.publish_odom_at(0.1, 0.0, external_stamp);
        harness.publish_external_pose_at(5.0, 0.0, external_stamp);
        clock.trace("external_input");
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                   external_stamp.nanoseconds();
        },
        500ms));
    ASSERT_EQ(harness.diagnostics().align_runs, 0U);
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs > 0; }, 1500ms));
    const auto diagnostics = harness.diagnostics();
    EXPECT_EQ(diagnostics.accepted_correction.source,
              diesel::localization::PoseSource::kExternalOdom);
    EXPECT_EQ(diagnostics.accepted_correction.sample.stamp_ns, external_stamp.nanoseconds());
    EXPECT_FALSE(diagnostics.last_registration_accepted);
    geometry_msgs::msg::TransformStamped tf;
    ASSERT_TRUE(harness.wait_until([&] { return harness.lookup_map_to_odom(&tf); }, 500ms));
    EXPECT_EQ(rclcpp::Time(tf.header.stamp), external_stamp);
    EXPECT_NEAR(tf.transform.translation.x, 4.9, 1e-6);
}

// F3: old measurements arriving now are not an input outage; the historical message-age peak
// remains available, but cannot mislabel a later genuine callback outage after recovery.
TEST(LocalizationNodeTest, OldOdometryStampAndLaterCallbackOutageHaveDifferentReasons) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 0.5);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    const auto old = harness.node().now() - rclcpp::Duration::from_seconds(2.846);
    harness.drive(100ms, 10ms, [&](std::int64_t) { harness.publish_odom_at(0.0, 0.0, old); });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.last_state().reason.find("measurement stamp stale; callback recent") !=
                   std::string::npos;
        },
        500ms));
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto d = harness.diagnostics();
            return d.last_odom_processed_steady_ns >= d.last_odom_arrival_steady_ns;
        },
        200ms));
    const auto old_diag = harness.diagnostics();
    EXPECT_GT(old_diag.max_odom_lag_sec, 2.8);
    EXPECT_LT(old_diag.recent_odom_backlog_sec, 0.25);
    EXPECT_EQ(old_diag.last_odom_measurement_ns, old.nanoseconds());
    EXPECT_GT(old_diag.last_odom_arrival_steady_ns, 0);
    EXPECT_GE(old_diag.last_odom_processed_steady_ns, old_diag.last_odom_arrival_steady_ns);

    const auto fresh = harness.node().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, fresh);
        harness.publish_cloud_at(10, fresh);
    });
    ASSERT_TRUE(harness.wait_until([&] { return harness.last_state().pose_valid; }, 400ms));
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.state == LocalizationState::STATE_LOST &&
                   state.reason.find("no samples") != std::string::npos;
        },
        1200ms));
    const auto final_diag = harness.diagnostics();
    EXPECT_NE(harness.last_state().reason.find("no samples"), std::string::npos);
    EXPECT_EQ(harness.last_state().reason.find("processing backlog"), std::string::npos);
    EXPECT_GT(final_diag.max_odom_lag_sec, 2.8);
    EXPECT_DOUBLE_EQ(final_diag.recent_odom_backlog_sec, 0.0);
}

TEST(LocalizationNodeTest, SlowAlignmentHealthUsesOdometryProcessedDuringAlignment) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 0.3);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    // This fixture isolates the odometry freshness check during an 850 ms registration.
    overrides.emplace_back("max_extrapolation_sec", 2.0);
    NodeHarness harness(overrides, 850ms, 4);
    SteadyRosClock clock(harness);
    const auto stamp = harness.node().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    bool completed = false;
    harness.drive(1300ms, 10ms, [&](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        completed = completed || harness.diagnostics().align_runs > 0;
    });
    ASSERT_TRUE(completed);
    const auto diag = harness.diagnostics();
    EXPECT_GT(diag.last_odom_measurement_ns - stamp.nanoseconds(), 800000000LL);
    EXPECT_TRUE(diag.last_registration_accepted);
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, stamp.nanoseconds());
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_FALSE(harness.has_reason("odometry stale"));
}

TEST(LocalizationNodeTest, ForwardClockJumpDoesNotReportCallbackOutage) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 0.5);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    const auto stamp = harness.node().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    ASSERT_TRUE(harness.wait_until([&] { return harness.last_state().pose_valid; }, 350ms));
    // Re-prime arrival just before the clock step so this cannot be a real callback outage.
    const auto before = harness.diagnostics().odom_processed;
    harness.publish_odom(0.0, 0.0);
    ASSERT_TRUE(
        harness.wait_until([&] { return harness.diagnostics().odom_processed > before; }, 150ms));
    clock.jump_by(3s);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_LOST; }, 200ms));
    EXPECT_EQ(harness.last_state().reason,
              "odometry stale: node clock discontinuity or rate mismatch");
    EXPECT_FALSE(harness.last_state().pose_valid);
}

// B1: malformed service requests must be rejected before touching an established correction.
TEST(LocalizationNodeTest, RelocalizeRejectsInvalidModeAndNumericsWithoutReset) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 5.0);
    overrides.emplace_back("lidar_timeout_sec", 5.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    std::this_thread::sleep_for(300ms);
    const auto before = harness.diagnostics();
    ASSERT_TRUE(before.last_registration_accepted);
    using Service = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Service>("/localization/relocalize");
    ASSERT_TRUE(client->wait_for_service(1000ms));
    Service::Request valid;
    valid.mode = Service::Request::MODE_GEOMETRIC;
    valid.initial_pose.pose.position.x = 6.0;
    valid.initial_pose.pose.position.y = 4.0;
    valid.initial_pose.pose.orientation.w = 2.0;
    std::vector<Service::Request> invalid(7, valid);
    invalid[0].mode = 2;
    invalid[1].mode = 255;
    invalid[2].mode = Service::Request::MODE_PLACE;
    invalid[3].initial_pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    invalid[4].initial_pose.pose.orientation.w = 0.0;
    invalid[5].initial_pose.pose.orientation.w = std::numeric_limits<double>::max();
    invalid[6].initial_pose.covariance[3] = std::numeric_limits<double>::infinity();
    for (const auto& request : invalid) {
        auto future = client->async_send_request(std::make_shared<Service::Request>(request));
        ASSERT_EQ(future.wait_for(500ms), std::future_status::ready);
        auto response = future.get();
        EXPECT_FALSE(response->accepted);
        EXPECT_FALSE(response->message.empty());
        const auto snapshot = harness.diagnostics();
        EXPECT_EQ(snapshot.accepted_correction.source, before.accepted_correction.source);
        EXPECT_EQ(snapshot.accepted_correction.sample.stamp_ns,
                  before.accepted_correction.sample.stamp_ns);
        EXPECT_TRUE(snapshot.last_registration_accepted);
        EXPECT_TRUE(harness.last_state().pose_valid);
    }
    auto future = client->async_send_request(std::make_shared<Service::Request>(valid));
    ASSERT_EQ(future.wait_for(500ms), std::future_status::ready);
    ASSERT_TRUE(future.get()->accepted);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_INITIALIZING; },
        300ms));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().x, 6.0, 1e-6);
}

/// B2：阻塞唯一在途配准，真实多线程服务可在其完成前接收两次新初值。
class RelocalizeBlockingAligner : public Aligner {
  public:
    AlignResult align(const PointCloud&, const PointCloud&,
                      const Eigen::Isometry3d& guess) override {
        std::unique_lock<std::mutex> lock(mutex_);
        AlignResult result;
        result.transform = guess;
        if (!entered_) {
            entered_ = true;
            // 有界等待确保测试提前失败时也能退出执行器。
            condition_.wait_for(lock, 3000ms, [this] { return released_; });
            result.transform.translation().x() = 9.0;
        }
        result.converged = true;
        result.inlier_ratio = 1.0;
        result.fitness = 1.0;
        result.mean_residual_m = 0.01;
        return result;
    }
    bool entered() {
        std::lock_guard<std::mutex> lock(mutex_);
        return entered_;
    }
    void release() {
        std::lock_guard<std::mutex> lock(mutex_);
        released_ = true;
        condition_.notify_all();
    }

  private:
    std::mutex mutex_;
    std::condition_variable condition_;
    bool entered_{false};
    bool released_{false};
};

TEST(LocalizationNodeTest, RelocalizeGenerationDiscardsBlockedOldRegistration) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 3);
    overrides.emplace_back("odom_timeout_sec", 3.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    auto aligner = std::make_unique<RelocalizeBlockingAligner>();
    auto* controlled = aligner.get();
    NodeHarness harness(overrides, 0ms, 4, false, std::move(aligner));
    SteadyRosClock clock(harness);
    const auto stamp = harness.node().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    ASSERT_TRUE(harness.wait_until([&] { return controlled->entered(); }, 1000ms));
    ASSERT_EQ(harness.diagnostics().align_runs, 0U);
    using Service = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Service>("/localization/relocalize");
    ASSERT_TRUE(client->wait_for_service(500ms));
    for (double x : {1.0, 2.0}) {
        harness.publish_odom(0.0, 0.0);
        auto request = std::make_shared<Service::Request>();
        request->mode = Service::Request::MODE_GEOMETRIC;
        request->initial_pose.pose.orientation.w = 1.0;
        request->initial_pose.pose.position.x = x;
        auto future = client->async_send_request(request);
        ASSERT_EQ(future.wait_for(500ms), std::future_status::ready);
        ASSERT_TRUE(future.get()->accepted);
        harness.publish_odom(0.0, 0.0);
    }
    ASSERT_TRUE(
        harness.wait_until([&] { return std::abs(harness.last_state().x - 2.0) < 1e-6; }, 300ms));
    controlled->release();
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs > 0; }, 1000ms));
    std::this_thread::sleep_for(250ms);
    EXPECT_EQ(harness.diagnostics().align_runs, 1U);
    EXPECT_FALSE(harness.diagnostics().last_registration_accepted);
    EXPECT_EQ(harness.diagnostics().accepted_correction.source,
              diesel::localization::PoseSource::kUnknown);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().x, 2.0, 1e-6);
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
}

TEST(LocalizationNodeTest, InitializationMissingCloudRemembersFailureAndRecovers) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 3);
    overrides.emplace_back("odom_timeout_sec", 3.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    overrides.emplace_back("lost_timeout_sec", 0.3);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    harness.drive(500ms, 20ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_LOST; }, 500ms));
    EXPECT_EQ(harness.last_state().reason, "waiting for point cloud");
    auto diag = harness.diagnostics();
    EXPECT_EQ(diag.initialization_first_failure, "waiting for point cloud");
    EXPECT_EQ(diag.initialization_current_reason, "waiting for point cloud");
    EXPECT_EQ(diag.initialization_good_frames, 0);
    EXPECT_EQ(diag.initialization_required_frames, 3);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, 0U);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    diag = harness.diagnostics();
    EXPECT_EQ(diag.initialization_first_failure, "waiting for point cloud");
    EXPECT_EQ(diag.initialization_current_reason, "initialization complete");
    EXPECT_EQ(diag.initialization_good_frames, 3);
}

TEST(LocalizationNodeTest, TfFaultRoutesRecoverIndependently) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 3);
    overrides.emplace_back("odom_timeout_sec", 3.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    harness.drive(400ms, 50ms, [&](std::int64_t) {
        harness.publish_odom(0.0, 0.0, "missing_body");
        harness.publish_cloud(10, "missing_lidar");
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.reason.find("missing_body") != std::string::npos &&
                   state.reason.find("missing_lidar") != std::string::npos;
        },
        500ms));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    harness.drive(200ms, 20ms, [&](std::int64_t) { harness.publish_cloud(10); });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto diag = harness.diagnostics();
            return diag.cloud_tf_error.empty() && !diag.odometry_tf_error.empty() &&
                   harness.last_state().reason.find("missing_lidar") == std::string::npos;
        },
        500ms));
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_EQ(harness.diagnostics().initialization_good_frames, 0);
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    EXPECT_TRUE(harness.diagnostics().cloud_tf_error.empty());
    EXPECT_TRUE(harness.diagnostics().odometry_tf_error.empty());
    EXPECT_EQ(harness.diagnostics().initialization_good_frames, 3);
}

TEST(LocalizationNodeTest, TfFaultDiscardsBlockedRegistrationEvenAfterRouteRecovery) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("warmup_frames", 3);
    overrides.emplace_back("odom_timeout_sec", 3.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    auto aligner = std::make_unique<RelocalizeBlockingAligner>();
    auto* controlled = aligner.get();
    NodeHarness harness(overrides, 0ms, 4, false, std::move(aligner));
    SteadyRosClock clock(harness);
    const auto stamp = harness.node().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    ASSERT_TRUE(harness.wait_until([&] { return controlled->entered(); }, 1000ms));
    harness.drive(100ms, 20ms,
                  [&](std::int64_t) { harness.publish_odom(0.0, 0.0, "missing_body"); });
    ASSERT_TRUE(harness.wait_until([&] { return !harness.diagnostics().odometry_tf_error.empty(); },
                                   500ms));
    harness.drive(100ms, 20ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    ASSERT_TRUE(
        harness.wait_until([&] { return harness.diagnostics().odometry_tf_error.empty(); }, 500ms));
    controlled->release();
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs > 0; }, 500ms));
    const auto diag = harness.diagnostics();
    EXPECT_EQ(diag.align_runs, 1U);
    EXPECT_FALSE(diag.last_registration_accepted);
    EXPECT_EQ(diag.initialization_good_frames, 0);
    EXPECT_EQ(diag.accepted_correction.source, diesel::localization::PoseSource::kUnknown);
    EXPECT_EQ(diag.tf_published, 0U);
    EXPECT_FALSE(harness.last_state().pose_valid);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
}

TEST(LocalizationNodeTest, NoRegistrationDeadlineWithFreshUnmatchedInputs) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "lidar");
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    // 仍持续收到点云和里程计，但云戳没有右包围样本，不能产生新的有效配准（C1）。
    const auto send_unmatched = [&](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(10, "base_footprint", 2'000'000'000LL);
    };
    harness.drive(400ms, 20ms, send_unmatched);
    EXPECT_TRUE(harness.last_state().pose_valid);
    const auto accepted = harness.diagnostics().accepted_correction.sample.stamp_ns;
    harness.drive(1000ms, 20ms, send_unmatched);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_LOST; }, 300ms));
    EXPECT_EQ(harness.last_state().reason, "no valid registration");
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, accepted);
    const auto published = harness.diagnostics().tf_published;
    harness.drive(100ms, 20ms, send_unmatched);
    EXPECT_EQ(harness.diagnostics().tf_published, published);
}

TEST(LocalizationNodeTest, ExternalPoseWarmupIgnoresRepeatedAndInvalidStamps) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "external");
    overrides.emplace_back("warmup_frames", 2);
    // 给两段各 100 ms 的输入留出余量，区分无效戳拒绝与正常断流。
    overrides.emplace_back("odom_timeout_sec", 0.8);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness, "ExternalPoseWarmupIgnoresRepeatedAndInvalidStamps");

    const auto first = harness.spy().now();
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_external_pose_at(1.0, 0.0, first);
        clock.trace("external_input");
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.source == LocalizationState::SOURCE_EXTERNAL_ODOM && state.x == 1.0;
        },
        300ms));

    const auto slightly_earlier = first - rclcpp::Duration(0, 20'000'000);
    const auto clock_offset = rclcpp::Duration(5, 0);
    harness.drive(100ms, 10ms, [&](std::int64_t) {
        harness.publish_external_pose_at(2.0, 0.0, first);
        clock.trace("external_input");
        harness.publish_external_pose_at(3.0, 0.0, slightly_earlier);
        clock.trace("external_input");
        harness.publish_external_pose_at(4.0, 0.0, first - clock_offset);
        clock.trace("external_input");
        harness.publish_external_pose_at(5.0, 0.0, first + clock_offset);
        clock.trace("external_input");
    });
    const auto warmup = harness.last_state();
    EXPECT_FALSE(warmup.pose_valid);
    EXPECT_EQ(warmup.state, LocalizationState::STATE_INITIALIZING);
    EXPECT_DOUBLE_EQ(warmup.x, 1.0);
    EXPECT_EQ(harness.diagnostics().initialization_registration_detail,
              "observability unassessed (external pose)");

    harness.publish_external_pose(6.0, 0.0);
    clock.trace("external_input");
    EXPECT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.pose_valid && state.x == 6.0;
        },
        300ms));
}

TEST(LocalizationNodeTest, ExternalPoseExpiryRestartsWarmupThenLatchesLoss) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "external");
    overrides.emplace_back("warmup_frames", 2);
    // 断流窗口跟随仓库默认值，确保用例区分到期前后的行为。
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness, "ExternalPoseExpiryRestartsWarmupThenLatchesLoss");

    const auto send_and_wait = [&](double x) {
        const auto stamp = harness.spy().now();
        return harness.wait_until(
            [&] {
                if (harness.last_state().x == x) {
                    return true;
                }
                harness.publish_external_pose_at(x, 0.0, stamp);
                clock.trace("external_input");
                return false;
            },
            300ms);
    };
    const auto wait_for_loss = [&]() {
        return harness.wait_until(
            [&] {
                const auto state = harness.last_state();
                return state.source == LocalizationState::SOURCE_UNKNOWN &&
                       state.state == LocalizationState::STATE_LOST;
            },
            1000ms);
    };

    ASSERT_TRUE(send_and_wait(1.0));
    ASSERT_TRUE(wait_for_loss());
    ASSERT_TRUE(send_and_wait(2.0));
    EXPECT_FALSE(harness.last_state().pose_valid);
    ASSERT_TRUE(send_and_wait(3.0));
    ASSERT_TRUE(harness.last_state().pose_valid);

    ASSERT_TRUE(wait_for_loss());
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, 0.0);
    ASSERT_TRUE(send_and_wait(4.0));
    ASSERT_TRUE(send_and_wait(5.0));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
}

/// 注入 ROS 时钟前/后跳，明确验证 README/D69 的量测新鲜度闸门与 D57 粘滞。
void expect_external_clock_jump(std::chrono::nanoseconds jump, const char* label) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, label);
    // auto 无点云时才接管外部；同戳里程计使可信校正 TF 也有正常正对照。
    harness.drive(400ms, 20ms, [&](std::int64_t) {
        const auto stamp = harness.spy().now();
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_external_pose_at(5.0, 0.0, stamp);
        clock.trace("external_input");
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.pose_valid && state.source == LocalizationState::SOURCE_EXTERNAL_ODOM &&
                   harness.diagnostics().tf_published > 0;
        },
        300ms));
    const auto accepted = harness.diagnostics().accepted_correction.sample.stamp_ns;
    clock.trace("before_ros_jump");
    clock.jump_by(jump);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto state = harness.last_state();
            return state.state == LocalizationState::STATE_LOST &&
                   state.reason == "external pose stale";
        },
        300ms));
    clock.trace("after_ros_jump");
    const auto lost = harness.last_state();
    EXPECT_EQ(lost.source, LocalizationState::SOURCE_UNKNOWN);
    EXPECT_FALSE(lost.pose_valid);
    EXPECT_DOUBLE_EQ(lost.confidence, 0.0);
    const auto tf_count = harness.diagnostics().tf_published;
    // 前跳后原量测已过期；后跳后原量测处在未来。两种跳变均不可接纳该旧戳。
    harness.drive(100ms, 20ms, [&](std::int64_t) {
        harness.publish_external_pose_at(9.0, 0.0, rclcpp::Time(accepted, RCL_ROS_TIME));
        clock.trace("invalid_stamp_after_jump");
    });
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, accepted);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
}

TEST(LocalizationNodeTest, ExternalPoseForwardClockJumpExpiresCorrection) {
    expect_external_clock_jump(2s, "ExternalPoseForwardClockJumpExpiresCorrection");
}

TEST(LocalizationNodeTest, ExternalPoseBackwardClockJumpRejectsFutureCorrection) {
    expect_external_clock_jump(-2s, "ExternalPoseBackwardClockJumpRejectsFutureCorrection");
}

std::vector<rclcpp::Parameter> with_min_source_points(const TempMapDir& map, int minimum) {
    auto overrides = map_overrides(map);
    overrides.emplace_back("min_source_points", minimum);
    return overrides;
}

/// L5 用例：`min_source_points` 必须在构造期就进健康状态机。
/// 父提交在 `health_` 构造之后才 declare 这两条参数，配置写进去也永远不生效，
/// 于是「点数不足」这条判据整条是死的。
TEST(LocalizationNodeTest, MinSourcePointsParameterTakesEffect) {
    TempMapDir map;
    NodeHarness harness(with_min_source_points(map, 200), 5ms);
    SteadyRosClock clock(harness, "MinSourcePointsParameterTakesEffect");

    // 250 点满足下限：正常进 OK。
    ASSERT_TRUE(drive_until_ok(harness, 5000ms, 250)) << "满足下限的点云没有进入 OK";

    // 降到 30 点（< min_source_points）：必须落 DEGRADED，且理由直指点数。
    harness.drive(800ms, 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_cloud(30);
        clock.trace("low_points_input");
    });

    const auto state = harness.last_state();
    std::printf("L5 回执: state=%u pose_valid=%d reason=%s\n", static_cast<unsigned>(state.state),
                state.pose_valid ? 1 : 0, state.reason.c_str());
    EXPECT_EQ(state.state, LocalizationState::STATE_DEGRADED);
    EXPECT_EQ(state.reason, "insufficient source points");
}

/// C1: a cloud arriving after the last odometry must wait for a bracketing sample.
TEST(LocalizationNodeTest, CloudWaitsForBracketingOdometry) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("odom_timeout_sec", 2.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness);
    harness.drive(300ms, 10ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    ASSERT_GT(harness.diagnostics().odom_processed, 0U);
    harness.drive(300ms, 20ms, [&](std::int64_t) { harness.publish_cloud(10); });
    EXPECT_EQ(harness.diagnostics().align_runs, 0U);
    harness.drive(300ms, 10ms, [&](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    EXPECT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs > 0; }, 500ms));
}

/// C1：连续 1:1 供样且最新云始终没有右样本，前一帧已经可以匹配。
/// 20 ms 输入节拍下用 21 ms 云戳偏移，避免测试结果依赖配准 timer 碰巧落在两个发布之间。
TEST(LocalizationNodeTest, ContinuousCloudPhaseDoesNotStarveAlignment) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness);
    ASSERT_TRUE(harness.wait_until([&] { return harness.state_count() > 5; }, 3000ms));
    const auto start = harness.spy().now() - rclcpp::Duration(0, 40000000);
    constexpr auto period = 20ms;
    constexpr auto phase = 21ms;
    std::int64_t index = 0;
    bool entered_ok = false;
    harness.drive(1800ms, period, [&](std::int64_t) {
        const auto stamp = start + rclcpp::Duration(period * index++);
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp + rclcpp::Duration(phase));
        entered_ok |= harness.last_state().state == LocalizationState::STATE_OK;
    });
    EXPECT_GT(harness.diagnostics().align_runs, 0U);
    EXPECT_TRUE(entered_ok) << "连续供云覆盖了此前仍可配对的点云";
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_OK);
}

/// D72：独立配准输出可在各次量测之间替换，不回传初值以免错误被抵消。
class RegistrationResultAligner : public Aligner {
  public:
    void set_result(const AlignResult& result) {
        std::lock_guard<std::mutex> lock(mutex_);
        result_ = result;
    }

    AlignResult align(const PointCloud&, const PointCloud&, const Eigen::Isometry3d&) override {
        std::lock_guard<std::mutex> lock(mutex_);
        return result_;
    }

  private:
    std::mutex mutex_;
    AlignResult result_;
};

// F6: exercise the live service, executor, state topic and TF broadcaster with
// one same-stamp input pair per step. ROS time advances only on demand.
class ExplicitRecoveryScenario {
  public:
    using Service = diesel_localization_ros::srv::Relocalize;

    ExplicitRecoveryScenario() : harness_(parameters(map_), 0ms, 4, false, make_aligner()) {
        odom_ = harness_.spy().create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
        cloud_ = harness_.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
            "/livox/lidar", rclcpp::SensorDataQoS());
        client_ = harness_.spy().create_client<Service>("/localization/relocalize");
        auto trace = trace_;
        tf_ = harness_.spy().create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf", 100, [trace](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(trace->mutex);
                for (const auto& transform : message->transforms) {
                    if (transform.header.frame_id == "map" && transform.child_frame_id == "odom") {
                        ++trace->count;
                        trace->last = transform;
                    }
                }
            });
    }

    void ready() {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return odom_->get_subscription_count() && cloud_->get_subscription_count() &&
                       tf_->get_publisher_count() && client_->service_is_ready();
            },
            1500ms));
        ASSERT_NO_FATAL_FAILURE(set_time(0));
        ASSERT_NO_FATAL_FAILURE(observe(0));
    }

    void set_time(int milliseconds) {
        const auto clock = harness_.node().get_clock();
        const auto target = stamp(milliseconds).nanoseconds();
        auto current = clock->now().nanoseconds();
        std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
        // F6 模拟同一时段内连续断流，而不是 C2 回放 seek。按原 100 ms 输入节拍推进
        // 受控时钟到同一个截止戳，确保超时仍由 F6 健康契约触发。
        constexpr std::int64_t kStepNs = 100'000'000;
        while (current > 0 && target - current > kStepNs) {
            current += kStepNs;
            ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), current), RCL_RET_OK);
        }
        ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), target), RCL_RET_OK);
    }

    void observe(int milliseconds) {
        const auto before = harness_.state_count();
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return harness_.state_count() >= before + 3 &&
                       harness_.last_state().stamp_ns == stamp(milliseconds).nanoseconds();
            },
            1500ms));
    }

    void push_odometry(int milliseconds, double x) {
        const auto before = harness_.diagnostics().odom_processed;
        odom_->publish(make_odom_msg("base_footprint", stamp(milliseconds), x, 0.0));
        ASSERT_TRUE(harness_.wait_until(
            [&] { return harness_.diagnostics().odom_processed > before; }, 1500ms));
    }

    void push_cloud(int milliseconds) {
        const auto before = harness_.obstacle_count();
        cloud_->publish(make_cloud_msg("base_footprint", stamp(milliseconds), 10));
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return harness_.obstacle_count() > before &&
                       harness_.last_obstacle_stamp_ns() == stamp(milliseconds).nanoseconds();
            },
            1500ms));
    }

    void frame(int milliseconds, double odom_x, double pose_x, bool good = true) {
        AlignResult result;
        result.transform.translation().x() = pose_x;
        result.converged = good;
        result.fitness = 1.0;
        result.inlier_ratio = 1.0;
        result.mean_residual_m = 0.01;
        aligner_->set_result(result);
        const auto before = harness_.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(set_time(milliseconds));
        ASSERT_NO_FATAL_FAILURE(push_odometry(milliseconds, odom_x));
        ASSERT_NO_FATAL_FAILURE(push_cloud(milliseconds));
        ASSERT_TRUE(harness_.wait_until([&] { return harness_.diagnostics().align_runs > before; },
                                        1500ms));
        ASSERT_NO_FATAL_FAILURE(observe(milliseconds));
        EXPECT_EQ(harness_.diagnostics().align_runs, before + 1);
    }

    void request(double x, std::uint8_t mode, bool accepted) {
        auto request = std::make_shared<Service::Request>();
        request->mode = mode;
        request->initial_pose.pose.position.x = x;
        request->initial_pose.pose.orientation.w = 1.0;
        auto future = client_->async_send_request(request);
        ASSERT_EQ(future.wait_for(1500ms), std::future_status::ready);
        auto response = future.get();
        EXPECT_EQ(response->accepted, accepted);
        EXPECT_FALSE(response->message.empty());
    }

    void check_untrusted(int milliseconds, std::uint8_t state, int warmup) {
        ASSERT_NO_FATAL_FAILURE(observe(milliseconds));
        const auto sample = harness_.last_state();
        const auto diagnostics = harness_.diagnostics();
        EXPECT_EQ(sample.state, state);
        EXPECT_FALSE(sample.pose_valid);
        EXPECT_DOUBLE_EQ(sample.confidence, 0.0);
        EXPECT_DOUBLE_EQ(sample.covariance[0], 1000.0);
        EXPECT_EQ(diagnostics.initialization_good_frames, warmup);
        // Drain already published messages, then prove that neither the broadcaster
        // count nor actual DDS deliveries grow over several TF timer periods.
        std::this_thread::sleep_for(100ms);
        const auto sent = harness_.diagnostics().tf_published;
        const auto received = tf_count();
        EXPECT_EQ(sent, diagnostics.tf_published);
        EXPECT_FALSE(harness_.wait_until(
            [&] { return harness_.diagnostics().tf_published != sent || tf_count() != received; },
            200ms));
        std::printf(
            "F6 t_ms=%d state=%u valid=%d warmup=%d sent=%llu received=%zu correction_ns=%" PRId64
            " reason=%s\n",
            milliseconds, static_cast<unsigned>(sample.state), sample.pose_valid ? 1 : 0,
            diagnostics.initialization_good_frames, static_cast<unsigned long long>(sent), received,
            diagnostics.accepted_correction.sample.stamp_ns, sample.reason.c_str());
    }

    void check_trusted(int milliseconds, double correction_x, double pose_x) {
        ASSERT_NO_FATAL_FAILURE(observe(milliseconds));
        const auto sample = harness_.last_state();
        EXPECT_EQ(sample.state, LocalizationState::STATE_OK);
        EXPECT_TRUE(sample.pose_valid);
        EXPECT_GT(sample.confidence, 0.0);
        EXPECT_NEAR(sample.x, pose_x, 1e-6);
        EXPECT_EQ(harness_.diagnostics().initialization_good_frames, 3);
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                std::lock_guard<std::mutex> lock(trace_->mutex);
                return trace_->count > 0 &&
                       rclcpp::Time(trace_->last.header.stamp) == stamp(milliseconds);
            },
            1500ms));
        std::lock_guard<std::mutex> lock(trace_->mutex);
        EXPECT_NEAR(trace_->last.transform.translation.x, correction_x, 1e-6);
        EXPECT_EQ(harness_.diagnostics().accepted_correction.sample.stamp_ns,
                  stamp(milliseconds).nanoseconds());
        std::printf("F6 t_ms=%d state=%u valid=1 warmup=3 received=%zu tf_x=%.3f tf_ns=%" PRId64
                    "\n",
                    milliseconds, static_cast<unsigned>(sample.state), trace_->count,
                    trace_->last.transform.translation.x, stamp(milliseconds).nanoseconds());
    }

    NodeHarness& harness() { return harness_; }

  private:
    struct TfTrace {
        std::mutex mutex;
        std::size_t count{0};
        geometry_msgs::msg::TransformStamped last;
    };

    std::size_t tf_count() {
        std::lock_guard<std::mutex> lock(trace_->mutex);
        return trace_->count;
    }

    static rclcpp::Time stamp(int milliseconds) {
        return rclcpp::Time(100000000000LL + static_cast<std::int64_t>(milliseconds) * 1000000LL,
                            RCL_ROS_TIME);
    }

    static std::vector<rclcpp::Parameter> parameters(const TempMapDir& map) {
        auto overrides = map_overrides(map);
        overrides.emplace_back("use_sim_time", true);
        overrides.emplace_back("pose_source", "lidar");
        overrides.emplace_back("warmup_frames", 3);
        return overrides;
    }

    std::unique_ptr<RegistrationResultAligner> make_aligner() {
        auto aligner = std::make_unique<RegistrationResultAligner>();
        aligner_ = aligner.get();
        return aligner;
    }

    TempMapDir map_;
    RegistrationResultAligner* aligner_{nullptr};
    NodeHarness harness_;
    std::shared_ptr<TfTrace> trace_{std::make_shared<TfTrace>()};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Client<Service>::SharedPtr client_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
};

TEST(LocalizationNodeTest, StartupLostRecoversWithoutServiceAfterConsecutiveGoodFrames) {
    ExplicitRecoveryScenario recovery;
    ASSERT_NO_FATAL_FAILURE(recovery.ready());
    ASSERT_NO_FATAL_FAILURE(recovery.set_time(1100));
    ASSERT_NO_FATAL_FAILURE(recovery.check_untrusted(1100, LocalizationState::STATE_LOST, 0));
    EXPECT_EQ(recovery.harness().diagnostics().tf_published, 0U);
    ASSERT_NO_FATAL_FAILURE(recovery.frame(1200, 0.0, 2.0));
    ASSERT_NO_FATAL_FAILURE(recovery.check_untrusted(1200, LocalizationState::STATE_LOST, 1));
    ASSERT_NO_FATAL_FAILURE(recovery.frame(1300, 0.0, 9.0, false));
    ASSERT_NO_FATAL_FAILURE(recovery.check_untrusted(1300, LocalizationState::STATE_LOST, 0));
    for (int i = 1; i <= 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(recovery.frame(1300 + 100 * i, 0.0, 2.0));
        if (i < 3) {
            ASSERT_NO_FATAL_FAILURE(
                recovery.check_untrusted(1300 + 100 * i, LocalizationState::STATE_LOST, i));
            EXPECT_EQ(recovery.harness().diagnostics().tf_published, 0U);
        }
    }
    ASSERT_NO_FATAL_FAILURE(recovery.check_trusted(1600, 2.0, 2.0));
}

TEST(LocalizationNodeTest, EstablishedLostRequiresServiceAndFreshWarmupBeforeTfResumes) {
    ExplicitRecoveryScenario recovery;
    ASSERT_NO_FATAL_FAILURE(recovery.ready());
    for (int i = 0; i < 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(recovery.frame(i * 100, 1.0, 3.0));
        EXPECT_EQ(recovery.harness().diagnostics().initialization_registration_detail,
                  "observability unassessed (analysis unavailable or disabled)");
    }
    ASSERT_NO_FATAL_FAILURE(recovery.check_trusted(200, 2.0, 3.0));
    const auto old_stamp = recovery.harness().diagnostics().accepted_correction.sample.stamp_ns;
    ASSERT_NO_FATAL_FAILURE(recovery.set_time(1300));
    ASSERT_NO_FATAL_FAILURE(recovery.check_untrusted(1300, LocalizationState::STATE_LOST, 3));
    const auto stopped = recovery.harness().diagnostics().tf_published;
    for (int i = 1; i <= 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(recovery.frame(1300 + i * 100, 1.0, 9.0));
        ASSERT_NO_FATAL_FAILURE(
            recovery.check_untrusted(1300 + i * 100, LocalizationState::STATE_LOST, 3));
        EXPECT_EQ(recovery.harness().diagnostics().accepted_correction.sample.stamp_ns, old_stamp);
        EXPECT_FALSE(recovery.harness().diagnostics().last_registration_accepted);
        EXPECT_EQ(recovery.harness().diagnostics().tf_published, stopped);
    }
    ASSERT_NO_FATAL_FAILURE(recovery.request(9.0, 255, false));
    ASSERT_NO_FATAL_FAILURE(recovery.check_untrusted(1600, LocalizationState::STATE_LOST, 3));
    ASSERT_NO_FATAL_FAILURE(recovery.set_time(1700));
    ASSERT_NO_FATAL_FAILURE(recovery.push_odometry(1700, 1.2));
    ASSERT_NO_FATAL_FAILURE(
        recovery.request(5.0, ExplicitRecoveryScenario::Service::Request::MODE_GEOMETRIC, true));
    ASSERT_NO_FATAL_FAILURE(
        recovery.check_untrusted(1700, LocalizationState::STATE_INITIALIZING, 0));
    EXPECT_EQ(recovery.harness().diagnostics().tf_published, stopped);
    EXPECT_DOUBLE_EQ(recovery.harness().last_state().x, 5.0);
    EXPECT_EQ(recovery.harness().diagnostics().accepted_correction.sample.stamp_ns, 0);
    EXPECT_FALSE(recovery.harness().diagnostics().last_registration_accepted);
    const auto before = recovery.harness().diagnostics().align_runs;
    ASSERT_NO_FATAL_FAILURE(recovery.push_cloud(1700));
    ASSERT_NO_FATAL_FAILURE(
        recovery.check_untrusted(1700, LocalizationState::STATE_INITIALIZING, 0));
    EXPECT_EQ(recovery.harness().diagnostics().align_runs, before);
    ASSERT_NO_FATAL_FAILURE(recovery.frame(1800, 1.4, 5.2));
    ASSERT_NO_FATAL_FAILURE(
        recovery.check_untrusted(1800, LocalizationState::STATE_INITIALIZING, 1));
    ASSERT_NO_FATAL_FAILURE(recovery.frame(1900, 1.4, 9.0, false));
    ASSERT_NO_FATAL_FAILURE(
        recovery.check_untrusted(1900, LocalizationState::STATE_INITIALIZING, 0));
    EXPECT_EQ(recovery.harness().diagnostics().tf_published, stopped);
    for (int i = 1; i <= 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(recovery.frame(1900 + i * 100, 1.4 + 0.2 * i, 5.2 + 0.2 * i));
        if (i < 3) {
            ASSERT_NO_FATAL_FAILURE(
                recovery.check_untrusted(1900 + i * 100, LocalizationState::STATE_INITIALIZING, i));
            EXPECT_EQ(recovery.harness().diagnostics().tf_published, stopped);
        }
    }
    ASSERT_NO_FATAL_FAILURE(recovery.check_trusted(2200, 3.8, 5.8));
    EXPECT_GT(recovery.harness().diagnostics().tf_published, stopped);
}

TEST(LocalizationNodeTest, RegistrationRejectsBadUpdateAndAcceptsDegraded) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "lidar");
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 2.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* controlled = aligner.get();
    AlignResult result;
    result.converged = true;
    result.fitness = 1.0;
    result.inlier_ratio = 1.0;
    result.mean_residual_m = 0.01;
    controlled->set_result(result);
    NodeHarness harness(overrides, 0ms, 0, false, std::move(aligner));
    SteadyRosClock clock(harness);
    harness.drive(500ms, 20ms, [&](std::int64_t) {
        const auto stamp = harness.spy().now();
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    ASSERT_TRUE(harness.wait_until(
        [&] {
            geometry_msgs::msg::TransformStamped tf;
            return harness.last_state().state == LocalizationState::STATE_OK &&
                   harness.lookup_map_to_odom(&tf) &&
                   rclcpp::Time(tf.header.stamp).nanoseconds() == harness.last_cloud_stamp_ns();
        },
        500ms));
    const auto good_stamp = harness.last_cloud_stamp_ns();

    result.converged = false;
    result.transform.translation().x() = 0.4;
    controlled->set_result(result);
    auto stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(10, stamp);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_DEGRADED; }, 500ms));
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_DOUBLE_EQ(harness.last_state().x, 0.0);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[0], 1000.0);
    geometry_msgs::msg::TransformStamped tf;
    ASSERT_TRUE(harness.lookup_map_to_odom(&tf));
    EXPECT_EQ(rclcpp::Time(tf.header.stamp).nanoseconds(), good_stamp);

    // 恰好在 README 默认降级阈值上，仍是可接纳量测。
    result.converged = true;
    result.inlier_ratio = 0.35;
    result.mean_residual_m = 0.30;
    controlled->set_result(result);
    stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(10, stamp);
    ASSERT_TRUE(
        harness.wait_until([&] { return std::abs(harness.last_state().x - 0.4) < 1e-6; }, 500ms));
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().covariance[0], 0.30 * 0.30 / 0.35, 1e-6);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.lookup_map_to_odom(&tf) &&
                   rclcpp::Time(tf.header.stamp).nanoseconds() == stamp.nanoseconds();
        },
        500ms));
}

/// E4：拒绝不能让已接纳校正的质量/来源与仍在发布的 TF 失去对应关系。
TEST(LocalizationNodeTest, RejectedRegistrationPreservesAcceptedCorrectionMetadata) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "lidar");
    overrides.emplace_back("warmup_frames", 1);
    overrides.emplace_back("odom_timeout_sec", 2.0);
    overrides.emplace_back("lidar_timeout_sec", 2.0);
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* controlled = aligner.get();
    AlignResult good;
    good.converged = true;
    good.fitness = 0.8;
    good.inlier_ratio = 0.9;
    good.mean_residual_m = 0.06;
    good.transform.translation().x() = 0.25;
    controlled->set_result(good);
    NodeHarness harness(overrides, 0ms, 0, false, std::move(aligner));
    SteadyRosClock clock(harness);
    harness.drive(500ms, 20ms, [&](std::int64_t) {
        const auto stamp = harness.spy().now();
        harness.publish_odom_at(0.0, 0.0, stamp);
        harness.publish_cloud_at(10, stamp);
    });
    geometry_msgs::msg::TransformStamped tf;
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.last_state().state == LocalizationState::STATE_OK &&
                   harness.lookup_map_to_odom(&tf) &&
                   rclcpp::Time(tf.header.stamp).nanoseconds() == harness.last_cloud_stamp_ns();
        },
        500ms));
    const auto first = harness.diagnostics().accepted_correction;
    ASSERT_EQ(first.source, diesel::localization::PoseSource::kSentryLidar);
    ASSERT_EQ(first.sample.stamp_ns, harness.last_cloud_stamp_ns());
    EXPECT_DOUBLE_EQ(first.sample.mean_residual_m, good.mean_residual_m);
    EXPECT_DOUBLE_EQ(first.sample.inlier_ratio, good.inlier_ratio);
    EXPECT_DOUBLE_EQ(first.sample.fitness, good.fitness);
    EXPECT_NEAR(tf.transform.translation.x, 0.25, 1e-6);

    auto zero = good;
    zero.inlier_ratio = 0.0;
    zero.mean_residual_m = 0.45;
    zero.transform.translation().x() = 9.0;
    controlled->set_result(zero);
    auto stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(10, stamp);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.last_state().state == LocalizationState::STATE_DEGRADED &&
                   !harness.diagnostics().last_registration_accepted;
        },
        500ms));
    const auto retained = harness.diagnostics().accepted_correction;
    EXPECT_EQ(retained.source, first.source);
    EXPECT_EQ(retained.sample.stamp_ns, first.sample.stamp_ns);
    EXPECT_TRUE(retained.sample.valid);
    EXPECT_DOUBLE_EQ(retained.sample.mean_residual_m, first.sample.mean_residual_m);
    EXPECT_DOUBLE_EQ(retained.sample.inlier_ratio, first.sample.inlier_ratio);
    EXPECT_DOUBLE_EQ(retained.sample.fitness, first.sample.fitness);
    EXPECT_EQ(retained.observable, first.observable);
    EXPECT_EQ(retained.unobservable_fraction, first.unobservable_fraction);
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, 0.0);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[0], 1000.0);
    ASSERT_TRUE(harness.lookup_map_to_odom(&tf));
    EXPECT_EQ(rclcpp::Time(tf.header.stamp).nanoseconds(), first.sample.stamp_ns);
    EXPECT_NEAR(tf.transform.translation.x, 0.25, 1e-6);

    good.transform.translation().x() = 0.70;
    good.mean_residual_m = 0.12;
    good.inlier_ratio = 0.65;
    good.fitness = 0.5;
    controlled->set_result(good);
    stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(10, stamp);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return std::abs(harness.last_state().x - 0.70) < 1e-6 &&
                   harness.lookup_map_to_odom(&tf) &&
                   rclcpp::Time(tf.header.stamp).nanoseconds() == stamp.nanoseconds();
        },
        500ms));
    const auto latest = harness.diagnostics();
    EXPECT_TRUE(latest.last_registration_accepted);
    EXPECT_EQ(latest.accepted_correction.source, first.source);
    EXPECT_EQ(latest.accepted_correction.sample.stamp_ns, stamp.nanoseconds());
    EXPECT_DOUBLE_EQ(latest.accepted_correction.sample.mean_residual_m, good.mean_residual_m);
    EXPECT_DOUBLE_EQ(latest.accepted_correction.sample.inlier_ratio, good.inlier_ratio);
    EXPECT_DOUBLE_EQ(latest.accepted_correction.sample.fitness, good.fitness);
    EXPECT_NEAR(tf.transform.translation.x, 0.70, 1e-6);
    EXPECT_NEAR(harness.last_state().covariance[0], 0.12 * 0.12 / 0.65, 1e-6);
}

/// L9 用例：1 m/s 匀速直线时 `map → odom` 必须是一条水平线。
/// 父提交在配准结束（此处 200 ms 后）才读 odom_to_base_，于是每一次配准都把 v·Δ
/// 记进 `map → odom`，40 次配准能漂出几米；本提交锁内快照后应当保持在毫米级。
TEST(LocalizationNodeTest, MapToOdomJitterUnderConstantVelocity) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 200ms);

    std::vector<double> map_to_odom_x;
    std::size_t cloud_frames = 0;
    harness.drive(std::chrono::milliseconds(8000), 20ms,
                  [&harness, &map_to_odom_x, &cloud_frames](std::int64_t elapsed_ms) {
                      // 1 m/s 匀速：odom → base 的 x 直接等于经过的秒数。
                      harness.publish_odom(0.001 * static_cast<double>(elapsed_ms), 0.0);
                      if (elapsed_ms % 100 < 20) {
                          harness.publish_cloud(10);
                          ++cloud_frames;
                      }
                      geometry_msgs::msg::TransformStamped transform;
                      if (harness.lookup_map_to_odom(&transform)) {
                          map_to_odom_x.push_back(transform.transform.translation.x);
                      }
                  });
    // 采样结束后再等一个配准周期：周期末那一轮配准仍可能正在跑，此刻读 align_runs
    // 会把「本次运行真的配了几次」少算一次（复现过：引擎按 38 次通过，样本数按 37 打印）。
    std::this_thread::sleep_for(kAlignPeriod);
    const auto registrations = harness.diagnostics().align_runs;

    ASSERT_GE(map_to_odom_x.size(), 20U) << "没有采到足够多的 map → odom 样本";
    const auto bounds = std::minmax_element(map_to_odom_x.begin(), map_to_odom_x.end());
    const double spread = *bounds.second - *bounds.first;
    std::printf("L9 回执: samples=%zu align_runs=%llu cloud_frames=%zu map_to_odom x=[%.4f, %.4f] "
                "极差=%.4fm\n",
                map_to_odom_x.size(), static_cast<unsigned long long>(registrations), cloud_frames,
                *bounds.first, *bounds.second, spread);
    // 失败要能自己解释：实际几次、上限几次、门槛几次、以及该怀疑什么。
    // 文案按本项目格式（`ColumnLimit` 宽 + 中文按显示宽度对齐）手排，故下方 clang-format
    // off/on 只护住这一段：它会被 format 按字面宽度重排，而中文占两列。
    // clang-format off
    const auto samples = [&registrations, cloud_frames](std::size_t minimum) {
        return "配准次数少，样本不足以下结论：实测 " + std::to_string(registrations) + " 次；上限 " +
               std::to_string(kRegistrationCeiling) + " 次（8 s 墙钟 ÷ 200 ms 配准周期），门槛 " +
               std::to_string(minimum) + " 次（实测 38 次的 40%）。本次发出 " +
               std::to_string(cloud_frames) + " 帧点云，差值就是没配完的次数：机器太慢或点云节奏变了，" +
               "不是算法坏——先确认这台机器上有没有别的重活在抢 CPU，再回来看极差。";
    };
    // clang-format on
    EXPECT_GE(registrations, 15U) << samples(15);
    EXPECT_LT(spread, 0.005) << "map → odom 在匀速直行时被配准时刻差拉出了漂移";
}

/// 走廊地图：沿 x 每 2 m 交替一段侧墙（y=0 的 x-z 面）与一段地面（z=0 的 x-y 面），
/// 每段横向铺开 ±1 m，x 从 0 铺到 60 m。
///
/// 为什么不能用 `TempMapDir()` 的默认地图：那是 3 个共线点，法向覆盖 0%、
/// 信息矩阵全零，可观性报 6/6 不可观——那不是「走廊退化」，是「没有几何」，
/// 与生产场景无关（实测：健康状态机因此永远进不了 OK，一帧 TF 都发不出来）。
///
/// 为什么要交替而不是一面墙加一块地面：harness 的合成点云是**沿 x 的一条直线**
/// （`make_cloud_msg` 里 y=z=0），单一平面只能提供 2 个可观自由度
/// （法向平移 + 绕法向以外一轴的旋转），4/6 不可观仍然过不了 sentry 的 3。
/// 而把墙与地面叠在同一条直线上，直线就落在两面的交线上，交线点的法向估计不成立
/// （实测 `点面约束=0`）。交替分段让直线在每一段都落在该面的**内部**，
/// 法向沿 x 交替取 ±y / ±z，于是可观方向凑到 4 个、不可观剩 {沿走廊平移, 绕 x 旋转}。
/// 沿走廊平移不可观正是 D62 两个缺陷的现场几何。
///
/// 为什么铺 60 m（`xi <= 240` × 0.25 m/点）：用例要在 8 s 行程的前、中、末都送整帧点云，
/// 跨度 20 m 的一帧在前端不动时可以覆盖 x ≤ 19.5 m，而行程走到末端时最后几帧的 x 已
/// 接近 16 m、覆盖到 35.5 m；留出这段余量，点云才不会在行程后半段被地图边界截断，
/// 让「配准失败」冒充「投影拦住了前进」。2 m 交替段长则是让 ±1 m 的横向展开仍在段内，
/// 直线不落到段边界上。
inline diesel::localization_map::PointCloud make_corridor_cloud() {
    diesel::localization_map::PointCloud cloud;
    for (int xi = 0; xi <= 240; ++xi) {
        const float x = 0.25F * static_cast<float>(xi);
        const bool wall = (static_cast<int>(x / 2.0F) % 2) == 0;
        for (int ti = -4; ti <= 4; ++ti) {
            const float t = 0.25F * static_cast<float>(ti);
            cloud.points.emplace_back(x, wall ? 0.0F : t, wall ? t : 0.0F);
        }
    }
    return cloud;
}

/// 把同一份几何写成 PCD 文本喂给节点。前置条件校验直接用 `make_corridor_cloud()`，
/// 两边共用一个来源，避免「测的几何」与「跑的几何」悄悄分叉。
inline std::string make_corridor_pcd() {
    const auto cloud = make_corridor_cloud();
    std::string text = "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " +
                       std::to_string(cloud.size()) + "\nHEIGHT 1\nPOINTS " +
                       std::to_string(cloud.size()) + "\nDATA ascii\n";
    for (const auto& point : cloud.points) {
        text += std::to_string(point.x()) + " " + std::to_string(point.y()) + " " +
                std::to_string(point.z()) + "\n";
    }
    return text;
}

/// D63 用例（被测配置对齐生产）：按 sentry 生产口径**开启**可观性投影后，匀速直行时
/// 位姿必须真的前进。
///
/// 这条用例原本只证明「生产是非默认值」——值是不是被节点按生产口径用上了，它不管。
/// 审计 L5 指出这正是漏洞：测试里 `kProductionRatioThreshold = 0.05` 是抄件，
/// `sentry.yaml:40` 改成 0.07、甚至改回 0.0，用例照样绿。D64 因此规定
/// 「测试值必须与生产值同源」：本用例经 CMake 注入的 `DIESEL_LOCALIZATION_SENTRY_YAML`
/// 直读 sentry.yaml，并把读到的两个值原样灌给节点，节点与判据用的是同一份口径。
///
/// 判据双向（方法论 G2）：位移同时设下限与上限——下限拦「冻结」（D62 的 P0-0），
/// 上限拦「发散」（投影把不可观方向的退化解当成修正量灌进来）。
/// 只测「越小越好」的抖动量是不够的：位姿不动时抖动也小。
///
/// 关于健康状态：本夹具实测 4/6 方向不可观（`tx ty tz rx`），超过 sentry 的
/// `max_unobservable_dofs: 3`，所以状态机停在 INITIALIZING、不发 TF。这是**夹具的
/// 几何性质**，不是被测缺陷。因此本用例读的是状态消息里的 `pose`——`publish_state()`
/// 无条件按 `map_to_odom_ * odom_to_base_` 计算它，与健康状态无关。
TEST(LocalizationNodeTest, ProductionObservabilityKeepsPoseAdvancing) {
    // 速度取得偏快有讲究：父提交每帧吃掉的是固定**比例**，行程越长绝对误差越大。
    // 1 m/s 时父提交只丢 1.0 m，配准帧数掉到 15 就恰好蒙混过关；2 m/s 时丢 2.1 m，
    // 远低于 0.5 m 的容差，判据才不会被机器快慢左右。2 m/s × 8 s = 16 m。
    constexpr double kSpeedMps = 2.0;
    constexpr double kDurationSec = 8.0;
    constexpr double kTravelM = kSpeedMps * kDurationSec;

    // 采样子步 20 ms、点云每 100 ms 一帧：与生产节点 10 Hz 的点云节奏一致。
    // 0.5 m：留给首帧预热与采样对齐；冻结/被吃掉时父提交丢的是米级。
    constexpr double kAdvanceToleranceM = 0.5;
    constexpr int kCloudPoints = 40;
    // 生产值必须从 sentry.yaml 实物读（decision.md D64）：抄进测试的常量会随 yaml 漂移，
    // 用例测到的就是抄件，而不是节点真正在用的口径。一次读两项，任一失败都带着完整原因报出来。
    std::string config_error;
    std::string threshold_text;
    std::string max_dofs_text;
    const bool loaded =
        production_value_or_fail("observability_ratio_threshold", &threshold_text, &config_error) &&
        production_value_or_fail("max_unobservable_dofs", &max_dofs_text, &config_error);
    ASSERT_TRUE(loaded) << config_error;
    // 先落到具体类型：后面的 analyze_observability 与节点参数都吃强类型，
    // 让解析失败发生在断言处，而不是在更深的调用里以「值不对」的形式出现。
    double production_ratio_threshold = 0.0;
    int production_max_unobservable_dofs = 0;
    ASSERT_TRUE(to_double_parameter("observability_ratio_threshold", threshold_text,
                                    &production_ratio_threshold, &config_error))
        << config_error;
    ASSERT_TRUE(to_int_parameter("max_unobservable_dofs", max_dofs_text,
                                 &production_max_unobservable_dofs, &config_error))
        << config_error;

    // 夹具自检：读到的值必须与直接解析 yaml 原文一致，否则夹具缓存/硬编码了，
    // 生产 yaml 再改本用例也不会跟着变。
    {
        std::ifstream file(sentry_yaml_path());
        ASSERT_TRUE(file.is_open())
            << "「" << sentry_yaml_path() << "」打不开（CMake 注入路径失效）";
        std::ostringstream buffer;
        buffer << file.rdbuf();
        const auto direct_values = parse_ros_parameters_section(buffer.str());
        ASSERT_EQ(direct_values.count("observability_ratio_threshold"), 1U);
        ASSERT_EQ(direct_values.count("max_unobservable_dofs"), 1U);
        EXPECT_EQ(direct_values.at("observability_ratio_threshold"), threshold_text)
            << "夹具读到的值与直接解析 yaml 原文不一致（夹具缓存/硬编码？）";
        EXPECT_EQ(direct_values.at("max_unobservable_dofs"), max_dofs_text)
            << "夹具读到的值与直接解析 yaml 原文不一致（夹具缓存/硬编码？）";
    }

    // 生产值若等于代码默认值，本用例会假绿（审计 L5）：阈值默认 0.0 等于关闭投影，
    // dofs 默认 6 等于「六个方向全不可观也算可观」。这两条把 yaml 退回关闭态挡住。
    constexpr double kCodeDefaultRatioThreshold = 0.0;
    constexpr int kCodeDefaultMaxUnobservableDofs = 6;
    EXPECT_GT(production_ratio_threshold, kCodeDefaultRatioThreshold)
        << "sentry.yaml 的 observability_ratio_threshold 等于代码默认值，" << sentry_yaml_path()
        << " 的生产口径已退回「投影关闭」，本用例会假绿";
    EXPECT_LT(production_max_unobservable_dofs, kCodeDefaultMaxUnobservableDofs)
        << "sentry.yaml 的 max_unobservable_dofs 等于代码默认值（6 = 全部自由度），"
        << sentry_yaml_path() << " 的健康判据已退回「关闭」，本用例会假绿";

    TempMapDir map(make_corridor_pcd());
    auto overrides = map_overrides(map);
    // 把读到的生产值原样灌给节点：被测节点与判据用的是同一份口径。
    overrides.emplace_back("observability_ratio_threshold", production_ratio_threshold);
    overrides.emplace_back("max_unobservable_dofs",
                           static_cast<std::int64_t>(production_max_unobservable_dofs));
    NodeHarness harness(overrides, 200ms);

    std::vector<double> map_to_base_x;
    std::size_t cloud_frames = 0;
    harness.drive(std::chrono::milliseconds(8000), 20ms,
                  [&harness, &map_to_base_x, &cloud_frames](std::int64_t elapsed_ms) {
                      harness.publish_odom(0.001 * kSpeedMps * static_cast<double>(elapsed_ms),
                                           0.0);
                      if (elapsed_ms % 100 < 20) {
                          // 40 点跨 19.5 m，横跨约 10 个交替段：两种法向都稳定采到。
                          // 10 点只跨 4.5 m，实测某些时刻整帧落在段边界附近，
                          // 有效法向只剩一种，点面约束掉到 7~8 条。
                          harness.publish_cloud(kCloudPoints);
                          ++cloud_frames;
                      }
                      const auto state = harness.last_state();
                      if (state.stamp_ns != 0) {
                          map_to_base_x.push_back(state.x);
                      }
                  });
    // 与 L9 同理：采样结束时周期末那一轮配准可能还没收尾，等一个配准周期再读，
    // 样本数才是本次运行真实配了几次，而不是少算一次。
    std::this_thread::sleep_for(kAlignPeriod);
    const auto registrations = harness.diagnostics().align_runs;

    ASSERT_GE(map_to_base_x.size(), 20U) << "没有采到足够多的位姿样本";
    // 位移取首末样本之差：判据是「有没有跟着走」，不是「每帧都准」。
    const double advance = map_to_base_x.back() - map_to_base_x.front();

    // 前置条件：**独立于被测节点**再算一遍可观性，用同一份生产阈值，
    // 测到的是「这份几何在生产口径下把沿运动方向的平移判成不可观」。
    // 而不是「节点恰好没冻结」。没有这一条，阈值被误改回 0.0 时本用例会
    // 「因为根本没有投影所以完美跟随」而假绿——那正是 D62 之前的盲区。
    // 索引/法向参数与节点建图时一致（localization_node.cpp 的 load_map）：
    // 体素 0.1 m、法向邻域取体素的 2 倍、最少 6 个邻点、对应距离 0.5 m。
    const auto map_cloud = diesel::localization_map::voxel_downsample(make_corridor_cloud(), 0.1);
    const diesel::localization_map::PointCloudIndex index(map_cloud, 0.5);
    const diesel::localization_map::NormalCache normals(map_cloud, 0.2, 6);
    diesel::localization_map::PointCloud source;
    for (int point = 0; point < kCloudPoints; ++point) {
        source.points.emplace_back(0.5F * static_cast<float>(point), 0.0F, 0.0F);
    }
    Eigen::Isometry3d midway = Eigen::Isometry3d::Identity();
    midway.translation() = Eigen::Vector3d(0.5 * kTravelM, 0.0, 0.0);
    // 力臂取 map→odom 的原点：本用例里配准完美，map→odom 始终是恒等变换。
    const Eigen::Vector3d lever = Eigen::Vector3d::Zero();
    const auto report = diesel::localization_map::analyze_observability(
        source, midway, index, normals, 0.5, production_ratio_threshold, &lever);
    // observable[i] 对应第 i 个**特征方向**（升序），不是第 i 个自由度；
    // 因此把「沿 x 平移」这个自由度投到可观子空间上，看它还剩多少。
    double observable_share = 0.0;
    for (std::size_t direction = 0; direction < diesel::localization_map::kDofCount; ++direction) {
        if (report.observable[direction]) {
            const double component = report.eigenvectors.col(direction)[0];
            observable_share += component * component;
        }
    }
    // 回执带上 align_runs 与 cloud_frames 两个数：差值就是本次运行没配完的帧数。
    std::printf("D63 回执: samples=%zu align_runs=%llu cloud_frames=%zu map_to_base 位移=%.4fm "
                "(真实 %.4fm) 不可观=%d/6 点面约束=%zu 沿运动方向的可观占比=%.4f 生产口径[%s] "
                "threshold=%s max_unobservable_dofs=%s\n",
                map_to_base_x.size(), static_cast<unsigned long long>(registrations), cloud_frames,
                advance, kTravelM, report.unobservable_count, report.inlier_count, observable_share,
                sentry_yaml_path().c_str(), threshold_text.c_str(), max_dofs_text.c_str());

    EXPECT_GE(registrations, 15U)
        << "配准次数少，样本不足以下结论：实测 " << registrations << " 次；上限 "
        << kRegistrationCeiling
        << " 次（8 s 墙钟 ÷ 200 ms 配准周期），门槛 15 次（实测 38 次的 40%）。本次发出 "
        << cloud_frames
        << " 帧点云，差值就是没配完的次数：机器太慢或点云节奏变了，不是算法坏——"
           "先确认这台机器上有没有别的重活在抢 CPU，再回来看位移与不可观方向。";
    EXPECT_GE(report.unobservable_count, 1) << "夹具没有构造出任何不可观方向";
    // 注意：上面两条是**前置条件**而不是断言被测行为。它们红说明夹具或阈值失效，
    // 不说明节点的可观性投影坏了——排查时先看回执里的 生产口径[...] 段；
    // 条数不够时看 align_runs 与 cloud_frames 的差、再看 位移 是否已接近真实行程：
    // 机器慢或点云节奏变了会让样本变少，此时本用例的任何结论都不成立。
    // 与生产阈值同量级：沿运动方向若大部分可观，投影就不会拦它，
    // 本用例也就测不到 D62 的失效。
    EXPECT_LT(observable_share, production_ratio_threshold)
        << "沿运动方向竟然可观：夹具几何变了，本用例测不到投影分支";
    // 双向判据：小于下界说明里程计被投影吃掉，大于上界说明不可观方向的
    // 退化解被当成修正量灌了进来。两者都是 D62 想抓的失效，方向相反。
    EXPECT_GT(advance, kTravelM - kAdvanceToleranceM)
        << "可观性投影把里程计的前进一并删掉了，位姿没有跟着机器人走（D62 的 P0-0）";
    EXPECT_LT(advance, kTravelM + kAdvanceToleranceM)
        << "位姿前进量超过真实行程：不可观方向的退化解被当成修正量灌了进来";
}

/// L6 用例（TF 时间戳）：`map → odom` 只在配准成功那一刻变化，所以它的 header.stamp
/// 必须是「被消费点云的时刻」，不是发布时刻。父提交写 `now()`，于是 20 Hz 的 TF 流
/// 每个样本都指着当前时刻，而位姿其实来自最多 200 ms 前的点云。
TEST(LocalizationNodeTest, TransformIsStampedWithTheConsumedCloudTime) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 20ms);
    SteadyRosClock clock(harness, "TransformIsStampedWithTheConsumedCloudTime");
    ASSERT_TRUE(drive_until_ok(harness, std::chrono::milliseconds(6000))) << "预热没进 OK";

    std::vector<std::int64_t> cloud_stamps;
    std::vector<std::int64_t> tf_stamps;
    auto next_cloud = std::chrono::steady_clock::now();
    harness.drive(std::chrono::milliseconds(3000), 20ms, [&](std::int64_t) {
        if (publish_alignment_test_inputs(harness, next_cloud)) {
            cloud_stamps.push_back(harness.last_cloud_stamp_ns());
        }
        clock.trace("input");
        geometry_msgs::msg::TransformStamped transform;
        if (harness.lookup_map_to_odom(&transform)) {
            tf_stamps.push_back(rclcpp::Time(transform.header.stamp).nanoseconds());
        }
    });

    ASSERT_FALSE(tf_stamps.empty()) << "3 s 内一次 map → odom 都没发";
    ASSERT_FALSE(cloud_stamps.empty()) << "3 s 内一帧点云都没发";
    std::sort(tf_stamps.begin(), tf_stamps.end());
    ASSERT_GE(std::unique(tf_stamps.begin(), tf_stamps.end()) - tf_stamps.begin(), 5)
        << "TF 时间戳几乎没有变化，说明配准没在跑";

    // 每个 TF 时间戳都必须能对上某一帧点云的时刻；对不上就说明它用的是发布时刻。
    std::sort(cloud_stamps.begin(), cloud_stamps.end());
    // 采样开始前那次配准留下的戳（上一帧点云早已不在本次记录里）不属于本窗口，
    // 只从第一帧记录点云起算。
    tf_stamps.erase(std::remove_if(tf_stamps.begin(), tf_stamps.end(),
                                   [&cloud_stamps](std::int64_t stamp) {
                                       return stamp < cloud_stamps.front();
                                   }),
                    tf_stamps.end());
    const std::size_t in_window = tf_stamps.size();
    std::int64_t worst_gap_ns = 0;
    for (const std::int64_t stamp : tf_stamps) {
        const auto it = std::lower_bound(cloud_stamps.begin(), cloud_stamps.end(), stamp);
        std::int64_t gap = std::numeric_limits<std::int64_t>::max();
        if (it != cloud_stamps.end()) {
            gap = *it - stamp;
        }
        if (it != cloud_stamps.begin()) {
            gap = std::min(gap, stamp - *(it - 1));
        }
        worst_gap_ns = std::max(worst_gap_ns, gap);
    }
    ASSERT_GT(in_window, 0U) << "采样窗口里一个 TF 样本都没有";
    std::printf("L6 回执(TF 戳): samples=%zu 不同戳=%zu TF 与最近点云戳最大偏差=%.3fms\n",
                in_window,
                static_cast<std::size_t>(std::unique(tf_stamps.begin(), tf_stamps.end()) -
                                         tf_stamps.begin()),
                1e-6 * static_cast<double>(worst_gap_ns));
    EXPECT_LT(1e-6 * static_cast<double>(worst_gap_ns), 2.0)
        << "TF 时间戳对不上任何一帧被消费的点云：它用的是发布时刻";
}

/// L6 用例（丢帧）：配准要 200 ms，期间到达的点云必须留给下一轮，而不是在配准结束时
/// 被当成「已消费」丢掉。父提交在放锁之后才无条件清 `has_cloud_`，于是这一帧消失。
/// 帧的身份用点数表示（配准替身记下每次收到的源点数），这样才分得清「它被配了」还是
/// 「配的还是上一帧」。
TEST(LocalizationNodeTest, CloudArrivingDuringAlignmentIsNotDropped) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 200ms);
    SteadyRosClock clock(harness, "CloudArrivingDuringAlignmentIsNotDropped");
    ASSERT_TRUE(drive_until_ok(harness, std::chrono::milliseconds(8000))) << "预热没进 OK";

    // 先发送有同戳里程计的新云。预热尾帧可能比最后一帧里程计晚，不能把它当成
    // 下一次已配对的输入。配准替身在进入这次 200 ms 配准时记下点数。
    constexpr std::size_t kAlignmentProbePoints = 19;
    harness.align_log()->clear();
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.spy().now().nanoseconds() > harness.last_cloud_stamp_ns(); }, 100ms));
    const auto stamp = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, stamp);
    harness.publish_cloud_at(kAlignmentProbePoints, stamp);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto sizes = harness.align_log()->source_sizes();
            return std::find(sizes.begin(), sizes.end(), kAlignmentProbePoints) != sizes.end();
        },
        2000ms))
        << "准备中的同戳点云没有进入配准";
    harness.publish_cloud(77);
    clock.trace("special_cloud_sent");
    const auto consumed_before = harness.diagnostics().align_runs;
    harness.drive(std::chrono::milliseconds(600), 5ms,
                  [&harness](std::int64_t) { harness.publish_odom(0.0, 0.0); });
    const auto consumed_after = harness.diagnostics().align_runs;
    clock.trace("after_alignment");

    const auto sizes = harness.align_log()->source_sizes();
    const bool special_frame_aligned = std::find(sizes.begin(), sizes.end(), 77) != sizes.end();
    std::printf("L6 回执(丢帧): 配准期间到达 1 帧(77 点) → 600ms 内配准 %llu 次，"
                "其中源帧点数={",
                static_cast<unsigned long long>(consumed_after - consumed_before));
    for (const auto size : sizes) {
        std::printf("%zu,", size);
    }
    std::printf("} 该帧是否被消费=%s\n", special_frame_aligned ? "是" : "否");
    EXPECT_TRUE(special_frame_aligned)
        << "配准期间到达的那一帧被丢掉了：之后 600 ms 的配准用的还是上一帧";
}

/// L7：状态消息里的协方差必须如实反映配准质量，而不是整块 0（审计 L7）。
///
/// 父提交 `to_msg_state()` 里写的是 `message.pose.covariance.fill(0.0)`。在
/// `PoseWithCovariance` 的语义里 0 方差意味着「这个位姿绝对准确」——任何按协方差加权的
/// 下游（导航的 EKF、融合节点）都会把配准结果当成无限可信的观测，同时「其实不知道」这件事
/// 被彻底藏起来：下游既无法据此降权，也没有任何字段看得出这件事。
TEST(LocalizationNodeTest, StateCovarianceReflectsRegistrationQuality) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);

    // 还没有任何一帧配准（INITIALIZING）：只能声明「不知道有多好」。
    ASSERT_TRUE(harness.wait_until([&harness]() { return harness.state_count() > 2; },
                                   std::chrono::milliseconds(3000)))
        << "节点没有发布状态";
    const auto initial = harness.last_state();
    std::printf("L7 回执(INITIALIZING): state=%u cov[x]=%.3f cov[yaw]=%.3f\n", initial.state,
                initial.covariance[0], initial.covariance[3 * 7]);
    for (std::size_t dof = 0; dof < 6; ++dof) {
        EXPECT_DOUBLE_EQ(initial.covariance[dof * 7], 1000.0) << "dof=" << dof;
    }

    ASSERT_TRUE(drive_until_ok(harness, std::chrono::milliseconds(5000))) << "雷达链路没有进入 OK";
    const auto ok = harness.last_state();
    // 配准替身给的是残差 0 / 内点率 1：σ 落到 1 cm 下限，方差 1e-4 —— 既不是 0，
    // 也不是「无信息」的 1e3。
    const double expected = 0.01 * 0.01;
    std::printf("L7 回执(OK): state=%u cov[x]=%.6f cov[yaw]=%.6f cov[xy]=%.6f\n", ok.state,
                ok.covariance[0], ok.covariance[3 * 7], ok.covariance[1]);
    EXPECT_NEAR(ok.covariance[0], expected, 1e-9);
    EXPECT_NEAR(ok.covariance[3 * 7], expected, 1e-9);
    EXPECT_DOUBLE_EQ(ok.covariance[1], 0.0) << "非对角项凭空表示了两个方向的相关性";
}

/// L7 第二面：外部位姿源没有可测的配准质量，协方差必须退回「不知道有多好」，
/// 而不是沿用上一帧雷达配准的数值——那会让外部位姿看起来和雷达一样准（D38 同一条口径）。
TEST(LocalizationNodeTest, ExternalSourceCovarianceDoesNotReuseLidarQuality) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "ExternalSourceCovarianceDoesNotReuseLidarQuality");
    ASSERT_TRUE(drive_until_ok(harness, std::chrono::milliseconds(5000))) << "雷达链路没有进入 OK";

    harness.drive(std::chrono::milliseconds(800), 20ms, [&harness, &clock](std::int64_t) {
        harness.publish_odom(0.0, 0.0);
        harness.publish_external_pose(5.0, 0.0);
        clock.trace("input");
    });

    clock.trace("observed");
    const auto state = harness.last_state();
    std::printf("L7 回执(外部位姿): source=%u cov[x]=%.3f\n", state.source, state.covariance[0]);
    ASSERT_EQ(state.source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    EXPECT_DOUBLE_EQ(state.covariance[0], 1000.0);
}

TEST(LocalizationNodeTest, A6InvalidCloudsPreserveAcceptedFrameAndDoNotWarmUp) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "A6InvalidClouds");
    auto cloud_pub = harness.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar", rclcpp::SensorDataQoS());
    ASSERT_TRUE(
        harness.wait_until([&] { return cloud_pub->get_subscription_count() == 1; }, 500ms));
    const auto valid = harness.spy().now();
    harness.publish_odom_at(0.0, 0.0, valid);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().last_odom_measurement_ns == valid.nanoseconds(); },
        500ms));
    cloud_pub->publish(make_cloud_msg("base_footprint", valid, 10));
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto diagnostics = harness.diagnostics();
            return diagnostics.registration_attempt &&
                   diagnostics.registration_attempt->sample.stamp_ns == valid.nanoseconds();
        },
        500ms));
    const auto before = harness.diagnostics();
    EXPECT_EQ(before.accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(before.initialization_good_frames, 1);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.last_state().state == LocalizationState::STATE_INITIALIZING; },
        300ms));
    ASSERT_FALSE(harness.last_state().pose_valid);
    const std::vector<std::string> kinds{"zero_stamp",     "empty_frame", "missing_xyz",
                                         "short_row",      "short_data",  "all_nan",
                                         "negative_stamp", "invalid_nsec"};
    for (const auto& kind : kinds) {
        SCOPED_TRACE(kind);
        harness.drive(60ms, 20ms, [&](std::int64_t) {
            const auto stamp = harness.spy().now();
            harness.publish_odom_at(0.0, 0.0, stamp);
            auto cloud = make_cloud_msg("base_footprint", stamp, 10);
            if (kind == "zero_stamp") {
                cloud.header.stamp = builtin_interfaces::msg::Time{};
            }
            if (kind == "empty_frame") {
                cloud.header.frame_id.clear();
            }
            if (kind == "missing_xyz") {
                cloud.fields.pop_back();
            }
            if (kind == "short_row") {
                cloud.row_step = cloud.point_step;
            }
            if (kind == "short_data") {
                cloud.data.pop_back();
            }
            if (kind == "all_nan") {
                const float nan = std::numeric_limits<float>::quiet_NaN();
                for (std::size_t i = 0; i < cloud.data.size(); i += cloud.point_step) {
                    std::memcpy(cloud.data.data() + i, &nan, sizeof(nan));
                }
            }
            if (kind == "negative_stamp") {
                cloud.header.stamp.sec = -1;
            }
            if (kind == "invalid_nsec") {
                cloud.header.stamp.nanosec = 1000000000U;
            }
            cloud_pub->publish(cloud);
        });
        const auto after = harness.diagnostics();
        EXPECT_EQ(after.last_cloud_measurement_ns, before.last_cloud_measurement_ns);
        EXPECT_EQ(after.last_cloud_received_ros_ns, before.last_cloud_received_ros_ns);
        EXPECT_EQ(after.align_runs, before.align_runs);
        EXPECT_EQ(after.accepted_correction.sample.stamp_ns, 0);
        ASSERT_TRUE(after.registration_attempt);
        EXPECT_EQ(after.registration_attempt->sample.stamp_ns, valid.nanoseconds());
        EXPECT_LE(after.initialization_good_frames, before.initialization_good_frames);
        EXPECT_FALSE(harness.last_state().pose_valid);
        std::printf("A6_CLOUD_CACHE kind=%s cached=%" PRId64 " rx=%" PRId64 " accepted=%" PRId64
                    " align_runs=%" PRIu64 " warmup=%d\n",
                    kind.c_str(), after.last_cloud_measurement_ns, after.last_cloud_received_ros_ns,
                    after.accepted_correction.sample.stamp_ns, after.align_runs,
                    after.initialization_good_frames);
        clock.trace(kind.c_str());
    }
    EXPECT_EQ(harness.last_state().reason, "waiting for point cloud");
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_GT(harness.diagnostics().accepted_correction.sample.stamp_ns, valid.nanoseconds());
}

TEST(LocalizationNodeTest, A6InvalidOdometryDoesNotRefreshValidMeasurement) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness, "A6InvalidOdometry");
    auto pub = harness.spy().create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init",
                                                                       rclcpp::SensorDataQoS());
    ASSERT_TRUE(harness.wait_until([&] { return pub->get_subscription_count() == 1; }, 500ms));
    const auto stamp = harness.spy().now();
    pub->publish(make_odom_msg("base_footprint", stamp, 1.0, 0.0));
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().last_odom_measurement_ns == stamp.nanoseconds(); },
        500ms));
    const auto before = harness.diagnostics();
    std::this_thread::sleep_for(15ms);
    std::size_t sent = 0;
    harness.drive(700ms, 20ms, [&](std::int64_t) {
        auto msg = make_odom_msg("base_footprint", harness.spy().now(), 999.0, 0.0);
        switch (sent++ % 8) {
        case 0:
            msg.header.stamp = builtin_interfaces::msg::Time{};
            break;
        case 1:
            msg.header.frame_id.clear();
            break;
        case 2:
            msg.child_frame_id.clear();
            break;
        case 3:
            msg.pose.pose.orientation.w = 0.0;
            break;
        case 4:
            msg.pose.pose.orientation.w = std::numeric_limits<double>::max();
            break;
        case 5:
            msg.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
            break;
        case 6:
            msg.header.stamp.sec = -1;
            break;
        case 7:
            msg.header.stamp.nanosec = 1000000000U;
            break;
        }
        pub->publish(msg);
        harness.publish_cloud_at(10, harness.spy().now());
    });
    clock.trace("after_invalid_stream");
    const auto after = harness.diagnostics();
    EXPECT_GT(after.odom_received, before.odom_received);
    EXPECT_EQ(after.odom_processed, before.odom_processed);
    EXPECT_EQ(after.last_odom_measurement_ns, before.last_odom_measurement_ns);
    EXPECT_EQ(after.last_odom_processed_ros_ns, before.last_odom_processed_ros_ns);
    EXPECT_EQ(after.last_odom_processed_steady_ns, before.last_odom_processed_steady_ns);
    EXPECT_EQ(after.align_runs, 0U);
    EXPECT_EQ(after.tf_published, 0U);
    EXPECT_TRUE(harness.has_reason("odometry stale"));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_DOUBLE_EQ(harness.last_state().x, 1.0);
    ASSERT_TRUE(drive_until_ok(harness, 3000ms));
    EXPECT_TRUE(harness.last_state().pose_valid);
}

TEST(LocalizationNodeTest, A6InvalidExternalPoseDoesNotRefreshAcceptedCorrection) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("pose_source", "external");
    NodeHarness harness(overrides, 5ms);
    SteadyRosClock clock(harness, "A6InvalidExternalPose");
    auto pub = harness.spy().create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/localization/external_pose", rclcpp::QoS(20));
    ASSERT_TRUE(harness.wait_until([&] { return pub->get_subscription_count() == 1; }, 500ms));
    const auto stamp = harness.spy().now();
    pub->publish(make_external_pose_msg("map", stamp, 1.0, 0.0));
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().accepted_correction.sample.stamp_ns == stamp.nanoseconds();
        },
        500ms));
    ASSERT_TRUE(harness.wait_until([&] { return harness.last_state().x == 1.0; }, 300ms));
    std::size_t sent = 0;
    harness.drive(700ms, 20ms, [&](std::int64_t) {
        auto msg = make_external_pose_msg("map", harness.spy().now(), 999.0, 0.0);
        switch (sent++ % 8) {
        case 0:
            msg.header.stamp = builtin_interfaces::msg::Time{};
            break;
        case 1:
            msg.header.frame_id.clear();
            break;
        case 2:
            msg.header.frame_id = "odom";
            break;
        case 3:
            msg.pose.pose.orientation.w = 0.0;
            break;
        case 4:
            msg.pose.pose.orientation.w = std::numeric_limits<double>::max();
            break;
        case 5:
            msg.pose.pose.position.x = std::numeric_limits<double>::infinity();
            break;
        case 6:
            msg.header.stamp.sec = -1;
            break;
        case 7:
            msg.header.stamp.nanosec = 1000000000U;
            break;
        }
        pub->publish(msg);
    });
    clock.trace("after_invalid_stream");
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, stamp.nanoseconds());
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_EQ(harness.last_state().reason, "external pose stale");
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_UNKNOWN);
    EXPECT_DOUBLE_EQ(harness.last_state().x, 0.0);
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    for (int i = 0; i < 3; ++i) {
        const double x = 2.0 + i;
        pub->publish(make_external_pose_msg("map", harness.spy().now(), x, 0.0));
        ASSERT_TRUE(harness.wait_until([&] { return harness.last_state().x == x; }, 300ms));
        EXPECT_EQ(harness.last_state().pose_valid, i == 2);
    }
}

class D1SourceRecorder : public Aligner {
  public:
    AlignResult align(const PointCloud& source, const PointCloud&,
                      const Eigen::Isometry3d&) override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            source_ = source;
        }
        AlignResult result;
        result.converged = true;
        result.transform = Eigen::Isometry3d::Identity();
        result.inlier_ratio = 1.0;
        result.fitness = 1.0;
        result.iterations = 1;
        return result;
    }

    PointCloud source() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return source_;
    }

  private:
    mutable std::mutex mutex_;
    PointCloud source_;
};

constexpr double kD1RadPerDegree = 3.14159265358979323846 / 180.0;

Eigen::Vector3f d1_landmark(double bearing, double range, double elevation = 0.0) {
    const double yaw = bearing * kD1RadPerDegree;
    const double pitch = elevation * kD1RadPerDegree;
    return Eigen::Vector3f(static_cast<float>(range * std::cos(pitch) * std::cos(yaw)),
                           static_cast<float>(range * std::cos(pitch) * std::sin(yaw)),
                           static_cast<float>(range * std::sin(pitch)));
}

class D1Scenario {
  public:
    D1Scenario(double horizontal, double vertical = 180.0, double center = 0.0)
        : harness_(parameters(map_, horizontal, vertical, center), 0ms, 4, false, make_recorder()),
          clock_(harness_, "D1Fov") {
        cloud_ = harness_.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
            "/livox/lidar", rclcpp::SensorDataQoS());
        odom_ = harness_.spy().create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init",
                                                                         rclcpp::SensorDataQoS());
        static_tf_ = harness_.spy().create_publisher<tf2_msgs::msg::TFMessage>(
            "/tf_static", rclcpp::QoS(1).reliable().transient_local());
    }

    void ready() {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return cloud_->get_subscription_count() > 0 &&
                       odom_->get_subscription_count() > 0 &&
                       static_tf_->get_subscription_count() >= 2;
            },
            1500ms));
    }

    void mount(const std::string& frame, const Eigen::Isometry3d& base_from_lidar) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = "base_footprint";
        tf.child_frame_id = frame;
        tf.header.stamp = harness_.spy().now();
        tf.transform.translation.x = base_from_lidar.translation().x();
        tf.transform.translation.y = base_from_lidar.translation().y();
        tf.transform.translation.z = base_from_lidar.translation().z();
        const Eigen::Quaterniond rotation(base_from_lidar.linear());
        tf.transform.rotation.x = rotation.x();
        tf.transform.rotation.y = rotation.y();
        tf.transform.rotation.z = rotation.z();
        tf.transform.rotation.w = rotation.w();
        static_transforms_.transforms.push_back(tf);
        // Confirm reliable DDS delivery to both static listeners before sending the
        // first mounted odometry. Give the input TF executor a separate callback window.
        // This avoids turning a startup discovery race into a health/TF fault in a FOV test.
        for (int i = 0; i < 3; ++i) {
            static_tf_->publish(static_transforms_);
            ASSERT_TRUE(static_tf_->wait_for_all_acked(500ms));
            std::this_thread::sleep_for(40ms);
        }
        const auto before = harness_.diagnostics();
        ASSERT_TRUE(harness_.wait_until(
            [&] { return harness_.spy().now().nanoseconds() > before.last_odom_measurement_ns; },
            100ms));
        const auto stamp = harness_.spy().now();
        auto mounted_odom = make_odom_msg(frame, stamp, 0.0, 0.0);
        // The sensor reference point follows its mount; normalized base stays stationary.
        mounted_odom.pose.pose = to_msg_pose(base_from_lidar);
        odom_->publish(mounted_odom);
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto after = harness_.diagnostics();
                return after.odom_processed > before.odom_processed &&
                       after.last_odom_measurement_ns == stamp.nanoseconds() &&
                       after.odometry_tf_error.empty();
            },
            1000ms))
            << "static TF was not acknowledged by the mounted odometry callback";
    }

    void send(const std::vector<Eigen::Vector3f>& base_points, const std::string& frame,
              const Eigen::Isometry3d& base_from_lidar) {
        const auto before = harness_.diagnostics();
        ASSERT_TRUE(harness_.wait_until(
            [&] { return harness_.spy().now().nanoseconds() > before.last_odom_measurement_ns; },
            100ms));
        const auto stamp = harness_.spy().now();
        sent_stamp_ = stamp.nanoseconds();
        odom_->publish(make_odom_msg("base_footprint", stamp, 0.0, 0.0));
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto after = harness_.diagnostics();
                return after.odom_processed > before.odom_processed &&
                       after.last_odom_measurement_ns == sent_stamp_ &&
                       after.odometry_tf_error.empty();
            },
            500ms));
        auto cloud = make_cloud_msg(frame, stamp, base_points.size());
        const auto lidar_from_base = base_from_lidar.inverse();
        for (std::size_t i = 0; i < base_points.size(); ++i) {
            const Eigen::Vector3f point =
                (lidar_from_base * base_points[i].cast<double>()).cast<float>();
            std::memcpy(cloud.data.data() + i * cloud.point_step, point.data(), 3 * sizeof(float));
        }
        cloud_->publish(cloud);
    }

    void expect_source(const std::vector<Eigen::Vector3f>& expected, const char* label) {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto attempt = harness_.diagnostics().registration_attempt;
                return attempt && attempt->sample.stamp_ns == sent_stamp_;
            },
            600ms))
            << label;
        const auto actual = recorder_->source();
        std::printf("D1_SOURCE case=%s stamp=%" PRId64 " count=%zu\n", label, sent_stamp_,
                    actual.size());
        for (const auto& point : actual.points) {
            std::printf("D1_POINT case=%s x=%.6f y=%.6f z=%.6f bearing=%.5f\n", label, point.x(),
                        point.y(), point.z(), std::atan2(point.y(), point.x()) / kD1RadPerDegree);
        }
        EXPECT_EQ(actual.size(), expected.size()) << label;
        for (const auto& point : expected) {
            EXPECT_TRUE(std::any_of(actual.points.begin(), actual.points.end(),
                                    [&](const auto& p) { return (p - point).norm() < 1e-4F; }))
                << label << " expected point " << point.transpose();
        }
    }

    void expect_rejected(const std::vector<Eigen::Vector3f>& points, const std::string& frame,
                         const Eigen::Isometry3d& transform) {
        const auto before = harness_.diagnostics();
        for (int i = 0; i < 3; ++i) {
            ASSERT_NO_FATAL_FAILURE(send(points, frame, transform));
            std::this_thread::sleep_for(40ms);
        }
        const auto after = harness_.diagnostics();
        std::printf("D1_REJECT frame=%s before_stamp=%" PRId64 " after_stamp=%" PRId64
                    " before_rx=%" PRId64 " after_rx=%" PRId64 " before_align=%" PRIu64
                    " after_align=%" PRIu64 "\n",
                    frame.c_str(), before.last_cloud_measurement_ns,
                    after.last_cloud_measurement_ns, before.last_cloud_received_ros_ns,
                    after.last_cloud_received_ros_ns, before.align_runs, after.align_runs);
        EXPECT_EQ(after.last_cloud_measurement_ns, before.last_cloud_measurement_ns);
        EXPECT_EQ(after.last_cloud_received_ros_ns, before.last_cloud_received_ros_ns);
        EXPECT_EQ(after.align_runs, before.align_runs);
        EXPECT_EQ(after.accepted_correction.sample.stamp_ns,
                  before.accepted_correction.sample.stamp_ns);
        EXPECT_LE(after.initialization_good_frames, before.initialization_good_frames);
    }

  private:
    static std::vector<rclcpp::Parameter> parameters(const TempMapDir& map, double horizontal,
                                                     double vertical, double center) {
        auto overrides = map_overrides(map);
        overrides.emplace_back("fov_horizontal_deg", horizontal);
        overrides.emplace_back("fov_vertical_deg", vertical);
        overrides.emplace_back("fov_center_yaw_deg", center);
        return overrides;
    }

    std::unique_ptr<Aligner> make_recorder() {
        auto recorder = std::make_unique<D1SourceRecorder>();
        recorder_ = recorder.get();
        return recorder;
    }

    TempMapDir map_;
    D1SourceRecorder* recorder_{nullptr};
    NodeHarness harness_;
    SteadyRosClock clock_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_tf_;
    tf2_msgs::msg::TFMessage static_transforms_;
    std::int64_t sent_stamp_{0};
};

TEST(LocalizationNodeTest, D1MountedLidarUsesBaseFrameHorizontalBoundaries) {
    D1Scenario scenario(30.0);
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    const std::vector<Eigen::Vector3f> all{d1_landmark(-16, 3), d1_landmark(-14, 4),
                                           d1_landmark(14, 5), d1_landmark(16, 6)};
    const std::vector<Eigen::Vector3f> expected{all[1], all[2]};
    const auto identity = Eigen::Isometry3d::Identity();
    ASSERT_NO_FATAL_FAILURE(scenario.send(all, "base_footprint", identity));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(expected, "base_control"));
    Eigen::Isometry3d plus = Eigen::Isometry3d::Identity();
    plus.linear() =
        Eigen::AngleAxisd(30 * kD1RadPerDegree, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    ASSERT_NO_FATAL_FAILURE(scenario.mount("d1_plus_30", plus));
    ASSERT_NO_FATAL_FAILURE(scenario.send(all, "d1_plus_30", plus));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(expected, "yaw_plus_30"));
    Eigen::Isometry3d minus = Eigen::Isometry3d::Identity();
    minus.linear() =
        Eigen::AngleAxisd(-30 * kD1RadPerDegree, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    minus.translation() = Eigen::Vector3d(0.35, -0.2, 0.1);
    ASSERT_NO_FATAL_FAILURE(scenario.mount("d1_minus_30", minus));
    ASSERT_NO_FATAL_FAILURE(scenario.send(all, "d1_minus_30", minus));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(expected, "yaw_minus_30_nonzero_offset"));
}

TEST(LocalizationNodeTest, D1EmptyCropAndEmptyFrameDoNotRefreshCloud) {
    D1Scenario scenario(30.0);
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    mount.linear() =
        Eigen::AngleAxisd(30 * kD1RadPerDegree, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    ASSERT_NO_FATAL_FAILURE(scenario.mount("d1_empty", mount));
    const std::vector<Eigen::Vector3f> inside{d1_landmark(-14, 4), d1_landmark(14, 5)};
    const std::vector<Eigen::Vector3f> outside{d1_landmark(-16, 3), d1_landmark(16, 6)};
    const auto identity = Eigen::Isometry3d::Identity();
    ASSERT_NO_FATAL_FAILURE(scenario.send(inside, "base_footprint", identity));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(inside, "before_invalid_frames"));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_rejected(outside, "d1_empty", mount));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_rejected(inside, "", identity));
    ASSERT_NO_FATAL_FAILURE(scenario.send(inside, "d1_empty", mount));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(inside, "after_invalid_frames"));
}

TEST(LocalizationNodeTest, D1TiltedLidarUsesBaseVerticalAndCenterYaw) {
    D1Scenario scenario(30.0, 30.0, 20.0);
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    mount.linear() = (Eigen::AngleAxisd(30 * kD1RadPerDegree, Eigen::Vector3d::UnitZ()) *
                      Eigen::AngleAxisd(30 * kD1RadPerDegree, Eigen::Vector3d::UnitY()))
                         .toRotationMatrix();
    mount.translation() = Eigen::Vector3d(0.3, -0.1, 0.2);
    ASSERT_NO_FATAL_FAILURE(scenario.mount("d1_tilted", mount));
    const std::vector<Eigen::Vector3f> all{d1_landmark(6, 4, -14),  d1_landmark(34, 5, 14),
                                           d1_landmark(4, 3),       d1_landmark(36, 6),
                                           d1_landmark(20, 7, -16), d1_landmark(20, 8, 16)};
    const std::vector<Eigen::Vector3f> expected{all[0], all[1]};
    ASSERT_NO_FATAL_FAILURE(scenario.send(all, "d1_tilted", mount));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(expected, "tilt_center_yaw"));
}

TEST(LocalizationNodeTest, D1FullFovPreservesMountedLandmarks) {
    D1Scenario scenario(360.0);
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    mount.linear() =
        Eigen::AngleAxisd(30 * kD1RadPerDegree, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    mount.translation() = Eigen::Vector3d(0.35, -0.2, 0.1);
    ASSERT_NO_FATAL_FAILURE(scenario.mount("d1_full", mount));
    const std::vector<Eigen::Vector3f> all{d1_landmark(-16, 3), d1_landmark(-14, 4),
                                           d1_landmark(14, 5), d1_landmark(16, 6)};
    ASSERT_NO_FATAL_FAILURE(scenario.send(all, "d1_full", mount));
    ASSERT_NO_FATAL_FAILURE(scenario.expect_source(all, "full_fov"));
}

class D2BlockingAligner : public Aligner {
  public:
    AlignResult align(const PointCloud&, const PointCloud&, const Eigen::Isometry3d&) override {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto call = ++entered_;
        condition_.wait_for(lock, 3000ms, [&] { return released_ >= call; });
        AlignResult result;
        result.converged = true;
        result.transform = Eigen::Isometry3d::Identity();
        result.inlier_ratio = 1.0;
        result.fitness = 1.0;
        return result;
    }

    std::size_t entered() {
        std::lock_guard<std::mutex> lock(mutex_);
        return entered_;
    }

    void release(std::size_t count) {
        std::lock_guard<std::mutex> lock(mutex_);
        released_ = count;
        condition_.notify_all();
    }

  private:
    std::mutex mutex_;
    std::condition_variable condition_;
    std::size_t entered_{0};
    std::size_t released_{0};
};

class D2CloudSender {
  public:
    explicit D2CloudSender(NodeHarness& harness, bool controlled_ros_time = false)
        : harness_(harness), controlled_ros_time_(controlled_ros_time) {
        cloud_ = harness_.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
            "/livox/lidar", rclcpp::SensorDataQoS());
        odom_ = harness_.spy().create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init",
                                                                         rclcpp::SensorDataQoS());
    }

    void ready() {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return cloud_->get_subscription_count() > 0 && odom_->get_subscription_count() > 0;
            },
            1500ms));
    }

    void send(const std::vector<Eigen::Vector3f>& points, double odom_x = 0.0) {
        const auto before = harness_.diagnostics();
        if (controlled_ros_time_) {
            // The production 5 Hz timer and 0.2 s cloud timeout share a boundary.
            // Isolate point-count health from wall scheduling by stepping ROS time per frame.
            const auto next_ns = harness_.node().now().nanoseconds() + 50'000'000;
            for (const auto& clock : {harness_.node().get_clock(), harness_.spy().get_clock()}) {
                std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
                ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), next_ns),
                          RCL_RET_OK);
                ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
            }
        }
        ASSERT_TRUE(harness_.wait_until(
            [&] { return harness_.spy().now().nanoseconds() > before.last_odom_measurement_ns; },
            100ms));
        const auto stamp = harness_.spy().now();
        stamp_ = stamp.nanoseconds();
        odom_->publish(make_odom_msg("base_footprint", stamp, odom_x, 0.0));
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto after = harness_.diagnostics();
                return after.odom_processed > before.odom_processed &&
                       after.last_odom_measurement_ns == stamp_;
            },
            500ms));
        auto msg = make_cloud_msg("base_footprint", stamp, points.size());
        for (std::size_t i = 0; i < points.size(); ++i) {
            std::memcpy(msg.data.data() + i * msg.point_step, points[i].data(), 3 * sizeof(float));
        }
        cloud_->publish(msg);
        ASSERT_TRUE(harness_.wait_until(
            [&] { return harness_.diagnostics().last_cloud_measurement_ns == stamp_; }, 500ms));
    }

    void expect_profile(std::size_t input, std::size_t raw, std::size_t crop, std::size_t voxel,
                        const char* label) {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto profile = harness_.diagnostics().last_profile;
                return profile && profile->stamp_ns == stamp_;
            },
            700ms))
            << label;
        const auto diag = harness_.diagnostics();
        const auto& profile = *diag.last_profile;
        std::printf("D2_FRAME case=%s stamp=%" PRId64 " input=%" PRIu64 " raw=%" PRIu64
                    " crop=%" PRIu64 " voxel=%" PRIu64 " source=%" PRIu64 " target=%" PRIu64
                    " samples=%zu\n",
                    label, profile.stamp_ns, profile.cloud.input_points, profile.cloud.raw_points,
                    profile.cloud.crop_points, profile.cloud.voxel_points, profile.align_source,
                    profile.align_target, diag.profile_window.samples);
        EXPECT_EQ(profile.cloud.input_points, input);
        EXPECT_EQ(profile.cloud.raw_points, raw);
        EXPECT_EQ(profile.cloud.crop_points, crop);
        EXPECT_EQ(profile.cloud.voxel_points, voxel);
        EXPECT_EQ(profile.align_source, voxel);
        EXPECT_GT(profile.align_target, 0U);
        EXPECT_GE(profile.cloud.to_pcl_ms, 0.0);
        EXPECT_GE(profile.cloud.voxel_ms, 0.0);
        EXPECT_GE(profile.align_ms, 0.0);
    }

  private:
    NodeHarness& harness_;
    bool controlled_ros_time_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    std::int64_t stamp_{0};
};

TEST(LocalizationNodeTest, D2ConsumedFrameProfileExcludesOverwrittenClouds) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("profile_enabled", true);
    overrides.emplace_back("fov_horizontal_deg", 30.0);
    auto aligner = std::make_unique<D2BlockingAligner>();
    auto* controlled = aligner.get();
    NodeHarness harness(overrides, 0ms, 4, false, std::move(aligner));
    SteadyRosClock clock(harness, "D2ConsumedFrameProfile");
    D2CloudSender sender(harness);
    ASSERT_NO_FATAL_FAILURE(sender.ready());
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::vector<Eigen::Vector3f> first{{1, 0, 0}, {1, 0, 0},  {2, 0, 0},
                                             {0, 2, 0}, {0, -2, 0}, {nan, 0, 0}};
    ASSERT_NO_FATAL_FAILURE(sender.send(first));
    const auto first_stamp = harness.diagnostics().last_cloud_measurement_ns;
    ASSERT_TRUE(harness.wait_until([&] { return controlled->entered() == 1; }, 700ms));
    const std::vector<Eigen::Vector3f> discarded(40, Eigen::Vector3f(1, 0, 0));
    ASSERT_NO_FATAL_FAILURE(sender.send(discarded));
    const std::vector<Eigen::Vector3f> newest{{1, 0, 0}, {1, 0, 0}, {2, 0, 0},
                                              {3, 0, 0}, {0, 2, 0}, {0, -2, 0}};
    ASSERT_NO_FATAL_FAILURE(sender.send(newest));
    const auto newest_stamp = harness.diagnostics().last_cloud_measurement_ns;
    EXPECT_EQ(harness.diagnostics().profile_window.samples, 0U);
    EXPECT_FALSE(harness.diagnostics().last_profile.has_value());
    controlled->release(1);
    ASSERT_TRUE(harness.wait_until([&] { return controlled->entered() == 2; }, 700ms));
    const auto before = harness.diagnostics();
    ASSERT_TRUE(before.last_profile.has_value());
    EXPECT_EQ(before.last_profile->stamp_ns, first_stamp);
    EXPECT_EQ(before.last_profile->cloud.input_points, 6U);
    EXPECT_EQ(before.last_profile->cloud.raw_points, 5U);
    EXPECT_EQ(before.last_profile->cloud.crop_points, 3U);
    EXPECT_EQ(before.last_profile->cloud.voxel_points, 2U);
    EXPECT_EQ(before.last_profile->align_source, 2U);
    EXPECT_EQ(before.profile_window.samples, 1U);
    controlled->release(2);
    ASSERT_NO_FATAL_FAILURE(sender.expect_profile(6, 6, 4, 3, "newest_consumed"));
    const auto after = harness.diagnostics();
    ASSERT_TRUE(after.last_profile.has_value());
    EXPECT_EQ(after.last_profile->stamp_ns, newest_stamp);
    EXPECT_EQ(after.align_runs, 2U);
    const auto& window = after.profile_window;
    std::printf("D2_WINDOW samples=%zu input=%" PRIu64 " raw=%" PRIu64 " crop=%" PRIu64
                " voxel=%" PRIu64 " source=%" PRIu64 " target=%" PRIu64 "\n",
                window.samples, window.cloud.input_points, window.cloud.raw_points,
                window.cloud.crop_points, window.cloud.voxel_points, window.align_source,
                window.align_target);
    EXPECT_EQ(window.samples, 2U);
    EXPECT_EQ(window.cloud.input_points, 12U);
    EXPECT_EQ(window.cloud.raw_points, 11U);
    EXPECT_EQ(window.cloud.crop_points, 7U);
    EXPECT_EQ(window.cloud.voxel_points, 5U);
    EXPECT_EQ(window.align_source, 5U);
    EXPECT_EQ(window.align_target, 6U);
    EXPECT_NEAR(window.align_ms, before.last_profile->align_ms + after.last_profile->align_ms,
                1e-6);
    EXPECT_NEAR(window.cloud.to_pcl_ms,
                before.last_profile->cloud.to_pcl_ms + after.last_profile->cloud.to_pcl_ms, 1e-6);
    EXPECT_NEAR(window.cloud.voxel_ms,
                before.last_profile->cloud.voxel_ms + after.last_profile->cloud.voxel_ms, 1e-6);
}

std::vector<Eigen::Vector3f> d2_planar_scene() {
    // Disjoint surface patches from the A4 node probe; normals in three directions.
    std::vector<Eigen::Vector3f> scene;
    for (int y = -2; y <= 2; ++y) {
        for (int z = -9; z <= 9; ++z) {
            scene.emplace_back(3.8F, .3F * y, .3F * z);
        }
    }
    for (int x = 0; x < 9; ++x) {
        for (int z = -9; z <= 9; ++z) {
            scene.emplace_back(4.2F + .3F * x, -.72F, .3F * z);
        }
    }
    for (int x = 0; x < 10; ++x) {
        for (int y = -2; y <= 2; ++y) {
            scene.emplace_back(3.8F + .3F * x, .3F * y, 3.0F);
        }
    }
    for (int y = -4; y <= 4; ++y) {
        for (int z = -9; z <= 9; ++z) {
            scene.emplace_back(6.6F, .3F * y, .3F * z);
        }
    }
    return scene;
}

std::string d2_pcd(const std::vector<Eigen::Vector3f>& points) {
    const auto count = std::to_string(points.size());
    std::string text = "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " +
                       count + "\nHEIGHT 1\nPOINTS " + count + "\nDATA ascii\n";
    for (const auto& point : points) {
        text += std::to_string(point.x()) + " " + std::to_string(point.y()) + " " +
                std::to_string(point.z()) + "\n";
    }
    return text;
}

TEST(LocalizationNodeTest, D2ProductionRolesUseActualPostVoxelPointBoundary) {
    const auto scene = d2_planar_scene();
    TempMapDir map(d2_pcd(scene));
    std::vector<Eigen::Vector3f> hundred;
    for (std::size_t i = 0; i < 100; ++i) {
        hundred.push_back(scene[i * scene.size() / 100]);
    }
    std::vector<Eigen::Vector3f> ninety_nine(hundred.begin(), std::prev(hundred.end()));
    // Both raw counts exceed 100; only the number of distinct post-voxel points
    // crosses 99/100. A health gate using raw rather than source count would miss the boundary.
    const auto duplicate = hundred.front();
    hundred.insert(hundred.end(), 6, duplicate);
    ninety_nine.insert(ninety_nine.end(), 6, duplicate);
    for (const std::string role : {"sentry", "infantry", "heavy"}) {
        SCOPED_TRACE(role);
        auto overrides = map_overrides(map);
        // Only turn on diagnostics; health/FOV/voxel values are actually loaded by ROS from YAML.
        overrides.emplace_back("profile_enabled", true);
        overrides.emplace_back("registration_trace_enabled", true);
        const auto path =
            std::filesystem::path(sentry_yaml_path()).parent_path() / (role + ".yaml");
        NodeHarness harness(overrides, 0ms, 4, false, nullptr, path.string());
        const bool sentry = role == "sentry";
        const bool heavy = role == "heavy";
        EXPECT_EQ(harness.node().get_parameter("min_source_points").as_int(), sentry ? 100 : 0);
        double configured_leaf = 0.0;
        ASSERT_TRUE(harness.node().get_parameter("voxel_leaf_m", configured_leaf));
        EXPECT_DOUBLE_EQ(configured_leaf, heavy ? .12 : .10);
        EXPECT_DOUBLE_EQ(harness.node().get_parameter("fov_horizontal_deg").as_double(),
                         sentry ? 30.0 : 360.0);
        double configured_burst_rate = 0.0;
        double configured_warmup_leaf = 0.0;
        ASSERT_TRUE(
            harness.node().get_parameter("align_weak_burst_rate_hz", configured_burst_rate));
        ASSERT_TRUE(
            harness.node().get_parameter("map_warmup_voxel_leaf_m", configured_warmup_leaf));
        EXPECT_EQ(configured_burst_rate > 5.0, sentry);
        EXPECT_EQ(configured_warmup_leaf > 0.0, sentry);
        D2CloudSender sender(harness, true);
        ASSERT_NO_FATAL_FAILURE(sender.ready());
        const auto boundary_usable = [&] {
            const auto state = harness.last_state();
            if (!state.pose_valid || state.state != LocalizationState::STATE_OK) {
                return false;
            }
            if (!sentry) {
                return true;
            }
            // The sentry uses observability analysis. This scene supplies
            // three distinct surface normals and enough evidence to commit.
            const auto trace = harness.diagnostics().registration_trace;
            const double planar_threshold =
                harness.node().get_parameter("planar_observability_min_fraction").as_double();
            return trace && trace->committed && trace->constraint == "sufficient" &&
                   trace->minimum_planar_fraction >= planar_threshold && !trace->projection_limited;
        };
        for (int i = 0; i < 3; ++i) {
            ASSERT_NO_FATAL_FAILURE(sender.send(hundred));
            ASSERT_NO_FATAL_FAILURE(sender.expect_profile(106, 106, 106, 100, role.c_str()));
        }
        ASSERT_TRUE(harness.wait_until(boundary_usable, 400ms)) << harness.last_state().reason;
        ASSERT_NO_FATAL_FAILURE(sender.send(ninety_nine));
        ASSERT_NO_FATAL_FAILURE(sender.expect_profile(105, 105, 105, 99, role.c_str()));
        const auto state_count = harness.state_count();
        ASSERT_TRUE(harness.wait_until(
            [&] {
                if (harness.state_count() <= state_count) {
                    return false;
                }
                const auto state = harness.last_state();
                return state.pose_valid &&
                       (sentry ? state.state == LocalizationState::STATE_DEGRADED &&
                                     state.reason == "insufficient source points"
                               : state.state == LocalizationState::STATE_OK);
            },
            200ms))
            << harness.last_state().reason;
        std::printf("D2_BOUNDARY role=%s source=99 state=%u reason=%s\n", role.c_str(),
                    static_cast<unsigned>(harness.last_state().state),
                    harness.last_state().reason.c_str());
        for (int i = 0; i < 3; ++i) {
            ASSERT_NO_FATAL_FAILURE(sender.send(hundred));
            ASSERT_NO_FATAL_FAILURE(sender.expect_profile(106, 106, 106, 100, role.c_str()));
        }
        ASSERT_TRUE(harness.wait_until(boundary_usable, 400ms)) << harness.last_state().reason;
        // Two bins at 0.10 m, one at 0.12 m; outside bearing distinguishes sentry.
        const std::vector<Eigen::Vector3f> role_probe{{1.21F, 0, 0}, {1.31F, 0, 0}, {0, 2, 0}};
        ASSERT_NO_FATAL_FAILURE(sender.send(role_probe));
        ASSERT_NO_FATAL_FAILURE(
            sender.expect_profile(3, 3, sentry ? 2 : 3, heavy || sentry ? 2 : 3, role.c_str()));
    }
}

TEST(LocalizationNodeTest, D2ProfileDisabledDoesNotRecordOrPreventAlignment) {
    TempMapDir map;
    NodeHarness harness(map_overrides(map), 5ms);
    SteadyRosClock clock(harness);
    D2CloudSender sender(harness);
    ASSERT_NO_FATAL_FAILURE(sender.ready());
    ASSERT_NO_FATAL_FAILURE(sender.send({{1, 0, 0}, {2, 0, 0}, {3, 0, 0}}));
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs == 1; }, 700ms));
    EXPECT_FALSE(harness.diagnostics().last_profile.has_value());
    EXPECT_EQ(harness.diagnostics().profile_window.samples, 0U);
}

// An open, ground-only scene constrains height and two tilts. A narrow strip of
// that same ground loses another tilt. Neither constrains travel along x.
std::vector<Eigen::Vector3f> d3_ground(int x_radius, int y_radius, double odom_x = 0.0) {
    std::vector<Eigen::Vector3f> points;
    for (int x = -x_radius; x <= x_radius; ++x) {
        for (int y = -y_radius; y <= y_radius; ++y) {
            points.emplace_back(static_cast<float>(0.1 * x - odom_x), 0.1F * y, 0.F);
        }
    }
    return points;
}

void d3_ground_scenario(bool filter_enabled, bool check_motion_gate = false) {
    TempMapDir map(d2_pcd(d3_ground(25, 25)));
    std::string threshold_text, max_dofs_text, error;
    double threshold = 0.0;
    int max_dofs = 0;
    ASSERT_TRUE(production_value_or_fail("observability_ratio_threshold", &threshold_text, &error));
    ASSERT_TRUE(production_value_or_fail("max_unobservable_dofs", &max_dofs_text, &error));
    ASSERT_TRUE(
        to_double_parameter("observability_ratio_threshold", threshold_text, &threshold, &error));
    ASSERT_TRUE(to_int_parameter("max_unobservable_dofs", max_dofs_text, &max_dofs, &error));
    ASSERT_EQ(max_dofs, 3);
    ASSERT_GT(threshold, 0.0);
    auto overrides = map_overrides(map);
    overrides.emplace_back("observability_ratio_threshold", threshold);
    overrides.emplace_back("max_unobservable_dofs", static_cast<std::int64_t>(max_dofs));
    overrides.emplace_back("filter_enabled", filter_enabled);
    if (!check_motion_gate) {
        // Keep D3's original 0.12 m samples for the covariance and filter checks.
        // The companion case runs this same path with the production-default motion limits.
        overrides.emplace_back("weak_geometry_max_translation_m", 2.0);
    }
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    NodeHarness harness(overrides, 0ms, 4, false, std::move(aligner));
    D2CloudSender sender(harness, true);
    ASSERT_NO_FATAL_FAILURE(sender.ready());

    // A known 0.15 m false correction along the ground is independent of the
    // odometry movement. A 0.08 m height correction is geometrically constrained.
    constexpr double kBaseVariance = 0.05 * 0.05 / 0.8;
    constexpr double kWeakVariance = 100.0 * kBaseVariance;
    double odom_x = 0.0;
    bool weak_gate_observed = false;
    auto drive_frame = [&](bool narrow, bool expect_valid, unsigned expected_state,
                           bool allow_motion_exhaustion = false) {
        odom_x += 0.12;
        AlignResult result;
        result.transform.translation() = Eigen::Vector3d(odom_x + 0.15, 0.0, 0.08);
        result.converged = true;
        result.fitness = 1.0;
        result.inlier_ratio = 0.8;
        result.mean_residual_m = 0.05;
        registration->set_result(result);
        const auto before = harness.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(sender.send(d3_ground(12, narrow ? 1 : 12, odom_x), odom_x));
        ASSERT_TRUE(harness.wait_until(
            [&] {
                const auto diag = harness.diagnostics();
                return diag.align_runs == before + 1 && diag.registration_attempt &&
                       diag.registration_attempt->sample.stamp_ns == diag.last_cloud_measurement_ns;
            },
            700ms));
        const auto state_count = harness.state_count();
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.state_count() > state_count &&
                       harness.last_state().state == expected_state;
            },
            400ms))
            << harness.last_state().reason;
        const auto diag = harness.diagnostics();
        const auto state = harness.last_state();
        ASSERT_TRUE(diag.registration_attempt);
        const auto rank = diag.registration_attempt->sample.unobservable_count;
        std::printf(
            "D3_GROUND filter=%d narrow=%d weak=%d odom_x=%.6f x=%.6f z=%.6f state=%u valid=%d"
            " cov=%.8f,%.8f,%.8f,%.8f,%.8f,%.8f reason=%s\n",
            filter_enabled, narrow, rank, odom_x, state.x, state.z,
            static_cast<unsigned>(state.state), state.pose_valid, state.covariance[0],
            state.covariance[7], state.covariance[14], state.covariance[21], state.covariance[28],
            state.covariance[35], state.reason.c_str());
        EXPECT_EQ(rank, narrow ? 4 : 3);
        if (allow_motion_exhaustion && (!state.pose_valid || weak_gate_observed)) {
            EXPECT_FALSE(state.pose_valid);
            EXPECT_EQ(state.reason, "weak geometry motion budget exhausted");
            EXPECT_FALSE(diag.last_registration_accepted);
            weak_gate_observed = true;
            const auto tf_before = diag.tf_published;
            EXPECT_FALSE(harness.wait_until(
                [&] { return harness.diagnostics().tf_published > tf_before; }, 150ms));
            return;
        }
        EXPECT_EQ(state.pose_valid, expect_valid);
        EXPECT_NEAR(state.x, odom_x, 0.005);
        EXPECT_NEAR(state.y, 0.0, 0.005);
        if (expect_valid) {
            EXPECT_TRUE(diag.last_registration_accepted);
            EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, diag.last_cloud_measurement_ns);
            EXPECT_NEAR(state.covariance[0], kWeakVariance, 0.005);
            EXPECT_NEAR(state.covariance[7], kWeakVariance, 0.005);
            EXPECT_NEAR(state.covariance[14], kBaseVariance, 0.002);
            EXPECT_NEAR(state.covariance[35], kWeakVariance, 0.005);
            if (!narrow) {
                EXPECT_NEAR(state.covariance[21], kBaseVariance, 0.002);
            } else {
                EXPECT_EQ(state.reason, "insufficient observability");
                EXPECT_GT(state.covariance[21], 0.20);
            }
            if (filter_enabled) {
                EXPECT_GT(state.z, 0.02)
                    << "strong height direction must not use the weak-mode gain";
                EXPECT_LE(state.z, 0.085);
            } else {
                EXPECT_NEAR(state.z, 0.08, 0.005);
            }
            for (int row = 0; row < 6; ++row) {
                for (int col = 0; col < 6; ++col) {
                    if (row != col) {
                        EXPECT_DOUBLE_EQ(state.covariance[row * 6 + col], 0.0);
                    }
                }
            }
        } else {
            EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, 0);
        }
    };
    ASSERT_NO_FATAL_FAILURE(drive_frame(false, false, LocalizationState::STATE_INITIALIZING));
    ASSERT_NO_FATAL_FAILURE(drive_frame(false, false, LocalizationState::STATE_INITIALIZING));
    ASSERT_NO_FATAL_FAILURE(drive_frame(false, true, LocalizationState::STATE_DEGRADED));
    EXPECT_EQ(harness.last_state().reason, "weak registration geometry");
    ASSERT_NO_FATAL_FAILURE(
        drive_frame(true, true, LocalizationState::STATE_DEGRADED, check_motion_gate));
    for (int index = 0; index < 3; ++index) {
        ASSERT_NO_FATAL_FAILURE(
            drive_frame(false, true, LocalizationState::STATE_DEGRADED, check_motion_gate));
    }
    if (check_motion_gate) {
        EXPECT_TRUE(weak_gate_observed);
    } else {
        EXPECT_EQ(harness.last_state().reason, "weak registration geometry");
    }
}

TEST(LocalizationNodeTest, D3GroundRankBoundaryAndPhysicalAxisCovariance) {
    d3_ground_scenario(false);
}

TEST(LocalizationNodeTest, D3EkfDoesNotSuppressObservableHeightOrFreezeOdometry) {
    d3_ground_scenario(true);
}

TEST(LocalizationNodeTest, D3DefaultWeakMotionGateStopsTheSameGroundTrajectory) {
    d3_ground_scenario(false, true);
}

TEST(LocalizationNodeTest, StartupQualityDiagnosticsReportAdmissionAndWarmupSeparately) {
    TempMapDir map(d2_pcd(d3_ground(25, 25)));
    auto overrides = map_overrides(map);
    // Reuse the D3 rank-boundary fixture. Count the actual alignment source
    // points to distinguish a sparse strip from a full ground patch.
    overrides.emplace_back("observability_ratio_threshold", 0.05);
    overrides.emplace_back("max_unobservable_dofs", 3);
    overrides.emplace_back("min_source_points", 100);
    overrides.emplace_back("warmup_frames", 3);
    overrides.emplace_back("lost_timeout_sec", 0.5);
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    NodeHarness harness(overrides, 0ms, 4, false, std::move(aligner));
    D2CloudSender sender(harness, true);
    ASSERT_NO_FATAL_FAILURE(sender.ready());

    AlignResult result;
    result.converged = true;
    result.fitness = 1.0;
    result.inlier_ratio = 0.8;
    result.mean_residual_m = 0.05;
    auto frame = [&](const std::vector<Eigen::Vector3f>& points, bool accepted) {
        const auto before = harness.diagnostics().align_runs;
        registration->set_result(result);
        ASSERT_NO_FATAL_FAILURE(sender.send(points));
        ASSERT_TRUE(harness.wait_until(
            [&] { return harness.diagnostics().align_runs == before + 1; }, 700ms));
        EXPECT_EQ(harness.diagnostics().last_registration_accepted, accepted);
        const auto states = harness.state_count();
        ASSERT_TRUE(harness.wait_until([&] { return harness.state_count() >= states + 3; }, 400ms));
    };
    const auto ground = d3_ground(12, 12);
    const auto strip = d3_ground(12, 1);
    ASSERT_NO_FATAL_FAILURE(frame(ground, false));
    auto diag = harness.diagnostics();
    ASSERT_TRUE(diag.registration_attempt);
    EXPECT_EQ(diag.registration_attempt->sample.unobservable_count, 3);
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(diag.initialization_good_frames, 1);
    EXPECT_EQ(diag.initialization_required_frames, 3);
    EXPECT_TRUE(diag.initialization_registration_detail.empty());
    EXPECT_EQ(harness.last_state().reason, "warming up: 1/3");

    result.mean_residual_m = 0.2;
    result.inlier_ratio = 0.4;
    ASSERT_NO_FATAL_FAILURE(frame(strip, false));
    diag = harness.diagnostics();
    ASSERT_TRUE(diag.registration_attempt);
    EXPECT_EQ(diag.registration_attempt->sample.unobservable_count, 4);
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(diag.initialization_good_frames, 0);
    const auto& quality = diag.initialization_registration_detail;
    EXPECT_NE(quality.find("within acceptance bounds, warmup qualification failed"),
              std::string::npos);
    EXPECT_NE(quality.find("unobservable dofs 4 > 3"), std::string::npos);
    EXPECT_NE(quality.find("source points " +
                           std::to_string(diag.registration_attempt->sample.source_points) +
                           " (required >= 100)"),
              std::string::npos);
    EXPECT_NE(quality.find("residual 0.2 m (required <= 0.15 m)"), std::string::npos);
    EXPECT_NE(quality.find("inlier ratio 0.4 (required >= 0.55)"), std::string::npos);
    EXPECT_EQ(harness.last_state().reason, "waiting for qualifying registration");
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, 0U);

    result.mean_residual_m = 0.35;
    result.inlier_ratio = std::numeric_limits<double>::quiet_NaN();
    const auto correction_stamp = diag.accepted_correction.sample.stamp_ns;
    ASSERT_NO_FATAL_FAILURE(frame(strip, false));
    diag = harness.diagnostics();
    const auto& rejected = diag.initialization_registration_detail;
    EXPECT_EQ(rejected, "registration rejected, residual 0.35 m (acceptance <= 0.3 m), "
                        "invalid inlier ratio");
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, correction_stamp);
    EXPECT_EQ(harness.last_state().reason, "waiting for valid registration");
    EXPECT_FALSE(harness.last_state().pose_valid);

    // Advance past the bad-quality timer with geometrically deficient frames.
    // The frame that enters LOST is not committed, but its measurements are diagnosed.
    result.mean_residual_m = 0.05;
    result.inlier_ratio = 0.8;
    for (int i = 0; i < 8; ++i) {
        ASSERT_NO_FATAL_FAILURE(frame(strip, false));
    }
    ASSERT_NO_FATAL_FAILURE(frame(strip, false));
    diag = harness.diagnostics();
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_EQ(harness.last_state().reason, "initialization timeout");
    EXPECT_NE(diag.initialization_registration_detail.find("unobservable dofs 4 > 3"),
              std::string::npos);
    EXPECT_EQ(diag.initialization_good_frames, 0);
    EXPECT_EQ(diag.initialization_required_frames, 3);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, 0U);

    for (int i = 1; i <= 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(frame(ground, i == 3));
        EXPECT_EQ(harness.diagnostics().initialization_good_frames, i);
        EXPECT_TRUE(harness.diagnostics().initialization_registration_detail.empty());
        if (i < 3) {
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
            EXPECT_EQ(harness.last_state().reason, "initialization timeout");
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.diagnostics().tf_published, 0U);
        }
    }
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_EQ(harness.last_state().reason, "weak registration geometry");
    EXPECT_TRUE(harness.last_state().pose_valid);
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().tf_published > 0; }, 500ms));

    // A relocalization seed can change the global pose, but cannot bypass
    // the rank boundary or publish a correction before completing warmup.
    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    auto request = std::make_shared<Relocalize::Request>();
    request->mode = Relocalize::Request::MODE_GEOMETRIC;
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);
    EXPECT_TRUE(harness.diagnostics().initialization_registration_detail.empty());
    const auto tf_before_seed = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(frame(strip, false));
    diag = harness.diagnostics();
    ASSERT_TRUE(diag.registration_attempt);
    EXPECT_EQ(diag.registration_attempt->sample.unobservable_count, 4);
    EXPECT_NE(diag.initialization_registration_detail.find("unobservable dofs 4 > 3"),
              std::string::npos);
    EXPECT_EQ(diag.initialization_good_frames, 0);
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, 0);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, tf_before_seed);

    ASSERT_NO_FATAL_FAILURE(frame(ground, false));
    diag = harness.diagnostics();
    EXPECT_TRUE(diag.initialization_registration_detail.empty());
    EXPECT_EQ(diag.initialization_good_frames, 1);
    EXPECT_EQ(harness.last_state().reason, "warming up: 1/3");
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, tf_before_seed);
    ASSERT_NO_FATAL_FAILURE(frame(ground, false));
    diag = harness.diagnostics();
    ASSERT_TRUE(diag.registration_attempt);
    EXPECT_EQ(diag.registration_attempt->sample.unobservable_count, 3);
    EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, 0);
    EXPECT_TRUE(diag.initialization_registration_detail.empty());
    EXPECT_EQ(diag.initialization_good_frames, 2);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(diag.tf_published, tf_before_seed);

    ASSERT_NO_FATAL_FAILURE(frame(ground, true));
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_EQ(harness.last_state().reason, "weak registration geometry");
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_GT(harness.diagnostics().accepted_correction.sample.stamp_ns, 0);
}

// Use the real ROS TimeSource subscription; the observer's wall/steady clocks
// are independent. Each tick is acknowledged before its sensor messages.
class C2ReplayScenario {
  public:
    explicit C2ReplayScenario(bool external = false, std::unique_ptr<Aligner> aligner = nullptr,
                              const char* source_override = nullptr,
                              std::string pcd = make_pcd_text(3),
                              const std::vector<rclcpp::Parameter>& additional = {})
        : external_(external), expects_odom_(!external || source_override != nullptr),
          map_(std::move(pcd)), harness_(overrides(map_, external, source_override, additional),
                                         0ms, 4, false, std::move(aligner)) {
        clock_ = harness_.spy().create_publisher<rosgraph_msgs::msg::Clock>("/clock",
                                                                            rclcpp::ClockQoS());
        odom_ = harness_.spy().create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init",
                                                                         rclcpp::SensorDataQoS());
        cloud_ = harness_.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
            "/livox/lidar", rclcpp::SensorDataQoS());
        external_pose_ =
            harness_.spy().create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
                "/localization/external_pose", rclcpp::QoS(20));
        tf_input_ = harness_.spy().create_publisher<tf2_msgs::msg::TFMessage>(
            "/tf", rclcpp::QoS(100).reliable());
        static_input_ = harness_.spy().create_publisher<tf2_msgs::msg::TFMessage>(
            "/tf_static", rclcpp::QoS(1).reliable().transient_local());
        tf_ = harness_.spy().create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf", rclcpp::QoS(100).reliable(),
            [trace = tf_trace_](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
                for (const auto& t : msg->transforms) {
                    if (t.header.frame_id == "map" && t.child_frame_id == "odom") {
                        std::lock_guard<std::mutex> lock(trace->mutex);
                        trace->last = t;
                        ++trace->count;
                    }
                }
            });
    }

    static std::vector<rclcpp::Parameter>
    overrides(const TempMapDir& map, bool external, const char* source_override,
              const std::vector<rclcpp::Parameter>& additional) {
        auto values = map_overrides(map);
        values.emplace_back("use_sim_time", true);
        values.emplace_back("pose_source",
                            source_override ? source_override : (external ? "external" : "lidar"));
        values.insert(values.end(), additional.begin(), additional.end());
        return values;
    }

    static rclcpp::Time stamp(int milliseconds) {
        return rclcpp::Time(static_cast<std::int64_t>(milliseconds) * 1000000, RCL_ROS_TIME);
    }

    void ready() {
        ASSERT_TRUE(harness_.node().get_parameter("use_sim_time").as_bool());
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return clock_->get_subscription_count() > 0 && tf_->get_publisher_count() > 0 &&
                       (!expects_odom_ || odom_->get_subscription_count() > 0) &&
                       (external_ ? external_pose_->get_subscription_count() > 0
                                  : cloud_->get_subscription_count() > 0);
            },
            2000ms));
    }

    void clock(int milliseconds) {
        rosgraph_msgs::msg::Clock value;
        value.clock = stamp(milliseconds);
        const auto deadline = std::chrono::steady_clock::now() + 1500ms;
        while (harness_.node().now().nanoseconds() != stamp(milliseconds).nanoseconds() &&
               std::chrono::steady_clock::now() < deadline) {
            clock_->publish(value);
            std::this_thread::sleep_for(5ms);
        }
        ASSERT_EQ(harness_.node().now().nanoseconds(), stamp(milliseconds).nanoseconds());
        const auto before = harness_.state_count();
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return harness_.state_count() > before &&
                       harness_.last_state().stamp_ns == stamp(milliseconds).nanoseconds();
            },
            700ms));
        milliseconds_ = milliseconds;
        std::printf(
            "C2_CLOCK ros_ns=%" PRId64 " steady_ns=%" PRId64 " state=%u valid=%d\n",
            stamp(milliseconds).nanoseconds(),
            static_cast<std::int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count()),
            static_cast<unsigned>(harness_.last_state().state), harness_.last_state().pose_valid);
    }

    void odom(int milliseconds, double x, double y = 0.0, double z = 0.0,
              const Eigen::Quaterniond& rotation = Eigen::Quaterniond::Identity()) {
        auto msg = make_odom_msg("base_footprint", stamp(milliseconds), x, y);
        msg.pose.pose.position.z = z;
        msg.pose.pose.orientation.x = rotation.x();
        msg.pose.pose.orientation.y = rotation.y();
        msg.pose.pose.orientation.z = rotation.z();
        msg.pose.pose.orientation.w = rotation.w();
        odom_->publish(msg);
    }
    void cloud(int milliseconds, const std::string& frame = "base_footprint") {
        cloud_->publish(make_cloud_msg(frame, stamp(milliseconds), 10));
    }
    void cloud_points(int milliseconds, const std::vector<Eigen::Vector3f>& points) {
        auto msg = make_cloud_msg("base_footprint", stamp(milliseconds), points.size());
        for (std::size_t i = 0; i < points.size(); ++i) {
            std::memcpy(msg.data.data() + i * msg.point_step, points[i].data(), 3 * sizeof(float));
        }
        cloud_->publish(msg);
    }
    void mount(int milliseconds, const std::string& frame, bool is_static) {
        const auto publisher = is_static ? static_input_ : tf_input_;
        ASSERT_TRUE(
            harness_.wait_until([&] { return publisher->get_subscription_count() >= 2; }, 1500ms));
        tf2_msgs::msg::TFMessage message;
        geometry_msgs::msg::TransformStamped t;
        t.header.frame_id = "base_footprint";
        t.header.stamp = stamp(milliseconds);
        t.child_frame_id = frame;
        t.transform.rotation.w = 1.0;
        message.transforms.push_back(t);
        for (int i = 0; i < 3; ++i) {
            publisher->publish(message);
            ASSERT_TRUE(publisher->wait_for_all_acked(300ms));
            std::this_thread::sleep_for(30ms);
        }
    }
    void external_pose(int milliseconds, double x) {
        external_pose_->publish(make_external_pose_msg("map", stamp(milliseconds), x, 0.0));
    }
    void send_odom(int milliseconds, double x, double y = 0.0, double z = 0.0,
                   const Eigen::Quaterniond& rotation = Eigen::Quaterniond::Identity()) {
        const auto before = harness_.diagnostics().odom_processed;
        odom(milliseconds, x, y, z, rotation);
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto d = harness_.diagnostics();
                return d.odom_processed > before &&
                       d.last_odom_measurement_ns == stamp(milliseconds).nanoseconds();
            },
            700ms));
    }
    void send_pair(int milliseconds, double x, const std::string& frame = "base_footprint") {
        ASSERT_NO_FATAL_FAILURE(send_odom(milliseconds, x));
        cloud(milliseconds, frame);
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return harness_.diagnostics().last_cloud_measurement_ns ==
                       stamp(milliseconds).nanoseconds();
            },
            700ms));
    }
    void frame(int milliseconds, double x, unsigned state, bool valid) {
        ASSERT_NO_FATAL_FAILURE(clock(milliseconds));
        const auto before = harness_.diagnostics().align_runs;
        if (external_) {
            external_pose(milliseconds, x);
        } else {
            ASSERT_NO_FATAL_FAILURE(send_pair(milliseconds, x));
        }
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto d = harness_.diagnostics();
                const bool consumed = external_ || d.align_runs == before + 1;
                const bool has_correction = external_ || valid;
                return consumed && (!has_correction || d.accepted_correction.sample.stamp_ns ==
                                                           stamp(milliseconds).nanoseconds());
            },
            1000ms));
        ASSERT_NO_FATAL_FAILURE(observe(state, valid));
        const auto d = harness_.diagnostics();
        if (!external_) {
            if (!valid) {
                EXPECT_EQ(d.accepted_correction.sample.stamp_ns, 0)
                    << "a warmup candidate must not become a trusted correction";
            }
            EXPECT_EQ(d.last_odom_measurement_ns, stamp(milliseconds).nanoseconds());
            EXPECT_EQ(d.last_cloud_measurement_ns, stamp(milliseconds).nanoseconds());
            EXPECT_EQ(d.last_cloud_received_ros_ns, stamp(milliseconds).nanoseconds());
            EXPECT_GT(d.last_cloud_arrival_steady_ns, 0);
            EXPECT_LE(d.last_cloud_arrival_steady_ns, d.last_cloud_processed_steady_ns);
            EXPECT_LE(d.last_odom_arrival_steady_ns, d.last_odom_processed_steady_ns);
        }
        EXPECT_EQ(d.last_state_published_ros_ns, stamp(milliseconds).nanoseconds());
        EXPECT_GT(d.last_state_published_steady_ns, 0);
        std::printf("C2_TIMING epoch=%" PRIu64 " start=%" PRId64 " cloud_stamp=%" PRId64
                    " cloud_arrival=%" PRId64 " cloud_processed=%" PRId64 " state_ros=%" PRId64
                    " state_steady=%" PRId64 " rejected=%" PRIu64 "\n",
                    d.replay_epoch, d.replay_epoch_start_ns, d.last_cloud_measurement_ns,
                    d.last_cloud_arrival_steady_ns, d.last_cloud_processed_steady_ns,
                    d.last_state_published_ros_ns, d.last_state_published_steady_ns,
                    d.replay_rejected_stamps);
        std::printf("C2_FRAME stamp=%" PRId64 " odom_stamp=%" PRId64 " odom_arrival=%" PRId64
                    " odom_processed=%" PRId64 " odom_ros=%" PRId64 " cloud_rx=%" PRId64
                    " correction=%" PRId64 " state_stamp=%" PRId64
                    " state=%u valid=%d warm=%d tf_count=%" PRIu64 "\n",
                    stamp(milliseconds).nanoseconds(), d.last_odom_measurement_ns,
                    d.last_odom_arrival_steady_ns, d.last_odom_processed_steady_ns,
                    d.last_odom_processed_ros_ns, d.last_cloud_received_ros_ns,
                    d.accepted_correction.sample.stamp_ns, harness_.last_state().stamp_ns,
                    static_cast<unsigned>(harness_.last_state().state),
                    harness_.last_state().pose_valid, d.initialization_good_frames, d.tf_published);
    }
    void observe(unsigned state, bool valid) {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                const auto s = harness_.last_state();
                return s.stamp_ns == stamp(milliseconds_).nanoseconds() && s.state == state &&
                       s.pose_valid == valid;
            },
            700ms))
            << harness_.last_state().reason;
    }
    void observe_after_input() {
        const auto before = harness_.state_count();
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                return harness_.state_count() >= before + 3 &&
                       harness_.last_state().stamp_ns == stamp(milliseconds_).nanoseconds();
            },
            700ms));
    }
    void expect_reset(int previous_forward_odom_ms = 0) {
        const auto expected_state = previous_forward_odom_ms > 0
                                        ? LocalizationState::STATE_LOST
                                        : LocalizationState::STATE_INITIALIZING;
        ASSERT_NO_FATAL_FAILURE(observe(expected_state, false));
        const auto d = harness_.diagnostics();
        EXPECT_GT(d.replay_epoch, 0U);
        EXPECT_EQ(d.replay_epoch_start_ns, stamp(milliseconds_).nanoseconds());
        EXPECT_EQ(d.replay_current_odom_measurement_ns, 0);
        EXPECT_EQ(d.last_odom_measurement_ns, stamp(previous_forward_odom_ms).nanoseconds());
        EXPECT_EQ(d.replay_previous_odom_measurement_ns,
                  stamp(previous_forward_odom_ms).nanoseconds());
        if (previous_forward_odom_ms > 0) {
            EXPECT_EQ(harness_.last_state().reason,
                      "odometry stale: node clock discontinuity or rate mismatch");
            std::printf("C2_FORWARD_FAULT previous_odom=%" PRId64 " current_odom=%" PRId64
                        " state=%u valid=%d\n",
                        d.replay_previous_odom_measurement_ns, d.replay_current_odom_measurement_ns,
                        static_cast<unsigned>(harness_.last_state().state),
                        harness_.last_state().pose_valid);
        }
        EXPECT_EQ(d.last_cloud_measurement_ns, 0);
        EXPECT_EQ(d.last_cloud_arrival_steady_ns, 0);
        EXPECT_EQ(d.last_cloud_processed_steady_ns, 0);
        EXPECT_EQ(d.last_tf_measurement_ns, 0);
        EXPECT_EQ(d.last_cloud_received_ros_ns, 0);
        EXPECT_EQ(d.accepted_correction.sample.stamp_ns, 0);
        EXPECT_EQ(d.initialization_good_frames, 0);
        EXPECT_FALSE(d.last_registration_accepted);
        const auto count = d.tf_published;
        std::this_thread::sleep_for(140ms);
        EXPECT_EQ(harness_.diagnostics().tf_published, count);
    }
    void wait_tf(int milliseconds, double x, int publication_ms = -1) {
        ASSERT_TRUE(harness_.wait_until(
            [&] {
                std::lock_guard<std::mutex> lock(tf_trace_->mutex);
                return tf_trace_->count > 0 &&
                       rclcpp::Time(tf_trace_->last.header.stamp).nanoseconds() ==
                           stamp(milliseconds).nanoseconds();
            },
            1000ms));
        std::lock_guard<std::mutex> lock(tf_trace_->mutex);
        EXPECT_NEAR(tf_trace_->last.transform.translation.x, x, 1e-6);
        const auto d = harness_.diagnostics();
        EXPECT_EQ(d.last_tf_measurement_ns, stamp(milliseconds).nanoseconds());
        EXPECT_EQ(d.last_tf_published_ros_ns,
                  stamp(publication_ms < 0 ? milliseconds : publication_ms).nanoseconds());
        EXPECT_GT(d.last_tf_published_steady_ns, 0);
        std::printf("C2_TF stamp=%" PRId64 " x=%.6f observed_count=%zu published_ros=%" PRId64
                    " published_steady=%" PRId64 "\n",
                    stamp(milliseconds).nanoseconds(), tf_trace_->last.transform.translation.x,
                    tf_trace_->count, d.last_tf_published_ros_ns, d.last_tf_published_steady_ns);
    }
    NodeHarness& harness() { return harness_; }

  private:
    bool external_;
    bool expects_odom_;
    TempMapDir map_;
    NodeHarness harness_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr external_pose_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_input_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_input_;
    struct TfTrace {
        std::mutex mutex;
        geometry_msgs::msg::TransformStamped last;
        std::size_t count{0};
    };
    std::shared_ptr<TfTrace> tf_trace_{std::make_shared<TfTrace>()};
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
    int milliseconds_{0};
};

std::vector<Eigen::Vector3f> round_two_walls() {
    // Opposing planes distinguish both translations from yaw about the base.
    // D2's more distant patches are useful for point counts but can couple y and yaw.
    std::vector<Eigen::Vector3f> points;
    for (int i = -8; i <= 8; ++i) {
        for (int j = -8; j <= 8; ++j) {
            const float a = 0.25F * i;
            const float b = 0.25F * j;
            points.emplace_back(-3.8F, a, b);
            points.emplace_back(3.8F, a, b);
            points.emplace_back(a, -3.5F, b);
            points.emplace_back(a, 3.5F, b);
            points.emplace_back(a, b, 1.9F);
        }
    }
    return points;
}

std::string round_two_map() {
    auto points = d3_ground(35, 25);
    const auto walls = round_two_walls();
    points.insert(points.end(), walls.begin(), walls.end());
    return d2_pcd(points);
}

std::vector<rclcpp::Parameter> round_two_observability() {
    // Keep the ground-only horizontal modes weak while the orthogonal wall fixture is strong.
    return {rclcpp::Parameter("observability_ratio_threshold", 0.02),
            rclcpp::Parameter("max_unobservable_dofs", 3),
            rclcpp::Parameter("min_source_points", 100)};
}

AlignResult round_two_scan(const Eigen::Vector3d& position) {
    AlignResult result;
    result.converged = true;
    result.fitness = 1.0;
    result.inlier_ratio = 0.90;
    result.mean_residual_m = 0.05;
    result.transform.translation() = position;
    return result;
}

void round_two_observe_scan(C2ReplayScenario& replay, int scan_stamp,
                            const std::vector<Eigen::Vector3f>& points) {
    auto& harness = replay.harness();
    const auto runs_before = harness.diagnostics().align_runs;
    replay.cloud_points(scan_stamp, points);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_cloud_measurement_ns ==
                   replay.stamp(scan_stamp).nanoseconds();
        },
        700ms));
    // A fault may legitimately prevent alignment. Its state must still reach the public topic.
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto d = harness.diagnostics();
            return d.align_runs > runs_before ||
                   harness.last_state().state == LocalizationState::STATE_LOST;
        },
        1000ms));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
}

TEST(LocalizationNodeTest, Issue31RoundFiveFineMapNeedsVisibleGeometryAndDistinctWarmupScans) {
    std::vector<Eigen::Vector3f> wall_patch;
    std::vector<Eigen::Vector3f> facing_wall;
    std::vector<Eigen::Vector3f> corner;
    for (int i = 0; i < 11; ++i) {
        for (int j = 0; j < 11; ++j) {
            const float x = 1.0F + 0.04F * i;
            const float y = -0.20F + 0.04F * i;
            const float z = 0.04F * j;
            wall_patch.emplace_back(1.4F, -0.075F + 0.015F * i, 0.125F + 0.015F * j);
            facing_wall.emplace_back(1.4F, y, z);
            corner.emplace_back(x, 0.22F, z);
            corner.emplace_back(x, y, 0.42F);
        }
    }
    auto hidden_corner = corner;
    for (auto& point : hidden_corner) {
        point.x() = -point.x();
    }
    auto weak_scan = wall_patch;
    weak_scan.insert(weak_scan.end(), hidden_corner.begin(), hidden_corner.end());
    auto strong_scan = facing_wall;
    strong_scan.insert(strong_scan.end(), corner.begin(), corner.end());
    auto prior = strong_scan;
    prior.insert(prior.end(), hidden_corner.begin(), hidden_corner.end());
    auto backend = std::make_unique<RegistrationResultAligner>();
    backend->set_result(round_two_scan(Eigen::Vector3d::Zero()));
    const std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter("voxel_leaf_m", 0.0),
        rclcpp::Parameter("map_voxel_leaf_m", 2.0),
        rclcpp::Parameter("map_warmup_voxel_leaf_m", 0.06),
        rclcpp::Parameter("fov_horizontal_deg", 30.0),
        rclcpp::Parameter("observability_ratio_threshold", 0.01),
        rclcpp::Parameter("max_unobservable_dofs", 3),
        rclcpp::Parameter("min_source_points", 100),
        rclcpp::Parameter("registration_trace_enabled", true),
    };
    C2ReplayScenario replay(false, std::move(backend), nullptr, d2_pcd(prior), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto feed = [&](int stamp, const std::vector<Eigen::Vector3f>& points) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, points));
    };

    ASSERT_NO_FATAL_FAILURE(feed(3000, weak_scan));
    const auto weak = harness.diagnostics();
    ASSERT_TRUE(weak.registration_trace);
    EXPECT_EQ(weak.registration_trace->source_profile.raw_points, weak_scan.size());
    EXPECT_EQ(weak.registration_trace->source_profile.crop_points, wall_patch.size());
    EXPECT_GT(weak.registration_trace->refined_target_points, 0U);
    EXPECT_FALSE(weak.registration_trace->refined_map_used);
    ASSERT_EQ(weak.registration_trace->refined_weak_dofs, 3);
    EXPECT_EQ(weak.initialization_good_frames, 0);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(weak.tf_published, 0U);

    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    auto request = std::make_shared<Relocalize::Request>();
    request->mode = Relocalize::Request::MODE_GEOMETRIC;
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);

    for (int stamp : {3100, 3200, 3300}) {
        ASSERT_NO_FATAL_FAILURE(feed(stamp, strong_scan));
        const auto diag = harness.diagnostics();
        ASSERT_TRUE(diag.registration_trace);
        EXPECT_TRUE(diag.registration_trace->refined_map_used);
        EXPECT_GT(diag.registration_trace->coarse_weak_dofs, 3);
        EXPECT_LE(diag.registration_trace->refined_weak_dofs, 3);
        EXPECT_EQ(diag.registration_trace->cloud_stamp_ns, replay.stamp(stamp).nanoseconds());
        if (stamp < 3300) {
            EXPECT_EQ(diag.initialization_good_frames, (stamp - 3000) / 100);
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(diag.tf_published, 0U);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3300).nanoseconds());
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3300, 0.0));
}

TEST(LocalizationNodeTest, Issue31RoundFiveBurstConsumesFreshPairsAndStopsAfterWarmup) {
    TempMapDir map;
    auto overrides = map_overrides(map);
    overrides.emplace_back("align_rate_hz", 5.0);
    overrides.emplace_back("align_weak_burst_rate_hz", 12.0);
    overrides.emplace_back("warmup_frames", 4);
    overrides.emplace_back("registration_trace_enabled", true);
    NodeHarness harness(overrides, 0ms);
    SteadyRosClock clock(harness);

    auto next_cloud = std::chrono::steady_clock::now();
    std::optional<LocalizationNode::RegistrationTrace> previous;
    auto publish_and_check = [&] {
        publish_alignment_test_inputs(harness, next_cloud);
        const auto trace = harness.diagnostics().registration_trace;
        if (!trace || (previous && previous->cloud_stamp_ns == trace->cloud_stamp_ns)) {
            return;
        }
        if (previous) {
            EXPECT_GT(trace->cloud_stamp_ns, previous->cloud_stamp_ns);
            const auto gap =
                std::chrono::nanoseconds(trace->dispatch_steady_ns - previous->dispatch_steady_ns);
            if (trace->burst_dispatch) {
                EXPECT_GE(gap, 83ms);
            } else {
                EXPECT_GE(gap, 200ms);
            }
        }
        previous = trace;
    };
    harness.drive(1400ms, 5ms, [&](std::int64_t) { publish_and_check(); });
    EXPECT_TRUE(harness.last_state().pose_valid);
    const auto warm = harness.diagnostics();
    EXPECT_GT(warm.burst_align_runs, 0U);

    harness.drive(1200ms, 5ms, [&](std::int64_t) { publish_and_check(); });
    const auto healthy = harness.diagnostics();
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(healthy.burst_align_runs, warm.burst_align_runs);
    EXPECT_GE(healthy.align_runs - warm.align_runs, 3U);
    EXPECT_LE(healthy.align_runs - warm.align_runs, 7U);
    EXPECT_GT(healthy.replaced_paired_clouds, warm.replaced_paired_clouds);
    EXPECT_EQ(healthy.expired_unpaired_clouds, 0U);
}

TEST(LocalizationNodeTest, Issue31RoundFiveBriefStrongGeometryDoesNotEndBurstEarly) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    aligner->set_result(round_two_scan(Eigen::Vector3d::Zero()));
    auto overrides = round_two_observability();
    overrides.emplace_back("align_weak_burst_rate_hz", 12.0);
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto strong = round_two_walls();
    const auto weak = d3_ground(25, 20);
    const auto feed = [&](int stamp, const auto& points) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, points));
    };
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(feed(stamp, strong));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(feed(3300, weak));
    ASSERT_TRUE(harness.diagnostics().registration_trace);
    EXPECT_EQ(harness.diagnostics().registration_trace->constraint, "weak");

    bool burst_after_strong = false;
    for (int stamp = 3400; stamp <= 4100; stamp += 100) {
        ASSERT_NO_FATAL_FAILURE(feed(stamp, strong));
        const auto trace = harness.diagnostics().registration_trace;
        ASSERT_TRUE(trace);
        EXPECT_EQ(trace->cloud_stamp_ns, replay.stamp(stamp).nanoseconds());
        EXPECT_EQ(trace->constraint, "sufficient");
        burst_after_strong |= trace->burst_after_weak_geometry;
    }
    EXPECT_TRUE(burst_after_strong);
    ASSERT_NO_FATAL_FAILURE(feed(4200, strong));
    ASSERT_TRUE(harness.diagnostics().registration_trace);
    EXPECT_FALSE(harness.diagnostics().registration_trace->burst_dispatch);
    EXPECT_TRUE(harness.last_state().pose_valid);
}

// Round 7 official225, 0.10 m, in arrival order up to the two unsafe publications.
// Raw XY from the registration trace and sampled odometry, recentered and rotated
// into the fixture axes (225 degrees), timestamps rounded to ms. Recreate the
// constraint classes with walls instead of depending on GICP scheduling.
void round_seven_extrapolation(bool accelerated) {
    enum class Input { Odom, Sufficient, Weak };
    struct Event {
        int stamp;
        double x;
        double y;
        Input input;
    };
    const Event common[] = {
        {4613, 0.000000, -0.000000, Input::Odom},       {4712, 0.034195, 0.015402, Input::Odom},
        {4650, -0.000003, 0.000001, Input::Sufficient}, {4812, 0.074900, 0.034872, Input::Odom},
        {4752, 0.052543, 0.030889, Input::Sufficient},  {4911, 0.094095, 0.045664, Input::Odom},
        {4852, 0.103299, 0.072335, Input::Sufficient},  {5017, 0.128635, 0.041877, Input::Odom},
        {4954, 0.151328, 0.096334, Input::Sufficient},  {5116, 0.146255, 0.024267, Input::Odom},
    };
    const Event normal[] = {
        {5054, 0.201371, 0.109692, Input::Sufficient}, {5216, 0.160207, -0.007959, Input::Odom},
        {5156, 0.255349, 0.129372, Input::Sufficient}, {5315, 0.182446, -0.019188, Input::Odom},
        {5256, 0.304376, 0.175023, Input::Sufficient}, {5421, 0.174444, -0.019998, Input::Odom},
        {5358, 0.345367, 0.200054, Input::Sufficient}, {5520, 0.224297, -0.031719, Input::Odom},
        {5458, 0.377432, 0.212533, Input::Sufficient}, {5621, 0.230950, -0.050848, Input::Odom},
        {5560, 0.416598, 0.237400, Input::Sufficient}, {5719, 0.232458, -0.060893, Input::Odom},
        {5660, 0.445756, 0.250765, Input::Weak},       {5824, 0.148616, -0.074938, Input::Odom},
        {5762, 0.466819, 0.257671, Input::Weak},       {5924, 0.000027, -0.031299, Input::Odom},
        {5862, 0.484633, 0.265210, Input::Sufficient}, {6025, -0.226776, 0.011788, Input::Odom},
        {5964, 0.502127, 0.294171, Input::Weak},       {6126, -0.466074, 0.085001, Input::Odom},
    };
    const Event fast[] = {
        {5054, 0.201371, 0.109692, Input::Sufficient},
        {5216, 0.160207, -0.007959, Input::Odom},
        {5315, 0.182446, -0.019188, Input::Odom},
        {5256, 0.302176, 0.169939, Input::Sufficient},
        {5421, 0.174444, -0.019998, Input::Odom},
        {5520, 0.224297, -0.031719, Input::Odom},
        {5458, 0.381789, 0.203470, Input::Sufficient},
        {5621, 0.230950, -0.050848, Input::Odom},
        {5560, 0.415792, 0.227242, Input::Sufficient},
        {5719, 0.232458, -0.060893, Input::Odom},
        {5824, 0.148616, -0.074938, Input::Odom},
        {5762, 0.467722, 0.266662, Input::Sufficient},
        {5924, 0.000027, -0.031299, Input::Odom},
        {6025, -0.226776, 0.011788, Input::Odom},
    };
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto feed = [&](const Event& e) {
        SCOPED_TRACE(e.stamp);
        if (e.input == Input::Odom) {
            ASSERT_NO_FATAL_FAILURE(replay.clock(e.stamp));
            ASSERT_NO_FATAL_FAILURE(replay.send_odom(e.stamp, e.x, e.y));
            return;
        }
        const Eigen::Vector3d position(e.x, e.y, 0.0);
        backend->set_result(round_two_scan(position));
        auto scan = round_two_walls();
        if (e.input == Input::Weak) {
            scan.erase(std::remove_if(scan.begin(), scan.end(),
                                      [](const auto& p) { return std::abs(p.y()) == 3.5F; }),
                       scan.end());
        }
        for (auto& p : scan) {
            p -= position.cast<float>();
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, e.stamp, scan));
        const auto trace = harness.diagnostics().registration_trace;
        ASSERT_TRUE(trace);
        ASSERT_EQ(trace->cloud_stamp_ns, replay.stamp(e.stamp).nanoseconds());
        EXPECT_EQ(trace->constraint, e.input == Input::Weak ? "weak" : "sufficient");
    };
    for (const auto& e : common) {
        ASSERT_NO_FATAL_FAILURE(feed(e));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    if (accelerated) {
        for (const auto& e : fast) {
            ASSERT_NO_FATAL_FAILURE(feed(e));
        }
    } else {
        for (const auto& e : normal) {
            ASSERT_NO_FATAL_FAILURE(feed(e));
        }
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_FALSE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_GT(harness.diagnostics().odometry_conflict_boundary_ns, 0);
    const auto count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().tf_published, count);
}

TEST(LocalizationNodeTest, Issue31RoundSevenWeakProjection) {
    ASSERT_NO_FATAL_FAILURE(round_seven_extrapolation(false));
}

TEST(LocalizationNodeTest, Issue31RoundSevenFirstOpposition) {
    ASSERT_NO_FATAL_FAILURE(round_seven_extrapolation(true));
}

TEST(LocalizationNodeTest, Issue31RoundSevenSingleErrorDoesNotBlockFastDelayedTurns) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    const auto drive = [&](int time, double distance, double yaw) {
        const Eigen::Quaterniond rotation(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
        position += rotation * Eigen::Vector3d(distance, 0.0, 0.0);
        ASSERT_NO_FATAL_FAILURE(replay.clock(time));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(time, position.x(), position.y(), 0.0, rotation));
    };
    const auto scan = [&](int time, Eigen::Vector3d mapped, double yaw) {
        auto result = round_two_scan(mapped);
        result.transform.linear() =
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        backend->set_result(result);
        auto scene = round_two_walls();
        for (auto& point : scene) {
            point = (result.transform.inverse() * point.cast<double>()).cast<float>();
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, time, scene));
        EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
        if (time >= 3200) {
            const auto state = harness.last_state();
            EXPECT_TRUE(state.pose_valid) << state.reason;
            if (state.state == LocalizationState::STATE_OK) {
                // 90% inliers, 5 cm residual, 30 cm degraded residual boundary.
                EXPECT_NEAR(state.confidence, 0.90 * (1.0 - 0.05 / 0.60), 1e-8);
                EXPECT_NEAR(state.covariance[0], 0.05 * 0.05 / 0.90, 1e-8);
                EXPECT_NEAR(state.covariance[7], 0.05 * 0.05 / 0.90, 1e-8);
            }
        }
    };
    for (int t : {3000, 3100, 3200, 3300, 3400}) {
        ASSERT_NO_FATAL_FAILURE(drive(t, 0.0, 0.0));
        ASSERT_NO_FATAL_FAILURE(scan(t, position, 0.0));
    }
    // Shadow counterexample: 3 cm forward reported as 5 cm backward, then
    // accelerate at 8 m/s^2, reaching the 2.5 m/s envelope within 0.3 s.
    ASSERT_NO_FATAL_FAILURE(drive(3500, 0.03, 0.0));
    ASSERT_NO_FATAL_FAILURE(scan(3500, {-0.05, 0.0, 0.0}, 0.0));
    ASSERT_NO_FATAL_FAILURE(drive(3600, 0.07, 0.0));
    ASSERT_NO_FATAL_FAILURE(drive(3700, 0.15, 0.0));
    ASSERT_NO_FATAL_FAILURE(drive(3800, 0.2275, 0.0));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_DEGRADED, true));
    ASSERT_NO_FATAL_FAILURE(scan(3800, position, 0.0));
    // Delay each scan by one odometry interval while turning and braking.
    double yaw = 0.0;
    int time = 3800;
    ASSERT_NO_FATAL_FAILURE(drive(3900, 0.25, yaw));
    for (double distance : {0.25, 0.25, 0.23, 0.16, 0.08, 0.0}) {
        time += 100;
        const Eigen::Vector3d prior = position;
        ASSERT_NO_FATAL_FAILURE(drive(time + 100, distance, yaw + 0.24));
        ASSERT_NO_FATAL_FAILURE(scan(time, prior, yaw));
        yaw += 0.24;
    }
}

TEST(LocalizationNodeTest, Issue31RoundSevenDriftClearsOnlyAfterFreshAgreement) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto sample = [&](int time, double x, double offset) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(time));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(time, x));
        auto scene = round_two_walls();
        for (auto& point : scene) {
            point.x() -= static_cast<float>(x + offset);
        }
        backend->set_result(round_two_scan({x + offset, 0.0, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, time, scene));
    };
    // Continuous 2.5 m/s travel with one erroneous shared endpoint. Its opposite
    // residuals on the adjacent intervals must not count as persistent drift.
    for (int i = 0; i <= 9; ++i) {
        ASSERT_NO_FATAL_FAILURE(sample(3000 + i * 100, 0.25 * (i - 6), i == 5 ? -0.08 : 0.0));
        EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
        if (i >= 2) {
            EXPECT_TRUE(harness.last_state().pose_valid);
        }
    }
    ASSERT_NO_FATAL_FAILURE(sample(4100, 1.25, -0.08));
    ASSERT_NO_FATAL_FAILURE(sample(4300, 1.75, -0.16));
    ASSERT_TRUE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_NO_FATAL_FAILURE(replay.clock(4400));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(4400, 2.0));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_DEGRADED, false));
    const auto count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(sample(4500, 2.25, -0.16));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().tf_published, count);
    ASSERT_NO_FATAL_FAILURE(sample(4600, 2.5, -0.16));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    EXPECT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(4600, -0.16));
}

TEST(LocalizationNodeTest, Issue31RoundSevenSparseScanInterruptsDriftEvidence) {
    class SparseAligner : public RegistrationResultAligner {
      public:
        // Use the production GICP neighbourhood size to exercise the early exit.
        std::size_t minimum_input_points() const override { return 20; }
    };
    auto aligner = std::make_unique<SparseAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto sample = [&](int time, double offset) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(time));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(time, 0.0));
        auto scene = round_two_walls();
        for (auto& point : scene) {
            point.x() -= static_cast<float>(offset);
        }
        backend->set_result(round_two_scan({offset, 0.0, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, time, scene));
    };
    for (int t : {3000, 3100, 3200, 3300}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.0));
    }
    // One 8 cm drift before a cloud rejected without invoking the aligner.
    ASSERT_NO_FATAL_FAILURE(sample(3500, 0.08));
    ASSERT_NO_FATAL_FAILURE(replay.clock(3600));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3600, 0.0));
    auto sparse = round_two_walls();
    sparse.resize(10);
    replay.cloud_points(3600, sparse);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto trace = harness.diagnostics().registration_trace;
            return trace && trace->cloud_stamp_ns == replay.stamp(3600).nanoseconds() &&
                   trace->constraint == "rejected";
        },
        700ms));
    // The first new sample must only seed a fresh interval.
    ASSERT_NO_FATAL_FAILURE(sample(3700, 0.16));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_NO_FATAL_FAILURE(sample(3900, 0.24));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_NO_FATAL_FAILURE(sample(4100, 0.32));
    EXPECT_TRUE(harness.diagnostics().odometry_motion_disagrees);
}

TEST(LocalizationNodeTest, Issue31RoundSevenCoarseWallNoiseDoesNotConfirmDrift) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    // c-180-wrap-drive-1: recentered XY and rounded intervals from the two
    // corrections preceding the false rejection. Reproduce their point-to-plane
    // noise scale with symmetric offsets on the wall fixture.
    const auto sample = [&](int t, double x, double y, double mx, double my, double noise) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(t, x, y));
        auto scene = round_two_walls();
        backend->set_result(round_two_scan({mx, my, 0.0}));
        for (std::size_t i = 0; i < scene.size(); ++i) {
            // Invert the MAD scale in assess_spatial_modes. Each group of five
            // points contains opposing X walls, Y walls and the ceiling.
            const int axis = static_cast<int>((i % 5) / 2);
            scene[i][axis] += static_cast<float>((i % 2 ? noise : -noise) / 1.4826);
            scene[i] -= Eigen::Vector3f(static_cast<float>(mx), static_cast<float>(my), 0.0F);
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, t, scene));
        const auto trace = harness.diagnostics().registration_trace;
        ASSERT_TRUE(trace);
        ASSERT_EQ(trace->constraint, "sufficient");
        EXPECT_NEAR(trace->spatial_residual_noise_m, noise, 0.002);
    };
    for (int t : {3036, 3136, 3236, 3338}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.0, 0.0, 0.0, 0.0, 0.0647));
    }
    ASSERT_NO_FATAL_FAILURE(sample(3540, 0.0009, -0.0005, -0.0106, 0.0556, 0.0747));
    ASSERT_NO_FATAL_FAILURE(sample(3740, 0.0282, 0.0102, 0.0520, 0.1050, 0.0705));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_NO_FATAL_FAILURE(replay.clock(3904));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3904, 0.105, 0.055));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_TRUE(harness.last_state().pose_valid);
}

TEST(LocalizationNodeTest, Issue31ConfidenceOfficial225BeforeConflictConfirmation) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    overrides.emplace_back("lidar_timeout_sec", 2.5);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();

    // Round 7 official225 0.10 m: latest odometry available at each committed
    // cloud, XY recentered as in round_seven_extrapolation, stamps rounded to
    // ms. Use the recorded plane noise and the final registration's rounded
    // quality. The later 5256 ms result must not be visible to the publisher.
    constexpr double kResidual = 0.0537;
    struct Pair {
        int odom_ms;
        double x, y;
        int cloud_ms;
        double mx, my, noise;
    };
    const Pair frames[] = {
        {4408, -0.074310, -0.042900, 4348, -0.150966, -0.075498, 0.040947},
        {4507, -0.042710, -0.022943, 4448, -0.102119, -0.028823, 0.028558},
        {4613, 0.000000, 0.000000, 4550, -0.048871, -0.002638, 0.043118},
        {4712, 0.034195, 0.015402, 4650, -0.000003, 0.000001, 0.050202},
        {4812, 0.074900, 0.034872, 4752, 0.052543, 0.030889, 0.033616},
        {4911, 0.094095, 0.045664, 4852, 0.103299, 0.072335, 0.041285},
        {5017, 0.128635, 0.041877, 4954, 0.151328, 0.096334, 0.043495},
        {5116, 0.146255, 0.024267, 5054, 0.201371, 0.109692, 0.045111},
    };
    ASSERT_NO_FATAL_FAILURE(replay.clock(4307));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(4307, -0.111292, -0.067779));
    for (const auto& frame : frames) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(frame.odom_ms));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(frame.odom_ms, frame.x, frame.y));
        auto result = round_two_scan({frame.mx, frame.my, 0.0});
        result.mean_residual_m = kResidual;
        result.inlier_ratio = 1.0;
        backend->set_result(result);
        auto scene = round_two_walls();
        for (std::size_t i = 0; i < scene.size(); ++i) {
            // Same five-plane MAD fixture as the coarse-wall regression.
            scene[i][(i % 5) / 2] += static_cast<float>((i % 2 ? 1 : -1) * frame.noise / 1.4826);
            scene[i] -= Eigen::Vector3f(frame.mx, frame.my, 0.0F);
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, frame.cloud_ms, scene));
    }
    const auto early = harness.last_state();
    ASSERT_NO_FATAL_FAILURE(replay.clock(5220));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(5216, 0.160207, -0.007959));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    const auto first = harness.last_state();
    ASSERT_NO_FATAL_FAILURE(replay.clock(5380));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(5315, 0.182446, -0.019188));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    const auto peak = harness.last_state();
    ASSERT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(5054).nanoseconds());
    EXPECT_TRUE(peak.pose_valid);
    EXPECT_EQ(peak.state, LocalizationState::STATE_OK);
    EXPECT_EQ(peak.stamp_ns, replay.stamp(5380).nanoseconds());
    EXPECT_LT(first.confidence, early.confidence);
    EXPECT_LT(peak.confidence, first.confidence);
    EXPECT_LT(peak.confidence, 0.8);
    EXPECT_GT(peak.covariance[0], first.covariance[0]);
    EXPECT_GT(peak.covariance[7], first.covariance[7]);
    EXPECT_NEAR(peak.covariance[14], kResidual * kResidual, 1e-8);
    EXPECT_DOUBLE_EQ(peak.covariance[1], 0.0);
    std::printf("CONFIDENCE_R7 early=%.6f first=%.6f peak=%.6f xx=%.8f yy=%.8f\n", early.confidence,
                first.confidence, peak.confidence, peak.covariance[0], peak.covariance[7]);
    // A newer publication clock with no new odometry must not invent more travel.
    ASSERT_NO_FATAL_FAILURE(replay.clock(5400));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, peak.confidence);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[0], peak.covariance[0]);
}

TEST(LocalizationNodeTest, Issue31ConfidenceUsesMeasuredDriftOnlyAndClearsOnRecovery) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("lidar_timeout_sec", 1.0);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto sample = [&](int t, double offset, bool weak = false) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(t, 0.0));
        backend->set_result(round_two_scan({0.0, offset, 0.0}));
        auto scene = round_two_walls();
        if (weak) {
            scene.erase(std::remove_if(scene.begin(), scene.end(),
                                       [](const auto& p) { return std::abs(p.y()) == 3.5F; }),
                        scene.end());
        }
        for (auto& p : scene) {
            p.y() -= static_cast<float>(offset);
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, t, scene));
    };
    const auto hold = [&](int t) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(t, 0.0));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    };
    for (int t : {3000, 3100, 3200, 3300, 3400, 3500}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.0));
    }
    const auto baseline = harness.last_state();
    ASSERT_TRUE(baseline.pose_valid);
    ASSERT_NO_FATAL_FAILURE(hold(3700));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[7], baseline.covariance[7]);

    // A steady 0.2 m/s discrepancy along map Y for three disjoint intervals.
    for (int i = 0; i <= 3; ++i) {
        ASSERT_NO_FATAL_FAILURE(sample(3800 + 100 * i, i * 0.02));
    }
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    ASSERT_NO_FATAL_FAILURE(hold(4300));
    const auto drift = harness.last_state();
    ASSERT_TRUE(drift.pose_valid);
    EXPECT_EQ(drift.state, LocalizationState::STATE_OK);
    EXPECT_DOUBLE_EQ(drift.covariance[0], baseline.covariance[0]);
    EXPECT_NEAR(drift.covariance[7], baseline.covariance[7] + 0.04 * 0.04, 1e-8);
    EXPECT_LT(drift.confidence, baseline.confidence);
    ASSERT_NO_FATAL_FAILURE(sample(4400, 0.06));
    ASSERT_NO_FATAL_FAILURE(hold(4500));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[7], baseline.covariance[7]);

    // Weak geometry retains its original discount. No drift penalty is carried
    // across the weak scan or the first subsequent strong confirmations.
    ASSERT_NO_FATAL_FAILURE(sample(4600, 0.06, true));
    ASSERT_NO_FATAL_FAILURE(hold(4700));
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_NEAR(harness.last_state().confidence, baseline.confidence * 0.5, 1e-8);
    EXPECT_GT(harness.last_state().covariance[7], baseline.covariance[7]);
    for (int t : {4800, 4900, 5000}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.06));
    }
    ASSERT_NO_FATAL_FAILURE(hold(5100));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[7], baseline.covariance[7]);
    ASSERT_NO_FATAL_FAILURE(hold(5600));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, 0.0);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[7], 1000.0);
}

TEST(LocalizationNodeTest, Issue31ConfidenceSparseInputAndRelocalizationBreakHistory) {
    class MinimumAligner : public RegistrationResultAligner {
      public:
        std::size_t minimum_input_points() const override { return 20; }
    };
    auto aligner = std::make_unique<MinimumAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    // Isolate the drift reset from the normal multi-frame health recovery discount.
    overrides.emplace_back("recover_frames", 1);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto sample = [&](int t, double offset) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        const double x = (t - 3000) * 0.0001; // Steady 0.1 m/s travel.
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(t, x));
        auto scene = round_two_walls();
        backend->set_result(round_two_scan({x + offset, 0.0, 0.0}));
        for (auto& p : scene) {
            p.x() -= static_cast<float>(x + offset);
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, t, scene));
    };
    const auto extrapolate = [&](int t) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(t, (t - 3000) * 0.0001));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        ASSERT_TRUE(harness.last_state().pose_valid);
    };
    for (int t : {3000, 3100, 3200, 3300, 3400, 3500}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.0));
    }
    const auto baseline = harness.last_state();
    ASSERT_NO_FATAL_FAILURE(extrapolate(3550));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    ASSERT_NO_FATAL_FAILURE(sample(3600, 0.02));
    ASSERT_NO_FATAL_FAILURE(sample(3700, 0.04));
    ASSERT_NO_FATAL_FAILURE(extrapolate(3750));
    auto sparse = round_two_walls();
    sparse.resize(10);
    replay.cloud_points(3750, sparse);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto trace = harness.diagnostics().registration_trace;
            return trace && trace->cloud_stamp_ns == replay.stamp(3750).nanoseconds() &&
                   trace->constraint == "rejected";
        },
        700ms));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, 0.0);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[0], 1000.0);
    ASSERT_NO_FATAL_FAILURE(sample(3800, 0.06));
    ASSERT_NO_FATAL_FAILURE(extrapolate(3850));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    ASSERT_NO_FATAL_FAILURE(sample(3900, 0.08));
    ASSERT_NO_FATAL_FAILURE(sample(4000, 0.10));
    ASSERT_NO_FATAL_FAILURE(sample(4100, 0.12));
    ASSERT_NO_FATAL_FAILURE(extrapolate(4150));
    EXPECT_LT(harness.last_state().confidence, baseline.confidence);

    using Service = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Service>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    auto request = std::make_shared<Service::Request>();
    request->mode = Service::Request::MODE_GEOMETRIC;
    request->initial_pose.pose.position.x = 0.115;
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);
    for (int t : {4200, 4300, 4400}) {
        ASSERT_NO_FATAL_FAILURE(sample(t, 0.0));
    }
    ASSERT_NO_FATAL_FAILURE(extrapolate(4500));
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, baseline.confidence);
    EXPECT_DOUBLE_EQ(harness.last_state().covariance[0], baseline.covariance[0]);
}

TEST(LocalizationNodeTest, Issue31RoundSixStrongScansExposeUntrustedOdometryExtrapolation) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* backend = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto scene = round_two_walls();
    const auto observe = [&](int stamp, double odom_x, double mapped_x) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, odom_x));
        backend->set_result(round_two_scan({mapped_x, 0.0, 0.0}));
        auto scan = scene;
        for (auto& point : scan) {
            point.x() -= static_cast<float>(mapped_x);
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, scan));
        const auto trace = harness.diagnostics().registration_trace;
        ASSERT_TRUE(trace);
        EXPECT_EQ(trace->cloud_stamp_ns, replay.stamp(stamp).nanoseconds());
        EXPECT_EQ(trace->constraint, "sufficient");
    };

    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(observe(stamp, 0.0, 0.0));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(observe(3300, -0.04, 0.005));
    const auto anchor = harness.diagnostics().independent_correction_stamp_ns;
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    ASSERT_NO_FATAL_FAILURE(replay.clock(3360));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3360, -0.10));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_DEGRADED, true));
    EXPECT_EQ(harness.last_state().reason,
              "odometry extrapolation following a conflicting registration");
    EXPECT_LT(harness.last_state().confidence, 0.8);
    EXPECT_EQ(harness.diagnostics().odometry_conflict_boundary_ns, 0);

    ASSERT_NO_FATAL_FAILURE(observe(3400, -0.12, 0.010));
    ASSERT_TRUE(harness.diagnostics().odometry_motion_disagrees);
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, anchor);
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_LT(harness.last_state().confidence, 0.8);

    ASSERT_NO_FATAL_FAILURE(replay.clock(3500));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3500, -0.19));
    const auto boundary = harness.diagnostics();
    EXPECT_EQ(boundary.odometry_conflict_boundary_ns, replay.stamp(3500).nanoseconds());
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_DEGRADED, false));
    EXPECT_EQ(harness.last_state().reason,
              "odometry extrapolation contradicts independent geometry");
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().tf_published, boundary.tf_published);
    EXPECT_DOUBLE_EQ(harness.last_state().confidence, 0.0);

    // One fresh agreement cannot republish the prior correction or clear the boundary.
    ASSERT_NO_FATAL_FAILURE(observe(3600, -0.19, -0.06));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().tf_published, boundary.tf_published);
    ASSERT_NO_FATAL_FAILURE(observe(3700, -0.19, -0.06));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
    EXPECT_EQ(harness.diagnostics().odometry_conflict_boundary_ns, 0);
    EXPECT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3700, 0.13));

    // Same-direction geometry and odometry can support ordinary fast motion.
    ASSERT_NO_FATAL_FAILURE(observe(3800, -0.28, -0.15));
    ASSERT_NO_FATAL_FAILURE(observe(3900, -0.38, -0.25));
    ASSERT_NO_FATAL_FAILURE(replay.clock(4000));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(4000, -0.46));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    EXPECT_FALSE(harness.diagnostics().odometry_motion_disagrees);
}

TEST(LocalizationNodeTest, Issue31UnpairedSeedTimesOutOnRosClockAndRecoversWithFreshSeed) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    using Service = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Service>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    const auto seed = [&] {
        auto request = std::make_shared<Service::Request>();
        request->mode = Service::Request::MODE_GEOMETRIC;
        request->initial_pose.pose.orientation.w = 1.0;
        auto response = client->async_send_request(request);
        ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
        ASSERT_TRUE(response.get()->accepted);
    };
    ASSERT_NO_FATAL_FAILURE(replay.clock(3000));
    ASSERT_NO_FATAL_FAILURE(seed());
    // The first odometry measurement is newer than the request. Every subsequent cloud
    // has its own exact odometry match, but none can anchor that older request.
    for (int t = 3100; t < 4000; t += 100) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(t));
        ASSERT_NO_FATAL_FAILURE(replay.send_pair(t, 0.0));
    }
    ASSERT_NO_FATAL_FAILURE(replay.clock(3999));
    ASSERT_NO_FATAL_FAILURE(replay.send_pair(3999, 0.0));
    // Several wall timer callbacks at a paused /clock must not consume the last millisecond.
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.clock(4000));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(harness.last_state().reason, "waiting for odometry at relocalization request");
    EXPECT_EQ(harness.diagnostics().tf_published, 0U);
    EXPECT_EQ(harness.diagnostics().align_runs, 0U);
    // Late delivery of the upper bracket for this new seed still works.
    ASSERT_NO_FATAL_FAILURE(seed());
    ASSERT_NO_FATAL_FAILURE(replay.frame(4100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(4200, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(4300, 0.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(4300, 0.0));
}

TEST(LocalizationNodeTest, Issue31RoundSixHardJumpNeedsFreshSeedAndThreeNewScans) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    aligner->set_result(round_two_scan(Eigen::Vector3d::Zero()));
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto scene = round_two_walls();
    const auto send = [&](int stamp, double odom_x) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, odom_x));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, scene));
    };
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(send(stamp, 0.0));
    }
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0));

    // The prior Issue #31 hard step remains far beyond the admitted motion envelope.
    constexpr double kHardJump = 3.185;
    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, kHardJump));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_LOST, false));
    const auto invalid_tf_count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(send(3400, kHardJump));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(harness.diagnostics().tf_published, invalid_tf_count);

    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    const auto request = [&](double x, bool accepted) {
        auto value = std::make_shared<Relocalize::Request>();
        value->mode = Relocalize::Request::MODE_GEOMETRIC;
        value->initial_pose.pose.position.x = x;
        value->initial_pose.pose.orientation.w = 1.0;
        auto future = client->async_send_request(value);
        ASSERT_EQ(future.wait_for(700ms), std::future_status::ready);
        EXPECT_EQ(future.get()->accepted, accepted);
    };
    ASSERT_NO_FATAL_FAILURE(request(1000.0, false));
    ASSERT_NO_FATAL_FAILURE(send(3500, kHardJump));
    ASSERT_NO_FATAL_FAILURE(send(3600, kHardJump));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(harness.diagnostics().tf_published, invalid_tf_count);

    ASSERT_NO_FATAL_FAILURE(request(0.0, true));
    for (int stamp : {3700, 3800}) {
        ASSERT_NO_FATAL_FAILURE(send(stamp, kHardJump));
        ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_INITIALIZING, false));
        EXPECT_EQ(harness.diagnostics().initialization_good_frames, (stamp - 3600) / 100);
        EXPECT_EQ(harness.diagnostics().tf_published, invalid_tf_count);
    }
    ASSERT_NO_FATAL_FAILURE(send(3900, kHardJump));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3900, -kHardJump));
}

TEST(LocalizationNodeTest, Issue31RoundSixNarrowPlaneCannotRefreshIndependentAnchor) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    aligner->set_result(round_two_scan(Eigen::Vector3d::Zero()));
    auto overrides = round_two_observability();
    overrides.emplace_back("map_warmup_voxel_leaf_m", 0.10);
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto send = [&](int stamp, const auto& scene) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, scene));
    };
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(send(stamp, walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto anchor = harness.diagnostics().independent_correction_stamp_ns;
    ASSERT_EQ(anchor, replay.stamp(3200).nanoseconds());
    const auto plane = d3_ground(25, 20);
    for (int stamp : {3300, 3400}) {
        ASSERT_NO_FATAL_FAILURE(send(stamp, plane));
        const auto diag = harness.diagnostics();
        ASSERT_TRUE(diag.registration_trace);
        EXPECT_EQ(diag.registration_trace->refined_target_points, 0U);
        EXPECT_FALSE(diag.registration_trace->refined_map_used);
        EXPECT_EQ(diag.independent_correction_stamp_ns, anchor);
        EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    }
    const auto consumed = harness.diagnostics().align_runs;
    replay.cloud_points(3400, plane);
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().align_runs, consumed);
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, anchor);
}

TEST(LocalizationNodeTest, Issue31RoundTwoOfficialDriveStopsBeforeMetreOfError) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    struct RecordedSample {
        int odom_ms;
        Eigen::Vector3d xyz;
        Eigen::Quaterniond q;
        double truth_map_y;
        int prior_cloud_ms;
    };
    // issue31-recheck/live/drive-010-official/events.jsonl. The 48 false-valid
    // messages began at ROS 4.516 s, using the odom sample at 4.511119998 s.
    // Retain consecutive 3-D poses and interpolated base truth, rounded to 1 ms/1 um.
    // Rotate the truth into the test's odometry axes: the real map points +Y
    // where the robot's odometry points -X. The first run has no full clouds,
    // so use a ground plane to preserve the weak horizontal mode in isolation.
    const RecordedSample drive[] = {
        {2894,
         {0.016788, -0.005866, -0.084508},
         {0.999824, -0.005299, 0.014573, 0.010556},
         1.200000,
         2894},
        {2997,
         {0.018582, -0.006163, -0.069901},
         {0.999805, -0.007567, 0.014927, 0.010480},
         1.200000,
         2997},
        {3098,
         {0.016137, -0.007310, -0.099299},
         {0.999787, -0.003771, 0.017347, 0.010505},
         1.200488,
         3098},
        {3197,
         {0.013749, -0.008524, -0.119990},
         {0.999802, -0.000986, 0.017115, 0.010065},
         1.208785,
         3136},
        {3296,
         {0.030679, -0.007844, -0.098056},
         {0.999844, -0.002051, 0.014141, 0.010351},
         1.221663,
         3236},
        {3401,
         {0.069021, -0.007607, -0.077153},
         {0.999845, -0.004681, 0.013465, 0.010378},
         1.235346,
         3338},
        {3501,
         {0.092890, -0.007212, -0.079022},
         {0.999859, 0.000944, 0.012785, 0.010849},
         1.248316,
         3438},
        {3602,
         {0.112261, -0.003662, -0.081324},
         {0.999871, 0.003678, 0.011113, 0.010976},
         1.261482,
         3540},
        {3700,
         {0.112012, -0.005096, -0.083158},
         {0.999871, 0.004633, 0.011580, 0.010127},
         1.274354,
         3640},
        {3799,
         {0.116031, -0.006097, -0.064458},
         {0.999872, 0.004036, 0.011457, 0.010396},
         1.287231,
         3740},
        {3904,
         {0.108982, -0.004326, -0.054465},
         {0.999884, 0.003730, 0.008734, 0.011930},
         1.300966,
         3842},
        {4004,
         {0.088753, -0.007601, -0.057554},
         {0.999915, 0.002106, 0.009045, 0.009191},
         1.313918,
         3942},
        {4107,
         {0.161918, -0.009714, -0.053923},
         {0.999919, 0.001741, 0.007390, 0.010178},
         1.327075,
         4044},
        {4206,
         {0.338703, -0.002773, -0.101012},
         {0.999822, 0.010630, 0.010759, 0.011299},
         1.338946,
         4144},
        {4307,
         {0.467044, -0.004334, -0.139276},
         {0.999664, 0.020338, 0.012419, 0.010243},
         1.350051,
         4246},
        {4408,
         {0.626517, -0.001622, -0.160960},
         {0.999599, 0.023088, 0.013608, 0.009116},
         1.360254,
         4348},
        {4511,
         {0.869211, 0.000139, -0.181234},
         {0.999310, 0.035026, 0.007784, 0.009635},
         1.369808,
         4448},
        {4612,
         {1.146031, 0.002727, -0.186395},
         {0.999719, 0.018588, 0.011662, 0.008926},
         1.378404,
         4550},
    };
    const auto strong = round_two_walls();
    for (std::size_t index = 0; index < std::size(drive); ++index) {
        const auto& sample = drive[index];
        SCOPED_TRACE(sample.odom_ms);
        ASSERT_NO_FATAL_FAILURE(replay.clock(sample.odom_ms));
        const Eigen::Vector3d position = sample.xyz - drive[0].xyz;
        const auto rotation = drive[0].q.normalized().inverse() * sample.q.normalized();
        ASSERT_NO_FATAL_FAILURE(
            replay.send_odom(sample.odom_ms, position.x(), position.y(), position.z(), rotation));
        const double truth_x = drive[0].truth_map_y - sample.truth_map_y;
        if (sample.odom_ms == 4511 || sample.odom_ms == 4612) {
            // Compare after this odom has propagated, before the next recorded cloud is paired.
            ASSERT_NO_FATAL_FAILURE(replay.clock(sample.odom_ms == 4511 ? 4516 : 4706));
            auto state = harness.last_state();
            const double error_m = std::hypot(state.x - truth_x, state.y);
            std::printf("ISSUE31_ROUND2_OFFICIAL odom_ms=%d truth_x=%.6f estimate_x=%.6f "
                        "error_m=%.6f valid=%d reason=%s\n",
                        sample.odom_ms, truth_x, state.x, error_m, state.pose_valid,
                        state.reason.c_str());
            EXPECT_FALSE(state.pose_valid && error_m > 1.0);
            if (!state.pose_valid) {
                const auto tf_count = harness.diagnostics().tf_published;
                ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
                EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
            }
        }
        const bool strong_phase = index < 3;
        // This result does not independently fix horizontal drift. A small change
        // across the accepted scan stamps cannot validate the horizontal pose.
        registration->set_result(round_two_scan({position.x(), position.y(), 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(
            replay, sample.prior_cloud_ms, strong_phase ? strong : d3_ground(12, 12, truth_x)));
        if (index == 2) {
            EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        }
        if (index == 4) {
            const auto attempt = harness.diagnostics().registration_attempt;
            ASSERT_TRUE(attempt);
            EXPECT_GE(attempt->sample.unobservable_count, 3);
        }
    }
}

TEST(LocalizationNodeTest, Issue31RoundTwoWeakTrackingCannotRefreshIndependentEvidence) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        registration->set_result(round_two_scan(Eigen::Vector3d::Zero()));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    // Constant 0.8 m/s, each step 0.08 m. Both physical speed checks pass;
    // over 600 ms the inferred translation is 0.48 m with no horizontal constraint.
    for (int index = 1; index <= 6; ++index) {
        const int stamp = 3200 + index * 100;
        const double position = index * 0.08;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, position));
        registration->set_result(round_two_scan({position, 0.0, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, d3_ground(12, 12)));
        if (index == 1) {
            EXPECT_TRUE(harness.last_state().pose_valid);
        }
    }
    const auto state = harness.last_state();
    EXPECT_FALSE(state.pose_valid) << state.reason;
    EXPECT_FALSE(harness.has_lost()) << "bounded weak geometry must allow later observed recovery";
    const auto tf_count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
    // Fresh independently constraining registrations must re-establish validity
    // on the continuous segment. Fresh evidence from before the fault cannot
    // count as one of the two independent scans needed to clear the budget.
    const Eigen::Vector3d final_position{0.48, 0.0, 0.0};
    auto current_walls = walls;
    for (auto& point : current_walls) {
        point -= final_position.cast<float>();
    }
    for (int index = 1; index <= 3; ++index) {
        const int stamp = 3800 + index * 100;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, final_position.x()));
        registration->set_result(round_two_scan(final_position));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, current_walls));
        if (index == 1) {
            EXPECT_FALSE(harness.last_state().pose_valid) << harness.last_state().reason;
            EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
            ASSERT_TRUE(harness.diagnostics().registration_attempt);
            EXPECT_EQ(harness.diagnostics().registration_attempt->reason,
                      "waiting for consecutive independent geometry");
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_FALSE(harness.has_lost());
}

void round_two_motion_frame(C2ReplayScenario& replay, RegistrationResultAligner& registration,
                            int stamp, const Eigen::Vector3d& position,
                            const std::vector<Eigen::Vector3f>& map_points) {
    ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, position.x(), position.y(), position.z()));
    registration.set_result(round_two_scan(position));
    auto sensor_points = map_points;
    const Eigen::Vector3f sensor_translation = position.cast<float>();
    for (auto& point : sensor_points) {
        point -= sensor_translation;
    }
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, sensor_points));
}

TEST(LocalizationNodeTest, Issue31RoundTwoVelocityTrendCatchesBuildupBelowSpeedLimit) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    // A deliberately tighter vehicle envelope isolates the trend from the unchanged 2.5 m/s cap.
    overrides.emplace_back("odom_max_linear_acceleration_mps2", 4.0);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp = 3000; stamp <= 3400; stamp += 50) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    // Each step travels at 2.0 m/s, with reliable geometry. The two adjacent
    // 200 ms intervals show a sustained speed change too large for 4 m/s².
    for (int index = 1; index <= 5; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3400 + index * 50,
                                                       {0.1 * index, 0.0, 0.0}, walls));
    }
    EXPECT_EQ(harness.diagnostics().odometry_continuity_reason,
              "odometry velocity trend outside acceleration bounds");
    EXPECT_EQ(harness.last_state().reason, "odometry velocity trend outside acceleration bounds");
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto tf_count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
}

TEST(LocalizationNodeTest, Issue31RoundTwoStrongGeometryAllowsFastSlopeStopAndReverse) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    // v_max is approximately 2.50 m/s in 3D with the z = (0.07/0.24)*x slope.
    // A single sharp braking interval, a stationary hold and a normal reverse follow.
    const double positions[] = {0.07, 0.21, 0.42, 0.66, 0.90, 1.14, 1.14, 1.14,
                                1.14, 1.10, 1.01, 0.85, 0.65, 0.45, 0.31};
    for (std::size_t index = 0; index < std::size(positions); ++index) {
        const double x = positions[index];
        const int stamp = 3300 + static_cast<int>(index) * 100;
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                       {x, 0.0, x * (0.07 / 0.24)}, walls));
        const auto state = harness.last_state();
        EXPECT_TRUE(state.pose_valid) << state.reason;
        EXPECT_NEAR(state.x, x, 0.005);
        EXPECT_NEAR(state.z, x * (0.07 / 0.24), 0.005);
    }
    EXPECT_FALSE(harness.has_lost());
}

TEST(LocalizationNodeTest, Issue31RoundTwoWeakStationaryNoiseRemainsBounded) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    // More than the 1 s weak-motion timer, but this stopped robot only jitters by 5 mm.
    for (int index = 1; index <= 14; ++index) {
        const int stamp = 3200 + index * 100;
        const double jitter = index % 2 == 0 ? -0.0025 : 0.0025;
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, {jitter, -jitter, 0.0}, floor));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    }
    EXPECT_FALSE(harness.has_lost());
}

TEST(LocalizationNodeTest, Issue31RoundTwoSlowWeakDriftExhaustsTimeBeforeDistance) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    // 0.15 m/s for 1.6 s never reaches the 0.35 m displacement budget. The
    // weak-motion duration does exceed 1 s even though the small 15 mm steps
    // individually sit below the displacement checkpoint's noise threshold.
    for (int index = 1; index <= 16; ++index) {
        const int stamp = 3200 + index * 100;
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, {index * 0.015, 0.0, 0.0}, floor));
        if (index == 6) {
            EXPECT_TRUE(harness.last_state().pose_valid);
        }
    }
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    const auto tf_count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().tf_published, tf_count);
    for (int stamp : {4900, 5000, 5100}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, {0.24, 0.0, 0.0}, walls));
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_FALSE(harness.has_lost());
}

TEST(LocalizationNodeTest, Issue31RoundTwoGeometryChangeDoesNotRetroactivelyChargeStrongMotion) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    // Floor plus an opposing wall pair provides one strong planar translation
    // without a normal in the other horizontal direction.
    auto x_constrained = d3_ground(12, 12);
    auto y_constrained = x_constrained;
    for (const auto& point : walls) {
        if (std::abs(point.x()) > 3.0F) {
            x_constrained.push_back(point);
        }
        if (std::abs(point.y()) > 3.0F) {
            y_constrained.push_back(point);
        }
    }
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    int stamp = 3200;
    for (int index = 1; index <= 6; ++index) {
        stamp += 100;
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                       {index * 0.08, 0.0, 0.0}, x_constrained));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    }
    stamp += 100;
    ASSERT_NO_FATAL_FAILURE(
        round_two_motion_frame(replay, *registration, stamp, {0.48, 0.0, 0.0}, y_constrained));
    EXPECT_TRUE(harness.last_state().pose_valid) << "history in strong x must remain trusted";
    for (int index = 1; index <= 6; ++index) {
        stamp += 100;
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                       {0.48, index * 0.08, 0.0}, y_constrained));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    }
    // Continue with the same geometry, this time moving in its actually weak direction.
    for (int index = 1; index <= 6; ++index) {
        stamp += 100;
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(
            replay, *registration, stamp, {0.48 + index * 0.08, 0.48, 0.0}, y_constrained));
    }
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
}

void round_two_weak_path_exhausts_budget(const std::vector<Eigen::Vector3d>& path) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    int stamp = 3200;
    for (const auto& position : path) {
        stamp += 100;
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, position, floor));
        if (stamp == 3300) {
            EXPECT_TRUE(harness.last_state().pose_valid);
        }
    }
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    EXPECT_FALSE(harness.has_lost());
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
}

TEST(LocalizationNodeTest, Issue31RoundTwoWeakReverseDoesNotCancelTraversedDistance) {
    // The robot returns to the original x. The out-and-back path is 0.48 m,
    // above the 0.35 m weak budget, with no net shift or elapsed-time violation.
    const std::vector<Eigen::Vector3d> path{{0.08, 0.0, 0.0}, {0.16, 0.0, 0.0}, {0.24, 0.0, 0.0},
                                            {0.16, 0.0, 0.0}, {0.08, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    round_two_weak_path_exhausts_budget(path);
}

TEST(LocalizationNodeTest, Issue31RoundTwoWeakPlanarNormCombinesBothAxes) {
    // Each axis remains at or below 0.32 m. The net horizontal magnitude
    // of 0.45 m exceeds the shared 0.35 m weak planar translation budget.
    const std::vector<Eigen::Vector3d> path{{0.08, 0.0, 0.0},  {0.08, 0.08, 0.0}, {0.16, 0.08, 0.0},
                                            {0.16, 0.16, 0.0}, {0.24, 0.16, 0.0}, {0.24, 0.24, 0.0},
                                            {0.32, 0.24, 0.0}, {0.32, 0.32, 0.0}};
    round_two_weak_path_exhausts_budget(path);
}

TEST(LocalizationNodeTest, Issue31RoundTwoLowQualityStrongShapeCannotEraseWeakDirection) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    for (int index = 1; index <= 3; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;

    ASSERT_NO_FATAL_FAILURE(replay.clock(3600));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3600, 0.32));
    auto result = round_two_scan({0.32, 0.0, 0.0});
    // Admissible for short-term degraded tracking, above the 0.15 m OK quality bound.
    result.mean_residual_m = 0.18;
    registration->set_result(result);
    auto sensor_walls = walls;
    for (auto& point : sensor_walls) {
        point.x() -= 0.32F;
    }
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, 3600, sensor_walls));
    ASSERT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, independent);

    for (int index = 1; index <= 2; ++index) {
        const auto stamp = 3600 + index * 100;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.32 + index * 0.08));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    }
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
}

TEST(LocalizationNodeTest, Issue31RoundTwoPlanarOnlyFrameCannotQualifyExhaustedRecovery) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    // Use a six-axis startup quality requirement. Vertical-only walls leave
    // z translation unresolved while constraining planar x, y and yaw.
    overrides[1] = rclcpp::Parameter("max_unobservable_dofs", 0);
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    std::vector<Eigen::Vector3f> vertical_walls;
    std::copy_if(
        walls.begin(), walls.end(), std::back_inserter(vertical_walls),
        [](const auto& point) { return std::abs(point.x()) > 3.0F || std::abs(point.y()) > 3.0F; });
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    for (int index = 1; index <= 6; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    const auto trusted = harness.diagnostics().accepted_correction.sample.stamp_ns;
    const auto sent = harness.diagnostics().tf_published;
    const Eigen::Vector3d stopped{0.48, 0.0, 0.0};
    ASSERT_NO_FATAL_FAILURE(
        round_two_motion_frame(replay, *registration, 3900, stopped, vertical_walls));
    const auto report = harness.diagnostics().registration_trace;
    ASSERT_TRUE(report);
    EXPECT_GE(report->minimum_planar_fraction, 0.5);
    EXPECT_GT(report->weak_dofs, 0);
    EXPECT_FALSE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 4000, stopped, walls));
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, trusted);
    EXPECT_EQ(harness.diagnostics().tf_published, sent);
    ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 4100, stopped, walls));
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_GE(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(4100).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundTwoRegistrationTraceExposesWeakCorrectionStages) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("filter_enabled", true);
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    auto diagnostics = harness.diagnostics();
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    ASSERT_TRUE(diagnostics.registration_trace);
    EXPECT_EQ(diagnostics.registration_trace->constraint, "sufficient");
    EXPECT_TRUE(diagnostics.registration_trace->trust_refreshed);
    const auto independent_stamp = diagnostics.independent_correction_stamp_ns;
    EXPECT_EQ(independent_stamp, replay.stamp(3200).nanoseconds());

    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, 0.08));
    // Same ground-plane mode as D3. Inject a false horizontal correction and
    // a genuine vertical one with known components so each stage is distinguishable.
    registration->set_result(round_two_scan({0.23, 0.0, 0.08}));
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, 3300, d3_ground(12, 12, 0.08)));
    diagnostics = harness.diagnostics();
    ASSERT_TRUE(diagnostics.registration_trace);
    const auto& trace = *diagnostics.registration_trace;
    ASSERT_TRUE(trace.guess && trace.raw && trace.projected && trace.filtered && trace.committed);
    EXPECT_EQ(trace.cloud_stamp_ns, replay.stamp(3300).nanoseconds());
    EXPECT_EQ(trace.constraint, "weak");
    EXPECT_EQ(trace.reason, "weak registration geometry");
    EXPECT_TRUE(trace.projection_limited);
    EXPECT_NEAR(trace.unapplied_planar_innovation.x(), 0.15, 0.005);
    EXPECT_NEAR(trace.unapplied_planar_innovation.y(), 0.0, 0.005);
    EXPECT_NEAR(trace.unapplied_planar_innovation.z(), 0.0, 0.005);
    EXPECT_FALSE(trace.trust_refreshed);
    EXPECT_EQ(trace.independent_stamp_ns, independent_stamp);
    EXPECT_EQ(trace.correction_stamp_ns, replay.stamp(3300).nanoseconds());
    EXPECT_LT(trace.planar_constraint_fractions.x(), 0.1);
    EXPECT_GE(trace.weak_dofs, 3);
    EXPECT_GT(trace.source_points, 100U);
    EXPECT_GT(trace.target_points, 100U);
    EXPECT_NEAR(trace.guess->translation().x(), 0.08, 1e-6);
    EXPECT_NEAR(trace.raw->translation().x(), 0.23, 1e-6);
    EXPECT_NEAR(trace.projected->translation().x(), 0.08, 0.005);
    EXPECT_NEAR(trace.projected->translation().z(), 0.08, 0.005);
    EXPECT_GT(trace.filtered->translation().z(), 0.0);
    EXPECT_LT(trace.filtered->translation().z(), trace.projected->translation().z());
    EXPECT_TRUE(trace.committed->matrix().isApprox(trace.filtered->matrix()));
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().z, trace.committed->translation().z(), 1e-6);
}

TEST(LocalizationNodeTest, Issue31RoundTwoDiscardedProjectionCannotRefreshIndependentEvidence) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    // A full wall scene initializes the node. At the measurement under test
    // the robot sees only the corridor walls, so X is physically unobservable.
    overrides[1] = rclcpp::Parameter("max_unobservable_dofs", 6);
    overrides.emplace_back("registration_trace_enabled", true);
    constexpr double kOdometryOffsetM = 40.0;
    auto walls = round_two_walls();
    for (auto& point : walls) {
        point.x() += static_cast<float>(kOdometryOffsetM);
    }
    C2ReplayScenario replay(false, std::move(aligner), nullptr, d2_pcd(walls), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const Eigen::Vector3d odom_at_base{kOdometryOffsetM, 0.0, 0.0};
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, odom_at_base, walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;
    ASSERT_EQ(independent, replay.stamp(3200).nanoseconds());

    // Match the approx. 0.20 m unapplied horizontal innovation from the
    // recorded wrap run at ROS 5.256 s, with no extra odom step.
    constexpr double kMeasuredCorrectionM = 0.20;
    const Eigen::Vector3d aligned_at_base{kOdometryOffsetM + kMeasuredCorrectionM, 0.0, 0.0};
    std::vector<Eigen::Vector3f> source;
    for (const auto& point : walls) {
        if (std::abs(point.y()) > 3.0F) {
            source.push_back(point - aligned_at_base.cast<float>());
        }
    }
    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, kOdometryOffsetM));
    registration->set_result(round_two_scan(aligned_at_base));
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, 3300, source));

    const auto trace = harness.diagnostics().registration_trace;
    ASSERT_TRUE(trace);
    ASSERT_TRUE(trace->raw && trace->projected && trace->committed);
    EXPECT_GT(trace->raw->translation().x() - trace->projected->translation().x(), 0.10);
    EXPECT_TRUE(trace->projection_limited);
    EXPECT_FALSE(trace->trust_refreshed);
    EXPECT_EQ(trace->independent_stamp_ns, independent);
    EXPECT_EQ(trace->constraint, "weak");
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_TRUE(harness.last_state().pose_valid);
}

TEST(LocalizationNodeTest, Issue31RoundThreeFarOriginKeepsStrongVehicleCorrection) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides[1] = rclcpp::Parameter("max_unobservable_dofs", 6);
    overrides.emplace_back("registration_trace_enabled", true);
    // Same full wall geometry and 40 m odometry origin that motivated the D62
    // incident. Translating the origin cannot remove a physical constraint.
    constexpr double kOdometryOffsetM = 40.0;
    constexpr double kMeasuredCorrectionM = 0.20;
    auto walls = round_two_walls();
    for (auto& point : walls) {
        point.x() += static_cast<float>(kOdometryOffsetM);
    }
    C2ReplayScenario replay(false, std::move(aligner), nullptr, d2_pcd(walls), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const Eigen::Vector3d odom_at_base{kOdometryOffsetM, 0.0, 0.0};
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, odom_at_base, walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;

    const Eigen::Vector3d aligned_at_base{kOdometryOffsetM + kMeasuredCorrectionM, 0.0, 0.0};
    auto source = walls;
    for (auto& point : source) {
        point -= aligned_at_base.cast<float>();
    }
    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, kOdometryOffsetM));
    registration->set_result(round_two_scan(aligned_at_base));
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, 3300, source));

    const auto trace = harness.diagnostics().registration_trace;
    ASSERT_TRUE(trace);
    ASSERT_TRUE(trace->raw && trace->projected && trace->committed);
    // 5 mm exceeds the fixture's float-conversion error at 40 m by three orders of magnitude.
    EXPECT_NEAR(trace->raw->translation().x() - trace->projected->translation().x(), 0.0, 0.005);
    EXPECT_FALSE(trace->projection_limited);
    EXPECT_EQ(trace->constraint, "sufficient");
    EXPECT_TRUE(harness.last_state().pose_valid);
}

TEST(LocalizationNodeTest, Issue31RoundThreeRecordedStaticJitterDoesNotExhaustWeakBudget) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;

    struct RelativePose {
        int elapsed_ms;
        Eigen::Vector3d translation;
    };
    // Round 2 official static yaw-zero 0.25 m run, ROS 10.268 s through 12.394 s.
    // PointLIO xyz is re-centered on the first sample that produced a valid pose.
    // The Gazebo base stays fixed at (11.0, 1.5) within 2e-9 m. A floor-only scan
    // isolates odometry accounting from any independent horizontal correction.
    const RelativePose jitter[] = {
        {105, {0.020647, 0.042802, 0.000252}},    {204, {0.022064, 0.033098, -0.001088}},
        {305, {0.003598, -0.022758, -0.015498}},  {404, {0.010382, 0.005407, -0.008272}},
        {510, {0.024754, 0.052509, 0.003760}},    {608, {0.020774, 0.041125, 0.000210}},
        {709, {0.006387, -0.014454, -0.001276}},  {808, {0.008442, -0.002941, -0.002979}},
        {914, {0.020529, 0.036478, -0.002270}},   {1013, {0.014914, 0.034340, -0.009673}},
        {1113, {0.007057, -0.011722, -0.003371}}, {1212, {0.002646, -0.014737, -0.002100}},
        {1318, {0.007489, 0.010614, 0.004172}},   {1417, {0.013894, 0.023963, -0.004178}},
        {1518, {0.017292, 0.020920, 0.000060}},   {1618, {0.006311, -0.009835, 0.000475}},
        {1722, {0.010265, 0.007627, -0.002135}},  {1823, {0.011010, 0.015647, -0.003559}},
        {1920, {0.011882, 0.013708, -0.003173}},  {2026, {0.015724, 0.021775, 0.004564}},
        {2125, {0.016615, 0.031065, -0.006645}},
    };
    for (const auto& sample : jitter) {
        SCOPED_TRACE(sample.elapsed_ms);
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(
            replay, *registration, 3200 + sample.elapsed_ms, sample.translation, floor));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, independent);
    }
    EXPECT_FALSE(harness.has_lost());
}

std::vector<Eigen::Vector3f>
round_three_spatially_supported_walls(const std::vector<Eigen::Vector3f>& walls) {
    auto supported = d3_ground(12, 12);
    for (const auto& point : walls) {
        if (std::abs(point.y()) > 3.0F ||
            (std::abs(point.x()) > 3.0F && (std::abs(point.y()) == 1.5F || point.y() == 0.0F) &&
             (std::abs(point.z()) == 1.0F || point.z() == 0.0F))) {
            supported.push_back(point);
        }
    }
    return supported;
}

TEST(LocalizationNodeTest, Issue31RoundThreeMarginalCorrectionRequiresTwoFreshSupportedScans) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    // Keep the source fresh while separately testing expiration of the 0.8 s evidence window.
    overrides.emplace_back("lidar_timeout_sec", 1.2);
    overrides.emplace_back("lost_timeout_sec", 2.0);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    auto supported = round_three_spatially_supported_walls(walls);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto original_anchor = harness.diagnostics().independent_correction_stamp_ns;
    ASSERT_EQ(original_anchor, replay.stamp(3200).nanoseconds());

    // The only X-constraining points inhabit distinct known map regions with few
    // points per region. They have low relative eigenvalue but a finite absolute scale.
    constexpr double kInnovationM = 0.03;
    for (auto& point : supported) {
        point.x() -= static_cast<float>(kInnovationM);
    }
    auto frame = [&](int stamp, bool converged) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        auto result = round_two_scan({kInnovationM, 0.0, 0.0});
        result.converged = converged;
        registration->set_result(result);
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, supported));
        const auto trace = harness.diagnostics().registration_trace;
        if (trace && trace->projected) {
            std::printf("ISSUE31_ROUND3_EVIDENCE stamp_ms=%d geometry=%s planar=%.3f,%.3f,%.3f "
                        "projected_x=%.4f independent_ns=%lld reason=%s\n",
                        stamp, trace->constraint.c_str(), trace->planar_constraint_fractions.x(),
                        trace->planar_constraint_fractions.y(),
                        trace->planar_constraint_fractions.z(), trace->projected->translation().x(),
                        static_cast<long long>(trace->independent_stamp_ns), trace->reason.c_str());
        }
    };
    ASSERT_NO_FATAL_FAILURE(frame(3300, false));
    ASSERT_NO_FATAL_FAILURE(frame(3400, true));
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, original_anchor);
    replay.cloud_points(3400, supported);
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, original_anchor);

    ASSERT_NO_FATAL_FAILURE(frame(3500, true));
    const auto trace = harness.diagnostics().registration_trace;
    ASSERT_TRUE(trace && trace->raw && trace->projected && trace->committed);
    EXPECT_EQ(trace->constraint, "sufficient");
    EXPECT_NEAR(trace->projected->translation().x(), trace->raw->translation().x(), 0.005);
    EXPECT_NEAR(trace->committed->translation().x(), kInnovationM, 0.005);
    // The marginal component is now measured. The full-plane recovery history
    // still requires a subsequent sufficient scan before replacing the anchor.
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, original_anchor);
    ASSERT_NO_FATAL_FAILURE(frame(3600, true));
    const auto fresh_anchor = harness.diagnostics().independent_correction_stamp_ns;
    EXPECT_EQ(fresh_anchor, replay.stamp(3600).nanoseconds());

    for (int stamp = 3700; stamp <= 4400; stamp += 100) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
    }
    ASSERT_NO_FATAL_FAILURE(frame(4500, true));
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, fresh_anchor);
    ASSERT_NO_FATAL_FAILURE(frame(4600, true));
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, fresh_anchor);
    ASSERT_NO_FATAL_FAILURE(frame(4700, true));
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns,
              replay.stamp(4700).nanoseconds());
    EXPECT_TRUE(harness.last_state().pose_valid);
}

TEST(LocalizationNodeTest, Issue31RoundThreeUnconstrainedSmallInnovationsNeverRefreshEvidence) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;
    ASSERT_EQ(independent, replay.stamp(3200).nanoseconds());
    auto floor = d3_ground(12, 12);
    constexpr double kInnovationM = 0.03;
    for (auto& point : floor) {
        point.x() -= static_cast<float>(kInnovationM);
    }
    for (int stamp : {3300, 3400, 3500, 3600}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        registration->set_result(round_two_scan({kInnovationM, 0.0, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, floor));
        EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns, independent);
        EXPECT_TRUE(harness.last_state().pose_valid);
        EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    }
    // Short weak intervals can recover in the same LiDAR source once the map
    // actually constrains the vehicle again, with no explicit reseed.
    for (int stamp : {3700, 3800, 3900}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
        EXPECT_TRUE(harness.last_state().pose_valid);
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    }
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_OK);
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns,
              replay.stamp(3900).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundThreeDeficientSeedCannotWarmUpFromRepeatedStrip) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    ASSERT_NO_FATAL_FAILURE(replay.clock(3000));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3000, 0.0));
    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    // The official 225 degree staged pose can repeatedly see a floor strip,
    // with adequate point count yet only two strongly constrained directions.
    constexpr double kYaw = -2.356194490192345;
    auto request = std::make_shared<Relocalize::Request>();
    request->mode = Relocalize::Request::MODE_GEOMETRIC;
    request->initial_pose.pose.orientation.z = std::sin(kYaw / 2.0);
    request->initial_pose.pose.orientation.w = std::cos(kYaw / 2.0);
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);
    auto result = round_two_scan(Eigen::Vector3d::Zero());
    result.transform.linear() =
        Eigen::AngleAxisd(kYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto frame = [&](int stamp, std::vector<Eigen::Vector3f> points) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        const Eigen::Matrix3f inverse = result.transform.linear().transpose().cast<float>();
        for (auto& point : points) {
            point = inverse * point;
        }
        registration->set_result(result);
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, points));
    };
    const auto strip = d3_ground(24, 1);
    for (int stamp : {3100, 3200, 3300, 3400}) {
        ASSERT_NO_FATAL_FAILURE(frame(stamp, strip));
        const auto diag = harness.diagnostics();
        ASSERT_TRUE(diag.registration_attempt);
        EXPECT_GE(diag.registration_attempt->sample.source_points, 100U);
        EXPECT_GE(diag.registration_attempt->sample.unobservable_count, 4);
        EXPECT_EQ(diag.initialization_good_frames, 0);
        EXPECT_FALSE(harness.last_state().pose_valid);
        EXPECT_EQ(diag.tf_published, 0U);
    }
    const auto walls = round_two_walls();
    for (int stamp : {3500, 3600, 3700}) {
        ASSERT_NO_FATAL_FAILURE(frame(stamp, walls));
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_GT(harness.diagnostics().tf_published, 0U);
}

TEST(LocalizationNodeTest, Issue31RoundTwoRelocalizationRequiresConsistentLocalCandidates) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    const auto walls = round_two_walls();
    auto points = d3_ground(35, 25);
    points.insert(points.end(), walls.begin(), walls.end());
    // Repeated structures 3.185 m apart in the Issue #31 wrong-seed probe.
    constexpr double kRepeatedStructureY = 3.185;
    for (const auto& point : walls) {
        points.push_back(point +
                         Eigen::Vector3f(0.0F, static_cast<float>(kRepeatedStructureY), 0.0F));
    }
    C2ReplayScenario replay(false, std::move(aligner), nullptr, d2_pcd(points), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    const auto request_seed = [&](double y, bool accepted) {
        auto request = std::make_shared<Relocalize::Request>();
        request->mode = request->MODE_GEOMETRIC;
        request->initial_pose.pose.position.y = y;
        request->initial_pose.pose.orientation.w = 1.0;
        auto response = client->async_send_request(request);
        ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
        EXPECT_EQ(response.get()->accepted, accepted);
    };
    ASSERT_NO_FATAL_FAILURE(request_seed(1000.0, false));
    EXPECT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(request_seed(kRepeatedStructureY, true));
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_INITIALIZING, false));
    const auto tf_count = harness.diagnostics().tf_published;

    const auto candidate = [&](int stamp, double x_offset) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        registration->set_result(round_two_scan({x_offset, kRepeatedStructureY, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, walls));
    };
    // Each result is individually within 0.75 m of the seed, but the two
    // same-epoch map-to-odom hypotheses are 0.80 m apart.
    ASSERT_NO_FATAL_FAILURE(candidate(3300, 0.40));
    ASSERT_NO_FATAL_FAILURE(candidate(3400, -0.40));
    const auto rejected = harness.diagnostics();
    ASSERT_TRUE(rejected.registration_trace);
    EXPECT_EQ(rejected.registration_trace->reason, "relocalization candidates inconsistent");
    EXPECT_FALSE(rejected.registration_trace->committed);
    EXPECT_EQ(rejected.accepted_correction.sample.stamp_ns, 0);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(rejected.tf_published, tf_count);

    for (int stamp : {3500, 3600, 3700}) {
        ASSERT_NO_FATAL_FAILURE(candidate(stamp, 0.0));
    }
    const auto state = harness.last_state();
    EXPECT_TRUE(state.pose_valid) << state.reason;
    EXPECT_NEAR(state.y, kRepeatedStructureY, 0.005);
    EXPECT_EQ(harness.diagnostics().relocalization_seed_assurance,
              "seed locally consistent; global ambiguity unverified");
}

TEST(LocalizationNodeTest, Issue31RoundTwoWeakSeedProjectionDoesNotAccumulateRawDrift) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.clock(3000));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3000, 0.0));
    auto& harness = replay.harness();
    using Relocalize = diesel_localization_ros::srv::Relocalize;
    auto client = harness.spy().create_client<Relocalize>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    auto request = std::make_shared<Relocalize::Request>();
    request->mode = request->MODE_GEOMETRIC;
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);

    // Locally consistent guesses can still move along an unconstrained floor.
    // Each raw candidate remains within the 0.75 m seed innovation tolerance.
    for (int index = 1; index <= 3; ++index) {
        const int stamp = 3000 + index * 100;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        registration->set_result(round_two_scan({index * 0.15, 0.0, 0.0}));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, d3_ground(12, 12)));
        const auto diagnostics = harness.diagnostics();
        ASSERT_TRUE(diagnostics.registration_trace);
        const auto& trace = *diagnostics.registration_trace;
        ASSERT_TRUE(trace.guess && trace.raw && trace.projection_reference && trace.projected);
        EXPECT_EQ(trace.constraint, "weak");
        EXPECT_NEAR(trace.raw->translation().x(), index * 0.15, 1e-6);
        EXPECT_NEAR(trace.projection_reference->translation().x(), 0.0, 1e-6);
        EXPECT_NEAR(trace.projected->translation().x(), 0.0, 0.005);
        if (index > 1) {
            EXPECT_GT(trace.guess->translation().x(), 0.1);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_NEAR(harness.last_state().x, 0.0, 0.005);
    EXPECT_EQ(harness.diagnostics().relocalization_seed_assurance,
              "seed locally consistent; global ambiguity unverified");
}

TEST(LocalizationNodeTest, Issue31RoundTwoExternalHoldRequiresIndependentLidarRecovery) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), "auto", round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    for (int index = 1; index <= 6; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");

    // Continue receiving weak clouds during takeover to distinguish exhausted
    // constraints from lidar_timeout and a simple fresh-cloud recovery.
    constexpr double kStationaryOdomX = 0.48;
    constexpr double kExternalMapX = 0.1;
    for (int stamp : {3900, 4000, 4100, 4200, 4300}) {
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kStationaryOdomX));
        replay.external_pose(stamp, kExternalMapX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                const auto diagnostics = harness.diagnostics();
                return diagnostics.replay_current_external_measurement_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        // A cloud at the already accepted external stamp is discarded by the
        // same-stamp correction contract. Supply a later, independently paired cloud.
        const int cloud_stamp = stamp + 50;
        ASSERT_NO_FATAL_FAILURE(replay.clock(cloud_stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(cloud_stamp, kStationaryOdomX));
        registration->set_result(round_two_scan({kExternalMapX, 0.0, 0.0}));
        replay.cloud_points(cloud_stamp, floor);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(cloud_stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        if (stamp >= 4100) {
            EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
            EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
            EXPECT_NEAR(harness.last_state().x, kExternalMapX, 1e-6);
            ASSERT_NO_FATAL_FAILURE(
                replay.wait_tf(stamp, kExternalMapX - kStationaryOdomX, cloud_stamp));
        }
    }

    // Fresh, actually sufficient observations may clear the handover barrier.
    for (int stamp : {4400, 4500, 4600, 4700}) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                       {kStationaryOdomX, 0.0, 0.0}, walls));
        if (stamp == 4400) {
            EXPECT_TRUE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
            ASSERT_TRUE(harness.diagnostics().registration_attempt);
            EXPECT_EQ(harness.diagnostics().registration_attempt->reason,
                      "waiting for consecutive independent lidar geometry");
        } else if (stamp < 4700) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_FALSE(harness.has_lost());
}

TEST(LocalizationNodeTest, Issue31RoundFourLowQualityWallsCannotReplacePriorWeakAxis) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    auto x_weak = d3_ground(12, 12);
    auto y_weak = x_weak;
    for (const auto& point : walls) {
        if (std::abs(point.y()) > 3.0F) {
            x_weak.push_back(point);
        }
        if (std::abs(point.x()) > 3.0F) {
            y_weak.push_back(point);
        }
    }
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    for (int index = 1; index <= 3; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, x_weak));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;
    for (int index = 4; index <= 6; ++index) {
        const int stamp = 3200 + index * 100;
        const Eigen::Vector3d position{index * 0.08, 0.0, 0.0};
        auto source = y_weak;
        for (auto& point : source) {
            point -= position.cast<float>();
        }
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, position.x()));
        auto result = round_two_scan(position);
        // Above the 0.15 m usable-evidence residual but within the 0.30 m gate.
        result.mean_residual_m = 0.18;
        registration->set_result(result);
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, source));
        const auto trace = harness.diagnostics().registration_trace;
        ASSERT_TRUE(trace);
        EXPECT_GT(trace->planar_constraint_fractions.x(), 0.95);
        EXPECT_LT(trace->planar_constraint_fractions.y(), 0.05);
        EXPECT_EQ(trace->independent_stamp_ns, independent);
    }
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
    for (int stamp : {3900, 4000, 4100}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, {0.48, 0.0, 0.0}, walls));
        if (stamp == 3900) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.diagnostics().tf_published, sent);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_FALSE(harness.has_lost());

    // After real orthogonal evidence restores tracking, an ordinary turn with
    // the same scene should stay valid under the default motion limits.
    const Eigen::Vector3d stopped{0.48, 0.0, 0.0};
    for (int step = 1; step <= 3; ++step) {
        const int stamp = 4100 + 100 * step;
        const Eigen::Quaterniond rotation(Eigen::AngleAxisd(0.08 * step, Eigen::Vector3d::UnitZ()));
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, stopped.x(), 0.0, 0.0, rotation));
        auto result = round_two_scan(stopped);
        result.transform.linear() = rotation.toRotationMatrix();
        registration->set_result(result);
        auto source = walls;
        for (auto& point : source) {
            point = rotation.conjugate().cast<float>() * (point - stopped.cast<float>());
        }
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, source));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    }
}

void round_four_exhausted_marginal_geometry_case(bool require_full_rank) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    if (require_full_rank) {
        overrides[1] = rclcpp::Parameter("max_unobservable_dofs", 0);
    }
    overrides.emplace_back("lidar_timeout_sec", 1.2);
    overrides.emplace_back("lost_timeout_sec", 2.0);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    const auto floor = d3_ground(12, 12);
    for (int index = 1; index <= 3; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    const auto supported = round_three_spatially_supported_walls(walls);
    // This accepted marginal frame carries X support, but one such frame cannot
    // resolve the weak X mode. Exhaustion follows on odometry before it expires.
    ASSERT_NO_FATAL_FAILURE(
        round_two_motion_frame(replay, *registration, 3600, {0.32, 0.0, 0.0}, supported));
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3600).nanoseconds());
    for (int stamp : {3700, 3800}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.08 * ((stamp - 3200) / 100)));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    const auto trusted = harness.diagnostics().accepted_correction.sample.stamp_ns;
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;
    const auto sent = harness.diagnostics().tf_published;
    constexpr double kStopX = 0.48;
    auto source = supported;
    for (auto& point : source) {
        point.x() -= static_cast<float>(kStopX);
    }
    auto frame = [&](int stamp, bool converged) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kStopX));
        auto result = round_two_scan({kStopX, 0.0, 0.0});
        result.converged = converged;
        registration->set_result(result);
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, source));
    };
    auto still_gated = [&] {
        const auto diag = harness.diagnostics();
        EXPECT_FALSE(harness.last_state().pose_valid);
        EXPECT_EQ(diag.tf_published, sent);
        EXPECT_EQ(diag.independent_correction_stamp_ns, independent);
        EXPECT_EQ(diag.accepted_correction.sample.stamp_ns, trusted);
    };
    ASSERT_NO_FATAL_FAILURE(frame(3900, true));
    still_gated();
    ASSERT_TRUE(harness.diagnostics().registration_trace);
    EXPECT_EQ(harness.diagnostics().registration_trace->verification_history_ns, 0);
    replay.cloud_points(3900, source);
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    still_gated();
    ASSERT_NO_FATAL_FAILURE(frame(4000, false));
    still_gated();
    ASSERT_NO_FATAL_FAILURE(frame(4100, true));
    still_gated();
    for (int stamp = 4200; stamp <= 4900; stamp += 100) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kStopX));
    }
    const auto runs_before_late = harness.diagnostics().align_runs;
    replay.cloud_points(3950, source);
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.diagnostics().align_runs, runs_before_late);
    still_gated();
    ASSERT_NO_FATAL_FAILURE(frame(5000, true));
    still_gated();
    ASSERT_TRUE(harness.diagnostics().registration_trace);
    EXPECT_EQ(harness.diagnostics().registration_trace->verification_history_ns, 0);
    if (require_full_rank) {
        EXPECT_GT(harness.diagnostics().registration_trace->weak_dofs, 0);
    }
    ASSERT_NO_FATAL_FAILURE(frame(5100, true));
    still_gated();
    ASSERT_TRUE(harness.diagnostics().registration_trace);
    EXPECT_EQ(harness.diagnostics().registration_trace->verification_history_ns,
              replay.stamp(5000).nanoseconds());
    if (require_full_rank) {
        const auto probation = *harness.diagnostics().registration_trace;
        EXPECT_EQ(probation.weak_dofs, 0);
        EXPECT_GE(probation.minimum_planar_fraction, 0.5);
        EXPECT_EQ(probation.reason, "waiting for consecutive independent geometry");
        EXPECT_FALSE(probation.trust_refreshed);
    }
    ASSERT_NO_FATAL_FAILURE(frame(5200, true));
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_FALSE(harness.has_lost());
    EXPECT_GT(harness.diagnostics().tf_published, sent);

    ASSERT_NO_FATAL_FAILURE(replay.clock(5300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(5300, kStopX + 3.185));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    const auto hard_fault_tf = harness.diagnostics().tf_published;
    ASSERT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    for (int stamp : {5400, 5500, 5600}) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                       {kStopX + 3.185, 0.0, 0.0}, walls));
        EXPECT_FALSE(harness.last_state().pose_valid);
        EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
        EXPECT_EQ(harness.diagnostics().tf_published, hard_fault_tf);
    }
}

TEST(LocalizationNodeTest, Issue31RoundFourExhaustedMarginalGeometryNeedsFreshEvidence) {
    round_four_exhausted_marginal_geometry_case(false);
}

TEST(LocalizationNodeTest, Issue31RoundFourExhaustedGeometryCanEarnItsRankAcrossScans) {
    round_four_exhausted_marginal_geometry_case(true);
}

TEST(LocalizationNodeTest, Issue31RoundFourAutoHoldsExternalUntilCloudPairs) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(true, std::move(aligner), "auto", round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    constexpr double kExternalX = 0.10;
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        replay.external_pose(stamp, kExternalX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, kExternalX));
    const auto attempts = harness.diagnostics().align_runs;
    const auto walls = round_two_walls();
    ASSERT_NO_FATAL_FAILURE(replay.clock(3250));
    replay.cloud_points(3250, walls);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_cloud_measurement_ns ==
                   replay.stamp(3250).nanoseconds();
        },
        700ms));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    EXPECT_EQ(harness.diagnostics().align_runs, attempts);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, kExternalX, 3250));

    for (int stamp : {3300, 3400, 3500}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
        if (stamp < 3500) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3500).nanoseconds());

    // Keep odometry current with no further cloud or external observation.
    for (int stamp = 3600; stamp <= 4600; stamp += 100) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
}

TEST(LocalizationNodeTest, Issue31RoundFourAutoRejectsCloudAtOrBeforeNewExternalCorrection) {
    for (int pending_cloud_stamp : {3250, 3300}) {
        SCOPED_TRACE(pending_cloud_stamp);
        auto aligner = std::make_unique<RegistrationResultAligner>();
        auto* registration = aligner.get();
        auto overrides = round_two_observability();
        // Let the queue survive a full alignment-timer period while held at one ROS tick.
        overrides.emplace_back("lidar_timeout_sec", 0.8);
        C2ReplayScenario replay(true, std::move(aligner), "auto", round_two_map(), overrides);
        ASSERT_NO_FATAL_FAILURE(replay.ready());
        auto& harness = replay.harness();
        const auto walls = round_two_walls();
        constexpr double kExternalX = 0.10;
        auto send_external = [&](int stamp) {
            replay.external_pose(stamp, kExternalX);
            ASSERT_TRUE(harness.wait_until(
                [&] {
                    return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                           replay.stamp(stamp).nanoseconds();
                },
                700ms));
        };
        for (int stamp : {3000, 3100, 3200}) {
            ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
            ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
            ASSERT_NO_FATAL_FAILURE(send_external(stamp));
        }
        ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
        ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, kExternalX));
        const auto before = harness.diagnostics();
        const auto alignment_attempts = before.align_runs;
        ASSERT_NO_FATAL_FAILURE(replay.clock(pending_cloud_stamp));
        replay.cloud_points(pending_cloud_stamp, walls);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(pending_cloud_stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        EXPECT_EQ(harness.diagnostics().align_runs, alignment_attempts);
        ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
        // Accept a newer or equal external fix while the cloud awaits its bracket.
        ASSERT_NO_FATAL_FAILURE(send_external(3300));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, 0.0));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        if (pending_cloud_stamp < 3300) {
            EXPECT_FALSE(harness.wait_until(
                [&] { return harness.diagnostics().align_runs > alignment_attempts; }, 280ms));
        } else {
            EXPECT_TRUE(harness.wait_until(
                [&] {
                    const auto diagnostics = harness.diagnostics();
                    return diagnostics.align_runs > alignment_attempts &&
                           diagnostics.registration_attempt &&
                           diagnostics.registration_attempt->sample.stamp_ns ==
                               replay.stamp(pending_cloud_stamp).nanoseconds();
                },
                700ms));
        }
        EXPECT_FALSE(harness.wait_until([&] { return !harness.last_state().pose_valid; }, 280ms))
            << harness.last_state().reason;
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(3300).nanoseconds());
        // The equal-stamp observation must not commit or start LiDAR warmup by itself.
        EXPECT_EQ(harness.diagnostics().initialization_good_frames,
                  before.initialization_good_frames);
        EXPECT_NO_FATAL_FAILURE(replay.wait_tf(3300, kExternalX));

        for (int stamp : {3400, 3500, 3600}) {
            ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp,
                                                           Eigen::Vector3d::Zero(), walls));
            if (stamp < 3600) {
                EXPECT_FALSE(harness.last_state().pose_valid);
                EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
            }
        }
        EXPECT_TRUE(harness.last_state().pose_valid);
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(3600).nanoseconds());
    }
}

TEST(LocalizationNodeTest, Issue31RoundFourSameStampCloudsCanQualifyAfterExternalUpdates) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("lidar_timeout_sec", 0.8);
    C2ReplayScenario replay(true, std::move(aligner), "auto", round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    constexpr double kExternalX = 0.10;
    auto send_external = [&](int stamp) {
        replay.external_pose(stamp, kExternalX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    };
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(send_external(stamp));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, kExternalX));
    const auto external_votes = harness.diagnostics().initialization_good_frames;
    auto source = round_two_walls();
    for (auto& point : source) {
        point.x() -= static_cast<float>(kExternalX);
    }
    registration->set_result(round_two_scan({kExternalX, 0.0, 0.0}));

    for (int stamp : {3300, 3400}) {
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        const auto runs = harness.diagnostics().align_runs;
        // The exact same order recurs at distinct stamps. The cloud is pending when the
        // external update is accepted, and becomes paired only after the matching odometry.
        replay.cloud_points(stamp, source);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
        EXPECT_EQ(harness.diagnostics().align_runs, runs);
        ASSERT_NO_FATAL_FAILURE(send_external(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        EXPECT_TRUE(harness.wait_until(
            [&] {
                const auto diag = harness.diagnostics();
                return diag.align_runs > runs && diag.registration_attempt &&
                       diag.registration_attempt->sample.stamp_ns ==
                           replay.stamp(stamp).nanoseconds();
            },
            500ms))
            << "a cloud paired at the current external stamp must be observable";
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(stamp).nanoseconds());
        if (stamp == 3300) {
            EXPECT_TRUE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
            EXPECT_EQ(harness.diagnostics().initialization_good_frames, external_votes);
            EXPECT_NO_FATAL_FAILURE(replay.wait_tf(stamp, kExternalX));
        } else {
            EXPECT_FALSE(harness.last_state().pose_valid)
                << "two shadow observations start, but must not count toward, actual warmup";
            EXPECT_EQ(harness.diagnostics().initialization_good_frames, 0);
        }
    }
    const auto tf_after_shadow = harness.diagnostics().tf_published;
    for (int stamp : {3500, 3600, 3700}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, source));
        if (stamp < 3700) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.diagnostics().initialization_good_frames, (stamp - 3400) / 100);
            EXPECT_EQ(harness.diagnostics().tf_published, tf_after_shadow);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3700).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundFourAutoRejectsPairedSparseReturnBeforeWarmup) {
    auto calls = std::make_shared<AlignCallLog>();
    constexpr std::size_t kBackendMinimum = 20;
    auto aligner = std::make_unique<FixedDelayAligner>(0ms, calls, kBackendMinimum);
    C2ReplayScenario replay(true, std::move(aligner), "auto", round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    constexpr double kExternalX = 0.10;
    auto send_external = [&](int stamp) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        replay.external_pose(stamp, kExternalX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    };
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(send_external(stamp));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    const auto external_warmup_frames = harness.diagnostics().initialization_good_frames;
    for (const auto& sample : {std::pair{3250, 10}, std::pair{3350, 50}}) {
        SCOPED_TRACE(sample.second);
        const int cloud_stamp = sample.first;
        const int external_stamp = cloud_stamp - 50;
        if (external_stamp != 3200) {
            ASSERT_NO_FATAL_FAILURE(send_external(external_stamp));
        }
        ASSERT_NO_FATAL_FAILURE(replay.clock(cloud_stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(cloud_stamp, 0.0));
        const std::vector<Eigen::Vector3f> sparse(walls.begin(), walls.begin() + sample.second);
        replay.cloud_points(cloud_stamp, sparse);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(cloud_stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        EXPECT_FALSE(harness.wait_until([&] { return !harness.last_state().pose_valid; }, 280ms))
            << harness.last_state().reason;
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(external_stamp).nanoseconds());
        EXPECT_EQ(harness.diagnostics().initialization_good_frames, external_warmup_frames);
        EXPECT_NO_FATAL_FAILURE(replay.wait_tf(external_stamp, kExternalX, cloud_stamp));
    }
    EXPECT_TRUE(calls->source_sizes().empty());
    for (int stamp : {3400, 3500, 3600}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, stamp, walls));
        if (stamp < 3600) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
}

TEST(LocalizationNodeTest, Issue31RoundFourExternalUpdatesPreserveLidarRecoveryEvidence) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), "auto", round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    const auto floor = d3_ground(12, 12);
    for (int index = 1; index <= 6; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    constexpr double kStoppedX = 0.48;
    const auto stopped = Eigen::Vector3d(kStoppedX, 0.0, 0.0);
    const auto marginal = round_three_spatially_supported_walls(walls);
    for (int stamp : {3900, 4000, 4100, 4200, 4300}) {
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kStoppedX));
        replay.external_pose(stamp, kStoppedX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp + 50, stopped,
                                                       stamp < 4200 ? floor : marginal));
        if (stamp >= 4100) {
            EXPECT_TRUE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
            EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                      replay.stamp(stamp).nanoseconds());
            ASSERT_NO_FATAL_FAILURE(replay.wait_tf(stamp, 0.0, stamp + 50));
        }
    }
    for (int stamp : {4400, 4500, 4600, 4700}) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, stamp, stopped,
                                                       stamp == 4400 ? marginal : walls));
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(4700).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundFourExternalStateSurvivesHardLidarDiscontinuity) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(false, std::move(aligner), "auto", round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    const auto floor = d3_ground(12, 12);
    for (int index = 1; index <= 6; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    constexpr double kLocalOdom = 0.48;
    constexpr double kExternalX = 0.48;
    auto publish_external = [&](int stamp) {
        replay.external_pose(stamp, kExternalX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    };
    for (int stamp : {3900, 4000, 4100}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kLocalOdom));
        ASSERT_NO_FATAL_FAILURE(publish_external(stamp));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(4100, kExternalX - kLocalOdom));

    // The independent state remains current after the odometry discontinuity.
    // Its TF is tied to an old odometry segment until there is a new pair.
    ASSERT_NO_FATAL_FAILURE(replay.clock(4200));
    constexpr double kNewOdom = kLocalOdom + 3.185;
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(4200, kNewOdom));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    const auto before_new_external = harness.diagnostics().tf_published;
    EXPECT_FALSE(harness.wait_until(
        [&] { return harness.diagnostics().tf_published > before_new_external; }, 150ms));

    const auto alignment_attempts = harness.diagnostics().align_runs;
    auto source = walls;
    for (auto& point : source) {
        point.x() -= static_cast<float>(kExternalX);
    }
    registration->set_result(round_two_scan({kExternalX, 0.0, 0.0}));
    for (int stamp : {4300, 4400, 4500, 4600}) {
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kNewOdom));
        ASSERT_NO_FATAL_FAILURE(publish_external(stamp));
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        ASSERT_NO_FATAL_FAILURE(replay.wait_tf(stamp, kExternalX - kNewOdom));

        const int cloud_stamp = stamp + 50;
        ASSERT_NO_FATAL_FAILURE(replay.clock(cloud_stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(cloud_stamp, kNewOdom));
        replay.cloud_points(cloud_stamp, source);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(cloud_stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(stamp).nanoseconds());
        ASSERT_NO_FATAL_FAILURE(replay.wait_tf(stamp, kExternalX - kNewOdom, cloud_stamp));
    }
    EXPECT_EQ(harness.diagnostics().align_runs, alignment_attempts);
}

TEST(LocalizationNodeTest, Issue31RoundFourHardDiscontinuityClearsLidarHandoverWarmup) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    C2ReplayScenario replay(true, std::move(aligner), "auto", round_two_map(),
                            round_two_observability());
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        replay.external_pose(stamp, 0.10);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.10));

    const auto walls = round_two_walls();
    for (int stamp : {3300, 3400}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
        ASSERT_FALSE(harness.last_state().pose_valid);
        ASSERT_EQ(harness.last_state().state, LocalizationState::STATE_INITIALIZING);
        ASSERT_EQ(harness.diagnostics().initialization_good_frames, (stamp - 3200) / 100);
        ASSERT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(3200).nanoseconds());
    }
    const auto old_tf_count = harness.diagnostics().tf_published;
    ASSERT_NO_FATAL_FAILURE(replay.clock(3500));
    // No source changes, seek, or relocalize accompanies this hard odometry step.
    constexpr double kNewOdomX = 3.185;
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3500, kNewOdomX));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().initialization_good_frames, 0);
    EXPECT_EQ(harness.diagnostics().tf_published, old_tf_count);
    const Eigen::Vector3d position{kNewOdomX, 0.0, 0.0};
    for (int stamp : {3600, 3700, 3800}) {
        SCOPED_TRACE(stamp);
        const auto before = harness.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, position, walls));
        // The node stays LOST during recovery. Wait for actual consumption
        // before advancing the test clock or sending another cloud.
        ASSERT_TRUE(harness.wait_until(
            [&] {
                const auto diag = harness.diagnostics();
                return diag.align_runs > before && diag.registration_attempt &&
                       diag.registration_attempt->sample.stamp_ns ==
                           replay.stamp(stamp).nanoseconds();
            },
            1000ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        if (stamp < 3800) {
            EXPECT_FALSE(harness.last_state().pose_valid) << harness.last_state().reason;
            EXPECT_EQ(harness.diagnostics().initialization_good_frames, (stamp - 3500) / 100);
            EXPECT_EQ(harness.diagnostics().tf_published, old_tf_count);
        }
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3800).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundFourStrongLowQualityDoesNotRefreshIndependentAnchor) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("registration_trace_enabled", true);
    C2ReplayScenario replay(false, std::move(aligner), nullptr, round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().state, LocalizationState::STATE_OK);
    const auto independent = harness.diagnostics().independent_correction_stamp_ns;
    ASSERT_EQ(independent, replay.stamp(3200).nanoseconds());

    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, 0.0));
    auto result = round_two_scan(Eigen::Vector3d::Zero());
    // The otherwise strong frame is acceptable for short-term tracking, but
    // 0.18 m residual exceeds the OK quality cutoff of 0.15 m.
    result.mean_residual_m = 0.18;
    registration->set_result(result);
    ASSERT_NO_FATAL_FAILURE(round_two_observe_scan(replay, 3300, walls));
    const auto diagnostics = harness.diagnostics();
    ASSERT_TRUE(diagnostics.registration_trace);
    const auto& trace = *diagnostics.registration_trace;
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_EQ(trace.constraint, "sufficient");
    EXPECT_GE(trace.minimum_planar_fraction, 0.5);
    EXPECT_EQ(diagnostics.accepted_correction.sample.stamp_ns, replay.stamp(3300).nanoseconds());
    EXPECT_FALSE(trace.trust_refreshed);
    EXPECT_EQ(trace.independent_stamp_ns, independent);
    EXPECT_EQ(diagnostics.independent_correction_stamp_ns, independent);
    ASSERT_NO_FATAL_FAILURE(
        round_two_motion_frame(replay, *registration, 3400, Eigen::Vector3d::Zero(), walls));
    EXPECT_EQ(harness.diagnostics().independent_correction_stamp_ns,
              replay.stamp(3400).nanoseconds());
}

TEST(LocalizationNodeTest, Issue31RoundFourWeakHandoverDropsOvertakenPendingClouds) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    auto overrides = round_two_observability();
    overrides.emplace_back("lidar_timeout_sec", 0.8);
    C2ReplayScenario replay(false, std::move(aligner), "auto", round_two_map(), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    const auto walls = round_two_walls();
    const auto floor = d3_ground(12, 12);
    for (int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, Eigen::Vector3d::Zero(), walls));
    }
    ASSERT_TRUE(harness.last_state().pose_valid);
    for (int index = 1; index <= 6; ++index) {
        ASSERT_NO_FATAL_FAILURE(round_two_motion_frame(replay, *registration, 3200 + index * 100,
                                                       {index * 0.08, 0.0, 0.0}, floor));
    }
    ASSERT_FALSE(harness.last_state().pose_valid);
    ASSERT_EQ(harness.last_state().reason, "weak geometry motion budget exhausted");
    constexpr double kStopX = 0.48;
    auto publish_external = [&](int stamp) {
        replay.external_pose(stamp, kStopX);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    };
    for (int stamp : {3900, 4000, 4100}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, kStopX));
        ASSERT_NO_FATAL_FAILURE(publish_external(stamp));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(4100, 0.0));
    auto source = walls;
    for (auto& point : source) {
        point.x() -= static_cast<float>(kStopX);
    }
    registration->set_result(round_two_scan({kStopX, 0.0, 0.0}));
    const auto clean_runs = harness.diagnostics().align_runs;
    for (int cloud_stamp : {4150, 4250}) {
        SCOPED_TRACE(cloud_stamp);
        ASSERT_NO_FATAL_FAILURE(replay.clock(cloud_stamp));
        replay.cloud_points(cloud_stamp, source);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(cloud_stamp).nanoseconds();
            },
            700ms));
        const int external_stamp = cloud_stamp + 50;
        ASSERT_NO_FATAL_FAILURE(replay.clock(external_stamp));
        ASSERT_NO_FATAL_FAILURE(publish_external(external_stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(external_stamp, kStopX));
        EXPECT_FALSE(harness.wait_until(
            [&] {
                return harness.diagnostics().align_runs > clean_runs ||
                       !harness.last_state().pose_valid;
            },
            280ms))
            << harness.last_state().reason;
        EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
        EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
                  replay.stamp(external_stamp).nanoseconds());
        EXPECT_NO_FATAL_FAILURE(replay.wait_tf(external_stamp, 0.0));
    }
    // Clean, newly paired strong observations may still return the LiDAR source.
    for (int stamp : {4400, 4500, 4600, 4700}) {
        ASSERT_NO_FATAL_FAILURE(
            round_two_motion_frame(replay, *registration, stamp, {kStopX, 0.0, 0.0}, walls));
    }
    EXPECT_TRUE(harness.last_state().pose_valid) << harness.last_state().reason;
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
}

TEST(LocalizationNodeTest, Issue31OdometryJumpInvalidatesBeforeRegistrationRejects) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0));
    auto& harness = replay.harness();
    const auto before = harness.diagnostics();
    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    // The 3.185 m lateral step from the issue probe arrives while the previous scan is fresh.
    replay.odom(3300, 0.0, 3.185);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().odom_processed > before.odom_processed; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    const auto first = harness.last_state();
    EXPECT_EQ(first.state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(first.pose_valid);
    EXPECT_DOUBLE_EQ(first.confidence, 0.0);
    EXPECT_EQ(harness.diagnostics().align_runs, before.align_runs);
    const auto sent = harness.diagnostics().tf_published;
    // A downstream TF buffer may retain an old transform. Test new broadcasts directly.
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
}

TEST(LocalizationNodeTest, Issue31RawDriveDivergenceIsInvalidBeforeFirstRejection) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    auto& harness = replay.harness();
    struct OdometrySample {
        int stamp_ms;
        double x_m;
        double y_m;
        double z_m;
    };
    // Issue #31 drive-010-short/events.jsonl, consecutive raw odometry stamps
    // rounded to ms and position relative to the last pre-drive odometry (3.296150001 s).
    // Truth went the opposite way along X. Inject matching, converged scan observations
    // with an unchanged correction, approximately matching recorded TF before 5.862 s.
    const OdometrySample drive[] = {
        {3296, 0.0000, 0.0000, 0.0000},   {3401, -0.0025, -0.0003, 0.0006},
        {3501, 0.0103, -0.0006, 0.0110},  {3602, -0.0003, -0.0004, 0.0163},
        {3700, 0.0043, 0.0000, 0.0271},   {3799, 0.0121, -0.0001, 0.0285},
        {3905, -0.0026, -0.0004, 0.0269}, {4004, -0.0135, -0.0029, 0.0309},
        {4107, 0.0100, -0.0036, 0.0531},  {4206, 0.0003, -0.0035, 0.0577},
        {4307, -0.0100, -0.0011, 0.0610}, {4408, 0.0159, -0.0013, 0.0725},
        {4511, 0.1012, -0.0014, 0.0726},  {4612, 0.2464, -0.0035, 0.0563},
        {4712, 0.3509, 0.0035, 0.0875},   {4812, 0.5735, -0.0031, 0.0237},
    };
    for (const auto& sample : drive) {
        SCOPED_TRACE(sample.stamp_ms);
        ASSERT_NO_FATAL_FAILURE(replay.clock(sample.stamp_ms));
        const auto before = harness.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(
            replay.send_odom(sample.stamp_ms, sample.x_m, sample.y_m, sample.z_m));
        replay.cloud(sample.stamp_ms);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().align_runs > before ||
                       harness.last_state().state == LocalizationState::STATE_LOST;
            },
            700ms));
    }
    // First raw odom with >1 m same-time truth error (truth is ~-0.183 m on
    // this axis). No rejection is injected, and the preceding scan is still fresh.
    ASSERT_NO_FATAL_FAILURE(replay.clock(4911));
    const auto before = harness.diagnostics();
    replay.odom(4911, 0.8732, -0.0114, -0.0763);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().odom_processed > before.odom_processed; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    const auto state = harness.last_state();
    const double error_m = std::hypot(state.x - (-0.183), state.y);
    EXPECT_TRUE(!state.pose_valid || error_m <= 1.0)
        << "published " << error_m << " m before the first recorded registration rejection";
    EXPECT_EQ(harness.diagnostics().align_runs, before.align_runs);
}

TEST(LocalizationNodeTest, Issue31WrappedDriveKeepsSlowReverseValid) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3300, 0.0, LocalizationState::STATE_OK, true));
    // Issue #31 drive-010-short-wrap/events.jsonl, raw odometry's slow reverse
    // projected onto the travel axis. Retain the original measurement cadence.
    const std::pair<int, double> drive[] = {
        {3401, 0.0000},  {3501, 0.0149},  {3602, 0.0069},  {3701, -0.0088}, {3801, -0.0136},
        {3905, -0.0221}, {4004, -0.0425}, {4107, -0.0500}, {4206, -0.0574}, {4308, -0.0731},
        {4408, -0.0917}, {4511, -0.1012}, {4612, -0.1052}, {4712, -0.1264}, {4813, -0.1359},
        {4913, -0.1407}, {5016, -0.1439}, {5116, -0.1581}, {5217, -0.1637}, {5317, -0.1738},
        {5421, -0.1760}, {5520, -0.1847}, {5621, -0.1874},
    };
    for (const auto& [stamp, x] : drive) {
        SCOPED_TRACE(stamp);
        ASSERT_NO_FATAL_FAILURE(replay.frame(stamp, x, LocalizationState::STATE_OK, true));
        EXPECT_NEAR(replay.harness().last_state().x, x, 1e-6);
    }
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(5621, 0.0));
    EXPECT_FALSE(replay.harness().has_lost());
}

TEST(LocalizationNodeTest, Issue31RejectedFramesUseOneBoundedGraceWithoutRestampingTf) {
    auto aligner = std::make_unique<RegistrationResultAligner>();
    auto* registration = aligner.get();
    AlignResult good;
    good.converged = true;
    good.inlier_ratio = 1.0;
    good.mean_residual_m = 0.02;
    registration->set_result(good);
    C2ReplayScenario replay(false, std::move(aligner));
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0));
    auto& harness = replay.harness();

    // The second solution can be an equally plausible match to repeated geometry in isolation.
    // During tracking the pose must still agree with the odometry-based local prediction.
    AlignResult wrong_branch = good;
    wrong_branch.transform.translation().y() = 3.185; // Issue #31 synthetic repeated structure.
    registration->set_result(wrong_branch);
    const auto check_rejection = [&](int stamp) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        const auto before = harness.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(replay.send_pair(stamp, 0.0));
        ASSERT_TRUE(
            harness.wait_until([&] { return harness.diagnostics().align_runs > before; }, 700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        const auto diagnostics = harness.diagnostics();
        EXPECT_FALSE(diagnostics.last_registration_accepted);
        EXPECT_EQ(diagnostics.accepted_correction.sample.stamp_ns,
                  replay.stamp(3200).nanoseconds());
    };
    ASSERT_NO_FATAL_FAILURE(check_rejection(3300));
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().y, 0.0, 1e-6);
    // Let several timer periods pass with paused ROS time. The one rejection
    // cannot become a streak and its old TF stamp cannot advance.
    const auto after_first = harness.diagnostics().align_runs;
    const auto states_before = harness.state_count();
    ASSERT_TRUE(
        harness.wait_until([&] { return harness.state_count() >= states_before + 15; }, 700ms));
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().align_runs, after_first);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0, 3300));

    auto rejected = good;
    rejected.converged = false;
    registration->set_result(rejected);
    ASSERT_NO_FATAL_FAILURE(check_rejection(3400));
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
    registration->set_result(good);
    ASSERT_NO_FATAL_FAILURE(replay.frame(3500, 0.0, LocalizationState::STATE_DEGRADED, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3500, 0.0));

    // The same offset may deliberately be selected by an explicit seed.
    // Two geometrically identical branches cannot be disambiguated by this input alone.
    using Service = diesel_localization_ros::srv::Relocalize;
    const auto client = harness.spy().create_client<Service>("/localization/relocalize");
    ASSERT_TRUE(harness.wait_until([&] { return client->service_is_ready(); }, 700ms));
    auto request = std::make_shared<Service::Request>();
    request->mode = request->MODE_GEOMETRIC;
    request->initial_pose.pose.position.y = wrong_branch.transform.translation().y();
    request->initial_pose.pose.orientation.w = 1.0;
    auto response = client->async_send_request(request);
    ASSERT_EQ(response.wait_for(700ms), std::future_status::ready);
    ASSERT_TRUE(response.get()->accepted);
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_INITIALIZING, false));
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, 0);

    registration->set_result(wrong_branch);
    ASSERT_NO_FATAL_FAILURE(replay.frame(3600, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3700, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3800, 0.0, LocalizationState::STATE_OK, true));
    EXPECT_NEAR(harness.last_state().y, wrong_branch.transform.translation().y(), 1e-6);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3800, 0.0));
}

void issue31_replay_motion_window(bool isolate_path_gate) {
    std::vector<rclcpp::Parameter> overrides;
    if (isolate_path_gate) {
        // Preserve the original rolling-path assertion without the newer trend gate
        // intercepting the same motion. The companion case runs it at the defaults.
        overrides.emplace_back("odom_max_linear_acceleration_mps2", 100.0);
    }
    C2ReplayScenario replay(false, nullptr, nullptr, make_pcd_text(3), overrides);
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    auto& harness = replay.harness();
    int first_invalid_stamp = 0;
    // 0.145 m/50 ms fits the per-sample budget of 0.175 m. Repeating it for
    // 400 ms moves 1.16 m, above the window budget of 1.05 m.
    for (int index = 1; index <= 8; ++index) {
        const auto stamp = 3200 + index * 50;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        const auto before = harness.diagnostics().align_runs;
        ASSERT_NO_FATAL_FAILURE(replay.send_pair(stamp, index * 0.145));
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().align_runs > before ||
                       harness.last_state().state == LocalizationState::STATE_LOST;
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        if (!harness.last_state().pose_valid && first_invalid_stamp == 0) {
            first_invalid_stamp = stamp;
        }
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_LOST);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().odometry_continuity_reason,
              isolate_path_gate ? "odometry accumulated motion outside bounds"
                                : "odometry velocity trend outside acceleration bounds");
    if (!isolate_path_gate) {
        EXPECT_GT(first_invalid_stamp, 3200);
        EXPECT_LT(first_invalid_stamp, 3600);
        const auto tf_count = harness.diagnostics().tf_published;
        EXPECT_FALSE(harness.wait_until(
            [&] { return harness.diagnostics().tf_published > tf_count; }, 150ms));
    }
}

TEST(LocalizationNodeTest, Issue31MotionWindowRejectsIndividuallyPlausibleSteps) {
    issue31_replay_motion_window(true);
}

TEST(LocalizationNodeTest, Issue31RoundTwoDefaultTrendProtectsTheSameD96Trajectory) {
    issue31_replay_motion_window(false);
}

TEST(LocalizationNodeTest, Issue31ClimbAndCloseSamplesRemainValid) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    auto& harness = replay.harness();
    // Constant 2.5 m/s along a synthetic slope, measured in three dimensions.
    for (int index = 1; index <= 5; ++index) {
        const auto stamp = 3200 + index * 100;
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, index * 0.24, 0.0, index * 0.07));
        replay.cloud(stamp);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.clock(3701));
    // 5 mm of noise in a distinct 1 ms sample is covered by the measurement slack.
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3701, 1.205, 0.0, 0.35));
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_OK);
    EXPECT_TRUE(harness.last_state().pose_valid);
    EXPECT_NEAR(harness.last_state().x, 1.205, 1e-6);
    EXPECT_NEAR(harness.last_state().z, 0.35, 1e-6);
}

TEST(LocalizationNodeTest, Issue31DuplicateSamplesCannotExtendTheExtrapolationBudget) {
    C2ReplayScenario replay;
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0));
    auto& harness = replay.harness();
    const auto before = harness.diagnostics().align_runs;
    // Keep odometry fresh while replaying the same cloud and same original odometry.
    // The last calibration is 0.6 s old at the end, below the 1 s LOST timeout.
    for (int stamp = 3300; stamp <= 3800; stamp += 100) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        replay.odom(3200, 0.0);
        replay.cloud(3200);
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_EQ(harness.last_state().state, LocalizationState::STATE_DEGRADED);
    EXPECT_FALSE(harness.last_state().pose_valid);
    EXPECT_EQ(harness.diagnostics().align_runs, before);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(3200).nanoseconds());
    const auto sent = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > sent; }, 150ms));
}

TEST(LocalizationNodeTest, Issue31ExternalPoseCannotUseOdometryAcrossAnInputJump) {
    C2ReplayScenario replay(false, nullptr, "auto");
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    ASSERT_NO_FATAL_FAILURE(replay.frame(3000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3100, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(replay.frame(3200, 0.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 0.0));
    auto& harness = replay.harness();
    ASSERT_NO_FATAL_FAILURE(replay.clock(3300));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3300, 3.185));

    // The external source can establish an absolute pose while no LiDAR correction
    // is trusted. The 3 external stamps lie strictly inside the broken odom bracket.
    for (const int stamp : {3250, 3260, 3270}) {
        replay.external_pose(stamp, 7.0);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().replay_current_external_measurement_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    EXPECT_DOUBLE_EQ(harness.last_state().x, 7.0);
    const auto count = harness.diagnostics().tf_published;
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().tf_published > count; }, 150ms));

    // The next external measurement has an exact, continuous match in the new odom segment.
    ASSERT_NO_FATAL_FAILURE(replay.clock(3400));
    ASSERT_NO_FATAL_FAILURE(replay.send_odom(3400, 3.20));
    replay.external_pose(3400, 7.0);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3400, 3.80));

    // Fresh LiDAR input still cannot clear the previously established fault.
    const auto align_runs = harness.diagnostics().align_runs;
    ASSERT_NO_FATAL_FAILURE(replay.clock(3500));
    ASSERT_NO_FATAL_FAILURE(replay.send_pair(3500, 3.20));
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().align_runs > align_runs; }, 300ms));
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);
    EXPECT_TRUE(harness.last_state().pose_valid);
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3400, 3.80, 3500));
}

TEST(LocalizationNodeTest, Issue31AutoReturnsToLidarAfterItsOdometryRecovers) {
    C2ReplayScenario replay(true, nullptr, "auto");
    ASSERT_NO_FATAL_FAILURE(replay.ready());
    auto& harness = replay.harness();
    for (const int stamp : {3000, 3100, 3200}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_odom(stamp, 0.0));
        replay.external_pose(stamp, 2.0);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(replay.wait_tf(3200, 2.0));
    ASSERT_EQ(harness.last_state().source, LocalizationState::SOURCE_EXTERNAL_ODOM);

    // Clouds return before the odometry resumes. Advance long enough to expire
    // the previous odometry bracket while keeping fresh LiDAR observations pending.
    for (const int stamp : {3350, 3450, 3550, 3650, 3750}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        replay.cloud(stamp);
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().last_cloud_measurement_ns ==
                       replay.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
    EXPECT_FALSE(harness.last_state().pose_valid);
    const auto tf_before = harness.diagnostics().tf_published;

    for (const int stamp : {3800, 3900, 4000}) {
        ASSERT_NO_FATAL_FAILURE(replay.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(replay.send_pair(stamp, 0.0));
        ASSERT_TRUE(harness.wait_until(
            [&] {
                const auto attempt = harness.diagnostics().registration_attempt;
                return attempt && attempt->sample.stamp_ns == replay.stamp(stamp).nanoseconds();
            },
            700ms));
        ASSERT_NO_FATAL_FAILURE(replay.observe_after_input());
        if (stamp < 4000) {
            EXPECT_FALSE(harness.last_state().pose_valid);
            EXPECT_EQ(harness.diagnostics().tf_published, tf_before);
        }
    }
    ASSERT_NO_FATAL_FAILURE(replay.observe(LocalizationState::STATE_OK, true));
    EXPECT_EQ(harness.last_state().source, LocalizationState::SOURCE_SENTRY_LIDAR);
    // The independent LiDAR warmup may choose another global correction. Verify the new stamp.
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              replay.stamp(4000).nanoseconds());
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_tf_measurement_ns == replay.stamp(4000).nanoseconds();
        },
        700ms));
}

TEST(LocalizationNodeTest, C2ReplayForwardSeekClearsHistoryAndRewarms) {
    C2ReplayScenario s;
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_EQ(s.harness().node().now().nanoseconds(), 0);
    const auto startup = s.harness().diagnostics();
    s.odom(10000, 99.0);
    s.cloud(10000);
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().odom_received > startup.odom_received; }, 700ms));
    std::this_thread::sleep_for(120ms);
    EXPECT_EQ(s.harness().diagnostics().odom_processed, startup.odom_processed);
    EXPECT_EQ(s.harness().diagnostics().last_cloud_measurement_ns, 0);
    EXPECT_EQ(s.harness().diagnostics().tf_published, 0U);
    ASSERT_NO_FATAL_FAILURE(s.frame(10000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(10050, 1.1, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(10100, 1.2, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(s.wait_tf(10100, 0.0));
    ASSERT_NO_FATAL_FAILURE(s.clock(20000));
    ASSERT_NO_FATAL_FAILURE(s.expect_reset(10100));
    const auto before = s.harness().diagnostics();
    s.odom(10100, 99.0);
    s.cloud(10100); // Delayed packets from the earlier epoch.
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().odom_received > before.odom_received; }, 700ms));
    std::this_thread::sleep_for(250ms);
    EXPECT_EQ(s.harness().diagnostics().odom_processed, before.odom_processed);
    EXPECT_EQ(s.harness().diagnostics().replay_current_odom_measurement_ns, 0);
    EXPECT_EQ(s.harness().diagnostics().last_cloud_measurement_ns, 0);
    EXPECT_EQ(s.harness().diagnostics().align_runs, before.align_runs);
    ASSERT_NO_FATAL_FAILURE(s.frame(20000, 4.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(20050, 4.1, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(20100, 4.2, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(s.wait_tf(20100, 0.0));
    EXPECT_NEAR(s.harness().last_state().x, 4.2, 1e-6);
}

TEST(LocalizationNodeTest, C2ReplayBackwardSeekDiscardsInFlightAndReusesNoOldOdometry) {
    auto aligner = std::make_unique<D2BlockingAligner>();
    auto* blocked = aligner.get();
    C2ReplayScenario s(false, std::move(aligner));
    blocked->release(3);
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_NO_FATAL_FAILURE(s.frame(30000, 0.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(30050, 0.1, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(30100, 0.2, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(s.clock(30150));
    ASSERT_NO_FATAL_FAILURE(s.send_pair(30150, 0.3));
    ASSERT_TRUE(s.harness().wait_until([&] { return blocked->entered() == 4; }, 1000ms));
    ASSERT_NO_FATAL_FAILURE(s.clock(30200));
    ASSERT_NO_FATAL_FAILURE(
        s.send_pair(30200, 0.4)); // Another old matched frame while alignment is blocked.
    ASSERT_NO_FATAL_FAILURE(s.clock(30050)); // Replay an epoch whose stamps overlap the old one.
    ASSERT_NO_FATAL_FAILURE(s.expect_reset());
    const auto before = s.harness().diagnostics();
    s.odom(30200, 99.0);
    s.cloud(30200); // Future relative to the rewound /clock.
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().odom_received > before.odom_received; }, 700ms));
    std::this_thread::sleep_for(60ms);
    EXPECT_EQ(s.harness().diagnostics().odom_processed, before.odom_processed);
    EXPECT_EQ(s.harness().diagnostics().last_cloud_measurement_ns, 0);
    s.cloud(30050); // Same stamp as an old odometry record. Must wait for new odometry.
    ASSERT_TRUE(s.harness().wait_until(
        [&] {
            return s.harness().diagnostics().last_cloud_measurement_ns ==
                   C2ReplayScenario::stamp(30050).nanoseconds();
        },
        700ms));
    blocked->release(4);
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().align_runs == before.align_runs + 1; }, 700ms));
    std::this_thread::sleep_for(250ms);
    EXPECT_EQ(blocked->entered(), 4U);
    EXPECT_EQ(s.harness().diagnostics().accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(s.harness().diagnostics().initialization_good_frames, 0);
    // The pending cloud may have expired during the deliberate wait. Send a new pair at same stamp.
    blocked->release(7);
    ASSERT_NO_FATAL_FAILURE(s.frame(30050, 0.4, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(30100, 0.5, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(30150, 0.6, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(s.wait_tf(30150, -0.6));
}

TEST(LocalizationNodeTest, C2ReplayExternalSeekClearsFreshnessAndRestartsWarmup) {
    C2ReplayScenario s(true);
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_NO_FATAL_FAILURE(s.frame(40000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40050, 2.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40100, 3.0, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(s.clock(5000));
    ASSERT_NO_FATAL_FAILURE(s.expect_reset());
    s.external_pose(40100, 99.0);
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(s.harness().diagnostics().accepted_correction.sample.stamp_ns, 0);
    ASSERT_NO_FATAL_FAILURE(s.frame(5000, 4.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(5050, 5.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(5100, 6.0, LocalizationState::STATE_OK, true));
    EXPECT_NEAR(s.harness().last_state().x, 6.0, 1e-6);
}

TEST(LocalizationNodeTest, C2ReplayExternalForwardSeekReportsLostAndRewarms) {
    C2ReplayScenario s(true);
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_NO_FATAL_FAILURE(s.frame(40000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40050, 2.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40100, 3.0, LocalizationState::STATE_OK, true));
    auto& harness = s.harness();
    const auto before = harness.diagnostics();
    // 一次前跳恰好达到已配置阈值，仍须切段和报告失锁。
    const int jump_ms = static_cast<int>(
        std::lround(harness.node().get_parameter("lost_timeout_sec").as_double() * 1000));
    const int new_start = 40100 + jump_ms;
    ASSERT_NO_FATAL_FAILURE(s.clock(new_start));
    ASSERT_NO_FATAL_FAILURE(s.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(harness.last_state().reason,
              "external pose stale: node clock discontinuity or rate mismatch");
    const auto cut = harness.diagnostics();
    EXPECT_EQ(cut.replay_epoch, before.replay_epoch + 1);
    EXPECT_EQ(cut.replay_epoch_start_ns, C2ReplayScenario::stamp(new_start).nanoseconds());
    EXPECT_EQ(cut.replay_previous_external_measurement_ns,
              C2ReplayScenario::stamp(40100).nanoseconds());
    EXPECT_EQ(cut.replay_previous_odom_measurement_ns, 0);
    EXPECT_EQ(cut.replay_current_external_measurement_ns, 0);
    EXPECT_EQ(cut.accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(cut.initialization_good_frames, 0);
    EXPECT_EQ(cut.last_tf_measurement_ns, 0);

    s.external_pose(40100, 99.0);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().replay_rejected_stamps > cut.replay_rejected_stamps; },
        700ms));
    ASSERT_NO_FATAL_FAILURE(s.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, 0);

    ASSERT_NO_FATAL_FAILURE(s.frame(new_start, 4.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(
        s.frame(new_start + 50, 5.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(new_start + 100, 6.0, LocalizationState::STATE_OK, true));
    const auto recovered = harness.diagnostics();
    EXPECT_EQ(recovered.replay_current_external_measurement_ns,
              C2ReplayScenario::stamp(new_start + 100).nanoseconds());
    EXPECT_EQ(recovered.replay_previous_external_measurement_ns,
              cut.replay_previous_external_measurement_ns);
    EXPECT_EQ(recovered.tf_published, cut.tf_published);
}

TEST(LocalizationNodeTest, C2ReplayExternalForwardSeekDropsPairedTfUntilRewarmed) {
    // 纯 external 不订阅里程计，配对 TF 只能用允许该路输入的 auto 模式验证。
    C2ReplayScenario s(true, nullptr, "auto");
    ASSERT_NO_FATAL_FAILURE(s.ready());
    auto& harness = s.harness();
    ASSERT_NO_FATAL_FAILURE(s.frame(40000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40050, 2.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(40100, 3.0, LocalizationState::STATE_OK, true));
    s.odom(40100, 1.0);
    ASSERT_NO_FATAL_FAILURE(s.wait_tf(40100, 2.0));

    ASSERT_NO_FATAL_FAILURE(s.clock(50000));
    ASSERT_NO_FATAL_FAILURE(s.observe(LocalizationState::STATE_LOST, false));
    const auto cut = harness.diagnostics();
    EXPECT_EQ(cut.last_tf_measurement_ns, 0);
    EXPECT_EQ(cut.accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(cut.replay_current_odom_measurement_ns, 0);
    EXPECT_EQ(harness.last_state().reason,
              "odometry stale: node clock discontinuity or rate mismatch");
    ASSERT_NO_FATAL_FAILURE(s.frame(50000, 4.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(50050, 5.0, LocalizationState::STATE_INITIALIZING, false));
    EXPECT_EQ(harness.diagnostics().tf_published, cut.tf_published);
    ASSERT_NO_FATAL_FAILURE(s.frame(50100, 6.0, LocalizationState::STATE_OK, true));
    // 新外部位姿尚未同戳配对时不得使用旧校正或旧里程计发布 TF。
    EXPECT_EQ(harness.diagnostics().tf_published, cut.tf_published);
    s.odom(50100, 2.0);
    ASSERT_NO_FATAL_FAILURE(s.wait_tf(50100, 4.0));
}

TEST(LocalizationNodeTest, C2ReplayClockSourceSwitchStartsANewEpoch) {
    C2ReplayScenario s(true);
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_NO_FATAL_FAILURE(s.frame(60000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(60050, 2.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(60100, 3.0, LocalizationState::STATE_OK, true));
    const auto previous = s.harness().diagnostics().replay_epoch;
    ASSERT_TRUE(
        s.harness().node().set_parameter(rclcpp::Parameter("use_sim_time", false)).successful);
    ASSERT_TRUE(s.harness().wait_until(
        [&] {
            const auto d = s.harness().diagnostics();
            return !s.harness().node().get_clock()->ros_time_is_active() &&
                   d.replay_epoch > previous && d.accepted_correction.sample.stamp_ns == 0 &&
                   !s.harness().last_state().pose_valid;
        },
        1500ms));
    const auto wall_epoch = s.harness().diagnostics().replay_epoch;
    ASSERT_TRUE(
        s.harness().node().set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().node().get_clock()->ros_time_is_active(); }, 1500ms));
    ASSERT_NO_FATAL_FAILURE(s.clock(8000));
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().replay_epoch > wall_epoch; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(s.expect_reset());
    ASSERT_NO_FATAL_FAILURE(s.frame(8000, 4.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(8050, 5.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(s.frame(8100, 6.0, LocalizationState::STATE_OK, true));
}

TEST(LocalizationNodeTest, C2ReplayClearsDynamicTfAndBoundsWaitWhileClockPaused) {
    C2ReplayScenario s;
    ASSERT_NO_FATAL_FAILURE(s.ready());
    ASSERT_NO_FATAL_FAILURE(s.clock(70000));
    ASSERT_NO_FATAL_FAILURE(s.mount(70000, "c2_static_sensor", true));
    ASSERT_NO_FATAL_FAILURE(s.mount(70000, "c2_dynamic_sensor", false));
    ASSERT_NO_FATAL_FAILURE(s.send_pair(70000, 1.0, "c2_dynamic_sensor"));
    ASSERT_TRUE(
        s.harness().wait_until([&] { return s.harness().diagnostics().align_runs == 1; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(s.clock(70050));
    ASSERT_NO_FATAL_FAILURE(s.clock(70000)); // Rewind to the exact old dynamic TF stamp.
    ASSERT_NO_FATAL_FAILURE(s.expect_reset());
    const auto before = s.harness().diagnostics();
    // Do not advance /clock while the transform is missing. The callback must
    // finish within the existing 100 ms wait bound, allowing executor slack.
    const auto start = std::chrono::steady_clock::now();
    s.cloud(70000, "c2_dynamic_sensor");
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return !s.harness().diagnostics().cloud_tf_error.empty(); }, 600ms));
    const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);
    EXPECT_EQ(s.harness().node().now().nanoseconds(), C2ReplayScenario::stamp(70000).nanoseconds());
    EXPECT_EQ(s.harness().diagnostics().last_cloud_measurement_ns, 0);
    EXPECT_EQ(s.harness().diagnostics().align_runs, before.align_runs);
    std::printf("C2_TF_WAIT elapsed_ms=%lld ros_ns=%" PRId64 " epoch=%" PRIu64 "\n",
                static_cast<long long>(duration.count()), s.harness().node().now().nanoseconds(),
                s.harness().diagnostics().replay_epoch);
    // Static mount remains valid across the seek; a fresh pair recovers the route.
    ASSERT_NO_FATAL_FAILURE(s.send_pair(70000, 2.0, "c2_static_sensor"));
    ASSERT_TRUE(s.harness().wait_until(
        [&] {
            return s.harness().diagnostics().align_runs == before.align_runs + 1 &&
                   s.harness().diagnostics().cloud_tf_error.empty();
        },
        700ms));
    // F6 startup LOST remains LOST for the first two qualifying frames; no
    // correction is accepted until warmup is complete. Keep that contract.
    ASSERT_NO_FATAL_FAILURE(s.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(s.harness().diagnostics().initialization_good_frames, 1);
    EXPECT_EQ(s.harness().diagnostics().accepted_correction.sample.stamp_ns, 0);
    ASSERT_NO_FATAL_FAILURE(s.clock(70050));
    ASSERT_NO_FATAL_FAILURE(s.send_pair(70050, 2.1));
    ASSERT_TRUE(s.harness().wait_until(
        [&] { return s.harness().diagnostics().align_runs == before.align_runs + 2; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(s.observe(LocalizationState::STATE_LOST, false));
    EXPECT_EQ(s.harness().diagnostics().initialization_good_frames, 2);
    EXPECT_EQ(s.harness().diagnostics().accepted_correction.sample.stamp_ns, 0);
    ASSERT_NO_FATAL_FAILURE(s.frame(70100, 2.2, LocalizationState::STATE_OK, true));
}

TEST(LocalizationNodeTest, C3OdometryKeepsFirstPublisherAndUsesLateHistory) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(scenario.clock(10000));
    auto& harness = scenario.harness();
    const auto duplicate_pub = harness.spy().create_publisher<nav_msgs::msg::Odometry>(
        "/aft_mapped_to_init", rclcpp::SensorDataQoS());
    ASSERT_TRUE(
        harness.wait_until([&] { return duplicate_pub->get_subscription_count() > 0; }, 700ms));
    scenario.odom(10000, 2.0);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().replay_current_odom_measurement_ns ==
                   scenario.stamp(10000).nanoseconds();
        },
        700ms));
    const auto original = harness.diagnostics();
    duplicate_pub->publish(make_odom_msg("base_footprint", scenario.stamp(10000), 99.0, 0.0));
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().odom_processed > original.odom_processed; }, 700ms));
    auto state_after = harness.state_count();
    ASSERT_TRUE(harness.wait_until([&] { return harness.state_count() > state_after; }, 700ms));
    EXPECT_NEAR(harness.last_state().x, 2.0, 1e-6);

    const auto before_invalid = harness.diagnostics();
    duplicate_pub->publish(
        make_odom_msg("c3_unknown_odom_child", scenario.stamp(10000), 99.0, 0.0));
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().odom_received > before_invalid.odom_received; }, 700ms));
    std::this_thread::sleep_for(80ms);
    EXPECT_EQ(harness.diagnostics().odom_processed, before_invalid.odom_processed);
    EXPECT_TRUE(harness.diagnostics().odometry_tf_error.empty());

    // This cloud has no left bracket until the late odometry record arrives.
    scenario.cloud(9950);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_cloud_measurement_ns ==
                   scenario.stamp(9950).nanoseconds();
        },
        700ms));
    EXPECT_EQ(harness.diagnostics().align_runs, original.align_runs);
    scenario.odom(9950, 1.9);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().align_runs == original.align_runs + 1 &&
                   harness.diagnostics().initialization_good_frames == 1;
        },
        700ms));
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, 0);
    EXPECT_EQ(harness.diagnostics().replay_current_odom_measurement_ns,
              scenario.stamp(10000).nanoseconds());
    state_after = harness.state_count();
    ASSERT_TRUE(harness.wait_until([&] { return harness.state_count() > state_after; }, 700ms));
    EXPECT_NEAR(harness.last_state().x, 2.0, 1e-6);

    // Outside the existing history window the packet cannot become an exact match.
    const auto before_too_old = harness.diagnostics();
    scenario.odom(9000, 77.0);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().odom_received > before_too_old.odom_received; }, 700ms));
    std::this_thread::sleep_for(80ms);
    EXPECT_EQ(harness.diagnostics().odom_processed, before_too_old.odom_processed);
    EXPECT_EQ(harness.diagnostics().replay_current_odom_measurement_ns,
              scenario.stamp(10000).nanoseconds());
}

TEST(LocalizationNodeTest, C3CloudReplayDoesNotRefreshOrRegressCorrection) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(
        scenario.frame(10000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(
        scenario.frame(10050, 1.1, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(scenario.frame(10100, 1.2, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(scenario.wait_tf(10100, 0.0));
    auto& harness = scenario.harness();
    const auto publisher = harness.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar", rclcpp::SensorDataQoS());
    ASSERT_TRUE(harness.wait_until([&] { return publisher->get_subscription_count() > 0; }, 700ms));
    const auto before = harness.diagnostics();
    ASSERT_NO_FATAL_FAILURE(scenario.clock(10150));
    publisher->publish(make_cloud_msg("base_footprint", scenario.stamp(10100), 20));
    publisher->publish(make_cloud_msg("base_footprint", scenario.stamp(10050), 20));
    scenario.cloud(10100, "c3_unavailable_mount");
    std::this_thread::sleep_for(160ms);
    const auto after = harness.diagnostics();
    EXPECT_EQ(after.align_runs, before.align_runs);
    EXPECT_EQ(after.last_cloud_measurement_ns, before.last_cloud_measurement_ns);
    EXPECT_EQ(after.last_cloud_received_ros_ns, before.last_cloud_received_ros_ns);
    EXPECT_EQ(after.accepted_correction.sample.stamp_ns,
              before.accepted_correction.sample.stamp_ns);
    EXPECT_EQ(after.last_tf_measurement_ns, before.last_tf_measurement_ns);
    EXPECT_TRUE(after.cloud_tf_error.empty());
    ASSERT_NO_FATAL_FAILURE(scenario.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(scenario.frame(10200, 1.3, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(scenario.wait_tf(10200, 0.0));
}

TEST(LocalizationNodeTest, C3ExpiredUnpairedCloudRetriesWithOriginalPayload) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(scenario.clock(11000));
    auto& harness = scenario.harness();
    const auto publisher = harness.spy().create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar", rclcpp::SensorDataQoS());
    ASSERT_TRUE(harness.wait_until([&] { return publisher->get_subscription_count() > 0; }, 700ms));
    scenario.cloud(11000);
    const auto stamp = scenario.stamp(11000);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().last_cloud_measurement_ns == stamp.nanoseconds(); },
        700ms));
    const auto first = harness.diagnostics();
    const double timeout = harness.node().get_parameter("lidar_timeout_sec").as_double();
    std::this_thread::sleep_for(std::chrono::duration<double>(timeout) + 100ms);
    scenario.odom(11000, 2.0);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().replay_current_odom_measurement_ns == stamp.nanoseconds();
        },
        700ms));
    EXPECT_EQ(harness.diagnostics().align_runs, first.align_runs);
    publisher->publish(make_cloud_msg("c3_unavailable_mount", stamp, 30));
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().align_runs == first.align_runs + 1; }, 700ms));
    const auto sizes = harness.align_log()->source_sizes();
    ASSERT_EQ(sizes.size(), 1U);
    EXPECT_EQ(sizes.front(), 10U);
    EXPECT_EQ(harness.diagnostics().last_cloud_arrival_steady_ns,
              first.last_cloud_arrival_steady_ns);
    EXPECT_TRUE(harness.diagnostics().cloud_tf_error.empty());
}

TEST(LocalizationNodeTest, C2CloudPairingUsesSteadyTimeoutAtBoundary) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(scenario.clock(12000));
    auto& harness = scenario.harness();

    // ROS time is held fixed. A bracket arriving inside the 200 ms default
    // steady-clock wait must pair the queued cloud without a retry.
    const auto inside = harness.diagnostics();
    scenario.cloud(12000);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_cloud_measurement_ns ==
                   scenario.stamp(12000).nanoseconds();
        },
        700ms));
    const auto inside_begin = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(120ms);
    scenario.send_odom(12000, 1.0);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().align_runs == inside.align_runs + 1; }, 700ms));
    const auto inside_done = harness.diagnostics();
    const auto inside_pair_ns =
        inside_done.last_odom_processed_steady_ns - inside_done.last_cloud_arrival_steady_ns;
    const auto inside_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - inside_begin)
                               .count();
    EXPECT_GE(inside_pair_ns, 100'000'000);
    EXPECT_LT(inside_pair_ns, 200'000'000)
        << "inside-threshold case must be measured at the node's receive/process timestamps";

    // A second cloud has no bracket until after the same wall-clock deadline.
    // Its first late odometry packet expires the pending pair; retransmitting
    // the cloud must then let the fresh, exact pair proceed.
    ASSERT_NO_FATAL_FAILURE(scenario.clock(12100));
    const auto outside = harness.diagnostics();
    scenario.cloud(12100);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().last_cloud_measurement_ns ==
                   scenario.stamp(12100).nanoseconds();
        },
        700ms));
    const auto outside_begin = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(260ms);
    scenario.send_odom(12100, 1.1);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            return harness.diagnostics().expired_unpaired_clouds > outside.expired_unpaired_clouds;
        },
        700ms));
    EXPECT_EQ(harness.diagnostics().align_runs, inside.align_runs + 1);
    const auto outside_done = harness.diagnostics();
    const auto outside_pair_ns =
        outside_done.last_odom_processed_steady_ns - outside_done.last_cloud_arrival_steady_ns;
    EXPECT_GE(outside_pair_ns, 200'000'000)
        << "outside-threshold case must cross the default steady-clock deadline";
    const auto outside_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - outside_begin)
                                .count();
    scenario.cloud(12100);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().align_runs == inside.align_runs + 2; }, 700ms));
    EXPECT_EQ(harness.node().now().nanoseconds(), scenario.stamp(12100).nanoseconds());
    std::printf("C2_PAIR_BOUNDARY ros_ns=%" PRId64 " inside_pair_ms=%.3f outside_pair_ms=%.3f "
                "inside_wall_ms=%lld outside_wall_ms=%lld expired=%" PRIu64 "\n",
                harness.node().now().nanoseconds(), static_cast<double>(inside_pair_ns) / 1e6,
                static_cast<double>(outside_pair_ns) / 1e6, static_cast<long long>(inside_ms),
                static_cast<long long>(outside_ms), harness.diagnostics().expired_unpaired_clouds);
}

TEST(LocalizationNodeTest, C3AutoDoesNotAcceptExternalBeforeLatestLidarCorrection) {
    C2ReplayScenario scenario(false, nullptr, "auto");
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(
        scenario.frame(10000, 1.0, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(
        scenario.frame(10050, 1.1, LocalizationState::STATE_INITIALIZING, false));
    ASSERT_NO_FATAL_FAILURE(scenario.frame(10100, 1.2, LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(scenario.wait_tf(10100, 0.0));
    auto& harness = scenario.harness();
    const auto external =
        harness.spy().create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/localization/external_pose", rclcpp::QoS(20));
    ASSERT_TRUE(harness.wait_until([&] { return external->get_subscription_count() > 0; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(scenario.clock(10350)); // lidar expired, odometry is still fresh.
    for (const int stamp : {10090, 10100}) {
        external->publish(make_external_pose_msg("map", scenario.stamp(stamp), 99.0, 0.0));
    }
    ASSERT_TRUE(external->wait_for_all_acked(300ms));
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns,
              scenario.stamp(10100).nanoseconds());
    EXPECT_EQ(harness.diagnostics().replay_current_external_measurement_ns, 0);

    // Fresh external records can take over with new paired TF after source warmup.
    for (const int stamp : {10350, 10400, 10450}) {
        ASSERT_NO_FATAL_FAILURE(scenario.clock(stamp));
        ASSERT_NO_FATAL_FAILURE(scenario.send_odom(stamp, 1.3));
        external->publish(make_external_pose_msg("map", scenario.stamp(stamp), 2.3, 0.0));
        ASSERT_TRUE(harness.wait_until(
            [&] {
                return harness.diagnostics().accepted_correction.sample.stamp_ns ==
                       scenario.stamp(stamp).nanoseconds();
            },
            700ms));
    }
    ASSERT_NO_FATAL_FAILURE(scenario.observe(LocalizationState::STATE_OK, true));
    ASSERT_NO_FATAL_FAILURE(scenario.wait_tf(10450, 1.0));
}

TEST(LocalizationNodeTest, C3ReplayCannotRequeueCloudInvalidatedByTfFault) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(scenario.clock(11000));
    auto& harness = scenario.harness();
    const auto odom_fault = harness.spy().create_publisher<nav_msgs::msg::Odometry>(
        "/aft_mapped_to_init", rclcpp::SensorDataQoS());
    ASSERT_TRUE(
        harness.wait_until([&] { return odom_fault->get_subscription_count() > 0; }, 700ms));
    scenario.cloud(11000);
    const auto stamp = scenario.stamp(11000);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().last_cloud_measurement_ns == stamp.nanoseconds(); },
        700ms));
    odom_fault->publish(make_odom_msg("c3_unknown_odom_child", stamp, 1.0, 0.0));
    ASSERT_TRUE(harness.wait_until([&] { return !harness.diagnostics().odometry_tf_error.empty(); },
                                   700ms));
    scenario.odom(11000, 2.0);
    ASSERT_TRUE(harness.wait_until(
        [&] {
            const auto d = harness.diagnostics();
            return d.odometry_tf_error.empty() &&
                   d.replay_current_odom_measurement_ns == stamp.nanoseconds();
        },
        700ms));
    const auto before = harness.diagnostics();
    scenario.cloud(11000);
    EXPECT_FALSE(harness.wait_until(
        [&] { return harness.diagnostics().align_runs > before.align_runs; }, 150ms));
    EXPECT_EQ(harness.diagnostics().initialization_good_frames, before.initialization_good_frames);
    EXPECT_EQ(harness.diagnostics().accepted_correction.sample.stamp_ns, 0);

    ASSERT_NO_FATAL_FAILURE(scenario.clock(11050));
    ASSERT_NO_FATAL_FAILURE(scenario.send_pair(11050, 2.1));
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().align_runs == before.align_runs + 1; }, 700ms));
}

TEST(LocalizationNodeTest, C3CloudTfRecoveryChecksTheOriginalFailureStamp) {
    C2ReplayScenario scenario;
    ASSERT_NO_FATAL_FAILURE(scenario.ready());
    ASSERT_NO_FATAL_FAILURE(scenario.clock(11000));
    const std::string frame = "c3_dynamic_mount";
    ASSERT_NO_FATAL_FAILURE(scenario.mount(11000, frame, false));
    ASSERT_NO_FATAL_FAILURE(scenario.send_pair(11000, 1.0, frame));
    auto& harness = scenario.harness();
    ASSERT_TRUE(harness.wait_until([&] { return harness.diagnostics().align_runs == 1; }, 700ms));
    ASSERT_NO_FATAL_FAILURE(scenario.clock(11050));
    scenario.cloud(11050, frame);
    ASSERT_TRUE(harness.wait_until(
        [&] { return harness.diagnostics().cloud_tf_error.find(frame) != std::string::npos; },
        700ms));
    const auto fault = harness.diagnostics();

    // Independent dynamic TF exists at the consumed stamp only.
    scenario.cloud(11000, frame);
    EXPECT_FALSE(
        harness.wait_until([&] { return harness.diagnostics().cloud_tf_error.empty(); }, 220ms));
    EXPECT_EQ(harness.diagnostics().cloud_tf_error, fault.cloud_tf_error);
    EXPECT_EQ(harness.diagnostics().align_runs, fault.align_runs);
    EXPECT_EQ(harness.diagnostics().initialization_good_frames, fault.initialization_good_frames);

    // Supplying the original missing transform repairs only that diagnostic route.
    ASSERT_NO_FATAL_FAILURE(scenario.mount(11050, frame, false));
    scenario.cloud(11000, frame);
    ASSERT_TRUE(
        harness.wait_until([&] { return harness.diagnostics().cloud_tf_error.empty(); }, 700ms));
    const auto recovered = harness.diagnostics();
    EXPECT_EQ(recovered.last_cloud_received_ros_ns, fault.last_cloud_received_ros_ns);
    EXPECT_EQ(recovered.align_runs, fault.align_runs);
    EXPECT_EQ(recovered.initialization_good_frames, fault.initialization_good_frames);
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
