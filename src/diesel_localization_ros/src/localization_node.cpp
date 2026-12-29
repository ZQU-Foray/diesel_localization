// Copyright 2026 ZQU-Foray

#include "diesel/localization_ros/localization_node.hpp"

#include "diesel/localization/geometry.hpp"

#include "diesel/localization_ros/adapters.hpp"
#include "diesel/localization_ros/conversion.hpp"

#include <Eigen/Eigenvalues>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/qos.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace diesel::localization_ros {

namespace {

/// 单调时钟差值（毫秒）。用 steady_clock 而不是节点时钟：这里量的是真实耗时，
/// 仿真 /clock 会跳，量它没有意义。
double elapsed_ms(const std::chrono::steady_clock::time_point& begin) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
        .count();
}

} // namespace
namespace {

std::string startup_quality_failure(const diesel::localization::RegistrationSample& sample,
                                    const diesel::localization::RegistrationQuality& quality,
                                    const diesel::localization::HealthConfig& config) {
    std::ostringstream detail;
    detail << "registration within acceptance bounds, warmup qualification failed";
    if (!quality.observable_ok) {
        detail << ", unobservable dofs " << sample.unobservable_count << " > "
               << config.max_unobservable_dofs;
    }
    if (!quality.points_ok) {
        detail << ", source points " << sample.source_points
               << " (required >= " << config.min_source_points << ")";
    }
    if (!quality.residual_ok) {
        detail << ", residual " << sample.mean_residual_m
               << " m (required <= " << config.ok_mean_residual_m << " m)";
    }
    if (!quality.inlier_ok) {
        detail << ", inlier ratio " << sample.inlier_ratio
               << " (required >= " << config.ok_inlier_ratio << ")";
    }
    return detail.str();
}

constexpr double kDefaultStateRateHz = 50.0;
constexpr double kDefaultTfRateHz = 20.0;
constexpr double kDefaultAlignRateHz = 5.0;
constexpr double kDefaultObstacleRateHz = 10.0;
// A 10 ms scheduling tick keeps pairing delay small compared with a 10 Hz lidar period.
constexpr std::chrono::milliseconds kAlignmentSchedulingTick{10};
// Two dispatches per nominal 10 Hz scan interval allow for arrival jitter.
constexpr double kMaxWeakAlignRateHz = 20.0;
// RMUL's fine map contains about 15k points. Bound the scan over fine points and
// the cached target for maps extending beyond the competition field.
constexpr std::size_t kMaxWarmupFinePoints = 200000;
constexpr std::size_t kMaxWarmupTargetPoints = 20000;
// Measure rotation by arc length at a one-metre reference radius. Motion
// budget overrides change when a pose expires, not the geometry's rank.
constexpr double kGeometryRotationReferenceM = 1.0;
// D96 allows short coast after one rejected cloud. The second invalidates through the next trust.
constexpr unsigned kConsecutiveRejectionsWithoutTrust = 2;

std::int64_t steady_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// 回调组互斥，任何提前拒绝也必须清除正在处理标记。
struct OdomCallbackCompletion {
    std::atomic<std::int64_t>& pending;
    ~OdomCallbackCompletion() { pending.store(0); }
};

diesel::localization::PoseSourcePolicy parse_policy(const std::string& value) {
    if (value == "lidar") {
        return diesel::localization::PoseSourcePolicy::kLidar;
    }
    if (value == "external") {
        return diesel::localization::PoseSourcePolicy::kExternal;
    }
    return diesel::localization::PoseSourcePolicy::kAuto;
}

} // namespace

LocalizationNode::LocalizationNode(const rclcpp::NodeOptions& options,
                                   std::unique_ptr<diesel::localization_map::Aligner> aligner)
    : rclcpp::Node("diesel_localization", options), tf_buffer_(get_clock()),
      clusterer_(diesel::localization_map::ResidualClustererConfig{}), health_() {
    map_manifest_ = declare_parameter<std::string>("map_manifest", "");
    rcl_interfaces::msg::ParameterDescriptor config_source_descriptor;
    config_source_descriptor.read_only = true;
    config_source_ = declare_parameter<std::string>("config_source", "", config_source_descriptor);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    odom_parent_alias_ = declare_parameter<std::string>("odom_parent_alias", "");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    if (!odom_parent_alias_.empty() &&
        (odom_parent_alias_ == map_frame_ || odom_parent_alias_ == base_frame_)) {
        throw rclcpp::exceptions::InvalidParameterValueException(
            "odom_parent_alias 不能与 map_frame 或 base_frame 相同");
    }
    voxel_leaf_m_ = declare_parameter<double>("voxel_leaf_m", 0.1);
    map_voxel_leaf_m_ = declare_parameter<double>("map_voxel_leaf_m", 0.25);
    /// Finer prior-map leaf size for a locally constrained warmup retry. Zero disables it.
    map_warmup_voxel_leaf_m_ = declare_parameter<double>("map_warmup_voxel_leaf_m", 0.0);
    if (!std::isfinite(map_warmup_voxel_leaf_m_) || map_warmup_voxel_leaf_m_ < 0.0) {
        throw rclcpp::exceptions::InvalidParameterValueException(
            "map_warmup_voxel_leaf_m must be finite and non-negative");
    }
    residual_threshold_m_ = declare_parameter<double>("residual_threshold_m", 0.3);
    cluster_tolerance_m_ = declare_parameter<double>("cluster_tolerance_m", 0.3);
    verify_map_hashes_ = declare_parameter<bool>("verify_map_hashes", true);
    pose_source_param_ = declare_parameter<std::string>("pose_source", "auto");

    health_config_.ok_mean_residual_m = declare_parameter<double>("ok_mean_residual_m", 0.15);
    health_config_.degraded_mean_residual_m =
        declare_parameter<double>("degraded_mean_residual_m", 0.30);
    health_config_.ok_inlier_ratio = declare_parameter<double>("ok_inlier_ratio", 0.55);
    health_config_.degraded_inlier_ratio = declare_parameter<double>("degraded_inlier_ratio", 0.35);
    health_config_.lost_timeout_sec = declare_parameter<double>("lost_timeout_sec", 1.0);
    health_config_.odom_timeout_sec = declare_parameter<double>("odom_timeout_sec", 0.5);
    health_config_.lidar_timeout_sec = declare_parameter<double>("lidar_timeout_sec", 0.2);
    health_config_.warmup_frames = declare_parameter<int>("warmup_frames", 3);
    health_config_.recover_frames = declare_parameter<int>("recover_frames", 3);
    // 这两条必须在 HealthMonitor 构造之前声明：`HealthMonitor` 按值拷走整份 config，
    // 声明晚了写进 `health_config_` 的值永远进不了状态机（父提交把 `min_source_points`
    // 与 `max_unobservable_dofs` 写在了 `health_` 构造之后，两个参数因此完全无效，
    // 见 decision.md D39）。
    const int min_source_points_param = declare_parameter<int>("min_source_points", 0);
    // 负值等价于「不设下限」：显式夹到 0，避免负值经 size_t 转换变成天文数字。
    health_config_.min_source_points =
        static_cast<std::size_t>(min_source_points_param > 0 ? min_source_points_param : 0);
    health_config_.max_unobservable_dofs = declare_parameter<int>("max_unobservable_dofs", 6);
    health_ = diesel::localization::HealthMonitor(health_config_);

    // D96: engineering bounds for significant continuity faults, pending vehicle calibration.
    rcl_interfaces::msg::ParameterDescriptor guard_desc;
    guard_desc.read_only = true;
    guard_desc.description = "Pose continuity and geometric trust (see README, D96/D98)";
    odometry_motion_config_.max_linear_speed_mps =
        declare_parameter<double>("odom_max_linear_speed_mps", 2.5, guard_desc);
    odometry_motion_config_.max_angular_speed_radps =
        declare_parameter<double>("odom_max_angular_speed_radps", 12.6, guard_desc);
    odometry_motion_config_.translation_slack_m =
        declare_parameter<double>("odom_translation_slack_m", 0.05, guard_desc);
    odometry_motion_config_.rotation_slack_rad =
        declare_parameter<double>("odom_rotation_slack_rad", 0.12, guard_desc);
    odometry_motion_window_sec_ =
        declare_parameter<double>("odom_motion_window_sec", 0.4, guard_desc);
    odometry_max_acceleration_.translation_m =
        declare_parameter<double>("odom_max_linear_acceleration_mps2", 10.0, guard_desc);
    odometry_max_acceleration_.rotation_rad =
        declare_parameter<double>("odom_max_angular_acceleration_radps2", 40.0, guard_desc);
    weak_geometry_motion_limit_.translation_m =
        declare_parameter<double>("weak_geometry_max_translation_m", 0.35, guard_desc);
    weak_geometry_motion_limit_.rotation_rad =
        declare_parameter<double>("weak_geometry_max_rotation_rad", 0.35, guard_desc);
    weak_geometry_time_limit_sec_ =
        declare_parameter<double>("weak_geometry_max_motion_sec", 1.0, guard_desc);
    planar_observability_min_fraction_ =
        declare_parameter<double>("planar_observability_min_fraction", 0.5, guard_desc);
    registration_trace_enabled_ =
        declare_parameter<bool>("registration_trace_enabled", false, guard_desc);
    max_extrapolation_sec_ = declare_parameter<double>("max_extrapolation_sec", 0.5, guard_desc);
    max_registration_innovation_.translation_m =
        declare_parameter<double>("max_registration_translation_m", 0.75, guard_desc);
    max_registration_innovation_.rotation_rad =
        declare_parameter<double>("max_registration_rotation_rad", 0.6, guard_desc);
    const auto check_motion_parameter = [](const char* name, double value,
                                           bool allow_zero = false) {
        if (!std::isfinite(value) || value < 0.0 || (!allow_zero && value == 0.0)) {
            throw rclcpp::exceptions::InvalidParameterValueException(
                std::string(name) +
                (allow_zero ? " must be finite and nonnegative" : " must be finite and positive"));
        }
    };
    check_motion_parameter("odom_max_linear_speed_mps",
                           odometry_motion_config_.max_linear_speed_mps);
    check_motion_parameter("odom_max_angular_speed_radps",
                           odometry_motion_config_.max_angular_speed_radps);
    check_motion_parameter("odom_translation_slack_m", odometry_motion_config_.translation_slack_m,
                           true);
    check_motion_parameter("odom_rotation_slack_rad", odometry_motion_config_.rotation_slack_rad,
                           true);
    check_motion_parameter("odom_motion_window_sec", odometry_motion_window_sec_);
    check_motion_parameter("odom_max_linear_acceleration_mps2",
                           odometry_max_acceleration_.translation_m);
    check_motion_parameter("odom_max_angular_acceleration_radps2",
                           odometry_max_acceleration_.rotation_rad);
    check_motion_parameter("weak_geometry_max_translation_m",
                           weak_geometry_motion_limit_.translation_m);
    check_motion_parameter("weak_geometry_max_rotation_rad",
                           weak_geometry_motion_limit_.rotation_rad);
    check_motion_parameter("weak_geometry_max_motion_sec", weak_geometry_time_limit_sec_);
    check_motion_parameter("planar_observability_min_fraction", planar_observability_min_fraction_);
    if (planar_observability_min_fraction_ > 1.0) {
        throw rclcpp::exceptions::InvalidParameterValueException(
            "planar_observability_min_fraction must not exceed 1");
    }
    check_motion_parameter("max_extrapolation_sec", max_extrapolation_sec_);
    check_motion_parameter("max_registration_translation_m",
                           max_registration_innovation_.translation_m);
    check_motion_parameter("max_registration_rotation_rad",
                           max_registration_innovation_.rotation_rad);

    // 融合层滤波（decision.md D24）。默认关闭；关闭时 update() 逐字节透传量测，
    // 位姿更新路径与引入滤波前完全一致。只暴露三个现场真正会调的旋钮，
    // 其余噪声参数按 D22 的实测基线取默认值。
    filter_config_.enabled = declare_parameter<bool>("filter_enabled", false);
    filter_config_.measurement_noise_translation_m =
        declare_parameter<double>("filter_measurement_noise_m", 0.05);
    filter_config_.unobservable_noise_scale =
        declare_parameter<double>("filter_unobservable_noise_scale", 10.0);
    pose_filter_ = diesel::localization::PoseEkf(filter_config_);
    // 不可观方向的方差倍数与融合层共用同一个参数：状态消息里的协方差也要按它放大，
    // 否则下游按协方差加权时会把「其实没被约束」的方向当成高可信观测（decision.md D43）。
    unobservable_noise_scale_ = filter_config_.unobservable_noise_scale;
    if (filter_config_.enabled) {
        RCLCPP_INFO(get_logger(), "融合层 EKF 已启用: 量测噪声=%.3f m 不可观方向倍数=%.1f",
                    filter_config_.measurement_noise_translation_m,
                    filter_config_.unobservable_noise_scale);
    }

    diesel::localization_map::AlignOptions align_options;
    align_options.max_iterations = declare_parameter<int>("align_max_iterations", 10);
    align_options.max_correspondence_distance_m =
        declare_parameter<double>("align_max_correspondence_m", 0.5);
    const auto gicp_k = declare_parameter<std::int64_t>("gicp_k_correspondences", 20);
    const bool gicp_k_valid =
        gicp_k >= diesel::localization_map::AlignOptions::kMinGicpCorrespondences &&
        gicp_k <= std::numeric_limits<int>::max();
    if (gicp_k_valid) {
        align_options.gicp_k_correspondences = static_cast<int>(gicp_k);
    }
    max_correspondence_distance_m_ = align_options.max_correspondence_distance_m;

    // 视场裁切与可观测性（decision.md D23）。默认值必须让改造前后行为等价：
    // 360x180 走 crop_by_fov 的全视场直通分支，阈值 0 表示不做方向约束。
    fov_horizontal_deg_ = declare_parameter<double>("fov_horizontal_deg", 360.0);
    fov_vertical_deg_ = declare_parameter<double>("fov_vertical_deg", 180.0);
    fov_center_yaw_deg_ = declare_parameter<double>("fov_center_yaw_deg", 0.0);
    observability_ratio_threshold_ =
        declare_parameter<double>("observability_ratio_threshold", 0.0);
    profile_enabled_ = declare_parameter<bool>("profile_enabled", false);
    // 有效时限与判据一次打全（审计 L6 / L5 / decision.md D59）：同一套代码在
    // `sentry.yaml` 与仿真 launch 里有两套阈值（1.0/0.5/0.2 与 5.0/2.0/2.5），
    // 现场对着日志吵架时最容易把「时限不同」误判成「算法不同」。
    // 这里打印的是参数合并后的**最终值**，不是 README 默认值。
    const std::string node_name = get_fully_qualified_name();
    RCLCPP_INFO(get_logger(),
                "有效时限: odom=%.2fs lidar=%.2fs lost=%.2fs 启动=%d 帧 恢复=%d 帧"
                " | node=%s config_source=%s",
                health_config_.odom_timeout_sec, health_config_.lidar_timeout_sec,
                health_config_.lost_timeout_sec, health_config_.warmup_frames,
                health_config_.recover_frames, node_name.c_str(), config_source_.c_str());
    RCLCPP_INFO(get_logger(),
                "有效判据: fov=%.1fx%.1f° voxel=%.2fm min_source_points=%zu "
                "max_unobservable_dofs=%d observability_ratio=%.3f"
                " | node=%s config_source=%s",
                fov_horizontal_deg_, fov_vertical_deg_, voxel_leaf_m_,
                health_config_.min_source_points, health_config_.max_unobservable_dofs,
                observability_ratio_threshold_, node_name.c_str(), config_source_.c_str());
    // 后端由编译期开关决定（decision.md D21）。启动时把实际后端打出来，
    // 免得出现「文档说 GICP、实际跑 ICP」这种只能在事后靠精度异常才发现的情况。
    // 注入后端只用于离线回放与节点级测试，日志必须明说，否则现场会误判成默认后端。
    const bool injected_aligner = static_cast<bool>(aligner);
    if (injected_aligner) {
        aligner_ = std::move(aligner);
        RCLCPP_INFO(get_logger(), "配准后端: 注入（测试） | node=%s config_source=%s",
                    node_name.c_str(), config_source_.c_str());
    } else {
        aligner_ = diesel::localization_map::make_aligner(align_options);
        if (map_warmup_voxel_leaf_m_ > 0.0 && map_warmup_voxel_leaf_m_ < map_voxel_leaf_m_ &&
            observability_ratio_threshold_ > 0.0) {
            warmup_map_.aligner = diesel::localization_map::make_aligner(align_options);
        }
        RCLCPP_INFO(get_logger(), "配准后端: %s | node=%s config_source=%s",
                    diesel::localization_map::default_aligner_name().c_str(), node_name.c_str(),
                    config_source_.c_str());
    }

    diesel::localization_map::ResidualClustererConfig cluster_config;
    cluster_config.residual_threshold_m = residual_threshold_m_;
    cluster_config.cluster_tolerance_m = cluster_tolerance_m_;
    cluster_config.min_cluster_size = declare_parameter<int>("min_cluster_size", 5);
    cluster_config.max_cluster_size = declare_parameter<int>("max_cluster_size", 500);
    clusterer_ = diesel::localization_map::ResidualClusterer(cluster_config);

    policy_ = parse_policy(pose_source_param_);

    const auto state_rate = declare_parameter<double>("state_rate_hz", kDefaultStateRateHz);
    const auto tf_rate = declare_parameter<double>("tf_rate_hz", kDefaultTfRateHz);
    const auto align_rate = declare_parameter<double>("align_rate_hz", kDefaultAlignRateHz);
    /// Optional rate ceiling while initializing or tracking with weak planar geometry.
    const auto weak_align_rate = declare_parameter<double>("align_weak_burst_rate_hz", 0.0);
    const double normal_align_rate = std::max(1.0, align_rate);
    if (!std::isfinite(weak_align_rate) || weak_align_rate < 0.0 ||
        weak_align_rate > kMaxWeakAlignRateHz) {
        throw rclcpp::exceptions::InvalidParameterValueException(
            "align_weak_burst_rate_hz must be between 0 and 20 Hz");
    }
    normal_align_period_ = std::chrono::duration<double>(1.0 / normal_align_rate);
    if (weak_align_rate > normal_align_rate) {
        burst_align_period_ = std::chrono::duration<double>(1.0 / weak_align_rate);
    }
    const auto obstacle_rate =
        declare_parameter<double>("obstacle_rate_hz", kDefaultObstacleRateHz);

    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/livox/lidar");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/aft_mapped_to_init");
    const auto external_topic =
        declare_parameter<std::string>("external_pose_topic", "/localization/external_pose");

    // 回调组按「谁阻塞谁」划分（decision.md D30）：配准与聚类能吃掉上百毫秒，
    // 若与 200 Hz 的里程计挤在一个 MutuallyExclusive 组里，即使 executor 是多线程的，
    // 里程计也只能等配准跑完——那正是 L1 里 odom 队列被打满、最后误报断流的成因。
    odom_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cloud_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    align_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    obstacle_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    publish_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    const auto state_qos = rclcpp::QoS(10).reliable().transient_local();
    const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
    const auto obstacle_qos = rclcpp::QoS(10).reliable();

    state_pub_ = create_publisher<diesel_localization_ros::msg::LocalizationState>(
        "localization/state", state_qos);
    map_meta_pub_ =
        create_publisher<diesel_localization_ros::msg::MapMeta>("localization/map_meta", map_qos);
    obstacle_pub_ = create_publisher<diesel_localization_ros::msg::DynamicObstacleArray>(
        "localization/dynamic_obstacles", obstacle_qos);

    if (policy_ != diesel::localization::PoseSourcePolicy::kExternal) {
        rclcpp::SubscriptionOptions cloud_options;
        cloud_options.callback_group = cloud_group_;
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic, rclcpp::SensorDataQoS(),
            std::bind(&LocalizationNode::on_cloud, this, std::placeholders::_1), cloud_options);
        rclcpp::SubscriptionOptions odom_options;
        odom_options.callback_group = odom_group_;
        // README 的接口表把 `/aft_mapped_to_init` 声明为 sensor_data；上游 point_lio 以
        // best_effort 发布，订阅端若坚持 reliable，DDS 会判 QoS 不兼容，一帧都到不了回调。
        const auto odom_qos = rclcpp::SensorDataQoS();
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, odom_qos,
            std::bind(&LocalizationNode::on_odometry, this, std::placeholders::_1), odom_options);
        RCLCPP_INFO(get_logger(), "odometry 订阅 QoS: %s, depth=%zu（README 声明为 sensor_data）",
                    odom_qos.reliability() == rclcpp::ReliabilityPolicy::BestEffort ? "best_effort"
                                                                                    : "reliable",
                    odom_qos.depth());
    }
    if (policy_ != diesel::localization::PoseSourcePolicy::kLidar) {
        rclcpp::SubscriptionOptions external_options;
        external_options.callback_group = odom_group_;
        external_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            external_topic, rclcpp::QoS(20),
            std::bind(&LocalizationNode::on_external_pose, this, std::placeholders::_1),
            external_options);
    }

    relocalize_srv_ = create_service<diesel_localization_ros::srv::Relocalize>(
        "localization/relocalize",
        std::bind(&LocalizationNode::on_relocalize, this, std::placeholders::_1,
                  std::placeholders::_2),
        rmw_qos_profile_services_default, service_group_);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    if (!gicp_k_valid && !injected_aligner && aligner_->minimum_input_points() != 0) {
        lidar_backend_error_ = "GICP disabled: gicp_k_correspondences out of range [3, INT_MAX]: " +
                               std::to_string(gicp_k);
        RCLCPP_ERROR(get_logger(), "%s", lidar_backend_error_.c_str());
    }
    load_map();

    // 回放任意回退、时钟源切换，或一次前跳达到现有失锁时限，都开启新代际（D90）。
    // post callback 可能持有 ROS 时钟锁，不能在其中访问节点状态锁或 now()。
    using_sim_time_ = get_parameter("use_sim_time").as_bool();
    clock_source_active_ = get_clock()->ros_time_is_active();
    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_backward.nanoseconds = -1;
    const double forward_ns = health_config_.lost_timeout_sec * 1e9;
    if (std::isfinite(forward_ns) && forward_ns > 0.0 &&
        forward_ns < static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
        threshold.min_forward.nanoseconds = static_cast<std::int64_t>(std::ceil(forward_ns));
    }
    clock_jump_handler_ = get_clock()->create_jump_callback(
        [this] { clock_jump_notifications_.fetch_add(1); },
        [this](const rcl_time_jump_t& jump) {
            clock_jump_forward_.store(jump.clock_change == RCL_ROS_TIME_NO_CHANGE &&
                                      jump.delta.nanoseconds > 0);
            clock_jump_notifications_.fetch_add(1);
        },
        threshold);

    state_timer_ =
        create_wall_timer(std::chrono::duration<double>(1.0 / std::max(1.0, state_rate)),
                          std::bind(&LocalizationNode::on_state_timer, this), publish_group_);
    tf_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / std::max(1.0, tf_rate)),
                                  std::bind(&LocalizationNode::on_tf_timer, this), publish_group_);
    align_timer_ = create_wall_timer(
        burst_align_period_.count() > 0.0 ? std::chrono::duration<double>(kAlignmentSchedulingTick)
                                          : normal_align_period_,
        std::bind(&LocalizationNode::on_align_timer, this), align_group_);
    obstacle_timer_ =
        create_wall_timer(std::chrono::duration<double>(1.0 / std::max(1.0, obstacle_rate)),
                          std::bind(&LocalizationNode::on_obstacle_timer, this), obstacle_group_);

    // 保留 TransformListener 的专用线程和标准 QoS；输入缓冲不接纳本节点的校正边。
    input_tf_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions input_tf_options;
    input_tf_options.callback_group = input_tf_group_;
    input_tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", tf2_ros::DynamicListenerQoS(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message) { on_input_tf(message, false); },
        input_tf_options);
    input_tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", tf2_ros::StaticListenerQoS(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message) { on_input_tf(message, true); },
        input_tf_options);
    rclcpp::ExecutorOptions tf_executor_options;
    tf_executor_options.context = get_node_base_interface()->get_context();
    input_tf_executor_ =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>(tf_executor_options);
    input_tf_executor_->add_callback_group(input_tf_group_, get_node_base_interface());
    tf_buffer_.setUsingDedicatedThread(true);
    input_tf_thread_ = std::thread([this] {
        const auto context = get_node_base_interface()->get_context();
        while (!input_tf_stop_.load() && rclcpp::ok(context)) {
            // 有界等待保证在取消 executor 与进入 spin_once 竞争时也能结束线程。
            input_tf_executor_->spin_once(std::chrono::milliseconds(100));
        }
    });
}

LocalizationNode::~LocalizationNode() {
    clock_jump_handler_.reset();
    input_tf_stop_.store(true);
    input_tf_executor_->cancel();
    if (input_tf_thread_.joinable()) {
        input_tf_thread_.join();
    }
}

void LocalizationNode::load_map() {
    if (map_manifest_.empty()) {
        RCLCPP_ERROR(get_logger(), "map_manifest 未设置，定位节点无法启动地图配准");
        mark_map_unavailable("map_manifest 未设置");
        return;
    }
    diesel::localization_map::PriorMap map;
    // 加载路径不许把异常抛给 executor：地图文件是外部输入，畸形头/内存不足都必须变成
    // 「地图不可用」这一条可观测结论（audit L10）。
    bool loaded = false;
    std::string load_error;
    std::size_t skipped_pcd_lines = 0U;
    try {
        const auto result =
            diesel::localization_map::load_prior_map(map_manifest_, &map, verify_map_hashes_);
        loaded = result.ok;
        load_error = result.error;
        skipped_pcd_lines = result.skipped_pcd_lines;
    } catch (const std::exception& exception) {
        load_error = exception.what();
    }
    if (!loaded) {
        RCLCPP_ERROR(get_logger(), "加载先验地图失败: %s", load_error.c_str());
        mark_map_unavailable("加载先验地图失败: " + load_error);
        return;
    }
    // 被跳过的 ascii 行不能静默消失：地图里真的有空洞、或者导出工具写坏了格式，
    // 都得让操作者在地图装载时就看到（审计 L18，decision.md D54）。
    {
        std::lock_guard<std::mutex> lock(mutex_);
        skipped_pcd_lines_ = skipped_pcd_lines;
    }
    if (skipped_pcd_lines > 0U) {
        RCLCPP_WARN(get_logger(),
                    "先验地图有 %zu 行被跳过（字段数不足或 x/y/z 非有限），装载点数 %zu；"
                    "地图若有空洞请检查导出流程",
                    skipped_pcd_lines, map.cloud.size());
    }
    if (map_warmup_voxel_leaf_m_ > 0.0 && map_warmup_voxel_leaf_m_ < map_voxel_leaf_m_ &&
        observability_ratio_threshold_ > 0.0) {
        auto fine = diesel::localization_map::voxel_downsample(map.cloud, map_warmup_voxel_leaf_m_);
        if (fine.size() <= kMaxWarmupFinePoints) {
            warmup_map_.fine_points = std::move(fine);
            RCLCPP_INFO(get_logger(), "先验地图预热细化: leaf=%.2f m fine_points=%zu",
                        map_warmup_voxel_leaf_m_, warmup_map_.fine_points.size());
        } else {
            RCLCPP_WARN(get_logger(), "先验地图预热细化超过点数预算，沿用主地图: fine_points=%zu",
                        fine.size());
        }
    }
    if (map_voxel_leaf_m_ > 0.0) {
        map.cloud = diesel::localization_map::voxel_downsample(map.cloud, map_voxel_leaf_m_);
    }
    map_ = std::move(map);
    for (const auto& point : map_.cloud.points) {
        map_seed_bounds_.extend(point.head<2>().cast<double>().eval());
    }
    has_map_ = true;
    // 目标侧索引与法向只建一次：每帧重建是配准之外最贵的固定开销，
    // 而它们只依赖地图，不依赖当前帧（decision.md D25）。
    map_index_ = std::make_shared<diesel::localization_map::PointCloudIndex>(
        map_.cloud, max_correspondence_distance_m_);
    // 法向邻域取 2 倍地图体素边长：单个体素内的点不足以定义一个面片。
    // 体素参数为 0（不降采样）时退回 2 m，覆盖多数室内墙面的局部曲率。
    const double normal_cell = 2.0 * (map_voxel_leaf_m_ > 0.0 ? map_voxel_leaf_m_ : 1.0);
    map_normals_ =
        std::make_shared<diesel::localization_map::NormalCache>(map_.cloud, normal_cell, 6);
    if (observability_ratio_threshold_ > 0.0) {
        RCLCPP_INFO(get_logger(), "可观测性分析已启用: 阈值=%.3f 法向覆盖=%.1f%%",
                    observability_ratio_threshold_, 100.0 * map_normals_->coverage());
    }
    // 残差聚类的 target 哈希格同样只依赖地图（decision.md D35）：这里是唯一的地图装载点，
    // 所以也只在这里重建一次，10 Hz 的聚类路径直接复用。
    clusterer_.set_target(map_.cloud);

    RCLCPP_INFO(get_logger(), "先验地图已加载: version=%s pcd=%zu grid=%dx%d",
                map_.manifest.version.c_str(), map_.cloud.size(), map_.grid.width,
                map_.grid.height);

    map_meta_pub_->publish(to_msg_map_meta(map_.manifest, now().nanoseconds()));
}

void LocalizationNode::mark_map_unavailable(const std::string& reason) {
    // 失败必须变成一条可被下游读到的事实，而不是一行日志：父提交上这里只打 ERROR 就
    // return，健康状态停在 `INITIALIZING`、`publish_tf()` 的闸门又只挡 `LOST`，
    // 于是没有地图的节点照样以 20 Hz 广播单位阵 `map → odom`（decision.md D36）。
    std::lock_guard<std::mutex> lock(mutex_);
    map_error_ = reason;
    has_map_ = false;
    health_status_ = health_.enter_lost("map unavailable: " + reason, now().nanoseconds());
}

std::int64_t LocalizationNode::synchronize_clock_locked() {
    const bool sim_time = get_parameter("use_sim_time").as_bool();
    const bool replay_path = sim_time || using_sim_time_ || replay_epoch_ != 0;
    std::uint64_t notifications;
    std::int64_t now_ns;
    bool source_active;
    bool forward_jump;
    do {
        notifications = clock_jump_notifications_.load();
        source_active = get_clock()->ros_time_is_active();
        // 参数请求与 TimeSource 实际切换不必同时发生，中间没有共同可用时钟。
        now_ns = replay_path && sim_time != source_active ? 0 : now().nanoseconds();
        forward_jump = clock_jump_forward_.load();
    } while (notifications % 2 != 0 || notifications != clock_jump_notifications_.load());
    // 只有显式启用 /clock 的回放或 source 切换才开启新启动代际。
    // 普通墙钟异常继续遵守 F3/F6 的失锁及显式恢复契约。
    if (sim_time != using_sim_time_ || (replay_path && source_active != clock_source_active_) ||
        (sim_time && notifications != observed_clock_notifications_)) {
        const bool forward_replay = sim_time && using_sim_time_ && source_active &&
                                    clock_source_active_ && forward_jump &&
                                    notifications != observed_clock_notifications_;
        using_sim_time_ = sim_time;
        reset_replay_epoch_locked(now_ns, forward_replay);
    }
    if (replay_epoch_waiting_clock_ && now_ns > 0) {
        replay_epoch_start_ns_ = now_ns;
        replay_epoch_waiting_clock_ = false;
    }
    clock_has_seen_positive_time_ = clock_has_seen_positive_time_ || now_ns > 0;
    clock_source_active_ = source_active;
    observed_clock_notifications_ = notifications;
    return now_ns;
}

void LocalizationNode::reset_replay_epoch_locked(std::int64_t now_ns, bool forward_jump) {
    ++replay_epoch_;
    // 第一次建立正的回放时钟以前没有旧代际数据，允许 C1 的合法启动前包围样本。
    // 已有时间基准后的真正切段必须以新时钟起点隔离；切换中为零则等待首个正值。
    replay_epoch_start_ns_ = clock_has_seen_positive_time_ ? now_ns : 0;
    replay_epoch_waiting_clock_ = clock_has_seen_positive_time_ && now_ns <= 0;
    // 前跳与 F3 时钟故障无法仅凭 /clock 区分。保留上段量测的诊断证据，
    // 新段实际量测及配对历史仍清空，诊断戳不参与新段健康、配对或校正。
    if (forward_jump && clock_has_seen_positive_time_) {
        if (last_odom_ns_ > 0) {
            replay_previous_odom_measurement_ns_ = last_odom_ns_;
        }
        if (policy_ == diesel::localization::PoseSourcePolicy::kExternal &&
            trusted_correction_.metadata.source ==
                diesel::localization::PoseSource::kExternalOdom) {
            replay_previous_external_measurement_ns_ = trusted_correction_.metadata.sample.stamp_ns;
            replay_waiting_for_external_after_forward_jump_ =
                replay_previous_external_measurement_ns_ > 0;
        }
    } else {
        replay_previous_odom_measurement_ns_ = 0;
        replay_previous_external_measurement_ns_ = 0;
        replay_waiting_for_external_after_forward_jump_ = false;
    }
    odom_history_.clear();
    odometry_motion_window_.clear();
    short_odometry_motion_ = {};
    long_odometry_motion_ = {};
    odometry_speed_change_ = {};
    planar_trust_ = {};
    first_warmup_correction_.reset();
    relocalization_seed_assurance_.clear();
    odometry_segment_floor_ns_ = 0;
    odometry_continuity_reason_.clear();
    latest_cloud_.reset();
    latest_cloud_stamp_ns_ = 0;
    latest_cloud_profile_ = CloudProfile{};
    last_consumed_cloud_stamp_ns_ = 0;
    expired_unpaired_cloud_stamp_ns_ = 0;
    last_cloud_rx_ns_ = 0;
    last_cloud_arrival_steady_ns_ = 0;
    last_cloud_processed_steady_ns_ = 0;
    pending_clouds_.clear();
    matched_cloud_.reset();
    pending_relocalization_.reset();
    last_relocalize_request_ns_ = 0;
    last_odom_ns_ = 0;
    has_odom_ = false;
    last_odom_arrival_steady_ns_.store(0);
    last_odom_processed_steady_ns_ = 0;
    last_odom_processed_ros_ns_ = 0;
    last_odom_processing_delay_sec_ = 0.0;
    last_external_ns_ = 0;
    has_current_external_correction_ = false;
    lidar_return_floor_ns_ = 0;
    external_return_requires_geometry_ = false;
    established_lidar_at_weak_handover_ = false;
    weak_exhausted_ns_ = 0;
    clear_recovery_evidence_locked();
    lidar_loss_before_external_.clear();
    trusted_correction_ = TrustedCorrection{};
    registration_attempt_.reset();
    registration_trace_.reset();
    registration_rejection_reason_.clear();
    consecutive_registration_rejections_ = 0;
    last_registration_accepted_ = false;
    last_tf_measurement_ns_ = 0;
    last_state_pose_measurement_ns_ = 0;
    last_tf_published_ros_ns_ = 0;
    last_tf_published_steady_ns_ = 0;
    odom_to_base_.setIdentity();
    map_to_base_.setIdentity();
    alignment_seed_.setIdentity();
    // 回放新段的先验与首次启动一致，不使用显式重定位的硬切量测先验（D5）。
    pose_filter_ = diesel::localization::PoseEkf(filter_config_);
    cloud_tf_error_.clear();
    cloud_tf_failure_stamp_ns_ = 0;
    odometry_tf_error_.clear();
    // BufferCore::clear 清除动态历史；静态外参与地图不随回放时刻变化。
    tf_buffer_.clear();
    health_.reset();
    health_status_ = diesel::localization::HealthStatus{};
    health_status_.state = diesel::localization::HealthState::kInitializing;
    health_status_.reason = "replay clock epoch changed";
    initialization_first_failure_.clear();
    initialization_measurement_wait_.clear();
    initialization_registration_detail_.clear();
    initialization_current_reason_ = health_status_.reason;
    RCLCPP_WARN(get_logger(),
                "回放时钟切段: epoch=%llu start_ns=%lld observed_ns=%lld use_sim_time=%d",
                static_cast<unsigned long long>(replay_epoch_),
                static_cast<long long>(replay_epoch_start_ns_), static_cast<long long>(now_ns),
                using_sim_time_);
}

bool LocalizationNode::replay_stamp_allowed_locked(std::int64_t stamp_ns, std::int64_t now_ns) {
    // 一旦显式切段，新的数据必须处于观察到的新时钟区间。不猜测上游的时钟偏移。
    if ((!using_sim_time_ && replay_epoch_ == 0) ||
        (now_ns > 0 && (replay_epoch_start_ns_ == 0 ||
                        (stamp_ns >= replay_epoch_start_ns_ && stamp_ns <= now_ns)))) {
        return true;
    }
    ++replay_rejected_stamps_;
    return false;
}

void LocalizationNode::on_input_tf(const tf2_msgs::msg::TFMessage::ConstSharedPtr& message,
                                   bool is_static) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    for (const auto& transform : message->transforms) {
        const auto& parent = transform.header.frame_id;
        const auto& child = transform.child_frame_id;
        // 过滤整条校正边（含逆向发布）：父/子变换不得经本节点自己的 map↔odom 输出闭环求得。
        if ((parent == map_frame_ && child == odom_frame_) ||
            (parent == odom_frame_ && child == map_frame_)) {
            continue;
        }
        if (!is_static && (using_sim_time_ || replay_epoch_ != 0)) {
            std::int64_t stamp_ns = 0;
            if (!to_timestamp_ns(transform.header.stamp, &stamp_ns) ||
                !replay_stamp_allowed_locked(stamp_ns, now_ns)) {
                continue;
            }
        }
        try {
            tf_buffer_.setTransform(transform, "input_tf", is_static);
        } catch (const tf2::TransformException& exception) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "丢弃输入 TF: %s",
                                 exception.what());
        }
    }
}

bool LocalizationNode::lookup_input_transform(
    const std::string& target_frame, const std::string& source_frame, const rclcpp::Time& time,
    std::chrono::milliseconds timeout, Eigen::Isometry3d* target_from_source, std::string* error) {
    // 查的是量测时刻的 TF，但阻塞上限是处理等待时间：/clock 暂停时也必须到期。
    // 仍沿用调用者的等待上限（点云 100 ms、里程计 0）；按 TF2 的 10 ms 节拍重查。
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
        try {
            const auto stamped = tf_buffer_.lookupTransform(target_frame, source_frame, time,
                                                            std::chrono::milliseconds(0));
            geometry_msgs::msg::Pose pose;
            pose.position.x = stamped.transform.translation.x;
            pose.position.y = stamped.transform.translation.y;
            pose.position.z = stamped.transform.translation.z;
            pose.orientation = stamped.transform.rotation;
            if (to_isometry(pose, target_from_source)) {
                return true;
            }
            *error = "TF 位姿无效";
            return false;
        } catch (const tf2::TransformException& exception) {
            *error = exception.what();
        }
        const auto current = std::chrono::steady_clock::now();
        if (current >= deadline) {
            return false;
        }
        std::this_thread::sleep_until(std::min(deadline, current + std::chrono::milliseconds(10)));
    } while (true);
}

bool LocalizationNode::lookup_base_from(const std::string& child_frame, const rclcpp::Time& time,
                                        std::chrono::milliseconds timeout,
                                        Eigen::Isometry3d* base_from_child,
                                        std::string& route_error, std::uint64_t replay_epoch) {
    std::string error;
    const bool found =
        lookup_input_transform(base_frame_, child_frame, time, timeout, base_from_child, &error);
    if (!found) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF %s->%s 失败: %s",
                             child_frame.c_str(), base_frame_.c_str(), error.c_str());
        record_tf_failure(route_error, base_frame_ + "<-" + child_frame + ": " + error,
                          time.nanoseconds(), replay_epoch);
    }
    return found;
}

std::string LocalizationNode::tf_failure_reason_locked() const {
    std::string reason;
    if (!cloud_tf_error_.empty()) {
        reason = "point cloud " + cloud_tf_error_;
    }
    if (!odometry_tf_error_.empty()) {
        if (!reason.empty()) {
            reason += "; ";
        }
        reason += "odometry " + odometry_tf_error_;
    }
    return reason.empty() ? reason : "tf unavailable: " + reason;
}

void LocalizationNode::record_tf_failure(std::string& route_error, const std::string& error,
                                         std::int64_t query_stamp_ns, std::uint64_t replay_epoch) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    if (replay_epoch != replay_epoch_) {
        return;
    }
    route_error = error;
    if (&route_error == &cloud_tf_error_) {
        cloud_tf_failure_stamp_ns_ = query_stamp_ns;
    }
    ++tf_fault_epoch_;
    planar_trust_.clear_drift();
    planar_trust_.agreement.chord.reset();
    // 不能让故障之前的配准在恢复之后提交，也不能跨故障累积启动预热。
    first_warmup_correction_.reset();
    planar_trust_.previous_constraint.reset();
    clear_recovery_evidence_locked();
    if (!health_.ever_ok()) {
        planar_trust_ = {};
    }
    matched_cloud_.reset();
    pending_clouds_.clear();
    expired_unpaired_cloud_stamp_ns_ = 0;
    const auto source = select_source_locked(now_ns);
    if (has_map_ && policy_ != diesel::localization::PoseSourcePolicy::kExternal &&
        source != diesel::localization::PoseSource::kExternalOdom &&
        !has_current_external_correction_) {
        const auto reason = tf_failure_reason_locked();
        health_status_ = health_.enter_lost(reason, now_ns);
        record_initialization_failure_locked(reason);
    }
}

bool LocalizationNode::cloud_stamp_usable_locked(std::int64_t stamp_ns) const {
    const auto correction_floor = lidar_return_floor_ns_ > 0
                                      ? lidar_return_floor_ns_
                                      : trusted_correction_.metadata.sample.stamp_ns;
    if (stamp_ns < latest_cloud_stamp_ns_ || stamp_ns <= last_consumed_cloud_stamp_ns_ ||
        stamp_ns <= correction_floor) {
        return false;
    }
    if (stamp_ns > latest_cloud_stamp_ns_) {
        return true;
    }
    // C2 permits a retry after a pairing timeout. Clearing a queue after a
    // fault or a different correction is not a pairing timeout.
    const auto now = std::chrono::steady_clock::now();
    return expired_unpaired_cloud_stamp_ns_ == stamp_ns ||
           std::any_of(pending_clouds_.begin(), pending_clouds_.end(),
                       [&](const PendingCloud& pending) {
                           return pending.stamp_ns == stamp_ns &&
                                  std::chrono::duration<double>(now - pending.received_at).count() >
                                      health_config_.lidar_timeout_sec;
                       });
}

void LocalizationNode::on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
    if (!lidar_backend_error_.empty()) {
        return;
    }
    const auto arrival_ns = steady_now_ns();
    std::string error;
    if (!validate_header(cloud->header, nullptr, &error)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "丢弃无效点云: %s", error.c_str());
        return;
    }
    std::int64_t stamp_ns = 0;
    if (!to_timestamp_ns(cloud->header.stamp, &stamp_ns)) {
        return;
    }
    std::uint64_t replay_epoch;
    std::optional<std::uint64_t> recovery_fault_epoch;
    std::int64_t recovery_stamp_ns = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        if (!replay_stamp_allowed_locked(stamp_ns, now_ns)) {
            return;
        }
        if (!cloud_stamp_usable_locked(stamp_ns)) {
            const auto route = base_frame_ + "<-" + cloud->header.frame_id + ": ";
            if (stamp_ns != latest_cloud_stamp_ns_ || cloud_tf_error_.rfind(route, 0) != 0) {
                return;
            }
            // Independently verify an existing TF fault route, without giving
            // its diagnostic packet a second life as a localization input.
            recovery_fault_epoch = tf_fault_epoch_;
            recovery_stamp_ns = cloud_tf_failure_stamp_ns_;
        } else if (stamp_ns == latest_cloud_stamp_ns_) {
            if (stamp_ns > last_relocalize_request_ns_ && cloud_tf_error_.empty() &&
                odometry_tf_error_.empty()) {
                queue_cloud_locked(PendingCloud{latest_cloud_, stamp_ns,
                                                std::chrono::steady_clock::now(),
                                                latest_cloud_profile_});
            }
            return;
        }
        replay_epoch = replay_epoch_;
    }
    const auto profile_begin = std::chrono::steady_clock::now();
    diesel::localization_map::PointCloud points = to_point_cloud(*cloud, &error);
    const std::size_t raw_points = points.size();
    if (points.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "丢弃无效点云: %s", error.c_str());
        return;
    }
    if (recovery_fault_epoch) {
        Eigen::Isometry3d transform;
        if (!lookup_input_transform(base_frame_, cloud->header.frame_id,
                                    rclcpp::Time(recovery_stamp_ns, RCL_ROS_TIME),
                                    std::chrono::milliseconds(100), &transform, &error)) {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        if (replay_epoch == replay_epoch_ && *recovery_fault_epoch == tf_fault_epoch_ &&
            replay_stamp_allowed_locked(stamp_ns, now_ns)) {
            cloud_tf_error_.clear();
            cloud_tf_failure_stamp_ns_ = 0;
        }
        return;
    }
    CloudProfile frame_profile;
    frame_profile.input_points = static_cast<std::uint64_t>(cloud->width) * cloud->height;
    frame_profile.raw_points = raw_points;
    if (profile_enabled_) {
        frame_profile.to_pcl_ms = elapsed_ms(profile_begin);
    }
    const bool crop_enabled = fov_horizontal_deg_ < 360.0 || fov_vertical_deg_ < 180.0;
    Eigen::Isometry3d base_from_cloud = Eigen::Isometry3d::Identity();
    if (cloud->header.frame_id != base_frame_) {
        if (!lookup_base_from(cloud->header.frame_id, rclcpp::Time(cloud->header.stamp),
                              std::chrono::milliseconds(100), &base_from_cloud, cloud_tf_error_,
                              replay_epoch)) {
            return;
        }
    }

    // FOV 的前向、中心和开口均以 base_frame 为准（README / D23），
    // 因此偏装雷达必须先按量测戳转换，才能裁切，再对保留点降采样。
    if (crop_enabled) {
        points = diesel::localization_map::transform_points(points, base_from_cloud);
        const auto profile_crop_begin = std::chrono::steady_clock::now();
        points = diesel::localization_map::crop_by_fov(points, fov_horizontal_deg_,
                                                       fov_vertical_deg_, fov_center_yaw_deg_);
        if (points.empty()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "车体系视场裁切后点云为空 (raw=%zu in_fov=0 h=%.1f v=%.1f yaw=%.1f)", raw_points,
                fov_horizontal_deg_, fov_vertical_deg_, fov_center_yaw_deg_);
            return;
        }
        if (profile_enabled_) {
            frame_profile.to_pcl_ms += elapsed_ms(profile_crop_begin);
        }
    }
    const std::size_t crop_points = points.size();
    const auto profile_voxel_begin = std::chrono::steady_clock::now();
    if (voxel_leaf_m_ > 0.0) {
        points = diesel::localization_map::voxel_downsample(points, voxel_leaf_m_);
    }
    frame_profile.crop_points = crop_points;
    frame_profile.voxel_points = points.size();
    if (profile_enabled_) {
        frame_profile.voxel_ms = elapsed_ms(profile_voxel_begin);
    }
    if (!crop_enabled) {
        // 全视场无需裁切，沿用原传感器系体素划分，再转换到配准使用的 base_frame。
        points = diesel::localization_map::transform_points(points, base_from_cloud);
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    if (replay_epoch != replay_epoch_ || !replay_stamp_allowed_locked(stamp_ns, now_ns)) {
        return;
    }
    if (!cloud_stamp_usable_locked(stamp_ns)) {
        return;
    }
    latest_cloud_ = std::make_shared<const diesel::localization_map::PointCloud>(std::move(points));
    // 激光活性用“接收时刻”判定，不用消息 stamp：实车驱动的时间戳可能与节点时钟不同源
    // （use_sim_time、传感器上电时刻），跨时钟域比较会把健康状态直接判成断流。
    latest_cloud_stamp_ns_ = stamp_ns;
    latest_cloud_profile_ = frame_profile;
    expired_unpaired_cloud_stamp_ns_ = 0;
    last_cloud_rx_ns_ = now_ns;
    last_cloud_arrival_steady_ns_ = arrival_ns;
    last_cloud_processed_steady_ns_ = steady_now_ns();
    // 调用前采集的云即使后来才进回调，也不能作为新人工初值的配准量测。
    if (last_relocalize_request_ns_ > 0 && stamp_ns <= last_relocalize_request_ns_) {
        return;
    }
    // Header 已校验，同帧输入不需查询 TF，也是该路恢复。
    cloud_tf_error_.clear();
    cloud_tf_failure_stamp_ns_ = 0;
    if (!cloud_tf_error_.empty() || !odometry_tf_error_.empty()) {
        return;
    }
    queue_cloud_locked(
        PendingCloud{latest_cloud_, stamp_ns, std::chrono::steady_clock::now(), frame_profile});
}

void LocalizationNode::queue_cloud_locked(PendingCloud pending) {
    const auto stamp_ns = pending.stamp_ns;
    match_pending_clouds_locked(pending.received_at);
    pending.external_epoch_at_receipt = external_correction_epoch_;
    if (expired_unpaired_cloud_stamp_ns_ == stamp_ns) {
        expired_unpaired_cloud_stamp_ns_ = 0;
    }
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    if (odometry_at_locked(stamp_ns, &pose)) {
        store_matched_cloud_locked(MatchedCloud{std::move(pending), pose});
        pending_clouds_.clear();
    } else if (health_config_.lidar_timeout_sec > 0.0) {
        // 与点云订阅使用相同的 SensorDataQoS 深度，限制积压；已匹配帧独立保留。
        const auto depth = rclcpp::SensorDataQoS().get_rmw_qos_profile().depth;
        if (pending_clouds_.size() >= depth) {
            RCLCPP_WARN(get_logger(), "待匹配点云队列满，丢弃云戳 %ld",
                        static_cast<long>(pending_clouds_.front().stamp_ns));
            pending_clouds_.pop_front();
        }
        pending_clouds_.push_back(std::move(pending));
    } else {
        RCLCPP_WARN(get_logger(), "丢弃点云：云戳 %ld 缺少包围里程计且等待已禁用",
                    static_cast<long>(stamp_ns));
    }
}

void LocalizationNode::store_matched_cloud_locked(MatchedCloud cloud) {
    ++paired_clouds_;
    if (matched_cloud_) {
        ++replaced_paired_clouds_;
    }
    cloud.paired_steady_ns = steady_now_ns();
    matched_cloud_ = std::move(cloud);
}

double LocalizationNode::odometry_history_window_sec() const {
    return std::max(0.0, health_config_.odom_timeout_sec) +
           std::max(0.0, health_config_.lidar_timeout_sec);
}

bool LocalizationNode::odometry_stamp_usable_locked(std::int64_t stamp_ns) const {
    return stamp_ns > last_odom_ns_ ||
           (static_cast<double>(last_odom_ns_ - stamp_ns) / 1e9 <= odometry_history_window_sec() &&
            odom_history_.find(stamp_ns) == odom_history_.end());
}

void LocalizationNode::record_odometry_processing_locked(std::int64_t stamp_ns,
                                                         std::int64_t arrival_ns,
                                                         std::int64_t now_ns) {
    // F3 measures callback activity separately from the last effective pose.
    ++odom_processed_;
    last_odom_processed_steady_ns_ = steady_now_ns();
    last_odom_processed_ros_ns_ = now_ns;
    last_odom_processing_delay_sec_ =
        static_cast<double>(last_odom_processed_steady_ns_ - arrival_ns) / 1e9;
    const double lag_sec = static_cast<double>(now_ns - stamp_ns) / 1e9;
    max_odom_lag_sec_ = std::max(max_odom_lag_sec_, lag_sec);
}

void LocalizationNode::break_odometry_continuity_locked(std::int64_t stamp_ns, std::int64_t now_ns,
                                                        const char* reason,
                                                        bool first_sample_usable) {
    ++odometry_continuity_epoch_;
    clear_recovery_evidence_locked();
    if (!external_return_requires_geometry_) {
        weak_exhausted_ns_ = 0;
    }
    odometry_segment_floor_ns_ = first_sample_usable ? stamp_ns - 1 : stamp_ns;
    odometry_continuity_reason_ = reason;
    odometry_motion_window_.clear();
    planar_trust_ = {};
    first_warmup_correction_.reset();
    const auto before_boundary = [this](const auto& pending) {
        return pending.stamp_ns <= odometry_segment_floor_ns_;
    };
    pending_clouds_.erase(
        std::remove_if(pending_clouds_.begin(), pending_clouds_.end(), before_boundary),
        pending_clouds_.end());
    matched_cloud_.reset();
    if (established_lidar_at_weak_handover_ && lidar_loss_before_external_.empty()) {
        // Independent external state survives the discontinuity, but an established LiDAR
        // path cannot use external health to bypass its sticky odometry loss.
        lidar_loss_before_external_ = reason;
    }
    // During return warmup the last correction can still describe external odometry, but
    // health and its consecutive-frame count already belong to the LiDAR path.
    if (lidar_return_floor_ns_ == 0) {
        health_status_ = health_.enter_lost(reason, now_ns);
        if (!health_.ever_ok()) {
            // A startup candidate and its seed can never bridge a broken odometry segment.
            if (pending_relocalization_ &&
                (pending_relocalization_->anchored ||
                 last_relocalize_request_ns_ <= odometry_segment_floor_ns_)) {
                pending_relocalization_.reset();
            }
            alignment_seed_.setIdentity();
            pose_filter_ = diesel::localization::PoseEkf(filter_config_);
            record_initialization_failure_locked(reason);
        }
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s (odom_ns=%lld epoch=%llu)", reason,
                         static_cast<long long>(stamp_ns),
                         static_cast<unsigned long long>(odometry_continuity_epoch_));
}

void LocalizationNode::assess_odometry_continuity_locked(std::int64_t stamp_ns,
                                                         const Eigen::Isometry3d& pose,
                                                         std::int64_t now_ns) {
    using diesel::localization::pose_motion;
    using diesel::localization::PoseMotion;
    using diesel::localization::within_motion_bounds;
    const char* fault = nullptr;
    bool gap = false;
    if (last_odom_ns_ > 0) {
        const double elapsed_sec = static_cast<double>(stamp_ns - last_odom_ns_) / 1e9;
        const auto step = pose_motion(odom_to_base_, pose);
        if (health_config_.odom_timeout_sec > 0.0 &&
            elapsed_sec > health_config_.odom_timeout_sec) {
            fault = "odometry continuity gap";
            gap = true;
        } else if (!within_motion_bounds(step, elapsed_sec, odometry_motion_config_)) {
            fault = "odometry step outside motion bounds";
        }
        RCLCPP_DEBUG(get_logger(),
                     "odom continuity: epoch=%llu request=%llu odom_ns=%lld trusted_ns=%lld "
                     "step_m=%.4f step_rad=%.4f dt_s=%.4f reason=%s",
                     static_cast<unsigned long long>(replay_epoch_),
                     static_cast<unsigned long long>(relocalization_epoch_),
                     static_cast<long long>(stamp_ns),
                     static_cast<long long>(trusted_correction_.metadata.sample.stamp_ns),
                     step.translation_m, step.rotation_rad, elapsed_sec, fault ? fault : "ok");
    }
    if (!fault && !odometry_motion_window_.empty()) {
        // D96: relax the sampling cadence for a larger configured window. Bound the number of
        // anchors independently of odometry frequency and avoid summing high-frequency jitter.
        constexpr double kPathSampleIntervalSec = 0.05;
        constexpr double kPathIntervalsPerWindow = 8.0;
        const double sample_interval_sec =
            std::max(std::min(kPathSampleIntervalSec, odometry_motion_window_sec_),
                     odometry_motion_window_sec_ / kPathIntervalsPerWindow);
        const auto& previous = odometry_motion_window_.back();
        const auto delta = pose_motion(previous.pose, pose);
        const PoseMotion accumulated{previous.accumulated.translation_m + delta.translation_m,
                                     previous.accumulated.rotation_rad + delta.rotation_rad};
        const double long_window_sec = 2.0 * odometry_motion_window_sec_;
        while (odometry_motion_window_.size() > 1 &&
               static_cast<double>(stamp_ns - odometry_motion_window_[1].stamp_ns) / 1e9 >=
                   long_window_sec) {
            odometry_motion_window_.pop_front();
        }
        const auto elapsed_from = [stamp_ns](const OdometryMotionSample& sample) {
            return static_cast<double>(stamp_ns - sample.stamp_ns) / 1e9;
        };
        const auto after_short = std::find_if(
            odometry_motion_window_.begin(), odometry_motion_window_.end(),
            [&](const auto& sample) { return elapsed_from(sample) < odometry_motion_window_sec_; });
        const auto short_anchor =
            after_short == odometry_motion_window_.begin() ? after_short : std::prev(after_short);
        const auto check_path = [&](const auto& anchor, double window, PoseMotion& path) {
            path = {accumulated.translation_m - anchor.accumulated.translation_m,
                    accumulated.rotation_rad - anchor.accumulated.rotation_rad};
            const double elapsed = elapsed_from(anchor);
            return elapsed < window / 2.0 ||
                   within_motion_bounds(path, elapsed, odometry_motion_config_);
        };
        const bool short_ok =
            check_path(*short_anchor, odometry_motion_window_sec_, short_odometry_motion_);
        const bool long_ok =
            check_path(odometry_motion_window_.front(), long_window_sec, long_odometry_motion_);
        if (!short_ok || !long_ok) {
            fault = "odometry accumulated motion outside bounds";
        }

        // Compare chord speeds over two adjacent multi-sample intervals. A sample just
        // before either boundary can lengthen its interval without reducing noise tolerance.
        const double trend_interval_sec = odometry_motion_window_sec_ / 2.0;
        const auto recent = std::find_if(
            odometry_motion_window_.rbegin(), odometry_motion_window_.rend(),
            [&](const auto& sample) { return elapsed_from(sample) >= trend_interval_sec; });
        if (!fault && recent != odometry_motion_window_.rend()) {
            const double recent_dt = elapsed_from(*recent);
            const auto older = std::find_if(
                std::next(recent), odometry_motion_window_.rend(), [&](const auto& sample) {
                    return elapsed_from(sample) - recent_dt >= trend_interval_sec;
                });
            if (older != odometry_motion_window_.rend()) {
                const double older_dt = elapsed_from(*older) - recent_dt;
                const auto current_motion = pose_motion(recent->pose, pose);
                const auto previous_motion = pose_motion(older->pose, recent->pose);
                odometry_speed_change_ = {std::abs(current_motion.translation_m / recent_dt -
                                                   previous_motion.translation_m / older_dt),
                                          std::abs(current_motion.rotation_rad / recent_dt -
                                                   previous_motion.rotation_rad / older_dt)};
                const double center_elapsed = (recent_dt + older_dt) / 2.0;
                const double noise_factor = 1.0 / recent_dt + 1.0 / older_dt;
                if (odometry_speed_change_.translation_m >
                        odometry_max_acceleration_.translation_m * center_elapsed +
                            odometry_motion_config_.translation_slack_m * noise_factor ||
                    odometry_speed_change_.rotation_rad >
                        odometry_max_acceleration_.rotation_rad * center_elapsed +
                            odometry_motion_config_.rotation_slack_rad * noise_factor) {
                    fault = "odometry velocity trend outside acceleration bounds";
                }
            }
        }
        if (!fault && elapsed_from(previous) >= sample_interval_sec) {
            odometry_motion_window_.push_back({stamp_ns, pose, accumulated});
        }
    }
    const auto& anchor = trusted_correction_;
    if (!fault && anchor.metadata.source == diesel::localization::PoseSource::kSentryLidar &&
        anchor.odom_to_base && anchor.odometry_epoch == odometry_continuity_epoch_ &&
        stamp_ns > anchor.metadata.sample.stamp_ns &&
        !within_motion_bounds(pose_motion(*anchor.odom_to_base, pose),
                              static_cast<double>(stamp_ns - anchor.metadata.sample.stamp_ns) / 1e9,
                              odometry_motion_config_)) {
        fault = "odometry outside trusted correction motion bounds";
    }
    if (fault) {
        // A gap forbids interpolation to the old segment, but starts a new one at this stamp.
        break_odometry_continuity_locked(stamp_ns, now_ns, fault, gap);
    } else {
        advance_weak_motion_locked(stamp_ns, pose);
        check_conflicted_extrapolation_locked(pose, stamp_ns);
    }
    if ((!fault || gap) && odometry_motion_window_.empty()) {
        odometry_motion_window_.push_back({stamp_ns, pose, {}});
    }
}

void LocalizationNode::advance_weak_motion_locked(std::int64_t stamp_ns,
                                                  const Eigen::Isometry3d& odometry) {
    auto& trust = planar_trust_;
    if (!trust.weak_geometry || stamp_ns <= trust.checkpoint_ns) {
        return;
    }
    const auto displacement = odometry.translation() - trust.checkpoint.translation();
    const double heading = diesel::localization::wrap_angle(
        diesel::localization::yaw_of(odometry) - diesel::localization::yaw_of(trust.checkpoint));
    const Eigen::Vector3d planar(displacement.x(), displacement.y(),
                                 kGeometryRotationReferenceM * heading);
    const Eigen::Vector3d weak_step = trust.weak * planar;
    trust.net_weak_motion += weak_step;
    trust.weak_noise_residue += weak_step;
    trust.checkpoint = odometry;
    trust.checkpoint_ns = stamp_ns;

    // Retain a quantization band around the accepted displacement. A reversal traverses
    // that band before adding length. The independent net drift limit stays unfiltered.
    Eigen::Vector3d residue = trust.weak_noise_residue;
    const double radius = odometry_motion_config_.translation_slack_m / 2.0;
    const double horizontal = residue.head<2>().norm();
    if (horizontal > radius) {
        residue.head<2>() *= radius / horizontal;
    }
    const double heading_margin =
        odometry_motion_config_.rotation_slack_rad * kGeometryRotationReferenceM / 2.0;
    residue.z() = std::clamp(residue.z(), -heading_margin, heading_margin);
    const Eigen::Vector3d motion = trust.weak_noise_residue - residue;
    trust.weak_noise_residue = residue;
    if (motion.squaredNorm() <= std::numeric_limits<double>::epsilon()) {
        const auto net = net_weak_motion_locked();
        if (net.translation_m > weak_geometry_motion_limit_.translation_m ||
            net.rotation_rad > weak_geometry_motion_limit_.rotation_rad) {
            mark_weak_geometry_exhausted_locked(stamp_ns);
        }
        return;
    }
    const double translation = motion.head<2>().norm();
    const double rotation = std::abs(motion.z()) / kGeometryRotationReferenceM;
    const Eigen::Vector3d direction = motion.normalized();
    const Eigen::Matrix3d exposure = direction * direction.transpose();
    trust.translation_exposure += translation * exposure;
    trust.rotation_exposure += rotation * exposure;
    const double elapsed = static_cast<double>(stamp_ns - trust.last_motion_ns) / 1e9;
    const double weak_share = motion.norm() / std::max(planar.norm(), motion.norm());
    trust.time_exposure +=
        std::min(elapsed, odometry_motion_window_sec_ / 2.0) * weak_share * exposure;
    trust.last_motion_ns = stamp_ns;
    update_planar_exposure_locked();
    const auto net = net_weak_motion_locked();
    if (std::max(trust.directional_motion.translation_m, net.translation_m) >
            weak_geometry_motion_limit_.translation_m ||
        std::max(trust.directional_motion.rotation_rad, net.rotation_rad) >
            weak_geometry_motion_limit_.rotation_rad ||
        trust.directional_motion_sec > weak_geometry_time_limit_sec_) {
        mark_weak_geometry_exhausted_locked(stamp_ns);
    }
}

void LocalizationNode::update_planar_exposure_locked() {
    auto& trust = planar_trust_;
    const auto largest_exposure = [](const Eigen::Matrix3d& exposure) {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(exposure,
                                                                    Eigen::EigenvaluesOnly);
        return solver.info() == Eigen::Success ? std::max(solver.eigenvalues().maxCoeff(), 0.0)
                                               : exposure.trace();
    };
    trust.directional_motion = {largest_exposure(trust.translation_exposure),
                                largest_exposure(trust.rotation_exposure)};
    trust.directional_motion_sec = largest_exposure(trust.time_exposure);
}

diesel::localization::PoseMotion LocalizationNode::net_weak_motion_locked() const {
    const Eigen::Vector3d& motion = planar_trust_.net_weak_motion;
    return {motion.head<2>().norm(), std::abs(motion.z()) / kGeometryRotationReferenceM};
}

bool LocalizationNode::weak_motion_exhausted_locked() const {
    return planar_trust_.budget_exhausted;
}

void LocalizationNode::update_drift_locked(const Eigen::Isometry3d& registered,
                                           const Eigen::Isometry3d& odometry, std::int64_t stamp_ns,
                                           double noise_m, bool qualified) {
    auto& trust = planar_trust_;
    auto& history = trust.drift_samples;
    if (!qualified || !std::isfinite(noise_m) || noise_m <= 0.0) {
        trust.clear_drift();
        return;
    }
    // Do not count near-duplicate observations as separate drift evidence.
    if (!history.empty()) {
        const double gap = static_cast<double>(stamp_ns - history.back().stamp_ns) / 1e9;
        if (gap < odometry_motion_window_sec_ / 8.0 || gap > odometry_motion_window_sec_) {
            trust.clear_drift();
        }
    }
    history.push_back(
        {stamp_ns, registered.translation().head<2>(), odometry.translation().head<2>(),
         diesel::localization::yaw_of(registered) - diesel::localization::yaw_of(odometry),
         noise_m});
    // Three increments: a single faulty pose can contaminate both adjacent
    // increments, but cannot account for a third one. Never predict past data.
    constexpr std::size_t kIntervals = 3;
    trust.drift_rate_map_mps.setZero();
    if (history.size() <= kIntervals) {
        return;
    }
    if (history.size() > kIntervals + 1) {
        history.pop_front();
    }
    const double span = static_cast<double>(stamp_ns - history.front().stamp_ns) / 1e9;
    if (span > odometry_motion_window_sec_) {
        return;
    }
    std::array<Eigen::Vector2d, kIntervals> errors;
    Eigen::Vector2d drift = Eigen::Vector2d::Zero();
    for (std::size_t i = 0; i < kIntervals; ++i) {
        const auto& a = history[i];
        const auto& b = history[i + 1];
        errors[i] = (b.map_xy - a.map_xy) -
                    Eigen::Rotation2Dd(a.map_from_odom_yaw) * (b.odom_xy - a.odom_xy);
        drift += errors[i];
    }
    const double floor = std::max(odometry_motion_config_.translation_slack_m,
                                  std::hypot(history.front().noise_m, noise_m));
    if (!drift.allFinite() || drift.norm() <= floor) {
        return;
    }
    const Eigen::Vector2d axis = drift.normalized();
    double rate = drift.norm() / span;
    for (std::size_t i = 0; i < kIntervals; ++i) {
        const double along = errors[i].dot(axis);
        // Reuse D104's directional agreement. The slowest supported rate
        // prevents one large correction from setting the uncertainty scale.
        if (along <= 0.0 || along < 0.5 * errors[i].norm()) {
            return;
        }
        const double dt = static_cast<double>(history[i + 1].stamp_ns - history[i].stamp_ns) / 1e9;
        rate = std::min(rate, along / dt);
    }
    if (rate * span > floor) {
        trust.drift_rate_map_mps = rate * axis;
    }
}

void LocalizationNode::assess_planar_odometry_agreement_locked(const Eigen::Isometry3d& registered,
                                                               const Eigen::Isometry3d& odometry,
                                                               std::int64_t stamp_ns,
                                                               bool qualified,
                                                               double residual_noise_m) {
    auto& agreement = planar_trust_.agreement;
    const auto& correction = trusted_correction_;
    const auto interval_sec =
        static_cast<double>(stamp_ns - correction.metadata.sample.stamp_ns) / 1e9;
    if (!qualified || !correction.odom_to_base || interval_sec <= 0.0 ||
        interval_sec > 2.0 * odometry_motion_window_sec_) {
        agreement.chord.reset();
        agreement.opposing_stamp_ns = 0;
        agreement.agreeing_stamp_ns = 0;
        return;
    }
    // Compare the two increments over the same pair of stamps, in the odometry XY plane.
    // Use the previous map-to-odometry transform for both ends of the scan increment.
    const auto odom_from_map =
        Eigen::Rotation2Dd(-diesel::localization::yaw_of(correction.map_to_odom));
    const Eigen::Vector2d odometry_step =
        (odometry.translation() - correction.odom_to_base->translation()).head<2>();
    const Eigen::Vector2d geometry_step =
        odom_from_map * (registered.translation() - correction.map_to_base.translation()).head<2>();
    // D99 uses half the established odometry slack as the sample noise radius.
    const double noise = odometry_motion_config_.translation_slack_m / 2.0;
    const double distance = odometry_step.norm();
    const Eigen::Vector2d direction =
        distance > noise ? (odometry_step / distance).eval() : Eigen::Vector2d::Zero().eval();
    // D104: test signed drift over adjacent, non-overlapping intervals. A single
    // bad shared endpoint enters the two increments with opposite signs.
    auto& chord = agreement.chord;
    if (!std::isfinite(residual_noise_m) || residual_noise_m <= 0.0) {
        chord.reset();
    } else if (agreement.conflict_axis.isZero(0.0)) {
        const double elapsed = chord ? static_cast<double>(stamp_ns - chord->stamp_ns) / 1e9 : 0.0;
        if (!chord || elapsed >= odometry_motion_window_sec_ / 2.0) {
            const Eigen::Vector2d map_xy = registered.translation().head<2>();
            const Eigen::Vector2d odom_xy = odometry.translation().head<2>();
            Eigen::Vector2d residual = Eigen::Vector2d::Zero();
            double limit = odometry_motion_config_.translation_slack_m;
            if (chord && elapsed <= odometry_motion_window_sec_) {
                residual = odom_xy - chord->odom_xy -
                           Eigen::Rotation2Dd(-chord->map_from_odom_yaw) * (map_xy - chord->map_xy);
                // Coarse surfaces can move the fit even when odometry is sound.
                // Use both scans' robust residual scales as a noise floor, not a
                // calibrated pose covariance. Test only the axis we would block.
                limit = std::max(limit, std::hypot(chord->residual_noise_m, residual_noise_m));
                const auto& previous = chord->previous_residual;
                if (residual.norm() > limit && previous.norm() > chord->previous_limit_m &&
                    residual.normalized().dot(previous.normalized()) >= 0.5) {
                    const Eigen::Vector2d axis = (residual + previous).normalized();
                    if (residual.dot(axis) > limit &&
                        previous.dot(axis) > chord->previous_limit_m) {
                        agreement.conflict_axis = axis;
                    }
                }
            }
            chord = PlanarTrust::MotionAgreement::Chord{stamp_ns,
                                                        map_xy,
                                                        odom_xy,
                                                        diesel::localization::yaw_of(registered) -
                                                            diesel::localization::yaw_of(odometry),
                                                        residual_noise_m,
                                                        residual,
                                                        limit};
        }
    }
    const double observed_step = geometry_step.dot(direction);
    if (distance > noise && observed_step <= 0.0 && distance - observed_step > noise) {
        const bool same_direction = direction.dot(agreement.previous_opposition) >= 0.5;
        if (has_consecutive_geometry_locked(stamp_ns, true, agreement.opposing_stamp_ns) &&
            same_direction && agreement.conflict_axis.isZero(0.0)) {
            // The two observations share at least half of a unit step on this odometry axis.
            agreement.conflict_axis = direction;
        }
        agreement.previous_opposition = direction;
        agreement.agreeing_stamp_ns = 0;
        return;
    }
    agreement.opposing_stamp_ns = 0;
    if (agreement.conflict_axis.isZero(0.0)) {
        return;
    }
    const bool consistent =
        stamp_ns > agreement.extrapolation_boundary_ns &&
        std::abs((geometry_step - odometry_step).dot(agreement.conflict_axis)) <= noise;
    if (has_consecutive_geometry_locked(stamp_ns, consistent, agreement.agreeing_stamp_ns)) {
        agreement = {};
    }
}

double LocalizationNode::conflicted_extrapolation_locked(const Eigen::Isometry3d& odometry) const {
    const auto& correction = trusted_correction_;
    if (!correction.odom_to_base) {
        return 0.0;
    }
    const Eigen::Vector2d delta =
        (odometry.translation() - correction.odom_to_base->translation()).head<2>();
    return std::abs(delta.dot(planar_trust_.agreement.conflict_axis));
}

void LocalizationNode::check_conflicted_extrapolation_locked(const Eigen::Isometry3d& odometry,
                                                             std::int64_t stamp_ns) {
    auto& agreement = planar_trust_.agreement;
    if (agreement.extrapolation_boundary_ns == 0 && !agreement.conflict_axis.isZero(0.0) &&
        stamp_ns > trusted_correction_.metadata.sample.stamp_ns &&
        conflicted_extrapolation_locked(odometry) > odometry_motion_config_.translation_slack_m) {
        agreement.extrapolation_boundary_ns = stamp_ns;
        agreement.agreeing_stamp_ns = 0;
    }
}

void LocalizationNode::clear_recovery_evidence_locked() {
    recovery_spatial_verification_.reset();
    recovery_qualified_ns_ = 0;
}

void LocalizationNode::mark_weak_geometry_exhausted_locked(std::int64_t stamp_ns) {
    if (!planar_trust_.budget_exhausted) {
        planar_trust_.budget_exhausted = true;
        planar_trust_.clear_drift();
        weak_exhausted_ns_ = stamp_ns;
        spatial_verification_.reset();
        clear_recovery_evidence_locked();
    }
}

bool LocalizationNode::has_consecutive_geometry_locked(std::int64_t stamp_ns, bool sufficient,
                                                       std::int64_t& previous_stamp_ns) const {
    const double elapsed = static_cast<double>(stamp_ns - previous_stamp_ns) / 1e9;
    const bool confirmed = sufficient && previous_stamp_ns > 0 && elapsed > 0.0 &&
                           elapsed <= 2.0 * odometry_motion_window_sec_;
    previous_stamp_ns = sufficient ? stamp_ns : 0;
    return confirmed;
}

LocalizationNode::SpatialVerification LocalizationNode::verify_spatial_modes_locked(
    diesel::localization_map::ObservabilityReport& geometry, const Eigen::Isometry3d& raw,
    const Eigen::Isometry3d& odometry, std::int64_t stamp_ns, bool recovering,
    RegistrationTrace& trace) const {
    using diesel::localization::pose_motion;
    using diesel::localization::within_motion_bounds;
    SpatialVerification current;
    current.generation = {replay_epoch_, relocalization_epoch_, odometry_continuity_epoch_,
                          tf_fault_epoch_, external_source_epoch_};
    current.stamp_ns = stamp_ns;
    current.map_to_base = raw;
    // Require three-sigma uncertainty within both motion budgets in the shared metric.
    // Multiple neighbourhoods avoid accepting a single dense surface patch.
    constexpr double kVerificationSigma = 3.0;
    constexpr std::size_t kMinimumSupportingRegions = 4;
    const double maximum_sigma =
        std::min(weak_geometry_motion_limit_.translation_m,
                 weak_geometry_motion_limit_.rotation_rad * geometry.rotation_reference_m) /
        kVerificationSigma;
    std::array<bool, diesel::localization_map::kDofCount> spatially_supported{};
    for (std::size_t mode = 0; mode < spatially_supported.size(); ++mode) {
        spatially_supported[mode] =
            geometry.supporting_regions[mode] >= kMinimumSupportingRegions &&
            geometry.supported_sigma_m(mode) <= maximum_sigma;
        if (spatially_supported[mode]) {
            const auto direction = geometry.eigenvectors.col(mode);
            current.observed.noalias() += direction * direction.transpose();
        }
    }
    if (recovering) {
        // This optimistic mask only decides whether to retain evidence. The projection and
        // recovery vote still use modes confirmed by an independent preceding observation.
        auto potential = geometry;
        auto modes = geometry.observable;
        for (std::size_t mode = 0; mode < modes.size(); ++mode) {
            modes[mode] = modes[mode] || spatially_supported[mode];
        }
        diesel::localization_map::set_observable_modes(potential, modes);
        const auto planar = diesel::localization_map::planar_observability(
            potential, raw, planar_observability_min_fraction_);
        current.can_support_recovery =
            potential.unobservable_count <= health_config_.max_unobservable_dofs &&
            planar.minimum_fraction >= planar_observability_min_fraction_;
        diesel::localization_map::set_observable_modes(potential, spatially_supported);
        current.has_planar_support = diesel::localization_map::planar_observability(
                                         potential, raw, planar_observability_min_fraction_)
                                         .weak.trace() < 2.5;
    }
    const auto& previous = recovering ? recovery_spatial_verification_ : spatial_verification_;
    if (!previous || previous->generation != current.generation ||
        (recovering && previous->stamp_ns <= weak_exhausted_ns_)) {
        return current;
    }
    const double elapsed = static_cast<double>(stamp_ns - previous->stamp_ns) / 1e9;
    if (elapsed <= 0.0 || elapsed > 2.0 * odometry_motion_window_sec_ ||
        !within_motion_bounds(pose_motion(previous->map_to_base, raw), elapsed,
                              odometry_motion_config_)) {
        return current;
    }
    trace.verification_history_ns = previous->stamp_ns;
    if (recovering) {
        trace.recovery_history_ns = previous->stamp_ns;
    }
    const bool anchor_is_current =
        trusted_correction_.independent_map_to_odom &&
        trusted_correction_.replay_epoch == replay_epoch_ &&
        trusted_correction_.relocalization_epoch == relocalization_epoch_ &&
        trusted_correction_.odometry_epoch == odometry_continuity_epoch_;
    const Eigen::Isometry3d& anchor =
        anchor_is_current ? *trusted_correction_.independent_map_to_odom : previous->map_to_odom;
    if (anchor_is_current) {
        trace.verification_anchor_ns = trusted_correction_.independent_stamp_ns;
    }
    const auto from_anchor = pose_motion(anchor * odometry, raw);
    const auto consecutive = pose_motion(previous->map_to_odom * odometry, raw);
    if (from_anchor.translation_m > weak_geometry_motion_limit_.translation_m ||
        from_anchor.rotation_rad > weak_geometry_motion_limit_.rotation_rad ||
        consecutive.translation_m > weak_geometry_motion_limit_.translation_m / 2.0 ||
        consecutive.rotation_rad > weak_geometry_motion_limit_.rotation_rad / 2.0) {
        return current;
    }
    auto modes = geometry.observable;
    for (std::size_t mode = 0; mode < modes.size(); ++mode) {
        if (!spatially_supported[mode]) {
            continue;
        }
        auto direction = geometry.eigenvectors.col(mode).eval();
        const Eigen::Vector3d omega = direction.tail<3>() / geometry.rotation_reference_m;
        direction.head<3>() += omega.cross(previous->map_to_base.translation() - raw.translation());
        direction.normalize();
        const double prior_support = direction.dot(previous->observed * direction);
        if (prior_support >= planar_observability_min_fraction_) {
            trace.spatially_verified[mode] = !modes[mode];
            modes[mode] = true;
        }
    }
    diesel::localization_map::set_observable_modes(geometry, modes);
    return current;
}

bool LocalizationNode::update_planar_trust_locked(
    const diesel::localization_map::PlanarObservability& geometry,
    const Eigen::Isometry3d& odometry, std::int64_t stamp_ns, double map_heading,
    bool usable_evidence, bool qualifies_independent) {
    auto& trust = planar_trust_;
    const double odom_heading = diesel::localization::yaw_of(odometry);
    Eigen::Matrix3d directions_to_odom = Eigen::Matrix3d::Identity();
    directions_to_odom.topLeftCorner<2, 2>() = Eigen::Rotation2Dd(odom_heading).toRotationMatrix();
    const Eigen::Matrix3d weak_in_odom =
        directions_to_odom * geometry.weak * directions_to_odom.transpose();
    const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d observed = identity - weak_in_odom;
    const bool was_weak = trust.weak_geometry;
    const bool frame_is_weak = geometry.weak.trace() > 0.5;
    trust.map_from_odom_heading = map_heading - odom_heading;
    if (trust.checkpoint_ns <= 0) {
        trust.checkpoint = odometry;
        trust.checkpoint_ns = stamp_ns;
        trust.last_motion_ns = stamp_ns;
    }
    // If the previous frame was sufficient, the new weak report can be the first
    // evidence of losing constraint. Evaluate even the odometry delivered during GICP.
    if (!was_weak) {
        trust.weak = weak_in_odom;
        trust.weak_geometry = frame_is_weak;
    }
    advance_weak_motion_locked(last_odom_ns_, odom_to_base_);
    if (trust.budget_exhausted) {
        return false;
    }
    Eigen::Matrix3d remaining = identity;
    auto& previous = trust.previous_constraint;
    if (!usable_evidence || (!frame_is_weak && !qualifies_independent)) {
        previous.reset();
    } else {
        // Two qualifying frames must actually support the released direction. Ignore nearly
        // simultaneous frames and retain the existing evidence and window thresholds.
        constexpr double kConstraintSampleIntervalSec = 0.05;
        const double spacing_sec =
            std::max(kConstraintSampleIntervalSec, odometry_motion_window_sec_ / 8.0);
        const double elapsed =
            previous ? static_cast<double>(stamp_ns - previous->stamp_ns) / 1e9 : 0.0;
        if (!previous || elapsed >= spacing_sec) {
            if (previous && elapsed <= 2.0 * odometry_motion_window_sec_) {
                const Eigen::Matrix3d current_evidence =
                    observed * (observed + previous->observed) * observed;
                const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(current_evidence);
                constexpr double kIndependentEvidence = 1.5;
                if (solver.info() == Eigen::Success) {
                    for (int mode = 0; mode < 3; ++mode) {
                        if (solver.eigenvalues()(mode) >= kIndependentEvidence) {
                            const Eigen::Vector3d direction = solver.eigenvectors().col(mode);
                            remaining.noalias() -= direction * direction.transpose();
                        }
                    }
                }
            }
            previous = PlanarTrust::Constraint{stamp_ns, observed};
        }
    }
    if (remaining.trace() < 2.5) {
        trust.translation_exposure = remaining * trust.translation_exposure * remaining;
        trust.rotation_exposure = remaining * trust.rotation_exposure * remaining;
        trust.time_exposure = remaining * trust.time_exposure * remaining;
        trust.weak_noise_residue = remaining * trust.weak_noise_residue;
        trust.net_weak_motion = remaining * trust.net_weak_motion;
        update_planar_exposure_locked();
    }
    // Retain unresolved old directions first, then add the independent part of the current
    // weak span. A small change of angle alone cannot create a second full weak axis.
    const auto add_weak_span = [](Eigen::Matrix3d& base, const Eigen::Matrix3d& addition) {
        const Eigen::Matrix3d complement = Eigen::Matrix3d::Identity() - base;
        const Eigen::Matrix3d residual = complement * addition * complement;
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(residual);
        if (solver.info() == Eigen::Success) {
            for (int mode = 0; mode < 3; ++mode) {
                if (solver.eigenvalues()(mode) > 0.5) {
                    const Eigen::Vector3d direction = solver.eigenvectors().col(mode);
                    base.noalias() += direction * direction.transpose();
                }
            }
        }
    };
    const Eigen::Matrix3d unresolved = remaining * trust.weak * remaining;
    trust.weak.setZero();
    add_weak_span(trust.weak, unresolved);
    add_weak_span(trust.weak, weak_in_odom);
    trust.weak_geometry = trust.weak.trace() > 0.5;
    if (!trust.weak_geometry) {
        trust.checkpoint = odometry;
        trust.checkpoint_ns = stamp_ns;
        trust.last_motion_ns = stamp_ns;
        trust.weak_noise_residue.setZero();
    }
    return qualifies_independent && !trust.weak_geometry;
}

void LocalizationNode::on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr odometry) {
    // 进入即计数，且不持锁：若在锁后才累加，「进入次数」就永远等于「处理次数」，
    // 反而看不出帧在队列里等过头（decision.md D29）。
    const auto arrival_ns = steady_now_ns();
    last_odom_arrival_steady_ns_.store(arrival_ns);
    odom_pending_steady_ns_.store(arrival_ns);
    const OdomCallbackCompletion callback_completion{odom_pending_steady_ns_};
    odom_received_.fetch_add(1, std::memory_order_relaxed);
    std::string error;
    if (!validate_odometry(*odometry, &error)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "丢弃无效里程计: %s", error.c_str());
        return;
    }
    std::int64_t stamp_ns = 0;
    if (!to_timestamp_ns(odometry->header.stamp, &stamp_ns)) {
        return;
    }
    std::uint64_t replay_epoch;
    bool history_only;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        if (!replay_stamp_allowed_locked(stamp_ns, now_ns)) {
            return;
        }
        if (!odometry_stamp_usable_locked(stamp_ns) &&
            odom_history_.find(stamp_ns) == odom_history_.end()) {
            return;
        }
        history_only = stamp_ns <= last_odom_ns_;
        replay_epoch = replay_epoch_;
    }
    Eigen::Isometry3d parent_from_child;
    if (!to_isometry(odometry->pose.pose, &parent_from_child)) {
        return;
    }
    const auto& parent_frame = odometry->header.frame_id;
    const auto& child_frame = odometry->child_frame_id;
    const rclcpp::Time time(odometry->header.stamp);
    Eigen::Isometry3d odom_from_parent = Eigen::Isometry3d::Identity();
    // 同名直接使用；不同父帧优先查询同戳独立 TF，只有显式确认的恒等别名才允许无 TF。
    if (parent_frame != odom_frame_ &&
        !lookup_input_transform(odom_frame_, parent_frame, time, std::chrono::milliseconds(0),
                                &odom_from_parent, &error)) {
        if (parent_frame != odom_parent_alias_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "拒绝里程计父帧 %s（期望 %s，量测戳 %d.%09u）：%s。请提供该量测戳处独立的 "
                "%s <- %s TF；或仅在确认两帧原点与轴完全相同后配置 "
                "odom_parent_alias=%s（别名不得为 map_frame 或 base_frame）。",
                parent_frame.c_str(), odom_frame_.c_str(), odometry->header.stamp.sec,
                odometry->header.stamp.nanosec, error.c_str(), odom_frame_.c_str(),
                parent_frame.c_str(), parent_frame.c_str());
            // 不更新历史、滤波、接纳计数或活性；不可用输入仍由既有断流判据处理。
            return;
        }
        odom_from_parent.setIdentity();
    }
    Eigen::Isometry3d base_from_child = Eigen::Isometry3d::Identity();
    if (child_frame != base_frame_) {
        const bool found =
            history_only
                ? lookup_input_transform(base_frame_, child_frame, time,
                                         std::chrono::milliseconds(0), &base_from_child, &error)
                : lookup_base_from(child_frame, time, std::chrono::milliseconds(0),
                                   &base_from_child, odometry_tf_error_, replay_epoch);
        if (!found) {
            return;
        }
    }
    // T(odom←base) = T(odom←parent) · T(parent←child) · T(base←child)⁻¹（D74）。
    const Eigen::Isometry3d odom_to_base =
        odom_from_parent * parent_from_child * base_from_child.inverse();
    if (!diesel::localization::is_finite(odom_to_base)) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    if (replay_epoch != replay_epoch_ || !replay_stamp_allowed_locked(stamp_ns, now_ns)) {
        return;
    }
    if (!odometry_stamp_usable_locked(stamp_ns)) {
        if (odom_history_.find(stamp_ns) != odom_history_.end()) {
            record_odometry_processing_locked(stamp_ns, arrival_ns, now_ns);
        }
        return;
    }
    const bool advances = stamp_ns > last_odom_ns_;
    if (!advances) {
        if (stamp_ns <= odometry_segment_floor_ns_) {
            return;
        }
        const auto after = odom_history_.lower_bound(stamp_ns);
        const auto plausible_neighbor = [&](const auto& neighbor) {
            const double elapsed_sec =
                std::abs(static_cast<double>(neighbor.first - stamp_ns)) / 1e9;
            return diesel::localization::within_motion_bounds(
                diesel::localization::pose_motion(neighbor.second, odom_to_base), elapsed_sec,
                odometry_motion_config_);
        };
        // History-only samples cannot rewrite an already established segment or advance its window.
        if ((after != odom_history_.end() && !plausible_neighbor(*after)) ||
            (after != odom_history_.begin() &&
             std::prev(after)->first > odometry_segment_floor_ns_ &&
             !plausible_neighbor(*std::prev(after)))) {
            return;
        }
    }
    if (advances) {
        odometry_tf_error_.clear();
        // 只由新的实时里程计推进 EKF。
        const auto previous_epoch = odometry_continuity_epoch_;
        assess_odometry_continuity_locked(stamp_ns, odom_to_base, now_ns);
        if (last_odom_ns_ > 0 && previous_epoch == odometry_continuity_epoch_) {
            pose_filter_.predict(static_cast<double>(stamp_ns - last_odom_ns_) / 1e9);
        }
        odom_to_base_ = odom_to_base;
        last_odom_ns_ = stamp_ns;
        has_odom_ = true;
    }
    // Keep one predecessor beyond the retention window for interpolation at its boundary.
    odom_history_.emplace(stamp_ns, odom_to_base);
    const auto newest = odom_history_.rbegin()->first;
    const double history_sec = odometry_history_window_sec();
    while (odom_history_.size() > 1 &&
           static_cast<double>(newest - std::next(odom_history_.begin())->first) / 1e9 >
               history_sec) {
        odom_history_.erase(odom_history_.begin());
    }
    match_relocalization_locked();
    match_pending_clouds_locked(std::chrono::steady_clock::now());
    match_external_correction_locked(now_ns);
    record_odometry_processing_locked(stamp_ns, arrival_ns, now_ns);
}

double LocalizationNode::recent_odom_backlog_locked(std::int64_t steady_ns) const {
    double delay = 0.0;
    if (last_odom_processed_steady_ns_ > 0 &&
        static_cast<double>(steady_ns - last_odom_processed_steady_ns_) / 1e9 <=
            health_config_.odom_timeout_sec) {
        delay = last_odom_processing_delay_sec_;
    }
    const auto pending = odom_pending_steady_ns_.load();
    if (pending > 0) {
        delay = std::max(delay, static_cast<double>(steady_ns - pending) / 1e9);
    }
    return delay;
}

void LocalizationNode::update_lidar_health_locked(
    const diesel::localization::RegistrationSample& sample, std::int64_t now_ns,
    const char* invalid_reason,
    std::optional<diesel::localization::RegistrationQuality>* assessed_quality) {
    const auto steady_ns = steady_now_ns();
    const auto arrival = last_odom_arrival_steady_ns_.load();
    diesel::localization::OdometryTiming timing;
    timing.arrival_age_sec = arrival > 0
                                 ? std::max(0.0, static_cast<double>(steady_ns - arrival) / 1e9)
                                 : std::numeric_limits<double>::infinity();
    if (!using_sim_time_ && last_odom_processed_steady_ns_ > 0) {
        timing.clock_elapsed_delta_sec =
            static_cast<double>(now_ns - last_odom_processed_ros_ns_) / 1e9 -
            static_cast<double>(steady_ns - last_odom_processed_steady_ns_) / 1e9;
    }
    health_status_ = health_.update_with_quality(sample, now_ns, last_odom_ns_,
                                                 recent_odom_backlog_locked(steady_ns), timing,
                                                 invalid_reason, assessed_quality);
}

void LocalizationNode::record_initialization_failure_locked(const std::string& reason) {
    if (!health_.ever_ok() && initialization_first_failure_.empty() && !reason.empty()) {
        initialization_first_failure_ = reason;
    }
}

void LocalizationNode::update_initialization_diagnostics_locked(
    const std::string& prerequisite_reason) {
    if (health_.ever_ok()) {
        initialization_current_reason_ = "initialization complete";
        return;
    }
    if (health_status_.state == diesel::localization::HealthState::kLost) {
        record_initialization_failure_locked(health_status_.reason);
    }
    if (!prerequisite_reason.empty()) {
        initialization_current_reason_ = prerequisite_reason;
    } else if (health_.consecutive_good_frames() > 0) {
        initialization_current_reason_ =
            "warming up: " + std::to_string(health_.consecutive_good_frames()) + "/" +
            std::to_string(health_config_.warmup_frames);
    } else if (!initialization_measurement_wait_.empty()) {
        initialization_current_reason_ = initialization_measurement_wait_;
    } else {
        initialization_current_reason_ = "waiting for paired input and first registration";
    }
}

void LocalizationNode::on_external_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose) {
    if (policy_ == diesel::localization::PoseSourcePolicy::kLidar) {
        return;
    }
    std::string error;
    if (!validate_header(pose->header, map_frame_.c_str(), &error)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "丢弃外部位姿: %s", error.c_str());
        return;
    }
    std::int64_t stamp_ns = 0;
    if (!to_timestamp_ns(pose->header.stamp, &stamp_ns)) {
        return;
    }
    std::uint64_t replay_epoch;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        if (!replay_stamp_allowed_locked(stamp_ns, now_ns)) {
            return;
        }
        replay_epoch = replay_epoch_;
    }
    Eigen::Isometry3d map_to_base;
    if (!to_isometry(pose->pose.pose, &map_to_base)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "丢弃外部位姿: 位姿含非法数值或四元数无法归一化");
        return;
    }

    diesel::localization::RegistrationSample sample;
    sample.stamp_ns = stamp_ns;
    sample.valid = true;
    // 外部位姿没有可测的配准质量：明明不知道内点率是多少，就不能写 1.0 冒充满分质检
    // 报告（父提交这里硬写 inlier_ratio = fitness = 1.0）。健康状态机见到这个标记就
    // 只判新鲜度，见 decision.md D38。
    sample.has_registration_quality = false;
    sample.mean_residual_m = 0.0;
    sample.inlier_ratio = 0.0;
    sample.fitness = 0.0;

    std::lock_guard<std::mutex> lock(mutex_);
    const std::int64_t now_ns = synchronize_clock_locked();
    if (replay_epoch != replay_epoch_ || !replay_stamp_allowed_locked(stamp_ns, now_ns) ||
        !has_map_ || stamp_ns <= trusted_correction_.metadata.sample.stamp_ns ||
        stamp_ns <= last_relocalize_request_ns_ || !external_stamp_is_fresh(stamp_ns, now_ns)) {
        return;
    }
    // D38/D96: auto only cedes control when the LiDAR path is stale or unavailable.
    if (policy_ == diesel::localization::PoseSourcePolicy::kAuto &&
        lidar_available_locked(now_ns) && !weak_motion_exhausted_locked() &&
        lidar_return_floor_ns_ == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "忽略外部位姿: 雷达位姿仍然新鲜（pose_source=auto）");
        return;
    }

    // 定时器尚未来得及看到断流时，下一帧也必须从过期后的健康状态开始。
    if (has_current_external_correction_ && !external_stamp_is_fresh(last_external_ns_, now_ns)) {
        expire_external_pose_locked(now_ns);
    }
    if (trusted_correction_.metadata.source == diesel::localization::PoseSource::kSentryLidar &&
        health_.state() == diesel::localization::HealthState::kLost) {
        // Transfer health accounting to the independent source, preserving LiDAR's sticky loss.
        lidar_loss_before_external_ = health_status_.reason;
        health_.reset();
    }
    map_to_base_ = map_to_base;
    // 新外部量测即使没有同戳里程计也可以提供 state；此时不得发布旧校正或伪造 TF。
    ++external_correction_epoch_;
    // 真正的新外部校正服从现有仲裁，并结束此前人工雷达初值的等待。
    pending_relocalization_.reset();
    if (lidar_return_floor_ns_ == 0) {
        lidar_return_floor_ns_ = stamp_ns;
        ++external_source_epoch_;
        external_return_requires_geometry_ = weak_motion_exhausted_locked();
        established_lidar_at_weak_handover_ =
            external_return_requires_geometry_ && health_.ever_ok() &&
            trusted_correction_.metadata.source == diesel::localization::PoseSource::kSentryLidar;
        planar_trust_ = {};
        first_warmup_correction_.reset();
        relocalization_seed_assurance_.clear();
        spatial_verification_.reset();
        clear_recovery_evidence_locked();
        pending_clouds_.clear();
        matched_cloud_.reset();
        expired_unpaired_cloud_stamp_ns_ = 0;
    }
    last_external_ns_ = stamp_ns;
    replay_waiting_for_external_after_forward_jump_ = false;
    has_current_external_correction_ = true;
    trusted_correction_ = TrustedCorrection{};
    trusted_correction_.metadata =
        CorrectionMetadata{diesel::localization::PoseSource::kExternalOdom, sample};
    trusted_correction_.map_to_base = map_to_base;
    trusted_correction_.accepted_ns = now_ns;
    trusted_correction_.replay_epoch = replay_epoch_;
    trusted_correction_.relocalization_epoch = relocalization_epoch_;
    trusted_correction_.odometry_epoch = odometry_continuity_epoch_;
    trusted_correction_.independent_stamp_ns = stamp_ns;
    consecutive_registration_rejections_ = 0;
    registration_rejection_reason_.clear();
    last_registration_accepted_ = false;
    match_external_correction_locked(now_ns);
    // 外部位姿的 state 不依赖里程计，所以 odom 新鲜度按「刚刚收到」传入；
    // 此处每个已接纳的量测只喂一次健康状态，定时器独立检查过期。
    if (!health_.ever_ok()) {
        initialization_registration_detail_ = "observability unassessed (external pose)";
    }
    health_status_ = health_.update(sample, now_ns, now_ns, 0.0);
}

void LocalizationNode::match_relocalization_locked() {
    if (!pending_relocalization_ || pending_relocalization_->anchored) {
        return;
    }
    Eigen::Isometry3d odom_at_request;
    if (!odometry_at_locked(last_relocalize_request_ns_, &odom_at_request)) {
        return;
    }
    const Eigen::Isometry3d correction =
        pending_relocalization_->map_to_base_at_request * odom_at_request.inverse();
    if (!diesel::localization::is_finite(correction)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "人工初值同戳校正非有限，继续等待");
        return;
    }
    alignment_seed_ = correction;
    map_to_base_ = correction * odom_to_base_;
    pose_filter_.reset(correction);
    pending_relocalization_->map_to_odom_at_request = correction;
    pending_relocalization_->anchored = true;
    if (health_status_.state == diesel::localization::HealthState::kInitializing) {
        health_status_.reason = "waiting for post-request registration";
    }
}

void LocalizationNode::match_external_correction_locked(std::int64_t now_ns) {
    if (!has_current_external_correction_ || trusted_correction_.odom_to_base ||
        !external_stamp_is_fresh(last_external_ns_, now_ns)) {
        return;
    }
    Eigen::Isometry3d odom_at_external = Eigen::Isometry3d::Identity();
    if (odometry_at_locked(last_external_ns_, &odom_at_external)) {
        // 量测与规范化里程计都在同一时刻。迟到的包围样本只补 TF，不重复累计健康帧。
        const auto correction = trusted_correction_.map_to_base * odom_at_external.inverse();
        if (!diesel::localization::is_finite(correction)) {
            return;
        }
        trusted_correction_.map_to_odom = correction;
        trusted_correction_.odom_to_base = odom_at_external;
        trusted_correction_.odometry_epoch = odometry_continuity_epoch_;
        trusted_correction_.independent_map_to_odom = correction;
        alignment_seed_ = correction;
        pose_filter_.reset(correction);
    }
}

bool LocalizationNode::lidar_available_locked(std::int64_t now_ns) const {
    // Fresh clouds do not make an established LOST LiDAR pose available for arbitration.
    const bool established_lidar_lost =
        health_.state() == diesel::localization::HealthState::kLost &&
        trusted_correction_.metadata.source == diesel::localization::PoseSource::kSentryLidar;
    if (!lidar_backend_error_.empty() || !lidar_loss_before_external_.empty() ||
        established_lidar_lost || last_cloud_rx_ns_ <= 0 || last_cloud_rx_ns_ > now_ns) {
        return false;
    }
    if (health_config_.lidar_timeout_sec <= 0.0) {
        return true;
    }
    return static_cast<double>(now_ns - last_cloud_rx_ns_) / 1e9 <=
           health_config_.lidar_timeout_sec;
}

bool LocalizationNode::external_stamp_is_fresh(std::int64_t stamp_ns, std::int64_t now_ns) const {
    // 外部位姿的「断流」沿用 odom_timeout_sec：都属于「位姿流断了」这一类成因，
    // 不新增参数（D28 第三条纪律）。
    if (stamp_ns <= 0 || stamp_ns > now_ns) {
        return false;
    }
    if (health_config_.odom_timeout_sec <= 0.0) {
        return true;
    }
    return static_cast<double>(now_ns - stamp_ns) / 1e9 <= health_config_.odom_timeout_sec;
}

void LocalizationNode::expire_external_pose_locked(std::int64_t now_ns) {
    if (!health_.ever_ok()) {
        // 启动期的连续预热帧不能跨越断流。成功后仍由 D57 的显式重定位解除 LOST。
        health_.reset();
    }
    health_status_ = health_.enter_lost("external pose stale", now_ns);
    ++external_source_epoch_;
    clear_recovery_evidence_locked();
    last_external_ns_ = 0;
    has_current_external_correction_ = false;
}

void LocalizationNode::maybe_flush_profile_locked(std::int64_t now_steady_ns) {
    // 5 s 一个统计窗口，单调时间不受节点 ROS 时钟或系统墙钟跳变影响（D88）。
    constexpr std::int64_t kWindowNs = 5'000'000'000LL;
    const auto elapsed_ns = now_steady_ns - profile_.window_start_steady_ns;
    if (profile_.samples == 0 || elapsed_ns < kWindowNs) {
        return;
    }
    const double frames = static_cast<double>(profile_.samples);
    const double seconds = static_cast<double>(elapsed_ns) / 1e9;
    RCLCPP_INFO(
        get_logger(),
        "耗时窗口: to_pcl=%.2fms voxel=%.2fms align=%.2fms 帧数=%.0f 配准率=%.1fHz 窗口=%.3fs",
        profile_.cloud.to_pcl_ms / frames, profile_.cloud.voxel_ms / frames,
        profile_.align_ms / frames, frames, frames / seconds, seconds);
    RCLCPP_INFO(get_logger(),
                "点数漏斗: raw=%.0f crop=%.0f voxel=%.0f align_source=%.0f align_target=%.0f "
                "input=%.0f samples=%.0f",
                profile_.cloud.raw_points / frames, profile_.cloud.crop_points / frames,
                profile_.cloud.voxel_points / frames, profile_.align_source / frames,
                profile_.align_target / frames, profile_.cloud.input_points / frames, frames);
    profile_ = ProfileTotals{};
    profile_.window_start_steady_ns = now_steady_ns;
}

bool LocalizationNode::odometry_at_locked(std::int64_t stamp_ns, Eigen::Isometry3d* pose) const {
    if (odom_history_.empty() || stamp_ns <= odometry_segment_floor_ns_) {
        return false;
    }
    const double history_sec = odometry_history_window_sec();
    if (static_cast<double>(odom_history_.rbegin()->first - stamp_ns) / 1e9 > history_sec) {
        return false;
    }
    const auto after = odom_history_.lower_bound(stamp_ns);
    if (after != odom_history_.end() && after->first == stamp_ns) {
        *pose = after->second;
        return true;
    }
    if (after == odom_history_.begin() || after == odom_history_.end()) {
        return false;
    }
    const auto before = std::prev(after);
    const auto interval_ns = after->first - before->first;
    // The configured odometry loss interval is an upper bound on continuity.
    const double interval_sec = static_cast<double>(interval_ns) / 1e9;
    if (before->first <= odometry_segment_floor_ns_ ||
        interval_sec > health_config_.odom_timeout_sec ||
        !diesel::localization::within_motion_bounds(
            diesel::localization::pose_motion(before->second, after->second), interval_sec,
            odometry_motion_config_)) {
        return false;
    }
    const double ratio = static_cast<double>(stamp_ns - before->first) / interval_ns;
    pose->translation() =
        (1.0 - ratio) * before->second.translation() + ratio * after->second.translation();
    pose->linear() = Eigen::Quaterniond(before->second.linear())
                         .slerp(ratio, Eigen::Quaterniond(after->second.linear()))
                         .normalized()
                         .toRotationMatrix();
    return true;
}

void LocalizationNode::match_pending_clouds_locked(std::chrono::steady_clock::time_point now) {
    for (auto it = pending_clouds_.begin(); it != pending_clouds_.end();) {
        const double waited_sec = std::chrono::duration<double>(now - it->received_at).count();
        if (waited_sec > health_config_.lidar_timeout_sec) {
            RCLCPP_WARN(get_logger(), "丢弃点云：云戳 %ld 等待包围里程计超时",
                        static_cast<long>(it->stamp_ns));
            if (it->stamp_ns == latest_cloud_stamp_ns_) {
                expired_unpaired_cloud_stamp_ns_ = it->stamp_ns;
            }
            ++expired_unpaired_clouds_;
            it = pending_clouds_.erase(it);
            continue;
        }
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        if (odometry_at_locked(it->stamp_ns, &pose)) {
            // 保留最新已匹配帧，淘汰比它更早到达的帧；未匹配的新帧继续等待。
            const bool overtaken = it->external_epoch_at_receipt != external_correction_epoch_ &&
                                   trusted_correction_.metadata.sample.stamp_ns > it->stamp_ns;
            store_matched_cloud_locked(MatchedCloud{*it, pose, overtaken});
            it = pending_clouds_.erase(pending_clouds_.begin(), std::next(it));
        } else {
            ++it;
        }
    }
}

void LocalizationNode::record_registration_attempt_locked(
    const diesel::localization::RegistrationSample& sample, std::size_t target_points,
    const diesel::localization::PoseMotion& innovation, bool observability_assessed,
    const char* reason) {
    registration_attempt_ = RegistrationDiagnostic{sample,
                                                   replay_epoch_,
                                                   relocalization_epoch_,
                                                   last_odom_ns_,
                                                   trusted_correction_.metadata.sample.stamp_ns,
                                                   target_points,
                                                   innovation,
                                                   observability_assessed,
                                                   reason};
    RCLCPP_DEBUG(get_logger(),
                 "registration: epoch=%llu request=%llu source=lidar cloud_ns=%lld odom_ns=%lld "
                 "trusted_ns=%lld delta_m=%.4f delta_rad=%.4f points=%zu/%zu residual_m=%.4f "
                 "inlier_ratio=%.4f weak_dofs=%d observability_assessed=%d reason=%s",
                 static_cast<unsigned long long>(replay_epoch_),
                 static_cast<unsigned long long>(relocalization_epoch_),
                 static_cast<long long>(sample.stamp_ns), static_cast<long long>(last_odom_ns_),
                 static_cast<long long>(registration_attempt_->trusted_stamp_ns),
                 innovation.translation_m, innovation.rotation_rad, sample.source_points,
                 target_points, sample.mean_residual_m, sample.inlier_ratio,
                 sample.unobservable_count, observability_assessed, reason);
}

void LocalizationNode::reject_registration_locked(const char* reason) {
    planar_trust_.clear_drift();
    clear_recovery_evidence_locked();
    spatial_verification_.reset();
    planar_trust_.previous_constraint.reset();
    first_warmup_correction_.reset();
    // Only distinct, consumed cloud frames call this function. A second rejection ends the hold.
    consecutive_registration_rejections_ =
        std::min(consecutive_registration_rejections_ + 1, kConsecutiveRejectionsWithoutTrust);
    registration_rejection_reason_ = reason;
    last_registration_accepted_ = false;
}

void LocalizationNode::record_registration_trace_locked(RegistrationTrace trace,
                                                        const char* reason) {
    if (!registration_trace_enabled_) {
        return;
    }
    trace.reason = reason;
    trace.seed_assurance = relocalization_seed_assurance_;
    trace.independent_stamp_ns = trusted_correction_.independent_stamp_ns;
    trace.correction_stamp_ns = trusted_correction_.metadata.sample.stamp_ns;
    trace.short_motion = short_odometry_motion_;
    trace.long_motion = long_odometry_motion_;
    trace.speed_change = odometry_speed_change_;
    trace.weak_motion = {planar_trust_.translation_exposure.trace(),
                         planar_trust_.rotation_exposure.trace()};
    trace.weak_motion_sec = planar_trust_.time_exposure.trace();
    trace.weak_directional_motion = planar_trust_.directional_motion;
    trace.weak_directional_motion_sec = planar_trust_.directional_motion_sec;
    trace.weak_net_motion = net_weak_motion_locked();
    trace.weak_projector_odom = planar_trust_.weak;
    trace.odometry_conflict_axis = planar_trust_.agreement.conflict_axis;
    trace.odometry_conflict_boundary_ns = planar_trust_.agreement.extrapolation_boundary_ns;
    trace.odometry_conflict_extrapolation_m = conflicted_extrapolation_locked(odom_to_base_);
    std::ostringstream stream;
    stream.precision(12);
    stream << "registration trace: cloud_ns=" << trace.cloud_stamp_ns
           << " odom_ns=" << last_odom_ns_ << " epoch=" << trace.replay_epoch
           << " request=" << trace.relocalization_epoch << " odom_epoch=" << trace.odometry_epoch
           << " external_epoch=" << trace.external_epoch << " align_ms=" << trace.align_ms
           << " points=" << trace.source_points << '/' << trace.target_points
           << " source_raw=" << trace.source_profile.raw_points
           << " source_in_fov=" << trace.source_profile.crop_points
           << " source_voxel=" << trace.source_profile.voxel_points
           << " paired=" << trace.paired_clouds
           << " paired_replaced=" << trace.replaced_paired_clouds
           << " unpaired_expired=" << trace.expired_unpaired_clouds
           << " dispatch_steady_ns=" << trace.dispatch_steady_ns
           << " cloud_received_steady_ns=" << trace.cloud_received_steady_ns
           << " cloud_paired_steady_ns=" << trace.cloud_paired_steady_ns
           << " geometry_ms=" << trace.geometry_ms
           << " warmup_votes=" << health_.consecutive_good_frames() << '/'
           << health_config_.warmup_frames
           << " schedule=" << (trace.burst_dispatch ? "burst" : "baseline")
           << " burst_after_weak=" << trace.burst_after_weak_geometry
           << " refined_target_points=" << trace.refined_target_points
           << " coarse_weak_dofs=" << trace.coarse_weak_dofs
           << " refined_weak_dofs=" << trace.refined_weak_dofs
           << " refined_target_ms=" << trace.refined_target_ms
           << " refined_map_used=" << trace.refined_map_used << " weak_dofs=" << trace.weak_dofs
           << " spectrum=[";
    for (const double value : trace.spectrum) {
        stream << value << ',';
    }
    stream << "] planar_fraction=[" << trace.planar_constraint_fractions.transpose()
           << "] planar_min=" << trace.minimum_planar_fraction
           << " projection_limited=" << trace.projection_limited << " unapplied_planar=["
           << trace.unapplied_planar_innovation.transpose() << "] constraint=" << trace.constraint
           << " weak_projector_odom=[";
    for (int row = 0; row < trace.weak_projector_odom.rows(); ++row) {
        for (int col = 0; col < trace.weak_projector_odom.cols(); ++col) {
            stream << trace.weak_projector_odom(row, col) << ',';
        }
    }
    stream << "] heading_reference_m=" << kGeometryRotationReferenceM
           << " weak_checkpoint_ns=" << planar_trust_.checkpoint_ns;
    const auto print_pose = [&](const char* name, const auto& pose) {
        stream << ' ' << name << '=';
        if (!pose) {
            stream << "none";
            return;
        }
        const Eigen::Quaterniond quaternion(pose->linear());
        stream << '[' << pose->translation().transpose() << ' ' << quaternion.coeffs().transpose()
               << ']';
    };
    print_pose("guess", trace.guess);
    print_pose("raw", trace.raw);
    print_pose("projection_reference", trace.projection_reference);
    print_pose("projected", trace.projected);
    print_pose("vehicle_projected", trace.vehicle_projected);
    print_pose("filtered", trace.filtered);
    print_pose("committed", trace.committed);
    stream << " vehicle_planar_min=" << trace.vehicle_planar_fraction
           << " spatial_residual_noise_m=" << trace.spatial_residual_noise_m
           << " vehicle_spectrum=[";
    for (const double value : trace.vehicle_spectrum) {
        stream << value << ',';
    }
    stream << "] spatial_sigma_m=[";
    for (const double value : trace.spatial_sigma_m) {
        stream << value << ',';
    }
    stream << "] supporting_regions=[";
    for (const auto value : trace.supporting_regions) {
        stream << value << ',';
    }
    stream << "] verification_history_ns=" << trace.verification_history_ns
           << " verification_anchor_ns=" << trace.verification_anchor_ns << " spatially_verified=[";
    for (const bool verified : trace.spatially_verified) {
        stream << verified << ',';
    }
    stream << ']';
    stream << " short_motion=" << trace.short_motion.translation_m << ','
           << trace.short_motion.rotation_rad << " long_motion=" << trace.long_motion.translation_m
           << ',' << trace.long_motion.rotation_rad
           << " speed_change=" << trace.speed_change.translation_m << ','
           << trace.speed_change.rotation_rad << " weak_motion=" << trace.weak_motion.translation_m
           << ',' << trace.weak_motion.rotation_rad << " weak_motion_sec=" << trace.weak_motion_sec
           << " weak_directional_motion=" << trace.weak_directional_motion.translation_m << ','
           << trace.weak_directional_motion.rotation_rad
           << " weak_directional_motion_sec=" << trace.weak_directional_motion_sec
           << " weak_net_motion=" << trace.weak_net_motion.translation_m << ','
           << trace.weak_net_motion.rotation_rad << " independent_ns=" << trace.independent_stamp_ns
           << " correction_ns=" << trace.correction_stamp_ns << " odom_conflict_axis=["
           << trace.odometry_conflict_axis.transpose()
           << "] odom_conflict_boundary_ns=" << trace.odometry_conflict_boundary_ns
           << " odom_conflict_extrapolation_m=" << trace.odometry_conflict_extrapolation_m
           << " weak_exhausted_ns=" << trace.weak_exhausted_ns
           << " recovery_history_ns=" << trace.recovery_history_ns
           << " trust_refreshed=" << trace.trust_refreshed << " reason=" << '"' << trace.reason
           << '"' << " seed_assurance=" << '"' << trace.seed_assurance << '"';
    RCLCPP_DEBUG(get_logger(), "%s", stream.str().c_str());
    registration_trace_ = std::move(trace);
}

void LocalizationNode::start_lidar_warmup_locked() {
    has_current_external_correction_ = false;
    lidar_return_floor_ns_ = 0;
    external_return_requires_geometry_ = false;
    established_lidar_at_weak_handover_ = false;
    weak_exhausted_ns_ = 0;
    clear_recovery_evidence_locked();
    health_.reset();
    health_status_ = diesel::localization::HealthStatus{};
    initialization_first_failure_.clear();
    initialization_measurement_wait_.clear();
    initialization_registration_detail_.clear();
}

bool LocalizationNode::prepare_warmup_target(const diesel::localization_map::PointCloud& source,
                                             const Eigen::Isometry3d& guess) {
    const double padding = max_correspondence_distance_m_;
    if (warmup_map_.fine_points.empty() || !std::isfinite(padding) || padding <= 0.0) {
        return false;
    }
    Eigen::AlignedBox2d footprint;
    for (const auto& point : source.points) {
        footprint.extend((guess * point.cast<double>()).head<2>().eval());
    }
    footprint.min().array() -= padding;
    footprint.max().array() += padding;
    if (warmup_map_.index && warmup_map_.bounds.contains(footprint)) {
        return warmup_map_.target.size() >= aligner_->minimum_input_points();
    }
    // The extra correspondence radius absorbs small motion and scan endpoint variation.
    footprint.min().array() -= padding;
    footprint.max().array() += padding;
    diesel::localization_map::PointCloud target;
    for (const auto& point : warmup_map_.fine_points.points) {
        if (footprint.contains(point.head<2>().cast<double>().eval())) {
            if (target.size() == kMaxWarmupTargetPoints) {
                return false;
            }
            target.points.push_back(point);
        }
    }
    if (target.empty() || target.size() < aligner_->minimum_input_points()) {
        return false;
    }
    warmup_map_.index.reset();
    warmup_map_.target = std::move(target);
    warmup_map_.bounds = footprint;
    warmup_map_.index =
        std::make_unique<diesel::localization_map::PointCloudIndex>(warmup_map_.target, padding);
    // Use the same normal neighbourhood rule as the primary map.
    warmup_map_.normals = std::make_unique<diesel::localization_map::NormalCache>(
        warmup_map_.target, 2.0 * map_warmup_voxel_leaf_m_, 6);
    return true;
}

void LocalizationNode::on_align_timer() {
    if (policy_ == diesel::localization::PoseSourcePolicy::kExternal ||
        !lidar_backend_error_.empty()) {
        return;
    }

    diesel::localization_map::PointCloud cloud;
    CloudProfile frame_profile;
    Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
    // 与点云同一时刻的 `odom → base`（decision.md D40）：配准用的是这一帧点云，
    // 量测换算必须用「那一刻」的里程计。父提交在第二次加锁时才读 odom_to_base_，
    // 拿的是配准结束（100–200 ms 后）的值，于是每一次配准都把 v·Δ 记进 map → odom。
    Eigen::Isometry3d odom_to_base_at_cloud = Eigen::Isometry3d::Identity();
    std::int64_t stamp_ns = 0;
    // 人工种子指定全局方向。预热仍分析几何可观性，校正不投影到旧跟踪方向。
    bool relocalizing = false;
    std::optional<Eigen::Isometry3d> relocalization_reference;
    bool tracking_lidar = false;
    bool probing_external_return = false;
    bool probing_ordinary_return = false;
    bool may_refine_warmup = false;
    std::uint64_t external_epoch = 0;
    std::uint64_t external_source_epoch = 0;
    std::uint64_t relocalization_epoch = 0;
    std::uint64_t tf_fault_epoch = 0;
    std::uint64_t replay_epoch = 0;
    std::uint64_t odometry_epoch = 0;
    RegistrationTrace trace;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        const auto dispatch_time = std::chrono::steady_clock::now();
        match_pending_clouds_locked(dispatch_time);
        if (!has_map_ || !matched_cloud_ || !cloud_tf_error_.empty() ||
            !odometry_tf_error_.empty()) {
            return;
        }
        if (!lidar_loss_before_external_.empty() ||
            (lidar_return_floor_ns_ > 0 && !lidar_available_locked(now_ns))) {
            return;
        }
        stamp_ns = matched_cloud_->cloud.stamp_ns;
        if (burst_align_period_.count() > 0.0 &&
            dispatch_time - last_alignment_dispatch_ < normal_align_period_) {
            const auto weak_stamp = planar_trust_.last_weak_observation_ns;
            const bool recently_weak = weak_stamp > 0 && stamp_ns > weak_stamp &&
                                       static_cast<double>(stamp_ns - weak_stamp) / 1e9 <=
                                           2.0 * odometry_motion_window_sec_;
            const bool geometry_needs_observations =
                health_status_.state == diesel::localization::HealthState::kInitializing ||
                (health_.ever_ok() && (planar_trust_.weak_geometry || recently_weak) &&
                 health_status_.state != diesel::localization::HealthState::kLost);
            const bool fresh =
                static_cast<double>(std::max(now_ns, last_odom_ns_) - stamp_ns) / 1e9 <=
                max_extrapolation_sec_;
            if (dispatch_time - last_alignment_dispatch_ < burst_align_period_ ||
                !geometry_needs_observations || lidar_return_floor_ns_ > 0 ||
                weak_motion_exhausted_locked() || health_.odometry_stale(now_ns, last_odom_ns_) ||
                !fresh) {
                return;
            }
            trace.burst_dispatch = true;
            trace.burst_after_weak_geometry =
                health_.ever_ok() && recently_weak && !planar_trust_.weak_geometry;
        }
        const bool ordinary_lidar_return =
            lidar_return_floor_ns_ > 0 && !external_return_requires_geometry_;
        const auto correction_floor = lidar_return_floor_ns_ > 0
                                          ? lidar_return_floor_ns_
                                          : trusted_correction_.metadata.sample.stamp_ns;
        if (stamp_ns <= last_relocalize_request_ns_ || stamp_ns <= correction_floor) {
            matched_cloud_.reset();
            return;
        }
        probing_ordinary_return =
            ordinary_lidar_return && stamp_ns <= trusted_correction_.metadata.sample.stamp_ns;
        if (lidar_return_floor_ns_ > 0 && matched_cloud_->overtaken_during_pairing) {
            clear_recovery_evidence_locked();
            last_consumed_cloud_stamp_ns_ = stamp_ns;
            matched_cloud_.reset();
            return;
        }
        if (pending_relocalization_ && !pending_relocalization_->anchored) {
            // 请求时刻还无法配对：不消费云或累计预热，不用单侧/单位里程计代替。
            const double waited_sec =
                std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              matched_cloud_->cloud.received_at)
                    .count();
            if (waited_sec > health_config_.lidar_timeout_sec) {
                matched_cloud_.reset();
            }
            return;
        }
        // 只消费快照的已匹配帧，后续点云可以在慢配准期间继续匹配（D70）。
        const auto matched_cloud = std::move(*matched_cloud_);
        last_consumed_cloud_stamp_ns_ = stamp_ns;
        matched_cloud_.reset();
        last_alignment_dispatch_ = dispatch_time;
        if (lidar_return_floor_ns_ > 0 &&
            (health_.odometry_stale(now_ns, last_odom_ns_) ||
             static_cast<double>(std::max(now_ns, last_odom_ns_) - stamp_ns) / 1e9 >
                 max_extrapolation_sec_)) {
            clear_recovery_evidence_locked();
            return;
        }
        const auto source_size = matched_cloud.cloud.points->size();
        const auto target_size = map_.cloud.size();
        const auto minimum_points = aligner_->minimum_input_points();
        trace.cloud_stamp_ns = stamp_ns;
        trace.replay_epoch = replay_epoch_;
        trace.relocalization_epoch = relocalization_epoch_;
        trace.odometry_epoch = odometry_continuity_epoch_;
        trace.external_epoch = external_correction_epoch_;
        trace.weak_exhausted_ns = weak_exhausted_ns_;
        trace.source_points = source_size;
        trace.target_points = target_size;
        trace.source_profile = matched_cloud.cloud.profile;
        trace.paired_clouds = paired_clouds_;
        trace.replaced_paired_clouds = replaced_paired_clouds_;
        trace.expired_unpaired_clouds = expired_unpaired_clouds_;
        trace.dispatch_steady_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(dispatch_time.time_since_epoch())
                .count();
        trace.cloud_received_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                             matched_cloud.cloud.received_at.time_since_epoch())
                                             .count();
        trace.cloud_paired_steady_ns = matched_cloud.paired_steady_ns;
        const bool insufficient_backend_points =
            source_size < minimum_points || target_size < minimum_points;
        const bool insufficient_return_points =
            ordinary_lidar_return && source_size < health_config_.min_source_points;
        if (insufficient_backend_points || insufficient_return_points) {
            planar_trust_.clear_drift();
            planar_trust_.agreement.chord.reset();
            // D94：只更新健康状态，保留已接纳校正及待用的人工初值。
            if (insufficient_backend_points) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "配准点数不足，跳过本帧 (source=%zu target=%zu k=%zu)",
                                     source_size, target_size, minimum_points);
            }
            diesel::localization::RegistrationSample sample;
            sample.stamp_ns = stamp_ns;
            sample.source_points = source_size;
            const char* reason = insufficient_backend_points ? "insufficient GICP input points"
                                                             : "insufficient source points";
            trace.constraint = "rejected";
            record_registration_trace_locked(std::move(trace), reason);
            if (lidar_return_floor_ns_ > 0 || weak_motion_exhausted_locked()) {
                clear_recovery_evidence_locked();
                record_registration_attempt_locked(sample, target_size, {}, false, reason);
                return;
            }
            update_lidar_health_locked(sample, now_ns, reason);
            reject_registration_locked(reason);
            record_registration_attempt_locked(sample, target_size, {}, false, reason);
            if (!health_.ever_ok()) {
                if (health_status_.state == diesel::localization::HealthState::kLost) {
                    record_initialization_failure_locked(health_status_.reason);
                }
                initialization_measurement_wait_ = reason;
                record_initialization_failure_locked(reason);
            }
            return;
        }
        if (ordinary_lidar_return && !probing_ordinary_return) {
            // Only a paired cloud that can start warmup supersedes the external source.
            start_lidar_warmup_locked();
        }
        external_epoch = external_correction_epoch_;
        external_source_epoch = external_source_epoch_;
        probing_external_return = external_return_requires_geometry_;
        relocalization_epoch = relocalization_epoch_;
        tf_fault_epoch = tf_fault_epoch_;
        replay_epoch = replay_epoch_;
        odometry_epoch = odometry_continuity_epoch_;
        cloud = *matched_cloud.cloud.points;
        frame_profile = matched_cloud.cloud.profile;
        odom_to_base_at_cloud = matched_cloud.odom_to_base;
        relocalizing = pending_relocalization_.has_value();
        if (pending_relocalization_) {
            relocalization_reference =
                pending_relocalization_->map_to_odom_at_request * odom_to_base_at_cloud;
        }
        tracking_lidar = external_return_requires_geometry_ || probing_ordinary_return ||
                         (health_.ever_ok() && trusted_correction_.metadata.source ==
                                                   diesel::localization::PoseSource::kSentryLidar);
        may_refine_warmup =
            !warmup_map_.fine_points.empty() && !health_.ever_ok() &&
            health_status_.state == diesel::localization::HealthState::kInitializing &&
            source_size >= health_config_.min_source_points &&
            !health_.odometry_stale(now_ns, last_odom_ns_) &&
            static_cast<double>(std::max(now_ns, last_odom_ns_) - stamp_ns) / 1e9 <=
                max_extrapolation_sec_;
        // D78: 人工种子在请求时刻锚定，随后按云戳的里程计传播。
        guess = alignment_seed_ * odom_to_base_at_cloud;
    }

    const auto profile_align_begin = std::chrono::steady_clock::now();
    auto result = aligner_->align(cloud, map_.cloud, guess);
    // 配准耗时总是量：profile 只是「打印不打印」的开关，诊断计数与它无关（decision.md D29）。
    double align_ms = elapsed_ms(profile_align_begin);
    // D72：接纳使用降级质量边界；OK 边界、点数和可观性仍由健康监视器判定。
    const Eigen::Isometry3d cloud_base_to_odom = odom_to_base_at_cloud.inverse();
    const auto solution_ok = [&](const diesel::localization_map::AlignResult& attempt) {
        return attempt.converged && diesel::localization::is_finite(attempt.transform) &&
               diesel::localization::is_finite(attempt.transform * cloud_base_to_odom) &&
               std::isfinite(attempt.fitness);
    };
    const auto residual_ok = [](const diesel::localization_map::AlignResult& attempt) {
        return std::isfinite(attempt.mean_residual_m) && attempt.mean_residual_m >= 0.0;
    };
    const auto ratio_ok = [](const diesel::localization_map::AlignResult& attempt) {
        return std::isfinite(attempt.inlier_ratio) && attempt.inlier_ratio > 0.0 &&
               attempt.inlier_ratio <= 1.0;
    };
    const auto admissible_result = [&](const diesel::localization_map::AlignResult& attempt) {
        return solution_ok(attempt) && residual_ok(attempt) && ratio_ok(attempt) &&
               attempt.mean_residual_m <= health_config_.degraded_mean_residual_m &&
               attempt.inlier_ratio >= health_config_.degraded_inlier_ratio;
    };
    const auto full_quality = [&](const diesel::localization_map::AlignResult& attempt) {
        return cloud.size() >= health_config_.min_source_points &&
               attempt.mean_residual_m <= health_config_.ok_mean_residual_m &&
               attempt.inlier_ratio >= health_config_.ok_inlier_ratio;
    };
    const auto assess_geometry = [&](const Eigen::Isometry3d& pose,
                                     const diesel::localization_map::PointCloudIndex& index,
                                     const diesel::localization_map::NormalCache& normals,
                                     bool measure_spatial_support = true) {
        const auto begin = std::chrono::steady_clock::now();
        auto report = diesel::localization_map::analyze_vehicle_observability(
            cloud, pose, index, normals, max_correspondence_distance_m_,
            observability_ratio_threshold_, kGeometryRotationReferenceM, measure_spatial_support);
        trace.geometry_ms += elapsed_ms(begin);
        return report;
    };
    const auto planar_supported = [&](const auto& report, const Eigen::Isometry3d& pose) {
        return diesel::localization_map::planar_observability(report, pose,
                                                              planar_observability_min_fraction_)
                   .minimum_fraction >= planar_observability_min_fraction_;
    };
    // One vehicle-centred eigensystem determines geometry and the correction projection.
    diesel::localization_map::ObservabilityReport observability;
    const bool admissible = admissible_result(result);
    const bool observability_enabled = observability_ratio_threshold_ > 0.0 &&
                                       map_index_ != nullptr && map_normals_ != nullptr &&
                                       admissible;
    if (observability_enabled) {
        // The directional spectrum still feeds the watchdog. Only qualified frames may
        // contribute the spatial evidence used to corroborate a later registration.
        observability =
            assess_geometry(result.transform, *map_index_, *map_normals_, full_quality(result));
    }
    if (may_refine_warmup && observability_enabled &&
        observability.unobservable_count > health_config_.max_unobservable_dofs) {
        trace.coarse_weak_dofs = observability.unobservable_count;
        const auto prepare_begin = std::chrono::steady_clock::now();
        const bool has_target = prepare_warmup_target(cloud, guess);
        trace.refined_target_ms = elapsed_ms(prepare_begin);
        if (has_target) {
            trace.refined_target_points = warmup_map_.target.size();
            auto& backend = warmup_map_.aligner ? *warmup_map_.aligner : *aligner_;
            const auto fine_begin = std::chrono::steady_clock::now();
            auto refined = backend.align(cloud, warmup_map_.target, guess);
            align_ms += elapsed_ms(fine_begin);
            if (admissible_result(refined) && full_quality(refined)) {
                auto refined_geometry =
                    assess_geometry(refined.transform, *warmup_map_.index, *warmup_map_.normals);
                trace.refined_weak_dofs = refined_geometry.unobservable_count;
                const bool can_initialize =
                    relocalizing || planar_supported(refined_geometry, refined.transform);
                if (refined_geometry.inlier_count > 0 &&
                    refined_geometry.unobservable_count <= health_config_.max_unobservable_dofs &&
                    can_initialize) {
                    result = std::move(refined);
                    observability = std::move(refined_geometry);
                    trace.target_points = trace.refined_target_points;
                    trace.refined_map_used = true;
                }
            }
        }
    }
    const auto profile_align_end = std::chrono::steady_clock::now();
    const auto target_size = trace.target_points;
    const bool usable_solution = solution_ok(result);
    const bool usable_residual = residual_ok(result);
    const bool usable_ratio = ratio_ok(result);
    if (!admissible) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "配准拒绝: converged=%d ratio=%.3f residual=%.3f %s", result.converged,
                             result.inlier_ratio, result.mean_residual_m, result.error.c_str());
    }

    if (registration_trace_enabled_) {
        trace.guess = guess;
        if (diesel::localization::is_finite(result.transform)) {
            trace.raw = result.transform;
        }
        trace.align_ms = align_ms;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    ++align_runs_;
    if (trace.burst_dispatch) {
        ++burst_align_runs_;
    }
    if (profile_enabled_) {
        // 仅在实际后端返回后汇总同一消费帧；被覆盖、超时、无效和未配对云不混入分母。
        // 即使校正因接纳或代际检查被拒，这次实际计算仍属于性能样本。
        if (profile_.window_start_steady_ns == 0) {
            profile_.window_start_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                  profile_align_begin.time_since_epoch())
                                                  .count();
        }
        last_profile_ =
            AlignmentProfile{stamp_ns, frame_profile, cloud.size(), target_size, align_ms};
        profile_.cloud.input_points += frame_profile.input_points;
        profile_.cloud.raw_points += frame_profile.raw_points;
        profile_.cloud.crop_points += frame_profile.crop_points;
        profile_.cloud.voxel_points += frame_profile.voxel_points;
        profile_.cloud.to_pcl_ms += frame_profile.to_pcl_ms;
        profile_.cloud.voxel_ms += frame_profile.voxel_ms;
        profile_.align_source += cloud.size();
        profile_.align_target += target_size;
        profile_.align_ms += align_ms;
        ++profile_.samples;
        maybe_flush_profile_locked(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                       profile_align_end.time_since_epoch())
                                       .count());
    }
    if (align_ms > max_align_ms_) {
        max_align_ms_ = align_ms;
    }
    const bool newer_external_correction = external_epoch != external_correction_epoch_;
    if (external_source_epoch != external_source_epoch_ ||
        (newer_external_correction && !probing_external_return && !probing_ordinary_return) ||
        relocalization_epoch != relocalization_epoch_ || tf_fault_epoch != tf_fault_epoch_ ||
        replay_epoch != replay_epoch_ || odometry_epoch != odometry_continuity_epoch_) {
        // 外部接管、人工重定位或 TF 故障之前启动的配准，不得改写校正、预热或质量。
        trace.constraint = "rejected";
        record_registration_trace_locked(std::move(trace), "registration generation changed");
        return;
    }
    diesel::localization::RegistrationSample sample;
    sample.stamp_ns = stamp_ns;
    sample.mean_residual_m = result.mean_residual_m;
    sample.inlier_ratio = result.inlier_ratio;
    sample.fitness = result.fitness;
    sample.source_points = cloud.size();
    sample.condition_number = observability_enabled ? observability.condition_number : 0.0;
    const auto innovation = usable_solution
                                ? diesel::localization::pose_motion(guess, result.transform)
                                : diesel::localization::PoseMotion{};
    const bool innovation_ok =
        !tracking_lidar ||
        (innovation.translation_m <= max_registration_innovation_.translation_m &&
         innovation.rotation_rad <= max_registration_innovation_.rotation_rad);
    const bool fresh = static_cast<double>(std::max(now_ns, last_odom_ns_) - stamp_ns) / 1e9 <=
                       max_extrapolation_sec_;
    const bool recovering = weak_motion_exhausted_locked() || external_return_requires_geometry_;
    trace.weak_exhausted_ns = weak_exhausted_ns_;
    const char* rejection = !admissible      ? "registration rejected"
                            : !innovation_ok ? "registration innovation outside bounds"
                            : !fresh         ? "registration measurement stale"
                                             : nullptr;
    if (!rejection && observability_enabled && observability.inlier_count == 0) {
        rejection = "registration without geometric constraints";
    }
    if (!rejection && recovering && stamp_ns <= weak_exhausted_ns_) {
        rejection = "registration before weak geometry exhaustion boundary";
    }
    if (!rejection && newer_external_correction) {
        const auto innovation_at_current_seed = diesel::localization::pose_motion(
            alignment_seed_ * odom_to_base_at_cloud, result.transform);
        if (innovation_at_current_seed.translation_m > max_registration_innovation_.translation_m ||
            innovation_at_current_seed.rotation_rad > max_registration_innovation_.rotation_rad) {
            rejection = "registration innovation outside current external bounds";
        }
    }
    const bool registration_quality_ok = full_quality(result);
    const int single_frame_weak_dofs = observability.unobservable_count;
    std::optional<SpatialVerification> proposed_evidence;
    if (!rejection && observability_enabled && registration_quality_ok) {
        proposed_evidence = verify_spatial_modes_locked(
            observability, result.transform, odom_to_base_at_cloud, stamp_ns, recovering, trace);
    }

    auto geometry = observability_enabled
                        ? diesel::localization_map::planar_observability(
                              observability, result.transform, planar_observability_min_fraction_)
                        : diesel::localization_map::PlanarObservability{};
    const bool nominally_sufficient =
        !observability_enabled || geometry.minimum_fraction >= planar_observability_min_fraction_;
    const bool project = observability_enabled && (!relocalizing || !nominally_sufficient);
    // Project only the registration innovation relative to guess (D62). For an explicit
    // weak seed, keep the propagated request as the reference whilst refining the search.
    const Eigen::Isometry3d& projection_reference =
        relocalization_reference ? *relocalization_reference : guess;
    const Eigen::Isometry3d candidate =
        project ? diesel::localization_map::project_registration_correction(
                      projection_reference, result.transform, observability)
                : result.transform;

    if (!rejection && !diesel::localization::is_finite(candidate)) {
        rejection = "projected registration candidate not finite";
    }
    Eigen::Isometry3d filtered = candidate;
    std::optional<diesel::localization::PoseEkf> proposed_filter;
    if (!rejection && pose_filter_.enabled()) {
        proposed_filter = pose_filter_;
        const Eigen::Isometry3d measurement = candidate * odom_to_base_at_cloud.inverse();
        const auto& correction =
            project ? proposed_filter->update_in_basis(
                          measurement, observability.eigenvectors, observability.observable,
                          observability.reference_point, observability.rotation_reference_m)
                    : proposed_filter->update(measurement);
        filtered = correction * odom_to_base_at_cloud;
    }
    if (!rejection && !diesel::localization::is_finite(filtered)) {
        rejection = "filtered registration candidate not finite";
    }
    Eigen::Vector3d unapplied_planar = Eigen::Vector3d::Zero();
    bool projection_limited = false;
    if (project && !rejection) {
        // Rechecked low-energy modes can provide trust only through the actual correction.
        // Established strongly observed modes retain the ordinary filtered update semantics.
        const double raw_heading = diesel::localization::yaw_of(result.transform);
        Eigen::Vector3d unapplied = result.transform.translation() - candidate.translation();
        double unapplied_heading =
            diesel::localization::wrap_angle(raw_heading - diesel::localization::yaw_of(candidate));
        if (proposed_filter &&
            std::any_of(trace.spatially_verified.begin(), trace.spatially_verified.end(),
                        [](bool verified) { return verified; })) {
            auto verified = observability;
            diesel::localization_map::set_observable_modes(verified, trace.spatially_verified);
            const auto pending = diesel::localization_map::project_registration_correction(
                filtered, candidate, verified);
            unapplied += pending.translation() - filtered.translation();
            unapplied_heading += diesel::localization::wrap_angle(
                diesel::localization::yaw_of(pending) - diesel::localization::yaw_of(filtered));
        }
        unapplied_planar.head<2>() = Eigen::Rotation2Dd(-raw_heading) * unapplied.head<2>();
        unapplied_planar.z() = diesel::localization::wrap_angle(unapplied_heading);
        projection_limited =
            unapplied_planar.head<2>().norm() > odometry_motion_config_.translation_slack_m ||
            std::abs(unapplied_planar.z()) > odometry_motion_config_.rotation_slack_rad;
        if (projection_limited) {
            Eigen::Vector3d direction = unapplied_planar;
            direction.z() *= kGeometryRotationReferenceM;
            diesel::localization_map::include_unapplied_planar_direction(geometry, direction);
        }
    }
    const bool sufficient_geometry = nominally_sufficient && !projection_limited;
    if (observability_enabled) {
        // Do not let support for unrelated modes lower startup's six-dimensional quality gate
        // while the vehicle's planar pose still lacks independent constraints.
        sample.unobservable_count = !health_.ever_ok() && !sufficient_geometry
                                        ? single_frame_weak_dofs
                                        : observability.unobservable_count;
    }
    if (observability_enabled && observability.degenerate()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "配准退化: %d/6 个方向不可观 (condition=%.1f 点面约束=%zu)",
                             observability.unobservable_count, observability.condition_number,
                             observability.inlier_count);
    }
    if (registration_trace_enabled_) {
        trace.constraint = !observability_enabled ? "unassessed"
                           : sufficient_geometry  ? "sufficient"
                                                  : "weak";
        if (observability_enabled) {
            trace.projection_reference = projection_reference;
            trace.projected = candidate;
            trace.vehicle_projected = candidate;
            std::copy_n(observability.normalized_eigenvalues.data(), trace.spectrum.size(),
                        trace.spectrum.begin());
            trace.vehicle_spectrum = trace.spectrum;
            std::copy_n(observability.supported_sigma_m.data(), trace.spatial_sigma_m.size(),
                        trace.spatial_sigma_m.begin());
            trace.supporting_regions = observability.supporting_regions;
            trace.spatial_residual_noise_m = observability.residual_noise_m;
            trace.vehicle_planar_fraction = geometry.minimum_fraction;
            trace.planar_constraint_fractions = geometry.constrained_fraction;
            trace.minimum_planar_fraction = geometry.minimum_fraction;
            trace.projection_limited = projection_limited;
            trace.unapplied_planar_innovation = unapplied_planar;
            trace.weak_dofs = observability.unobservable_count;
        }
    }
    const bool warmup_quality_ok =
        registration_quality_ok &&
        sample.unobservable_count <= health_config_.max_unobservable_dofs;
    const bool qualifies_independent = warmup_quality_ok && sufficient_geometry;
    if (probing_ordinary_return) {
        const bool qualifies =
            !rejection && warmup_quality_ok && !health_.odometry_stale(now_ns, last_odom_ns_);
        const bool confirmed =
            has_consecutive_geometry_locked(stamp_ns, qualifies, recovery_qualified_ns_);
        if (confirmed) {
            // These observations establish that LiDAR has resumed. None may overwrite the
            // latest external correction or count toward the new source's actual warmup.
            start_lidar_warmup_locked();
        }
        const char* reason = rejection   ? rejection
                             : confirmed ? "lidar warmup after external handover"
                                         : "waiting for consecutive paired lidar observations";
        if (rejection) {
            trace.constraint = "rejected";
        }
        record_registration_attempt_locked(sample, target_size, innovation, observability_enabled,
                                           reason);
        record_registration_trace_locked(std::move(trace), reason);
        return;
    }
    if (!rejection && !health_.ever_ok() && !external_return_requires_geometry_) {
        const auto agrees_with = [&](const Eigen::Isometry3d& reference) {
            const auto delta = diesel::localization::pose_motion(reference * odom_to_base_at_cloud,
                                                                 result.transform);
            return delta.translation_m <= max_registration_innovation_.translation_m &&
                   delta.rotation_rad <= max_registration_innovation_.rotation_rad;
        };
        if (pending_relocalization_ &&
            (!agrees_with(pending_relocalization_->map_to_odom_at_request) ||
             !map_supports_seed(result.transform))) {
            rejection = "relocalization candidate outside seed bounds";
        } else if (first_warmup_correction_ && !agrees_with(*first_warmup_correction_)) {
            rejection = pending_relocalization_ ? "relocalization candidates inconsistent"
                                                : "warmup candidates inconsistent";
        }
        if (rejection && pending_relocalization_) {
            alignment_seed_ = pending_relocalization_->map_to_odom_at_request;
            pose_filter_.reset(alignment_seed_);
            relocalization_seed_assurance_ = rejection;
        }
    }
    bool trust_refreshed = false;
    const bool lidar_health_allows_recovery =
        !health_.odometry_stale(now_ns, last_odom_ns_) &&
        (external_return_requires_geometry_ ||
         (!health_.registration_timed_out(now_ns) &&
          (!health_.ever_ok() || health_.state() != diesel::localization::HealthState::kLost)));
    if (tracking_lidar && !probing_external_return && !probing_ordinary_return &&
        health_.ever_ok() && observability_ratio_threshold_ > 0.0) {
        assess_planar_odometry_agreement_locked(result.transform, odom_to_base_at_cloud, stamp_ns,
                                                !rejection && lidar_health_allows_recovery &&
                                                    qualifies_independent,
                                                observability.residual_noise_m);
    }
    if (!rejection && observability_enabled && !recovering && lidar_health_allows_recovery) {
        if (!health_.ever_ok() && !warmup_quality_ok) {
            planar_trust_ = {};
        } else {
            if (warmup_quality_ok && !sufficient_geometry) {
                planar_trust_.last_weak_observation_ns = stamp_ns;
            }
            trust_refreshed =
                update_planar_trust_locked(geometry, odom_to_base_at_cloud, stamp_ns,
                                           diesel::localization::yaw_of(result.transform),
                                           warmup_quality_ok, qualifies_independent);
        }
    }
    if (weak_motion_exhausted_locked() || external_return_requires_geometry_) {
        trace.weak_exhausted_ns = weak_exhausted_ns_;
        const bool eligible = !rejection && lidar_health_allows_recovery &&
                              stamp_ns > weak_exhausted_ns_ && registration_quality_ok;
        const bool vote = eligible && qualifies_independent;
        const bool retain_evidence = eligible && proposed_evidence &&
                                     (proposed_evidence->can_support_recovery ||
                                      (warmup_quality_ok && proposed_evidence->has_planar_support));
        if (vote && recovery_spatial_verification_ && recovery_qualified_ns_ > 0) {
            const auto& previous = *recovery_spatial_verification_;
            const double interval_sec = static_cast<double>(stamp_ns - previous.stamp_ns) / 1e9;
            if (!diesel::localization::within_motion_bounds(
                    diesel::localization::pose_motion(previous.map_to_base, result.transform),
                    interval_sec, odometry_motion_config_)) {
                recovery_qualified_ns_ = 0;
            }
        }
        if (retain_evidence) {
            // A recovery observation corroborates later geometry without applying its pose.
            // Innovation stays relative to the currently adopted correction or search seed.
            proposed_evidence->map_to_odom = alignment_seed_;
            recovery_spatial_verification_ = proposed_evidence;
        } else {
            clear_recovery_evidence_locked();
        }
        const bool confirmed =
            has_consecutive_geometry_locked(stamp_ns, vote, recovery_qualified_ns_);
        if (!confirmed) {
            const char* reason = rejection ? rejection
                                 : external_return_requires_geometry_
                                     ? "waiting for consecutive independent lidar geometry"
                                 : vote ? "waiting for consecutive independent geometry"
                                        : "weak geometry motion budget exhausted";
            if (rejection || (!external_return_requires_geometry_ && !qualifies_independent)) {
                trace.constraint = "rejected";
            }
            last_registration_accepted_ = false;
            record_registration_attempt_locked(sample, target_size, innovation,
                                               observability_enabled, reason);
            record_registration_trace_locked(std::move(trace), reason);
            return;
        }
        if (external_return_requires_geometry_) {
            start_lidar_warmup_locked();
            if (newer_external_correction ||
                stamp_ns <= trusted_correction_.metadata.sample.stamp_ns) {
                // Shadow observations may select LiDAR without replacing a newer external
                // measurement. Fresh post-handover clouds start from the adopted seed.
                record_registration_trace_locked(std::move(trace),
                                                 "lidar warmup after external handover");
                return;
            }
        } else {
            PlanarTrust recovered{};
            recovered.agreement = planar_trust_.agreement;
            planar_trust_ = std::move(recovered);
            planar_trust_.checkpoint = odom_to_base_at_cloud;
            planar_trust_.checkpoint_ns = stamp_ns;
            planar_trust_.last_motion_ns = stamp_ns;
            weak_exhausted_ns_ = 0;
            clear_recovery_evidence_locked();
            trust_refreshed = true;
        }
    }
    const bool initializing = !health_.ever_ok();
    if (rejection) {
        trace.constraint = "rejected";
    }
    sample.valid = rejection == nullptr;
    // 配准已结束并重新持锁：健康判活用现在的最新有效里程计，校正仍用开算时的同云戳快照。
    const auto previous_health_state = health_status_.state;
    std::optional<diesel::localization::RegistrationQuality> quality;
    update_lidar_health_locked(sample, now_ns, rejection ? rejection : "registration rejected",
                               initializing ? &quality : nullptr);
    if (rejection) {
        reject_registration_locked(rejection);
        if (admissible) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "%s: cloud_ns=%lld delta_m=%.4f delta_rad=%.4f", rejection,
                                 static_cast<long long>(stamp_ns), innovation.translation_m,
                                 innovation.rotation_rad);
        }
    }
    record_registration_attempt_locked(sample, target_size, innovation, observability_enabled,
                                       rejection                     ? rejection
                                       : quality && !quality->good() ? "below warmup quality bounds"
                                       : observability_enabled && !sufficient_geometry
                                           ? "weak registration geometry"
                                           : health_status_.reason.c_str());
    if (initializing) {
        initialization_registration_detail_.clear();
        const bool below_warmup_bounds = quality && !quality->good();
        if (rejection) {
            std::ostringstream detail;
            detail << rejection;
            if (!usable_solution) {
                detail << ", no converged finite solution with finite fitness";
            } else {
                if (!usable_residual) {
                    detail << ", invalid residual";
                } else if (result.mean_residual_m > health_config_.degraded_mean_residual_m) {
                    detail << ", residual " << result.mean_residual_m
                           << " m (acceptance <= " << health_config_.degraded_mean_residual_m
                           << " m)";
                }
                if (!usable_ratio) {
                    detail << ", invalid inlier ratio";
                } else if (result.inlier_ratio < health_config_.degraded_inlier_ratio) {
                    detail << ", inlier ratio " << result.inlier_ratio
                           << " (acceptance >= " << health_config_.degraded_inlier_ratio << ")";
                }
            }
            initialization_registration_detail_ = detail.str();
        } else if (below_warmup_bounds) {
            initialization_registration_detail_ =
                startup_quality_failure(sample, *quality, health_config_);
        }
        if (sample.valid && !observability_enabled) {
            if (!initialization_registration_detail_.empty()) {
                initialization_registration_detail_ += ", ";
            }
            initialization_registration_detail_ +=
                "observability unassessed (analysis unavailable or disabled)";
        }
        if (below_warmup_bounds &&
            previous_health_state == diesel::localization::HealthState::kInitializing &&
            health_status_.state == diesel::localization::HealthState::kLost) {
            RCLCPP_WARN(get_logger(), "%s, 预热 %d/%d: %s", health_status_.reason.c_str(),
                        health_.consecutive_good_frames(), health_config_.warmup_frames,
                        initialization_registration_detail_.c_str());
        } else if (rejection || below_warmup_bounds) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "预热 %d/%d: %s",
                                 health_.consecutive_good_frames(), health_config_.warmup_frames,
                                 initialization_registration_detail_.c_str());
        }
    }
    if (!health_.ever_ok()) {
        if (health_status_.state == diesel::localization::HealthState::kLost) {
            record_initialization_failure_locked(health_status_.reason);
        }
        if (!sample.valid) {
            initialization_measurement_wait_ = "waiting for valid registration";
            record_initialization_failure_locked("registration rejected during initialization");
        } else if (health_.consecutive_good_frames() == 0) {
            initialization_measurement_wait_ = "waiting for qualifying registration";
            record_initialization_failure_locked("registration below startup quality bounds");
        } else {
            initialization_measurement_wait_.clear();
        }
    }

    // LOST 粘滞：只有人工重定位 reset 后才重新接受配准结果。
    last_registration_accepted_ = false;
    spatial_verification_.reset();
    if (health_status_.state != diesel::localization::HealthState::kLost && sample.valid &&
        (!initializing || (quality && quality->good()))) {
        if (initializing && !first_warmup_correction_) {
            first_warmup_correction_ = result.transform * odom_to_base_at_cloud.inverse();
        }
        if (pending_relocalization_) {
            relocalization_seed_assurance_ = "seed locally consistent; global ambiguity unverified";
        }
        map_to_base_ = filtered;
        if (proposed_filter) {
            pose_filter_ = *proposed_filter;
            alignment_seed_ = pose_filter_.estimate();
        } else {
            alignment_seed_ = map_to_base_ * odom_to_base_at_cloud.inverse();
        }
        if (proposed_evidence && warmup_quality_ok) {
            // Accepted frames may corroborate the next scan's spatial directions even
            // when some of their own raw innovation was projected out. The comparison
            // reference is the applied correction; this history never refreshes an anchor.
            proposed_evidence->map_to_odom = alignment_seed_;
            spatial_verification_ = std::move(proposed_evidence);
        }
        if (registration_trace_enabled_) {
            trace.filtered = map_to_base_;
        }
        if (!health_.ever_ok()) {
            if (pending_relocalization_) {
                // Preserve geometric initialization's raw local search trajectory. The
                // published candidate and the filter still use the projected correction.
                alignment_seed_ = result.transform * odom_to_base_at_cloud.inverse();
            }
            record_registration_trace_locked(std::move(trace), "warmup candidate");
            return; // Warmup candidates may seed the next attempt, never state or TF.
        }
        // 校正值、同戳里程计、来源和全部代际在同一临界区提交（D73/D96）。
        CorrectionMetadata metadata =
            CorrectionMetadata{diesel::localization::PoseSource::kSentryLidar, sample};
        if (observability_enabled) {
            metadata.observable = observability.observable;
            metadata.unobservable_fraction = observability.unobservable_axis_fractions();
        }
        trust_refreshed = trust_refreshed && planar_trust_.agreement.conflict_axis.isZero(0.0);
        update_drift_locked(result.transform, odom_to_base_at_cloud, stamp_ns,
                            observability.residual_noise_m,
                            trust_refreshed && qualifies_independent && !recovering);
        const std::int64_t independent_stamp =
            trust_refreshed ? stamp_ns : trusted_correction_.independent_stamp_ns;
        const auto independent_anchor = trust_refreshed
                                            ? std::optional<Eigen::Isometry3d>(alignment_seed_)
                                            : trusted_correction_.independent_map_to_odom;
        trusted_correction_ = {metadata,
                               map_to_base_,
                               alignment_seed_,
                               odom_to_base_at_cloud,
                               now_ns,
                               replay_epoch_,
                               relocalization_epoch_,
                               odometry_continuity_epoch_,
                               independent_stamp,
                               independent_anchor};
        check_conflicted_extrapolation_locked(odom_to_base_, last_odom_ns_);
        last_registration_accepted_ = true;
        consecutive_registration_rejections_ = 0;
        registration_rejection_reason_.clear();
        odometry_continuity_reason_.clear();
        has_current_external_correction_ = false;
        pending_relocalization_.reset();
        first_warmup_correction_.reset();
        if (registration_trace_enabled_) {
            trace.committed = trusted_correction_.map_to_base;
            trace.trust_refreshed = trust_refreshed;
        }
    } else if (initializing) {
        first_warmup_correction_.reset();
    }
    record_registration_trace_locked(std::move(trace),
                                     rejection ? rejection
                                     : observability_enabled && !sufficient_geometry
                                         ? "weak registration geometry"
                                         : health_status_.reason.c_str());
}

diesel::localization::PoseSource LocalizationNode::select_source_locked(std::int64_t now_ns) const {
    const bool external_available =
        has_current_external_correction_ && external_stamp_is_fresh(last_external_ns_, now_ns);
    return diesel::localization::select_pose_source(
        policy_, lidar_return_floor_ns_ == 0 && lidar_available_locked(now_ns), external_available);
}

LocalizationNode::OutputDecision
LocalizationNode::output_decision_locked(std::int64_t now_ns) const {
    using diesel::localization::HealthState;
    using diesel::localization::PoseSource;
    const auto& correction = trusted_correction_;
    const auto source = select_source_locked(now_ns);
    OutputDecision output{
        health_status_.state, source, false, false, 0, correction.metadata.sample.stamp_ns,
        health_status_.reason};
    const auto invalidate = [&output](HealthState state, const std::string& reason) {
        output.state = state;
        output.reason = reason;
    };
    if (!has_map_) {
        invalidate(HealthState::kLost,
                   "map unavailable: " +
                       (map_error_.empty() ? std::string("unknown") : map_error_));
        return output;
    }
    const bool external = source == PoseSource::kExternalOdom;
    if (!external && !lidar_loss_before_external_.empty()) {
        invalidate(HealthState::kLost, lidar_loss_before_external_);
        return output;
    }
    if (!external && policy_ != diesel::localization::PoseSourcePolicy::kExternal &&
        !lidar_backend_error_.empty()) {
        invalidate(HealthState::kLost, lidar_backend_error_);
        return output;
    }
    if (replay_waiting_for_external_after_forward_jump_) {
        invalidate(HealthState::kLost,
                   "external pose stale: node clock discontinuity or rate mismatch");
        return output;
    }
    if (!has_odom_ && !external && replay_previous_odom_measurement_ns_ > 0 &&
        tf_failure_reason_locked().empty()) {
        invalidate(HealthState::kLost, "odometry stale: node clock discontinuity or rate mismatch");
        return output;
    }
    if (health_status_.state == HealthState::kInitializing ||
        health_status_.state == HealthState::kLost) {
        return output;
    }
    if (correction.metadata.source == PoseSource::kExternalOdom && !external) {
        invalidate(source == PoseSource::kSentryLidar ? HealthState::kInitializing
                                                      : HealthState::kLost,
                   source == PoseSource::kSentryLidar ? "waiting for trusted lidar correction"
                                                      : "external pose stale");
        return output;
    }
    const bool same_generation = correction.replay_epoch == replay_epoch_ &&
                                 correction.relocalization_epoch == relocalization_epoch_;
    if (!same_generation || output.correction_stamp_ns <= 0) {
        invalidate(HealthState::kInitializing, "waiting for trusted correction");
        return output;
    }
    const bool current_odometry = has_odom_ && last_odom_ns_ > odometry_segment_floor_ns_ &&
                                  correction.odometry_epoch == odometry_continuity_epoch_ &&
                                  odometry_tf_error_.empty() &&
                                  !health_.odometry_stale(now_ns, last_odom_ns_);
    if (external) {
        output.pose_valid = true;
        output.pose = correction.map_to_base;
        output.pose_stamp_ns = output.correction_stamp_ns;
        output.publish_tf = correction.odom_to_base.has_value() && current_odometry;
        return output;
    }
    const std::string tf_error = tf_failure_reason_locked();
    if (!tf_error.empty()) {
        invalidate(HealthState::kLost, tf_error);
    } else if (!current_odometry || !correction.odom_to_base) {
        invalidate(HealthState::kLost, odometry_continuity_reason_.empty()
                                           ? "waiting for fresh odometry"
                                           : odometry_continuity_reason_);
    } else if (health_.registration_timed_out(now_ns)) {
        invalidate(HealthState::kLost, "no valid registration");
    } else if (weak_motion_exhausted_locked()) {
        invalidate(HealthState::kDegraded, "weak geometry motion budget exhausted");
    } else if (planar_trust_.agreement.extrapolation_boundary_ns > 0) {
        invalidate(HealthState::kDegraded,
                   "odometry extrapolation contradicts independent geometry");
    } else if (static_cast<double>(std::max(now_ns, last_odom_ns_) - output.correction_stamp_ns) /
                   1e9 >
               max_extrapolation_sec_) {
        invalidate(HealthState::kDegraded, "trusted correction extrapolation expired");
    } else if (consecutive_registration_rejections_ >= kConsecutiveRejectionsWithoutTrust) {
        invalidate(HealthState::kDegraded,
                   "consecutive untrusted registrations: " + registration_rejection_reason_);
    } else if (!diesel::localization::within_motion_bounds(
                   diesel::localization::pose_motion(*correction.odom_to_base, odom_to_base_),
                   static_cast<double>(last_odom_ns_ - output.correction_stamp_ns) / 1e9,
                   odometry_motion_config_)) {
        invalidate(HealthState::kDegraded, "odometry outside trusted correction motion bounds");
    } else {
        output.source = PoseSource::kSentryLidar;
        output.pose = correction.map_to_odom * odom_to_base_;
        if (diesel::localization::is_finite(output.pose)) {
            output.pose_valid = true;
            output.publish_tf = true;
            output.pose_stamp_ns = last_odom_ns_;
            if (planar_trust_.weak_geometry && output.state == HealthState::kOk) {
                output.state = HealthState::kDegraded;
                output.reason = "weak registration geometry";
            }
            const auto& agreement = planar_trust_.agreement;
            output.uncertain_odometry_axis = agreement.conflict_axis;
            const Eigen::Vector2d extrapolated =
                (odom_to_base_.translation() - correction.odom_to_base->translation()).head<2>();
            const bool unconfirmed_conflict =
                agreement.opposing_stamp_ns == output.correction_stamp_ns &&
                std::abs(extrapolated.dot(agreement.previous_opposition)) >
                    odometry_motion_config_.translation_slack_m;
            if (unconfirmed_conflict && output.uncertain_odometry_axis.isZero(0.0)) {
                output.uncertain_odometry_axis = agreement.previous_opposition;
            }
            if (!output.uncertain_odometry_axis.isZero(0.0)) {
                output.state = HealthState::kDegraded;
                output.reason = agreement.conflict_axis.isZero(0.0)
                                    ? "odometry extrapolation following a conflicting registration"
                                    : "odometry motion disagrees with independent geometry";
            }
        } else {
            invalidate(HealthState::kLost, "non-finite corrected odometry");
        }
    }
    return output;
}

void LocalizationNode::publish_state() {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::int64_t now_ns = synchronize_clock_locked();
    // Reassess health prerequisites at the current ROS time. The output gate itself is read-only.
    const bool lidar_available = lidar_available_locked(now_ns);
    const std::string tf_error = tf_failure_reason_locked();
    const auto source = select_source_locked(now_ns);
    const bool check_lidar_health =
        source != diesel::localization::PoseSource::kExternalOdom && lidar_return_floor_ns_ == 0;
    std::string startup_wait;
    if (!health_.ever_ok() && check_lidar_health) {
        if (policy_ == diesel::localization::PoseSourcePolicy::kExternal) {
            startup_wait = "waiting for external pose";
        } else if (!has_odom_ && !lidar_available) {
            startup_wait = "waiting for odometry and point cloud";
        } else if (!has_odom_) {
            startup_wait = "waiting for odometry";
        } else if (!lidar_available) {
            startup_wait = "waiting for point cloud";
        } else if (pending_relocalization_ && !pending_relocalization_->anchored) {
            // Fresh pairs after the request cannot supply its missing lower odometry bracket.
            startup_wait = "waiting for odometry at relocalization request";
        }
    }
    std::string prerequisite_reason;
    // 地图不可用是最靠前的成因：没有地图就没有配准，`on_align_timer()` 会在 `!has_map_`
    // 处提前返回、从不喂健康状态机，所以必须在这里按节拍显式喂 LOST（decision.md D36）。
    if (!has_map_) {
        health_status_ = health_.enter_lost(
            "map unavailable: " + (map_error_.empty() ? std::string("unknown") : map_error_),
            now_ns);
        prerequisite_reason = health_status_.reason;
    } else if (source == diesel::localization::PoseSource::kUnknown &&
               has_current_external_correction_) {
        expire_external_pose_locked(now_ns);
        prerequisite_reason = health_status_.reason;
    } else if (!lidar_backend_error_.empty() && check_lidar_health &&
               policy_ != diesel::localization::PoseSourcePolicy::kExternal) {
        // Leave independent external warmup available when the LiDAR backend cannot start.
        prerequisite_reason = lidar_backend_error_;
    } else if (check_lidar_health && !tf_error.empty()) {
        // D80：故障独立留存，未恢复路优先于断流；健康状态仍按首次成功前后区分恢复。
        health_status_ = health_.enter_lost(tf_error, now_ns);
        prerequisite_reason = tf_error;
    } else if (check_lidar_health && has_odom_ && health_config_.odom_timeout_sec > 0.0 &&
               health_.odometry_stale(now_ns, last_odom_ns_)) {
        diesel::localization::RegistrationSample sample;
        sample.stamp_ns = now_ns;
        sample.valid = false;
        sample.mean_residual_m = 0.0;
        sample.inlier_ratio = 0.0;
        update_lidar_health_locked(sample, now_ns);
        // F3 保留首个失效 reason；若它是另一前提的故障，当前诊断仍如实表明里程计过期。
        prerequisite_reason = health_status_.reason.rfind("odometry ", 0) == 0
                                  ? health_status_.reason
                                  : "waiting for fresh odometry";
    } else if (!startup_wait.empty()) {
        // 启动期尚无配准样本也要计等待，缺前提不喂虚构量测（F1）。
        health_status_ = health_.wait_for_startup(startup_wait, now_ns);
        prerequisite_reason = startup_wait;
    } else if (check_lidar_health && health_.registration_timed_out(now_ns)) {
        // 即使点云与里程计仍到达，无新配准结果时也必须检查接纳截止（D82）。
        health_status_ = health_.enter_lost("no valid registration", now_ns);
    } else if (check_lidar_health && has_odom_ && !lidar_available &&
               health_status_.reason != "point cloud timeout") {
        // 短点云断流先降级；实际配准拒绝与点云缺失分别报告（D82）。
        diesel::localization::RegistrationSample sample;
        sample.stamp_ns = now_ns;
        sample.valid = false;
        sample.mean_residual_m = 0.0;
        sample.inlier_ratio = 0.0;
        update_lidar_health_locked(sample, now_ns, "point cloud timeout");
    }

    if (prerequisite_reason.empty() && pending_relocalization_ &&
        !pending_relocalization_->anchored) {
        prerequisite_reason = "waiting for odometry at relocalization request";
    }
    update_initialization_diagnostics_locked(prerequisite_reason);
    const auto output = output_decision_locked(now_ns);

    diesel::localization::Pose3D pose;
    pose.parent_frame = map_frame_;
    pose.child_frame = base_frame_;
    pose.transform = map_to_base_;
    if (output.pose_valid) {
        pose.transform = output.pose;
    } else if (trusted_correction_.metadata.source ==
               diesel::localization::PoseSource::kSentryLidar) {
        pose.transform = trusted_correction_.map_to_base;
    } else if (!pending_relocalization_ &&
               output.source != diesel::localization::PoseSource::kExternalOdom) {
        pose.transform = alignment_seed_ * odom_to_base_;
    }
    if (has_odom_ && pending_relocalization_ && !pending_relocalization_->anchored) {
        // B1 的人工初值诊断仍可读；在请求时刻配对前只有种子，不作运动外推或可信 TF。
        pose.transform = pending_relocalization_->map_to_base_at_request;
    }

    diesel::localization::HealthStatus status = health_status_;
    status.state = output.state;
    status.reason = output.reason;
    if (!tf_error.empty() && prerequisite_reason == tf_error) {
        // 公共原因显示仍在故障的路；健康监视器保留首发原因及 LOST 粘滞。
        status.reason = tf_error;
    } else if (health_status_.state == diesel::localization::HealthState::kInitializing &&
               status.state == diesel::localization::HealthState::kInitializing) {
        status.reason = initialization_current_reason_;
    }
    status.age_sec =
        output.correction_stamp_ns > 0
            ? static_cast<double>(std::max<std::int64_t>(0, now_ns - output.correction_stamp_ns)) /
                  1e9
            : 0.0;
    if (!output.pose_valid) {
        status.confidence = 0.0;
    } else if (status.state == diesel::localization::HealthState::kDegraded &&
               health_status_.state == diesel::localization::HealthState::kOk) {
        // The health monitor discounts its own DEGRADED state. Apply the same factor when
        // geometric trust alone lowers the publication state.
        status.confidence *= 0.5;
    }
    // 协方差与位姿一起发（decision.md D43 / 审计 L7）。只有「这一拍真的有一帧带质量的配准、
    // 且位姿允许被下游消费」时才填实测值；外部位姿源与 INITIALIZING/LOST 都如实声明
    // 「不知道有多好」，而不是退回 0 方差假装绝对准确。
    PoseUncertainty uncertainty;
    const auto& metadata = trusted_correction_.metadata;
    uncertainty.has_registration_quality =
        output.pose_valid && lidar_available && last_registration_accepted_ &&
        metadata.source == diesel::localization::PoseSource::kSentryLidar && metadata.sample.valid;
    uncertainty.mean_residual_m = metadata.sample.mean_residual_m;
    uncertainty.inlier_ratio = metadata.sample.inlier_ratio;
    uncertainty.unobservable_fraction = metadata.unobservable_fraction;
    uncertainty.unobservable_scale = unobservable_noise_scale_;
    if (uncertainty.has_registration_quality && !output.uncertain_odometry_axis.isZero(0.0)) {
        const Eigen::Vector2d map_axis =
            Eigen::Rotation2Dd(diesel::localization::yaw_of(trusted_correction_.map_to_odom)) *
            output.uncertain_odometry_axis;
        for (std::size_t axis = 0; axis < 2; ++axis) {
            double& fraction = uncertainty.unobservable_fraction[axis];
            fraction = std::max(fraction, std::clamp(map_axis[axis] * map_axis[axis], 0.0, 1.0));
        }
    }
    if (uncertainty.has_registration_quality && planar_trust_.weak_geometry) {
        // The directional watchdog can remain weak during reacquisition. Reflect those
        // unresolved directions even when the newest cloud alone has a stronger spectrum.
        Eigen::Matrix3d directions_to_map = Eigen::Matrix3d::Identity();
        directions_to_map.topLeftCorner<2, 2>() =
            Eigen::Rotation2Dd(planar_trust_.map_from_odom_heading).toRotationMatrix();
        const Eigen::Matrix3d map_weak =
            directions_to_map * planar_trust_.weak * directions_to_map.transpose();
        constexpr std::array<std::size_t, 3> kPlanarAxes{0, 1, 5};
        for (std::size_t axis = 0; axis < kPlanarAxes.size(); ++axis) {
            auto& fraction = uncertainty.unobservable_fraction[kPlanarAxes[axis]];
            fraction = std::clamp(std::max(fraction, map_weak(axis, axis)), 0.0, 1.0);
        }
    }
    if (using_sim_time_ && clock_jump_notifications_.load() != observed_clock_notifications_) {
        return; // 跳变开始后，下一拍必须先隔离旧代际。
    }
    RCLCPP_DEBUG(get_logger(),
                 "pose output: epoch=%llu request=%llu source=%s pose_ns=%lld odom_ns=%lld "
                 "trusted_ns=%lld valid=%d tf=%d reason=%s",
                 static_cast<unsigned long long>(replay_epoch_),
                 static_cast<unsigned long long>(relocalization_epoch_),
                 diesel::localization::to_string(output.source),
                 static_cast<long long>(output.pose_stamp_ns),
                 static_cast<long long>(last_odom_ns_),
                 static_cast<long long>(output.correction_stamp_ns), output.pose_valid,
                 output.publish_tf, status.reason.c_str());
    if (!diesel::localization::is_finite(pose.transform)) {
        pose.transform.setIdentity();
    }
    auto message =
        to_msg_state(status, pose, output.source, now_ns, uncertainty, output.pose_valid);
    // D105: model only the extrapolated part of this published pose. A delayed
    // clock tick without another odometry sample cannot add another increment.
    if (uncertainty.has_registration_quality &&
        status.state == diesel::localization::HealthState::kOk &&
        output.pose_stamp_ns > output.correction_stamp_ns &&
        !planar_trust_.drift_rate_map_mps.isZero(0.0)) {
        const double dt =
            static_cast<double>(output.pose_stamp_ns - output.correction_stamp_ns) / 1e9;
        const Eigen::Vector2d extra = dt * planar_trust_.drift_rate_map_mps;
        auto& covariance = message.pose.covariance;
        const double variance = covariance[0] + covariance[7];
        covariance[0] += extra.x() * extra.x();
        covariance[7] += extra.y() * extra.y();
        // Ratio of pre/post planar RMS uncertainty; this is not a probability.
        message.confidence *= std::sqrt(variance / (covariance[0] + covariance[7]));
    }
    state_pub_->publish(message);
    last_state_published_ros_ns_ = now_ns;
    last_state_published_steady_ns_ = steady_now_ns();
    last_state_pose_measurement_ns_ = output.pose_valid ? output.pose_stamp_ns : 0;
    last_output_reason_ = status.reason;
}

void LocalizationNode::publish_tf() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_ns = synchronize_clock_locked();
    const auto output = output_decision_locked(now_ns);
    if (!output.publish_tf) {
        return;
    }
    geometry_msgs::msg::TransformStamped message;
    // 使用当前校正值的量测戳，即接纳雷达云或具有同戳里程计的外部量测（D75）。
    message.header.stamp = rclcpp::Time(output.correction_stamp_ns, RCL_ROS_TIME);
    message.header.frame_id = map_frame_;
    message.child_frame_id = odom_frame_;
    const Eigen::Isometry3d& transform = trusted_correction_.map_to_odom;
    message.transform.translation.x = transform.translation().x();
    message.transform.translation.y = transform.translation().y();
    message.transform.translation.z = transform.translation().z();
    const Eigen::Quaterniond quaternion(transform.linear());
    message.transform.rotation.x = quaternion.x();
    message.transform.rotation.y = quaternion.y();
    message.transform.rotation.z = quaternion.z();
    message.transform.rotation.w = quaternion.w();
    if (using_sim_time_ && clock_jump_notifications_.load() != observed_clock_notifications_) {
        return;
    }
    tf_broadcaster_->sendTransform(message);
    last_tf_published_ros_ns_ = now_ns;
    last_tf_published_steady_ns_ = steady_now_ns();
    last_tf_measurement_ns_ = output.correction_stamp_ns;
    ++tf_published_;
}

LocalizationNode::Diagnostics LocalizationNode::diagnostics() {
    std::lock_guard<std::mutex> lock(mutex_);
    Diagnostics snapshot;
    snapshot.odom_received = odom_received_.load(std::memory_order_relaxed);
    snapshot.odom_processed = odom_processed_;
    snapshot.max_odom_lag_sec = max_odom_lag_sec_;
    snapshot.last_odom_arrival_steady_ns = last_odom_arrival_steady_ns_.load();
    snapshot.last_odom_processed_steady_ns = last_odom_processed_steady_ns_;
    snapshot.last_odom_measurement_ns =
        last_odom_ns_ > 0 ? last_odom_ns_ : replay_previous_odom_measurement_ns_;
    snapshot.last_odom_processed_ros_ns = last_odom_processed_ros_ns_;
    snapshot.last_odom_processing_delay_sec = last_odom_processing_delay_sec_;
    snapshot.recent_odom_backlog_sec = recent_odom_backlog_locked(steady_now_ns());
    snapshot.last_cloud_measurement_ns = latest_cloud_stamp_ns_;
    snapshot.last_cloud_received_ros_ns = last_cloud_rx_ns_;
    snapshot.last_cloud_arrival_steady_ns = last_cloud_arrival_steady_ns_;
    snapshot.last_cloud_processed_steady_ns = last_cloud_processed_steady_ns_;
    snapshot.last_state_published_ros_ns = last_state_published_ros_ns_;
    snapshot.last_state_published_steady_ns = last_state_published_steady_ns_;
    snapshot.last_state_pose_measurement_ns = last_state_pose_measurement_ns_;
    snapshot.last_tf_published_ros_ns = last_tf_published_ros_ns_;
    snapshot.last_tf_published_steady_ns = last_tf_published_steady_ns_;
    snapshot.last_tf_measurement_ns = last_tf_measurement_ns_;
    snapshot.replay_epoch = replay_epoch_;
    snapshot.replay_epoch_start_ns = replay_epoch_start_ns_;
    snapshot.replay_rejected_stamps = replay_rejected_stamps_;
    snapshot.replay_current_odom_measurement_ns = last_odom_ns_;
    snapshot.replay_previous_odom_measurement_ns = replay_previous_odom_measurement_ns_;
    snapshot.replay_current_external_measurement_ns = last_external_ns_;
    snapshot.replay_previous_external_measurement_ns = replay_previous_external_measurement_ns_;
    snapshot.align_runs = align_runs_;
    snapshot.paired_clouds = paired_clouds_;
    snapshot.replaced_paired_clouds = replaced_paired_clouds_;
    snapshot.expired_unpaired_clouds = expired_unpaired_clouds_;
    snapshot.burst_align_runs = burst_align_runs_;
    snapshot.max_align_ms = max_align_ms_;
    snapshot.last_profile = last_profile_;
    snapshot.profile_window = profile_;
    snapshot.tf_published = tf_published_;
    snapshot.skipped_pcd_lines = skipped_pcd_lines_;
    snapshot.accepted_correction = trusted_correction_.metadata;
    snapshot.correction_accepted_ros_ns = trusted_correction_.accepted_ns;
    snapshot.last_registration_accepted = last_registration_accepted_;
    snapshot.registration_attempt = registration_attempt_;
    snapshot.registration_trace = registration_trace_;
    snapshot.independent_correction_stamp_ns = trusted_correction_.independent_stamp_ns;
    snapshot.odometry_motion_disagrees = !planar_trust_.agreement.conflict_axis.isZero(0.0);
    snapshot.odometry_conflict_boundary_ns = planar_trust_.agreement.extrapolation_boundary_ns;
    snapshot.relocalization_seed_assurance = relocalization_seed_assurance_;
    snapshot.odometry_continuity_reason = odometry_continuity_reason_;
    snapshot.output_reason = last_output_reason_;
    snapshot.initialization_first_failure = initialization_first_failure_;
    snapshot.initialization_registration_detail = initialization_registration_detail_;
    snapshot.initialization_current_reason = initialization_current_reason_;
    snapshot.initialization_good_frames =
        std::min(health_.consecutive_good_frames(), std::max(0, health_config_.warmup_frames));
    snapshot.initialization_required_frames = health_config_.warmup_frames;
    snapshot.cloud_tf_error = cloud_tf_error_;
    snapshot.odometry_tf_error = odometry_tf_error_;
    return snapshot;
}

void LocalizationNode::on_state_timer() {
    publish_state();
}

void LocalizationNode::on_tf_timer() {
    publish_tf();
}

void LocalizationNode::on_obstacle_timer() {
    diesel::localization_map::PointCloud cloud;
    Eigen::Isometry3d current_map_to_base;
    std::int64_t stamp_ns = 0;
    std::int64_t received_ns = 0;
    std::int64_t now_ns = 0;
    std::uint64_t replay_epoch = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        now_ns = synchronize_clock_locked();
        replay_epoch = replay_epoch_;
        // 聚类处理的是「最近收到的那帧点云」，不是「等待配准的那帧」：配准消费独立的已匹配帧，
        // 聚类仍使用最新收到的点云（audit L6）。
        if (!has_map_ || last_cloud_rx_ns_ <= 0) {
            return;
        }
        cloud = *latest_cloud_;
        current_map_to_base = map_to_base_;
        stamp_ns = latest_cloud_stamp_ns_;
        received_ns = last_cloud_rx_ns_;
    }
    // 新鲜度用**节点时钟**上的「收到时刻」判，不用点云 header 里的传感器时间戳：两者是不同的
    // 时钟域，传感器时钟与节点时钟差几秒（或上游用仿真时间）时，跨域相减得到的是无意义的差值
    // ——要么把新鲜数据当过期丢掉，要么把过期数据当新鲜用（audit 附带 a）。
    constexpr std::int64_t kObstacleCloudFreshnessNs = 1'000'000'000LL;
    if (now_ns - received_ns > kObstacleCloudFreshnessNs || now_ns < received_ns) {
        return;
    }
    const auto in_map = diesel::localization_map::transform_points(cloud, current_map_to_base);
    const auto clusters = clusterer_.cluster(in_map);
    std::lock_guard<std::mutex> lock(mutex_);
    synchronize_clock_locked();
    if (replay_epoch == replay_epoch_ &&
        (!using_sim_time_ || clock_jump_notifications_.load() == observed_clock_notifications_)) {
        obstacle_pub_->publish(to_msg_obstacles(clusters, map_frame_, stamp_ns));
    }
}

bool LocalizationNode::map_supports_seed(const Eigen::Isometry3d& pose) const {
    // Scans match surfaces while the base is in free space. Check a padded coverage
    // envelope, not occupancy or whether the seed itself has a nearby return.
    const double margin =
        max_registration_innovation_.translation_m + max_correspondence_distance_m_;
    const Eigen::Vector2d xy = pose.translation().head<2>();
    const auto& grid = map_.grid;
    const Eigen::Vector2d grid_xy = Eigen::Rotation2Dd(-grid.yaw) * (xy - grid.origin);
    const Eigen::Vector2d grid_size(grid.width * grid.resolution, grid.height * grid.resolution);
    return ((grid_xy.array() >= -margin).all() &&
            (grid_xy.array() <= grid_size.array() + margin).all()) ||
           (!map_seed_bounds_.isEmpty() &&
            (xy.array() >= map_seed_bounds_.min().array() - margin).all() &&
            (xy.array() <= map_seed_bounds_.max().array() + margin).all());
}

void LocalizationNode::on_relocalize(
    const std::shared_ptr<diesel_localization_ros::srv::Relocalize::Request> request,
    std::shared_ptr<diesel_localization_ros::srv::Relocalize::Response> response) {
    if (request->mode == diesel_localization_ros::srv::Relocalize::Request::MODE_PLACE) {
        response->accepted = false;
        response->message = "place 后端默认关闭（D10）；请使用 MODE_GEOMETRIC 给定初值";
        return;
    }

    if (request->mode != diesel_localization_ros::srv::Relocalize::Request::MODE_GEOMETRIC) {
        response->accepted = false;
        response->message = "未知重定位模式: " + std::to_string(request->mode);
        return;
    }

    const auto& pose = request->initial_pose.pose;
    const Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                                        pose.orientation.z);
    Eigen::Isometry3d initial;
    // 现有转换会归一化非零四元数；范数溢出时归一化结果没有可信旋转含义（D77）。
    if (!std::isfinite(quaternion.norm()) || !to_isometry(pose, &initial)) {
        response->accepted = false;
        response->message = "初始位姿含非法数值或无效四元数";
        return;
    }
    const auto& covariance = request->initial_pose.covariance;
    if (!std::all_of(covariance.begin(), covariance.end(),
                     [](double value) { return std::isfinite(value); })) {
        response->accepted = false;
        response->message = "初始位姿协方差含非有限数值";
        return;
    }
    for (std::size_t axis = 0; axis < diesel::localization_map::kDofCount; ++axis) {
        if (covariance[axis * (diesel::localization_map::kDofCount + 1)] < 0.0) {
            response->accepted = false;
            response->message = "初始位姿协方差含负方差";
            return;
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now_ns = synchronize_clock_locked();
        if ((using_sim_time_ || replay_epoch_ != 0) && now_ns <= 0) {
            response->accepted = false;
            response->message = "waiting for ROS replay clock";
            return;
        }
        if (!has_map_ || !map_supports_seed(initial)) {
            response->accepted = false;
            response->message = "initial pose outside loaded map support";
            return;
        }
        const Eigen::Isometry3d correction = initial * odom_to_base_.inverse();
        if (!diesel::localization::is_finite(correction)) {
            response->accepted = false;
            response->message = "初始校正计算结果含非有限数值";
            return;
        }
        ++relocalization_epoch_;
        last_relocalize_request_ns_ = now_ns;
        pending_relocalization_ = PendingRelocalization{initial};
        pending_clouds_.clear();
        matched_cloud_.reset();
        expired_unpaired_cloud_stamp_ns_ = 0;
        health_.reset();
        health_status_ = diesel::localization::HealthStatus{};
        health_status_.state = diesel::localization::HealthState::kInitializing;
        health_status_.reason = "waiting for odometry at relocalization request";
        initialization_first_failure_.clear();
        initialization_current_reason_ = health_status_.reason;
        initialization_measurement_wait_.clear();
        initialization_registration_detail_.clear();
        last_external_ns_ = 0;
        has_current_external_correction_ = false;
        lidar_return_floor_ns_ = 0;
        external_return_requires_geometry_ = false;
        established_lidar_at_weak_handover_ = false;
        weak_exhausted_ns_ = 0;
        clear_recovery_evidence_locked();
        lidar_loss_before_external_.clear();
        trusted_correction_ = TrustedCorrection{};
        registration_attempt_.reset();
        registration_trace_.reset();
        planar_trust_ = {};
        first_warmup_correction_.reset();
        relocalization_seed_assurance_ =
            "waiting for matching odometry and consistent registration";
        consecutive_registration_rejections_ = 0;
        registration_rejection_reason_.clear();
        odometry_motion_window_.clear();
        odometry_continuity_reason_.clear();
        last_registration_accepted_ = false;
        map_to_base_ = initial;
        // 清除上一代滤波历史。临时估计不参与配准/TF；同戳锚定时重新硬切到真实初始校正。
        pose_filter_.reset(correction);
        match_relocalization_locked();
        if (!pending_relocalization_->anchored &&
            policy_ != diesel::localization::PoseSourcePolicy::kExternal) {
            // Count ROS time from acceptance even if the next state callback is delayed.
            health_status_ = health_.wait_for_startup(health_status_.reason, now_ns);
        }
    }
    response->accepted = true;
    response->message = "已接受初始位姿，等待请求同戳里程计及请求后点云";
    RCLCPP_INFO(get_logger(), "收到手动重定位请求");
}

} // namespace diesel::localization_ros
