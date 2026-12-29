// Copyright 2026 ZQU-Foray
//
// 定位主节点：地图配准、健康状态、TF map->odom、动态障碍与手动重定位。
// 不直接访问任何硬件；输入是标准 ROS 话题（decision.md D7）。

#ifndef DIESEL_LOCALIZATION_ROS_LOCALIZATION_NODE_HPP_
#define DIESEL_LOCALIZATION_ROS_LOCALIZATION_NODE_HPP_

#include "diesel/localization/health.hpp"
#include "diesel/localization/pose.hpp"
#include "diesel/localization/pose_ekf.hpp"
#include "diesel/localization_map/aligner.hpp"
#include "diesel/localization_map/aligner_factory.hpp"
#include "diesel/localization_map/observability.hpp"
#include "diesel/localization_map/prior_map.hpp"
#include "diesel/localization_map/residual_clusterer.hpp"
#include "diesel_localization_ros/msg/dynamic_obstacle_array.hpp"
#include "diesel_localization_ros/msg/localization_state.hpp"
#include "diesel_localization_ros/msg/map_meta.hpp"
#include "diesel_localization_ros/srv/relocalize.hpp"

#include <Eigen/Geometry>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace diesel::localization_ros {

class LocalizationNode : public rclcpp::Node {
  public:
    /// `aligner` 非空时替代工厂构造的后端（decision.md D21 的可替换点）。该参数只服务于
    /// 离线回放与节点级测试：生产入口 `localization_node_main.cpp` 不传它，走编译期开关。
    explicit LocalizationNode(const rclcpp::NodeOptions& options,
                              std::unique_ptr<diesel::localization_map::Aligner> aligner = nullptr);
    ~LocalizationNode() override;

    /// 最近接纳的传感器校正的来源、量测时间与质量（decision.md D73）。
    /// 与当前输入可用性的来源仲裁、最近一次配准尝试的健康判据独立。
    struct CorrectionMetadata {
        diesel::localization::PoseSource source{diesel::localization::PoseSource::kUnknown};
        diesel::localization::RegistrationSample sample;
        /// 特征方向掩码与 map 坐标轴投影占比分别保存，不能混用索引（D89）。
        std::array<bool, diesel::localization_map::kDofCount> observable{true, true, true,
                                                                         true, true, true};
        std::array<double, diesel::localization_map::kDofCount> unobservable_fraction{};
    };

    /// 同一有效点云的各阶段点数与实际预处理耗时（D88）。raw 为解码后的有限 XYZ 点数。
    struct CloudProfile {
        std::uint64_t input_points{0};
        std::uint64_t raw_points{0};
        std::uint64_t crop_points{0};
        std::uint64_t voxel_points{0};
        double to_pcl_ms{0.0};
        double voxel_ms{0.0};
    };

    /// 一次真实配准尝试的量测戳、该消费帧的点数和实际后端输入。
    struct AlignmentProfile {
        std::int64_t stamp_ns{0};
        CloudProfile cloud;
        std::uint64_t align_source{0};
        std::uint64_t align_target{0};
        double align_ms{0.0};
    };

    /// Most recent registration attempt, including one rejected before the backend runs.
    struct RegistrationDiagnostic {
        diesel::localization::RegistrationSample sample;
        std::uint64_t replay_epoch{0};
        std::uint64_t relocalization_request{0};
        std::int64_t latest_odom_stamp_ns{0};
        std::int64_t trusted_stamp_ns{0};
        std::size_t target_points{0};
        diesel::localization::PoseMotion innovation;
        bool observability_assessed{false};
        std::string reason;
    };

    /// Optional trajectory of a consumed cloud through the candidate and commit stages (D98).
    struct RegistrationTrace {
        std::int64_t cloud_stamp_ns{0};
        std::uint64_t replay_epoch{0};
        std::uint64_t relocalization_epoch{0};
        std::uint64_t odometry_epoch{0};
        std::uint64_t external_epoch{0};
        std::optional<Eigen::Isometry3d> guess;
        std::optional<Eigen::Isometry3d> raw;
        std::optional<Eigen::Isometry3d> projection_reference;
        std::optional<Eigen::Isometry3d> projected;
        std::optional<Eigen::Isometry3d> filtered;
        std::optional<Eigen::Isometry3d> committed;
        std::array<double, diesel::localization_map::kDofCount> spectrum{};
        Eigen::Vector3d planar_constraint_fractions{Eigen::Vector3d::Zero()};
        Eigen::Vector3d unapplied_planar_innovation{Eigen::Vector3d::Zero()};
        bool projection_limited{false};
        std::array<double, diesel::localization_map::kDofCount> vehicle_spectrum{};
        std::array<double, diesel::localization_map::kDofCount> spatial_sigma_m{};
        std::array<std::size_t, diesel::localization_map::kDofCount> supporting_regions{};
        double spatial_residual_noise_m{0.0};
        double vehicle_planar_fraction{0.0};
        std::optional<Eigen::Isometry3d> vehicle_projected;
        std::array<bool, diesel::localization_map::kDofCount> spatially_verified{};
        std::int64_t verification_history_ns{0};
        std::int64_t weak_exhausted_ns{0};
        std::int64_t recovery_history_ns{0};
        std::int64_t verification_anchor_ns{0};
        Eigen::Matrix3d weak_projector_odom{Eigen::Matrix3d::Zero()};
        double minimum_planar_fraction{0.0};
        std::string constraint{"unassessed"};
        std::string reason;
        std::string seed_assurance;
        double align_ms{0.0};
        std::size_t source_points{0};
        std::size_t target_points{0};
        CloudProfile source_profile;
        std::uint64_t paired_clouds{0};
        std::uint64_t replaced_paired_clouds{0};
        std::uint64_t expired_unpaired_clouds{0};
        std::int64_t dispatch_steady_ns{0};
        std::int64_t cloud_received_steady_ns{0};
        std::int64_t cloud_paired_steady_ns{0};
        double geometry_ms{0.0};
        bool burst_dispatch{false};
        bool burst_after_weak_geometry{false};
        std::size_t refined_target_points{0};
        int coarse_weak_dofs{-1};
        int refined_weak_dofs{-1};
        double refined_target_ms{0.0};
        bool refined_map_used{false};
        int weak_dofs{0};
        std::int64_t independent_stamp_ns{0};
        std::int64_t correction_stamp_ns{0};
        bool trust_refreshed{false};
        Eigen::Vector2d odometry_conflict_axis{Eigen::Vector2d::Zero()};
        std::int64_t odometry_conflict_boundary_ns{0};
        double odometry_conflict_extrapolation_m{0.0};
        diesel::localization::PoseMotion short_motion;
        diesel::localization::PoseMotion long_motion;
        diesel::localization::PoseMotion speed_change;
        diesel::localization::PoseMotion weak_motion;
        double weak_motion_sec{0.0};
        diesel::localization::PoseMotion weak_directional_motion;
        double weak_directional_motion_sec{0.0};
        diesel::localization::PoseMotion weak_net_motion;
    };

    /// 只汇总已经执行的配准尝试，所有字段使用相同分母 samples。
    struct ProfileTotals {
        CloudProfile cloud;
        std::uint64_t align_source{0};
        std::uint64_t align_target{0};
        double align_ms{0.0};
        std::size_t samples{0};
        std::int64_t window_start_steady_ns{0};
    };

    /// 运行期计数和校正快照（decision.md D29/D73）。只服务于测试与现场排障，不参与任何控制逻辑。
    /// 读的时候持锁，所以拿到的是同一时刻的一致快照。
    struct Diagnostics {
        /// 里程计回调进入次数（含随后被校验丢弃的帧）。
        std::uint64_t odom_received{0};
        /// 完成状态更新的里程计帧数；与上一项之差即被丢弃的帧数。
        std::uint64_t odom_processed{0};
        /// 处理时消息年龄峰值（秒），包含上游时基差，仅用于历史统计。
        double max_odom_lag_sec{0.0};
        /// 最近回调到达、有效处理完成的单调时钟戳，以及有效量测与处理的节点时钟戳。
        std::int64_t last_odom_arrival_steady_ns{0};
        std::int64_t last_odom_processed_steady_ns{0};
        std::int64_t last_odom_measurement_ns{0};
        std::int64_t last_odom_processed_ros_ns{0};
        double last_odom_processing_delay_sec{0.0};
        double recent_odom_backlog_sec{0.0};
        /// 最近接纳进入点云缓存的量测戳和有效点云接收时刻。
        std::int64_t last_cloud_measurement_ns{0};
        std::int64_t last_cloud_received_ros_ns{0};
        /// C2：有效云的回调进入、处理完成，以及输出发布时刻分别记录。
        std::int64_t last_cloud_arrival_steady_ns{0};
        std::int64_t last_cloud_processed_steady_ns{0};
        std::int64_t last_state_published_ros_ns{0};
        std::int64_t last_state_published_steady_ns{0};
        std::int64_t last_state_pose_measurement_ns{0};
        std::int64_t last_tf_published_ros_ns{0};
        std::int64_t last_tf_published_steady_ns{0};
        std::int64_t last_tf_measurement_ns{0};
        /// 显式 ROS 回放时钟切段代际、观察到的起点及拒绝戳计数。
        std::uint64_t replay_epoch{0};
        std::int64_t replay_epoch_start_ns{0};
        std::uint64_t replay_rejected_stamps{0};
        /// F3 前跳归因保留上一量测的诊断戳；该戳不属于可配对的新段历史。
        std::int64_t replay_current_odom_measurement_ns{0};
        std::int64_t replay_previous_odom_measurement_ns{0};
        /// External pose timestamps for the current replay epoch and the previous forward jump.
        std::int64_t replay_current_external_measurement_ns{0};
        std::int64_t replay_previous_external_measurement_ns{0};
        /// 进入后端配准的独立云帧数，同一帧的细图候选仍记一次。
        std::uint64_t align_runs{0};
        /// Consumption funnel before alignment. Paired observations share one latest slot.
        std::uint64_t paired_clouds{0};
        std::uint64_t replaced_paired_clouds{0};
        std::uint64_t expired_unpaired_clouds{0};
        std::uint64_t burst_align_runs{0};
        /// 单次配准耗时峰值（毫秒，steady_clock）。
        double max_align_ms{0.0};
        /// profile_enabled 时最近一次实际配准统计及尚未输出的窗口。
        std::optional<AlignmentProfile> last_profile;
        ProfileTotals profile_window;
        /// 成功广播 `map -> odom` 的次数。
        std::uint64_t tf_published{0};
        /// 先验地图里被跳过的 ascii 行数（字段数不足或 x/y/z 非有限）。非 0 时装载期已告警，
        /// 这里再暴露一个可断言的出口：审计 L18 要证明「丢点」不再只是日志里的一句话。
        std::size_t skipped_pcd_lines{0};
        CorrectionMetadata accepted_correction;
        std::int64_t correction_accepted_ros_ns{0};
        bool last_registration_accepted{false};
        std::optional<RegistrationDiagnostic> registration_attempt;
        std::optional<RegistrationTrace> registration_trace;
        std::int64_t independent_correction_stamp_ns{0};
        bool odometry_motion_disagrees{false};
        std::int64_t odometry_conflict_boundary_ns{0};
        std::string relocalization_seed_assurance;
        std::string odometry_continuity_reason;
        std::string output_reason;
        /// 初始化的现行等待原因、首次实际故障及状态机预热进度（D79）。
        std::string initialization_current_reason;
        std::string initialization_first_failure;
        /// 最近一次启动或重定位预热的量测资格诊断，进入 OK 或初始化 LOST 后保留。
        std::string initialization_registration_detail;
        int initialization_good_frames{0};
        int initialization_required_frames{0};
        /// 当前独立输入路的 TF 故障；空表示该路没有待恢复的查询失败（D80）。
        std::string cloud_tf_error;
        std::string odometry_tf_error;
    };
    Diagnostics diagnostics();

  private:
    void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud);
    void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr odometry);
    void on_external_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose);
    void on_state_timer();
    void on_tf_timer();
    void on_align_timer();
    bool odometry_at_locked(std::int64_t stamp_ns, Eigen::Isometry3d* pose) const;
    void match_pending_clouds_locked(std::chrono::steady_clock::time_point now);
    /// D76：在状态锁内基于最新有效里程计及独立到达/处理证据判活。
    void update_lidar_health_locked(
        const diesel::localization::RegistrationSample& sample, std::int64_t now_ns,
        const char* invalid_reason = "registration rejected",
        std::optional<diesel::localization::RegistrationQuality>* assessed_quality = nullptr);
    /// 只在启动期保存首次实际失效，之后不因诊断细化而覆盖。
    void record_initialization_failure_locked(const std::string& reason);
    void update_initialization_diagnostics_locked(const std::string& prerequisite_reason);
    double recent_odom_backlog_locked(std::int64_t steady_now_ns) const;
    void match_external_correction_locked(std::int64_t now_ns);
    /// 在状态锁内等待并锚定人工初值的请求时刻（D78）。
    void match_relocalization_locked();
    void on_obstacle_timer();
    void
    on_relocalize(const std::shared_ptr<diesel_localization_ros::srv::Relocalize::Request> request,
                  std::shared_ptr<diesel_localization_ros::srv::Relocalize::Response> response);

    void load_map();
    void publish_state();
    void publish_tf();
    struct OutputDecision {
        diesel::localization::HealthState state;
        diesel::localization::PoseSource source;
        bool pose_valid{false};
        bool publish_tf{false};
        std::int64_t pose_stamp_ns{0};
        std::int64_t correction_stamp_ns{0};
        std::string reason;
        Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
        Eigen::Vector2d uncertain_odometry_axis{Eigen::Vector2d::Zero()};
    };
    /// One read-only decision for state, the map correction TF and its measurement timestamp.
    OutputDecision output_decision_locked(std::int64_t now_ns) const;
    diesel::localization::PoseSource select_source_locked(std::int64_t now_ns) const;
    void record_registration_attempt_locked(const diesel::localization::RegistrationSample& sample,
                                            std::size_t target_points,
                                            const diesel::localization::PoseMotion& innovation,
                                            bool observability_assessed, const char* reason);
    void reject_registration_locked(const char* reason);
    void record_registration_trace_locked(RegistrationTrace trace, const char* reason);
    bool map_supports_seed(const Eigen::Isometry3d& pose) const;
    void start_lidar_warmup_locked();

    // 参数
    std::string map_manifest_;
    /// 实际加载的兵种 YAML 绝对路径与 SHA-256；由 launch 注入，默认空表示未提供溯源。
    std::string config_source_;
    std::string map_frame_{"map"};
    std::string odom_frame_{"odom"};
    std::string odom_parent_alias_;
    std::string base_frame_{"base_footprint"};
    double voxel_leaf_m_{0.1};
    double map_voxel_leaf_m_{0.25};
    double map_warmup_voxel_leaf_m_{0.0};
    double residual_threshold_m_{0.3};
    double cluster_tolerance_m_{0.3};
    bool verify_map_hashes_{true};
    std::string pose_source_param_{"auto"};
    /// 视场裁切（decision.md D23）。默认 360x180 = 不裁切，行为与改造前一致。
    double fov_horizontal_deg_{360.0};
    double fov_vertical_deg_{180.0};
    double fov_center_yaw_deg_{0.0};
    /// 归一化特征值阈值，兼作可观测性总开关：<= 0 表示不启用（默认）。
    double observability_ratio_threshold_{0.0};
    /// 配准对应距离上限，用于构建目标侧近邻索引与可观测性分析。
    double max_correspondence_distance_m_{0.5};
    diesel::localization::OdometryMotionConfig odometry_motion_config_;
    double odometry_motion_window_sec_{0.0};
    diesel::localization::PoseMotion odometry_max_acceleration_;
    diesel::localization::PoseMotion weak_geometry_motion_limit_;
    double weak_geometry_time_limit_sec_{0.0};
    double planar_observability_min_fraction_{0.0};
    bool registration_trace_enabled_{false};
    double max_extrapolation_sec_{0.0};
    diesel::localization::PoseMotion max_registration_innovation_;

    /// 统计随待配对帧传递，窗口和最近一次统计由 mutex_ 保护（D88）。
    bool profile_enabled_{false};
    ProfileTotals profile_;
    std::optional<AlignmentProfile> last_profile_;
    void maybe_flush_profile_locked(std::int64_t now_steady_ns);
    /// 把「地图不可用」写成一条显式事实：记下原因并把健康状态压进 `LOST`。
    /// 只被 `load_map()` 的失败分支调用（decision.md D36）。
    void mark_map_unavailable(const std::string& reason);
    /// 独立输入 TF 缓冲过滤本节点输出的地图校正边（D74），仍由专用线程接收。
    void on_input_tf(const tf2_msgs::msg::TFMessage::ConstSharedPtr& message, bool is_static);
    bool lookup_input_transform(const std::string& target_frame, const std::string& source_frame,
                                const rclcpp::Time& time, std::chrono::milliseconds timeout,
                                Eigen::Isometry3d* target_from_source, std::string* error);
    /// 查 `base_frame_ → child_frame` 的外参（decision.md D37/D74）。点云与里程计共用这一套：
    /// 拿不到就返回 false，调用方负责丢帧——绝不返回单位阵把「不知道」装成「一致」。
    /// @param time 输入量测时刻；静态外参可在任意有效量测时刻查询。
    /// @param timeout 等待上限：点云用 100 ms 容忍 TF 晚到；里程计 200 Hz，用 0（不阻塞）。
    bool lookup_base_from(const std::string& child_frame, const rclcpp::Time& time,
                          std::chrono::milliseconds timeout, Eigen::Isometry3d* base_from_child,
                          std::string& route_error, std::uint64_t replay_epoch);
    /// TF 查询失败时在状态锁内记录该路故障并中断在途/待配准帧（D80）。
    void record_tf_failure(std::string& route_error, const std::string& error,
                           std::int64_t query_stamp_ns, std::uint64_t replay_epoch);
    /// 合并尚未恢复的两路故障，调用方须持有 mutex_。
    std::string tf_failure_reason_locked() const;
    /// 雷达路径在仲裁时可用，要求后端就绪、未失锁且 `lidar_timeout_sec` 内有云。
    /// 调用方须持有 `mutex_`。
    bool lidar_available_locked(std::int64_t now_ns) const;
    /// 外部位姿量测戳在节点时钟的当前有效窗口内（decision.md D69）。
    bool external_stamp_is_fresh(std::int64_t stamp_ns, std::int64_t now_ns) const;
    /// 外部位姿校正过期时结束当前预热或保持已建立的失锁。调用方须持有 `mutex_`。
    void expire_external_pose_locked(std::int64_t now_ns);

    rclcpp::Publisher<diesel_localization_ros::msg::LocalizationState>::SharedPtr state_pub_;
    rclcpp::Publisher<diesel_localization_ros::msg::MapMeta>::SharedPtr map_meta_pub_;
    rclcpp::Publisher<diesel_localization_ros::msg::DynamicObstacleArray>::SharedPtr obstacle_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
        external_pose_sub_;
    rclcpp::Service<diesel_localization_ros::srv::Relocalize>::SharedPtr relocalize_srv_;

    /// 回调组按「谁阻塞谁」划分（decision.md D30）：配准与聚类的耗时可到百毫秒级，
    /// 它们必须和里程计、发布这类毫秒级、对时序敏感的回调分在不同组里，
    /// 否则 executor 再多线程也只能排队跑，里程计会被配准饿死。
    /// 组间并行只解决「互不阻塞」，共享状态仍由 `mutex_` 唯一仲裁。
    rclcpp::CallbackGroup::SharedPtr odom_group_;
    rclcpp::CallbackGroup::SharedPtr cloud_group_;
    rclcpp::CallbackGroup::SharedPtr align_group_;
    rclcpp::CallbackGroup::SharedPtr obstacle_group_;
    rclcpp::CallbackGroup::SharedPtr publish_group_;
    rclcpp::CallbackGroup::SharedPtr service_group_;

    rclcpp::TimerBase::SharedPtr state_timer_;
    rclcpp::TimerBase::SharedPtr tf_timer_;
    rclcpp::TimerBase::SharedPtr align_timer_;
    std::chrono::duration<double> normal_align_period_{0.0};
    std::chrono::duration<double> burst_align_period_{0.0};
    std::chrono::steady_clock::time_point last_alignment_dispatch_{};
    rclcpp::TimerBase::SharedPtr obstacle_timer_;

    tf2_ros::Buffer tf_buffer_;
    rclcpp::CallbackGroup::SharedPtr input_tf_group_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr input_tf_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr input_tf_static_sub_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> input_tf_executor_;
    std::atomic<bool> input_tf_stop_{false};
    std::thread input_tf_thread_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    diesel::localization_map::PriorMap map_;
    Eigen::AlignedBox2d map_seed_bounds_;
    bool has_map_{false};
    /// 地图不可用的原因（空 = 地图正常）。非空时健康状态被锁在 `LOST`，
    /// `map → odom` 一帧都不发：没有地图就没有配准，任何位姿都是无源的（decision.md D36）。
    std::string map_error_;
    /// 启动时确定的雷达后端故障；合法地图仍可用于外部位姿。
    std::string lidar_backend_error_;
    /// 两路失败只由同路有效输入清除；记录、配准提交及发布共享 mutex_（D80）。
    std::string cloud_tf_error_;
    std::int64_t cloud_tf_failure_stamp_ns_{0};
    std::string odometry_tf_error_;
    std::uint64_t tf_fault_epoch_{0};
    /// 目标侧近邻索引与法向缓存，随地图生命周期只建一次（decision.md D25）。
    /// 两者都持有 `map_.cloud` 的引用，必须在 `map_` 之后声明、在 relocad 时整体重建。
    std::shared_ptr<diesel::localization_map::PointCloudIndex> map_index_;
    std::shared_ptr<diesel::localization_map::NormalCache> map_normals_;
    /// Finer data derived from the same map, with one cached target around the observed footprint.
    /// After loading the map, only the alignment callback may access this cache.
    struct WarmupMap {
        diesel::localization_map::PointCloud fine_points;
        diesel::localization_map::PointCloud target;
        Eigen::AlignedBox2d bounds;
        std::unique_ptr<diesel::localization_map::PointCloudIndex> index;
        std::unique_ptr<diesel::localization_map::NormalCache> normals;
        std::unique_ptr<diesel::localization_map::Aligner> aligner;
    };
    WarmupMap warmup_map_;
    bool prepare_warmup_target(const diesel::localization_map::PointCloud& source,
                               const Eigen::Isometry3d& guess);
    /// 配准后端由工厂按编译期开关构造（decision.md D21），节点不关心具体实现。
    std::unique_ptr<diesel::localization_map::Aligner> aligner_;
    diesel::localization_map::ResidualClusterer clusterer_;
    diesel::localization::HealthMonitor health_;
    /// 融合层滤波（decision.md D24）。默认关闭，关闭时位姿更新与改造前完全一致。
    diesel::localization::PoseEkfConfig filter_config_;
    diesel::localization::PoseEkf pose_filter_;
    diesel::localization::HealthConfig health_config_;
    diesel::localization::PoseSourcePolicy policy_{diesel::localization::PoseSourcePolicy::kAuto};

    /// C2：ROS 时钟回调只发原子通知，状态锁下观察并隔离回放代际，避免时钟锁反向等待。
    std::int64_t synchronize_clock_locked();
    void reset_replay_epoch_locked(std::int64_t now_ns, bool forward_jump);
    bool replay_stamp_allowed_locked(std::int64_t stamp_ns, std::int64_t now_ns);
    std::atomic<std::uint64_t> clock_jump_notifications_{0};
    std::atomic<bool> clock_jump_forward_{false};
    rclcpp::JumpHandler::SharedPtr clock_jump_handler_;
    std::uint64_t observed_clock_notifications_{0};
    bool using_sim_time_{false};
    bool clock_source_active_{false};
    bool clock_has_seen_positive_time_{false};
    bool replay_epoch_waiting_clock_{false};
    std::uint64_t replay_epoch_{0};
    std::int64_t replay_epoch_start_ns_{0};
    std::uint64_t replay_rejected_stamps_{0};
    std::int64_t replay_previous_odom_measurement_ns_{0};
    std::int64_t replay_previous_external_measurement_ns_{0};
    bool replay_waiting_for_external_after_forward_jump_{false};

    std::mutex mutex_;
    std::shared_ptr<const diesel::localization_map::PointCloud> latest_cloud_;
    std::int64_t latest_cloud_stamp_ns_{0};
    CloudProfile latest_cloud_profile_;
    /// 最近一帧点云的节点接收时刻（ns）。用于判定激光断流，避免依赖消息时间戳。
    std::int64_t last_cloud_rx_ns_{0};
    std::int64_t last_cloud_arrival_steady_ns_{0};
    std::int64_t last_cloud_processed_steady_ns_{0};
    std::int64_t last_state_published_ros_ns_{0};
    std::int64_t last_state_published_steady_ns_{0};
    std::int64_t last_state_pose_measurement_ns_{0};
    std::string last_output_reason_;
    std::int64_t last_tf_published_ros_ns_{0};
    std::int64_t last_tf_published_steady_ns_{0};
    std::int64_t last_tf_measurement_ns_{0};
    struct PendingCloud {
        std::shared_ptr<const diesel::localization_map::PointCloud> points;
        std::int64_t stamp_ns;
        std::chrono::steady_clock::time_point received_at;
        CloudProfile profile;
        std::uint64_t external_epoch_at_receipt{0};
    };
    struct MatchedCloud {
        PendingCloud cloud;
        Eigen::Isometry3d odom_to_base;
        bool overtaken_during_pairing{false};
        std::int64_t paired_steady_ns{0};
    };
    void store_matched_cloud_locked(MatchedCloud cloud);
    void queue_cloud_locked(PendingCloud pending);
    std::deque<PendingCloud> pending_clouds_;
    std::optional<MatchedCloud> matched_cloud_;
    std::uint64_t paired_clouds_{0};
    std::uint64_t replaced_paired_clouds_{0};
    std::uint64_t expired_unpaired_clouds_{0};
    std::uint64_t burst_align_runs_{0};
    /// Accepted external measurements invalidate in-flight LiDAR commits.
    std::uint64_t external_correction_epoch_{0};
    /// One source handover is a single geometry generation across external measurements.
    std::uint64_t external_source_epoch_{0};
    std::map<std::int64_t, Eigen::Isometry3d> odom_history_;
    struct OdometryMotionSample {
        std::int64_t stamp_ns;
        Eigen::Isometry3d pose;
        diesel::localization::PoseMotion accumulated;
    };
    std::deque<OdometryMotionSample> odometry_motion_window_;
    diesel::localization::PoseMotion short_odometry_motion_;
    diesel::localization::PoseMotion long_odometry_motion_;
    diesel::localization::PoseMotion odometry_speed_change_;
    std::uint64_t odometry_continuity_epoch_{0};
    /// Exclusive lower bound for interpolation in the current continuous segment.
    std::int64_t odometry_segment_floor_ns_{0};
    std::string odometry_continuity_reason_;
    void assess_odometry_continuity_locked(std::int64_t stamp_ns, const Eigen::Isometry3d& pose,
                                           std::int64_t now_ns);
    void break_odometry_continuity_locked(std::int64_t stamp_ns, std::int64_t now_ns,
                                          const char* reason, bool first_sample_usable);
    double odometry_history_window_sec() const;
    bool odometry_stamp_usable_locked(std::int64_t stamp_ns) const;
    void record_odometry_processing_locked(std::int64_t stamp_ns, std::int64_t arrival_ns,
                                           std::int64_t now_ns);
    bool cloud_stamp_usable_locked(std::int64_t stamp_ns) const;
    struct PlanarTrust {
        struct MotionAgreement {
            struct Chord {
                std::int64_t stamp_ns;
                Eigen::Vector2d map_xy;
                Eigen::Vector2d odom_xy;
                double map_from_odom_yaw;
                double residual_noise_m;
                Eigen::Vector2d previous_residual;
                double previous_limit_m;
            };
            std::optional<Chord> chord;
            /// Both directions are vectors in the fixed odometry XY plane.
            Eigen::Vector2d previous_opposition{Eigen::Vector2d::Zero()};
            Eigen::Vector2d conflict_axis{Eigen::Vector2d::Zero()};
            std::int64_t opposing_stamp_ns{0};
            std::int64_t agreeing_stamp_ns{0};
            std::int64_t extrapolation_boundary_ns{0};
        };
        struct Constraint {
            std::int64_t stamp_ns;
            Eigen::Matrix3d observed;
        };
        std::optional<Constraint> previous_constraint;
        /// Motion and evidence are expressed on the fixed odometry XY and heading axes.
        Eigen::Matrix3d weak{Eigen::Matrix3d::Zero()};
        Eigen::Matrix3d translation_exposure{Eigen::Matrix3d::Zero()};
        Eigen::Matrix3d rotation_exposure{Eigen::Matrix3d::Zero()};
        Eigen::Matrix3d time_exposure{Eigen::Matrix3d::Zero()};
        Eigen::Vector3d weak_noise_residue{Eigen::Vector3d::Zero()};
        Eigen::Vector3d net_weak_motion{Eigen::Vector3d::Zero()};
        diesel::localization::PoseMotion directional_motion;
        double directional_motion_sec{0.0};
        Eigen::Isometry3d checkpoint{Eigen::Isometry3d::Identity()};
        std::int64_t checkpoint_ns{0};
        std::int64_t last_motion_ns{0};
        std::int64_t last_weak_observation_ns{0};
        double map_from_odom_heading{0.0};
        bool weak_geometry{false};
        bool budget_exhausted{false};
        MotionAgreement agreement;
        struct DriftSample {
            std::int64_t stamp_ns;
            Eigen::Vector2d map_xy;
            Eigen::Vector2d odom_xy;
            double map_from_odom_yaw;
            double noise_m;
        };
        // D105: four committed observations give three disjoint motion intervals.
        std::deque<DriftSample> drift_samples;
        Eigen::Vector2d drift_rate_map_mps{Eigen::Vector2d::Zero()};
        void clear_drift() {
            drift_samples.clear();
            drift_rate_map_mps.setZero();
        }
    };
    PlanarTrust planar_trust_;
    void update_drift_locked(const Eigen::Isometry3d& registered,
                             const Eigen::Isometry3d& odometry, std::int64_t stamp_ns,
                             double noise_m, bool qualified);
    struct SpatialVerification {
        std::array<std::uint64_t, 5> generation;
        std::int64_t stamp_ns{0};
        Eigen::Isometry3d map_to_base{Eigen::Isometry3d::Identity()};
        Eigen::Isometry3d map_to_odom{Eigen::Isometry3d::Identity()};
        Eigen::Matrix<double, 6, 6> observed{Eigen::Matrix<double, 6, 6>::Zero()};
        bool can_support_recovery{false};
        bool has_planar_support{false};
    };
    std::optional<SpatialVerification> spatial_verification_;
    std::optional<SpatialVerification> recovery_spatial_verification_;
    std::int64_t weak_exhausted_ns_{0};
    std::int64_t recovery_qualified_ns_{0};
    SpatialVerification
    verify_spatial_modes_locked(diesel::localization_map::ObservabilityReport& geometry,
                                const Eigen::Isometry3d& raw, const Eigen::Isometry3d& odometry,
                                std::int64_t stamp_ns, bool recovering,
                                RegistrationTrace& trace) const;
    void clear_recovery_evidence_locked();
    void mark_weak_geometry_exhausted_locked(std::int64_t stamp_ns);
    void advance_weak_motion_locked(std::int64_t stamp_ns, const Eigen::Isometry3d& odometry);
    void update_planar_exposure_locked();
    diesel::localization::PoseMotion net_weak_motion_locked() const;
    bool weak_motion_exhausted_locked() const;
    void assess_planar_odometry_agreement_locked(const Eigen::Isometry3d& registered,
                                                const Eigen::Isometry3d& odometry,
                                                std::int64_t stamp_ns, bool qualified,
                                                double residual_noise_m);
    void check_conflicted_extrapolation_locked(const Eigen::Isometry3d& odometry,
                                               std::int64_t stamp_ns);
    double conflicted_extrapolation_locked(const Eigen::Isometry3d& odometry) const;
    bool has_consecutive_geometry_locked(std::int64_t stamp_ns, bool sufficient,
                                         std::int64_t& previous_stamp_ns) const;
    bool update_planar_trust_locked(const diesel::localization_map::PlanarObservability& geometry,
                                    const Eigen::Isometry3d& odometry, std::int64_t stamp_ns,
                                    double map_heading, bool usable_evidence,
                                    bool qualifies_independent);
    std::int64_t last_consumed_cloud_stamp_ns_{0};
    std::int64_t expired_unpaired_cloud_stamp_ns_{0};
    Eigen::Isometry3d odom_to_base_{Eigen::Isometry3d::Identity()};
    std::int64_t last_odom_ns_{0};
    bool has_odom_{false};
    Eigen::Isometry3d map_to_base_{Eigen::Isometry3d::Identity()};
    /// Seed/current warmup estimate. Neither publishing callback reads it as a correction.
    Eigen::Isometry3d alignment_seed_{Eigen::Isometry3d::Identity()};
    /// 最近接纳的外部量测戳，用于新鲜度和严格递增检查（decision.md D69）。
    std::int64_t last_external_ns_{0};
    /// 当前校正来自外部位姿，且其过期尚未计入健康状态。
    bool has_current_external_correction_{false};
    /// While positive, only consumption of a subsequent matched cloud can start LiDAR warmup.
    std::int64_t lidar_return_floor_ns_{0};
    /// Weak-budget handover waits for independent geometry before restarting LiDAR warmup.
    bool external_return_requires_geometry_{false};
    bool established_lidar_at_weak_handover_{false};
    /// Established LiDAR loss survives independent external handover until a new generation.
    std::string lidar_loss_before_external_;
    diesel::localization::HealthStatus health_status_;
    std::string initialization_first_failure_;
    std::string initialization_current_reason_;
    std::string initialization_measurement_wait_;
    std::string initialization_registration_detail_;
    struct TrustedCorrection {
        CorrectionMetadata metadata;
        Eigen::Isometry3d map_to_base{Eigen::Isometry3d::Identity()};
        Eigen::Isometry3d map_to_odom{Eigen::Isometry3d::Identity()};
        std::optional<Eigen::Isometry3d> odom_to_base;
        std::int64_t accepted_ns{0};
        std::uint64_t replay_epoch{0};
        std::uint64_t relocalization_epoch{0};
        std::uint64_t odometry_epoch{0};
        std::int64_t independent_stamp_ns{0};
        std::optional<Eigen::Isometry3d> independent_map_to_odom;
    };
    /// Rejected or unfinished work cannot modify the last trusted measurement snapshot.
    TrustedCorrection trusted_correction_;
    std::optional<RegistrationDiagnostic> registration_attempt_;
    std::optional<RegistrationTrace> registration_trace_;
    unsigned consecutive_registration_rejections_{0};
    std::string registration_rejection_reason_;
    /// 最近的配准是否真正提交校正。拒绝时仍按 D72 发布未知协方差。
    bool last_registration_accepted_{false};
    /// `filter_unobservable_noise_scale` 的原值。不可观方向的方差倍数与融合层共用同一个旋钮。
    double unobservable_noise_scale_{1.0};
    struct PendingRelocalization {
        Eigen::Isometry3d map_to_base_at_request;
        Eigen::Isometry3d map_to_odom_at_request{Eigen::Isometry3d::Identity()};
        bool anchored{false};
    };
    /// 均由 mutex_ 保护；请求戳是节点时钟，与量测戳须具有共同时间基准。
    std::optional<PendingRelocalization> pending_relocalization_;
    std::int64_t last_relocalize_request_ns_{0};
    std::uint64_t relocalization_epoch_{0};
    std::optional<Eigen::Isometry3d> first_warmup_correction_;
    std::string relocalization_seed_assurance_;

    /// Diagnostics 的计数成员。`odom_received_` 用原子量：它要在持有 `mutex_` 之前累加，
    /// 否则「进入次数」就等价于「处理次数」，区分不出排队与丢弃。其余计数都在 `mutex_` 内更新。
    std::atomic<std::uint64_t> odom_received_{0};
    std::atomic<std::int64_t> last_odom_arrival_steady_ns_{0};
    std::atomic<std::int64_t> odom_pending_steady_ns_{0};
    std::uint64_t odom_processed_{0};
    std::int64_t last_odom_processed_steady_ns_{0};
    std::int64_t last_odom_processed_ros_ns_{0};
    double last_odom_processing_delay_sec_{0.0};
    double max_odom_lag_sec_{0.0};
    std::uint64_t align_runs_{0};
    double max_align_ms_{0.0};
    std::uint64_t tf_published_{0};
    /// 先验地图里被跳过的行数（只在 `load_map()` 写一次，`mutex_` 内）。
    std::size_t skipped_pcd_lines_{0};
};

} // namespace diesel::localization_ros

#endif // DIESEL_LOCALIZATION_ROS_LOCALIZATION_NODE_HPP_
