// Copyright 2026 ZQU-Foray
//
// 定位健康状态机。安全关键：任何失效都必须显式进入 DEGRADED/LOST，
// 不允许下游静默消费“看起来还在更新”的位姿。

#ifndef DIESEL_LOCALIZATION_HEALTH_HPP_
#define DIESEL_LOCALIZATION_HEALTH_HPP_

#include "diesel/localization/pose.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace diesel::localization {

/// 健康判定阈值。所有距离单位为米，时间单位为秒。
/// 初值来自 2027 赛季 12 m x 8 m 场地 + MID360 的调试经验，
/// 赛前必须用录包标定后写入 bringup 配置（见 decision.md D3/D9）。
struct HealthConfig {
    /// 进入 OK 的平均残差上限。
    /// 不能低于先验地图自身的离散度：地图按 0.25 m 体素降采样后，
    /// 即使配准完全收敛，最近邻残差也有约 0.10 m（仿真实测 0.1015–0.1026 m）。
    /// 旧默认值 0.10 恰好在基线之下，会把完美配准判成不合格（decision.md D22）。
    double ok_mean_residual_m{0.15};
    /// DEGRADED 可接受的平均残差上限；超过即视为不可用。
    double degraded_mean_residual_m{0.30};
    /// 进入 OK 的内点率下限。
    double ok_inlier_ratio{0.55};
    /// DEGRADED 的内点率下限。
    double degraded_inlier_ratio{0.35};
    /// 自最近有效配准接纳时刻起无新接纳达到该时长进入 LOST（D82）。
    double lost_timeout_sec{1.0};
    /// 里程计断流超过该时长直接进入 LOST。
    double odom_timeout_sec{0.5};
    /// 点云断流超过该时长即视为无有效配准（由节点喂入不可用样本）。
    /// 取 0.2 s = README「点云断流 ≤ 200 ms 进 DEGRADED」的验收上限，
    /// 同时高于 MID360 的 10 Hz 帧间隔（100 ms），避免正常周期抖动误判。
    double lidar_timeout_sec{0.2};
    /// 从 INITIALIZING 进入 OK 所需的连续好帧数。
    int warmup_frames{3};
    /// 从 DEGRADED 恢复 OK 所需的连续好帧数。
    int recover_frames{3};
    /// 单帧残差/内点率越界后进入 DEGRADED 的保持时间（用于抑制抖动）。
    double degraded_hold_sec{0.0};
    /// 单帧源点数下限。低于它时即使残差与内点率都合格，也不足以约束 6 个自由度
    /// （decision.md D23）。0 表示不设下限，即保持改造前行为。
    std::size_t min_source_points{0};
    /// 允许的不可观自由度上限（0..6）。超过即降级。默认 6 表示不启用该项。
    int max_unobservable_dofs{6};
};

/// 对外发布的状态快照。
struct HealthStatus {
    HealthState state{HealthState::kInitializing};
    /// 0..1，越大越可信；LOST/INITIALIZING 为 0。
    double confidence{0.0};
    /// 距最近一次有效配准的秒数；从未有效时为 +inf。
    double age_sec{0.0};
    /// 当前状态已持续的秒数。
    double state_age_sec{0.0};
    /// 人类可读原因，写入日志与诊断。
    std::string reason;
};

/// 已通过量测接纳检查的样本用于健康判定的质量结果。
struct RegistrationQuality {
    bool residual_ok{true};
    bool inlier_ok{true};
    bool points_ok{true};
    bool observable_ok{true};
    bool degraded_ok{true};

    /// 是否满足预热所需的残差、内点率、点数及可观性条件。
    bool good() const { return residual_ok && inlier_ok && points_ok && observable_ok; }
};

/// Distances between two poses or accumulated over a continuous odometry window.
struct PoseMotion {
    double translation_m{0.0};
    double rotation_rad{0.0};
};

/// Motion envelope independent of registration correspondence distance and quality.
struct OdometryMotionConfig {
    double max_linear_speed_mps{0.0};
    double max_angular_speed_radps{0.0};
    double translation_slack_m{0.0};
    double rotation_slack_rad{0.0};
};

/// Euclidean translation and shortest rotation on SO(3), without Euler-angle wrap ambiguity.
PoseMotion pose_motion(const Eigen::Isometry3d& from, const Eigen::Isometry3d& to);

/// Test motion against a speed-times-duration envelope and one measurement slack budget.
bool within_motion_bounds(const PoseMotion& motion, double elapsed_sec,
                          const OdometryMotionConfig& config);

/// 由里程计接收端独立提供的时序证据（秒，D76）。缺值表示未观测到该项证据。
struct OdometryTiming {
    /// 单调时钟上的最近一次回调到达年龄；+inf 表示已观测但从未进入回调。
    std::optional<double> arrival_age_sec;
    /// 自最近有效处理以来，节点时钟经过时长减单调时钟经过时长。
    std::optional<double> clock_elapsed_delta_sec;
};

/// 有状态健康监视器。非线程安全，由节点在互斥区内调用。
class HealthMonitor {
  public:
    explicit HealthMonitor(HealthConfig config = {});

    /// 输入最近一帧配准结果、当前时间与最近一次里程计时间。
    /// `last_odom_ns == 0` 表示尚无有效里程计量测。消息戳只用于量测新鲜度判定。
    /// `odom_backlog_sec` 是近期独立观察到的处理延迟，不能传入消息年龄或历史峰值。
    /// 缺少回调到达证据时只报告量测过期，不推断未收到样本（D76）。
    HealthStatus update(const RegistrationSample& sample, Timestamp now_ns, Timestamp last_odom_ns,
                        double odom_backlog_sec = 0.0, const OdometryTiming& timing = {},
                        const char* invalid_reason = "registration rejected");

    /// 同 update，`assessed_quality` 可选，记录此次更新实际使用的质量判据。未判定时为空。
    HealthStatus update_with_quality(const RegistrationSample& sample, Timestamp now_ns,
                                     Timestamp last_odom_ns, double odom_backlog_sec,
                                     const OdometryTiming& timing, const char* invalid_reason,
                                     std::optional<RegistrationQuality>* assessed_quality);

    /// 用与 update 相同的量测年龄判据检查里程计，包括超容差的未来戳。
    bool odometry_stale(Timestamp now_ns, Timestamp last_odom_ns) const;

    /// 已建立健康的雷达路径无有效量测接纳时限；外部量测过期另按 D69。
    bool registration_timed_out(Timestamp now_ns) const;

    /// 启动期缺少量测前提时记录具体等待原因，沿用 lost_timeout_sec 及启动期恢复规则。
    HealthStatus wait_for_startup(const std::string& reason, Timestamp now_ns);

    /// 显式进入 LOST，幂等。用于没有配准帧可喂的失效（地图没加载成功、TF 查不到等）：
    /// 这类故障在 update() 里永远进不来，健康状态会永久停在 INITIALIZING。
    /// 若此时还没成功过（`ever_ok() == false`），一旦合格帧开始到来，update() 会按
    /// `warmup_frames` 自恢复——否则「启动瞬间就缺件」会变成永久失锁（decision.md D57）。
    HealthStatus enter_lost(const std::string& reason, Timestamp now_ns);

    /// 显式重定位：回到 INITIALIZING，清空去抖计数。
    /// 同时清掉 `ever_ok_`：重定位是一次新的启动，新的启动期同样允许自恢复（decision.md D57）。
    void reset();

    const HealthConfig& config() const { return config_; }
    HealthState state() const { return state_; }
    /// 是否成功进入过 OK。`false` 表示这个监视器还处在「启动期」。
    bool ever_ok() const { return ever_ok_; }
    /// 健康状态机实际累计的连续合格帧数；诊断只读，在节点锁下读取。
    int consecutive_good_frames() const { return good_frames_; }

  private:
    void transition(HealthState next, const std::string& reason, Timestamp now_ns);
    HealthStatus snapshot(Timestamp now_ns) const;
    double compute_confidence(const RegistrationSample& sample) const;

    HealthConfig config_;
    HealthState state_{HealthState::kInitializing};
    Timestamp state_since_ns_{0};
    Timestamp start_ns_{0};
    Timestamp last_valid_ns_{0};
    Timestamp last_valid_acceptance_ns_{0};
    Timestamp first_bad_ns_{0};
    int good_frames_{0};
    /// 是否曾经进入过 OK。它把两种 LOST 分开（decision.md D57）：
    /// 从未成功过 = 缺的是「还没跑起来」（TF 晚到、点云晚到、地图晚加载），
    /// 允许按 `warmup_frames` 连续好帧自恢复；成功过又丢 = 真的跑丢了，只能显式 Relocalize。
    /// 旧行为是一律粘滞，于是启动早期几秒的缺帧会变成永久失锁。
    bool ever_ok_{false};
    double last_confidence_{0.0};
    std::string reason_{"waiting for first registration"};
};

/// 选择位姿源。`auto` 优先激光配准，无激光时回退外部位姿。
PoseSource select_pose_source(PoseSourcePolicy policy, bool lidar_available,
                              bool external_available);

} // namespace diesel::localization

#endif // DIESEL_LOCALIZATION_HEALTH_HPP_
