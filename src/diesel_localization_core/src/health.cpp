// Copyright 2026 ZQU-Foray

#include "diesel/localization/health.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace diesel::localization {
namespace {

constexpr double kSecondsToNanoseconds = 1.0e9;

/// 时间戳反序容差：里程计 50–100 Hz、点云 10 Hz，不同回调源的时间戳天然存在
/// 不超过一个点云周期（100 ms）的先后抖动；保守取 2 个点云周期（200 ms），
/// 超过该容差的“now 早于 then”仍视为时间基准异常（不可用）。
constexpr Timestamp kTimestampSkewToleranceNs = 2 * 100'000'000;

double to_seconds(Timestamp nanoseconds) {
    return static_cast<double>(nanoseconds) / kSecondsToNanoseconds;
}

double age_seconds(Timestamp now_ns, Timestamp then_ns) {
    if (then_ns <= 0) {
        return std::numeric_limits<double>::infinity();
    }
    if (now_ns < then_ns) {
        const Timestamp skew_ns = then_ns - now_ns;
        if (skew_ns <= kTimestampSkewToleranceNs) {
            return 0.0;
        }
        return std::numeric_limits<double>::infinity();
    }
    return to_seconds(now_ns - then_ns);
}

double clamp01(double value) {
    if (!std::isfinite(value)) {
        return 0.0;
    }
    return std::clamp(value, 0.0, 1.0);
}

/// 量测年龄、回调到达与处理耗时是独立证据（D76）。
std::string odom_failure_reason(Timestamp now_ns, Timestamp last_odom_ns, double odom_age_sec,
                                double odom_backlog_sec, double timeout_sec,
                                const OdometryTiming& timing) {
    if (last_odom_ns > now_ns && !std::isfinite(odom_age_sec)) {
        return "odometry timestamp ahead of node clock";
    }
    if (timing.clock_elapsed_delta_sec &&
        std::abs(*timing.clock_elapsed_delta_sec) > to_seconds(kTimestampSkewToleranceNs)) {
        return "odometry stale: node clock discontinuity or rate mismatch";
    }
    if (last_odom_ns <= 0 && timing.arrival_age_sec && std::isinf(*timing.arrival_age_sec)) {
        return "no odometry received";
    }
    char text[160];
    if (last_odom_ns <= 0) {
        std::snprintf(text, sizeof(text), "no valid odometry (%s)",
                      timing.arrival_age_sec ? "callback observed" : "arrival unknown");
    } else if (odom_backlog_sec > 0.5 * timeout_sec) {
        std::snprintf(text, sizeof(text), "odometry stale: %.3fs (processing backlog %.3fs)",
                      odom_age_sec, odom_backlog_sec);
    } else if (timing.arrival_age_sec && *timing.arrival_age_sec > timeout_sec) {
        std::snprintf(text, sizeof(text), "odometry stale: %.3fs (no samples)", odom_age_sec);
    } else {
        std::snprintf(text, sizeof(text), "odometry stale: %.3fs (measurement stamp stale; %s)",
                      odom_age_sec, timing.arrival_age_sec ? "callback recent" : "arrival unknown");
    }
    return text;
}

} // namespace

PoseMotion pose_motion(const Eigen::Isometry3d& from, const Eigen::Isometry3d& to) {
    return {(to.translation() - from.translation()).stableNorm(),
            Eigen::Quaterniond(from.linear()).angularDistance(Eigen::Quaterniond(to.linear()))};
}

bool within_motion_bounds(const PoseMotion& motion, double elapsed_sec,
                          const OdometryMotionConfig& config) {
    return std::isfinite(elapsed_sec) && elapsed_sec >= 0.0 &&
           std::isfinite(motion.translation_m) && motion.translation_m >= 0.0 &&
           std::isfinite(motion.rotation_rad) && motion.rotation_rad >= 0.0 &&
           motion.translation_m <=
               config.max_linear_speed_mps * elapsed_sec + config.translation_slack_m &&
           motion.rotation_rad <=
               config.max_angular_speed_radps * elapsed_sec + config.rotation_slack_rad;
}

const char* to_string(HealthState state) {
    switch (state) {
    case HealthState::kInitializing:
        return "initializing";
    case HealthState::kOk:
        return "ok";
    case HealthState::kDegraded:
        return "degraded";
    case HealthState::kLost:
        return "lost";
    }
    return "unknown";
}

const char* to_string(PoseSource source) {
    switch (source) {
    case PoseSource::kSentryLidar:
        return "sentry_lidar";
    case PoseSource::kExternalOdom:
        return "external_odom";
    case PoseSource::kUnknown:
        return "unknown";
    }
    return "unknown";
}

HealthMonitor::HealthMonitor(HealthConfig config) : config_(config) {}

HealthStatus HealthMonitor::wait_for_startup(const std::string& reason, Timestamp now_ns) {
    if (ever_ok_) {
        return snapshot(now_ns);
    }
    if (start_ns_ == 0) {
        start_ns_ = now_ns;
        state_since_ns_ = now_ns;
    }
    good_frames_ = 0;
    last_confidence_ = 0.0;
    if (state_ == HealthState::kInitializing) {
        reason_ = reason;
        if (start_ns_ > 0 && age_seconds(now_ns, start_ns_) >= config_.lost_timeout_sec) {
            transition(HealthState::kLost, reason, now_ns);
        }
    }
    return snapshot(now_ns);
}

HealthStatus HealthMonitor::enter_lost(const std::string& reason, Timestamp now_ns) {
    if (start_ns_ == 0) {
        start_ns_ = now_ns;
        state_since_ns_ = now_ns;
    }
    if (state_ != HealthState::kLost) {
        transition(HealthState::kLost, reason, now_ns);
    }
    if (!ever_ok_) {
        good_frames_ = 0;
    }
    last_confidence_ = 0.0;
    return snapshot(now_ns);
}

void HealthMonitor::reset() {
    state_ = HealthState::kInitializing;
    state_since_ns_ = 0;
    start_ns_ = 0;
    last_valid_ns_ = 0;
    last_valid_acceptance_ns_ = 0;
    first_bad_ns_ = 0;
    good_frames_ = 0;
    ever_ok_ = false;
    reason_ = "waiting for first registration after reset";
}

void HealthMonitor::transition(HealthState next, const std::string& reason, Timestamp now_ns) {
    state_ = next;
    state_since_ns_ = now_ns;
    reason_ = reason;
    if (next == HealthState::kOk) {
        ever_ok_ = true;
    }
    if (next != HealthState::kDegraded) {
        first_bad_ns_ = 0;
    }
}

double HealthMonitor::compute_confidence(const RegistrationSample& sample) const {
    if (!sample.valid || state_ == HealthState::kInitializing || state_ == HealthState::kLost) {
        return 0.0;
    }

    if (!sample.has_registration_quality) {
        // 质量不可测：置信度只表达「这一拍有位姿」，DEGRADED 与其它路径一样打对折。
        return state_ == HealthState::kDegraded ? 0.5 : 1.0;
    }

    const double denominator = std::max(2.0 * config_.degraded_mean_residual_m, 1e-6);
    const double residual_term = 1.0 - clamp01(sample.mean_residual_m / denominator);
    double confidence = clamp01(sample.inlier_ratio) * residual_term;
    if (state_ == HealthState::kDegraded) {
        confidence *= 0.5;
    }
    return clamp01(confidence);
}

HealthStatus HealthMonitor::snapshot(Timestamp now_ns) const {
    HealthStatus status;
    status.state = state_;
    status.confidence = last_confidence_;
    status.age_sec = age_seconds(now_ns, last_valid_ns_);
    status.state_age_sec = age_seconds(now_ns, state_since_ns_);
    status.reason = reason_;
    return status;
}

namespace {

/// 一帧样本的质量判据（decision.md D23）：只算结论、不改状态，
/// 让「启动期自恢复」与「稳态判定」共用同一套阈值，改一处不会两边漂移（D57）。
RegistrationQuality evaluate_quality(const RegistrationSample& sample, const HealthConfig& config) {
    RegistrationQuality quality;
    if (!sample.has_registration_quality) {
        // 外部位姿质量不可测，只判新鲜度（D38）。
        return quality;
    }

    // 点数与可观性是「残差/IPR 之外」的两条独立降级理由（D23）：残差小只说明对上的点贴得紧，
    // 不说明这些点在几何上约束住了 6 个自由度。
    quality.points_ok =
        config.min_source_points == 0 || sample.source_points >= config.min_source_points;
    quality.observable_ok = sample.unobservable_count <= config.max_unobservable_dofs;
    quality.residual_ok = sample.mean_residual_m <= config.ok_mean_residual_m;
    quality.inlier_ok = sample.inlier_ratio >= config.ok_inlier_ratio;
    quality.degraded_ok = sample.mean_residual_m <= config.degraded_mean_residual_m &&
                          sample.inlier_ratio >= config.degraded_inlier_ratio;
    return quality;
}

} // namespace

bool HealthMonitor::odometry_stale(Timestamp now_ns, Timestamp last_odom_ns) const {
    const double age = age_seconds(now_ns, last_odom_ns);
    return !std::isfinite(age) || age > config_.odom_timeout_sec;
}

bool HealthMonitor::registration_timed_out(Timestamp now_ns) const {
    // 量测戳继续用于 age_sec（以及节点校正 TF）；失锁时限从实际接纳起算（D82）。
    return ever_ok_ && state_ != HealthState::kLost && last_valid_acceptance_ns_ > 0 &&
           now_ns >= last_valid_acceptance_ns_ &&
           age_seconds(now_ns, last_valid_acceptance_ns_) >= config_.lost_timeout_sec;
}

HealthStatus HealthMonitor::update(const RegistrationSample& sample, Timestamp now_ns,
                                   Timestamp last_odom_ns, double odom_backlog_sec,
                                   const OdometryTiming& timing, const char* invalid_reason) {
    return update_with_quality(sample, now_ns, last_odom_ns, odom_backlog_sec, timing,
                               invalid_reason, nullptr);
}

HealthStatus
HealthMonitor::update_with_quality(const RegistrationSample& sample, Timestamp now_ns,
                                   Timestamp last_odom_ns, double odom_backlog_sec,
                                   const OdometryTiming& timing, const char* invalid_reason,
                                   std::optional<RegistrationQuality>* assessed_quality) {
    if (assessed_quality) {
        assessed_quality->reset();
    }
    if (start_ns_ == 0) {
        start_ns_ = now_ns;
        state_since_ns_ = now_ns;
    }

    // 里程计断流是最高优先级失效：没有 odom 就没有 map->odom 的合成基础。
    const double odom_age = age_seconds(now_ns, last_odom_ns);
    if (odometry_stale(now_ns, last_odom_ns)) {
        const auto reason = odom_failure_reason(now_ns, last_odom_ns, odom_age, odom_backlog_sec,
                                                config_.odom_timeout_sec, timing);
        if (state_ != HealthState::kLost) {
            transition(HealthState::kLost, reason, now_ns);
        } else if (reason_.rfind("odometry stale:", 0) == 0) {
            // 只更新已失效里程计的诊断；LOST 粘滞和其他首发故障原因保持。
            reason_ = reason;
        }
        if (!ever_ok_) {
            // 启动期失去里程计时，之前的合格帧不能跨故障继续累计（F1）。
            good_frames_ = 0;
        }
        last_confidence_ = 0.0;
        return snapshot(now_ns);
    }

    // 雷达结果即使先于状态定时器回调，也不能跨已届满的无有效配准时限提交。
    if (sample.has_registration_quality && registration_timed_out(now_ns)) {
        return enter_lost("no valid registration", now_ns);
    }

    const bool valid = sample.valid && sample.stamp_ns > 0;
    const bool assess = valid && (state_ != HealthState::kLost || !ever_ok_);
    const auto quality = assess ? evaluate_quality(sample, config_) : RegistrationQuality{};
    if (assessed_quality && assess && sample.has_registration_quality) {
        *assessed_quality = quality;
    }

    // LOST 分两档（decision.md D57）：
    //   从未成功过 → 缺的是「还没跑起来」（TF 晚到、点云晚到、地图晚加载），
    //                连续 warmup_frames 帧合格配准就自恢复；
    //   成功过又丢   → 真的跑丢了，保持粘滞，只能由显式 Relocalize（reset）恢复。
    // 旧行为是一律粘滞，于是启动早期几秒的缺帧会变成永久失锁（实测 last_state=LOST 直到超时）。
    if (state_ == HealthState::kLost) {
        if (ever_ok_) {
            last_confidence_ = 0.0;
            return snapshot(now_ns);
        }

        if (valid && quality.good()) {
            last_valid_ns_ = std::max(last_valid_ns_, sample.stamp_ns);
            last_valid_acceptance_ns_ = now_ns;
            ++good_frames_;

            if (good_frames_ >= config_.warmup_frames) {
                transition(HealthState::kOk, "recovered during startup", now_ns);
            }
        } else {
            good_frames_ = 0;
        }

        last_confidence_ = compute_confidence(sample);
        return snapshot(now_ns);
    }

    if (valid) {
        last_valid_ns_ = std::max(last_valid_ns_, sample.stamp_ns);
        last_valid_acceptance_ns_ = now_ns;
        const bool good = quality.good();

        if (good) {
            ++good_frames_;
            first_bad_ns_ = 0;
        } else {
            good_frames_ = 0;
            if (first_bad_ns_ == 0) {
                first_bad_ns_ = now_ns;
            }
        }

        if (state_ == HealthState::kInitializing) {
            if (good_frames_ >= config_.warmup_frames) {
                transition(HealthState::kOk, "warmup complete", now_ns);
            } else if (first_bad_ns_ != 0 &&
                       age_seconds(now_ns, first_bad_ns_) >= config_.lost_timeout_sec) {
                transition(HealthState::kLost, "initialization timeout", now_ns);
            } else {
                reason_ = good ? "warming up: " + std::to_string(good_frames_) + "/" +
                                     std::to_string(config_.warmup_frames)
                               : "waiting for qualifying registration";
            }
        } else if (state_ == HealthState::kOk) {
            if (!good) {
                const double bad_age = age_seconds(now_ns, first_bad_ns_);
                if (!quality.degraded_ok && std::isfinite(bad_age) &&
                    bad_age >= config_.lost_timeout_sec) {
                    transition(HealthState::kLost, "registration quality lost", now_ns);
                } else if (bad_age >= config_.degraded_hold_sec) {
                    // 降级理由要能直接指向原因：现场只看到「degraded」是排查不了的。
                    const char* why = !quality.points_ok ? "insufficient source points"
                                      : !quality.observable_ok
                                          ? "insufficient observability"
                                          : "residual or inlier ratio out of bounds";
                    transition(HealthState::kDegraded, why, now_ns);
                }
            }
        } else if (state_ == HealthState::kDegraded) {
            if (good_frames_ >= config_.recover_frames) {
                transition(HealthState::kOk, "registration recovered", now_ns);
            } else if (!quality.degraded_ok && first_bad_ns_ != 0 &&
                       age_seconds(now_ns, first_bad_ns_) >= config_.lost_timeout_sec) {
                transition(HealthState::kLost, "registration quality lost", now_ns);
            }
        }
    } else {
        good_frames_ = 0;
        if (first_bad_ns_ == 0) {
            first_bad_ns_ = now_ns;
        }
        if (state_ == HealthState::kInitializing) {
            if (age_seconds(now_ns, start_ns_) >= config_.lost_timeout_sec) {
                transition(HealthState::kLost, "no valid registration during initialization",
                           now_ns);
            } else {
                reason_ = "waiting for valid registration";
            }
        } else if (state_ == HealthState::kOk) {
            transition(HealthState::kDegraded, invalid_reason, now_ns);
        } else if (state_ == HealthState::kDegraded) {
            reason_ = invalid_reason;
        }
    }

    last_confidence_ = compute_confidence(sample);
    return snapshot(now_ns);
}

PoseSource select_pose_source(PoseSourcePolicy policy, bool lidar_available,
                              bool external_available) {
    switch (policy) {
    case PoseSourcePolicy::kLidar:
        return lidar_available ? PoseSource::kSentryLidar : PoseSource::kUnknown;
    case PoseSourcePolicy::kExternal:
        return external_available ? PoseSource::kExternalOdom : PoseSource::kUnknown;
    case PoseSourcePolicy::kAuto:
        if (lidar_available) {
            return PoseSource::kSentryLidar;
        }
        if (external_available) {
            return PoseSource::kExternalOdom;
        }
        return PoseSource::kUnknown;
    }
    return PoseSource::kUnknown;
}

} // namespace diesel::localization
