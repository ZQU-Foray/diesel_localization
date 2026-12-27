// Copyright 2026 ZQU-Foray
//
// 融合层 EKF 实现（decision.md D24）。误差状态取「左乘小增量」：
// estimate <- exp(dx) * estimate，残差 r = log(measurement * estimate^-1)。
// 这样旋转力臂与平移分量都在 map 系下，和配准输出的语义一致。

#include "diesel/localization/pose_ekf.hpp"

#include <algorithm>
#include <cmath>

namespace diesel::localization {
namespace {

// 位姿的每个分量都必须是有限数：配准失败、上游里程计被除零污染、TF 里混进 NaN
// 都会走到这里，而一旦 NaN 进了估计值或协方差，之后每一帧都被它污染（审计 L13）。
bool is_finite(const Eigen::Isometry3d& pose) {
    if (!pose.matrix().allFinite()) {
        return false;
    }
    const Eigen::AngleAxisd rotation(pose.linear());
    return std::isfinite(rotation.angle());
}

Eigen::Matrix<double, kPoseDofCount, 1> to_delta(const Eigen::Isometry3d& delta) {
    Eigen::Matrix<double, kPoseDofCount, 1> vector;
    vector.head<3>() = delta.translation();
    const Eigen::AngleAxisd rotation(delta.linear());
    vector.tail<3>() = rotation.angle() * rotation.axis();
    return vector;
}

Eigen::Isometry3d from_delta(const Eigen::Matrix<double, kPoseDofCount, 1>& vector) {
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    delta.translation() = vector.head<3>();
    const Eigen::Vector3d omega = vector.tail<3>();
    const double angle = omega.norm();
    // 角度为 0 时轴没有定义，此时旋转就是单位阵，直接跳过。
    if (angle > 1e-12) {
        delta.linear() = Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix();
    }
    return delta;
}

} // namespace

PoseEkf::PoseEkf(PoseEkfConfig config) : config_(config) {}

void PoseEkf::reset(const Eigen::Isometry3d& estimate) {
    if (!is_finite(estimate)) {
        return; // 硬切也不能把 NaN 装进状态：保持上一次的估计与协方差。
    }
    estimate_ = estimate;
    // 硬切之后的不确定度按「等于一次量测的不确定度」起步：既不把刚注入的位姿当成
    // 绝对真值（那会让后续量测全被忽略），也不给它一个 1 m 量级的不确定度
    // （那会让第一帧量测就整体推翻重定位结果）。
    covariance_ = Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>::Zero();
    const double translation_var =
        config_.measurement_noise_translation_m * config_.measurement_noise_translation_m;
    const double rotation_var =
        config_.measurement_noise_rotation_rad * config_.measurement_noise_rotation_rad;
    for (int i = 0; i < 3; ++i) {
        covariance_(i, i) = translation_var;
    }
    for (int i = 3; i < kPoseDofCount; ++i) {
        covariance_(i, i) = rotation_var;
    }
}

const Eigen::Isometry3d& PoseEkf::predict(double dt_sec) {
    // `dt_sec <= 0.0` 挡不住 NaN（NaN 的每次比较都为假），必须单独判有限性。
    if (!config_.enabled || !std::isfinite(dt_sec) || dt_sec <= 0.0) {
        return estimate_;
    }
    // 常值预测：map -> odom 在两帧配准之间就靠里程计维持，估计值不动，
    // 只有不确定性随时间长大——这才是「下一次量测该被信多少」的依据。
    const double translation_var =
        config_.process_noise_translation_m * config_.process_noise_translation_m * dt_sec;
    const double rotation_var =
        config_.process_noise_rotation_rad * config_.process_noise_rotation_rad * dt_sec;
    // 仍按 D46 的对角上限截断；特征基更新可能引入相关项，需同步缩放对应行列，
    // 避免只截对角时破坏协方差的半正定性（D89）。
    for (int i = 0; i < kPoseDofCount; ++i) {
        const double variance = i < 3 ? translation_var : rotation_var;
        const double limit = i < 3 ? kMaxVarianceTranslationM2 : kMaxVarianceRotationRad2;
        covariance_(i, i) += variance;
        if (covariance_(i, i) > limit) {
            const double factor = std::sqrt(limit / covariance_(i, i));
            covariance_.row(i) *= factor;
            covariance_.col(i) *= factor;
            covariance_(i, i) = limit;
        }
    }
    return estimate_;
}

const Eigen::Isometry3d& PoseEkf::update(const Eigen::Isometry3d& measurement,
                                         const std::array<bool, kPoseDofCount>* observable) {
    // 关闭时逐字节透传：这是「默认配置与改造前等价」的落点（D24）。
    if (!config_.enabled) {
        if (is_finite(measurement)) {
            estimate_ = measurement;
        }
        return estimate_;
    }

    // 非有限量测直接丢弃：不 reset、不透传、不写进协方差。宁可这一帧不更新，
    // 也不能让 NaN 从此刻起污染每一帧输出（审计 L13）。
    if (!is_finite(measurement) || !is_finite(estimate_)) {
        return estimate_;
    }

    const Eigen::Matrix<double, kPoseDofCount, 1> residual =
        to_delta(measurement * estimate_.inverse());

    const double translation_var =
        config_.measurement_noise_translation_m * config_.measurement_noise_translation_m;
    const double rotation_var =
        config_.measurement_noise_rotation_rad * config_.measurement_noise_rotation_rad;
    const double scale = config_.unobservable_noise_scale * config_.unobservable_noise_scale;
    Eigen::Matrix<double, kPoseDofCount, 1> variance;
    for (int i = 0; i < 3; ++i) {
        variance[i] = translation_var;
    }
    for (int i = 3; i < kPoseDofCount; ++i) {
        variance[i] = rotation_var;
    }
    if (observable != nullptr) {
        for (int i = 0; i < kPoseDofCount; ++i) {
            if (!(*observable)[i]) {
                variance[i] *= scale;
            }
        }
    }

    const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount> noise = variance.asDiagonal();
    const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount> innovation = covariance_ + noise;
    // 量测噪声保持创新矩阵可逆；规模固定为 6x6（D25）。
    Eigen::Matrix<double, kPoseDofCount, kPoseDofCount> gain = covariance_ * innovation.inverse();
    if (observable != nullptr) {
        // 噪声倍数只决定「该方向的增益有多小」，不决定「最多有多大」——协方差增长会把
        // 增益重新推回 0.5（审计 L12），所以这里给不可观方向加一道硬上限。
        for (int i = 0; i < kPoseDofCount; ++i) {
            if (!(*observable)[i]) {
                const double diagonal = std::clamp(gain(i, i), 0.0, kMaxUnobservableGain);
                gain.row(i).setZero();
                gain(i, i) = diagonal;
            }
        }
    }
    return apply_update(residual, gain, noise);
}

const Eigen::Isometry3d&
PoseEkf::update_in_basis(const Eigen::Isometry3d& measurement,
                         const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>& directions,
                         const std::array<bool, kPoseDofCount>& observable,
                         const Eigen::Vector3d& lever_origin, double rotation_reference_m) {
    if (!config_.enabled ||
        std::all_of(observable.begin(), observable.end(), [](bool v) { return v; })) {
        return update(measurement);
    }
    if (!is_finite(measurement) || !is_finite(estimate_) || !directions.allFinite() ||
        !lever_origin.allFinite() || !std::isfinite(rotation_reference_m) ||
        rotation_reference_m <= 0.0) {
        return estimate_;
    }

    using Matrix6 = Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>;
    using Vector6 = Eigen::Matrix<double, kPoseDofCount, 1>;
    // 左乘增量的平移按世界原点表达；特征基的旋转绕 lever_origin。
    // 与配准投影的 τ = t + ω × lever、t = τ − ω × lever 完全同口径。
    Eigen::Matrix3d cross;
    cross << 0.0, -lever_origin.z(), lever_origin.y(), lever_origin.z(), 0.0, -lever_origin.x(),
        -lever_origin.y(), lever_origin.x(), 0.0;
    Matrix6 to_lever = Matrix6::Identity();
    to_lever.topRightCorner<3, 3>() = -cross;
    Matrix6 from_lever = Matrix6::Identity();
    from_lever.topRightCorner<3, 3>() = cross;
    Matrix6 to_metric = Matrix6::Identity();
    to_metric.bottomRightCorner<3, 3>() *= rotation_reference_m;
    const Matrix6 to_basis = directions.transpose() * to_metric * to_lever;
    to_metric.setIdentity();
    to_metric.bottomRightCorner<3, 3>() /= rotation_reference_m;
    const Matrix6 from_basis = from_lever * to_metric * directions;
    const Matrix6 prior = to_basis * covariance_ * to_basis.transpose();

    Vector6 variance;
    variance.head<3>().setConstant(config_.measurement_noise_translation_m *
                                   config_.measurement_noise_translation_m);
    variance.tail<3>().setConstant(config_.measurement_noise_rotation_rad *
                                   config_.measurement_noise_rotation_rad);
    Vector6 scales = Vector6::Ones();
    for (int mode = 0; mode < kPoseDofCount; ++mode) {
        if (!observable[mode]) {
            scales[mode] = config_.unobservable_noise_scale;
        }
    }
    // 量测噪声与先验都从世界原点移到相同力臂，再在特征基中放大弱模式（D89）。
    const Matrix6 noise = scales.asDiagonal() * to_basis * variance.asDiagonal() *
                          to_basis.transpose() * scales.asDiagonal();
    Matrix6 gain = prior * (prior + noise).inverse();
    // 强方向的残差不能通过相关项注入弱方向；弱方向自己的残差保留 D46 的 1% 上限。
    for (int mode = 0; mode < kPoseDofCount; ++mode) {
        if (!observable[mode]) {
            const double diagonal = std::clamp(gain(mode, mode), 0.0, kMaxUnobservableGain);
            gain.row(mode).setZero();
            gain(mode, mode) = diagonal;
        }
    }
    return apply_update(to_delta(measurement * estimate_.inverse()), from_basis * gain * to_basis,
                        from_basis * noise * from_basis.transpose());
}

const Eigen::Isometry3d&
PoseEkf::apply_update(const Eigen::Matrix<double, kPoseDofCount, 1>& residual,
                      const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>& gain,
                      const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>& noise) {
    estimate_ = from_delta(gain * residual) * estimate_;
    // Joseph 形式而不是 (I - K) P：前者对任意增益都保持对称半正定，后者只在增益恰好最优时
    // 等价——而 D46 的 1 % 上限本身就是「非最优增益」。之后再做一次对称化，消掉矩阵相乘
    // 与相减留下的最后一位漂移（审计 L13）。
    const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount> identity =
        Eigen::Matrix<double, kPoseDofCount, kPoseDofCount>::Identity();
    const Eigen::Matrix<double, kPoseDofCount, kPoseDofCount> residual_operator = identity - gain;
    covariance_ = residual_operator * covariance_ * residual_operator.transpose() +
                  gain * noise * gain.transpose();
    covariance_ = 0.5 * (covariance_ + covariance_.transpose());
    return estimate_;
}

} // namespace diesel::localization
