// Copyright 2026 ZQU-Foray

#include "diesel/localization_map/observability.hpp"

#include "diesel/localization/geometry.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace diesel::localization_map {

namespace {

/// 邻域点数上限：法向估计只需要一个局部面片，取 30 个点已足够稳定，
/// 再多的点数对 PCA 几乎没有增益，却会让法向构建从 O(n) 变成 O(n·k) 的常数翻倍。
constexpr std::size_t kMaxNeighbors = 30;

/// 平面判据：邻域协方差的最小特征值必须小于最大特征值的这个比例，才认为点落在
/// 一个面片上并给出法向。取值来源——球状或线状邻域（多线束交叉、墙角、树叶）的
/// 最小特征值与最大特征值同量级，其「法向」对扰动极不稳定，宁可不给。
constexpr double kPlanarityRatio = 0.1;

/// 残差方差的下限。残差整体为 0（源点云与目标点云完全重合）时 σ² 会退化为 0，
/// 信息矩阵随之变成 inf；这里用 1e-6 m²（即 1 mm 残差）兜底。
constexpr double kMinResidualVariance = 1e-6;

} // namespace

NormalCache::NormalCache(const PointCloud& cloud, double cell_size_m, std::size_t min_neighbors)
    : cell_size_(std::max(1e-3, cell_size_m)) {
    compute_normals(cloud, cell_size_, min_neighbors);
}

NormalCache::CellKey NormalCache::cell_of(const Eigen::Vector3f& point, double size) {
    return CellKey{static_cast<std::int32_t>(std::floor(point.x() / size)),
                   static_cast<std::int32_t>(std::floor(point.y() / size)),
                   static_cast<std::int32_t>(std::floor(point.z() / size))};
}

std::size_t NormalCache::CellHash::operator()(const CellKey& key) const {
    const std::uint64_t packed = (static_cast<std::uint64_t>(key.x) << 42U) ^
                                 (static_cast<std::uint64_t>(key.y) << 21U) ^
                                 static_cast<std::uint64_t>(key.z);
    // 与 PointCloudIndex 用同一个 64 位黄金比例常数做 Fibonacci hashing，
    // 两个体素索引的哈希行为保持一致，便于排查时的直觉复用。
    std::uint64_t h = packed * 0x9E3779B97F4A7C15ULL;
    h ^= h >> 29U;
    return static_cast<std::size_t>(h);
}

void NormalCache::compute_normals(const PointCloud& cloud, double cell_size_m,
                                  std::size_t min_neighbors) {
    normals_.assign(cloud.points.size(), Eigen::Vector3f::Zero());
    valid_.assign(cloud.points.size(), 0U);
    if (cloud.empty()) {
        return;
    }

    std::unordered_map<CellKey, std::vector<std::uint32_t>, CellHash> cells;
    cells.reserve(cloud.points.size());
    for (std::size_t i = 0; i < cloud.points.size(); ++i) {
        cells[cell_of(cloud.points[i], cell_size_m)].push_back(static_cast<std::uint32_t>(i));
    }

    const std::size_t wanted = std::max<std::size_t>(min_neighbors, 3U);
    std::vector<Eigen::Vector3d> neighbors;
    neighbors.reserve(kMaxNeighbors);

    for (std::size_t i = 0; i < cloud.points.size(); ++i) {
        const Eigen::Vector3f& point = cloud.points[i];
        const CellKey center = cell_of(point, cell_size_m);
        neighbors.clear();
        for (int dx = -1; dx <= 1 && neighbors.size() < kMaxNeighbors; ++dx) {
            for (int dy = -1; dy <= 1 && neighbors.size() < kMaxNeighbors; ++dy) {
                for (int dz = -1; dz <= 1 && neighbors.size() < kMaxNeighbors; ++dz) {
                    const auto it =
                        cells.find(CellKey{center.x + dx, center.y + dy, center.z + dz});
                    if (it == cells.end()) {
                        continue;
                    }
                    for (const std::uint32_t candidate : it->second) {
                        if (neighbors.size() >= kMaxNeighbors) {
                            break;
                        }
                        neighbors.push_back(cloud.points[candidate].cast<double>());
                    }
                }
            }
        }
        if (neighbors.size() < wanted) {
            continue;
        }

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const Eigen::Vector3d& neighbor : neighbors) {
            mean += neighbor;
        }
        mean /= static_cast<double>(neighbors.size());

        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        for (const Eigen::Vector3d& neighbor : neighbors) {
            const Eigen::Vector3d centered = neighbor - mean;
            covariance += centered * centered.transpose();
        }
        covariance /= static_cast<double>(neighbors.size());

        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
        if (solver.info() != Eigen::Success) {
            continue;
        }
        // Eigen 按升序返回特征值：第 0 个是最小特征值，其方向即邻域的最薄方向＝法向。
        const double smallest = solver.eigenvalues()(0);
        const double largest = solver.eigenvalues()(2);
        if (largest <= 0.0 || smallest > kPlanarityRatio * largest) {
            continue;
        }
        const Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
        normals_[i] = normal.cast<float>();
        valid_[i] = 1U;
    }
}

bool NormalCache::valid(std::size_t index) const {
    return index < valid_.size() && valid_[index] != 0U;
}

Eigen::Vector3f NormalCache::normal(std::size_t index) const {
    return valid(index) ? normals_[index] : Eigen::Vector3f::Zero();
}

double NormalCache::coverage() const {
    if (valid_.empty()) {
        return 0.0;
    }
    std::size_t count = 0;
    for (const std::uint8_t flag : valid_) {
        if (flag != 0U) {
            ++count;
        }
    }
    return static_cast<double>(count) / static_cast<double>(valid_.size());
}

namespace {

using Matrix6 = Eigen::Matrix<double, kDofCount, kDofCount>;
using Vector6 = Eigen::Matrix<double, kDofCount, 1>;

struct PointPlaneMatch {
    Vector6 jacobian;
    double residual;
    Eigen::Vector3d target;
};

void assess_spatial_modes(const std::vector<PointPlaneMatch>& matches, double region_size_m,
                          ObservabilityReport& report) {
    std::vector<double> deviations;
    deviations.reserve(matches.size());
    for (const auto& match : matches) {
        deviations.push_back(std::abs(match.residual));
    }
    const auto middle = deviations.begin() + deviations.size() / 2;
    std::nth_element(deviations.begin(), middle, deviations.end());
    // Convert the median absolute residual of a centred normal distribution to sigma.
    report.residual_noise_m = std::max(std::sqrt(kMinResidualVariance), 1.4826 * *middle);
    constexpr double kHuberCutoffSigma = 1.5;
    const double cutoff = kHuberCutoffSigma * report.residual_noise_m;
    struct Region {
        Matrix6 information{Matrix6::Zero()};
        std::size_t count{0};
    };
    std::map<std::array<double, 3>, Region> regions;
    for (const auto& match : matches) {
        const Eigen::Array3d cell = (match.target.array() / region_size_m).floor();
        auto& region = regions[{cell.x(), cell.y(), cell.z()}];
        const double weight =
            std::abs(match.residual) <= cutoff ? 1.0 : cutoff / std::abs(match.residual);
        region.information.noalias() += weight * match.jacobian * match.jacobian.transpose();
        ++region.count;
    }
    // A densely sampled wall patch must not outweigh differently oriented neighbouring patches.
    Matrix6 information = Matrix6::Zero();
    Eigen::Matrix<double, kDofCount, 1> maximum_region = Vector6::Zero();
    for (auto& entry : regions) {
        auto& region = entry.second;
        region.information /= static_cast<double>(region.count);
        information += region.information;
        const Vector6 contribution =
            (report.eigenvectors.transpose() * region.information * report.eigenvectors).diagonal();
        maximum_region = maximum_region.cwiseMax(contribution);
    }
    const Eigen::SelfAdjointEigenSolver<Matrix6> spatial(information);
    if (spatial.info() != Eigen::Success) {
        return;
    }
    const double tolerance =
        std::sqrt(std::numeric_limits<double>::epsilon()) * spatial.eigenvalues().maxCoeff();
    for (int mode = 0; mode < static_cast<int>(kDofCount); ++mode) {
        const Vector6 direction = report.eigenvectors.col(mode);
        const Vector6 component = spatial.eigenvectors().transpose() * direction;
        double variance = 0.0;
        for (int axis = 0; axis < static_cast<int>(kDofCount); ++axis) {
            const double value = spatial.eigenvalues()(axis);
            const double share = component(axis) * component(axis);
            if (value > tolerance) {
                variance += share / value;
            } else if (share > std::sqrt(std::numeric_limits<double>::epsilon())) {
                variance = std::numeric_limits<double>::infinity();
                break;
            }
        }
        if (std::isfinite(variance)) {
            report.supported_sigma_m(mode) = report.residual_noise_m * std::sqrt(variance);
        }
        // Only count patches contributing materially to this mode, independently of point count.
        constexpr double kMaterialPatchFraction = 0.1;
        for (const auto& entry : regions) {
            if (maximum_region(mode) > tolerance &&
                direction.dot(entry.second.information * direction) >=
                    kMaterialPatchFraction * maximum_region(mode)) {
                ++report.supporting_regions[mode];
            }
        }
    }
}

ObservabilityReport compute_observability(const PointCloud& source,
                                          const Eigen::Isometry3d& transform,
                                          const PointCloudIndex& index, const NormalCache& normals,
                                          double max_correspondence_distance_m,
                                          double eigenvalue_ratio_threshold,
                                          const Eigen::Vector3d& lever, double rotation_reference_m,
                                          bool assess_spatial_support) {
    ObservabilityReport report;
    report.reference_point = lever;
    report.rotation_reference_m = rotation_reference_m;
    if (source.empty()) {
        return report;
    }

    // 第一遍收集雅可比与点面残差：σ² 要由这一帧的残差统计得出，所以必须分两遍。
    // 力臂原点：默认绕本体转；调用方要修正外部位姿时必须传它的原点（审计 L15）。
    std::vector<PointPlaneMatch> matches;
    matches.reserve(source.points.size());

    for (const Eigen::Vector3f& point : source.points) {
        const Eigen::Vector3d moved = transform * point.cast<double>();
        std::uint32_t match = 0;
        double distance = 0.0;
        if (!index.nearest(moved.cast<float>(), max_correspondence_distance_m, &match, &distance)) {
            continue;
        }
        if (!normals.valid(match)) {
            continue;
        }
        const Eigen::Vector3d normal = normals.normal(match).cast<double>();
        const Eigen::Vector3d target_point = index.cloud().points[match].cast<double>();
        // 点面残差：沿法向的投影。墙面切向上的位移在这里恒为 0，
        // 正是它把「点对点重匹配造成的假性可观」暴露出来的原因（decision.md D23）。
        const double residual = normal.dot(moved - target_point);

        Eigen::Matrix<double, kDofCount, 1> jacobian;
        jacobian.head<3>() = normal;
        // 力臂相对 `lever` 的平移，使旋转自由度代表「绕 lever 的旋转」——
        // 与下游被修正量的语义一致。若用 map 原点做力臂，机器人离原点越远，
        // 同一个旋转在投影里就会被放大成巨大的平移。
        jacobian.tail<3>() = (moved - lever).cross(normal) / rotation_reference_m;
        matches.push_back({jacobian, residual, target_point});
    }

    if (matches.empty()) {
        // 没有一对有效点面约束：6 个方向全不可观（unobservable_count 保持默认值 6）。
        return report;
    }

    double squared_sum = 0.0;
    for (const auto& match : matches) {
        squared_sum += match.residual * match.residual;
    }
    const double variance =
        std::max(squared_sum / static_cast<double>(matches.size()), kMinResidualVariance);

    for (const auto& match : matches) {
        report.information.noalias() += (match.jacobian * match.jacobian.transpose()) / variance;
    }
    report.inlier_count = matches.size();

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, kDofCount, kDofCount>> solver(
        report.information);
    if (solver.info() != Eigen::Success) {
        return report;
    }
    report.eigenvalues = solver.eigenvalues();
    report.eigenvectors = solver.eigenvectors();

    const double largest = report.eigenvalues.maxCoeff();
    if (!(largest > 0.0)) {
        return report;
    }
    report.normalized_eigenvalues = report.eigenvalues / largest;

    const double smallest = std::max(report.eigenvalues.minCoeff(), 0.0);
    report.condition_number = smallest > 0.0 ? largest / smallest : kInfiniteConditionNumber;

    std::array<bool, kDofCount> modes{};
    for (std::size_t i = 0; i < kDofCount; ++i) {
        modes[i] = report.normalized_eigenvalues(i) >= eigenvalue_ratio_threshold;
    }
    set_observable_modes(report, modes);
    if (assess_spatial_support && max_correspondence_distance_m > 0.0) {
        assess_spatial_modes(matches, max_correspondence_distance_m, report);
    }
    return report;
}

} // namespace

ObservabilityReport analyze_observability(const PointCloud& source,
                                          const Eigen::Isometry3d& transform,
                                          const PointCloudIndex& index, const NormalCache& normals,
                                          double max_correspondence_distance_m,
                                          double eigenvalue_ratio_threshold,
                                          const Eigen::Vector3d* lever_origin) {
    const Eigen::Vector3d lever = lever_origin != nullptr ? *lever_origin : transform.translation();
    return compute_observability(source, transform, index, normals, max_correspondence_distance_m,
                                 eigenvalue_ratio_threshold, lever, 1.0, false);
}

ObservabilityReport
analyze_vehicle_observability(const PointCloud& source, const Eigen::Isometry3d& registered,
                              const PointCloudIndex& index, const NormalCache& normals,
                              double correspondence_distance_m, double eigenvalue_ratio_threshold,
                              double rotation_reference_m, bool assess_spatial_support) {
    return compute_observability(source, registered, index, normals, correspondence_distance_m,
                                 eigenvalue_ratio_threshold, registered.translation(),
                                 rotation_reference_m, assess_spatial_support);
}

void set_observable_modes(ObservabilityReport& report, std::array<bool, kDofCount> modes) {
    report.observable = modes;
    report.unobservable_count = static_cast<int>(std::count(modes.begin(), modes.end(), false));
}

std::array<double, kDofCount> ObservabilityReport::unobservable_axis_fractions() const {
    std::array<double, kDofCount> fractions{};
    for (std::size_t axis = 0; axis < kDofCount; ++axis) {
        for (std::size_t mode = 0; mode < kDofCount; ++mode) {
            if (!observable[mode]) {
                const double component = eigenvectors(axis, mode);
                fractions[axis] += component * component;
            }
        }
        fractions[axis] = std::clamp(fractions[axis], 0.0, 1.0);
    }
    return fractions;
}

namespace {

Eigen::Matrix<double, kDofCount, 3> planar_axes(const Eigen::Isometry3d& map_to_base) {
    Eigen::Matrix<double, kDofCount, 3> directions = Eigen::Matrix<double, kDofCount, 3>::Zero();
    const double heading = diesel::localization::yaw_of(map_to_base);
    directions.col(0).head<2>() << std::cos(heading), std::sin(heading);
    directions.col(1).head<2>() << -std::sin(heading), std::cos(heading);
    directions(5, 2) = 1.0;
    return directions;
}

PlanarObservability classify_planar_weak(const Eigen::Matrix3d& weak,
                                         double minimum_constraint_fraction) {
    PlanarObservability result;
    result.constrained_fraction =
        (Eigen::Vector3d::Ones() - weak.diagonal()).cwiseMax(0.0).cwiseMin(1.0);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(weak);
    result.minimum_fraction = std::clamp(1.0 - solver.eigenvalues().maxCoeff(), 0.0, 1.0);
    result.weak.setZero();
    for (int mode = 0; mode < 3; ++mode) {
        if (1.0 - solver.eigenvalues()(mode) < minimum_constraint_fraction) {
            const Eigen::Vector3d direction = solver.eigenvectors().col(mode);
            result.weak.noalias() += direction * direction.transpose();
        }
    }
    return result;
}

} // namespace

PlanarObservability planar_observability(const ObservabilityReport& report,
                                         const Eigen::Isometry3d& map_to_base,
                                         double minimum_constraint_fraction) {
    const auto axes = planar_axes(map_to_base);
    Eigen::Matrix3d weak = Eigen::Matrix3d::Zero();
    for (std::size_t mode = 0; mode < kDofCount; ++mode) {
        if (!report.observable[mode]) {
            const Eigen::Vector3d direction = axes.transpose() * report.eigenvectors.col(mode);
            weak.noalias() += direction * direction.transpose();
        }
    }
    return classify_planar_weak(weak, minimum_constraint_fraction);
}

PlanarObservability
planar_observability(const ObservabilityReport& report, const Eigen::Isometry3d& map_to_base,
                     const Eigen::Vector3d& lever_origin, double eigenvalue_ratio_threshold,
                     double minimum_constraint_fraction, double heading_reference_m) {
    PlanarObservability result;
    using Matrix6d = Eigen::Matrix<double, kDofCount, kDofCount>;
    Matrix6d at_base = Matrix6d::Identity();
    const Eigen::Vector3d offset = map_to_base.translation() - lever_origin;
    for (int axis = 0; axis < 3; ++axis) {
        // A unit angular perturbation at the base induces this translation at the old lever.
        at_base.block<3, 1>(0, axis + 3) = offset.cross(Eigen::Vector3d::Unit(axis));
    }
    const Matrix6d centered = at_base.transpose() * report.information * at_base;
    const double translation_information = centered.topLeftCorner<3, 3>().trace();
    const double rotation_information = centered.bottomRightCorner<3, 3>().trace();
    if (!(translation_information > 0.0) || !centered.allFinite()) {
        return result;
    }
    // At least a one-metre lever keeps tiny rotational constraints from being amplified.
    const double lever_scale =
        std::sqrt(std::max(1.0, rotation_information / translation_information));
    Matrix6d scale = Matrix6d::Identity();
    scale.bottomRightCorner<3, 3>() /= lever_scale;
    const Matrix6d normalized = scale * centered * scale;
    const Eigen::SelfAdjointEigenSolver<Matrix6d> solver(normalized);
    if (solver.info() != Eigen::Success || !(solver.eigenvalues().maxCoeff() > 0.0)) {
        return result;
    }
    const double cutoff = eigenvalue_ratio_threshold * solver.eigenvalues().maxCoeff();
    Matrix6d common_weak = Matrix6d::Zero();
    int weak_modes = 0;
    for (int mode = 0; mode < static_cast<int>(kDofCount); ++mode) {
        if (solver.eigenvalues()(mode) < cutoff) {
            auto direction = solver.eigenvectors().col(mode).eval();
            direction.tail<3>() *= heading_reference_m / lever_scale;
            common_weak.noalias() += direction * direction.transpose();
            ++weak_modes;
        }
    }
    // Scaling changes how modes overlap. Restore an orthonormal basis of the same physical
    // weak subspace before projecting it on planar directions.
    const Eigen::SelfAdjointEigenSolver<Matrix6d> common_solver(common_weak);
    if (common_solver.info() != Eigen::Success) {
        return result;
    }
    const auto directions = planar_axes(map_to_base);
    Eigen::Matrix3d weak = Eigen::Matrix3d::Zero();
    for (int mode = static_cast<int>(kDofCount) - weak_modes; mode < static_cast<int>(kDofCount);
         ++mode) {
        const Eigen::Vector3d direction =
            directions.transpose() * common_solver.eigenvectors().col(mode);
        weak.noalias() += direction * direction.transpose();
    }
    return classify_planar_weak(weak, minimum_constraint_fraction);
}

void include_unapplied_planar_direction(PlanarObservability& geometry,
                                        const Eigen::Vector3d& direction) {
    const Eigen::Vector3d remaining = direction - geometry.weak * direction;
    // Leave the rank unchanged if the direction is already in the weak span to roundoff.
    if (remaining.norm() > std::sqrt(std::numeric_limits<double>::epsilon()) * direction.norm()) {
        const Eigen::Vector3d basis = remaining.normalized();
        geometry.weak.noalias() += basis * basis.transpose();
    }
    geometry.constrained_fraction =
        (Eigen::Vector3d::Ones() - geometry.weak.diagonal()).cwiseMax(0.0).cwiseMin(1.0);
    geometry.minimum_fraction = 0.0;
}

Eigen::Matrix<double, kDofCount, 1>
project_delta_to_observable(const Eigen::Matrix<double, kDofCount, 1>& delta,
                            const ObservabilityReport& report) {
    Eigen::Matrix<double, kDofCount, 1> projected = Eigen::Matrix<double, kDofCount, 1>::Zero();
    for (std::size_t i = 0; i < kDofCount; ++i) {
        if (!report.observable[i]) {
            continue;
        }
        const Eigen::Matrix<double, kDofCount, 1> direction = report.eigenvectors.col(i);
        projected += direction * direction.dot(delta);
    }
    return projected;
}

namespace {

/// 左乘增量 → 6 维 twist：平移在前，旋转用 angle-axis 向量在后（小角度口径与信息矩阵一致）。
Eigen::Matrix<double, kDofCount, 1> to_twist(const Eigen::Isometry3d& delta) {
    Eigen::Matrix<double, kDofCount, 1> twist;
    twist.head<3>() = delta.translation();
    const Eigen::AngleAxisd rotation(delta.linear());
    twist.tail<3>() = rotation.angle() * rotation.axis();
    return twist;
}

/// 6 维 twist → 左乘增量。`angle` 为 0 时保持单位旋转，避免除零。
Eigen::Isometry3d from_twist(const Eigen::Matrix<double, kDofCount, 1>& twist) {
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    delta.translation() = twist.head<3>();
    const Eigen::Vector3d omega = twist.tail<3>();
    const double angle = omega.norm();
    if (angle > 1e-12) {
        delta.linear() = Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix();
    }
    return delta;
}

} // namespace

Eigen::Isometry3d project_registration_correction(const Eigen::Isometry3d& guess,
                                                  const Eigen::Isometry3d& registered,
                                                  const ObservabilityReport& report,
                                                  const Eigen::Vector3d& lever_origin) {
    // 只取「配准相对初值」的修正：guess 里已经含里程计外推，投影不能碰它（D62 / 复核 P0-0）。
    Eigen::Matrix<double, kDofCount, 1> twist = to_twist(registered * guess.inverse());
    // 换算成信息矩阵的力臂口径：τ = t + ω × lever（D62 / 复核 P0-1）。
    twist.head<3>() += twist.tail<3>().cross(lever_origin);
    const Eigen::Matrix<double, kDofCount, 1> projected =
        project_delta_to_observable(twist, report);
    Eigen::Matrix<double, kDofCount, 1> back = projected;
    back.head<3>() -= projected.tail<3>().cross(lever_origin);
    return from_twist(back) * guess;
}

Eigen::Isometry3d project_registration_correction(const Eigen::Isometry3d& guess,
                                                  const Eigen::Isometry3d& registered,
                                                  const ObservabilityReport& report) {
    const Eigen::Translation3d centre(report.reference_point);
    const Eigen::Isometry3d local_correction =
        centre.inverse() * registered * guess.inverse() * centre;
    Vector6 motion = to_twist(local_correction);
    motion.tail<3>() *= report.rotation_reference_m;
    motion = project_delta_to_observable(motion, report);
    motion.tail<3>() /= report.rotation_reference_m;
    return centre * from_twist(motion) * centre.inverse() * guess;
}

} // namespace diesel::localization_map
