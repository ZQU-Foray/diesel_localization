// Copyright 2026 ZQU-Foray

#include "diesel/localization_ros/adapters.hpp"

#include <array>
#include <cmath>
#include <cstring>
#include <exception>
#include <string>

namespace diesel::localization_ros {
namespace {

bool cloud_layout(const sensor_msgs::msg::PointCloud2& cloud,
                  std::array<std::uint32_t, 3>* offsets, std::string* error) {
    error->clear();
    if (cloud.width == 0U || cloud.height == 0U) {
        *error = "点云宽或高为 0";
        return false;
    }
    // ROS 点云字段和步长以 uint32 表示，先提升宽度，防止畸形消息乘法回绕。
    const auto row_payload = static_cast<std::uint64_t>(cloud.width) * cloud.point_step;
    const auto expected_size = static_cast<std::uint64_t>(cloud.row_step) * cloud.height;
    if (cloud.point_step == 0U || cloud.row_step < row_payload) {
        *error = "点云 point_step/row_step 非法";
        return false;
    }
    if (cloud.data.size() != expected_size) {
        *error = "点云 data 长度不等于 row_step*height";
        return false;
    }
    const std::array<const char*, 3> names{"x", "y", "z"};
    for (std::size_t index = 0; index < names.size(); ++index) {
        const sensor_msgs::msg::PointField* found = nullptr;
        for (const auto& field : cloud.fields) {
            if (field.name != names[index]) {
                continue;
            }
            if (found != nullptr || field.datatype != sensor_msgs::msg::PointField::FLOAT32 ||
                field.count != 1U ||
                static_cast<std::uint64_t>(field.offset) + sizeof(float) > cloud.point_step) {
                *error = "点云 XYZ 字段重复、类型、数量或偏移非法: " + field.name;
                return false;
            }
            found = &field;
        }
        if (found == nullptr) {
            *error = "点云缺少 FLOAT32 的 x/y/z 字段: " + std::string(names[index]);
            return false;
        }
        (*offsets)[index] = found->offset;
        for (std::size_t previous = 0; previous < index; ++previous) {
            const auto a = static_cast<std::uint64_t>((*offsets)[previous]);
            const auto b = static_cast<std::uint64_t>(found->offset);
            if (a < b + sizeof(float) && b < a + sizeof(float)) {
                *error = "点云 XYZ 字段重叠";
                return false;
            }
        }
    }
    return true;
}

float read_float(const std::uint8_t* bytes, bool big_endian) {
    // 按消息字节序组装 FLOAT32 的位模式，避免未对齐的浮点读取。
    std::uint32_t bits = 0;
    for (std::size_t i = 0; i < sizeof(bits); ++i) {
        const std::size_t byte = big_endian ? i : sizeof(bits) - 1U - i;
        bits = (bits << 8U) | bytes[byte];
    }
    float value;
    static_assert(sizeof(value) == sizeof(bits));
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

} // namespace

bool to_timestamp_ns(const builtin_interfaces::msg::Time& stamp, std::int64_t* stamp_ns) {
    if (stamp_ns == nullptr || stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
        return false;
    }
    constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
    *stamp_ns = static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
                static_cast<std::int64_t>(stamp.nanosec);
    return true;
}

bool validate_point_cloud(const sensor_msgs::msg::PointCloud2& cloud, std::string* error) {
    std::array<std::uint32_t, 3> offsets{};
    return cloud_layout(cloud, &offsets, error);
}

diesel::localization_map::PointCloud to_point_cloud(const sensor_msgs::msg::PointCloud2& cloud,
                                                    std::string* error) {
    diesel::localization_map::PointCloud result;
    std::array<std::uint32_t, 3> offsets{};
    if (!cloud_layout(cloud, &offsets, error)) {
        return result;
    }
    try {
        const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
        result.points.reserve(count);
        for (std::size_t row = 0; row < cloud.height; ++row) {
            const auto* row_data = cloud.data.data() + row * cloud.row_step;
            for (std::size_t column = 0; column < cloud.width; ++column) {
                const auto* point = row_data + column * cloud.point_step;
                const float x = read_float(point + offsets[0], cloud.is_bigendian);
                const float y = read_float(point + offsets[1], cloud.is_bigendian);
                const float z = read_float(point + offsets[2], cloud.is_bigendian);
                if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                    result.points.emplace_back(x, y, z);
                }
            }
        }
    } catch (const std::exception& exception) {
        result.points.clear();
        *error = std::string("点云转换失败: ") + exception.what();
        return result;
    }
    if (result.points.empty()) {
        *error = "点云无有限 XYZ 点";
    }
    return result;
}

bool to_isometry(const geometry_msgs::msg::Pose& pose, Eigen::Isometry3d* transform) {
    if (transform == nullptr) {
        return false;
    }
    const Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                                        pose.orientation.z);
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
        !std::isfinite(pose.position.z) || !quaternion.coeffs().allFinite()) {
        return false;
    }
    const double norm = quaternion.norm();
    if (!std::isfinite(norm) || norm < 1e-6) {
        return false;
    }
    transform->setIdentity();
    transform->linear() = quaternion.normalized().toRotationMatrix();
    transform->translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    return true;
}

bool validate_header(const std_msgs::msg::Header& header, const char* expected_frame,
                     std::string* error) {
    error->clear();
    if (header.frame_id.empty()) {
        *error = "header.frame_id 为空";
        return false;
    }
    if (expected_frame != nullptr && expected_frame[0] != '\0' &&
        header.frame_id != expected_frame) {
        *error = "header.frame_id 不匹配: 期望 " + std::string(expected_frame) + " 实际 " +
                 header.frame_id;
        return false;
    }
    std::int64_t stamp_ns = 0;
    if (!to_timestamp_ns(header.stamp, &stamp_ns)) {
        *error = "header.stamp 秒或纳秒字段非法";
        return false;
    }
    if (stamp_ns == 0) {
        *error = "header.stamp 为 0（未打时间戳）";
        return false;
    }
    return true;
}

bool validate_odometry(const nav_msgs::msg::Odometry& odometry, std::string* error) {
    if (!validate_header(odometry.header, nullptr, error)) {
        return false;
    }
    if (odometry.child_frame_id.empty()) {
        *error = "odometry.child_frame_id 为空";
        return false;
    }
    Eigen::Isometry3d transform;
    if (!to_isometry(odometry.pose.pose, &transform)) {
        *error = "odometry 位姿含非法数值或四元数无法归一化";
        return false;
    }
    return true;
}

} // namespace diesel::localization_ros
