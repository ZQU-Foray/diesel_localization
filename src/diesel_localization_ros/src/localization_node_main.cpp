// Copyright 2026 ZQU-Foray

#include "diesel/localization_ros/localization_node.hpp"

#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cstddef>
#include <exception>
#include <memory>
#include <thread>

namespace {

// EX_CONFIG (sysexits.h): launch 识别此退出码，固定的错误配置不重试。
constexpr int kConfigErrorExit = 78;

int configuration_error(const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("diesel_localization"), "启动配置无效: %s", error.what());
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return kConfigErrorExit;
}

} // namespace

int main(int argc, char** argv) {
    std::shared_ptr<diesel::localization_ros::LocalizationNode> node;
    try {
        rclcpp::init(argc, argv);
        node = std::make_shared<diesel::localization_ros::LocalizationNode>(rclcpp::NodeOptions{});
    } catch (const rclcpp::exceptions::RCLInvalidROSArgsError& error) {
        return configuration_error(error);
    } catch (const rclcpp::exceptions::InvalidParameterTypeException& error) {
        return configuration_error(error);
    } catch (const rclcpp::exceptions::InvalidParameterValueException& error) {
        return configuration_error(error);
    } catch (const rclcpp::ParameterTypeException& error) {
        return configuration_error(error);
    }

    // 单线程 executor 下 5 Hz 配准（单次可达上百毫秒）会与 200 Hz 里程计互相阻塞，
    // 里程计回调被饿死后健康状态会误报 odometry timeout（decision.md D30）。
    // 线程数取硬件并发但不低于 2、不超过 4：回调组已经按「谁阻塞谁」分好了，
    // 再多线程只是让几条毫秒级回调互相插队，没有额外收益。
    const auto hardware_threads = static_cast<std::size_t>(std::thread::hardware_concurrency());
    const std::size_t thread_count = std::clamp<std::size_t>(hardware_threads, 2, 4);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, thread_count);
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
