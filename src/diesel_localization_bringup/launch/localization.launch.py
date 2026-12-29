# Copyright 2026 ZQU-Foray
#
# 定位层启动文件。默认只起地图服务与定位节点；point_lio 由本仓之外的驱动栈提供。
# 兵种差异放在 config/<config_name>，由 config_name 参数选择。

import hashlib
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# EX_CONFIG (sysexits.h)，与 localization_node_main.cpp 的入口约定一致。
_CONFIG_ERROR_EXIT = 78
# 延续 D95 的首次清理间隔，再按 2 倍退避；同一次 launch 最多三次重启。
_RESTART_DELAYS = (2.0, 4.0, 8.0)


def _node_parameters(config, path, node_name):
    """提取一个节点的 ROS 参数块，配置结构错误时报告文件和键。"""
    node = config.get(node_name)
    params = node.get("ros__parameters") if isinstance(node, dict) else None
    if not isinstance(params, dict):
        raise TypeError(f"{path}: {node_name}.ros__parameters 必须是参数映射")
    return params


def _supervise_localization():
    """为一个定位进程实例创建有界重启计数。"""
    delays = iter(_RESTART_DELAYS)
    logger = get_logger("localization_supervision")

    def on_exit(event, context):
        if context.is_shutdown or event.returncode == 0:
            return None
        if event.returncode == _CONFIG_ERROR_EXIT:
            logger.error(f"定位进程配置无效，停止启动（退出码 {event.returncode}）")
            return None
        delay = next(delays, None)
        if delay is None:
            logger.error(f"定位进程重启次数已用尽（退出码 {event.returncode}）")
            return None
        logger.warning(
            f"定位进程意外退出（退出码 {event.returncode}），{delay:.0f} 秒后重启"
        )
        # Humble 的 respawn 无次数上限。沿用已展开的命令，保留外层命名空间、重映射和参数。
        retry = ExecuteProcess(
            cmd=event.cmd,
            cwd=event.cwd,
            env=event.env,
            name="localization_node",
            output="screen",
            on_exit=on_exit,
        )
        return [TimerAction(period=delay, actions=[retry], cancel_on_shutdown=True)]

    return on_exit


def _launch_nodes(context):
    """选择兵种配置并按节点注入参数，外层 namespace 由 launch_ros 解析。"""
    path = Path(
        PathJoinSubstitution(
            [
                FindPackageShare("diesel_localization_bringup"),
                "config",
                LaunchConfiguration("config_name"),
            ]
        ).perform(context)
    )
    try:
        raw = path.read_bytes()
        config = yaml.safe_load(raw.decode("utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise RuntimeError(f"{path}: 无法读取兵种参数文件: {exc}") from exc
    if not isinstance(config, dict):
        raise TypeError(f"{path}: 兵种参数文件顶层必须是节点映射")

    map_manifest = LaunchConfiguration("map_manifest")
    overrides = {
        "map_manifest": ParameterValue(map_manifest, value_type=str),
        "verify_map_hashes": LaunchConfiguration("verify_map_hashes"),
        # 运行时参数与日志绑定实际读取的文件内容；兵种 YAML 中的同名值不能伪造来源。
        "config_source": ParameterValue(
            f"{path}#sha256={hashlib.sha256(raw).hexdigest()}", value_type=str
        ),
    }
    localization_params = _node_parameters(config, path, "diesel_localization")
    if (
        "gicp_k_correspondences" in localization_params
        and type(localization_params["gicp_k_correspondences"]) is not int
    ):
        raise TypeError(
            f"{path}: diesel_localization.gicp_k_correspondences 必须是整数"
        )

    nodes = []
    if IfCondition(LaunchConfiguration("start_map_server")).evaluate(context):
        nodes.append(
            Node(
                package="diesel_localization_ros",
                executable="map_server_node",
                name="diesel_map_server",
                output="screen",
                parameters=[
                    _node_parameters(config, path, "diesel_map_server"),
                    overrides,
                ],
            )
        )

    # 兵种 YAML 的节点键用于选参数块，Node 用运行时全名生成 ROS 参数文件。
    nodes.append(
        Node(
            package="diesel_localization_ros",
            executable="localization_node",
            name="diesel_localization",
            output="screen",
            parameters=[localization_params, overrides],
            on_exit=_supervise_localization(),
        )
    )
    return nodes


def generate_launch_description():
    """声明兵种、地图与地图服务的启动参数。"""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_name",
                default_value="sentry.yaml",
                description="兵种参数文件：sentry.yaml / infantry.yaml / heavy.yaml",
            ),
            DeclareLaunchArgument(
                "map_manifest",
                default_value="",
                description="先验地图 manifest.yaml 绝对路径",
            ),
            DeclareLaunchArgument(
                "start_map_server",
                default_value="true",
                description="是否同时启动地图服务节点",
            ),
            DeclareLaunchArgument(
                "verify_map_hashes",
                default_value="true",
                description="加载地图时校验 SHA-256",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
