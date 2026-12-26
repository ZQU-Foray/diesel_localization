# Copyright 2026 ZQU-Foray
#
# 定位层启动文件。默认只起地图服务与定位节点；point_lio 由本仓之外的驱动栈提供。
# 兵种差异放在 config/<config_name>，由 config_name 参数选择。

import hashlib
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _node_parameters(config, path, node_name):
    """提取一个节点的 ROS 参数块，配置结构错误时报告文件和键。"""
    node = config.get(node_name)
    params = node.get("ros__parameters") if isinstance(node, dict) else None
    if not isinstance(params, dict):
        raise TypeError(f"{path}: {node_name}.ros__parameters 必须是参数映射")
    return params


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
    nodes = []
    if IfCondition(LaunchConfiguration("start_map_server")).evaluate(context):
        nodes.append(("map_server_node", "diesel_map_server"))
    nodes.append(("localization_node", "diesel_localization"))

    # 兵种 YAML 的节点键用于选参数块，Node 用运行时全名生成 ROS 参数文件。
    return [
        Node(
            package="diesel_localization_ros",
            executable=executable,
            name=name,
            output="screen",
            parameters=[_node_parameters(config, path, name), overrides],
            # D95：仅定位进程退出后重启（含正常退出）；launch/进程关闭请求阻止重启。
            **(
                {"respawn": True, "respawn_delay": 2.0}
                if executable == "localization_node"
                else {}
            ),
        )
        for executable, name in nodes
    ]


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
