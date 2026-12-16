# Copyright 2026 ZQU-Foray
"""核对标准启动路径交给两个节点的 ROS 参数文件，无需地图或传感器。"""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


class LocalizationLaunchTest(unittest.TestCase):
    """在进程启动前检查 launch_ros 展开后的参数文件。"""

    def setUp(self):
        """从安装空间定位与用户启动相同的 launch 和配置。"""
        share = FindPackageShare("diesel_localization_bringup").perform(LaunchContext())
        self.share = Path(share)

    def _run_launch(self, namespace="", **arguments):
        received = {}

        def capture(node, context):
            """按 ROS 参数文件的节点名和传入顺序收集参数。"""
            name = node.node_name.replace(Node.UNSPECIFIED_NODE_NAMESPACE, "")
            name = "/" + name.lstrip("/")
            params = received.setdefault(name, {})
            for flag, path in zip(node.cmd, node.cmd[1:]):
                option = flag[0]
                if not isinstance(option, TextSubstitution):
                    continue
                if option.text != "--params-file":
                    continue
                filename = Path(perform_substitutions(context, path))
                config = yaml.safe_load(filename.read_text(encoding="utf-8"))
                for selector, block in config.items():
                    if selector == "/**" or selector.lstrip("/") == name.lstrip("/"):
                        params.update(block["ros__parameters"])

        path = self.share / "launch/localization.launch.py"
        include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
        )
        actions = [include]
        if namespace:
            actions = [GroupAction([PushRosNamespace(namespace), include])]
        launch_service = LaunchService()
        launch_service.include_launch_description(LaunchDescription(actions))
        with (
            tempfile.TemporaryDirectory() as directory,
            patch.object(tempfile, "tempdir", directory),
            patch.object(ExecuteProcess, "execute", autospec=True, side_effect=capture),
        ):
            result = launch_service.run()
        return result, received

    def test_role_parameters_at_root_and_nested_namespace(self):
        """两个节点在两种启动路径下加载同源参数，显式覆盖优先。"""
        for role in ("sentry.yaml", "infantry.yaml", "heavy.yaml"):
            path = self.share / "config" / role
            config = yaml.safe_load(path.read_text(encoding="utf-8"))
            for namespace in ("", "/diesel/test_robot"):
                with self.subTest(role=role, namespace=namespace):
                    # 非空路径及关闭哈希仅是本测试用的显式覆盖输入。
                    manifest = "/tmp/a1 override/manifest.yaml" if namespace else ""
                    result, nodes = self._run_launch(
                        namespace,
                        config_name=role,
                        map_manifest=manifest,
                        verify_map_hashes="false" if namespace else "true",
                    )
                    self.assertEqual(result, 0)
                    expected_nodes = {f"{namespace}/{key}" for key in config}
                    self.assertEqual(set(nodes), expected_nodes)
                    for key, block in config.items():
                        expected = dict(
                            block["ros__parameters"],
                            map_manifest=manifest,
                            verify_map_hashes=not namespace,
                        )
                        actual = nodes[f"{namespace}/{key}"]
                        self.assertEqual(actual, expected)
                        for parameter, value in expected.items():
                            actual_type = type(actual[parameter])
                            self.assertIs(actual_type, type(value), parameter)

    def test_invalid_parameter_block_does_not_start_nodes(self):
        """错误参数块会终止启动，地图节点也不会先启动。"""
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "invalid.yaml"
            config.write_text(
                "diesel_map_server:\n  ros__parameters: {}\n"
                "diesel_localization:\n  ros__parameters: invalid\n",
                encoding="utf-8",
            )
            result, nodes = self._run_launch(config_name=str(config))
        self.assertNotEqual(result, 0)
        self.assertEqual(nodes, {})


if __name__ == "__main__":
    unittest.main()
