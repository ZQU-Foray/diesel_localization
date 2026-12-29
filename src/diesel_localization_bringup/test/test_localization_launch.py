# Copyright 2026 ZQU-Foray
"""核对标准启动路径的参数展开和实际节点参数服务。"""

import hashlib
import json
import os
import signal
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path
from unittest.mock import patch

import rclpy
import yaml
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.srv import (
    DescribeParameters,
    GetParameters,
    ListParameters,
    SetParameters,
    SetParametersAtomically,
)
from rclpy.parameter import Parameter


class LocalizationLaunchTest(unittest.TestCase):
    """在进程启动前检查 launch_ros 展开后的参数文件。"""

    def setUp(self):
        """从安装空间定位与用户启动相同的 launch 和配置。"""
        share = FindPackageShare("diesel_localization_bringup").perform(LaunchContext())
        self.share = Path(share)

    def _config_source(self, path):
        """按 launch 的约定返回实际 YAML 路径与内容 SHA-256。"""
        return f"{path}#sha256={hashlib.sha256(path.read_bytes()).hexdigest()}"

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
                            config_source=self._config_source(path),
                        )
                        actual = nodes[f"{namespace}/{key}"]
                        self.assertEqual(actual, expected)
                        for parameter, value in expected.items():
                            actual_type = type(actual[parameter])
                            self.assertIs(actual_type, type(value), parameter)

    def test_only_localization_process_is_supervised(self):
        """检查实际 launch 传给两个 Node 的进程监管参数。"""
        with patch.object(
            Node, "__init__", autospec=True, side_effect=Node.__init__
        ) as node_init:
            result, received = self._run_launch("/diesel/test_robot")

        self.assertEqual(result, 0)
        self.assertEqual(
            set(received),
            {
                "/diesel/test_robot/diesel_map_server",
                "/diesel/test_robot/diesel_localization",
            },
        )
        processes = {
            call.kwargs["executable"]: call.kwargs for call in node_init.call_args_list
        }
        self.assertEqual(node_init.call_count, 2)
        self.assertTrue(callable(processes["localization_node"]["on_exit"]))
        self.assertNotIn("on_exit", processes["map_server_node"])
        for options in processes.values():
            self.assertFalse(options.get("respawn", False))

    def test_wrong_gicp_type_fails_before_nodes_start(self):
        """引号数字、浮点和布尔均不是 ROS 整数，不能触发进程启动。"""
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "wrong_type.yaml"
            for value in ("20", 20.0, True):
                with self.subTest(value=value):
                    config = {
                        "diesel_map_server": {"ros__parameters": {}},
                        "diesel_localization": {
                            "ros__parameters": {"gicp_k_correspondences": value}
                        },
                    }
                    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")
                    result, nodes = self._run_launch(config_name=str(config_path))
                    self.assertNotEqual(result, 0)
                    self.assertEqual(nodes, {})

    def test_live_node_parameter_error_exits_once(self):
        """其他声明参数的类型错误由真实节点返回 EX_CONFIG，启动层不再重试。"""
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "wrong_type.yaml"
            config_path.write_text(
                "diesel_localization:\n  ros__parameters:\n    warmup_frames: true\n",
                encoding="utf-8",
            )
            output = self._run_real_launch(
                "diesel_localization_bringup",
                "localization.launch.py",
                f"config_name:={config_path}",
                "start_map_server:=false",
            )
        self.assertEqual(output.count("process started with pid"), 1, output)
        self.assertIn("退出码 78", output)
        self.assertIn("warmup_frames", output)
        self.assertNotIn("秒后重启", output)

    def test_live_invalid_odom_parent_alias_exits_once(self):
        """The node rejects either forbidden alias as a configuration failure."""
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "alias.yaml"
            for alias in ("map", "base_footprint"):
                with self.subTest(alias=alias):
                    config_path.write_text(
                        "diesel_localization:\n  ros__parameters:\n"
                        f"    odom_parent_alias: {alias}\n",
                        encoding="utf-8",
                    )
                    output = self._run_real_launch(
                        "diesel_localization_bringup",
                        "localization.launch.py",
                        f"config_name:={config_path}",
                        "start_map_server:=false",
                    )
                    self.assertEqual(
                        output.count("process started with pid"), 1, output
                    )
                    self.assertIn("退出码 78", output)
                    self.assertIn("odom_parent_alias", output)
                    self.assertNotIn("秒后重启", output)
                    print(
                        f"ISSUE31_ALIAS alias={alias} starts=1 configured_exit=78",
                        flush=True,
                    )

    def test_live_camera_init_alias_starts_normally(self):
        """A supported parent alias survives launch and is visible at runtime."""
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            manifest = self._write_map(directory)
            config_path = directory / "camera_init.yaml"
            config = yaml.safe_load(
                (self.share / "config" / "sentry.yaml").read_text(encoding="utf-8")
            )
            config["diesel_localization"]["ros__parameters"][
                "odom_parent_alias"
            ] = "camera_init"
            config_path.write_text(yaml.safe_dump(config), encoding="utf-8")
            result = self._start_and_read_parameters(
                str(config_path), "", manifest, directory
            )
        self.assertEqual(
            result["diesel_localization"]["odom_parent_alias"], "camera_init"
        )

    def test_live_unexpected_exits_use_bounded_backoff(self):
        """实际 Humble 进程异常退出后尝试 2/4/8 s 退避，重用命名空间与参数。"""
        output, starts = self._launch_crashing_process()
        self.assertEqual(len(starts), 4, output)
        self.assertIn("重启次数已用尽", output)
        self.assertIn("__ns:=/diesel/issue31", starts[0][1])
        self.assertIn("--params-file", starts[0][1])
        measured = []
        for (previous, _), (current, command), delay in zip(
            starts, starts[1:], (2, 4, 8)
        ):
            self.assertEqual(command, starts[0][1])
            self.assertGreaterEqual(current - previous, delay - 0.1)
            measured.append(round(current - previous, 3))
        print(
            f"ISSUE31_RESTART started={len(starts)} backoff_sec={measured}", flush=True
        )

    def test_live_shutdown_cancels_pending_restart(self):
        """重启排队后关闭 launch，等待中的定时器不得创建新进程。"""
        output, starts = self._launch_crashing_process(shutdown_during_backoff=True)
        self.assertIn("秒后重启", output)
        self.assertEqual(len(starts), 1, output)

    def _launch_crashing_process(self, *, shutdown_during_backoff=False):
        with tempfile.TemporaryDirectory() as directory:
            wrapper = Path(directory) / "crash.launch.py"
            original = str(self.share / "launch/localization.launch.py")
            wrapper.write_text(
                textwrap.dedent(f"""\
                    import json, os, signal, time
                    from launch import LaunchDescription
                    from launch.actions import (
                        EmitEvent, GroupAction, IncludeLaunchDescription, RegisterEventHandler,
                        TimerAction,
                    )
                    from launch.event_handlers import OnProcessExit, OnProcessStart
                    from launch.events import Shutdown
                    from launch.launch_description_sources import PythonLaunchDescriptionSource
                    from launch_ros.actions import PushRosNamespace

                    def crash(event, context):
                        start = [time.monotonic(), event.cmd]
                        print('ISSUE31_START ' + json.dumps(start), flush=True)
                        os.kill(event.pid, signal.SIGKILL)

                    def generate_launch_description():
                        source = PythonLaunchDescriptionSource({original!r})
                        include = IncludeLaunchDescription(
                            source, launch_arguments=[('start_map_server', 'false')])
                        actions = [RegisterEventHandler(OnProcessStart(on_start=crash))]
                        if {shutdown_during_backoff!r}:
                            shutdown = EmitEvent(event=Shutdown(reason='test during backoff'))
                            timer = TimerAction(period=0.5, actions=[shutdown])
                            actions.append(RegisterEventHandler(OnProcessExit(on_exit=[timer])))
                        actions.append(GroupAction([PushRosNamespace('/diesel/issue31'), include]))
                        return LaunchDescription(actions)
                    """),
                encoding="utf-8",
            )
            output = self._run_real_launch(str(wrapper))

        starts = [
            json.loads(line.split("ISSUE31_START ", 1)[1])
            for line in output.splitlines()
            if "ISSUE31_START " in line
        ]
        return output, starts

    @staticmethod
    def _run_real_launch(*args):
        """运行实际 launch 并确保超时后清理整个测试进程组。"""
        with subprocess.Popen(
            ["ros2", "launch", *args],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
            env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"),
        ) as process:
            try:
                output, _ = process.communicate(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                output, _ = process.communicate(timeout=5)
                raise AssertionError(f"launch 超时：\n{output}") from None
        return output

    def test_wrong_valid_role_is_traceable_to_actual_yaml(self):
        """结构合法但选错车型时，参数来源仍指向实际读取的 YAML。"""
        expected_role = "sentry.yaml"
        actual_role = "infantry.yaml"
        path = self.share / "config" / actual_role
        result, nodes = self._run_launch(config_name=actual_role)
        self.assertEqual(result, 0)
        actual_source = self._config_source(path)
        self.assertNotEqual(
            actual_source, self._config_source(self.share / "config" / expected_role)
        )
        self.assertTrue(nodes)
        for node in nodes.values():
            self.assertEqual(node["config_source"], actual_source)

    def test_role_yaml_cannot_forge_launch_source_or_overrides(self):
        """显式 launch 覆盖优先，兵种 YAML 不能伪造来源、地图版本或哈希开关。"""
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "spoofed.yaml"
            config = yaml.safe_load(
                (self.share / "config" / "sentry.yaml").read_text(encoding="utf-8")
            )
            for block in config.values():
                block["ros__parameters"].update(
                    {
                        "config_source": "forged.yaml#sha256=00",
                        "map_manifest": "/tmp/forged/manifest.yaml",
                        "verify_map_hashes": False,
                    }
                )
            config_path.write_text(
                yaml.safe_dump(config, sort_keys=False), encoding="utf-8"
            )
            manifest = "/tmp/a2_actual/manifest.yaml"
            result, nodes = self._run_launch(
                config_name=str(config_path),
                map_manifest=manifest,
                verify_map_hashes="true",
            )
            expected_source = self._config_source(config_path)
        self.assertEqual(result, 0)
        self.assertTrue(nodes)
        for node in nodes.values():
            self.assertEqual(node["config_source"], expected_source)
            self.assertEqual(node["map_manifest"], manifest)
            self.assertIs(node["verify_map_hashes"], True)

    def test_missing_role_config_does_not_start_nodes(self):
        """不可读的车型配置在启动任何节点前失败。"""
        with tempfile.TemporaryDirectory() as directory:
            result, nodes = self._run_launch(
                config_name=str(Path(directory) / "missing.yaml")
            )
        self.assertNotEqual(result, 0)
        self.assertEqual(nodes, {})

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

    @staticmethod
    def _write_map(directory):
        """写出可校验的最小合成地图，仅用于节点启动探针。"""
        pcd = directory / "map.pcd"
        pgm = directory / "map.pgm"
        pcd.write_text(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n0 0 0\n0.5 0 0\n1 0 0\n",
            encoding="utf-8",
        )
        pgm.write_bytes(b"P5\n2 2\n255\n" + bytes([255] * 4))
        manifest = directory / "manifest.yaml"
        manifest.write_text(
            yaml.safe_dump(
                {
                    "version": "a1_test",
                    "frame_id": "map",
                    "origin": [0.0, 0.0, 0.0],
                    "resolution": 0.5,
                    "width": 2,
                    "height": 2,
                    "pcd_file": pcd.name,
                    "grid_file": pgm.name,
                    "pcd_sha256": hashlib.sha256(pcd.read_bytes()).hexdigest(),
                    "grid_sha256": hashlib.sha256(pgm.read_bytes()).hexdigest(),
                    "created_at": "2026-12-16T00:00:00Z",
                    "source": "synthetic A1 probe",
                }
            ),
            encoding="utf-8",
        )
        return manifest

    def _read_node_parameters(self, probe, name):
        """从运行中节点枚举、读取并解码所有已声明参数。"""
        listing = probe.create_client(ListParameters, f"{name}/list_parameters")
        getter = probe.create_client(GetParameters, f"{name}/get_parameters")
        try:
            self.assertTrue(listing.wait_for_service(timeout_sec=10.0), name)
            self.assertTrue(getter.wait_for_service(timeout_sec=10.0), name)
            future = listing.call_async(ListParameters.Request(depth=0))
            rclpy.spin_until_future_complete(probe, future, timeout_sec=10.0)
            self.assertTrue(future.done(), name)
            names = sorted(future.result().result.names)
            future = getter.call_async(GetParameters.Request(names=names))
            rclpy.spin_until_future_complete(probe, future, timeout_sec=10.0)
            self.assertTrue(future.done(), name)
            self.assertEqual(len(future.result().values), len(names))
            return {
                key: Parameter.from_parameter_msg(
                    ParameterMessage(name=key, value=value)
                ).value
                for key, value in zip(names, future.result().values)
            }
        finally:
            probe.destroy_client(listing)
            probe.destroy_client(getter)

    def _parameter_service(self, probe, service_type, name, request):
        client = probe.create_client(service_type, name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=10.0), name)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(probe, future, timeout_sec=10.0)
            self.assertTrue(future.done(), name)
            self.assertIsNotNone(future.result(), name)
            return future.result()
        finally:
            probe.destroy_client(client)

    def _assert_source_read_only(self, probe, role, name, actual):
        """源数据是启动元数据，实际参数服务不可更改其导出值。"""
        descriptor = self._parameter_service(
            probe,
            DescribeParameters,
            f"{name}/describe_parameters",
            DescribeParameters.Request(names=["config_source"]),
        ).descriptors[0]
        forged = "runtime-forged.yaml#sha256=" + "0" * 64
        message = Parameter("config_source", value=forged).to_parameter_msg()
        response = self._parameter_service(
            probe,
            SetParameters,
            f"{name}/set_parameters",
            SetParameters.Request(parameters=[message]),
        ).results[0]
        after = self._read_node_parameters(probe, name)
        atomic_response = self._parameter_service(
            probe,
            SetParametersAtomically,
            f"{name}/set_parameters_atomically",
            SetParametersAtomically.Request(parameters=[message]),
        ).result
        atomic_after = self._read_node_parameters(probe, name)
        unchanged = after == actual and atomic_after == actual
        print(
            "A2_READ_ONLY_RUNTIME "
            + json.dumps(
                {
                    "role": role,
                    "node": name,
                    "descriptor_read_only": descriptor.read_only,
                    "attempted_source": forged,
                    "source_before": actual["config_source"],
                    "set_successful": response.successful,
                    "set_reason": response.reason,
                    "source_after_set": after["config_source"],
                    "atomic_set_successful": atomic_response.successful,
                    "atomic_set_reason": atomic_response.reason,
                    "source_after_atomic_set": atomic_after["config_source"],
                    "all_parameters_unchanged": unchanged,
                },
                sort_keys=True,
            ),
            flush=True,
        )
        self.assertTrue(descriptor.read_only, name)
        self.assertFalse(response.successful, name)
        self.assertFalse(atomic_response.successful, name)
        self.assertTrue(response.reason, name)
        self.assertTrue(atomic_response.reason, name)
        self.assertEqual(after, actual, name)
        self.assertEqual(atomic_after, actual, name)

    def _start_and_read_parameters(
        self, role, namespace, manifest, directory, *, verify_source_read_only=False
    ):
        """真实 launch 进程包含地图和定位节点，服务读回参数后结束本次进程组。"""
        original = self.share / "launch/localization.launch.py"
        scope = "nested" if namespace else "root"
        wrapper = directory / f"runtime_{Path(role).stem}_{scope}.launch.py"
        config_path = self.share / "config" / role
        config_source = self._config_source(config_path)
        arguments = {
            "config_name": role,
            "map_manifest": str(manifest),
            "verify_map_hashes": "false" if namespace else "true",
        }
        action = (
            f"GroupAction([PushRosNamespace({namespace!r}), include])"
            if namespace
            else "include"
        )
        wrapper.write_text(
            "from launch import LaunchDescription\n"
            "from launch.actions import GroupAction, IncludeLaunchDescription\n"
            "from launch.launch_description_sources import PythonLaunchDescriptionSource\n"
            "from launch_ros.actions import PushRosNamespace\n"
            "def generate_launch_description():\n"
            f"    include = IncludeLaunchDescription(PythonLaunchDescriptionSource({str(original)!r}),"
            f" launch_arguments={arguments!r}.items())\n"
            f"    return LaunchDescription([{action}])\n",
            encoding="utf-8",
        )
        with tempfile.TemporaryFile(mode="w+b") as log:
            process = subprocess.Popen(
                ["ros2", "launch", str(wrapper)],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"),
            )
            probe = None
            try:
                rclpy.init(args=[])
                probe = rclpy.create_node(f"a1_parameter_probe_{os.getpid()}")
                config = yaml.safe_load(
                    (self.share / "config" / role).read_text(encoding="utf-8")
                )
                result = {}
                for key, block in config.items():
                    name = f"{namespace}/{key}"
                    expected = dict(
                        block["ros__parameters"],
                        map_manifest=str(manifest),
                        verify_map_hashes=not namespace,
                        config_source=config_source,
                    )
                    actual = self._read_node_parameters(probe, name)
                    if (
                        key == "diesel_localization"
                        and "gicp_k_correspondences" not in expected
                    ):
                        self.assertEqual(actual["gicp_k_correspondences"], 20, name)
                    for parameter, value in expected.items():
                        self.assertIn(parameter, actual, name)
                        self.assertIs(
                            type(actual[parameter]), type(value), f"{name}/{parameter}"
                        )
                        self.assertEqual(
                            actual[parameter], value, f"{name}/{parameter}"
                        )
                    if verify_source_read_only:
                        self._assert_source_read_only(probe, role, name, actual)
                    else:
                        print(
                            "A1_RUNTIME "
                            + json.dumps(
                                {
                                    "role": role,
                                    "node": name,
                                    "expected": expected,
                                    "actual": actual,
                                },
                                sort_keys=True,
                            ),
                            flush=True,
                        )
                    result[key] = actual
                self.assertIsNone(process.poll(), role)
            finally:
                if probe is not None:
                    probe.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=5)
                log.seek(0)
                output = log.read().decode("utf-8", errors="replace")
                print(output, flush=True)
            self.assertIn("地图版本 a1_test", output)
            self.assertIn("先验地图已加载: version=a1_test", output)
            map_name = (
                f"{namespace}/diesel_map_server" if namespace else "/diesel_map_server"
            )
            localization_name = (
                f"{namespace}/diesel_localization"
                if namespace
                else "/diesel_localization"
            )
            self.assertTrue(
                any(
                    "配置来源" in line
                    and f"node={map_name} config_source={config_source}" in line
                    for line in output.splitlines()
                ),
                f"{role}: 地图服务缺少节点来源日志",
            )
            for marker in ("有效时限", "有效判据", "配准后端"):
                self.assertTrue(
                    any(
                        marker in line
                        and f"node={localization_name} config_source={config_source}"
                        in line
                        for line in output.splitlines()
                    ),
                    f"{role}: {marker} 缺少节点来源日志",
                )
            return result

    def test_live_role_parameters_match_at_root_and_nested_namespace(self):
        """三份配置、两个真实节点，完整读回和逐类型对照，不依赖启动日志抽样。"""
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            manifest = self._write_map(directory)
            for role in ("sentry.yaml", "infantry.yaml", "heavy.yaml"):
                with self.subTest(role=role):
                    root = self._start_and_read_parameters(
                        role, "", manifest, directory
                    )
                    nested = self._start_and_read_parameters(
                        role, "/diesel/test_robot", manifest, directory
                    )
                    for node in root:
                        self.assertEqual(root[node].keys(), nested[node].keys())
                        for key, value in root[node].items():
                            expected = False if key == "verify_map_hashes" else value
                            self.assertIs(type(nested[node][key]), type(expected), key)
                            self.assertEqual(nested[node][key], expected, key)

    def test_live_config_source_rejects_runtime_rewrites(self):
        """三兵种根/嵌套的两真实节点均拒绝运行时修改来源，参数读回保持原样。"""
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            manifest = self._write_map(directory)
            for role in ("sentry.yaml", "infantry.yaml", "heavy.yaml"):
                for namespace in ("", "/diesel/test_robot"):
                    with self.subTest(role=role, namespace=namespace):
                        self._start_and_read_parameters(
                            role,
                            namespace,
                            manifest,
                            directory,
                            verify_source_read_only=True,
                        )

    def test_live_invalid_integer_gicp_k_keeps_node_alive(self):
        """越界整数保留地图装载和定位服务，类型校验不会误拒绝它。"""
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            manifest = self._write_map(directory)
            config_path = directory / "invalid_gicp_k.yaml"
            config = yaml.safe_load(
                (self.share / "config" / "sentry.yaml").read_text(encoding="utf-8")
            )
            config["diesel_localization"]["ros__parameters"][
                "gicp_k_correspondences"
            ] = 2
            config_path.write_text(yaml.safe_dump(config), encoding="utf-8")
            result = self._start_and_read_parameters(
                str(config_path), "", manifest, directory
            )
        self.assertEqual(result["diesel_localization"]["gicp_k_correspondences"], 2)


if __name__ == "__main__":
    unittest.main()
