#!/usr/bin/env python3
"""门禁自检：注入已知缺陷，证明五道门禁真的会红。

为什么需要自检——`decision.md` D16 的教训是「恒跳过的检查看起来是绿的」。
一个永远不会失败的检查比没有检查更危险：它给出虚假的安全感。所以本文件
对每道门禁注入一种本仓**真实发生过**的漂移，断言它返回 1；再断言干净树返回 0。

pytest 只是运行器，本文件只依赖标准库与被测脚本——CI 里 `pip install pytest`
是测试期工具，不进包依赖，也不改变门禁脚本自身零依赖的性质。

用法：
    python3 scripts/ci/test_guards.py            # 自跑（无第三方依赖），末尾打印汇总
    python3 -m pytest scripts/ci/test_guards.py  # 交给 pytest 运行（需已安装 pytest）

自跑模式下末尾会打印一行 `[==========] N tests from N test suites ran.`，
这是 gtest 的汇总格式：DSH 任务引擎与部分 CI 适配器靠它判定「确实跑了 N 个用例」，
而 `python3 xxx.py` 这样的自定义命令本身不在它们的识别名单里。
"""

from __future__ import annotations

import collections.abc
import contextlib
import hashlib
import importlib.util
import os
import pathlib
import secrets
import shutil
import subprocess
import sys
import tempfile

# Avoid writing import caches into the source tree when invoked directly.
sys.dont_write_bytecode = True

ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / "scripts" / "ci"

# 被测门禁本身就是标准库脚本：直接 import 它的函数做注入判定，
# 比「改受跟踪文件 + 跑子进程」更轻，也不碰 src/ 里任何文件。补 sys.path 的理由同
# check_test_config.py 顶部的注释：以脚本方式运行时 sys.path[0] 是 scripts/ci，
# 被 import 时（pytest 直接收集本文件）则不一定。
sys.path.insert(0, str(SCRIPTS))

# ruff 默认规则集不含 E402，这里不能挂抑制注释（RUF100 会把「抑制了未启用规则」判成错误）。
import check_test_config

# 注入点选受跟踪的中性文本文件：改它不改变「哪些文件被记录」，
# 只影响各门禁对内容的判断，避免测试自身引发跨门禁的连锁反应。
# 风格探针用专门的 docs/probe-style.md：审计报告之类的一次性分析不入库，
# 门禁自检不能依赖一个被 .gitignore 排除的文件。
STYLE_PROBE = ROOT / "docs" / "probe-style.md"
CONTRACT_PROBE = (
    ROOT / "src" / "diesel_localization_ros" / "msg" / "LocalizationState.msg"
)
PARAM_PROBE = ROOT / "README.md"
CONFIG_PROBE = ROOT / "src" / "diesel_localization_bringup" / "config" / "sentry.yaml"
SENTRY_YAML = CONFIG_PROBE
TEST_PROBE = (
    ROOT / "src" / "diesel_localization_ros" / "test" / "test_localization_node.cpp"
)
TREE_PROBE = ROOT / "scripts" / "ci" / "probe_untracked.py"
_AUTHORIZED_ROOT = None


def _run(script: str) -> int:
    """在仓根运行一个门禁脚本，返回退出码。"""
    proc = subprocess.run(
        [sys.executable, str(SCRIPTS / script)],
        capture_output=True,
        text=True,
        cwd=ROOT,
        env=_git_environment(),
        check=False,
    )
    return proc.returncode


def _git_environment() -> dict[str, str]:
    """Do not inherit an index, worktree or configuration from the caller."""
    env = {
        k: v
        for k, v in os.environ.items()
        if not k.upper().startswith("GIT_") and k != "LOCALIZATION_GUARD_TOKEN"
    }
    env.update(
        GIT_CONFIG_GLOBAL=os.devnull,
        GIT_CONFIG_NOSYSTEM="1",
        GIT_OPTIONAL_LOCKS="0",
        PYTHONDONTWRITEBYTECODE="1",
    )
    return env


@contextlib.contextmanager
def _sandbox():
    """Copy current tracked files into a fresh repository without commits or links."""
    env = _git_environment()
    source_env = dict(env)
    alternate = os.environ.get("GIT_INDEX_FILE")
    if alternate:
        index_path = pathlib.Path(alternate)
        source_env["GIT_INDEX_FILE"] = str(
            index_path if index_path.is_absolute() else ROOT / index_path
        )
    listing = subprocess.check_output(
        ["git", "ls-files", "--stage", "-z"], cwd=ROOT, env=source_env
    )
    entries = []
    for record in listing.split(b"\0"):
        if not record:
            continue
        meta, raw_name = record.split(b"\t", 1)
        mode, _, stage = meta.split()
        name = os.fsdecode(raw_name)
        rel = pathlib.Path(name)
        source = ROOT / rel
        if (
            mode not in (b"100644", b"100755")
            or stage != b"0"
            or rel.is_absolute()
            or ".." in rel.parts
            or any(part.lower() == ".git" for part in rel.parts)
            or not source.resolve().is_relative_to(ROOT)
            or source.resolve() != source
            or source.is_symlink()
        ):
            raise RuntimeError(f"Unsafe or unsupported tracked path: {name}")
        entries.append((mode, rel, source))
    with tempfile.TemporaryDirectory(prefix="localization guards ") as directory:
        root = pathlib.Path(directory).resolve()
        if root == ROOT or (
            root.is_relative_to(ROOT) and not root.is_relative_to(ROOT / "build")
        ):
            raise RuntimeError(
                "Guard sandbox must be outside the source tree or under build"
            )

        def git(*args, data=None):
            return subprocess.check_output(
                ["git", *args], cwd=root, env=env, input=data
            )

        git("init", "--quiet", "--template=")
        empty = git("hash-object", "-w", "--stdin", data=b"").strip()
        index = bytearray()
        for mode, rel, source in entries:
            destination = root / rel
            if source.exists():
                if not source.is_file():
                    raise RuntimeError(f"Not a regular file: {rel}")
                destination.parent.mkdir(parents=True, exist_ok=True)
                destination.write_bytes(source.read_bytes())
            index.extend(
                mode + b" " + empty + b"\t" + os.fsencode(rel.as_posix()) + b"\0"
            )
        git("update-index", "-z", "--index-info", data=bytes(index))
        token = secrets.token_hex(32)
        (root / ".git" / "guard-sandbox").write_text(
            str(root) + "\n" + token, encoding="utf-8"
        )
        env["LOCALIZATION_GUARD_TOKEN"] = token
        yield root, env


def _authorize(root, env):
    marker = root / ".git" / "guard-sandbox"
    token = env.get("LOCALIZATION_GUARD_TOKEN", "")
    if (
        not root.name.startswith("localization guards ")
        or not token
        or not marker.is_file()
    ):
        raise RuntimeError("Missing guard sandbox capability")
    if marker.read_text(encoding="utf-8") != str(root) + "\n" + token:
        raise RuntimeError("Guard sandbox capability does not match its root")
    return root


def _require_sandbox():
    if _AUTHORIZED_ROOT != ROOT:
        raise RuntimeError("Guard writes require an authorized isolated repository")


@contextlib.contextmanager
def _mutated(path: pathlib.Path, mutate):
    """Mutate only an explicitly marked disposable repository."""
    _require_sandbox()
    if not path.resolve().is_relative_to(ROOT):
        raise RuntimeError("Guard mutation outside the isolated repository")
    original = path.read_bytes()
    path.write_bytes(mutate(original))
    try:
        yield
    finally:
        path.write_bytes(original)


# ---------------------------------------------------------------- 基线：干净树必须全绿


def test_baseline_check_style_passes() -> None:
    assert _run("check_style.py") == 0


def test_baseline_check_contracts_passes() -> None:
    assert _run("check_contracts.py") == 0


def test_baseline_check_params_passes() -> None:
    assert _run("check_params.py") == 0


def test_baseline_check_tree_doc_passes() -> None:
    assert _run("check_tree_doc.py") == 0


def test_baseline_check_test_config_passes() -> None:
    assert _run("check_test_config.py") == 0


# ------------------------------------------------- 注入：每种缺陷都必须被对应门禁抓住


def test_style_catches_trailing_whitespace() -> None:
    with _mutated(STYLE_PROBE, lambda b: b + b"trailing spaces here   \n"):
        assert _run("check_style.py") == 1


def test_style_catches_crlf() -> None:
    with _mutated(STYLE_PROBE, lambda b: b.replace(b"\n", b"\r\n", 1)):
        assert _run("check_style.py") == 1


def test_style_catches_extra_blank_line_at_eof() -> None:
    with _mutated(STYLE_PROBE, lambda b: b + b"\n"):
        assert _run("check_style.py") == 1


def test_style_catches_invalid_utf8() -> None:
    with _mutated(STYLE_PROBE, lambda b: b + b"\xff\xfe\n"):
        assert _run("check_style.py") == 1


def test_contracts_catches_field_rename() -> None:
    # pose_valid 是 452d58b 新增的显式位姿可用性位：改名而不同步审计签名，
    # 下游按旧字段名取值的代码会在编译期之外静默失败。
    with _mutated(
        CONTRACT_PROBE, lambda b: b.replace(b"pose_valid", b"pose_valid_x", 1)
    ):
        assert _run("check_contracts.py") == 1


def test_params_catches_readme_default_drift() -> None:
    # D15 实证的失效模式：README 默认值与 declare_parameter 漂移，11 个名字错了很久没人发现。
    with _mutated(
        PARAM_PROBE,
        lambda b: b.replace(
            b"| `map_frame` | `map` |", b"| `map_frame` | `mapframe` |", 1
        ),
    ):
        assert _run("check_params.py") == 1


def test_params_catches_default_drift_with_descriptor() -> None:
    # A2 的只读参数带描述符；增加描述符不能造成默认值比较失效。
    with _mutated(
        PARAM_PROBE,
        lambda b: b.replace(
            b'| `config_source` | `""` |', b'| `config_source` | `"forged"` |', 1
        ),
    ):
        assert _run("check_params.py") == 1


def test_test_config_catches_new_production_switch() -> None:
    # D63 要拦的正是这种漂移：把某个兵种的生产值从代码默认值挪开，却没有配任何用例。
    # D3 已实际覆盖 EKF 开关；旧反例因此应成为正对照，证明真实覆盖后能通过门禁。
    with _mutated(
        CONFIG_PROBE,
        lambda b: b.replace(b"filter_enabled: false", b"filter_enabled: true", 1),
    ):
        assert _run("check_test_config.py") == 0
    # 量测噪声仍未按生产参数名专项覆盖，改为非默认值必须被同一条棘轮拦住。
    with _mutated(
        CONFIG_PROBE,
        lambda b: b.replace(
            b"filter_measurement_noise_m: 0.05", b"filter_measurement_noise_m: 0.06", 1
        ),
    ):
        assert _run("check_test_config.py") == 1


def test_test_config_catches_stale_debt_entry() -> None:
    # 棘轮的另一半：债务台账里的条目一旦被覆盖，就必须从台账里划掉。
    # 少了这条断言，台账会退化成「登记即放行」的垃圾场，门禁慢慢变回恒绿。
    with _mutated(
        TEST_PROBE,
        lambda b: b + b'\nstatic const char* kGuardProbe = "align_max_iterations";\n',
    ):
        assert _run("check_test_config.py") == 1


def test_test_config_ignores_block_comment_coverage() -> None:
    # 覆盖只认代码，不认注释：审计反例是往测试里加一行 `/* "ok_inlier_ratio" */`，
    # 初版只剥 `//` 行注释，于是块注释里的名字被算成覆盖，门禁反过来逼人删掉真债条目——
    # 删完该参数就再没人守，门禁对它的盲区从「已登记」变成「永久放行」。
    # 这里同时注入单行与跨行块注释、块注释后的行尾 `//`，以及字符串里的 `//`
    # （字符串不是注释，`kUrl` 那行必须照常算一道字符串）。
    # `1'000'000` 是回归：C++14 数字分隔符里的 `'` 若被当成字符字面量开头，
    # 状态机会一路吃到下一个 `'`（实测就是本仓）
    # test_localization_node.cpp:249 的 `-10'000'000'000LL`），
    # 夹在中间的注释全部漏剥，探针里的名字又被算成覆盖——初版块注释剥离就栽在这里。
    probe = (
        b"\nconstexpr auto kDigitSeparatorProbe = -10'000'000'000LL;\n"
        b'/* "ok_inlier_ratio" */\n'
        b"/* \xe5\x8c\xba\xe5\x9d\x97\xe6\xb3\xa8\xe9\x87\x8a\xe6\x89\x93\xe5\xbc\x80\n"
        b'   "ok_mean_residual_m"\n'
        b"   \xe8\x90\xbd\xe5\x88\xb0\xe4\xb8\x8b\xe4\xb8\x80\xe8\xa1\x8c */\n"
        b'static const char* kUrl = "http://example.invalid";  // "fov_horizontal_deg"\n'
    )
    with _mutated(TEST_PROBE, lambda b: b + probe):
        assert _run("check_test_config.py") == 0


def test_guards_recovers_from_killed_run() -> None:
    # Exercise isolation without recursively launching the 22-test suite.
    with _sandbox() as (root, env):
        probe = root / "README.md"
        node = root / TEST_PROBE.relative_to(ROOT)
        probe.write_bytes(probe.read_bytes() + b"\n<!-- uncommitted -->\n")
        node.write_bytes(node.read_bytes() + b"\n// uncommitted\n")
        original, original_node = probe.read_bytes(), node.read_bytes()
        index = root / ".git" / "index"
        original_index = index.read_bytes()
        with tempfile.TemporaryDirectory(prefix="guard old anchors ") as temporary:
            fake = pathlib.Path(temporary) / ".guard-recovery"
            fake.mkdir()
            anchor = fake / (
                hashlib.sha256(str(probe).encode("utf-8")).hexdigest()[:16] + ".anchor"
            )
            anchor.write_bytes(b"old anchor")
            env.update(TEMP=temporary, TMP=temporary, TMPDIR=temporary)
            command = [
                sys.executable,
                "-B",
                str(root / "scripts/ci/test_guards.py"),
                "--sandbox-inspect",
            ]
            wrong = dict(env, LOCALIZATION_GUARD_TOKEN="wrong")
            denied = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(root / "scripts/ci/test_guards.py"),
                    "--isolated-child",
                ],
                cwd=root,
                env=wrong,
                capture_output=True,
                check=False,
            )
            assert denied.returncode != 0 and probe.read_bytes() == original
            script = str(root / "scripts/ci/test_guards.py")
            child = subprocess.run(
                [sys.executable, "-B", script, "--interruption-probe"],
                cwd=root,
                env=env,
                check=False,
            )
            assert child.returncode == 9
            interrupted = original + b"\n<!-- interrupted injection -->\n"
            assert probe.read_bytes() == interrupted
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    script,
                    "--isolated-test",
                    "test_params_catches_readme_default_drift",
                ],
                cwd=root,
                env=env,
                check=True,
            )
            assert (
                probe.read_bytes() == interrupted
                and anchor.read_bytes() == b"old anchor"
            )
            probe.write_bytes(original)
            subprocess.run(command, cwd=root, env=env, check=True)
            assert probe.read_bytes() == original and node.read_bytes() == original_node
            assert (
                index.read_bytes() == original_index
                and anchor.read_bytes() == b"old anchor"
            )
            env.update(
                TEMP=tempfile.gettempdir(),
                TMP=tempfile.gettempdir(),
                TMPDIR=tempfile.gettempdir(),
            )
            command = [
                sys.executable,
                "-B",
                str(root / "scripts/ci/test_guards.py"),
                "--sandbox-inspect",
            ]
        # An explicit alternate index must affect only the source listing.
        alternate = root / ".git" / "alternate-index"
        alternate.write_bytes(index.read_bytes())
        extra = root / "alternate-index-probe.txt"
        extra.write_bytes(b"alternate index content")
        alternate_env = dict(env, GIT_INDEX_FILE=str(alternate))
        subprocess.run(
            ["git", "add", "--", extra.name], cwd=root, env=alternate_env, check=True
        )
        code = "import importlib.util\ns = importlib.util.spec_from_file_location('guard', 'scripts/ci/test_guards.py')\nm = importlib.util.module_from_spec(s)\ns.loader.exec_module(m)\nwith m._sandbox() as (p, e):\n    assert (p / 'alternate-index-probe.txt').read_bytes() == b'alternate index content'\n    assert 'GIT_INDEX_FILE' not in e\n"
        subprocess.run(
            [sys.executable, "-B", "-c", code], cwd=root, env=alternate_env, check=True
        )
        assert index.read_bytes() == original_index
        # Reject tracked symlink modes before copying any content.
        blob = (
            subprocess.check_output(
                ["git", "hash-object", "--stdin"], cwd=root, env=env, input=b""
            )
            .strip()
            .decode()
        )
        subprocess.run(
            ["git", "update-index", "--cacheinfo", f"120000,{blob},README.md"],
            cwd=root,
            env=env,
            check=True,
        )
        assert (
            subprocess.run(
                command, cwd=root, env=env, capture_output=True, check=False
            ).returncode
            != 0
        )
        # Also reject filesystem links whose index mode claims a regular file.
        subprocess.run(
            ["git", "update-index", "--cacheinfo", f"100644,{blob},README.md"],
            cwd=root,
            env=env,
            check=True,
        )
        probe.unlink()
        try:
            probe.symlink_to(root / ".git" / "guard-sandbox")
        except OSError:
            probe.write_bytes(original)  # Windows may lack symlink privileges.
        else:
            assert (
                subprocess.run(
                    command, cwd=root, env=env, capture_output=True, check=False
                ).returncode
                != 0
            )
            probe.unlink()
            probe.write_bytes(original)
        if os.name == "nt":
            junction = root / "junction-probe"
            result = subprocess.run(
                ["cmd", "/c", "mklink", "/J", str(junction), str(root / ".git")],
                cwd=root,
                capture_output=True,
                check=False,
            )
            if result.returncode == 0:
                try:
                    subprocess.run(
                        [
                            "git",
                            "update-index",
                            "--add",
                            "--cacheinfo",
                            f"100644,{blob},junction-probe/guard-sandbox",
                        ],
                        cwd=root,
                        env=env,
                        check=True,
                    )
                    assert (
                        subprocess.run(
                            command, cwd=root, env=env, capture_output=True, check=False
                        ).returncode
                        != 0
                    )
                finally:
                    os.rmdir(junction)


def test_tree_doc_catches_untracked_listed_file() -> None:
    _require_sandbox()
    TREE_PROBE.write_text("# 自检探针，不应被提交\n", encoding="utf-8")
    subprocess.run(
        ["git", "add", "--intent-to-add", str(TREE_PROBE)],
        cwd=ROOT,
        env=_git_environment(),
        capture_output=True,
        check=False,
    )
    try:
        assert _run("check_tree_doc.py") == 1
    finally:
        subprocess.run(
            ["git", "rm", "-q", "--cached", "--ignore-unmatch", str(TREE_PROBE)],
            cwd=ROOT,
            env=_git_environment(),
            capture_output=True,
            check=False,
        )
        TREE_PROBE.unlink(missing_ok=True)


# ---------------------------------------------------------------- 注入用的临时目录

# 注入用的临时目录：定义要在 `TEST_NAMES` **之前**——`TEST_NAMES` 只收收集那一刻已经
# 存在的名字，晚于它定义的用例会被静默跳过、汇总行却照旧报总数（`_main` 末尾有自检）。
TMP_DIR = ROOT / ".dsh-tmp"


def test_test_config_catches_production_value_in_tests() -> None:
    # 反方向：`test_test_config_catches_stale_debt_entry` 只在测试里写了一个**裸名字**，
    # 而 t2 之后真正的合法形态是「从 sentry.yaml 实物读生产值」的夹具——
    # `production_value_or_fail("ok_inlier_ratio", …)` / `to_double_parameter(...)`。
    # 这里按这个形态注入：名字出现在真代码的字符串字面量里，注释不参与（见上一条），
    # 于是 ok_inlier_ratio 从「未覆盖」变成「已覆盖」，而 DEBT_LEDGER 里还挂着它，
    # 棘轮第 2 条必须红。不这样测，就分不清「夹具读生产值」和「手抄生产值」——
    # 手抄会随 yaml 漂移，正是 D63/评审意见 3 要防的那条路径。
    # heavy/sentry 都给 ok_inlier_ratio 写了非默认值，漏进测试的就是它们的生产口径。
    probe = (
        b"\n"
        b'static const std::string kGuardProbeName = "ok_inlier_ratio";\n'
        b"static const double kGuardProbeValue =\n"
        b'    to_double_parameter("ok_inlier_ratio", "0.50", &kGuardProbeSink, &error);\n'
    )
    with _mutated(TEST_PROBE, lambda b: b + probe):
        assert _run("check_test_config.py") == 1


# 收集口径只有这一处：`_main()` 之前定义的名字才收。模块里若有更晚定义的用例，
# 它们会被静默跳过、汇总行却照旧报总数——`_main` 末尾用当前 globals 再核一遍并报 FAIL。


def test_test_config_catches_copied_production_value() -> None:
    # (1) 名字在、值却是抄件：名字判定（value_drift_failure）必须红。
    #     **抓**：`"observability_ratio_threshold"` 当字符串出现、断言比的却是手抄的 0.5
    #     （sentry.yaml 是 0.05）。**不抓**：同源读取（见用例 3）与刻意的场景值。
    existed = TMP_DIR.is_dir()
    try:
        with _inject(_COPIED_VALUE_TEST) as (source, configs):
            drift = check_test_config.value_drift_failure([source], configs)
            assert drift, "手抄生产值的测试被放过了：命中了对生产配置的引用却没核对值"
            assert "observability_ratio_threshold" in drift, drift
            assert "0.5" in drift, drift
    finally:
        _drop_created_tmp_dir(existed)


def test_test_config_catches_hand_copied_value_without_name() -> None:
    # (2) 名字压根不出现、值写死：名字判定看不见它，只能靠值判定兜住。
    #     **抓**：`const int allowed_unobservable = 3;` —— 常量名与
    #     `max_unobservable_dofs` 共享词干 `unobservable`，值是 sentry.yaml 的 3（默认 6）。
    #     **不抓**：与参数无共同词干的同名数值（`kShiftM = 3.0` 是米、不是自由度）。
    existed = TMP_DIR.is_dir()
    try:
        with _inject(_COPIED_WITHOUT_NAME_TEST) as (source, configs):
            copied = check_test_config.copied_value_failure(
                [source], configs, src_root=source.parent
            )
            assert copied, "写死生产值的测试被放过了：名字不出现时值判定没兜住"
            assert "max_unobservable_dofs" in copied, copied
            assert "sentry.yaml" in copied, copied
    finally:
        _drop_created_tmp_dir(existed)


def test_test_config_accepts_same_source_fixture() -> None:
    # (3) 同源形态必须放过，两条判定都是空串。守住误报方向：判定收得太紧时，
    #     夹具会先被自己的门禁判红。
    #     **抓**：（无，本用例只守不误报）。**不抓**：
    #     (a) 名字是 production_value_or_fail 的第一个实参、配置源是夹具句柄；
    #     (b) 兜底值是从配置读出的**变量**（`declare_parameter<double>("名字", fallback)`），
    #         即接口只是通道、出处仍是那份配置。
    existed = TMP_DIR.is_dir()
    try:
        for test_source in (_SAME_SOURCE_TEST, _INTERFACE_SAME_SOURCE_TEST):
            with _inject(test_source) as (source, configs):
                assert check_test_config.value_drift_failure([source], configs) == ""
                assert (
                    check_test_config.copied_value_failure(
                        [source], configs, src_root=source.parent
                    )
                    == ""
                )
    finally:
        _drop_created_tmp_dir(existed)


def test_test_config_rejects_interface_lookup_with_code_default() -> None:
    # (4) 反方向：接口按名字取值、兜底值却是字面量。
    #     **抓**：`declare_parameter<double>("observability_ratio_threshold", 0.0)` ——
    #     拿到的是代码默认值 0.0（生产 0.05），D63 记录的原始缺陷形态；
    #     与 (3)(b) 只差「兜底值是字面量还是变量」，两条用例就是这一对镜像。
    #     **不抓**：兜底值为变量的同源形态（由用例 3 负责）。
    existed = TMP_DIR.is_dir()
    try:
        with _inject(_INTERFACE_WITH_DEFAULT_TEST) as (source, configs):
            drift = check_test_config.value_drift_failure([source], configs)
            assert drift, "兜底值写成字面量（代码默认值）被当成了同源"
            assert "observability_ratio_threshold" in drift, drift
    finally:
        _drop_created_tmp_dir(existed)


TEST_NAMES = sorted(name for name in globals() if name.startswith("test_"))


def _main() -> int:
    """Run tests only inside the disposable repository."""
    _require_sandbox()
    failures = 0
    for name in TEST_NAMES:
        try:
            globals()[name]()
        except Exception as exc:  # noqa: BLE001 - 任何异常都是用例失败，不应中断整轮
            failures += 1
            print(f"FAIL  {name}: {exc}")
        else:
            print(f"PASS  {name}")

    total = len(TEST_NAMES)
    skipped = sorted(
        name
        for name in globals()
        if name.startswith("test_") and name not in set(TEST_NAMES)
    )
    if skipped:
        # 自检：漏收就是「写了用例却从没跑过」，比丢一条断言更隐蔽，必须报出来。
        failures += 1
        print(f"FAIL  _main: 这些用例没进 TEST_NAMES，从未运行：{skipped}")
    print(f"[==========] {total} tests from {total} test suites ran.")
    if failures:
        print(f"[  FAILED  ] {failures} tests.")
        return 1
    print(f"[  PASSED  ] {total} tests.")
    return 0


# ------------------------------------------- 注入：生产值搬进测试（评审意见 3 的回执）
#
# 上面几条证明的是「名字有没有出现在测试代码里」。评审意见 3 更狠一层：名字出现了，
# 值却是从 yaml **手抄**进测试的常量（`constexpr double kThreshold = 0.5;`），
# 生产改了 yaml，测试照样绿——它测的是抄件。所以下面直接在注入出来的临时源码上跑
# 门禁自己的判定函数（`value_drift_failure` / `copied_value_failure`，与 `main()`
# 用的是同一份实现），不经过「src/*/test 全量收集」：那一步只认名字，改它等于改
# 覆盖语义，不在本任务范围。
#
# 临时文件放仓根 .dsh-tmp/（不进 `src/`，不污染其它门禁与 tree.md），用例结束无条件
# 删除；目录若在跑前不存在，跑完连目录一起删掉。注入的配置始终是 sentry.yaml 的
# **副本**，实物一个字节都不动。


def _tmp_dir_or_none() -> pathlib.Path | None:
    """.dsh-tmp/ 在则用它做临时根的父目录，不在则交给系统临时目录。"""
    return TMP_DIR if TMP_DIR.is_dir() else None


def _drop_created_tmp_dir(existed: bool) -> None:
    """本次自己建的 .dsh-tmp/ 用完就删，别在仓根留一个空目录。"""
    if not existed and TMP_DIR.is_dir():
        TMP_DIR.rmdir()


# 合法形态：从生产配置实物按名字读值，断言用的就是读出来的那个数。
# 抓：无（本样例是「不许误报」的锚）。不抓：`production_value_or_fail("名字", 夹具句柄)`
# 这一路同源——名字与它的值出现在同一处，值来自 sentry.yaml 而不是字面量。
_SAME_SOURCE_TEST = """\
#include <string>
#include "localization_node_test_support.hpp"

TEST(LocalizationNodeTest, ObservabilityUsesProductionThreshold) {
    const std::string config = production_config_or_fail();
    const double threshold = production_value_or_fail("observability_ratio_threshold", config);
    EXPECT_LT(0.0, threshold);
}
"""

# 反模式：名字在场、断言比的却是手抄的 0.5（sentry.yaml 是 0.05）。
# 抓：`value_drift_failure`——名字被 `key` 引用着，但全文件没有一处从配置读值，
#     断言用的是字面量 0.5。不抓：值恰好等于生产值的场景值、以及同源读取（见下一条）。
_COPIED_VALUE_TEST = """\
#include <string>
#include "localization_node_test_support.hpp"

TEST(LocalizationNodeTest, ObservabilityUsesProductionThreshold) {
    // 名字出现了（当字符串常量用），断言比的却是手抄的 0.5，并非从配置读出的值。
    const std::string key = "observability_ratio_threshold";
    const double threshold = 0.5;
    EXPECT_LT(0.0, threshold) << key;
}
"""

# 反模式：名字连出现都不出现，值直接写成字面量。
# 抓：`copied_value_failure`——常量名 `allowed_unobservable` 与参数
#     `max_unobservable_dofs` 共享词干 `unobservable`，值是生产值 3（代码默认 6）。
# 不抓：名字不出现、但常量名与参数无共同词干的同数值（如 `kShiftM = 3.0` 表示米，
#     与自由度个数无关）——没有词干线索时，同数值多半只是巧合。
_COPIED_WITHOUT_NAME_TEST = """\
#include "localization_node_test_support.hpp"

TEST(LocalizationNodeTest, DegeneracyBudgetFollowsProduction) {
    const int allowed_unobservable = 3;
    EXPECT_LT(allowed_unobservable, 6);
}
"""

# 同源形态的第二档：借用节点接口按名字取值，第二实参是**从配置读出来的变量**。
# 抓：无。不抓：`declare_parameter<double>("名字", fallback)` 且 fallback 由
#     production_value_or_fail 读出——接口只是通道，出处仍是那份生产配置；
#     与下一条只差「兜底值是变量还是字面量」，两条是镜像。
# 注意：若把 fallback 写成字面量 0.0，本样例就退化成下一条的反模式。
_INTERFACE_SAME_SOURCE_TEST = """\
#include <string>
#include "localization_node_test_support.hpp"

TEST(LocalizationNodeTest, ObservabilityThresholdComesFromConfig) {
    const std::string config = production_config_or_fail();
    const double fallback = production_value_or_fail("observability_ratio_threshold", config);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<rclcpp::Node>("probe", options);
    const double threshold = node->declare_parameter<double>("observability_ratio_threshold", fallback);
    EXPECT_GE(threshold, 0.0);
}
"""

# 反模式：接口按名字取值，但兜底值就是代码默认值——测到尾是「没设置」那条分支。
# 抓：`value_drift_failure`→`_interface_default_failure`——第二实参是字面量 0.0，
#     正是 D63 记录的原始缺陷形态（生产 0.05、测试拿 0.0）。不抓：兜底值为变量（上一条）。
_INTERFACE_WITH_DEFAULT_TEST = """\
#include "localization_node_test_support.hpp"

TEST(LocalizationNodeTest, ObservabilityThresholdComesFromConfig) {
    rclcpp::NodeOptions options;
    auto node = std::make_shared<rclcpp::Node>("probe", options);
    const double threshold = node->declare_parameter<double>("observability_ratio_threshold", 0.0);
    EXPECT_GE(threshold, 0.0);
}
"""


@contextlib.contextmanager
def _inject(
    test_source: str,
) -> collections.abc.Iterator[tuple[pathlib.Path, list[pathlib.Path]]]:
    """临时目录里放一份测试源与配置副本，退出时**由自己**删干净。

    配置只复制不修改：判定要的是 sentry.yaml 的**实值**（observability_ratio_threshold
    0.05、max_unobservable_dofs 3），拿一份副本是为了把「源码根」收窄到临时目录——
    值判定允许调用方换 `src_root`，这样别的测试里恰好相等的字面量不会混进证据。

    清理的责任在这里，不在调用方：`TMP_DIR` 落在仓内且不被 Git 忽略，
    调用方漏一次 `finally` 就在工作树里留下一个「看着像脏改动」的目录
    （本仓真发生过一次 153 个），`ignore_errors=True` 保证清理本身不会把用例弄红。
    """
    _require_sandbox()
    temp = pathlib.Path(
        tempfile.mkdtemp(prefix="guard-injection-", dir=_tmp_dir_or_none())
    )
    try:
        source = temp / TEST_PROBE.name
        source.write_text(test_source, encoding="utf-8")
        config_copy = temp / SENTRY_YAML.name
        config_copy.write_bytes(SENTRY_YAML.read_bytes())
        yield source, [config_copy]
    finally:
        shutil.rmtree(temp, ignore_errors=True)


if __name__ != "__main__" and "pytest" in sys.modules:
    import pytest

    @pytest.fixture(scope="module", autouse=True)
    def _isolated_pytest_repository():
        original_globals = dict(globals())
        original_cwd = pathlib.Path.cwd()
        original_params = sys.modules.get("check_params")
        original_config = sys.modules.get("check_test_config")
        original_index = os.environ.get("GIT_INDEX_FILE")
        with _sandbox() as (sandbox, environment):
            try:
                os.environ.pop("GIT_INDEX_FILE", None)
                globals()["_AUTHORIZED_ROOT"] = _authorize(sandbox, environment)
                old_root = ROOT
                for name, value in original_globals.items():
                    if isinstance(value, pathlib.Path) and value.is_relative_to(
                        old_root
                    ):
                        globals()[name] = sandbox / value.relative_to(old_root)
                os.chdir(sandbox)
                for module_name in ("check_params", "check_test_config"):
                    spec = importlib.util.spec_from_file_location(
                        module_name, sandbox / "scripts/ci" / (module_name + ".py")
                    )
                    if spec is None or spec.loader is None:
                        raise RuntimeError("Cannot load isolated gate")
                    module = importlib.util.module_from_spec(spec)
                    sys.modules[module_name] = module
                    spec.loader.exec_module(module)
                globals()["check_test_config"] = module
                yield
            finally:
                os.chdir(original_cwd)
                if original_index is not None:
                    os.environ["GIT_INDEX_FILE"] = original_index
                if original_params is None:
                    sys.modules.pop("check_params", None)
                else:
                    sys.modules["check_params"] = original_params
                if original_config is None:
                    sys.modules.pop("check_test_config", None)
                else:
                    sys.modules["check_test_config"] = original_config
                for name, value in original_globals.items():
                    if isinstance(value, pathlib.Path) or name in (
                        "check_test_config",
                        "_AUTHORIZED_ROOT",
                    ):
                        globals()[name] = value


if __name__ == "__main__":
    if sys.argv[1:] == ["--sandbox-inspect"]:
        with _sandbox():
            pass
        sys.exit(0)
    if sys.argv[1:] == ["--interruption-probe"]:
        _AUTHORIZED_ROOT = _authorize(ROOT, os.environ)
        with _mutated(PARAM_PROBE, lambda b: b + b"\n<!-- interrupted injection -->\n"):
            os._exit(9)
    if len(sys.argv) == 3 and sys.argv[1] == "--isolated-test":
        _AUTHORIZED_ROOT = _authorize(ROOT, os.environ)
        if sys.argv[2] != "test_params_catches_readme_default_drift":
            raise RuntimeError("Unsupported isolated test")
        globals()[sys.argv[2]]()
        sys.exit(0)
    if sys.argv[1:] == ["--isolated-child"]:
        _AUTHORIZED_ROOT = _authorize(ROOT, os.environ)
        sys.exit(_main())
    with _sandbox() as (sandbox, environment):
        result = subprocess.run(
            [
                sys.executable,
                "-B",
                str(sandbox / "scripts/ci/test_guards.py"),
                "--isolated-child",
            ],
            cwd=sandbox,
            env=environment,
            check=False,
        )
    sys.exit(result.returncode)
