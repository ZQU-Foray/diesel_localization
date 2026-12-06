#!/usr/bin/env python3
"""被测配置对齐生产门禁：生产值 ≠ 代码默认值的参数，必须在测试里被按名字设置过。

为什么需要它——`check_params.py` 校验的是「三处**声明**一致」：README 参数表、
`declare_parameter` 默认值、兵种配置的键集合。它对下面这种情形完全无感：

    declare_parameter<double>("observability_ratio_threshold", 0.0)   // 代码默认：投影关闭
    sentry.yaml: observability_ratio_threshold: 0.05                  // 生产：投影开启
    测试 harness: 从不设置它                                          // 被测：投影关闭

三处都写 0.0，`check_params.py` 全绿；而 sentry 兵种真正跑的那条分支
（`observability_enabled = threshold > 0.0`）在整个节点测试 suite 里**一次都没执行**。
2026-11-17 的实测：14 个参数的生产值不等于代码默认值，其中 13 个在 `src/*/test/`
里从未按名字出现过。可观性投影的两个米级缺陷（decision.md D62）就是在这个盲区里
活了 14 天、被「修」过两次。

断言（棘轮式，只许缩不许长）：
  1. 生产非默认参数 − 测试已覆盖 − 债务台账 == ∅   （不许新增未覆盖的生产开关）
  2. 债务台账 − 当前未覆盖集合 == ∅                （已补覆盖或已失效的条目必须删掉）

第 2 条是这套门禁的关键：没有它，台账会变成一个越写越长、永远没人回头清的垃圾场，
门禁也就退化成「只要登记一下就放行」。有了它，补上覆盖的那一次提交**必须**同时
删掉台账条目，否则红——债务只能减少。

「已覆盖」的判定：参数名以字符串字面量形式出现在 `src/*/test/*.cpp|*.hpp` 的
**代码**里（`strip_comments` 之后）。行注释 `// …`、块注释 `/* … */`（含跨行）
里的同名文字都不算覆盖；字符串字面量里的 `//` 与 `/*` 是内容、不是注释，
不会被截断（`"http://x"` 照常算一道字符串）。刻意不匹配具体写法
（`rclcpp::Parameter("x", …)` 与 `overrides.emplace_back("x", …)` 都算），
因为 harness 的注入方式会变，而这条门禁要守的是「这个名字在测试里被真的用到过」，
不是某种调用语法。

用法：
    python3 scripts/ci/check_test_config.py     # 校验，失败 exit 1
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

# 复用参数门禁已经写好的三个解析器，避免同一套 yaml/C++ 解析规则出现两份实现
# （那正是本仓 C1 类缺陷的成因）。以脚本方式运行时 sys.path[0] 就是本目录；
# 被 import 时（例如 pytest 直接收集本文件）需要显式补上。
sys.path.insert(0, str(Path(__file__).resolve().parent))

# 必须先补 sys.path 再 import。本仓 ruff 只启用默认规则集（不含 E402），
# 所以这里不能挂 noqa 抑制注释：RUF100 会把「抑制了未启用规则」判成错误。
import check_params

CONFIG_DIR = Path("src/diesel_localization_bringup/config")
TEST_GLOB = "*/test/*"
TEST_SUFFIXES = frozenset({".cpp", ".hpp"})

# ---------------------------------------------------------------- 债务台账
# 每一条都是「已知没有测试覆盖的生产非默认参数」，必须写明**为什么现在测不到**
# 与**什么条件下必须补**。台账不是豁免清单：它是一份会到期的人工债，
# 条目一旦不再成立（补了覆盖、参数被删、生产值改回默认），门禁会要求删掉它。
#
# 分组依据是「为什么测不到」，不是「属于哪个兵种」——同一组共享同一条触发条件。
DEBT_LEDGER: dict[str, str] = {
    # 配准调参：节点测试用注入式 aligner（localization_node_test_support.hpp 的
    # BusyAligner / FixedDelayAligner）替掉真实配准后端，这四个参数在节点层是惰性的，
    # 设了也不改变任何被测行为。
    # 触发条件：节点测试改用真实 aligner，
    # 或 map 层新增按 ROS 参数构造 aligner 的用例时，必须把它们移出本台账。
    "align_max_correspondence_m": (
        "为什么测不到：节点测试注入假 aligner，配准调参在节点层惰性，设了不改变被测行为；"
        "何时必须补：节点测试改用真实 aligner，或 map 层新增按 ROS 参数构造 aligner 的用例"
    ),
    "align_max_iterations": (
        "为什么测不到：节点测试注入假 aligner，配准调参在节点层惰性，设了不改变被测行为；"
        "何时必须补：节点测试改用真实 aligner，或 map 层新增按 ROS 参数构造 aligner 的用例"
    ),
    "residual_threshold_m": (
        "为什么测不到：节点测试注入假 aligner，配准调参在节点层惰性，设了不改变被测行为；"
        "何时必须补：节点测试改用真实 aligner，或 map 层新增按 ROS 参数构造 aligner 的用例"
    ),
    "voxel_leaf_m": (
        "为什么测不到：节点测试注入假 aligner，配准调参在节点层惰性，设了不改变被测行为；"
        "何时必须补：节点测试改用真实 aligner，或 map 层新增按 ROS 参数构造 aligner 的用例"
    ),
    # 健康阈值：状态机本身有用例，但全部走代码默认值；heavy 兵种这四项与默认值不同，
    # 而 heavy 口径的节点用例一条都没有。
    # 触发条件：改动 health.cpp 的判据、或新增 heavy 兵种验收时，必须补一条按 heavy
    # 口径构造节点的用例，并把对应条目移出本台账。
    "ok_inlier_ratio": (
        "为什么测不到：健康状态机用例只走代码默认阈值，缺 heavy 口径用例；"
        "何时必须补：改动 health.cpp 的判据、或新增 heavy 兵种验收时，"
        "补一条按 heavy 口径构造节点的用例"
    ),
    "ok_mean_residual_m": (
        "为什么测不到：健康状态机用例只走代码默认阈值，缺 heavy 口径用例；"
        "何时必须补：改动 health.cpp 的判据、或新增 heavy 兵种验收时，"
        "补一条按 heavy 口径构造节点的用例"
    ),
    "degraded_inlier_ratio": (
        "为什么测不到：健康状态机用例只走代码默认阈值，缺 heavy 口径用例；"
        "何时必须补：改动 health.cpp 的判据、或新增 heavy 兵种验收时，"
        "补一条按 heavy 口径构造节点的用例"
    ),
    "degraded_mean_residual_m": (
        "为什么测不到：健康状态机用例只走代码默认阈值，缺 heavy 口径用例；"
        "何时必须补：改动 health.cpp 的判据、或新增 heavy 兵种验收时，"
        "补一条按 heavy 口径构造节点的用例"
    ),
    # 动态障碍聚类：core 层用结构体参数直测，不经 ROS 参数通道。
    # 触发条件：聚类参数改为可运行期调整、或出现聚类相关的实车缺陷时，
    # 必须补节点层用例并把两条移出本台账。
    "cluster_tolerance_m": (
        "为什么测不到：聚类在 core 层按结构体参数直测，未过 ROS 参数通道；"
        "何时必须补：聚类参数改为可运行期调整、或出现聚类相关的实车缺陷时，"
        "补节点层用例"
    ),
    "max_cluster_size": (
        "为什么测不到：聚类在 core 层按结构体参数直测，未过 ROS 参数通道；"
        "何时必须补：聚类参数改为可运行期调整、或出现聚类相关的实车缺陷时，"
        "补节点层用例"
    ),
    # FOV 裁剪：sentry 用 30°，而仿真装配把它覆盖成 360°，两条路径都没有节点用例。
    # 触发条件：改动 FOV 裁剪逻辑、或新增窄 FOV 兵种时，必须补一条 30° 口径用例。
    "fov_horizontal_deg": (
        "为什么测不到：sentry 30° 与仿真 360° 两条 FOV 路径都无节点用例；"
        "何时必须补：改动 FOV 裁剪逻辑、或新增窄 FOV 兵种时，补一条 30° 口径用例"
    ),
}


_HEX_DIGITS = frozenset("0123456789abcdefABCDEF")


def _is_digit_separator(text: str, i: int) -> bool:
    """判断位置 `i` 的 `'` 是否 C++14 数字分隔符（`1'000`）而不是字符字面量开头。

    **只往左看**，因为词法方向就是从左到右：分隔符左侧必定紧挨着一个十进制数字
    （`-10'000'000'000LL` 的每一处都一样）；字符字面量 `'a'`、`'1'`、`'\''` 的
    `'` 左侧要么是空白/标点/行首，要么是另一个 `'`，都不是数字。
    十六进制分隔符再补一支：左邻在十六进制数字集里、且往回寻根后该数字串以
    `0x`/`0X` 开头（`0xDEAD'BEEF'1`、`0x1'F`）。

    这里**不能**用右邻做判据：`10'000'000'000LL` 里 `000LL` 前那一处的右邻是字母
    `L`，右邻一严就把它误判成字符字面量开头，`strip_literals` 随之错位、吞掉后面
    一整段代码——t6 首轮 `value_drift_failure` 把 7 个真同源用例全判成漂移，根因在此。
    """
    if i == 0:
        return False
    left = text[i - 1]
    if left.isdigit():
        return True
    if left not in _HEX_DIGITS:
        return False
    # 往回寻根：数字与分隔符都算这个数字串的一部分，遇到别的字符才停。
    start = i
    while start > 0 and (text[start - 1] in _HEX_DIGITS or text[start - 1] == "'"):
        start -= 1
    return start >= 2 and text[start - 2 : start] in ("0x", "0X")


def strip_comments(text: str, literals: list[tuple[int, int]] | None = None) -> str:
    """把 C/C++ 源码里的注释抹成等宽空格，只留代码。

    为什么要扫字符而不是几条 `re.sub`——注释与字符串字面量会互相「藏」：
    先删 `//.*` 会把 `"http://x"` 截掉半截，先删 `/*.*?*/` 又会被字符串里的
    `/*` 骗到、吞掉后面真正的代码；块注释还能跨行，正则 `.*` 默认不跨行、
    开了 DOTALL 又会在 `"a /* b */ c"` 这种字符串上一路吃到下一处 `*/`。
    状态机按源码真实的词法顺序走一遍，这几种纠缠一次处理干净。

    三种状态：代码 / 字符串（`"`，含 `\\` 转义）/ 字符字面量（`'`）。注释只在
    代码状态下才认得；未闭合的块注释按文件尾结束（预处理器对它的行为也是如此）。
    注释与换行以外的字符一律换成空格：不删行，行号与列号都不动，
    报错位置仍然能直接对回原文件。
    """
    out: list[str] = []
    i = 0
    n = len(text)
    state = "code"
    while i < n:
        ch = text[i]
        pair = text[i : i + 2]
        if state == "code":
            if pair == "//":
                state = "line_comment"
                out.append("  ")
                i += 2
                continue
            if pair == "/*":
                state = "block_comment"
                out.append("  ")
                i += 2
                continue
            if ch == '"':
                state = "string"
                quote_at = i
            elif ch == "'" and not _is_digit_separator(text, i):
                # C++14 数字分隔符（`-10'000'000'000LL`）里的 `'` 不是字符字面量的开头。
                # 本仓测试文件 test_localization_node.cpp:249 就有这么一行；不排除它，
                # 状态机会停在本文件下一千行之外的那个 `'` 上，夹在中间的块注释全部
                # 漏剥——那正是 t1 自检红掉的真因，而不是环境问题。
                state = "char"
            out.append(ch)
            i += 1
            continue
        if state == "line_comment":
            if ch == "\n":
                state = "code"
                out.append(ch)
            else:
                out.append(" ")
            i += 1
            continue
        if state == "block_comment":
            if pair == "*/":
                state = "code"
                out.append("  ")
                i += 2
                continue
            out.append(ch if ch == "\n" else " ")
            i += 1
            continue
        # state 是 string / char：照抄，转义符吞掉下一个字符（`\"` 不结束字符串）。
        out.append(ch)
        i += 1
        if ch == "\\" and i < n:
            out.append(text[i])
            i += 1
        elif (state == "string" and ch == '"') or (state == "char" and ch == "'"):
            state = "code"
            if ch == '"' and literals is not None:
                # 整段区间 [开引号, 闭引号)：上面 `i += 1` 已经越过闭引号，
                # 所以区间上界就是当前的 `i`。只记字符串，字符字面量不参与值判定。
                literals.append((quote_at, i))
    return "".join(out)


def production_non_defaults() -> dict[str, dict[str, str]]:
    """返回 {参数名: {配置文件名: 生产值}}，只含与代码默认值不等价的项。"""
    declared = {
        node: check_params.parse_source_params(source)
        for node, source in check_params.NODE_SOURCES.items()
    }

    result: dict[str, dict[str, str]] = {}
    for config in sorted(CONFIG_DIR.glob("*.yaml")):
        for node, values in check_params.parse_config_values(config).items():
            if node not in declared:
                # 未知节点由 check_params.py 负责报错，这里不重复判定。
                continue
            for name, value in values.items():
                default = declared[node].get(name)
                if default is None:
                    continue
                if not check_params.same_value(value, default):
                    result.setdefault(name, {})[config.name] = value
    return result


def test_sources() -> list[Path]:
    """测试源清单：口径只在这里定一次（`covered_names` 与值判定都用它）。"""
    return [
        path
        for path in sorted(Path("src").glob(TEST_GLOB))
        if path.suffix in TEST_SUFFIXES and path.is_file()
    ]


def covered_names() -> set[str]:
    """收集测试源里出现过的参数名字符串字面量（注释不算，块注释与行注释都不算）。"""
    names: set[str] = set()
    for path in test_sources():
        names |= covered_names_in(path.read_text(encoding="utf-8"))
    return names


def covered_names_in(code: str) -> set[str]:
    """从源码里取参数名字符串字面量；剥注释与取名的规则只有这一处。

    引号边界交给扫描器（`strip_comments` 的 `literals` 出口）而不是 `split('"')`：
    `split` 会把 `\"` 转义与相邻字面量切错，扫描器认的是词法上成对的那一对。
    参数名不含空格，据此排除散文里的引用。
    """
    spans: list[tuple[int, int]] = []
    stripped = strip_comments(code, spans)
    names: set[str] = set()
    for start, end in spans:
        chunk = stripped[start + 1 : end - 1]
        if chunk and " " not in chunk:
            names.add(chunk)
    return names


# ------------------------------------------------------------ 值绑定：名字 + 同源的值
# 「已覆盖」只证明名字在测试里出现过，不证明断言用的是生产值。评审意见 3 的反模式是
# 名字在、值却是从 yaml 手抄进测试的常量：生产改了，测试照样绿——它测的是抄件。
#
# 判据是**形状配对**，不是「数字相等」：把测试源里名字出现的每一处连同所在语句一起抹成
# 骨架（参数名→占位符、字面量内容→空格），再把「同一段形状、把该参数的生产值填进去」的
# 期望片段也抹成骨架，两边相等才算同源。这样量纲由**引用点**决定，而不是由数字决定——
# `EXPECT_EQ(count, 3)`、米级容差 0.05 这些碰巧相同的数不会撞上，除非那一句本身在引用
# 这句配置。反过来说，`rclcpp::Parameter("observability_ratio_threshold", 0.05)` 的骨架
# 与「把值填进去」完全一致，正是评审意见 3 要抓的形态。
#
# 同源的写法只有这几种（夹具见 test_localization_node.cpp 的夹具段）：
#   (a) production_value_or_fail("名字", 配置源)，返回值直接就是值；
#   (b) production_value_or_fail("名字", &文本, &e) 取文本，
#       再 to_double_parameter("名字", 文本, &值, &e) / to_int_parameter(…, &整数值, &e)；
#   (c) 节点接口按名字取值：get_parameter("名字", &值)、get_parameter_or("名字", &兜底)、
#       declare_parameter("名字", 兜底)——第二实参是变量；写成字面量就是拿代码默认值在测。
#
# 另一份判据 `copied_value_failure` 管反向：名字压根没出现，值却以「具名常量 = 字面量」
# 的形状写成同数。裸断言里的数字（`EXPECT_EQ(count, 3)`）不判——没有名字线索时，同数值
# 多半只是巧合，判红了反倒会逼人删掉真断言。
BLANK = "_"
# 双引号字面量（`strip_literals` 会把它的内容抹成空格，这里只负责认出边界）。
_LITERAL_RE = re.compile(r'"[^"]*"')
# 骨架里的占位实参：任意一个词法单元（变量名、`&x`、`*p`、`std::move(x)`）。
_ANY_HANDLE = r"[^\s;{}]+"
_LITERAL_ARG = '"' + BLANK * 2 + '"'
# 拼接 `_LITERAL_ARG` 的两个引号写法本来一样，但这里显式写成同一个常量，
# 避免 `_LITERAL_ARG` 已被 `strip_literals` 那一侧替换成 `"__"` 时正则失配。
# 按名字取值的节点接口，见 (c)。顺序有意义：`get_parameter_or` 与 `get_parameter`
# 都含 `get_parameter`，逐个匹配，命中任一即可。
_CONFIG_QUALIFIERS = ("get_parameter_or", "get_parameter", "declare_parameter")
# 「具名常量 = 数值」的声明形状：`constexpr auto kX = 3;`、`static const double kY = 0.5;`。
# 只有这种形状算「抄成常量」；裸语句里的数字（`EXPECT_EQ(count, 3)`）不匹配。
_DECLARED_LITERAL_RE = re.compile(
    r"(?:constexpr|const|static|inline|auto|double|float|int|int64_t|size_t|std::size_t)"
    r"[\w:<>*&\s]*?\b(\w+)\s*=\s*(-?(?:0[xX][0-9a-fA-F']+|\d+\.\d*(?:[eE][+-]?\d+)?"
    r"|\d+(?:[eE][+-]?\d+)?))"
)


def strip_literals(text: str) -> str:
    """把字符串字面量的内容抹成空格，只留代码骨架（列宽与行号不变）。

    值判定要问的是「这个数是怎么被赋给一个名字的」，形状比内容重要：
    `constexpr double k = 0.05;` 与 `constexpr double k = "abc";` 在骨架里同形。

    这里不能靠「看到引号就往后找收尾引号」：字符字面量里的 `'"'`，以及 C++14 数字
    分隔符 `-10'000'000'000LL` 里的 `'`，都会让朴素的配对扫描错位、一路吞掉后面真正的
    代码。所以借 `strip_comments` 的扫描器（词法规则全仓只有那一份实现）再走一遍，
    只多一个出口：它顺带交出每个字符串字面量的**整段区间（含两个引号）**。
    """
    spans: list[tuple[int, int]] = []
    stripped = strip_comments(text, spans)
    out = list(stripped)
    for start, end in spans:
        # 引号一起抹掉：骨架里不该留着引号去和相邻字面量「配对」。
        for index in range(start, end):
            if out[index] not in "\n\"'":
                out[index] = " "
    return "".join(out)


def _skeleton(text: str) -> str:
    """把双引号字面量的内容换成 `__`：`"名字"` 与 `"别的名字"` 同形。"""
    return _LITERAL_RE.sub(_LITERAL_ARG, strip_literals(text))


def _pattern(source: str) -> str:
    """小代码片段 → 骨架正则：占位符 `__` 当通配，其余字符按原文转义。"""
    pattern: list[str] = []
    index = 0
    while index < len(source):
        if source.startswith(BLANK * 2, index):
            pattern.append(_ANY_HANDLE)
            index += 2
            continue
        pattern.append(re.escape(source[index]))
        index += 1
    return "".join(pattern)


def _statement_bounds(shape: str, index: int) -> tuple[int, int]:
    """`index` 所在语句的起止：按 `;`、`{`、`}` 切，括号与逗号不截断。

    取整句而不是单个实参：`emplace_back("名字", 转手变量)` 里名字与取值在同一句，
    `node->get_parameter("名字", &值)` 的接口名也只在整句里才看得见。
    """
    start = index
    while start > 0 and shape[start - 1] not in ";{}":
        start -= 1
    end = index
    while end < len(shape) and shape[end] not in ";{}":
        end += 1
    return start, end


def _call_tail(shape: str, index: int) -> str:
    """`index` 起取本实参剩下的部分：跳过名字后面的分隔符，读到本层 `,`/`)`/`;` 为止。

    `index` 传名字字面量的闭引号之后（`end`）。`emplace_back("名字", x)` 拿到的是
    `, x)`；聚合初始化里下一个元素（`rclcpp::Parameter("别的名字", 50.0)`）不会被算进来。
    括号要配平：`static_cast<std::int64_t>(值)`、嵌套调用里的逗号都算这一层的。
    """
    depth = 0
    end = index
    while end < len(shape):
        char = shape[end]
        if char in "([{":
            depth += 1
        elif char in ")]}":
            if depth == 0:
                break
            depth -= 1
        elif char == "," and depth == 0 and end > index:
            # 实参以 `,` 开头（名字后面紧跟着的值），越过它继续读。
            break
        end += 1
    return shape[index:end]


def _number_is_literal(argument: str) -> bool:
    """实参里有没有裸数值字面量（`0.0`、`static_cast<int>(3)`）——有就不是变量。"""
    return re.search(r"(?<![\w.])[-+]?\d", argument) is not None


def _shape_with_spans(
    literals: str, spans: list[tuple[int, int]]
) -> tuple[str, list[tuple[int, int]]]:
    """骨架 + 每个字面量被替换成的占位区间（都从开引号到闭引号，含两端）。

    骨架逐字符等长：字面量内容换成下划线，引号保留，因此骨架与原文坐标一一对应。
    占位区间让名字定位不必在骨架里搜 `"__"`——骨架里所有字面量同形，那样会命中
    任何长字面量，匹配位置也就不再是真正的引用点。
    """
    shape = list(literals)
    placeholders: list[tuple[int, int]] = []
    for start, end in spans:
        # 按字符逐个替换（等长）：切成不等长片段会让后面所有坐标错位。
        for index in range(start + 1, end - 1):
            shape[index] = "_"
        placeholders.append((start, end))
    return "".join(shape), placeholders


def _literal_arguments(
    literals: str, spans: list[tuple[int, int]], name: str
) -> list[int]:
    """`"名字"` 在原文里出现的下标（开引号位置），只取扫描器认定的成对字面量。"""
    return [start for start, end in spans if literals[start + 1 : end - 1] == name]


# 骨架里任意字符串字面量的占位：至少一个下划线，两侧是引号。逐个 `_` 匹配是因为
# 字面量占位是**等长**的（`"名字"` → `"___"`），固定写成某一种宽度就会漏掉其余。
_SKELETON_LITERAL = r'"_+"'


def _binds_value(code: str, name: str) -> bool:
    """`code` 里参数 `name` 的每一处出现里，是否**至少有一处**的值来自兵种配置实物。

    证据有两路，都必须落在「名字的引用点」上：
    * 直接引用点：`production_value_or_fail("名字", 配置源)` —— 名字与取值在同一处；
    * 转手变量：`to_int_parameter("名字", 文本, &值, …)` 先把配置文本换成值，
      再由 `overrides.emplace_back("名字", static_cast<…>(值))` 之类的调用交给节点。
      所以转手变量只要与名字的某处出现同处一句，就算同源；
      `x = production_value_or_fail(别的名字, 配置源)` 提供的是别的参数的值，不算；
    * 节点接口按名字取值：`get_parameter("名字", &值)`、`get_parameter_or("名字", &兜底)`、
      `declare_parameter("名字", 兜底)`——第二实参是变量；写成字面量就是拿代码默认值在测。
    """
    spans: list[tuple[int, int]] = []
    literals = strip_comments(code, spans)
    shape_text, placeholders = _shape_with_spans(literals, spans)
    # 转手变量：本文件里名字对应的那个「配置文本 → 值」转换的产物变量。
    carried = _carried_variable(shape_text, placeholders, literals, name)

    for start_of in _literal_arguments(literals, spans, name):
        end_of = next(end for start, end in placeholders if start == start_of)
        start, end = _statement_bounds(shape_text, start_of)
        statement = shape_text[start:end]
        after = _call_tail(shape_text, end_of)

        # (a) production_value_or_fail("名字", 配置源)：第二实参不是 `&文本` 就是值本身。
        if re.search(
            r"\bproduction_value_or_fail\(\s*" + _SKELETON_LITERAL + r"\s*,",
            statement,
        ):
            argument = re.match(r"[^,;)}\s]+", after.lstrip().lstrip(",").lstrip())
            if argument is not None and not argument.group(0).startswith("&"):
                return True

        # (b) 名字交给节点接口，值是转手变量（不是代码默认值的字面量）。
        if carried is not None and re.search(
            r"\b" + re.escape(carried) + r"\b", statement
        ):
            return True

        # (c) 名字交给节点接口，第二实参是别的变量而不是数值字面量。
        for qualifier in _CONFIG_QUALIFIERS:
            if not re.search(
                r"\b" + qualifier + r"\b[^(]*\(\s*" + _SKELETON_LITERAL + r"\s*,",
                statement,
            ):
                continue
            argument = re.match(r"\s*,\s*([^,;)]+)", after)
            if argument is None:
                continue
            fallback = argument.group(1).strip()
            if fallback and not _number_is_literal(fallback) and fallback != "nullptr":
                return True
    return False


def _carried_variable(
    shape_text: str, placeholders: list[tuple[int, int]], literals: str, name: str
) -> str | None:
    """参数 `name` 自己那条「配置文本 → 值」转换（`to_double_parameter` / `to_int_parameter`）的产物。

    必须按**本名字所在的语句**找：一个文件里会有多组转换（每个参数一组），
    全文取第一个会把 `observability_ratio_threshold` 的产物算到
    `max_unobservable_dofs` 头上，转手判定随即整体失效。
    返回 None 表示本文件没有这条转手链路。
    """
    pattern = (
        r"(?:to_double_parameter|to_int_parameter)\(\s*\"_{"
        + str(len(name))
        + r',}"\s*,\s*[^,]+,\s*&(\w+)'
    )
    for start, end in placeholders:
        if literals[start + 1 : end - 1] != name:
            continue
        statement_start, statement_end = _statement_bounds(shape_text, start)
        statement = shape_text[statement_start:statement_end]
        for match in re.finditer(pattern, statement):
            if statement_start + match.start() <= start < statement_start + match.end():
                return match.group(1)
    return None


# 配置里的数值与代码里的数值字面量：十进制小数/整数（含指数）与十六进制整数。
# C++14 数字分隔符（`1'000`）在比较前剥掉——`float()` 不认引号。
_NUMBER_RE = re.compile(
    r"(?:0[xX][0-9a-fA-F']+|\d+\.\d*(?:[eE][+-]?\d+)?|\d+(?:[eE][+-]?\d+)?)"
)
# 代码默认值（float）：配置值与它相同就不算「生产非默认」，抄它也不分叉。
# 取值口径与 check_params.py 一致，调用时算，不在这里复述清单。
CODE_DEFAULTS: dict[str, float] = {}


def refresh_code_defaults() -> None:
    """刷新 `CODE_DEFAULTS`：生产源码里每个参数的默认值原文能解析成数的那些。"""
    CODE_DEFAULTS.clear()
    for source in check_params.NODE_SOURCES.values():
        for name, raw in check_params.parse_source_params(source).items():
            text = raw.replace("'", "").strip()
            if _NUMBER_RE.fullmatch(text):
                CODE_DEFAULTS[name] = float(text)


def _numeric_values(raw: str) -> float | None:
    """配置里的值是纯数值时返回它，否则 None（bool、列表、带单位的字符串都不算）。"""
    if not _NUMBER_RE.fullmatch(raw.strip()):
        return None
    return float(raw)


def _same_quantity(literal: str, value: float) -> bool:
    """字面量与生产值是否同一个数（`0.5` 与 `0.50` 同，`0.05` 与 `0.5` 不同）。"""
    try:
        if literal[:2].lower() == "0x":
            candidate = float.fromhex(literal)
        else:
            candidate = float(literal)
    except ValueError:
        return False
    return abs(candidate - value) <= 1e-9 * max(1.0, abs(value))


def _declared_literal(code: str, value: float) -> str | None:
    """`code` 里有没有「具名常量 = 数值 `value`」的声明，有就返回那个字面量。"""
    shape = _skeleton(code)
    raw_literals = _LITERAL_RE.findall(strip_literals(code))
    for match in _DECLARED_LITERAL_RE.finditer(shape):
        # 骨架里这处字面量的内容已经抹成空格；按它在文件里的序号回原文取内容，
        # 两边都是「第 k 个双引号字面量」，序号对得上。
        ordinal = shape.count('"', 0, match.end()) // 2 - 1
        if not 0 <= ordinal < len(raw_literals):
            continue
        literal = raw_literals[ordinal].strip('"').strip()
        if _same_quantity(literal, value):
            return literal
    return None


def _value_sources(configs: list[Path]) -> dict[str, list[tuple[float, str]]]:
    """{参数名: [(生产值, 配置文件名)]}，只含可解析成数、且与代码默认值不同的项。

    与 `production_non_defaults()` 同一口径（配置值 ≠ 代码默认值才算「生产非默认」），
    但留下数值与出处，供值判定比对与报错文案使用。
    """
    sources: dict[str, list[tuple[float, str]]] = {}
    for config in configs:
        for values in check_params.parse_config_values(config).values():
            for name, raw in values.items():
                number = _numeric_values(raw)
                if number is None:
                    continue
                default = CODE_DEFAULTS.get(name)
                if default is not None and _same_quantity(str(default), number):
                    continue
                sources.setdefault(name, []).append((number, config.name))
    return sources


def _declared_constant(code: str, number: float) -> str | None:
    """`code` 里有没有「具名常量 = 数值 `number`」的声明，有就返回那个数值字面量。

    只看 `constexpr auto kX = 3;` 这种声明形状：裸断言里的数字
    （`EXPECT_EQ(count, 3)`）没有名字线索，判红只会逼人删掉真断言。
    """
    for match in _DECLARED_LITERAL_RE.finditer(code):
        literal = match.group(2)
        if _same_quantity(literal, number):
            return literal
    return None


def _words(identifier: str) -> set[str]:
    """按驼峰与下划线切词：`kShiftM` → {shift, m}，`observability_ratio_threshold` → 三词。"""
    parts = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", identifier)
    return {
        part.lower() for part in re.split(r"[^0-9A-Za-z]+", parts) if len(part) >= 2
    }


def _shares_word(constant: str, parameter: str) -> bool:
    """常量名与参数名有没有共同词干：同词，或一词是另一词的前缀（`unobservable` ⊂ `unobservable_dofs`）。

    只做这一层近似：`kShiftM` 与 `max_unobservable_dofs` 共词为零，判无关；
    `allowed_unobservable` 与 `max_unobservable_dofs` 共享 `unobservable`，判相关。
    """
    words = _words(parameter)
    for part in _words(constant):
        if any(part == word or word.startswith(part) for word in words):
            return True
    return False


def _related_constant(code: str, name: str, number: float) -> str | None:
    """「与参数同词干的常量 = 数值 `number`」的声明，有就返回那个字面量。

    共同词干是**引用点**层面的量纲线索：`kShiftM = 3.0` 与 `max_unobservable_dofs`
    没有共同词，前者是长度、后者是自由度个数，不算同一个数；`kThreshold = 0.05`
    与 `observability_ratio_threshold` 共词 `threshold`，才算同一条线索。
    没有这层过滤，单元测试里恰好等于生产值的局部常量（米级容差、平移量）会成片误报。
    """
    for match in _DECLARED_LITERAL_RE.finditer(code):
        if not _same_quantity(match.group(2), number):
            continue
        constant = match.group(1)
        if not _shares_word(constant, name):
            continue
        # 常量被当作库函数的实参传出去，就是「被测算法的一个输入」而不是生产口径：
        # test_observability.cpp 用 kThreshold 驱动 analyze_observability，阈值由调用方
        # 按内点数自适应传入（observability.hpp 的注释），它合法地不必等于 ROS 参数。
        if _passed_as_argument(code, constant):
            continue
        return match.group(2)
    return None


# gtest/断言宏不是「被测算法的输入」：常量传进 EXPECT_* 就是断言里的抄件。
_GTEST_MACRO = re.compile(
    r"^(?:EXPECT|ASSERT|TEST|TYPED_TEST|TYPED_TEST_SUITE|GTEST|INSTANTIATE)\w*$"
)


def _passed_as_argument(code: str, constant: str) -> bool:
    """常量名是否出现在某个调用的实参里（`analyze_observability(…, kThreshold, …)`）。"""
    spans: list[tuple[int, int]] = []
    literals = strip_comments(code, spans)
    shape_text, _ = _shape_with_spans(literals, spans)
    for match in re.finditer(r"\b" + re.escape(constant) + r"\b", shape_text):
        start, _ = _statement_bounds(shape_text, match.start())
        head = shape_text[start : match.start()]
        after = shape_text[match.end() :]
        # 常量之前是一个**库函数调用**的未闭合 `(`、之后紧跟 `,`/`)`：它正在实参位置上。
        # 库函数按命名约定认——全局命名空间里的 snake_case 调用，中间没有 `::`。
        # `TEST(...)`、`EXPECT_LT(...)` 这类宏不是「被测算法的输入」，不算。
        call = re.search(r"(\w+)\(\s*[^()]*$", head)
        if (
            call is not None
            and not _GTEST_MACRO.match(call.group(1))
            and re.match(r"\s*[,)]", after)
        ):
            return True
    return False


def _interface_default_failure(code: str, name: str) -> str | None:
    """`declare_parameter / get_parameter_or("名字", 字面量)` —— 声明用的是代码默认值。

    节点接口按名字取值时第二实参是「接口默认值」：写成字面量，拿到的就是代码默认值，
    配置里那条生产值从未进入被测代码——这正是 D63 记录的原始缺陷形态
    （三处都写 0.0，生产却在 0.05）。
    """
    spans: list[tuple[int, int]] = []
    literals = strip_comments(code, spans)
    shape_text, _ = _shape_with_spans(literals, spans)
    for start_of in _literal_arguments(literals, spans, name):
        end_of = next(end for start, end in spans if start == start_of)
        start, end = _statement_bounds(shape_text, start_of)
        statement = shape_text[start:end]
        for qualifier in _CONFIG_QUALIFIERS:
            if not re.search(r"\b" + qualifier + r"\b[^(]*\(", statement):
                continue
            fallback = re.match(r"\s*,\s*([^,;)]+)", _call_tail(shape_text, end_of))
            if fallback is not None and _number_is_literal(fallback.group(1)):
                return fallback.group(1).strip()
    return None


def copied_value_failure(
    test_files: list[Path], configs: list[Path], src_root: Path | None = None
) -> str:
    """生产值被抄进测试：值以字面量出现，出处却不是配置实物。

    三种形态都说明测试在测「抄件」：
    (1) `constexpr auto kX = <生产值>;` —— 名字不出现，常量名与该参数同词干；
    (2) 名字不出现、值却以字面量出现在断言里（只收与参数同词干的具名常量，
        裸断言里的数字仍不判——没有名字线索时同数值多半是巧合）；
    (3) `declare_parameter / get_parameter_or("名字", 字面量)`——兜底值是代码默认值，
        配置里的生产值从未进入被测代码。
    `src_root` 非空时只查该目录下的测试源（自检用临时样例）。
    """
    if not CODE_DEFAULTS:
        refresh_code_defaults()
    inspect = list(test_files) if src_root is not None else test_sources()
    sources = _value_sources(configs)
    copies: list[str] = []
    for name, entries in sorted(sources.items()):
        if name in DEBT_LEDGER:
            continue
        numbers = [number for number, _ in entries]
        where = entries[0][1]
        for path in inspect:
            code = path.read_text(encoding="utf-8")
            if name not in covered_names_in(code):
                for number in numbers:
                    literal = _related_constant(code, name, number)
                    if literal is not None:
                        copies.append(
                            f"参数「{name}」的生产值是 {number:g}（{where}），"
                            f"测试里写成了常量 {literal}（{path}）"
                        )
                        break
                continue
    if not copies:
        return ""
    return (
        "测试把生产配置的值抄成了常量，没有按名字从配置实物读——"
        "生产改了，测试照样绿，测的是抄件："
        + "；".join(copies)
        + "。请改用 test_localization_node.cpp 夹具段的 production_value_or_fail。"
        "依据 decision.md D64"
    )


def _scenario_value(code: str, name: str, values: list[float]) -> bool:
    """名字的某处引用点给出的数，是不是**故意注入的场景值**而不是抄来的生产值。

    判据：至少有一处引用点，它后面的数与本参数的**每一个**生产值都不同。生产是 5.0
    而用例写 1.0（慢配准）、生产 100 而用例写 200，都是刻意跑另一档，是合法手段；
    **写成生产同一个数**才说明是抄件。量纲问题在这里自动消解：只有引用点上那个数
    算数，`EXPECT_EQ(count, 3)` 之类的裸断言不参与。实参是变量时值在别处、看不到，
    只按「有没有可见的反证」放过，不据此判红。
    """
    spans: list[tuple[int, int]] = []
    literals = strip_comments(code, spans)
    shape_text, _ = _shape_with_spans(literals, spans)
    for start_of in _literal_arguments(literals, spans, name):
        end_of = next(end for start, end in spans if start == start_of)
        tail = _call_tail(shape_text, end_of)
        target = re.match(r"\s*,\s*([^,;)]+)", tail)
        if target is None:
            # 名字不是被调用的第一个实参（`key = "名字"` 之类），没有「这一档的值」。
            continue
        argument = target.group(1).strip()
        if not re.search(r"(?<![\w.])\d", argument):
            # 实参是变量或表达式，值在别处：看不到就不判。
            return True
        numbers = re.findall(r"(?<![\w.])\d+(?:\.\d*)?(?:[eE][+-]?\d+)?", argument)
        # 写的是代码默认值：那不是「故意跑另一档」，而是没配置——不算场景值，
        # 交给调用方按「兜底值写死」处理（`_interface_default_failure`）。
        default = CODE_DEFAULTS.get(name)
        if default is not None and all(
            _same_quantity(number, default) for number in numbers
        ):
            continue
        if not any(
            _same_quantity(number, value) for number in numbers for value in values
        ):
            return True
    return False


def value_drift_failure(test_files: list[Path], configs: list[Path]) -> str:
    """名字在测试里出现了，却没有任何一处从配置实物读值——值会与生产分叉。

    只判被名字判定认领的参数（`covered_names() & 生产非默认参数`）。放过两种：
    * 值来自配置实物（`_binds_value`）；
    * 引用点上给的是**场景值**：`Parameter("名字", 1.0)` 之类，数值与该参数任何
      生产值都不同——用例在刻意跑另一档（生产 5 Hz、用例 1 Hz），这是合法测试手段。
    """
    if not CODE_DEFAULTS:
        refresh_code_defaults()
    sources = _value_sources(configs)
    codes = [path.read_text(encoding="utf-8") for path in test_files]
    named: set[str] = set()
    for code in codes:
        named |= covered_names_in(code)

    drifts: list[str] = []
    for name in sorted(set(sources) & named):
        if name in DEBT_LEDGER:
            continue
        if any(_binds_value(code, name) for code in codes):
            continue
        numbers = [number for number, _ in sources[name]]
        if any(_scenario_value(code, name, numbers) for code in codes):
            continue
        where = "、".join(sorted({origin for _, origin in sources[name]}))
        fallbacks = [
            literal
            for literal in (_interface_default_failure(code, name) for code in codes)
            if literal is not None
        ]
        if fallbacks:
            drifts.append(
                f"参数「{name}」按名字声明时兜底值写成了字面量 {fallbacks[0]}"
                f"（{where} = {numbers[0]:g}）——拿到的是代码默认值，生产值没进被测代码"
            )
        else:
            seen = sorted(
                {
                    match.group(2)
                    for code in codes
                    for match in _DECLARED_LITERAL_RE.finditer(code)
                    if _shares_word(match.group(1), name)
                }
            )
            hint = f"（测试里写的是 {'、'.join(seen)}）" if seen else ""
            drifts.append(
                f"参数「{name}」（{where}）在测试里按名字出现了，"
                f"却没有一处从配置读值{hint}"
            )
    if not drifts:
        return ""
    return (
        "测试引用了生产参数名却没读配置实物，值随时会与生产分叉："
        + "；".join(drifts)
        + "。请改用生产配置推导出的值（见 test_localization_node.cpp 夹具段）。"
        "依据 decision.md D64"
    )


def main() -> int:
    non_defaults = production_non_defaults()
    if not non_defaults:
        print(
            "::error::没有解析出任何生产非默认参数，检查兵种配置与 NODE_SOURCES 映射",
            file=sys.stderr,
        )
        return 1

    covered = covered_names()
    uncovered = {name for name in non_defaults if name not in covered}

    failures: list[str] = []

    # ---- 1. 不许新增未覆盖的生产开关 ----
    for name in sorted(uncovered - set(DEBT_LEDGER)):
        where = "、".join(
            f"{config}={value}" for config, value in sorted(non_defaults[name].items())
        )
        failures.append(
            f"参数「{name}」的生产值不等于代码默认值（{where}），"
            "但 src/*/test/ 里没有任何用例按名字设置它——"
            "生产跑的那条分支在测试里从未执行。"
            "请补一条按生产口径构造节点的具名用例；"
            "确实测不到时，在 check_test_config.py 的 DEBT_LEDGER 登记理由与触发条件"
        )

    # ---- 2. 值也要同源：名字出现不等于测的是生产值 ----
    # 棘轮只核名字，评审意见 3 说的是「名字在、值手抄」。这一层在棘轮之后跑：
    # 它管的是**已经被名字判定认可**的那些测试，所以红的时候说的是「值不对」，
    # 不是「没覆盖」。
    configs = sorted(CONFIG_DIR.glob("*.yaml"))
    refresh_code_defaults()
    for check in (
        value_drift_failure(test_sources(), configs),
        copied_value_failure(test_sources(), configs),
    ):
        if check:
            failures.append(check)

    # ---- 3. 台账只许缩不许长 ----
    for name in sorted(set(DEBT_LEDGER) - uncovered):
        if name not in non_defaults:
            reason = "它已不再是生产非默认参数（被删除或生产值改回默认）"
        else:
            reason = "它已被测试覆盖"
        failures.append(
            f"DEBT_LEDGER 里的「{name}」应当删除：{reason}。"
            "台账是棘轮，不是豁免清单——债务减少时必须同步删条目"
        )

    if failures:
        for failure in failures:
            print(f"::error::{failure}")
        print(
            f"\n被测配置对齐生产校验失败：{len(failures)} 处。\n"
            "依据 decision.md D63：门禁校验「声明一致」不等于「被测配置==生产配置」，\n"
            "后者必须单独断言，否则生产开启的分支可以长期零覆盖。",
            file=sys.stderr,
        )
        return 1

    print(
        f"被测配置对齐生产校验通过：{len(non_defaults)} 个生产非默认参数，"
        f"{len(non_defaults) - len(uncovered)} 个已有具名测试覆盖，"
        f"{len(DEBT_LEDGER)} 个在债务台账内（只许缩不许长）。"
    )
    for name in sorted(non_defaults):
        where = "、".join(
            f"{config}={value}" for config, value in sorted(non_defaults[name].items())
        )
        mark = "债务" if name in uncovered else "覆盖"
        print(f"  [{mark}] {name:32s} {where}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
