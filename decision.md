# 关键工程决策日志

> 记录 fork patch、换版本、**破坏性接口变更**、架构取舍。
> 格式见 `foray_docs/repository_structure.md` §7.2。
>
> 本文件自定的补充约定（2026-10-30）：条目之间用 `---` 分隔；`Context` / `Decision` / `Reason`
> 必填，`Alternatives` / `Rejected` / `Evidence` / `Consequences` / `Status` 按需。
> **编号只增不重排**：条目作废时保留原号并标 `Status: superseded by Dxx`，空号同样保留
> （D17 的缘由见 D18 编号说明）。决策只在这里写一次——`README.md` / `plan.md` / `tree.md`
> 需要时引用编号，不复述理由。

---

## Decision

Date: 2026-02-19

Context: 本仓从 0 初始化。需要确定它在整体架构中的位置与依赖边界。

Decision: 本仓定位为 **L3** 层，owner 角色为「导航」，
依赖层级 X2、L1、L2。

Reason:
- 切分判据 C1–C6 见 `foray_docs/repository_structure.md` §1
- 粒度结论：**一个仓 = 一个团队角色 + 一个变更率档位**
- **安全关键**——激光只做定位，构成单点故障

Alternatives:
- 并入相邻仓（减少仓库数量，但违反团队边界或变更率差异）

Rejected:
- 按 ROS 2 package 粒度切仓 —— 会导致版本矩阵地狱
- 按分层机械切仓 —— 会切断团队边界（Conway）

---

## D1 定位服务对位姿源解耦

Date: 2026-10-25

Context: 3v3 中哨兵装 MID360，步兵/重装无雷达，由里程计/视觉提供位姿；
后续还要接 UWB、视觉位姿。

Decision: 核心健康契约 `LocalizationState` 与位姿源无关，统一以
`source`（`SENTRY_LIDAR` / `EXTERNAL_ODOM`）区分；`diesel_localization_core`
不依赖任何 ROS 类型。

Reason:
- 下游（导航/决策/视觉）只消费统一契约，不关心来源
- 步兵/重装可复用同一状态机与新鲜度/失效逻辑

Alternatives:
- 为每兵种单独定义消息/节点

Rejected:
- 让下游按话题名猜来源——会把兵种差异泄漏到所有消费者

---

## D2 point_lio 只做里程计，配准独立成层

Date: 2026-10-25

Context: point_lio 支持先验 PCD，但每帧在 LIO 内更新地图会与「固定先验地图」目标冲突，
且赛时不允许在线 SLAM。

Decision: `point_lio` 只输出 `odom → lidar`；`diesel_localization_map` 独立做
先验地图 GICP（5 Hz），`diesel_localization_ros` 合成 `map → odom`。

Reason:
- 先验地图保持只读，避免漂移污染与资源竞争
- 配准频率与 LIO 解耦，可单独限流/降级
- 失效时能明确区分「LIO 漂移」与「配准失败」

Alternatives:
- point_lio 内置先验 PCD 直接输出 map 位姿
- LIO-SAM / FAST-LIO2 整栈替换

Rejected:
- 内置先验 PCD 在长走廊/大场景退化，且无法独立观测配准质量
- 整栈替换会牵动点云预处理与 IMU 标定，超出本期

---

## D3 首版固定出生点 + 手动 Relocalize，不做自动全局重定位

Date: 2026-10-25

Context: 2027 3v3 场地 12 m × 8 m，出生点固定；自动全局重定位需要地点识别/描述子，
增加启动时间与误匹配风险。

Decision: 启动用 `initial_pose` 固定初值；丢失后通过
`/localization/relocalize` 服务注入初值并回到 `INITIALIZING`。
自动全局重定位（ONNX Scan Context）为可选 P2，默认关闭。

Reason:
- 赛时确定性优先；固定出生点可把「初始化」变成可复现步骤
- 手动重定位责任明确，便于操作手/裁判流程配合

Alternatives:
- 启动即自动全局重定位
- 依赖 UWB/视觉给初值

Rejected:
- 自动重定位误匹配会静默给出错误位姿，违背安全关键原则
- UWB/视觉初值作为增强，不作为首版依赖

---

## D4 地图资产 = 3D PCD + 2D 栅格 + manifest

Date: 2026-10-25

Context: 下游态势融合需要 2D 栅格，配准需要 3D 点云；两者若分别建图会坐标系不一致。

Decision: 同一次建图投影出 2D 栅格；manifest 记录版本、`frame_id`、`origin`、
`resolution`、`width/height`、PCD/栅格 sha256、建图时间与来源。
PCD/PGM 不入 git，按 manifest 分发。

Reason:
- 保证「同源、同坐标系、同原点」
- sha256 可在启动时强校验，防止地图/参数错配

Alternatives:
- 2D 与 3D 分别建图
- 地图直接入 git

Rejected:
- 分别建图会产生不可检测的错位
- 大文件入 git 违反仓库约定

---

## D5 场地坐标原点 = 场地中心

Date: 2026-10-25

Context: 规则未定义坐标原点；各队常以出生点/机器人启动位置为原点，导致机间坐标不共享。

Decision: `map` 原点为**场地中心**，`+X` 红方 → 蓝方，`+Y` 红方左侧，`+Z` 向上；
2D 栅格 `origin` 为左下角像素在 `map` 系的位置。

Reason:
- 机间共享坐标的前提；与规则场地尺寸（12 m × 8 m）对齐
- 红蓝对称，便于镜像/换边

Alternatives:
- 以红方出生点为原点
- 以机器人启动位置为原点

Rejected:
- 出生点/启动位置因兵种和操作而异，无法作为全队契约

---

## D6 动态物体 = 配准残差聚类，无标号

Date: 2026-10-25

Context: 赛时动态物体包括敌方机器人、裁判系统道具等；语义分割需要训练数据与算力。

Decision: 对配准后残差点做体素/欧氏聚类，输出质心、尺寸、点数、置信度，
**不输出类别**；用持续时间与「允许动态区域」标注抑制地图过期/反光噪声。

Reason:
- 无需训练、对任意障碍有效，CPU 可实时
- 无标号避免下游误用类别，由决策层结合视觉再分类

Alternatives:
- 训练点云语义分割
- 直接减去队友广播位姿

Rejected:
- 语义分割数据/算力成本高，且赛场外观域差异大
- 队友位姿只能去掉己方，不能覆盖敌方/道具

---

## D7 输入用标准 ROS 话题，平台 HAL 由 X3 桥接

Date: 2026-10-25

Context: `diesel_platform` 目前只有 HAL C++ 库，没有 ROS 节点；本仓需要可独立构建。

Decision: 本仓订阅标准 `sensor_msgs/PointCloud2` / `nav_msgs/Odometry`；
平台 HAL → ROS 的桥接由 X3（diesel_robots/装配根）提供。`scan_adapter` 负责
frame/stamp/字段校验，不直接链接 HAL。

Reason:
- 本仓可独立 colcon build/test，不被平台进度阻塞
- 标准消息便于录包回放与仿真

Alternatives:
- 直接链接 `diesel_platform` HAL 并自带驱动节点

Rejected:
- 会把驱动/设备生命周期耦合进定位层，违反分层

---

## D8 消息过渡期放在 diesel_localization_ros，后续迁 X1

Date: 2026-10-25

Context: `diesel_interfaces` 当前无 `package.xml`/rosidl，且不在本仓可写范围；
定位层开发不能因此停摆。

Decision: 首版 `LocalizationState` / `MapMeta` / `DynamicObstacle(Array)` /
`Relocalize` 定义在 `diesel_localization_ros/msg|srv`，字段与 X1 0.2.0 对齐；
X1 落地后迁移并保留兼容别名。

Reason:
- 解除跨仓阻塞，先打通技术链
- 字段设计按契约评审，迁移成本可控

Alternatives:
- 等 X1 提供消息后再开发
- 只用标准消息 + diagnostic_msgs 承载健康字段

Rejected:
- 阻塞关键路径
- 标准消息无法表达状态/置信度/age 的强类型契约

---

## D9 首版 GICP 后端用 PCL，内置 ICP 兜底

Date: 2026-10-25

Context: `small_gicp` 未在 `diesel_ws` pin，且无 rosdep key；PCL 在 ROS 2 Humble
环境稳定可用，CI 可直接安装。

Decision: `diesel_localization_map` 定义 `Aligner` 接口；
本次实现 `IcpAligner`（内置点到点 ICP：角点网格最近邻 + SVD 位姿更新，
带内点率/平均残差/fitness 评估）作为默认后端；
`small_gicp` 与 PCL GICP 作为后续可插拔后端，通过同一接口接入。

Revision (2026-10-25): 实现期本机与 CI 构建环境均无 PCL，`DIESEL_WITH_PCL`
未落地。为避免未验证代码进入关键路径，先交付可测试的内置 ICP，并保留
`Aligner` 抽象；赛前实测若需要 GICP 精度，再接 PCL/small_gicp 后端。

Reason:
- 保持 CI 与本地可构建，不把未 pin 的第三方塞进关键路径
- 接口不变，后续换 small_gicp/PCL 不影响上层
- 内置 ICP 可被合成点云回归测试覆盖，当前测试全绿

Alternatives:
- 立即 vendor small_gicp 源码
- 只用内置 ICP

Rejected:
- 第三方源码入库增加升级/审计成本，且与 diesel_ws pin 策略冲突
- 内置 ICP 精度不足，不能作为赛场默认

---

## D10 ONNX 重定位可选、默认 OFF；许可证不在本期范围

Date: 2026-10-25

Context: 用户要求计划考虑纯 CPU ONNX Runtime；许可证问题用户明确暂不考虑。

Decision: `diesel_localization_place`（2026-10-25 更名为
`diesel_localization_relocalization`，见 D12）用 ONNX Runtime CPU（`DIESEL_WITH_ONNX=OFF` 默认），
不引入 CUDA/TensorRT EP；定位主链不依赖 ONNX。许可证决策移出本期，
`package.xml` 的 `<license>` 暂保持 `TODO`，待组织统一。

Reason:
- 主链确定性优先，可选能力不阻塞交付
- 纯 CPU 满足机载无 GPU 约束

Alternatives:
- 默认启用 ONNX 全局重定位
- 本期同时定许可证

Rejected:
- 默认启用会增加启动时间与误匹配面
- 许可证与代码交付解耦，避免阻塞

---

## D11 仿真闭环放在本仓、但不引入 Gazebo 构建依赖

Status: **superseded by D16**（2026-10-27：仿真闭环与离线工具已整体移出本仓）。
`diesel_localization_sim` / `diesel_localization_tools` / `bringup/config/sim.yaml` /
`docs/simulation.md` / CI `sim-smoke` 均已不存在，删除理由与失去的能力见 D16。

Date: 2026-10-25

Context: M5 HIL 验证需要录包/仿真回放与 ATE/RPE、DEGRADED/LOST 时序验证，但此时无实车、
机载无 GPU，且官方 Gazebo 场景（`rmu_gazebo_simulator` / `pb_rm_simulation`）版本演进快。

Decision: 本仓只提供 `diesel_localization_sim`（真值里程计注入 + 模式化 launch）与
`diesel_localization_tools` 的合成回放/评估脚本；Gazebo 场景与 Mid360 插件不入仓、不进构建
依赖，按 `docs/simulation.md` 外部复现。合成闭环走「先验 PCD 射线投射 → 回放 + 定位节点 →
`eval_trajectory.py` 断言 ATE/OK 占比」，CI `sim-smoke` 无 GPU 可跑；仿真阈值单放
`bringup/config/sim.yaml`，不参与默认实车启动。

Reason: 定位节点只认 `/livox/lidar`、`/aft_mapped_to_init`、TF，既不破 `.diesel-layer` 的
依赖方向，也不破「定位层不感知数据来源」的接口约定；Gazebo 进仓会把渲染/物理依赖带进定位层
构建，与机载无 GPU 约束冲突；仿真阈值又只能初标（无动态物体、无遮挡、多为机械式扫描），
实车结论仍以现场标定为准。

Alternatives: 把 Gazebo 场景与插件 vendor 进本仓；只等实车、暂不做离车验证。
Rejected: vendor 增加升级/审计成本且与 `diesel_ws` pin 策略冲突；无实车期间没有任何可重复
回归，M5 会长期空转。

---

## D12 包布局迁入 src/、重定位包更名

Date: 2026-10-25

Context: 组织统一「仓根 = colcon 空间根、全部包在 `src/`」的布局约定（`foray_docs`
`repository_structure.md` §7.5 待登记），并要求核心包用 `_core`、角色后缀封闭词表。
本仓 7 个包原先平铺在仓根，`diesel_localization_place` 的后缀 `place` 不在词表内。

Decision:
- 7 个包全部迁入 `src/<package>/`，仓根不再有 `package.xml`；
- `diesel_localization_place` → `diesel_localization_relocalization`，同步
  `package.xml`、CMake `project`、命名空间 `diesel::localization_relocalization`、
  头文件目录 `include/diesel/localization_relocalization/`、include guard；
- 类名 `PlaceLocalizer` / `PlaceConfig` 与文件名保持（重定位手段仍是地点识别）；
- CI 新增 `dir-layout` 作业，与 `diesel_platform` 使用同一套规则。

Reason:
- 与组织布局约定一致，`colcon build` / `rosdep install --from-paths src` 语义清晰；
- 「重定位」比「地点识别」更贴合对外语义（服务名已是 `Relocalize`），且 `place`
  不在封闭后缀词表内；
- 改名窗口只有现在：该包尚无下游消费方（已核对 `diesel_localization_bringup`
  不 `find_package` 它），成本最低。

Alternatives:
- 保持平铺布局，只在 `foray_docs` 登记差异；
- 只迁 `src/`，不改包名。

Rejected:
- 平铺布局与组织约定冲突，后续每个仓都要写例外；
- `place` 与 `_relocalization` 并存会造成跨仓命名漂移，越晚改越贵。

---

## D13 Python 目标版本固定为 3.10

Date: 2026-10-25

Context: CI `test-python` 使用 `actions/setup-python` 的 3.10，与 ROS 2 humble 的
系统 Python 一致。首次真实运行中，`ruff --fix` 的 `UP017` 把
`datetime.timezone.utc` 改写成 `datetime.UTC`；后者是 Python 3.11 才引入的别名，
在 3.10 上直接 `AttributeError`，而本地开发机是 3.14，测试全绿，问题只在 CI 暴露。

Decision:
- 仓根新增 `pyproject.toml`，写 `[tool.ruff] target-version = "py310"`；
- 需要 UTC 时使用 `datetime.timezone.utc`，不得使用 `datetime.UTC`。

Reason:
- 让静态检查与自动修复也遵守运行时版本，而不是跟随开发机；
- 目标版本显式声明比逐个违规加 `noqa` 可维护。

Alternatives:
- 只在违规行加 `# noqa: UP017`；
- 把 CI 与运行时升到 3.11+。

Rejected:
- 逐行 `noqa` 无法阻止同类自动修复再次引入 3.11+ API；
- ROS 2 humble 的官方支持版本是 3.10，升级不属于本仓决策范围。

---

## D14 位姿可用性显式化：`LocalizationState.pose_valid`

Date: 2026-10-27

Context: 审计 `docs/audit-2026-10-27.md` B2 指出，`LOST` 下 `publish_state()` 照旧按
`map_to_odom_ * odom_to_base_` 合成一个「看起来很新」的位姿发出去。下游只要不盯 `state`
就会拿过期位姿闭环——正是 README「禁止静默外推」要防的事故。另一种做法是 `LOST` 期间
干脆不发 `LocalizationState`。

Decision:
- `LocalizationState` 新增 `bool pose_valid`；`to_msg_state()` 由健康状态纯映射：
  `OK` / `DEGRADED` 为 `true`，`INITIALIZING` / `LOST` 为 `false`。
- `LOST` 期间**照旧**以 `state_rate_hz` 发布状态（`confidence = 0`、TF `map → odom` 停发），
  但 `pose` 只是最后一次合成值，仅用于 rosbag 复盘。
- README「健康契约」把它写成**强制**约定：下游必须先判 `pose_valid`，`false` 时禁止消费 `pose`。

Reason:
- 停发消息会让下游失去「已经失效」这一事实，只能靠消息超时猜——诊断连续性更差，
  且 `transient_local` QoS 下「最后一次消息」语义不明确；
- 加字段是纯增量改动：消费方都在本仓、随包一起重建（ROS 2 消息类型哈希会变，
  但这是一次全仓统一改动，不像改发布时序那样要下游改控制逻辑）；
- 字段放在 `pose` 之后而非文件末尾，是为了「位姿 + 是否可用」在读定义时相邻；
- 把判据从「状态枚举的语义」压成一个布尔量，下游实现不会写错。

Alternatives:
- `LOST` 下停发 `LocalizationState`，由下游按超时判定失效；
- 只靠 `state != STATE_OK` 隐式表达（不新增字段）。

Rejected:
- 停发消息把「失效」变成不可观测事件，且与 `transient_local` 的语义纠缠；
- 隐式判据正是审计里出事的形式——文档写过「必须检查」，实现却没有单一的检查点。

---

## D15 参数文档由脚本看守：README ↔ `declare_parameter` ↔ 兵种配置

Status: **校验已恢复（D18，2026-10-28）**——原 `check_param_consistency.py` 与其 pytest、
CI `test-python` 作业已随工具包删除（D16），三处一致一度退回 PR 人工核对；
现由 `scripts/ci/check_params.py` + CI 作业 `param-contract` 看守，零第三方依赖，
README 参数表结构保持不变。

Date: 2026-10-27

Context: 审计 B3 实测 README「关键参数」表有 11 个参数名在源码中不存在
（`map_manifest_path`、`registration_rate_hz`、`voxel_size`、`min_cluster_points` …），
`base_frame` 默认值也写成 `base_link`，`tree.md` 还把两个节点入口写成一个文件。
README 是本仓唯一需求来源（AGENTS.md），这类漂移会让下游照文档写配置直接启动失败。

Decision:
- 以实现为准回写 README 参数表：拆成「本地化节点参数（`diesel_localization`，30 项）」
  与「地图服务节点参数（`diesel_map_server`，3 项）」，**一行一个参数名、默认值抄自
  `declare_parameter`**，便于机器解析；
- 新增 `src/diesel_localization_tools/scripts/check_param_consistency.py`，在 CI 的
  `test-python` 作业里断言：README 参数名集合 == `declare_parameter` 集合；兵种配置键
  ⊆ 已声明参数；兵种配置键 ⊇ 已声明参数减去 launch 注入的 `{map_manifest, verify_map_hashes}`；
- 配套 pytest（`test_param_consistency.py`）既跑真实仓库，也用 `tmp_path` 合成仓库证明
  「README 多参数 / 缺参数 / 配置键漂移」三类问题都会让脚本 exit 1。

Reason:
- 文档漂移靠人眼 Review 抓不住（11 个名字错了很久没人发现），只有可执行断言能长期生效；
- 让 README 表格结构化（一行一名）同时降低了人读成本与解析成本；
- 配置允许「多声明 launch 注入项」，所以规则写成子集/超集而不是死板相等，避免过度约束。

Alternatives:
- README 直接由脚本从源码生成（`declare_parameter` 无法提供说明文本，反而更差）；
- 只在 Review checklist 里加一条「记得同步 README」。

Rejected:
- 自动生成会丢掉「为什么是这个默认值」的解释，README 会退化成接口清单；
- checklist 无强制力，审计已经证明这类漂移会长期存活。

---

## D16 移除合成仿真与离线工具，本仓只保留核心定位算法

Date: 2026-10-27

Context: 用户要求「删除本仓库无意义的合成仿真，只保留核心定位算法」（m00001）。
盘点发现仿真不是孤立脚本而是一条闭环：`diesel_localization_sim`（真值里程计注入 +
模式化 launch）、`diesel_localization_tools`（合成场地生成、回放、累积建图、
ATE/RPE 评估、参数一致性校验）、`bringup/config/sim.yaml`、`docs/simulation.md`，
以及 CI 的 `sim-smoke` / `test-python` 两个作业。同时查出 `sim-smoke` 自 M7 起就是
死作业：探测条件写的是仓根 `diesel_localization_sim`，而包已迁入 `src/`，
`-d` 恒为假，作业从未执行过（证据：`local/evidence-strip-sim/ci-sim-smoke-skip-proof.txt`）。

Decision:
- 删除 `src/diesel_localization_sim`（4 文件）、`src/diesel_localization_tools`（18 文件）、
  `src/diesel_localization_bringup/config/sim.yaml`、`docs/simulation.md`、仓根
  `requirements.txt`；`src/` 只保留 `_core` / `_map` / `_ros` / `_relocalization` / `_bringup`。
- CI 只保留真实执行的 4 个作业：`dir-layout` / `lint-python` / `lint-c` / `build-ros2`；
  删除 `sim-smoke`（恒跳过）与 `test-python`（已无 `test_*.py`）。
  `dir-layout` 的豁免词表只留 `*_bringup`。
  > 现况（2026-10-28 起）：CI 为 9 个作业。此处 4 个是当时删减后的最小集，D18 又补了
  > 四道零依赖门禁与 `gate-selftest`；各作业清单以 `.github/workflows/ci.yml` 为准。
- 保留 `pyproject.toml`：`localization.launch.py` 仍是 Python，ruff/black 仍需目标版本 3.10。
- 验证责任重新划分：本仓 CI 断言「可构建 + 可执行文件安装位置 + launch 参数可解析 +
  `colcon test`」，**不**断言定位精度；车下验证改为录制包回放（README「无实车验证」）。

Reason:
- 需求来源只有 README（AGENTS.md），仿真闭环在 README 里是成章节的需求，删除必须同步
  改 README/tree/plan/decision，否则文档成为第二套过时需求。
- `sim-smoke` 恒跳过、`test-python` 无测试可跑：保留只会制造「绿灯假象」，
  与用户要求「修正被全部跳过的 CI」冲突。
- 合成仿真从未驱动过真实决策——它的产物（合成场地、回放包）与实际比赛场地无关，
  维护成本却随源码演进持续存在（审计 A3 就专门修过仿真射线投射）。

Compensation（明确记下失去的能力）:
- 失去 **参数一致性 CI 门禁**（D15）：README ↔ `declare_parameter` ↔ 兵种配置三处
  一致性改由 PR 人工核对。基线已跑过一次（30 + 3 项全等：
  `local/evidence-strip-sim/check_param_consistency.txt`），恢复工具包时必须同时恢复该作业。
  **后续（2026-10-28）**：本欠账已由 D18 以仓级零依赖脚本 `scripts/ci/check_params.py`
  + CI 作业 `param-contract` 补上，不需要恢复已删除的 Python 工具包。
- 失去 **仓内建图与地图校验工具**（`make_map.py` / `validate_map.py` /
  `accumulate_pcd.py`）：地图改在仓外制作，本仓只按 `manifest.yaml` 契约加载并校验 SHA-256。
- 失去 **离车精度回归**（ATE/RPE）：精度验收移到实车与下游仿真仓，本仓不再提供自动化精度断言。
  > 现况（2026-10-30）：承接方 `diesel_simulation` 已建成，并把这条精度验收写成自己的需求 A2
  > （本仓在仿真里 10 s 内状态 `OK`、位置误差 < 0.30 m、朝向误差 < 5°），已取证：首次 `OK`
  > 3.78 s、位姿误差 0.083 m、`yaw` 0.012°，95 s 采样 4737 条状态中 4423 条 `OK` 且零
  > `DEGRADED`/`LOST`。因此本仓的回归通道是「容器内 `colcon test` 跑全套单元测试（2026-10-30
  > 实测 73 tests / 0 failures）+ 需要时跑 A2 整链」，不需要把仿真能力搬回本仓。

Alternatives:
- 保留 `diesel_localization_tools` 只删 `diesel_localization_sim`（用户评估后否决）；
- 保留工具包但删掉其测试与 CI 作业（会留下无测试的 Python 代码，更差）；
- 只修 `sim-smoke` 的 `src/` 前缀让死作业复活（用户目标是删除仿真，不是修仿真）。

Rejected:
- 用户明确选择 C 方案：连离线工具包一起删除，只留五个核心包；
- 修补恒跳过的作业会把它从「假绿」变成「真跑合成闭环」，与删除目标相反。

---

## D18 文档与接口漂移改由零依赖 CI 门禁看守：`scripts/ci/`

Date: 2026-10-28

编号说明：D17 属于并行的另一条工作流（仿真引擎外移），尚未入库；本条目按既定顺序取 D18。

Context: 用户提出「AI 开发越来越快、文件雪崩式膨胀，人类开发者如何维护代码」，讨论后的
结论是：**读不完的代码不要再试图读懂，改为压缩「需要被理解的表面积」**。其中一层是
「文件之间的机械一致性」——这类事实不需要判断力，只需要有人反复核对，正是 AI 生成速度下
最先崩掉的部分。用户据此要求把门禁补上。

D15 已经用一次实证给出了依据：README「关键参数」表与源码、与三份兵种配置之间曾有 11 个
参数名长期不一致，D15、D16 两轮审计之后，tree.md 又漏记 `.clang-format`、`local/` 与
`log/` 还与 tree.md 自己的「记录约束」段互相矛盾。这些都是**人眼 Review 反复扫过却没发现**
的错误——不是因为粗心，而是因为没有人会逐行比对两份长清单。

Decision:
- 新增仓级门禁脚本 `scripts/ci/`，**只用 Python 标准库**，不新增任何依赖：
  - `check_style.py`——LF / UTF-8 / 文件末尾恰好一个换行 / 无行尾空白。
    缩进不在此重复实现：C/C++ 归 `clang-format`（`lint-c`），Python 归 ruff/black。
  - `check_contracts.py`——`msg`/`srv`/`action` 的 SHA-256 快照，`--update` 刷新。
  - `check_params.py`——README 参数表 ↔ `declare_parameter` ↔ `bringup/config/*.yaml`
    三方一致，含跨 `constexpr` 常量解析与缺省值归一化（`0.1` ≡ `0.10`）。
  - `check_tree_doc.py`——`tree.md` 与 `git ls-files` **双向**互为镜像。
- 新增 `contracts.sha256` 快照文件（复用标准 `sha256sum` 格式，可用 `sha256sum -c` 直验）。
- CI 新增 `file-hygiene` / `doc-sync` / `param-contract` / `contract-lock` 四个作业，
  各自独立成 job：红了立刻能从作业名看出是哪条规则被破。
- 新增 `scripts/ci/test_guards.py` 与 CI 作业 `gate-selftest`：向仓库注入 7 种已知缺陷
  （行尾空白 / CRLF / 末尾双空行 / 非法 UTF-8 / msg 字段改名 / README 默认值被改 /
  未记录的被跟踪文件），断言对应门禁真的非零退出，再断言恢复后全部复绿且 `git status`
  无残留。门禁必须能被证明「在坏输入上失败」，否则无法排除它已被改坏。
- 新增 `.gitattributes`（`* text=auto eol=lf` + 二进制后缀列表）：`check_style.py`
  断言 LF，就必须同时在**检出侧**保证 LF。只在检查侧强制，Windows 开发者会看到
  「自己没改过却报红」的 CRLF——文件在 git 里是 LF，工作区却是 CRLF。门禁一旦开始
  误报就会被当成噪音绕过，那还不如不装。二进制后缀列表与 `check_style.py` 的
  `BINARY_SUFFIXES` 一一对应，两处改动必须同步。
- 自检文件命名为 `test_guards.py` 并保持可被 `pytest` 直接收集；自跑（不经 pytest）时
  末尾打印 `[==========] N tests from N test suites ran.` 汇总行。理由：DSH 任务引擎与
  部分 CI 适配器只从 gtest / pytest / ctest 等已知运行器的输出里判定「确实跑了 N 个用例」，
  `python3 某个脚本.py` 不在识别名单内，退出码 0 会被当成「没有测试」。用标准汇总行
  而不是引入 pytest 依赖，既不增加安装步骤，又让自检结果可被自动消费。
- 同步修 tree.md：补 `.clang-format`、`scripts/`、`contracts.sha256`；
  删掉 `local/` 与 `log/` 两行（tree.md 的「记录约束」段本就规定它们不得记录）。

Reason:
- 这四类约束原文都写在 AGENTS.md / README / D15 里，但**只有能被机器执行的那部分才会
  长期生效**。写在文档里的规则，在 AI 高频提交下退化成「写的时候想过」。
- 选零依赖而非恢复 `diesel_localization_tools`（D16 已删除）：门禁的价值在于**任何机器上
  一条命令就能跑**，包括没有装 pyproject 依赖的 CI runner 与 AI agent 的临时容器。
  恢复工具包会把「跑一下门禁」重新变成「先配环境」。
- 双向检查而非单向：只查「文档写了但文件不存在」会漏掉新增未记录（最常见），
  只查「文件存在但文档没写」会漏掉虚构条目。两个方向都要。
- 门禁本身也必须可被怀疑。`sim-smoke` 的先例说明「看起来在跑的检查」可能从未生效；
  一个被削弱成恒绿的门禁比没有门禁更危险——它制造虚假安全感。这就是 `test_guards.py`
  的存在理由：定期证明每个门禁仍会红。
- 明确范围边界：这些门禁只锁**事实与事实之间是否一致**，不锁**设计是否合理**。
  后者仍需要人，也仍需要文档承载意图——门禁是让人把注意力从「抄写是否准确」里解放出来，
  不是取代判断。

Evidence:
- 门禁上线当次即抓到 3 处真实漂移：`tree.md` 漏记 `.clang-format`、漏记 `scripts/` 自身、
  `local/`+`log/` 与其「记录约束」段自相矛盾。这些是 D15/D16 两轮人工审计都漏掉的。
- 故障注入验证（每个场景注入后应红、恢复后应绿，全部符合预期）：
  | 场景 | 门禁 | 结果 |
  |---|---|---|
  | 追加行尾空白 | `check_style.py` | exit=1 |
  | 首行改 CRLF | `check_style.py` | exit=1 |
  | 文件末尾双空行 | `check_style.py` | exit=1 |
  | `LocalizationState.msg` 改字段名 | `check_contracts.py` | exit=1 |
  | README 参数默认值 `0.10`→`0.99` | `check_params.py` | exit=1 |
  | 新增未记录的跟踪文件 | `check_tree_doc.py` | exit=1 |
  | 全部恢复后复跑 | 四个脚本 | exit=0 |
- 门禁自检（`python3 scripts/ci/test_guards.py`）：11 个用例全部符合预期——4 项基线绿、
  7 种缺陷全部被对应门禁抓住、恢复后复绿、测试前后 `git status` 完全一致。
- 耗时：四个门禁脚本合计不超过 10 秒（本机为慢速外挂盘，`user` CPU 时间仅 0.1–0.2 s，
  几乎全为文件读取等待）；`test_guards.py` 因重复调用门禁约 50 秒。
  GitHub Actions 的本地 SSD 上两者都远快于此。

Alternatives:
- 用 pre-commit 框架统一管理钩子——需要每台机器 `pre-commit install`，AI agent 的
  一次性容器里通常没有；CI 才是唯一无法绕过的关口。
- 恢复 `diesel_localization_tools` 并用 pytest 承载这些断言——与 D16 的删除决定冲突，
  且把这些断言绑回一个本该只有算法的包里。
- 只做 Git 本地钩子——本地可 `--no-verify` 绕过，跨机器不同步，保护不了 PR。

Rejected:
- 「只告警不失败」（warning 模式）：D15 的教训正是没人看的规则等于没有规则。
- 让门禁自动修复格式（自动 `--update` 快照、自动重排 README）：会把「接口变了」这件
  需要人判断的事静默吞掉，快照失去全部意义。

状态：已执行（2026-10-28）。`param-contract` 同时补上了 D16 记下的那笔「失去参数一致性
门禁」的欠账，且不再依赖被删除的 Python 工具包。

### 定位专属门禁的 CI 接入

组织仓 [ZQU-Foray/.github#26](https://github.com/ZQU-Foray/.github/pull/26) 移除了单仓工作流。
按 [本仓 Issue #25](https://github.com/ZQU-Foray/diesel_localization/issues/25) 将布局规则和既有检查脚本
接回本仓 CI，公共 lint 和 ROS 2 运行环境继续复用。按 D21 保留独立的无 PCL 全量构建与测试，
用公共 ROS 2 工作流的构建命令输入关闭 PCL。保留门禁自检和零测试结果失败的判定。
输入名以[组织工作流 ci-ros2.yml](https://github.com/ZQU-Foray/.github/blob/1a00e4f183494f5ae778d0fa658015545062eda7/.github/workflows/ci-ros2.yml#L14-L77)
的 `workflow_call.inputs` 为准，`ros2-nopcl` 通过 `ros2-build-run` 传入自定义构建命令，
并以 `require-tests` 保证有测试结果。

---

## D19 一次性分析报告不入库，门禁自检改用专门的探针文件

Context: `docs/audit-2026-10-27.md` 是一次性代码审计快照（P0/P1/P2 问题与修复状态）。
它记录的是「某一天谁查出了什么」，问题修完之后就没有维护价值，却会随仓永久增重；
同时 `scripts/ci/test_guards.py` 一直拿它当 `STYLE_PROBE`（注入缺陷验证风格门禁会红），
于是「不入库」和「门禁自检依赖它」直接冲突。

Decision:
- 日期化的审计/复核报告一律**本地留存、不入库**：`.gitignore` 里按
  `docs/audit-*.md` 与 `src/*/docs/*_AUDIT.md` 这类模式排除；审计的**结论**留在
  `decision.md` 与 `plan.md`，**可复现的判据**留在脚本与 JSON 参数里（如
  `step_measurements.json`），报告文件本身不进仓。
- 门禁自检的注入点改用专门的 [`docs/probe-style.md`](docs/probe-style.md)：
  它没有需求语义，任何门禁都不读它的内容，只服务 `test_guards.py`。

Consequences:
- `tree.md` 与本文件被门禁双向校验，所以探针文件必须同时登记进 `tree.md`；
  删探针等于让风格门禁自测失去落点，CI 会红。
- 已发布的历史提交里仍有那份审计报告，不重写历史；只从当前树移除。

状态：已执行（2026-10-28）。

---

## D20 lint 红灯是契约问题，不是格式洁癖

Date: 2026-10-30

Context: PR #3 首次真实运行 CI（run 40913190187），7 个作业通过，`lint-c`（10 s）与
`lint-python`（13 s）红：
`src/diesel_localization_ros/src/localization_node.cpp:345:42` 与 `:346:72` 报
`code should be clang-formatted [-Wclang-format-violations]`；`ruff` 报 5 次
`EXE001`（Shebang is present but file is not executable），指向 `scripts/ci/` 全部五个脚本。
值得记下的是本地当时的判断：用 clang-format 23.1.4 跑 `--dry-run` 发现 HEAD 版本同样报错，
于是判定「属版本差异、不是本次引入」——**这个判断是错的**。那两行本来就不符合
`.clang-format` 的 `ColumnLimit: 100`，只是本地工具版本的语气不同。

Decision:
- 按 `.clang-format` 重排 `localization_node.cpp:345-346`：条件表达式合并为一行、
  续行与括号对齐（2 insertions / 3 deletions），`clang-format --dry-run --Werror` 归零。
- `scripts/ci/*.py` 五个脚本统一 `chmod 100755`：`check_contracts.py` / `check_params.py` /
  `check_style.py` / `check_tree_doc.py` / `test_guards.py` 都带 shebang，可执行位是它们
  声明的调用方式。
- `test_guards.py` 按 black 格式化（`CONTRACT_PROBE` 注入块与两处 `_mutated(...)` 调用按
  88 列拆行，共 15 行变动），格式化后自检仍 11/11 通过、`black --check` 与 `ruff check .`
  全仓无告警。

Reason:
- **本地绿不等于 CI 绿**：格式判据是 CI 装的那套工具与版本，本地版本差异不能用来论证
  「不是我的问题」。这次误判差点让一条真违规被当成噪音放过——而门禁被当成噪音的那一刻，
  它就等于不存在（D18 的同一逻辑）。
- shebang 与可执行位是一件事的两半：只写 shebang 不给权限，等于声明了调用方式又拒绝被调用。
  同类隐患在门禁脚本上尤其危险，因为它们正是「别人要随手跑一下」的东西。
- 门禁代码也要过它自己的标准。自检脚本被自己管辖的工具格式化，是「门禁可被怀疑」的自然延伸。

Alternatives: 给 ruff 加 `per-file-ignores` 静音 `EXE001`；在那两行前后加 `// clang-format off`。
Rejected: 静音会把「脚本不可执行」这一真实缺陷永久藏起来；`clang-format off` 让该文件成为
格式飞地，下一个人改这段代码仍会踩同一处。

状态：已执行（2026-10-30）。修复提交 `2562ec3`，CI run 40915429011 九作业全绿。

---

## D21 默认配准后端改为 PCL GICP

Date: 2026-10-30

Context: README 从首版起就写「配准做 GICP（默认 PCL GICP）」，但仓内只有
`IcpAligner`（点到点 ICP）：全仓 `DIESEL_WITH_PCL` / `find_package(PCL)` / `gicp` 一处都没有，
`src/diesel_localization_ros/src/localization_node.cpp` 里直接构造的是
`diesel::localization_map::IcpAligner`。D9 当年已记下「PCL 未安装、首版先用内置 ICP 兜底」，
而那只是**临时状态被写成了长期口径**：文档描述的能力实际不存在，属文档与实现不一致，
不是实现落后于文档。2026-10-30 用户裁定「实装 PCL GICP」，这条决策把它落地。

Decision:
- 新增 `PclGicpAligner`（`pcl::GeneralizedIterativeClosestPoint<PointXYZ, PointXYZ>`），
  后端选择做成**编译期开关 + 工厂**：`option(DIESEL_WITH_PCL ON)` 决定是否编译该后端，
  `make_aligner()` 返回 `std::unique_ptr<Aligner>`，`default_aligner_name()` 供节点打日志。
  `#if` 只出现在 `aligner_factory.cpp` 与 `pcl_gicp_aligner.cpp`，不泄进 ROS 包。
- 默认 ON；ON 时 `find_package(PCL 1.10 REQUIRED COMPONENTS common registration)`，
  **找不到 PCL 直接 configure 失败**，不静默退化成 ICP。OFF 是显式逃生口（无 PCL 环境、
  最小构建、降级排查），不是自动兜底。
- 质量口径抽成公共 `evaluate_alignment()`（`alignment_metrics.hpp`）：内点比例、平均残差、
  fitness 三字段由同一份代码算，两个后端都调它，连体素近邻索引 `PointCloudIndex` 也共用。
- 每帧新建 GICP 对象，不做 target 预处理缓存；`iterations` 直接读公开成员
  `nr_iterations_`；不新增任何 ROS 参数（`max_iterations` / `max_correspondence_distance_m` /
  `transformation_epsilon_m` 一对一映射到 PCL setter，`correspondence_randomness` 留 PCL 默认 20）。
- CI 增 `build-nopcl` 作业跑 `-DDIESEL_WITH_PCL=OFF`，作业数 9 → 10。

Reason:
- **语义相反，绝不能直接填**：PCL 的 `getFitnessScore()` 是均方误差（越小越好），
  本项目的 `fitness` 是 0..1 且越大越好，`RegistrationSample.valid` 与健康状态机全靠后者。
  若两个后端各填一套，换后端就等于换了一套判定标准，`ok_inlier_ratio` 之类的阈值失去意义。
- **target 预处理无法安全跨帧缓存**：PCL 1.12 的 `setInputTarget()` 会
  `target_covariances_.reset()`，协方差仅在为空时重算，而 `setInputSource()` 不重置
  `input_covariances_`，且 PCL 没有 `getTargetCovariances()` 可回取。复用同一对象跨帧，
  等于让上一帧的 source 协方差与新一帧的 source 错配——这是静默的精度事故，比慢更糟。
- **静默降级会造假象**：若找不到 PCL 就悄悄用 ICP，产物会是「文档说 GICP、二进制跑 ICP」
  而没人知道。显式 configure 失败把这件事变成构建期可见的事实。

Alternatives: 用运行时 ROS 参数选后端；复用同一 GICP 对象缓存 target；直接把
`getFitnessScore()` 填进 `fitness`；实装 `small_gicp`。
Rejected: 运行时选后端要求二进制永远带 PCL，既没省依赖又多一个没人验证的参数，且健康阈值
会随后端漂移；对象复用见上（协方差错配）；直接填 `getFitnessScore()` 语义相反；
`small_gicp` 用户明确不在此次范围，文档已改为不再宣称它存在。

Consequences:
- 构建从「Eigen + yaml-cpp」变成**需要 PCL ≥ 1.10**（`package.xml` 用 rosdep key
  `libpcl-all-dev`，映射 apt `libpcl-dev`；容器与 CI 已验证 1.12）。
- `-DDIESEL_WITH_PCL=OFF` 路径由 CI `build-nopcl` 守护；只验一条路径等于另一条迟早烂掉。
- **已知代价**：target 协方差每帧重算，地图点数大时可能吃掉 5 Hz 预算。节点已按
  `map_voxel_leaf_m`（默认 0.25）对地图降采样，实测本仓口径下 map 包 34 tests 全绿、
  单帧耗时未超预算，但**没有实车/实图数据**，所以 p99 ≤ 40 ms 的验收项保持未勾选，
  等 M5c 录包后再定缓存策略。
- 另一处重复开销（审核时补记）：质量评估调 `evaluate_alignment` 会对 target 再建一份
  体素索引，与 GICP 内部的 KD 树并存。这是为了让 `fitness`/`inlier_ratio` 与内置 ICP
  同口径而付的代价——换成 PCL 的 `getFitnessScore()` 能省掉这次建索引，但语义相反
  （见 Rejected）。是否把索引也做跨帧缓存，与上一条一起等实测数据。
- 平台面：默认 ON 让 PCL 成为硬依赖，而 PCL 在 Windows 上要另走 vcpkg。Windows/MSVC 构建
  本仓从未验证过（CI 全在 Linux 容器），因此 README 只声明「验证过的环境是 Linux」，
  并指出 Windows 上先用 `-DDIESEL_WITH_PCL=OFF` 摘掉 PCL 再谈构建；`pcl_gicp_aligner.cpp`
  里的中文 error 字面量在 MSVC 下需要 `/utf-8`，这条留给真正做 Windows 构建时一并验证，
  不在此刻凭空加一个没人跑过的编译选项。检出侧与门禁侧不受影响：`.gitattributes` 已钉 LF，
  `check_style.py` 按字节判 CRLF，`scripts/ci/` 与 pytest 自检在 Windows 上可正常运行。

状态：已执行（2026-10-30）。容器实测（本仓 5 个包，`colcon test-result` 汇总）：默认 ON
75 tests / 0 failures，`-DDIESEL_WITH_PCL=OFF` 70 tests / 0 failures；差的那 5 条正是
`test_pcl_gicp`（4 个用例 + 该文件在 CTest 里的汇总条目），map 包单独口径 ON 34 / OFF 29。

---

## D22 健康阈值必须高于先验地图自身离散度

Date: 2026-10-30

Context: 仿真里换成 PCL GICP 后端后，定位节点始终进不了 `OK`：先停在 `INITIALIZING`，
`lost_timeout_sec` 到点后转 `LOST`；`LOST` 是粘滞状态，只有显式 `Relocalize` 能清，
而重新注入真值后节点又回到 `INITIALIZING` 并再次超时，看起来像「GICP 起不来、
注入初值也没用」。实测每帧诊断（临时加在节点里，事后已撤）显示后端本身没问题：
`converged=1`、`iterations=1~5`、`inlier_ratio=1.000`、`fitness≈0.83`，但
**`mean_residual_m` 稳定在 0.1015~0.1026 m**，而 `ok_mean_residual_m` 是 0.10。

Decision: `ok_mean_residual_m` 0.10 → 0.15，`degraded_mean_residual_m` 0.20 → 0.30
（`heavy.yaml` 按同比例 0.12/0.24 → 0.16/0.32）。三处必须同步：`HealthConfig` 的成员
默认值（`health.hpp`）、节点的 `declare_parameter` 默认值、以及
`src/diesel_localization_bringup/config/*.yaml` 三份兵种配置——`check_params.py`
就是来锁这三处一致性的，改一处漏一处 CI 会红。

Reason: 阈值量的东西和地图的离散度是同一个量纲。先验图按 `map_voxel_leaf_m`（默认
0.25）做过体素降采样，点间距本身就是 0.25 m 量级，于是即使配准完全收敛，每个源点
到最近的地图点也有约 0.10 m 的残差——这是**地图分辨率的下限**，不是配准误差。旧阈值
0.10 恰好压在这条基线上，实测值高出 1.5 mm 就永久不合格：`good` 永不成立 →
`warmup_frames` 永远攒不满 → `INITIALIZING` 超时 → `LOST` 粘滞 → 注入初值重来一遍
只是重播同一段剧情。同一实测里 `inlier_ratio` 是 1.000，说明内点率阈值 0.55 从来不是
瓶颈，问题只在残差这一侧。

Alternatives: 让 `ok_mean_residual_m` 自动取自 `map_voxel_leaf_m`（例如 0.6 × 体素边长）；
调小 `map_voxel_leaf_m` 让地图更细从而压低残差；放宽 `inlier_ratio`；改 GICP 的
`correspondence_randomness` 或 `transformation_epsilon`。
Rejected: 自动取值的想法更优雅，但实车地图的粒度未必等于本仓的降采样参数（地图是仓外
产物），把两个独立来源耦合成一条隐式规则，现场调参时反而看不出发生了什么；调小体素会让
地图点数与配准耗时一起涨，是拿性能换一个本来就不该卡的判据；`inlier_ratio` 已经是
1.000，放宽它解决不了任何问题；GICP 在精确初值下 1 次迭代就收敛，参数没有可挤的水分。

Consequences:
- 仿真实测（改动后重启节点，`--symlink-install` 下 yaml 是符号链接、改 src 即生效，
  但**节点只在启动时读参数**，必须重启才看到效果）：静态 25 s 采样 852 条，`pose_valid`
  100%、`state=OK` 100%、`confidence` 最小 0.791 / 均值 0.825。
- 短距运动（0.2 m/s 走 4 s）340 条样本全部 `OK`，无 `DEGRADED`/`LOST`。
- 判据仍然有效：残差 > 0.15 进 `DEGRADED`、> 0.30 视为不可用，`test_health` 里
  `DegradesAndRecovers` 用的样本残差同步从 0.15 抬到 0.20，避免测试挂在阈值边界上。
- 新增回归用例 `AcceptsResidualAboveLegacyThreshold`：0.12 m 残差在默认配置下必须是
  `OK`。这条用例的存在就是为了在有人把阈值调回 0.10 时立刻红。
- **风险**：调宽的是「判定合格」的那一侧，实车若真的出现 0.12~0.15 m 的系统性残差，
  现在会被判成 `OK` 而不是 `DEGRADED`。这个数值来自仿真（32 线、0.25 m 体素图），
  实车地图与雷达线数不同，**必须用 M5c 的实车数据复核**；在那之前不要再往上抬。
- 排查教训：issue 里「把 `ok_mean_residual_m` 放宽到 1.00 也没用」的观察无法复现。
  `install/` 下的 yaml 是符号链接，改 `src/` 立刻生效，但参数只在节点启动时读取，
  不重启就还是旧值——这类「改了没用」的现象优先怀疑没重启，而不是怀疑阈值机制。

状态：已执行（2026-10-30）。仿真静态与短距运动实测见上；实车复核待 M5c。

## D23 小 FOV 下用可观测性与方向约束取代整体拒绝

Context: 用户要求「将点云裁切优化方向定位用尽可能小 fov 实现稳定定位」——不是把 FOV 硬编码成
某个角度，而是把**可用 FOV 的下限尽可能压下去**。现有实现对此毫无准备：`src/` 里没有 ROI /
FOV 裁切（`grep crop|roi|max_range` 零命中），也没有任何可观性判断，配准失败只有一条路——
`inlier_ratio == 0` → 该帧整体否决 → 健康状态往下掉。视野一裁，内点变少、几何约束变弱，
这条「要么全信、要么全拒」的路径会直接退化成不可用。

Decision: 在 `diesel_localization_map` 增加可观测性分析：在配准收敛位姿上，用**点面残差**构造
6×6 信息矩阵 `H = Σ Jᵢᵀ Jᵢ / σᵢ²`（`Jᵢ = [nᵢᵀ, (pᵢ × nᵢ)ᵀ]`），对 `H` 做特征分解，把特征值
归一化后低于阈值的特征向量标为「不可观方向」，并在更新 `map → odom` 时把修正量投影到可观
子空间——**不可观方向保留里程计外推，可观方向照常接受修正**。

Reason: 必须用点面残差而不是点对点。点对点下沿墙面切向平移时最近邻会重匹配到相邻点，残差
依旧很小，会把走廊、长直墙面判成「完全可观」——那正是我们最需要识别的失效场景。点面残差的
切向分量恒为 0，物理意义与「这一维到底有没有被约束住」一致。这条思路与 X-ICP
（localizability-aware registration）一致：先判可观测性，再在优化/更新层面对不可观方向加约束，
而不是把整帧丢掉。

Alternatives: 整体判 DEGRADED（实现最简单）；用固定 FOV 阈值一刀切；把 FOV 裁切做成纯性能开关
而不做可观性判断；用点对点信息矩阵。
Rejected: 整体降级会把「只丢一维」退化为「完全不可用」，与「压低下限」的目标直接相反；固定
角度阈值忽略了场景几何与行进方向——同一角度在开阔场地够用、在走廊里远远不够；只做裁切不做
判断等于把失败概率交给运气；点对点信息矩阵在走廊给出假性可观，是最危险的错法。

Consequences:
- 新增 target 侧法向估计（邻域 PCA）与信息矩阵计算，均为一次性/每帧 O(内点数) 的开销；
  法向与点云索引随地图生命周期缓存，顺带解决 D25 的一项性能热点。
- 健康契约多两条降级理由：输入点数不足、可观性不足（`reason` 里带具体自由度），
  只可能把 OK 往 DEGRADED 拉，不会反向放宽。
- **FOV 下限的结论必须由实验给出**：对若干张角逐档跑固定轨迹，输出「角度 → 状态分布/误差/
  条件数」曲线，并附「方向约束版 vs 无约束版」对照，证明约束确实把可用下限推低。
  照搬 *How Much LiDAR Field of View Is Enough?* 的实验设计（按开口角与方位裁切后测失效率）。
- 阈值不能用拍死的常数：点数少时特征值噪声大，判据需随点数自适应（参考 probabilistic
  degeneracy detection 的思路），否则小 FOV 下会频繁误报。

状态：需求已入档（2026-10-30），实现中。

## D24 融合层 EKF：只平滑 map → odom，不动里程计

Context: `localization_node.cpp` 现在是直通——每次配准成功就 `map_to_base_ = result.transform`、
`map_to_odom_ = map_to_base_ * odom_to_base_.inverse()`，随后 TF 按这个值发 20 Hz。配准 5 Hz，
意味着每 200 ms `map → odom` 阶跃一次，中间全靠点云里程计外推；跳变会直接传到下游的规划与
costmap。

Decision: 在 `diesel_localization_core` 增加 6 维 EKF（位置 + 姿态），状态是 `map → odom`，
预测用**常值模型**（两次配准之间 `map → odom` 应当不变，运动由里程计承担），过程噪声随 dt 增长；
量测是每帧配准给出的 `map → odom`，量测噪声按残差项与 D23 的逐方向特征值放大。
配准与预测偏离超过阈值时判为重定位、直接硬切覆盖；`/localization/relocalize` 触发重置；
LOST 期间停止更新。

Reason: 把滤波放在融合层而不是 aligner 内部，是因为 aligner 目前是无状态的（每帧新建 GICP
对象正是为了不残留内部状态），且 ICP / PCL GICP / 未来的后端各自实现一遍滤波必然走样。
融合层只看到位姿，代价是无法做 IEKF 式的迭代重线性化——这个代价可以接受，因为我们本来
就只能在配准输出之后动手。

Alternatives: 在 aligner 里做 IEKF；用简单低通/滑动平均；直接用里程计做二级 EKF
（robot_localization 那种双实例结构）；完全不滤波只改配准频率。
Rejected: aligner 内滤波会污染后端抽象，且三种后端的噪声模型根本无法统一；低通没有协方差、
无法与可观性联动，也无法区分「平滑」与「跟随错误」；双 EKF 需要另一个里程计源且改动面过大，
本仓的里程计已经足够好，问题只在融合层；提高配准频率是拿 CPU 换平滑，与 D25 的性能目标冲突。

Consequences:
- `map → odom` 从阶跃变为连续；TF/state 频率与坐标系不变，下游无感。
- **必须提供 `filter_enabled: false` 的逃生口，且该路径要与改造前逐字节等价**——这是回归对照，
  也是实车出问题时的第一道开关。
- 退化方向上的量测噪声被放大后，滤波器在那个方向上会自然退化为「信里程计」，与 D23 的
  方向约束形成同一套语义的两种实现，不会互相打架。
- 阶跃抑制要有可测判据：同一段输入下相邻帧 `map → odom` 位置跳变 ≤ 0.02 m、朝向 ≤ 0.5°。

状态：需求已入档（2026-10-30），实现中。

## D25 性能：先测量再优化，第三方后端只能是可选

Context: 当前可指认的热点有两处——`pcl_gicp_aligner.cpp` 每帧新建 GICP 并 `setInputTarget`
（PCL 1.12 的 `setInputTarget` 会 `target_covariances_.reset()`，协方差仅在其为空时重算，所以
「每帧新建」等于每帧重算 target 协方差）；`alignment_metrics.cpp` 每帧重建 `PointCloudIndex`。
但先前的 D21 明确记过「不做 target 预处理缓存」是当时的权衡，不能凭猜推翻。

Decision: 先加分段计时（`profile_enabled`，默认关）拿到 `to_point_cloud / voxel / TF / align /
evaluate / cluster` 各阶段真实耗时，再按数据排序动手；每一项独立提交、可单独 revert。
第三方方面，`small_gicp`（MIT、header-only、只依赖 Eigen + bundled nanoflann/Sophus，
官方基准 GICP 比 `pcl::GICP` 快约 2.4×、并行降采样快约 3.2×，并直接暴露 6×6 Hessian `result.H`）
只作为**可选的编译期后端** `DIESEL_WITH_SMALL_GICP`（默认 OFF）评估，填进现有 `make_aligner`
工厂，不改变默认构建。

Reason: 没有基线数据的「优化」无法验证，也无法在 PR 里自证；而引入第三方库必须能被收益证明
正当（AGENTS.md 禁止无必要依赖）。small_gicp 的价值不只在速度——它的 `result.H` 正好是 D23
需要的信息矩阵，若能复用可以省掉一遍自算；但要先证明它在本仓的 PCL 1.12 + 本场景下真的更快。

Alternatives: 直接换 small_gicp 为默认后端；只做零依赖优化不考虑第三方；把 target 换更粗的
体素以降低点数。
Rejected: 直接换默认等于让一个未在本仓验证的依赖承担主链路风险；只做零依赖可能够不到目标；
加粗体素是拿精度换速度，而精度恰恰是 D22 刚花力气修好的东西。

Consequences:
- 验收看**分段耗时表**与总耗时的改前/改后对照，目标下降 ≥ 20%；达不到就如实写，不许只报单项好转。
- small_gicp 实测提速 < 15% 则不引入，结论记入本条目。
- D23 的法向估计与索引缓存与这里的优化是同一批改动，不得各做一份（否则会出现两份索引）。

状态：需求已入档（2026-10-30），实现中。

## D26 FOV 扫描：静止条件下水平视场可压到 30°，方向约束在 60° 以下才有收益

Context: D23 立了「用可观测性与方向约束取代整体拒绝」，但没有数据说明视场到底能压到多小、
以及方向约束在什么档位真正值钱。arena 仿真场地 12 m x 8 m，0.25 m 体素先验图 512x352。

Decision: 在仿真里做水平视场扫描——保持仿真栈不动，只改 `fov_horizontal_deg` 后重启定位节点，
每组采集 25 s、取后 60% 稳态统计。九个配置全部 `100% OK`、`pose_valid_ratio = 1.0`：

| 水平 FOV | 可观测性阈值 | 位置误差均值 (m) | p90 (m) | confidence 均值 |
|---|---|---|---|---|
| 360° | 关闭 | 0.0417 | 0.0435 | 0.831 |
| 180° | 关闭 | 0.0687 | 0.0703 | 0.835 |
| 120° | 关闭 | 0.0909 | 0.0934 | 0.844 |
| 120° | 0.05 | 0.1078 | 0.2420 | 0.838 |
| 90° | 0.05 | 0.0794 | 0.0805 | 0.843 |
| 60° | 关闭 | 0.1181 | 0.1189 | 0.853 |
| 60° | 0.05 | 0.0661 | 0.0670 | 0.846 |
| 45° | 0.05 | 0.0637 | 0.0664 | 0.830 |
| 30° | 0.05 | 0.0905 | 0.0916 | 0.838 |

结论三条：① 静止定位对水平视场的容忍度远高于预期，压到 30° 仍全程 OK，误差 0.09 m 远在
A2 判据 0.30 m 之内；② 无约束时误差随视场收窄单调上升（360° 0.042 → 60° 0.118），因为可用
约束变少；③ 方向约束只在 60° 及以下有收益（60° 从 0.1181 降到 0.0661，降 44%），在 120° 时
反而制造抖动（p90 0.242）——视场够大时投影会把本来可观的修正量砍掉，阈值 0.05 偏保守。

Reason: 「小 FOV 能不能定位」是本仓必须能回答的问题，而答案依赖本场地几何与先验图粒度，
不能引用通用结论。方向约束的适用边界同样只能实测——它在小视场救场、在大视场捣乱，这一点
如果只凭直觉配置会直接变成负收益。

Alternatives: 只用理论分析（`H` 的特征值谱）给结论——已被本数据否证：30° 时信息矩阵明显
秩亏，但配准仍稳定收敛，说明「秩亏」不等于「不可用」，最终判据必须是闭环状态而不是矩阵条件数。

Rejected: 把方向约束默认打开——120° 档的抖动说明默认开会在正常视场下劣化定位；默认仍是关闭
（`observability_ratio_threshold: 0.0`），由兵种配置按实际视场决定是否启用。

Consequences: 兵种配置可以放心用小视场（例如仅保留下半视场避开车体遮挡），但要同时确认
`observability_ratio_threshold` 的取舍；本表只覆盖静止条件，运动条件下的视场下限仍是未测项，
需要按 D22 的方式用实车或录制数据复核。

状态：实验完成（2026-10-30）。

## D27 性能：GICP 对象跨帧复用 + 事后 profile，不引入 small_gicp

Context: i6 要求在不动依赖的前提下拿性能。离线基准（真实 `rmul_2027.pcd` 0.25 m 体素 target
4137 点、每帧换一块区域的 source、20 帧取均值，容器内 `diesel_sim_gui`）暴露出 D21 的一条
判断是错的：D21 写「复用同一对象跨帧就等于让 source 协方差与新 source 错配」，据此选择了
每帧新建 GICP。

Decision:
1. `PclGicpAligner` 内部持有一个复用的 `pcl::GeneralizedIterativeClosestPoint`，**只在
   target 换成另一份点云时**调用 `setInputTarget()`；每帧只 `setInputSource()`。PCL 类型
   藏在 pimpl 后面，头文件仍不含任何 PCL 头（D21 的隔离约束继续成立）。
2. 节点新增 `profile_enabled`（默认 `false`），每 5 s 打印 `to_pcl / voxel / align` 平均值
   与配准率；关闭时只有一次判空。
3. 不引入 `small_gicp`（i7 评估结论）。

Reason: 三组基准的原始数据——

| 方案 | 单帧均耗 |
|---|---|
| A 每帧新建 + `setInputTarget`（改造前） | 73.37 ms（第二轮 61.77 ms） |
| B 复用对象但每帧仍 `setInputTarget` | 77.24 ms |
| C 复用对象、只 `setInputTarget` 一次 | 40.57 ms（第二轮 30.61 ms） |

B ≈ A 证明 `setInputTarget()` 在 PCL 1.12 里每次都会重算 target 协方差与 KdTree（占单帧
四成以上），而不是只在协方差为空时算一次；C 因此把这一半固定成本摊到了地图加载。**正确性
同样验证过**：C 与 A 的 `getFinalTransformation()` 最大差 `0.000e+00`、`getFitnessScore()`
最大差 `0.000e+00`——`setInputSource()` 会清 `input_covariances_`，逐帧换 source 不会沿用
上一帧协方差，D21 那句担心不成立，已在本条更正。实测提速 **2.02×**（61.77 → 30.61 ms）。

关于 `small_gicp`（调研：JOSS 2024、MIT、header-only，官方基准比 `pcl::GICP` 快 2.4×、并行
降采样快 3.2×、KdTree 构建快 6×，并直接暴露 6×6 Hessian `result.H`，对 D23 的可观测性
判定有额外价值）：本轮**不引入**。理由是收益口径不同——2.4× 是第三方自己的对照基准，与
本仓实测的 2.02× 不是同一把尺子；而引入它要新增一条依赖、要扩 CI 矩阵、要过许可证审查，
在没有「同场景同数据」对照数据前不值得。D25 里「提速 <15% 不引入」的门槛依然有效，本项
作为编译期可选后端继续留在评估清单上。

Alternatives: ① 继续每帧新建——已被基准与实测否定，白扔一半时间；② 把 GICP 参数调成
`correspondence_randomness` 等调低——没有实测支撑，等于凭空多一个没人验证过的旋钮（D21
同样的理由）；③ 在 `align()` 里改用 `align(output, input, guess)` 三参重载——PCL 1.12 没有
可用的三参签名，基准里试过直接编不过。

Rejected: 把 target 缓存的判定条件写成「target 点数相同即视为同一份地图」——两份不同的
地图完全可能点数相同，错用的后果是位姿静默错位，比慢几十毫秒严重得多。缓存判定只认
对象身份（指针），地图在 `load_map()` 里整份重建，换图必然换对象。

Consequences: 配准单帧从 ~73 ms 降到 ~31 ms（本机、Onboard model 量级），意味着 5 Hz 配准
的 CPU 占用实打实减半，为 D23 的 `NormalCache` 等额外计算腾出了预算。风险是「同一对象被
两条线程同时 align」——当前节点是单线程定时器，且头文件已删除拷贝构造，将来若改多线程必须
按实例拆分，不能共享。

状态：已实现（2026-10-30）。


---

## D28 审计整改只改根因：不新增参数、不改契约、不补静默兜底

Context: `audit/tasks/02-diesel_localization.md` 对 `feat/fov-observability-ekf` @ `25e5bf9`
列出 20 条发现（1 blocker + 6 high + 11 medium + 2 low），审计方的一句话结论是
「算法本身写得不错，问题全在 ROS 边界，而且到处都在静默降级」。任务书同时给了硬约束：
一条发现一个提交、每条都要留下能复现「改前坏」的离线回执、不许改测试期望值来让测试变绿。

Decision: 本轮整改的五条自定纪律——
1. 只改根因。落到执行器/回调组/QoS/参数声明顺序/契约这些边界上，不在调用点加减速器。
2. **不新增 ROS 参数、不改 `.msg` / `.srv`**。需要新语义时用 `constexpr` 常量与内部结构承载
   （如 `RegistrationSample::has_registration_quality`、PCD 加载上限），`README.md` 的参数表
   44 项与 `contracts.sha256` 保持不动——接口面每动一次，下游与实际部署就多一次同步风险。
3. 要么正确，要么响亮地失败。TF 查不到就丢帧并 `WARN`，不拿单位阵冒充；地图加载失败就
   `LOST`，不广播零位姿。
4. 每条发现配一条能在父提交上复现失败的测试，先记录红、再改实现记录绿，回执进回报。
5. 只在本仓动手。跨仓（协议、TF 帧链、submodule）与无实车数据无法取证的项，写进回报的
   「未修」与「需要跨仓协调」，不越界改别人的仓库、不改 `audit/`。

Reason: 静默降级是这次审计最大的系统性问题——`odometry timeout` 把「我算太慢」写成
「里程计断了」、`pose_valid` 没人读、失败路径返回单位阵、参数声明顺序让两个安全旋钮永久
失效。这些都不是算术错误，而是「出错时假装没出错」的边界代码。要治它，整改本身就不能用
兜底式补丁：一旦在调用点加个单位阵或补一个 `if (!finite) return`，问题只是被搬到下一层，
审计的判据（LOST 一帧 TF 都不许发）也就永远无从验证。

Alternatives: 顺势把新语义做成 ROS 参数（可现场调）；顺带把 `LocalizationState` 加字段
承载协方差/来源明细；直接引第三方定位框架替换节点层。
Rejected: 加参数会把「安全旋钮有没有生效」这件事再外包给配置文件，本轮恰恰是要删掉这类
隐性开关（L5 就是两个参数声明晚了一行的后果）；改 msg 会触发 `contract-lock` 与下游
`diesel_platform` 的同步，收益与风险不匹配，协方差用现有 `PoseWithCovariance` 就能表达；
替换框架不是整改，是重写。

Consequences:
- 后续 D30 起的整改条目都受本条约束：能用内部结构表达的一律不新增参数，能用现有 msg
  字段表达的一律不改契约。
- 每条整改都要连带一个测试；`diesel_localization_ros` 的测试从 2 个文件涨到 3 个以上，
  构建时间与 `colcon test` 时长随之上升（节点级用例靠 `TIMEOUT` 兜底）。
- 回报里必须区分「已修（有回执）」「未修（有理由）」，不允许「看起来修好了」。

状态：实施中（2026-10-31）。

---

## D29 节点级可测试性：节点实现进库、可注入配准后端、诊断计数

Context: 整改的 P0（L1）与三条 high（L2/L4/L5）验收条件都是**集成级**的——
「注入 100–200 ms 配准耗时后不再出现 odom timeout」「地图加载失败时 `map → odom` 一帧都不发」
「`pose_source: auto` 且雷达断流时才接受外部位姿」「`min_source_points: 200` + 30 点云要
`DEGRADED`」。但 `diesel_localization_ros` 只有一个 `conversion.cpp` + `adapters.cpp` 的库，
`localization_node.cpp` 直接挂在 `add_executable` 下，测试不但构造不到节点，连符号都拿不到：
父提交上把测试文件加进去、只把节点从库里摘掉，链接直接报
`undefined reference to 'diesel::localization_ros::LocalizationNode::LocalizationNode(
rclcpp::NodeOptions const&, std::unique_ptr<diesel::localization_map::Aligner>)'`。

Decision:
1. `localization_node.cpp` 移入 `diesel_localization_ros_lib`，`localization_node` 可执行文件
   只保留 `localization_node_main.cpp`；安装产物（可执行位置、库名）不变。
2. 构造函数增加第二个参数 `std::unique_ptr<diesel::localization_map::Aligner> aligner = nullptr`：
   非空即替代 `make_aligner()`，并打印「配准后端: 注入（测试）」。生产入口不传，行为不变。
3. 节点新增公开的 `Diagnostics` 结构（`odom_received / odom_processed / max_odom_lag_sec /
   align_runs / max_align_ms / tf_published`）与 `diagnostics()`；`max_odom_lag_sec` 是
   「节点时钟 `now()` − 消息 `header.stamp`」的窗口最大值——同一时钟域，用来把
   「没收到 odom」与「收到了但排队没处理」分开。
4. 测试在进程内构造节点，与观测节点一起跑在 `MultiThreadedExecutor` 上，输入输出全走真实
   话题与 `/tf`（`test/localization_node_test_support.hpp` 提供临时地图、假后端、驱动循环）。

Reason: 三条都要控制「配准耗时」这个自变量——真 GICP 的耗时与数据强相关，没法当控制变量；
注入一个睡眠固定时长的后端，才能把「执行器是否挡住 odom」与「配准本身慢不慢」分开。
断言也不能读日志：文本一变测试就废，而计数与时间量是同一份事实的另一种表示。

Alternatives: 用 `launch_testing` 起真进程 + `ros2 bag play`；把配准耗时做成参数；解析日志。
Rejected: `launch_testing` 拿不到节点内部计数，回放还依赖包体与时间源，比进程内构造慢一个
量级且更脆；参数化耗时要新增参数，违反 D28 ②；解析日志等于把断言绑在提示语上，审计禁的就是
这种「文案当契约」。

Consequences:
- `diesel_localization_ros_lib` 的符号面变大（含节点），但它是仓内包、不对外承诺 ABI。
- `Diagnostics` 是「测试与运维共用」的观测面：读时持 `mutex_`，不能在回调内部再调用它。
- 夹具里刻意用 `MultiThreadedExecutor`：生产入口也是它，用单线程执行器就测不出 D30 的
  回调组划分是否真的解开了阻塞。

状态：已实现（2026-10-31）。

## D30 执行器与回调组划分：谁阻塞谁独占一组

Context: L1 的故障链不是「配准慢」，而是**阻塞位置错了**。父提交的
`localization_node_main.cpp` 用 `rclcpp::spin`（单线程），且所有订阅、定时器、服务都在节点的
默认回调组（`MutuallyExclusive`）里：5 Hz GICP 单次上百毫秒，同期 200 Hz 的
`/aft_mapped_to_init` 回调根本拿不到执行权，`localization_node.cpp` 里的 `QoS(50)` 队列在
0.25 s 内被打满、`last_odom_ns_` 停止推进，`health.cpp` 于是判 `odom_age > odom_timeout_sec`，
把「本节点算得太慢」写成 `odometry timeout` 并转 LOST、TF 停发。
实测（注入 200 ms 后端、5 Hz 配准 / 50 Hz 状态 / 200 Hz 里程计，6 s）：

| 指标 | 父提交 | 本决定之后 |
|---|---|---|
| 进入 `OK` | 否（停在 `no valid registration during initialization`） | 是 |
| 里程计积压峰值 | 201.4 ms | 11.8 ms |
| 实际配准次数 / 6 s | 15 | 30 |
| 状态发布频率 | 165 条 / 6 s（27.5 Hz） | 300 条 / 6 s（50 Hz） |

Decision:
1. 入口换 `MultiThreadedExecutor`，线程数 `clamp(hardware_concurrency, 2, 4)`。
2. 回调组按「谁阻塞谁独占」划分，六个组全部 `MutuallyExclusive`：`odom_group_`
   （odometry + external_pose）、`cloud_group_`（点云）、`align_group_`（配准定时器）、
   `obstacle_group_`（聚类定时器）、`publish_group_`（state + TF 定时器）、
   `service_group_`（重定位服务）。
3. **组间并行只解决「互不阻塞」**：共享状态仍由唯一的 `mutex_` 仲裁，配准、聚类、TF 查询
   一律在锁外执行；加锁窗口只做「取快照 / 写结果」。
4. 聚类索引随地图建一次：`ResidualClusterer::set_target()` 在 `load_map()` 里调用，
   10 Hz 的 `on_obstacle_timer` 改调 `cluster(source)`（见 D35）。
5. `HealthMonitor::update()` 增加 `odom_backlog_sec`，`LOST` 的 `reason` 拆成三支：
   `no odometry received` / `odometry stale: Xs (no samples)` /
   `odometry stale: Xs (processing backlog Xs)`。判据是「窗口内里程计帧的最大排队时长」
   （`Diagnostics::max_odom_lag_sec`，节点时钟同域）是否超过 `0.5 × odom_timeout_sec`。

Reason: 报错文案是现场的第一个分诊器。同一句 `odometry timeout` 同时覆盖「传感器没数据」
与「你算得太慢」，会让排查方向系统性地指向驱动而不是本节点——L1 之所以从 5 Hz GICP 一路
演化成「LOST 后靠重定位恢复」，就是因为每次都归因到里程计。

Alternatives: 调大 `odom_timeout_sec`；给配准降频；把配准搬到独立线程 + 自己管队列。
Rejected: 调大超时只是把误诊推后（L1 的验收就是不许出现该误诊）；降配准频率拿定位精度换
健康状态；自建线程要复制 executor 的信号、生命周期与取消语义，而 rclcpp 已经有回调组。

Consequences:
- 回调组只是「不互相阻塞」。任何在回调里做的长耗时都会提高对应组被占用期间的排队深度，
  新增慢回调必须同时说明它属于哪个组，或新增一个组。
- `Diagnostics::max_odom_lag_sec` 是窗口峰值、不自动清零，现场读数应配合 `profile_enabled_`
  的 5 s 窗口日志一起看。
- 状态机仍然只在「没有新鲜里程计」时判 LOST：本决定只改文案与诊断，不改失效判据。

状态：已实现（2026-10-31），回执见 `plan.md` M10 与提交 `L1`。

## D35 聚类索引生命周期：与地图同生共死，换图必须显式重设

Context: `ResidualClusterer::cluster(source, target)` 每次调用都遍历整张先验地图建哈希格
（`residual_clusterer.cpp` 原 `:55-59`），而 `on_obstacle_timer` 以 10 Hz 调它。这份索引只依赖
地图、不依赖当前帧，与 `map_index_` / `map_normals_`（D25）是同一类开销。

Decision:
1. `ResidualClusterer` 增加 `set_target(const PointCloud&)` 与 `cluster(const PointCloud&)`，
   索引（点 + 哈希格）一起存进内部 `TargetGrid`，由 `load_map()` 在装载完地图后**只调一次**。
2. 换地图不会自动重建索引：`set_target` 是显式动作，`has_target()` 只是查询。
   旧的两参数 `cluster(source, target)` 保留，供测试与一次性调用。
3. `TargetGrid` 持有目标点云的副本，而不是指向 `map_.cloud` 的指针：这样「用 A 地图的格子
   查 B 地图的点」不可能编译通过，也不会因为 `map_ = std::move(map)` 变成悬垂引用。

Reason: 静默复用旧地图判定残差，会把整片新地图报成动态物体，而故障形态是「障碍物突然变多」，
与传感器噪声不可区分。显式 `set_target` 让这条约束在调用点上可见。

Consequences:
- 地图点云多存一份（`map_voxel_leaf_m` 降采样后，8 万点约 2.6 MB）。这是不用悬垂指针换来的。
- **硬约束**：`load_map()` 是目前唯一的地图装载点；将来若增加换图/热更新路径，必须同时调
  `set_target` 与重建 `map_index_` / `map_normals_`，否则聚类用的是旧地图。

状态：已实现（2026-10-31）。

## D36 地图不可用即 `LOST`，TF 闸门只放行 `OK` / `DEGRADED`

Context: 父提交的 `load_map()` 三条失败路径（`map_manifest` 未设置、`load_prior_map`
失败、点数超限）都只 `RCLCPP_ERROR` 就 `return`：`has_map_` 保持 `false`，
`on_align_timer()` 在 `!has_map_` 处提前返回、从不喂健康状态机，于是状态永远停在
`INITIALIZING`；而 `publish_tf()` 的闸门写的是「`state == kLost || !has_odom_` 就返回」，
`INITIALIZING` 不在其中——一个没有地图、没有任何一帧配准证据的节点，照样以 20 Hz 广播
`map → odom`，内容就是构造时的恒等矩阵。

Decision:
1. 三条失败路径统一走 `mark_map_unavailable(reason)`：记下 `map_error_`，把健康状态压进
   `LOST`，reason 以 `map unavailable:` 开头（后接具体成因）。
2. `publish_state()` 在 `!has_map_` 时每拍继续喂 `enter_lost()`：状态机的「变坏」不能依赖
   「某个回调恰好运行」，否则回调越少、状态越健康——正好反过来。
3. `publish_tf()` 闸门改成**只放行 `kOk` / `kDegraded`**。比 README 的「LOST 停发」
   更紧：只有被配准证明过的状态才允许发布，`INITIALIZING` 一律不发。

Reason: 健康状态的唯一价值是「下游能据此决定要不要用这个位姿」。发一条恒等矩阵的
`map → odom`，下游拿到的是一条**语法正确、语义为零**的变换，而且它和真值长得一模一样——
这正是审计 §4.1 说的静默降级。改成「一帧都不发」，下游的 TF 查询会直接失败，故障在
第一秒就可见。

Alternatives: 发恒等矩阵 + `WARN`（审计明令禁止）；把 `map → odom` 的发布挪到
`on_align_timer()` 里（改动面更大，且 TF 频率被配准频率绑死）。
Rejected: 前者把「没有地图」降级成日志；后者会把 20 Hz TF 变成 5 Hz，违反 README 接口表。

Consequences:
- 没有地图时 `/tf` 上根本没有 `map → odom`，`diesel_navigation` 的启动顺序必须容忍这一点
  （它本来就要求先判 `pose_valid`）。
- 地图加载失败后节点不再「看起来在正常工作」：这是有意为之，属于 D28 ①的「响亮地失败」。
- `load_map()` 只在构造期调用，`mark_map_unavailable()` 因此不需要额外的「重试/恢复」路径；
  若将来加地图热重载，必须同时清 `map_error_` 并 `health_.reset()`。

状态：已实现（2026-10-31）。

## D37 里程计的子帧语义：`Odometry.pose` 是 `odom → child_frame_id`，不是 `odom → base`

Context: `README.md` 的输入表写着 `/aft_mapped_to_init`「point_lio 发布的 `odom → lidar`」，
而节点把 `Odometry.pose` 直接当成 `odom → base_footprint` 用：`odom_to_base_ = to_isometry(pose)`
之后 `map → odom` 由 `map_to_base_ * odom_to_base_⁻¹` 反推。只要上游按文档发的是
`odom → livox_frame`，雷达与 base 之间的安装外参就被整块丢掉——而这条外参正是
`map → odom` 的杠杆臂：0.11 m 的偏移会让每次配准都把 0.11 m 记进 `map → odom`。
父提交里 `on_cloud()` 已经会用 TF 把点云从传感器系换到 base 系，唯独里程计这条路没有。

Decision:
1. `child_frame_id == base_frame` 时不做任何额外换算（零开销，最常见配置）。
2. 否则用 `lookupTransform(base_frame, child_frame)` 取 `T(base←child)`，按
   `T(odom←base) = T(odom←child) · T(base←child)⁻¹` 换算——与 `on_cloud()` 共用同一个
   `lookup_base_from()`，包括「查询失败就丢帧」的行为。
3. 里程计这条路径的 TF 查询用**最新可用**（`rclcpp::Time(0)`）且 `timeout = 0`；点云仍用
   本帧 stamp + 100 ms。理由：里程计 200 Hz，逐帧精确查 TF 在 TF 晚到时会被判成「向未来
   外插」，而 timeout 一开就等于在 5 ms 一帧的回调里阻塞等待——那正是 L1 要根治的病。
   雷达/base 的安装外参是刚体量，晚一个 TF 周期没有影响。

Reason: 「子帧」是 `nav_msgs/Odometry` 的必需字段，它表达的是位姿属于哪个坐标系。把它
当装饰品，等于承认「我们不知道自己在哪个系里」——而下游所有闭环都建立在这个系上。

Alternatives: 校验 `child_frame_id == base_frame` 不符就拒收；直接按 `to_isometry` 用。
Rejected: 前者会让按文档发布的 point_lio 一帧都进不来（README 明说它发 `odom → lidar`）；
后者就是父提交的现状。**没有**「查不到 TF 就按单位阵算」这个选项（D28 ③）。

Consequences:
- 里程计回调多一次 TF 查询（命中即返回，实测 1 ms 内）；查不到时丢帧并把 `last_odom_ns_`
  停住，由健康状态机按 `odom_timeout_sec` 判超时。
- `T(base←child)` 的符号容易写反：`lookupTransform(target, source)` 返回的是
  `p_target = T · p_source`，所以乘进去之前必须 `.inverse()`。测试用 0.11 m 的外参把
  方向钉死（写对得 0.890，写反得 1.110）。

状态：已实现（2026-10-31）。

## D38 位姿源仲裁：`auto` 是每拍重算的函数，外部位姿没有可测质量

Context: `HealthConfig` 旁边早就有一个纯函数 `select_pose_source(policy, lidar_available,
external_available)`，三份兵种配置也统一写着 `pose_source: auto`——但节点从来没调用过它。
父提交的 `on_external_pose()` 只挡 `policy == kLidar`，其余情况一律接管：把 `map_to_base_`
与 `map_to_odom_` 换成外部位姿、`odom_to_base_` 重置成单位阵、`active_source_` 写成
`kExternalOdom`，而且这一写就再也翻不回来。于是三份配置的 `auto` 实际语义是
「谁先到谁永久接管」：雷达配准跑得再好，一路外部位姿就能把结果整条盖掉，而且
`LocalizationState.source` 从此永远报 `EXTERNAL_ODOM`——下游拿到的是一个说谎的来源标记。

同一个函数里还有第二处伪造：外部位姿的 `RegistrationSample` 被写成
`inlier_ratio = 1.0, fitness = 1.0, mean_residual_m = 0.0`。外部位姿根本没有配准过程，
这三个数是**不存在**的量，写满分等于伪造一份质检报告，让健康状态机以「配准质量优秀」
为理由判 `OK`。

Decision:
1. `RegistrationSample` 增 `bool has_registration_quality`（默认 `true`）。外部位姿置
   `false`，并如实把 `mean_residual_m`/`inlier_ratio`/`fitness` 留 0。
2. `HealthMonitor::update()` 见到 `has_registration_quality == false` 就只判新鲜度：
   `points_ok`、`observable_ok`、`good`、`degraded_ok` 一律视为成立（不是「放宽阈值」，
   而是「本样本没有这项被判的量」）；`compute_confidence()` 按状态给 1.0 / 0.5。
3. `on_external_pose()` 的接受条件：`kExternal` 无条件接受；`kAuto` 只在
   `!lidar_available_locked(now)`（`lidar_timeout_sec` 内没收到过点云）时接受，否则丢弃
   并 `RCLCPP_WARN_THROTTLE`；`kLidar` 直接返回。
4. 外部位姿不再改 `odom_to_base_`，改为按 `map_to_odom_ = map_to_base_ · odom_to_base_⁻¹`
   反推——它和配准结果是同一类观测（`map → base` 的量测），不该顺手把里程计链路也改掉。
5. `publish_state()` 每拍 `active_source_ = select_pose_source(policy_, lidar_ok, external_ok)`
   并据它挑位姿（`map_to_base_` 或 `map_to_odom_ · odom_to_base_`）与上报 `source`。
   新鲜度判定抽成 `lidar_available_locked()` / `external_available_locked()`，后者新增
   状态 `last_external_ns_`（父提交没有任何「外部位姿还在不在」的状态）。
6. 外部位姿分支喂健康状态机时传 `last_odom_ns = now_ns`：外部位姿模式下 `map → odom`
   不依赖里程计，此时「odom 断流」不该成为 LOST 的成因。

Reason: `pose_source` 是运维的开关，不是一次性事件。仲裁必须回答「此刻哪条源可用」，
否则一旦外部位姿接管，雷达恢复后系统没有任何路径可以纠正回来——`auto` 也就失去了意义。
质量判据与「质量不可测」是两件事，混在一起只能靠伪造数值来通过，而伪造的数值会让
`OK` 变成一个不携带信息的绿灯。

Alternatives: ①只把 `active_source_` 改成每拍重算，仍留 `inlier_ratio = 1.0`；
②`kAuto` 下「外部位姿优先级高于雷达」；③固定 `odom_timeout_sec` 之外另加参数控制外部
位姿新鲜度（新增 ROS 参数）。
Rejected: ①留下的是「谁先到谁接管」的同一个病根，只是把症状藏在质量字段里；②外部位姿
通常来自视觉/上位机，精度低于 5 Hz 的 GICP 结果，让低精度源抢占高精度源没有理由；
③D28 第三条纪律要求不新增 ROS 参数，`odom_timeout_sec` 表达的就是「位姿流断了」这一类
成因，够用。

Consequences:
- 三份兵种配置的 `auto` 现在真的会跟随雷达状态；`external` 仍是无条件采用（步兵/重装
  的既定用法不变）。
- `source` 字段变成每拍的真实结论，下游可以据此区分「雷达位姿」与「外部位姿」。
- 外部位姿配置下健康状态只表达新鲜度：`OK` 意味着「位姿在更新」，**不**意味着「配准质量
  好」。这一点写进了 `README.md` 健康契约。
- `test_localization_node` 三条集成用例钉住行为：雷达新鲜时外部位姿被忽略（父提交
  `source=2, x=5.000`）、雷达断流后接管（父提交 `state=2` 且仍未真正接管）、雷达恢复后
  翻回雷达（父提交永远 `source=2`）。

状态：已实现（2026-10-31）。

## D39 参数声明顺序：`HealthMonitor` 按值拷 config，声明晚了就等于没声明

Context: `min_source_points` 与 `max_unobservable_dofs` 在 `README.md` 参数表里写着默认值
0 与 6，三份兵种配置也都列了，`check_params.py` 天天校验它们与 `declare_parameter` 一致——
但节点里这两条 declare 写在 `health_ = HealthMonitor(health_config_)` **之后**。
`HealthConfig` 是按值拷进状态机的，于是这两个参数无论配成什么，状态机里永远是构造那一刻的
默认值：`points_ok` 恒真、`observable_ok` 恒真（`max_unobservable_dofs = 6` 时任何帧都算可观测）。
README 承诺的「点数不足 → DEGRADED」「不可观方向过多 → DEGRADED」两条判据整条是死的。

Decision: 把这两条 `declare_parameter` 移到 `HealthMonitor` 构造之前，与其他 health 参数
放在一起。不加 `set_config()`——参数属于构造期输入，运行期可变配置会把「这一段为什么判
DEGRADED」变成需要看时序才能回答的问题。

Reason: 这是一类**只在配置非默认值时暴露**的缺陷：默认值下行为完全正确，所以谁都没发现。
判据很简单——参数表里有的东西，就必须有一条测试证明它真的改变了行为，否则它只是文档。

Alternatives: 给 `HealthMonitor` 加 `set_config()` 并在构造后回填。
Rejected: 那会让「同一份 config 被读两次、第二次可能晚于第一次的判定」成为合法状态；
`HealthMonitor` 的判定与 `config_` 的对应关系必须是一次性的（D28 ①：只改根因，不铺兜底）。

Consequences:
- `min_source_points: 200` 配上去真的会生效：`test_localization_node` 的
  `MinSourcePointsParameterTakesEffect` 用 250 点进 `OK`、降到 30 点落 `DEGRADED`
  （`reason=insufficient source points`）；父提交同一用例停在 `OK`（`warmup complete`）。
- 将来新增任何 health 参数，都必须写在这段 declare 之后、`HealthMonitor` 构造之前；
  这条约束写在参数块注释里，不靠记忆。

状态：已实现（2026-10-31）。

## D40 配准量测用「点云那一刻」的里程计，不是「配准结束时」的里程计

Context: `map → odom` 的量测是 `T(map←base) · T(odom←base)⁻¹`，其中 `T(map←base)` 来自
GICP、`T(odom←base)` 来自里程计。父提交在 `on_align_timer()` 里分两次加锁：第一次取点云、
时间戳与 `guess`（用的是当时的 `odom_to_base_`），**放锁跑配准**（100–200 ms），第二次加锁
之后才读 `odom_to_base_` 计算量测。于是同一个量测式里，分子是 `t0` 时刻的几何结果，分母是
`t1 = t0 + Δ` 时刻的里程计。1 m/s、Δ=160 ms 时每一次配准都往 `map → odom` 里记进
v·Δ ≈ 16 cm 的假位移，而且是累积的：实测 20 次配准把 `map → odom` 拉出 3.2 m。

Decision: 第一次加锁时把 `odom_to_base_` 一并快照成 `odom_to_base_at_cloud`，`guess`、
量测换算与「再合回 `map → base`」三处都用这个快照；第二次加锁不再读 `odom_to_base_`。
改的是两行读取点，判据是「同一个量测式里的两个量必须属于同一时刻」。

Reason: 这是纯时刻错位，不是精度问题。任何「配准耗时」都会被原样记成 `map → odom` 的
位移，配准越慢、车速越快，漂得越狠——而慢配准本身在 L1 里已经证明是常态（200 ms）。

Alternatives: ①把 `odom_to_base_` 按点云 stamp 插值；②配准期间阻塞 odom 回调。
Rejected: ①需要里程计历史缓冲，而点云与 odom 的时间差已被 L1 压到 12 ms 量级，插值带来的
收益远小于它引入的状态；②那就是父提交的病本身（单线程 + 200 Hz 回调被挡）。

Consequences:
- `test_localization_node` 的 `MapToOdomJitterUnderConstantVelocity`（1 m/s、注入 200 ms
  后端、8 s、20 次配准）把 `map → odom` 的极差钉死：父提交 3.2110 m（`[-3.7990, -0.5880]`），
  本提交 0.0000 m。
- 量测与 `guess` 现在严格同源，EKF 的 `predict` 与 `update` 不再混用两个时刻的里程计。
- 残留误差只剩「点云 stamp 与最近一帧 odom 的间隔」（≤ 5 ms，见 L1 的 `max_odom_lag_sec`），
  属于传感器时间戳对齐范畴，不再是本节点的逻辑错误。

状态：已实现（2026-10-31）。

## D41 PCD 头是不可信输入：先量再分配，畸形就报错

Context: `load_pcd()` 完全信任 PCD 头部：`POINTS` 直接进 `reserve()`，`SIZE/COUNT` 用
`stoi` 直接乘进 `int` 偏移，二进制分支先 `std::vector<char> buffer(stride * points)` 再读。
三种后果都实测到了：`SIZE abc` 抛 `std::invalid_argument`（穿透到 `load_map` 与 executor）、
`SIZE 2000000000` 把字段偏移算成负数/溢出、`POINTS 2000000000` 在没有上限的情况下被
接受（64 位 overcommit 让 `reserve` 成功，于是「声明 20 亿点、实际 1 行」被当成正常地图，
`ok == true`；32 位或真正触碰内存的分支就是 `bad_alloc` 终止进程）。sha256 校验挡不住这些
——文件本来就是这么写的（audit 的 Q6）。

Decision:
1. 头部数值一律不抛异常解析：整数走 `std::from_chars`，浮点包 `try/catch` 后返回 false，
   统一转成 `PcdLoadResult.error`。
2. 三条硬上限（`kMaxPcdPoints = 20'000'000`、`kMaxPcdBytes = 512 MiB`、
   `kMaxPcdFieldBytes = 32` / `kMaxPcdFieldCount = 64`），数值来源写在常量旁的注释里。
3. 二进制段先 `tellg` + `seekg(0, end)` 量出剩余字节，再和 `uintmax_t(stride) * points`
   （乘完再比，不在 32 位里回绕）比较，不够就不分配。
4. ascii 段校验实际行数：行数少于 `POINTS` 即报「数据长度不足」，不再静默截断。
5. 分配与加载调用点各自 `try/catch`，异常一律变成 `error`（节点侧再变成
   「地图不可用」的 `LOST`，见 D36）。

Reason: 地图是可以被人为写坏、被工具写坏的输入，而且写在启动路径上。宁可「响亮地失败，
地图不可用、一帧 TF 都不发」，也不许「静默接受半张地图然后 20 Hz 广播错误位姿」。

Alternatives: ①信任 sha256（校验通过即认为文件正确）——被否决，sha 只证明「没被改动」，
不证明「本来就合法」；②把上限做成 ROS 参数——被否决，这是防御性常量而非现场可调项，
加参数就要配套改 README 表与三份兵装配置（D15/D18 的门禁），收益不抵成本。

Consequences:
- `test_pcd_loader` 从 4 条增至 8 条：`RejectsDeclaredPointCountAboveLimit`、
  `RejectsNonNumericFieldSize`、`RejectsTruncatedAsciiData`、`RejectsOversizedFieldBytes`。
  四条在父提交上全红（`ok == true` 或抛异常），落地后全绿。
- 节点级 `OversizedPointCountSendsNoTransform`：`POINTS 2000000000` 的地图 → 地图不可用、
  `LOST`、`map → odom` 一帧不发。
- 合法地图的行为不变（现有 4 条用例与三份兵种配置的地图都不受影响）。

状态：已实现（2026-11-01）。

## D42 点云「消费」发生在放锁之前，`/tf` 用那一帧点云的时刻打戳

问题（`audit/tasks/02-diesel_localization.md` L6）：`on_align_timer()` 在放锁跑完配准之后
才无条件 `has_cloud_ = false`。配准要 30–200 ms，这期间的每一帧新点云都在 `on_cloud`
里被写进 `latest_cloud_` 并置 `has_cloud_ = true`，然后又被配准结束时那句
`has_cloud_ = false` 一句话抹掉——「没被配过」的帧被记成「已经配过了」。
同一处还有第二个毛病：`publish_tf()` 用 `now()` 打戳，于是 20 Hz 的 `map → odom`
永远标着当前时刻，而位姿其实来自最多一个配准周期之前的那帧点云。

Decision:
1. 「消费」= 在第一次加锁取快照的那一句里完成：`has_cloud_ = false` 与
   `last_align_stamp_ns_ = stamp_ns` 紧跟在快照之后、放锁之前。配准期间到达的帧因此
   留在 `latest_cloud_` 里，下一拍照常配。
2. `publish_tf()` 的 `header.stamp` 用 `last_align_stamp_ns_`（被消费点云的
   `header.stamp`，`RCL_ROS_TIME`），不用 `now()`。
3. 删掉配准结束时那句 `has_cloud_ = false`。TF 闸门（D36）保证 `last_align_stamp_ns_`
   在发出任何 TF 之前已经被赋过值，不存在用 0 号戳广播的路径。

Reason: 位姿是「这一帧点云算出来的」，TF 就该带着这一帧的时刻。重复广播同一个时间戳是
安全的（tf2 按 stamp 覆盖同一键，20 Hz 的流里相邻样本多数是同一个解），而用 `now()`
会让下游把一个可能 200 ms 前的解当成刚算出来的——TF 与 `LocalizationState` 的时间轴
就是这样分叉的。

Alternatives: ①TF 用「配准结束时刻」并同步调整协方差——被否决，那只是把误差藏进协方差，
时间轴仍然不是数据的时间轴；②配准期间继续接收并把帧排队——被否决，队列只会把「用最新帧」
变成「用最旧帧」，且要引入新的无界缓冲。

Consequences:
- `test_localization_node` 增两条用例。`TransformIsStampedWithTheConsumedCloudTime`
  （20 ms 后端、10 Hz 点云、20 Hz 采样 TF 戳）：父提交 TF 戳与最近一帧点云戳最大偏差
  50.150 ms，本提交 0.000 ms。`CloudArrivingDuringAlignmentIsNotDropped`（200 ms 后端，
  在一次配准中途发一帧 77 点的帧，帧身份用点数表示）：父提交随后 600 ms 内配到的源帧
  只有上一帧的 10 点，本提交配到了那一帧 77 点。
- 引入 `AlignCallLog`：配准替身把每次调用收到的源点数记下来，测试才能区分「新帧被配了」
  还是「老帧又被配了一次」。这只是测试替身的观测点，不进入生产路径。
- `map → odom` 的 TF 值不变，只有时间戳变；`state` 话题与协方差路径不受影响。

状态：已实现（2026-11-02）。

## D43 协方差按残差与内点率如实填充，没有质量信息时写「不知道」而不是 0

Context: `to_msg_state()` 把 `PoseWithCovariance::covariance` 整块填 0（审计 L7）。
`PoseWithCovariance` 的语义里方差是「这个位姿有多准」的度量：0 方差等于**无限权重**。
下游只要按协方差加权（导航的 EKF、任何融合节点），就会把本仓的配准结果当成绝对真值，
而「其实不知道这一帧好不好」这件事没有任何字段看得出来。问题不在于数值标定不准，
而在于这条消息**表达了它并不知道的东西**。

Decision:
1. 新增 `PoseUncertainty`（是否带配准质量、残差、内点率、逐方向可观掩码、不可观倍数）
   与 `pose_covariance()`；`to_msg_state()` 增加**必填**的 `uncertainty` 参数，
   不留默认值——每个调用点都必须就「这位姿有多准」表态。
2. 只填对角。配准残差没有给出方向间的相关性，编造非对角项等于凭空创造信息。
3. 位置方向 σ = `max(残差, 1 cm) / sqrt(内点率)`（内点率下限 5 %），姿态方向
   σ = 位置 σ / 1 m 杠杆，前 3 项 σ²、后 3 项 σ²；不可观方向再乘
   `filter_unobservable_noise_scale²`（与融合层共用同一个参数）。
4. 没有配准质量时（从未配准、`INITIALIZING`/`LOST`、外部位姿源）6 个对角一律写 1e3。
   1e3 与「10 m 标准差上限」同量级，语义是「无信息」，可被任何下游安全地当废物降权。
5. 非有限残差按最坏情况（10 m）折算，不允许 NaN 漏进协方差。

Reason: 残差是配准后端唯一给出的、米制的直接质量观测量，内点率是它的可信度权重，
把两者折成方差不需要任何标定设备；1 cm 下限与 10 m 上限把「浮点噪声」和「无信息」两端
钉死，中间区域单调。协方差因此在下游是可用的：好帧 ≈ 1e-4 m²、DEGRADED 帧 ≈ 0.2 m²、
无信息 1e3 m²，量级差本身就是语义。

Alternatives: ①保留 0 并只在文档里写「未填充」——被否决，下游不会读文档，而且 0 是一个
**有含义的错误值**，比缺失更坏；②填固定常数（如 0.01 m²）——被否决，那是把「好帧」和
「退化帧」写成一样，等于又回到不表态；③改 `.msg` 给协方差加语义注释——被否决，`.msg`
是跨仓契约（`contracts.sha256`），改注释也要走契约变更流程，而这里需要的是**填对值**。

Consequences:
- `test_conversion` 增 6 条用例（无质量 → 1e3；好帧 σ² = (0.05/√0.9)²；差帧方差 > 50 倍；
  不可观方向 ×scale²；NaN 残差 → 10 m 上限；消息里带的就是这份协方差）。
- `test_localization_node` 增 2 条节点级用例：`INITIALIZING` 时 6 个对角为 1e3、`OK` 时为
  1e-4 且非对角为 0；外部位姿接管后回到 1e3（不沿用上一帧雷达质量）。父提交三个读数全是 0.000。
- 协方差随 `filter_enabled` 开关**不变**：它是位姿的公布属性，不是滤波器的内部状态。
  `filter_enabled: false` 时的「逐字节等价」指位姿与 TF（D24），协方差按定义要变——
  父提交的 0 本来就是缺陷。
- README「健康契约」新增「协方差契约（强制）」段；没有新增 ROS 参数，`.msg` 未变。

状态：已实现（2026-11-03）。

## D44 里程计订阅按 README 的 `sensor_data` 收，而不是比声明更严

Context: README 的接口表把 `/aft_mapped_to_init` 声明为 `sensor_data`，但节点对它的订阅是
`rclcpp::QoS(50)`（reliable，审计 L8）。上游 `point_lio` 按 `sensor_data` 用 best_effort 发布，
DDS 判定 reliability 不兼容，于是**一帧都到不了回调**：节点看到的现象是「里程计断流」，
reason 里只会说没收到，没有任何线索指向「是我们自己的订阅太严」。同一个文件里同时存在
三套 QoS（输出 reliable/transient_local、点云 `SensorDataQoS`、里程计 `QoS(50)`），
这种不一致本身就是缺陷的温床。

Decision:
1. 里程计订阅改 `rclcpp::SensorDataQoS()`（best_effort、depth 5），与点云订阅同一套语义。
2. 订阅建立后打一条 INFO，把实际生效的 reliability 与 depth 打出来——现场排障时
   「我们到底以什么 QoS 在收」必须能一眼看到，而不是去读代码猜。
3. 外部位姿 `/localization/external_pose` 保持 `QoS(20)` reliable 不动：README 没有为它
   声明 QoS，改它没有需求依据（`README.md` 是唯一需求来源）。

Reason: 需求来源是 README，代码没有资格比自己的接口声明更严。兼容方向也不对称——
best_effort 的订阅者能收 reliable 的发布者，反之不行，所以「反正我们的测试都用 reliable
发布、收得到」不能当作不修的理由；恰恰是最需要它的场合（上游用 best_effort）会静默失败。

Alternatives: ①保留 reliable，要求上游改成 reliable——被否决：`point_lio` 不在本仓，
为一个订阅偏好去改跨仓话题契约，且违反 README；②保留 `QoS(50)` 只把 reliability 改
best_effort——被否决：`sensor_data` 的 depth 5 语义是「只关心最新」，堆 50 帧旧里程计会把
`last_odom_ns_` 往回带，而时间是这条链路的硬约束（D40）；③为 reliability 新增 ROS 参数——
被否决：本轮不新增任何 ROS 参数（README 参数表 / `declare_parameter` / 3 份兵种 yaml
三方零变更）。

Consequences:
- 新增节点级用例 `BestEffortOdometryUpstreamIsReceived`：上游按 README 用 best_effort 发布
  1.5 s。父提交 `odom_received=0 odom_processed=0`，DDS 同时打出
  `offering incompatible QoS ... Last incompatible policy: RELIABILITY_QOS_POLICY`；
  本提交 `odom_received=146 odom_processed=146`，启动日志为
  `odometry 订阅 QoS: best_effort, depth=5`。
- 既有的 13 条节点级用例全部用 reliable 发布里程计，仍然通过——正好证明兼容方向没被写反。
- README 无需改动：它本来就是这么声明的，改的是代码。

状态：已实现（2026-11-03）。

## D45 内置 ICP 的收敛判据按量纲拆成「米」与「弧度」，预算耗尽必须说明原因

Context: `IcpAligner` 用同一个 `AlignOptions::transformation_epsilon_m`（默认 1e-4）同时比
平移增量的模与旋转增量的角度（审计 L11）。两个量不是同一个量纲：1e-4 m 是 0.1 mm，
1e-4 rad 是 0.0057°，比 float32 点云能表达的姿态精度还细。字段名说的是米，实际兼职当弧度
用，于是同一个数字在两种量纲下含义差了两个数量级——给平移定的容忍度，悄悄变成了给姿态定的
容忍度。另一半缺陷在出口：跑满 `max_iterations` 仍未收敛时 `AlignResult::error` 是空的，
调用方只看到一个 `converged=false`，既分不清「数据坏」与「阈值严」，也没法在日志里留下线索。

Decision:
1. `AlignOptions` 新增 `transformation_epsilon_rad`（默认 1e-3 rad，即 0.057°/轮），
   `transformation_epsilon_m` 保留默认 1e-4 m；两者**分别**比较，两项都满足才算收敛。
2. 预算耗尽时填 `error`：说明跑了几次迭代、最后的平移增量与姿态增量各是多少、对应阈值是多少
   （`max_iterations == 0` 单独给一句「一次迭代都没执行」）。
3. 不新增 ROS 参数：`transformation_epsilon_*` 目前只有 `AlignOptions` 的默认值，节点不暴露；
   现场要调就先调 `align_max_iterations`。

Reason: 判据必须在自己的量纲里可解释。0.1 mm 的平移容忍与 0.057° 的姿态容忍都是「配准已经
不动了」的合理刻画，而 0.0057° 不是——它把一个数值精度问题伪装成一个算法收敛问题，噪声一大
就只能在「多跑几次迭代」和「报未收敛」之间二选一。另外 `AlignResult::error` 是本仓唯一的
「为什么失败」通道（`load_map`、`pcd_loader`、`HealthMonitor` 都用它），让它空着等于让调用方
失明。

Alternatives: ①只把默认值从 1e-4 调到 1e-3，仍然共用一个字段——被否决：那只把「弧度太严」
换成「米太松」（1e-3 m = 1 mm 的平移容忍对 5 Hz 配准偏松），量纲混用本身没解决；
②新增 ROS 参数暴露两个阈值——被否决：本轮不新增任何 ROS 参数（README 参数表 /
`declare_parameter` / 3 份兵种 yaml 三方零变更）；③未收敛时返回 `converged=true` 附上 warning——
被否决：`converged` 是健康判据的输入，让它说谎等于把缺陷藏进状态机。

Consequences:
- `test_icp` 增 2 条用例，父提交上两条都红：
  `MeterThresholdDoesNotSetRotationTolerance`（`eps_m=1.0`、初始偏差 0.2 rad，非周期点云
  600 点）父提交 `iterations=1`、残余角度 `0.1838 rad` 就宣布收敛；本提交 `iterations=10`、
  残余角度 `0.0000 rad`。`ExhaustedBudgetExplainsItself`（`max_iterations=1`）父提交
  `converged=0 iterations=1 error=''`；本提交
  `error='未收敛：跑满 1 次迭代后位姿变化仍超过阈值（平移 0.032076 m ≥ 0.000100 m，姿态 0.021435 rad ≥ 0.001000 rad）'`。
- 诚实记录：审计说的「几乎不收敛」在合成点云上没有复现——规则网格与 1 cm 噪声点云都是
  2 次迭代内收敛（旋转增量先掉到 1e-4 rad 以下），所以本条的实测危害是「字段语义混用 +
  失败无说明」，而不是「必然不收敛」；红证据因此取「米制阈值被当成弧度阈值」与「预算耗尽
  error 为空」两点，而不是硬凑一个不收敛的场景。
- PCL GICP 后端不受影响：它用自己的收敛判据，`transformation_epsilon_rad` 只服务于内置 ICP。
- 节点侧行为变化：默认配置下旋转判据从 1e-4 放宽到 1e-3 rad；配准未收敛的日志里现在带完整
  的阈值与增量说明（`localization_node.cpp` 的 warn 直接打印 `result.error`）。

状态：已实现（2026-11-03）。

## D46 不可观方向的增益锁在 1 % 上，协方差对角加硬上限

Context: 融合层对不可观方向的抑制此前只靠一条「量测噪声倍数」：`filter_unobservable_noise_scale`
= 10 把该方向的量测方差放大 100 倍，于是 `5 Hz` 下瞬间的卡尔曼增益只有约 1 %。但增益是
`P_ii / (P_ii + R_ii)`，分子不是常数——`predict()` 每次按 0.05 m/s 往协方差里加，`P` 单调
增长且没有任何上限。中间只要有一段时间没有配准（重定位、雷达断流、阈值放宽的窗口），分子
就追上分母：实测外推 100 s 后 `cov[x] = 0.2525 m²`，1 m 的量测让被标为不可观的方向动了
0.5025 m，隐含增益 0.502（审计 L12）。同一个没有上限的 `P` 还带来第二个隐患：外推 1e5 s
后 `cov[x] = 250 m²`、`cov[rx] = 40 rad²`，配置了 `filter_enabled: true` 却长时间没有量测
的场景里，这些数会一路涨到 `double` 都不敢再往上乘，增益则贴着 1——把「不信」变成「只信」。

Decision:
1. 不可观方向的增益加硬上限 `kMaxUnobservableGain = 0.01`：噪声倍数仍然决定「有多小」，
   但即使 `P` 长大到使比例式算出的增益超过 1 %，该行增益也被压回 1 %。
2. `predict()` 里给协方差对角加物理无关的上限 `kMaxVarianceTranslationM2 = 1.0`、
   `kMaxVarianceRotationRad2 = 0.25`：只为保证永不溢出成 `inf`/`NaN`，不是精度断言。

Reason: README 参数表承诺的语义是「该方向仅约 1 % 权重」。一条只靠噪声倍数实现的 1 % 是
瞬时的——它描述的是「刚重置完的滤波器」，不是「跑了两分钟之后的滤波器」。把承诺写成硬上限，
才让 README 那句话在任何运行时长下都成立。上限取 1 m² / 0.25 rad² 是因为健康契约里
`lost_timeout_sec = 1.0`：正常流程中 1 s 没有配准就 LOST，`P` 根本涨不到这两条线，
它们只在「配置错误/长期无量测」的路径上兜底。

Alternatives: ①只把 `unobservable_noise_scale` 从 10 调到 100——被否决：那只是把拐点从
100 s 推到 1000 s，`P` 依然无上限，且噪声倍数同时影响可观方向的滤波强度；
②不可观方向直接零增益——被否决：README 与 D23 都说「少听而不是不听」，1 % 硬上限既满足
「几乎不动」（1 m 量测只动 1 cm），也保留了「恰好成立的观测能进来一点」；
③对 `P` 做归一化/滑动重置——被否决：那是把「不知道」换成「假装知道」，且在无配准时
会掩盖退化（`HealthMonitor` 正需要 `P` 单调增长来体现「越来越不确定」）。

Consequences:
- `test_pose_ekf` 增 2 条用例，父提交上两条都红：
  `UnobservableDirectionWeightStaysCapped`（外推 100 s 后给 1 m 量测）父提交
  `cov[x]=0.2525 估计移动=0.5025 m（隐含增益 0.502）`；本提交 `估计移动=0.0100 m（隐含增益 0.010）`。
  `CovarianceStopsGrowing`（外推 1e5 s）父提交 `cov[x]=250.0025 cov[rx]=40.0001`；本提交
  `cov[x]=1.0000 cov[rx]=0.2500`。
- 既有 `UnobservableDirectionTrustedLess`、`SmoothsAlternatingMeasurementNoise` 全部仍通过：
  1 % 上限比原来的比例式更保守，没有改变「可观方向正常滤波」的行为。
- README 参数表 `filter_unobservable_noise_scale` 一行补上「权重本身另有 1 % 硬上限」，
  与代码一致；不新增任何参数。

状态：已实现（2026-11-03）。

## D47 EKF 入口挡非有限值、协方差用 Joseph 形式并对称化

Context: `PoseEkf` 的三处入口——`reset()`、`predict(dt)`、`update(measurement)`——都不检查
数据是不是有限数（审计 L13）。配准失败、上游里程计被除零污染、TF 里混进 NaN，任意一条都可能
把一个 NaN 位姿送进来；`predict()` 的守卫写的是 `dt_sec <= 0.0`，而 NaN 的任何比较都为假，
所以 `dt` 一旦是 NaN 就直接越过守卫把协方差写成 NaN。写进去之后没有任何出口：估计值 NaN →
残差 NaN → 增益 NaN → 协方差 NaN，此后每一帧 `/tf` 与 `/localization/state` 都是 NaN，
而且 `pose_valid` 仍然是 `true`。另一半是协方差更新式：原来用 `(I - K) P`，并附了一句注释说
「R 与 P 都对称正定，简化形式足够稳定」——但 D46 的 1 % 增益上限本身就意味着 `K` 不再最优，
这条前提已经不成立了。

Decision:
1. `reset()` / `predict()` / `update()`（含 `enabled == false` 的透传分支）全部先判
   `is_finite()`；非有限的**量测直接丢弃**、非有限的 `dt` 直接忽略、非有限的 `reset` 直接忽略，
   估计值与协方差保持不动。**不 reset 滤波器**——把 NaN 当成「滤波器坏了」而去重置，等于把
   一次上游坏数据升级成一次位姿跳变。
2. 协方差更新改 Joseph 形式 `(I-K)P(I-K)ᵀ + K R Kᵀ`，随后 `P ← (P + Pᵀ)/2`。

Reason: 丢掉一帧量测的代价是「这一拍保持外推」，而让 NaN 进状态的代价是「此后所有输出作废、
且状态机毫无察觉」。这两者是数量级不同的故障，入口处判有限性是最便宜的止损点。Joseph 形式的
意义正是「对任意增益都保持对称半正定」，与 D46 引入的钳制增益天然配套；对称化则是消除
`(I-K)P(I-K)ᵀ` 与 `KRKᵀ` 相加后最后一位的不对称——下游若用 `P` 的逆做加权，非对称矩阵会让
结果依赖程序顺序。

Alternatives: ①检测到非有限就 `reset()` 到最近一次有效位姿——被否决：那是用一次位姿跳变掩盖
上游问题，且 `reset()` 会把协方差缩成一次量测的规模，等于假装「刚刚精确知道位姿」；
②`std::clamp` 掉 NaN（`std::clamp(NaN, a, b)` 返回 NaN）——不解决任何问题；
③继续用 `(I - K) P` 并在注释里补一句「增益已钳制」——被否决：注释不能替代公式，Joseph 形式
的成本是两次 6×6 乘法，在 5 Hz 下不可测量。

Consequences:
- `test_pose_ekf` 增 4 条用例。父提交上三条红：`NonFiniteMeasurementIsDropped`
  （`估计 x=nan 有限=0`）、`NonFinitePredictionIsDropped`（`协方差有限=0`）、
  `NonFiniteResetIsIgnored`（`估计 x=9.0000 y=inf`）；`CovarianceStaysSymmetricAndPositive`
  在父提交上同样通过（对角矩阵下两种更新式数值等价），作为回归守卫保留，不冒充红证据。
- 关闭滤波（`filter_enabled: false`）时行为不变：仍逐字节透传，只是透传前多判一次有限性。
- 如实记录：Joseph 形式与对称化在本仓当前的对角协方差结构下**没有可观测的数值差异**，
  它们防的是「将来引入非对角项」与「增益被钳制后的非最优性」；本条的红证据全部来自
  非有限值路径。

状态：已实现（2026-11-03）。

## D48 GICP 的 target 缓存按「地址 + 点数 + 内容指纹」识别，参数每帧下发，迭代次数读法收进一个类

Context: `PclGicpAligner` 复用同一个 PCL GICP 对象、只在 target 变了才 `setInputTarget`（D27
的 2 倍加速就是这里来的）。但「target 变了」的判据是**裸指针地址相等**（审计 L14）：
`map = load_pcd(...)` 这种整体赋值不会改变对象地址，地址相等、内容全变，缓存照样命中。
结果是 GICP 对着旧靶标优化、`evaluate_alignment()` 用新靶标算质量——读数变成
「`converged=0` 或位姿来自旧地图，而内点率却是 1.0」这种自相矛盾的组合，而且失败原因指向
「GICP 未收敛」，与真因（靶标没换）毫无关系。同一段代码还有两处隐式假设：PCL 参数只在
`!configured` 时下发一次（`set_options()` 这类后置改参会被静默吞掉），以及直接读
`gicp.nr_iterations_` 这个实现细节字段。

Decision:
1. 缓存键从「地址」改成「地址 + 点数 + 16 个等距采样点的坐标和（4 个 float）」；
   任一不符即重新 `setInputTarget`。
2. `setsMaximumIterations` / `setMaxCorrespondenceDistance` / `setTransformationEpsilon`
   每帧下发（三个 setter 只是写成员），并新增 `set_options()`，下一帧生效。
3. `nr_iterations_` 的读取收进 `.cpp` 内的一个派生类 `GicpWithIterationCount`，
   PCL 版本耦合点从「散落在 `align()` 里」变成「一个类的一行」。

Reason: 缓存的目的只是省掉「重算 target 协方差 + KdTree」这段最贵的预处理，前提必须是
「target 真的没变」。地址相等只是「同一个对象」，不是「同一份数据」——保一个错误的缓存命中，
代价是本地化静默对准旧地图，而这条路径恰恰出现在「地图重载」这种最需要正确的时刻。指纹用
16 个等距采样点的坐标和，正常流程下命中时三个 float 和逐位相同、零误判；不命中时最坏情况
是多算一次 target 预处理（就是 D27 之前的代价），不会算错。参数每帧下发的成本不可测量，
换掉的是「配置一次」这种在 `set_options()` 面前必然失效的写法。

Alternatives: ①缓存里存 `PointCloud` 的深拷贝并逐点比较——被否决：地图是几十万点，
逐点比较比重新预处理还贵；②给 `PointCloud` 加版本号/`shared_ptr` 世代——被否决：要改
公共数据结构与调用方，收益不抵改动面；③干脆不缓存、每帧 `setInputTarget`——被否决：
离线基准里这是 2 倍开销（D27），而指纹方案把「命中」的收益完整保留；④保留
`nr_iterations_` 的直读、只加注释——被否决：注释不能隔离版本耦合。字段改名时两种写法都会
编译失败，区别在于失败的位置：直读让 `align()` 整体报错，派生类只让「取迭代次数」这一处
报错，改动边界清楚。

Consequences:
- `test_pcl_gicp` 增 2 条用例。`TargetCacheInvalidatesWhenContentChanges`（同一个对象整体
  平移 3 m，等价于地图重载）父提交 `converged=0 iterations=0 inlier=1.000 error='GICP 未收敛
  （iterations=0）'`——失败但对的是旧靶标；本提交 `converged=1 iterations=1 inlier=1.000
  x=0.050`。`OptionsTakeEffectAfterSetOptions`（`max_iterations` 从 1 改回 50）父提交因缺少
  `set_options()` 无法编译，故红证据只取前一条，本条作为「参数每帧下发」的守卫。
- 点云选择有讲究：格点在 0.3 m 间距下平移 3 m 与自身重合（正好 10 格），用它测「靶标换了」
  会得到假阴性；用例改用 LCG 生成的非周期点云，注释里写明了原因。
- `AlignOptions` 的语义不变，节点侧零改动（节点不调用 `set_options()`）。

状态：已实现（2026-11-03）。

## D49 可观性的旋转力臂取「被修正位姿的原点」，而不是本体位置

Context: `analyze_observability()` 用点面残差构造信息矩阵，旋转自由度的雅可比是
`(p - lever) × n`。父提交把 `lever` 写死成 `transform.translation()`，也就是配准时刻的
**本体位置**——因为 `transform` 是 `map → base`。但下游被修正的量不是它：滤波启用时状态是
`map → odom`，可观掩码用来决定「这一维要不要接受配准修正」。两套语义在 `odom` 原点与本体
重合时完全等价（启动那一刻就是如此），一旦机器人沿场地跑出几十米就开始分叉：绕本体转
δθ，本体只动 0；绕 `odom` 原点转同样的 δθ，本体要动 |`odom → base`|·δθ。审计 L15 指的就是
这条错位。

Decision:
1. `analyze_observability()` 增加可选末参 `const Eigen::Vector3d* lever_origin = nullptr`：
   `nullptr` 表示绕 `transform.translation()`（本体）转，与父提交一致。
2. 节点在 `on_align_timer()` 里，与点云时间戳、`odom → base` 快照同一把锁内取
   `map_to_odom_.translation()`，作为力臂传下去。人工重定位注入（`relocalizing`）本来就不做
   方向约束，不受影响。
3. 力臂仍然是「绕什么点转」的选择权，不是新参数：不新增 ROS 参数，也不改 `.msg/.srv`。

Reason: 掩码的语义只有一种解释方式才说得通——它描述**被修正量**的分量是否被约束。既然 EKF
修的是 `map → odom`，雅可比就必须对 `map → odom` 求导，旋转力臂只能是 `odom` 原点。力臂
取错不会崩，只会安静地给出错的结论：40 m 杠杆把旋转信息放大到 10^6 量级，归一化后 4 个
方向掉到阈值以下，于是「单面墙的法向平移」这种最可信的方向被判成不可观、修正被清零。

Alternatives: ①继续用本体力臂、只把掩码注释成「本体坐标系下的可观性」——被否决：文档改了
语义，下游仍然按 `map → odom` 用它，错位照旧；②把 EKF 状态改成 `map → base` 以迁就力臂——
被否决：那会毁掉「量测之间 `map → odom` 应保持常数」这个预测模型（D24）；③力臂做成 ROS
参数——被否决：它不是可调量，是「量测方程对谁求导」的数学事实，配错了只能错；④只在
`|odom → base|` 超过某阈值时才切换力臂——被否决：同一帧的数据不应该有两种语义。

Consequences:
- `test_observability` 增 2 条用例。`RotationLeverFollowsTheCorrectedFrame`（地面 + 单墙，
  机器人距 `odom` 原点 40 m）：父提交语义（力臂 = 本体）`unobs=5 cond=5.04e+06`、6 个方向里
  4 个判断与正确语义相反；本提交 `unobs=1 cond=616`、翻转 4/6。`RotationLeverDefaultsToTheBodyPose`
  守住默认值：不传力臂时信息矩阵与显式传本体重合逐位相等。
- 父提交没有第 7 个参数，这条用例在父提交上无法按原样编译；红回执用「把调用改成本体语义
  （6 参）」的方式取，跑出的正是父提交的真实行为。
- `odom` 原点与本体重合时两种算法逐位相同，因此既有的三条用例与节点行为在启动阶段零变化。
- README 的「可观测性与裁切」补一句力臂口径。

状态：已实现（2026-11-03）。

## D50 算法路径与里程计/发布路径分属不同回调组，跑在多线程执行器上

Context: 这一版的算法路径全部是**同步、长耗时**的：5 Hz GICP 单帧几十到上百毫秒、残差聚类
在整张地图上建索引、可观测性在收敛位姿上做一次特征分解。父提交把它们和 `sensor_data` 的
里程计回调、50 Hz 的状态定时器塞进同一个单线程 `rclcpp::spin()`：配准在算的时候，里程计帧
只能排队，等它跑完再被处理，`now - header.stamp` 于是远超 `odom_timeout_sec`，健康状态把
「自己没来得及处理」误报成 `odometry stale`，一路退到 `LOST`。审计 L1 与 L16 是同一条根因
的两面：L1 说症状（误报断流），L16 说范围（整条算法路径都在那一个线程里）。

Decision:
1. 生产入口改用 `rclcpp::executors::MultiThreadedExecutor`，线程数
   `std::clamp(std::thread::hardware_concurrency(), 2, 4)`：下限 2 保证「算法」与「收发」
   永远有各自的线程，上限 4 因为回调组已经按「谁阻塞谁」分好，再多只是让毫秒级回调互相插队。
2. 六个互斥回调组：`odom`（里程计 + 外部位姿）、`cloud`（点云）、`align`（配准 + 可观测性）、
   `obstacle`（残差聚类与障碍发布）、`publish`（状态与 TF 定时器）、`service`（重定位服务）。
   同一组内互斥（同一个状态机不该被并发进入），组间并行。
3. 分类告警：里程计没收到与收到但积压是两种成因，`reason` 分别写
   `no odometry received` / `odometry stale: <age>s (no samples)` /
   `odometry stale: <age>s (processing backlog <lag>s)`。
4. 验收用「忙等配准 + 单线程对照组」：负载必须足以证明执行器起了作用，否则这条用例
   什么也没验证。

Reason: 「用多开线程糊弄」之所以被审计列为禁区，是因为把回调丢进线程池并不等于解开了阻塞——
真正起作用的是回调组划分：组内互斥保住状态机不被并发踩，组间并行让里程计不必排在配准后面。
线程数取 `clamp(hw, 2, 4)` 而不是 `hw`：配准与聚类本来就串在各自的组里，再多线程只会让
`mutex_` 竞争加剧；取 `hw` 在 1 核机器上会退化成单线程，所以下限钉死 2。

Alternatives: ①只把配准丢进 `std::thread`、其余保持单线程——被否决：`has_cloud_`/`map_to_odom_`
的锁粒度会变成隐式约定，且回调组已经提供了同一件事的标准做法；②`AsyncParametersClient`/
`rclcpp::Async` 服务化配准——被否决：引入一个进程内服务边界，延迟与失败模式都变复杂；
③线程数直接取 `hardware_concurrency()`——被否决：1 核或 `hardware_concurrency()==0` 时
退化，且没有证据表明超过 4 个线程有收益；④把 `state_rate_hz` 降下来让单线程也跑得动——
被否决：契约要求 ≥ 50 Hz，降频率是拿需求迁就实现。

Consequences:
- `test_localization_node` 增 1 条用例 `AlgorithmPathDoesNotStarveTheOdomPath`：150 ms 忙等
  配准 @ 5 Hz 跑 2 s，多线程回执 `LOST=0 state_hz=50.0 max_odom_lag_ms=1.3 odom_processed=760
  align_runs=19`；同一条用例里再跑一遍单线程执行器作对照组，回执 `state_hz=15.0`——对照组
  就是「改前坏」的可复现证据，且它是断言的一部分：对照组不塌说明负载不足以证明结论。
- 测试台 `NodeHarness` 增 `threads`（1 = 单线程执行器）与 `BusyAligner`（忙等而不是 `sleep`）。
- 生产入口之外没有代码改动：单测直接把节点放进自己的执行器里 spin，不受 `main` 影响。

状态：已实现（2026-11-03）。

## D51 聚类判新鲜度用节点时钟上的收到时刻，不用点云 header 的传感器时间戳

Context: `on_obstacle_timer()` 原先用 `now().nanoseconds() - latest_cloud_stamp_ns_ > 1 s` 判断
「这帧点云还新鲜吗」。`now()` 是节点时钟，`latest_cloud_stamp_ns_` 来自点云 header，是传感器
（或上游仿真）的时间戳——两个时钟域。同一个函数里给里程计新鲜度用的却是 `last_odom_ns_`
（收到时刻），注释也写着「别跨时钟域比较」，两套做法自相矛盾。跨域相减的后果是双向的：
传感器时钟慢几秒，每帧新鲜点云都被当成过期丢掉（聚类彻底不工作）；传感器时钟快，过期数据
会被当新鲜数据聚类。同一段还有第二个闸门问题：`if (!has_cloud_) return;` 里的 `has_cloud_`
在配准取走数据的瞬间就被清掉（D42），于是 10 Hz 的聚类在两次配准之间的大部分时间直接返回。

Decision:
1. 新鲜度改用 `last_cloud_rx_ns_`（`on_cloud()` 里用节点时钟记录的收到时刻），阈值
   `kObstacleCloudFreshnessNs = 1 s` 提成具名常量并注明时钟域。
2. 闸门从 `has_cloud_` 改成「收到过点云」（`last_cloud_rx_ns_ > 0`），聚类处理「最近收到的
   那帧」，不要求它还在等配准——这与 D42 之后 `has_cloud_` 的语义一致。
3. 发布出去的 header 时间戳不变，仍然是那帧点云自身的时刻：改的是判据用的时钟，不是消息语义。

Reason: 「新鲜」是一个关于**本进程多久以前收到数据**的判断，只有节点时钟能回答。传感器
时间戳回答的是「数据在世界时间里是什么时候采的」，两者相等只是因为上游恰好用同一个时钟；
一旦换成仿真时间、回放 bag 或跨机时钟偏差，跨域相减就变成无意义的差值。而这类配置恰恰是
本仓的验收环境（container + 仿真），把两条时钟域混在一起等于让聚类在仿真里静默失效。

Alternatives: ①改成比较 header 时间戳与「最近一帧点云的 header 时间戳」——被否决：那只能判
「有没有新帧」，判不了「这帧离现在多久」，上游断流时依然判成新鲜；②用 `rclcpp::Time` 的
`clock_type` 强转把两域对齐——被否决：`RCL_ROS_TIME` 与 `RCL_SYSTEM_TIME` 的互转在参数
`use_sim_time` 下语义仍然不同，等于把问题藏进类型系统；③保留 `has_cloud_` 闸门、另加一个
「聚类专用」的脏标记——被否决：多一个状态就要多一处清零点，而「收到过点云 + 1 s 时限」
已经完整表达了判据。

Consequences:
- `test_localization_node` 增 1 条用例 `ObstacleClusteringUsesReceiveTimeNotSensorStamp`：
  传感器时钟偏移 −10 s、2000 ms 窗口。父提交 `障碍帧数=0`（每帧都被判过期）；本提交
  `障碍帧数=95`，并且发布戳与点云戳偏差 `0 ms`。
- 测试台 `publish_cloud()` 增 `stamp_offset_ns`（只改 header 时间戳，收到时刻仍是节点时钟），
  并新增障碍话题订阅与计数，用来观测聚类是否真的在跑。
- 附带效果：聚类不再依赖「点云正在等配准」，10 Hz 的节拍在配准 5 Hz 时不再有半拍空转。

状态：已实现（2026-11-03）。

## D52 删掉从未定义也从未调用的 `update_health()`

Context: `localization_node.hpp` 里声明了
`void update_health(const AlignResult& result, std::int64_t stamp_ns);`，但全仓没有定义、也没有
任何调用点（`grep -rn update_health src/` → 1 行，就是声明本身）。健康状态实际是在
`on_align_timer()` 里直接调 `health_.update(...)` 更新的。这条声明不参与编译、不参与链接，
唯一的后果是读代码的人会以为「健康更新发生在别处」，并在改动健康逻辑时去找一个不存在的函数。

Decision: 直接删除这条声明，不补实现、不留 `TODO`。

Reason: 死声明是**信息污染**而不是潜在扩展点：真需要这个函数时，重新声明一行是零成本；
而留着它，每次有人读健康逻辑都要多排除一个选项。审计把它列进附带项，正是因为这类残留
会持续消耗读者的注意力，却不产生任何行为差异。

Alternatives: ①补一个实现把 `on_align_timer()` 里的健康更新搬进去——被否决：那是纯重构，
与本次审计的任何一条发现都无关，且会把「批量更新健康」的语义拆成两处；②标 `[[maybe_unused]]`
或加注释「保留待用」——被否决：私有成员函数本来就不会触发未使用告警，注释只是给残留找借口。

Consequences:
- 无行为变化：删除前后 `colcon build` + `colcon test` 都是 142 tests / 0 failures。
- 回执形式与其它条目不同：死声明没有可执行的「改前坏」证据。本条的证伪材料是调用图本身
  （1 处声明、0 处定义、0 处调用），删除后构建与测试不变，这两条一起构成完整证据。

状态：已实现（2026-11-03）。

## D53 「地图上没有对应物」的残差用一个具名的有限哨兵值，不用裸字面量 4.0

Context: `cluster_against()` 对每个源点做「以该点为心、边长 = `residual_threshold_m`」的
27 邻格搜索。一个目标点都没找到时，真实距离只有下界（> 阈值）、没有上界；父提交把这种点的
残差写成 `4.0 * config_.residual_threshold_m`——一个没有名字、没有来源说明的字面量，默认阈值
下等于 1.2 m。这个数会经 `mean_residual_m` 出现在 `DynamicObstacle` 消息里，被下游当成
「这簇离地图多远」的度量，因此它其实是**消息契约的一部分**，却被埋在实现的一个三元表达式里。

Decision:
1. 提成公开常量 `inline constexpr double kUnmatchedResidualMultiple = 4.0;`
   （`residual_clusterer.hpp`），注释写明它是「`residual_threshold_m` 的倍数」。
2. 保留取值 4.0，不改算法行为。
3. 用一条单测把值钉成契约：无邻格簇报 `4 × 阈值`，有邻格簇报真实距离，且两者必须分得开。

Reason: 残差占位值要同时满足三件事——(a) 恒大于阈值，否则会被任何按阈值过滤的逻辑当成
内点；(b) 有限，否则簇均值变 NaN、消息序列化不了；(c) 与「真实距离」处在同一量级，让
`mean_residual_m` 仍可用于簇间比较。0 和 inf 分别破 (a) 与 (b)；比 4 更大的值会随阈值线性
放大，让均值失去分辨率。这些理由必须和数字写在一起——数字会被人「顺手调大一点」，理由不会。

Alternatives: ①改成 `std::numeric_limits<double>::infinity()` 并在下游过滤——被否决：
`mean_residual_m` 是 `double` 字段，inf 会把整个簇的均值污染成 NaN；②改成 0 并在消息里加
`bool matched` 字段——被否决：改 `.msg` 要走 `contracts.sha256` 与下游联调，收益不抵改动面；
③把上限做成 ROS 参数——被否决：多一个没人会调的参数，违反 D28「不新增参数」的纪律；
④用 `2 ×` 或 `10 ×`——被否决：2 倍离阈值太近（在 `residual_threshold_m` 稍有抖动时不再是
「明显超出」），10 倍会让 30 cm 阈值下的均值涨到 3 m，与真实障碍物（≤1 m 量级）不可比。

Consequences:
- 无行为变化：默认阈值下无邻格簇的 `mean_residual_m` 仍是 1.2 m。
- `test_residual_clusterer` 增 1 条用例 `UnmatchedPointsReportTheDocumentedResidual`：
  `L17 回执: 无邻格簇残差=1.200 m（阈值 0.30 × 4.0）有邻格簇残差=0.545 m`，并断言占位值
  恒大于阈值、真实距离不被占位值覆盖。
- 本条没有「改前坏」的行为证据：父提交的数值是对的，坏的是「这个数字没有出处」。红回执因此
  是静态事实——父提交里是裸字面量 `4.0 * config_.residual_threshold_m`、头文件里没有这个
  常量；本提交把同一件事变成「一个名字 + 一段理由 + 一条钉住它的用例」。

状态：已实现（2026-11-03）。

## D54 ascii PCD 里被跳过的行必须计数并告警，丢点不能是静默事实

Context: `load_pcd()` 的 ascii 分支有两条「跳过」路径：字段数不足的行（`continue`）和
x/y/z 不是有限值的点（NaN/inf 是 PCD 里常见的无效回波占位）。父提交两条都只是跳过，
`PcdLoadResult` 只有 `{ok, cloud, error}` 三个字段，跳过了多少行在库、节点、日志三个层面
都查不到。后果不是「崩」而是「没人知道」：地图点数比 manifest 声明的少、地图里有空洞、
导出工具写坏了格式——三种完全不同的成因在观测面上长得一模一样。

Decision:
1. `PcdLoadResult` 增加 `std::size_t skipped_lines`，两条跳过路径都累加；字段数不足的行
   **不推进** `index`，所以「声明点数与内容不符」仍然走「数据长度不足」那条硬失败路径。
2. `PriorMapLoadResult` 增加 `skipped_pcd_lines` 透传，装载成功时也带着这个数。
3. 定位节点与地图服务节点在装载成功后若该数非 0，各打一条 `WARN`；定位节点同时把它放进
   `Diagnostics::skipped_pcd_lines`，让测试与诊断能直接读到。
4. 被跳过的情况**不**升级为加载失败：NaN 点不是地图损坏。

Reason: 这一类问题的价值全在「可见性」。改成失败会误伤正常的导出结果（很多建图工具会把
无效回波写成 NaN 行保留行数与点云结构），而保持静默则让真正的数据问题永久隐身。计数 + 告警
是唯一既不误杀也不隐身的位置；`index` 不动这一条尤其重要——它把「跳过坏行」与「文件被截断」
严格区分开，否则截断的文件会因为「跳过了一些行」而看起来像正常文件。

Alternatives: ①把坏行升级成加载失败——被否决：NaN 行是合法导出结果，判死会误伤；
②只打日志不计数——被否决：日志没法被测试与诊断消费，回归时会再退回静默；
③把跳过数做成 ROS 参数或消息字段——被否决：这是装载期的一次性事实，改 `.msg` 要走
`contracts.sha256`（D41 同款理由）；④保留 `continue` 只加注释——被否决：注释不会出现在
运行时，等于什么都没做。

Consequences:
- 行为变化只在「跳过行数 > 0」时可见：多一条 `WARN`、`Diagnostics` 多一个非零计数。
- 加载成功/失败的判定完全不变：`RejectsTruncatedAsciiData` 仍然失败，只是错误文本在真的
  跳过过行时会附一句「另有 N 行被跳过」。
- 回执（把 `pcd_loader.cpp` / `prior_map.cpp` 的计数逻辑退回父提交，字段保留以便编译）：
  `L18 回执(NaN 行): ok=1 装载=2 点 跳过=0 行`、`L18 回执(字段数不足): ok=1 装载=2 点
  跳过=0 行`、节点级 `state=1 tf_published=6 跳过行数=0` 且日志里没有 `WARN`——三条全红；
  本提交对应三条全绿，节点装载期打印
  `[WARN] 先验地图有 1 行被跳过（字段数不足或 x/y/z 非有限），装载点数 3`。

状态：已实现（2026-11-03）。

---

## D55 验收清单要有一条命令汇总断言，不能只看 colcon 的退出码

Date: 2026-11-03

Context: 20 条审计发现各自的验收用例散在 18 个 gtest 结果文件里。`colcon test` 的退出码
只反映「跑过的用例有没有失败」——某个用例被改名、被删、被 `#ifdef` 掉，退出码照样是 0。
本轮就踩过两次：L14 的 `set_options` 用例在父提交上**编译不过**（父提交头文件没有这个成员），
当时只能临时把它从测试文件里摘出来才拿到红回执；L18 的节点用例第一次写出来时
`tf_published=0`，但那条断言并不在用例里，是靠人眼看日志发现的。CI 的 `build-ros2` /
`build-nopcl` 作业同样只认退出码，等于「用例在不在」这件事没有任何东西守护。

Decision: 新增 `scripts/ci/test_ros_results.py`（pytest 收集，仅标准库 + pytest）：
1. 定位结果根目录：`DIESEL_RESULTS_ROOT` → 仓库根下的 `build/` → 从仓库根逐级向上的
   `build/`（docker 里仓库在 `/ws/src/...`、构建在 `/ws/build`，不写死路径）。
2. 逐文件校验 gtest XML 自洽：`failures`/`errors` 为 0，且汇总的 `tests` 数与列出的
   `testcase` 数相等——「用例少列了」本身就会被抓出来。
3. 按**名字**断言 20 条发现的验收用例都在（`REQUIRED_CASES` 把用例名映射回发现编号），
   L14 的两条放在 `PCL_CASES`，只在结果里出现 `pcl_gicp` 时才要求（`DIESEL_WITH_PCL=OFF`
   构建上 skip）。
4. 入口命令固定为 `python3 -m pytest scripts/ci/test_ros_results.py -q`，与门禁自检
   `test_guards.py` 同一套收集方式。

Reason: 审计任务书的 DoD 要求「每条发现都能复现改前坏、修复后绿」，而可复现的前提是
「用例存在且被跑过」。把这件事交给一条 pytest 命令，等于把「覆盖清单」从任务书里的
文字描述变成可执行断言：删一个用例就不再是「没人注意」，而是这条命令红。

Alternatives: ①在 `ci.yml` 里加第 11 个作业跑它——被否决：作业数写进 `tree.md` 与
`plan.md` 的现况段，改一次要同步三处，而 `build-ros2` 作业已经跑过 `colcon test`，
同一容器里再跑一条 pytest 属于本地/后续增强，不值得为它动 CI 作业清单（`decision.md`
D16 的同一取舍：作业清单只写在 `ci.yml`）；②把清单写进 `plan.md` 就算数——被否决：
文档会与结果文件分叉，这正是 D18 记过的教训；③用 `colcon test-result --all` 当验收——
被否决：它只报计数、不认用例名，改名与删除都看不出来（本轮 verify 也证实它的输出不被
测试摘要解析）。

Consequences:
- 影响面只在验证侧：仓库多一个 `scripts/ci/test_ros_results.py`，`tree.md` 同步登记；
  运行期、参数表、消息契约都不变。
- 新增用例要记得同时进 `REQUIRED_CASES`，否则它只是「跑过」而不受守护——这条写进文件
  头注释，避免下一个人加完用例就结束。
- 回执：PCL ON 构建 `结果文件: 18 个，用例 123 个，failures=0 errors=0` + `3 passed in 0.02s`；
  `DIESEL_RESULTS_ROOT=/ws/build-nopcl` 时 `17 个 / 117 个` + `2 passed, 1 skipped`
  （跳过的是 L14 两条，因为该构建没有 PCL 后端）。

状态：已实现（2026-11-03）。

---

## D56 `body` 帧由本体侧补，方向只能是 `base_footprint → body`

Date: 2026-11-11

Context: 仿真联调时定位节点一条状态都没有离开 `INITIALIZING`，日志只有每 2 s 一条
`TF body->base_footprint 失败: source_frame does not exist`。追下去是帧契约断裂：`point_lio`
把点云与里程计的子帧都硬编码成 `body`（`laserMapping.cpp:228`、`:270`），而仿真链的 launch
只发了 `base_footprint → front_mid360` 一条静态 TF，`body` 在 TF 树里根本不存在；定位节点
要查的是 `base_footprint ← body`（D37 的换算前提），查不到就在回调里早退，连
`has_cloud_`/`has_odom_` 都不会被置起。

Decision: 仿真侧补一条 `base_footprint → body` 的恒等静态 TF——父是 `base_footprint`，
子才是 `body`。这条 TF 属于「本体自述」，与传感器外参（`base_footprint → front_mid360`）
同一类，放在同一条 launch 的静态发布器里；仿真仓用自己的 `decision.md` 条目留痕。

Reason: tf2 只允许一棵树、每个 frame 一个父。`base_footprint` 的父已经是 `odom`（仿真侧由
`sensor_scan_generation` 补，其 `decision.md` D17），所以 `body` 只能挂在 `base_footprint`
**之下**：`base_footprint → body` 只是给 `body` 补一个父，整棵树仍是一棵。反过来发
`body → base_footprint` 等于给 `base_footprint` 换父，实测立刻变成
`Could not find a connection between 'base_footprint' and 'body' ... two or more unconnected trees`：
导航侧拿到两棵互不连通的树，`map`、`odom` 一侧全部失效。

Alternatives: ①把 `point_lio` 的帧名改成 `base_footprint`——否决：那是对上游 fork 的语义改动，
会连带改 odom 话题的 `child_frame_id` 解释与回放数据，而本仓只是它的订阅者；②让定位节点
不查 TF、直接信任里程计话题——否决：D37 已经规定了「`Odometry.pose` 按 `odom → child` 解释、
`child != base` 时必须用 TF 补换算」，绕过 TF 等于把「帧缺失」变成静默的位姿错算；③在每条
链上各补一条、让两个父并存——否决：tf2 直接报错，没有「并存」这个选项。

Consequences:
- 改动落在仿真仓的 launch（一条静态发布器）与其断言用例「launch 里存在
  `base_footprint → body`」；本仓运行期不变。
- 前置已取证（2026-11-11）：`point_lio` 自己也广播 TF（`laserMapping.cpp:280-292`，受
  `publish.tf_send_en` 控制、默认 `true`），但 `child_frame_id` 写的是 `aft_mapped`、
  `header.frame_id` 是 `camera_init`——**不是 `body`**。`body` 只出现在 odom 的
  `child_frame_id`（`:270`）与点云 header（`:228`）里，TF 树里没有它。所以补一条
  `base_footprint → body` 不会给任何 frame 造出第二个父；`camera_init → aft_mapped` 是
  一对孤立的两节点树，只要没人跨树查询就无害（本次链上没有这种订阅者）。
  「先补帧会不会和 `point_lio` 抢父」这个担心因此不成立——但它值得写在这里：上一轮就是
  先怀疑、后取证才没照着错的假设动手。
- 实车链**不是**「本来就有、无需管」：`point_lio` 从来不发布 `body` 的 TF（它只把 `body` 写进
  odom 的 `child_frame_id` 与点云 header），所以实车同样缺这条父级，只是没人在实车链上跑过
  定位。谁在实车上补（`robot_state_publisher` 的 URDF 关节，还是厂商驱动给出的外参）要在
  实车 launch 里落实——这是 `diesel_simulation` 与其上游的活，本仓只声明「我要它存在」。
- 本仓 README 的 `### TF` 表目前只有 `map → odom`、`odom → lidar`、`base_footprint → lidar`
  三行，没有点云帧这一层：需求文档缺的不是实现，而是「本节点要求 `base_frame ← 点云帧` 的
  TF 存在」这句话。这条补在 i2 里一起改（同一次改动把 D56/D57 的契约部分写进 README）。

状态：已实现（2026-11-11，`plan.md` M11 i1：仿真仓 `localization_sim.launch.py` 发恒等
`base_footprint → body`，静态用例 + `body_tf:=false` 故障注入开关；宿主实测 `tf2_echo
base_footprint body` → 恒等，整链 `ready=PASS`）。

---

## D57 `LOST` 分两档：从未成功过可自恢复，成功过则粘滞到 `Relocalize`

Date: 2026-11-11

Context: 启动期 TF 晚到几秒（或干脆缺失）就足以让健康状态机判 `LOST`：`health.cpp:241-245`
在 `INITIALIZING` 下「持续无效 ≥ `lost_timeout_sec`」直接转 `LOST`。而 `LOST` 一旦成立，
`health.cpp:172-176` 就再也不看样本，只有显式 `reset()`（`Relocalize` 服务）能出来。结果是
外部条件一恢复、帧全到位，状态也永远停在 `LOST`——本次联调实测就是这样：`last_state=LOST`
一直挂到验收超时，而定位精度本身（`max_xy_err=0.076 m`）毫无问题。

Decision: 给 `HealthMonitor` 一个「曾经 `OK` 过」的事实（`ever_ok_`），`LOST` 的出口分档：
- **从未 `OK` 过**（启动期/重定位请求之后还没成功过）：连续 `warmup_frames` 帧有效配准即自动
  回 `OK`，reason 里写明这是启动期恢复，不伪装成「一切正常」。
- **`OK` 过之后又落 `LOST`**：保持现状——粘滞，只接受 `Relocalize`，`reset()` 顺手清 `ever_ok_`。

Reason: 两种 `LOST` 的物理含义不同。启动期那种是「外部前提没就位」（TF 缺失、点云没来、
地图刚装完），把它钉死等于让一次可恢复的启动失败变成永久故障；而成功过之后掉 `LOST` 说明
位姿已经不可信，此时自动复活等于在错误位姿上静默重启，正是 README 健康契约禁止的行为。

Alternatives: ①新增 `INIT_FAILED` 状态——否决：状态枚举写在消息里，是接口，加一个值意味着
所有下游 `switch` 都要改，且新状态要回答的问题（能不能消费）已经由 `pose_valid=false` 回答；
②启动期不判 `LOST`、就一直 `INITIALIZING`——否决：那正是本次联调的症状，下游无法区分
「马上就好」与「永远不会好」；③`LOST` 全可自恢复——否决：`Relocalize` 是操作员对「我知道
位姿错了」的显式表达，自动恢复会让这个服务失去意义。

Consequences:
- 健康契约（README）要补一句「`LOST` 在从未 `OK` 过期间可自恢复」，并说明启动期恢复的 reason
  形态；`test_health` 补两条对应用例（自恢复、`OK` 后不恢复）。
- 启动期 `LOST` 的 reason 必须能与「无有效配准」区分开，否则事后看日志仍分不清是哪一档。

状态：已实现（2026-11-11，`plan.md` M11 i3：`health.cpp` 的 `ever_ok_` 分档 +
`test_health` 三例，`colcon test` 5/5 通过、`HealthMonitor` 12 例全绿）。

---

## D58 退化判据的默认值只能是「关闭」，兵种配置必须显式打开并有门禁看守

Date: 2026-11-11

Context: `max_unobservable_dofs` 的默认值是 6，而 `kDofCount` 也是 6（`observability.hpp:30`），
`health.cpp:189-190` 的比较因此恒真；三份兵种配置又都抄了默认值 6，于是这条判据从未生效过
一次。实测配准退化到「5/6 个方向不可观」（condition 1e10、点面约束只剩几十个）时，状态照样
`OK`、`pose_valid=true`，位姿靠按方向冻结继续输出，节点每帧打一条 WARN 却从不降级。同一条
逻辑下 `min_source_points` 是 0，源点塌到 64–70 点也照样进配准，失败只表现为配准后端
「无有效对应、iterations=0」。

Decision: 默认值保持「关闭」（`6` / `0`，README 已声明语义），由**兵种配置**显式打开：哨兵
配置用 `max_unobservable_dofs: 3`、`min_source_points: 100`；方向约束没启用的步兵/重装配置
保留 `6`，但要在配置里注明「本配置方向约束未启用，此判据不参与」。同时给 `check_params.py`
加一条语义断言：`observability_ratio_threshold > 0` 的配置必须 `max_unobservable_dofs < 6`。
节点启动时把生效的判据打一行日志。

Reason: 「默认不动行为」是对的——默认值变更会连带改参数表、三份配置与所有既有回执；但
「默认关闭」不等于「配置可以继续抄默认」。判据写在代码里是能力，写在配置里才是决定；某个
配置把能力关着，而日志又每帧都在喊退化，等于把「我们已经知道」变成「我们不打算处理」。
门禁断言挡的是下一个人复制粘贴。

Alternatives: ①改代码默认值为 3——否决：README 的「6 表示不启用」是既有契约，改默认会让
`param-contract` 与参数表一起动，且「默认不改变行为」的原则（D39 同类）比「默认更安全」
更该守；②不可观就直接把 `pose_valid` 置 false——否决：D23 的方向冻结是设计不是 bug，不可观
的自由度不该拖着可观的一起失效，正确动作是降级而不是失效；③只改配置、不加门禁——否决：
本次的成因就是「照着默认值写配置」，没有断言就一定会再发生。

Consequences:
- 实车阈值仍需按现场数据复标（M6 未完成），本轮给出的是「明显不成立」的下限，不是标定值。
- `param-contract` 的三处一致（参数表 / `declare_parameter` / 配置）不受影响：动的是配置取值，
  键集合与默认值都不变。

状态：已实现（2026-11-11，`plan.md` M11 i4：`sentry.yaml` 改 `max_unobservable_dofs: 3`
与 `min_source_points: 100`，`check_params.py` 加语义断言（改回 6 时 `exit=1`，还原 `exit=0`））。

---

## D59 仿真口径由仿真仓显式声明，不继承实车基线；参数差异要先测量再改

Date: 2026-11-11

Context: 仿真链里定位节点跑到「源点 64–70、目标 4137、GICP `iterations=0`、A2 `lost=5571`」。
先说不是原因的两条：出生点在场心，先验图覆盖完整（10 m 内就是全图 102433 点，前向 30° 的
楔形里也有 10036 点），所以不是「走出地图覆盖」；`crop_by_fov` 的实现就是「相对中心 ±半个开
口角」，四条单位测试覆盖，也不是裁切写错。真正可疑的是**传感器几何与参数口径的错配**：
`fov_horizontal_deg: 30.0` 是实车人群场景下 D26 的结论，而仿真雷达是 gz 的 1875×32 全 360°
规则扫描——60000 点被裁到约 4992 点，再被 0.10 m 体素压成两位数；实车 Livox MID-360 是非重复
稀疏扫描，同样的 30° + 0.10 m 体素根本不是同一个采样问题。超时三项同理（仿真侧的理由是
`point_lio` 7 Hz、软件渲染点云 4–7 Hz，对应仿真仓 `decision.md` D13）。

Decision: 仿真链与实车基线的每一处差异，都由仿真仓的 launch 显式覆盖并注明依据（视场、三项
超时），不再「继承实车 yaml 的默认值」；本仓参数表加脚注说明哪些项会被仿真链路覆盖、依据在
哪里。同时把点数漏斗补进已有的 `profile_enabled` 那行日志（原始 / 裁切后 / 体素后 / 配准
source、target），**不新增参数**；拿到漏斗数据之前，不调 `voxel_leaf_m`，也不调
`align_max_correspondence_m`（后者约等于 2× 地图体素，本身就是合理值）。

Reason: 同一个参数在两套传感器几何下含义不同，这件事只能在「谁懂那个环境」的地方声明。
数值本身没有错，错在**没有人知道当前跑的是哪一套**：日志里 `lost_timeout_sec` 到底是 1.0 还是
5.0 无法分辨，现场看日志就会往错的方向查。至于 `voxel_leaf_m`，在没有点数漏斗之前调它，是用
症状猜原因——D25 的原则就是先量再改。

Alternatives: ①把哨兵配置改成 360°/5 m 对应距离——否决：实车的 30° 有 D26 的实测收益，为
仿真牺牲实车是本末倒置；②仿真单独用一份 yaml——否决：同一套代码两份参数清单必然分叉，正
是 D18 记过的教训；覆盖项写在 launch 里、逐条带注释，改的时候一眼能看到依据；③直接调体素或
对应距离把点数抬上去——否决：没测出是哪一段把点丢掉的，改哪个都是碰运气，而 A2 的
`max_xy_err=0.076 m` 恰好说明「精度看起来很好、其实配准根本没跑」这种假象有多具有欺骗性。

Consequences:
- 仿真仓 launch 多四个覆盖项（`fov_horizontal_deg` + 三项超时），每项注释指向其
  `decision.md` D13；
- `min_source_points` 从 0 抬到 100（D58）之后，点数塌缩会显式降级而不是静默跳过配准；
- 点数漏斗进 `profile_enabled` 行，默认关闭时零额外开销。

状态：已实现（2026-11-11，`plan.md` M11 i5/i6：节点启动打印合并后的时限与判据、漏斗进
`profile_enabled` 行、仿真仓把三项时限提成 `DeclareLaunchArgument` 并把视场覆盖成 360°；
实测漏斗 `raw=18491 crop=18491 voxel=3141 align_source=1695 align_target=4137`，A2 由
`lost=5571 FAIL` 转为 `lost=0 samples=14394 max_xy_err=0.035 verdict=PASS`）。

## D60 「TF 缺失」是独立成因，只能由状态机入口显式表达

Context: `lookup_base_from()`（`localization_node.cpp:302-322`）失败时只留一条节流 WARN，
而两个回调都在「设置 `has_cloud_` / `has_odom_` 之前」就 `return`（`:354-360`、`:400-411`）；
`publish_state()` 原有的四支成因（无地图、外部位姿接管、odom 断流、lidar 断流）全部要求
「至少收到过一帧」，于是缺帧时**一支都不命中**，状态无限冻在 `INITIALIZING`。消息本身有
`reason` 字段（`msg/LocalizationState.msg:35-36`），但它从来不含这一成因，下游（含验收脚本）
只能看到 `last_state=INITIALIZING`，排查只能回翻节点日志（审计 L3/L8）。

Decision: 节点保存最近一次 TF 失败的完整描述（`<base><-<child>: <tf2 原文>`），
`lookup_base_from()` 成功即清空；`publish_state()` 在「地图不可用」「外部位姿」之后、
「odom 超时」「激光断流」之前增一支：
`enter_lost("tf unavailable: " + tf_error_, now_ns)`。判据只看**此刻 TF 是否通**，不看
`has_odom_`；不新增参数、不改消息定义（`reason` 是既存字段、`state_name` 不加，理由同 D56）。

Reason: 里程计照常到达、只有点云帧查不到变换时，配准同样一帧都跑不起来——若让它落到
「激光断流」分支，`reason` 会把排查方向直接指向传感器，而这正是本轮 L1 里真实发生过的误判。
把「查不到帧」和「帧到了但不够好」分开表达，是这类故障唯一可自动诊断的入口。

Alternatives: ①在激光断流分支的 reason 后面拼接 TF 原文——否决：一句话里两个成因，
下游按前缀匹配时主因反而模糊，且日志里会同时出现两个互不相干的说法；②新增 `state_name`
字段——否决：同一事实存两份，正是 `AGENTS.md` 点名要防的分叉。

Consequences:
- 缺帧的表现从「无限 `INITIALIZING`」变成「`LOST` + 可读 `reason`」；
- 因 `ever_ok_` 为假，TF 补上后按 `warmup_frames` 自恢复（D57），不会留下永久失锁；
- `accept.py ready` 直接打印 `state_reason`，现场不必再翻节点日志。

实测回执（2026-11-11，宿主，`body_tf:=false` 故障注入）：`state: 3`、
`reason: 'tf unavailable: base_footprint<-body: "body" passed to lookupTransform argument
source_frame does not exist. '`；对照整改前同一注入下 `last_state=INITIALIZING`。

状态：已实现（2026-11-11，`plan.md` M11 i2）。

---

## D61 仓内命名迁移到 Diesel，自身话题改相对名由装配层决定全名

Date: 2026-11-12

Context: 组织级命名决策（`foray_docs/diesel_naming_migration.md`，discussion #6 投票 2:0）
把上位机软件系统定名 **Diesel**、战队名 `Foray` 保留，11 个上位机仓统一改 `diesel_` 前缀。
本仓原为 `foray_localization`：ROS 包 `foray_localization_{core,map,ros,relocalization,bringup}`、
C++ 命名空间 `foray::localization*`、头文件 `include/foray/...`、层级文件 `.foray-layer`；
对外接口是**绝对名** `/localization/{state,map_meta,dynamic_obstacles}` 与
`/localization/relocalize`。同期装配层开始走 `/diesel/<robot>` 多机命名空间。

Decision: ①仓名、包名、命名空间、头文件目录、层级文件全部跟随组织命名迁移；
②**对外 3 个话题 + 1 个服务改为相对名**（`localization/state` 等），全名 = 节点 namespace +
相对名；③**上游 3 个话题仍是绝对名参数**（`cloud_topic` / `odom_topic` /
`external_pose_topic`），由 launch 覆盖；④TF 帧名（`map` / `odom` / `base_footprint` /
`body`）**不进 namespace**；⑤本仓 launch **不带** `namespace` 参数，注入由装配仓
（`diesel_robots`）在 include 时用 `PushRosNamespace` 完成。

Reason:
- 同一份 launch 要能在多机、`/diesel/<robot>` 下并存：全名若写死绝对路径，第二台机器人的
  节点只能靠 remap 区分，配置会按机器人数线性膨胀；
- 本仓**不知道** robot 名，也不该知道——把名字来源收敛到装配层，是 `AGENTS.md`
  「一个事实只在一处」的直接推论（同 D56/D60 的取舍方向）；
- namespace 是 ROS 2 原生机制，`ros2 node info` / `ros2 topic list` 下天然分组，
  比 launcher 侧字符串拼接更不容易写错前导斜杠；
- 根命名空间下相对名仍解析成 `/localization/*`，单元测试与 `ros2 run` 的既有用法不受影响，
  迁移对不关心 namespace 的使用者是**零行为变化**。

Alternatives:
- 保留绝对名 + 装配层 remap —— 否决：remap 只在「按那份 launch 启动」时生效，
  直接 `ros2 run` 或进程内构造节点（本仓节点级测试就是这样跑的）又回到根命名空间，
  同一份代码对外名字随启动方式变化，排查时得先问「你是怎么起的」；
- 由新增参数 `robot_name` 在本仓拼全名 —— 否决：与 ROS 2 namespace 机制重复，
  还要自己处理前导斜杠与空值，且把机器人编制知识漏进定位仓；
- 只改包名前缀、话题维持绝对名 —— 否决：命名迁移的目的就是多机并存，
  迁一半留下的是两套约定并存的最坏状态。

Rejected:
- 正则批量替换而不更新 `contracts.sha256` —— 否决：`contract-lock` 快照会与接口文件脱节，
  门禁从「看守」退化成「装饰」（D18 恢复该门禁的前提就是快照必须真跟得上）。

Consequences:
- 下游订阅必须靠 namespace 解析全名，写死 `/localization/state` 的旧代码会静默收不到
  （`transient_local` 的 `state` 重发也救不回来，因为话题就不在那个名字上）；
- `LocalizationState.msg` 注释里出现的话题写法人肉同步，快照随之更新（提交 `b037dbd`）；
- 装配仓承担注入责任：本仓 `launch/localization.launch.py` 无 `namespace` 参数，
  提交 `b037dbd` 的标题「由 launch 注入」指的是装配层的 launch，不是本仓这一份；
- CI 脚本里写死包名/路径的地方（`check_params.py`、`test_ros_results.py`、`test_guards.py`、
  workflow 的路径过滤）随迁移一起改，否则门禁会对着不存在的包报「通过」。

状态：已实现（2026-11-12，PR #11：`2486e37` 命名迁移 / `b037dbd` 相对话题名 /
`f48cbaa` 按 CI 的 clang-format 18 与 black 重新格式化；`plan.md` M12）。

## D62 可观性投影只作用于「配准相对初值的修正量」，力臂口径由一个纯函数统一

Date: 2026-11-17

Context: `README.md:81-84` 从 D23 起就承诺「只在可观方向上接受配准修正；不可观方向的位姿由
里程计外推承担，不被退化解拉走」，D49 又补上「可观性说的『绕原点转』必须是被修正的那个位姿
的原点」。但 `localization_node.cpp` 的实现两处都没兑现（2026-11-17 定位流程复核 P0-0 / P0-1，
报告 `diesel_localization_flow_review_20261117.md`）：

- **范围错**：被投影的是 `result.transform * map_to_base_.inverse()`，而 `map_to_base_` 是
  **上一轮**的位姿。喂给配准的初值 `guess = map_to_odom_ * odom_to_base_at_cloud`
  （`localization_node.cpp:600`）已经含里程计外推，于是两者之差是
  `P·D·P⁻¹`（`D = O_prev⁻¹·O_cur` 是里程计自身的帧间运动），**整段外推都在被投影的量里**。
  沿走廊方向 `D` 不可观 → 外推被清零 → `map_to_base_` 不前进 → `:701` 反算的 `map→odom`
  反向漂移 → 输出冻结。与承诺正好相反。
- **力臂错**：信息矩阵的旋转雅可比是 `(p − lever) × n`（`observability.cpp:184`），对应的
  6 维量是「绕 `lever` 转」；而左乘增量的平移分量是「绕世界原点转」的表述，两者相差
  `ω × lever`。父提交直接把 `delta.translation()` 当作前者送进投影，又把投影结果当作后者
  重组，旋转时凭空注入 `|ω|·|lever|` 米的位移。

实链取证（`diesel_simulation` / `rmul_2027`，(1,2) 起 +x 直行 5.76 m @0.5 m/s，Release 构建，
唯一变量 `observability_ratio_threshold`）：投影开着（0.05）时定位 advance ratio
**0.1017 / 0.1140**、move 段最大误差 **5.07 / 5.08 m**；把投影整条关掉（0.0）后
advance **0.9943 / 0.9917**、误差 **0.80 / 1.28 m**。两臂 point_lio 里程计 advance 均
0.996~0.997、误差 0.027~0.035 m —— **里程计是好的，是投影把它的输出吃掉了**。

Decision: ①新增纯函数 `project_registration_correction(guess, registered, report, lever_origin)`
（`diesel_localization_map`），被投影的量改为 `registered * guess⁻¹`，投影后左乘回 `guess`；
②同一个函数里做力臂换算 `τ = t + ω × lever`（进投影）与 `t = τ − ω × lever`（出投影），
`lever_origin` 由调用方传入且**必须**与 `analyze_observability()` 用的是同一个点；
③节点侧 `observability_enabled` 分支收敛成一次调用，`lever` 取 `:595` 快照的
`map_to_odom_origin`；④**阈值、健康契约、话题/服务/参数/消息一律不动**。

Reason:
- `guess` 是「这一帧配准的输入」，`registered` 是「这一帧配准的输出」，两者之差才是配准
  **这件事**贡献的信息。里程计外推不是配准的贡献，投影没有资格否决它——这正是 D23
  「不可观方向由里程计外推承担」的字面意思；
- 力臂换算不是可选的精度改进：`ω × lever` 在机器人跑离起点 7 m、单帧转 0.1 rad 时就是
  0.7 m，比配准本身的残差大一个量级。两处口径必须由**同一处代码**保证一致，否则下一次
  改动又会把它们拆开；
- 抽成纯函数是为了让这段数学**可单测**。两处错能在仓里活这么久，直接原因就是它们藏在
  ROS 回调里：`test_observability.cpp` 原有 6 处投影调用全传纯平移
  （`translation_delta(...)`，ω=0），力臂缺项恒等于 0，测不出来。

Alternatives:
- 只补力臂项、不修投影范围 —— 否决：合成反证实测（走廊、配准完美、10 帧×0.5 m）现状滞后
  5.0355 m，**只补力臂后仍滞后 5.0003 m**，几乎无改善；纯直行时 ω=0，力臂项本就为零，
  修它对本因无效。
- 把 `observability_ratio_threshold` 设成 0 关掉投影 —— 否决：等于放弃 D23。实链里关投影
  虽然能跟着走（advance 0.99），但静止段首次放置偏差有 1.08 / 1.61 m（退化解沿走廊虚假
  滑动没人拦），而修好投影后同口径只有 0.04~0.17 m——正确的投影比关掉它**更准**。
- 在节点回调里内联修 —— 否决：改完仍然测不到，等于把同一个坑留给下一个人。
- 顺手把 `max_unobservable_dofs` / 健康降级一起改 —— 否决：DEGRADED 不落 LOST（复核 P0-2）
  是**契约**问题，且 LOST 粘滞（`health.cpp:217`）意味着改完可能从「一直发错位姿」变成
  「一次退化永久停摆」，必须先定恢复策略，单独立项。

Consequences:
- `diesel_localization_map` 多一个公共 API；`project_delta_to_observable()` 语义与既有
  6 处调用不变，`analyze_observability()` 不变。
- 投影从此真正保住里程计外推。**真·二进制 A/B**（父提交 `ef4715b` 与修复各建一份 Release
  install，其余一切相同：同一张图、同一条 5.75 m 直行、同样 `LIO_DELAY=25 / POSE_DELAY=28`、
  阈值都仍是 0.05，各两轮）：

  | 轮次 | 二进制 | advance | move 段最大误差 | stop 段最大误差 | move 段最大偏航 |
  |---|---|---|---|---|---|
  | baseC | 父提交 | 0.0958 | 5.2137 m | 5.2525 m | 25.176° |
  | baseD | 父提交 | 0.1096 | 5.1437 m | 5.1951 m | 31.373° |
  | fixF | 修复 | **0.9855** | **0.2910 m** | **0.2647 m** | **2.703°** |
  | fixG | 修复 | **0.9836** | **0.2493 m** | **0.1831 m** | **5.462°** |

  四轮的 point_lio 里程计 advance 都是 0.997、move 段误差 0.025~0.033 m，真值路程
  5.752~5.759 m —— **唯一变量就是定位二进制**。前进量从 10% 恢复到 98%，
  运动段误差降约 18~21 倍。
- 残留的 0.2~0.3 m 不是投影造成的：静止段首次放置偏差本身就有 0.04~0.22 m
  （复核 P1-4，与投影无关，单独立项），运动段误差与它同量级。
- 小角度线性化仍在：6 维 twist 口径下「绕 lever 转」的平移分量取 `−ω × lever`，与精确值
  差 `O(ω²·|lever|)`。单测按这个量级设阈值，不当成零。
- 复核 P0-2（DEGRADED 无底洞）、P1-1（odom 未按点云时刻插值）、P1-2（`profile_` 数据竞争）、
  P1-3（外部位姿 TF 打戳 / `!has_odom_` 闸门 / `max_odom_lag_sec_` 只增）、P2-4（配准耗时
  被算进里程计断流判据）**均未在本条修复**，各自独立立项。

状态：已实现（2026-11-17，分支 `fix/projection-scope-1117`；`plan.md` M13）。

## D63 被测配置必须对齐生产：生产非默认参数要有具名用例，债务台账只许缩

Date: 2026-11-17

Context: 复盘 git 历史时发现一个反复出现的形状：本仓 86 个非 merge 提交里 29 个是 fix，
其中 19 个都在改同一个文件 `src/diesel_localization_ros/src/localization_node.cpp`。
D62 那两个米级缺陷不是「没人测」，而是**测的那一档根本不是生产那一档**：
`observability_ratio_threshold` 的 `declare_parameter` 默认值是 `0.0`（投影关闭），
只有 `sentry.yaml` 写 `0.05`；节点测试的 harness 只设 per-test 传入的参数，
于是 17 条节点用例全部在投影关闭下跑，`observability_enabled` 恒为假。
`check_params.py` 校验的是 README ↔ `declare_parameter` ↔ 兵种配置**三处声明一致**，
三处都写 0.0 时它全绿——它从设计上就不管「测试跑没跑生产分支」。
同一个缺陷因此在 14 天里被「修」过两次（`03ae823` L15 只改了生产者一侧）。

Decision:
- 新增 `scripts/ci/check_test_config.py` 与 CI 作业 `test-config`：凡兵种配置里写了
  **非代码默认值**的参数，必须有至少一条具名测试覆盖它（判定口径：参数名以字符串
  字面量出现在 `src/*/test/` 的非注释行里）。
- 覆盖不了的要登记在该脚本的 `DEBT_LEDGER` 里，写明**为什么测不到**与**什么条件下必须补**。
- 台账是**棘轮**，两条断言方向相反：①未覆盖且未登记 → 红（不许新增债）；
  ②已登记但现在已被覆盖、或该参数已不再是非默认 → 也红（债务只许缩不许长）。
- `test_guards.py` 同步加 1 条基线 + 2 条注入，分别验证这两个方向真的会红。
- 本轮补一条生产口径的节点用例 `ProductionObservabilityKeepsPoseAdvancing`，
  划掉 `observability_ratio_threshold` 与 `max_unobservable_dofs` 两条债。

Reason:
- 只有①没有②，台账会退化成「登记即放行」的垃圾场：新覆盖写了却没人划账，
  门禁慢慢变回恒绿——`sim-smoke` 恒跳过却显示通过就是本仓踩过的先例（D16）。
- 判定用「字符串字面量出现在非注释行」而不是正则匹配 `declare_parameter` 调用：
  测试里传参的写法是 `overrides.emplace_back("name", value)`，按声明式正则匹配会把
  已覆盖的 `min_source_points` 误报成缺口（初版实测 14 个全报 GAP，全是假阳性）。
- 不一次补满 13 条：其中 4 条配准调参在节点测试里是**惰性**的（harness 注入假 aligner，
  参数根本不进真实配准），补了也只是让门禁变绿而测不到东西。宁可如实登记。

Alternatives:
- 否决「把 `declare_parameter` 默认值改成生产值」：会同时改变 heavy/infantry 的行为，
  且 README 参数表是实现之外的唯一清单，改默认值等于改需求。
- 否决「只报 warning 不拦」：本仓已实证靠人眼维持的约束会漂移（D15/D16）。
- 否决「用日志断言投影分支执行过」：日志文案不是契约，改一个字就假绿。改用
  **独立于被测节点**再算一遍 `analyze_observability`，断言「沿运动方向的平移落在
  不可观子空间里」（实测可观占比 0.0000），几何与参数两边共用同一个夹具来源。
- 否决「一次性补满 13 条债」：见 Reason 第三条。

Consequences:
- 门禁口径：14 个生产非默认参数，3 个已覆盖（`min_source_points` /
  `observability_ratio_threshold` / `max_unobservable_dofs`），11 个在台账内，
  按「为什么测不到」分四组：配准调参 4（假 aligner 惰性）、健康阈值 4（缺 heavy 口径）、
  聚类 2（core 层按结构体直测、不过 ROS 参数）、`fov_horizontal_deg` 1（sentry 30°
  与仿真 360° 两条路径都无节点用例）。
- 新用例自带反例，两臂都真跑过（同一份测试文件，只换产品代码）：

  | 臂 | 产品代码 | map→base 位移 | 真实行程 | 结果 |
  |---|---|---|---|---|
  | 修复 | 本分支 | **15.9340 m** | 16.0 m | PASS |
  | 父提交 | `origin/dev` `ef4715b` | 13.9527 m | 16.0 m | **FAIL**（< 15.5） |

  两臂 `align_runs` 都是 38、不可观都是 4/6、点面约束都是 20 —— 唯一变量是产品代码。
- 速度取 2 m/s 不是随手写的：父提交每帧只吃掉前进量的一个固定比例（实测约 13%），
  1 m/s 时只丢 1.0 m，配准帧数掉到 15 就恰好蒙混过关；2 m/s 丢 2.05 m，对 0.5 m 容差
  有 4 倍余量。
- 该夹具实测 4/6 方向不可观（`tx ty tz rx`），超过 sentry 的 `max_unobservable_dofs: 3`，
  所以状态机停在 INITIALIZING、不发 TF。这是**夹具的几何性质**（合成点云是一条直线，
  撑不满 6 个自由度），不是被测缺陷；用例因此读状态消息里的 `pose`——`publish_state()`
  无条件按 `map_to_odom_ * odom_to_base_` 算它，与健康状态无关，正是 D62 改动的那个量。
  健康判据本身由 L5 用例覆盖。
- `test_guards.py` 由 11 条增至 14 条（实测 14 passed）；CI 由 10 个作业增至 11 个。
  全量测试 PCL ON 147 / OFF 140 条目（此前 146 / 139），gtest 18 文件 129 例
  （此前 128），两轮 0 failures 0 errors；五道门禁与 clang-format 均干净。
- 台账里的 11 条债是**显式的技术债清单**，不是免责声明：每条都带触发条件，
  后续谁碰到对应模块就该顺手划掉一条。
- **写这道门禁的人当场犯了同一类错，留痕在此**：PR #14 首轮 CI 的 `lint-python` 红。
  `check_test_config.py` 的 `import check_params` 挂了 `noqa` 抑制 `E402`，但本仓
  `pyproject.toml` 只设 `target-version`、ruff 用默认规则集（**不含 E402**），
  于是 `RUF100 Unused noqa directive (non-enabled: E402)` 报错；`test_guards.py`
  新增的两处也没按 black 折行。本地当时只跑了仓内五道门禁 + clang-format，
  **没跑 CI 真正执行的 `ruff check .` 与 `black --check .`**——验证的那一档不是
  CI 那一档，正是本决策要拦的 C5。修法见 `f222373`：去掉 noqa（改普通注释说明
  为什么必须先补 `sys.path`）、按 black 折行。**结论：仓内门禁通过不等于 CI 通过，
  本地验证清单必须包含 CI 用的那两个 linter**（`ruff check .`、`black --check .`，
  本机在 `.dsh-tmp/pylibs18`）。另注意 ruff 会把注释里出现的 noqa 字面量也当指令解析，
  所以说明文字里不要写出完整的抑制指令形式。

状态：已实现（2026-11-17，分支 `feat/test-config-gate-1117`；`plan.md` M14）。

---

## D64 test-config 门禁的两处收紧：注释先剥离再判覆盖，测试值必须与生产值同源

Date: 2026-12-06

Context: D63 的门禁在 PR #14 评审里被指出两处「看着绿、其实没守」的缝，都是 D63 要防的
同一类缺陷（被测的那一档不是生产那一档）的另一种落点：

- **覆盖判定把注释当成覆盖**。`covered_names()` 只按 `//` 切行尾注释，`/* … */` 块注释
  原样参与扫描。评审反例是一行 `/* "<债务参数名>" */`：名字出现 → 判定「已覆盖」→ 棘轮
  第二条要求删掉台账条目。于是写一句注释就能逼人删掉真债，删完该参数真正无覆盖，门禁**永久
  放行**——闭合方向与设计意图相反。
- **门禁只认名字出现，不认值相等**。用例里的生产阈值是手抄的，与 `sentry.yaml` 没有链接；
  把 yaml 的值改一个字，门禁照旧报通过，用例仍旧按旧值构造节点。D63 明说它管的是
  「测试跑的是不是生产那一档」，但它的判定本身不看值，值一漂移，这一档就换人了。

Decision:
- 覆盖判定改为**先剥块注释、再剥行注释**，块注释（含跨行、未闭合按文件尾）按等宽空格替换
  以保持行号可诊断；字符串字面量内部的注释标记不算注释。
- `ProductionObservabilityKeepsPoseAdvancing` 的两个生产阈值改为**运行期从 `sentry.yaml`
  读取**，并在用例里断言它们不等于代码默认值；读取失败按绝对失败处理（带行号），不静默跳过。
  yaml 仍是这两项数值的唯一权威出处，测试不再持有副本。
- 门禁的判定口径（名字出现 + 注释剥离）本身不变；侧别口径句同步为实情。

Reason:
- 第一条的破坏力在棘轮第二条：它本来是「债务只许缩」的保障，被注释骗过之后变成「一句话就能
  注销一条债」。注释不是执行路径，却成了门禁的输入，这与你把日志当契约、拿它判分支执行过
  是同一类错误（D63 Alternatives 第三条）。
- 第二条在这版门禁里**无法靠门禁自己补**：名字相同的两处取值分叉，门禁手里没有「测试里那个
  值」这一信息。能落实「同源」的位置只有用例本身——让它直接读唯一权威出处，分叉在结构上
  就不存在，不需要再引入一条运行时比对。
- 两处都只收紧判定来源、不改变判据：D63 的 14/3/11 口径、台账双向棘轮、用例的生产口径
  全都不动。

Alternatives:
- 否决「用一条简单正则剥块注释」：注释标记会出现在字符串里（URL、正则串），按正则替换会把
  字符串从 `//` 处截断，覆盖判定退化成「随便一个字符串都算」——从假阴性翻成假阳性。
- 否决「在门禁里新开一条『名字 + 值一致』的棘轮」：台账里的 11 条债大多在测试里根本不出现，
  值无从比对，这条棘轮会把它们一次性判成缺口，等于把「如实登记测不到」变成硬性全覆盖要求，
  与 D63 Reason 第三条正面冲突。
- 否决「把生产值写成测试里的常量并要求人同步」：那正是本次评审意见 3 的现状，靠人眼维持的
  一致性本仓已实证会漂移（D15/D16）。
- 否决「开第三方 YAML 库解析 `sentry.yaml`」：门禁与测试都没有该依赖，为读一段两空格缩进的
  扁平原量引入解析库，会让「零依赖可自跑」这条约束失效；改为极简读取器 + 无法解析即失败。

Consequences:
- 块注释从此不再是覆盖证据；评审那份反例（注释里写参数名）由 `test_guards.py` 的
  `test_test_config_ignores_block_comment_coverage` 守住。行尾 `//` 本来就被剥掉，没有新增注入。
- 生产阈值改动只需改 `sentry.yaml`，用例跟着变；若 yaml 被改回代码默认值，用例的新断言会红，
  而不是「测了个投影关闭」（D63 那个盲区）。
- 门禁判定仍是「名字出现」粒度：它能证明测试**按生产口径构造过节点**，不能证明测试断言了
  该参数的效果。后者由具名用例自己承担，门禁不越界。
- **取值的粒度是「名字自己那一个实参」，不是整句里的任意数字**（值判定的真正技术要点）。
  测试里最常见的写法是聚合初始化：
  `std::vector<rclcpp::Parameter> o{ Parameter("align_rate_hz", 5.0), Parameter("state_rate_hz", 50.0) }`。
  若按整句取数，`align_rate_hz` 会同时看到 5.0 与 50.0，于是「本参数的数」变成「这句里的
  任意数」——生产 5 Hz 的用例既可能被邻参的 50.0 判成抄件，也可能被邻参的场景值误豁免。
  值判定因此落在三处细节上：`_statement_bounds()` 按 `;{}` 切整句（接口名与值都在句内，
  往前停在 `(`/`,` 是为了不把上一个实参带进来）；`_call_tail()` 从名字的闭引号起、
  括号配平、只在本层逗号处停（`static_cast<std::int64_t>(值)` 里的逗号不算数）；
  `_carried_variable()` 只在**本名字所在语句**里找它自己的 `to_*_parameter`（全文取第一个
  会把别的参数的转手变量算到它头上）。三条各自的失效形态都在实现时被误报实测到过。
- 误报的代价按「宁可漏、不可假红」处理：常量抄件只在常量名与参数**共享词干**时才算线索
  （允许前缀，`unobservable` ⊂ `unobservable_dofs`），长度/计数量纲不同名不算；被当库函数
  实参传出去的常量（如 `analyze_observability()` 的阈值，调用方按内点数自适应传入）与
  `EXPECT_*`/`TEST` 这些断言宏都不算抄件。假红会逼人删掉真断言，比漏判更伤。
- **数字分隔符是这套状态机的真实地雷**（评审修订轮当场踩到）：`strip_comments()` 把 `'`
  一律当字符字面量开头，而 `test_localization_node.cpp` 有
  `constexpr std::int64_t kSensorClockSkewNs = -10'000'000'000LL;`（C++14 数字分隔符）。
  状态机一进 `char` 就吃到本文件下一个 `'`，中间上千行的块注释全部漏剥——新用例因此红，
  第一反应却是「环境不可信」。修法是 `_is_digit_separator()`：两侧都是数字，或左邻是
  十六进制数字且往回寻根后数字串以 `0x/0X` 开头，则 `'` 是分隔符而非字面量开头。教训与
  D63 同源——词法判据只要有一个未覆盖的合法写法，覆盖判定就会整段错位，而且错位方向是
  「把注释算成覆盖」，正是本条要堵的那个洞。

状态：已实现（2026-12-06，分支 `feat/test-config-gate-1117` 的评审修订轮；`plan.md` M14 i10）。

## D65 门禁自检的注入必须可被强杀后自动还原

Context:
- `scripts/ci/test_guards.py` 用「改写受跟踪文件 → 跑门禁 → 断言返回 1 → 还原」证明五道门禁
  真的会红（D16：恒跳过的检查比没有检查更危险）。改写对象是 `docs/probe-style.md`、
  `LocalizationState.msg`、`sentry.yaml`、`README.md`、`test_localization_node.cpp` 这类
  真实受跟踪文件，不是副本——因为 `check_test_config.py` 的扫描根与文件名都写死，探针挪进
  临时目录后门禁根本看不见它，注入会变成恒绿的空转（D16 的陷阱反过来咬人）。
- 2026-12-06 12:17，自跑被宿主超时强杀。`_mutated` 的 `try/finally` 只兜 Python 异常与正常
  退出，兜不住 `SIGKILL`、宿主回收与容器销毁。结果四个探针文件停在注入态，其中
  `test_localization_node.cpp` 被截成 7 行（注入体追加式改写，只留下了注入的那几行），
  1124 行里丢了 1117 行，当天正在进行的评审修订全部作废。

Decision:
- 注入仍然改写真实文件，但每次改写前落一份**锚点**：优先取 `git show HEAD:<path>` 的字节，
  取不到才回落到工作树原字节；锚点按路径指纹存到临时目录（`.guard-recovery/`），不在仓内
  留痕，也不受 `git clean` 影响。
- `_main()` 启动时先对全部探针文件做一次**现场收拾**：内容既不等于干净版本也不等于锚点时，
  按锚点还原并打印 `RECOVER`。也就是说，即使上一轮真的被强杀，下一轮自跑会自动修好，
  不需要人记得去 `git checkout`。

Reason:
- 唯一可靠的还原时机是「下一次运行」，因为强杀本身不可捕获。把还原做成启动时的幂等操作，
  就把「人记得收拾」这件事从流程里删掉了。
- 锚点优先取 Git 版本而不是工作树原字节：工作树里可能已经躺着被污染的内容，用 Git 版本
  才能在探针文件本身也有未提交改动时仍然救回一个可编译的形态。代价是「未提交改动会丢」——
  但这个代价只在自跑被强杀时兑现，而那种情况下工作树内容本来就不可信。

Alternatives:
- 否决「把探针挪到临时目录副本」：见 Context 第二条，门禁看不见副本，注入变空转。
- 否决「自检只在 CI 的干净检出里跑」：本地自跑是评审前的第一道闸，砍掉它等于把问题推迟到
  push 之后；而且 CI 里同样会被取消（`concurrency.cancel-in-progress`），风险并不消失。
- 否决「用 `atexit` / 信号处理器兜底」：`SIGKILL` 不投递信号处理器，`atexit` 也不执行——
  这两条在本事故里恰好都是空的，属于看起来兜住了、实际上一点没兜住。

Consequences:
- 探针文件的写入变成两次（锚点 + 注入），自跑总耗时增加可忽略；临时目录多几个小文件，
  由系统清理。
- 强杀后第一次自跑会打印 `RECOVER` 并继续，结果是可信的；**但那次运行不能用来证明
  「干净树是绿的」**——它修复的是上一次的现场。要留下干净的基线证据，需在 RECOVER 之后
  再跑一次。
- 本条只解决「自跑自身中断」；`check_test_config.py` 这类门禁脚本自身中断仍是幂等的
  （只读不写），不必另设还原。

状态：已实现（2026-12-06，分支 `feat/test-config-gate-1117` 的事故复盘；`plan.md` M14 i10）。

---

## D66 慢配准测试按单调时钟截止时刻发送点云

Date: 2026-12-16

Context: D30 和 D50 的节点用例在观测阶段按循环经过时刻的取模窗口发点云，
调度抖动会让循环跨过窗口，使测试输入断流也能触发健康判据。

Decision: 预热和观测共用一条点云节拍，周期取 `README.md`「接口 / 话题」。
每次循环到期时发一帧，跨过的周期直接跳到原节拍的下一个未来截止时刻。

Reason: 单调时钟使发帧计划独立于系统时钟校时。按到期判断可消除窄窗口漏发，
保留原节拍可避免累计漂移，跳过已错过的周期可避免瞬时突发改变测试负载。

---

## D67 兵种参数按节点注入，运行时全名由 launch_ros 解析

Date: 2026-12-16

Context: 将原兵种参数文件直接交给 ROS 时，根节点键按运行时节点全名匹配。装配层注入
命名空间后，原键无法命中，节点静默使用默认值，违反 `README.md`「接口 / 话题」的装配约定。

Decision: launch 执行时读取 `config_name` 对应的 YAML，从待启动节点的参数块构造节点级参数。
使用 Humble 的 `launch_ros` 已依赖的 PyYAML 安全读取配置。由 `Node` 根据运行时作用域生成
参数文件，并按 `README.md`「接口 / 关键参数」应用显式覆盖。

Reason: 兵种配置的节点键可以继续用于按职责区分两套参数。沿用 D61 的 namespace 注入方式，
同一配置可用于任意装配实例。返回启动动作前先验证待启动节点的参数映射，避免配置错误时只起一部分节点。

Alternatives: 在 YAML 写死装配命名空间会把机器人身份引入定位仓。把两套参数合成共享通配块
会失去节点隔离，无法保留两个节点独立配置同名参数的能力。

---

## D68 慢配准测试使用单调 ROS 时钟夹具

Date: 2026-12-16

Context: D66 后仍在双配置复测观察到 L1 偶发 LOST。仓外时钟探针在一轮失败中记录到
墙钟相对单调时钟跳变约 2.515 s，同时采样间隔约 5 ms。测试输入按单调节拍发送，
但输入戳和节点的新鲜度判据还依赖会跳变的系统时间。

Decision: L1、L16 的节点与输入端共用一条由独立线程推进的 ROS 时钟，时间增量取真实
单调时间。保留原负载、超时阈值、断言和 L16 单线程负对照。
生产节点时钟及失锁策略见 `README.md`「健康契约」。

Reason: 夹具时钟独立于发送循环及被测执行器，真实处理停顿仍反映在健康判据和频率中。
墙钟校时作为独立的现场归因问题登记，避免与本组执行器测试的判定混在一起。

---

## D69 外部位姿在量测到达时计入预热，发布节拍独立检查过期

Date: 2026-12-16

Context: 同一外部量测原先在接收回调和状态定时器反复进入健康状态机。纯外部部署
没有里程计时，来源过期后旧健康状态还可能维持 OK。

Decision: 检查外部量测戳的新鲜度和顺序后，仅由接收回调喂入健康状态机。当前外部校正
过期时切换健康状态，保留最近量测时间供诊断，按 D57 区分首次预热与成功后的失锁。
仲裁政策和外部部署的 TF 能力沿用 `README.md`「接口 / 话题」与 D38。

Reason: 发布节拍是观测频率，不能当成新的外部证据。显式过期事件使断流结果与是否另有
里程计输入无关，也防止下一帧跨越已经发生的超时并继续累积旧预热。

---

## D70 点云量测按采样戳匹配里程计

Date: 2026-12-18

Context: D40 只在配准开始时快照最近的里程计，固定独立配准输出的 C1 复现表明
    该值仍可能晚于点云，造成前后运动及转向修正误差。

Decision: 按 README「融合」从时间有序历史读取同戳或包围样本；初值和校正共用快照。
    沿用已有断流时限作为连续性及等待上界，现场精度依据待采集。

Reason: 配准是在采样时刻观测，当前里程计仅用于状态传播。等待下一包围样本避免单侧外插，
    对断段明确拒绝可防止将缺失数据当作量测。C2 时钟跳变、C3 重放以及 B6 父帧契约另行处理。

---

## D71 解耦待匹配与已匹配点云

Date: 2026-12-18

Context: D70 首次实施在单槽 latest_cloud_ 上等待右包围样本。连续先发里程计再发云时，
新云反复覆盖待匹配帧，固定 C1 通过而仓内多项预热回归失败。

Decision: 按 README「融合」维护有界待匹配队列与独立已匹配帧，输入回调及时匹配，
配准取走匹配快照后释放锁。每帧独立等待截止，保留原配准节拍与最新可匹配帧语义。

Reason: 单槽等待会依赖输入与配准节拍相位；已配对的观测应保留至消费或被更新的
已配对观测替换。队列沿用订阅深度限制积压，避免未配对观测占用无界内存。
健康断流契约与现场精度评估仍见 D70。

---

## D72 配准接纳与健康降级分别判定

Context: 定位复核 D5 使用独立固定配准输出，发现未收敛、低内点率及高残差结果仍能写入校正。

Decision: 用户确认 README「健康契约」的接纳规则。仅对通过该规则的量测执行可观性分析及校正；
拒绝量测进入现有无有效配准的健康路径，TF 时间与接纳校正一致。

Reason: 降级质量边界描述可消费观测的质量下限，OK 质量、源点数与可观性则用于健康和方向权重。
共用接纳布尔值可避免健康状态、置信度和校正分别判断造成坏解更新。

---

## D73 分离接纳校正元数据和最近配准尝试

Context: D72 已使拒绝帧保留校正值和 TF 戳，但原最近配准样本和可观性掩码仍在所有尝试后被覆盖，
导致保存的质量与上一接纳校正不再对应。

Decision: 按 README「健康契约」在传感器校正提交时同步保存来源、质量及量测戳，
诊断快照在节点锁下读取。最近配准是否提交校正独立记录，仍按 D72 处理拒绝帧的公开协方差。

Reason: 历史已接纳校正用于溯源，拒绝的尝试用于健康判断；二者各自关联的时刻和置信度不同。
自动位姿源仲裁和外部校正 TF 时间问题仍依 D38 及后续对应审计项处理。

---

## D74 按独立 TF 规范化里程计父子坐标系

Context: 定位复核 B6 发现 header.frame_id 不参与校验，任意父系的位姿可直接进入规范化里程计。
固定 Point-LIO 版本发布 camera_init → body；导航适配器可能另做非单位变换，不能由名称假定相同坐标。

Decision: 按 README「TF」先规范化父系，再换算子系，优先同戳输入 TF，显式确认的等价别名才允许恒等。
输入 TF 专用接收线程过滤本节点 map ↔ odom 校正边；里程计查询保持非阻塞。D37 的刚体子帧外参仍适用，
查询时刻明确为输入戳。

Reason: 不同父子系的平移旋转不能靠字符串替换解决；回读自身校正会制造循环证据。
现场缺少独立父系和本体外参证据时登记装配缺口，默认不启用未经确认的别名。

## D75 外部接管校正使用自身量测时刻

Context: E2 在独立复现中发现外部位姿按最新里程计反推校正，但沿用雷达 TF 戳。
旧配准结果晚到也可能覆盖已接管的外部校正，违背 D38 与 D73。

Decision: 所有可发布校正使用同一个量测戳字段；外部接管复用 D70 的里程计历史，
缺包围时保留外部状态并暂停 TF，迟到里程计只能补当前新鲜外部量测的校正。
外部接纳切断旧待配对与已配对云；配准快照记录外部接纳代数，提交前检查代数，
且接管后收到的旧云不得逆转量测顺序。外部校正进入滤波器时同步重置估计，
避免切回雷达后从接管前的滤波状态继续融合。新配准接纳仍按 D72/D73，
健康仲裁、阈值和 LOST 粘滞规则沿用 D38/D57/D69。纯外部无里程计模式继续仅提供状态。
真实装配时基、独立输入链和外参仍需对应现场证据。

## D76 分离量测年龄与接收处理时序

Context: F3 固定负对照在量测戳落后 2.846 s、历史延迟 2 ms 时仅凭时间戳报告无样本。
旧节点把钟域差、消息年龄和历史峰值当成排队证据，配准结束却使用开算前里程计判活。

Decision: 保留量测新鲜度阈值和 D57 状态恢复策略。节点独立记录回调进入的单调时刻、
有效处理完成的单调与节点时刻及量测戳；用最近一次有效处理延迟（仅在超时时限窗口内）与
当前在途回调等待时间判积压，历史消息年龄峰值仅保留诊断。核心缺到达证据时报告量测过期，
仅已观察到的回调超时可报告无样本，未来戳及钟域经过时长差超原有容差单独报告。
已有里程计超时的 LOST 可以细化诊断而不解除失锁。配准放锁前仍保存云戳姿态，
结束回锁使用最新有效里程计及当前时序证据判活，输入帧以及位姿源接纳规则保持。

回调入口不是 DDS 收包点；未观察到回调不能推出上游真实断发，回调前排队和传输需要
上游时间戳、DDS 接收、回调执行的同场证据。真实硬件时基和负载仍待联调。

## D77 人工初始位姿的接纳边界

Context: B1 基准服务实测未知模式 2/255 可误走几何重定位，有限分量但范数溢出的四元数
可能被错误归一化，非有限协方差也被默认忽略并接纳。D3 的早期初值描述已演化为 README
中的人工服务；不保证身份校正能覆盖任意出生点。

Decision: 在现有服务入口显式拒绝所有非几何模式（保留 place 未启用原因），拒绝非有限
位姿/协方差、无效范数及非有限校正计算。所有失败在改健康、来源、校正或滤波状态前返回。
正常有限非零四元数继续沿用既有归一化规则，协方差仍不作为人工初值融合质量。
服务不含帧名/戳字段，物理参考点和现场地图原点由调用方确认；不补造 TF 或地图转换。
两份相同局部几何可由不同人工初值分别匹配，局部质量不能确定真实出生点。
B2 的请求并发、首帧时序和运动初值传播仍为独立待测项。

## D78 重定位代际隔离及请求时刻的初值传播

Context: B2 在真实 MultiThreadedExecutor 的独立服务/配准组上阻塞旧配准，连续接收两次初值后
释放旧任务，基准会提交旧解并提前累计预热；旧云及等戳云也可被消费。移动请求基准将种子
直接用作后来云帧初猜；未有请求时刻里程计时误用单位或最新里程计。

Decision: 服务校验成功才增加代际并记录节点时钟请求戳，清除待配对/已配对旧云和校正质量、
有效时间、健康及滤波历史。配准在开算时快照代际，回锁提交前同时核对外部接管及重定位代际；
旧结果只计耗时/次数，不喂健康或更新校正。云戳须严格晚于请求戳。复用 D70 同戳或双侧连续
里程计以锚定人工种子，锚定后按云戳传播；缺请求配对时等待，已匹配云等待沿用点云超时。
拒绝帧不消耗人工初值，首个接纳校正后回到通常配准；正确锚定时滤波硬切。诊断种子无有效
位姿或可信 TF。拒绝服务请求不推进代际；接管且晚于请求时刻的外部量测沿 D75 仲裁。
服务无 header，节点/传感器同一时基必须由集成确认；无法补齐请求时刻证据时显式重新注入。
该本地竞态修复无法确认 B1 的现场地图、车体外参、出生点或对称场景真值。

## D79 初始化缺前提的诊断与连续预热

Context: F1 分离延迟夹具复现缺点云只报通用无配准、缺里程计长期空原因 INITIALIZING、
初期坏量测未显示等待原因；两帧合格后里程计失效，旧预热计数会导致补一帧提前恢复可信 TF。
地图加载失败后本进程不重新加载，补齐地图并启动新节点可恢复。

Decision: 地图仍只在构造阶段加载校验（D36），不引入运行态换图。缺地图的节点不得接收外部
校正或广播 TF。未曾 OK 时缺有效输入走具体等待诊断与已有 lost_timeout_sec 到期 LOST；
初始里程计/TF 失效清连续预热计数，既有成功后 LOST 粘滞不变；等待和坏量测都不算健康帧。
暴露实际连续合格帧数与要求帧数，以及本代首次实际失效、当前等待原因；INIT 可读当前进度，
LOST 继续保留现有健康和 F3 诊断含义。显式人工重定位清初始化诊断。
F2 的 TF 故障分路及 F4 的建立后失效时序仍由相应独立任务处理。
本地受控输入补测不证明真实装配、时基或现场地图装载链。

PR #27 并入后，几何受限的量测可能在接纳边界内触发预热质量拦截。单看进度为零无法判定
具体失败条件，也可能把里程计先行失效误归为配准质量不足。直接复用健康监视器本次实际评价的
判据，保留已有状态原因，便于下游继续按既有约定处理失效。雷达分析未执行时，方向约束的旁路值
仍供原判定使用，诊断以未评估说明来源。健康监视器保留既有 C++ 更新入口的符号，使已编译
调用方可继续链接同一共享库；诊断通过独立入口读取同一状态机的判据。

---

## D80 点云与里程计外参故障分别闭环

Context: D60 的单条 `tf_error_` 被另一订阅路的成功查询覆盖，且同帧输入不执行查询，
导致故障既可能被误清除，也可能在合法恢复后残留。健康发布和配准并行时还可能跨故障累计预热。

Decision: 按输入路分别保存错误，失败和成功接纳均在状态锁下更新；在 README 健康契约的
雷达路径下故障直接进 LOST，仍活跃的错误合并公开，原健康首发原因和 F1/F6 恢复边界保留。
TF 故障清待配准队列并递增代际，禁止旧配准提交和未恢复期间的新雷达配准；发布闸门与故障
共享状态锁。纯外部 state 与里程计无依赖的 E1 契约保留，里程计 TF 错误仍拒绝校正 TF 发布。
B6 无依据父帧仍拒绝且不刷新有效里程计，按既有时效判据处理。

Reason: 单条最后查询结果不能代表两个独立输入的可用性；只有当前路的有效输入能证明该路恢复，
而配准结果的计算时刻不能证明跨越 TF 故障后仍可接纳。

状态：F2 实现，待独立本地验收，真实 TF 发布者及装配链待联调。

---

## D81 外部接管和校正 TF 测试的时钟确定性

Context: F2 同 SHA 唯一完整复测中，L6 首次独立失败已恢复，但 OFF 的 L4 外部接管
用例因 `external pose stale` 进入 LOST。该用例默认使用系统墙钟，输入驱动使用单调时钟；
C1 有同名历史失败，本轮后续 L6 单测另记录墙钟与单调钟经过时长差，未取得 OFF 失败时同步采样。

Decision: 扩展 D68 受控 ROS 时钟夹具至相关 L4/E2/E3/L6/L7 用例及已有外部新鲜度用例，
输入与被测节点共享独立单调推进的 ROS 时钟。L6 沿用 D66 的绝对点云截止时刻；原有测试
阈值、持续窗口、质量/健康和 TF 断言保持，L4 外部接管追加 pose_valid 核对。测试驱动采样
系统墙钟、steady_clock、节点/输入 ROS 时钟及相对经过时长差，关联发送戳、有效里程计回调
进入/处理时间、最近接纳量测戳与状态接收时间。另注入 ROS 时钟前/后跳，检查外部校正过期/
未来戳拒绝、LOST 和停发校正 TF。注入只在测试时钟域内发生。

Reason: README/D69 使用节点 ROS 时钟与外部量测戳比较，并拒绝未来戳；`expire_external_pose_locked`
按 D57 处理失效。前跳可能立即把原本新鲜量测判为过期，后跳可能使原量测成为未来戳。
`lidar_available_locked` 用节点时钟记录最近收到点云的时刻，前跳可以提前判雷达断流、后跳存在
负年龄造成的延长新鲜窗口风险。用 steady_clock 替代外部采样戳判据会破坏 E3/F3 时基、未来戳
及回放语义；不调整生产判据或阈值，真实时钟域鉴别、跳变与历史隔离留待 C2 和现场测量。
节点测试以单调时钟排除主机墙钟非受控跳变，同时用显式 ROS 跳变回归验证现行安全边界。

状态：F2 第1轮返工，待双配置正式验收及独立复核，真实时基与装配缺口保留。

---

## D82 雷达短断流与无有效配准截止时间

Context: F4 受控 0.2/0.5/1.0 s 边界复现现有短云断流 DEGRADED、里程计过期 LOST、
连续拒绝到期 LOST，但两路输入持续到达且配准阻塞时超过无有效配准时限仍 OK 并广播旧 TF。
README 健康表原将短云断流也列为立即 LOST，与 D38/D57/D72 和原实现矛盾。

Decision: 用户确认短云断流优先降级并保留 auto 外部接管；无有效配准时限从实际接纳时刻开始，
公开量测年龄与 TF 仍保留量测戳，保护 F3 慢配准。状态发布检查无有效接纳截止，配准提交和
TF 广播也不能绕过截止。短云缺失与实际拒绝分别报告原因；里程计失效优先，D57 已建立 LOST
粘滞、D5 接纳阈值、D69 外部状态及既有生效时限均沿用。启动期恢复仍走原 F1/F6 规则。

Reason: 健康必须观察实际接纳事件而非输入到达本身。仅在拒绝或断云时喂无效样本会遗漏
卡住的配准或无法配对的持续输入；由状态定时器与提交/发布闸门共用截止判据补齐此路径。
无有效接纳时限与量测年龄是不同事实，后者不因慢配准结束而被重写。

状态：F4 实现，待双配置正式验证及 DeepSeek 独立复核。真实时钟、装配、下游消费、
现场精度与负载时序仍需联调。

首次 F4 候选完整 ON 中 L5 点数不足降级回归因默认墙钟导致 F3 的 clock discontinuity
诊断进入 LOST；该与 F4 可接纳降级直接相关的旧夹具也按 D81 接管 ROS 时钟并记录时序，
保留其源点数、时间窗口以及 DEGRADED/原因两个断言。

---

## D83 显式恢复服务到 TF 的集成保护

Context: F6 的 D57 启动自恢复及已建立 LOST 粘滞已有核心和固定验收保护，
F4 进一步约束了失锁截止。需核对实际重定位服务、状态发布及校正 TF 的整条节点调用链。

Decision: 沿用 README、D57、D78 与 D82 的状态契约。使用受控 ROS 时间、真实多线程执行器及
同戳输入，独立注入接纳和拒绝结果。首次成功前验证 LOST 连续合格预热自恢复；首次成功后
验证 LOST 拒绝迟到恢复、非法服务不复位、合法服务清除旧校正并重新预热，等戳旧云和一次
拒绝不能提前完成预热。直接订阅 `/tf` 并核对发布计数、恢复后的校正值和量测戳。

Reason: TF 缓冲区可能保留停发前的最后变换；单次查询无法证明停发或重启广播。实际订阅
计数与发布计数联合检查可观察这两个阶段。无需修改生产状态机、参数或既有保护。

状态：F6 集成补测，待双配置正式验证与独立验收；实际硬件、网络及下游 TF 消费仍待联调。

首个候选的夹具显式设置了已有关闭默认值，影响 D63 参数门禁自检的生产开关负对照。
去除多余的默认参数覆盖，沿用实际默认行为及原门禁、原测试断言。

---

## D84 命名空间参数的实际进程装配补测

Context: A1 的 D67 参数展开回归覆盖三兵种、两节点及根/嵌套命名空间，固定启动探针只从
定位节点启动日志抽查部分生效判据。需要直接核对安装空间中实际节点读取的整份参数。

Decision: 沿用 D61/D67 的装配契约，保留原展开和坏配置回归。用可校验最小合成地图、
真实 launch 进程及参数服务枚举读取全部已声明参数，逐值逐类型匹配兵种配置、显式覆盖，
并对照根和嵌套命名空间运行结果。验证两个节点确实加载地图，测试由自己启动和停止进程。

Reason: 展开的参数文件只能证明向 launch 交付了参数，参数服务读回能检查节点实例实际接收
的值。两级命名空间的全量对照也可检查其他已声明参数是否发生非预期漂移。生产参数、阈值
与 launch 行为沿用 D67。

状态：A1 本地实际进程补测待双配置验证与独立复核。实机装配根、部署参数、驱动及现场视场
需要集成方和现场证据，仿真配置或最小合成地图不能证明实车部署。

第 1 轮独立验收确认本地实际参数与保护回归 PASS，仿真全周视场 FAIL。外部仿真仓在独立分支
`fix/a1-livox-azimuth-20261219` 提交 `ee094b61844c55ff49da466b753242df6a4c5fdc`，
依据该仓 D66 修复 Livox 角度表与距离网格的周期方位映射。定位侧依 D84 保留参数服务回归、
现行阈值和配准健康契约，正式复验绑定该仿真提交及新定位提交。真实步兵和哨兵配置/启动/现场
材料仍为装配验收的必要输入。

---

## D85 车型配置来源在节点日志和参数服务中可追溯

Context: A1 的命名空间参数补测证明了值、类型、命名空间及覆盖顺序，但启动日志没有记录实际
读取的兵种 YAML，错误车型只能回到整包配置猜测；A1 的 `source_identity` 对照绑定的是工作区
散列，不能单独作为 Git 提交来源自证。现场需要能从实际节点实例追溯到安装配置及其内容。

Decision: 两个节点增加由 launch 注入的字符串参数 `config_source`，值为实际读取的 YAML
绝对路径与内容 SHA-256（`路径#sha256=<hex>`）。launch 在读取同一份字节后计算散列，且该
显式覆盖排在兵种 YAML 之后，YAML 中的同名键不能伪造来源、`map_manifest` 或
`verify_map_hashes`。定位节点的 `有效时限`、`有效判据`、`配准后端` 三条既有启动日志及
地图服务的 `配置来源` 日志追加 `node=<运行时全名>` 与 `config_source`。保留既有阈值、
参数服务展开、坏配置保护和 A1 全量读回；新增具名回归覆盖合法但选错的车型 YAML、来源
不可伪造及不可读配置不启动。独立证据从提交 Git archive 建立临时检出，比较提交内配置、
安装产物、运行时参数值和启动日志的散列，不只比较工作区。

Reason: 值相同不能说明来源相同；只由 launch 或只在配置里写来源也会在安装、嵌套命名空间
或多一份同名 YAML 时失真。把来源放入实际节点参数和启动日志，现场可从节点实例、命名空间
和文件内容散列反向定位配置。期望车型是外部事实，文件名或参数碰巧相同不能推断角色，
必须由集成方或独立装配证据给出；因此本契约不新增车型猜测逻辑。

状态：A2 本地补测与专项回归待双配置验证；真实步兵/哨兵装配、部署版本、期望车型和现场
配置仍 BLOCKED。

第 1 轮独立复验的 ON/OFF 实际节点证明，`SetParameters` 能改写原先可写的 `config_source`，
参数服务导出与实际启动时加载的 YAML 分离。返工以只读参数描述符约束两节点的来源元数据，
保留启动注入和既有配置覆盖。具名实际 launch 回归检查根/嵌套命名空间、三兵种和两节点的
描述符、单次与原子设置拒绝及全部参数读回一致。参数一致性门禁识别命名的描述符实参，仍
对原默认值逐项比较，并保留专门的默认值漂移负例。实车部署和期望车型证据仍待补。

---

## D86 无效输入在缓存与有效活性更新前拒绝

Context: A6 基准负对照显示点云零戳或空帧名会刷新缓存与接收时刻，空帧可能作为本体系
参与配准；XYZ 偏移、数量、重叠与步长乘法回绕未充分校验，通用迭代器未按行填充和字节序
取点。非有限四元数模长也可能被误当成可归一化姿态，非法外部姿态无告警。

Decision: 依 README 输入校验约定，三路共用 Header 的帧名与戳检查；点云校验完整布局后
逐行按字段偏移及消息字节序解码，过滤非有限点，空结果带明确原因。位姿转换拒绝非有限位置、
非有限或近零四元数模长。点云 Header 在转换、TF、缓存及活性记录之前检查，外部非法姿态记录
拒绝原因。已有诊断快照增加点云缓存量测戳和有效接收戳，用现有 raw odom 到达与有效处理
计数区分实际回调和量测判活。F1/F2/F3/F4/F6 的健康及恢复契约、生产阈值、时间域与 TF 故障
报告均沿用。

Reason: 消息格式错误和合法组织云行填充应有不同处理；把非法输入当成活性会掩盖断流或让坏帧
进入预热。保留原始回调证据以便 F3 归因，而有效接纳时间、校正及预热只由合格输入推进。
基准与候选使用独立具名适配器及实际 DDS 节点输入负对照，现场输入链仍待真实部署材料验证。

---

## D87 车体系视场须先按量测戳转换再裁切

Context: D1 基准负对照中，雷达相对车体偏航 +30°，30° 车体系视场应保留 ±14°、排除
±16°，但节点先在雷达系裁切，实际保留了车体系 +16°，两个合法地标均丢失。偏装与平移、
倾角及中心偏航也使旧顺序产生错误空云或错误接纳。

Decision: 当启用任一视场裁切时，首先按云戳查询独立 `base_frame←cloud.frame_id` TF 并
转换点，再在车体系裁切和降采样。全视场没有裁切，维持原传感器系体素划分后转换的行为。
维持原 Header/点云布局拒绝、独立 TF 故障、裁空不更新有效缓存和活性、原健康及时间戳契约。
统计漏斗仍为解析、裁切、降采样的点数，TF 查询/转换耗时不混入原解析与裁切计时。

Reason: FOV 参数定义车体参考点与方向，不是传感器自身坐标。对真实 DDS 点云、里程计和
独立有旋转/平移的静态 TF 注入，记录实际进入配准接口的坐标；补充空裁切/空帧拒绝、
倾角与中心偏航、全视场对照。此次具名覆盖消除 FOV 口径的 `check_test_config` 债务条目。
现场真实安装角、外参、裁切后的有效点数、运动下配准精度及整链仍需实装证据。
首次 D1 正式候选 `effb238` 的 OFF 倾角用例和独立 ON 裁空、倾角专项夹具出现 TF 发现竞态：
静态外参尚未到达节点就发送挂载子帧里程计，既有 TF 故障进入 LOST；该用例只应测视场。
夹具返工等待两个静态监听端匹配并确认可靠 DDS 投递，分开 TF 发布与里程计回执窗口，逐次
验证严格更新的同戳有效里程计与故障路清除后再给云。原视场几何、容差、测试断言与生产逻辑
均保留，首次失败 XML/日志作为历史证据交接。

---

## D88 点数漏斗和耗时必须绑定同一配准尝试

Context: D2 在已验收 D1 基准的真实 sentry ON/OFF 节点上持续发相同合成点云，实际每帧
声明 63 点、有效 62 点、裁后 52 点、体素后/后端源 27 点、靶 37 点，但旧窗口显示 raw 253、
crop 212、voxel 110、align_source 27。点云回调累加全部处理成功的输入，而配准回调按实际
消费次数除，且两组回调共同读写/清空 profile_，存在并发竞争和跨帧分母错配。

Decision: 逐帧记录声明点数、有限 XYZ、裁切、体素和预处理耗时，作为值随 PendingCloud/
MatchedCloud 一起传递。只有实际后端返回才在既有状态锁内汇总该帧及实际源/靶点数和配准
耗时，并记录最近一次尝试的量测戳诊断；已被代际/质量拒绝的实际计算仍计入，不将未配对、
被覆盖或无效云计入。窗口使用单调时钟，从首个尝试开算计时，此后以上次输出结束为下一窗
起点，所有字段共用实际尝试次数，输出窗口秒数便于复算配准率；关闭统计沿用原配准路径。
D1 裁切口径、A6 输入校验以及既有健康/阈值不变。

Reason: 点数与耗时描述实际计算负载，不能把上游接收率混进下游配准样本。值随帧传递可在途
被覆盖和跨组并发时保持配对；单调时钟避免 ROS 或墙钟步进干扰性能窗口。用阻塞替身验证
确定性覆盖、实际三兵种 YAML 下原始点均大于 100、体素后 99/100 源点健康边界，及真实两种后端 launch 日志独立复验。
真实负载、真实场地与上游频率尚待现场/整链证据。

---

## D89 可观性特征方向与坐标轴分离（D3）

Context: D2 已验收基准上，受控真实 DDS、地面点面几何及独立注入量测复现 D3 两项失败。
广地面是三弱方向（x、y、yaw），狭条地面是四弱方向；原 `observable` 数组按特征值升序，
节点却把前三个 false 当成 xyz 的物理掩码交给 ROS 协方差和 EKF。基准高度与 yaw 方差正好颠倒，
启用 EKF 三帧的 0.08 m 可观高度修正只累计约 0.00238 m。

Decision: 保留 D62 相对初值投影、原阈值和健康策略。对接受的配准记录特征掩码和 map 坐标轴
弱子空间占比（各弱特征向量分量平方之和），公开协方差保持 D43 对角口径；基准方差乘
`1 + 占比 × (标准差倍数² - 1)`，因此完全弱轴与完全强轴仍满足原约定，斜向退化不会冒充
数组索引。未接纳/未知量测的方差与 D73 元数据留存规则不变。
融合层有可观性分解时，以与 D62 同一旋转原点将残差、协方差转到特征基，沿弱模式放大量测噪声并
执行 D46 的弱方向增益上限，相关的强方向残差不得通过弱行注入弱方向；回到原误差坐标执行 Joseph
更新。投影全可观或未启用时沿用原滤波入口。外推上限仍是 D46，带相关项时按行列同比缩放以保持
半正定。

Reason: 特征向量既可能改变排序，也可能不与坐标轴重合，直接递交序号会降权错误轴甚至强方向。
开阔地面/窄条三四方向边界、斜墙、长走廊、滤波开启及弱方向增长上限分别具名验证；原 D62
正负对照与 D5/E4/F4 等保护继续执行。真实车辆场地遮挡、实际点云/地图和长期精度仍须实装验证。
D3 首候选正式验证时 `test_guards` 中原 `filter_enabled: false → true` 的未覆盖负对照已失效，
因为 D3 刚新增真实节点滤波开启用例。自检保留旧输入作覆盖生效正对照，并对同类仍未覆盖的
`filter_measurement_noise_m` 注入非默认生产值作负对照，继续断言门禁非零；生产配置和门禁算法不变。

D3 独立复核发现量测噪声只做特征基旋转，遗漏了世界原点到力臂的平移误差变换，先验与噪声
因此不在同一误差坐标，非零力臂的平移/旋转噪声相关项丢失。原弱增益上限与半正定测试仍能通过，
却无法证明后验与修正量正确。将量测噪声与先验共用 `to_basis` 双侧变换后再缩放弱模态，回到
原误差坐标的 Joseph 更新不变。新增按世界单位扰动独立累加特征基噪声的参考回归，比较完整
修正量和后验，包含零力臂正对照、非零力臂斜基和平移/旋转混合残差；原失败候选及复核证据保留。

---

## D90 显式回放时钟切段隔离输入、校正与预热（C2）

Context: 已独立验收的 `c4574ff` 上真实 DDS `/clock` 前跳、回退（含相同旧戳）及纯外部位姿回退的三项
基准用例 ON/OFF 均失败。旧历史、有效戳、校正、TF 或已建立健康状态横跨时间段，回退甚至继续报告有效。
原 F3/F6 普通时钟错误及失锁粘滞必须保持；明确的回放会话切段需要重新预热。

Decision: ROS TimeSource 跳变通知以已有失锁时限识别一次大前跳，任意回退或显式 source 变化也划开代际。
只在 `use_sim_time` 实际开启或切换时消费通知作为回放重启。通知的前/后回调仅推进原子序号，不取得节点锁或
调用 `now()`；参数请求和实际时钟源生效之间拒绝量测。节点状态锁下同步时钟、清空时间历史与动态 TF，
失效旧工作和校正，重置滤波与健康，保留地图和
静态安装变换。各输入开算与提交核对代际，校正及障碍发布检查新代际，回放输入校验观察到的起点和当前节点戳。
没有新参数或阈值。点云 TF 等待保留原 100 ms、里程计 0 ms 上限，故障等待改用单调时间，避免 `/clock` 暂停
造成永不返回。有效云接收/处理时刻分开，发布时钟与校正量测戳分开，累计负载计数仍按 D88 的实际尝试统计。

Reason: 系统墙钟校时与用户显式切换回放段语义不同，后者要防止先前的插值/有效校正/服务初值跨段，也不能把
暂停回放的 ROS 时间用来计实际等待时限。真实 `/clock` 正负切段、在途配准、同戳历史、外部源、时钟源切换、
动态/静态 TF 与暂停回放等待具名验证。重复数值戳的旧/新 DDS 区分须由回放上游隔离，C3 重发乱序及 E5
发布权仍各自处理；真实车端量测时基/扫描首尾定义及外部时钟、录包和整链精度待现场。

首候选正式验证暴露两项契约冲突：C1 固定四项使用首个 `/clock` 前几十毫秒的合法历史样本，首次正时钟
建立并非旧代际切段，故不设该次历史下界，已有正时钟后的切段仍严格隔离；固定 C1 验收脚本不变。
F6 服务到 TF 夹具曾一次跳过 1.1 s 来模拟正常连续断流，故触发 C2 回放切段。夹具改为按原 100 ms
节拍逐步推进到相同截止戳，首次及已成功后的 LOST、好帧/坏帧、显式重定位和 TF 断言维持。首候选
完整失败日志保留；新提交独立复验 C2、C1、F6 与全套保护。

第二候选固定套件通过，但历史专项暴露首次正 `/clock` 后仍应允许 C1/E2 的包围样本及 F3 对未来戳的明确归因；
只有真正切段后才应用代际上下界。在重启新段时重建使用原配置的 EKF，先验与节点首次启动一致，避免硬切式 reset
改变 D5 已验收的接纳增益。B2 断流专项的单步 2.9 s 时钟推进改为同截止戳的连续 100 ms 推进，原断言全部保留。

用户裁决：一次前跳达到已有失锁时限时，实际历史/校正照常切段、停止发布 TF；没有新段有效输入期间公开 F3 原有
LOST 状态及 `odometry stale: node clock discontinuity or rate mismatch`，上一里程计量测戳仅作为独立诊断证据，
`replay_current_odom_measurement_ns` 明确为空。新段有效输入到达后进入启动预热，不被旧段的已建立/粘滞状态阻断。
F3 专项原断言保持不变，C2 正向用例补核对两种诊断戳及新段实际空历史。

第三候选的外部位姿模式缺少对应的前跳失锁状态。该模式把上一已接纳外部量测戳单独留作诊断，
清空新段量测和校正，并在有效新段外部位姿到达前维持外部位姿时钟故障原因。内部健康从新段
启动状态重新累计，普通墙钟失锁路径不变。由支持里程计配对的自动模式另验切段后 TF 的停发及恢复。

### 定位审计用户裁决汇总（最终 PR 描述必列）

以下为用户已明确选择的三项契约。最终定位审计 PR 描述须列明每个问题的候选策略、用户选择及相应测试证据；
保留实际生效阈值和现场未验证边界。F4 两项的候选策略根据当时提问的契约冲突记录，用户答复按原文记录。

| 任务与问题 | 候选策略 | 用户选择（原答复） |
| --- | --- | --- |
| F4：点云断流超过 `lidar_timeout` 后的健康状态 | README 健康表所列立即 LOST；先 DEGRADED，达到有效配准失锁时限或里程计过期才 LOST | 超过 lidar_timeout 先 DEGRADED；无有效配准达到 lost_timeout 或里程计过期才 LOST，保留短时恢复和自动切外部（推荐） |
| F4：`lost_timeout` 的计时起点 | 从最近有效配准量测戳开始；从最近有效配准实际接纳时刻开始，公开量测年龄/TF 仍用量测戳 | 从最近一次有效配准实际接纳时刻开始计时；量测年龄独立保留，保护 F3 慢配准（推荐） |
| C2：一次 `/clock` 前跳 ≥ 现有 `lost_timeout` | 保留 F3 LOST、原因及旧诊断戳并切段；仅有明确回放切换信号才切段；直接视为新段并允许调整 F3 旧状态约定 | 保持 F3 的 LOST、原因和上一量测诊断戳；清空实际历史、停发 TF，新段收到有效输入后重新预热（推荐） |

## D91 同代际去重与乱序输入隔离（C3）

里程计历史原先去重，但同戳回调仍覆盖实时位姿，迟到回调也可让实时量测戳回退。点云重放能
刷新活性并重复触发配准，外部切源可能接纳早于上一激光校正的量测。C3 把实时推进和历史插入
分开，按既有历史窗口保留必要的配对输入。去重后仍记录里程计回调活动，F3 据此区分旧戳和真正
断流。点云在派发配准时记消费戳，独立于是否接纳结果。D90 未配对超时后的合法同戳重试
复用第一次有效接收时归一化的点云及性能记录，避免其它发布者替换输入或触发额外的 TF 故障。
两路校正共用最近有效量测戳，去重状态按 D90 切段清空，无新增参数。

独立复核发现，重复里程计仍须通过原父/子 TF 合法性检查，才可计入已处理回调。旧云可单独
验证其当前故障的 TF 路恢复，这条路径不更新活性、校正或预热。点云等待配对超时与 TF 故障
清队列分别记录，后者以及人工重定位、外部接管、回放切段均撤销旧云重试资格。
点云故障路的恢复检查使用原故障量测戳，避免早先可用的动态外参替代当前故障证据。

## D92 TF 发布权与查询时间窗（E5）

发布权由装配决定。跨节点的重复子帧或重复边不能从 `BufferCore` 的单次查询结果推断，
测试先用 `/tf` 消息的 DDS 发布者 GID 对应实际节点，再分别核对父帧集合和同边发布者集合。
保留现有绝对 TF 话题和 ROS 重映射能力，避免把改名或全局发布者仲裁引入定位节点。
两节点复用同一组帧名验证 namespace 单独使用的冲突对照，以及动态和静态话题一起隔离后的独立链路。
使用 DDS 量测驱动真实定位节点发布校正，以 TF2 消费者检查缺边、补齐、时间查询与动态历史边界。

## D93 GICP 协方差估计的输入防线（Issue #18）

PCL 近邻协方差估计在近邻数超过点云大小时可能崩溃。两侧都要检查，
因为源点云会逐帧变化，目标图也可能经体素降采样变稀。把防线放在 PCL 后端，
使离线调用和 ROS 节点共用同一个约束。直接调用时非有限点整帧拒绝，避免质量评估
索引同样访问无效坐标。每次调用都检查有限性，不能依赖只取样部分坐标的目标图指纹。

D21 保留 PCL 默认近邻数的决定改为支持可配置的近邻数；校验与 PCL setter 使用同一个值。
改变近邻数时必须按 D27 的 `setInputTarget()` 路径重新计算目标侧协方差，
即使地图本身没变。非法输入在调用任何 PCL setter 之前返回，不污染有效帧的缓存。

## D94 节点按后端输入约束跳过稀疏帧（Issue #18）

算法最小输入点数通过 `Aligner` 声明，GICP 报告其协方差近邻数，其他后端保留原有行为。
健康配置的 `min_source_points` 属于质量判据，即使输入低于它也可能得到有效配准结果，
不能替代进入算法前的安全前置条件。节点按 D70 消费已配对的帧，再判后端约束。跳过的帧
按 D76 更新健康状态，保留 D73 的上次可信校正及 D78 的请求时刻初值，等待后续可用帧。
未调用后端就没有新的质量和耗时样本，避免将跳帧计作配准尝试或复用上一帧的测量协方差。

近邻数作为启动参数读取，验证整数范围后才转换成 PCL 的 `int` 接口，避免窄化溢出。
实际 GICP 后端的参数越界时复用地图不可用的失效路径，保留诊断发布与 TF 闸门，
避免固定错误配置导致反复重启。

## D95 定位进程退出后的重启（Issue #18）

本仓 launch 使用 ROS 2 launch 的节点重启能力，给进程退出后的清理与重新初始化留下间隔。
ROS 2 Humble 的 `ExecuteLocal` 在正常退出和异常退出后共用重启分支，退出码只决定日志；
重启受 launch 关闭状态和该进程的关闭请求约束，延时期间收到关闭请求也会取消重启。
因此这项监督策略不区分退出码，不能把正常退出当作停用定位进程的手段。
依据：Humble `launch/actions/execute_local.py` 的 `__execute_process()`；本地安装版本
`ros-humble-launch 1.0.16-1jammy.20261031.121509`，对应源码第 574–594 行。
这是进程级兜底，不能替代 D93/D94 的输入防线；进程死亡期间无法发布失效消息，
新进程依靠已有健康状态初始化与 TF 闸门恢复输出。地图服务进程保持独立，
其他装配入口自行决定是否使用同样的监督策略。

## D96 位姿发布须同时满足校正与里程计连续性（Issue #31）

直立短程倒车复核中，异常里程计在首次配准拒绝前已让旧校正合成米级偏差。等待下一次配准
或健康状态超时都会漏掉这个区间。节点区分同代可信快照和预热候选，在里程计回调先识别跳变、
断段和累计运动，再由状态与 TF 共用只读的发布判定。配准拒绝只按实际消费的不同云计数。
正常跟踪检查配准相对预测的创新，避免把用于找点对的半径当成位姿安全边界。重定位允许较大
全局变化，同时要求新一代连续几何证据；启用可观测性后，显式种子和开机使用同一个预热质量判据。

平移参考采用导航仓 `config/shared.yaml` 的 `pursuit.max_linear` 和本仓已有 EKF 平移量测噪声
尺度。旋转以每秒约两周作为故障筛查的宽松工程上界，容差为低速短程姿态变化留余量。滚动窗口
跨多个典型扫描周期，用半个扫描周期作为累计路程的最密采样间隔，避免高频微小量测噪声被逐帧累加。
窗口加长时按窗口长度降低采样密度，限制保留的锚点数量。
创新边界为拒绝明显偏离当前预测的配准结果保留宽松余量，外推预算按现有里程计失效时间量级取值。
生效数值见 README 参数表，均可由板车配置覆盖。现行参考用于本地筛查，车辆最大机动速度、噪声和
创新分布需要独立实测标定。用于选择工程初值的短程对照属于开发证据，仍须用独立轨迹验收。

保持 `LocalizationState.header.stamp` 为快照时刻，避免从迟到的里程计和外部位姿切源时让公共
状态戳倒退。校正 TF、诊断中的位姿量测戳与校正年龄保留实际量测时间。TF 缓存寿命由消费者决定，
发布端暂停广播无法撤销历史。相同结构的错初值和始终符合动力学包线的缓漂仍需要独立观测。
外部接管期间，尚未成对的雷达输入只影响返切准备。正式消费新雷达量测起重新预热；曾建立的雷达失锁
记录不能被外部位姿的正常更新清掉，否则一次短回切能绕过显式恢复要求。

## D97 GICP 配置故障与进程恢复分开处理（Issue #31）

D94 将越界的 GICP 近邻数当作地图不可用，连带阻断合法外部位姿。真实地图故障仍沿用原先的
健康状态和装载校验，整数越界只停用需要该参数的 GICP 路径，使外部量测可以继续按既有规则接管。
注入后端和无 PCL 构建不依赖 GICP 参数就绪。D93 的后端输入边界和默认参数保留。

D95 的 Humble 原生 respawn 会对固定参数错误重复启动。启动装配先验证配置映射和近邻数类型，节点入口
用配置退出码报告 ROS 参数错误，launch 按实际退出原因进行有限退避。仅重启定位进程，沿用已展开的
原参数、重映射和环境。关闭时取消退避，重试耗尽后等待人工排查。

## D98 将弱方向传播预算与配准新鲜度分开（Issue #31 复测）

官版扫描短倒车复测中，米级偏差首先进入里程计预测。连续接纳的校正对该预测只改动毫米量级，
量测戳持续更新，信任时限来不及起效。继续降低 D96 单步物理上限会牺牲真实行驶，残差和内点率
也无法证明墙面切线或重复结构方向上的全局位置。保留单步异常保护，同时使用不同长度的量测窗
累计运动，以相邻窗口平均速度的变化压制在高频相邻样本上除以极短时间的噪声。默认速度变化
限值是待独立车型验证的工程起点，宽于一般起停并保留 D96 的量测容差。

六维特征值按方向排序，不能直接映射到底盘自由度。把点面信息移到车体位置并用对应点力臂的
尺度平衡米与弧度，再取可观特征子空间在驱动平面上的限制。最弱组合能揭露仅看各坐标轴投影时
漏掉的耦合方向。原校正的力臂与里程计外推沿用 D62。弱方向的离散运动预算限制在缺少独立约束时
能走多远。量测容差的一部分用于排除静止抖动，活动区间以连续性短窗为时间分辨率。
活动时长按运动实际落入弱子空间的比例计入，避免把与弱方向近乎正交的运动全计为无约束。
用平移预算与转角预算的比值将弧度转换为所有帧通用的等效米。先从点面归一化尺度将原弱特征
重表达并正交化，再比较车体平面约束。以固定里程计坐标系在长窗内累计持续几何证据，可仅释放
已经补足的方向，避免新的欠约束配准擦掉历史暴露。不同弱方向的往返活动按方向保留累计成本，
多轴合成的持续漂移另受净运动边界约束。生效阈值见 README「关键参数」。
点面信息在车体归一后可能将某个平移方向判为强，D62 的原投影仍可能滤掉该方向的显著修正。
仅凭归一后的几何刷新锚点，会把未修正的传播误差误当成新的独立约束。由实际未采用的平面创新
补充弱子空间，继续用原投影口径处理校正，并保留滤波与重定位各自的职责。

校正量测戳与独立约束进度具有不同含义。共享发布判定在里程计推进弱方向预算时即可停发，
短时几何退化可等待可靠配准或接受独立的外部位姿。硬里程计连续性故障沿用 D96 的失锁隔离。
预算耗尽后的恢复必须确认连续新证据，避免耗尽前的强帧与单次候选组合后过早放行。外部接管
时使用相同的几何确认规则开启雷达预热，避免间或出现一帧强结果引起切源抖动。
重定位的候选在同一云戳比较固定种子和连续局部结果，避免移动中直接相减车体位姿。
仅用局部点云并行搜索更多种子也无法消除完全重复的地图假设，因此将歧义保留在诊断中，由独立初值
证据限定搜索。逐帧跟踪各校正阶段，让实测能区分后端配准、几何投影、滤波和提交策略各自的影响。

## D99 统一实际校正与可信方向，使用跨帧空间证据

D98 复测中，两套点面分解可能同时把一个平移方向判为强与弱，导致对被 D62 投影舍弃的创新刷新
独立锚点。用同一车体原点和物理量纲形成共同特征基，避免地图坐标原点和旋转单位改变校正的方向
含义。角度按固定一米参考半径换算为弧长。相同的点面量测应具有相同的单帧几何等级，
因此参考半径独立于可配置的运动预算。D62 同戳的猜测到后端候选的修正量语义保留。

相对特征值衡量一帧内的条件差异。在长力臂或方向混合的环境里，弱于旋转主模的平移仍可能有足够的
空间约束。多帧复核使用按空间面片均衡的点面信息，并稳健降低大残差权重。复核精度受等效米尺度下
较紧的运动预算限制，放开平移预算不会把只靠窄条支撑的滚转当成强约束。通过不确定度和多个面片
支撑检验后，仍需同代上一帧沿该方向的证据、物理连续性以及预测创新相对已提交锚点的界限。只有进入
实际校正的候选才有资格补足预算。原始结果与预测接近、单帧绝对谱或单个点云的密度都无法证明独立约束。

对静止回差优先去掉噪声带内的往复运动，累计量对真实往返继续生效。未过滤的净位移和净航向同时受
原预算保护，避免去噪掩盖单向慢漂。保持 D96 的硬连续性、外推、超时与重定位规则。

## D100 区分弱几何恢复观察、外部更新与切源边界

低质量量测的弱方向变化仍能揭示新的风险。先前弱子空间的方向与消耗只在连续合格帧共同观测该方向时解除。
两帧证据在固定里程计方向上比较。只给旧弱子空间补足显著独立的方向，避免小角度噪声抬高弱子空间秩。
缺少完整质量资格的配准可以进入普通降级校正，但不能成为后续空间复核所依赖的独立锚点。

弱预算在里程计推进时耗尽，点云可能晚于该状态处理。按实际触发的里程计量测戳划分新旧几何观察。
恢复期间可以暂存合格空间证据作为候选复核依据，姿态创新仍相对已采用的校正计算。首次资格只累计恢复连续性。
对于单帧尚未达到秩门槛的候选，用本帧达到物理空间门槛的潜在模式检查是否值得复核。重新判定实际资格时，
仍要求同方向的独立前帧。已经达到秩门槛的帧可以提供有空间支撑的互补平面方向。
同源外部量测更新具有两个作用：保护最新公开校正与刷新健康状态。恢复观察跟随真正的接管代际；每条外部量测
仍有单独版本约束校正提交。因此即使持续收到更快的外部位姿，雷达返切也能判断几何是否恢复。
弱预算接管后，外部位姿健康与曾建立的雷达健康保持独立。随后发生硬断段时，外部路径继续按自己的量测和配对出图，
雷达路径保留 D96 规定的失锁。

云回调证明雷达仍有数据，实际匹配和消费事件才证明返切具备时序前提。用后者作为普通返切预热起点，避免等待
里程计包围样本期间丢失独立外部位姿及合法 TF。切换前在同一互斥段检查最新外部量测戳和已知点数前提，
排除无法承担预热的候选。切换后健康计数已经属于雷达，即使最后公开的校正仍为外部来源；硬断段按当前健康路径
清除预热计数，避免沿用前一连续段的合格帧。
外部与雷达可以连续使用相同量测戳。分开识别雷达恢复与累计正式预热，可避免接受外部后因戳顺序永久卡在外部源。
两次合格的已配对观察可证明雷达已恢复，当前外部校正仍是后续正式预热量测戳的下界。普通返切与弱预算返切
在实际配对时都排除等待期间被更晚外部量测越过的云。戳相等的外部更新允许形成复核观察；配对完成后才到达的
外部更新遵守既有的在途校正提交限制。

`odom_parent_alias` 与地图或车体帧冲突时，使用既有 ROS 参数值异常和 `EX_CONFIG` 路径。冲突由固定启动
配置决定，重复启动无法改变它，适用 D97 的配置退出分类。

## D101 在预热补地图约束，在弱段保留更多新鲜量测

同一官版 225° 录制，粗图压缩了当前可见表面的几何支持，较细体素能恢复预热资格。
预热允许用同张先验图的局部细化重新评估同一份裁切后观测。以同戳预测中的扫描足迹和对应距离
确定靶点范围，缓存局部靶图并限制候选工作量，超限沿用主地图。保持一张云一票，
包括点面约束和运动连续性在内的资格来自原判据。真实可见表面缺少方向支撑时仍会拒绝。

约 10 Hz 输入与常规墙钟调度形成错相位时，最新单槽会覆盖能补足同方向空间证据的
已配对量测。预热和已在跟踪的弱几何段允许按显式上限提早消费一个新鲜配对。
两档调度都按实际消费的单调时刻限制下一次派发，不积攒额度，不增加缓存。
硬断段、耗尽边界、外部来源返切和重复戳继续遵守 D96–D100。

粗图的临界段一度消费了全部云仍出现弱预算耗尽。差异从更早的强弱交替处切回常规率后积累，
后续配准初值和可观方向随之变化。弱段退出加密时按量测戳短时保留加密，覆盖相邻强弱交替。
跟踪阶段试用细图时实测未能在临界帧同时取得平面支撑和两种分辨率结果的一致性，细图用于预热。

## D102 用同戳几何运动交叉检查里程计外推

方向可观且已满足配准质量的帧本身可以校正位姿。连续这些配准却在同一方向上与里程计
运动相反时，历史成功的校正不应继续为该方向的未来里程计运动背书。比较两种运动时，
复用上次实际提交的校正、严格配对的里程计及当前合格配准，统一到同一固定里程计坐标系。

单帧分歧可能来自测量波动。若同轴继续外推，先让状态与方向不确定性反映风险，
并保留一次正常量测后继续工作的能力。两帧独立、同方向、超过测量噪声的分歧限制所涉方向的外推。
超过既有噪声容差后保持失效，直至边界之后的连续独立几何支持该方向，避免短时一条校正使状态
或 TF 反复开关。硬故障与来源、时钟和重定位代际继续沿用 D96–D101 的规则。

严格窄视场的相邻云只在实际看到互补方向时增加证据。用窗内量测检验时，融合仍缺完整平面支撑。
粗主图跟踪阶段试验的局部细图也未提供可连续采用的平面约束。保留预热细图与原跟踪质量边界。
预热分阶段计时与现有支持判定共用原数据流。低质量候选的方向谱仍供保护使用，供跨帧复核的
空间支持统计只在候选具备参与复核资格时计算。

## D103 将人工种子缺少同戳里程计纳入启动等待

里程计首帧晚于请求、后续点云和里程计各自正常时，后续成对量测无法补足请求所缺的左侧样本。
只显示等待原因会让状态无限停在预热阶段。将这项前提纳入已有启动等待，从服务接纳时开始计时，
避免定时器相位改变截止点。保留原有迟到配对和新请求替代旧请求的能力，不以单侧量测替代配对。

## D104 用连续充分约束的位移增量辨别持续漂移

弱向投影后的外推和首次方向冲突都可能发生在里程计已连续偏离前几次配准之后。仅凭一次校正与
后续反向位移限推，会把正常高速运动和孤立配准偏差混为一谈。沿用 D96 速度趋势的分段尺度，
以原始配准位置计算位移，避免把滤波或投影自身的滞后算成运动。相邻区间共享的量测位置误差
在两段差分中符号相反，不把同一段路程重复累计。方向一致性、外推失效和恢复沿用 D102。
较粗表面的一次回放中，两次配准变化虽同向且超过里程计容差，却未超出点面噪声的量级，
造成正常驶入被截断。按两个端点的点面残差尺度合成噪声下限，并仅使用待限制轴上的证据，
避免把横向分量也记作该轴支持。这是工程筛选，不代表位姿协方差或独立高斯误差模型。
多次同向配准偏差仍可能误报，尚未收到足够观测时也无法由这项检查保证精度。

## D105 用配准与里程计持续分歧表达外推不确定性

等待新的配准时，上一帧质量只能说明当时的匹配，不能说明里程计随后仍与地图一致。
单次错误校正可影响相邻两段的位置差分；要求下一段也同向，并采用各段共同支持的速率，
避免用一次突变决定整段风险。以真实量测间隔估算误差，避免因回调延迟或暂停时钟重复降权。
没有充分证据区分里程计漂移与持续同向的配准偏差，因此保留 D104 放行与恢复规则。

沿用 D43 对角接口，只表达地图两轴各自增加的方差，舍弃相关项。平面均方根之比在没有
额外风险时为一，并随附加量平滑下降。该工程估计未经实车标定，不能保证误差上界。
已有降级分支仍按原有不确定性发布，避免同一分歧重复计入。

## D106 把主图体素选择留在现场配置

RMUL 回绕输入的同包对照表明，较细主图可以减小驶入和停车时的配准偏差。
地图点数增加，法向邻域也随体素改变，因此不能只按平均残差选分辨率。
同一场地的窄覆盖输入仍可能缺少方向约束，个别静置窗口的误差尾部还会变大。
位置误差、方向支撑、加载和更新成本须在同一地图、传感器、时基下比较。

保留各车型默认值和降级保护。现场可按 README 的 RMUL 宽覆盖输入说明单独试调主图，
无需增加启动开关。点云等候包围样本按单调时钟计时，慢速仿真中可能先因配对超时
而没有配准输入。以相同录包恢复仓内时限时，原主图与较细主图都在配准前超时。
此时更细的主图无法恢复配对，不能据此调整配准接纳标准。


## D107 Issue 31 合并前证据与范围

基线为 dev ab0777a，分支 fix/issue-31-pose-validity 的已提交版本为 62b559e。
258246a 是合并 dev 与 PR 30 的本地合成基线，历史标题标注 do not push，
已存在于远端分支。PR 30 合入后应按最新 dev 复核差异。
下列 D103 至 D106 及 C2 边界测试仍在工作树，须与本节及门禁修复一并复核。
[Issue 31](https://github.com/ZQU-Foray/diesel_localization/issues/31) 记录地图精度、
特定朝向失稳与健康接纳问题。[PR 30](https://github.com/ZQU-Foray/diesel_localization/pull/30)
处理父帧拒绝及预热诊断。其提交已在本分支历史中。

### 证据与边界

- 地图选型对应 B1 至 B5。三个朝向各 5 份，共 15 份独立回绕录包，
  每份以 5 倍回放比较主图 .25/.15/.10 m，共 45 场。
  5 倍回放采用哨兵、360°、时限 2/2.5/5 s，源点体素 .10 m。按状态戳划分运动、
  停车过渡和稳态，统计重复发布的状态消息。运动有效数依次为
  3340/3340、3341/3341、3367/3367，合池运动 XY P95 为 11.25/5.35/5.89 cm，
  稳态 P95 为 7.98/3.95/1.69 cm。配准运动 P95 为 15.87/12.05/10.57 ms。
  各档调度可改变消息分母。主图点数为 2072/6460/14669。
  正常回绕不能代表窄视场或全部车型，保留各角色默认 .25 m。
- D104 对照包含官版异常驶入与正常路线。正常路线 .25 m 的三份早期误拒用于复核
  点面噪声下限。最终交付构建选三包各测 .10/.15/.25 三档，共 9 场，
  合计 2037/2037 运动状态有效。
  官版仍会硬失锁，不能保证任意初值恢复。弱几何和持续同向偏差仍可能误拒。
- A1 至 A6 对应 D105 的输出不确定性。47 组同包对照，每组 before/trial 各一次。
  官版 .10 m 的 5 倍回放中，可辨降权 10/53 个有效 OK，最大约 .2545。
  分数和协方差只表达工程估计，未经实车标定。真值仅用于离线评价。
- C1 至 C5 对应配对时基和重定位隔离。正常回绕 1 倍 3536/3536、
  5 倍 705/705 有效，XY P95 为 3.83/4.46 cm。该 C1 回放使用
  odom/lidar/lost 时限 2/2.5/5 s，非仓内默认值。状态 age_sec 是距可信配准的时间，
  位置量测年龄须按 pose_ns 单独计算。5 倍的 698 个匹配样本位置年龄 P95 为
  99.89 ms。配对等待使用单调时钟。C2 冻结 ROS 时钟，以 120/260 ms 等待跨越
  .2 s 阈值，三次独立节点测试通过。硬失锁后 3/3 次由外部真值种子显式恢复，
  首秒 XY P95 为 2.988/3.510/3.220 cm。持续坏输入时不恢复 TF，旧云不产生新代 TF。
- 慢仿真录制的墙钟与 ROS 时间不同。默认 .5/.2/1 s 下，慢速回放可能在配对前超时，
  细化地图不能补足配对。回放与合成节点测试无法证明真实传感器、导航闭环或实车精度。
  尚需实车、高速转弯、各角色地图及上下游消费验证。

### 门禁隔离

门禁自检保留原有五项基线和缺陷注入检查。原来的强杀后锚点恢复测试改为
检验隔离副本在中断后重新创建时不覆盖脏文件。副本按 `git ls-files --stage`
的路径与模式读取当前工作树字节，不以 HEAD 内容替代。未跟踪文件不进入门禁，
拟交付新文件须在独立索引登记后复核。符号链接、子模块和路径穿透均拒绝。
旧锚点不参与恢复。写入要求副本路径与随机凭据匹配，直接导入或缺少凭据的
子进程不能改写探针。测试用与旧算法相同的路径哈希构造锚点，并模拟进程中断。
Windows junction 检查取决于系统是否允许创建连接点。
pytest 和直接执行均在副本中读取参数默认值。源清单可使用显式 GIT_INDEX_FILE，
该变量不传入副本。Windows linked worktree 的 gitdir 可能含 Windows 绝对路径，
WSL Git 无法直接打开时须使用 Linux 可读的独立 Git 索引副本复核。

### 仓内复核

在 ROS 2 Humble 环境中使用独立构建目录，运行下列命令。录包指标需另行取得有授权的
原始录包、地图及对应分析脚本，仓内单测不重放这些数据。

```bash
git diff --check
python3 scripts/ci/check_style.py
python3 scripts/ci/check_params.py
python3 scripts/ci/check_contracts.py
python3 scripts/ci/check_tree_doc.py
python3 scripts/ci/check_test_config.py
python3 -B scripts/ci/test_guards.py
python3 -B -m pytest -p no:cacheprovider scripts/ci/test_guards.py
colcon build --build-base /tmp/issue31-build --install-base /tmp/issue31-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-Werror -DBUILD_TESTING=ON
source /tmp/issue31-install/local_setup.bash
colcon test --build-base /tmp/issue31-build --install-base /tmp/issue31-install --return-code-on-test-failure
colcon test-result --test-result-base /tmp/issue31-build --verbose
```
