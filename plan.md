# 开发计划

## 任务列表

- [x] **M0 骨架与文档**：package 目录/CMake/package.xml、CI 接入、README/tree/decision 对齐
  （M0 时 6 个包；仿真与离线工具包已于 2026-10-27 移除，现 5 个，见 `decision.md` D16）
- [x] **M1 里程计与地图管线**：point_lio 话题接入、`build_map`/`validate_map`、manifest 格式冻结
- [x] **M2 核心与配准**：健康状态机、位姿源仲裁、manifest 校验、GICP（PCL 后端 + ICP 兜底）、残差点
  （PCL GICP 已于 2026-10-30 实装并成为默认后端，`-DDIESEL_WITH_PCL=OFF` 退回内置 ICP；见 `decision.md` D21）
- [x] **M3 ROS 层**：LocalizationState/MapMeta/DynamicObstacle/Relocalize 消息、主节点、map_server、TF/QoS
- [x] **M4 动态物体与重定位**：残差聚类发布、Relocalize 服务与状态机联动、允许动态区域
- [ ] **M5 HIL 验证**：录包回放、ATE/RPE、DEGRADED/LOST 时序验证
  - ~~**M5a 离车仿真闭环**~~：已删除（2026-10-27，见 `decision.md` D16）——合成点云回放、
    真值里程计注入、ATE/RPE 评估脚本与 CI `sim-smoke` 整体移出本仓
  - [x] **M5b Gazebo 联调**：由下游仿真仓 `diesel_simulation` 承接并已取证（其需求 A2 就是本仓的
    仿真验收口径：10 s 内状态 `OK`、位置误差 < 0.30 m、朝向误差 < 5°）——场景与话题映射在
    **本仓之外**完成，本仓只提供可订阅的定位节点（`decision.md` D16）
  - [ ] **M5c 实车 bag 验证**：现场录包后复算阈值并写回 config
- [ ] **M6 调参与交付**：2027 场地地图、阈值标定、运维文档、兵种 launch 验收（3v3：步兵/哨兵）
- [x] **M7 布局与命名规范化**：包迁入 `src/`（仓根即 colcon 空间根，现 5 个包）、
  `diesel_localization_place` → `diesel_localization_relocalization`、CI `dir-layout` 作业、
  文档与配置同步（见 `decision.md` D12）
  - [x] **M7a CI 首次真实运行修复**：补仓根 `requirements.txt`（test-python 缺 PyYAML）、
    清 ruff / clang-format 违规、脚本记录 100755、`pyproject.toml` 固定 Python 3.10
    （见 `decision.md` D13）；`requirements.txt` 与 `test-python` 已于 2026-10-27 删除（D16）
- [x] **M7b 审计报告修复**（报告为一次性分析，本地留存、不入库；口径见 `decision.md` D14）
  - [x] **P0 A1** 可执行文件装到 `lib/<pkg>`，`ros2 run` / `launch` 恢复（`3538e2a`）
  - [x] **P0 A2** 健康状态对时间戳小幅反序容错，去掉 `age_seconds = +inf` 的永久 LOST（`25b622c`）
  - [x] **P0 A3** 仿真射线投射改用传感器系点云，合成点云随位姿变化（`99da264`）
  - [x] **P1 B1** 点云断流显式降级：`lidar_timeout_sec` + `publish_state()` 兜底（`42c13c9`）
  - [x] **P1 B2** `LocalizationState.pose_valid`：`LOST` / `INITIALIZING` 显式 `false`，
    README 写入「必须检查」履约约定（`decision.md` D14）
  - [x] **P1 B3** README 参数表按实现回写（原 `check_param_consistency.py` 随工具包删除，D16；
    该约束已由 CI `param-contract` 作业以零依赖方式恢复，D18），
    `tree.md` 修正节点 main 文件名（`decision.md` D15）
  - [ ] **P2 C1/C2/C3** converged 判据、首帧/重定位对应距离、launch 级集成测试
    （2026-11-16 复核：C1 已由 M10 的 L11 收敛判据拆米/弧度落地（`decision.md` D45）；
    C2 的量测时刻与首帧口径由 L9（D40）、L6（D42）覆盖；**「launch 级集成测试」仍缺**，
    本条按这一项挂账）
- [x] **M8 文档与接口漂移门禁**：仓级 `scripts/ci/` 四个零依赖脚本（`check_style` /
  `check_contracts` / `check_params` / `check_tree_doc`）、`contracts.sha256` 接口快照、
  CI 四个作业（`file-hygiene` / `doc-sync` / `param-contract` / `contract-lock`），
  `tree.md` 双向一致（见 `decision.md` D18）
- [ ] **M9 小 FOV 可观测性定位 · EKF 融合 · 性能**（`decision.md` D23/D24/D25）——余 i8 未交付
  - [x] **i1 需求入档**：README「定位方案」补齐「位姿滤波」「可观测性与裁切」两节；
    `decision.md` 新增 D23（可观测性与方向约束）、D24（融合层 EKF）、D25（性能与可选后端）
  - [x] **i2 可观测性基础设施**：点面残差 6×6 信息矩阵、特征分解、不可观方向标签化、
    target 法向与点云索引随地图生命周期缓存
  - [x] **i3 FOV 裁切与方向约束**：`crop_by_fov`、修正量投影到可观子空间、健康契约增加
    「输入点数不足」「可观性不足」两条显式降级判据
  - [x] **i4 FOV 极限扫描实验**：静止条件下扫 360/180/120/90/60/45/30 度共九组，
    全部 `100% OK`、误差 0.04–0.12 m（A2 判据 0.30 m）；方向约束只在 60° 及以下有收益
    （0.118 → 0.066），120° 反而劣化。结论见 `decision.md` D26
  - [x] **i5 EKF 融合层**：常值预测、按可观性逐方向放大量测噪声、重定位硬切与重置、
    `filter_enabled: false` 时与改造前逐字节等价的直通路径
    （实装于 PR #8 `feat/fov-observability-ekf`，2026-11-16 复核补齐勾选）：
    `pose_ekf.hpp` + `pose_ekf.cpp` 落地误差状态 6 维 EKF，节点接线为
    `localization_node.cpp:89`（`filter_enabled` 声明）、`:94`（构造）、
    `:444`（里程计回调每帧 `predict`，协方差随外推时间长大）、
    `:693-697`（配准后 `update`，`enabled()==false` 时位姿直通）、
    `:904`（`Relocalize` 硬切走 `reset`）；不可观方向权重 1 % 硬上限见
    `decision.md` D46，量测噪声默认值取 D22 实测；`test_pose_ekf` 11 条用例覆盖直通、
    权重上限、协方差收敛、非有限值入口（D47）。
  - [x] **i6 性能零依赖优化**：逆矩阵缓存、`PointCloudIndex` 与 target 法向复用、
    `setInputTarget` 跨帧复用可行性验证；逐项独立提交并给分段耗时表
  - [x] **i7 可选 small_gicp 后端评估**：`DIESEL_WITH_SMALL_GICP`（默认 OFF），
    实测提速 < 15% 则不引入
  - [ ] **i8 GUI 审查产物**：补 `odom → base_footprint` 后尝试 RViz；不可用则交付
    monitor 四联图 + 自包含 HTML 报告
- [x] **M10 审计整改 L1–L18**（`audit/tasks/02-diesel_localization.md`，原则见 `decision.md` D28）
  2026-11-03 全部 20 条落地：22 个提交在 `fix/audit-localization-02`（PR #7，base 为审计基线
  `feat/fov-observability-ekf`），每条都留了「父提交红 / 修复后绿」回执；容器内
  `DIESEL_WITH_PCL=ON` 145 tests、`OFF` 138 tests 均 0 failures，四道门禁全绿
  （当时的容器口径；宿主实测口径后来变为 ON 143 / OFF 136，见「当前 Agent State」）。
  - [x] **测试基建**：节点实现进库、可注入配准后端、`Diagnostics` 计数
    （`decision.md` D29）
  - [x] **P0 L1 执行器与回调组**：`MultiThreadedExecutor` + 独立回调组、聚类索引随地图建一次、
    odom 超时拆成「没收到」与「处理不及」两种 reason（`decision.md` D30/D35；
    回执：注入 200 ms 后端 6 s，父提交停在 `no valid registration`、积压 201.4 ms、
    状态 27.5 Hz；现为 `LOST=0`、积压 11.8 ms、状态 50.0 Hz）
  - [x] **P1 L2/L3/L4/L5/L9/L10**：地图失败转 LOST 且 TF 只放行 `OK`/`DEGRADED`、
    `child_frame_id` 校验与 TF 补转换、位姿源仲裁接线（`select_pose_source`）、
    参数声明顺序、配准量测锁内快照、PCD 加载上限与异常安全
    - [x] **L2 地图不可用即 LOST、TF 闸门收紧**（`decision.md` D36）：三种地图失败
      （manifest 缺失 / sha256 不符 / PCD 截断）在 `test_localization_node_map_errors`
      上都是 `state=LOST` + `pose_valid=false` + `tf_published=0`，订阅侧 TF 树也查不到
      `map → odom`；父提交同用例 `state=INITIALIZING`、`tf_published=20`、TF 树查得到。
    - [x] **L10 PCD 头校验与异常安全**（`decision.md` D41）：三条硬上限 + `from_chars`
      不抛异常解析 + 二进制段先量剩余字节再分配 + ascii 实际行数校验 + 加载调用点
      `try/catch`。`test_pcd_loader` 4→8 条，父提交四条全红；节点级
      `OversizedPointCountSendsNoTransform` 覆盖「20 亿点地图 → 一帧 TF 都不发」。
    - [x] **L9 配准量测时刻对齐**（`decision.md` D40）：锁内快照 `odom_to_base_at_cloud`，
      量测换算不再读配准结束时的里程计。`MapToOdomJitterUnderConstantVelocity`（1 m/s、
      200 ms 后端、8 s/20 次配准）`map → odom` 极差父提交 3.2110 m、本提交 0.0000 m。
    - [x] **L5 参数声明顺序**（`decision.md` D39）：`min_source_points` /
      `max_unobservable_dofs` 的 declare 移到 `HealthMonitor` 构造之前。集成用例
      `MinSourcePointsParameterTakesEffect`：250 点进 `OK`、降到 30 点落
      `DEGRADED / insufficient source points`；父提交同用例停在 `OK`（参数完全无效）。
    - [x] **L4 位姿源仲裁接线**（`decision.md` D38）：`select_pose_source()` 每拍重算，
      `auto` 只在雷达断流时接受外部位姿；外部位姿不再伪造 `inlier_ratio=1.0`（改由
      `has_registration_quality=false` 走「只判新鲜度」路径）。三条集成用例在父提交上
      全红（`source=2, x=5.000` / `state=DEGRADED` 未接管 / 恢复后仍 `source=2`），
      现为 `source=1 x=0.000` / `source=2 x=5.000 state=OK` / `source=1`。
    - [x] **L3 里程计子帧与外参换算**（`decision.md` D37）：`Odometry.pose` 按
      `odom → child_frame_id` 解释，`child != base` 时用 TF 补 `T(base←child)` 并取逆乘进去。
      `test_localization_node` 两条用例：0.11 m 外参 → state x=0.890（父提交 1.000）；
      查不到 TF → 收到 78 帧、处理 0 帧、`tf_published=0`（父提交全部照收并发 TF）。
  - [x] **P2 L6/L7/L8/L11/L12/L13/L14/L15/L16 + 附带(a)(b)**：点云消费与 TF 时间戳、
    协方差真实填充、odom QoS 对齐 `sensor_data`、ICP 弧度阈值、EKF 增益饱和与
    Joseph 形式、GICP 缓存指纹、可观性掩码统一到 `map → odom`、新鲜度判定统一时钟域、
    删除死声明
    - [x] **L6 点云消费与 TF 时间戳**（`decision.md` D42）：`has_cloud_` 与消费戳在放锁
      之前确定，`/tf` 的 `map → odom` 用被消费点云的时刻。`TransformIsStampedWithTheConsumedCloudTime`
      父提交 TF 戳与最近点云戳最大偏差 50.150 ms、本提交 0.000 ms；
      `CloudArrivingDuringAlignmentIsNotDropped` 父提交 600 ms 内只配到老帧（源点数 `{10}`），
      本提交配到了配准期间到达的 77 点帧。
    - [x] **L7 协方差真实填充**（`decision.md` D43）：`PoseUncertainty` + `pose_covariance()`
      取代 `covariance.fill(0.0)`，按残差 / 内点率填对角、不可观方向乘
      `filter_unobservable_noise_scale²`、无配准质量时写 1e3。节点级读数父提交
      `INITIALIZING cov[x]=0.000 / OK cov[x]=0.000000 / 外部位姿 cov[x]=0.000`，
      本提交 `1000.000 / 0.000100 / 1000.000`；`StateMessageCarriesTheCovariance`
      在父提交行为下报 `covariance[0] evaluates to 0`。
    - [x] **L8 里程计 QoS 对齐 `sensor_data`**（`decision.md` D44）：订阅从 `QoS(50)`
      reliable 改成 `SensorDataQoS()`，启动打一行实际 QoS。`BestEffortOdometryUpstreamIsReceived`
      父提交 `odom_received=0`（DDS 报 `RELIABILITY_QOS_POLICY` 不兼容）、本提交 146 帧全收；
      13 条既有用例仍用 reliable 发布并通过，证明兼容方向没写反。
    - [x] **L11 ICP 收敛判据拆米/弧度**（`decision.md` D45）：`AlignOptions` 增
      `transformation_epsilon_rad`（默认 1e-3 rad），与 `transformation_epsilon_m`（1e-4 m）
      分别比较；预算耗尽时把迭代次数与两项增量写进 `error`。`test_icp`
      `MeterThresholdDoesNotSetRotationTolerance` 父提交 `iterations=1`、残余角度 0.1838 rad
      就宣布收敛（本提交 10 次迭代、0.0000 rad）；`ExhaustedBudgetExplainsItself` 父提交
      `converged=0 error=''`（本提交给出完整阈值与增量）。注：审计说的「几乎不收敛」在合成
      点云上没有复现，实测定性为「量纲混用 + 失败无说明」，已写进 D45。
    - [x] **L12 退化抑制不再随协方差增长失效**（`decision.md` D46）：不可观方向增益加
      1 % 硬上限 `kMaxUnobservableGain`，`predict()` 给协方差对角加 `1.0 m²` / `0.25 rad²`
      上限。`UnobservableDirectionWeightStaysCapped` 父提交外推 100 s 后 1 m 量测让病态方向
      动 0.5025 m（隐含增益 0.502）、本提交 0.0100 m（0.010）；`CovarianceStopsGrowing`
      父提交 `cov[x]=250.0025 cov[rx]=40.0001`、本提交 `1.0000 / 0.2500`。
    - [x] **L13 EKF 入口挡非有限值、Joseph + 对称化**（`decision.md` D47）：`reset/predict/update`
      全判 `is_finite()`，非有限量测丢弃（不 reset、不透传）；协方差改 Joseph 形式并
      `(P+Pᵀ)/2`。父提交 `估计 x=nan`、`协方差有限=0`、`估计 x=9.0000 y=inf` 三条红；
      `CovarianceStaysSymmetricAndPositive` 两侧都通过，作为回归守卫保留。
    - [x] **L14 GICP 缓存键与参数下发**（`decision.md` D48）：target 缓存改成「地址 + 点数 +
      16 点内容指纹」，PCL 参数每帧下发并新增 `set_options()`，`nr_iterations_` 收进
      `GicpWithIterationCount`。`TargetCacheInvalidatesWhenContentChanges` 父提交
      `converged=0 iterations=0 inlier=1.000 error='GICP 未收敛（iterations=0）'`
      （对着旧靶标优化），本提交 `converged=1 iterations=1 inlier=1.000 x=0.050`。
    - [x] **L15 可观性力臂改用被修正位姿的原点**（`decision.md` D49）：`analyze_observability()`
      增可选 `lever_origin`（默认仍是 `transform.translation()`），节点传 `map_to_odom_` 原点。
      回执：机器人距里程计原点 40 m 的「地面 + 单墙」场景，父提交语义 `unobs=5 cond=5.04e+06`、
      判断翻转 0/6；本提交 `unobs=1 cond=616`、翻转 4/6。另加「不传 `lever_origin` 与父提交
      逐位相同」的默认值守卫（`RotationLeverDefaultsToTheBodyPose`）。
    - [x] **L16 算法路径不再独占执行器**（`decision.md` D50）：`MultiThreadedExecutor`（线程数
      `clamp(hw, 2, 4)`）+ 六个互斥回调组（odom / cloud / align / obstacle / publish / service），
      配准与聚类各占一组。回执（150 ms 忙等配准 @ 5 Hz，2 s 窗口）：多线程 `LOST=0 state_hz=50.0
      max_odom_lag_ms=1.3 align_runs=19`；对照组（同一负载放单线程执行器）`state_hz=15.0`——
      对照组已写进同一条用例，作为「负载足以证明执行器起作用」的证据。
    - [x] **附带 (a) 聚类新鲜度改用节点时钟的收到时刻**（`decision.md` D51）：`on_obstacle_timer()`
      不再用 `now - header.stamp` 判新鲜度，闸门也从 `has_cloud_` 改为「收到过点云」。
      回执：传感器时钟偏移 −10 s 时，父提交 2000 ms 内障碍帧数 `0`，本提交 `95`，且发布戳与
      点云戳偏差 `0 ms`。
    - [x] **附带 (b) 删掉死声明 `update_health()`**（`decision.md` D52）：全仓 1 处声明、0 处定义、
      0 处调用；删除后构建与 142 条测试不变（死声明没有可执行的「改前坏」证据，回执即调用图）。
  - [x] **P3 L17/L18**：未匹配残差系数与 ascii 丢点计数（魔法数字注释 + 可观测）
    - [x] **L17 未匹配点的残差占位变成具名常量**（`decision.md` D53）：提
      `kUnmatchedResidualMultiple = 4.0` 到公开头文件并写明「为什么是 4、为什么不能是 0/inf」。
      回执：父提交该表达式是裸字面量（`4.0 * config_.residual_threshold_m`，无来源注释）、
      头文件里没有这个常量；本提交新增用例 `UnmatchedPointsReportTheDocumentedResidual`
      把值钉成契约（无邻格簇 `1.200 m`、有邻格簇 `0.545 m`）。
    - [x] **L18 ascii PCD 坏行不再静默丢点**（`decision.md` D54）：新增
      `PcdLoadResult::skipped_lines`、`PriorMapLoadResult::skipped_pcd_lines`、
      `LocalizationNode::Diagnostics::skipped_pcd_lines`，两个节点在装载期 WARN。
      回执：父提交（把计数逻辑退回）`L18 回执(NaN 行): ok=1 装载=2 点 跳过=0 行`、
      `L18 回执(字段数不足): ok=1 装载=2 点 跳过=0 行`、节点级
      `state=1 tf_published=6 跳过行数=0` 且日志无 WARN，三条全 FAILED；本提交三条回执
      `跳过=1 行`、节点 `跳过行数=1` 且装载期打印
      `[WARN] 先验地图有 1 行被跳过（字段数不足或 x/y/z 非有限），装载点数 3`。
  - [x] **验收清单入口**：新增 `scripts/ci/test_ros_results.py`，把 `colcon test` 写下的
    gtest XML 汇总成覆盖清单，并按名字断言 20 条发现的验收用例都在（L14 两条只在
    `DIESEL_WITH_PCL=ON` 时要求）。回执：`python3 -m pytest scripts/ci/test_ros_results.py -q -s`
    在 PCL ON 构建上 `结果文件: 18 个，用例 123 个，failures=0 errors=0` + `3 passed`；在
    `DIESEL_RESULTS_ROOT=/ws/build-nopcl` 上 `17 个 / 117 个` + `2 passed, 1 skipped`（`decision.md` D55）。
    （2026-11-16 宿主复测：ON 构建 `18 个 / 125 个` + `3 passed`，用例数随 M11 之后新增的
    节点级用例增长；OFF 构建口径不变。）

- [x] **M11 联调缺陷整改 L1–L8**（2026-11-11 仿真联调复盘；设计与取舍见 `decision.md` D56–D60）
  结论先说：A2 失败与 `ready=FAIL` 的根因都**不在配准算法**，在**帧契约与状态机表达**——
  仿真链里没有 `body` 帧，定位节点一帧点云都吃不到；节点又把「吃不到帧」表达成永不结束的
  `INITIALIZING`。补上帧之后 A2 仍掉锁，那是另一条独立成因（点数漏斗塌缩，见 i6）。
  顺序：i1 解 `ready` → i2/i3 健康契约 → i4/i5 判据与口径可见性 → i6 精度 → i7 验收可读性 → i8 收口。
  **进度（2026-11-11，宿主直接部署 ROS 2 humble，两个 colcon 空间 `diesel_ws` +
  `diesel_simulation`）**：i1–i8 全部落地并提交（仿真仓 `fix/m11-body-tf`，本仓
  `fix/m11-health-contract`）；下列回执取自**已提交**的二进制。PR：本仓 #9（文档 → `dev`）、
  #10（实现 → `dev`，堆叠在 #9 之上以便工作流触发，先合 #9 则 #10 只剩代码差异）；
  仿真仓 #6（→ `dev`）。三份 PR 的 CI 全绿（本仓 10 项：含 build-ros2 / build-nopcl 的
  `colcon test`；仿真仓 8 项），`MERGEABLE`，等评审。
  **收口（2026-11-12）**：本仓 #9、#10 与仿真仓 #6 全部 **MERGED**；`dev` @ `1d0e20c` 的
  最近一次 push CI（run 43240311471）成功。
  回执五（终验，ROS_DOMAIN_ID=66，判据修正后的最终代码）：`ready=PASS ready_delay_s=0.93
  lidar_s=0.13 localization_s=0.93 bt_navigator=active controller_server=active
  last_state=OK state_reason="warmup complete"`；`a2 samples=8336 max_xy_err=0.039
  max_yaw=0.154 lost=0 verdict=PASS`；漏斗 `raw=18818 crop=18818 voxel=3197
  align_source=1697 align_target=4137`；`tf unavailable` 0 条、LOST 0 条（正向链路无
  误报）。
  回执一（整链就绪，`navigation_sim.launch.py headless:=true`）：
  `ready=PASS ready_delay_s=21.09 lidar_s=0.71 localization_s=1.05 bt_navigator=active
  controller_server=active last_state=OK state_reason="warmup complete"`；`tf2_echo
  base_footprint body` → `Translation: [0.000, 0.000, 0.000]`、四元数 `(0,0,0,1)`。
  回执二（`profile_enabled:=true`）：`点数漏斗: raw=18491 crop=18491 voxel=3141
  align_source=1695 align_target=4137`，全程无「配准无有效对应」，退化从 5/6
  （condition≈1.0e10）降到 2/6（condition≈3.3e3）。
  回执三（A2）：`samples=14394 first_ok_delay=0.00 max_xy_err=0.035 max_yaw=0.139
  last_state=OK lost=0 verdict=PASS`——对照整改前 `samples=4161 max_xy_err=0.076
  lost=5571 verdict=FAIL`。
  回执四：`colcon test --packages-select diesel_localization_core` → 5/5 通过，
  `test_health.xml` 的 `HealthMonitor` 12 例（含 i3 新增两例）全绿。
  - [x] **i1 L1/L2 仿真 `body` 帧契约**（跨仓：`diesel_simulation`）：`point_lio` 硬编码
    `body`（`laserMapping.cpp:228` 点云帧、`:270` 里程计子帧），而
    `localization_sim.launch.py` 只发了 `base_footprint→front_mid360`。修法：launch 增一条
    `base_footprint→body` 恒等静态 TF（**父 = `base_footprint`，方向不可反**，D56）。
    已验证的一条：`point_lio` 自己也广播 TF（`laserMapping.cpp:280-292`，受 `publish.tf_send_en`
    控制、默认 `true`），但发的是 `camera_init → aft_mapped`，**不是 `body`**——`body` 只作为
    odom 的 `child_frame_id`（`:270`）与点云 header（`:228`）出现，TF 树里根本没有它。所以补
    这一条不会给任何 frame 造出第二个父；`camera_init → aft_mapped` 是一对孤立的两节点树，
    没有订阅者跨树查询就无害。实车链**不是**「本来就有」：`point_lio` 从不发布 `body` 的 TF，
    实车同样缺这条父级（只是还没人在实车上跑过定位），谁补要在实车 launch 里落实。
    断言：仿真仓加静态用例「launch 里存在 `base_footprint→body`」；验收：`accept.py ready`
    由 `FAIL` 转 `PASS`（手工补帧实测 `ready_delay_s=1.51`）。
  - [x] **i2 L3 TF 缺失要进状态机、要带 reason**（本仓）：`lookup_base_from()`
    （`localization_node.cpp:302-322`）失败只 `WARN_THROTTLE` 后 `return`，两个回调都在
    「设 `has_cloud_`/`has_odom_` 之前」早退（`:354-360`、`:400-411`）；而 `publish_state()`
    （`:670-741`）四支成因全部要求「至少收到过里程计或点云」，于是一条都不命中，状态冻在
    `INITIALIZING`。修法：节点侧留一条 TF 失败记录（`child` / tf2 原文 / 时刻 / 次数），
    `publish_state()` 增一支「TF 缺失」→ `enter_lost("tf unavailable: <base>←<child>: <detail>")`；
    其余分支在 TF 失败未消除时把同一条成因追加进 reason。`LocalizationState` **不动**：
    `reason` 是既存字段（`msg/LocalizationState.msg:35-36`），`state_name` 也不加——下游本来就
    按常量映射名字，同一事实存两份正是 `AGENTS.md` 点名要防的分叉。README 同步补两句：
    `### TF` 表里点云帧那一层由上游给（本仓只发布 `map → odom`），以及「查不到就丢帧、并按
    TF 缺失报 `LOST`」——本仓需求文档现在只有 `odom → lidar` / `base_footprint → lidar`，
    缺的正是 `body` 这一条前提。验收：节点用例改「不发 TF」
    → `state=LOST` 且 reason 含 `tf unavailable`（现基线停在 `INITIALIZING`，红 → 绿）。
    回执：仿真仓 `body_tf:=false` 故障注入后 `state: 3`、
    `reason: 'tf unavailable: base_footprint<-body: "body" passed to lookupTransform argument
    source_frame does not exist.'`，`accept.py ready` → `last_state=LOST
    state_reason="tf unavailable: ..."`；对照整改前同一注入下 `last_state=INITIALIZING`。
    实现细节修正一处：判据只看「此刻 TF 是否通」，不看 `has_odom_`——里程计照常到时按
    激光断流报会把排查方向指错（D60）。
  - [x] **i3 L4 启动期 `LOST` 可自恢复**（本仓）：`health.cpp:172-176` 一进 `LOST` 就不再
    看样本，`reset()` 是唯一出口；而启动期 TF 晚到几秒就够判 `LOST`（`:241-245`），帧全到位后
    也回不来（实测 `last_state=LOST` 直到超时）。修法：区分「从未成功过」与「成功过又丢」——
    前者按 `warmup_frames` 连续好帧自恢复（reason 写明是启动期恢复），后者保持粘滞、只能走
    `Relocalize`（D57）。验收：`test_health` 增两条（启动期 `LOST` → 3 好帧 → `OK`；
    `OK` 过之后 `LOST` → 3 好帧 → 仍 `LOST`）。
  - [x] **i4 L5 退化判据必须真判**（本仓）：`max_unobservable_dofs` 默认 6 = `kDofCount`
    （`observability.hpp:30`），`health.cpp:189-190` 的比较恒真，`sentry.yaml:42` 又显式写 6，
    于是「6/6 全不可观」也算 `observable_ok`；实测 5/6 不可观、condition 1e10 仍报 `OK`，
    位姿靠方向冻结继续输出。修法：`sentry.yaml` → `max_unobservable_dofs: 3`、
    `min_source_points: 100`（64–70 点的帧不许静默进配准）；步兵/重装两份配置保留 6 但注明
    「方向约束未启用」；节点启动打一行有效判据；`check_params.py` 增语义断言
    「`observability_ratio_threshold > 0` ⇒ `max_unobservable_dofs < 6`」，防下一份配置再把它
    关掉（D58）。**默认值不动**（仍 6 = 不启用），参数表与 `param-contract` 的数值不受影响。
  - [x] **i5 L6 两套超时口径要能分辨**（本仓 + 跨仓）：`sentry.yaml:32-34` 是 1.0/0.5/0.2，
    `localization_sim.launch.py` 覆盖成 5.0/2.0/2.5（各有实测依据）。数值不改，改**可见性**：
    节点启动打一行「lost / odom / lidar 时限 + 来源」；仿真仓把三个覆盖值提成
    `DeclareLaunchArgument`（默认仍 2.0/2.5/5.0），复现实车口径不必改代码；参数表加脚注
    说明仿真链路由 `diesel_simulation` 覆盖（D59）。
  - [x] **i6 L7 A2 掉锁的真因：先测量再改**（本仓 + 跨仓）：两条嫌疑已排除——
    **出生点不在图外**：先验图 `rmul_2027.pcd` 102433 点，`x∈[-0.30,12.30]`、`y∈[-0.30,8.30]`、
    `z∈[-0.10,0.40]`，spawn `(6.0,4.0)` 在场心，10 m 内 102433 点、3 m 内 26594 点、前向 30°
    楔形内 10036 点；**裁切逻辑没写错**：`crop_by_fov`（`point_cloud.cpp:83-131`）就是
    「相对中心 ±半个开口角」，四条单位测试覆盖。剩下的嫌疑全在点数漏斗：`/livox/lidar`
    （gz 1875×32 全 360°）→ `ign_sim_pointcloud_tool` 按环重排（`n_scan=32`、
    `ang_res_y=1.903225806451613`、`ang_bottom=7.0`，该工具会丢 row_id 越界的回波）→
    `to_point_cloud` → `crop_by_fov` 30° → `voxel` 0.10 m。修法：`profile_enabled` 那行扩成点数漏斗
    （raw / crop 后 / voxel 后 / 配准 source、target），**不新增参数**；仿真口径把
    `fov_horizontal_deg` 覆盖成 `360.0`（gz 雷达全视场，与实车 Livox 稀疏扫描不是一回事，D59）。
    验收：`accept.py a2` 的 `source` 回到四位数、`lost=0`、`verdict=PASS`；拿到漏斗数据前
    **不动** `voxel_leaf_m`：`align_max_correspondence_m: 0.5` 约等于 2× 地图体素 0.25 m，本身合理。
  - [x] **i7 L8 验收脚本带 reason**（跨仓：`diesel_simulation`）：`accept.py:124-133` 只存
    `last_state` 名字，`:223/:275/:301` 也只打这一项，于是「为什么 LOST」得回翻定位节点日志。
    修法：`_on_state` 连 `msg.reason` 一起存，`ready`/`a2`/`a3` 输出 `state_reason`。
  - [x] **i8 验证与回执**：容器 `diesel_sim:humble-fortress` 内 `DIESEL_WITH_PCL=ON` / `OFF` 两轮
    `colcon test`（本仓现口径 145 / 138，新增用例计入）；`scripts/ci/test_ros_results.py`
    的名字清单同步登记新用例；四道门禁 + 仿真仓 `accept.py ready` / `a2` 回执贴进本条。
    回执（2026-11-11 宿主直跑，取代容器口径）：`colcon test --base-paths src/diesel_localization`
    → ON 143 例、`--build-base build-nopcl -DDIESEL_WITH_PCL=OFF` → OFF 119 例（含新增用例）。
    两轮都只剩 `test_localization_node` 的两条实时性断言（`max_odom_lag_sec < 0.05`）在宿主
    负载 ~12 时超线（60 ms / 83 ms）；**基线对照**：`git stash` 后同一份 dev 代码在同一负载下
    同样失败这 2 例，单独运行（负载回落）则两条全绿（35.2 ms / 40.7 ms）⇒ 属宿主机负载敏感的
    既有用例，不是本轮改动引入，容器 CI 口径不受影响。`test_ros_results.py` 已登记 i3 的三例。
    四道门禁：`check_style` / `check_tree_doc`（104 文件、24 目录）/ `check_params`
    （2 节点、43 参数、3 份配置）/ `check_contracts`（5 个接口文件）全 exit 0。
    **口径收口（2026-11-16 宿主复测，`dev` @ `1d0e20c` 全量重跑）**：`colcon build` 5 包
    2 min 2 s exit 0；`colcon test` **ON 143 条目 / OFF 136 条目，两轮均 0 failures 0 errors**，
    gtest 侧 18 个文件 125 例（core 39 / map 47 / ros 36 / relocalization 3）；上文 11-11 那次
    「OFF 119」与本次差 17 条，差在包选择与 `test_localization_node` 系列是否纳入，**以本条
    143 / 136 为准**；两条实时性断言在负载回落后全绿，不再是常态失败项。四道门禁同口径复测
    全 exit 0；门禁自检 `test_guards.py` 在仓副本上 11/11 PASS。

- [x] **M12 命名迁移到 Diesel · 自身话题改相对名**（2026-11-12，PR #11 `feat/diesel-naming`；
  取舍见 `decision.md` D61）
  组织级命名决策把上位机系统定名 Diesel（`foray_docs/diesel_naming_migration.md`，
  discussion #6 投票 2:0），本仓随之改名；同一 PR 里把对外接口从绝对名改成相对名，
  为装配层的 `/diesel/<robot>` 多机命名空间让位。
  - [x] **i1 仓内命名迁移**（`2486e37`）：包 `foray_localization_*` →
    `diesel_localization_{core,map,ros,relocalization,bringup}`、C++ 命名空间
    `foray::` → `diesel::`、头文件 `include/foray/...` → `include/diesel/...`、
    `.foray-layer` → `.diesel-layer`（层级内容不变，仍 L3 / 依赖 X2·L1·L2）；
    消息号与字段不动，`contracts.sha256` 随包路径同步更新。
  - [x] **i2 自身话题改相对名**（`b037dbd`）：`localization/{state,map_meta,dynamic_obstacles}`
    与 `localization/relocalize` 去掉前导斜杠，全名交给节点 namespace；根命名空间下仍解析成
    `/localization/*`，行为对既有用法零变化。上游 3 个话题仍是绝对名参数，TF 帧名不进
    namespace。`LocalizationState.msg` 注释里的话题写法同步，快照随之更新（`contract-lock` 绿）。
  - [x] **i3 CI 与门禁脚本跟改**（`2486e37`）：workflow 的路径过滤、`check_params.py`、
    `test_ros_results.py`、`test_guards.py` 里写死的 `foray_localization_*` 全部改为
    `diesel_localization_*`，否则门禁会对着不存在的包报「通过」。
  - [x] **i4 格式化回归**（`f48cbaa`）：按 CI 的 clang-format 18 与 black 重排，
    `lint-c` / `lint-python` 复绿；`dev` 上 CI run 43240311471 全绿。
  - [x] **i5 文档同步**（2026-11-16 本轮补齐）：`README.md` 包表/话题表/namespace 归属按实际
    重写，`tree.md` 的包名与目录说明更新，`decision.md` 补 D61，本条里程碑入 `plan.md`
    ——此前 PR #11 只改了代码与既有文档里的包名，**没有留下决策条目与里程碑记录**。
  - [ ] **i6 装配层注入落实**（跨仓：`diesel_robots`）：本仓 launch 不带 `namespace` 参数，
    `/diesel/<robot>` 必须由装配仓用 `PushRosNamespace` 注入；装配侧尚未验证。

- [ ] **M13 可观性投影的范围与力臂修正**（2026-11-17，分支 `fix/projection-scope-1117`；
  取舍见 `decision.md` D62）
  定位流程复核（报告 `diesel_localization_flow_review_20261117.md`）发现投影有两处与
  `README.md:81-84` 的承诺相反：投影对象含整段里程计传播（P0-0，主因）、平移分量与旋转
  雅可比的力臂口径不一致（P0-1，次因）。实链取证：同一条 5.75 m 直行，投影开着只前进
  0.55 m（advance 0.10），关掉走满——**里程计是好的，是投影把它的输出吃掉了**。
  - [x] **i1 纯函数承载投影数学**：`diesel_localization_map` 新增
    `project_registration_correction(guess, registered, report, lever_origin)`，
    投影 `registered * guess⁻¹` 后左乘回 `guess`，并在同一处做力臂换算
    `τ = t + ω × lever` / `t = τ − ω × lever`。`project_delta_to_observable()` 与
    `analyze_observability()` 语义不变。
  - [x] **i2 节点侧收敛成一次调用**：`localization_node.cpp` 的 `observability_enabled`
    分支从 19 行内联数学换成一次调用，`lever` 与 `:634` 传给 `analyze_observability()`
    的 `map_to_odom_origin` 强制同源。话题/服务/参数/消息零变更。
  - [x] **i3 补两类此前测不到的单测**：范围类（走廊 10 帧×0.25 m、配准完美）实测
    「真实前进 2.500 m；新实现 2.5000 m；父提交 0.0081 m」；力臂类（|lever|=1.80 m、
    绕 lever 转 0.1 rad）实测「不可观残留 新 0.000000 / 父提交 0.120604；离配准结果
    新 0.028 m / 父提交 0.189 m」。两条判据都**自带父提交实现作反例**，自证能拦下旧代码。
    另加「全 6 方向可观时投影是恒等变换」。原有 6 处投影调用全传纯平移（ω=0），
    正是力臂缺项能活这么久的原因。
  - [x] **i4 门禁与全量测试**：四道门禁（`check_style` / `check_tree_doc` /
    `check_contracts` / `check_params`）全 PASS，`test_guards.py` 11 passed，
    clang-format 18.1.8 `--dry-run -Werror` 干净；`colcon test` **PCL ON 146 条目 /
    OFF 139 条目**（此前 143 / 136，+3 即新增用例），两轮 0 failures 0 errors。
  - [x] **i5 仿真实链验证（真·二进制 A/B，各两轮）**：`diesel_simulation` / `rmul_2027`，
    父提交 `ef4715b` 与修复各建一份 Release install，(1,2) 起 +x 直行 5.75 m @0.5 m/s，
    **两臂阈值都仍是 0.05（投影开着）**，`LIO_DELAY=25 / POSE_DELAY=28` 相同。
    advance：父提交 **0.0958 / 0.1096** → 修复 **0.9855 / 0.9836**；
    move 段最大误差：**5.21 / 5.14 m** → **0.29 / 0.25 m**；
    move 段最大偏航：**25.2° / 31.4°** → **2.7° / 5.5°**。
    四轮 point_lio 里程计 advance 均 0.997、误差 0.025~0.033 m，真值路程 5.752~5.759 m
    ——唯一变量就是定位二进制。残留 0.2~0.3 m 与静止段首次放置偏差（0.04~0.22 m，
    复核 P1-4）同量级，不是投影造成的。
  - [x] **i6 提交 + 推送**：三个逻辑提交（`33af4d5` 代码 / `ab2f4ca` 单测 /
    `a34381d` 文档）已推到 `origin/fix/projection-scope-1117`。
  - [x] **i7 PR + CI**：**PR #13**（base `dev`，2026-11-17 开）CI **10/10 全绿**
    （run 44060220912：build-ros2 5m4s / build-nopcl 4m55s / contract-lock / dir-layout /
    doc-sync / file-hygiene / gate-selftest / lint-c / lint-python / param-contract）。
  - [x] **i8 合并**：主人评审后 **PR #13 已 MERGED**，`dev` 推进到 `7f4d81a`
    （`Merge pull request #13 from ZQU-Foray/fix/projection-scope-1117`）。
    合并前 `mergeStateStatus=BLOCKED` 的原因是 `dev` 分支保护要求 1 个 approving review
    而作者不能自批——不是技术问题。M14 的分支随后已 rebase 到该基线。

- [x] **M14 被测配置对齐生产（方法论 B1+B2）**（2026-11-17，分支 `feat/test-config-gate-1117`；
  取舍见 `decision.md` D63；堆叠在 `fix/projection-scope-1117` 之上，因为新用例需要 D62 的修复）
  复盘 git 历史得到的共性问题：86 个非 merge 提交里 29 个 fix，19 个都在改
  `localization_node.cpp`。D62 那两个米级缺陷的成因不是「没人测」，而是
  **测的那一档不是生产那一档**——`observability_ratio_threshold` 代码默认 `0.0`（投影关闭），
  只有 `sentry.yaml` 写 `0.05`，17 条节点用例全在投影关闭下跑。`param-contract` 只管三处
  声明一致，从设计上不管这件事。
  - [x] **i1 新增第五道门禁**：`scripts/ci/check_test_config.py` —— 兵种配置里写了非默认值的
    参数必须有具名测试覆盖；覆盖不了的登记进 `DEBT_LEDGER`，写明为什么测不到与何时必须补。
    台账是**双向棘轮**：新增未登记的债 → 红；已登记的债被覆盖或已失效 → 也红（只许缩）。
  - [x] **i2 接进 CI 与自检**：新增 `test-config` 作业（CI 由 10 → 11 个）；
    `test_guards.py` 加 1 基线 + 2 注入（`filter_enabled: false→true` 触发「新增债」；
    往节点测试塞一个台账参数名触发「债已失效」），**11 → 14 条，实测 14 passed**。
  - [x] **i3 补生产口径节点用例**：`ProductionObservabilityKeepsPoseAdvancing` 按 sentry 的
    `0.05 / 3` 开投影，8 s @2 m/s 走 16 m。前置条件**独立于被测节点**再算一遍
    `analyze_observability`，断言「沿运动方向的平移落在不可观子空间里」（实测可观占比 0.0000），
    防止阈值被误改回 0.0 时「因为没有投影所以完美跟随」而假绿。
  - [x] **i4 两臂反例都真跑过**（同一份测试文件，只换产品代码）：本分支 **15.9340 m** PASS；
    父提交 `ef4715b` **13.9527 m** FAIL（判据 > 15.5）。两臂 `align_runs=38`、不可观 4/6、
    点面约束 20 完全一致。速度取 2 m/s 是因为父提交按固定比例（约 13%）吃前进量，
    1 m/s 只丢 1.0 m，配准帧数掉到 15 就会蒙混过关；2 m/s 丢 2.05 m，对 0.5 m 容差 4 倍余量。
  - [x] **i5 门禁与全量测试**：五道门禁全 PASS，`test_guards.py` **14 passed**，
    clang-format 18.1.8 `--dry-run -Werror` 干净；**CI 用的 `ruff check .` 与
    `black --check .` 也已纳入本地清单**（首轮漏跑导致 PR #14 的 `lint-python` 红，
    教训与修法见 `decision.md` D63 末条、提交 `f222373`）；Release 全量构建 5 包后
    `colcon test` **PCL ON 147 条目 / OFF 140 条目**（此前 146 / 139，+1 即新增用例），
    两轮 0 failures 0 errors；`test_ros_results.py` 读到 **18 个结果文件 / 129 个用例**
    （此前 128）、failures=0 errors=0。
  - [x] **i6 文档同步**：`README.md` 补 `test-config` 契约与来历、「四道门禁」改五道；
    `decision.md` D63；`tree.md` 增脚本行、CI 作业数改 11。
  - [x] **i7 提交 + 推送**：四个逻辑提交（用例 / 门禁+CI / 自检注入 / 文档）已推到
    `origin/feat/test-config-gate-1117`。用例提交刻意排在门禁提交**之前**，
    否则中间那个提交会让新门禁红。#13 合并后按串行流程 rebase 到 `dev` `7f4d81a`，
    `--force-with-lease` 推送，五个提交重写为 `ded9cd6` / `407596e` / `1458f63` /
    `e5fbc19` / `fde678d`；rebase 后五道门禁与 14 条自检重跑全 PASS，
    五个提交在临时 worktree 里逐个 checkout 验门禁也各自独立通过。
  - [x] **i8 PR + CI**：**PR #14**（base `dev`，2026-11-18 开）。首轮 11 个作业里
    `lint-python` 红（noqa 抑制了未启用的 E402 + black 未折行，run 44276711406），
    其余 10 个绿；`f222373` 修好后 **11/11 全绿**（run 44278037152，含新增的
    `test-config` 作业；build-ros2 5m5s / build-nopcl 4m59s）。
  - [x] **i9 合并**：PR #14 已合入 `dev`，见「当前 Agent State」。
  - [x] **i10 评审反馈闭合（2026-12-06，6 条）**：门禁与用例按评审意见收紧，取舍见
    `decision.md` D64。①`covered_names()` 先剥块注释再剥行注释（评审反例：注释里写参数名
    被算成覆盖，棘轮第二条反过来逼人删真债）；②门禁侧口径句与实现同步；③生产阈值改为
    运行期从 `sentry.yaml` 读取，不再手抄，并断言不等于代码默认值；
    ④`make_corridor_cloud()` 注释按实现更正；⑤两处 `EXPECT_GE(registrations, …)` 的样本不足
    改成可诊断并允许确定性续跑；⑥PR #14 描述按实测 diffstat 与逐条处理意见改稿。
    门禁口径仍为 14 个生产非默认参数 / 3 覆盖 / 11 债务。
    附带产出：`scripts/ci/test_guards.py` 自跑期间被强杀会把探针停在注入态（本仓 2026-12-06
    实测截断过一个 1124 行的测试文件），故自检改为注入前落锚点、启动时归还，见 `decision.md` D65。

- [x] **Issue #18 GICP 稀疏点云故障本地集成**：
  - [x] 后端输入防线与近邻数选项（D93），实现及回归用例已提交。
  - [x] 节点参数、跳帧健康状态及重定位/TF 行为（D94），实现及回归用例已提交。
  - [x] 本仓 launch 进程重启（D95），添加命名空间下的启动构造检查。
  - [x] PR #29 复核：按 Humble 实现修正 D95 退出/关闭语义，补充最小点数查询的 API 注释；不改运行行为。
  - [ ] PR #28 合入后同步 `dev`，确认 GitHub Actions 实际执行并通过，再继续合并流程。
  - [x] 合并前记录（`6afdaae`）：OFF 全量 143 条目，0 失败；本仓 launch 真实进程检查 14/14 通过。
    ON 全量四轮分别在 L1、L1、Issue #18 重定位用例、L6 各出现 1 条 gtest 失败，
    后三轮失败窗口实测系统实时时钟前跳。
  - [x] 基于合入 PR #27 的 `origin/dev`（`61bd20a`）完成集成，沿用 D70/D76/D78 及 A1 的参数加载。
  - [x] 集成版 `92368ef` 本地验收：PCL ON 为 225 个 colcon 条目（205 个 gtest），
    OFF 为 214 个 colcon 条目（195 个 gtest），两种构建的 colcon 结果均无错误、失败或跳过。
    按名结果门禁 ON 通过 3 项，OFF 通过 2 项及按设计跳过 1 项 PCL 专项。
    安装后的 ROS 启动入口、稀疏输入与重定位链路，以及命名空间下仅定位进程启用重启的构造检查均通过。
    本轮未重新注入进程崩溃，Gazebo 与实车仍待验证。

- [ ] **Issue #31 位姿有效性与故障隔离**（D96–D103）
  - [x] 实施里程计连续性、配准候选和可信快照隔离、共用状态/TF 发布判定、参数故障分类和有限重启。
  - [x] 用受控时钟对照倒车失稳与覆盖完整的记录。每段重放有载荷的 17 帧点云，原记录各含 91 帧。
    对同段真值配对的状态，失稳段基线 652/652 有效，其中 476 条平面误差超过 1 m。候选默认配置
    124/641 有效，有效样本最大误差 0.762 m。覆盖完整段候选 473/641 有效，有效样本 P95 为
    3.74 cm，168 条因校正外推到期无效。
  - [x] 以 `a8e3cfe` 源码在独立干净的 Humble 工作空间完成 Release 构建和 PCL ON/OFF 回归。
    `colcon test-result` 分别报告 243 和 232 项，GTest 分别通过 223 和 213 项，均无失败、错误或跳过。
    节点首个用例各重复通过 30 次。
    结果非空门禁均通过，OFF 档按预期跳过只检查 PCL 用例的断言。五道静态门禁及 22 项自检均通过。
    首轮 ON 增量构建混用了旧节点库和新诊断布局，已用相同源码干净重建复验。
  - [x] 干净构建通过 Gazebo 短倒车对照和 3.185 m 跳变探针。官版扫描下候选 207/1462 有效，
    有效样本最大误差 0.371 m，超过 1 m 的有效样本为 0，首次失效后观察窗内无校正 TF。
    回绕扫描下候选 1454/1454 有效，有效样本 P95 为 2.41 cm。
  - [x] 双仓独立复测发现官版扫描可逐帧继承正在发散的里程计，米级坏位姿先于旧闸门失效。
    冻结反例、同戳校正和覆盖对照见工作区外的双仓复测报告。
  - [x] 实施 D98 的运动窗口、弱方向预算、重定位局部一致性与逐帧追踪。
  - [x] 以 `842b017` 验证 D98 的倒车反例、正常车体运动、弱方向静止与恢复、重复种子和独立接管。
    起步发散的冻结官版 CDR 回放于 ROS 4.116 s 关闭位姿，之后停发校正 TF，有效位姿最大误差 0.347 m。
    PCL ON/OFF 完整测试分别通过 260/249 项。仅节点测试的执行时限更新后，两档均运行到完整结束。
  - [x] 使用 `842b017` 的同一冻结安装完成两次官版和一次回绕短倒车、三组静态角点及 18 档录包参数对照。
    两轮官版没有米级有效位姿，失效后均停发校正 TF。回绕组运动和停车后保持有效，该轮最大有效误差较旧对照增大。
    旧版曾有效的 7 档在新候选也曾有效，其中 6 档末段 LOST。官版默认地图体素的 0° 静态对照
    也在预热通过后失效。详细指标见工作区独立实测归档 `issue31-round2/live/README.md`。
  - [x] 复现 D98 的静态可用性退化。静态对照的弱预算包含同一重定位请求之后、测量程序开始等待之前的预热里程计。
    绝对点面信息对照与异常输入存在重叠，供 D99 的跨帧复核取舍使用。
  - [x] 复核 `842b017` 的单帧刷新，确认回绕对照中原始候选的可用平移被实际投影舍弃时仍可能刷新独立锚点。
    已让未实际采用的平面创新参与弱方向预算，并要求完整预热质量才可刷新和恢复。
  - [x] 以 `a395213` 完成独立锚点修正后的专项、18 档录包和六组 Gazebo 复测。
    PCL ON/OFF 专项均通过 17 项，完整 `colcon test-result` 分别报告 264/253 项通过，均无失败。
    相同回绕 CDR 回放中消除了显著创新被投影舍弃后仍刷新锚点的情形。有效状态从
    `842b017` 的 1246/1246 降至 912/1241，中段约 2.86 s 停发后恢复。最终 18 档录包均已复跑。
    旧版曾有效的 7 档在最终版均曾有效，末段均 LOST。全视场三档的有效率约为 19–20%。
    两轮官版短倒车均无误差超过 1 m 的有效位姿，分别在起步后 0.564 s 和 0.578 s 耗尽弱几何预算。
    有效样本最大误差分别为 0.253 m 和 0.146 m。两轮失效后均未发布校正 TF，至观测结束均未恢复。
    实时回绕短倒车在运动和停车后均有效，最大有效误差 3.53 cm。
    官版 0.25 m 静态的 225° 未完成预热，0° 预热后失效，末段有效样本分别为 0/151 和 0/153。
    官版 0.10 m 静态的 225° 和 0° 分别为 151/151 和 149/149 有效，最大误差为 1.38 和 18.09 cm。
    回绕 0.25 m 静态的 225° 和 0° 分别为 155/155 和 151/151 有效，最大误差为 2.96 和 2.84 cm。
  - [x] 实施 D99 的共用车体尺度、弱方向噪声回差和跨帧复核（初版 `f69078f`）。
  - [x] 在 `4962213` 固定几何参考半径，在 `35079f9` 统一跨帧复核的两个运动预算口径。
    平移预算单独放宽时，宽地面的两项倾斜约束仍有效，窄地面滚转的不确定度超出复核限值。
    三兵种配置的比例原本即为 1 m，等效米尺度下两项预算相同。
    最终版 10 项专项通过，涵盖原点数边界、宽窄地面协方差、默认弱方向闸门及第三轮新增保护。
  - [x] `35079f9` 与 `409b6a1` 在干净工作空间通过 PCL ON/OFF 全量回归。`colcon test-result`
    分别报告 271/260 项，GTest 分别通过 251/241 项，均零错误、零失败。结果门禁分别通过 3 项和
    2 项，OFF 按预期跳过仅检查 PCL 用例的断言。五道静态门禁与 22 项自检均通过。
  - [x] 用 `35079f9` 复跑固定 CDR。三条官版异常回放的最大有效平面误差分别约为
    0.39 m、0.27 m 和 0.38 m，首次失效后均停发校正 TF。历史回绕 1275/1275 有效，最大误差 4.63 cm，
    第二条回绕 1353/1353 有效。默认官版 0° 静态重定位通过预热后 977/977 有效。
  - [x] 用 `35079f9` 完成 RMUL 18 档录包复验。以接受人工种子后的状态为分母，360° 三档有效率为
    95.86–96.47%，120°/180° 配 0.15 m 或 0.10 m 的四档为 94.93–96.53%。七档达标，首次有效后
    保持到录包结束。全矩阵 6010 条配对有效位姿的最大平面误差为 19.12 cm。
  - [x] 用 `35079f9` 复跑实时回绕倒车。运动 1064/1064、停车后 1510/1510 有效，运动段最大误差
    4.67 cm，包含起步前的全段最大误差为 12.54 cm。
  - [x] 用 `35079f9` 复跑三组静态角点。官版默认 0.25 m 的 0° 在预热后保持 1900/1900 有效，
    静置八秒后为 154/154，最大误差 9.75 cm。同配置 225° 缺少约束、未通过预热，静置后仍为 0/154。
    官版 0.10 m 和回绕 0.25 m 的两个航向均在预热后保持有效。
  - [x] 完成 `35079f9` 的两组官版倒车对照。两轮均抵达目标，最大有效误差分别为 0.413 m 和 0.255 m，
    超过 1 m 的有效位姿均为 0。首次失效分别在起步后 1.474 s 和 0.556 s，
    分别由弱几何预算和里程计单步保护触发。两轮失效后均无校正 TF 且在观察窗内未恢复。
    第一轮较上轮现场的 0.564 s 更晚失效，最大有效误差也由 0.253 m 增至 0.413 m。
    最终录包与六场实测详见独立归档 `issue31-round3/live/README.md`，节点回归见 `issue31-round3/node/README.md`。
  - [x] 用 `da60eb8` 和 `f454eda` 复验 D100。17 项节点专项通过，覆盖低质量帧保留弱方向及独立锚点、
    耗尽后恢复证据和外部返切隔离、硬断段重新预热。末次新增的三项边界在旧版同夹具复现失败。
    两个冲突的里程计父帧别名均启动一次并返回 78，合法别名可启动。静态门禁与 22 项自检通过。
  - [x] `da60eb8` 与 `f454eda` 在干净工作空间通过 PCL ON/OFF 全量回归。`colcon test-result`
    分别报告 283/272 项，GTest 分别通过 263/253 项，均零错误、零失败。结果门禁分别通过 3 项和 2 项，
    OFF 按预期跳过仅检查 PCL 用例的断言。
  - [x] 用 `da60eb8` 复跑六组固定 CDR，确认同批 883 帧点云输入。三组异常官版的有效位姿最大平面误差
    分别为 0.387 m、0.267 m 和 0.383 m，均无超过 1 m 的有效位姿。首次失效边界及之后均无校正 TF，
    较第三轮的最大误差变化均在 2 mm 内。
    两组回绕分别为 1323/1323 和 1409/1409 有效，官版默认 0.25 m 的静态 0° 首次有效后为 1020/1020。
  - [x] 用 `da60eb8` 复跑 RMUL 18 档。以种子后的状态为分母，360° 三档有效率为 96.48–97.09%，
    120°/180° 配 0.10 m 或 0.15 m 的四档为 92.09–96.83%，七档均达标。R3 曾有效的八档在录包末仍有效。
    全矩阵 6783 条配对有效状态的最大平面误差为 16.55 cm。180°/0.10 m 首次有效较 R3 晚 0.422 s。
  - [x] 用 `da60eb8` 完成六组实时 Gazebo 对照。两轮官版倒车均到达目标，在起步后 0.432 s 和 0.672 s
    由里程计单步保护触发失效，之后均无校正 TF 且未恢复，停车后分别有 1509 和 1324 条无效状态。
    超过 1 m 的有效位姿均为 0，最大有效误差为 0.370 m 和 0.292 m，R3 对应两轮为 0.413 m 和 0.255 m。
    高置信有效样本（`confidence ≥ 0.8`）的最大平面误差为 0.357 m 和 0.292 m。回绕运动 1051/1051、停车后 1457/1457
    有效，运动段最大误差 2.08 cm。官版默认 0.25 m 静态 0° 首次有效后为 1908/1908，静置后 164/164，
    达到 95% 门槛，静置样本最大误差 10.92 cm。官版 0.10 m 和回绕 0.25 m 的两个航向均保持有效。
  - [ ] 跟踪 120°/0.15 m 的连续性。默认 5 Hz 配准、1× 回放三次有两次短时失效，分别为 0.496 s 和 0.566 s，
    均恢复并保持到录包末。R3 与 R4 在 0.4× 回放消费顺序完全一致的 156/156 对量测中均连续；1×、10 Hz
    的单次诊断也无中断。默认频率及弱方向预算继续沿用，尚须验证常速稳定性。
  - [ ] 复核交付配置的低覆盖可用性。默认 30°/0.25 m 的 RMUL 回放为 0/860，官版 0.25 m 的静态 225°
    仍无法完成预热，静置后为 0/165。第四轮详细证据见独立归档 `issue31-round4/live/README.md` 和
    `issue31-round4/node/README.md`。
  - [x] 用 `c90ae4c` 按 D101 通过六组固定 CDR，官版 0.25 m 静态 225° 恢复，首有效后
    连续 952/952。三个官版异常的有效位姿均无超过 1 m 的平面误差，失效首边界及之后无校正 TF。
  - [x] 用 `c90ae4c` 完成第五轮 18 档矩阵，七个目标格均达最低率且首有效后连续。
    120° / 0.15 m 另五次常速复跑首有效后连续，严格 30° / 0.25 m 仍缺独立方向且保持失效。
    120° / 0.25 m 的追加复跑中出现两段短停，确认宽覆盖方案按 README 采用 120° / 0.15 m。
  - [x] 用 `c90ae4c` 完成同版六场 Gazebo 对照并归档。两组异常倒车的有效误差均未超过 1 m，
    失效首边界及之后无校正 TF。回绕运动与停车后均连续有效。官版 0.25 m 的 225° 与 0° 在
    静置八个仿真秒后为 151/151、150/150。回绕首场的 ROS 就绪超时记录保留，使用独立域补跑。
  - [x] 用 `c90ae4c` 与 R4 冻结版完成官版 0.25 m 的八朝向实测。R4 在 135°、180°、225° 未输出
    有效位姿。R5 全八档静置后有效，首有效后合计 15486/15486，逐戳配对真值的航向绝对误差峰值 2.358°。
  - [x] 用 `715d085` 完成两档独立干净构建与全量测试，生产源码与现场 `c90ae4c` 一致。
    PCL ON/OFF 各通过 286/275 项，零错误与失败，静态门禁全部通过。完整回放与现场证据见
    独立归档 `issue31-round5/node/README.md` 和 `issue31-round5/live/README.md`。
  - [x] 用 `42f8539` 按 D102 完成同输入 A/B 对照、方向冲突保护、短故障恢复和硬故障显式恢复回归。
    六组历史 CDR 通过，三个异常运动窗口有效 XY 超过 1 m 为零，失效边界及失效期间无新校正 TF。
    正常回绕、官版静态 225° 与 0° 通过。A 的模拟瞬移跨段真值插值另作记录，复现与现场分开评估。
  - [x] 第六轮 18 格矩阵的七档目标率与首有效后连续性通过。120° / 0.15 m 常速十次连续，README 的
    宽覆盖配置通过实际 launch 和地图加载。严格 30° 运动互补试验无完整平面约束，默认继续安全失效。
  - [ ] 120° / 0.25 m 常速仍有短停。同一时段十对回放，R5 与 R6 均有六次弱运动预算耗尽。
    本轮局部细图试验未恢复连续性，保留原失败证据。已有真实宽输入时可按 README 使用较细主图。
  - [x] 第六轮完成六场独立 Gazebo 与 PCL ON/OFF 构建。六场均有输出并退出，官版静态 225°、0°
    和正常回绕连续，异常有效 XY 无米级误差，失效无新增校正 TF。ON/OFF 通过 290/279 项，静态门禁通过。
    完整证据见独立归档 `issue31-round6/node/README.md` 及 `issue31-round6/live/README.md`。
  - [x] 第六轮两次完成官版 0.25 m 八朝向且已确认重定位代际首有效后连续。逐戳真值按最短角差
    审核，180°–270° 的有效降级及短时误差、第一轮末尾四条未配对真值与启动请求重试按原样记录。
  - [x] 第七轮复现首帧里程计晚于人工种子时的无限等待。D103 的受控时钟回归在旧版失败，
    修复后通过截止前暂停、到时失效、重新给种子后迟到配对及预热恢复。固定输入见独立归档
    `issue31-round7/replay/cdr-probe-offic270a/probe.json`。
  - [x] D104 对第七轮两条降级外推事件完成节点红绿回归、原包两档回放、回绕驶入对照及软恢复测试。
  - [x] D105 完成确认前高置信度偏差的时序复核、节点回归、固定输入对照和外推降权。
  - [x] D106 完成回绕驶入、静置及异常输入分组核查、三档主图同包对照和现场配置入口验证。
  - [ ] 补充实测高速和转向负对照，标定外推不确定性，继续核查有效位姿精度。
  - [ ] 扩展独立轨迹、地图体素和车型对照，核对实车运动包线、参考点及 Nav2 位姿消费。

- [ ] **P2 可选**：ONNX Runtime CPU 全局重定位（默认 OFF）
  （`diesel_localization_relocalization` 目前是**骨架**：`PlaceLocalizer::estimate()`
  恒返回「ONNX 推理管线尚未实现」，节点对 `MODE_PLACE` 写死拒绝，也没有任何节点引用该库；
  开这个口子时先把推理后端与 `MODE_PLACE` 分支一起做）

## 当前 Agent State

**NOW（2026-12-22）**：Issue #18 已针对合入 PR #27 的 `origin/dev` 完成本地集成验收，
构建结果与验证范围见「Issue #18 GICP 稀疏点云故障本地集成」。

- [x] 定位专属 CI 门禁接入已恢复（见 D18），[GitHub Actions 验收](https://github.com/ZQU-Foray/diesel_localization/actions/runs/51025678036)通过。
- [x] 定位复核 C1：按云戳匹配里程计（D70/D71），返工提交已获独立本地验收 PASS。
  现场插值精度、时钟切段与乱序策略待后续对应编号。
- [x] 定位复核 D5：配准结果接纳（D72），已获独立本地验收 PASS；现场标定待补。
- [x] 定位复核 E4：接纳校正元数据、拒绝帧时间一致性（D73），已获独立本地验收 PASS。
- [x] 定位复核 B6：父子帧规范化及独立 TF（D74），已获独立本地验收 PASS；实装父系/本体外参待取证。
- [x] 定位复核 E2：切源校正与同戳 TF（D75），已获独立本地验收 PASS；真实时基与装配待取证。
- [x] 定位复核 F3：超时归因与配准结束判活（D76），已获独立本地验收 PASS；真实时基/传输待取证。
- [ ] 定位复核 B1：初值契约及输入拒绝（D77），本地独立子项 PASS、无返工；实装地图原点、参考点及出生点 BLOCKED。
- [x] 定位复核 B2：重定位代际隔离与请求时刻初值传播（D78），已获独立本地验收 PASS；真实时基与装配仍待补。
- [x] 定位复核 F1：初始化等待、首发故障与预热（D79），独立本地验收通过；现场/整链待补。
  PR #27 合入后补充启动质量诊断（D79），以受控地面/窄带几何、注入配准质量、受控时钟和显式重定位
  复测；实际环境几何对预热的影响仍待现场取证。
- [x] 定位复核 F2：输入 TF 故障分路与时钟返工（D80/D81），独立本地验收通过；真实时基与实装 TF 树待补。
- [x] 定位复核 F4：短断流、拒绝与失锁（D82），已获独立本地验收 PASS；现场/整链待补。
- [x] 定位复核 F6：显式恢复服务到 TF 集成回归（D83），已获独立本地验收 PASS；现场/整链待补。
- [ ] 定位复核 A1：本地实际进程参数/保护与仿真全周、里程计/状态子项已独立 PASS（D84）；返工关联
  `diesel_simulation` @ `ee094b61844c55ff49da466b753242df6a4c5fdc`，定位候选 `b2d934d4ec3f18d5e5aae4b7edf20149b7901ee2`；
  仅实车步兵/哨兵装配及现场期望车型仍 BLOCKED。
- [ ] 定位复核 A2：车型配置来源（D85），首票独立 FAIL 后补两节点只读来源及实际参数服务改写拒绝回归，待正式复验；
  真实装配期望车型与部署配置仍 BLOCKED。
- [ ] 定位复核 A6：无效输入（D86），增加布局/姿态适配器与三路真实 DDS 输入拒绝、缓存/活性及合法恢复回归，待正式独立复验。

- [ ] 定位复核 D1：车体系视场（D87），补偏装、倾角/中心、裁空/空帧和全视场具名回归，待独立复验；实装外参与精度待现场。

- [ ] 定位复核 D2：点数漏斗与耗时按实际消费帧统计（D88），补跨回调组覆盖竞争、三兵种生产值与 99/100 边界，现场性能待补。
- [ ] 定位复核 D3：可观性特征方向与坐标轴分离（D89），独立复核发现量测噪声遗漏力臂变换，已返工并补完整修正量/后验参考回归，待独立复验；真实场地精度待补。
- [ ] 定位复核 C2：回放时钟切段与历史隔离（D90），已补外部位姿前跳失锁、诊断和恢复回归，待独立复验；真实传感器时基与云戳首尾定义待实装。
- [ ] 定位复核 C3：去重、迟到输入与有效校正戳单调性（D91），待独立复验。
- [ ] 定位复核 E5：TF 发布权、命名空间与时间窗（D92），本地验收与真实装配分别核对。
- [ ] 定位审计最终 PR 描述：逐项列出 D90「定位审计用户裁决汇总」中的 F4 两项与 C2 一项候选策略、用户选择和对应验收证据；继续保留其余现场边界。

**初轮复核基准（2026-12-16）**为 `dev` @ `ec3da245e0e129b566ba43bf430cdea88eb616b3`。
实施分支 `fix/localization-audit-20261216` 从更新后的 `dev` @ `5590fb1` 切出。

**M13 / D62 已合并**：可观性投影的两处错——投影对象含整段里程计传播（P0-0）、
力臂口径不一致（P0-1）——代码 + 单测 + 门禁 + 实链二进制 A/B 全部交付，PR #13 CI 10/10 全绿后合入。
**M14 的 PR #14 已合入复核基准**，见 `decision.md` D63–D65。M0–M4、M7–M12 完成；
M9 只余 i8（GUI 审查产物）；M5c（实车 bag）与 M6（2027 场地地图与标定）卡在实车/场地条件；
P2（ONNX 全局重定位）只有骨架。

**F5 的发送窗口和单调时钟夹具已通过双配置及独立验收**（`ed642c5`）。
取舍见 `decision.md` D66、D68。
继续按《定位复核与六类修改验收方案》§2 F5 记录负载复测。

**启动复核 A1 已通过双配置及独立验收**（参数修改 `b382274`，复验 `ed642c5`），见 `decision.md` D67、D68。
验证使用 `test_localization_launch` 和仓外 `check_launch.py`。实机装配仍见
M12 i6 和「Acceptance Criteria」。此项沿用复核报告编号，原 M7b 的可执行文件安装事项见其里程碑条目。

**外部位姿复核 E3 已通过双配置及独立验收**（`4100501`），见 `decision.md` D69。
具名节点用例及仓外 E3 检查覆盖量测戳、预热和过期。F5、A1、E1 和 F6 在该提交一并通过。
现场验证见「Acceptance Criteria」，其余已知缺口见 `README.md`。

后续仍需确认复核报告里的 P0-2（DEGRADED 不落 LOST，属健康契约变更，必须先定
LOST 后的恢复策略）；E2 见 D75。

DELIVERED：5 个 package 全部位于 `src/`（仓根即 colcon 空间根），重定位包已更名为
`diesel_localization_relocalization`。2026-10-27 按「只保留核心定位算法」移除合成仿真与
离线工具（`decision.md` D16）：无 `sim-smoke`、无建图/评估脚本。车下验证改为录制包回放。
2026-10-28 补上文档与接口门禁（`decision.md` D18），CI 共 11 个作业：`dir-layout` /
`file-hygiene` / `doc-sync` / `param-contract` / `test-config` / `contract-lock` /
`gate-selftest` / `lint-python` / `lint-c` / `build-ros2` / `build-nopcl`（作业清单以 `.github/workflows/ci.yml`
的 `jobs` 为准，此处只是便于扫读的复述；此前写成「8 个」并漏列 `gate-selftest` 正是靠人眼
同步数字的产物）。第十个作业 `build-nopcl` 是 2026-10-30 实装 PCL GICP 时加的（`decision.md`
D21）：默认的 `build-ros2` 走 `DIESEL_WITH_PCL=ON` 守护 GICP 主路径，`build-nopcl` 走 `OFF`
守护内置 ICP 回退路径——只验一条路径等于另一条迟早烂掉。
第十一个作业 `test-config` 是 2026-11-17 加的（`decision.md` D63）：前面那些门禁管的是
「声明有没有漂移」，它管的是「测试跑的是不是生产那一档」——D62 的两个米级缺陷正是
从这个缝里漏过去的。
M5b 的承接方 `diesel_simulation` 已建成并取证（首次 `OK` 3.78 s、位姿误差 0.083 m、
`yaw` 0.012°，95 s 采样 4737 条状态中 4423 条 `OK`、零 `DEGRADED`/`LOST`）；M5c（实车 bag）
仍待实车条件。
验证环境（2026-11-16 现状）：宿主已直接部署 ROS 2 Humble + PCL 1.12 + colcon，`colcon build` /
`colcon test` 在宿主直跑即可（构建产物放仓外目录，别进 `build/`）；CI 仍在 `ros:humble`
镜像里跑同一条链路，`build-ros2` 保的是「别只在本地验过」。历史口径（容器 `diesel_sim:humble-fortress`、
装 PCL GICP 前 73 tests / 装后 ON 75 / OFF 70）只作沿革，**不再代表当前数字**。
2026-11-03 完成审计整改 M10：节点级测试基建落地，20 条发现的验收用例全部按名字被
`scripts/ci/test_ros_results.py` 断言存在（`decision.md` D55）；健康契约、协方差契约、
执行器要求与地图硬上限都已写进 `README.md`，取舍记在 `decision.md` D30–D55。
2026-11-12 M11 联调整改（D56–D60）与 M12 命名迁移（D61）合入 `dev`。
**测试口径（2026-11-17 全量复测，分支 `fix/projection-scope-1117`）**：`DIESEL_WITH_PCL=ON`
**146 条目**、`OFF` **139 条目**，两轮 0 failures 0 errors；gtest 18 个文件 **128 例**
（core 39 / map 50 / ros 36 / relocalization 3）；`test_ros_results.py` 在 ON 构建上
`18 个 / 128 个` + `3 passed`（构建产物在仓外时用 `DIESEL_RESULTS_ROOT` 指向 build 目录）。
`dev` @ `ef4715b` 的口径是 ON 143 / OFF 136 / 125 例，差的 3 例就是 M13 i3 新增的投影用例。
此前文档里出现过的 145 / 138 / 119 / 142 均为不同时期的局部口径，一律以本条为准。

## 模糊点与待确认项

- `diesel_interfaces` 的 0.2.0 消息尚未落地；首版消息暂放 `diesel_localization_ros`，迁移计划见 `decision.md` D8
- `small_gicp` 由 `decision.md` **D25 立为可选的编译期后端评估**（`DIESEL_WITH_SMALL_GICP`，
  默认 OFF，实测提速 < 15% 则不引入）——此前「不再计划」的表述已作废；PCL GICP 仍是默认后端
  （`decision.md` D21），`D9` 里「首版用 PCL GICP + 内置 ICP 兜底」的设想已在 D21 落地
- `bringup/config/heavy.yaml` 对应装甲兵种，不在 2027 3v3 阵容（步兵×2 + 哨兵×1，
  见 `foray_docs/algorithm_structure.md` §12）；保留为预留配置，不参与验收
- 2027 场地地图需赛前场地窗口实测；当前以录制包回放验证（无实车，M5 未完成）
- 自动全局重定位（ONNX）为 P2，默认关闭；许可证决策不在本期范围
- 超时归因复核 F3 见 D76，真实输入时基、DDS 到达与执行器调度链仍待联调。
- 许可证口径不统一：`core` / `map` / `ros` 三个 `package.xml` 的 `<license>` 是 `TODO`，
  `bringup` / `relocalization` 已写 `Proprietary`；等《专利与许可证决策》结论后一次性拉平
  （同「P2 许可证」项）

## Acceptance Criteria

- [x] 本仓能独立 `colcon build`（无代码时跳过）
  ——2026-11-16 宿主实测 5 包全过，2 min 2 s exit 0（PCL ON / OFF 各一轮）
- [x] CI 绿灯
  ——`dev` @ `1d0e20c` 最近一次 push：run 43240311471 success（10 个作业全绿）
- [x] 每个新增模块带独立可执行测试
  ——`core` / `map` / `ros` / `relocalization` 各有 gtest 目标，18 个测试文件 125 例；
  合并后仍 0 failures（`test_ros_results.py` 按名字断言审计用例存在）
- [ ] 录包回放 ATE ≤ 5 cm、航向 ≤ 2°（相对起点；仿真回放能力已移出本仓，D16）
  ——待 M5c 实车 bag；仿真侧 A2 口径为 0.30 m / 5°，不是这一条
- [x] 定位初始化 ≤ 5 s；`LocalizationState` ≥ 50 Hz
  ——M11 回执五：`ready_delay_s=0.93`、`localization_s=0.93`、状态 50.0 Hz
- [ ] GICP 5 Hz 且 p99 ≤ 40 ms
  ——5 Hz 由 `align_rate_hz` 上限与回执覆盖，p99 缺实车/实图数据，暂以宿主基准为参考
- [ ] 配准失效 ≤ 200 ms 输出 `DEGRADED`、≤ 1 s 输出 `LOST`，无静默外推
  ——判据与状态机有单测（`lost_timeout_sec` / `warmup_frames` / 外推路径），
  但「≤ 200 ms 公告」的时序本身没有专门用例，需在集成测试里补
- [ ] 同源地图 2D/3D 一致率 ≥ 95%，manifest 强校验
  ——manifest 强校验部分已实现并有单测（D41、`test_manifest` / `test_prior_map`）；
  2D/3D 一致率需要用真实建图产物统计，M5c 一并做
- [ ] 动态物体检出率 ≥ 90%（标注集）
  ——无标注集，本仓只做「残差聚类 + 持续时间」的几何检出，检出率需在 M5c 现场统计
- [ ] 兵种 launch 可分别启动（3v3：步兵/哨兵），参数错误有明确报错
  ——参数展开回归与独立启动对照见「当前 Agent State」A1。实际装配启动仍待验证（同 M7b P2 C3）。
