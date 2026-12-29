# diesel_localization

> **L3** · owner 角色：导航

定位服务 + 地图管理 + 配准残差动态物体检测

**安全关键**——激光只做定位，构成单点故障。

---

## 快速开始

```bash
# 1. 拉取（仓齐备后改为从元仓 diesel_ws 一键拉取）
git clone git@github.com:ZQU-Foray/diesel_localization.git
cd diesel_localization

# 2. 依赖安装（PCL 由 package.xml 经 rosdep 带入；无 PCL 环境的降级构建见「依赖」）
rosdep install -y -r --from-paths src --ignore-src --rosdistro humble

# 3. 构建（仓根即 colcon 空间根，全部包在 src/ 下）
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. 运行（哨兵；步兵/重装用 config_name:=infantry.yaml / heavy.yaml）
source install/setup.bash
ros2 launch diesel_localization_bringup localization.launch.py \
  config_name:=sentry.yaml \
  map_manifest:=/path/to/map/manifest.yaml
```

Issue #31 调整了 C++ `LocalizationNode::Diagnostics` 的布局和 `to_msg_state()` 的签名。
升级时在干净的 colcon 工作空间重编定位库及直接调用它的 C++ 包，运行时加载同一工作空间的安装环境。
ROS 话题和服务的消息字段保持兼容。

## 无实车验证

本仓**不内置**合成仿真与离线建图工具（2026-10-27 移出，见 `decision.md` D16）。
车下调试只保留一条路径：**同一个定位节点 + 外部数据源**，接口不变。

```bash
# 录制包重放：节点照常订阅 /livox/lidar 与 /aft_mapped_to_init
ros2 launch diesel_localization_bringup localization.launch.py \
  config_name:=sentry.yaml map_manifest:=/path/to/map/manifest.yaml &
ros2 bag play <recorded_bag> --clock
```

- 需要已知初值时，向 `/localization/relocalize` 注入 `map → base_frame`，观察状态机是否
  回到 `INITIALIZING` 并收敛到 `OK`。
- 进程退出期间没有定位状态发布，下游必须检查新鲜度。新进程按配置的位姿源契约恢复状态与 TF。
  本仓的重启规则见「接口」中的启动策略。其他装配入口自行管理定位进程的恢复。
- 建图与地图验证在**本仓之外**完成；本仓只消费符合 `manifest.yaml` 契约的地图（见「地图」）。
- CI 只断言「可构建 + 可执行文件安装位置 + launch 参数可解析 + `colcon test` 通过」，
  **不对定位精度作断言**——精度验收在两处：实车录制包，与下游仿真仓 `diesel_simulation`
  （它的需求 A2 就是本仓在仿真里的验收口径：10 s 内状态 `OK`、位置误差 < 0.30 m、
  朝向误差 < 5°）。
- 本地跑单元测试不需要装 ROS：容器 `diesel_sim:humble-fortress`（Humble + Gazebo Fortress，
  含 PCL 1.12）把本仓挂到 `/ws/src/`，在里面 `colcon build` / `colcon test` 即可。

### RMUL 宽覆盖输入

原始扫描确实覆盖车体前向至少 120° 时，可试用 RMUL 回放验证过的 120° / 0.15 m 组合。
受物理遮挡或只录入 30° 的传感器只能提供窗内已有观测，增加裁切开口无法增加这些量测的方向约束。
下列配置使用 RMUL 录包的话题、时钟和里程计参考帧。

```bash
share_dir=$(ros2 pkg prefix --share diesel_localization_bringup)
site_config=$(mktemp -d)/sentry-rmul-120.yaml
python3 - "$share_dir/config/sentry.yaml" "$site_config" <<'PY'
from pathlib import Path
import sys
import yaml

source, output = map(Path, sys.argv[1:])
config = yaml.safe_load(source.read_text(encoding="utf-8"))
for node in config.values():
    node["ros__parameters"]["use_sim_time"] = True
config["diesel_localization"]["ros__parameters"].update(
    fov_horizontal_deg=120.0, map_voxel_leaf_m=0.15,
    odom_parent_alias="camera_init", cloud_topic="/livox/lidar",
    odom_timeout_sec=2.0, lidar_timeout_sec=2.5, lost_timeout_sec=5.0,
)
output.write_text(yaml.safe_dump(config), encoding="utf-8")
PY
ros2 launch diesel_localization_bringup localization.launch.py \
  config_name:="$site_config" \
  map_manifest:=/path/to/rmul_2027/manifest.yaml
```

同口径 RMUL 回放由归档中的探针补发时钟、外参和显式重定位种子，并将录包的 `/livox/lidar_points` 发布到 `/livox/lidar`。将配置用于其他真实宽覆盖
输入时，按实际传感器话题、父帧与时间源装配。

诊断时同时查看裁切、降采样和有效方向。即使源点数够用，若连续帧的不可观自由度仍超过
`max_unobservable_dofs`，位姿预热维持无效。下游以 `pose_valid` 和校正 TF 为准。

在 RMUL 宽覆盖且点云能及时配对里程计的条件下，主图可优先试用 0.15 m。
若只想比较主图分辨率，使用已确认话题、视场和时钟的现场配置作为起点。
`localization.launch.py` 通过 `config_name` 接受绝对路径，没有单独的主图体素启动参数。
以下示例只改变主图降采样，保留点云裁切、源点体素、预热细图、超时与地图校验。
`source_config` 可替换为现用的兵种配置绝对路径。

```bash
source_config="$(ros2 pkg prefix --share diesel_localization_bringup)/config/sentry.yaml"
site_config="$(mktemp -d)/sentry-015.yaml"
python3 - "$source_config" "$site_config" <<'PY'
from pathlib import Path
import sys
import yaml

source, output = map(Path, sys.argv[1:])
config = yaml.safe_load(source.read_text(encoding="utf-8"))
config["diesel_localization"]["ros__parameters"]["map_voxel_leaf_m"] = 0.15
output.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
PY
ros2 launch diesel_localization_bringup localization.launch.py \
  config_name:="$site_config" map_manifest:=/path/to/rmul_2027/manifest.yaml
```

核对启动日志的配置路径和哈希、先验地图点数、法向覆盖及实际视场。
该修改不会增加雷达扫描覆盖，不能补回原图已丢失的细节。默认哨兵的窄视场和短等待时限仍然生效。
回放若按录制墙钟调度，需另核对点云等待包围里程计的单调时钟耗时（见 `decision.md` D106）。

## 定位方案

内置**先验地图** + 激光配准；**赛时不跑在线 SLAM**。

```
MID360 点云 ──► point_lio（仅里程计）──► T_odom_lidar
      │                                      │
      └──► 5 Hz GICP ──► 先验点云地图        │
                    │                       │
                    ├──► T_map_lidar ───────┴──► T_map_odom ──► TF（20 Hz）
                    │                                   │
                    └──► 配准残差 {p} ──► 聚类 ──► 动态物体（无标号）
```

- **里程计**：`point_lio` 只提供 `odom → lidar`，不参与地图更新；赛时不做 SLAM。
- **配准**：`diesel_localization_map` 以先验 PCD 地图为目标做 GICP（默认 PCL GICP，5 Hz），
  输出 `T_map_lidar`、fitness、内点率与残差点。后端在**编译期**选择：
  `-DDIESEL_WITH_PCL=OFF` 时退回内置点到点 ICP（精度较低，仅用于无 PCL 环境与降级排查）。
  PCL GICP 在计算协方差前必须检查源点云和目标点云是否各有足够的有限点（Issue #18）。
  任一侧点数低于协方差近邻数、点云含非有限值或近邻数非法，必须拒绝本次配准并返回初值、
  零迭代、零内点率及明确的诊断；后续有效点云仍可配准。近邻数可由后端选项配置，
  本项目要求至少三个点才可能定义局部平面。
  定位节点在点云与同戳里程计配对后、调用后端前跳过点数不足的帧并节流告警，把无效样本交给既有健康状态机。
  跳帧不刷新有效位姿、配准质量或 TF 戳，不消耗待用人工重定位初值。连续无有效配准按健康契约进入 `LOST`。
  空点云及裁切后为空的点云继续按原有空帧丢弃和断流判据处理。
- **融合**：`diesel_localization_ros` 由 `T_map_lidar` 与 `T_odom_lidar` 合成
  `map → odom`，以 20 Hz 发布；`LocalizationState` 以 50 Hz 发布。
  配准初值与校正同用点云量测戳的里程计。优先取同戳，或在前后包围样本间线性插值平移与
  最短弧球面插值旋转。里程计历史覆盖 `odom_timeout_sec + lidar_timeout_sec`，插值不得跨越
  `odom_timeout_sec` 的断段（等于上界可插值，非正值仅可同戳匹配）。接收的有效点云独立按单调时钟
  等待包围样本，`lidar_timeout_sec` 为等待上界（等于上界仍可匹配，非正值仅允许接收时立即匹配）。
  点云与里程计回调、配准节拍均检查待匹配队列。队列沿用点云订阅的 sensor_data 深度，满时丢弃并记录
  最早尚未匹配的云戳；已匹配帧独立保留，较新已匹配帧才可取代它。配准节拍消费最新已匹配帧，
  丢弃超时未匹配帧并记录云戳。状态发布仍与最新里程计合成。此处时限为已有断流契约的连续性上界，
  插值精度、实际采样间隙及高频容量待录包评估。
- **位姿滤波**：融合层对 `map → odom` 做 EKF（`decision.md` D24）。配准是 5 Hz 的离散量测，
  两次量测之间的 200 ms 全靠里程计外推；不滤波时每次配准都会让 `map → odom` 阶跃跳变。
  滤波器以「`map → odom` 在两次配准之间应保持常数」为预测模型，量测噪声按残差与各方向可观性
  **逐方向**放大。TF 与 `LocalizationState` 的频率、坐标系均不变，下游无感；
  可整体关闭退回直通（逃生口见 `decision.md` D24）。
- **可观测性与裁切**：定位必须在**视野被裁**时仍可用——既包括传感器视场受限、遮挡造成的被动
  裁切，也包括为省算力主动做的 ROI / FOV 裁切。配准是否可信不能用单一阈值概括：
  `diesel_localization_map` 在配准收敛位姿上建立**点面残差信息矩阵**（6×6），特征分解得到各
  自由度的可观性，把不可观方向显式上报，并**只在可观方向上**接受配准修正（`decision.md` D23）；
  不可观方向的位姿由里程计外推承担。校正、滤波和退化监控共用车体位置处的物理尺度与特征基，
  参考点换算见「健康契约」及 `decision.md` D99。
- **健康**：状态机 `INITIALIZING → OK ⇄ DEGRADED → LOST`，失效显式上报，**禁止静默外推**。
  退化（输入点数不足、可观性不足）是显式降级理由，不是沉默接受的理由。
- **重定位**：启动时 `map → odom` 取单位阵，此初值仅适用于 `map` 与 `odom` 的原点和方向重合；
  已知出生点与该假设不符或定位丢失时，调用 `/localization/relocalize` 注入经核实的车体初值，
  状态机回到 `INITIALIZING` 直到收敛。自动全局重定位（ONNX Scan Context）为可选 P2，默认关闭。
- **动态物体**：配准残差聚类，输出质心/尺寸/点数/置信度，**无类别标号**；
  与「地图过期」通过持续时间、允许动态区域标注区分。聚类判「这帧点云还新鲜吗」用的是节点
  时钟上的收到时刻，与点云 header 的传感器时间戳无关（两者是不同时钟域，`decision.md` D51）。

## 目录布局

仓根**就是 colcon 空间根**，全部 ROS 2 包位于 `src/<package>/`，目录名与 `package.xml`
的 `<name>` 一致；C++ 小工具放 `apps/`、资产放 `data/`，不得出现 `tools/`。
完整骨架与命名后缀词表见 [`tree.md`](tree.md) 的「布局规则」「命名规则」，
CI 的 `dir-layout` 作业按同一规则校验。

## Package 布局

所有包均在 `src/` 下：

| package | 职责 | 是否依赖 ROS |
|---|---|---|
| `diesel_localization_core` | 位姿/健康状态机/位姿源仲裁/地图 manifest/几何，纯函数 | 否 |
| `diesel_localization_map` | PCD 先验地图、2D 栅格、PCL GICP 后端（内置 ICP 兜底）、残差聚类 | 否 |
| `diesel_localization_ros` | 节点、TF、QoS、消息/服务、map_server、适配器 | 是 |
| `diesel_localization_relocalization` | 全局重定位**骨架**（原 `_place`）：几何/接口已就位，ONNX 推理未实现，未被任何节点引用，属 P2 预留 | 可选 |
| `diesel_localization_bringup` | 三兵种 launch / params（`heavy.yaml` 为装甲兵种预留，2027 3v3 不使用） | 是 |

## 接口

### 话题

| 方向 | 名称 | 类型 | QoS / 频率 |
|---|---|---|---|
| 输入 | `/aft_mapped_to_init` | `nav_msgs/Odometry` | sensor_data / 100–200 Hz |
| 输入 | `/livox/lidar` | `sensor_msgs/PointCloud2` | sensor_data / 10 Hz |
| 输入 | `/localization/external_pose` | `geometry_msgs/PoseWithCovarianceStamped` | reliable（depth 20）/ 频率由上游决定 |
| 输出 | `localization/state` | `diesel_localization_ros/LocalizationState` | reliable, transient_local / 50 Hz |
| 输出 | `localization/map_meta` | `diesel_localization_ros/MapMeta` | transient_local / 1 Hz |
| 输出 | `localization/dynamic_obstacles` | `diesel_localization_ros/DynamicObstacleArray` | reliable / 10 Hz |

三路输入必须带非空帧名和合法非零时间戳（秒非负、纳秒小于 10⁹）。点云需包含单值 FLOAT32
的 x/y/z，字段不得重复、重叠或越界，宽高、点/行步长及数据长度必须一致；支持合法的行填充和
消息大小端。NaN/Inf 点跳过，若无有限 XYZ 点则整帧拒绝。里程计子帧不能为空，里程计及外部
位姿须为有限位置与可归一化的非近零四元数。校验失败记录原因并丢弃，不能刷新有效输入缓存、
量测/接收时间、预热或校正；里程计回调到达计数仍记录实际到达以支持超时归因。
后续合法输入按既有健康、恢复与显式重定位契约处理。

使用 `use_sim_time=true` 回放时，节点以 `/clock` 为量测共同时间基准，未建立正时钟前拒绝量测。
显式切换时钟源、ROS 时间向后跳变，或一次前跳达到正的 `lost_timeout_sec`，开启新的回放代际：清空
里程计历史、云缓存/配对队列、校正/人工种子/外部源、动态 TF 历史与滤波/预热状态，旧在途结果不得提交。
连续新有效量测按 `warmup_frames` 建立校正前，`pose_valid=false` 且停止发布校正 TF；静态外参与先验地图保留。
已有正时钟后的切段输入戳不得早于本节点观察到的新代际起点，亦不得晚于当前节点时间。首次建立正时钟前
没有旧代际，建立后沿用 C1/E2 的包围量测与 F3 的未来戳归因规则。新段 EKF 采用与节点首次启动相同的先验，
保持 D5 接纳/拒绝后的增益与协方差语义。回放端须先发布 `/clock` 并
保证旧段输入已停止；与新段数值戳重合的迟到 DDS 消息无法仅凭 header 判明来源。普通墙钟异常继续执行 F3/F6
失锁契约。TF 查询等待与云配对等待采用单调时间，暂停 `/clock` 时仍有界（`decision.md` D90）。
大前跳后尚无有效新段里程计或外部位姿时，状态保持 F3 的 LOST 与时钟跳变原因，保留上一量测诊断戳；
当前段里程计为空，旧戳不参与健康、配对或校正。收到有效新段输入后按启动契约重新预热。
点云沿用上游 `header.stamp` 作为配准、校正 TF 的量测戳，不重写为到达/处理时刻。C++ 诊断分记有效量测戳、
单调回调进入/处理完成、节点 ROS 接收与状态/TF 发布时刻；真实雷达云戳表示扫描首/尾或其它参考、实际 DDS 及
传感器时基和运动补偿须由驱动与实装录包证明。

同一回放代际内，同一路输入按量测戳去重，发布者变化不另开时间线。里程计保留首个有效同戳样本，
既有历史窗口内的迟到样本只用于补配对历史，实时里程计与 EKF 预测仍随新的量测戳推进。
点云迟到与重发不得覆盖更新的云、续期活性或重复触发配准。尚未消费且配对已过期的云可由同戳重发
触发原始点云重试配对，保留原载荷和活性时刻。雷达与外部位姿切源时，共用已接纳校正的量测戳下界，
迟到的外部量测不得使有效戳回退。
回调到达和处理统计继续反映实际活动，用于 F3 故障归因。跨 C2 代际同数值戳的来源隔离由回放上游负责。

`/aft_mapped_to_init` 的 `pose` 是 `odom → child_frame_id`：`child_frame_id` 等于
`base_frame` 时直接使用，否则按 TF 把安装外参换算进来（`decision.md` D37）；查不到 TF
就丢这一帧，不会拿单位阵冒充。

`/localization/external_pose` 是 `map → base_frame` 的量测，与配准结果同类：`pose_source`
为 `external` 时采用有效外部量测；为 `auto` 时在雷达点云断流超过 `lidar_timeout_sec`、雷达后端不可用或
已建立的雷达定位进入 `LOST` 时采用，
雷达恢复后位姿源自动翻回雷达（`decision.md` D38）。外部位姿没有可测的配准质量，
所以它不参与残差/内点率判据，健康状态只判它是否新鲜。注意它由本体/外部位姿模块提供，
不是本仓发布的。纯外部位姿模式不订阅里程计，只提供 `state`/`pose`；`auto` 接管时只有取得
外部量测同戳的规范化里程计，才发布 `map → odom`，见「TF」。

本仓自己发布的 3 个话题与 1 个服务都是**相对名**，由节点 namespace 决定全名：根命名空间下即
`/localization/state`，实机按 `/diesel/<robot>` 注入后为 `/diesel/sentry/localization/state`
（`foray_docs/diesel_naming_migration.md` §1.5）。**namespace 由装配仓（`diesel_robots`）在
include 本仓 launch 时用 `PushRosNamespace` 注入**，本仓的 `localization.launch.py` 不带
`namespace` 参数、自身处于根命名空间（`decision.md` D61）。上游话题（`cloud_topic` / `odom_topic` /
`external_pose_topic`）仍是绝对名参数，由 launch 覆盖；TF 帧名（`map` / `odom` /
`base_footprint` / `body`）不进 namespace。

`config_name` 选中的兵种配置按节点名读取各自的 `ros__parameters`，在根命名空间和外层注入
命名空间时均生效。文件无法读取或待启动节点缺少有效的参数映射时，launch 报错并停止启动。
兵种配置中的 `gicp_k_correspondences` 类型错误会在进程启动前报错。定位进程发现 ROS 参数类型
错误时以配置错误退出。正常退出和配置错误各结束一次启动，意外退出则按 2、4、8 秒退避重试，
用尽后记录错误并停止重启。关闭 launch 会取消等待中的重试，地图服务按自身生命周期运行。

### 服务

| 名称 | 类型 | 说明 |
|---|---|---|
| `localization/relocalize` | `diesel_localization_ros/Relocalize` | 注入 `map → base_frame` 初值（默认 `base_footprint`），状态机回到 `INITIALIZING` 直到收敛 |


`Relocalize` 当前仅支持 `MODE_GEOMETRIC`，`MODE_PLACE` 后端未启用，其他模式拒绝。
`initial_pose` 是 `map_frame → base_frame` 的车体位姿，位置单位 m，姿态用四元数；请求没有
header，调用方须确认地图原点、参考点和单位。有限非零四元数按既有转换规则归一化。零/近零或
无法归一化的姿态、非有限值、负方差、未加载地图或落在地图支持范围外的初值均拒绝，不改当前定位。
地图支持范围取栅格覆盖或 PCD 平面包围盒，边缘留配准创新与对应距离裕度。协方差暂不参与
人工初值融合。`accepted` 表示输入已接收，定位是否恢复仍由 `pose_valid` 和健康状态决定。
有效请求按节点时钟记录接纳时刻并重置预热、校正质量/有效戳和滤波历史；新请求替代前一请求，
此前在途结果和请求时刻及之前的云不能提交定位或累计预热。请求时刻须有同戳或连续双侧里程计，
按 `T(map←base)(request) · T(odom←base)(request)⁻¹ · T(odom←base)(cloud)` 传播到请求后的云戳。
雷达路径在请求时刻缺少配对时等待，不用单位阵或单侧里程计代替。等待从接纳请求的节点时刻起算，
达到 `lost_timeout_sec` 时进入 `LOST`，暂停的 ROS 时钟不累计等待时间。若时基不一致或无法取得该时刻里程计，
须补齐数据或在有证据的新时刻显式重发初值。`INITIALIZING` 的种子只是诊断位姿，TF 停发；
接管后的新外部位姿仍依既有 source 仲裁。人工重定位候选须落在地图支持范围，且与传播后的请求初值
及同一连续预热段的首次候选一致。局部搜索可继承原始合格候选，弱方向始终按原种子传播后的位姿
限制校正。比较在同一云戳和车体参考点进行，平移和旋转分别使用配准创新限值。
局部一致只证明种子附近的几何可配准。完全重复的结构可能同时支持多个位置，诊断报告种子局部一致及
全局歧义未验证，出生点与方向须由独立依据确认。

### TF

| 变换 | 发布者 | 频率 |
|---|---|---|
| `map → odom` | `diesel_localization_ros` | 20 Hz |
| `odom → base_footprint` | 独立里程计适配链（装配负责） | 上游频率 |
| `camera_init → aft_mapped` | `point_lio`（启用 TF 时） | 上游频率 |
| `base_footprint → lidar` | URDF / `robot_state_publisher`（静态） | — |
| `base_footprint → <里程计 child_frame>` | 本体侧（URDF 静态或仿真链） | — |

装配应在同一 TF 图中为每个子帧指定唯一父帧，每条边由一个发布者负责。ROS namespace 不改变全局
`/tf`、`/tf_static` 或消息里的帧名。多车复用帧名时，须把车内发布者、定位与消费者的两条 TF 话题
一起重映射到各车独立的图。需要共享 TF 图时，须由装配配置互不冲突的帧名并明确各边所有权。
定位节点按表发布校正，发布权冲突由装配检查；位姿健康状态不代替跨发布者检查。

`map → odom` 使用实际生成该校正的量测戳。雷达采用接纳云戳；`auto` 外部接管时用外部
量测戳处的里程计（同戳或双侧连续插值）计算校正。缺少匹配时外部 `state`/`pose` 照常
按新鲜度和健康状态发布，暂停 TF；该量测仍新鲜且仍由外部接管时可在迟到的包围里程计到达后
补发。外部 TF 不跨里程计断段。雷达恢复后须有可信雷达校正才重新发布雷达 TF。
状态与 TF 使用「健康契约」的同一发布判定，重复广播保留校正量测戳。
链路缺边时查询失败。零时刻查询返回链路的最新公共时刻；需要量测或当前时刻时须显式传入该戳。
即使零时刻查询成功，动态历史仍可能不覆盖指定时刻。静态外参不受动态历史窗口淘汰影响。

里程计 `Odometry.pose` 定义为 `header.frame_id → child_frame_id`。本节点的目标为
`odom_frame → base_frame`，按量测戳求 `T(odom←parent) · T(parent←child) · T(base←child)⁻¹`。
父系与 `odom_frame` 同名可直接使用；不同名称须有同戳独立 TF（可为经装配提供的恒等静态 TF），
或者由装配方确认原点、方向完全等价后显式设置 `odom_parent_alias`。若存在同戳独立 TF 优先使用其真实值。
只有配置的别名允许无 TF 时按恒等处理；其它缺变换帧丢弃并记录原因，不更新里程计历史或活性。
父、子 TF 都使用量测戳查询；里程计不阻塞等待未来 TF。输入 TF 缓冲过滤 `map_frame ↔ odom_frame`
校正边，禁止经本节点自身输出反推里程计。装配仍须确认其它变换来源独立。

固定版本 `point_lio` 的 `/aft_mapped_to_init` 是 `camera_init → body`，自身 TF 为
`camera_init → aft_mapped`。`body` 由本体侧提供 `base_frame → body` 外参；仿真装配曾使用恒等外参，
真实装配需独立确认。`camera_init` 与 `odom_frame` 的等价性不能由帧名推出；若配置为不同父系且无独立 TF，
原始 Point-LIO 输入将拒绝。接入方需要给出等价证据并配置别名，或提供独立父系变换/已转换的标准 odom 输入。
导航适配器若做非单位变换，应遵循其实际坐标口径，不能用恒等别名代替。实车静态 TF 与上游坐标原点待核实。

### 关键参数

以下两张表与实现**逐字对应**：`declare_parameter` 名字、默认值、`bringup/config/*.yaml` 键集合
三处必须一致。该约束由 CI 作业 `param-contract`（`scripts/ci/check_params.py`）看守，不一致直接红：
改动任一参数时，必须在同一提交内同步本表、`declare_parameter` 与兵种配置。
（历史：旧校验脚本随工具包删除后曾一度退回人工核对，`decision.md` D16；D18 以零依赖方式恢复。）
**本表是实现之外的唯一参数清单。**

三方一致只保证「声明没有漂移」，不保证「测试跑的是生产那一档」。后者由 CI 作业
`test-config`（`scripts/ci/check_test_config.py`）看守：**凡是兵种配置里写了非默认值的参数，
必须有至少一条具名测试覆盖它**；暂时补不上的要登记在该脚本的债务台账里，写明为什么测不到
与什么条件下必须补，且台账只许缩不许长（`decision.md` D63）。
这条约束的来历是 D62：`observability_ratio_threshold` 的代码默认值是 `0.0`（投影关闭），
只有 `sentry.yaml` 把它打开，于是全部节点用例都在投影关闭下跑，两个米级缺陷在盲区里活了 14 天。
生产值只在兵种配置里写一次，本段与测试用例都不复述具体数值（`decision.md` D64）。

#### 本地化节点参数（`diesel_localization`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `map_manifest` | `""` | 先验地图 `manifest.yaml` 绝对路径；为空时启动失败。由 launch 的 `map_manifest:=` 传入 |
| `config_source` | `""` | 实际读取的兵种 YAML 绝对路径与内容 SHA-256（`路径#sha256=<hex>`）；由 launch 注入并写入启动日志，用于追溯错误车型；不由兵种 YAML 提供，启动后只读 |
| `map_frame` | `map` | 地图坐标系名 |
| `odom_frame` | `odom` | 本节点规范化里程计父系名 |
| `odom_parent_alias` | `""` | 经装配确认与 `odom_frame` 完全等价的输入父帧名；空禁用，不能为 `map_frame` 或 `base_frame`，见「TF」 |
| `base_frame` | `base_footprint` | 机器人本体坐标系名 |
| `voxel_leaf_m` | `0.10` | 实时点云降采样体素（m） |
| `map_voxel_leaf_m` | `0.25` | 先验地图降采样体素（m） |
| `map_warmup_voxel_leaf_m` | `0.0` | 先验地图预热细化体素边长（m）。设为正数、细于主地图且启用可观测性时，可在粗图约束不足的正式预热中使用 |
| `residual_threshold_m` | `0.30` | 配准残差超过该距离的点判为残差（m） |
| `cluster_tolerance_m` | `0.30` | 残差点欧氏聚类容差（m） |
| `verify_map_hashes` | `true` | 加载地图时校验 SHA-256；由 launch 的 `verify_map_hashes:=` 覆盖 |
| `pose_source` | `auto` | `auto` / `lidar` / `external`。三份兵种配置都取 `auto`：有雷达就用雷达，雷达断流期间自动翻外部位姿；`lidar` 禁用外部回退，`external` 恒用外部位姿（本仓未随附该配置） |
| `ok_mean_residual_m` | `0.15` | 进入 `OK` 的平均残差上限（m）。不能低于先验地图自身离散度：0.25 m 体素图即便配准完全收敛，实测残差也有约 0.10 m（见 `decision.md` D22） |
| `degraded_mean_residual_m` | `0.30` | `DEGRADED` 可接受的平均残差上限（m） |
| `ok_inlier_ratio` | `0.55` | 进入 `OK` 的内点率下限 |
| `degraded_inlier_ratio` | `0.35` | `DEGRADED` 的内点率下限 |
| `lost_timeout_sec` | `1.0` | 无有效配准超过该时长进入 `LOST`（s） |
| `odom_timeout_sec` | `0.5` | 里程计断流超过该时长进入 `LOST`（s） |
| `lidar_timeout_sec` | `0.2` | 点云断流超过该时长即视为无有效配准（s） |
| `odom_max_linear_speed_mps` | `2.5` | 连续性保护的车体平移速度上界（m/s） |
| `odom_max_angular_speed_radps` | `12.6` | 连续性保护的车体最短弧角速度上界（rad/s） |
| `odom_translation_slack_m` | `0.05` | 每项连续性判据外加的平移量测容差（m） |
| `odom_rotation_slack_rad` | `0.12` | 每项连续性判据外加的转角量测容差（rad） |
| `odom_motion_window_sec` | `0.4` | 里程计短窗时长（s）。长窗为其两倍，速度趋势比较使用相邻两个至少半短窗长的区间 |
| `odom_max_linear_acceleration_mps2` | `10.0` | 里程计窗口平均平移速度变化率上界（m/s²），另按窗口长度计量测容差 |
| `odom_max_angular_acceleration_radps2` | `40.0` | 里程计窗口平均最短弧角速度变化率上界（rad/s²），另按窗口长度计量测容差 |
| `weak_geometry_max_translation_m` | `0.35` | 未恢复约束的单方向累计平移或平面净位移上限（m） |
| `weak_geometry_max_rotation_rad` | `0.35` | 未恢复约束的单方向累计航向或净航向变化上限（rad） |
| `weak_geometry_max_motion_sec` | `1.0` | 单一弱方向累计活动时长上限（s），按实际运动的弱方向比例计入 |
| `planar_observability_min_fraction` | `0.5` | 驱动平面组合方向上的最低可观子空间占比，允许范围 `(0,1]` |
| `registration_trace_enabled` | `false` | 保存最近消费帧的扩展 C++ 诊断，并在 DEBUG 级别输出逐帧记录 |
| `max_extrapolation_sec` | `0.5` | 雷达校正量测允许合成当前位姿的最长时间（s），同时要求输入新鲜且未失锁 |
| `max_registration_translation_m` | `0.75` | 稳态配准相对预测的平移变化上界（m） |
| `max_registration_rotation_rad` | `0.6` | 稳态配准相对预测的最短弧转角上界（rad） |
| `warmup_frames` | `3` | `INITIALIZING → OK` 所需连续合格帧数（见「健康契约」） |
| `recover_frames` | `3` | `DEGRADED → OK` 所需连续好帧数 |
| `align_max_iterations` | `10` | 配准后端（默认 PCL GICP）最大迭代次数 |
| `align_max_correspondence_m` | `0.5` | 配准后端最大对应点距离（m） |
| `gicp_k_correspondences` | `20` | GICP 协方差近邻数（启动时配置，整数范围 3..INT_MAX）。源点云最终裁切、降采样后的点数与降采样后的目标地图点数都不得低于该值。整数越界时禁用 GICP，有效先验地图仍允许 `external` 或 `auto` 接纳符合契约的外部位姿。无可用位姿源时雷达路径报告失效。内置 ICP 忽略该选项的取值范围 |
| `fov_horizontal_deg` | `360.0` | 水平视场开口角（度）。`360` 表示不裁切；小于 `360` 时先按量测戳将点云转换到 `base_frame`，以车体前向为 0° 裁切后再降采样、配准（见 `decision.md` D23/D87） |
| `fov_vertical_deg` | `180.0` | 垂直视场开口角（度），在 `base_frame` 内计算。`180` 表示不裁切 |
| `fov_center_yaw_deg` | `0.0` | 视场中心相对 `base_frame` 前向的偏航（度），用于把裁切窗口转向感兴趣方向 |
| `observability_ratio_threshold` | `0.0` | 点面残差信息矩阵归一化特征值阈值，兼作可观测性总开关。`0` 表示关闭方向投影和弱几何预算 |
| `min_source_points` | `0` | 单帧源点数下限，低于即降级为 `DEGRADED(insufficient source points)`。`0` 表示不设下限 |
| `max_unobservable_dofs` | `6` | 允许的不可观自由度上限（0..6），超过即降级为 `DEGRADED(insufficient observability)`。`6` 表示不启用 |
| `profile_enabled` | `false` | 分段耗时及点数统计开关：每至少 5 s 单调时间输出实际配准尝试的平均耗时、配准率与点数漏斗。默认关，关闭时不累加、不输出统计（`decision.md` D25/D88） |
| `filter_enabled` | `false` | 融合层 6 维 EKF 开关。`false` 时位姿更新与未引入滤波时逐字节一致（见 `decision.md` D24） |
| `filter_measurement_noise_m` | `0.05` | EKF 平移量测噪声标准差（m）。默认取 0.25 m 体素先验图静止配准误差的实测值（D22/D26） |
| `filter_unobservable_noise_scale` | `10.0` | EKF 对不可观方向的量测噪声倍数（标准差倍数），决定该方向权重有多小；权重本身另有 1 % 硬上限，不随外推时间回升（`decision.md` D46） |
| `min_cluster_size` | `5` | 有效残差簇的最小点数 |
| `max_cluster_size` | `500` | 有效残差簇的最大点数（更大视为地图差异） |
| `state_rate_hz` | `50.0` | `LocalizationState` 发布频率（Hz） |
| `tf_rate_hz` | `20.0` | `map → odom` TF 发布频率（Hz） |
| `align_rate_hz` | `5.0` | 常规配准频率上限（Hz） |
| `align_weak_burst_rate_hz` | `0.0` | LiDAR 正式预热或已跟踪的弱平面约束段可启用的配准频率上限（Hz，最高 20）。不高于常规频率时沿用常规调度。只在云与里程计已严格配对、时效合格且弱预算未耗尽时加密取样。最近合格弱观测之后，最多继续两个里程计运动窗口 |
| `obstacle_rate_hz` | `10.0` | 动态物体话题发布频率（Hz） |
| `cloud_topic` | `/livox/lidar` | 输入点云话题 |
| `odom_topic` | `/aft_mapped_to_init` | 输入里程计话题 |
| `external_pose_topic` | `/localization/external_pose` | 输入外部位姿话题 |

点数与耗时的统计以同一实际被配准后端消费的点云为样本：`input` 是合法消息的声明点数，
`raw` 是解码后的有限 XYZ 点数，`crop` 是车体系裁切后点数，`voxel` 是降采样后点数，
`align_source` / `align_target` 是后端实际源/靶点数。未配对、被覆盖、无效或裁空的输入
不混入窗口分母；已计算但未接纳校正的配准仍计一次计算。窗口配准率以实际配准次数及单调
时钟窗口时长计算；最近一次消费帧的量测戳和窗口计数可用于诊断。

逐帧诊断记录裁切前、裁切后与体素点数，配对、单槽覆盖与等待过期的累计数，以及实际消费的单调时钟。
弱几何加密和常规配准共用最新的单个已配对云帧。细图诊断记录实际靶点数、靶图准备耗时及两次
可观测性结果。配准耗时包含该云戳的后端尝试，正式预热只按独立量测戳计票。

#### 地图服务节点参数（`diesel_map_server`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `map_manifest` | `""` | 先验地图 `manifest.yaml` 绝对路径；由 launch 的 `map_manifest:=` 传入 |
| `verify_map_hashes` | `true` | 加载地图时校验 SHA-256 |
| `config_source` | `""` | 实际读取的兵种 YAML 绝对路径与内容 SHA-256；由 launch 注入并写入启动日志，启动后只读 |
| `publish_rate_hz` | `1.0` | `/localization/map_meta` 重复发布频率（Hz） |

> 阈值均以 2027 赛季 12 m × 8 m 场地与 MID360 噪声水平为初值，
> 赛前用录包标定后写入 `bringup/config/*.yaml`，**魔法数字必须注明来源**。
> 兵种配置只需给出「非 launch 提供」的那些参数；`map_manifest`、`verify_map_hashes` 与 `config_source`
> 由 launch 参数注入，优先于兵种配置中的同名值。
>
> 定位节点的 `有效时限`、`有效判据`、`配准后端` 三条启动日志及地图服务的 `配置来源` 日志，
> 末尾都带 `node=<运行时全名> config_source=<实际 YAML 路径#sha256=...>`。`node` 用于核对
> 命名空间，`config_source` 用于把错误车型追溯到实际安装配置；期望车型必须由集成方或
> 其他独立装配证据给出，不能凭文件名或参数值推断，本节点只报告实际来源。

## 地图

3D 先验点云（PCD）与 2D 栅格（PGM/YAML）由**同一次建图**投影得到，
**同源、同坐标系、同原点**。地图不入 git，按 manifest 版本化分发。
建图与地图校验工具**不在本仓**（`decision.md` D16），本仓只按下列契约加载地图。

```yaml
# manifest.yaml 示例
version: "2027.1"
frame_id: "map"
origin: [-6.0, -4.0, 0.0]   # 2D 栅格左下角在 map 系的位置 [x, y, yaw]
resolution: 0.05
width: 240
height: 160
pcd: "map.pcd"
grid: "map.pgm"
pcd_sha256: "<sha256>"
grid_sha256: "<sha256>"
created_at: "2026-10-25"
source: "RMUL 2027 field survey"
```

坐标系约定：`map` 原点为**场地中心**，`+X` 红方 → 蓝方，`+Y` 红方左侧，`+Z` 向上。
2D 栅格的 `origin` 是左下角像素在 `map` 系的位置，`resolution` 单位为 m/px。

加载器把 PCD 头当不可信输入：点数上限 2×10⁷、数据上限 512 MiB、单字段 ≤ 32 字节，
头部畸形或声明与实际不符一律加载失败并进入「地图不可用」——**宁可启动失败，也不静默
接受半张地图**（`decision.md` D41）。

ascii 段里字段数不足的行、以及 x/y/z 为 NaN/inf 的点会被跳过（这类行本来就不是有效点）：
装载仍然成功，但跳过行数会记进 `PcdLoadResult::skipped_lines` 并在装载时 **WARN 出来**
（`decision.md` D54）。「地图比声明少几个点」不能是没人知道的事实。

## 健康契约

| 状态 | 条件（持续去抖） | `pose_valid` | 下游行为 |
|---|---|---|---|
| `INITIALIZING` | 启动/重定位后，尚未连续收到 `warmup_frames` 帧合格量测 | `false` | 不得用于决策，等待 |
| `OK` | 量测达到下文的健康质量条件 | `true` | 正常消费 |
| `DEGRADED` | 残差或内点率超出 OK 边界但在 `degraded_*` 内、配准拒绝、弱几何、点云断流 > `lidar_timeout_sec`，或已耗尽可信外推预算且仍在等待新校正；断云按生效时限与状态周期检查 | 由发布判定决定 | 位姿有效时降级消费，无效时停止消费 |
| `LOST` | 连续 `lost_timeout_sec` 无有效配准，或雷达路径 odom 断流 > `odom_timeout_sec`，以及下述其他明确故障 | `false` | 停止消费，显式失效 |

配准量测接纳要求后端已收敛，位姿、fitness、平均残差及内点率均有限，残差非负、内点率在有效比例范围，
并满足 `degraded_mean_residual_m` 与 `degraded_inlier_ratio` 的边界（等于阈值允许接纳）。
满足接纳边界的雷达帧还需同时满足平均残差 ≤ `ok_mean_residual_m`、内点率 ≥ `ok_inlier_ratio`、
配准源点数 ≥ `min_source_points` 及不可观自由度数 ≤ `max_unobservable_dofs`，才累计连续预热。
未达预热质量的帧清零连续计数；合格候选只为后续配准提供预测，完成预热才提交可信校正。
启用可观测性时，连续预热还受下文弱方向预算约束。弱约束但满足预热质量的静止或短程候选
完成预热后以降级位姿发布。无有效点面约束的候选拒绝。可观测性关闭或使用外部位姿时，诊断
记录可观测性未评估。
启用局部细化时，细图按同一张先验 PCD 和当前同戳配准预测准备。源点云仍只使用显式视场内的
实际观测。细图候选需要自己的残差、内点比例和方向约束通过原预热门槛，随后照常执行时效、
重定位、连续性和运动边界检查。无已配对的显式几何种子时，细图还需独立满足平面几何门槛。
稳态跟踪还检查配准解相对预测的平移及最短弧旋转。拒绝的量测不进入位姿及 EKF 量测更新，
历史可信校正、对应的里程计、代际和配准校正戳保持原样。

一帧配准满足原质量与平面可观性要求、其运动方向与里程计相反，且这个方向的外推
超过原里程计平移容差时，先降级并扩大对应协方差。连续两帧此类配准若在同一平面方向上均与里程计运动相反，
该方向视为里程计外推风险。另一路检查连续充分约束配准与里程计之间的持续漂移。
从合格配准开始，每隔至少半个 `odom_motion_window_sec` 取下一份合格配准，间隔超过一个窗口
则重新起算。任一不合格观测中断尚未确认的证据。相邻两个区间只共享端点，每段用区间起点的
配准与里程计航向差将配准位移转入固定里程计平面，与同戳里程计位移作差。两段残差方向余弦至少为
0.5 时，沿残差和方向分别检查两段的投影。每段投影须同时超过 `odom_translation_slack_m` 和
该段两端点面残差噪声尺度的平方和开根值，才对该方向采用相同的外推保护。噪声尺度缺失、
非正或非有限时中断这一路未确认的证据，不影响原方向冲突检查及已确认的保护。
此时状态降级并扩大该方向的协方差，独立校正锚不向前推进。该方向自实际校正以来的外推
超过原里程计平移容差后，状态标记位姿无效并停发校正 TF，直至连续两份新的独立配准重新支持该方向的运动。
此项失效独立于硬里程计断段，断段仍须按原显式重定位和预热契约恢复。

连续性保护在归一化到 `base_frame` 后按不同量测戳检查相邻运动、短长窗口累计运动、最近接纳校正
到当前里程计的净运动。运动预算取对应速度上界乘 ROS 量测间隔，再加量测容差。速度趋势比较相邻
时间窗的三维位移与最短弧转角所得到的平均速度，允许随车体转向、坡度和倒车改变运动方向。
车体启停和加减速按速度变化率上界及量测容差检查。重复或乱序消息
不推进窗口；用于配对的历史禁止跨里程计断段插值。明显突跳、里程计断段或超出锚点运动范围时，已建立的
雷达位姿立即 `LOST`，状态不再输出有效位姿，同时停止校正 TF；恢复沿用显式重定位和新一轮预热。
首次启动仍可自主预热。运动及创新参数为启动时只读，阈值和时长须为有限正数，容差允许非负有限值。

启用可观测性时，点面约束在注册车体位置分解，角度以固定一米参考半径换算为等效弧长。
校正投影、滤波特征基与车体前向、横向及航向监控共用这套基。运动预算用于计算失效边界。
投影仅对同量测戳猜测到原始候选的修正量实施。
相对较弱的特征方向可由跨帧的空间点面证据补足。局部面片使用稳健残差和均衡权重，候选须在相邻
去重帧均有可用约束，并检查两帧原始位姿的物理可达性、相对前帧的创新和历史独立校正。已接纳且
满足预热质量的候选才能为后帧提供空间证据。若合格帧的部分创新被投影舍弃，保留空间支撑供下一帧
复核，创新参照仍为实际采用的校正。平面仍弱时，预热使用复核前的
六维弱方向数，保留原质量门槛。几何充分的已提交帧可刷新独立约束锚点。
刷新还要求达到完整预热质量，接纳为降级的配准仅更新普通校正。
若原始候选与实际投影结果在平移或航向上的差超过里程计量测容差，该差的方向也视为弱。常规强
方向使用滤波前口径，依赖跨帧补足的约束还检查实际滤波校正。
里程计每次增量按当时的弱子空间投影到固定里程计平面，累计平移、转角及弱方向活动时长。
滚动长窗内持续重复、当前帧仍支持的独立约束，可释放所覆盖方向的已有消耗。未被重新约束的方向
保留已有消耗。预算按任一方向的最大累计暴露检查，同时检查弱方向净平移和净航向。
超出位移、转角或活动时长中任一预算时，立即发送 `DEGRADED` 且 `pose_valid=false`，同时停发
校正 TF。预算以内的弱几何位姿为 `DEGRADED`，置信度按降级口径，协方差反映可观测性。
弱方向累计路程和时长使用有符号位移回差。静止抖动在量测噪声带内不产生累计，超出噪声带的
往返运动仍计入，并始终检查未经回差的弱方向净位移和净航向。新发现的弱方向立即纳入累计；先前的弱方向与
已有消耗须由连续合格、实际采用的同方向约束解除。
预算耗尽后以触发失效的里程计量测戳为恢复边界。边界之后的合格配对云可独立暂存空间证据，供相邻云复核。
质量达到要求并有空间支撑的边缘几何可先留下证据，待相邻帧实际复核后再判断是否达到自由度与平面约束门槛。
只有连续两帧达到完整预热质量、平面几何充分，才解除输出限制、共享状态和 TF 判定，并刷新独立约束锚点。
独立外部位姿可按既有仲裁方式接管。因弱预算耗尽而接管后，外部位姿持续有效时仍可发布，收到连续两帧
符合接纳及独立几何条件的雷达候选后启动返切预热。同源的连续外部位姿更新可与恢复观察并行；返切预热的
量测顺序始终以已采用的最新外部校正为下界。新回放、里程计断段及人工重定位按其代际重建弱方向跟踪。
已成功初始化的雷达路径从最近一次有效量测实际接纳时刻计 `lost_timeout_sec`（达到时限即失锁），
即使点云与里程计仍到达而一直无配准结果，也由状态定时器检查；晚到的配准不能跨已届满时限恢复。
在里程计持续新鲜且可信校正仍在外推预算内时，短点云断流或单帧拒绝可短时 `DEGRADED` 有效，
沿用该校正的量测戳、置信度为 0、协方差按未知质量填写。连续两帧拒绝或校正量测超过外推时限即无效，
直到新的可信接纳；持续不恢复则沿用失锁时限。里程计过期立即失效。ROS 时间暂停时健康超时不随墙钟累计。
C++ 诊断和 DEBUG 记录发布及量测时间、代际、配准创新、校正戳、点数、残差、内点率和失效原因。
启用 `registration_trace_enabled` 时，另记录初始猜测、原始后端候选、投影参考、方向投影后、滤波后及实际提交的
车体位姿，按云戳在 map 系表达为 `[x y z qx qy qz qw]`。各阶段未产生结果时记录为空。
同时记录接收、配对与派发时刻、预热计数、逐帧后端及几何分析耗时、统一特征谱、车体方向约束占比、空间支持区域、稳健残差、跨帧复核参考戳和通过方向、
超容差的未投影创新、运动窗口、弱方向预算、种子一致性和独立约束是否刷新。
独立约束戳供诊断使用，公共 `age_sec` 与校正 TF 保留各自既有时间语义。告警按 ROS 时钟限频。

`LOST` 的里程计判据使用最新有效量测戳，`reason` 同时区分独立观察到的时序证据（D76）：
`no odometry received`（从未观察到回调）、`no valid odometry`（尚无有效量测）、
`odometry stale: <age>s (no samples)`（单调时钟上回调停止超过时限）、
`odometry stale: <age>s (processing backlog <lag>s)`（近期回调内处理延迟超限）、
`measurement stamp stale; callback recent/arrival unknown`（量测过期但近期有回调或缺少到达证据），
以及未来戳或节点时钟与单调时钟经过时长明显不一致。回调停止只说明本节点观察范围内无新回调，
无法区分上游断发、传输延迟和执行器回调前的排队。单调接收/处理时刻、量测戳和处理时节点时钟
分别记录；历史消息年龄峰值仅统计，不参与归因。已处于里程计超时 LOST 时可更新诊断原因，恢复仍依显式重定位。

`DEGRADED`/`OK` 的残差与内点率判据只适用于带配准质量的位姿源；外部位姿没有可测质量，
在有外部位姿的配置里健康状态只判新鲜度，`confidence` 按状态给 0.5/1.0（`decision.md` D38）。
外部量测戳以节点时钟为准，须严格递增、处在 `odom_timeout_sec` 的新鲜窗口内，
每帧只计一次预热或恢复。当前外部校正过期且无其他可用来源时，下一次状态发布进入
`LOST`，来源为 `UNKNOWN`，`pose_valid=false`、`confidence=0`，并保留上次量测时间用于诊断。
启动期断流后重新连续预热，曾成功进入 `OK` 的节点按下文 `LOST` 恢复策略处理（`decision.md` D69）。
`auto` 从健康的外部来源返回雷达时，从实际消费首个新鲜、严格配对且点数满足后端和预热要求的雷达量测起重新预热。
参与正式预热的云戳须严格晚于当时最新已接纳的外部校正。如果外部持续更新，已配对的两帧连续合格雷达观察
可以先启动返切，之后再从更晚的雷达量测开始累计预热。对普通或弱预算后的返切，若云在等待里程计配对时收到
戳严格晚于该云的外部校正，该云不能用于判定返切。切换前健康外部位姿继续更新状态，并按同戳里程计和新鲜度契约发布 TF。
进入雷达预热后，里程计硬断段清除已经累计的预热帧，新连续段须重新预热。
如果弱预算接管后发生里程计硬断段，已建立的雷达路径仍须显式重定位或开启新回放代际才能解除失锁。

地图不可用是 `LOST` 的另一条成因：`map_manifest` 未设置、sha256 校验失败、点数超限或
加载异常，都会把状态锁进 `LOST`，reason 以 `map unavailable:` 开头。此时 `map → odom`
**一帧都不发**（`decision.md` D36）。先验地图在节点构造时一次性加载；地图文件补齐或修复后
需重新启动节点以重新校验和加载，再按预热规则恢复。

启动期尚无有效里程计或点云（纯外部模式尚无外部位姿）时，状态说明当前缺失前提，沿用
`lost_timeout_sec` 等待，超时明确进入 `LOST`。启动期的里程计/TF 失效清除此前预热计数；
首次成功前仍可由连续 `warmup_frames` 帧合格量测恢复。`INITIALIZING` 报告当前等待原因或
预热进度，`LOST` 原因沿用健康/F3 约定。C++ 诊断补充首次启动失效原因、当前等待原因和
实际连续合格帧数/要求帧数；启动质量警告同步给出进度，区分配准拒绝和满足接纳边界但未达预热条件，
并标出失败判据的量测值及阈值。该诊断记录最近一次启动或重定位预热期间的量测资格信息，
外部位姿预热时标明可观性未评估；进入 `OK` 或初始化超时进入 `LOST` 后保留供排查。
人工重定位和回放切段清除上一轮诊断。
地图缺失时外部位姿同样不能建立有效校正。
未初始化期间 `pose_valid=false`，不广播 `map → odom`（D79）。

点云与里程计子帧的外参 TF 故障独立记录，只由对应路的有效输入（含与 `base_frame` 同帧）清除。
雷达路径有任一路故障即进入 `LOST`，`reason` 以 `tf unavailable:` 开头并列明仍未恢复的路、帧与
TF 原因；两路错误及首次启动失效可在 C++ 诊断中核对。故障前的在途/待配准帧不参与故障后的
预热或校正。两路恢复后仍按首次成功前的连续预热或成功后的显式重定位契约处理（D80）。
纯外部位姿的 state 仍独立于雷达 TF，但未恢复的里程计子帧 TF 故障禁止广播 `map → odom`。

算法路径（配准、残差聚类、可观测性）与里程计、点云、发布路径必须分属不同回调组并跑在
多线程执行器上：5 Hz 配准单帧可达上百毫秒，任何让里程计回调排队的实现都会把积压误报成
`odometry stale`（`decision.md` D30、D50）。

`LocalizationState` 的字段：`header`（`stamp` 为状态快照时刻）、`pose`（`map → base_frame`）、
**`pose_valid`**、`confidence`、`age_sec`（距上次有效配准）、`state`、`source`、`reason`。

**位姿消费约定（强制）**：下游**必须**检查 `pose_valid`、状态快照戳和量测年龄 `age_sec`。
`pose_valid=false` 时，`pose` 仅供诊断，不得用于闭环控制、路径规划或决策。停止广播后，下游 TF
缓存仍可返回旧校正，使用 TF 的消费者也须执行相同的检查。

**协方差契约（强制）**：`pose.covariance` 是 6×6 行主序（`x, y, z, rotX, rotY, rotZ`），
只填对角——配准残差没有给出方向间的相关性。对角按最近一帧的残差与内点率给：位置方向
σ = `max(残差, 1 cm) / sqrt(内点率)`，姿态方向 σ = 位置 σ / 1 m 杠杆；该帧不可观的自由度
再按 `filter_unobservable_noise_scale` 的平方放大。特征方向不等于 XYZ/旋转坐标轴：对角方差按
不可观特征子空间在各坐标轴上的投影平方和加权膨胀（完全不可观轴保留原平方倍数）。融合启用时
弱方向增益上限在与几何投影一致的特征基和旋转原点内执行（`decision.md` D89）。
对有配准质量且状态为 `OK` 的雷达位姿，若连续四个实际提交的独立强约束校正支持同向漂移，
对外推部分另计平面不确定性。四个校正须在一个 `odom_motion_window_sec` 内，相邻间隔至少为
窗口的八分之一。用每段起点的航向差将同戳里程计位移转到地图坐标系，再从配准位移中扣除。
三段残差分别与总残差的方向余弦均须至少为 0.5，沿总残差方向的最小投影速率乘总时长须超过
里程计平移容差和首末点面噪声尺度的平方和开根值。以此最小速率沿总残差方向乘
**当前位姿所用里程计量测戳与校正戳之差**，得到附加误差向量（米）。将其分量平方分别加到
地图 X、Y 对角方差，非对角仍为零。置信度乘以调整前后平面方差和之比的平方根。
每次从原质量重新计算，不因重复发布累积。该分数用于相对降权，不是校准概率，不能替代有效性检查。

**没有任何配准质量时（从未配准、
`INITIALIZING`/`LOST`、外部位姿源）对角写 1e3，绝不写 0**——0 方差在
`PoseWithCovariance` 里等于「无限权重」，会把未知量伪装成绝对真值（`decision.md` D43）。
按协方差加权的下游可以据此降权，但**不得**把它当成「位姿一定可用」的判据——那是
`pose_valid` 的职责。

## 依赖

| 类型 | 依赖 |
|---|---|
| **自研仓** | X2（diesel_interfaces）· L1（diesel_platform）· L2 |
| **第三方** | Eigen3 · yaml-cpp · PCL（GICP 默认后端，必需，≥1.10）· point_lio（pin）· ONNX Runtime（可选，默认 OFF） |

- `point_lio` 以独立进程运行，按 `diesel_ws` 的 pin 构建；本仓只消费其话题。
- PCL 由 `package.xml` 的 `libpcl-all-dev` 经 rosdep 安装，是默认配准后端 GICP 的依赖；
  `colcon build --cmake-args -DDIESEL_WITH_PCL=OFF` 退回内置点到点 ICP（精度较低，仅用于
  无 PCL 的最小构建与降级排查）。这是**编译期**选择，不做运行时静默回退：
  找不到 PCL 时 configure 直接失败，而不是悄悄换成另一个后端（decision.md D21）。
- `ONNX Runtime` 仅 `diesel_localization_relocalization` 使用，`DIESEL_WITH_ONNX=ON` 时编译。
- 验证过的构建环境是 Linux（ROS 2 Humble；CI 用 `ros:humble` 容器）。Windows 上
  `scripts/ci/` 的五道门禁与 pytest 自检可以正常跑（`.gitattributes` 已把检出换行钉成 LF，
  门禁按字节判 CRLF，不依赖平台的换行翻译），但 **ROS 2 + PCL 的 Windows 构建从未验证过**；
  要在 Windows 上试，先用 `-DDIESEL_WITH_PCL=OFF` 把 PCL 摘掉，别一上来就卡在找 PCL。

## 纪律

- **场地坐标系原点全队统一**，对齐规则定义的场地原点（**不是**机器人启动位置）——这是机间共享坐标的前提
- 2D 栅格与 3D 点云**必须同源同坐标系**，否则态势融合无法工作
- 需区分「**地图过期**」与「**动态物体**」：残差聚类 + 持续时间判定 + 先验「允许动态区域」标注
- 已删除：`terrain_analysis` / `terrain_analysis_ext` / `IntensityVoxelLayer` / `pointcloud_to_laserscan` / 在线 SLAM

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `diesel_interfaces` · `diesel_platform` |
| **下游**（谁依赖本仓） | `diesel_vision` · `diesel_navigation` · `diesel_decision` · `diesel_robots` · `diesel_ws` |

## 已知缺口

**本仓已知的行为缺口**（细节与待修清单见 [`plan.md`](plan.md) 的「模糊点与待确认项」，
这里只写下游需要知道的契约边界）：

1. **`diesel_localization_relocalization` 不可用**：全局重定位只有接口骨架，推理未实现，
   也没有节点引用它；当前的重定位手段只有 `localization/relocalize` 服务注入初值。

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)
