# 通用抓取实现与契约说明 · v0.2

依据用户提供的《Robonix 机械臂操作栈整改方案》，重点对应 §3–8；原始 PDF 不随源码分发。双臂、手势、VLA 保持独立；本文只实现抓取与放置栈。

## 1. 分层与包边界

```mermaid
flowchart TD
  Pilot[Pilot 一次规划组合流程] --> Executor[Executor 顺序执行并自动等待]
  Executor --> Pick[skill.pick]
  Pick --> Detect[service.object_detect_for_arm]
  Pick --> Grasp[service.grasp_planning]
  Pick --> Motion[service.arm_manipulation]
  Pick --> Tool[gripper / hand 原语]
  Detect --> Camera[camera 原语]
  Motion --> Model[robot_description 原语]
  Motion --> Arm[arm 原语]
  Config[部署配置 / URDF / 标定 / 工位] -.-> Detect
  Config -.-> Grasp
  Config -.-> Motion
  Config -.-> Pick
```

通用实现位于 syswonder 下四个独立的 service/skill 仓库，每包自带私有工具代码、入口与依赖。Nova2 本体持有设备原语、模型和实际工位配置，通过远程 URL 与 v0.2.0 标签引用；首次 build/boot 克隆至本体 rbnx-boot/cache，无需共享父目录源码。四个共享包中的任务、检测、规划、运动和工具模块 不引用厂商 SDK，不按型号分支。厂商 SDK 位于各设备原语中。

独立仿真本体的 MuJoCo 原语可提供实际动力学、相机与传感反馈；它们不随这四个共享包分发。算法服务中的 `robot_model.py` 将 MuJoCo 用作通用模型/碰撞计算库，不访问模拟器的控制对象。

## 2. 任务入口

| 接口 | 输入 | 完成语义 |
|---|---|---|
| `pick` | `object_description, request_id, profile_id`，可选 `completion_mode` | 获取新观测、选择候选、闭合与撤离；按部署策略可继续放置/回位 |
| `place` | `destination` 或 `pose_json`，以及 `request_id, profile_id`、可选 `completion_mode` | 持物验证、释放确认、可选撤离与配置的回位 |
| `home` | `request_id, pose_name` | 到独立配置的命名位；不附带开合动作 |
| `status` | `operation_id`；空值取最近操作 | 返回状态、阶段、历史、候选拒绝原因和实测结果 |
| `cancel` | `operation_id` | 请求取消；实际运动停止确认后才结束，不能把停止 ACK 当作实际停止 |

前三者异步返回 `operation_id`。同一 `request_id` 和参数重放返回同一操作；参数不同则拒绝。状态包括 `QUEUED/RUNNING/CANCELING/SUCCEEDED/FAILED/CANCELED/OUTCOME_UNKNOWN`。进程重启不重放未结束动作，改为未知结果。

异步控制面按 Executor 约定声明 `{pick,place,home}/status` 和 `/cancel`，响应顶层带 `run_id/state/detail`。run_id 等于 operation_id；旧 result_json、operation_id 查询保留。外层 QUEUED→PENDING、CANCELING→RUNNING、OUTCOME_UNKNOWN→FAILED；原始状态及错误完整保留在 result_json。初始请求拒绝使用 MCP 错误，不允许 Executor 把旧任务误当作新任务。

公共包关闭自动后续动作时，抓放请求由 Pilot 一次提交 `sequence(pick, place)`；Executor 自动等待并顺序执行。根据后续需求新增部署级 `auto_place/default_place_destination/auto_home`：Nova2 开启后一次普通 pick 会在同一个操作内完成抓取、默认放置、归位，任务结束前始终保持 RUNNING。技能内部直接衔接后续动作，无需再等 Executor 轮询或 Pilot 推理；核心自身的 2 秒轮询未改。失败/取消/未知结果阻断后续步骤，completed_steps 保留部分完成事实，不因后续失败重抓。

调用级 `completion_mode` 省略/空/configured 时应用部署策略，manual 时禁用自动后续动作，供 Pilot 明确编排不同目的地、只抓持物、持物回位等请求；避免自动放置后再显式放置，或自动归位后再显式归位。只开启 auto_home 时，所选 profile 必须 allow_home_with_object=true，否则在使能/闭合前拒绝。自动放置后 holding=RELEASED，原始抓取结果留在 pick_result；final_pose 指向流程最终位置。独立 place 也可按 auto_home 回位。

诊断接口 status/cancel 接受 run_id 或旧 operation_id，子契约共用同一个 MCP 工具，不重复注册同名函数。新 completion_mode 是可选参数，旧调用省略仍可用；历史请求重放不会触发新增后续动作。

`destinations()` 在启动前只读查询地点、别名、释放规则及 automatic_actions 策略。Nova2 的 `pick.config.destination_aliases` 将“白色盒子”“白色箱子”映射至“白盒子”；实际坐标/释放高度仍在 `config/grasp/place_locations.json`。Pilot 无需持物后再逐层翻找配置。

`place` 优先解析配置地点；显式 SI 位姿适合已知坐标和堆叠槽位。未配置的目标描述只有在 profile 配置 `placement.release_offset_m` 时才启动视觉定位，避免猜测释放高度。

堆叠、分拣、抓后返回、连续搬运通过基本操作组合保留。Pilot 可以规划确定的调用序列。组合过程中任一步失败即结束，不继续释放。它们不作为另一套硬件绑定抓取技能。

## 3. 配置维度

| 维度 | 已实现值 | 含义 |
|---|---|---|
| `localization` | `planar / rgbd` | 固定平面标定，或配准深度与相机外参 |
| `geometry` | `rectangle / fixed_pose / envelop / surface / support_plane` | 平面特征；示教手型包络；可见平面拟合；物体外围承托面拟合 |
| `approach.mode` | `vertical / direction / surface_normal` | 垂直、指定基座方向、所拟合法向 |
| 末端 | `gripper / hand` | 自适应夹持，或命名关节手型及分阶段闭合 |
| 验证 | `feedback / feedback_and_vision` | 必须的设备反馈；可叠加视觉复核 |
| 恢复 | 有限 `max_attempts` 与错误白名单 | 未找到目标、没有可行候选、过期观测、确认空抓等情况重新观察 |

旧的 `strategy: planar_top/depth_geometry/side_approach/hand_envelop` 作为兼容配置保留。未填写的新字段会归一化成明确的策略维度。所有策略均受工作区、速度上限、标定误差、反馈新鲜度及工具安装确认约束。

`envelop` 是**基于配置手型和目标几何的包络流程**，不是任意物体的自动手指接触优化器。`surface/support_plane` 是几何抓取，不是全场景学习型任意 6D 抓取网络。

## 4. 检测、观测与坐标

`object_detect_for_arm.detect` 接收目标描述、观测最早时间、是否需要三维以及标定选择。VLM/YOLO（OBB 或普通框）/HSV 共用检测输出。`selection` 可选择唯一目标、最左、最右、最大或最高置信度；配合取物 ROI，可以连续处理同类物体。三维模式同时输出 `position_base_m`、`position_frame_id`，抓取之外的调用者也能复用。

观测包含图像帧 ID、相机指纹、采集时间、标定 ID、尺寸和匹配的深度。深度为配准到去畸变颜色图的 optical-Z，单位米；RGB 与深度的时间差不得超过 30 ms。拒绝无效深度，不以桌面值填洞。

相机消费者允许配置 `clock_skew_tolerance_s`（默认 0.5 s，范围 0～1 s），用于不同操作系统进程的有界时钟偏差。原始采集时间戳保留；到位后新帧与候选有效期使用 `capture_stamp - capture_time_uncertainty_s` 的保守下界。单调帧龄与过期时间戳仍检查，RGB-D/TF 的 30 ms 同步要求不受此项放宽。

固定相机使用 `T_base_camera`。腕部相机使用 `T_base_tool(exposure) × T_tool_camera`；快照必须携带同曝光时刻的工具变换和时间戳。当前 MuJoCo 原语提供这一数据；实机相机/TF 适配也必须提供它，不能用运动后读取的 TCP 代替。

一个 workcell 可以配置多份 `calibrations`，profile 用 `calibration` 选择。默认的 `calibration_path` 兼容旧部署。不同 profile 可以选择平面或 RGB-D 标定，无需另写技能。

多观察位通过 `observation_poses` 指定；逐位移动、等实际到位、取新帧。未发现目标时才尝试下一个位置。像素单应矩阵只适用于其标定视角；移动腕部相机推荐使用 RGB-D 和时刻外参。

## 5. 抓取规划与候选

`grasp_planning.plan` 输出有序候选，含 TCP 抓取、预抓取、撤离位姿、接近方向、评分、末端动作和观测版本。技能逐个验证完整进退路径，拒绝不可达/碰撞候选后尝试下一个；格式错误、设备错误不被当成普通候选失败吞掉。

- `fixed_pose`：普通框只定位中心，必须显式配置工具四元数；不推断短轴。支持平面或 RGB-D 定位，未知开度不会伪装成已测宽度。
- `rectangle/envelop`：将图像特征映射到示教平面，固定 Z；闭合方向来自特征或配置。
- `surface`：在目标可见面内拟合平面，以其法向产生抓取姿态。要求可见平面证据。
- `support_plane`：在目标外围拟合承托面，测量目标中心深度和相对承托面的高度；目标可为曲面，接近方向来自承托面法向。
- 深度候选考虑夹爪对称方向、近方形目标的两个闭合轴；`orientation_candidates_deg` 可配置额外方向。
- `tcp_offset_in_grasp_m` 表达抓取几何到被控制 TCP 的偏移，随抓取姿态旋转，不是固定世界偏移。

`approach_offsets_m`、`retreat_offsets_m` 是相对抓取 TCP 的基座系有序路点；空值时沿默认接近方向进退。水平抓取可先横向退出，再抬升。每一段明确声明直线或自由运动。

候选与输入通过 `observation_id/calibration_id/valid_until` 绑定，过期或配置不一致时不继续接近。

## 6. 执行器与末端

默认流程：

`PRESHAPE → PREGRASP → APPROACH → CLOSE → VERIFY → RETREAT → VERIFY`

配置可以决定验证阶段出现的位置，PRESHAPE 可以放在 PREGRASP 前或后，但必须在 APPROACH 前；必须保留预抓取、接近、闭合、撤离的顺序及最后验证。执行器只解释已实现的标准步骤，不执行配置里的任意代码。

两指夹爪使用官方 `gripper/info/open/grip`，依据新鲜的测量反馈确认持物。标准 `gripper/state` 保持 ROS 状态流；无 ROS 的设备使用独立的 `state_snapshot` 扩展，不能重定义同名接口。不会仅根据开口或命令成功推断接触。闭合完成要求停稳；运输中允许自适应夹爪随动，但仍须有新鲜的持物反馈。有效的米制开度范围存在时，预开还需测量宽度确认；范围未知时只确认停稳与未持物，不能据此声称达到绝对开度。TG-9801 不声明未验证的米制 move/stop 能力，非零相对速度/力设置也不被静默忽略。

灵巧手命令使用标准 `hand/info`、`hand/move_joint`，关节名与 `[0,1]` 归一化值来自配置。反馈可读取既有 `hand/state_joint` ROS 流，或使用可选 `state_joint_snapshot` 扩展。ROS 流只提供关节位置时，以连续样本判断静止，并使用经过现场验证的关节受阻区间；没有测得接触力就不能配置接触力判据。

可选的 `joint_speed_limits/joint_torque_limits` 通过标准 hand 接口设置设备相对限值，需要原语实际提供该能力。`close_sequence` 可依次执行预弯曲、包络等手型；中间阶段确认目标关节位置，最终阶段确认夹持。`holding.mode` 支持实测多指接触，或命名关节受阻区间。手型到位本身不代表持物。

闭合成功后立刻持久化持物状态；后续视觉验证失败、取消或放置规划失败不会自动松开。掉物或反馈不新鲜会停止后续搬运。设备执行结果未知、未确认停止、设备故障不自动重试。

有限重试先确认末端静止且未持物，再沿已验证撤离路径退出，重新观察。检测阶段失败不移动末端退出，不重复关闭旧候选。

## 7. 运动与模型

`arm_manipulation` 提供 `inspect/plan_motion/move_to_pose/move_to_joints/move_to_named/status/stop/cancel`。

`model_trajectory` 后端读取 `robot_description/model`，执行 IK、关节限位与采样碰撞检查；自由段可通过 RRT 绕行，直线段不允许用绕行破坏直线约束。模型可以来自部署 URDF，仿真也可发布包含工位的 MJCF。模型必须声明包含实际机器人、工具和工位碰撞几何。持物时，规划检查中会将物体以当次实测相对位姿附着到 TCP；这只用于碰撞计算，仿真物体仍由真实接触动力学运动。

轨迹使用 `joint_names/points` 的 JointTrajectory 结构，停点间使用五次插值，约束速度与加速度；`execute_trajectory` 校验时间、名字、起点和限位，并返回异步运行 ID。实测静止且达到目标后才报告成功。

当前 `native_pose` 后端保留给有控制器 IK/笛卡尔运动能力的设备。其检查等级为 `endpoint_only`，不能满足要求 `sampled_collision` 的 profile。Nova2 当前仍用这一后端；它的裸臂 URDF 尚没有完整夹爪/工位碰撞模型，描述原语明确标记为不完整，不能直接启用完整模型后端。

采样碰撞检查不是连续碰撞的数学证明；动态工位在执行前重新建模/检查。当前没有 MoveIt 级全局动态规划，也没有双臂协调、任意物体自动附着形状推理。

## 8. 放置和回位

命名地点保存独立释放位姿，或旧配置的 XY＋相对示教 Z 的高度。释放姿态、侧向接近、撤离与运输高度可以配置。视觉地点定位在 `grasp_planning.plan_place` 中处理，高度由 profile 明确给出。

`named_poses` 支持独立 pose 和可选 joints。配置只有 pose 时调用通用位姿运动；配置 joints 时执行对应关节目标。兼容旧列表配置，旧列表里的名字都代表原 ready pose。

## 9. PDF 迁移对照

| 原技能 | 本实现承接位置 | 验证边界 |
|---|---|---|
| `pick.vertical_grasp` | 平面＋垂直接近＋夹爪执行 | 平面物理场景，Piper/Roboarm |
| `pick.depth_grasp` | 表面/承托面几何＋RGB-D＋外参 | 不同台面高度、斜面和承托面场景；曲面仅验证定位接口，不宣称实际夹取成功率 |
| `pick.flat_grasp` | 配置掌部姿态＋手型包络＋手反馈 | 三指手、分阶段闭合物理场景；不是 O6/D1 真机验收 |
| `wrist_vlm_grasp` | 独立观察位、新帧与腕部时刻外参 | 腕部 RGB-D 场景；旧固定视角平面法需其视角有效 |
| `vertical_grasp_object` | 基本抓放＋反馈/视觉验证＋有限恢复 | 反馈与失败恢复测试；堆叠分拣通过组合流程 |
| `jaka_grasp` | 检测/规划服务＋夹爪或手动作配置 | 实机原语仍需契约适配与现场验收 |
| `qmzs.grasp` | 标定、固定姿态、TCP 与手型配置 | 同上 |
| `dobot.nova5.pick_return` | `pick`＋`home` 组合 | 未在 Nova5 真机验证 |
| `fruit_pick` | 通用任务编排＋曲面目标特征/承托面策略 | 模拟苹果 VLM 协议已测；球形水果物理试验抬升未通过，需继续调试指尖与参数 |
| 仓库内 Nova2/Roboarm/Piper/Lynx S10 技能 | 相同 skill，替换 provider、模型、工位和 profile | Nova2 离线协议，Piper/Roboarm 仿真；Lynx S10 未真机验证 |

这里是功能承接与实现说明，不是宣称全部旧包已发布新版本或所有型号已完成验收。旧驱动不符合新契约时，必须在原语层补适配；不能通过上层配置凭空补齐设备能力。

## 10. 契约状态与验收

[本地契约规范](contracts/manipulation-v2.yaml) 固定单位、坐标系、观测、候选、反馈和错误语义。官方夹爪接口按 [固定版本](https://github.com/syswonder/robonix/tree/7a8296315ce23fbca78512e13bd730c77eeaeeeb/capabilities/primitive/gripper) 原样复用，重复定义和 MCP 同名冲突由测试检查。MCP 仍通过版本化 JSON 载荷传递部分复合结构；新增 model、trajectory、snapshot、verify 等接口是本地草案。既有 ROS `hand/*` 契约沿用，不将状态流偷偷重定义为 RPC。

正式替换 Catalog 前，还需将契约在核心仓库评审并统一 IDL，逐个旧驱动做一致性测试，发布独立包并替换本地源码依赖，在固定物体集记录迁移前后成功率。本次记录是功能与故障回归，单次场景通过率不能当作生产抓取成功率。
