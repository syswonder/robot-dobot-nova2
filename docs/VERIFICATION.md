# 独立包整理验证 · 2026-12-01

## 最终目录与名称

共享工作区保留三个 service 和一个 skill：

- service-object-detect-for-arm-rbnx / robonix.service.object_detect_for_arm
- service-grasp-planning-rbnx / robonix.service.grasp_planning
- service-arm-manipulation-rbnx / robonix.service.arm_manipulation
- skill-pick-rbnx / robonix.skill.pick

每个包都带私有 Python 实现、能力/IDL、入口/构建脚本、requirements、LICENSE、CAPABILITY、README、config.spec 和配置示例。没有父目录 lib 或脚本依赖。

Nova2 的四个原语、实际标定、工位、准备位、地点、抓取 profile 和模型都属于本体目录。曾准备的共享源码内置快照已移除；本体暂用本地 path 引用四个包，后续发布社区后换 URL。已有 Piper/Roboarm 仿真本体的原语和启动脚本归回其本体，服务引用随名称同步。

## 已通过

| 检查 | 结果 |
|---|---|
| 四包复制至无相邻源码的临时目录、独立安装依赖与 codegen | 4/4 通过 |
| 清空父目录 PYTHONPATH、隔离导入四个入口 | 4/4 通过 |
| 八个实际包 rbnx validate | 8/8 通过 |
| 跨八包能力与 IDL 定义一致性 | 50 个唯一契约一致 |
| 重命名后的功能与故障回归 | 47 项通过 |
| USB 相机进程/帧生命周期回归 | 9 项通过 |
| TG9801 协议与状态回归 | 17 项通过 |
| Executor → Atlas/MCP → 三服务 → skill → 模拟 Nova2/夹爪/相机/VLM | 通过 |

完整离线流程包含禁用时拒绝、使能、请求去重、积木/苹果检测、抓取、实测持物、低释放位拒绝、放置、回位、取消和 Chat 状态调用。摄像时钟偏差与过期帧拒绝、设备模式及 ACK 未执行等语义继续由回归覆盖。

所有验证使用临时测试工具和模拟设备，不连接真机。共享发布目录不保留这些场景/测试文件；临时验证副本在完成后清除。运动服务中的 MuJoCo 仅保留为运行时运动学/碰撞计算库。

## 范围

这是独立打包与功能回归验收，不是 Nova2 真机抓取、真实 VLM 准确率或全部 Catalog 机械臂验收。新增复合契约仍需社区核心审查。本次未创建 Git 提交、未推送，也未启动真实本体。

## 后续：pick 按需自动使能

已通过 15 项专门行为测试（含已就绪快速路径、不支持的机械臂、默认关闭、故障/运动中拒绝、取消、超时、未知回执及请求去重），以及 Nova2 驱动 21 项回归。使用真实 Executor/Atlas/MCP 和模拟 V3 控制盒验证 `arm_manipulation.ensure_ready → arm/ensure_enabled`：只发送一次 EnableRobot；第二次已就绪时跳过使能；未发送运动或清报警指令。

Nova2 部署配置 auto_enable_arm=true、arm_enable_timeout_s=10；共享技能默认 false。已就绪的 pick 不调用 ensure_ready 或使能原语，仅保留原有实时状态预检查。可选能力尚非核心统一契约，其他原语可以自行适配；无需把设备 SDK 引入技能。真实本体没有因这些测试而使能或移动；已有进程需要重新启动后才会读取新配置。

## 后续：Executor 接管异步抓放衔接

共享 pick 包已完成独立构建、codegen 和 rbnx validate；12 个能力声明及其 IDL 路径一致。17 项行为测试通过，覆盖状态映射、run_id/operation_id 兼容、未知 ID、地点查询/别名、独立 pick 保持持物、实测释放、请求去重、并发拒绝、终态线程退出竞态、取消及按需使能。

隔离端口启动真实 Atlas、Executor 和修改后的技能 provider；模拟设备接口与抓取观测，保留真实任务持久化、按需使能、末端反馈判断和放置流程。单个 RTDL sequence 完成 pick → place → home，抓取任务完成至放置首段的间隔为 1.612 秒。抓取失败、OUTCOME_UNKNOWN、初始参数拒绝均阻断放置；Executor 方案取消成功调用动作级 cancel 并跳过后续 place。新 run_id 与旧 operation_id 状态访问、动作子契约注册和只读地点查询均通过。

该结果验证异步协议与任务衔接，不代表真实机械臂/VLM 的端到端耗时或抓取成功率。核心代码及 2 秒轮询周期未修改，没有通过减少持物/到位检查来加速；无需新增复合抓放技能。测试进程与临时场景已清理，真实本体未重启、未使能、未运动；本次没有提交或推送。

## 后续：按请求持物回准备位

实际任务记录显示 pick 成功后 home 在 PRECHECK 被旧配置 allow_home_with_object=false 拒绝。Nova2 tabletop profile 已改为 true，以支持明确要求的“抓取并回准备位”；单独 pick 的默认行为仍是原位撤离并保持持物。共享技能将夹爪运动中、配置禁止持物归位、持物缺乏已记录来源分成独立错误，保留实时持物复核与原运动路径检查。

7 项离线策略测试通过：允许持物归位、禁止持物时仍可空载归位、明确配置拒绝、运动中拒绝、无持物来源拒绝、丢失夹持拒绝及过期反馈拒绝；manifest/YAML/语法检查通过。未调用真机动作或重启本体，需人工重启后加载新配置。

## 后续：部署可选自动放置/回位

已添加 auto_place、default_place_destination、auto_home，公共包默认关闭；Nova2 两开关均为 true，默认地点引用既有白盒子，未改地点坐标/释放高度或准备位。只有 auto_home 时，在抓取前检查所选 profile 允许持物归位。新增 pick/place 可选 completion_mode=configured/manual；旧调用省略新字段仍可用，manual 用于显式要求保持持物或指定其他地点，避免重复放置/归位。

30 项离线行为测试通过：四种开关组合、禁止/错误类型权限、无效配置/目的地、默认别名、单次覆盖、显式 SI 放置位姿、独立 place 自动回位、后续失败不重抓、取消、未知结果、非默认 profile 保留、旧参数请求去重、重启不重放及全流程按需使能。部分步骤与释放证据持久化；释放后撤离失败仍保留确认释放的事实。

真实 Atlas/Executor 加修改后的 provider、模拟观测/设备接口通过：单次 pick 等待自动放置+归位；旧参数格式和重复请求；manual pick/place/home 显式顺序不重复后续动作；独立 place 按配置归位；失败/方案取消阻断自动后续动作。保留真实持物反馈判断、放置与归位逻辑，未连接真机或调用 VLM。共享包独立构建/codegen/validate 与部署 YAML/语法/契约检查通过。临时测试进程和场景清理，未重启真实本体、未提交或推送远端。

## 远程仓库发布验证 · 2026-12-02

三个服务和 pick 技能分别发布至 syswonder 下的独立仓库，每个仓库 main 与 v0.2.0 标签指向同一份发布提交。Nova2 清单改用远程 URL 与 v0.2.0，components.lock.yaml 保存实际 commit；启动和诊断不再需要相邻 robonix-manipulation 源码目录。

四个源码包独立构建/validate 通过；从 GitHub 标签重新克隆四个包后，整个本体构建结果为 Built 8、Fetched 4、Failed 0。八包 validate、39 个本地 IDL 类型定义一致性、四个远程入口在隔离 Python 中导入、四个诊断脚本不依赖相邻源码的导入均通过。远程缓存提交与锁定记录一致，缓存 Git 工作区干净。当前网络的默认镜像连接停滞，验证命令临时绕开镜像并用 SSH 传输，未更改全局 Git 或系统网络配置。

发布源文件排除 .env、运行状态/相机帧、构建虚拟环境、日志、临时文件和本地设计 PDF。此次为发布与构建验证，没有启动本体控制进程或执行真机动作；此前功能测试记录见上文。新增本地扩展契约仍待核心评审，GitHub 源码发布不表示已登记到 Catalog。
