# Dobot Nova2 · Robonix 整机部署

[English](README.en.md) | 简体中文

通过 `rbnx chat` 查询和使能 Nova2，控制 TG-9801 夹爪，并用 Orbbec 相机完成视觉抓取、保持夹持和定点放置。机械臂使用 TCP/IP，夹爪使用主机 USB–RS485，相机使用 SDK/USB。Nova2 当前部署不要求 ROS 2 或 Docker。

![Dobot Nova2](assets/robot.jpg)

## 目录与依赖

`0.2.0` 将机器人部署与四个独立的远程通用包分开：

```text
~/robot-dobot-nova2/
├── robonix_manifest.yaml    本体、系统组件及服务绑定
├── primitives/             nova2_arm、tg9801_gripper、orbbec_camera、robot_description
├── config/                 实际工位、标定、准备位、地点与抓取 profile
├── model/                  Nova2 URDF 与网格
└── rbnx-boot/cache/         首次 build/boot 自动克隆四个远程包（不提交 Git）
```

四个共享包已发布到 syswonder，清单通过 `url` 与 `branch: v0.2.0` 固定引用。首次 `rbnx boot` 自动克隆并构建，无需同级 `robonix-manipulation` 目录。每个包独立构建；机器人原语、工位、模型仍由本体持有。[components.lock.yaml](components.lock.yaml) 记录 URL、标签和实际提交。

| 通用包 | 源码仓库 |
|---|---|
| 目标检测 | [service-object-detect-for-arm-rbnx](https://github.com/syswonder/service-object-detect-for-arm-rbnx) |
| 抓取规划 | [service-grasp-planning-rbnx](https://github.com/syswonder/service-grasp-planning-rbnx) |
| 机械臂运动 | [service-arm-manipulation-rbnx](https://github.com/syswonder/service-arm-manipulation-rbnx) |
| 抓取技能 | [skill-pick-rbnx](https://github.com/syswonder/skill-pick-rbnx) |

[配置说明](docs/CONFIGURATION.md) · [架构与接口](docs/ARCHITECTURE.md) · [验证记录](docs/VERIFICATION.md)

## 环境准备

验证环境为 Ubuntu 22.04 x86-64 / WSL2、Robonix `1.1.0-beta.1`、Dobot 固件 `3.5.8.5`。机械臂使用 V3 协议。需要已安装 Robonix CLI、系统组件、`robonix-codegen` 和 `uv`：

```bash
rbnx --version
rbnx path robonix-api
uv python install 3.11
git clone https://github.com/syswonder/robot-dobot-nova2.git ~/robot-dobot-nova2
cd ~/robot-dobot-nova2
cp .env.example .env  # 已有 .env 时不要覆盖
```

在 `.env` 填写 `VLM_BASE_URL`、`VLM_API_KEY`、`VLM_MODEL`，使用支持图像输入的 OpenAI 兼容模型。实际相机图像会发送到所配模型端点。依赖安装在各包的独立虚拟环境中。

修改 [robonix_manifest.yaml](robonix_manifest.yaml)：

| 组件 | 配置与接线 |
|---|---|
| `nova2_arm` | 控制盒切换为 TCP/IP 二次开发模式；当前 IP `192.168.5.1`，主机需在同网段。V3 端口为 29999/30003/30004 |
| `tg9801_gripper` | 115200、Modbus ID 1；WSL 当前使用 Windows `COM3`。原生 Linux 清空 `windows_port`，并设置实际 `port`，推荐 `/dev/serial/by-id/...` |
| `orbbec_camera` | 核对序列号、颜色采集模式与 `expected_camera_key`；退出占用 USB 的标定程序/Viewer。默认读取颜色图，不强制启用深度 |
| `robot_description` | 发布本部署的 URDF。当前裸臂模型没有完整夹爪/工位碰撞几何，因此 `collision_model_complete: false` |
| 三个服务、`pick` | 通过远程 URL 和 v0.2.0 标签绑定；工位参数从本部署的 `config/` 读取 |

WSL 使用 Windows USB/串口管道，需能执行 `powershell.exe`。相机构建脚本在 `%LOCALAPPDATA%\Robonix-Nova2-Orbbec` 创建私有 SDK 环境。原生 Linux 下按 Orbbec 官方规则配置 USB 权限，并授予串口访问权限。

## 一键启动

```bash
cd ~/robot-dobot-nova2
./scripts/boot.sh
```

脚本读取 `.env` 并运行 `rbnx boot`；缺少构建时自动构建，启动相机、夹爪、机械臂、三个服务及 Chat 系统组件。无需单独启动标定相机服务。已导出模型环境变量时，也可在本目录直接执行 `rbnx boot --no-update-check`。

看到各原语已启动后，另开终端：

```bash
rbnx caps -v
rbnx chat
```

启动只连接设备和读取状态，不自动使能或移动。技能可能按需激活。

## 人工测试建议

按顺序下发，等上一操作明确完成后继续：

> 查询机械臂、夹爪和相机状态，不移动。
>
> 张开夹爪，确认动作结束后再闭合夹爪；机械臂不要移动。
>
> 使能机械臂。（可选；当前 Nova2 的 pick 已配置为仅在未使能时自动使能。）
>
> 抓取绿色积木。（按当前默认配置：自动放到白盒子，再回准备位。）
>
> 抓取绿色积木，抬升后保持夹持，不放下、不回准备位。
>
> 查询刚才的抓取操作状态，报告实际夹持是否确认。
>
> 把手里的物体放到白盒子。
>
> 回到 home 准备位。

当前 `pick.config` 已开启 `auto_place: true`、`default_place_destination: 白盒子`、`auto_home: true`。普通“抓取苹果”会由一个 pick 任务完成抓取、默认放置、归位，无需再追加 place/home；白色盒子是白盒子的别名。只抓不放或自定义地点时，Pilot 用 `completion_mode: manual` 覆盖自动动作，再顺序调用明确要求的 place/home；其他地点先用 `pick.destinations` 查询。需要停止时说“取消当前抓取任务”，并确认终态。

自动放置/回位配置和四种组合行为见 [CONFIGURATION.md](docs/CONFIGURATION.md#自动放置与自动回位)。未到观察位时会先移动到配置的观察位。当前工作区沿用已示教的准备位和白盒子坐标；换工位应更新标定、TCP、工具方向及地点，不复用旧几何数据。

不使用模型的查询与调用：

```bash
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_runtime.py
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_camera.py
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_gripper.py
# 诊断脚本使用本体机械臂原语的私有环境，不依赖同级源码目录
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_grasp.py --action status
```

## 关键配置

| 内容 | 文件 |
|---|---|
| 本体连接、provider、检测后端 | [robonix_manifest.yaml](robonix_manifest.yaml) |
| 准备位、标定路径、地点、工作区、最大速度 | [workcell.yaml](config/manipulation/workcell.yaml) |
| 接近高度、速度、方向偏置、验证和恢复 | [grasp_profiles.yaml](config/manipulation/grasp_profiles.yaml) |
| 平面像素映射和抓取高度 | [calibration.json](config/grasp/calibration.json) |
| 准备关节位及末端位姿 | [ready_pose.json](config/grasp/ready_pose.json) |
| 白盒子等命名地点与释放高度 | [place_locations.json](config/grasp/place_locations.json) |

当前 profile：固定平面、垂直抓取、相对待夹高度 200 mm、通用速度 15%、接近/撤离速度 10%、安装角偏置 −45°。默认只验证设备反馈，不自动重试。运动后端是控制器原生运动，检查等级为 `endpoint_only`，没有宣称环境避障。

通用源码还提供水平、RGB-D、腕部相机、灵巧手和分阶段手型配置。切换这些能力需要相应设备原语、模型与标定；完整模型未准备好时不要将本体改成 `model_trajectory`。

## 关闭及故障定位

```bash
rbnx shutdown -f robonix_manifest.yaml
```

Ctrl+C 也可正常退出。日志在 `rbnx-boot/logs/`，抓取记录在 `rbnx-boot/pick/operations.json`。

- 有状态但无动作：核对控制模式、使能和控制器告警。
- 相机失败：核对占用、采集模式和标定指纹；相机工作进程日志位于相机包的 `primitives/orbbec_camera/rbnx-build/`。
- 夹爪状态无效：核对端口、A/B、独立电源与协议反馈；不要仅凭位置推断夹住。
- 没有可行候选：检查工作区、安装方向、标定及模型限制；状态中保留各候选拒绝原因。

本次改造使用离线协议回归和 MuJoCo 验证；没有为测试移动真机。详细结果在共享工作区的验收文档中。

当前 `pick.config.auto_enable_arm: true`：已使能时跳过使能，未使能且静止无故障时才调用一次原语。共享技能默认关闭该策略，换本体通过配置选择。修改后重启本体，并使用新的 request_id 发起任务。
