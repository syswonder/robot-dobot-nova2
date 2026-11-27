# Nova2 通用抓取

默认部署使用 `robonix.skill.pick` 编排抓取。VLM／YOLO 检测、平面抓取规划和运动执行各自启动为独立服务。机械臂、夹爪和相机的协议与 SDK 由原语封装。上层通过 Atlas 按契约和配置的 provider ID 调用，使用米、弧度和 `xyzw` 四元数。

## 启动

1. 如果本体已在运行，先结束当前任务，再在原启动终端按 Ctrl+C，或从仓库根目录运行 `rbnx shutdown`。
2. 使用现有 `.env` 中的 `VLM_BASE_URL`、`VLM_API_KEY` 和 `VLM_MODEL`。VLM 检测端点需要支持图片输入。相机随本体起动并通过 SDK 取图。
3. 从仓库根目录启动本体。等终端显示 `all components up`，再另开一个终端运行 Chat。

```bash
cd ~/robot-dobot-nova2
bash scripts/boot.sh
```

```bash
rbnx chat
```

如需显式构建，运行 `rbnx build --no-update-check`。

## Chat 测试

建议逐条发送，先用与示教高度接近的绿色积木，观察夹爪和白盒的实际位置。

| 场景 | 发送给 `rbnx chat` 的示例 |
| --- | --- |
| 查询 | 用通用 pick skill 查询最近的操作状态。 |
| 使能 | 读取 Nova2 状态。如果空闲且无故障，执行使能，再报告实测状态。 |
| 抓取 | 用通用 pick skill 抓取绿色积木。等待任务完成并确认夹持，然后保持在积木原位正上方。 |
| 放置 | 用通用 pick skill 把已经夹住的物体放到配置中的白盒子。等待实测释放，停在释放位。 |
| 回位 | 调用通用 pick skill 的 home 回准备位，查询到位结果。 |
| 取消 | 调用通用 pick skill 的 cancel 取消正在运行的任务，再查询该任务是否已经停止。 |
| 组合 | 用通用 pick skill 抓取苹果。查到抓取成功并确认夹持后，再调用 place 放到白盒子。报告两次操作的结果。 |

默认抓取在检测前自动回观察位，夹爪垂直向下，对矩形目标沿机器人平面上的短轴闭合。苹果等曲面目标由 VLM 给出相对的两侧点。下降使用所有目标共用的示教 Z。检测失败、超出标定区或抓取未确认时，任务结束在所报告的阶段。任务状态为 `OUTCOME_UNKNOWN` 时，先核对设备反馈和现场状态。

## 配置

| 要改的内容 | 文件与字段 |
| --- | --- |
| 本体实例、检测后端、YOLO 权重 | [本体清单](../robonix_manifest.yaml) 中的 `primitive`、`service.object_detect`、`skill.pick` |
| 准备／观察位、标定文件、放置点文件、工作区范围、速度上限 | [workcell.yaml](../config/manipulation/workcell.yaml)，当前准备位取自 [ready_pose.json](../config/grasp/ready_pose.json) |
| 待夹取高度、移动速度、固定末端偏置、是否放置后抬升 | [grasp_profiles.yaml](../config/manipulation/grasp_profiles.yaml)，接近高度 200 mm，通用移动 15%，垂直段 10%，闭合轴偏置 -45° |
| 白盒 XY 和释放高度 | [place_locations.json](../config/grasp/place_locations.json)，白盒 XY 为 [-367.76, 317.59] mm，释放高度为示教 Z 加 150 mm |

配置在服务初始化时读取，编辑后重启本体。YOLO 使用本地 OBB 权重。构建后运行 `uv pip install --python services/object_detect/rbnx-build/venv/bin/python -r services/object_detect/requirements-yolo.txt`，再将 `backend` 改为 `yolo` 并填 `yolo_model_path`。

## 本阶段的验证范围

Nova2 使用控制器原生点到点运动和直线运动。动作前由软件检查工作区和端点逆解，完成后读取机械臂到位和夹爪反馈。操作结果的 `check_level=endpoint_only` 表示端点检查。现场路径净空需要人工确认。关闭 `allow_native_pose` 会让本部署在预检中报告后端不可用。

当前策略覆盖固定相机、固定 Z 和两指夹爪。可使用 `tests/smoke_pick.py` 对默认部署运行模拟回归。日志置于 `rbnx-boot/logs/`，异步操作记录置于 `skills/pick/rbnx-build/data/operations.json`。
