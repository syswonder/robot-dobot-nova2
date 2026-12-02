# Nova2 配置与测试说明

部署配置保留在本仓库，实现由四个独立共享仓库提供（参见 [依赖清单](../components.lock.yaml)）。标定中的 TCP 高度与桌面几何不是同一个量，原工位沿用示教高度，不自动改成桌面表面高度。

## 本体与 provider

`robonix_manifest.yaml` 中配置机械臂 IP、协议与速度上限，夹爪串口/波特率/地址，相机序列号与模式，以及各服务绑定的 provider。`pick.end_effector_kind` 当前为 `gripper`；换手需要相应 `hand/*` 原语、手型、状态判据及 TCP 配置。

## 工位 workcell.yaml

| 参数 | 作用 |
|---|---|
| `frame_id` | 所有命令采用的基座坐标系；当前 `base` 对应 User0 |
| `motion_backend` | `native_pose` 使用控制器能力；`model_trajectory` 使用模型规划和轨迹执行 |
| `allow_native_pose` | 明确允许只做端点检查的控制器运动路径 |
| `calibration_path` | 默认标定文件，相对本部署目录 |
| `calibrations` | 可选名字→标定文件映射，允许各 profile 选择不同几何来源 |
| `ready_pose_path` | 原准备位，支持旧 mm/deg 文件和 SI pose/joints 文件 |
| `named_poses` | 当前 `observe/home: ready`；可将任一项改成独立 `{pose, joints_rad}`。只有 pose 时由运动服务求解 |
| `place_locations_path` | 命名地点 JSON |
| `workspace_m` | TCP 位置上下界，单位米 |
| `maximum_speed_scale` | 所有 profile 速度的最大比例 |
| `motion_timeout_s` | 等待实测运动完成的超时 |
| `position_tolerance_m` / `orientation_tolerance_deg` | 实测到位容差 |

独立命名位格式：

```yaml
named_poses:
  home: ready
  observe:
    pose:
      frame_id: base
      position_m: [-0.25, 0.10, 0.40]
      quaternion_xyzw: [1, 0, 0, 0]
    # joints_rad: [...]  # 可选，必须与该位姿一致
```

示例坐标只展示格式，不能替代当前实测工位数据。

## 抓取 profile

| 参数 | 作用 |
|---|---|
| `localization / geometry / approach` | 定位来源、抓取几何方法、接近方式 |
| `observation_pose` | 检测前要到达的位置；空值表示原位观察 |
| `observation_poses` | 可选有序观察位列表，未找到目标时换下一个观察位 |
| `approach_height_m` | 从抓取点沿反接近方向退开的预抓取距离；当前 0.20 m |
| `retreat_distance_m` | 默认撤离距离；未填时使用接近距离 |
| `speed_scale` | 运输/预抓取速度，当前 0.15 |
| `vertical_speed_scale` | 接近/撤离段速度；对水平段也适用，当前 0.10 |
| `jaw_axis_offset_deg` | 工具闭合轴安装角，当前 −45°；更换工具需重新确认 |
| `jaw_alignment_confirmed` | 是否完成实际轴向确认 |
| `maximum_calibration_error_m` | 接受的标定误差上限 |
| `observation_validity_s` | 候选有效期；接近前再次检查 |
| `gripper_timeout_s` | 末端每次动作等待反馈超时；灵巧手也使用此项 |
| `end_effector` | 工具种类、手型、可选相对设置、预期开度形式及夹持判据 |
| `verification.mode` | `feedback` 或 `feedback_and_vision` |
| `recovery` | 最大尝试数与可重试错误；默认只尝试一次 |
| `minimum_motion_check` | 当前为 `endpoint_only`；完整模型工位可要求 `sampled_collision` |
| `allow_home_with_object` | 是否允许持物回 home；Nova2 当前开启，仍需夹爪静止、持物记录与实时夹持确认 |
| `release_retreat` | 释放后是否撤离 |
| `approach_offsets_m / retreat_offsets_m` | 相对抓取位的基座系有序路点，支持先水平退出再抬升 |
| `tcp_offset_in_grasp_m` | 抓取几何到受控 TCP 的局部偏移，随姿态旋转 |

完整水平、深度、灵巧手示例见 [配置模板](../config/manipulation/grasp_profiles.example.yaml)。

## 地点

当前命名地点保留旧格式：

```json
{"白盒子":{"xy_mm":[-200,100],"release_height_mm":150}}
```

数字仅为格式示例；实际值见 `config/grasp/place_locations.json`。释放 TCP 的 Z 为示教 `z_mm + release_height_mm`，不是自动估计的桌面高度。

还支持精确 SI 位姿：

```json
{"bin":{"pose":{"frame_id":"base","position_m":[-0.2,0.1,0.28],"quaternion_xyzw":[1,0,0,0]}}}
```

给 `place` 指定未配置的目标描述时，只有 profile 配置 `placement.release_offset_m` 才会定位目标并计算释放位。用于视觉地点的高度规则必须现场明确。

`robonix_manifest.yaml` 的 `skill → name: pick → config → destination_aliases` 配置名称别名：

```yaml
destination_aliases:
  白色盒子: 白盒子
  白色箱子: 白盒子
```

右侧必须是 `place_locations.json` 中已有的名称。`pick.destinations` 只读返回名称、别名和释放规则，供 Pilot 在抓取前规划，无需读取部署文件。别名不会修改实际坐标或释放高度。

## 抓取与放置连续执行

`pick/place/home` 都已接入 Executor 异步协议：主调用响应顶层有 run_id，配套动作级 status/cancel，旧 operation_id 诊断查询仍可用。当前 Nova2 一次普通 pick 会在同一任务内完成抓取、放到白盒子、归位；Executor 等到整个流程结束后才报告成功。失败、取消或结果未知均跳过后续动作。不要并行下发运动，也不要把受理成功当作完成。

核心目前每 2 秒自动查询；同一任务中的自动后续步骤由技能直接衔接，仍保留实时持物/路径检查，不需要等 Executor 下一次轮询才开始放置。更新后重启本体并新开 Chat 会话，避免旧会话沿用旧行为说明。

## 自动放置与自动回位

配置位置：`robonix_manifest.yaml → skill → name: pick → config`。Nova2 已设置：

```yaml
auto_place: true
default_place_destination: 白盒子
auto_home: true
```

默认地点引用 `config/grasp/place_locations.json` 中原有的白盒子坐标 `[-390.62, 286.75] mm`，释放高度仍是示教抓取 Z 上方 150 mm。回位位置来自 `config/manipulation/workcell.yaml` 的 `named_poses.home`，当前指向示教准备位。坐标不写入通用技能代码。

| auto_place | auto_home | 普通 pick 完成后的行为 |
|---|---|---|
| false | false | 抬升/撤离并保持夹持 |
| true | false | 放到默认地点，结束 |
| false | true | 持物回准备位；所选 profile 必须 `allow_home_with_object: true`，否则在抓取前拒绝 |
| true | true | 放到默认地点，释放确认后回准备位 |

共享包两个开关默认 false。开启 auto_place 时必须配置已有地点或有效别名；缺失/拼错会在初始化时拒绝。独立 place 成功后也会按 auto_home 回位。流程任何一步失败或取消时不继续后续动作；不会因放置失败重新抓取。

pick/place 都有可选调用参数 `completion_mode`：省略或 `configured` 使用部署策略，`manual` 禁用该次调用的自动后续动作。Pilot 对“只抓不放、不回位”使用 pick(manual)；对“抓取并放到另一个地点”使用 `sequence(pick(manual), place(指定地点))`，place 可以按配置回位。若显式追加 home，则 place 也用 manual，避免重复归位。用户明确要求持物回位时使用 `sequence(pick(manual), home)`。

自动放置后的结果是 `holding: RELEASED`，不是仍在持物；`auto_place_completed/auto_home_completed` 标记实际完成项，`final_pose` 是流程最后位置。操作状态的 `completed_steps` 保留各成功步骤；例如已放下但归位失败时，能查到释放成功，不能重新抓取或重复放置。

`release_evidence` 在实测释放成功后立即保存；即使后续可选撤离失败、place 尚未整体成功，也能确认已经释放，不能只根据整体失败重放抓放动作。

## YOLO / VLM

默认 `object_detect_for_arm.backend: vlm`。需要根据目标短轴对齐时使用 YOLO-OBB。普通 YOLO 水平框也可使用，但 profile 必须选择 `geometry: fixed_pose` 并填写 `approach.orientation_xyzw`；普通框不会被解释成已识别的短轴。安装可选依赖：

```bash
cd ~/robot-dobot-nova2/rbnx-boot/cache/service-object-detect-for-arm-rbnx
uv pip install --python rbnx-build/venv/bin/python -r requirements-yolo.txt
```

然后在本部署清单填写 `backend: yolo`、`yolo_model_path`（推荐绝对路径）和类别别名。二维边框不提供可靠物体深度；平面模式沿用示教高度。曲面目标在平面策略中可用两侧点；深度策略应选择适合曲面的承托面方法。

## 人工验收

先查询状态，再测试“抓取绿色积木”：当前配置应自动放入白盒子并归位。然后分别测试“只抓绿色积木，保持夹持，不放置不回位”“把手里的物体放到白盒子，不回位”“回准备位”，以及取消与明确失败提示。配置修改后重启本体。完成后运行 `rbnx shutdown`，无需继续运行标定服务。

检测服务的 `selection` 默认为 `unique`；可改为 `leftmost/rightmost/largest/highest_confidence`。连续分拣还应配置取物 ROI，使已放置目标不再入选。普通框固定姿态模式可配置 `expected_object_width_m`；只有原语支持时，`end_effector.use_expected_width: true` 才会将它用于夹持尺寸判据。

## 拖动标定后恢复抓取

退出拖动，确保控制器为 TCP/IP 二次开发模式；服务不会自动切换控制模式。
原语在 Dashboard 查询被拒绝时仍可显示有效的 User0/Tool0 实测位姿，
但会将模式和具体错误报告为未就绪，不再以缺少 pose_mm_deg 的 KeyError 结束。

若指令收到 ACK 后没有观察到执行，状态返回 MOTION_NOT_STARTED，并保留
起始/最后实测位姿、目标及运行反馈；这不等同于已到位。不要自动改用 MovJ 或重复
同一动作。检查控制模式、控制权和实际状态后重新连接，再由人工发起新的请求。
相同 request_id 会返回原来的失败操作，应使用新 request_id。

## Windows 相机与 WSL 的时钟偏差

`robonix_manifest.yaml` 的 `object_detect_for_arm.config.clock_skew_tolerance_s` 当前为
0.5 秒（允许范围 0～1 秒）；同一时钟来源可设为 0。它用于处理 Windows SDK 工作进程
与 WSL 消费者的小幅时钟偏差，不修改原始采集时间戳，也不修改系统时钟。
`max_frame_age_s` 仍为 3 秒，单调时钟帧龄检测保持启用；缺失时间戳、真正旧帧及超限
未来时间戳仍被拒绝。观察位到达后，按采集时间减去偏差上限判断是否为新帧。
RGB-D 对齐及腕部外参的 30 ms 同步约束保持原标准。

## pick 按需自动使能

配置位置为 `robonix_manifest.yaml → skill → name: pick → config`：

```yaml
auto_enable_arm: true
arm_enable_timeout_s: 10.0
```

Nova2 已设为 true，共享包默认 false。每次仍读取实时状态；已使能且就绪时，不调用准备 RPC 或使能原语。只有未使能、静止且无故障时才使能一次，确认就绪后再观察/抓取。该逻辑不清报警、不上电、不切 TCP 模式、不退出拖动、不在运动中重新使能、不自动重试。新任务使用新 request_id；旧失败请求仍返回历史结果。

泛用链路是 `pick → arm_manipulation.ensure_ready → arm/ensure_enabled → 设备 SDK`。其他机械臂可实现同一可选原语；已使能或关闭此选项时不依赖它。超时为就绪确认预算，底层 RPC 另有传输超时；取消/失败不自动失能。
