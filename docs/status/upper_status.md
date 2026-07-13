# 上位机源码状态

更新时间：2026-07-13

本文档记录 Atlas 上位机源码当前状态，供直接编写 `upper_computer/src/` 的 agent 接续。

## 1. 当前定位

Atlas 上位机负责：

```text
摄像头/图片/视频输入
-> YOLO OM 推理
-> 红绿灯 ROI HSV 判断
-> OpenCV 循迹原型
-> 决策状态机
-> STM32 文本串口命令
```

STM32 负责底盘、电机和实际运动执行。

## 2. Git 状态

当前主线：

```text
branch: main
remote: /home/HwHiAiUser/repos/intelligent-car.git
initial commit: c8e6de0 initial atlas upper computer
```

2026-07-05 临时规则：

```text
Atlas 板子和板上远程仓库暂时不稳定。
后续上位机源码开发先在 Windows 本地 upper_computer/ 仓库完成。
只做本地提交，暂时不 git pull、不 git push、不做远程同步。
```

2026-07-06 更新：

```text
用户明确要求“远端也同步到最新进度”，本次允许执行远端同步。
后续如远端稳定性仍未确认，继续在执行 git pull/git push 前先得到用户明确指令。
```

Windows 本机克隆目录：

```text
D:\codex_project\Intelligent-System-Car\upper_computer
```

Atlas 运行目录：

```text
/home/HwHiAiUser/intelligent-car
```

## 3. 已完成能力

- 上位机源码已完成 Git over SSH 初始同步流程。
- 由于 Atlas 板子问题，Git over SSH 远程同步暂时暂停；当前开发以本地提交为准。
- 支持 `image`、`video`、`camera`、`none` 输入源。
- 支持 Atlas OM 模型加载和 YOLOv5 后处理。
- 支持 `traffic_light` 检测框内 HSV 判色。
- 支持基于黑色赛道地毯支撑区的循迹检测，输出 `lane_offset`。
- 支持 `lead_car` 工程链路接入：检测框进入 `FollowCarRecognizer` 后可生成跟车状态，决策层可输出 `FOLLOW` / `FOLLOW_STOP`。
- 支持 `obstacle` 工程链路接入：检测框进入 `ObstacleRecognizer` 后可生成障碍物距离、危险走廊和绕行方向状态，决策层可输出 `OBSTACLE_STOP` / `OBSTACLE_AVOID`。
- 支持 `DryRunComm` 和标准库串口通信。
- 支持串口测试、单条命令发送、基础运动测试。
- 主输出命令已切到 `F/B/SL/SR/T/V/S` 和 `PING/SPD/ST/HELP/W`，并支持下位机 `MODE/ARM/DISARM/HB` 安全流程。
- 文档体系已整理为 `background/`、`design/`、`plan/`、`status/` 四类。
- 已新增运行流水线实施计划，作为后续结构化日志、状态层、控制节拍和 Worker 拆分的开发入口。
- 已完成运行流水线实施计划五个阶段：结构化日志、运行数据结构、独立状态层、控制节拍、可选 Worker/有界队列基础设施。
- 本地 dry-run 支持 `--runtime-log <path>` 输出 JSONL 运行记录。
- `--no-detector-ok` 已支持本地缺少 Atlas 模型和 labels 时继续 dry-run。
- 已补充 `scripts/atlas_run.sh` 和 `scripts/local_dry_run.ps1`，减少手动输入长命令。
- `scripts/atlas_run.sh` 已修复为可执行脚本权限，可直接作为 Atlas 入口运行。
- YOLO 后处理已适配当前 `traffic_light.om` 的多输出结构：优先使用 `[1,25200,6]` decoded output，没有 decoded output 时再解 3 个 YOLO head。
- 已按下位机最新 `driver(2).md` 核对 dry-run 和测试路径：`--motion-test` 覆盖 `V vx vy wz`，`TEST` 调试结束按建议发送 `DISARM` + `MODE SAFE`，dry-run 会校验 `T/V/W` 参数和范围。
- 手机 Web 总控已改为“启动锁 + 图像回传 + 自动循迹开关 + 摇杆覆盖”：`remote_control.py` 独占真实串口，启动锁后视觉子进程使用 OpenCV-only dry-run 输出实时画面和 `tmp/auto_latest.jsonl`，总控服务在没有摇杆输入且自动开关开启时转发自动 `V/S`，摇杆输入时临时覆盖。
- OpenCV 近视角循迹已从单中心竖线升级为左右边界曲线、虚拟中心曲线和近场控制点；`unreliable` 状态会进入 `LANE_UNRELIABLE` 并停车。
- 跟车与避障控制链路已在当前主架构上补齐：红灯和运行错误仍最高优先级，前方近距离障碍物停车，中距离障碍物在线有效时低速绕行，否则停车；跟车位于避障之后，前车太近停车，其余距离按配置速度输出 `V vx 0 wz`。

## 4. 已验证内容

本机源码语法检查：

```text
python -m compileall -q upper_computer\src
```

Windows 本地 dry-run 验证：

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements-local.txt
.venv\Scripts\python.exe -m compileall -q src
.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok --runtime-log tmp\smoke.jsonl
```

Atlas 源码语法检查：

```bash
python3 -m compileall -q src
```

Atlas 运行环境验证：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

结果：

- `cv2`、`numpy`、`yaml`、`acl` 在上述环境中可导入。
- `traffic_light.om` 可以加载。
- 当前 `traffic_light.om` 输入为 `images [1,3,640,640]`，输出包括 `[1,25200,6]` decoded tensor 和 3 个 YOLO head。
- 空白合成图推理可执行，后处理输出 0 个检测；拆分耗时约为预处理 94-96ms、ACL execute 121-126ms、后处理小于 1ms。
- `source none` 场景会安全发送 `S` 并退出。
- `--comm dry-run --serial-test` 能发送 `PING`、`ST`、`S` 并收到 dry-run `OK`。
- 按 2026-07-07 下位机新协议核对后，正常运行默认启动流程改为 `PING`、`ST`、`MODE RC`、`ARM`、`HB 1`；退出时发送 `S`、`DISARM`。`--motion-test` 和单条运动命令调试继续使用 `MODE TEST`。
- 摄像头已识别为 `1080P USB Camera`，OpenCV 可通过 `camera_id=0` 读取 `480x640x3` 图像；`camera_id=1` 不可用。
- 2026-07-09 本地验证：`python -m compileall -q src scripts tests` 通过；`python -m unittest discover -s tests -v` 8 项通过；dry-run HTTP 验证 `ARM -> V -> S -> DISARM` 状态链路通过。
- 2026-07-09 追加验证：曲线循迹与不可信状态测试共 11 项通过；`--disable-detector` OpenCV-only smoke 通过。
- 2026-07-10 跟车/避障链路本地验证：`python -m compileall -q src tests` 通过；`python -m unittest discover -s tests -v` 24 项通过；`src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok` 通过，运行日志包含 `obstacle_*` 字段。
- 摄像头 dry-run 5 帧验证通过，`lane_offset` 有输出，运行日志包含 `traffic_raw`、`traffic_stable`、`lane_offset`、`motion_command`、`serial_tx`。
- 摄像头对准红灯 dry-run 30 帧验证通过：15 帧有 YOLO detection，`traffic_raw=RED` 15 帧，`traffic_stable=RED` 24 帧，frame 6 起进入稳定红灯，`RED_STOP` 输出 `S`。
- 上述摄像头和红灯验证均使用 `--comm dry-run`，未连接或控制 STM32。
- 2026-07-07 上车最终检查：摄像头枚举为 `/dev/video0`，STM32 通过 CH340 枚举为 `/dev/ttyUSB0`；`/dev/ttyACM0` 不响应当前协议。摄像头当时未对准赛道或红绿灯，因此只验证采集、推理和 dry-run 控制链路，不评估循迹/红绿灯效果。
- 已在串口进入 `MODE RC`/`ARM` 前增加检测器预热，避免首次 OM 推理冷启动超过下位机 500ms failsafe 窗口。
- 2026-07-07 循迹上车试跑：赛道对准后 dry-run 30 帧稳定输出 `T 250 0`，`lane_offset` 约 `-0.006`，无红灯误判。首次真串口试跑因 500ms failsafe 在第一条 `T` 被拦截，随后增加独立 `HB` 心跳线程和串口发送锁；修复后真串口 10 帧短跑通过，输出 `T 250 -1/-2`，最后 `S` + `DISARM` 正常。
- 2026-07-07 本机按最新下位机文档复核：`compileall`、`local_dry_run.ps1 -Mode smoke`、dry-run `serial-test`、dry-run `motion-test`、单条 `--send "V 0 0 0"` 均已通过；`motion-test` 现在包含 `V` 向量运动测试和 `DISARM/MODE SAFE` 收尾。
- 2026-07-07 循迹算法升级：`LaneDetector` 先分割黑色赛道地毯支撑区，再只在地毯附近提取白色边沿线；加入候选线宽/边缘碎片过滤、双线间距约束和连续帧中心平滑，降低大理石地面、墙面、衣物/鞋手等杂物对 `lane_offset` 的影响。使用 `training/captures/20260707_capture/photos/` 下 117 张实采图回归，117 张均输出有效 `lane_offset`，连续帧范围约 `[-0.222, +0.128]`；用户给出的 `_0096.jpg` 主程序 image dry-run 输出 `lane_offset=-0.010864`、`T 250 0`。
- 2026-07-07 循迹控制/串口策略升级：`TrackingController` 增加 `lane_offset` 误差低通、单帧跳变限制、速度/角度输出限变、小角度死区和 `line lost` 低速 `T` 搜索；大偏差默认仍走 `T <speed> <angle>`，仅在配置打开后才允许持续大偏差转 `SL/SR`。`ControlTick` 增加循迹 `T` 命令小变化合并和 keepalive 周期刷新，停车 `S` 保持优先；`Stm32Serial`/`DryRunComm` 增加串口命令去多余空格、转大写、空命令/非 ASCII 拒绝。验证通过：`compileall`、控制/串口行为断言、用户 `_0096.jpg` image dry-run、`local_dry_run.ps1 -Mode smoke`、dry-run `serial-test`、dry-run `motion-test`。
- 2026-07-07 100 帧实车弯道试跑后确认原转向过保守：`Kp=35` 使 `lane_offset=0.18` 仅输出约 `6` 度，且 `ControlTick` 小角度合并导致更新偏慢，实际表现为基本不入弯。已将循迹默认调到 `Kp=100`、`Kd=8`、`angle_limit=60`、`angle_deadband=1`、`angle_rate_limit=24`，弯道最低速度降到 `220`，循迹 keepalive 缩短到 `0.12s`；主输出仍为 `T speed angle`，不恢复 `SL/SR` 主控。
- 2026-07-07 右转入口视角复核：实车画面仍在赛道上，但弯道白线靠近画面边缘，原 `LaneDetector` 的赛道支撑区外扩过窄且边缘过滤偏严，导致 60 帧中仅 3 帧有效、误进入 `line_lost`。已将 `road_dilate_size` 调到 `25`、`edge_margin_ratio` 调到 `0.02`；同一组右弯 debug 帧离线回放从 `3/60` 有效提升到 `60/60` 有效。
- 2026-07-07 50 帧右转复测显示视觉和串口均稳定，但多数中等偏差仍只输出十几度，实车仍脱离弯道。控制层已加入弯道增强：`abs(lane_offset) >= 0.10` 时转角至少 `40` 度、速度压到 `210` 左右，大偏差继续允许接近 `60` 度；`angle_rate_limit` 放宽到 `40`，便于更快给出入弯动作。
- 2026-07-08 按最新下位机向量控制说明，上位机正常循迹和跟车主输出从 `T speed angle` 切换为 `V vx 0 wz`：`angle_error` 先由 `lane_offset` 的 PD 结果得到，再按 `wz=angle_error*8` 限制到 `-400..400`；当前保守分段速度为 `340/300/240/170`，死区 `3` 度，丢线短时低速保持受限上一转向、持续丢线 `S`。`DryRunComm` 已同步新的 `V` 四轮分配公式，主循环增加 `control_repeat_interval=0.05s` 的控制命令重发线程。
- 2026-07-08 150 帧实车长跑中车辆一度脱离黑色赛道、驶向大理石地面；日志显示 `lane_valid=149/150`，但 `wz` 大跳变较多，说明视觉侧仍可能把地面边界/杂物误判为赛道线，控制侧也会跟随瞬时左右翻转。已追加保守保护：`LaneDetector` 需要 ROI 底部存在足够黑色赛道支撑，扫描带有效数提高到 3；`TrackingController` 对弯道中的反向误差要求连续 3 帧确认，弯道增强从 24 度渐进到 60 度，弯道保持 0.6s 且限速 260，默认速度降为 `340/300/240/170`，`wz_rate_limit` 降到 240，短时丢线保持上一转向但限制到 `+-160`。运行日志新增 `motion_error`、`motion_angle`、`motion_wz`，用于区分视觉误判和控制映射问题。
- 2026-07-08 当前右弯入口静态摄像头 dry-run 30 帧验证：`lane_offset` 稳定约 `+0.126`，控制输出稳定 `V 170 0 256`，未出现左右抖动；叠加图中估计车道中心位于画面中心右侧，符合当前右弯入口视角。该结果说明当前单帧识别合理，但长跑仍需观察动态帧中的中心跳变和出赛道后的 fail-safe 行为。
- 2026-07-08 为复盘右弯中误输出左转的问题，`--save-debug` 已扩展为逐帧循迹 debug 保存：每帧写出 `raw_*.jpg` 原图、`frame_*.jpg` YOLO 叠加图、`lane_*.jpg` 循迹中心/扫描带/候选线叠加图、`lane_masks_*.jpg` ROI + road mask + line mask 组合图。后续实车测试应同时保存 `--runtime-log tmp/<name>.jsonl` 和 `--save-debug tmp/<name>_debug`，否则只能看数值曲线，无法确认错误线段来源。
- 2026-07-08 根据现场观察，摄像头视角应偏近，避免车辆仍在直道时被远处弯道提前带偏。`LaneDetector` 已将 ROI 顶部下移并裁掉部分远场扫描，加入车道宽度历史、中心突变拒绝和扫描带中心分散过滤，用于拒绝“真实白线 + 地毯边缘”这类宽度不合理或中心不连续的误配。实时 overlay 和 JSONL 新增 `lane_type`、`lane_confidence`、`lane_width`、`lane_reason`、`lane_rejected_votes`，便于现场判断视觉误配还是控制问题。
- 2026-07-08 文档已明确：本地 `lower_computer/platformio/` 是旧版 PlatformIO 工程，本地 `lower_computer/stm32cubemx-keil/` 也可能是旧快照；下位机最终以同学仓库中的新版 Keil + STM32CubeMX 工程为准。Atlas 有线/无线 SSH、串口和实时图像接入步骤记录在项目根目录 `docs/Atlas接入与联调.md`。
- 2026-07-08 Atlas 无线链路验证通过：TP-LINK TL-WR802N 已配置为 `SmartCar-Atlas` AP，手机连接后可访问 Atlas `http://192.168.1.100/` 并看到 `ATLAS_OK`。当前 `192.168.1.100/24` 是临时加到 `eth0` 的 secondary 地址，后续需要固化；TP-LINK DHCP 池已改为 `192.168.1.150-192.168.1.199`，避免与 Atlas 静态地址冲突。后续任务整理在项目根目录 `docs/后续任务.md`。
- 2026-07-08 手机遥控脚本升级并部署到 Atlas：`scripts/remote_control.py` 默认 dry-run，live 后台服务由 `start_phone_remote_live.sh` 或 `install_phone_remote_service.sh` 启动；手机不需要输入命令，只访问 `http://192.168.1.100:9000`。页面打开后不会动车，点击“开始遥控”才打开 `/dev/ttyUSB0` 并发送 `PING/ST/MODE RC/ARM/HB 1`，随后启用 `V vx 0 wz`；取消/急停/退出统一发送 `S/DISARM` 并关闭串口。Atlas 侧已通过 `compileall`、dry-run smoke、dry-run serial-test；`http://192.168.137.100:9000/api/status`、start、move、cancel 接口验证通过。
- 2026-07-08 已在 Atlas 安装并启用 `smartcar-remote.service`，进程命令为 `/usr/local/miniconda3/bin/python /home/HwHiAiUser/intelligent-car/scripts/remote_control.py --port 9000 --live --serial /dev/ttyUSB0`。当前服务 `active`，监听 `0.0.0.0:9000`，`/api/status` 返回 `dry_run=false active=false comm_open=false`；即后台已就绪但未打开串口，手机网页点击“开始遥控”后才连接开发板并解锁。
- 2026-07-08 本地追加循迹与控制安全优化：`Stm32Serial` 使用 Linux 文件锁保证 `/dev/ttyUSB0` 只有一个进程持有；手机页面改为互斥 `STOP/MANUAL/AUTO`，模式切换先停车再释放或取得串口；AUTO 由后台服务启动 camera + serial + web-stream 子进程。`LaneDetector` 单线身份优先匹配最近可信左右边界，身份反转需连续 3 帧确认，单线补中心使用历史车道宽度；`TrackingController` 让交通状态基础速度真实限制最终 `vx`，并为单线低置信状态增加 `vx/wz` 上限。本地 7 项 unittest、compileall、主程序 dry-run smoke 和 Web HTTP 模式切换均通过，Atlas 实机串口锁和车辆动态效果待次日验证。
- 2026-07-10 三类模型 `traffic_follow_obstacle` 已在 Colab 完成训练、独立验证和 ONNX 导出，产物落地为 `D:\codex_project\Intelligent-System-Car\training\artifacts\traffic_follow_obstacle_export.zip`。当前验证结果约为：`all mAP@0.5=0.995 / mAP@0.5:0.95=0.767`，其中 `lead_car=0.800`、`obstacle=0.805`、`traffic_light=0.696`（`mAP@0.5:0.95`）。导出的 ONNX 输入为 `images [1,3,640,640]`，输出为一个 decoded tensor `[1,25200,8]` 加 3 个 YOLO head，已写交接文档 `docs/plan/atlas_traffic_follow_obstacle_handoff.md` 供 Atlas 上位机接手。 
- 2026-07-13 Atlas 已用 ATC 6.2.RC2 将三类 ONNX 转换为 `models/traffic_follow_obstacle.om`，目标 SoC 为 `Ascend310B4`；`config.yaml` 已切换到新 OM 和三类 labels。新模型加载、预热和 `source none` dry-run 安全流程通过。两张仓库车道测试图均完成推理和后处理，但不包含三类目标、检测数为 0；首张总延迟约 `1148ms` 并触发 `frame_stale -> S`，第二张约 `336ms`。真实分类检测和连续帧性能仍待验证。

## 5. 当前风险

| 项目 | 状态 | 说明 |
| --- | --- | --- |
| 摄像头实测 | 历史基础通过，当前未枚举 | 历史记录中 `/dev/video0` 可读；2026-07-13 转换后复核时 `/dev/video0` 不存在，需重新连接或检查摄像头后再做三分类 camera dry-run。 |
| 红绿灯模型 | 链路通过，精度待加强 | 红灯实测可检测并稳定输出 `S`；但训练素材不足 100 张，检测置信度多在 0.25-0.26 附近，漏检率偏高，需要补数据重训。 |
| 跟车/避障模型 | Atlas OM 已接入，真实检测待验证 | 三类模型 `traffic_follow_obstacle` 已完成 `.om` 转换、配置切换和加载 dry-run；仍需用图片/相机确认三类标签及 `lead_car_*`、`obstacle_*` 日志字段。 |
| STM32 实机串口 | 基础短跑通过 | 当前车上设备为 `/dev/ttyUSB0`，`PING/ST/S`、`MODE RC/ARM/HB/S/DISARM` 和低速 `T` 短跑已通过；仍需完整低速闭环复测。 |
| STM32 新安全流程 | dry-run 已适配 | 正常运行使用 `MODE RC` + `ARM` + `HB`；实机仍需在 STM32 上电后验证返回格式和 500ms failsafe 行为。 |
| RC 心跳保活 | 已补强 | 正常运行启动独立 `HB` 心跳线程，默认每 200ms 保活，避免视觉推理间隔触发 500ms failsafe。 |
| 现场闭环 | 未完成 | 尚未在真实赛道验证循迹、红灯停车和恢复行驶。 |
| Atlas 远程同步 | 本次按用户要求执行 | 2026-07-06 用户明确要求同步远端；后续是否常规恢复仍需用户确认。 |
| 循迹算法与控制 | 已加近场与连续性保护，待现场复测 | 视觉侧已针对黑色地毯、白色边沿线、灰白大理石地面和局部杂物做过滤，并要求 ROI 底部有黑色赛道支撑；本轮又加入近场优先、车道宽度历史、中心突变拒绝和候选分散过滤；控制侧已改为 `V vx 0 wz`、误差滤波、反向误差确认、输出限变、弯道限速保持和安全停车优先。 |
| Atlas 接入 | 待现场验证 | 先有线 SSH，再无线 SSH；先 dry-run，再 serial-test 和架空 motion-test，最后 camera + web-stream + runtime-log + save-debug。 |
| Worker 运行模式 | 基础设施已建，未默认启用 | 当前默认仍是顺序主循环；只有现场确认阻塞或旧帧堆积后再切换。 |
| 历史文档 | 已清理主入口 | 新文档以 `docs/README.md` 为入口，不再使用旧平铺文档路径。 |
| 计划文档 | 已补充 | `docs/plan/control_implementation_plan.md` 和 `docs/plan/runtime_pipeline_implementation_plan.md` 可直接指导上位机 agent 开工。 |

## 6. 下一步

1. 用 image/camera dry-run 确认三类检测标签正确，JSONL 中 `lead_car_*`、`obstacle_*` 字段能被真实填充。
2. 模型检测验证通过后，再进入低速真串口闭环，先测试停车保护，再测试低速绕障。
3. 用更多真实赛道视频复测升级后的 `LaneDetector` 和循迹控制参数，重点观察大理石边界、鞋/手/衣物遮挡、障碍物遮挡、急弯处的 `lane_offset` 连续性，以及 `V vx 0 wz` 的速度/转向变化是否足够平顺。
4. STM32 上电并确认串口后，先运行 serial-test，再考虑低速闭环测试。
5. 继续补充红绿灯、`lead_car` / `target_car` 和 `obstacle` 的车载数据；当前三类模型可先打通工程链路，但仍不是最终现场精度版本。
6. 在出现摄像头读取、推理或保存图片阻塞时，再启用 `src/runtime/` 的 Worker/有界队列基础设施。
7. 持续收集 dry-run、camera 和现场闭环日志用于实验报告。

后续从本机项目设计讨论中形成的上位机实施计划，应写入 `docs/plan/`，再由上位机 agent 按计划修改源码。

远端常规同步恢复前，除用户明确要求外，所有上位机源码修改只需要在本地仓库提交。
