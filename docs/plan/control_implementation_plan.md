# Atlas 循迹红绿灯串口控制实现状态与计划

更新时间：2026-07-08

本文档记录当前串口控制与循迹决策的实现状态，以及后续需要继续优化的方向。

## 1. 协议调整

最新主协议：

```text
MODE/MODE SAFE/MODE RC/MODE TEST/MODE AUTO
ARM/DISARM/HB
F [speed]
B [speed]
SL [speed]
SR [speed]
V vx vy wz
S
PING
SPD
SPD speed
ST
HELP
W fl fr rl rr
```

常规 Atlas 运行应按下位机安全流程进入 `RC`：

```text
PING
ST
MODE RC
ARM
HB 1
```

随后持续发送运动命令或 `HB seq`，退出时发送 `S` 和 `DISARM`。`MODE TEST` 只用于串口助手、`--motion-test` 和单条运动命令调试。

历史代码中的旧输出不得作为新主输出。当前映射约束：

| 旧输出 | 新输出 |
| --- | --- |
| `TURN speed angle` | `V vx 0 wz` |
| `STOP` | `S` |
| `STATUS` | `ST` |

## 2. 第一阶段状态

第一阶段独立串口和控制闭环已经形成 MVP，不强依赖真实视觉模型也可以做 dry-run 和串口冒烟测试。

2026-07-05 后，运行流水线计划中的结构化日志、运行数据结构、状态层、控制节拍和可选 Worker 基础设施也已落地。当前默认仍使用顺序主循环，不默认启用多线程 Worker。

已具备：

1. 串口 dry-run 和 serial-test。
2. 单条命令发送。
3. 基础运动测试序列。
4. 视觉状态到 `T/S/F/SL/SR` 的映射。
5. 红黄绿灯防抖和状态估计。
6. OM 模型加载和 YOLO 后处理。
7. `FramePacket`、`DetectionSnapshot`、`PerceptionState`、`RuntimeHealth` 运行数据结构。
8. `StateEstimator` 状态层：UNKNOWN 保持、线丢失计时、状态新鲜度和健康状态。
9. `ControlTick` 控制节拍：命令变化、发送间隔和红灯重复停车判断。
10. `--runtime-log <path>` JSONL 运行记录。
11. Windows 本地 dry-run 验证环境，见 `requirements-local.txt`。
12. `--no-detector-ok` 在本地缺少 Atlas 模型和 labels 时可以继续 dry-run。
13. 正常运行入口支持 `MODE RC`、`ARM`、初始 `HB` 和退出 `DISARM`；运动测试仍使用 `MODE TEST`。

尚未完成：

- 接真实摄像头实测。
- 现场闭环循迹和红绿灯控制。
- 跟车、避障等新模型协同。

## 3. 当前模块

当前主要模块：

```text
src/comm/stm32_serial.py
src/comm/dry_run_comm.py
src/control/motion_command.py
src/control/decision.py
src/control/state.py
src/control/state_estimator.py
src/control/control_tick.py
src/control/tracking_controller.py
src/runtime/queues.py
src/runtime/workers.py
src/vision/frame_source.py
src/vision/lane_detector.py
src/vision/traffic_light.py
src/vision/yolo_detector.py
src/vision/yolo_postprocess.py
src/utils/runtime_log.py
src/main.py
config.yaml
```

后续优先优化：

```text
src/vision/lane_detector.py
src/vision/traffic_light.py
src/control/state_estimator.py
src/control/tracking_controller.py
```

说明：

- `StateEstimator` 负责稳定状态和新鲜度，不直接写串口。
- `DecisionEngine` 负责行为优先级，不直接处理摄像头和串口细节。
- `TrackingController` 负责循迹、线丢失搜索和速度/角度输出。
- `ControlTick` 负责是否发送命令，不直接打开串口。
- `src/runtime/` 只提供后续 Worker/有界队列基础设施，当前默认主流程仍是顺序主循环。

## 4. 串口功能计划

Windows 本地 dry-run 验证：

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements-local.txt
.venv\Scripts\python.exe src\main.py --comm dry-run --serial-test
.venv\Scripts\python.exe src\main.py --comm dry-run --motion-test
.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok --runtime-log tmp\control_smoke.jsonl
```

本地脚本入口：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode smoke
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode serial-test
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode motion-test
```

命令行建议：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --serial-test
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --serial-test
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --send "F 300"
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --send "S"
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --send "V 0 0 0"
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --motion-test
```

Atlas 脚本入口：

```bash
./scripts/atlas_run.sh --source none --comm dry-run --max-frames 1 --no-detector-ok
./scripts/atlas_run.sh --comm dry-run --serial-test
./scripts/atlas_run.sh --comm serial --serial /dev/ttyUSB0 --serial-test
./scripts/atlas_run.sh --comm serial --serial /dev/ttyUSB0 --motion-test
```

`--serial-test` 发送：

```text
PING
ST
S
```

`--motion-test` 发送：

```text
MODE TEST
F 300
S
B 300
S
SR 300
S
SL 300
S
V 300 0 100
S
V 300 0 -100
S
V 300 0 0
S
V -300 0 0
S
V 0 -300 0
S
V 0 300 0
S
V 300 0 -100
S
V 300 0 100
S
V 0 0 0
S
DISARM
MODE SAFE
```

所有发送都要遵守：

```text
send interval >= 50ms
line ending = \n
encoding = ASCII
```

## 5. 循迹控制计划

状态层输出：

```text
PerceptionState:
  lane_valid
  lane_offset
  image_width
  traffic_light
  traffic_confidence
  frame_age_ms
  perception_age_ms
  health
```

误差优先使用 `lane_offset`：

```text
lane_offset = (line_center_x - image_width / 2) / (image_width / 2)
```

PD 控制先生成视觉角度误差，再转为 `V` 向量命令：

```text
angle_error = clamp(Kp * lane_offset + Kd * d_error, -60, 60)
if abs(angle_error) < 3:
  angle_error = 0
wz = clamp(angle_error * 8, -400, 400)
vy = 0
```

默认参数：

```text
vx_straight = 340
vx_small_turn = 300
vx_medium_turn = 240
vx_large_turn = 170
Kp = 100
Kd = 8
large_error_threshold = 0.25
curve_error_threshold = 0.10
curve_min_angle = 24
curve_boost_full_error = 0.22
curve_hold_time = 0.6
curve_hold_speed = 260
angle_limit = 60
wz_limit = 400
wz_rate_limit = 240
```

主输出：

```text
V <vx> 0 <wz>
```

大偏差默认继续使用 `V vx 0 wz` 转向闭环，避免视觉瞬时抖动时突然横移：

```text
abs(error) <= 0.25 -> V <vx_by_angle> 0 <wz>
abs(error) >  0.25 -> V 170 0 <limited_wz>
```

现场弯道实测发现 `lane_offset` 在 `0.10..0.20` 时已经需要明显转向，单纯 PD 输出十几度不足以入弯；但固定 40 度又会让中等误差过猛，且误判地面边缘时风险较高。因此正常循迹会在 `abs(error) >= curve_error_threshold` 时从 `curve_min_angle` 开始渐进增强，到 `curve_boost_full_error` 时接近 `angle_limit`，再映射到 `wz`。进入弯道后保持短时间限速，反向误差需要连续确认，避免单帧左右翻转直接把车带出赛道。

如现场确认麦轮横移更适合赛道修正，可通过 `use_strafe_for_large_error=true` 打开持续大偏差后的 `SL/SR` 辅助；默认保持关闭。

当前 `LaneDetector` 已从单纯亮度二值化升级为：

```text
黑色赛道地毯支撑区，且 ROI 底部必须有足够黑色赛道
  -> 地毯附近白色边沿线提取
  -> 扫描带候选线段过滤
  -> 双线优先中心估计
  -> 单线 left/right 身份记忆
  -> 底部扫描带锚点判断
  -> 中心连续性约束和短时 coast
```

这样可以降低灰白大理石地面、墙面、衣物/鞋手等杂物对循迹的干扰，也避免只剩单线时每帧重新猜左右线导致车道中心跳到反方向。`LaneDetector` 当前会输出 `DOUBLE`、`SINGLE_LEFT`、`SINGLE_RIGHT`、`COAST`、`LOST`，并把 `lane_confidence`、`lane_identity`、`lane_reason` 写入运行状态和 JSONL 日志。后续现场仍需继续调 ROI、地毯阈值、扫描带、线宽、身份阈值和中心平滑参数。

控制层已同步加入循迹专用保护：

```text
lane_offset + lane_detected
  -> 控制层误差低通和单帧最大跳变限制
  -> COAST 可短时保留控制用偏移，但 lane_detected=false 会进入丢线计时
  -> 单线/低置信度/coast 自动降速并限制 angle_error/wz
  -> PD angle_error 计算
  -> angle_error 转 wz
  -> 按交通灯状态执行 GREEN/YELLOW/UNKNOWN 速度上限
  -> vx/wz 输出限变
  -> 小角度死区归零
  -> line lost 短时低速 V 直行，超时 S
```

串口发送层已同步加入循迹节流：

```text
V 命令小幅 vx/vy/wz 变化先合并
V 命令按 lane_keepalive_interval 周期刷新，并由 control_repeat_interval 线程固定频率重发上一条已发送成功的 V 命令
S 停车命令保持优先发送
串口命令统一去多余空格、转大写、拒绝空命令和非 ASCII
```

## 6. 红黄绿灯计划

状态：

```text
RED
YELLOW
GREEN
UNKNOWN
```

防抖：

```text
stable_frames = 3..5
stable_time = 300..500ms
```

当前实现位置：

```text
src/vision/traffic_light.py     单帧 ROI HSV 和连续帧稳定输出
src/control/state_estimator.py  UNKNOWN 保持和状态新鲜度
src/control/control_tick.py     RED_STOP 重复发送 S
```

动作：

```text
RED -> S, every 200..500ms resend S
YELLOW -> base_speed 250..350 and continue tracking
GREEN -> base_speed 500..700 and continue tracking
UNKNOWN < 1s -> keep previous state
UNKNOWN >= 1s -> slow tracking or S
```

## 7. 安全计划

- Ctrl+C、异常、摄像头断开、推理异常：发送 `S`。
- 串口 `ERR`、`timeout`、`UNKNOWN`：进入安全状态并发送 `S`。
- 线丢失：短时低速搜索，超时后发送 `S`。
- 帧或感知结果过期：进入 `ERROR_STOP` 并发送 `S`。
- 不使用 `F 1000` 起步。
- 正常循迹不使用 `W`。

## 8. 验收

基础验收：

```powershell
.venv\Scripts\python.exe -m compileall -q src
.venv\Scripts\python.exe src\main.py --comm dry-run --serial-test
.venv\Scripts\python.exe src\main.py --comm dry-run --motion-test
.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok --runtime-log tmp\control_smoke.jsonl
```

Atlas 端验收：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --serial-test
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --serial-test
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --motion-test
```

闭环验收：

- 线在中间时输出 `V 340 0 0` 或接近值。
- 线偏右时输出正 `wz` 的 `V vx 0 wz`。
- 线偏左时输出负 `wz` 的 `V vx 0 wz`。
- 双线可靠时 `lane_mode=DOUBLE`，单线可靠时保持 `SINGLE_LEFT` 或 `SINGLE_RIGHT` 身份。
- 单线、低置信度或 `COAST` 时应降速并限制 `angle_error/wz`。
- 红灯稳定时输出 `S`。
- 黄灯稳定时降速。
- 绿灯稳定时正常速度。

## 9. 后续建议

优先顺序：

1. 用真实摄像头验证 `FrameSource(camera)`、YOLO 检测、HSV 判色和 JSONL 运行记录。
2. 用现场图片和视频调 `LaneDetector`。
3. 补充 Atlas 运行脚本，默认加载 Ascend 环境并使用 Miniconda Python。
4. 只有确认摄像头、推理、显示保存或串口发送互相阻塞时，才启用 `src/runtime/` Worker/队列拆分。
