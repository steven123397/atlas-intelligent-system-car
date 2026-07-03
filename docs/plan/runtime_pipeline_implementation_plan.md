# 上位机运行流水线实施计划

更新时间：2026-07-03

本文档给直接修改 `src/` 的上位机开发 agent 使用。目标是在不推倒当前 MVP 的前提下，把现有顺序主循环逐步演进为更容易离线回放、调参、摄像头实测和现场闭环的运行流水线。

当前不要求迁移到 ROS 2、MindX DataFlow 或其他复杂框架。第一版继续使用已验证的 Ascend 环境、Miniconda Python 和现有 Python 模块。

## 1. 当前基线

当前主链路：

```text
FrameSource
  -> YoloDetector
  -> TrafficLightRecognizer + LaneDetector
  -> DecisionEngine / TrackingController
  -> MotionCommand
  -> Stm32Serial or DryRunComm
```

当前关键约束：

- Atlas 上运行前必须加载 Ascend 环境，并使用 `/usr/local/miniconda3/bin/python`。
- STM32 主协议是 `F/B/SL/SR/T/S` 和 `PING/SPD/ST/HELP/W`。
- 不要恢复旧 `CMD,v=...`，也不要把 `TURN/STOP/STATUS` 当作新主输出。
- 串口发送间隔不小于 50 ms，控制频率建议 10 到 20 Hz。
- 上位机退出、异常、摄像头断开、推理异常或串口异常时必须发送 `S`。

## 2. 推荐目标形态

长期排布目标：

```text
Supervisor / main
  -> CaptureWorker
  -> PerceptionWorker
  -> StateEstimator
  -> Behavior / Decision
  -> ControlTick
  -> SerialWorker
  -> Recorder / Replay
```

第一版可以仍然是单进程顺序执行，但代码边界应先按上述职责整理。只有当摄像头读取、推理、显示保存或串口发送互相拖慢时，再引入线程和有界队列。

## 3. 阶段一：结构化日志和离线回放

目标：先让一次运行可以被复盘，不改变现有控制逻辑。

建议修改：

- 在 `src/main.py` 中统一记录每帧的结构化字段。
- 如有必要，新增轻量记录模块，例如 `src/utils/runtime_log.py`。
- `--save-debug` 继续保存调试图，但日志应独立于图片保存。
- dry-run、图片目录、视频文件和 camera 输入应尽量输出同一种日志格式。

建议日志字段：

```text
frame_id
timestamp_ms
source
detections_count
traffic_raw
traffic_stable
lane_offset
line_valid
behavior_mode
motion_command
serial_tx
serial_status
serial_rx
latency_ms
```

验收：

```bash
python3 -m compileall -q src
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

期望：

- 程序仍能安全发送 `S` 并退出。
- 日志中能看到帧状态、决策模式和串口 TX/RX。
- 无真实摄像头时也能产生可用于报告的 dry-run 日志。

## 4. 阶段二：明确运行数据结构

目标：让感知、状态、决策和串口之间传递明确数据，而不是依赖零散变量。

建议新增或整理的数据结构：

```text
FramePacket:
  frame_id
  timestamp_ms
  source
  image

DetectionSnapshot:
  detections
  latency_ms
  ok
  error

PerceptionState:
  frame_id
  timestamp_ms
  frame_age_ms
  perception_age_ms
  lane_valid
  lane_offset
  traffic_light
  traffic_confidence
  obstacle_state
  target_car_visible

RuntimeHealth:
  frame_ok
  detector_ok
  serial_ok
  stale
  error_reason
```

建议落点：

- 优先放在 `src/control/decision.py` 或新增 `src/control/state.py`。
- 如果后续运行时对象变多，再考虑新增 `src/runtime/` 包。
- 先保持字段少而稳定，不要一次性为所有未来功能建大而全的数据模型。

验收：

- `DecisionEngine.decide()` 的输入语义更清晰。
- 红绿灯、循迹和异常状态都能从同一种 `PerceptionState` 或等价对象进入决策层。
- 现有 dry-run 和 serial-test 不受影响。

## 5. 阶段三：独立状态层

目标：把单帧感知结果变成稳定状态，避免模型输出直接驱动串口。

建议新增：

```text
src/control/state_estimator.py
```

职责：

- 红绿灯防抖：连续 `3..5` 帧或 `300..500 ms` 后才切换稳定状态。
- `UNKNOWN` 保持：短时间沿用上一稳定状态，超时后降速或停车。
- 线丢失计时：短时搜索，超时进入停车。
- 状态新鲜度：`frame_age_ms` 或 `perception_age_ms` 超过阈值时进入安全降级。
- 后续障碍物危险区和目标车距离估计也放在这里。

不在状态层做：

- 不直接发送串口命令。
- 不决定最终行为优先级。
- 不写死 STM32 协议文本。

验收：

- 单帧红灯/绿灯抖动不会直接反复停车/起步。
- 摄像头帧结束或推理异常会产生可解释的安全状态。
- 决策层能根据 `RuntimeHealth` 或状态新鲜度进入 `ERROR_STOP`。

## 6. 阶段四：控制节拍和串口节流

目标：把串口发送频率从逐帧推理速度里解耦出来。

建议新增或整理：

```text
src/control/control_tick.py
```

职责：

- 固定 10 到 20 Hz 控制节拍。
- 命令未变化时允许跳过发送。
- 红灯稳定停车时按 `200..500 ms` 周期重复发送 `S`。
- 保证任意两次串口发送间隔不小于 50 ms。
- 串口返回 `ERR`、`timeout`、`UNKNOWN` 时触发安全停车。

注意：

- `Stm32Serial` 和 `DryRunComm` 已经有发送间隔能力时，不要重复写复杂节流逻辑；控制层只需要明确何时应该发送。
- `W` 只用于轮位调试，不进入正常控制 tick。

验收：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --serial-test
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --motion-test
```

期望：

- `PING`、`ST`、`S` 正常返回 dry-run OK。
- 运动测试命令仍是 `F/B/SL/SR/T/S`。
- 异常退出路径仍发送 `S`。

## 7. 阶段五：再决定是否拆 Worker 和队列

只有满足以下任一条件，才进入多线程或有界队列改造：

- 摄像头读取会阻塞推理和控制。
- YOLO 推理速度明显低于控制频率。
- 保存调试图片或显示窗口拖慢串口发送。
- 现场测试中出现因为旧帧堆积导致的错误动作。

推荐队列：

```text
FramePacket queue       maxsize = 1 或 2，只保留最新帧
PerceptionState queue   maxsize = 1，只保留最新状态
Command queue           maxsize = 1，只保留最新命令
```

原则：

- 实时控制宁可丢旧帧，也不要处理过期帧。
- 任何 worker 异常都要汇报给 supervisor，再进入安全停车。
- 多线程只解决阻塞和实时性问题，不改变感知、状态、决策、控制的语义边界。

## 8. 建议提交顺序

建议分成小提交：

1. `add runtime replay logging`
2. `introduce perception state records`
3. `add state estimator`
4. `separate control tick throttling`
5. `add optional runtime workers`

每个提交至少验证：

```bash
python3 -m compileall -q src
```

Atlas 上涉及运行链路时再验证：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

## 9. 风险和停止条件

遇到以下情况先停止重构，优先保留可运行 MVP：

- 摄像头实测前无法判断线程化收益。
- 新数据结构导致现有 dry-run、serial-test 或 motion-test 失败。
- 控制 tick 改动导致 `S` 不能稳定发送。
- 多线程改造让异常处理路径变得不清晰。

当前最重要目标仍是：

```text
摄像头帧 -> 感知 -> 稳定状态 -> 决策 -> 控制 -> STM32 串口命令
```

先让这条链路可回放、可解释、可安全停车，再追求更复杂的运行时排布。
