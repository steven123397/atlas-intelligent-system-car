# Atlas 循迹红绿灯串口控制实现计划

本文档用于指导板端 Codex 基于最新下位机协议实现串口控制与循迹决策。

## 1. 协议调整

最新主协议：

```text
F [speed]
B [speed]
SL [speed]
SR [speed]
T speed angle
S
PING
SPD
SPD speed
ST
HELP
W fl fr rl rr
```

历史代码中的主输出需要调整：

| 旧输出 | 新输出 |
| --- | --- |
| `TURN speed angle` | `T speed angle` |
| `STOP` | `S` |
| `STATUS` | `ST` |

## 2. 第一阶段目标

先实现独立串口和控制闭环，不强依赖真实视觉模型。

优先级：

1. 串口 dry-run 和 serial-test。
2. 单条命令发送。
3. 基础运动测试序列。
4. 视觉状态到 `T/S/F/SL/SR` 的映射。
5. 红黄绿灯防抖和状态机。
6. 接真实摄像头和模型。

## 3. 需要新增或修改的模块

建议修改：

```text
src/comm/stm32_serial.py
src/comm/dry_run_comm.py
src/control/motion_command.py
src/control/decision.py
src/main.py
config.yaml
```

建议新增：

```text
src/control/tracking_controller.py
```

## 4. 串口功能计划

命令行建议：

```bash
python3 src/main.py --comm dry-run --serial-test
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --serial-test
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --send "F 300"
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --send "S"
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --motion-test
```

`--serial-test` 发送：

```text
PING
ST
S
```

`--motion-test` 发送：

```text
F 300
S
B 300
S
SR 300
S
SL 300
S
T 300 20
S
T 300 -20
S
```

所有发送都要遵守：

```text
send interval >= 50ms
line ending = \n
encoding = ASCII
```

## 5. 循迹控制计划

视觉模块输出：

```text
line_valid
line_center_x
image_width
traffic_state
confidence
```

误差：

```text
error = (line_center_x - image_width / 2) / (image_width / 2)
```

PD 控制：

```text
angle = clamp(Kp * error + Kd * (error - last_error) / dt, -45, 45)
speed = base_speed * (1 - slow_ratio * abs(error))
speed = clamp(speed, 200, 800)
```

默认参数：

```text
base_speed = 500
min_speed = 250
Kp = 35
Kd = 5
slow_ratio = 0.5
large_error_threshold = 0.25
```

主输出：

```text
T <speed> <angle>
```

大偏差可短时辅助：

```text
error > 0.25  -> SR 300
error < -0.25 -> SL 300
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
- 不使用 `F 1000` 起步。
- 正常循迹不使用 `W`。

## 8. 验收

基础验收：

```bash
python3 src/main.py --comm dry-run --serial-test
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --serial-test
python3 src/main.py --comm serial --serial /dev/ttyAMA0 --motion-test
```

闭环验收：

- 线在中间时输出 `T 500 0` 或接近值。
- 线偏右时输出正角度 `T speed angle`。
- 线偏左时输出负角度 `T speed angle`。
- 红灯稳定时输出 `S`。
- 黄灯稳定时降速。
- 绿灯稳定时正常速度。
