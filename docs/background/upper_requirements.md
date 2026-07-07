# Atlas 上位机需求文档

本文档以最新下位机协议文档 `docs/background/lower_level_protocol.md` 为准。旧的 `TURN/STOP/STATUS` 主协议已经调整为新的 `T/S/ST`，并补充 `MODE/ARM/DISARM/HB` 安全流程和 `V vx vy wz` 向量运动命令。

## 1. 项目定位

Atlas 200I DK A2 作为智能小车上位机，负责视觉输入、循迹、红绿灯识别、状态决策和串口命令生成。STM32 下位机负责接收串口文本命令并驱动麦克纳姆轮底盘。

当前分工：

```text
本地仓库：训练资料、代码维护、文档和检查脚本
Google Colab：YOLO 训练、验证、ONNX 导出
Atlas：ONNX 转 OM、实时推理、循迹决策、串口控制 STM32
STM32：底盘运动执行
```

Atlas 项目目录：

```text
/home/HwHiAiUser/intelligent-car
```

## 2. 已确认环境

- Atlas 系统：Ubuntu 22.04 LTS，aarch64。
- NPU：Ascend 310B4。
- CANN / ATC：`/usr/local/Ascend/ascend-toolkit/6.2.RC2`。
- Python：3.9。
- 运行 Python：优先 `/usr/local/miniconda3/bin/python`，并先 `source /usr/local/Ascend/ascend-toolkit/set_env.sh`。
- Atlas 串口设备：当前车上 CH340 枚举为 `/dev/ttyUSB0`；如果后续改为直连板载 UART，再按现场枚举使用 `/dev/ttyAMA0` 或 `/dev/ttyAMA1`。
- 本地资料包已放到 Atlas 项目目录：`atlas_yolov5.zip`、`python-periphery.zip`。
- 摄像头可能尚未接入，程序必须支持 `image`、`video`、`camera`、`none` 输入源。

## 3. 下位机串口协议

串口参数：

```text
USART1
115200 baud
8 data bits
1 stop bit
None parity
None flow control
ASCII text
line ending: \n or \r\n
case insensitive
space-separated arguments
```

Atlas 默认：

```text
serial device: /dev/ttyUSB0
baudrate: 115200
read timeout: 0.05..0.1s
send interval: >= 50ms
recommended send rate: 10..20Hz
```

### 3.1 主运动命令

| 命令 | 功能 | 示例 |
| --- | --- | --- |
| `F [speed]` | 前进 | `F 500` |
| `B [speed]` | 后退 | `B 300` |
| `SL [speed]` | 左平移 | `SL 300` |
| `SR [speed]` | 右平移 | `SR 300` |
| `T speed angle` | 兼容行进中转向 | `T 500 -20` |
| `V vx vy wz` | 向量运动，Atlas 正常循迹主输出 | `V 400 0 -150` |
| `S` | 停止 | `S` |

重要调整：

- Atlas 正常循迹和跟车主命令使用 `V vx vy wz`，不要再以 `TURN speed angle` 或旧 `CMD,v=...` 作为主输出。
- `T speed angle` 只作为下位机兼容命令和手动调试能力保留。
- 停车主命令使用 `S`，不要再以 `STOP` 作为主输出。
- 状态查询主命令使用 `ST`，不要再以 `STATUS` 作为主输出。

### 3.2 调试与状态命令

| 命令 | 功能 | 期望返回 |
| --- | --- | --- |
| `PING` | 通信测试 | `OK PONG` |
| `MODE` | 查询当前模式 | `OK MODE mode=SAFE armed=0 failsafe=0` |
| `MODE RC` | 进入遥控模式 | `OK MODE mode=RC armed=0 failsafe=0` |
| `MODE TEST` | 进入串口测试模式 | `OK MODE mode=TEST armed=1 failsafe=0` |
| `ARM` | 遥控模式下解锁 | `OK ARM mode=RC timeout=500` |
| `DISARM` | 上锁并停车 | `OK DISARM mode=RC` |
| `HB [seq]` | 心跳保活 | `OK HB seq=1 mode=RC armed=1 failsafe=0` |
| `SPD` | 查询默认速度 | `OK SPD default=500` |
| `SPD speed` | 设置默认速度 | `OK SPD default=600` |
| `ST` | 查询状态 | `OK ST ver=1 mode=RC armed=1 failsafe=0 ...` |
| `HELP` | 查询命令帮助 | 多行命令说明 |
| `W fl fr rl rr` | 四轮原始速度调试 | 调试返回 |

`W` 只用于轮子方向和轮位调试，不进入正常循迹控制。

常规 Atlas 运行启动流程：

```text
PING
ST
MODE RC
ARM
HB 1
```

正常运行时持续发送运动命令或 `HB seq`，退出、异常或急停时发送 `S` 和 `DISARM`。`MODE TEST` 仅用于串口助手、`--motion-test` 或单条运动命令调试。

## 4. 速度和转向约定

速度范围：

```text
speed: 0..1000
default speed: 500
max speed parameter: 1000
step_freq = speed * 4000 / 1000
```

参考：

```text
250 -> 1000 Hz
500 -> 2000 Hz
750 -> 3000 Hz
1000 -> 4000 Hz
```

循迹建议：

```text
normal tracking speed: 300..700
debug speed: 300..500
turn angle limit: -45..45
do not jump from S to F 1000
```

## 5. 上位机状态机

推荐状态：

| 状态 | 条件 | 输出 |
| --- | --- | --- |
| `INIT` | 程序启动 | 发送 `PING/ST/MODE RC/ARM/HB` 后进入循迹 |
| `TRACK` | 线有效且无红灯 | 根据横向误差发送 `T`，必要时短时 `SL/SR` |
| `RED_STOP` | 稳定识别红灯 | 重复发送 `S` |
| `YELLOW_SLOW` | 稳定识别黄灯 | 降速循迹 |
| `GREEN_GO` | 稳定识别绿灯 | 恢复正常循迹 |
| `LINE_LOST` | 赛道线丢失 | 短时低速搜索，超时后 `S` |
| `ERROR_STOP` | 串口、摄像头、推理异常 | 发送 `S` |

红绿灯识别必须防抖。建议同一颜色连续识别 `3..5` 帧，或持续 `300..500 ms` 后再切换状态。

`UNKNOWN` 不建议立刻停车：

```text
UNKNOWN < 1s: 保持上一状态
UNKNOWN >= 1s: 降速循迹或停车
```

## 6. 视觉输出接口

每帧视觉模块建议输出：

```text
line_valid: bool
line_center_x: float | None
image_width: int
traffic_state: RED | YELLOW | GREEN | UNKNOWN
confidence: float
```

归一化横向误差：

```text
center_x = image_width / 2
error = (line_center_x - center_x) / center_x
```

含义：

| error | 含义 | 建议动作 |
| --- | --- | --- |
| `error > 0` | 线在画面右侧 | 向右修正 |
| `error < 0` | 线在画面左侧 | 向左修正 |
| `error ~= 0` | 基本居中 | 前进 |

## 7. 循迹控制策略

### 7.1 推荐方案：`V vx 0 wz`

推荐先从 `lane_offset` 生成视觉角度误差，再转换为下位机向量速度：

```text
angle_error = clamp(Kp * error + Kd * (error - last_error) / dt, -60, 60)
if abs(angle_error) < 3:
    angle_error = 0
wz = clamp(angle_error * 8, -400, 400)
vy = 0
```

推荐初值：

```text
Kp(error->deg) = 100
Kd(error->deg) = 8
vector Kp(deg->wz) = 8
wz clamp = -400..400
vx clamp = 150..450
dead zone = 3 deg
curve_error_threshold = 0.10
curve_min_angle = 24
curve_boost_full_error = 0.22
curve_hold_time = 0.6
curve_hold_speed = 260
angle clamp = -60..60
wz rate limit = 240
```

弯道入口使用渐进转向增强：

```text
if abs(error) >= curve_error_threshold:
    boosted = curve_min_angle..angle_limit by abs(error)
    angle_error = sign(error) * max(abs(angle_error), boosted)
```

进入弯道后短时间保持保守速度，并要求反向较大误差连续确认，避免单帧误检导致左右猛跳。

`vx` 按 `abs(angle_error)` 分段：

```text
abs(angle_error) <= 5      -> vx = 340
5  < abs(angle_error) <=15 -> vx = 300
15 < abs(angle_error) <=30 -> vx = 240
abs(angle_error) > 30      -> vx = 170
```

发送示例：

```text
V 340 0 0
V 300 0 80
V 240 0 240
V 170 0 -320
```

### 7.2 暂不使用横移

第一版循迹和视觉转弯固定 `vy=0`，暂不主动输出 `SL/SR` 或 `V vx vy wz` 中的横移分量。后续如果实测麦轮横移对回线更稳定，再单独打开并调参。

## 8. 红黄绿灯策略

红灯：

```text
stable RED -> S
RED_STOP 中每 200..500 ms 重发 S
```

黄灯：

```text
stable YELLOW -> base_speed = 250..350，继续循迹
如果比赛规则要求黄灯停车，则按红灯处理
```

绿灯：

```text
stable GREEN -> base_speed = 500..700，进入 TRACK
```

未知：

```text
UNKNOWN < 1s: 保持上一状态
UNKNOWN >= 1s: 降速循迹或 S
```

## 9. 串口模块实现要求

第一选择仍为 Python 标准库：

```text
os.open + termios + select
```

暂不强依赖 `pyserial`。如果标准库实现遇到现场问题，再考虑 `python-periphery` 或 `pyserial`。

串口模块必须支持：

- 打开 `/dev/ttyUSB0` 或命令行指定设备。
- 设置 `115200 8N1`。
- `send_line(command)` 自动补 `\n`。
- 识别 `OK`、`ERR`、`timeout`、`UNKNOWN`。
- 收到 `ERR`、`timeout`、`UNKNOWN` 后进入安全状态。
- 程序退出、异常、Ctrl+C、摄像头断开时尽量发送 `S`。
- 限制发送频率，间隔不小于 50 ms。

启动测试：

```text
PING -> expect OK PONG
ST   -> expect OK ST ...
MODE RC -> expect OK MODE mode=RC ...
ARM -> expect OK ARM ...
HB 1 -> expect OK HB ...
S -> expect OK ...
DISARM -> expect OK DISARM ...
```

基础运动测试：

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
MODE SAFE
```

## 10. 项目结构建议

```text
/home/HwHiAiUser/intelligent-car/
  README.md
  config.yaml
  src/
    main.py
    vision/
      frame_source.py
      yolo_detector.py
      traffic_light.py
      lane_detector.py
    control/
      decision.py
      motion_command.py
      tracking_controller.py
    comm/
      stm32_serial.py
      dry_run_comm.py
    utils/
      logger.py
      config.py
```

## 11. 资料包使用要求

`atlas_yolov5.zip` 和 `python-periphery.zip` 已放在 Atlas 项目目录。统一解压到：

```text
/home/HwHiAiUser/intelligent-car/third_party/
```

不要解压到项目根目录，不要直接修改 `third_party/` 原始代码。需要复用时复制少量必要逻辑到 `src/` 并注明来源。

`atlas_yolov5.zip` 可参考：

- YOLO 推理流程。
- YOLO 后处理。
- OpenCV 巡线参考。

`python-periphery.zip` 仅作为串口备选方案。

## 12. 验收标准

串口验收：

- dry-run 能打印 `PING`、`ST`、`S`。
- serial 能打开当前 STM32 设备，车上 CH340 默认为 `/dev/ttyUSB0`。
- `PING` 收到 `OK PONG`。
- `ST` 收到 `OK ST ...`。
- 正常运行能进入 `MODE RC` 并 `ARM`，退出时能 `DISARM`。
- `S` 可以停车。
- 基础运动测试序列能逐条发送并返回 `OK` 或明确错误。
- 无响应时程序不崩溃，并进入安全状态。

循迹验收：

- 能根据 `line_center_x` 和 `image_width` 计算 `error`。
- 能按 PD 参数生成 `angle_error`，并输出 `V vx 0 wz`。
- `vx` 限制在安全范围。
- `wz` 限制在 `-400..400`。
- 红灯稳定后输出 `S`。
- 黄灯稳定后降速循迹。
- 绿灯稳定后正常循迹。
- 线丢失或异常时输出 `S`。

## 13. 当前不要做的事

- 不要继续使用旧的 `CMD,v=...,s=...` 协议。
- 不要以 `TURN/STOP/STATUS` 作为主输出命令。
- 不要正常循迹时使用 `W`。
- 不要每一帧无节制发送串口命令。
- 不要单帧红绿灯结果直接控制停车或起步。
- 不要一开始使用 `F 1000` 或大角度转向。
- 不要强依赖摄像头、模型、下位机都已经接入；保留 dry-run。
