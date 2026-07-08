# 下位机驱动配置与串口命令说明

本文档记录当前 STM32 下位机的电机驱动配置、串口协议、遥控安全流程和调试命令。Atlas200I DK A2 上位机和手机 App 遥控服务应按本文档与下位机通信。

## 1. 固件职责

当前下位机负责：

- 通过 `USART1` 接收 ASCII 文本命令。
- 根据串口命令设置四轮目标速度。
- 完成麦克纳姆轮速度换算。
- 使用 `FR` 方向信号和 `STEP` 脉冲驱动 LV8731V 多路步进电机模块。
- 执行遥控模式、解锁、心跳、超时停车等安全逻辑。

底层轮子转动逻辑保持不变：

```text
FR 引脚决定方向
STEP 引脚按 half_period_us 周期高低电平翻转
STEP 频率决定轮子速度
```

## 2. 串口配置

| 项目 | 当前配置 |
| --- | --- |
| 串口 | USART1 |
| TX | PA9 |
| RX | PA10 |
| 波特率 | 115200 |
| 数据位 | 8 bit |
| 停止位 | 1 bit |
| 校验 | None |
| 硬件流控 | None |
| 命令格式 | ASCII 文本 |
| 结束符 | `\r\n` 或 `\n` |
| 大小写 | 命令不区分大小写 |

## 3. LV8731V GPIO 映射

| 功能 | STM32 引脚 | LV8731V 信号 |
| --- | --- | --- |
| 驱动使能/待机释放 | PE5 | ST |
| 前左轮方向 | PE7 | FRA |
| 前左轮 STEP | PE8 | STEPA |
| 前右轮方向 | PE9 | FRB |
| 前右轮 STEP | PE10 | STEPB |
| 后左轮方向 | PE11 | FRC |
| 后左轮 STEP | PE12 | STEPC |
| 后右轮方向 | PE13 | FRD |
| 后右轮 STEP | PE14 | STEPD |

当前 `PE15`、`PB10`、`PB11` 在 CubeMX 中配置为输出，但当前驱动逻辑暂未使用。

## 4. 当前参数

| 参数 | 当前值 | 代码宏 |
| --- | --- | --- |
| 协议版本 | `1` | `DRIVE_PROTOCOL_VERSION` |
| 最大速度参数 | `1000` | `DRIVE_MAX_SPEED` |
| 默认速度 | `500` | `DRIVE_DEFAULT_SPEED` |
| STEP 限制 | `1000` | `DRIVE_STEP_LIMIT` |
| 最大 STEP 频率 | `4000 Hz` | `DRIVE_MAX_STEP_FREQ_HZ` |
| 最小 STEP 半周期 | `125 us` | `DRIVE_STEP_MIN_HALF_US` |
| 最大转向角参数 | `90` | `DRIVE_MAX_TURN_ANGLE_DEG` |
| 遥控命令超时 | `500 ms` | `DRIVE_CMD_TIMEOUT_MS` |

速度到 STEP 频率的换算：

```text
step_freq = abs(speed) * 4000 / 1000
```

参考值：

| speed | STEP 频率 |
| --- | --- |
| 250 | 1000 Hz |
| 500 | 2000 Hz |
| 750 | 3000 Hz |
| 1000 | 4000 Hz |

## 5. 安全模式

上电默认状态：

```text
mode=SAFE
armed=0
failsafe=0
```

模式说明：

| 模式 | 说明 |
| --- | --- |
| `SAFE` | 安全模式，不允许运动 |
| `RC` | 遥控模式，`ARM` 后允许运动 |
| `TEST` | 串口测试模式，进入后可直接手动发送运动命令，不需要 `ARM/HB` |
| `AUTO` | 自动模式预留，当前不建议用于运动 |

`RC` 模式下，运动命令必须满足：

```text
mode=RC
armed=1
failsafe=0
```

否则返回类似：

```text
ERR LOCKED cmd=F mode=SAFE armed=0 failsafe=0
```

进入 `RC` 并 `ARM` 后，如果 `500 ms` 内没有收到有效运动命令或 `HB` 心跳，下位机会自动停车并返回：

```text
ERR FAILSAFE timeout
```

串口助手手动调试时建议使用 `TEST` 模式：

```text
MODE TEST
F 300
S
```

`TEST` 模式不触发 `RC` 心跳超时，适合验证串口通信、方向和轮子动作。测试结束后建议发送：

```text
DISARM
MODE SAFE
```

## 6. 推荐遥控流程

Atlas 上位机启动后：

```text
PING
ST
MODE RC
ARM
HB 1
```

遥控过程中每 `100..200 ms` 发送一次 `HB seq`，或者持续发送运动命令。App 松手、页面关闭、网络断开、服务退出或点击急停时发送：

```text
S
DISARM
```

超时后恢复遥控：

```text
MODE RC
ARM
```

## 7. 通信与状态命令

| 命令 | 参数 | 功能 |
| --- | --- | --- |
| `PING` | 无 | 通信测试 |
| `HELP` | 无 | 输出命令帮助 |
| `ST` | 无 | 查询完整状态 |
| `SPD` | 无 | 查询默认速度 |
| `SPD speed` | `0..1000` | 设置默认速度 |

返回示例：

```text
OK PONG
OK SPD default=500
OK ST ver=1 mode=RC armed=1 failsafe=0 default=500 timeout=500 max=1000 step_limit=1000 step_hz=4000 en=1 fl=0 fr=0 rl=0 rr=0
```

## 8. 模式与安全命令

| 命令 | 功能 | 示例返回 |
| --- | --- | --- |
| `MODE` | 查询当前模式 | `OK MODE mode=SAFE armed=0 failsafe=0` |
| `MODE SAFE` | 进入安全模式并停车 | `OK MODE mode=SAFE armed=0 failsafe=0` |
| `MODE RC` | 进入遥控模式并停车 | `OK MODE mode=RC armed=0 failsafe=0` |
| `MODE TEST` | 进入串口测试模式并停车 | `OK MODE mode=TEST armed=1 failsafe=0` |
| `MODE AUTO` | 进入自动模式预留 | `OK MODE mode=AUTO armed=0 failsafe=0` |
| `ARM` | 遥控模式下解锁 | `OK ARM mode=RC timeout=500` |
| `DISARM` | 上锁并停车 | `OK DISARM mode=RC` |
| `HB [seq]` | 心跳保活 | `OK HB seq=1 mode=RC armed=1 failsafe=0` |

注意：

- `ARM` 只有在 `MODE RC` 后才能成功。
- `MODE TEST` 会先停车并设置 `armed=1`，用于手动串口测试。
- 其他 `MODE` 切换会先停车并清除 `armed`。
- `HB` 只刷新超时时间，不改变当前运动目标。

## 9. 基础运动命令

以下命令在 `RC` 模式下要求 `mode=RC armed=1 failsafe=0`；在 `TEST` 模式下可以直接执行。

| 命令 | 参数 | 功能 |
| --- | --- | --- |
| `F [speed]` | 可选 | 前进 |
| `B [speed]` | 可选 | 后退 |
| `SL [speed]` | 可选 | 左平移 |
| `SR [speed]` | 可选 | 右平移 |
| `T speed angle` | 必填 | 行进中转向 |
| `S` | 无 | 停止 |

`T speed angle` 中：

| 参数 | 范围 | 说明 |
| --- | --- | --- |
| `speed` | `-1000..1000` | 行进速度 |
| `angle` | `-90..90` | 负数左转，正数右转 |

示例：

```text
F 500
B 300
SL 300
SR 300
T 500 -20
T 500 20
S
```

## 10. 向量运动命令

`V` 命令适合 App 摇杆和 Atlas 上位机连续控制。

```text
V vx vy wz
```

| 参数 | 范围 | 含义 |
| --- | --- | --- |
| `vx` | `-1000..1000` | 前后速度，正数前进，负数后退 |
| `vy` | `-1000..1000` | 横移速度，正数右移，负数左移 |
| `wz` | `-1000..1000` | 旋转速度，正数右转，负数左转 |

示例：

```text
V 500 0 0       # 前进
V -500 0 0      # 后退
V 0 -400 0      # 左平移
V 0 400 0       # 右平移
V 400 0 -150    # 前进并左转
V 400 0 150     # 前进并右转
V 0 0 0         # 四轮目标速度为 0
```

`V` 内部调用 `Drive_SetVector(vx, vy, wz)`，不会改变底层 STEP 翻转逻辑。

当前下位机向量分配：

```text
front_left  = vx + vy + wz
front_right = vx - vy - wz
rear_left   = vx - vy + wz
rear_right  = vx + vy - wz
```

循迹第一版不使用横移，固定 `vy=0`，因此 `wz > 0` 时左侧轮更快、右侧轮更慢，小车右转；`wz < 0` 时小车左转。

## 11. 四轮原始调试命令

```text
W fl fr rl rr
```

| 参数 | 含义 |
| --- | --- |
| `fl` | 前左轮逻辑速度 |
| `fr` | 前右轮逻辑速度 |
| `rl` | 后左轮逻辑速度 |
| `rr` | 后右轮逻辑速度 |

示例：

```text
W 300 300 300 300
W 300 -300 300 -300
```

`W` 只建议用于轮位和方向调试，正常 App 遥控优先使用 `V`。

## 12. 返回信息

初始化成功：

```text
OK DRIVE READY ver=1 mode=SAFE armed=0 max=1000 default=500 step_limit=1000 step_hz=4000 turn_angle=90 timeout=500
```

运动成功：

```text
OK V mode=RC armed=1 failsafe=0 en=1 fl=300 fr=300 rl=300 rr=300
OK F mode=RC armed=1 failsafe=0 en=1 fl=500 fr=500 rl=500 rr=500
OK S mode=RC armed=1 failsafe=0
```

错误信息：

```text
ERR ARM MODE mode=SAFE
ERR LOCKED cmd=F mode=SAFE armed=0 failsafe=0
ERR FAILSAFE timeout
ERR USAGE: T speed angle
ERR USAGE: V vx vy wz
ERR USAGE: W fl fr rl rr
ERR UART LINE TOO LONG
ERR UNKNOWN CMD: xxx
```

## 13. 调试流程

### 13.1 通信测试

```text
PING
ST
```

期望：

```text
OK PONG
mode=SAFE armed=0 failsafe=0
```

### 13.2 解锁遥控

```text
MODE RC
ARM
ST
```

期望：

```text
mode=RC armed=1 failsafe=0
```

### 13.3 低速运动测试

建议先将车轮架空。

```text
F 300
S
B 300
S
SL 300
S
SR 300
S
```

### 13.4 向量控制测试

```text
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
```

### 13.5 超时停车测试

执行：

```text
MODE RC
ARM
F 300
```

然后停止发送任何命令。约 `500 ms` 后应返回：

```text
ERR FAILSAFE timeout
```

查询：

```text
ST
```

期望包含：

```text
armed=0 failsafe=1
```

## 14. 调向说明

如果某个电机方向相反，优先修改 `Core/Src/drive.c` 顶部对应的：

```c
WHEEL_FL_DIR_SIGN
WHEEL_FR_DIR_SIGN
WHEEL_RL_DIR_SIGN
WHEEL_RR_DIR_SIGN
```

如果整块驱动板的 FR 电平定义相反，再修改：

```c
DRIVE_DIR_FORWARD_LEVEL
DRIVE_DIR_REVERSE_LEVEL
```

## 15. 上位机控制建议

- App 正常遥控优先发送 `V vx vy wz`。
- 按钮遥控可以继续使用 `F/B/SL/SR/T/S`。
- App 按下按钮时发送运动命令，松手立即发送 `S`。
- App 或 Atlas 每 `100..200 ms` 发送一次 `HB` 保活。
- App 断开、Atlas 服务退出、串口异常或用户急停时发送 `S` 和 `DISARM`。
- 下位机底层 STEP 翻转逻辑没有被遥控协议改变。
