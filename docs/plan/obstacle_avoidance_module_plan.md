# 避障模块实施方案

更新时间：2026-07-10

本文档基于当前仓库源码，给出 Atlas 上位机避障模块的落地方案。当前项目主链路已经具备摄像头输入、YOLO 检测、红绿灯识别、车道检测、跟车状态、决策控制和 STM32 `V vx vy wz` 向量运动输出；避障模块应沿用现有架构，以小范围增量方式接入。

## 1. 当前项目判断

主运行链路位于 `src/main.py`：

```text
FrameSource
-> YoloDetector
-> TrafficLightRecognizer + FollowCarRecognizer + LaneDetector
-> StateEstimator
-> DecisionEngine / TrackingController
-> MotionCommand
-> Stm32Serial or DryRunComm
```

与避障直接相关的现有能力：

- `src/vision/yolo_postprocess.py` 已有统一的 `Detection(label, class_id, score, box)` 数据结构。
- `src/vision/follow_car.py` 已实现基于检测框面积、高度和中心偏移的目标状态估计，可作为避障识别器的代码风格参考。
- `src/control/state.py` 的 `PerceptionState` 已预留 `obstacle_state: str = "NONE"`，但当前没有被主链路填充。
- `src/control/decision.py` 的决策顺序目前为运行健康检查、红灯停车、跟车、车道异常、循迹。
- `src/control/motion_command.py` 已支持 `avoid` 模式下的 `SL/SR`，同时当前主控更推荐 `V vx vy wz`。
- 下位机协议支持 `V vx vy wz`，其中 `vy > 0` 右移，`vy < 0` 左移，适合后续做低速横向绕障。

已确认约束：

- 赛道障碍物为静态障碍，位置和距离车头的距离不固定。
- 后续 YOLO 模型会提供障碍物识别类别。
- 车辆支持 `V vx vy wz` 向量控制，可横移绕障。
- 没有超声波、红外、TOF 或深度相机，避障只能依赖单目摄像头。
- 决策优先级保持为：运行健康异常和红灯最高，其次障碍物，再其次跟车和循迹。

当前限制：

- 单目无法直接测距，只能用检测框尺寸、底边位置、车道 ROI 位置估计风险。
- 障碍物位置不固定，不能假设障碍物只在赛道中心、左侧或右侧。
- 视觉误检和距离估计误差会直接影响车辆安全，因此进阶绕障必须带严格停车兜底。

## 2. 目标与边界

核心目标：

- 遇到静态障碍物时，优先尝试低速绕障，而不是只停车。
- 绕障过程中持续保持车道约束，不能为了绕障脱离赛道。
- 障碍物过近、车道不可靠、绕行方向不明确或检测状态抖动时，立即退回停车。
- 避障状态进入运行日志和 debug overlay，方便现场回放。
- 不破坏现有红灯停车、循迹、跟车和串口安全流程。

安全目标：

- `CRITICAL` 障碍物必须停车。
- `BLOCKED` 障碍物在满足绕行条件时低速绕行；不满足条件时停车。
- `WATCH` 障碍物只限速观察，不直接横移。

非目标：

- 不做复杂全局路径规划。
- 不依赖未接入的雷达、超声波或深度相机。
- 不修改下位机协议。
- 不在车道状态不可靠时强行绕障。

## 3. 推荐模块划分

新增视觉模块：

```text
src/vision/obstacle.py
```

建议提供：

```python
@dataclass(frozen=True)
class ObstacleState:
    present: bool = False
    confidence: float = 0.0
    label: str = ""
    center_offset: float | None = None
    side: str = "CENTER"          # LEFT / CENTER / RIGHT / UNKNOWN
    distance_level: str = "UNKNOWN" # FAR / MID / NEAR / TOO_CLOSE
    threat_level: str = "CLEAR"   # CLEAR / WATCH / BLOCKED / CRITICAL
    box_height_ratio: float = 0.0
    box_area_ratio: float = 0.0
    bottom_ratio: float = 0.0
    stable_frames: int = 0
    lost_frames: int = 0
```

```python
class ObstacleRecognizer:
    def __init__(self, ...config):
        ...

    def update(self, frame: np.ndarray, detections: Iterable[Detection]) -> ObstacleState:
        ...
```

设计原则：

- 代码风格对齐 `FollowCarRecognizer`，保持无模型依赖、只消费 YOLO 检测结果。
- 只选择落在前方行驶走廊内的最高风险候选框。
- 使用连续帧稳定和丢失保持，避免单帧误检造成指令抖动。
- 输出结构化状态，不直接生成运动命令。

## 4. 障碍物识别逻辑

### 4.1 标签来源

配置新增：

```yaml
obstacle:
  labels:
    - obstacle
    - cone
    - block
    - person
    - box
  min_confidence: 0.30
  hold_frames: 3
```

如果后续模型 label 仍然只有 `traffic_light`，避障模块应正常返回 `CLEAR`，不影响主链路。

### 4.2 前方走廊判断

使用检测框中心点和底边位置估计障碍物是否位于本车前方：

```text
center_offset = (box_center_x - image_center_x) / image_center_x
bottom_ratio  = box_y2 / image_height
height_ratio  = box_height / image_height
area_ratio    = box_area / image_area
```

建议基础走廊规则：

```text
abs(center_offset) <= corridor_half_width
bottom_ratio >= roi_bottom_min_ratio
```

推荐初值：

```yaml
obstacle:
  corridor_half_width: 0.45
  roi_bottom_min_ratio: 0.45
```

由于障碍物位置不固定，绕障判断不应只看图像中心。车道检测可靠时，应优先把走廊中心从图像中心改为车道中心：

```text
corridor_center_offset = lane_offset
relative_offset = obstacle.center_offset - corridor_center_offset
```

`relative_offset` 用于判断障碍物相对车道中心的位置：

```text
relative_offset < -side_threshold  -> 障碍偏左，优先右移绕行
relative_offset > +side_threshold  -> 障碍偏右，优先左移绕行
其他情况                         -> 障碍接近车道中心，需要根据车道剩余空间和历史状态选择方向，否则停车
```

### 4.3 距离和威胁分级

无深度传感器时，距离分级用检测框高度、面积和底边位置联合估计。

推荐初值：

```yaml
obstacle:
  mid_height_ratio: 0.16
  near_height_ratio: 0.30
  too_close_height_ratio: 0.48
  mid_area_ratio: 0.025
  near_area_ratio: 0.10
  too_close_area_ratio: 0.22
  critical_bottom_ratio: 0.82
```

分级规则：

```text
TOO_CLOSE:
  height_ratio >= too_close_height_ratio
  or area_ratio >= too_close_area_ratio
  or bottom_ratio >= critical_bottom_ratio

NEAR:
  height_ratio >= near_height_ratio
  or area_ratio >= near_area_ratio

MID:
  height_ratio >= mid_height_ratio
  or area_ratio >= mid_area_ratio

FAR:
  otherwise
```

威胁级别：

```text
CLEAR    无有效障碍物
WATCH    远处或低置信障碍物，只降速
BLOCKED  前方走廊中近距离障碍物，进入避障或停车
CRITICAL 过近障碍物，立即 S
```

## 5. 状态层接入

`StateEstimator.update(...)` 增加 `obstacle_state` 参数，并填充到 `PerceptionState`。

建议把 `PerceptionState` 从单个字符串扩展为结构化字段，避免后续只能解析文本：

```python
obstacle_present: bool = False
obstacle_confidence: float = 0.0
obstacle_label: str = ""
obstacle_center_offset: Optional[float] = None
obstacle_side: str = "UNKNOWN"
obstacle_distance_level: str = "UNKNOWN"
obstacle_threat_level: str = "CLEAR"
obstacle_stable_frames: int = 0
obstacle_lost_frames: int = 0
```

保留原有 `obstacle_state` 字段作为兼容摘要：

```text
CLEAR / WATCH / BLOCKED / CRITICAL
```

## 6. 决策优先级

建议 `DecisionEngine.decide()` 的顺序调整为：

```text
运行健康异常       -> S
红灯               -> S
障碍物 CRITICAL    -> S
障碍物 BLOCKED     -> AVOID 或 S
跟车               -> FOLLOW / FOLLOW_STOP
车道丢失超时       -> S
车道 unreliable    -> S
正常循迹           -> V vx 0 wz
```

原因：

- 红灯和运行健康仍是最高安全约束。
- 障碍物应优先于跟车。前方普通障碍物和目标车不同，不能默认跟随。
- `BLOCKED` 是否绕行必须依赖车道可靠性和侧向空间判断；不满足条件时停车。

避障控制策略：

```text
WATCH    -> 限速后继续循迹
BLOCKED  -> 条件满足时低速绕行，否则 S
CRITICAL -> S
```

低速绕行规则：

```text
BLOCKED + lane_valid + obstacle偏左 + 右侧空间足够 -> V avoid_vx +avoid_vy limited_wz
BLOCKED + lane_valid + obstacle偏右 + 左侧空间足够 -> V avoid_vx -avoid_vy limited_wz
BLOCKED + obstacle接近中心 + 历史绕行方向有效 -> 沿历史方向低速绕行
BLOCKED + 条件不足或方向不明确 -> S
CRITICAL -> S
```

推荐绕行输出初值：

```yaml
control:
  obstacle_watch_speed_limit: 180
  obstacle_avoid_vx: 120
  obstacle_avoid_vy: 180
  obstacle_avoid_wz_limit: 120
  obstacle_side_threshold: 0.15
  obstacle_center_hold_frames: 2
  obstacle_avoid_enabled: true
```

绕行命令示例：

```text
V 120 180 0    # 低速前进并右移
V 120 -180 0   # 低速前进并左移
S              # 条件不足或过近停车
```

## 7. 主循环改动点

`src/main.py` 建议改动：

1. `DEFAULT_CONFIG` 增加 `obstacle` 配置段。
2. import `ObstacleRecognizer`。
3. 初始化：

```python
obstacle = ObstacleRecognizer(**cfg["obstacle"])
```

4. 每帧检测后：

```python
obstacle_state = obstacle.update(frame_packet.image, detection_snapshot.detections)
```

5. 调用状态估计时传入：

```python
state = state_estimator.update(
    ...,
    obstacle_state=obstacle_state,
)
```

6. 运行日志增加障碍物字段。
7. debug overlay 绘制障碍物框、威胁级别和绕行方向。

## 8. 日志与可视化

`RuntimeLogRecord` 建议新增：

```python
obstacle_present: bool = False
obstacle_label: str = ""
obstacle_confidence: float = 0.0
obstacle_center_offset: float | None = None
obstacle_side: str = "UNKNOWN"
obstacle_distance_level: str = "UNKNOWN"
obstacle_threat_level: str = "CLEAR"
```

overlay 建议新增：

```text
OBSTACLE: CLEAR / WATCH / BLOCKED / CRITICAL
label/confidence
distance_level
avoid direction: LEFT / RIGHT / STOP
```

现场调试必须同时保存：

```bash
--runtime-log tmp/<case>.jsonl
--save-debug tmp/<case>_debug
```

这样可以回放确认是模型误检、距离阈值问题、车道判断问题，还是控制映射问题。

## 9. 测试计划

单元测试建议新增：

```text
tests/test_obstacle.py
```

覆盖：

- 无目标检测时返回 `CLEAR`。
- 非障碍物 label 被忽略。
- 低置信障碍物被忽略。
- 中心前方大框输出 `CRITICAL`。
- 远处小框输出 `WATCH` 或 `FAR`。
- 连续丢失 `hold_frames` 内保持状态，超过后回到 `CLEAR`。
- 多个候选框时选择风险最高者。

决策测试补充到 `tests/test_lane_and_control.py` 或单独新增：

- `CRITICAL` 障碍物输出 `S`。
- `BLOCKED` 且未启用绕行输出 `S`。
- `WATCH` 时循迹速度被限制。
- 红灯和障碍物同时出现时仍为 `RED_STOP`。
- 健康异常和障碍物同时出现时仍为 `ERROR_STOP`。

本地验证命令：

```powershell
python -m compileall -q src scripts tests
python -m unittest discover -s tests -v
python src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

Atlas 验证命令：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

## 10. 分阶段实施顺序

### 阶段 A：感知与日志接入

- 新增 `ObstacleState` 和 `ObstacleRecognizer`。
- 新增配置段。
- 主循环计算并记录障碍物状态。
- overlay 显示障碍物状态。
- 决策层先只接入测试开关，默认可通过配置控制是否影响运动。

验收标准：

- 无障碍物模型时主程序行为完全不变。
- runtime log 能看到 `obstacle_threat_level=CLEAR`。

### 阶段 B：进阶绕障决策

- `DecisionEngine` 接入 `WATCH`、`BLOCKED` 和 `CRITICAL`。
- `CRITICAL` 默认输出 `S`。
- `BLOCKED` 在 `obstacle_avoid_enabled=true` 且车道可靠时输出低速 `V vx vy wz` 绕障。
- `BLOCKED` 在车道不可靠、方向不明确或状态不稳定时输出 `S`。
- `WATCH` 限制最大速度，但仍使用现有循迹。

验收标准：

- 单元测试覆盖红灯、健康异常、障碍物、跟车、循迹之间的优先级。
- dry-run 图片或视频中出现可绕行障碍物时输出低速 `V`。
- 过近障碍物、车道不可靠或方向不明确时输出 `S`。
- 无障碍物时循迹输出保持原逻辑。

### 阶段 C：现场低速闭环

- `obstacle_avoid_enabled` 默认开启，但现场首测必须使用低速参数。
- 只在 `lane_valid=True`、车道非 `unreliable`、障碍物非 `CRITICAL` 时允许绕行。
- 根据障碍物相对车道中心的左右偏移选择横移方向。
- 对接近中心的障碍物，只有历史方向稳定或人工指定默认方向时才绕行。
- 用 `V vx vy wz` 输出低速横移，并保持严格速度上限。

验收标准：

- 绕行开关关闭时退回停车保护。
- 绕行开关开启后，只在满足条件时输出低速 `V`。
- 车道丢失、障碍物过近或串口异常时立即 `S`。

### 阶段 D：模型和现场调参

- 采集障碍物数据：锥桶、箱子、路障、人、赛道杂物。
- 训练或替换包含 `traffic_light`、`lead_car`、`obstacle` 等类别的 YOLO 模型。
- 更新 `models/*labels.txt`、`config.yaml` 的 `class_num` 和 labels。
- 使用 `runtime-log + save-debug` 进行阈值回放调参。

验收标准：

- 常见障碍物召回稳定。
- 误检不会造成高频停车和指令抖动。
- 实车低速测试中，`CRITICAL` 能在接触前稳定停车。

## 11. 风险与处理

| 风险 | 影响 | 处理 |
| --- | --- | --- |
| 单目距离估计不准 | 过晚停车或频繁误停 | 用框高度、面积、底边位置联合判断；`CRITICAL` 阈值保守；现场用低速调参 |
| 模型障碍物类别效果不足 | 漏检或误检 | 采集静态障碍物数据并单独回放评估；低置信目标只进入 `WATCH` |
| 障碍物和前车混淆 | 把可跟随目标误判为障碍物 | `lead_car` 和 `obstacle` labels 分离；决策中障碍物优先但 label 可配置 |
| 绕行时丢线 | 车辆偏离赛道 | 绕行必须要求 `lane_valid` 且 `lane_type != unreliable`；丢线立即停车 |
| 障碍物位置不固定 | 固定方向绕行失败 | 基于障碍物相对车道中心的位置动态选择方向；中心障碍需历史方向或默认策略 |
| 横移方向错误 | 撞向障碍物或赛道边界 | 首测低速，保存 debug 图逐帧核对；方向不明确时停车 |
| 指令抖动 | 车辆动作不稳定 | 使用 `stable_frames`、`hold_frames`、速度限幅和 `ControlTick` 节流 |

## 12. 推荐结论

避障模块不要直接写进 `TrackingController`。更合理的边界是：

```text
ObstacleRecognizer 负责识别障碍物风险
StateEstimator 负责合并成 PerceptionState
DecisionEngine 负责安全优先级和是否绕行
TrackingController 继续只负责正常循迹
```

建议直接按进阶绕障目标实现，但必须把停车兜底作为同一阶段的一部分。也就是：系统能识别和记录障碍物后，`BLOCKED` 优先尝试低速 `V vx vy wz` 绕行；只要车道不可靠、障碍物过近、方向不明确或检测状态不稳定，就立即输出 `S`。这样实现路径与最终目标一致，同时不会牺牲安全边界。

## 13. 当前实现状态

更新时间：2026-07-10

当前避障功能已按本文档的进阶绕障目标接入上位机主链路。

已实现内容：

- 新增 `src/vision/obstacle.py`，提供 `ObstacleRecognizer` 和 `ObstacleState`。
- `ObstacleRecognizer` 复用现有 YOLO 检测结果，不额外执行模型推理。
- 无检测结果、无匹配障碍物 label、低置信度或避障关闭时，默认输出 `CLEAR`，不改变原有循迹、红绿灯和跟车行为。
- 支持 `CLEAR`、`WATCH`、`BLOCKED`、`CRITICAL` 四级威胁状态。
- `WATCH` 只做限速观察。
- `BLOCKED` 在车道可靠、状态稳定、绕行方向明确时输出低速 `V vx vy wz` 绕障。
- `BLOCKED` 在车道不可靠、检测不稳定、方向不明确或绕行开关关闭时输出 `S`。
- `CRITICAL` 立即输出 `S`。
- 避障已增加轻量状态机：`TRACK -> AVOIDING -> REJOINING -> TRACK`。
- 障碍物从 `BLOCKED/CRITICAL` 消失后，不再立即交还循迹；系统会先进入 `REJOINING`，用反向 `vy` 低速回正。
- `REJOINING` 阶段要求车道可靠；车道不可靠时停车兜底。
- 当 `lane_offset` 连续多帧回到中心阈值内，或回正超过最大帧数后，退出回正并恢复普通循迹。
- `DecisionEngine` 中避障优先级位于红灯/运行健康之后、跟车/循迹之前。
- `ControlTick` 和控制重发线程已允许 `AVOID`、`REJOIN` 模式的 `V` 指令周期重发。
- `RuntimeLogRecord` 已增加障碍物状态字段。
- Debug overlay 已增加障碍物状态面板。
- `config.yaml` 已增加障碍物识别阈值和绕障控制参数。

关键源码位置：

```text
src/vision/obstacle.py          障碍物识别与威胁分级
src/control/decision.py         避障优先级、停车兜底、绕障和回正状态机
src/control/state.py            PerceptionState 障碍物字段
src/control/state_estimator.py  障碍物状态合并
src/main.py                     主循环接入、日志和 overlay
src/utils/runtime_log.py        JSONL 运行日志字段
src/vision/overlay.py           Debug 画面障碍物面板
src/control/control_tick.py     AVOID 模式控制节拍
```

新增测试：

```text
tests/test_obstacle.py
tests/test_obstacle_decision.py
```

已验证命令：

```powershell
python -m compileall -q src scripts tests
python -m unittest tests.test_remote_modes tests.test_obstacle tests.test_obstacle_decision tests.test_follow_car tests.test_follow_decision -v
```

验证结果：

```text
compileall 通过
remote_modes + obstacle + obstacle_decision + follow_car + follow_decision 共 26 项测试通过
```

当前本机完整测试限制：

```text
python -m unittest discover -s tests -v
```

在当前 Windows 系统 Python 环境中会因为 `cv2` 与 `numpy` ABI 不兼容失败，错误为 `numpy.core.multiarray failed to import`。这是本机 OpenCV/Numpy 环境问题；新增避障测试已避免依赖 `cv2` 并单独通过。完整视觉测试应在修复本机 Python 环境或 Atlas 运行环境后再执行。

当前需要现场重点调参的参数：

```yaml
obstacle:
  min_confidence
  corridor_half_width
  roi_bottom_min_ratio
  mid_height_ratio
  near_height_ratio
  too_close_height_ratio
  mid_area_ratio
  near_area_ratio
  too_close_area_ratio
  critical_bottom_ratio

control:
  obstacle_avoid_vx
  obstacle_avoid_vy
  obstacle_avoid_wz_limit
  obstacle_avoid_clear_frames
  obstacle_rejoin_vx
  obstacle_rejoin_vy
  obstacle_rejoin_wz_limit
  obstacle_rejoin_center_threshold
  obstacle_rejoin_confirm_frames
  obstacle_rejoin_max_frames
  obstacle_watch_speed_limit
  obstacle_side_threshold
  obstacle_confirm_frames
  obstacle_center_default_direction
```

现场首测建议：

- 使用低速参数，不要直接提高 `obstacle_avoid_vx` 和 `obstacle_avoid_vy`。
- 同时开启 `--runtime-log` 和 `--save-debug`。
- 先用单个静态障碍物分别放在左侧、中心、右侧测试。
- 确认 `WATCH`、`BLOCKED`、`CRITICAL` 分级合理后，再做连续绕障测试。
