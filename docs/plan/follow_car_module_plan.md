# 跟车模块实施方案

更新时间：2026-07-10

## 0. 已确认需求

本节记录 2026-07-10 用户确认后的跟车模块约束，后续实现以本节为准。

已确认内容：

- 跟车目标由上层 YOLO 模型识别信号判断。
- 模型输出 label 固定为三类：`traffic_light`、`lead_car`、`obstacle`。
- 跟车模块只消费 `lead_car` 检测结果。
- 期望跟车距离控制在 25-35cm 区间。
- 前车停下或距离过近时，本车必须停下。
- 前车短暂丢失时采用保守保持策略：短暂保持低速，超过阈值后退出跟车。
- 跟车横向控制抛弃循迹，默认只跟随前车中心，即 `follow_lateral_mode=lead_only`。
- 优先级保持：运行健康异常/红灯 > 避障 > 跟车 > 普通循迹。

因此，初稿中提到的 `target_car`、`mixed` 默认横向模式、以及“跟车时混合车道中心”的内容只作为可选扩展，不作为当前实现默认目标。

## 0.1 与模型的关联方式

### 避障模块与模型的关联

避障模块不直接运行模型，它复用主链路里的 YOLO 检测结果：

```text
YoloDetector.detect(frame)
-> detections: list[Detection]
-> ObstacleRecognizer.update(frame, detections)
```

关联规则：

```text
Detection.label in obstacle.labels
```

当前配置里 `obstacle.labels` 包含：

```yaml
obstacle:
  labels:
    - obstacle
    - cone
    - block
    - box
    - person
```

根据你确认的新模型三类 label，后续应收敛为：

```yaml
obstacle:
  labels:
    - obstacle
```

也就是说，模型只要输出 `obstacle` 检测框，避障模块就会根据检测框的置信度、位置、面积、高度和底边位置，把它转成：

```text
CLEAR / WATCH / BLOCKED / CRITICAL
```

然后 `DecisionEngine` 根据威胁等级决定：

```text
WATCH    -> 限速观察
BLOCKED  -> 条件满足时低速绕障，否则 S
CRITICAL -> S
```

### 跟车模块与模型的关联

跟车模块同样不直接运行模型，也复用主链路 YOLO 检测结果：

```text
YoloDetector.detect(frame)
-> detections: list[Detection]
-> FollowCarRecognizer.update(frame, detections)
```

关联规则：

```text
Detection.label in follow_car.lead_labels
```

根据你确认的新模型三类 label，跟车配置应为：

```yaml
follow_car:
  lead_labels:
    - lead_car
```

也就是说，模型只要输出 `lead_car` 检测框，跟车模块就会根据检测框的置信度、中心偏移、面积和高度，生成：

```text
lead_car_present
lead_car_offset
lead_car_distance_level
lead_car_confidence
```

然后 `DecisionEngine` 根据距离等级决定：

```text
TOO_CLOSE -> FOLLOW_STOP -> S
NEAR      -> 低速跟车
MID       -> 正常跟车
FAR       -> 较高速度追近
```

当前跟车横向控制要按你的要求改为 `lead_only`：进入 `FOLLOW` 后，方向只看 `lead_car_offset`，不再混入 `lane_offset`。

本文档基于当前仓库源码，给出跟车模块的后续开发方案。当前项目已经具备跟车工程链路雏形：YOLO 检测结果进入 `FollowCarRecognizer`，生成 `FollowCarState`，再由 `StateEstimator` 合并到 `PerceptionState`，最后由 `DecisionEngine` 输出 `FOLLOW` 或 `FOLLOW_STOP`。后续开发重点不是从零搭建，而是补齐模型、目标选择、距离控制、状态稳定、日志回放和现场调参能力。

## 1. 当前状态

主链路中与跟车相关的位置：

```text
src/main.py
  -> YoloDetector.detect(...)
  -> FollowCarRecognizer.update(...)
  -> StateEstimator.update(..., lead_car_state=...)
  -> DecisionEngine.decide(...)
  -> MotionCommand("FOLLOW" / "FOLLOW_STOP")
  -> STM32 V vx 0 wz
```

已有能力：

- `src/vision/follow_car.py` 已有 `FollowCarRecognizer` 和 `FollowCarState`。
- `FollowCarRecognizer` 可按 label、置信度、检测框中心、面积和高度选择前车候选目标。
- `FollowCarState` 已包含：

```text
present
confidence
center_offset
box_height_ratio
box_area_ratio
distance_level
stable_frames
lost_frames
```

- `src/control/state.py` 已有 `lead_car_*` 字段，并兼容旧的 `target_car_*` 字段。
- `src/control/decision.py` 已有跟车决策：

```text
TOO_CLOSE -> FOLLOW_STOP -> S
FAR/MID/NEAR/UNKNOWN -> FOLLOW -> V speed 0 wz
```

- `config.yaml` 已有跟车检测和控制参数。

当前不足：

- 当前部署模型需要更新为三类输出：`traffic_light`、`lead_car`、`obstacle`。
- 跟车距离只按检测框高度/面积粗分为 `FAR/MID/NEAR/TOO_CLOSE`，没有更细的目标距离或目标速度估计。
- 跟车目标选择只偏向画面中心和大框，未处理多目标、目标切换和目标 ID 稳定。
- `FOLLOW` 当前直接混合车道误差和前车偏移，尚未区分“跟随前车中心”和“保持赛道中心”的不同场景。
- Debug overlay 主要显示车道和控制状态，未专门显示跟车目标框、距离等级和跟车原因。

## 2. 目标与边界

核心目标：

- 当前方有明确目标车时，小车能够保持安全距离低速跟随。
- 前车过近时稳定停车。
- 前车短暂丢失时保持短时间低速保守行驶或回退循迹。
- 前车长期丢失时恢复普通循迹，而不是继续盲目跟随。
- 跟车行为必须遵守红灯、避障、车道可靠性和串口安全约束。

优先级建议：

```text
运行健康异常       -> S
红灯               -> S
障碍物 CRITICAL    -> S
障碍物 BLOCKED     -> AVOID 或 S
前车 TOO_CLOSE     -> S
明确前车           -> FOLLOW
车道丢失/不可靠    -> S 或 line_lost 策略
正常循迹           -> V vx 0 wz
```

边界：

- 跟车模块不直接控制串口，只输出感知状态和决策命令。
- 不做复杂多目标跟踪器第一版，但需要避免明显的目标跳变。
- 不依赖未接入的深度相机、雷达或超声波。
- 不修改下位机协议，继续使用 `V vx vy wz`。

## 3. 模块设计

建议保留当前模块边界：

```text
FollowCarRecognizer 负责识别跟车目标和距离分级
StateEstimator 负责把 FollowCarState 合并到 PerceptionState
DecisionEngine 负责安全优先级和跟车控制
TrackingController 继续负责普通循迹
```

不建议把跟车逻辑写入 `TrackingController`，否则循迹参数和跟车参数会互相污染。

## 4. 感知层升级方案

当前 `FollowCarRecognizer` 可以继续作为入口，但建议补充以下能力。

### 4.1 目标类别配置

配置保留：

```yaml
follow_car:
  lead_labels:
    - lead_car
```

后续模型 label 确认后，需要同步更新：

```text
models/*labels.txt
config.yaml -> model.class_num
config.yaml -> follow_car.lead_labels
```

### 4.2 候选目标筛选

第一版候选规则：

```text
label in lead_labels
score >= min_confidence
box 有效
box bottom 在合理 ROI 内
box center 不过度偏离画面
```

建议新增配置：

```yaml
follow_car:
  lateral_limit: 0.75
  min_bottom_ratio: 0.30
  max_switch_offset_delta: 0.35
  max_switch_area_ratio_delta: 0.12
```

目的：

- 避免误跟画面边缘的非目标车。
- 避免远处小目标或背景误检抢占跟车目标。
- 减少多目标场景下左右目标来回切换。

### 4.3 目标稳定

建议给 `FollowCarRecognizer` 增加“目标连续性评分”：

```text
candidate_score =
  detection_score
  - center_offset_penalty
  + area_bonus
  + continuity_bonus
```

连续性依据：

- 与上一帧 `center_offset` 的距离。
- 与上一帧 `box_area_ratio` 的差异。
- 上一帧目标仍在 `hold_frames` 内。

如果新候选目标和历史目标差异太大，需要连续确认 `switch_confirm_frames` 后才切换。

## 5. 距离分级与速度策略

目标跟车距离区间为 25-35cm。由于当前只有单目摄像头，程序不能直接测量厘米距离，需要通过实车标定把检测框高度、面积和底边位置映射到距离等级。控制语义为：

```text
> 35cm     -> 允许追近
25-35cm   -> 低速稳定保持
< 25cm     -> 停车
```

当前距离分级可继续使用：

```text
FAR
MID
NEAR
TOO_CLOSE
UNKNOWN
```

建议根据现场数据调参：

```yaml
follow_car:
  mid_height_ratio: 0.12
  near_height_ratio: 0.32
  too_close_height_ratio: 0.52
  mid_area_ratio: 0.02
  near_area_ratio: 0.10
  too_close_area_ratio: 0.22
```

控制速度建议：

```yaml
control:
  follow_far_speed: 420
  follow_mid_speed: 320
  follow_near_speed: 250
  follow_unknown_speed: 180
```

策略：

```text
FAR        -> 较高跟随速度
MID        -> 正常跟随速度
NEAR       -> 低速跟随
TOO_CLOSE  -> S
UNKNOWN    -> 低速保守或回退循迹
```

如果前车距离等级频繁在 `MID/NEAR` 间跳变，应增加距离等级滞回：

```yaml
follow_car:
  distance_hold_frames: 2
```

## 6. 横向控制策略

当前 `DecisionEngine._follow_command()` 使用：

```text
error = lane_weight * lane_offset + lead_weight * lead_car_offset
wz = kp * error * vector_kp
```

这个策略适合“前车大体在赛道内，仍需保持车道中心”的场景。

建议保留混合策略，但补充两种模式：

```yaml
control:
  follow_lateral_mode: lead_only  # lead_only / mixed / lane_first
```

模式说明：

```text
mixed:
  同时考虑车道中心和前车中心，适合赛道跟车。

lead_only:
  只跟前车中心，适合没有车道线或前车就是唯一目标。

lane_first:
  车道可靠时主要循迹，前车只影响速度；车道不可靠时才使用前车中心。
```

当前项目按用户确认默认 `lead_only`，也就是进入 `FOLLOW` 后只根据前车中心偏移控制横向方向，不混入循迹误差。

## 7. 丢失目标处理

建议把前车丢失分成三段：

```text
lost_frames <= hold_frames:
  保持上一帧目标状态，低速保守。

hold_frames < lost_frames <= lost_timeout_frames:
  退出 FOLLOW，回退普通循迹，并降低速度。

lost_frames > lost_timeout_frames:
  完全清除跟车状态，普通循迹。
```

建议配置：

```yaml
follow_car:
  hold_frames: 3
  lost_timeout_frames: 10

control:
  follow_lost_speed_limit: 180
```

这样能避免前车短暂遮挡时立即跳回循迹，也能避免目标长期丢失后继续盲跟。

## 8. 与避障模块的关系

跟车和避障必须明确分离：

```text
lead_car:
  可跟随目标，进入 FOLLOW/FOLLOW_STOP。

obstacle:
  静态障碍或不可跟随目标，进入 WATCH/BLOCKED/CRITICAL。
```

决策优先级中，避障高于跟车：

```text
CRITICAL/BLOCKED obstacle 先处理
再判断 lead_car 是否可跟随
```

如果模型 label 把前车和障碍物混在一起，会导致跟车和避障冲突。因此训练数据和 labels 必须区分：

```text
lead_car
obstacle
```

## 9. 日志与可视化

当前运行日志已有：

```text
lead_car_present
lead_car_offset
lead_car_distance_level
lead_car_confidence
```

建议补充：

```text
lead_car_box_height_ratio
lead_car_box_area_ratio
lead_car_stable_frames
lead_car_lost_frames
follow_error
follow_lateral_mode
```

Debug overlay 建议新增跟车面板：

```text
LEAD: PRESENT / LOST
label/confidence
distance_level
offset
stable/lost frames
```

现场调试建议每次保存：

```bash
--runtime-log tmp/<case>.jsonl
--save-debug tmp/<case>_debug
```

## 10. 实施阶段

### 阶段 A：现有跟车链路增强

- 给 `FollowCarState` 增加目标 label、box、bottom_ratio。
- 给 `FollowCarRecognizer` 增加 ROI 筛选和目标切换抑制。
- 日志增加更多跟车字段。
- overlay 增加跟车面板。

验收标准：

- 无 `lead_car` 检测时原循迹行为不变。
- 有单个目标车时稳定输出 `lead_car_present=True`。
- 多目标或误检场景下不会明显来回切换目标。

### 阶段 B：跟车控制策略增强

- 增加 `follow_lateral_mode`。
- 增加距离等级滞回。
- 增加前车丢失后的分段回退策略。
- `FOLLOW` 输出继续使用 `V vx 0 wz`。

验收标准：

- `TOO_CLOSE` 稳定输出 `S`。
- `FAR/MID/NEAR` 输出不同速度。
- 前车短暂丢失不会立即大幅动作。
- 前车长期丢失后恢复普通循迹。

### 阶段 C：模型与现场调参

- 采集目标车在不同距离、不同偏移、不同光照下的视频或图片。
- 训练或替换包含 `traffic_light`、`lead_car`、`obstacle` 的 YOLO 模型。
- 更新 labels 和 `config.yaml`。
- 用 runtime log 和 debug 图回放调参。

验收标准：

- 常见距离下目标车检测稳定。
- 跟车过程中 `distance_level` 不频繁跳变。
- 实车低速测试中，前车减速或停车时本车能及时降速或停车。

## 11. 测试计划

建议新增或补充：

```text
tests/test_follow_car.py
tests/test_follow_decision.py
```

覆盖：

- 无目标时返回 `present=False`。
- 非跟车 label 被忽略。
- 低置信目标被忽略。
- 单目标输出正确 `center_offset` 和距离等级。
- 多目标选择风险/连续性最高的目标。
- `TOO_CLOSE` 输出 `FOLLOW_STOP/S`。
- `FAR/MID/NEAR` 输出不同跟车速度。
- 障碍物和前车同时出现时，避障优先。
- 红灯和前车同时出现时，红灯优先。
- 无前车信息时原循迹行为不变。

验证命令：

```powershell
python -m compileall -q src scripts tests
python -m unittest tests.test_remote_modes tests.test_obstacle tests.test_obstacle_decision -v
```

完整视觉测试需要可用的 OpenCV/Numpy 环境：

```powershell
python -m unittest discover -s tests -v
```

## 12. 推荐结论

跟车模块当前已经具备工程链路，下一步不需要大改主流程。建议优先增强 `FollowCarRecognizer` 的目标稳定性、日志和 overlay，再增强 `DecisionEngine` 的跟车控制模式和前车丢失回退策略。

推荐实施顺序：

```text
先增强感知稳定和日志可视化
再增强 FOLLOW 控制策略
最后结合模型和现场数据调参
```

这样可以保证没有前车信息时原循迹行为不变，同时让跟车问题能通过日志和 debug 图定位。

## 13. 本轮确认后的配置修订建议

后续实现跟车模块时，建议同步把 `config.yaml` 调整为三类模型口径。

模型配置：

```yaml
model:
  class_num: 3
```

labels 文件顺序需要与模型导出一致，内容应类似：

```text
traffic_light
lead_car
obstacle
```

跟车配置建议：

```yaml
follow_car:
  lead_labels:
    - lead_car
  min_confidence: 0.25
  hold_frames: 3
  lost_timeout_frames: 10
```

避障配置建议：

```yaml
obstacle:
  labels:
    - obstacle
```

控制配置建议：

```yaml
control:
  follow_enabled: true
  follow_lateral_mode: lead_only
  follow_target_distance_min_cm: 25
  follow_target_distance_max_cm: 35
  follow_lost_speed_limit: 180
```

注意：`follow_target_distance_min_cm` 和 `follow_target_distance_max_cm` 只能作为调参记录和日志含义，当前没有深度传感器，实际控制仍需要通过检测框高度、面积和底边位置近似判断距离。

## 14. 当前实现状态

更新时间：2026-07-10

本轮已按确认后的方案完成跟车模块增强。

已实现内容：

- `FollowCarRecognizer` 只按 `lead_car` label 选择跟车目标。
- `FollowCarState` 增加 `label`、`box`、`bottom_ratio` 等调试字段。
- 增加目标 ROI 过滤：横向偏移限制和检测框底边比例限制。
- 增加目标切换抑制，减少多目标或误检时来回跳变。
- 增加距离等级滞回，但 `TOO_CLOSE` 会立即生效，避免过近停车延迟。
- 增加短暂丢失保持：`hold_frames` 内保持上一目标状态并限制跟车速度。
- 超过保持窗口后退出跟车，避免长期盲跟历史目标。
- `DecisionEngine` 默认跟车横向模式改为 `lead_only`，进入 `FOLLOW` 后只使用 `lead_car_offset`，不再混入 `lane_offset`。
- 前车 `TOO_CLOSE` 时输出 `FOLLOW_STOP -> S`。
- 避障仍优先于跟车，红灯和运行健康异常仍优先于所有运动。
- 运行日志增加前车 label、框比例、底边比例、稳定帧和丢失帧。
- Debug overlay 增加 `LEAD` 跟车状态面板。
- `config.yaml` 已收敛为三类模型口径：

```text
traffic_light
lead_car
obstacle
```

关键源码位置：

```text
src/vision/follow_car.py       跟车目标识别、稳定和距离分级
src/control/decision.py        lead_only 跟车控制和 FOLLOW_STOP
src/control/state.py           PerceptionState 跟车字段
src/control/state_estimator.py FollowCarState 合并
src/main.py                    主循环、配置、日志和 overlay 接入
src/utils/runtime_log.py       JSONL 跟车字段
src/vision/overlay.py          Debug 跟车面板
```

新增测试：

```text
tests/test_follow_car.py
tests/test_follow_decision.py
```

已验证命令：

```powershell
python -m compileall -q src scripts tests
python -m unittest tests.test_remote_modes tests.test_obstacle tests.test_obstacle_decision tests.test_follow_car tests.test_follow_decision -v
```

验证结果：

```text
compileall 通过
remote_modes + obstacle + obstacle_decision + follow_car + follow_decision 共 24 项测试通过
```

仍需现场标定：

- 25-35cm 跟车距离对应的 `box_height_ratio`、`box_area_ratio` 和 `bottom_ratio`。
- `NEAR` 与 `TOO_CLOSE` 阈值，确保小于 25cm 时稳定停车。
- `lead_only` 模式下的 `follow_kp`、`follow_vector_kp` 和 `follow_wz_limit`。
- 前车短暂丢失时 `hold_frames` 和 `lost_timeout_frames` 是否符合现场摄像头帧率。
