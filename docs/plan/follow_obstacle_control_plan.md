# 跟车与避障控制实施计划

更新时间：2026-07-10

本文档记录当前 `main` 分支上跟车与避障的落地边界，供后续模型部署、现场调参和二阶段优化使用。

## 1. 当前目标

在不改动下位机协议和主循环架构的前提下，把 YOLO 多类检测结果接入现有状态层与决策层：

```text
YOLO detections
  -> TrafficLightRecognizer / FollowCarRecognizer / ObstacleRecognizer
  -> StateEstimator
  -> DecisionEngine
  -> V vx 0 wz 或 S
```

当前仍使用 `V vx 0 wz` 作为自动控制主输出，不恢复旧 `CMD,v=...`，不把 `T` 作为跟车/避障主输出。

## 2. 已实现

- `FollowCarRecognizer` 已接入 `lead_car` / `target_car` 标签，输出前车是否存在、横向偏差、距离等级和稳定帧数。
- `ObstacleRecognizer` 已接入 `obstacle` / `barrier` / `roadblock` / `block` 标签，输出障碍物距离等级、是否位于前方危险走廊、建议绕行方向和稳定帧数。
- `PerceptionState` 和 `RuntimeLogRecord` 已包含前车与障碍物字段。
- `DecisionEngine` 决策优先级为：

```text
运行健康错误 -> S
RED -> S
近距离/太近障碍物 -> S
中距离障碍物且线有效 -> OBSTACLE_AVOID, 低速 V vx 0 wz
中距离障碍物但线无效 -> S
前车太近 -> S
前车可见 -> FOLLOW, V vx 0 wz
否则 -> 正常循迹
```

## 3. 第一版安全边界

避障第一版以保守为主：

- 障碍物必须在前方危险走廊内才抢控制权。
- `NEAR` / `TOO_CLOSE` 直接停车。
- `MID` 只有在线有效时才低速绕行。
- 线无效时不盲目绕行，直接停车。
- `FAR` 只记录，不影响循迹/跟车。

跟车第一版边界：

- 前车 `TOO_CLOSE` 直接停车。
- `NEAR` / `MID` / `FAR` 按配置速度前进。
- 同时有赛道线和前车时，横向误差按 `follow_lane_weight` 与 `follow_lead_weight` 融合。
- 当前部署模型仍需包含 `lead_car` / `target_car` 才会真正进入跟车。

## 4. 配置入口

主要配置位于 `config.yaml`：

```text
follow_car.*
control.follow_*
obstacle.*
control.obstacle_*
```

上线多类模型后需要同步更新：

```text
model.path
model.labels
model.class_num
follow_car.lead_labels
obstacle.obstacle_labels
```

## 5. 验收命令

本地基础验证：

```powershell
.venv\Scripts\python.exe -m compileall -q src tests
.venv\Scripts\python.exe -m unittest discover -s tests -v
.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

Atlas 现场验证建议：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source camera --comm dry-run --runtime-log tmp/follow_obstacle.jsonl --save-debug tmp/follow_obstacle_debug --max-frames 200
```

先确认 JSONL 中 `lead_car_*`、`obstacle_*` 字段，再进入低速真串口闭环。
