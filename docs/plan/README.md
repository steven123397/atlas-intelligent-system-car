# 计划文档索引

本目录存放从项目统筹、调研和设计讨论中沉淀出的上位机实施计划。目标读者是直接修改 `src/` 的上位机 agent。

## 用途

`plan/` 回答“下一步怎么落代码”：

- 要修改哪些模块。
- 需要新增哪些接口或命令行参数。
- 验收命令是什么。
- 哪些风险需要先处理。

设计原理和长期架构放在 `docs/design/`；当前进度和验证记录放在 `docs/status/`。

## 文档列表

| 文档 | 用途 |
| --- | --- |
| `control_implementation_plan.md` | 串口控制、循迹、红绿灯决策的实现状态和后续计划。 |
| `atlas_traffic_follow_obstacle_handoff.md` | Atlas 上位机接入三类 YOLO 模型的交接文档，包含 ONNX/OM、配置改动和验收步骤。 |
| `follow_car_module_plan.md` | 跟车模块、前车距离分级、跟车控制和验收方式。 |
| `obstacle_avoidance_module_plan.md` | 避障模块、危险走廊、安全停车和低速绕行策略。 |
| `lane_segmentation_geometry_plan.md` | 轻量分割、单边线模式和几何后端的新循迹方案。 |
| `runtime_pipeline_implementation_plan.md` | 上位机运行流水线、结构化日志、状态层、控制节拍和后续 Worker 拆分计划。 |

## 使用规则

- 上位机 agent 开始编码前先读 `docs/status/upper_status.md`，再读本目录对应计划。
- 每完成一项计划，应更新对应计划文档和 `docs/status/upper_status.md`。
- 计划文档应尽量写成可执行清单，不写长篇背景。
