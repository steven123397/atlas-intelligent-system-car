# 上位机文档索引

本文档是 Atlas 上位机源码项目的文档入口。这里的文档直接服务于编写、调试和维护 `upper_computer/src/` 的 agent 或开发者。

## 分类

| 分类 | 目录 | 用途 |
| --- | --- | --- |
| 背景文档 | `background/` | 上位机需求、下位机协议、环境和边界条件。 |
| 设计文档 | `design/` | 源码结构、运行架构、控制策略和模块设计。 |
| 计划文档 | `plan/` | 从调研和设计沉淀出的实施计划，给上位机 agent 直接开工。 |
| 状态文档 | `status/` | 当前进度、已验证内容、风险和下一步。 |

## 阅读顺序

```text
docs/status/upper_status.md
docs/design/runtime_architecture.md
docs/background/lower_level_protocol.md
docs/background/upper_requirements.md
docs/plan/README.md
docs/plan/control_implementation_plan.md
```

## 文档列表

| 文档 | 用途 |
| --- | --- |
| `background/upper_requirements.md` | Atlas 上位机需求、环境、协议和安全边界。 |
| `background/lower_level_protocol.md` | STM32 当前串口协议，命令名和返回格式以此为准。 |
| `design/runtime_architecture.md` | 当前源码结构、运行环境、主流程和已知技术风险。 |
| `plan/README.md` | 上位机实施计划索引。 |
| `plan/control_implementation_plan.md` | 循迹、红绿灯和串口控制实现计划。 |
| `plan/atlas_traffic_follow_obstacle_handoff.md` | Atlas 上位机接入三类 YOLO 模型的交接文档。 |
| `plan/follow_car_module_plan.md` | 跟车模块、前车距离分级、跟车控制和验收方式。 |
| `plan/obstacle_avoidance_module_plan.md` | 避障模块、危险走廊、安全停车和低速绕行策略。 |
| `plan/runtime_pipeline_implementation_plan.md` | 结构化日志、离线回放、状态层、控制节拍和 Worker 拆分计划。 |
| `status/upper_status.md` | 上位机源码当前状态、验证记录和下一步。 |
| `后续任务.md` | Atlas 网络、现场循迹、遥控和模型接入的待办清单。 |

## 当前开发方式

2026-07-05 起，由于 Atlas 板子和板上远程仓库暂时不稳定，上位机源码开发先采用本地-only 方式：

```text
D:\codex_project\Intelligent-System-Car\upper_computer
```

开发规则：

- 只在本地 `upper_computer/` 仓库修改、验证和提交。
- 暂时不要执行 `git pull`、`git push` 或其他远程同步命令。
- 每次修改前先执行 `git status --short --branch`，确认本地工作区状态。
- 远程同步恢复前，Atlas 上的裸仓库和运行目录只作为历史背景，不作为当前开发入口。

## 当前运行方式

Windows 本地开发验证可以使用仓库内虚拟环境：

```powershell
cd D:\codex_project\Intelligent-System-Car\upper_computer
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements-local.txt
.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok --runtime-log tmp\smoke.jsonl
```

也可以使用本地脚本：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode smoke
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode serial-test
powershell -ExecutionPolicy Bypass -File scripts\local_dry_run.ps1 -Mode motion-test
```

在 Atlas 上运行本项目时，先加载 Ascend 环境，再使用 Miniconda Python：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

也可以使用脚本入口：

```bash
./scripts/atlas_run.sh --source none --comm dry-run --max-frames 1 --no-detector-ok
```

系统 `/usr/bin/python3` 当前不是本项目运行环境。
