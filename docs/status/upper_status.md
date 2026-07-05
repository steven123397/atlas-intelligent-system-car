# 上位机源码状态

更新时间：2026-07-05

本文档记录 Atlas 上位机源码当前状态，供直接编写 `upper_computer/src/` 的 agent 接续。

## 1. 当前定位

Atlas 上位机负责：

```text
摄像头/图片/视频输入
-> YOLO OM 推理
-> 红绿灯 ROI HSV 判断
-> OpenCV 循迹原型
-> 决策状态机
-> STM32 文本串口命令
```

STM32 负责底盘、电机和实际运动执行。

## 2. Git 状态

当前主线：

```text
branch: main
remote: ssh://atlas-hw/home/HwHiAiUser/repos/intelligent-car.git
initial commit: c8e6de0 initial atlas upper computer
```

2026-07-05 临时规则：

```text
Atlas 板子和板上远程仓库暂时不稳定。
后续上位机源码开发先在 Windows 本地 upper_computer/ 仓库完成。
只做本地提交，暂时不 git pull、不 git push、不做远程同步。
```

Windows 本机克隆目录：

```text
D:\codex_project\Intelligent-System-Car\upper_computer
```

Atlas 运行目录：

```text
/home/HwHiAiUser/intelligent-car
```

## 3. 已完成能力

- 上位机源码已完成 Git over SSH 初始同步流程。
- 由于 Atlas 板子问题，Git over SSH 远程同步暂时暂停；当前开发以本地提交为准。
- 支持 `image`、`video`、`camera`、`none` 输入源。
- 支持 Atlas OM 模型加载和 YOLOv5 后处理。
- 支持 `traffic_light` 检测框内 HSV 判色。
- 支持基础循迹原型，输出 `lane_offset`。
- 支持 `DryRunComm` 和标准库串口通信。
- 支持串口测试、单条命令发送、基础运动测试。
- 主输出命令已切到 `F/B/SL/SR/T/S` 和 `PING/SPD/ST/HELP/W`。
- 文档体系已整理为 `background/`、`design/`、`plan/`、`status/` 四类。
- 已新增运行流水线实施计划，作为后续结构化日志、状态层、控制节拍和 Worker 拆分的开发入口。

## 4. 已验证内容

本机源码语法检查：

```text
python -m compileall -q upper_computer\src
```

Atlas 源码语法检查：

```bash
python3 -m compileall -q src
```

Atlas 运行环境验证：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

结果：

- `cv2`、`numpy`、`yaml`、`acl` 在上述环境中可导入。
- `traffic_light.om` 可以加载。
- `source none` 场景会安全发送 `S` 并退出。
- `--comm dry-run --serial-test` 能发送 `PING`、`ST`、`S` 并收到 dry-run `OK`。

## 5. 当前风险

| 项目 | 状态 | 说明 |
| --- | --- | --- |
| 摄像头实测 | 未完成 | 尚未确认车载摄像头曝光、视角、帧率和 OpenCV 采集接口。 |
| 现场闭环 | 未完成 | 尚未在真实赛道验证循迹、红灯停车和恢复行驶。 |
| Atlas 远程同步 | 暂停 | 板子和板上远程仓库暂时不稳定，当前不要 `git pull` 或 `git push`。 |
| 循迹算法 | 原型级 | 当前 `LaneDetector` 仍较粗，需要现场调参。 |
| `--no-detector-ok` | 语义不完整 | 模型路径存在但 ACL 环境缺失时仍会尝试加载检测器。 |
| 历史文档 | 已清理主入口 | 新文档以 `docs/README.md` 为入口，不再使用旧平铺文档路径。 |
| 计划文档 | 已补充 | `docs/plan/control_implementation_plan.md` 和 `docs/plan/runtime_pipeline_implementation_plan.md` 可直接指导上位机 agent 开工。 |

## 6. 下一步

1. 按 `docs/plan/runtime_pipeline_implementation_plan.md` 先建立结构化日志和离线回放记录。
2. 补充运行脚本，使常用命令默认使用 Ascend 环境和 Miniconda Python。
3. 增强 `--no-detector-ok`，让 dry-run 在无 ACL 环境下也能跳过检测器。
4. 连接摄像头后验证 `FrameSource(camera)`、YOLO 检测、HSV 判色。
5. 用现场图像调 `LaneDetector` 的 ROI、阈值和搜索逻辑。

后续从本机项目设计讨论中形成的上位机实施计划，应写入 `docs/plan/`，再由上位机 agent 按计划修改源码。

远程同步恢复前，所有上位机源码修改只需要在本地 `upper_computer/` 仓库提交。
