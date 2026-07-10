# 轻量分割与几何后端循迹计划

更新时间：2026-07-08

本文档用于 `codex/lane-new-algorithm` 分支。目标是把当前基于 OpenCV 阈值和扫描带的循迹，替换为“轻量语义分割 + 几何后端 + 单边线模式”的新路线。

## 1. 背景

当前 `src/vision/lane_detector.py` 已能在很多帧输出 `lane_offset`，但现场问题不是单纯检测率，而是可信度不足：

- 摄像头只收进一条白色车道边线时，旧算法会继续寻找第二条线。
- 灰白色大理石地面、地毯外边缘、地毯拼接缝和蓝色胶带可能被误配成另一条边线。
- 一旦误配成功，算法会给出看似稳定但实际错误的 `lane_offset`。

新路线要把“只看到一条线”变成合法状态，而不是强行补第二条线。

## 2. 总体方案

推荐链路：

```text
Frame
  -> lightweight semantic segmentation
  -> ROI / optional BEV transform
  -> lane-line candidate extraction
  -> left/right boundary identity tracking
  -> centerline estimation
  -> LaneEstimate confidence and mode
  -> TrackingController
```

分割模型负责回答“像素是什么”，几何后端负责回答“它能不能作为左/右车道边界”。

## 3. 分割类别

第一版使用 4 类：

```text
0 background
1 carpet
2 lane_line
3 seam_or_noise
```

含义：

| 类别 | 说明 |
| --- | --- |
| `background` | 地毯外环境、墙、桌椅、灰白大理石地面、手、鞋等。 |
| `carpet` | 黑色赛道地毯或可行驶区域。 |
| `lane_line` | 白色车道边线。 |
| `seam_or_noise` | 地毯拼接缝、蓝胶带、反光边、疑似车道线但不应作为边界的干扰物。 |

如果首轮标注压力过大，可以先只标 `background/carpet/lane_line`，但保留第 3 类以便后续补标。

## 4. 数据集目录

准备脚本会生成：

```text
training/datasets/lane_segmentation/
  images/
    train/
    val/
    test/
  masks/
    train/
    val/
    test/
  classes.txt
  mask_grayscale_map.json
  data.yaml
  README.md
```

图片来自：

```text
training/captures/20260707_capture/photos
training/captures/20260707_obstacle/photos
training/captures/20260707_follow_car/photos
```

掩码要求：

- 单通道 PNG。
- 文件名 stem 与图片一致。
- 分辨率与图片一致。
- 像素值只能使用 `0..3`。

## 5. 脚本入口

生成数据集骨架：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\prepare_lane_segmentation_dataset.py --reset
```

检查骨架或标注进度：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\check_lane_segmentation_dataset.py
```

训练前强制要求所有 mask 存在：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\check_lane_segmentation_dataset.py --require-masks
```

X-AnyLabeling 导出 MASK 标注时使用：

```text
training/datasets/lane_segmentation/mask_grayscale_map.json
```

## 6. 几何后端目标

后端输出不再只是 `lane_offset`，而是：

```text
LaneEstimate:
  valid
  center_offset
  heading_error
  curvature
  confidence
  mode
  left_confidence
  right_confidence
  reason
```

模式：

| 模式 | 含义 | 控制建议 |
| --- | --- | --- |
| `TWO_LINES_VALID` | 左右边线都可信。 | 正常循迹。 |
| `LEFT_ONLY_VALID` | 只信左边线。 | 用车道宽度先验推中心，降速限角。 |
| `RIGHT_ONLY_VALID` | 只信右边线。 | 用车道宽度先验推中心，降速限角。 |
| `PREDICT_ONLY` | 暂时无可信线。 | 短时用上一帧模型，继续降速。 |
| `LOST` | 超时丢线。 | 进入低速搜索或停车。 |

核心原则：

- 不能因为缺少第二条线就从干扰物中硬配对。
- 单边线时必须降低 `confidence`。
- 第二条线必须满足宽度、角度、曲率、历史位置和分割类别一致性。
- `seam_or_noise` 只能作为反例或拒绝信号，不能进入正常边界拟合。

## 7. 实施阶段

### 阶段 A：数据准备

状态：进行中。

任务：

1. 生成 `lane_segmentation` 数据集骨架。
2. 从主赛道、障碍物、跟车素材中挑选初始图片。
3. 明确标注类别和 mask 格式。
4. 用检查脚本确认图片、mask 配对和像素类别合法。

### 阶段 B：标注与小模型训练

状态：待开始。

建议：

- 首轮标注 80 到 150 张关键帧即可先做 smoke test。
- 优先标单边线、大理石、地毯缝、急弯、遮挡和蓝胶带场景。
- 输入尺寸先用 `320x192` 或 `384x224`，避免第一版过重。
- 首选轻量语义分割结构，例如 Fast-SCNN / BiSeNetV2-small 风格。

### 阶段 C：几何后端

状态：待开始。

任务：

1. 从 mask 提取 `lane_line` 候选组件。
2. 结合 `carpet` mask 判断候选是否贴近可行驶区域边界。
3. 对左右边线分别拟合直线或二次曲线。
4. 增加单边线模式、历史跟踪和置信度。
5. 输出 `LaneEstimate`，再映射到现有 `PerceptionState.lane_offset`。

### 阶段 D：运行时接入

状态：待开始。

任务：

1. 增加可选分割模型配置。
2. 支持无模型时用离线 mask 或禁用分割 detector。
3. 保持 `--source image/video/camera/none`、`--runtime-log` 和 dry-run 验证。
4. Atlas 上使用 Miniconda Python 和 Ascend 环境，不使用系统 `python3` 运行主程序。

## 8. 需要用户完成或确认

当前最需要用户参与的是标注侧：

1. 确认是否接受 4 类标注：`background/carpet/lane_line/seam_or_noise`。
2. 选择标注工具，优先能导出 mask PNG 或 COCO polygon 的工具。
3. 先标 30 到 50 张最典型问题图，供我们验证类别定义是否清楚。
4. 标注时重点覆盖单边线、大理石边界、地毯缝、蓝胶带、手/鞋遮挡和急弯。

如果工具只能导出 COCO 或多边形 JSON，后续需要再补一个转换脚本，把多边形转成单通道 mask PNG。

## 9. 验收

数据阶段验收：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\prepare_lane_segmentation_dataset.py --dry-run
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\check_lane_segmentation_dataset.py
```

训练前验收：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe scripts\check_lane_segmentation_dataset.py --require-masks
```

运行时验收仍保留：

```powershell
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe -m compileall -q src scripts
D:\codex_project\Intelligent-System-Car\upper_computer\.venv\Scripts\python.exe src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

