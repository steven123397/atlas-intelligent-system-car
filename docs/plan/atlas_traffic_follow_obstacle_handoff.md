# Atlas 多类模型接入交接

本文档给接手 Atlas 上位机的 Codex / 开发者使用。目标不是重新训练模型，而是把已经完成训练和导出的三类 YOLO 模型接入 Atlas 上位机运行链路。

## 目标

把当前只部署 `traffic_light.om` 的上位机，切换为三类模型：

```text
lead_car
obstacle
traffic_light
```

完成后，上位机主流程应能在不改决策链路的前提下，同时产出：

- 红绿灯检测框，继续交给 `TrafficLightRecognizer` 做 HSV 判色。
- `lead_car` 检测框，进入 `FollowCarRecognizer`。
- `obstacle` 检测框，进入 `ObstacleRecognizer`。

## 结论先行

这批结果可以作为 Atlas 第一版多类接入基线，当前没有明显结构性问题：

- Colab 训练、独立 `val.py` 验证、ONNX 导出都成功。
- 导出的 ONNX 输入是 `images [1,3,640,640]`。
- 导出的 ONNX 输出是：
  - decoded output: `[1,25200,8]`
  - head 1: `[1,3,80,80,8]`
  - head 2: `[1,3,40,40,8]`
  - head 3: `[1,3,20,20,8]`
- 当前上位机 `src/vision/yolo_postprocess.py` 已支持：
  - 优先消费 decoded output
  - 没有 decoded output 时回退到 3 个 YOLO head 解码

因此 Atlas 侧正常情况下**不需要先改 Python 后处理代码**，优先做模型和配置接入。

唯一需要保持现实预期的是：当前验证集只有 43 张图，`traffic_light` 的 `mAP@0.5:0.95` 大约 `0.696`，说明它适合先打通工程链路，但不代表已经是最终现场精度。

## 已完成的训练与导出结果

来源 notebook：

```text
D:\codex_project\Intelligent-System-Car\training\colab_traffic_follow_obstacle_yolov5.ipynb
```

本地导出 ZIP：

```text
D:\codex_project\Intelligent-System-Car\training\artifacts\traffic_follow_obstacle_export.zip
```

ZIP 内部文件：

```text
traffic_follow_obstacle_export/
  traffic_follow_obstacle.onnx
  traffic_follow_obstacle.pt
  traffic_follow_obstacle.yaml
  traffic_follow_obstacle_labels.txt
  results.csv
  results.png
  confusion_matrix.png
  PR_curve.png
  F1_curve.png
  P_curve.png
  R_curve.png
```

labels 顺序必须严格保持：

```text
lead_car
obstacle
traffic_light
```

本次 notebook 中可直接引用的关键结果：

```text
独立 val.py：
all            P=0.993  R=1.000  mAP@0.5=0.995  mAP@0.5:0.95=0.767
lead_car       P=0.984  R=1.000  mAP@0.5=0.995  mAP@0.5:0.95=0.800
obstacle       P=1.000  R=1.000  mAP@0.5=0.995  mAP@0.5:0.95=0.805
traffic_light  P=0.994  R=1.000  mAP@0.5=0.995  mAP@0.5:0.95=0.696

训练结束时验证：
all mAP@0.5:0.95=0.773
```

## 非目标

本轮 Atlas 接手**不要**顺手做下面这些事：

- 不把 `traffic_light` 拆成 `red/yellow/green` 三个 YOLO class。
- 不重写 `src/vision/yolo_postprocess.py`，除非实测发现 ONNX/OM 输出 shape 不符合 `5 + class_num = 8`。
- 不改跟车 / 避障 / 红绿灯的决策逻辑。
- 不执行 `git pull`、`git push` 或远端同步，除非用户明确恢复远程同步。

## Atlas 侧前提

Atlas 运行目录：

```text
/home/HwHiAiUser/intelligent-car
```

运行环境：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python ...
```

如果 Atlas 本机还没有拿到导出 ZIP 或解压后的 ONNX/labels，先停下并让用户提供文件。Atlas 侧 Codex 不应假设自己能读取 Windows 路径。

## 需要落到 Atlas 的文件

Atlas 最终需要：

```text
/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.onnx
/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle_labels.txt
/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.om
```

本仓库已经附带 labels 文件模板：

```text
upper_computer/models/traffic_follow_obstacle_labels.txt
```

如果 ZIP 里已有 labels 文件，优先直接使用 ZIP 中那份；两者内容应一致。

## Atlas 接手步骤

### 1. 先确认本地状态

在 Atlas 上先确认当前目录和模型目录，不做远程同步：

```bash
cd /home/HwHiAiUser/intelligent-car
git status --short --branch
ls -lh models
```

### 2. 放置 ONNX 和 labels

假设用户已经把 `traffic_follow_obstacle_export.zip` 放到 Atlas 当前目录：

```bash
cd /home/HwHiAiUser/intelligent-car
mkdir -p /tmp/traffic_follow_obstacle_export_unzip
unzip -o traffic_follow_obstacle_export.zip -d /tmp/traffic_follow_obstacle_export_unzip

cp /tmp/traffic_follow_obstacle_export_unzip/traffic_follow_obstacle_export/traffic_follow_obstacle.onnx \
  /home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.onnx

cp /tmp/traffic_follow_obstacle_export_unzip/traffic_follow_obstacle_export/traffic_follow_obstacle_labels.txt \
  /home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle_labels.txt
```

然后核对 labels 文件内容：

```bash
cat /home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle_labels.txt
```

期望输出：

```text
lead_car
obstacle
traffic_light
```

### 3. 在 Atlas 上用 ATC 转 OM

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh

atc \
  --model=/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.onnx \
  --framework=5 \
  --output=/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle \
  --input_format=NCHW \
  --input_shape="images:1,3,640,640" \
  --input_fp16_nodes="images" \
  --output_type=FP16 \
  --soc_version=Ascend310B4
```

说明：

- `--framework=5` 对应 ONNX。
- 这份 ONNX 的输入名已经在 notebook 中确认是 `images`。
- 生成的 OM 预期路径是：

```text
/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.om
```

### 4. 修改上位机配置

当前 `config.yaml` 里的模型路径还是：

```yaml
model:
  path: /home/HwHiAiUser/intelligent-car/models/traffic_light.om
  labels: /home/HwHiAiUser/intelligent-car/models/traffic_light_labels.txt
  class_num: 3
```

需要改成：

```yaml
model:
  path: /home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.om
  labels: /home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle_labels.txt
  class_num: 3
```

注意：

- `class_num` 仍然是 `3`，不用改成别的值。
- `traffic_light.traffic_labels`、`follow_car.lead_labels`、`obstacle.labels` 当前默认值已经和这批模型匹配，除非本地配置被人手改过，否则不要额外改它们。

### 5. 先做模型加载 smoke

先验证模型、labels、ACL 推理初始化能成功：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh

/usr/local/miniconda3/bin/python -m compileall -q src

/usr/local/miniconda3/bin/python src/main.py \
  --source none \
  --comm dry-run \
  --max-frames 1 \
  --runtime-log tmp/traffic_follow_obstacle_load.jsonl
```

这一轮的目标不是看检测结果，而是确认：

- `.om` 能加载
- labels 能加载
- 主程序能走完 `PING/ST/MODE RC/ARM/HB/S/DISARM` 的 dry-run 流程

### 6. 再做单帧检测验证

如果 Atlas 本地有一张测试图：

```bash
/usr/local/miniconda3/bin/python src/main.py \
  --source image \
  --input /path/to/sample.jpg \
  --comm dry-run \
  --max-frames 1 \
  --runtime-log tmp/traffic_follow_obstacle_image.jsonl
```

建议优先找包含以下任一目标的图：

- `lead_car`
- `obstacle`
- `traffic_light`

关注 `runtime_log` 是否出现：

```text
lead_car_present=true
obstacle_present=true
detections_count > 0
```

以及检测标签是否是：

```text
lead_car / obstacle / traffic_light
```

### 7. 最后再做低风险相机 smoke

如果摄像头已接好，再进入：

```bash
/usr/local/miniconda3/bin/python src/main.py \
  --source camera \
  --camera-id 0 \
  --comm dry-run \
  --max-frames 30 \
  --runtime-log tmp/traffic_follow_obstacle_camera.jsonl
```

只有在上述步骤都通过后，再进入低速真串口闭环。

## 预期现象

接入成功后：

- 红绿灯仍由 `TrafficLightRecognizer` 在检测框 ROI 内做 HSV 判色。
- `FollowCarRecognizer` 能收到 `lead_car` 检测框。
- `ObstacleRecognizer` 能收到 `obstacle` 检测框。
- `DecisionEngine` 无需再等待“只有 traffic_light 的模型”。

## 常见坑

### 1. 看到 4 个 ONNX 输出，不要误判为异常

这份 ONNX 是：

```text
1 个 decoded output + 3 个 YOLO head
```

当前上位机后处理就是按这个方向兼容的。不要因为输出不是单 tensor 或不是纯 3 个 head，就先改代码。

### 2. labels 顺序一旦错，跟车/避障会全部错位

`class_num=3` 只是数量匹配，真正决定语义的是 labels 文件顺序。  
如果顺序改成：

```text
traffic_light
lead_car
obstacle
```

那么后续所有类别语义都会错位。

### 3. 现场首轮不要同时改模型和控制参数

这轮的目标是先确认：

- 模型能跑
- 检测标签语义正确
- 状态层字段进入日志

不要在同一轮里顺手大改：

- `follow_*` 控制参数
- `obstacle_*` 绕障参数
- lane 参数

先把“模型接通”与“控制调优”分开。

## 完成标准

Atlas 侧接手完成，至少满足：

1. `/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle.om` 存在。
2. `/home/HwHiAiUser/intelligent-car/models/traffic_follow_obstacle_labels.txt` 存在，且顺序正确。
3. `config.yaml` 已切到 `traffic_follow_obstacle.om`。
4. `src/main.py --source none --comm dry-run --max-frames 1` 能成功加载模型并正常退出。
5. 至少一张测试图或一次 camera dry-run 能在日志中看到 `lead_car_*` 或 `obstacle_*` 字段被真实填充。

做到这里，再进入低速真串口和现场闭环。

## Atlas 当前接入状态

更新时间：2026-07-13

已完成：

- `traffic_follow_obstacle_export.zip` 完整性检查通过，ZIP 内 labels 与仓库模板一致。
- ONNX 已落到 `models/traffic_follow_obstacle.onnx`。
- 已用 ATC 6.2.RC2 按 `Ascend310B4` 参数生成 `models/traffic_follow_obstacle.om`。
- OM SHA-256：`9333449e01670c7e0a53b77d6693cd9bddf1cf768a120f393b2e2ed386878400`。
- `config.yaml` 已切换到三类 OM 和 `traffic_follow_obstacle_labels.txt`，`class_num=3` 保持不变。
- 使用 Atlas Miniconda/ACL 环境完成新 OM 加载、预热和 `source none` dry-run，安全启动与退出流程通过。
- 两张仓库车道测试图均完成真实图像推理和后处理；图片不含三类目标，因此检测数为 0，尚不能证明分类召回。
- 两次单帧总延迟分别约为 `1148ms` 和 `336ms`；首张触发安全的 `frame_stale -> S`，需通过连续 camera dry-run 评估稳定帧延迟。

待完成：

- 使用包含 `lead_car`、`obstacle` 或 `traffic_light` 的图片执行单帧 dry-run。
- 恢复 `/dev/video0` 后使用摄像头执行 30 帧 dry-run，检查三类标签、稳定帧延迟和 JSONL 状态字段。
- 上述验证通过后，再进入低速真串口闭环。
