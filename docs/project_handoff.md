# 智能小车 Atlas 上位机项目交接文档

交接日期：2026-07-01

## 1. 项目定位

本项目位于：

```text
/home/HwHiAiUser/intelligent-car
```

目标是在 Atlas 200I DK A2 上实现智能小车上位机程序。Atlas 侧负责视觉推理、状态判断和 STM32 控制命令生成；STM32 侧负责底盘、电机和实际运动执行。

重要结论：

```text
Atlas 200I DK A2 当前只作为推理部署端使用，不承担模型训练工作。
模型训练、标注数据整理、ONNX 导出等工作应在 PC、服务器或其他训练环境完成。
Atlas 端只接收训练端产出的 ONNX/OM/labels 等部署产物。
```

## 2. 当前已完成内容

已完成第一阶段上位机代码骨架和最小闭环：

```text
frame
  -> YOLO OM 推理
  -> detections
  -> traffic light state
  -> lane offset
  -> decision
  -> MotionCommand
  -> STM32 text command
  -> dry-run 或 serial
```

已实现能力：

- 支持 `image`、`video`、`camera`、`none` 输入源。
- 支持加载 YOLO `.om` 模型执行 Atlas NPU 推理。
- 支持 YOLO 单输出和三输出后处理的基础兼容。
- 支持红绿灯 ROI HSV 颜色判断，状态为 `RED`、`GREEN`、`UNKNOWN`。
- 支持简单 OpenCV 巡线原型，输出 `lane_offset`。
- 支持保守决策逻辑：
  - 无输入或异常：`STOP`
  - 红灯：`STOP`
  - 巡线偏移：`TURN <speed> <angle>`
  - 默认前进：`F <speed>`
- 支持 dry-run 通信。
- 支持标准库串口通信，适配 STM32 文本命令协议。
- 程序退出时尽量发送 `STOP`。

## 3. 主要目录结构

```text
/home/HwHiAiUser/intelligent-car/
  README.md
  config.yaml
  docs/
    atlas_upper_computer_requirements.md
    atlas_upper_computer_implementation_plan.md
    project_handoff.md
  src/
    main.py
    ascend/
      acl_model.py
      acl_resource.py
      constants.py
      utils.py
    comm/
      dry_run_comm.py
      stm32_serial.py
    control/
      decision.py
      motion_command.py
    utils/
      config.py
      logger.py
    vision/
      frame_source.py
      lane_detector.py
      traffic_light.py
      yolo_detector.py
      yolo_postprocess.py
```

资料包仍保留在项目根目录：

```text
atlas_yolov5.zip
python-periphery.zip
```

这两个 zip 是参考资料，不应直接作为正式源码入口。交接压缩包不会包含这两个大资料包。

## 4. 运行环境

已确认板端环境：

- 开发板：Atlas 200I DK A2
- 系统：Ubuntu 22.04 LTS，aarch64
- NPU：Ascend 310B4
- CANN / ATC：`/usr/local/Ascend/ascend-toolkit/6.2.RC2`
- mxVision：`/usr/local/Ascend/mxVision -> mxVision-5.0.RC2`
- Python：3.9
- OpenCV：4.7.0
- NumPy：1.22.4
- ACL Python 包：可导入
- 串口设备：`/dev/ttyAMA0`、`/dev/ttyAMA1`

## 5. 重要源码说明

### 5.1 主入口

```text
src/main.py
```

负责：

- 解析命令行参数。
- 加载 `config.yaml`。
- 初始化输入源、YOLO detector、红绿灯识别、巡线、决策、通信。
- 循环处理帧。
- 输出 STM32 文本命令。

### 5.2 视觉模块

```text
src/vision/frame_source.py
```

统一图片、视频、摄像头输入。

```text
src/vision/yolo_detector.py
src/vision/yolo_postprocess.py
```

负责 OM 模型推理和 YOLO 后处理。

```text
src/vision/traffic_light.py
```

根据 YOLO 检测框裁剪红绿灯 ROI，并用 HSV 判断红灯/绿灯。

```text
src/vision/lane_detector.py
```

当前是传统 OpenCV 巡线原型，不是深度学习巡线。后续可替换为分割模型，但建议保持同一接口：

```text
detect(frame) -> lane_offset | None
```

### 5.3 控制模块

```text
src/control/decision.py
src/control/motion_command.py
```

将视觉状态转成内部 `MotionCommand`，再映射为 STM32 命令。

当前默认限速保守：

```text
max_speed_int = 300
max_turn_angle = 35
safe_speed = 0.25
```

### 5.4 通信模块

```text
src/comm/dry_run_comm.py
```

不打开真实串口，只打印要发送的命令。

```text
src/comm/stm32_serial.py
```

使用 Python 标准库 `os.open + termios + select` 实现串口。

STM32 协议：

```text
PING
STATUS
STOP
F [speed]
B [speed]
SL [speed]
SR [speed]
TURN speed angle
W fl fr rl rr
```

## 6. 已验证命令

进入项目目录：

```bash
cd /home/HwHiAiUser/intelligent-car
```

语法检查：

```bash
python3 -m py_compile $(find src -name '*.py' | sort)
```

dry-run 串口测试：

```bash
python3 src/main.py --comm dry-run --serial-test
```

无视觉输入安全停车：

```bash
python3 src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

使用板上样例 OM 做单帧推理：

```bash
python3 src/main.py \
  --source image \
  --input /home/HwHiAiUser/samples/model-adapter-models/det/infer_project/test/images/00000004.jpg \
  --model /home/HwHiAiUser/samples/model-adapter-models/det/infer_project/output/yolov5s_bs1.om \
  --labels /home/HwHiAiUser/samples/model-adapter-models/det/infer_project/edge_infer/coco_names.txt \
  --class-num 1 \
  --comm dry-run \
  --max-frames 1
```

说明：该样例 OM 实际输出 shape 为 `(1, 25200, 6)`，属于单类别模型，因此使用 `--class-num 1`。

## 7. 训练工作如何交接

Atlas 板端不训练。训练端同学需要完成：

1. 采集现场图片或视频。
2. 标注数据。
3. 训练模型。
4. 导出 ONNX。
5. 将 ONNX 转成 OM。
6. 把部署产物交给 Atlas 端。

### 7.1 红绿灯模型建议

第一阶段建议训练检测模型，只检测红绿灯位置：

```text
traffic_light
```

不建议一开始分成 `red` 和 `green` 两类。红绿灯颜色由 Atlas 端代码通过 ROI 颜色判断完成。

训练端交付：

```text
models/
  traffic_light.onnx
  traffic_light.om
  traffic_light_labels.txt
```

`traffic_light_labels.txt` 内容：

```text
traffic_light
```

Atlas 端运行：

```bash
python3 src/main.py \
  --source camera \
  --camera-id 0 \
  --model /home/HwHiAiUser/intelligent-car/models/traffic_light.om \
  --labels /home/HwHiAiUser/intelligent-car/models/traffic_light_labels.txt \
  --class-num 1 \
  --comm dry-run
```

### 7.2 ONNX 转 OM

Atlas 端只做转换和推理时，可使用 ATC：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh

atc \
  --model=/home/HwHiAiUser/intelligent-car/models/traffic_light.onnx \
  --framework=5 \
  --output=/home/HwHiAiUser/intelligent-car/models/traffic_light \
  --input_format=NCHW \
  --input_shape="images:1,3,640,640" \
  --input_fp16_nodes="images" \
  --output_type=FP16 \
  --soc_version=Ascend310B4
```

生成：

```text
/home/HwHiAiUser/intelligent-car/models/traffic_light.om
```

注意：ONNX 输入节点名不一定叫 `images`。如果训练端导出的 ONNX 输入名不同，需要相应修改 `--input_shape` 和 `--input_fp16_nodes`。

## 8. 数据采集建议

建议训练端或现场采集素材放到：

```text
/home/HwHiAiUser/intelligent-car/data/
  images/
    traffic_light/
    lane/
    obstacle/
  videos/
  debug_out/
```

红绿灯检测素材应覆盖：

- 红灯近景、中景、远景。
- 绿灯近景、中景、远景。
- 红绿灯位于画面左、右、中、上方。
- 明亮、昏暗、背光、反光。
- 部分遮挡、角度偏斜。
- 没有红绿灯的负样本。

深度学习巡线若后续要做，需要分割标注，不是检测框标注。

## 9. 下一步建议

推荐优先级：

1. 训练端完成红绿灯检测模型，交付 `traffic_light.om` 和 labels。
2. Atlas 端用 `--comm dry-run` 验证红绿灯状态和 STM32 命令。
3. 接 STM32，先运行 `--serial-test`。
4. 接摄像头，继续 dry-run 验证。
5. 小车低速实车测试。
6. 再优化巡线算法或替换为深度学习分割模型。

## 10. 交接包说明

交接压缩包只包含正式源码和文档：

```text
README.md
config.yaml
docs/
src/
```

不包含：

```text
atlas_yolov5.zip
python-periphery.zip
third_party/
data/
models/
__pycache__/
```

如需完整参考资料，请直接从原项目目录获取根目录下两个 zip。

## 11. 2026-07-02 红绿灯模型部署记录

训练端已交付：

```text
/home/HwHiAiUser/intelligent-car/traffic_light.onnx
/home/HwHiAiUser/intelligent-car/traffic_light_labels.txt
```

部署端已移动到：

```text
/home/HwHiAiUser/intelligent-car/models/traffic_light.onnx
/home/HwHiAiUser/intelligent-car/models/traffic_light_labels.txt
```

`traffic_light_labels.txt` 内容：

```text
traffic_light
```

已使用 ATC 在 Atlas 板端转换成功：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh

atc \
  --model=/home/HwHiAiUser/intelligent-car/models/traffic_light.onnx \
  --framework=5 \
  --output=/home/HwHiAiUser/intelligent-car/models/traffic_light \
  --input_format=NCHW \
  --input_shape="images:1,3,640,640" \
  --input_fp16_nodes="images" \
  --output_type=FP16 \
  --soc_version=Ascend310B4 \
  --log=info
```

生成文件：

```text
/home/HwHiAiUser/intelligent-car/models/traffic_light.om
```

说明：

- ONNX 输入名已按 `images` 转换。
- OM 文件大小约 15 MB。
- 板端 ATC 转换耗时较长，约 40 分钟。
- 转换日志在 `/home/HwHiAiUser/intelligent-car/models/traffic_light_atc.log`。
- ATC 生成的 `check_result.json`、`fusion_result.json` 和 `kernel_meta_temp_*` 已整理到 `/home/HwHiAiUser/intelligent-car/models/atc_artifacts/`。
- `config.yaml` 已默认指向该 OM 和 labels。

已完成加载验证：

```bash
python3 src/main.py \
  --source image \
  --input /home/HwHiAiUser/samples/model-adapter-models/det/infer_project/test/images/00000004.jpg \
  --comm dry-run \
  --max-frames 1
```

验证结果：

```text
模型可加载，ACL 资源初始化成功，OM 推理执行成功。
测试图片不是红绿灯素材，因此 det=0 属于可接受结果。
```
