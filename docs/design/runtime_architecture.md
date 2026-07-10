# 上位机运行架构

更新时间：2026-07-10

本文档记录当前 Atlas 上位机源码结构、运行环境和主链路，供直接编写源码的 agent 快速接手。

## 1. 当前源码结构

```text
src/main.py                    主入口、命令行、主循环、安全退出
src/comm/                      STM32 串口与 dry-run 通信
src/control/                   视觉状态到运动命令的决策层
src/vision/                    摄像头/图片输入、YOLO 后处理、红绿灯 HSV、跟车、避障、循迹
src/ascend/                    ACL/OM 模型加载和推理封装
src/utils/                     配置和日志
```

主链路：

```text
FrameSource
  -> YoloDetector
  -> TrafficLightRecognizer + FollowCarRecognizer + ObstacleRecognizer + LaneDetector
  -> DecisionEngine / TrackingController
  -> MotionCommand
  -> Stm32Serial or DryRunComm
```

## 2. Atlas 运行环境

已验证的运行方式：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

原因：

- `/usr/bin/python3` 当前缺少 `cv2`、`numpy`、`acl`。
- `/usr/local/miniconda3/bin/python` 有 `cv2` 和 `numpy`。
- `acl` 需要先 `source /usr/local/Ascend/ascend-toolkit/set_env.sh` 才能导入。

## 3. 已验证命令

语法检查：

```bash
python3 -m compileall -q src
```

Atlas dry-run 最小链路：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
```

dry-run 串口测试：

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --serial-test
```

## 4. 决策输出

当前决策大致为：

```text
frame error / comm error -> S
stable RED               -> S
NEAR/TOO_CLOSE obstacle  -> S
MID obstacle + valid lane -> 低速 V vx 0 wz 绕行
lead car TOO_CLOSE       -> S
lead car visible         -> V vx 0 wz 跟车
GREEN + lane center      -> V vx 0 wz
YELLOW                   -> 降速 V vx 0 wz
UNKNOWN                  -> 短时保持上一状态，超时后低速/保守
large lane error         -> V 170 0 limited_wz
line lost                -> 短时低速保持受限上一转向，超时 S
```

示例验证结果：

```text
RED          -> S
obstacle near -> S
follow mid    -> V 320 0 wz
GREEN center -> V 340 0 0
GREEN right  -> V 170 0 320
line lost    -> V 180 0 capped_last_wz
frame error  -> S
```

## 5. 已知风险

- `LaneDetector` 已升级为黑色赛道地毯支撑区 + 白色边沿线检测 + 多扫描带投票 + 连续帧中心平滑；控制/串口侧已加入循迹误差滤波、`V` 向量输出限变、固定周期重发和安全停车优先；现场循迹前仍需要按赛道颜色、光照、相机角度、杂物遮挡和车速调参。
- 跟车和避障工程链路已接入状态层和决策层，但当前部署模型若仍只有 `traffic_light` 标签，就不会实际输出 `lead_car` 或 `obstacle` 检测框；上线前需要替换多类模型、labels 和 `model.class_num`。
- `--no-detector-ok` 目前不能在模型路径存在但 `acl` 不可导入时完全跳过检测器；后续可增强为真正的 dry-run 检测器开关。
- `src/ascend/acl_model.py` 来源于课程/华为样例，仍有样例代码痕迹，后续可以逐步清理。
- 摄像头实测尚未完成，无法确认曝光、视角、帧率和交通灯 HSV 阈值是否稳定。
