# Intelligent Car Atlas Upper Computer

This project contains the Atlas 200I DK A2 upper-computer program for an intelligent car. Atlas handles visual perception, decision making, and STM32 text command generation. STM32 handles the chassis, motors, and low-level motion execution.

The first milestone is a conservative minimal loop:

```text
frame -> YOLO OM detections -> traffic light state -> decision -> STM32 command
```

## Quick Checks

Run without a camera or STM32:

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source none --comm dry-run --max-frames 1 --no-detector-ok
/usr/local/miniconda3/bin/python src/main.py --comm dry-run --serial-test
```

Run with a sample image and dry-run control:

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --source image --input path/to/test.jpg --comm dry-run
```

The current deployed traffic-light model is:

```text
/home/HwHiAiUser/intelligent-car/models/traffic_light.om
/home/HwHiAiUser/intelligent-car/models/traffic_light_labels.txt
```

Run with the deployed traffic-light model explicitly:

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py \
  --source image \
  --input path/to/test.jpg \
  --model /home/HwHiAiUser/intelligent-car/models/traffic_light.om \
  --labels /home/HwHiAiUser/intelligent-car/models/traffic_light_labels.txt \
  --class-num 1 \
  --comm dry-run
```

Run STM32 serial smoke test:

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python src/main.py --comm serial --serial /dev/ttyUSB0 --serial-test
```

## Documents

- Docs index: `docs/README.md`
- Current status: `docs/status/upper_status.md`
- Runtime architecture: `docs/design/runtime_architecture.md`
- Lower protocol: `docs/background/lower_level_protocol.md`
