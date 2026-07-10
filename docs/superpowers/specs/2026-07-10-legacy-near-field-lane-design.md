# Legacy Band 近场循迹上线设计

## 目标

以现有 `LaneDetector` 的扫描带、全局双线配对与历史平滑为唯一运行时寻迹方案。
八邻域、动态扫描、连通域和动态路径仅保留在 `tests/lane_benchmark.py` 中做离线研究，
不接入 `src/main.py` 或 STM32 控制链路。

## 设计

- 将 `LaneDetectorConfig` 接入 `config.yaml`，让车载相机的近场 ROI、扫描带、白线阈值、
 车道宽度和历史平滑都能无代码调参。
- 双线候选必须同时满足近场覆盖、宽度合理性和上一可信双线的边界连续性；不满足时降级为
 既有单线补中心或安全丢线，而不是把环境白边强配为第二根赛道线。
- 保持当前近场控制点、中心平滑、置信度降级、短时丢线受限转向与超时停车策略不变。

## 验证与部署

- 本地：单元测试、`compileall`、测试视频 dry-run 和带叠加画面的完整回放。
- Atlas：先 `--source none --comm dry-run`，再相机 dry-run + `--runtime-log`/`--save-debug`，
 之后架空轮串口测试，最后低速闭环；任何一步异常均发送 `S/DISARM`，不直接实车全速运行。
