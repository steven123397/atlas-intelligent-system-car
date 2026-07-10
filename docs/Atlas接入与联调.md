# Atlas 接入与联调记录

更新时间：2026-07-08

## 1. 基本原则

- 下位机固件已经烧录好，本轮不改下位机、不注释安全锁。
- 上位机不是“烧录”，而是把 `upper_computer` 部署到 Atlas 后运行。
- Windows 侧只使用 CMD 或 PowerShell 自带的 `ssh/scp`，不需要 MobaXterm。
- 真实遥控必须经过下位机安全流程：`MODE RC -> ARM -> HB`；停止或退出时发送 `S -> DISARM`。

## 2. 当前网络

| 项目 | 当前值 |
| --- | --- |
| USB RNDIS 登录 Atlas | `ssh root@192.168.137.100` |
| TP-LINK 管理地址 | `http://192.168.1.253/` |
| TP-LINK 管理密码 | `abc#123` |
| Wi-Fi SSID | `SmartCar-Atlas` |
| Wi-Fi 密码 | `SmartCar123` |
| Atlas AP 侧地址 | `192.168.1.100/24` |
| TP-LINK DHCP 池 | `192.168.1.150-192.168.1.199` |

手机连 `SmartCar-Atlas` 后，浏览器访问：

```text
http://192.168.1.100/
```

看到 `ATLAS_OK` 或状态页，说明手机到 Atlas 的链路是通的。

如果 `192.168.1.100` 重启后丢失，在 Atlas 上临时恢复：

```bash
ip addr add 192.168.1.100/24 dev eth0
```

后续应把 `eth0=192.168.1.100/24` 固化到 Atlas 网络配置里。

## 3. 登录 Atlas

在 Windows CMD 或 PowerShell 执行：

```powershell
ssh root@192.168.137.100
```

登录后确认地址：

```bash
hostname -I
ip addr
```

应至少看到：

```text
192.168.137.100
192.168.1.100
```

如果需要通过 USB 隧道访问 TP-LINK 管理页，在 Windows 另开一个 PowerShell：

```powershell
ssh -L 127.0.0.1:18080:192.168.1.253:80 root@192.168.137.100 -N
```

然后电脑浏览器打开：

```text
http://127.0.0.1:18080/
```

旧 TP-LINK 页面如果显示 `You have no authority`，先回到根页面 `http://192.168.1.253/`，不要直接刷新 `/userRpm/...` 子页面。

## 4. 部署上位机到 Atlas

GitHub 主分支：

```text
https://github.com/steven123397/atlas-intelligent-system-car.git
```

上位机运行目录约定为：

```text
/home/HwHiAiUser/intelligent-car
```

部署前先备份 Atlas 旧目录：

```bash
cd /home/HwHiAiUser
if [ -d intelligent-car ]; then
  cp -a intelligent-car "intelligent-car.bak.$(date +%Y%m%d_%H%M%S)"
fi
```

从 Windows 同步本地 `upper_computer` 到 Atlas。不要直接上传本地 `.venv`、`tmp/`、
测试视频和回放产物；它们体积大且 Atlas 只需要源码、配置、脚本和模型目录。

推荐先打包再上传：

```powershell
cd D:\Code\SmartCar
tar -czf .\tmp\upper_deploy_legacy.tar.gz `
  --exclude=upper_computer/.venv `
  --exclude=upper_computer/tmp `
  --exclude=upper_computer/__pycache__ `
  --exclude=upper_computer/tests/testvideo.mp4 `
  upper_computer
scp .\tmp\upper_deploy_legacy.tar.gz root@192.168.137.100:/home/HwHiAiUser/
```

然后在 Atlas 解包到运行目录：

```bash
cd /home/HwHiAiUser
mkdir -p intelligent-car
tar -xzf upper_deploy_legacy.tar.gz -C intelligent-car --strip-components=1
```

旧的逐目录上传方式仅适合目录中没有本地生成物时：

```powershell
cd D:\Code\SmartCar
scp -r .\upper_computer\* root@192.168.137.100:/home/HwHiAiUser/intelligent-car/
```

如果远端目录不存在，先在 Atlas 上创建：

```bash
mkdir -p /home/HwHiAiUser/intelligent-car
```

## 5. Atlas 上位机验证

登录 Atlas 后执行：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/usr/local/miniconda3/bin/python -m compileall -q src scripts
./scripts/atlas_run.sh --source none --comm dry-run --max-frames 1 --no-detector-ok
./scripts/atlas_run.sh --comm dry-run --serial-test
```

这些都通过后，再接摄像头和串口。

串口冒烟测试：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
./scripts/atlas_run.sh --comm serial --serial /dev/ttyUSB0 --serial-test
```

期望 `PING/ST/S` 返回 `OK`。如果出现 `ERR UNKNOWN CMD: MODE` 或 `ERR UNKNOWN CMD: V`，说明下位机固件不是新版协议。

## 6. 手机遥控

手机不需要输入任何命令。手机只做两件事：

1. 连接 `SmartCar-Atlas`。
2. 浏览器打开 `http://192.168.1.100:9000`，使用“启动锁”“自动循迹”和摇杆。

Atlas 端必须先有一个后台 Web 服务在运行。这个服务可以用 dry-run 测试，也可以安装成 live 开机服务。

dry-run 测试服务不会动车：

```bash
cd /home/HwHiAiUser/intelligent-car
./scripts/start_phone_remote_dry_run.sh
```

手机连接 `SmartCar-Atlas` 后打开：

```text
http://192.168.1.100:9000
```

dry-run 验收：

- 页面能打开。
- `/api/status` 返回 JSON。
- 点击“启动锁”后页面显示已启动，但 dry-run 不会动车。
- 未启动锁时，摇杆不会驱动车。
- 启动锁后，摇杆持续发送 `V vx 0 wz`；摇杆回中或松手发送 `S`。
- 点击“自动循迹”后会启动 camera + OpenCV-only dry-run 子进程，实时画面端口为 `8080`。

真实遥控有两种启动方式。临时启动方式如下，适合现场调试：

```bash
cd /home/HwHiAiUser/intelligent-car
./scripts/start_phone_remote_live.sh
```

安装成开机服务的方式如下，适合以后固定使用：

```bash
cd /home/HwHiAiUser/intelligent-car
./scripts/install_phone_remote_service.sh
```

安装服务后，Atlas 开机后会自动启动 `smartcar-remote.service`。手机只需要打开：

```text
http://192.168.1.100:9000
```

服务启动后不会立刻动车，也不会立刻解锁。网页提供三个核心控制：

- “启动锁”打开串口并发送 `PING/ST/MODE RC/ARM/HB 1`，同时启动 `8080` 实时图像；关闭锁发送 `S/DISARM` 并停止图像进程。
- “自动循迹”只控制是否把 OpenCV-only 循迹命令转发给 STM32；视觉进程和 `8080` 实时画面在启动锁后就会运行。
- 摇杆有输入时，总控服务持续发送手动 `V vx 0 wz`；摇杆回中或松手发送 `S`。
- “急停”发送 `S/DISARM`，并停止自动循迹进程。

优先级规则：

- 总控 Web 服务独占真实串口。
- 视觉进程使用 dry-run 产生命令和图像，总控服务读取 `tmp/auto_latest.jsonl` 后再决定是否下发给 STM32。
- 自动循迹打开且启动锁已开启时，如果没有手动按键，总控会转发自动循迹的 `V/S`。
- 摇杆手动输入时，手动命令优先级最高，会临时覆盖自动循迹；摇杆回中或松手后自动循迹继续接管。

真实串口增加了进程级文件锁。即使误启动两个程序，也只有一个程序能持有 `/dev/ttyUSB0`；
另一个程序会明确报错退出，不会同时发送转向命令。

真实遥控流程：

1. 手机打开 `http://192.168.1.100:9000`。
2. 点击“启动锁”，上位机发送 `PING/ST/MODE RC/ARM/HB 1`。
3. 启动锁后即可打开实时识别画面；如果要自动跑，再点击“自动循迹”。
4. 需要人工修正时，移动摇杆；摇杆输入期间发送手动 `V vx 0 wz`，回中或松手发送 `S`，随后自动循迹继续接管。
5. 点击“关闭自动”只停止自动循迹进程，不会关闭串口锁。
6. 点击“关闭锁”会发送 `S/DISARM`，但不强制关闭自动图像进程。
7. 点击“急停”，上位机发送 `S/DISARM` 并停止自动循迹进程。
8. 手机断开、服务退出或超时，也必须停车并上锁。

## 7. 实时图像与循迹

使用已安装的后台服务时，不要再手工运行第二个真实串口主程序。手机网页点击“自动循迹”后，
网页点击“启动锁”后，后台会自动执行 camera + OpenCV-only dry-run + web-stream 命令，真实串口仍由总控服务统一下发。

手机连 `SmartCar-Atlas` 时打开：

```text
http://192.168.1.100:8080/stream
```

电脑通过 USB RNDIS 有线连接 Atlas 时打开：

```text
http://192.168.137.100:8080/stream
```

这里的有线图像不是 UART 串口传视频，而是 Type-C USB RNDIS 网卡上的 HTTP 视频流。

需要保存逐帧 debug 图片时，先在网页点“急停”，再停掉后台服务并手工运行诊断命令：

```bash
cd /home/HwHiAiUser/intelligent-car
source /usr/local/Ascend/ascend-toolkit/set_env.sh
./scripts/atlas_run.sh \
  --source camera \
  --comm serial \
  --serial /dev/ttyUSB0 \
  --web-stream \
  --runtime-log tmp/lane_run.jsonl \
  --save-debug tmp/lane_run_debug
```

实车测试必须同时保存 `runtime-log` 和 `save-debug`，否则无法复盘车道误识别。

## 8. 常见问题

- 手机打不开：确认地址是 `http://`，不是 `https://`；关闭手机 VPN、网络加速、私有 DNS，并选择继续使用无互联网 Wi-Fi。
- 电脑无法同时连手机热点和 `SmartCar-Atlas`：正常，一个 Wi-Fi 网卡只能连一个无线网络；电脑用 USB RNDIS 控制 Atlas，手机连 `SmartCar-Atlas` 测遥控。
- 车不动但串口有 `ERR LOCKED`：没有进入 `MODE RC` 或没有 `ARM`；不要改下位机锁，先修上位机流程。
- 车突然停车：可能是 500ms failsafe，检查 `HB` 或运动命令是否持续发送。
- 手机网页能打开但无法控制：确认 Atlas 上运行的是 live 服务，不是 dry-run 服务；执行 `systemctl status smartcar-remote.service` 或查看 `tmp/remote_control.log`。
- 页面提示串口被其他进程占用：不要删除锁文件；先执行 `ps -ef | grep -E 'remote_control|src/main.py'`，找到仍在运行的控制进程并正常停止。

## 9. 收工断电与明天恢复

收工前在 Windows CMD 或 PowerShell 登录 Atlas：

```powershell
ssh root@192.168.137.100
```

在 Atlas 上执行：

```bash
systemctl stop smartcar-remote.service 2>/dev/null || true
sync
poweroff
```

`poweroff` 后 SSH 断开是正常现象。等 Atlas 指示灯和风扇状态确认已关机后，再断电。

明天上电后，先用 USB RNDIS 登录：

```powershell
ssh root@192.168.137.100
```

确认网络和遥控服务：

```bash
hostname -I
ip addr add 192.168.1.100/24 dev eth0 2>/dev/null || true
systemctl status smartcar-remote.service --no-pager
curl -s http://127.0.0.1:9000/api/status
```

部署本轮代码后应看到 `control_mode=STOP`、`manual_active=false`、`auto_active=false`。首次实车
测试先架空车轮，分别验证“启动锁 -> 摇杆 -> 自动循迹 -> 摇杆覆盖自动 -> 急停”。

如果服务没有运行：

```bash
systemctl restart smartcar-remote.service
```
