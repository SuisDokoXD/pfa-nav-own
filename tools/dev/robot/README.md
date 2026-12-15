# 1 机器 ↔ 2 机器实车调试工具箱 (`tools/dev/robot/`)

所有脚本默认自动按优先级探测 2 机器通道：**直连千兆网线 (`10.42.0.151`) → 2 机器 5 GHz 直连热点 (`10.42.1.151`) → mDNS (`pfa-mini-pc.local`)**，也可用 `--host <IP>` 手动指定。

## 固定双网段架构（实测 5 GHz 无线延迟 1~2 ms、59.84 FPS、0.34% 丢帧）

| 链路 | 1 机器 IP | 2 机器固定 IP | SSH 别名 | 适用场景 |
| --- | --- | --- | --- | --- |
| 直连千兆网线 (`eno0`) | `10.42.0.1` | `10.42.0.151` | `ssh robot-eth` | 桌面改代码、秒同步编译、拉大 rosbag |
| 2 机器 5 GHz 热点 (`PFA-ROBOT-5G`, ch149) | `10.42.1.1` (`never-default`) | `10.42.1.151` (AP) | `ssh robot-wifi` | 拔网线无线测小陀螺 / 过洞 / 1080p60 Moonlight |

> 为什么由 2 机器发 5 GHz 热点：2 机器的 Realtek Wi-Fi 6 (`rtw89_8852be`) 在 `CN` 国家码下可满功率（33 dBm）发射干净的 5 GHz 热点且已持久化关闭底层省电；1 机器 Intel 网卡作为客户端满血接入 5 GHz，同时 `never-default=yes` 保证 1 机器手机 USB 共享外网不被抢占。

## 常用命令速查

### 1. 拔网线 5 GHz 无线远控 & 测过洞
```bash
# 1) 2 机器上电 20 秒后会自动发 PFA-ROBOT-5G (10.42.1.151) 并进桌面开 Sunshine；
#    在 1 机器一键连上 5 GHz 热点并等待桌面/Sunshine 就绪：
bash tools/dev/robot/hotspot.sh on --wait

# 2) 一键拉起 Moonlight（自动识别有线 25 Mbps / 5 GHz 无线 15 Mbps）：
bash tools/dev/robot/remote_desktop.sh
#    或强制走 5 GHz 无线（即使还插着网线）：
bash tools/dev/robot/remote_desktop.sh --wireless

# 3) 测完断开机器人 5 GHz 并自动恢复 1 机器原 Wi-Fi：
bash tools/dev/robot/hotspot.sh off

# 正式上赛场检录前关掉 2 机器车载 Wi-Fi：
bash tools/dev/robot/hotspot.sh robot-wifi-off
```

### 2. 一键同步代码 + 仅增量编译改动包（无需外网/GitHub）
```bash
bash tools/dev/robot/sync_to_robot.sh
# 仅同步不编译：
bash tools/dev/robot/sync_to_robot.sh --no-build
```

### 3. 一键硬件 / 桌面 / Sunshine / 双雷达 / 串口 / 地图体检
```bash
bash tools/dev/robot/check_robot_health.sh
bash tools/dev/robot/check_robot_health.sh --world game

# 脱离自瞄独立测试 C 板 52B/91B 串口通讯（无需插自瞄相机或启动 Nav2）：
bash tools/dev/robot/test_gimbal_serial.sh
# 本机直连 C 板测试 / 发微速脉冲测试底盘响应：
bash tools/dev/robot/test_gimbal_serial.sh --local --duration 5
bash tools/dev/robot/test_gimbal_serial.sh --vx 0.15 --duration 3
```

### 4. 2 机器抗断联后台录包 + 拉回 1 机器离线回放 & A/B 去噪评测
```bash
# 在 2 机器后台开始录核心话题（含双雷达 + 91B MCU 扩展反馈，Wi-Fi 闪断也不丢包，存于 ~/bags/）：
bash tools/dev/robot/record_robot_bag.sh start tunnel_test

# 查看状态 / 优雅结束录包：
bash tools/dev/robot/record_robot_bag.sh status
bash tools/dev/robot/record_robot_bag.sh stop

# 拉取最新包到 1 机器 ~/bags/ 并在 1 机器离线重跑全套实车导航 + RViz：
bash tools/dev/robot/record_robot_bag.sh pull latest
bash tools/dev/robot/replay_reality_bag.sh ~/bags/<bag目录名>

# 离线建图 A/B 去噪对比（关闭 vs 开启 Mid-360 0x3F tag 过滤）并自动量化孤立噪点率：
bash tools/dev/robot/replay_reality_bag.sh ~/bags/<bag目录名> --slam --no-rviz --extra-tag-mask 0  --save-map /tmp/map_before --auto-exit
bash tools/dev/robot/replay_reality_bag.sh ~/bags/<bag目录名> --slam --no-rviz --extra-tag-mask 63 --save-map /tmp/map_after  --auto-exit
python3 tools/dev/robot/eval_map_noise.py /tmp/map_before.yaml /tmp/map_after.yaml
```
