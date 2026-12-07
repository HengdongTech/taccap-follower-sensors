# TacCap 从夹爪文档索引

本目录是 `taccap_follower_sensors` 的使用说明。包总览、构建和话题列表见仓库根目录 [README](../README.md)。

| 文档 | 用途 | 何时看 |
| --- | --- | --- |
| [gento-skye-teleop.md](gento-skye-teleop.md) | 用 Xense 夹爪替代 DM，接入 Gento-Skye / Apex Teleop | 日常遥操作：启动服务、手柄操作、不动时排查、回滚 |
| [usb-bandwidth-fix.md](usb-bandwidth-fix.md) | 双腕 + 四指同时开流的 USB 带宽修复与 30 Hz 验收 | 六路相机报 `Not enough bandwidth`，或要复测 44 路 |
| [follower-sdk-sensors.md](follower-sdk-sensors.md) | 腕图、指尖视触觉、IMU、电机反馈含义与查看方式 | 先理解传感器输出，或不用 ROS 只看 SDK |
| [follower-sdk-control.md](follower-sdk-control.md) | 从夹爪开合：ROS 服务与 SDK 命令 | 独立调试夹爪电机，不与 Skye 服务抢串口 |
| [detach-on-orin.md](detach-on-orin.md) | 在 Orin 上安全卸下整只夹爪 USB | 拔线、换机、释放总线前 |

## 推荐阅读顺序

1. **只做遥操作：** [gento-skye-teleop.md](gento-skye-teleop.md)  
   Apex Tool 保持 `none`，启动 `taccap-skye-teleop`，再按原流程开 Apex Teleop。
2. **要开全部相机并验收 30 Hz：** [usb-bandwidth-fix.md](usb-bandwidth-fix.md)  
   当前接线左 `1-1`、右 `5-3`；双腕 `right_wrist_uvc_bytes:=1600`；按序列号授权。
3. **查话题/图像含义：** [follower-sdk-sensors.md](follower-sdk-sensors.md)  
   `image_difference` 是相对参考帧的差分图，不是压力图。
4. **单独控爪：** [follower-sdk-control.md](follower-sdk-control.md)  
   先停 `taccap-skye-teleop`，再开独立控制。

## 本机当前要点（2026-12-05）

- **接线：** 左爪 `1-1`，右爪 `5-3`；腕相机序列号分别为 `XCA46A0005s`、`XCA46A0006s`。
- **USB 修复：** 双腕各预留 `1600` 字节/微帧；本机 Fast DDS 下 44/44 路 30 Hz 已通过，退出码 `0`。
- **遥操作：** 隔离域 `86` 真爪往返与松握/断流停机已通过；生产域日常 MCU 反馈约 50 Hz。完整相机在 Apex CycloneDDS 上开流成功，但未复现同机 Fast DDS 的全量 30 Hz。
- **示例图：** [assets/follower-sensors/](assets/follower-sensors/) 含腕部与指尖示意；测速原始表在 [`../measurements/`](../measurements/)。

## 与源码的对应关系

| 需求 | 入口 |
| --- | --- |
| 传感器 / 遥操作驱动 | `src/main.cpp`、`src/skye_hand.hpp`、`src/gripper_control.hpp` |
| 腕相机 USB 预留下限 | `src/wrist_uvc.hpp` |
| 启动 | `launch/followers.launch.py`、`launch/skye_teleop.launch.py` |
| 全量 30 Hz 验收 | `ros2 run taccap_follower_sensors test_both_30hz --right-wrist-uvc-bytes 1600` |
| 日常服务 | `config/taccap-skye-teleop.service` → `tools/skye_start.bash` |
