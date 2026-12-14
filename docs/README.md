# TacCap 从夹爪文档索引

本目录是 `taccap_follower_sensors` 的使用说明，另含千觉 UMI 数据重定向到本机 Skye 和 `skye_umi_client` 包的说明。包总览、构建和话题列表见仓库根目录 [README](../README.md)。

**Gento Skye v1 + 双 RS00：** [整机和双腕渲染图](assets/umi-retarget/skye-v1-rs00-assembly.png) · [整机 URDF](urdf/Gento_Skye_v1_rs00.urdf) · [TCP 计算与 RViz 预览（第 7 节）](TacCap-LeRobot-TCP-state-action-zh.md#7--gento-skye-上的-tcp从关节角算到指尖)

**Xense openpi：** [局部相对动作与 Session Rebase：两套官方方案、算例和 Gento 复现步骤](Xense-openpi-UMI-retarget-zh.md)

**UMI 与 Gento 对齐：** [四条技术路线与三组扩展实验](UMI-Gento-session-retarget-zh.md) · [TCP 定义、SDK 与 N0 接口](UMI-Gento-TCP-alignment-zh.md) · [翻页任务历史复验](UMI-Gento-TCP-alignment-zh.md#4-翻页任务从旧图到双眼对齐)

**夹爪型号对照：** [EL05 与 RS00 的硬件差异、指尖偏移及 Skye TCP 参数换算](TacCap-EL05-vs-RS00-zh.md)

| 文档 | 用途 | 何时看 |
| --- | --- | --- |
| [gento-skye-teleop.md](gento-skye-teleop.md) | 用 Xense 夹爪替代 DM，接入 Gento-Skye / Apex Teleop | 日常遥操作：启动服务、手柄操作、不动时排查、回滚 |
| [usb-bandwidth-fix.md](usb-bandwidth-fix.md) | 双腕 + 四指同时开流的 USB 带宽修复与 30 Hz 验收 | 六路相机报 `Not enough bandwidth`，或要复测 44 路 |
| [follower-sdk-sensors.md](follower-sdk-sensors.md) | 腕图、指尖视触觉、IMU、电机反馈含义与查看方式 | 先理解传感器输出，或不用 ROS 只看 SDK |
| [follower-sdk-control.md](follower-sdk-control.md) | 从夹爪开合：ROS 服务与 SDK 命令 | 独立调试夹爪电机，不与 Skye 服务抢串口 |
| [detach-on-orin.md](detach-on-orin.md) | 在 Orin 上安全卸下整只夹爪 USB | 拔线、换机、释放总线前 |
| [tactile-28-topics.md](tactile-28-topics.md) | 四指 28 路话题各是什么，千觉 LeRobot 实际录哪几路，按该格式的 30 Hz 验收 | 看不懂验收里的「28 路」，或只想发千觉要的 `image_rect` 和腕图 |
| [umi-retarget.md](umi-retarget.md) | 把千觉 UMI 数据的指尖 TCP 位姿换成本机 Skye 的手部目标：公式、常数、路线 A 和 B、发到真机的话题 | 用 UMI 数据训练后，要在这台机器上推理或回放 |
| [skye-umi-client.md](skye-umi-client.md) | `skye_umi_client` 包：空跑节点 `dry_run` 和离线可达性 `check_reachability` | 上真机前，看策略输出会不会被执行、数据轨迹臂够不够得着 |

## 推荐阅读顺序

1. **只做遥操作：** [gento-skye-teleop.md](gento-skye-teleop.md)  
   Apex Tool 保持 `none`，启动 `taccap-skye-teleop`，再按原流程开 Apex Teleop。
2. **要开全部相机并验收 30 Hz：** [usb-bandwidth-fix.md](usb-bandwidth-fix.md)  
   当前接线左 `1-1`、右 `5-3`；双腕 `right_wrist_uvc_bytes:=1600`；按序列号授权。
3. **查话题/图像含义：** [follower-sdk-sensors.md](follower-sdk-sensors.md)  
   `image_difference` 是相对参考帧的差分图，不是压力图。
4. **单独控爪：** [follower-sdk-control.md](follower-sdk-control.md)  
   先停 `taccap-skye-teleop`，再开独立控制。
5. **按千觉格式发图和验收：** [tactile-28-topics.md](tactile-28-topics.md)  
   每根指尖一帧拆成 7 路，4 × 7 = 28。千觉每指只录 `image_rect`，加两路腕图；关掉推理即可。
6. **UMI 数据训练后在本机推理：** 先看 [Xense 两套方案](Xense-openpi-UMI-retarget-zh.md)，再看 [空跑客户端](skye-umi-client.md)。
   客户端传双手 20D 绝对 TCP，服务器返回绝对目标。方案一的模型只读两个开度作为数值状态，方案二读取重定向后的 20D。工具轴必须与训练样本实际采用的约定一致。

## 本机当前要点（2026-12-05）

- **接线：** 左爪 `1-1`，右爪 `5-3`；腕相机序列号分别为 `XCA46A0005s`、`XCA46A0006s`。
- **USB 修复：** 双腕各预留 `1600` 字节/微帧；本机 Fast DDS 下 44/44 路 30 Hz 已通过，退出码 `0`。
- **遥操作：** 隔离域 `86` 真爪往返与松握/断流停机已通过；生产域日常 MCU 反馈约 50 Hz。完整相机在 Apex CycloneDDS 上开流成功，但未复现同机 Fast DDS 的全量 30 Hz。
- **示例图：** [assets/follower-sensors/](assets/follower-sensors/) 含腕部与指尖示意；测速原始表在 [`../measurements/`](../measurements/)。

## UMI 重定向当前状态（2026-12-15）

- **还没有给真机发过目标。** `skye_umi_client` 只读、只算、只打印，没有发布器。真机执行部分没有写，QP 是否放行 vla 这一路也没有实测。
- **参考系：** Lift 固定 660 mm。先复现 Xense 方案一，不需要配准采集世界与机器人底盘。方案二按会话分别对齐两只手；双手共享工作区变换是另一个扩展实验，双眼对齐只作历史对照。
- **翻页复验：** 5 集共 17,052 帧，旧候选和补偿头显后的候选均未通过整段双臂 IK 与几何检查。旧图的 100 cm 是候选高度，不是实机测量值。
- **TCP 偏移：** 采集和离线 IK 用双侧法兰到 RS00 闭合指尖的完整外参。`(0.1783, 0, −0.0349)` m 是从 `left_tool` / `right_tool` 起算的平移，不能直接用于法兰。Link7 端面到闭合指尖最远端量得 221.3 mm，安装转角实测为 0。
- **左手约定：** `hello` 和 TacVerse 样例都是 `mirrored-v1`。填错不会报错，左手的横向和竖向会反。
- **空跑：** 用假关节、假腕图和本机模拟服务器跑通过，30 个目标全部可达。真实关节反馈和 4090 上的策略服务器（`6.6.7.134:8000`）还没有接过。
- **离线可达性（`hello`）：** 起点双手中点放在 `(0.50, 0, 1.10)` m 时，第 0 集 100% 到位，第 1 集 98.9%。第 1 集右手有 11 步追踪跳变，要按单帧位移筛。
- **千觉格式验收（2026-12-11）：** 推理关闭，四指 `image_rect` 51.7–52.7 Hz，双腕都是 30.083 Hz，全部通过。
- **重启会丢：** `/tmp/parquet-venv` 和 `/tmp/hello` 都在 `/tmp`，重启后要重装、重拷。

## 与源码的对应关系

| 需求 | 入口 |
| --- | --- |
| 传感器 / 遥操作驱动 | `src/main.cpp`、`src/skye_hand.hpp`、`src/gripper_control.hpp` |
| 腕相机 USB 预留下限 | `src/wrist_uvc.hpp` |
| 启动 | `launch/followers.launch.py`、`launch/skye_teleop.launch.py` |
| 全量 30 Hz 验收 | `ros2 run taccap_follower_sensors test_both_30hz --right-wrist-uvc-bytes 1600` |
| 日常服务 | `config/taccap-skye-teleop.service` → `tools/skye_start.bash` |
| UMI 重定向公式、正逆解 | `~/taccap_ws/src/skye_umi_client/skye_umi_client/retarget.py`、`kinematics.py` |
| 空跑 | `ros2 run skye_umi_client dry_run --ros-args -p convention:=mirrored-v1` |
| 离线可达性 | `ros2 run skye_umi_client check_reachability /path/to/dataset --x 0.50 --z 1.10` |
