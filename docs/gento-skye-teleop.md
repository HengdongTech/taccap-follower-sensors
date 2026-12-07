# Gento-Skye 遥操作：用 Xense TacCap 替代 DM 夹爪

**日常使用不启动 Apex Tool，也不启动 DM 驱动。** Apex Tool 的选择保持 `none`，左右 Xense 夹爪由 `taccap-skye-teleop` 服务接管。机械臂、头显和 Apex **Teleop** 仍按原来的流程启动。

## 每次使用：启动、操作、结束

1. **确认夹爪服务就绪。** 两只夹爪接好 USB 和电源，以 `nvidia` 登录 Orin，在终端运行下面的命令。第一行在服务已运行时不会重启；第二行应输出 `active`，表示驱动在运行，不表示电机已使能。

   ```bash
   systemctl --user start taccap-skye-teleop
   systemctl --user is-active taccap-skye-teleop
   ```

2. **照常启动 Apex Teleop。** 连接原来的头显和手柄，按平常流程启动机器人与 **Teleop**。跳过 **Apex Tool** 的启动步骤，不需要手动发布 ROS 命令。
3. **用同侧手柄控制夹爪。** 持续按住 **grip 握把**，用**食指扳机**控制：松开扳机＝张开，半扣＝半开目标，扣到底＝闭合目标。左手控制左爪，右手控制右爪。握把也是原来的机械臂遥操作使能，作用没有改变。
4. **结束本次操作。** 若夹着物体，先放稳。松开握把会停用该侧电机，**不会保持夹力**；这与保持握把并松开扳机让夹爪主动张开不同。随后按原流程结束 Apex Teleop。平时可让夹爪服务继续待命；要拔线或切换独立 SDK 时，先执行 `systemctl --user stop taccap-skye-teleop`。

## 夹爪不动时：只读检查

先看 `systemctl --user status taccap-skye-teleop --no-pager`。若服务是 `active`，再检查以下链路。本机 `Gento_skye_v1` 使用 `controller` 模式、命名空间 `/tj`、ROS 域 `10` 和 CycloneDDS。每个新终端先加载环境：

```bash
source /etc/apex/apex_ros_env.sh
source ~/taccap_ws/install/local_setup.bash
ros2 node info /tj/VR_reader
ros2 topic info /tj/control/gripperValueL -v
```

- **没有 `/tj/VR_reader`**：检查 Apex Teleop 是否运行、头显是否连接，以及终端是否使用生产环境。不要加载独立相机测试的 `config/local-env.bash` 或沿用测试域 `86`。
- **有节点但扳机没反应**：用 `ros2 topic echo --qos-reliability best_effort /tj/control/enableL` 检查握把，按住时应看到 `true`。再用 `ros2 topic echo /tj/control/gripperValueL` 检查扳机，扣紧时数值应向 `1` 增大。每条 `echo` 用 `Ctrl+C` 退出。右侧把 `L` 改为 `R`。
- **有输入，想确认实际动作**：用 `ros2 topic echo --qos-reliability best_effort /taccap/left/motor/opening` 看编码器开度；张开向 `1` 增大，闭合向 `0` 减小。右侧用 `/taccap/right/motor/opening`。如需确认**夹指本体**而不仅是电机轴在动，直接观察夹指，或在下述相机模式中查看同侧腕图。

## ROS 接口与方向

- `/tj/control/enableL`、`enableR` 是 `Bool`；`/tj/control/gripperValueL`、`gripperValueR` 是 `Float32`。`opening = 1 - trigger`。只用新鲜、同侧、有效的一对消息；独立控制服务在此模式不注册。厂商发行版的 `enableL/R` 发布为 Best Effort，不能只订 Reliable。
- 使能流或扳机流中断约 `300 ms` 后会请求停机。限力目标使用 `0.35 N·m` 的电机力矩预算，不是指尖夹力。
- `/tj/info/gripper_feedback_L`、`_R` 是五项 `Float32MultiArray`：**实测闭合比例**（`0` 开、`1` 闭），随后是以闭合为正的轴速度 `rad/s`、轴力矩 `N·m`、未测量的驱动板温度 `NaN`、电机温度 `°C`。第 0 项与扳机同向，便于采集；不是旧 ZY 的开度约定，也不是 DM 的原始电机角度。原来的 `/taccap/{left,right}/motor/opening` 仍是 **0 闭、1 开**。
- `/tj/info/gripper_feedback_L_err`、`_R_err` 是单项 `Int32MultiArray`：`0` 正常、非零为当前固件故障字/保护位，`-1` 表示该样本无效。无效开度不发布为正常反馈。没有保留旧 DM 的校零服务，不会通过遥控写 MCU 标定。
- 一个串口只运行一个驱动。独立手动调试前先 `systemctl --user stop taccap-skye-teleop`；退出手动驱动后再启动它。只想看开度/IMU 时直接订阅当前节点，不需要另起进程。

## 部署、相机和回滚

Apex Tool 2.0.1 没有 TacCap 选项。这里使用它正式支持的 `none`，使原厂 Tool 模块进入待机；实际 USB 控制器是主机上的 `taccap-skye-teleop` 用户服务。**`none` 指不启动旧的 DM/CAN 驱动，不是禁用新夹爪。** 保留 DM 参数和配置历史，不改 Docker 镜像。这个用户服务随 `nvidia` 的用户会话启动，不声称在无人登录时启动。

```bash
source /etc/apex/apex_ros_env.sh
source ~/taccap_ws/install/local_setup.bash
cd ~/taccap_ws
# 首次部署或恢复 TacCap；先在 Apex 停止 Teleop，让 Tool 官方就绪检查通过。
/usr/bin/python3 src/taccap_follower_sensors/tools/skye_tool_select.py none
systemctl --user link "$PWD/src/taccap_follower_sensors/config/taccap-skye-teleop.service"
systemctl --user daemon-reload
systemctl --user enable --now taccap-skye-teleop.service
```

用户服务默认只开 MCU（电机、IMU、按键等），不抢相机。要同时发布双腕、四指和 GPU 推理，先停该服务，然后在同一生产环境以前台方式运行同一个驱动：

```bash
systemctl --user stop taccap-skye-teleop
ros2 run taccap_follower_sensors skye_start wrist:=true tactile:=true inference:=true
# 退出前台程序后恢复通常模式：
systemctl --user start taccap-skye-teleop
```

完整图像模式沿用双腕 `1600 B/微帧`；当前接线为左 `1-1`、右 `5-3`，授权与验收步骤见 [USB 带宽修复指南](usb-bandwidth-fix.md)。本机 Fast DDS 采集的 44 路 30 Hz 结果，**不等于**在 Apex 的 CycloneDDS 网络或机械臂运动时再次达到了相同速率。

恢复 DM：先在 Apex 停止 Teleop，然后执行下列命令。它只恢复原厂工具选择，不启动机械臂。

```bash
systemctl --user disable --now taccap-skye-teleop.service
source /etc/apex/apex_ros_env.sh
/usr/bin/python3 ~/taccap_ws/src/taccap_follower_sensors/tools/skye_tool_select.py dm
```

## 此机验收

### 2026-12-05（新 USB 接线后复测）

- **隔离域 `86`，真夹爪 + 厂商 `VR_reader`**：先停生产夹爪服务，再在本机启动 `skye_teleop.launch.py`；`skye_vr_loopback.py --move` 通过。左爪开度约 `0.109 → 0.011` 后握把松开禁能；右爪约 `0.113 → 0.014` 后断流禁能；动作期间对侧保持禁用。退出码 `0`。没有启动机械臂/底盘控制。
- **生产域 `10`，日常 MCU 服务**：恢复 `taccap-skye-teleop` 后只读探测：左右反馈约 `50 Hz` / `49 Hz`，电机未使能，故障字 `L/R = [0]`；左右 `enable*` / `gripperValue*` 均由对应 `/taccap/{side}/follower_sensors` 订阅。当时生产 `/tj/VR_reader` 未运行，**不等于**已验证真实头显。
- **生产域 `10`，完整相机 + 推理**：同一生产环境前台 `skye_start wrist:=true tactile:=true inference:=true` 时，六台相机能开流（运行中两腕 `alt 8`、四指 `alt 6`），左右反馈约 `49.9 Hz`；但独立收端 60 秒内腕图与指尖多路约 `22–27 Hz`，**未**达到本机 Fast DDS 的 44 路 30 Hz。日常遥操作仍用默认 MCU 服务即可。

### 2026-12-04

- **生产域 `10`**：Apex Tool 配置从 `dm`（修订 `1`）切到已应用的 `none`（修订 `2`）；`taccap-skye-teleop.service` 为 `active`、`enabled`。独立订阅端收到左右反馈各 `50.0 Hz`，各只有一个发布者，两个电机均未使能。验证时生产 `/tj/VR_reader` 尚未启动。此结果不等于已验证佩戴真实头显的操作。
- **隔离域 `86`，真夹爪**：使用本机 Apex 1.1.7.4 的 `marvin_teleop/controller_udp`；模拟手柄 UDP 包，经过厂商节点发布到 ROS，再驱动每只真爪往返。左侧开度 `0.1086 → 0.0097`，右侧 `0.1130 → 0.0145`；动作期间核对另一侧禁用。没有启动机械臂/底盘控制或切换生产 mux。
- **停机**：独立 50 Hz 输入测试中，松开握把至读回禁用为 `61–81 ms`；仅丢扳机流为 `304 ms`，仅丢使能流为 `401 ms`。这些是本次测值，不是实时上限。
- 生产域只读复测：source Apex 和工作区，执行 `/usr/bin/python3 "$(ros2 pkg prefix --share taccap_follower_sensors)/test/skye_teleop_probe.py"`。工作区另附可复跑的隔离测试 `test/skye_vr_loopback.py --move`；它只允许本机域 `86`、`ROS_LOCALHOST_ONLY=1`，需先停生产夹爪服务以释放串口，并在测试终端 `unset CYCLONEDDS_URI`（使用 Cyclone 的单一回环接口，不要同时加载生产 `eth0` 配置）。先启 `skye_teleop.launch.py`，测试退出后停测试驱动，再恢复生产服务。
