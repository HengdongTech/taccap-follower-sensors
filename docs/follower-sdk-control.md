# TacCap 从夹爪 SDK 控制速查（Orin / RS00）

适用于本机两只 RobStride RS00 从夹爪，SDK 为 `xense.taccap` 0.5.2，MCU 固件为 1.3.1。可以通过下面的 ROS 2 服务控制，也可以退出 ROS 驱动后直接使用 SDK。两种方式不要同时打开同一个串口。

**先分清单位：两个高层控制器的 `set_target(position)` 都接收归一化开度。** `0.0` 是闭合，`0.4` 是标定行程的 40%，`1.0` 是全开；不是弧度，也不是指尖间距（毫米）。左右爪的参数含义相同，不需要对左爪手动取反。

**在 Gento-Skye 上用原厂 VR 手柄时**，请看[双夹爪遥操作：现场操作、ROS 话题、停机与回滚](gento-skye-teleop.md)。下面的独立 SDK/ROS 服务示例不能和已占用同一串口的 Skye 服务同时启动。

## 按任务选接口

- **开合、遥操作、跟随连续目标**：用 `ImpedanceController`。`set_target(position)` 更新目标，`set_gains(kp, kd, feedforward_torque=0.0)` 调整刚度、阻尼和前馈力矩。调用返回只表示目标已提交，不表示夹爪已经到位。
- **抓住物体并限制电机力矩**：用 `ForcePositionController`。`set_target(0.0, grasp_torque_nm=0.35)` 表示朝闭合端移动，抓取力矩预算为 `0.35 N·m`。这个数字是电机力矩预算，不是实测力矩或指尖夹力。
- **在指定开度附近抓取**：例如 `set_target(0.4, grasp_torque_nm=0.35, grip=True)`，表示预期在 40% 开度附近接触物体。连续发送抓取目标时，每个样本都传 `grip=True`。
- **保持、松开或停机**：`ForcePositionController.hold_position()` 取消当前运动并保持实测位置；`release()` 按配置速度张到全开；两个控制器的 `stop()` 都会停止控制、下发零力矩并禁用电机。**松开和停机不是同一个动作。**

## 用 ROS 2 实际控制左右爪（Humble / C++）

每只夹爪各有一个 `taccap_follower_sensors/srv/GripperCommand` 服务：左为 `/taccap/left/control/command`，右为 `/taccap/right/control/command`。两侧可独立选择控制器。它们复用传感器节点的 MCU 连接，不需要 `ros2_control`、第二个 SDK 进程或 Python 3.12。

两个终端都先执行：

```bash
source /opt/ros/humble/setup.bash
source ~/taccap_ws/install/setup.bash
source "$(ros2 pkg prefix --share taccap_follower_sensors)/config/local-env.bash"
```

终端 1 启动驱动。已有只读驱动时先退出它；不要再对同一个串口起第二个进程。

```bash
# 控制 + 双爪 IMU、电机反馈，不开相机；启动本身不会使能电机
ros2 launch taccap_follower_sensors followers.launch.py side:=both control:=true wrist:=false tactile:=false
```

要同时采集双腕和四指，把上面这条启动命令换成：

```bash
ros2 launch taccap_follower_sensors followers.launch.py side:=both control:=true \
  right_wrist_uvc_bytes:=1600 left_wrist_follows_right:=true \
  image_hz:=60 fast_rect_width:=200 inference:=true
```

终端 2 定义两个快捷函数（第一个参数为 `left` 或 `right`）：

```bash
grip() { ros2 service call "/taccap/$1/control/command" taccap_follower_sensors/srv/GripperCommand "$2"; }
opening() { ros2 topic echo --once --qos-reliability best_effort "/taccap/$1/motor/opening"; }
grip left  '{command: status}'
grip right '{command: status}'
```

**位置示例（会使能和移动左爪）**：逐条执行。`enable_position` 以当前实测开度为初始目标；下一条才要求半开。`hold` 保持此刻实际位置，不是停机。

```bash
grip left '{command: enable_position}'
grip left '{command: position, opening: 0.5}'
opening left
grip left '{command: hold}'
grip left '{command: stop}'
```

**限力示例（会使能和移动右爪）**：在 40% 开度附近预期接触，预算 `0.35 N·m`。`release` 会张到全开；如果只是想停机，不需要先 `release`。

```bash
grip right '{command: enable_grasp}'
grip right '{command: grasp, opening: 0.4, grasp_torque_nm: 0.35, grip: true}'
grip right '{command: status}'
grip right '{command: release}'
# 若需要张到全开，先用 status/实测开度确认；不要立即 stop 截断运动
grip right '{command: stop}'
```

- `position` / `grasp` 均要求显式提供 `opening`；`grasp` 还要求正的电机力矩预算，由 SDK 按电机规格限幅校验。`grip: true` 表示本次目标预期接触，连续抓取时每次请求都传。切换控制器先 `stop`，再使能另一种；未使能的目标不会执行。
- 每次看 `success`、`message`。目标返回 `success: true` 表示已提交；测量看 `feedback_valid: true` 和 `actual_opening`。`target_opening` 是控制器最近处理的目标，可能比请求滞后一帧；`arrived`、`holding` 只适用于限力模式。服务自身不证明已抓到物体。`status` 查询成功也不代表电机已使能；看 `motor_enabled`、`state`、`fault_reason` 和 `/taccap/{side}/motor/status`。
- `stop` 停止本侧控制并读回电机禁用状态，不影响另一侧或 IMU/图像采集；`stop_unconfirmed` 表示未证实禁用，请检查硬件状态并重试 `stop`。退出调用命令的终端不会自动取消目标。采集驱动的默认值为 `control:=false`，不会提供命令服务。
- 无运动复测：启动 `side:=both control:=true` 后，在终端 2 执行 `/usr/bin/python3 "$(ros2 pkg prefix --share taccap_follower_sensors)/test/control_probe.py"`。它对照双爪话题与服务反馈，并验证越界请求被拒绝，不使能或移动电机。

**本机验证（2026-12-04）：** 双腕、四指和 GPU 推理同时运行时，左右 `status` 的实际开度分别为 `0.92634`、`0.92420`，与各自的 `motor/opening` 一致。两侧均拒绝 `opening: 2.0`；随后对原已禁用的两爪分别实发 `stop`，固件均回读为禁用，开度未变。真正的开合与接触抓取没有在本次实机测试中执行。位置、限力、保持、松开、停机重试和反馈故障路径另在伪串口测试中验证。

同次运行的 ROS 订阅端固定测量 60 秒，**44/44 路平均 ≥30 Hz**：双腕各 `1800` 帧（`30.000 Hz`），四指含推理的 28 路为 `30.200–30.567 Hz`，两侧 IMU/电机 14 路均为 `50.000 Hz`。这验证的是命令服务在线、未带载运动时的采集速率，不代表运动控制周期或带载抓取性能。

## 在 Orin 上选择左爪或右爪

- 左：`TCGU01A46A0005s`，标定全开行程幅值 `1.163457 rad`。
- 右：`TCGU01A46A0006s`，标定全开行程幅值 `1.176116 rad`。

两只都连接时，先 `scan_grippers()` 一次，再按 `Role.Follower` 和 `Side` 选择设备。不要对每只都调用无参数的 `FollowerGripper.open()`。两侧各自的 `set_target(1.0)` 使用各自的全开标定，不使用 URDF 中的共享限位。

下面是一个**会驱动真机**的单侧示例。用 `/home/nvidia/micromamba/envs/taccap/bin/python` 运行；默认将左爪移到半开，改 `side` 即可选择右爪。

```python
import xense.taccap as t

side = t.Side.Left
matches = [ep for ep in t.scan_grippers()
           if ep.role == t.Role.Follower and ep.side == side]
if len(matches) != 1:
    raise RuntimeError(f"{side}: 预期找到一只从夹爪，实际找到 {len(matches)} 只")

with t.FollowerGripper(mcu_device=matches[0].mcu_device) as f:
    cfg = t.ImpedanceConfig.for_spec(f.motor.get_spec())
    with t.ImpedanceController(f, cfg) as c:  # 进入时 start()，退出时 stop()
        f.motor.enable()                      # 先启动控制器，再使能电机
        c.set_target(0.5)
        input("已下发半开目标；按回车读取反馈并停机：")
        print(c.snapshot())
```

切换到限力抓取时，将配置和控制器分别换成 `t.ForcePositionConfig.for_spec(f.motor.get_spec())` 和 `t.ForcePositionController(f, cfg)`。`for_spec()` 按实际电机取参数：这两只 RS00 的默认抓取预算为持续堵转力矩 `3.6 N·m`。若任务只需较小力矩，在启动前设置 `cfg.grasp_torque_nm`，或在 `set_target()` 里指定本次预算。每只夹爪同一时间只运行一个控制器。

## 怎么知道夹爪动到了哪里

没有运行控制器时，`f.position()` 单次读取实际归一化开度。控制器运行时，读 `s = c.snapshot()`：`s.target_position` 是要求的位置，`s.observation.position` 是反馈的位置，`s.state` 和 `s.fault_reason` 用于判断故障。限力抓取还可看 `s.arrived`（到达目标附近）和 `s.holding`（正在顶住）；`holding` 本身不能证明抓到了物体，闭合机械止点也可能产生这个状态。

## 底层电机接口

只有需要直接指定电机物理量时才用 `f.motor`。以下四种 `set_*` 都等待固件应答；应答不是到位反馈。相应的 `submit_position()`、`submit_velocity()`、`submit_torque()`、`submit_impedance()` 不等应答。它们绕过高层控制器的限幅逻辑，不要在同一只夹爪的高层控制器运行时混用。

- `set_position(target_pos_rad, max_vel_radps, max_torque_nm)`：原始电机轴角度，单位 `rad`。
- `set_velocity(target_vel_radps, max_torque_nm, profile_acc_radps2)`：角速度，单位 `rad/s`。
- `set_torque(target_torque_nm, max_vel_radps)`：电机力矩，单位 `N·m`。
- `set_impedance(target_pos_rad, kp_nm_per_rad, kd_nm_s_per_rad, feedforward_torque_nm, feedforward_vel_radps=0.0)`：直接指定 MIT 阻抗参数。

例如高层的半开目标是 `0.5`。要知道它对应哪个有符号轴角，调用 `f.pos_to_rad(0.5)`；反向用 `f.rad_to_pos(raw_rad)`。SDK 使用本机标定和安装方向换算。

相关资料：[腕部图像、指尖视触觉、IMU 与电机反馈](follower-sdk-sensors.md) · [本机 USB 与固件记录](detach-on-orin.md) · [SDK 中文使用说明](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/docs/USAGE-zh.md) · [位置跟随示例](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/python/examples/impedance_control.py) · [限力抓取示例](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/python/examples/force_position_control.py)
