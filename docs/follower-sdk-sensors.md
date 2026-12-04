# TacCap 从夹爪 SDK：看腕部画面、指尖接触和电机反馈

在 Jetson Orin 上观察两只 RS00 从夹爪，不需要 ROS 2，也不需要使能电机。看夹爪前方，用 **XC 腕部鱼眼相机**；看某根手指碰到了哪里，用 **GSPS 指尖视触觉传感器**；看夹爪实际开度、力矩或机身运动，用 **MCU 的电机状态和 IMU**。开合命令另见[从夹爪控制速查](follower-sdk-control.md)。

若要从 **ROS 2 Humble** 订阅这些数据，见 [C++ 从夹爪传感器发布包：启动、话题与实时节点图](../README.md)。发布节点会持有串口和相机；它运行时不用再启动下面的 SDK 查看器。左爪左指的增强差分图话题是 `/taccap/left/tactile_left/image_difference`（`sensor_msgs/msg/Image`，`bgr8`，Best Effort）。

**双爪 30 Hz 实测：** `ros2 run taccap_follower_sensors test_both_30hz --omit-right-wrist` 同时测两爪，60 秒内 43/43 路通过，**含四指深度、光流和力**。该快速配置保留指尖 `Raw` 640×480，SDK 校正、差分、深度和光流图为 200×350；不等于原 400×700 推理也能达到 30 Hz。左腕实收 30.000 Hz，四指 31.867–32.317 Hz，双侧 IMU 和电机 50.000 Hz。不加 `--omit-right-wrist` 会严格测试全部 44 路；当前接线上右腕与右爪两根指尖不能同时预留 USB 带宽。[逐话题计数](../measurements/both-fast200-60s.tsv)。按键和故障是事件，不重复发送。

## 快速开始：把图像和电机状态放在一起看

以下命令使用本机的 `xense.taccap` 0.5.2、`xensesdk` 2.1.2 和 `rerun-sdk` 0.41.0。先在 Bash 里执行一次：

```bash
cd /home/nvidia/Projects/taccap-gripper/python/examples
ENV=/home/nvidia/micromamba/envs/taccap
tpy() { LD_PRELOAD="$ENV/lib/libstdc++.so.6${LD_PRELOAD:+:$LD_PRELOAD}" "$ENV/bin/python" "$@"; }
```

`tpy` 只为本次 Python 调用预载环境里的 C++ 运行库，避免 Rerun 或 OpenCV 先加载系统库后出现 `CXXABI_1.3.15` 找不到。下面每条查看命令单独运行；切换工具前先退出上一条，以免两个进程争用同一串口或相机。

```bash
# 桌面：左爪的一路腕图、两路指尖图、电机开度/速度/力矩。Ctrl+C 结束
tpy rerun_viewer.py left --wrist-width 640 --wrist-height 480 --no-force

# SSH 无桌面：录制左爪 10 秒，在装有 Rerun Viewer 的桌面打开该 .rrd。
# 当前 Orin 的右侧 USB 链路不能同时打开右腕和右爪两指，勿把双爪六相机示例当作可用配置。
tpy rerun_viewer.py left --wrist-width 640 --wrist-height 480 \
  --no-force --tactile-hz 5 --duration 10 --save /tmp/taccap-left.rrd
```

`--no-force` 保留指尖图像，不加载触觉力推理；`--tactile-hz` 限制**写入 Rerun** 的图像频率，不是传感器采样率。各数据流按主机时间对齐，不等于硬件同步曝光。**此版本的 `rerun_viewer.py` 在 follower 分支没有订阅 IMU**；传 `--imu-hz` 也不会出现从爪 IMU 曲线。要看 IMU，用下文的终端示例。

## 腕部视觉：看夹爪前方

左爪腕相机 `XCA46A0005s` 的实拍原图（640 × 480，未经鱼眼校正）：

![左爪腕部鱼眼相机实拍，画面下方可见两根手指](assets/follower-sensors/left-wrist.jpg)

```bash
tpy wrist_camera.py --list
tpy wrist_camera.py left --compare                 # 原图 | 去畸变图；u 切换，q 退出
tpy wrist_camera.py right --no-display --duration 5 --save-dir /tmp/taccap-wrist
```

无窗口模式加 `--save-dir` 约每秒存一张 PNG。SDK 对应接口是 `Camera.read()`，返回的 `frame.image` 是 NumPy 图像；独立查看器默认 BGR。`--compare` 的内参来源会打印在终端：设备标定与 SDK 参考内参并不等价，后者适合预览，不应当成本机的精确像素标定。

## 指尖视触觉：看凝胶表面和接触变化

左爪左指 `GSPS01A47A0009` 的同一帧：左半是校正图 `Rectify`，右半是相对于参考帧的差分图 `AugDifference`。原始输出均为 `(700, 400, 3)` 的 BGR 数组；这里顺时针旋转 90° 后缩放并排。差分图不是压力图。

![左指尖的同帧校正图与接触差分图](assets/follower-sensors/left-finger-rectify-difference.jpg)

```bash
tpy tactile_sensor.py --list
tpy tactile_sensor.py left --outputs rectify,difference       # 左爪的两根手指
tpy tactile_sensor.py right --finger left --outputs rectify,difference
tpy tactile_sensor.py GSPS01A47A0009 --outputs rectify,depth,flow,force_resultant
```

`tactile_sensor.py` 是显示指尖图像的示例程序，不是全天采集必须运行的服务。窗口中按 `s` 保存当前拼图，`q` 退出。无桌面时可加 `--no-display --duration 5` 查看帧率；这个脚本在无窗口模式下**不会**自动保存 PNG，保留图像可用上面的 `.rrd` 录制。

这里读的是 `xensesdk.Sensor`，不是 `xense.taccap.Camera`。用 `sensor.selectSensorInfo(...)` 按传入的 `Sensor.OutputType` 顺序取回结果：

- **不需要推理**：`Raw` 是指尖内部相机拍到的凝胶原图（不是腕部画面）；`Rectify` 是当前帧经过几何校正后的图；`AugDifference` 是增强差分图，显示当前凝胶相对无接触参考的变化，不是相邻两帧之差，也不是自动微分（autodiff）。示例的 `--outputs difference` 对应 `Sensor.OutputType.AugDifference`，与 SDK 中另一个枚举 `Sensor.OutputType.Difference` 不同。可直接用 `sensor.selectSensorInfo(Sensor.OutputType.AugDifference)` 取图，不需要自己做减法。`Raw` 也可由 Python API 读取，但不是此查看器的 `--outputs` 选项。
- **需要推理**：`Depth` 是凝胶压入深度（mm），不是腕相机到物体的距离；`flow` 显示标记点从参考位置到当前位置的像素位移；`Force` 是分布在标记网格上的三分量力场；`ForceResultant` 是指尖估计的六分量合力/力矩 `(Fx, Fy, Fz, Mx, My, Mz)`。这些不是电机反馈的 `actual_torque`。

**怎么选对手指：** `left` / `right` 选整只夹爪，`--finger` 选那只爪上的手指。当前左爪的左/右指分别为 `GSPS01A47A0009` / `GSPS01A47A0010`；右爪分别为 `GSPS01A47A0011` / `GSPS01A47A0012`，右腕为 `XCA46A0006s`。换线后以 `--list` 的 `gripper` 和 `finger` 两列为准，不要写死 `/dev/videoN`。

### 全天运行时，差分图和哪一帧比？

无接触参考帧是**每根指尖自己的凝胶在没有受压时的图像**。里面本来就有标记点、底色和照明，不是一张空白图。采参考的时机是采集程序调用 `Sensor.create(...)` 打开这根指尖传感器时，而不是夹爪通电或显示窗口时。

例如：早上 8 点给夹爪通电，9 点在空载时启动采集程序。只要程序始终保持传感器打开、没有重取参考，下午的 `AugDifference` 仍与 **9 点的参考**比较。反复抓放不需要每次重取；即使抓住物体不动，只要凝胶仍相对参考发生形变，差异就可能持续可见。

如果程序重启并重新打开传感器，就会重新采参考，即使夹爪从未断电。若当时正夹着物体，受压的样子就成了基准。此时松开物体，让指尖既不碰物体也不互相接触，等凝胶恢复自然形状后重取：

- **自己的采集程序（无需窗口）**：对要重取参考的指尖调用 `sensor.calibrateSensor()`。
- **`tactile_sensor.py` 示例窗口**：按 `c`，脚本会对本窗口已打开的每根指尖调用同一方法。

## IMU 和电机：终端实时读取，不驱动夹爪

下面整段可直接粘贴到已定义 `tpy` 的终端。把第一行的 `left` 改为 `right` 即可换侧。它让固件同时以 50 Hz 推送 IMU 和电机反馈，每半秒显示各自最新的一帧，5 秒后关流；不会调用 `motor.enable()` 或发送运动目标。

```bash
tpy - left <<'PY'
import sys, time
from collections import deque
import xense.taccap as t

side = {"left": t.Side.Left, "right": t.Side.Right}[sys.argv[1]]
eps = [e for e in t.scan_grippers() if e.role == t.Role.Follower and e.side == side]
if len(eps) != 1:
    raise SystemExit(f"预期找到一只 {side} 从爪，实际为 {len(eps)}")

with t.FollowerGripper(mcu_device=eps[0].mcu_device) as f:
    print(f.firmware_sn, f.firmware_version)
    position_map = f.position_map()
    imu, motor = deque(maxlen=1), deque(maxlen=1)
    si, sm = f.imu.on_data(imu.append), f.motor.on_status(motor.append)
    try:
        f.start_streaming(motor_hz=50, imu_hz=50)
        for _ in range(10):
            time.sleep(0.5)
            if imu:
                i = imu[-1]
                fields = {k: getattr(i, k) for bit, k in
                          [(1, "accel_mps2"), (2, "gyro_radps"), (4, "mag_uT"),
                           (8, "temperature_c")] if i.valid_flag & bit}
                print("IMU", i.seq, i.mcu_timestamp_us, fields)
            if motor:
                m = motor[-1]
                opening = position_map.to_position(m.actual_pos) if position_map.valid else None
                print("motor", "开度", opening, "轴角(rad)", m.actual_pos,
                      "速度(rad/s)", m.actual_vel, "力矩(N·m)", m.actual_torque,
                      "温度(°C)", m.motor_temp_c, "状态位", hex(m.status))
        if not imu or not motor:
            raise SystemExit("没有收到两路数据，请检查设备、固件和串口占用")
    finally:
        f.stop_streaming()
        f.imu.off(si)
        f.motor.off(sm)
PY
```

- **IMU**：加速度是 `m/s²`，角速度是 `rad/s`，磁场是 `µT`。`valid_flag` 表明该帧哪些分量有效。`mcu_timestamp_us` 为设备采样时间，`host_time` 为主机单调时钟到达时间。两只从爪固件均为 1.3.1；不要把请求 1125 Hz 当成无丢样保证。
- **电机**：`actual_pos` 是有符号轴角，左右爪张开时符号可以相反；换算后的开度才是两侧通用的 `0 = 闭合、1 = 全开`。`actual_torque` 是电机轴反馈，不是抓取预算。只读一次可用 `f.motor.read_status()`；若已有运动控制器运行，直接读它的 `snapshot().observation`，不要另开这个串口示例。这里不调用 `motor_version()`，因为在 RS00 上读版本可能触发电机停止。

## 其他可读信息

- **设备身份与标定**：`f.firmware_sn`、`f.firmware_version`、`f.motor.get_model()`、`f.get_gripper_config()`；腕相机内参用 `f.calibration.resolve_fisheye()`，检查结果的 `is_reference`。
- **故障与通信**：`f.motor.fault_report()` 读当前/锁存故障，`f.diagnostics.uart_stats()` 读串口计数。`f.sensor_errors.on_report(callback)` 订阅传感器异常和恢复事件，`error_code == 0` 表示恢复。
- **实体按键**：`f.key.on_event(callback)` 接收 `key_id`、`key_state`，不必开启 IMU 或电机流。按键和传感器错误订阅都返回订阅 ID，用对应组件的 `off(id)` 取消。

## 本机核验（2026-12-04）

已采到本文两张实拍图。左右从爪分别请求 50 Hz、持续约 2 秒，**每只均收到 100 帧 IMU 和 100 帧电机反馈**，末帧 IMU 的 `valid_flag` 都是 `0x0f`。另在左爪验证了腕图、双指校正图和电机状态的无窗口 Rerun 录制：2 秒生成 3,198,266 字节的 `.rrd`，腕图报告 30 fps、零丢帧。未使能电机。

左爪指尖采样时 SDK 报告 `rgb_bias exceeds threshold; check exposure / white-balance / calibration`。图像可读，但这次验证不代表色彩标定、深度或力值精度已验收；本次未验证推理输出。

源码：[腕相机查看器](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/python/examples/wrist_camera.py) · [视触觉查看器](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/python/examples/tactile_sensor.py) · [Rerun 查看器](https://github.com/XenseRobotics-AI/taccap-gripper/blob/8497d9a72b2a5302dfbaa409acb48132718faeab/python/examples/rerun_viewer.py) · [本机 USB 与固件记录](detach-on-orin.md)
