# Gento Skye v1 + 千觉双爪：七路图像与双 TCP 联合采集

2026-12-13 在 Jetson AGX Orin（ROS 2 Humble，域 10）实测：头部右眼、双腕鱼眼、四指触觉校正图、双爪开度、真机关节反馈和左右 TCP 已录入同一个 MCAP。**所有数据源均可采集，但尚未达到逐帧同步的 30 Hz。** 以右腕为基准，1,073 帧中有 1,016 帧能在 ±20 ms 内匹配全部所需数据，覆盖率 94.69%。

## 1. 本次录制和预览

- 本机目录：`/home/nvidia/xense_bags/skye_20261213_2221_full/`
- 录制时间：2026-12-13 22:21:51 至 22:22:30（北京时间）。bag 时长 39.129 秒，3.6 GiB，14 个话题，共 73,296 条消息。
- 所有必需数据流共同覆盖 **35.748 秒**。各话题被发现的时间不同，右眼也需从首个可解码关键帧开始，因此共同窗口短于文件时长。
- 这是一次只读采集测试，未发送运动指令。记录的是机器人状态，不包含策略动作标签。

本机预览图 `~/xense_bags/skye_20261213_2221_full_seven.jpg` 从同一个 bag 提取。上方为头部右眼，中间为左爪，下方为右爪。每只爪从左到右依次是腕图、左指、右指。这组预览与目标时刻的最大偏差为 7.53 ms，不代表整段录制的最大偏差。

本文记录这台 Orin 的实测配置。预览图、bag、`~/Projects/xense-grippers/collection/` 下的采集工具和 `~/xense_bags/verify_skye_capture.py` 均在本机，不随本文发布。

## 2. 重启后如何复测

### 检查服务和设备

```bash
source /opt/ros/humble/setup.bash
source /opt/kernelmind/apex/install/setup.bash
source ~/taccap_ws/install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=0
cd ~/Projects/xense-grippers/collection

systemctl is-active apex-camera.service apex-robot.service
systemctl --user is-active taccap-skye-teleop.service
ls -l /dev/xense/{left,right}/
df -h "$HOME"
```

本次成功配置中，`apex-camera` 提供头部图像，`apex-robot` 提供机械臂真机关节反馈。Apex 的 `apex-teleop` 没有启动。另一个名称相近的用户服务 `taccap-skye-teleop` 以 MCU 模式运行，负责双爪串口和开度，不占用六台 USB 相机。

如果 Camera 或 Robot 未启动，先确认设备供电、连接和机械臂周围安全，再按需启动对应服务。下面的命令不会设置开机自启。**Robot 是本体控制服务，不是单纯的录包进程。**

```bash
sudo systemctl start apex-camera.service
sudo systemctl start apex-robot.service
```

本次重启后，现场先在 `~/cam_geac` 完成相机初始化，再启动 Camera 服务，头部双目才恢复出帧。尚未单独验证哪一步是必要条件。不要在 Camera 服务运行时再启动第二套 CSI 采集程序。

左右爪各应有 `wrist`、`finger-left`、`finger-right`、`mcu`，不要依赖会变化的 `/dev/videoN` 编号。缺设备时参见[固定 USB 设备说明](fixed-usb-devices.md)。

### 确认数据在更新

以下命令各等待一条真实消息。若超时，先排查对应数据源；仅在 `ros2 topic list` 里看到话题不代表有发布者。

```bash
timeout 8 ros2 topic echo --once --no-arr --qos-reliability best_effort \
  /camera/right_eye/image_h264
timeout 8 ros2 topic echo --once --field header --qos-reliability best_effort \
  /tj/info/joint_feedback
for side in left right; do
  timeout 8 ros2 topic echo --once --qos-reliability best_effort \
    "/taccap/$side/motor/opening"
done
```

真机关节应来自 `marvin_robot_node`。不要用 RViz 的 `/joint_states` 或夹爪的 `motor/joint_state` 代替。双腕、四指图像和 `/xense/{left,right}/tcp` 由录制脚本临时发布，录制前后看不到这些话题是正常的。

### 录制 40 秒

首次编译或修改 C++ 后，按本机 `~/Projects/xense-grippers/collection/README.md` 构建 `~/.cache/xense_capture/camera_only`。本机已完成构建。保持指尖无接触，退出其他可能占用腕部或指尖相机的程序。

```bash
cd ~/Projects/xense-grippers/collection
out="$HOME/xense_bags/skye_$(date +%Y%m%d_%H%M%S)"
ROS_LOCALHOST_ONLY=0 TCP_CONVENTION=mirrored-v1 bash record.bash "$out" 40
```

`record.bash` 使用 Fast DDS 共享内存，四指先启动，双腕随后按每腕 1600 B/微帧打开。它等待右腕首帧后才启动录包计时。40 秒包含 DDS 发现时间，不包含前面的设备初始化和最后的回读。按本次实测，建议每分钟预留约 6 GiB。

## 3. 录到了什么

下列频率取自共同窗口，用每路的 `(样本数 − 1) / (末帧时间 − 首帧时间)` 计算，不是配置值。`{left,right}` 中前者对应左爪，后者对应右爪。

- **头部右眼** `/camera/right_eye/image_h264`：29.642 Hz，`foxglove_msgs/msg/CompressedVideo`，1280×720 H.264。共 1,137 条消息，首个 IDR 关键帧前的 6 条不能独立解码；从该关键帧起成功解码 1,131 帧。不含头部左眼或双目拼接画面。
- **腕部鱼眼** `/taccap/{left,right}/wrist/image_raw`：左 30.002 Hz，右 30.008 Hz，640×480 `bgr8`。
- **触觉校正图** `/taccap/{left,right}/tactile_{left,right}/image_rect`：左爪左指 55.755 Hz、右指 57.338 Hz；右爪左指 55.846 Hz、右指 56.270 Hz。200×350 `bgr8` 原生竖图，未旋转。此轮未录深度或力推理结果，详见[四指话题说明](tactile-28-topics.md)。
- **实测开度** `/taccap/{left,right}/motor/opening`：左 50.004 Hz，右 50.005 Hz，`std_msgs/msg/Float64`，0 表示闭合、1 表示张开。另存两路 `motor/joint_state` 作为电机遥测。
- **真机关节** `/tj/info/joint_feedback`：473.211 Hz，`marvin_msgs/msg/Jointfeedback`。
- **千觉指尖 TCP** `/xense/{left,right}/tcp`：两侧均为 465.966 Hz，`geometry_msgs/msg/PoseStamped`。这是根据关节反馈计算的位姿，不是外部追踪器测量值。

## 4. 双 TCP 怎么计算和验证

`collection/tcp.py` 按腰 3、头 2、左臂 7、右臂 7 的顺序读取 19 个关节量，用 Skye v1 MJCF 和 Pinocchio 求出 `left_tool`、`right_tool` 在 `base_link` 下的位姿，再做刚体变换：

```text
base_T_tcp = base_T_tool(q) @ tool_T_tcp
```

偏移 `(0.1783, 0, −0.0349)` m 在**工具局部坐标系**中定义，不能直接加到基座坐标上。参考点为闭合指尖 TCP，不是随接触变化的抓取点。`mirrored-v1` 对左手局部坐标绕 X 轴旋转 180°。约定保存在 bag 目录的 `tcp_frame_convention.txt`，应与训练数据一致。详见[UMI 重定向](umi-retarget.md)和[客户端说明](skye-umi-client.md)。

两侧 TCP 继承同一条关节反馈的时间戳，位置单位为米，四元数顺序为 `xyzw`。本次共同窗口内有 **16,658 组关节与双 TCP 时间戳完全相同**。离线逐组重算，最大位置差为 0 m，旋转矩阵差的范数最大约为 `1.07e-14`。这说明录制与离线计算一致，不能替代实物标定。

中间样本的 TCP 位置（`base_link`，单位 m）：左 `(0.77976, 0.21825, 1.02888)`，右 `(0.79632, −0.23804, 1.06123)`。这些是该时刻的状态，不是固定偏移或控制目标。

## 5. 回读、对时和验收

在已加载上述 ROS 环境的终端中执行。以下命令不回放 ROS 消息。复查新数据时把 `bag` 改为新目录。

```bash
bag="$HOME/xense_bags/skye_20261213_2221_full"
ros2 bag info "$bag"
/usr/bin/python3 ~/Projects/xense-grippers/collection/check_bag.py "$bag"
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 ~/xense_bags/verify_skye_capture.py "$bag"
```

`check_bag.py` 是录制结束时的基础检查。它对双腕和四指做六路对时，只检查右眼、关节和 TCP 是否有消息。`verify_skye_capture.py` 是本机的完整核验脚本，需要 FFmpeg；它解码右眼、核对七路图像与状态时间戳、重算双 TCP，并在 bag 目录旁写出 `<bag>_seven.jpg`。不要把基础检查的六路结果当成七路结果。

以右腕为基准，对每个其他数据流取时间最近的样本，允许复用。右眼用 `timestamp`，USB 图像、关节和 TCP 用 `header.stamp`；开度没有 Header，用 bag 接收时间近似。这是软件时间匹配，不是硬件同步。

- **双腕 + 四指**：1,072 / 1,073 帧在 ±20 ms 内匹配，覆盖率 99.91%。
- **加入右眼后**：1,016 / 1,073 帧匹配。再加入左右开度、真机关节和双 TCP，结果仍为 1,016 / 1,073。两路额外的夹爪电机遥测不参与这项检查。
- **主要限制**：右眼相邻帧最大间隔 109.843 ms。全部必需流相对右腕的最差时间偏差，P95 为 20.154 ms，最大 49.656 ms。若严格要求 ±20 ms，应标记或剔除 57 个超窗样本，不应把它们当作同步帧。

四指 SDK 在初始化时均提示 `rgb_bias exceeds threshold`。正式采集训练数据前，应检查曝光、白平衡与标定。转换为 LeRobot 时还需检查触觉图方向和 BGR/RGB 通道；双手状态可按左右各 `[xyz, 旋转矩阵前两列按列展开, opening]` 组成 20 维向量。
