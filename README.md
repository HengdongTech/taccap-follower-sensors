# TacCap 从夹爪 ROS 2 传感器发布包

文档总目录：[docs/README.md](docs/README.md)（遥操作、USB 修复、传感器、控制、卸爪说明一览）。

- [Gento-Skye 遥操作：启动、手柄、排查与回滚](docs/gento-skye-teleop.md)
- [USB 带宽修复：接线、授权、启动顺序与 44 路 30 Hz 验收](docs/usb-bandwidth-fix.md)

Gento-Skye 用 `skye_teleop.launch.py` 对接原有手柄话题；使用 Apex 的 DDS 环境，不使用本页的本机 Fast DDS 配置。

`taccap_follower_sensors` 是 ROS 2 Humble 的 **C++17 / `ament_cmake` / `rclcpp`** 包，默认只读传感器。`control:=true` 还会提供左右独立的夹爪命令服务；仅启动不会使能电机，两模式都不写 MCU Flash。每侧一个节点 `/taccap/{left,right}/follower_sensors`；同一进程内 `/taccap/sensor_driver` 持有启动参数。启动时只扫描一次 MCU，按固件角色和侧别选从爪，再按物理 USB Hub 匹配腕相机、两根指尖。

MCU、IMU、电机、腕相机直接使用 TacCap C++ SDK。GSPS 的 `Rectify`、`AugDifference` 和力推理已不在该 SDK 的 C++ 接口中；每根指尖有独立的 C++ 进程和节点 `/taccap/{side}/tactile_{finger}_sensor`，各自嵌入 **CPython 3.10** 调用 `xensesdk.Sensor`，不争用同一把 Python GIL。各指尖按序打开，由自己的 `rclcpp` 节点直接发布图像，没有 Python ROS 发布器或 3.12 子进程。关掉 `tactile` 时不初始化解释器。

## 构建和启动

在系统 Bash 中执行（不激活 micromamba 3.12）。默认使用 `~/Projects/taccap-gripper` 作为 C++ SDK 源码目录，随本包一起编译。更换路径时传 CMake 参数 `-DTACCAP_SOURCE_DIR=/path/to/taccap-gripper`，并在启动时相应设置 `examples_dir`。

```bash
source /opt/ros/humble/setup.bash
cd ~/taccap_ws
colcon build --packages-select taccap_follower_sensors \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
source "$(ros2 pkg prefix --share taccap_follower_sensors)/config/local-env.bash"
# 本机左爪 1-1、右爪 5-3，全量采集；双腕原始 USB 节点均需可读写
ros2 launch taccap_follower_sensors followers.launch.py \
  right_wrist_uvc_bytes:=1600 image_hz:=60 fast_rect_width:=200 inference:=true
```

串口和相机不能同时借给两个程序；先退出独立 SDK 查看器和 `taccap_image_rate`，全量测速前也先停 `taccap-skye-teleop`。**启动时保持指尖无接触**：每根 GSPS 打开时建立各自的差分参考，后续订阅或退出 ROS 图像查看器不会重新打开设备，不需要每抓一次都重取参考。

```bash
# 只发左爪 IMU、电机状态与事件，不开任何相机
ros2 launch taccap_follower_sensors followers.launch.py side:=left wrist:=false tactile:=false
# 同时发深度、标记位移图、力场和合力；比默认图像模式更耗资源
ros2 launch taccap_follower_sensors followers.launch.py side:=left inference:=true
```

参数：`side:=left|right|both`（默认 `both`），`mcu_hz:=50`（1–100），`image_hz:=40`（1–60；指尖请求 40 Hz，为 30 Hz 留余量；腕图最多 30 fps），`wrist:=true`、`tactile:=true`、`right_wrist_with_tactile:=true`、`inference:=false`。`python_site` 指向 `xensesdk` 的 cp310 安装目录，本机为 `~/.venvs/taccap-ros310/lib/python3.10/site-packages`。如需完全不链接 Python 的原生 MCU/腕图二进制，构建时加 `-DTACCAP_WITH_TACTILE=OFF` 并以 `tactile:=false` 启动。

**夹爪控制**：把 `control:=true` 加到同一条启动命令上；不要另开一个驱动。选中侧的 `/taccap/{side}/control/command` 接收 `taccap_follower_sensors/srv/GripperCommand`。例如 `ros2 service call /taccap/left/control/command taccap_follower_sensors/srv/GripperCommand '{command: status}'` 只查询左爪。位置模式为 `enable_position` → `position`（`opening` 为归一化开度）→ `stop`；限力模式为 `enable_grasp` → `grasp`（还需电机力矩预算 `grasp_torque_nm`）→ `stop`。`hold` 保持当前位置，`release` 张到全开；请根据实测开度而非请求回执判断是否已到位。完整左右爪命令示例：[项目控制速查](docs/follower-sdk-control.md)。

**双腕同配置，不换插孔。** 右爪在同一 USB 2 Hub 上时，原 SDK/V4L2 路径给右腕预留 3060 B/微帧，两指各要 944 B/微帧，第三路被拒绝（历史 `5-2`、换孔后的 `5-3` 均复现）。设置 `right_wrist_uvc_bytes:=1600`，左右腕默认都改用 libuvc，各自请求 1600 B/微帧，发布自己的 `640×480 bgr8` 图像。四指仍用厂商 SDK。`left_wrist_follows_right:=false` 可恢复左腕走 SDK/V4L2、仅右腕走 libuvc 的组合；`right_wrist_uvc_bytes:=0`（默认）则双腕都使用 SDK/V4L2。

```bash
# 与上面一样 source ROS、工作区及 config/local-env.bash 后：
ros2 run taccap_follower_sensors test_both_30hz --right-wrist-uvc-bytes 1600
# 或持续发布（不要与验收命令同时运行）：
ros2 launch taccap_follower_sensors followers.launch.py \
  right_wrist_uvc_bytes:=1600 image_hz:=60 fast_rect_width:=200 inference:=true
```

本机已构建此后端。其他机器可安装发行版 `libuvc-dev`、`libusb-1.0-0-dev`、`libjpeg-dev` 后重新构建；本机使用工作区内发行版静态库，CMake 参数为 `-DTACCAP_UVC_ROOT=$HOME/taccap_ws/build/right-port-deps/sysroot/usr`。双腕跟随模式需允许采集用户读写两台 XC 的原始 USB 字符设备，不需要 root 启动 ROS。[按端口和序列号临时授权](docs/usb-bandwidth-fix.md)；重插/重启后设备号和 ACL 可能改变。

若仅需子集，也可显式选择以下配置：

```bash
# 双爪 IMU、电机、四指和左腕；明确不含右腕，不算全量验收
ros2 launch taccap_follower_sensors followers.launch.py right_wrist_with_tactile:=false
# 两腕、双爪 IMU 和电机；不含指尖
ros2 launch taccap_follower_sensors followers.launch.py tactile:=false
```

本机每只夹爪只有一条 USB 上行线，腕、两指和 MCU 都在爪内 Hub 后面。请保持整爪连接；不需要拆爪，也不要把 24 V 供电线当成第二条数据线。普通外置 Hub 不会拆分爪内的 USB 带宽预留。

## 节点、话题与订阅

例如 `/taccap/left/tactile_right/image_difference` 是**左爪、右指**的厂商 `AugDifference`，不是压力图。两侧话题路径对称；下面的名字都相对于 `/taccap/{side}/`。

- `wrist/image_raw`：`sensor_msgs/msg/Image`，腕部鱼眼 BGR 原图。
- `tactile_{left,right}/image_raw`、`image_rect`、`image_difference`：`sensor_msgs/msg/Image`，指尖 `Raw`、`Rectify`、`AugDifference`，原生方向 `bgr8`，不做示例查看器的横屏旋转。
- `imu/data_raw`、`imu/mag`、`imu/temperature`：`Imu`、`MagneticField`、`Temperature`。加速度 `m/s²`，角速度 `rad/s`，磁场从 SDK 的 `µT` 换算为 ROS 的 `T`，不虚构姿态。
- `motor/joint_state`、`motor/opening`：`JointState` 给出**有符号电机轴**的 rad、rad/s、N·m；`Float64` 是归一化的实测开度（0 闭合、1 全开）。这不是 URDF 手指铰链的角度。
- `motor/temperature`、`motor/status`、`info`：电机温度、状态诊断、设备身份。`info` 使用 transient-local，后来订阅也能取到。
- `key`、`sensor_error`：`diagnostic_msgs/msg/DiagnosticArray`，Reliable 事件。按键报告 `key_id/key_state`，传感器错误报告 `sensor_id/error_code/error_count` 和 MCU 时间；不自动清故障。
- `inference:=true` 时，每指另有 `depth`（`32FC1`，m）、`flow`（标记位移可视化 BGR 图）、`force_field`（`32FC3`）、`wrench`（`geometry_msgs/msg/WrenchStamped`）。它们来自凝胶图像推理，不是电机电流反馈。`wrench` 原样保留厂商 `Fx,Fy,Fz,Mx,My,Mz` 的轴和数值；本机未独立标定其力矩单位/量程，不应仅凭 ROS 类型当作经标定的 N·m。

在第二个终端同样 source ROS、工作区和 `config/local-env.bash`，运行：

```bash
ros2 node list
ros2 node info /taccap/left/follower_sensors
ros2 topic list -t
ros2 topic echo --once --qos-reliability best_effort /taccap/right/imu/data_raw
ros2 run taccap_follower_sensors check_topics --omit-right-wrist
rqt_graph
```

`check_topics` 是独立订阅端，不打开任何硬件。它检查两侧每个默认连续话题真的收到数据，并校验图像长度、时间戳、轴状态和开度；单侧用 `--side left`，未开相机可用 `--no-wrist --no-tactile`，推理模式加 `--inference`。按键与故障是事件，健康且无人按键时没有消息是正常的。图像使用 **Best Effort**；RViz 的 Image 显示项需选同样的 Reliability。

无桌面也可以导出实际 DDS 图，不用猜测节点连接：

```bash
ros2 run taccap_follower_sensors export_graph > /tmp/taccap.dot
dot -Tsvg /tmp/taccap.dot -o /tmp/taccap.svg
```

[本机采集的 DDS 图（SVG）](follower-graph.svg) · [Graphviz 源文件](follower-graph.dot)。这份图来自双爪、四指、左腕、关闭推理的实机配置，订阅端为 `taccap_delivery_check`；图中没有右腕不是漏画。

`JointState`、IMU、腕图用 SDK 主机单调时间映射到 ROS 时钟；同一根指尖同一次采集的各输出共享一个时间戳，用 SDK `TimeStamp` 的采集延迟修正读取时刻，重复的指尖帧不重发。这不是 IMU、两腕和四指的硬件同步。标准消息不包含虚构的 TF 或相机标定。

## 30 Hz 验收：测收端，不以配置值代替测量

### 一条命令测左右两只从爪

**原端口 `1-1`（左）+ `5-2`（右）实机通过，2026-12-04：[44 路完整收端记录（TSV）](measurements/port5-2-uvc1600-44-60s.tsv)。** 同一固定 60 秒窗口：两腕各 1800 帧（30.000 Hz），四指含力推理的 28 路为 30.667–31.117 Hz，双侧 IMU/电机 14 路均为 50.000 Hz。这份记录为左腕 SDK/V4L2、右腕 libuvc，在当前版本使用 `--right-wrist-uvc-bytes 1600 --left-wrist-sdk` 复现。带 Header 的话题未发现重复/倒序时间戳；只证明本次窗口平均率，不代表全天或逐帧截止期。退出后六台相机及两个串口均已释放，右腕重新绑定 `uvcvideo`。

先退出其他夹爪驱动和 SDK 查看器；指尖保持无接触。下面的测试会自行启动左右从爪、打开 GPU 推理、在另一进程同时收数，结束后释放设备。不需要另开发布终端。

```bash
source /opt/ros/humble/setup.bash
source ~/taccap_ws/install/setup.bash
ros2 run taccap_follower_sensors test_both_30hz --right-wrist-uvc-bytes 1600  # 本机 5-2：全部 44 路
ros2 run taccap_follower_sensors test_both_30hz                    # 对照：全部 44 路、右腕使用 SDK/V4L2
ros2 run taccap_follower_sensors test_both_30hz --omit-right-wrist # 两爪都开，仅不含右腕：43 路
ros2 run taccap_follower_sensors test_both_30hz --wrists-only      # 两腕、双侧遥测，不开指尖：16 路
```

以上命令**分别运行**。默认固定 60 秒，每个连续话题都必须达到 30.000 Hz；不会因设备缺失自动切换到子集。启用指尖时，默认使用原生 `Raw` 640×480，SDK `fast` 推理、校正/差分/深度/光流图 200×350，力场仍为 20×35×3，合力/力矩仍为六分量。这个模式使用相同话题，但**派生图空间分辨率降低**；未验证接触力精度与原分辨率等价。`--fast-rect-width 0` 可测 SDK 默认分辨率。两侧各 7 路遥测、每根指尖 7 路输出。事件和静态信息不计频。

**原 SDK/V4L2 对照，2026-12-04：[43 路逐话题计数和 Hz（TSV）](measurements/both-fast200-60s.tsv)。** `--omit-right-wrist` 下 43/43 路在同一 60 秒窗口通过：左右 IMU/电机 50.000 Hz，左腕 1800 帧（30.000 Hz），四指共 28 个含推理的输出 31.867–32.317 Hz；各带 Header 的话题重复/倒序计数均为 0。SDK 2.1.2 下还逐字节比对相邻的指尖 `Raw`，不把 SDK 重新返回的同一帧当新样本。在原 SDK/V4L2 路径上加回右腕，开 `GSPS01A47A0012` 时右侧 USB 控制器拒绝第三路；不要与 `right_wrist_uvc_bytes:=1600` 的全量结果混淆。

只启动发布、不自动退出，可使用 `ros2 launch taccap_follower_sensors followers.launch.py side:=both inference:=true fast_rect_width:=200 image_hz:=60`。若主动不需要右腕，再加 `right_wrist_with_tactile:=false`。独立订阅端和发布端都应先加载 `config/local-env.bash`。

**仅针对未启用 libuvc 的接线对照：** 左整爪在 Tegra 原生根口 `1-1` 已验证能同时发一腕两指；右整爪在 `Bus 003` 和 `005` 的 Renesas 控制器上用默认 V4L2 均遇到等时带宽预留失败。若要继续对照原驱动，可保持左爪 `1-1`，把右整爪的唯一 USB 线插到另一 Tegra 根口。检查时 `1-2`、`1-4` 未占用，设备树将四个 USB 2 端口设为 `host`，但系统没有提供它们与实际机壳插孔的对应关系，也不保证两个根口合计能带六路。这不是上述 `5-2` 方案的前提。

```bash
# 已 source ROS 和工作区。无参数只读显示八个设备的位置，不打开相机。
ros2 run taccap_follower_sensors native_ports
# 有两分钟插右爪或尝试不同的主机插孔。两整爪各在不同 Tegra 根口后，
# 自动执行常规 44 路验收；未接好则超时退出，不把拓扑正确当成 30 Hz 通过。
ros2 run taccap_follower_sensors native_ports --wait 120
```

若机壳没有引出第二个原生根口，先查实际载板接口图；只有确认配有兼容的 USB HOST 排针时，才购买匹配针脚的引出线。USB-C 主机口若需转 USB-A，用支持数据的转接头即可，不会提升 USB 2 速度。若无第二个可用原生根口或同机双根口仍失败，另一种保留单线的办法是借第二台主机，先用右整爪验证三路，再用有线网络合并两侧 ROS 话题；不要把普通分线器或任意 PCIe USB 卡当作已验证解法。

右侧绕过 ROS 用 V4L2 测过 **32 组相机模式 × 6 种打开顺序 = 192 次**，没有一次能同时启动三路，测试后恢复了原模式。右腕 2 档 MJPG、每根指尖 4 档（两种尺寸 × MJPG/YUYV），均请求至少 30 fps。另在两腕同时开而四指关闭时测了 60 秒：左腕 1800 帧、右腕 1799 帧（29.983 Hz），双侧遥测 50 Hz，所以即便换线也仍需按全部 44 路重新实测。不会四舍五入、插帧或重发旧帧来宣称达标。

### 默认分辨率对照（400×700，以下不是 fast 200×350 的结果）

本机实测（Orin、Humble、FW 1.3.1、同机 Fast DDS、固定 10 秒并发订阅；不是全天运行保证）：

- **两腕 + 四指 + 双侧遥测：启动失败。** 右侧第三路相机 `VIDIOC_STREAMON: No space left on device`，这里的 `space` 指 USB 带宽预留，不是磁盘空间。ROS 不会把缺失流算成通过。
- **四指 + 左腕 + 双侧遥测，关闭力推理：27/27 连续话题通过。** 双侧共 14 路遥测均为 50.0 Hz；左腕 30.0 Hz；四指各自的 `Raw/Rectify/AugDifference` 为 33.8、33.8、33.8、33.5 Hz（左爪左指、左爪右指、右爪左指、右爪右指）。带 Header 的话题未发现重复/倒序时间戳。
- **同上，开启四指 CPU 推理：不通过。** 左腕仍为 30.0 Hz、双侧遥测 50.0 Hz；四根指尖分别为 7.1、3.4、2.7、3.5 Hz。每根指尖七个输出同帧产生，因此这时原图及差分图也随推理变慢。
- **同上，启用 Jetson CUDA 后端：仍不通过。** 四个节点均报告 `SDK infer_engine_using_gpu=True`；四指七项输出范围为 13.5–14.5 Hz，左腕 29.9 Hz，双侧遥测 49.9–50.0 Hz。单指跳过 ROS、只运行厂商接口的对照测试也未达 30 Hz（完整选择输出并绘图约 16.9 Hz，不绘图约 20.9 Hz）。在这套设置上，只提速 DDS 不足以让全部推理结果达到 30 Hz。
- **只开双腕 + 双侧遥测：严格测试不通过。** 左腕 300 帧/10 秒，右腕 299 帧/10 秒，即 30.0 / 29.9 Hz，双侧遥测 50.0 Hz。腕相机标称上限只有 30 fps；多设几 Hz 不会产生更多真实帧。

对通过的 **27 路配置另做 60 秒复测**：27/27 通过。双侧遥测为 50.100–50.117 Hz，左腕实收 1803 帧（30.050 Hz），四指的 12 个图像话题为 33.933–34.167 Hz。该结果不含右腕和推理，也不是每个 33.3 ms 周期都无抖动的承诺。另测 SDK `infer_mode='fast'`：单指、GPU、无 ROS、保留全部输出及绘图，7 秒内约 18.9 Hz，仍未达 30 Hz；驱动没有因此替换力模型或减少输出。

```bash
# 验证快速开始里实际打开的 27 个连续话题，任一路 <30 即失败
ros2 run taccap_follower_sensors check_rates --ros-args -p right_wrist_with_tactile:=false
# 换好 USB 接线之后：另开终端启动全部相机及推理，然后在订阅端验收全部 44 个连续话题
# ros2 launch taccap_follower_sensors followers.launch.py inference:=true
ros2 run taccap_follower_sensors check_rates --ros-args -p inference:=true -p seconds:=60 -p min_hz:=30.0
```

`check_rates` 是独立 C++ 进程，按固定墙钟时间窗内收到的样本数计频，带 Header 的话题去除重复/倒序时间戳。任一路低于阈值或没有数据就返回非零；不因腕图标称 30 fps 而降低门槛。按键、故障事件和静态信息不参与连续频率统计。`side`、`wrist`、`tactile`、`right_wrist_with_tactile`、`inference` 应与发布器相同；**全量验收不要剔除右腕**。若要验收深度/力/位移图，发布器和验收器均加 `inference:=true`（验收器参数前加 `-p`）。这是窗口平均实收率测试，不是逐帧截止期保证。

多路未压缩图像在同一台 Orin 上同时订阅时，可在**启动端与订阅端两个终端**都使用以下进程级配置（不改 `/etc`）。它为 Fast DDS 的共享内存传输分配 128 MiB 段。跨机订阅不走同机共享内存，需单独测速。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share taccap_follower_sensors)/config/fastdds-local.xml"
export OPENCV_FOR_THREADS_NUM=1 OPENBLAS_NUM_THREADS=1
```

## 在另一台 Humble Orin 复现指尖环境

在有系统 ROS 2、Python 3.10 开发头文件、OpenCV、spdlog 和 pybind11 开发包的机器上，只需给 **GSPS** 装厂商 wheel。下面是本机使用的版本（不覆盖系统 Python）。C++ 驱动不导入 `xense.taccap` Python 包；已有的 3.12 SDK 环境可以继续用于独立示例。

```bash
uv venv --python /usr/bin/python3 --system-site-packages ~/.venvs/taccap-ros310
uv pip install --python ~/.venvs/taccap-ros310/bin/python \
  'xensesdk==2.1.2' 'numpy==1.26.4' 'opencv-python==4.10.0.84'
# 可选的 Python 推理运行时；硬件 TensorRT/CUDA 后端与机器镜像有关
uv pip install --python ~/.venvs/taccap-ros310/bin/python 'onnxruntime==1.20.1'
```

本机另外安装了与 JetPack 6 / CUDA 12.6 / cuDNN 9 相配的 GPU wheel，放在独立目录，不覆盖 CPU wheel 和系统库：

```bash
P="$HOME/.venvs/taccap-ros310"
/usr/bin/python3 -m pip install --no-deps --target "$P/opt/ort-cu126" \
  --index-url https://pypi.jetson-ai-lab.io/jp6/cu126 onnxruntime-gpu==1.23.0
```

使用 `inference:=true` 且未覆盖 `python_site` 时，驱动会优先使用上述目录；日志里的 `SDK infer_engine_using_gpu=True` 是厂商报告的运行状态。要对照 CPU，显式传 `python_site:=$HOME/.venvs/taccap-ros310/lib/python3.10/site-packages`。`python_site` 也支持以 `:` 分隔的多个目录（左端优先）。
