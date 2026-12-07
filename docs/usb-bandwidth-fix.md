# 不换 USB 插孔：两腕、四指和双爪遥测同时达到 30 Hz

Jetson Orin / ROS 2 Humble：每只爪只用一根 USB 数据线。最初仅将右腕切换到 libuvc、把 USB 等时带宽预留从 `3060` 降到 `1600` 字节/微帧，就解决了第三路相机无法开流的问题。**当前配置让左腕跟随右腕：指定 `right_wrist_uvc_bytes:=1600`，两台腕相机各用同一档位，分别发布自己的图像。** 不需要换线、刷固件或关闭力推理。

**本机当前接线（2026-12-05 起）：左爪 `1-1`，右爪 `5-3`。** 历史验收多为左 `1-1`、右 `5-2`；换孔后只要序列号仍是左腕 `XCA46A0005s`、右腕 `XCA46A0006s`，同一套 `1600` 修复即可复用。重插后必须按序列号重新授权原始 USB 节点。

**最近一次全量验收（2026-12-05 00:45，左 `1-1` + 右 `5-3`）：端到端通过，退出码 `0`。** 运行中两腕均为 `alt 8`、四指均为 `alt 6`；独立订阅端在同一 60 秒窗口内 **44/44 路 ≥ 30 Hz**：左右腕各 **1800 帧（30.000 Hz）**，四指含推理 **31.000–31.250 Hz**，双侧 IMU/电机均为 **50.000 Hz**。退出后六台相机恢复 `uvcvideo`、档位回到 `0`。

## 在这台 Jetson 上复现

**1. 加载环境。** 使用系统 Bash，退出其他占用夹爪的 ROS 驱动或 SDK 查看器，并确认 `taccap-skye-teleop` 未占用串口（日常遥操作服务默认不开相机，但全量测速前仍建议 `systemctl --user stop taccap-skye-teleop`）。启动时四根指尖保持无接触，以便 SDK 采集差分参考帧。

```bash
source /opt/ros/humble/setup.bash
source ~/taccap_ws/install/setup.bash
source "$(ros2 pkg prefix --share taccap_follower_sensors)/config/local-env.bash"
```

**2. 给双腕的原始 USB 节点授权。** `left_wrist_follows_right` 默认是 `true`：左腕继承右腕的采集后端和 USB 带宽设置，但各自读取自己的相机、发布自己的话题。两台 XC 各需读写自己的 `/dev/bus/usb/...`。**按序列号查找**，不要写死总线号：

```bash
for sn in XCA46A0005s XCA46A0006s; do
  found=
  for xc in /sys/bus/usb/devices/*; do
    [[ "$(cat "$xc/serial" 2>/dev/null)" == "$sn" ]] || continue
    found=$xc
    break
  done
  if [[ -z $found ]]; then
    printf '未找到 %s，未授权。\n' "$sn" >&2
    continue
  fi
  port=${found##*/}
  dev=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$found/busnum")" "$(cat "$found/devnum")")
  [[ -r "$dev" && -w "$dev" ]] || sudo setfacl -m "u:$(id -un):rw" "$dev"
  [[ -r "$dev" && -w "$dev" ]] && printf '%s @ %s 已授权：%s\n' "$sn" "$port" "$dev"
done
```

本机当前期望：`XCA46A0005s` 在 `1-1.3`，`XCA46A0006s` 在 `5-3.3`。也可用 `ros2 run taccap_follower_sensors native_ports` 只读核对拓扑。

**3. 跑全量验收。** 两台 XC 都显示“已授权”后，用普通用户执行下面一条命令。它自行启动发布器和独立订阅端，不要同时再开 `ros2 launch`。

```bash
ros2 run taccap_follower_sensors test_both_30hz --right-wrist-uvc-bytes 1600
rc=$?  # 紧接上一条命令，保留整体验收退出码，而不是下一条命令的状态
printf '整体验收退出码：%d\n' "$rc"
```

双腕各自请求 `1600` 字节/微帧。要复现历史**左 SDK/V4L2、右 libuvc** 配置，在验收命令末尾加 `--left-wrist-sdk`；持续发布则加 `left_wrist_follows_right:=false`。两种配置均包含左腕和右腕。

分三步读结果，不要加 `--omit-right-wrist`（那只测 43 路）：

1. `PASS: 46 topics`：消息已收到，包含 44 路连续话题和两条设备信息；此时还没有速率结论。
2. 44 路各自显示 `PASS`，且末行是 `window=60.000 s; required=30.000 Hz; PASS`：这次**收端速率通过**。
3. 整体验收退出码为 `0`：速率检查和退出流程都通过。若速率已通过但返回 `1`，检查其后的关闭日志；例如 `failed to terminate '5' seconds after receiving 'SIGINT', escalating to 'SIGTERM'`。

**对照：不传 `1600` 时，右爪三路仍会失败。** 在 `5-3` 上用默认 SDK/V4L2 开六路相机时，内核仍报 `usb 5-3.2: Not enough bandwidth for altsetting 6`；关掉右腕后 43 路可通过，说明问题仍是右爪 Hub 等时预留，不是换孔本身。

**4. 日常持续发布。** 验收结束并释放设备后，运行：

```bash
ros2 launch taccap_follower_sensors followers.launch.py \
  side:=both right_wrist_uvc_bytes:=1600 left_wrist_follows_right:=true \
  image_hz:=60 fast_rect_width:=200 inference:=true
```

`image_hz:=60` 是指尖采集目标，不是让腕相机输出 60 fps。两腕和指尖原图均保留 `640×480`；指尖校正、差分、深度和光流图使用已测试的 `200×350` 快速推理配置。双腕跟随模式下，正常退出会为两台腕相机恢复 `uvcvideo` 绑定。

本机 Fast DDS 同机 44 路 30 Hz **不等于** Apex 生产域 CycloneDDS 上再次达到相同速率。日常遥操作服务默认只开 MCU；完整相机模式见 [Gento-Skye 遥操作说明](gento-skye-teleop.md)。

## 为什么这个改动有效

原先系统能识别六台相机，但启动右爪第二根指尖 `GSPS01A47A0012` 时，内核报 `Not enough bandwidth for altsetting 6`（历史在 `5-2.2`，换孔后在 `5-3.2` 复现）。失败发生在 USB 开流阶段，早于 ROS 发布；`ENOSPC` 在这里不是磁盘空间不足。

在右爪的 USB 2.0 Hub 上，控制器按每个 125 µs 微帧的**峰值预留**分配带宽，而不是按 MJPEG 图像的平均大小分配。原 SDK/V4L2 路径让右腕即使在 `640×480 MJPG @ 30 fps` 下也选 `alt 11`（3060 字节）；两指各用 `alt 6`（944 字节）。第三路的预留被拒绝。降低 ROS 发布频率不会改变这个预留；在启动前手设指尖 30 fps 也不可靠，SDK 重开时实测会重新协商为 MJPG 60 fps。

修复分两步，缺一不可：

1. **降腕相机预留，不降帧率。** 按序列号打开腕相机，libuvc 在提交 UVC 配置时将 `dwMaxPayloadTransferSize` 限制为 `1600`。实机回读腕相机为 `alt 8`，两根指尖仍为 `alt 6`，三路均能开流。只发布 JPEG 首尾标记完整、成功解码且序号不重复的 `640×480 bgr8` 图像。
2. **先开指尖，再接管腕相机。** GSPS SDK 读取校准时会让指尖重新枚举。如果先接管腕相机，它释放的 `/dev/videoN` 编号可能被指尖占用，SDK 随后按旧编号打开就会报 `Cannot open camera …`。驱动先等四个指尖就绪，再按各自序列号打开使用 libuvc 的腕相机；双爪 MCU 不改。

## 2026-12-05 00:45：左 `1-1` + 右 `5-3`，44/44 通过，退出码 `0`

右腕换到 `5-3` 后，先按序列号给 `XCA46A0005s` / `XCA46A0006s` 授权，再运行 `test_both_30hz --right-wrist-uvc-bytes 1600`。运行中：

- `1-1.3` / `5-3.3` 腕相机均为 `alt 8`
- 四指 `1-1.2`、`1-1.4`、`5-3.2`、`5-3.4` 均为 `alt 6`

**独立订阅端，同一 60 秒窗口：** 左右腕各 **1800 帧（30.000 Hz）**；四指含推理 28 路 **31.000–31.250 Hz**；双侧 IMU 和电机 14 路均为 **50.000 Hz**。整体验收退出码 **`0`**，退出后六台相机恢复 `uvcvideo`。

## 2026-12-04 22:54 双腕跟随实测（右 `5-2`）：速率 44/44 通过，停止阶段超时

左腕 `XCA46A0005s`（`1-1.3`）和右腕 `XCA46A0006s`（`5-2.3`）均已获得 USB 读写权限。运行中两腕都回报 `probe 3060, requested 1600 bytes/microframe`；从内核读到两腕均为 `alt 8`、四指均为 `alt 6`。这轮确认了左腕实际使用和右腕相同的采集配置，而不只是启动参数相同。

**独立订阅端，同一 60 秒窗口：** 左右腕各收到 **1800 帧（30.000 Hz）**；四指含推理的 28 路为 **30.467–30.867 Hz**；IMU 和电机反馈左侧为 **49.983 Hz**、右侧为 **50.000 Hz**。[44 路逐话题计数与速率](../measurements/both-wrists-follow-1600-60s.tsv)均达到阈值。

**为什么速率显示 `PASS`，命令却返回 `1`？** 测速已完成，但发布器收到 `SIGINT` 后未在 5 秒内退出，ROS launch 随后发送 `SIGTERM`。发布器最终正常退出，验收脚本仍将这次信号升级计为失败，因此本轮不是端到端全通过。退出后已确认两腕恢复 `uvcvideo`、档位回到 `0`，六台相机和两个串口均未被占用。

## 历史实测结果（左 SDK/V4L2、右 libuvc，右爪当时在 `5-2`）

**首次验收：** 在同一个 60 秒窗口，独立订阅端收到：左右腕各 **1800 帧（30.000 Hz）**；四指原图、派生图和力推理共 28 路，**30.667–31.117 Hz**；双侧 IMU 和电机反馈共 14 路，均为 **50.000 Hz**。这是窗口平均值，不是全天稳定性或逐帧时限保证。

### 2026-12-04 22:41 复测：44/44 路通过，附双腕与四指实拍

左爪仍在 `1-1`，右爪仍在 `5-2`。本次从 ROS 话题保存一组快照后，保持发布器运行，用独立订阅端同时测量全部 44 路，固定窗口 **60.000 秒**。

- **两腕：** 左右各收到 **1804 帧（30.067 Hz）**。
- **四指：** 原图、校正图、差分图、深度、光流、力场及合力共 28 路，**30.783–31.133 Hz**。
- **双爪 IMU 和电机：** 左侧 7 路均为 **50.100 Hz**，右侧 7 路均为 **50.117 Hz**。

[逐话题测速日志](../measurements/20261204-224152/rates.log)记录了各路计数。所有带 Header 的话题均未检测到重复或倒序时间戳。测试结束后，六台相机和两个串口均已释放。

**双腕实拍：** 左图为左腕，右图为右腕；两路原图均为 `640×480`。

![同次运行的左腕与右腕相机图像](../measurements/20261204-224152/wrists.jpg)

**四指实拍：** 从左到右为左爪左指、左爪右指、右爪左指、右爪右指。从上到下为传感器原图 `Raw`、校正图 `Rectify`、相对启动时参考帧的差分图 `AugDifference`。最后一行显示的是图像变化，不是压力图。

![四根指尖的原图、校正图和差分图对照](../measurements/20261204-224152/fingertips.jpg)

以上是预览拼图。本机采集目录还保留了 **18 张无损 PNG**（含光流）和 **8 份浮点数组 `.npy`**（每指各一份深度和力场）；这些原始文件不随 Git 仓库分发。仓库保留预览、测速记录和[快照清单](../measurements/20261204-224152/images.tsv)，清单逐项列出话题、时间戳、坐标系、编码、尺寸和文件名。同一根指尖的各项输出时间戳一致；六台传感器的快照时间戳最大相差 **11.36 ms**，不是硬件同步拍摄。

## 故障定位

- **仍报 `Not enough bandwidth`：** 查发布器日志有无 `… libuvc: probe 3060, requested 1600 bytes/microframe`。运行中按实际腕端口读 `bAlternateSetting`（当前右腕示例：`cat /sys/bus/usb/devices/5-3.3/5-3.3:1.1/bAlternateSetting`），应读到 `8`；结束后读到 `0` 是空闲状态。未传 `right_wrist_uvc_bytes` 或将它设为 `0` 都会使用原 SDK/V4L2 路径。
- **报 `find XC by serial (check USB ACL)`：** 重做第 2 步。双腕跟随模式需要两台 XC 各自的原始 USB 节点可读写；不能只给右腕授权，也不需要用 `sudo` 启动 ROS。重插后设备号会变。
- **报 `right_wrist_uvc_bytes requires a build with libuvc`：** 本机现有包已构建好。若重新构建，保留工作区内的 libuvc 静态库并使用以下命令；若在新机器复现，先按 [包 README](../README.md) 准备 SDK、推理环境和构建依赖。

```bash
cd ~/taccap_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select taccap_follower_sensors --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DTACCAP_UVC_ROOT="$HOME/taccap_ws/build/right-port-deps/sysroot/usr"
source install/setup.bash
```
