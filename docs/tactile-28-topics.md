# 四指 28 路话题分别是什么

30 Hz 全量验收里的「四指 28 路」不是 28 个相机。两只从爪各有两根指尖，每根指尖每次只采集一帧，然后把这一帧拆成 7 个 ROS 话题发出去。4 × 7 = 28。同一根手指的 7 路帧数和时间戳相同，因为它们来自同一次 `selectSensorInfo`。

话题前缀是 `/taccap/<侧>/tactile_<指>/`。侧是 `left` 或 `right`，指是这只爪上的 `left` 或 `right`。

| 侧 | 指 | 序列号 | 话题前缀 |
| --- | --- | --- | --- |
| 左爪 | 左指 | `GSPS01A47A0009` | `/taccap/left/tactile_left/` |
| 左爪 | 右指 | `GSPS01A47A0010` | `/taccap/left/tactile_right/` |
| 右爪 | 左指 | `GSPS01A47A0011` | `/taccap/right/tactile_left/` |
| 右爪 | 右指 | `GSPS01A47A0012` | `/taccap/right/tactile_right/` |

换线后以设备序列号为准，不要写死 `/dev/videoN`。

## 每根指尖的 7 路

QoS 都是队列深度 1、Best Effort、Volatile。

| 话题 | 消息类型 | 编码 | 含义 |
| --- | --- | --- | --- |
| `image_raw` | `sensor_msgs/msg/Image` | `bgr8` | 指尖凝胶相机原图。快速配置下保持传感器原生分辨率，通常是 640×480。不是腕部鱼眼。 |
| `image_rect` | `sensor_msgs/msg/Image` | `bgr8` | 几何校正后的图。验收用的快速配置是 200×350。 |
| `image_difference` | `sensor_msgs/msg/Image` | `bgr8` | 相对这根指尖开机时无接触参考帧的增强差分图。不是相邻两帧之差，也不是压力图。 |
| `depth` | `sensor_msgs/msg/Image` | `32FC1` | 凝胶压入深度。SDK 给的是毫米，发布前换成米。不是腕相机到物体的距离。 |
| `flow` | `sensor_msgs/msg/Image` | `bgr8` | 把标记点从参考位置到当前位置的位移画在校正图上。 |
| `force_field` | `sensor_msgs/msg/Image` | `32FC3` | 标记网格上的三分量力场。 |
| `wrench` | `geometry_msgs/msg/WrenchStamped` | — | 这根指尖估计的合力与力矩：`Fx Fy Fz Mx My Mz`。不是电机反馈的 `actual_torque`。 |

前 3 路不依赖力推理。后 4 路只在 `inference:=true` 时计算和发布。`test_both_30hz` 默认带 `--inference`，所以 30 Hz 验收会把这 28 路全部算进去。

全量 44 路 = 这 28 路 + 两腕各 1 路 `wrist/image_raw` + 两侧 IMU、电机各 7 路。

## 可以少发

不推理时，每根指尖只留 `image_raw`、`image_rect`、`image_difference`，四指一共 12 路。深度、光流、力场和合力不再计算。验收脚本不加 `--inference` 就是这条路径。

文档里的 44 路 30 Hz 验收固定打开推理，不能在同一次验收里拿掉这 28 路里的后 4 种。少发话题不会让仍在推理的那一轮变快：帧率由一次 `selectSensorInfo` 决定，7 个话题是这次结果拆开后发出去的。

## 千觉 LeRobot 实际录什么

对照 [xense-taccap-lerobot](https://github.com/XenseRobotics-AI/xense-taccap-lerobot) 的 `src/lerobot/robots/taccap_gripper/config_taccap_gripper.py` 和 `src/lerobot/cameras/xense/camera_xense.py`。每根指尖只录一种输出，默认是 `rectify`，写成一个视频键。`tactile_output_types` 必须正好一个类型。

| LeRobot 键 | 内容 | 对应本机话题 |
| --- | --- | --- |
| `tactile_left` | 左指校正图。SDK 是 BGR、竖图 `(700, 400)`，写入前转成 RGB 并顺时针转成横图 | `image_rect` |
| `tactile_right` | 右指校正图，同样处理 | `image_rect` |
| `wrist_cam` | 腕部鱼眼，默认 640×480、MJPG，不去畸变 | `/taccap/<侧>/wrist/image_raw` |

七个指尖话题不用都在。`image_raw` 对应 SDK 的 `Raw`，`XenseOutputType` 里没有这一项，采集配置也不会请求它。

| 本机话题 | 是否进数据集 |
| --- | --- |
| `image_rect` | 进。这是默认录制的那一张 |
| `image_raw` | 不进 |
| `image_difference` | 默认不进。只给现场看；它相对开机参考帧，连接时已经压在凝胶上的接触会被减掉 |
| `depth`、`flow`、`force_field`、`wrench` | 驱动里可以选，但默认已经占用了唯一的录制类型 `rectify`，这四路不写盘 |

## 按这个格式做的 30 Hz 验收（2026-12-11）

关掉力推理再测，不再要求深度、光流、力场和合力。60 秒窗口 `required=30.000 Hz`，结果是 `PASS`，没有一路 `FAIL`。域 `56`。两台腕相机仍是 `probe 3060, requested 1600 bytes/microframe`，四指先开、腕相机后开。左爪在 `1-1`，右爪在 `3-3`。

| 千觉要的 | 结果 |
| --- | --- |
| 四指 `image_rect` | 51.733–52.700 Hz |
| 左腕、右腕 `wrist/image_raw` | 都是 30.083 Hz，各 1805 帧 |

当前发布器仍会把同一帧的 `image_raw` 和 `image_difference` 一并发出，所以它们和 `image_rect` 帧数相同，也都过了 30 Hz。千觉不录这两路。日志里没有 `infer_engine_using_gpu`。退出后两台腕相机重新绑回了 `uvcvideo`。
