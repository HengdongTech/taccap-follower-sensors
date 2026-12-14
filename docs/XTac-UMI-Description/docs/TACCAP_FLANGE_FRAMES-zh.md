# TacCap 夹爪坐标系、法兰与命名

[English](TACCAP_FLANGE_FRAMES.md)

XTac-UMI G1 主从夹爪的坐标系、安装方式、link/joint 命名与末端执行器（EEF）。
URDF、Xacro、MJCF、USD 中均相同。

**主夹爪**是手持夹爪（leader），**从夹爪**是装在机械臂上的夹爪（follower）。
`<side>` 为 `left` 或 `right`。长度单位米，角度单位弧度。从夹爪有两种型号：**RS00**（当前型号，左右手各一个模型）和
**EL05**（早期型号，左右通用一个模型），两者的 link 与 joint 命名相同。

## 坐标轴

主从夹爪的所有 link 坐标系轴向一致：

- **+Z** 沿工具轴，指向指尖；
- **+Y** 指向左手指；
- **+X** 指向手指偏置的一侧。

左右手指由上述轴向定义，与屏幕视角无关。与 Robotiq 2F-85、Franka Hand、ROS-Industrial
`tool0` 约定一致，根坐标系位于安装面中心、+Z 朝外：装到 Z 轴朝外的机械臂坐标系上时使用
`xyz="0 0 0" rpy="0 0 θ"`，θ 为绕 Z 的安装角。

## 根坐标系

| 模型 | URDF | 根 link | 说明 |
| --- | --- | --- | --- |
| RS00 从爪 | `taccap_g1_slave_rs00_<side>.urdf` | `taccap_base_link` | 本体与转接件的贴合面 |
| 带转接件的 RS00 从爪 | `taccap_g1_slave_rs00_<side>_with_mount.urdf` | `taccap_mount_link` | 转接件贴法兰的面；`taccap_base_link` 在其 +Z 12 mm 处 |
| EL05 从爪 | `taccap_g1_slave.urdf` | `taccap_base_link` | 本体与转接件的贴合面 |
| 带转接件的 EL05 从爪 | `taccap_g1_slave_with_mount.urdf` | `taccap_mount_link` | 转接件贴法兰的面；`taccap_base_link` 在其 +Z 12 mm 处 |
| 主爪 | `taccap_g1_master_<side>.urdf` | `<side>_base_link` | 外壳后表面中心 |

转接件接口：Ø50 mm 分度圆上 4 × Ø6.5 mm 通孔（45° 分布）、Ø26 mm 中心孔、两侧各一个径向孔。

`<side>_follower_link` 位于主爪后表面后方 11.5 mm（`xyz="0 0 -0.0115"`），与从爪
`taccap_base_link` 等同。遥操作时，该坐标系即裸从爪的机械臂法兰；带转接件时，法兰再沿 −Z 移 12 mm。

在该坐标系下，EL05 从爪的 EEF、指尖、相机、铰链轴与主爪偏差小于 0.1 mm。RS00 从爪更长，手指
几何也不同，相对主爪的偏移（从爪 − 主爪，在 `<side>_follower_link` 中）为：

| 点 | 偏移（mm） |
| --- | --- |
| EEF | (−1.725, 0, +8.336) |
| 腕部相机 | (−1.80, 0, +8.35) |

把主爪位姿映射到 RS00 从爪时需补偿这些偏移。`taccap_slave_rs00_description` 的
`config/<side>/model.json` 在 `urdf_frames.master_correspondence` 中记录了它们。

## Link 与 joint

从爪：

| Link | Joint | |
| --- | --- | --- |
| `taccap_mount_link` | — | 转接件根（仅带转接件版本） |
| `taccap_base_link` | `taccap_mount_joint`（fixed，仅带转接件版本） | 本体 |
| `taccap_right_finger_link` | `taccap_right_finger_joint` | −Y 手指，主动，正角度张开 |
| `taccap_left_finger_link` | `taccap_left_finger_joint` | +Y 手指，系数 −1 跟随 |
| `taccap_eef_link` | `taccap_eef_joint`（fixed） | EEF |
| `taccap_motor_link`、`taccap_camera_body_link` | fixed | 手指电机与相机模组（各自带质量和惯量） |
| `taccap_camera_link`、`taccap_camera_optical_link` | fixed | 腕部相机 |

主爪：

| Link | Joint | |
| --- | --- | --- |
| `<side>_base_link` | — | 根，外壳 |
| `<side>_right_link` | `<side>_right_joint` | −Y 手指，主动，正角度张开 |
| `<side>_left_link` | `<side>_left_joint` | +Y 手指，系数 −1 跟随 |
| `<side>_tracker_link` | `<side>_tracker_joint`（fixed） | PICO 追踪器基准（见下文），挂着圆饼网格 |
| `<side>_eef_link` | `<side>_eef_joint`（fixed） | EEF |
| `<side>_camera_link`、`<side>_camera_optical_link` | fixed | 腕部相机 |
| `<side>_follower_link` | `<side>_follower_joint`（fixed） | 与从爪对应的坐标系 |

手指绕 +X 转动，范围 0 至 0.5047 rad（28.92°），0 为闭合。RS00 的铰链位于
`taccap_base_link` 的 (12.85, +19.925, 56.85) mm（左手指）和 (7.85, −19.925, 56.85) mm（右手指）。主爪的左右与手指的左右不是一回事：
每个主爪都有左手指（+Y）和右手指（−Y）。

## 末端执行器

闭合指尖最远端面的中心，轴向与根坐标系相同。

| 模型 | EEF 相对根（m） |
| --- | --- |
| RS00 从爪 | `0.03485 0 0.2092578`（`taccap_base_link`）；相对 `taccap_mount_link` 为 `0.03485 0 0.2212578` |
| EL05 从爪 | `0.036575 0 0.2009217`（`taccap_base_link`）；相对 `taccap_mount_link` 为 `0.036575 0 0.2129217` |
| 主爪 | `0.036575 0 0.1894217`（`<side>_base_link`）；相对 `<side>_follower_link` 为 `0.036575 0 0.2009217` |

## 腕部相机

两个坐标系都在球面窗轴线上，与根坐标系轴向相同（+Z 为光轴）：

- `*_camera_optical_link` 是**相机视点**：镜窗外表面顶点，与真实鱼眼图像一致。其旋转为
  `rpy="0 0 -pi/2"`（REP-103：+X 为图像右，+Y 为图像下）。相机外参和仿真相机请使用这个坐标系。
- `*_camera_link` 是相机安装基准，位于视点后方 25.7 mm（窗环后方 22.7 mm）。`*_camera_optical_link`
  相对它为 `xyz="0 0 0.0257"`。

| 模型 | 父 link | `camera_link` xyz（m） | `camera_optical_link` xyz（m） |
| --- | --- | --- | --- |
| RS00 从爪 | `taccap_base_link` | `-0.02465 0 0.06685` | `-0.02465 0 0.09255` |
| EL05 从爪 | `taccap_base_link` | `-0.02275 0 0.0585` | `-0.02275 0 0.0842` |
| 主爪 | `<side>_base_link` | `-0.02285 0 0.047` | `-0.02285 0 0.0727` |

逐台鱼眼内参存储在夹爪固件中，可通过 TacCap-Gripper SDK 读取。

## PICO 追踪器

请使用 **`<side>_tracker_link`**。它是 TacCap-Gripper 记录位姿并套用内置 tracker → EE
外参时所用的坐标系，按如下关系锚定，往返严格成立：

```
^eef T_tracker = T(Ry(-90°)) · inverse(^tracker T_EE)
```

`Ry(-90°)` 把代码中的 EE 轴向重新标记到 `<side>_eef_link`（原点相同，轴向不同）。两手追踪器到
EEF 的距离均为 195.2514 mm，与 CAD 实测一致；左右手关于 XZ 平面严格镜像。

| | 左手 | 右手 |
| --- | --- | --- |
| `<side>_tracker_link` xyz（m） | `-0.035075794 -0.029203296 0.010155299` | `-0.035075794 0.029203296 0.010155299` |

圆饼网格挂在 `<side>_tracker_link` 上，由 visual 偏移摆放网格自带的 CAD 零件坐标系（导出的副产品，
没有物理意义），不再单独设 link。推导见 `scripts/_frames.py`，`tests/test_tracker_frame.py` 将其锁定到
SDK 常量。

## 格式

| 格式 | 来源 | 说明 |
| --- | --- | --- |
| URDF | 从爪：由 Xacro 生成；主爪：手工编辑 | 相对网格路径 |
| Xacro | 从爪：由哈希锁定的模型快照导入（`scripts/import_slave_rs00.py`、`scripts/import_slave.py`）；主爪：生成 | 可加前缀的宏；`mesh_root` 默认 `package://` |
| MJCF | 生成 | 从爪沿用 robosuite 命名（执行器 `gripper`、`grip_site`、`ft_frame`）；主爪为 mocap 刚体，无自由度 |
| USD | 生成 | 从爪：关节体（本体、手指、电机、相机、可选转接件），带 PhysX mimic 关节，**角度单位为度**；主爪：纯视觉，含开合动画 |

颜色与材质见[外观](APPEARANCE-zh.md)。
