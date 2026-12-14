# TacCap G1 从夹爪：EL05 与 RS00 的区别

**本机 Gento Skye v1 的左右臂都装了 RS00。** 从各自的 `left_tool` / `right_tool` 到指尖 TCP，平移均用 **`(0.1783, 0, -0.0349)` m**。如果安装面和朝向相同，误用 EL05 的几何会让算出的指尖位置偏离约 **8.51 mm**。

![Gento Skye v1 整机与左右 RS00 从夹爪近景。L、R 按机器人自身的左右区分。](./assets/umi-retarget/skye-v1-rs00-assembly.png)

## 硬件和模型

- **EL05（早期型号）**：RobStride EL05 电机，最大输出扭矩 1.1 N·m。裸爪 750 g，带转接座 785 g。左右臂共用一套 CAD，ROS 包为 `taccap_slave_description`。
- **RS00（本机型号）**：RobStride RS00 电机，持续堵转扭矩 3.6 N·m。裸爪 930 g，带转接座 965 g，每只比 EL05 重 180 g。ROS 包为 `taccap_slave_rs00_description`，装配时要分别指定 `side="left"` 和 `side="right"`。

两个扭矩值的测试口径不同，不能直接相除来推算夹持力。两款模型的手指铰链范围都是 0～0.5047 rad，0 为闭合；这是 CAD 关节角，不是实机电机轴角。

### RS00 电机在 URDF 的哪里？

看右腕白色相机外壳的下方、手指根部靠近法兰的一侧。**带黄色侧盖的黑色圆柱就是电机总成**。从这个角度看，手指挡住了部分外壳。

![右腕 RS00 电机对照：左上为原图，右上用红色高亮电机总成，左下隐藏电机总成，右下只显示电机总成](./assets/umi-retarget/rs00-right-motor.png)

四张图使用相同视角，只改变了 [整机 URDF](./urdf/Gento_Skye_v1_rs00.urdf) 中 `right_taccap_motor_link` 的颜色或可见性。对比左上和左下，就能看出哪些零件属于这个 link。左腕对应 `left_taccap_motor_link`。

**为什么 `right_taccap_motor_joint` 是 `fixed`？** 模型把电机外壳固定在夹爪本体上，没有单独模拟内部转子。开合时，`right_taccap_right_finger_joint` 是主动关节，`right_taccap_left_finger_joint` 通过 `mimic` 以相反角度跟随。名称开头的 `right_` 指右臂，后面的 `right_finger` 和 `left_finger` 指这只夹爪的两根手指。

## 指尖为什么会差 8.51 mm？

先把两款夹爪的**安装面** `taccap_mount_link` 对齐。以安装面中心为原点，夹爪模型的 +Z 指向指尖，+X 指向手指偏置的一侧。两款的 EEF 原点都代表闭合指尖最远端面的中心，也就是 TCP 的位置。以下坐标已包含 12 mm 转接座。

- EL05：`(36.575, 0, 212.9217)` mm
- RS00：`(34.850, 0, 221.2578)` mm

RS00 的指尖向前多伸出 **8.3361 mm**，侧向偏置减小 **1.725 mm**。两项互相垂直，所以空间距离为 `√(8.3361² + 1.725²) ≈ 8.51 mm`。这是两款模型的几何差，不是实机测量误差。

## 为什么 Skye 的 TCP 参数是 178.3 mm，而不是 221.3 mm？

两者量到的是同一个指尖，起点不同。Skye 的手部帧 **U** 是左臂的 `left_tool` 或右臂的 `right_tool`，其原点已经在安装面前方 **43 mm**：

1. 从腕心 `Link7` 到模型法兰原点是 88 mm，再到 U 是 50 mm，合计 138 mm。
2. `Link7` 的安装端面距腕心 95 mm，因此 U 比安装面靠前 `138 − 95 = 43` mm。
3. 按本机安装方向，夹爪的 +Z 对应 U 的 +X，夹爪的 +X 对应 U 的 −Z。因此 RS00 的前向分量为 `221.2578 − 43 = 178.2578` mm，竖向分量为 `−34.85` mm。

换算到各自的 U 坐标系，单位为米：

- EL05（假设同样安装，仅供对照）：`(0.1699217, 0, -0.036575)`
- RS00（本机实际配置，取整后）：`(0.1783, 0, -0.0349)`

2026-12-13 实测安装端面到闭合指尖的前向距离为 221.3 mm，与 RS00 模型一致。侧向 34.9 mm 来自 CAD，尚未单独实测。

**左右臂各算各的，不以另一只手为基准。** `mirrored-v1` 只把左侧 TCP 的 Y、Z 轴相对 U 翻转，不改变上述平移。把 TCP 换到 `base_link` 时，要先用各自 U 的旋转矩阵旋转偏移，再加到 U 的位置上。

## 项目文件与依据

- [整机 URDF](./urdf/Gento_Skye_v1_rs00.urdf) · [装配 Xacro](./urdf/Gento_Skye_v1_rs00.urdf.xacro)：核对两侧模型、安装面、U 和 TCP。
- [TCP 计算与实拍标注](./TacCap-LeRobot-TCP-state-action-zh.md) 第 7 节 · [UMI 重定向](./umi-retarget.md)：核对坐标轴和位姿变换。
- Xense 官方 v0.4.1：[硬件参数](https://github.com/XenseRobotics-AI/xtac-umi-description/blob/v0.4.1/README-zh.md#关键参数) · [安装面、指尖与相机坐标系](./XTac-UMI-Description/docs/TACCAP_FLANGE_FRAMES-zh.md)。
