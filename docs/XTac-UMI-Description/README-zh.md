# XTac-UMI-Description

[English](README.md)

**XTac-UMI G1** 触觉数据采集夹爪的机器人描述文件，提供 URDF、Xacro、MJCF 和 USD：

- **主夹爪**（手持，leader）：左手与右手。
- **从夹爪**（装在机械臂上，follower）：裸爪或带法兰转接件，共两种型号：**RS00**（当前型号，左右手各一个
  模型）和 **EL05**（早期型号，左右通用一个模型，为已交付设备继续维护）。

![RS00 从夹爪，左右手，闭合与张开](ros/taccap_slave_rs00_description/preview.png)

## 目录结构

```
ros/taccap_slave_rs00_description/  ROS 2 包：RS00 从爪，左右手
ros/taccap_slave_description/       ROS 2 包：EL05 从爪
ros/taccap_master_description/      ROS 2 包：主爪，左右手
python/taccap_description/          Python 包：基于各 ROS 包的路径接口
vendor/                             哈希锁定的从爪模型快照
scripts/                            生成脚本，所有派生文件都由它们生成
docs/                               坐标系、外观、模型更新流程
tests/                              模型与生成脚本的测试
```

每个 ROS 包都包含 URDF、Xacro、MJCF、USD、网格和 RViz launch 文件。Python 包本身不含数据：它的 wheel
把各 ROS 包目录装成 `taccap_description.share`，所以 pip 安装和 ROS 安装读取的是同一份文件。

## 快速开始

ROS 2（Humble/Jazzy）：

```bash
cd ~/ws/src && git clone https://github.com/XenseRobotics-AI/xtac-umi-description.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch taccap_slave_rs00_description display.launch.py side:=left with_mount:=true
ros2 launch taccap_slave_description display.launch.py with_mount:=true   # EL05
ros2 launch taccap_master_description display.launch.py side:=left
```

把从爪装到机械臂上。RS00（必须指定 `side`）：

```xml
<xacro:include filename="$(find taccap_slave_rs00_description)/urdf/taccap_g1_slave_rs00_macro.xacro"/>
<xacro:taccap_g1_slave_rs00 side="left" prefix="left_" with_mount="false"/>
<joint name="arm_to_gripper" type="fixed">
  <parent link="tool0"/><child link="left_taccap_base_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>  <!-- 绕 Z 的安装角按实际调整 -->
</joint>
```

EL05 则包含 `$(find taccap_slave_description)/urdf/taccap_g1_slave_macro.xacro`，并使用
`<xacro:taccap_g1_slave prefix="right_" with_mount="false"/>`；link 命名相同。

Python（无需 ROS）：

```bash
pip install git+https://github.com/XenseRobotics-AI/xtac-umi-description.git
```

```python
from taccap_description import master, slave, slave_rs00

slave_rs00.get_urdf_path(side="left", with_mount=True)   # RS00
slave.get_urdf_path(with_mount=True)                     # EL05
master.get_usd_path(side="right", animated=True)
```

各模块都提供 `get_urdf_path`、`get_xacro_path`、`get_mjcf_path`、`get_usd_path`：
- `slave` 的参数是 `with_mount=`；
- `master` 的参数是 `side=`，USD 另有 `animated=`；
- `slave_rs00` 的参数是 `side=` 和 `with_mount=`。它的 Xacro 宏左右手共用一个，另外还提供 `get_config_path(side=)`。

普通 `.urdf` 使用相对网格路径，可直接用 URDF 查看器打开。

## 关键参数

| 项目 | RS00 从爪 | EL05 从爪 |
| --- | --- | --- |
| 手指电机 | RobStride RS00，持续堵转扭矩 3.6 N·m | RobStride EL05，最大输出扭矩 1.1 N·m |
| 质量（裸爪 / 带转接件） | 0.930 / 0.965 kg | 0.750 / 0.785 kg |
| EEF 相对 `taccap_base_link` | `[0.03485, 0, 0.2092578]` m | `[0.036575, 0, 0.2009217]` m |
| 相对主爪的偏移（在 `<side>_follower_link` 中） | EEF (−1.725, 0, +8.336) mm，相机 (−1.80, 0, +8.35) mm | 小于 0.1 mm |

- 所有 link 的轴向一致：+Z 沿工具轴指向指尖，+Y 指向左手指。
- 手指开合范围 0 至 0.5047 rad（28.92°）；右手指主动，左手指镜像跟随。
- EEF 为闭合指尖中心。带转接件时，`taccap_mount_link` 位于 `taccap_base_link` 下方 12 mm。
- `*_camera_optical_link` 是腕部相机视点，位于镜窗外表面顶点；相机外参和仿真相机请使用它。
- 主爪的 `<side>_follower_link` 等同于从爪的 `taccap_base_link`。`<side>_tracker_link` 精确复现
  TacCap-Gripper 内置的 tracker → EE 外参。

规范文档：[坐标系、法兰与命名](docs/TACCAP_FLANGE_FRAMES-zh.md) · [外观](docs/APPEARANCE-zh.md)。

## 开发

```bash
pip install -e '.[dev]'
python scripts/import_slave_rs00.py         # 从快照生成 RS00 的 Xacro 和网格
python scripts/import_slave.py              # 从快照生成 EL05 的 Xacro 和网格
python scripts/generate_appearance_parts.py # 按材质拆分的网格零件与丝印
python scripts/generate_models.py           # 从爪 URDF 与 MJCF
python scripts/generate_usd.py              # 从爪 USD
python scripts/generate_master_models.py    # 主爪 Xacro、MJCF 与 USD
python -m pytest -q
```

请按上述顺序运行生成脚本。所有生成脚本都支持 `--check`，CI 用它拒绝过期文件。

- 从爪模型来自 `vendor/` 中哈希锁定的快照，见[模型更新流程](docs/UPSTREAM_SLAVE.md)。
- 修改主爪请编辑 `ros/taccap_master_description/urdf/` 下的 URDF。
- 颜色来自[外观](docs/APPEARANCE-zh.md)中说明的数据文件。
- 其余文件都是生成的。

## 相关链接

- [XTac-UMI G1 文档](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/)
- [TacCap-Gripper SDK](https://github.com/XenseRobotics-AI/taccap-gripper)：电机控制、IMU/编码器读取、逐台相机内参

## 许可与联系

MIT 许可，见 [LICENSE](LICENSE)。来源与第三方声明：
[RS00 从爪](ros/taccap_slave_rs00_description/NOTICE.md)、[EL05 从爪](ros/taccap_slave_description/NOTICE.md)、
[主爪](ros/taccap_master_description/NOTICE.md)。

问题请提交 GitHub issue 或联系 dylan@xenserobotics.com。
