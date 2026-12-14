# TacCap G1 从夹爪（RS00）

[English](README.md)

装在机械臂上、使用 RobStride RS00 手指电机的夹爪，提供裸爪与带法兰转接件两种版本；模型版本
`slave-v2026.12.05`。左臂与右臂的从爪是**两套独立模型**，因此每个入口都需要指定侧别。ROS 包
`taccap_slave_rs00_description`；Python 模块 `taccap_description.slave_rs00`。EL05 从爪见
[`taccap_slave_description`](../taccap_slave_description/README-zh.md)，两者 link 与 joint 命名相同。

![左、右从夹爪（带转接件），闭合与张开](preview.png)

## 入口文件

`<side>` 为 `left` 或 `right`。

| 格式 | 文件 |
| --- | --- |
| URDF | `urdf/taccap_g1_slave_rs00_<side>.urdf`、`urdf/taccap_g1_slave_rs00_<side>_with_mount.urdf` |
| Xacro | `urdf/taccap_g1_slave_rs00_macro.xacro`（宏，两侧共用）、`urdf/taccap_g1_slave_rs00.urdf.xacro`（独立） |
| MJCF | `mjcf/taccap_g1_slave_rs00_<side>.xml`、`mjcf/taccap_g1_slave_rs00_<side>_with_mount.xml`、`mjcf/scene_<side>.xml` |
| USD | `usd/taccap_g1_slave_rs00_<side>.usda`、`usd/taccap_g1_slave_rs00_<side>_with_mount.usda` |
| 元数据 | `config/<side>/model.json` |

```python
from taccap_description import slave_rs00
slave_rs00.get_urdf_path(side="left", with_mount=True)   # 另有 get_mjcf_path、get_usd_path、get_config_path
slave_rs00.get_xacro_path()                               # 一个宏，调用时传 side=
```

Xacro 宏 `taccap_g1_slave_rs00` 的参数为 `side`（必填）、`prefix`、`with_mount` 和 `mesh_root`；网格位于 `meshes/<side>/`。
坐标系与偏移见[坐标系规范](../../docs/TACCAP_FLANGE_FRAMES-zh.md)。

## 关节

`taccap_right_finger_joint` 为主动关节，范围 0 至 0.5047 rad（28.92°），0 为闭合；
`taccap_left_finger_joint` 镜像跟随（URDF `mimic`、MJCF equality、USD PhysX mimic）。
3.6 N·m 限值是 RS00 手指电机的持续堵转扭矩（TacCap-Gripper SDK 力位混控配置），取自模型发布版本；
MJCF 的 `forcerange` 和 USD 的 `maxForce` 都由它生成。

## RViz

```bash
ros2 launch taccap_slave_rs00_description display.launch.py side:=left                   # 裸爪
ros2 launch taccap_slave_rs00_description display.launch.py side:=right with_mount:=true  # 带转接件
```

`side:=` 必填。固定坐标系为 `taccap_base_link`；`prefix:=` 为 link、joint 和材质加前缀。

RViz2 会用 link 第一个 visual 的材质给该 link 的所有 visual 上色，因此 launch 文件把其余 visual 各挂到
fixed 子 link `<link>__visual<N>` 上（仅用于显示）。在自己的机器人中可同样使用 launch 文件里的
`one_visual_per_link()`。

## MuJoCo

沿用 robosuite 命名：执行器 `gripper`（位置控制，0 至 0.5047 rad），`taccap_eef_link` 上的
`grip_site` 和 `ee*` 站点，以及法兰贴合面上带 `force_ee`/`torque_ee` 传感器的 `ft_frame`。
`mjcf/scene_<side>.xml` 增加了地面和光源。

## USD / Isaac Sim

```python
from pxr import Usd
from taccap_description import slave_rs00
stage = Usd.Stage.Open(str(slave_rs00.get_usd_path(side="right", with_mount=True)))
```

- 默认 prim 为 `/TacCap`，Z 轴朝上，单位米和千克。**角度单位为度**：把
  `/TacCap/joints/taccap_right_finger_joint` 的 `drive:angular:physics:targetPosition`
  设为 `28.92` 张开，`0` 闭合。
- 只有右关节带驱动，左关节通过 `PhysxMimicJointAPI` 跟随，需要 Isaac Sim 等 PhysX 运行时。
- 不含世界、地面、光照和物理场景。
- `joints/root_fixed_joint` 把夹爪固定在世界上。装到机器人上时，用你的法兰关节替换它，并移除其
  articulation root API。

## 物理模型

裸爪 0.930 kg，带转接件 0.965 kg。本体（199 g）、电机（397 g）、每根手指（158 g）和相机模组（18 g）
是各自独立的惯性 link，质心和完整惯量张量来自 CAD，质量为称重值；左从爪的物性由右侧镜像得到。开合
范围、关节速度、阻尼和接触参数与 EL05 从爪一致。

## 重新生成

模型由锁定的模型快照导入：先运行 `python scripts/import_slave_rs00.py`（Xacro 和网格），再运行
`python scripts/generate_models.py` 和 `python scripts/generate_usd.py`。来源与声明见
[NOTICE](NOTICE.md) 和[更新流程](../../docs/UPSTREAM_SLAVE.md)。
