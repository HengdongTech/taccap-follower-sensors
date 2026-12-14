# 在 Orin 上卸下 Xense 夹爪

在 Jetson Orin 上把两只 Xense 夹爪从 USB 总线卸掉，需要 `sudo`。卸掉的是整只夹爪所在的 Hub，串口、触觉相机和鱼眼会一起消失。蓝牙（`1-3`）、LTE 模块（`2-3`）和 `5-2` 上的 YXStar 不要动。

下面的端口号来自 2026-12-04 这次枚举。重启或重新插拔后端口号可能变化，先用文末的命令按序列号确认，再执行 unbind。

## SDK 与从夹爪固件

2026-12-04 用 `xense.taccap` 打开两只从夹爪读到的 MCU 固件都是 **1.3.1**。SDK 打开从夹爪的下限是 **1.2.5**，这两只都满足。

| 侧 | 固件序列号 | MCU 固件 | 串口 | USB Hub |
|---|---|---|---|---|
| 左 | `TCGU01A46A0005s` | 1.3.1 | `usb-1a86_USB_Dual_Serial_5C96085931-if02` | `1-1` |
| 右 | `TCGU01A46A0006s` | 1.3.1 | `usb-1a86_USB_Dual_Serial_5C96085970-if02` | `5-3` |

仓库 [XenseRobotics-AI/taccap-gripper](https://github.com/XenseRobotics-AI/taccap-gripper) 没有 GitHub Release。最新标签是 `v0.5.1`（2026-11-25）。当前 `taccap` 环境里装的是更新的分支 `release/0.5.2`（`8497d9a`，2026-12-04），版本 **0.5.2**，还没有 `v0.5.2` 标签。源码在 `/home/nvidia/Projects/taccap-gripper`，可编辑安装指向这里。

`0.5.2` 的变更说明写明：没有 API 或线协议改动，适用于已发布的从夹爪固件 **1.3.1** 和 **1.3.2**。按 SDK v0.5.1 写的从夹爪用法在 0.5.2 上仍然适用。文档里「0.4.4 起」指的是 SDK 版本，不是这块 MCU 固件。

1125 Hz 下 IMU 要做到零丢样，还需要尚未随包发布的从夹爪固件 **1.3.3**。现在这两只是 1.3.1，正常开合控制不受这个限制。

## 夹爪描述

[Skye v1 整机模型](./urdf/Gento_Skye_v1_rs00.urdf) 使用 [Xense v0.4.1](https://github.com/XenseRobotics-AI/xtac-umi-description/releases/tag/v0.4.1)（`832d5f2`，2026-12-14）。[本地快照](./XTac-UMI-Description/UPSTREAM.txt) 包含完整 RS00 从夹爪包及供查阅的主夹爪 URDF。下面路径相对 `./XTac-UMI-Description/`，`<side>` 取 `left` 或 `right`，按机器人自身的左右臂选。

从夹爪（slave，装在机械臂末端）和主夹爪（master）的模型：

| 角色 | URDF |
|---|---|
| RS00 从夹爪，无转接座 | `ros/taccap_slave_rs00_description/urdf/taccap_g1_slave_rs00_<side>.urdf` |
| RS00 从夹爪，带转接座 | `ros/taccap_slave_rs00_description/urdf/taccap_g1_slave_rs00_<side>_with_mount.urdf` |
| 主夹爪，左 | `ros/taccap_master_description/urdf/taccap_g1_master_left.urdf` |
| 主夹爪，右 | `ros/taccap_master_description/urdf/taccap_g1_master_right.urdf` |

v0.3.0 去掉了主夹爪上的 `<side>_pico_link` 和 `<side>_pico_joint`。PICO 追踪器网格改挂在 `<side>_tracker_link`，这个坐标系与 TacCap-Gripper SDK 内置的 tracker → 末端外参一致。

**区分模型铰链与电机轴。** 新版 RS00 模型的手指铰链全开为 0.5047 rad，不能用作电机目标。旧目录 `/home/nvidia/taccap_ws/src/XTac-UMI-Description` 的 v0.3.0 曾按 RS00 电机修改参数，但仍是 EL05 几何，未用于新版整机。旧修改记录的持续堵转力矩为 **3.6 N·m**（额定 5.0 N·m，峰值 14.0 N·m），电机轴全开取左爪 `TCGU01A46A0005s` 的 **1.163457 rad**（66.661175745°）；右爪 `TCGU01A46A0006s` 实测 1.176116 rad。这些本机标定值没有写入官方模型。

重新读取：

```bash
/home/nvidia/micromamba/envs/taccap/bin/python - <<'PY'
from xense.taccap import Role, FollowerGripper, scan_grippers, log
log.set_level("error")
for ep in scan_grippers():
    if ep.role != Role.Follower:
        continue
    g = FollowerGripper(mcu_device=ep.mcu_device)
    try:
        v = g.firmware_version
        fw = "<none>" if v is None else f"{v.major}.{v.minor}.{v.patch}"
        print(f"{ep.side.name} {g.firmware_sn} {fw}")
    finally:
        g.close()
PY
```

## 当前挂载

每只夹爪是一个 Corechips USB2.0 HUB（`3431:6243`）。

| 要卸掉的口 | 侧 | 位置 | 串口序列号 | 设备 |
|---|---|---|---|---|
| `1-1` | 左从爪 `TCGU01A46A0005s` | 板载 USB（Bus 001，`tegra-xusb`） | `5C96085931` | `GSPS01A47A0010`、`GSPS01A47A0009`、`XCA46A0005s` |
| `5-3` | 右从爪 `TCGU01A46A0006s` | PCIe USB（Bus 005） | `5C96085970` | `GSPS01A47A0012`、`GSPS01A47A0011`、`XCA46A0006s` |

`GSPS*` 是触觉相机（`2607:1800`），`XCA*` 是鱼眼（`1bcf:384f`）。当时对应的视频节点：

| 节点 | 设备 | USB 口 |
|---|---|---|
| `/dev/video8` `/dev/video9` | `GSPS01A47A0010` | `1-1.2` |
| `/dev/video10` `/dev/video11` | `XCA46A0005s` | `1-1.3` |
| `/dev/video12` `/dev/video13` | `GSPS01A47A0009` | `1-1.4` |
| `/dev/video14` `/dev/video15` | `GSPS01A47A0012` | `5-3.2` |
| `/dev/video16` `/dev/video17` | `XCA46A0006s` | `5-3.3` |
| `/dev/video18` `/dev/video19` | `GSPS01A47A0011` | `5-3.4` |

两只夹爪各有一个沁恒双串口（`1a86:55d2`，`cdc_acm`），一共四个 `/dev/ttyACM*`。当时没有进程占用这些节点。

## 卸下

```bash
echo 1-1 | sudo tee /sys/bus/usb/drivers/usb/unbind
echo 5-3 | sudo tee /sys/bus/usb/drivers/usb/unbind
```

卸完后 `lsusb` 里不应再出现 `2607:1800`，也不应再出现 `XCA46A0005s` 和 `XCA46A0006s`。

## 重新接上

```bash
echo 1-1 | sudo tee /sys/bus/usb/drivers/usb/bind
echo 5-3 | sudo tee /sys/bus/usb/drivers/usb/bind
```

## 按序列号确认端口

端口号变了时，用序列号找出两只夹爪的 Hub，再把下面打印出的 Hub 名代入 unbind / bind。

```bash
for d in /sys/bus/usb/devices/[0-9]*; do
  [ -f "$d/serial" ] || continue
  ser=$(cat "$d/serial")
  case "$ser" in
    5C96085931|5C96085970|GSPS*|XCA*)
      echo "$(basename "$d")  serial=$ser  product=$(cat "$d/product" 2>/dev/null)"
      ;;
  esac
done
```

Hub 是串口所在口的上一级：`1-1.1` 属于 `1-1`，`5-3.1` 属于 `5-3`。只 unbind 这两个 Hub，不要 unbind 根 Hub（`usb1`、`usb5`）。
