# 左右夹爪 USB 固定名

2026-12-11 已在本机安装并生效。规则文件是同目录的 `99-xense-grippers.rules`，系统副本在 `/etc/udev/rules.d/99-xense-grippers.rules`。

关机、重启或按原口重新插拔后，下面的名字和两台腕部鱼眼的原始 USB 权限会自己回来。`/dev/videoN` 和 `/dev/ttyACM*` 的编号仍会变，不要写进启动命令。

头部双目不在这份规则里。它们走 GMSL：左眼 `csi://0`（`imx185 9-0011`，`/dev/video0`），右眼 `csi://1`（`imx185 9-0012`，`/dev/video1`）。

## 固定了什么

每条规则同时核对序列号和物理口。序列号对、但线插到别的口上时，对应的 `/dev/xense/...` 不会出现，腕相机也不会拿到下面的组权限。

| 固定名 | 设备 | 序列号 | 物理口 |
|---|---|---|---|
| `/dev/xense/left/mcu` | 左爪控制串口（沁恒双串口的 `if02`） | `5C96085931` | 板载 tegra-xusb 口 1，路径 `1-1.1` |
| `/dev/xense/left/wrist` | 左腕鱼眼 | `XCA46A0005s` | 同上，Hub 口 `1-1.3` |
| `/dev/xense/left/finger-right` | 左爪右指触觉 | `GSPS01A47A0010` | Hub 口 `1-1.2` |
| `/dev/xense/left/finger-left` | 左爪左指触觉 | `GSPS01A47A0009` | Hub 口 `1-1.4` |
| `/dev/xense/right/mcu` | 右爪控制串口（`if02`） | `5C96085970` | Renesas uPD720201（PCI `0004:01:00.0`）口 3 |
| `/dev/xense/right/wrist` | 右腕鱼眼 | `XCA46A0006s` | 该口下 Hub 的 `.3` |
| `/dev/xense/right/finger-right` | 右爪右指触觉 | `GSPS01A47A0012` | Hub 的 `.2` |
| `/dev/xense/right/finger-left` | 右爪左指触觉 | `GSPS01A47A0011` | Hub 的 `.4` |

左爪固件序列号是 `TCGU01A46A0005s`，右爪是 `TCGU01A46A0006s`。串口用的是双串口里的接口 2，和 `detach-on-orin.md` 里的 `...-if02` 是同一个口。

右爪不要用总线号认。同一物理口在 2026-12-07 显示为 `5-3`，2026-12-11 重启后显示为 `3-3`。规则匹配的是 `platform-14160000.pcie-pci-0004:01:00.0-usb-0:3`，总线号再变也仍然认这只右爪。左爪的内核名一直是 `1-1`。

## 腕相机原始 USB 权限

libuvc 开腕部鱼眼时不走 `/dev/videoN`，而是打开 `/dev/bus/usb/总线号/设备号`。这个设备号每次插拔都会变。以前用 `setfacl` 授给用户 `nvidia` 的权限只贴在当时那个节点上，重插或重启后会丢，启动报找不到腕相机。

规则在两台鱼眼（`XCA46A0005s`、`XCA46A0006s`）出现在上表的口上时，把对应 USB 节点设为 `root:plugdev`、组可读写（`0660`）。`nvidia` 在 `plugdev` 组里，所以不用再跑授权命令。画面、帧率和 `usb-bandwidth-fix.md` 里的 1600 字节/微帧带宽设置都不变。

指尖相机和串口原来就是 `video`、`dialout` 组，`nvidia` 已经在这两个组里。规则只给它们补了固定名。

## 插拔之后怎么确认

```bash
ls -l /dev/xense/left /dev/xense/right
```

左右应各有 `mcu`、`wrist`、`finger-left`、`finger-right`。再按序列号看两台腕相机的原始 USB 节点：

```bash
for sn in XCA46A0005s XCA46A0006s; do
  for d in /sys/bus/usb/devices/*; do
    [[ "$(cat "$d/serial" 2>/dev/null)" == "$sn" ]] || continue
    dev=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$d/busnum")" "$(cat "$d/devnum")")
    stat -c '%A %U:%G %n' "$dev"
  done
done
```

两行都应是 `crw-rw---- root:plugdev`。缺某个 `/dev/xense` 名字时，先看线是否还在原口，再用 `lsusb -t` 看 Hub 下面四件设备是否都在。

## 重新安装

刷机或规则文件被删之后，在本目录执行：

```bash
sudo cp /home/nvidia/Projects/xense-grippers/99-xense-grippers.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --subsystem-match=usb
sudo udevadm trigger --action=change --subsystem-match=video4linux
sudo udevadm trigger --action=change --subsystem-match=tty
```

`trigger` 之后等一两秒再 `ls /dev/xense`。链接是 udev 处理完事件才出现的。
