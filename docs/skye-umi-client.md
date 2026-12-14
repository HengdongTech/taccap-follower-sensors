# skye_umi_client：空跑客户端和离线可达性

日期：2026-12-14。这个包实现了 [千觉 UMI 重定向](umi-retarget.md)。当前版本只读、只算、只打印，没有运动发布器或控制服务客户端，不会给真机发目标。

换装 Xense RS00 后，客户端用 `flange_L/R` 做正解和离线 IK。20 维接口仍是指尖 TCP。安装的 Apex QP 仍跟踪 `left_tool/right_tool`，不能直接发送法兰目标。两种接口的换算见[法兰与 TCP 对齐](UMI-Gento-TCP-alignment-zh.md)。

## 包在哪

源码在 `/home/nvidia/taccap_ws/src/skye_umi_client`，已经用 `colcon build --symlink-install` 装进同一个工作区。

| 文件 | 做什么 |
| --- | --- |
| `skye_umi_client/retarget.py` | 20 维 TCP 状态和双臂法兰位姿互转。`convention` 取 `same-axes` 或 `mirrored-v1` |
| `skye_umi_client/kinematics.py` | 用 pinocchio 读 `Gento_Skye_v1.xml`，做双手正解，以及「限位内能不能到」的逆解 |
| `skye_umi_client/dry_run_node.py` | ROS 2 节点 `dry_run`。读真机状态，可选地问策略服务器，打印会不会执行 |
| `skye_umi_client/check_reachability.py` | 离线程序 `check_reachability`。把一份 LeRobot 数据集的手部轨迹摆到 `base_link` 里，逐帧看臂够不够 |
| `test/test_retarget.py` | 重定向、法兰 IK 与历史状态兼容性自检 |

重定向文档中的 U 帧参考代码保留用于对照。`flange_T_tcp` 已合并 F → U 和 U → TCP 的固定变换。

## 和谁配合

| 对方 | 作用 | 现在的位置 |
| --- | --- | --- |
| 重定向文档 | 常数和约定的依据。`convention` 必须等于训练数据 `meta/info.json` 里的 `tcp_frame_convention` | [umi-retarget.md](umi-retarget.md) |
| Apex 控制栈 | 提供 `/tj/info/joint_feedback`（`marvin_msgs/Jointfeedback`）。空跑只订阅，不往 `/tj/control/*` 发 | 2026-12-13 下午没有在跑，只有 `/tj/info/ik_request_mux/active_source` |
| `taccap-skye-teleop` | 提供 `/taccap/{left,right}/motor/opening`（`std_msgs/Float64`，0 闭合、1 张开）。接策略时还要两路腕图 `/taccap/{side}/wrist/image_raw`（`bgr8`） | 服务在跑，但是 MCU 模式，没有腕图话题 |
| 策略服务器 | 4090 上的 Xense openpi 分支。输入 `state`（20 维 float32）、`images.left_wrist` / `right_wrist`（`uint8`，3×224×224）、`prompt`；输出 `actions`，形状 `(N, 20)`，约定为输入 State 同一参考系里的绝对 TCP 目标 | `holdon@6.6.7.134`，仓库 `/home/holdon/Projects/xense-openpi-tactile-tianji`，端口 8000。2026-12-13 没有在服务 |
| 本机 openpi 客户端库 | `dry_run` 用它的 WebSocket 和图像缩放。系统 Python 没有 `websockets` 16 和 `msgpack` | `/home/nvidia/Projects/openpi_tj_data_collector` 的 `packages/openpi-client` 和 `vla_client/.pydeps`。这个目录不能挪 |
| 机器人模型 | pinocchio 加载已安装的 MJCF。关节顺序是腰 3、头 2、左臂 7、右臂 7 | `/opt/kernelmind/apex/install/marvin_description/.../Gento_Skye_v1/Gento_Skye_v1.xml` |
| parquet | 只有 `check_reachability` 需要，装在独立目录里，不碰系统 Python | `/tmp/skye-retarget-libs`（pyarrow 20.0.0）。`/tmp` 重启会丢，可用 `python3 -m pip install --target /tmp/skye-retarget-libs --no-deps pyarrow==20.0.0` 重装 |

ROS 域是 `10`，中间件是 CycloneDDS。两个程序的话题名都写死了 `/tj` 和 `/taccap`，不靠节点命名空间。

约定服务器把相对动作解码为**输入 State 所在参考系的绝对目标** `(N, 20)`，客户端不解码动作。计划采用 N0 世界系相对旋转，不能仅凭 `use_relative_pose_actions` 判断乘法方向；未验证远端训练配置。`hello` 和 TacVerse 样例都是 `mirrored-v1`，左手那 180° 已在 `flange_T_tcp` 里处理。

## 环境

```bash
source /opt/ros/humble/setup.bash
source /opt/kernelmind/apex/install/setup.bash
source ~/taccap_ws/install/setup.bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

改了 Python 源码后，`--symlink-install` 会直接生效。改了 `setup.py` 的入口要重新构建：

```bash
cd ~/taccap_ws
colcon build --packages-select skye_umi_client --symlink-install
```

自检：

```bash
cd ~/taccap_ws/src/skye_umi_client
/usr/bin/python3 -m pytest -q test
```

## 固定升降对齐绝对 State

空跑检查 `waist_joint_1` 的实测值，默认 Home 0.660 m；偏差超过 0.005 m 就跳过本次推理。它**不会驱动或锁住实机升降**，也不会把 FK 里的反馈替换为 Home。`--z` 是双手中点高度，和 `--lift-m` 是不同的量。

**先选对参考系。** `umi_to_base` 需要训练系在 B 下的固定变换 M，不是腰部圆心坐标，也不一定是 `eyes_link` 的位置。初始双眼只用于建立一次参考。客户端不会自动读头显、补偿偏航或随头部刷新原点。已算出 M 时直接用 `--umi-to-base X Y Z YAW_DEG`，不要再做中点对齐。

以下是没有标定时的**中点搜索对照流程**，不是确定实际桌面高度的方法：

1. 选定一个训练会话和参考集。已知工作台相对朝向时填 `--yaw-deg`；0 表示假定两个作业区同向。示例中把双手起始中点放到 `(0.50, 0.00, 1.10)` m；省略 `--x`、`--z` 可以搜索。需要 PyArrow。

```bash
PYTHONPATH=/tmp/skye-retarget-libs:$PYTHONPATH \
ros2 run skye_umi_client check_reachability /path/to/dataset \
  --episode 0 --lift-m 0.66 --x 0.50 --z 1.10 --yaw-deg 0
```

2. 记录程序打印的 `umi_to_base` 四个数：UMI 原点在 `base_link` 下的 XYZ（米）和绕 +Z 的偏航（度）。**不是双手中点坐标。** 用 `--episode 1 --umi-to-base X Y Z YAW_DEG` 复查同一会话的其他集；此时不要再传 `--x/--z/--yaw-deg`。不指定 `--umi-to-base` 时，各集会独立计算平移，不能据此判断同一个变换的泛化效果。
3. 把输出的 `-p fixed_lift_m:=... -p 'umi_to_base:=[...]'` 原样追加到下方空跑命令。先不连服务器，核对两侧 `base_link -> UMI` 的坐标及起始手姿。换采集会话、工作台或升降高度后重新核实。没有共同参考物时，搜索结果只代表可达性，不代表接触位置已经标定。

见[坐标变换和服务器接口约定](UMI-Gento-TCP-alignment-zh.md#3-固定升降把机器人绝对-state-放回训练参考系)。同一个刚体变换作用于双手和整块绝对目标，不缩放轨迹，不改变开度。

## 空跑节点

不接服务器时，每秒打印两手在 `base_link` 和 UMI 下的 TCP 位置以及开度。关节反馈或开度超过 0.5 秒没有新消息就只报缺什么。

```bash
ros2 run skye_umi_client dry_run --ros-args -p convention:=mirrored-v1
```

接上策略服务器后，额外订阅两路腕图，每秒问一次服务器，并报告这一块动作：

- 每只手第一步和最大一步的平移、转角
- 块结束时的 TCP 和开度范围
- 从当前关节出发，逆解能到这块里的多少个目标
- `would send` 或 `would refuse`

超过每步 30 mm 或 8°，或者有目标逆解不到，就拒绝。这两个门槛是参数 `max_step_m`（米）和 `max_step_deg`（度），按 `hello` 里最快的 1% 步长取的。

```bash
ros2 run skye_umi_client dry_run --ros-args \
  -p convention:=mirrored-v1 \
  -p policy_host:=6.6.7.134 \
  -p policy_port:=8000 \
  -p prompt:="把方块叠起来"
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `convention` | 空，启动即退出 | `same-axes` 或 `mirrored-v1`，跟训练数据走 |
| `fixed_lift_m` | 0.66 | 期望升降反馈，单位 m，超出 ±5 mm 跳过推理 |
| `umi_to_base` | `[0.0, 0.0, 0.0, 0.0]` | 未指定时仍是 `base_link`，会告警；对齐需显式指定四个浮点数 |
| `policy_host` | 空 | 空着就不连服务器，只打印状态 |
| `policy_port` | 8000 | |
| `prompt` | 空字符串 | 原样发给服务器 |
| `max_step_m` | 0.03 | 一步 TCP 平移超过它就拒绝 |
| `max_step_deg` | 8 | 一步 TCP 转角超过它就拒绝 |

`convention` 填错不会报错，左手的左右和上下会反，日志里照样是 `would send`。上真机前用重定向文档第 9 节的「左手沿 TCP +Y 走几厘米」核对。

2026-12-13 用隔离域 77 的假关节、假腕图，加一个本机模拟服务器（按路线 A 回放 `hello` 第 0 集前 30 帧）跑通过：打印的起始 TCP、块末端 TCP、开度范围和数据一致，30 个目标全部可达。真实关节反馈和 4090 上的服务器还没接过。

## 离线可达性

不启动 ROS。读一份 LeRobot 数据集（`meta/info.json` 加 `data/chunk-*/file-*.parquet`，状态 20 维或 29 维；29 维时丢掉末尾 9 维头部位姿），按指定变换放置双手或搜索第一帧中点。升降固定，腰部其余关节和头保持 Home，逐帧做逆解。

```bash
PYTHONPATH=/tmp/skye-retarget-libs:$PYTHONPATH \
  ros2 run skye_umi_client check_reachability /path/to/dataset --x 0.50 --z 1.10
```

没有指定固定变换或 `--x`、`--z` 时，先在 x 0.35–0.90 m、z 0.70–1.40 m 的格子上每 10 帧抽一帧，再取四周也都高的那一格做逐帧检查。两个参数要一起给。大型数据集先指定 `--episode`。

「到位」表示找到了限位内的关节解。「没到位」只表示这个求解器从上一帧接着走没有找到；换一个臂的构型可能到得了。单帧 TCP 位移超过 30 mm 的步会单列出来，并且不计入关节速度。速度上限 3.14 rad/s 取自 `marvin_qp_controller` 的 `skye_v1/velocity_limits.json`。

标准命令没有检查自碰撞、两只夹爪互碰、桌面碰撞或 Apex QP 实际表现。下方几何结果来自独立的 URDF 检查，不是 `check_reachability` 的输出。

### TacVerse 翻页：初始双眼对齐的离线复验

固定 Lift = 0.660 m，用第 0 集首帧的头显位置与水平偏航计算一次 M，不逐集更新。以下参数只用于复现[对齐文档第 4 节](UMI-Gento-TCP-alignment-zh.md#4-翻页任务从旧图到双眼对齐)的反例。数据集应限定到首个分片第 0–4 集，或分别指定 `--episode`，不指定时程序会遍历整个数据集。

```bash
PYTHONPATH=/tmp/skye-retarget-libs:$PYTHONPATH \
ros2 run skye_umi_client check_reachability /path/to/xtac-umi-g1-flip-bound-document \
  --episode 0 --lift-m 0.66 --umi-to-base 0.27861421 -0.11926589 1.93519108 6.29828907
```

依次把 `--episode` 设为 0 到 4，双臂有解帧数应分别为 1,504、900、1,086、918、1,059。5 集首帧均未求到双臂解，17,052 帧里有 11,585 帧未解。已用上面取整后的参数复核，计数与未截断时一致。**不要把它作为实机默认值。**

### 历史对照：把首帧双手中点放到 100 cm

100 cm 是离线搜索选取的候选高度，并非由 Lift、URDF 或实机反馈推算。后续扩展到 5 集，虽然这组参数逐帧有 IK 解，但 URDF 检出 4,518 帧相交，不能直接回放。

2026-12-14，用 [flip-bound-document](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-flip-bound-document) 首个 Parquet 分片实测。第 0–2 集属于[同一采集会话](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-flip-bound-document/blob/main/meta/sessions.json)。只在第 0 集每 12 帧抽一帧搜索，假定 yaw 为 0°，选取首帧双手中点 `(0.400, 0, 1.000)` m。由第 0 集的 UMI 中点 `(0.204744, 0.093915, -0.691457)` m 算出下方固定参数。第 1、2 集未重新对齐。

```bash
# 仅适合复现这一会话的离线结果；不是其他任务或实机的通用标定。
PYTHONPATH=/tmp/skye-retarget-libs:$PYTHONPATH \
ros2 run skye_umi_client check_reachability /path/to/xtac-umi-g1-flip-bound-document \
  --episode 1 --lift-m 0.66 --umi-to-base 0.19525627 -0.09391495 1.69145674 0.0
```

三集逐帧均得到限位内的双臂法兰解（3553、3165、3607 帧）。从 IK 关节做 FK，映射回 UMI 后与原始 TCP 比较，各集两手位置误差 P95 分别为 0.163、0.159、0.144 mm，最大 0.584 mm。**这是模型内往返误差，不是实机定位精度或训练分布验证。** 按原始 30 Hz 直接差分关节角，三集分别有 2、4、0 步超过 3.14 rad/s，不能直接回放。

首帧目标在 B 系为左 `(0.419, 0.161, 1.019)`、右 `(0.381, −0.161, 0.981)` m。Home 双手间距 0.456 m，示范为 0.326 m；即使使用这组变换，Home 左右手距起点仍约 395、440 mm，姿态差约 45°、49°。**升降固定在 Home 不等于双臂从 Home 就能进入策略。** 需要匹配工作台、物体和双臂起始构型。

### hello 的结果

数据是 4090 上 `/home/holdon/Projects/qianjue/data/hello/taccap-g1-hello-261119` 的本地副本 `/tmp/hello`（`mirrored-v1`，30 Hz，两集）。中点放在 (0.50, 0, 1.10) m 时：

| 集 | 帧数 | 双手都到位 | 没到位 | 超过 3.14 rad/s 的步 |
| --- | --- | --- | --- | --- |
| 0 | 581 | 100% | 无 | 16，最大 4.39 rad/s |
| 1 | 1510 | 98.9% | 左手第 678–694 帧，腕关节顶到限位，最大 13 mm | 5，最大 3.95 rad/s |

中点放在 x 0.40–0.60 m、z 1.05–1.15 m 时，抽帧扫描都在 98% 以上。home 的 TCP 在 x≈0.80 m、双手间距 0.48 m，所以起始姿态要比 home 靠近身体，双手收到约 0.31 m。脚本会打印这个起始姿态的 14 个臂关节角。

第 1 集右手有 11 步单帧位移超过 30 mm（第 1343 帧，以及第 1365–1377 帧，最大 129 mm）。这是追踪跳变，按 `tracker_confidence` 筛不掉。重定向文档 8.1 节记了细节。

`/tmp/hello` 重启会丢，要从 4090 重新拷贝。

## 现在还不能做的

真机执行没有写。之后要加的部分是：把通过检查的目标发到 `/tj/control/ik_request/vla`，夹爪开度换成 `1 - pos` 发到 `/tj/control/gripperValueL` 和 `gripperValueR`，启动时调用 `/tj/control/ik_request_mux/select`（`marvin_msgs/srv/Int`，`data: 2`），退出时切回去。QP 是否接受 vla 这一路还没在真机上确认，见重定向文档第 9 节。
