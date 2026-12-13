# skye_umi_client：空跑客户端和离线可达性

日期：2026-12-13。这个包把 [千觉 UMI 重定向](umi-retarget.md) 里的公式做成了能跑的程序。当前版本只读、只算、只打印，没有发布器，也没有服务客户端，不会给真机发目标。

公式、`TCP_OFFSET`、`mirrored-v1` 和路线 A 的推导都在重定向文档里，这里不重复。

## 包在哪

源码在 `/home/nvidia/taccap_ws/src/skye_umi_client`，已经用 `colcon build --symlink-install` 装进同一个工作区。

| 文件 | 做什么 |
| --- | --- |
| `skye_umi_client/retarget.py` | 20 维 TCP 状态和 `left_tool` / `right_tool` 互转。`convention` 取 `same-axes` 或 `mirrored-v1` |
| `skye_umi_client/kinematics.py` | 用 pinocchio 读 `Gento_Skye_v1.xml`，做双手正解，以及「限位内能不能到」的逆解 |
| `skye_umi_client/dry_run_node.py` | ROS 2 节点 `dry_run`。读真机状态，可选地问策略服务器，打印会不会执行 |
| `skye_umi_client/check_reachability.py` | 离线程序 `check_reachability`。把一份 LeRobot 数据集的手部轨迹摆到 `base_link` 里，逐帧看臂够不够 |
| `test/test_retarget.py` | 重定向和逆解的自检，11 项 |

重定向文档第 7 节的参考代码和 `retarget.py` 是同一套公式。

## 和谁配合

| 对方 | 作用 | 现在的位置 |
| --- | --- | --- |
| 重定向文档 | 常数和约定的依据。`convention` 必须等于训练数据 `meta/info.json` 里的 `tcp_frame_convention` | [umi-retarget.md](umi-retarget.md) |
| Apex 控制栈 | 提供 `/tj/info/joint_feedback`（`marvin_msgs/Jointfeedback`）。空跑只订阅，不往 `/tj/control/*` 发 | 2026-12-13 下午没有在跑，只有 `/tj/info/ik_request_mux/active_source` |
| `taccap-skye-teleop` | 提供 `/taccap/{left,right}/motor/opening`（`std_msgs/Float64`，0 闭合、1 张开）。接策略时还要两路腕图 `/taccap/{side}/wrist/image_raw`（`bgr8`） | 服务在跑，但是 MCU 模式，没有腕图话题 |
| 策略服务器 | 4090 上的 Xense openpi 分支。输入 `state`（20 维 float32）、`images.left_wrist` / `right_wrist`（`uint8`，3×224×224）、`prompt`；输出 `actions`，形状 `(N, 20)`，是当前 TCP 系里的绝对目标 | `holdon@6.6.7.134`，仓库 `/home/holdon/Projects/xense-openpi-tactile-tianji`，端口 8000。2026-12-13 没有在服务 |
| 本机 openpi 客户端库 | `dry_run` 用它的 WebSocket 和图像缩放。系统 Python 没有 `websockets` 16 和 `msgpack` | `/home/nvidia/Projects/openpi_tj_data_collector` 的 `packages/openpi-client` 和 `vla_client/.pydeps`。这个目录不能挪 |
| 机器人模型 | pinocchio 加载已安装的 MJCF。关节顺序是腰 3、头 2、左臂 7、右臂 7 | `/opt/kernelmind/apex/install/marvin_description/.../Gento_Skye_v1/Gento_Skye_v1.xml` |
| parquet | 只有 `check_reachability` 需要，装在独立环境里，不碰系统 Python | `/tmp/parquet-venv`（pyarrow 25.0.1）。`/tmp` 重启会丢，要重装 |

ROS 域是 `10`，中间件是 CycloneDDS。两个程序的话题名都写死了 `/tj` 和 `/taccap`，不靠节点命名空间。

训练侧要开路线 A：Xense 分支里的 `use_relative_pose_actions` 为真，`use_delta_cartesian_actions` 为假。服务器在推理时把相对动作乘回客户端发去的当前 TCP，返回的已经是绝对 20 维。`hello` 和 TacVerse 样例都是 `mirrored-v1`。这个分支自己不处理 `mirrored-v1`，左手那 180° 是客户端在 `tool_T_tcp` 里做的。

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

## 空跑节点

不接服务器时，每秒打印策略会收到的 20 维状态：两只手的 TCP 在 `base_link` 里的位置，和两只夹爪的开度。关节反馈或开度超过 0.5 秒没有新消息就只报缺什么。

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
| `policy_host` | 空 | 空着就不连服务器，只打印状态 |
| `policy_port` | 8000 | |
| `prompt` | 空字符串 | 原样发给服务器 |
| `max_step_m` | 0.03 | 一步 TCP 平移超过它就拒绝 |
| `max_step_deg` | 8 | 一步 TCP 转角超过它就拒绝 |

`convention` 填错不会报错，左手的左右和上下会反，日志里照样是 `would send`。上真机前用重定向文档第 9 节的「左手沿 TCP +Y 走几厘米」核对。

2026-12-13 用隔离域 77 的假关节、假腕图，加一个本机模拟服务器（按路线 A 回放 `hello` 第 0 集前 30 帧）跑通过：打印的起始 TCP、块末端 TCP、开度范围和数据一致，30 个目标全部可达。真实关节反馈和 4090 上的服务器还没接过。

## 离线可达性

不启动 ROS。读一份 LeRobot 数据集（`meta/info.json` 加 `data/chunk-*/file-*.parquet`，状态 20 维或 29 维；29 维时丢掉末尾 9 维头部位姿），把每集第一帧双手 TCP 的中点平移到 `base_link` 的 `(x, 0, z)`，腰和头保持 home，逐帧做逆解。

```bash
PYTHONPATH=/tmp/parquet-venv/lib/python3.10/site-packages:$PYTHONPATH \
  ros2 run skye_umi_client check_reachability /path/to/dataset --x 0.50 --z 1.10
```

不给 `--x`、`--z` 时，先在 x 0.35–0.90 m、z 0.70–1.40 m 的格子上用每 10 帧抽一帧扫一遍（约 3 分钟），再取四周也都高的那一格做逐帧检查。两个参数要一起给。

「到位」表示找到了限位内的关节解。「没到位」只表示这个求解器从上一帧接着走没有找到；换一个臂的构型可能到得了。单帧 TCP 位移超过 30 mm 的步会单列出来，并且不计入关节速度。速度上限 3.14 rad/s 取自 `marvin_qp_controller` 的 `skye_v1/velocity_limits.json`。

没有检查的部分：自碰撞、两只夹爪互碰、和桌子的碰撞，腰（固定在 home），以及 Apex 的 QP 控制器拿到同样目标后的表现。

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
