# 千觉 UMI 数据重定向到本机 Skye

更新：2026-12-14。本文把 `xtac_umi_g1` 数据里的指尖 TCP 位姿，换成这台 Gento Skye（`Gento_skye_v1`，命名空间 `/tj`，ROS 域 `10`，CycloneDDS）的手部目标。TCP 的来历见 [从 Pico 追踪器到指尖](TacCap-LeRobot-TCP-state-action-zh.md)，下文沿用它的记号。

数据里没有关节角。**换装 RS00 后，采集、空跑和离线逆解直接使用 `flange_L` / `flange_R`。** 记 F 为法兰，把下文的固定变换换成 ${}^{F}T_C={}^{F}T_U\,{}^{U}T_C$，即可按相同公式从 TCP 求法兰目标。详见[法兰与 TCP 对齐](UMI-Gento-TCP-alignment-zh.md)。本文保留 U 帧推导，供核对历史数据和原厂 Apex QP 的 `left_tool` / `right_tool` 接口。后者不能直接接收法兰目标。

**当前方案：** 固定升降 0.660 m，用腰部圆心描述工作空间，初始双眼参考只取一次。用第 4 节的同一个变换对齐两手绝对 State，动作采用 N0 世界系增量。训练与客户端边界以[对齐文档第 3 节](UMI-Gento-TCP-alignment-zh.md#3-固定升降把机器人绝对-state-放回训练参考系)为准。第 3、7 节保留旧的 TCP 局部动作推导。空跑客户端和离线可达性检查见 [skye-umi-client.md](skye-umi-client.md)。未向真机发送目标。

## 记号

| 记号 | 含义 |
| --- | --- |
| W | Pico 会话世界系。原点在 XR 启动时的头显，+X 前、+Y 左、+Z 上，重力对齐 |
| Eᵢ | 第 i 集的导出系。原点在开录时的头显，+X 是当时的水平朝向，+Z 上 |
| A | 数据实际所在的那个固定系，W 或 Eᵢ |
| B | 真机 `base_link`。+X 前、+Y 左、+Z 上，`tracking_base_link` 与它重合 |
| F | 法兰 `flange_L` / `flange_R`，本机离线逆解跟踪它 |
| U | 手部帧 `left_tool` / `right_tool`，原厂 Apex QP 跟踪它 |
| C | TCP：夹指闭合时两指尖最远端端面的中心 |

${}^{A}\mathbf T_B$ 读作「B 在 A 中的位姿」，全文用列向量。

## 1 · 数据里的 TCP 是什么

录制器先把追踪器原始位姿换轴，再右乘固定安装外参：

$$
{}^{W}\mathbf T_C(k)=\mathbf G_4\,\mathbf T_{\rm raw}(k)\,\mathbf G_4^{-1}\;{}^{T}\mathbf T_C .
$$

导出的 `tcp.*` 已经做完这两步。重定向时从 `tcp.*` 起算，不再换轴，也不再乘安装外参。这个外参是手持主夹爪的标定，和机械臂无关。

**TCP 自身的三根轴。** 重定向要用到姿态，所以要知道 C 的轴朝哪里：

| C 的轴 | 物理方向 | 在夹爪模型 `eef_link` 里 |
| --- | --- | --- |
| +X | 指向指尖 | +Z |
| +Y | 指向左指 | +Y |
| +Z | 指向腕相机一侧 | −X |

两者原点相同，只差轴的叫法：${}^{\rm eef}\mathbf R_C=R_y(-90^\circ)$。只有从 URDF 的 `taccap_eef_link` 读位姿时才需要这一步。下面真机一侧直接按 C 的轴定义 TCP，数据不用换轴。

**左手有两种约定，用之前必须先分清。** 上表是右手，也是「左右同轴」约定下的左手。TacVerse 公开数据用的是另一种：

| 约定 | 谁在用 | 左手 TCP 的轴 |
| --- | --- | --- |
| 左右同轴 | PC 录制器 `xense-taccap-lerobot`（到 2026-11-30 的 main 仍是）；TacVerse 的 git 标签 `same-axes-v0` | 与上表相同：+Y 指向左指，+Z 指向腕相机 |
| `mirrored-v1` | TacVerse 2026 年 10 月以后的发布，`meta/info.json` 里有 `tcp_frame_convention` | 上表绕 +X 转 180°：+Y 指向右指，+Z 背向腕相机 |

右手在两种约定下相同。两者的换算是把 `left_tcp.r4..r6` 取负，state 和 action 都要取。按错约定去算相对运动，左手的横向和竖向位移、以及绕这两根轴的转动都会反号。判断方法见第 8 节。

核对：用右手主夹爪 URDF 的追踪器关节乘上录制器内置外参，得到的点与 `right_eef_link` 相差 0.000 mm，轴与 $R_y(-90^\circ)$ 相差 0.000°。录制器提交 `644fa4da` 的左手用的是单独测量值，与模型差 1.27 mm、0.03°，不需要修正。

**九个数怎么还原。** `tcp.x/y/z` 是位置。`tcp.r1..r3` 是旋转矩阵第一列，`r4..r6` 是第二列，第三列用叉乘补出：

$$
\mathbf a=(r_1,r_2,r_3)^\top,\quad \mathbf b=(r_4,r_5,r_6)^\top,\quad
{}^{A}\mathbf R_C=[\,\mathbf a\;\;\mathbf b\;\;\mathbf a\times\mathbf b\,].
$$

模型输出的两列不保证正交。先归一化 a，再把 b 减去它在 a 上的分量后归一化，最后叉乘。

**数据在哪个系里。** 两种系都是重力对齐的前左上，区别只在原点和朝向从哪一刻取：

| 采集方式 | `tcp.*` 所在的系 |
| --- | --- |
| PC 录制器 | W。XR 启动时冻结，换集不重设 |
| 背包版 Collector 0.4.6 起，录了头显 | Eᵢ。每集以开录时头显为原点，去掉偏航 |
| 背包版「双爪」模式 | 录制世界系，不做上述变换 |
| 背包版 Collector 0.4.6 之前 | 会话世界系。TacVerse 的样例是 0.3.16，属于这一行 |

背包版每集的锚点和 Collector 版本在 `meta/xumi_collection_devices.json`。会话世界系里的绝对位置只在同一次会话内可比，多会话数据集的分段在 `meta/sessions.json`。

**一行里有什么。** 第 k 行的 state 是第 k 次采样的 TCP，action 是第 k + 1 次采样的 TCP，TacVerse 里两者严格相等。每集最后一行的 action 重复最后的 state。两者都是 A 系里的绝对位姿，不是增量。字段名和顺序以 `meta/info.json` 为准。

## 2 · 真机上同一个 TCP 在哪

真机的 TCP 由手部帧的正解再乘一个固定偏移得到：

$$
{}^{B}\mathbf T_C={}^{B}\mathbf T_U\;{}^{U}\mathbf T_C .
$$

${}^{U}\mathbf T_C$ 是这一节要定下来的常数。两侧相同：

$$
{}^{U}\mathbf T_C=
\begin{bmatrix}\mathbf I & \mathbf p\\ \mathbf 0^\top & 1\end{bmatrix},
\qquad
\mathbf p=(0.1783,\;0,\;-0.0349)^\top\ \mathrm m .
$$

TCP 在 `left_tool` 前方 178.3 mm，再往手指偏置的一侧 34.9 mm。不补这段偏移时，手腕一转，指尖会画出半径约 18 cm 的弧。

上式对应左右同轴的数据。数据是 `mirrored-v1` 时，左手的旋转部分换成 $R_x(180^\circ)=\mathrm{diag}(1,-1,-1)$，平移不变，右手不变。这样真机左手 TCP 的轴和数据里的一致，数据本身不用改。

这个数由下面四件事合成。

**手部帧 U 的轴。** `Gento_Skye_v1.xml` 里 `flange_L` 在 `Link7_L` 的 −Y 方向 88 mm，`left_tool` 再沿法兰 +Z 向外 50 mm。右臂同结构。算出来 U 的 +X 沿工具轴向外。当前姿态下 U 的三根轴与 `base_link` 的前、左、上相差不到 8°。U 的 +X 向外，C 的 +X 指向指尖，约定相同。安装转角为 0 时两者的轴重合，旋转部分就是单位阵。模型里 `left_tool` 的四元数不是严格的 180°，带来 0.1° 的偏差，在 18 cm 处约 0.3 mm，没有计入。

**安装转角：实测为 0。** 转接件是 Ø50 mm 上四个孔，夹爪绕工具轴有四种装法。今天 16:55 手臂停在 home 附近（左臂关节角 `1.605 −1.143 −1.146 −1.528 −0.431 −0.139 0.303`），各取了一帧腕图：

| 左腕 | 右腕 |
| --- | --- |
| ![左腕](assets/umi-retarget/wrist-left-home.jpg) | ![右腕](assets/umi-retarget/wrist-right-home.jpg) |

两张图都是天花板在上、桌面在下、指尖在画面下方。腕相机的图像「上」是夹爪模型的 −X。用同一时刻的关节反馈做正解，四种装法里图像「上」在 `base_link` 中的方向是：

| 转角 | 左腕图像「上」 | 右腕图像「上」 |
| --- | --- | --- |
| 0° | `(0.11, 0.00, 0.99)`，朝上 | `(0.06, 0.00, 1.00)`，朝上 |
| 90° | 朝右 | 朝右 |
| 180° | 朝下 | 朝下 |
| 270° | 朝左 | 朝左 |

只有 0° 和画面一致。这一步能分清四种装法，分不出几度以内的偏差。

**夹爪尺寸用 RS00 的。** 本机两只从夹爪是 RobStride RS00。[整机 URDF](./urdf/Gento_Skye_v1_rs00.urdf) 使用 [Xense v0.4.1](./XTac-UMI-Description/docs/TACCAP_FLANGE_FRAMES-zh.md) 的左右独立模型，带转接件时安装面到 TCP 是 `(0.03485, 0, 0.2212578)` m（夹爪模型轴）。旧目录 `/home/nvidia/taccap_ws/src/XTac-UMI-Description` 的 v0.3.0 仍是 EL05 几何，轴向比 RS00 短 8.3 mm。

**安装面的位置。** Skye v1 左右 Link7 网格沿 −Y 的端面在 95 mm 处，比法兰帧向外 7 mm。这里把它当作转接件贴合的面。U 的原点在 138 mm 处，比这个面靠外 43 mm：

| 分量 | 算式 | 结果 |
| --- | --- | --- |
| 沿 U 的 +X | 221.26 − 43 | 178.3 mm |
| 沿 U 的 −Z | 手指偏置 34.85 | 34.9 mm |

2026-12-13 实测 Link7 端面到闭合指尖最远端为 221.3 mm，与模型一致。侧向 34.9 mm 仍是模型值。

**为什么对齐 TCP 而不是法兰。** 主夹爪和 RS00 从夹爪长度不同，法兰对法兰会让指尖沿工具轴差 8.3 mm。按各自的 TCP 对齐时，两者腕相机视点相对指尖的位置只差约 0.08 mm。按夹爪模型轴表示，从 `*_camera_optical_link` 原点指向 EEF 的向量分别是主爪 `(0.059425, 0, 0.116722)` m、RS00 `(0.059500, 0, 0.116708)` m。v0.4.1 的视点已在 `*_camera_link` 前方 25.7 mm，不再额外补偿。

本目录 `urdf/Gento_Skye_v2_920_taccap.urdf` 不能用来读这个常数。它是 v2_920 的臂，本机配置是 `Gento_skye_v1`；夹爪几何是 EL05；并且它把夹爪的 +Z 装在了 Link7 的 +Z 上，也就是 Joint7 的转轴方向，和上面腕图测到的指向差 90°。

## 3 · 路线 A：相对当前 TCP

这是历史方案，仅作对照。局部动作本身不依赖数据世界系到 `base_link` 的标定，但绝对 State 仍要对齐。

**训练标签。** 第 k 行的 state 给出当前 TCP，往后 H 行的 action 给出之后 H 步的 TCP。把它们写成当前 TCP 自身坐标系里的位姿：

$$
\Delta\mathbf T_{k,j}=\bigl({}^{A}\mathbf T_C(k)\bigr)^{-1}\,{}^{A}\mathbf T_C(k+j),\qquad j=1,\dots,H .
$$

上式里的 ᴬT_C(k+j) 取自第 k + j − 1 行的 action。只在同一集内配对，到集尾就截断。相对位姿 ΔT 仍按「位置加旋转矩阵前两列」写成九个数。六个 r 不能逐项相减。

不管数据在 W 还是 Eᵢ，这一步的结果相同：两个系之间只差一个固定刚体变换 M，它在求逆时消掉：

$$
\bigl(M\,T(k)\bigr)^{-1}\,M\,T(k+j)=T(k)^{-1}\,T(k+j).
$$

人站在哪里、XR 有没有重启，都不影响标签。

**部署。** 每个动作块开始时读一次真机当前的手部帧，把模型输出的 H 个 $\Delta\mathbf T_j$ 都接在这一个锚点上：

$$
{}^{B}\mathbf T_U^{\rm 目标}(j)=
{}^{B}\mathbf T_U(\text{当前})\;{}^{U}\mathbf T_C\;\Delta\mathbf T_j\;\bigl({}^{U}\mathbf T_C\bigr)^{-1}.
$$

- 锚点用实测正解，不用上一块的目标。这样跟踪误差不会一块一块累积。
- 左右手各算各的。两只手之间的相对位姿不在标签里。
- 夹爪开度是绝对量，不做相对：`gripper.pos` 直接作为目标。
- 位移单位是米，不乘遥操作里手部的 1.4 倍缩放。那个系数只用于头显遥操作。

**这条路线不保证的事。** 标签只描述 TCP 相对自己的运动。开始时真机 TCP 相对桌面和物体的位置、朝向，要和示范开始时人手的情况接近，腕图才落在训练分布里。

## 4 · 路线 B：名义对齐的绝对位姿

整集离线回放、检查可达范围、或者想让 state 里保留绝对 TCP 时用这条。它需要基座系到数据系的变换 ᴮT_A。千觉数据不是对着这台机器采的，没有这个标定，只能取一个名义值。

A 和 B 都重力对齐，所以未知的只有绕竖直轴的偏航 ψ 和平移 d：

$$
{}^{B}\mathbf T_A=
\begin{bmatrix}R_z(\psi) & \mathbf d\\ \mathbf 0^\top & 1\end{bmatrix},
\qquad
{}^{B}\mathbf T_U^{\rm 目标}(k)={}^{B}\mathbf T_A\;{}^{A}\mathbf T_C(k)\;\bigl({}^{U}\mathbf T_C\bigr)^{-1}.
$$

若采集与机器人作业前向一致，可先假定 ψ 为 0，否则应标定偏航。d 有两种取法：

| 取法 | d | 适用 |
| --- | --- | --- |
| 头对头 | `eyes_link` 在 `base_link` 中的位置。升降 0.66 m 时是 `(0.247, 0, 1.750)` | 数据在 Eᵢ 系，原点就是头显 |
| 手对手 | 让第 0 帧双手 TCP 的中点落在真机当前双手 TCP 的中点 | 没录头显，或只想看轨迹形状 |

头对头只取机器人初始化时的 `eyes_link` 位置和水平前向，不随头、腰运动刷新。`eyes_link` 与双鱼眼真实光心中点之间的偏差待标定。若模型保留会话系 W，按选定参考集的 `head.*` 位置和偏航构造固定 D，把头显偏移合入 $M=P D^{-1}$；不能只在推理时改成每集 Eᵢ。若训练数据已经是 Eᵢ，不要重复补偿。

**翻页任务反例：** 直接把 W 放在双眼位置与补偿头显位置、偏航是两种不同放置。后者算得第一帧双手中点离地 124.37 cm，但 5 集首帧均未解出双臂姿态。见[测试范围、旧图 100 cm 的来源及当前结论](UMI-Gento-TCP-alignment-zh.md#4-翻页任务从旧图到双眼对齐)。两者都不是实机标定。

当前姿态下真机 TCP 相对 `eyes_link`：左 `(0.53, 0.22, −0.72)` m，右 `(0.55, −0.24, −0.69)` m。拿数据第 0 帧的 `tcp.x/y/z` 比一下，就知道人手起点和真机 home 差多远。头对头时，真机眼睛到桌面的高度要和采集者头显到桌面的高度接近，桌面才落在同一处；这个高度靠升降调。

名义对齐不是标定。它可以用来回放和看可达性，不能指望接触位置准到厘米以内。

## 5 · 发到真机

| 内容 | 话题 | 类型 | 写法 |
| --- | --- | --- | --- |
| 左手目标 | `/tj/control/ik_request/vla` 的 `left_hand_pose` | `marvin_msgs/IKRequest` | ${}^{B}\mathbf T_U^{\rm 目标}$，`available[0] = true` |
| 右手目标 | 同消息的 `right_hand_pose` | 同上 | `available[1] = true` |
| 其余 9 个槽 | 同消息 | 同上 | `available[2..10]` 保持 false，躯干、头、骨盆、肘、腿不动 |
| 切换来源 | 服务 `/tj/control/ik_request_mux/select` | `marvin_msgs/srv/Int` | 请求 `data: 2`（0 idle，1 teleop，2 vla，3 replay）。本机安装的 `marvin_msgs` 里 `Int` 只有服务定义，没有同名消息 |
| 左夹爪 | `/tj/control/gripperValueL` | `std_msgs/Float32` | `1 - gripper.pos` |
| 右夹爪 | `/tj/control/gripperValueR` | 同上 | 同上 |

- **坐标系。** `header.frame_id` 写 `tracking_base_link`，Skye 上它和 `base_link` 重合。手任务相对躯干，QP 自己把目标写成 $\mathbf T_{\rm torso}^{-1}\mathbf T_{\rm world}$，发布端不要再乘一次。`joint_state` 字段 QP 不读。
- **四元数顺序。** `geometry_msgs/Pose` 是 `x, y, z, w`。千觉代码里是 `w, x, y, z`。
- **当前手部帧从哪读。** `/tj/info/eef_left`、`/tj/info/eef_right`，坐标系 `base_link`。已安装的 `skye_v1/robot_param.yaml` 写明 `eef_name_left: left_tool`。这两个话题由 `teleop_manager_v2` 发布，它没起来时没有数据。那时用 `/tj/info/joint_feedback` 自己做正解：q 依次是 `body_positions` 前 3 个、`head_positions` 前 2 个、`arm_positions` 的左 7 个和右 7 个，模型是 `/opt/kernelmind/apex/install/marvin_description/share/marvin_description/mjcf/Gento_Skye_v1/Gento_Skye_v1.xml`。第 2 节的数就是这样算的。
- **节拍。** vla 这一路不经过头显，也没有 0.35 m 的挂接距离。QP 要求请求新鲜、关节反馈新鲜、机器人可动、上电后的 `go_home` 已完成。重建文档里请求超时默认 0.2 s，这个数没有从本机二进制里读出来。数据是 30 Hz，两拍之间要插值并持续发布。
- **夹爪。** `gripperValue` 是扳机，`0` 松开、`1` 扣紧，驱动里 `opening = 1 - trigger`，所以 `gripper.pos`（`0` 闭、`1` 开）要取一次补。用 `/taccap/{side}/motor/opening`（`0` 闭、`1` 开）核对方向。夹爪话题由 `taccap-skye-teleop` 订阅，这个服务要在跑。

## 6 · 观测和状态

训练输入和部署输入用同一套量。

| TacVerse 的键 | 内容 | 本机 |
| --- | --- | --- |
| `observation.images.{side}_wrist` | 640×480，鱼眼，未校正 | `/taccap/{side}/wrist/image_raw` |
| `observation.images.{side}_tactile_{left,right}` | 宽 700 × 高 400，`rectify` 输出，不减参考帧 | `/taccap/{side}/tactile_{left,right}/image_rect` |
| `{side}_gripper.pos` | 归一化开度，`0` 闭、`1` 开 | `/taccap/{side}/motor/opening` |
| `{side}_tcp.*` | TCP 位姿 | 见下 |
| `observation.tactile.*.marker2d`、`force_resultant` | 离线算的标记点和合力 | 见第 8 节 |

PC 录制器的键名不同（`wrist_cam`、`tactile_left`、`tactile_right`），内容相同。

**指尖图的朝向和尺寸。** 数据里是横图，700 宽、400 高。本机 `image_rect` 是竖图，验收用的快速配置是 200×350。喂给模型之前要转成横图并缩放到同一尺寸。转 90° 的方向还没有对着实际画面核对过。

**夹爪开度。** 两边都是各自行程上的归一化值，这里直接对应。样例里主夹爪全开是 1.145 rad（左）和 1.209 rad（右），本机从夹爪是 1.163 rad 和 1.176 rad。同一个归一化值对应的指尖间距是否相同，没有量过。

**state 里的 TCP。** 保留 A 系绝对位姿。用第 4 节的固定 $M={}^BT_A$ 把实测 TCP 左乘 $M^{-1}$ 后交给策略。服务器返回的 A 系绝对目标再左乘 M，换回 B 系做法兰 IK。TacVerse 的会话世界原点不一定在第 0 帧头显，不要直接减掉 `eyes_link`。优先核对工作台与任务物体；未标定的手对手或头对头只用于离线对照。

**头部图像。** `head_left`、`head_right` 是 Pico 头显双目。本机头部是 GMSL 鱼眼（`/camera/left_eye/image_h264`、`/camera/right_eye/image_h264`），视角和畸变不同。训练时去掉这两路，或者另采少量本机图像再微调。`head.*` 位姿是人头，不发给真机。

指尖 `image_rect` 加腕部这一套，就是 2026-12-11 按千觉录制格式做过的验收：推理关闭，四指 `image_rect` 约 52 Hz，双腕 30.083 Hz。见 [tactile-28-topics.md](tactile-28-topics.md)。

## 7 · 参考实现

以下是旧路线 A 的局部动作对照代码，`tool_targets` 不是当前 N0 世界系动作解码器。只依赖 NumPy。自检结果：

- 绕 +Z 转 90° 得到 `r1..r6 = (0, 1, 0, −1, 0, 0)`，与 TCP 文档的验算一致。
- 给数据套上任意刚体变换 M 后，真机目标与 `M·T(k+j)` 的最大差是 `9e-16`。
- 纯转动 30° 时 TCP 位置不动，手部帧原点移动 94 mm。
- 同一段左手运动分别按两种约定写出来，算出的手部目标完全相同。
- 把 `left_tcp.r4..r6` 取负，与右乘 $R_x(180^\circ)$ 逐位相等。

```python
import numpy as np

# left_tool / right_tool -> TCP 的平移，两侧相同。见第 2 节。
TCP_OFFSET = (0.1783, 0.0, -0.0349)
RX180 = np.diag([1.0, -1.0, -1.0])


def tool_T_tcp(side, convention):
    """convention 取 "same-axes" 或 "mirrored-v1"，以数据的 meta/info.json 为准。"""
    T = np.eye(4)
    T[:3, 3] = TCP_OFFSET
    if side == "left" and convention == "mirrored-v1":
        T[:3, :3] = RX180
    return T


def left_is_mirrored(left_tcp9):
    """left_tcp9 是 (N, 9) 的左手 TCP。腕相机朝上握持时，+Z 朝下就是 mirrored-v1。"""
    s = np.asarray(left_tcp9, float)
    return float(np.median(s[:, 3] * s[:, 7] - s[:, 4] * s[:, 6])) < 0.0


def pose9_to_T(p9):
    """x y z r1..r6 -> 4x4。r1..r3 是第一列，r4..r6 是第二列。"""
    p9 = np.asarray(p9, float)
    a, b = p9[3:6].copy(), p9[6:9].copy()
    a /= np.linalg.norm(a)
    b -= a * (a @ b)
    b /= np.linalg.norm(b)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = a, b, np.cross(a, b), p9[:3]
    return T


def T_to_pose9(T):
    return np.concatenate([T[:3, 3], T[:3, 0], T[:3, 1]])


def relative_chunk(state9, actions9):
    """训练标签。state9 是第 k 行的 TCP，actions9 是第 k 到 k+H-1 行的 action。"""
    inv = np.linalg.inv(pose9_to_T(state9))
    return np.stack([T_to_pose9(inv @ pose9_to_T(a)) for a in actions9])


def tool_targets(base_T_tool_now, rel9, side, convention):
    """部署。base_T_tool_now 是块开始时 left_tool 或 right_tool 的正解。"""
    X = tool_T_tcp(side, convention)
    base_T_tcp = base_T_tool_now @ X
    inv = np.linalg.inv(X)
    return [base_T_tcp @ pose9_to_T(d) @ inv for d in rel9]
```

## 8 · TacVerse 公开数据核对

2026-12-11 看的是样例 [`TacVerse/xtac-umi-g1-stack-three-blocks`](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-stack-three-blocks) 和总说明 [`TacVerse/TacVerse`](https://huggingface.co/datasets/TacVerse/TacVerse)。本机连不上 `huggingface.co`，走的是 `hf-mirror.com`。只读了 `meta/` 下的文件，逐帧的 parquet 没有读：本机 Python 没有 parquet 读取库。下面的姿态数字来自 `meta/stats.json` 的均值。

**格式。** LeRobot v3.0，`robot_type: xtac_umi_g1`，30 fps，10 集 6990 帧。`action` 和 `observation.state` 各 29 维，顺序是左手 TCP 9 维、左开度、右手 TCP 9 维、右开度、头显位姿 9 维。没有头部视角的任务是 20 维。数据来自手持夹爪，和任何机械臂无关。

**与重定向有关的元数据。**

| 字段 | 值 | 含义 |
| --- | --- | --- |
| `info.json` 的 `tcp_frame_convention` | `mirrored-v1` | 左手 TCP 的轴是右手约定绕 +X 转 180° |
| `taccap_extrinsics.json` 的 `poses_are_ee` | `true` | `tcp.*` 已经是 TCP，不是追踪器 |
| 同文件 `legacy_extrinsics`、`legacy_world_pose` | `false` | 不是旧版外参或旧版世界系 |
| `xumi_collection_devices.json` 的 Collector 版本 | `0.3.16` | 早于 0.4.6，位姿在会话世界系，没有换到每集头显系 |
| `observation.tracker_confidence` | 全程 `1.0` | 这个样例没有追踪丢失 |

左手约定核对了两遍。一是外参：样例里左手的追踪器外参四元数，等于左右同轴的那一个右乘 $R_x(180^\circ)$，右手的与同轴约定完全相同。二是统计：左手 TCP 的 +Z 在世界竖直方向的分量是 −0.94，右手是 +0.92。

**怎么判断手里的数据是哪种约定。** 先看 `meta/info.json` 有没有 `tcp_frame_convention`。没有这个字段时用第 7 节的 `left_is_mirrored`。把两个来源的数据混在一起训练之前，先统一成一种。

**人手的姿态和真机 home 差得远。**

| 量 | 样例均值 | 真机当前（home 附近） |
| --- | --- | --- |
| TCP 在头显或眼睛前方 | 0.24 m（左）、0.27 m（右） | 0.53 m、0.55 m |
| TCP 在头显或眼睛下方 | 0.37 m | 0.72 m、0.69 m |
| 双手 TCP 间距 | 0.11 m | 0.46 m |
| 工具轴朝向 | 两只手向内对指：右手左偏 52°，左手右偏 34°，都下俯约 20° | 都朝正前，下俯 4° 到 6° |
| 头 | 下俯 48° | 头关节在 0 |

头显不在世界原点：均值是 `(0.18, 0.16, −0.44)` m。所以路线 B 的头对头必须用 `head.*` 换算，不能把世界原点当成头。

这带来两个后果。第一，跑这类任务之前，真机要先到一个接近示范的起始姿态：双爪向内、相距十几厘米、略下俯。从 home 直接开始，腕图不在训练分布里。第二，头对头会把 TCP 放到 `base_link` 的 `(0.49, 0.08, 1.38)` 和 `(0.51, −0.03, 1.38)` 附近，离躯干前方只有约 0.3 m。这个位置能不能到还没有做逆解检查，做不到就改用手对手。

**离线算的触觉量。** 每根指尖除了 `rectify` 视频，还有用 `xensesdk` 2.3.2 离线算出的 `marker2d`（35×20 个标记点的像素坐标）和 `force_resultant`（合力和合力矩）。参考帧是每集里该手夹爪第一次张开到 0.06 以上的那一帧。本机驱动的力推理用的是开机时的参考帧，两者不是同一个基准。

- 模型只用 `rectify` 图像和腕图时，本机不需要开力推理，就是已经验收过的那一套（四指约 52 Hz）。
- 模型要用 `marker2d` 或 `force_resultant` 时，本机要开推理，四指帧率会随负载掉到 22 到 32 Hz，并且要按同样的规则重取参考帧。建议先不用这两项。

## 8.1 · 自己录的 hello（2026-12-13 读过逐帧）

路径是 `6.6.7.134:/home/holdon/Projects/qianjue/data/hello/taccap-g1-hello-261119`。任务名是 `test`。2 集，581 帧和 1510 帧，共 2091 帧，30.00 Hz（帧间隔 33.33 ms）。

| 项 | 值 |
| --- | --- |
| `robot_type` | `bi_taccap_gripper`。没有头显图像，也没有 `head.*` |
| `tcp_frame_convention` | `mirrored-v1`，和 TacVerse 公开数据相同 |
| state / action | 20 维，顺序与 TacVerse 的前 20 维一致：左手 TCP 9 维、左开度、右手 TCP 9 维、右开度 |
| 图像 | 两腕 480×640，四指 400×700。没有 `marker2d`、`force_resultant` |
| 采集 | 背包版 Collector `0.4.7`，`world_frame: recorded`。开录检查是 `no_head_frame`，所以没有换到每集头显系 |
| `poses_are_ee` | `true`。`tcp.*` 已经是指尖，不要再乘 `taccap_extrinsics.json` 里的追踪器外参 |
| 夹爪全开 | 左 1.161 rad，右 1.178 rad。本机从夹爪是 1.163 rad、1.176 rad |

左手约定和字段对得上。左手 TCP 的 +Z 在世界竖直方向的中位数是 −0.95 和 −0.98，右手是 +0.98 和 +0.99。外参文件里存的四元数仍是左右同轴的 CAD 值；镜像是写 `tcp.*` 时做的，读数据时不要再绕 X 转 180°。

除每集最后一帧外，`action` 与下一帧 `state` 逐位相等。最后一帧的 action 不是把该帧 state 再抄一遍，两者相差最多 4.5 mm（第 0 集）和 1.9 mm（第 1 集）。训练时丢掉每集最后一帧。

两集的起点不在同一个世界系里。第 0 集左手起点是 `(0.41, 0.20, −0.45)` m，第 1 集是 `(0.26, 0.09, −0.42)` m。绝对坐标不能跨集合并，路线 A 不受影响。没有 `head.*`，路线 B 的头对头做不了，只能手对手。

运动幅度比公开样例小，也比真机 home 的双手间距近一些：

| 量 | 第 0 集 | 第 1 集 |
| --- | --- | --- |
| 起点双手间距 | 0.31 m | 0.30 m |
| 全程双手间距 | 0.055–0.39 m | 0.035–0.42 m |
| 左手活动范围 | 9 × 17 × 31 cm | 8 × 16 × 20 cm |
| 右手活动范围 | 14 × 31 × 34 cm | 14 × 30 × 44 cm |
| 线速度 99 分位 | 0.47 m/s、0.42 m/s | 0.24 m/s、0.66 m/s |
| 工具轴偏航中位 | 左 −6°，右 +40° | 左 −14°，右 +22° |

第 1 集右手有 11 步的单帧位移超过 3 cm：第 1343 帧之后一步（44.77 s，6.7 cm），第 1365–1377 帧之间十步（45.50–45.90 s），最大一步 12.9 cm，合 3.87 m/s，位置来回折返。这 11 步里只有 2 步伴随右手 `tracker_confidence` 从 2 回到 1，其余 9 步的 confidence 一直是 1，所以按 confidence 筛不掉，要按单帧位移筛。其余帧的 99 分位角速度是 82–152 °/s。左手 confidence 有 436 帧是 2、16 帧是 3，右手 4 帧是 2，其余是 1。这份文件没有写 confidence 的等级含义。

## 9 · 上真机之前

1. Link7 端面到闭合指尖最远端，2026-12-13 量得就是 221.3 mm，`TCP_OFFSET` 的第一个分量保持 0.1783 m。
2. 让手部目标只绕 TCP 转动，看指尖是否原地不动。这一步同时检验偏移和安装转角。
3. 在仿真里按路线 B 回放几集，看 `left_tool` / `right_tool` 的目标是否都可达，并统计数据里 TCP 的最大线速度和角速度。人手可能比这台臂快。
4. 确认 vla 源能通。文档写明重建版的 `ik_source_selected` 只放行下标 1（teleop）。先不发目标，只调用切换服务，看 `/tj/info/ik_request_mux/active_source` 是否变成 `2`。已安装的 `teleop_skye_v1.launch.py` 给 `qp_controller` 的参数里有 `teleop_ik_source_index: 1` 和 `require_vr_connected_for_teleop: True`，vla 源是否被放行仍要实测。
5. 第一次发目标时用零位移（$\Delta\mathbf T=\mathbf I$），手臂应当不动。
6. 核对左手约定：让左手目标沿数据里的 TCP +Y 走几厘米。`mirrored-v1` 下指尖应当朝右指一侧移动，左右同轴下朝左指一侧。
7. 定一个接近示范的起始姿态，并确认它可达、不碰躯干。见第 8 节的姿态对比。

## 依据

| 内容 | 位置 |
| --- | --- |
| TCP 的算法、世界系、行配对 | [TacCap-LeRobot-TCP-state-action-zh.md](TacCap-LeRobot-TCP-state-action-zh.md) |
| 追踪器换轴、右乘安装外参 | `xense-taccap-lerobot` 提交 `644fa4da`：`teleoperators/pico4/tracker.py`、`robots/taccap_gripper/ee_transform.py` |
| 世界系与每集导出系 | `XTac-UMI-G1-Docs` 的 `docs/common/coordinates.md` |
| `mirrored-v1`、state 与 action 的定义、会话世界系 | [`TacVerse/TacVerse`](https://huggingface.co/datasets/TacVerse/TacVerse) 说明的 5.2 到 5.4 节 |
| 样例的字段、外参、设备版本、统计 | [`TacVerse/xtac-umi-g1-stack-three-blocks`](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-stack-three-blocks) 的 `meta/info.json`、`taccap_extrinsics.json`、`xumi_collection_devices.json`、`stats.json` |
| RS00 从夹爪的 EEF、腕相机位置 | [v0.4.1 坐标系说明](./XTac-UMI-Description/docs/TACCAP_FLANGE_FRAMES-zh.md)、[整机装配](./urdf/Gento_Skye_v1_rs00.urdf.xacro) |
| TCP 轴与 `eef_link` 的关系、追踪器帧 | [v0.4.1 的 scripts/_frames.py](./XTac-UMI-Description/scripts/_frames.py) |
| Skye 手部帧、`eyes_link` | `/opt/kernelmind/apex/install/marvin_description/share/marvin_description/mjcf/Gento_Skye_v1/Gento_Skye_v1.xml` |
| 末端帧名 | `/opt/kernelmind/apex/install/marvin_teleop/share/marvin_teleop/config/skye_v1/robot_param.yaml` |
| 手任务 | `marvin_qp_controller/config/skye_v1/ik_tasks.yaml` |
| `IKRequest` 的 11 个槽、mux、超时 | `gento-apex-reverve-everything/docs/architectures/appendix/IKRequest_QP.md`、`docs/components/ROS.md` |
| 末端正解话题 | `gento-apex-reverve-everything/docs/architectures/appendix/FK.md` |
| 夹爪开合方向 | [gento-skye-teleop.md](gento-skye-teleop.md) |
