# 从 Pico 追踪器到指尖：TacCap 的 TCP 位姿怎么算？

**Pico 测到追踪器，训练数据记录指尖 TCP。** 两者之间隔着一个固定的安装偏移。先按追踪器的朝向旋转这个偏移，再加上追踪器的位置，就得到指尖的位置。朝向则单独合成，再取旋转矩阵的前两列，写成 `tcp.r1` 到 `tcp.r6`。

本文按[千觉文档 v0.5.0](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/common/coordinates/)（页面 v0.1.4）写两条采集路径。PC 版是 [`xense-taccap-lerobot` 0.1.6](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/pc/recording/)，直接把 TCP 写入 LeRobot。背包版是 XTac UMI Collector 0.5.0：原始 XHE 只记追踪器，V1 导出才写成 TCP。腕相机提供观测图像，两条路径都不用腕相机 SLAM 计算 TCP。安装外参取当前主线 [`ee_transform.py`](https://github.com/XenseRobotics-AI/xense-taccap-lerobot/blob/main/src/lerobot/robots/taccap_gripper/ee_transform.py)。背包 Collector 不开源；背包侧能核对的是公开文档、XHE 字段和 V1 导出结果。PC 侧的换轴和右乘外参可以对照本机源码。

## 先读懂一个符号：谁在谁的坐标系里？

全文使用**列向量**。先看这两个记号：

$$
{}^{A}\mathbf T_B, \qquad {}^{W}\mathbf p_C(k).
$$

第一个读作“**B 在 A 中的位姿**”：它能把一个点在 B 系的坐标转换成 A 系坐标。第二个读作“第 k 次采样时，TCP 原点 C 在世界系 W 中的位置”。

| 标记的位置 | 如何读 |
| --- | --- |
| 左上标 A | 用哪套轴表达。S 是截图中的 Stage，W 是采集世界系，Eᵢ 是第 i 集的导出系，B 是机械臂基座。 |
| 右下标 T、C、H | 描述谁。T 是追踪器，C 是 TCP，H 是头显。粗体 **T** 才表示变换矩阵。 |
| 括号 (k)、(k + 1) | 当前、下一次采样。安装外参是常量，不带采样编号。 |
| r₁ 至 r₆ | 下标是旋转编码的**分量编号**，不是帧号。对应真实字段名 `tcp.r1` … `tcp.r6`。 |

刚体变换的左上角是旋转矩阵，右上角是位置列向量（米）。下面第一式写出矩阵结构，第二式用它把同一个点从 B 系换到 A 系：

$$
{}^{A}\mathbf T_B =
\begin{bmatrix} {}^{A}\mathbf R_B & {}^{A}\mathbf p_B \\ \mathbf 0^\top & 1 \end{bmatrix},
\qquad
\begin{bmatrix}\mathbf u_A\\1\end{bmatrix}
= {}^{A}\mathbf T_B \begin{bmatrix}\mathbf u_B\\1\end{bmatrix}.
$$

连乘时看中间的坐标系：从 C 到 B，再从 B 到 A，合起来就是从 C 到 A。

$$
{}^{A}\mathbf T_B\,{}^{B}\mathbf T_C={}^{A}\mathbf T_C.
$$

## 1 · 世界坐标系怎样定义？

两边对外公布的世界轴相同：右手系，重力对齐，+X 前、+Y 左、+Z 上。差别在**什么时候建系**，以及训练文件里最终用哪一套原点。[坐标系](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/common/coordinates/) · [启动与坐标系对齐](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/common/pico4/)

| 轴 | 公布的世界系 |
| --- | --- |
| 原点 | 建立或重置那一刻的头显位置 |
| +X | 头显前向，沿前部相机安装面法线 |
| +Y | 左 |
| +Z | 上，重力对齐 |

### PC 版：XR 启动时冻结

让头显朝机器人的正前方，再启动 **XTac UMI XR**。启动瞬间确定会话世界系 W：原点在当时的头显位置。之后人走动、转头，世界系不跟着动。想重复轴向要固定启动朝向。同一数据集里不要重启 XR；重启后原点和方向都会变，数据里看不出异常，之后的数据当作新会话。

PC 录制器 0.1.6 把 `tcp.*` 和 `head.*` 直接写在这套 W 里。开新一集不重设原点。

### 背包版：每次开录重置

按下开始录制后，背包让头显以这一帧为准，按重力方向重置世界坐标系。重置失败会拒绝开录。之后人转头、走动，这套系不跟着动。下一条录制再重置一次，所以每条录制各有自己的 \(W_i\)，彼此不保证相同。采集期间重启 XTac UMI XR 不影响已经按条重置过的数据。开录时面朝作业区正前方，那一刻头显的水平朝向就是这条录制的前向。

重置后，Pico 只把朝向和高度归零，水平位置仍可能残留几厘米到几十厘米。原始记录里，第 0 帧头显不一定正好在 `(0, 0, 0)`。

背包的世界系分两层，读文件时先看手里是哪一种：

| 文件 | 参考系 |
| --- | --- |
| 原始 XHE、回放、实时视图 | 这条录制自己的 \(W_i\) |
| Collector 0.4.6 起的 V1 导出，且录了头显 | 第 i 集导出系 Eᵢ，见第 2 节 |
| 「双爪」模式，无头显位姿 | 导出不做 Eᵢ 变换，沿用 \(W_i\) |
| Collector 0.4.6 之前的导出 | 会话世界系。TacVerse 样例 Collector 0.3.16 属于这一行 |

![启动时建立世界系，之后头显可以移动](./figures/taccap-pose/world-frame-v2.png)

### Pico 原始轴怎样换到世界系

Pico SDK 的原始轴是 X 右、Y 上、Z 朝向使用者。PC 录制器按序列号读取原始位姿，将四元数顺序从 `xyzw` 重排成 `wxyz`，再把原始轴映射为前、左、上。对位置，这一步是 (x, y, z) → (−z, −x, y)；对完整位姿，代码同时转换参考轴和设备本体轴：

$$
\mathbf G_3 =
\begin{bmatrix}0&0&-1\\-1&0&0\\0&1&0\end{bmatrix},
\quad
\mathbf G_4=\operatorname{diag}(\mathbf G_3,1),
\quad
{}^{W}\mathbf T_T(k)=\mathbf G_4\,\mathbf T_{\rm raw}(k)\,\mathbf G_4^{-1}.
$$

头显位姿用同一套 \(G\)。这是软件的轴约定转换，不是基座标定。已经读取导出的 `tcp.*` 时不要再转换一次。[追踪器读取与换轴代码](./xense-taccap-lerobot/src/lerobot/teleoperators/pico4/tracker.py) · [头显位姿](./xense-taccap-lerobot/src/lerobot/robots/taccap_gripper/common.py)

背包 XHE 写明：唯一的坐标变换是把头显 SDK 的坐标轴换到 `world`。公开文档给出的 `world` 轴约定与上表相同。Collector 内部是否使用与 PC 相同的 \(G\)，公开源码里看不到。XHE 里的 `/pose/{left,right}/tracker` 和 `/pose/head` 已经在 `world` 下，读 XHE 时不要再套一次 PC 的 \(G\)。

检查设备绑定时，一次只动一只手，核对序列号与左右标签。

## 2 · 每集参考系：同一 TCP 为什么会有另一组坐标？

| 采集或导出方式 | 位姿参考系 |
| --- | --- |
| PC 版 0.1.6 | 保留会话世界系 W。XR 启动时冻结，开始新一集不重设原点。 |
| 背包版原始 XHE、回放、实时视图 | 这条录制自己的 \(W_i\)。 |
| 背包版 Collector 0.4.6 起的 V1 导出，且录了头显 | 第 i 集使用固定系 Eᵢ：原点取第 0 帧头显位置，+X 沿当时的水平朝向，+Z 仍向上。挂脖时以胸前设备为准。 |
| 背包版“双爪”模式，无头显位姿 | 导出不做 Eᵢ 变换，沿用录制世界系。 |

**一集是一次 episode，不是一只相机或一个 MP4。** 同一集的左右手和头显共用一个锚点。开录时让头显朝作业区正前方；之后转头，Eᵢ 不跟着转。背包原始录制、实时回放仍用这条录制的世界系；V1 导出的锚点见 `meta/xumi_collection_devices.json`。[导出原点](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/common/coordinates/) · [XHE 里实际写下的坐标系](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/backpack/xhe-format/)

### 第 0 帧头显是什么

第 0 帧是**这一条录制刚开始时的第一帧**，发生在开录重置世界系之后。这一帧的头显位姿就是本集锚点：

| 量 | 含义 |
| --- | --- |
| 位置 \(\mathbf h_i\) | 头显当时在哪。戴头时在头上，挂脖时在胸前 |
| 偏航 \(\psi_i\) | 头显当时的水平朝向。开录时面朝作业区，这个方向就是本条的前方 |
| 俯仰、侧倾 | 头显当时有没有低头、歪头。导出时保留 |

「先平移到第 0 帧头显」，就是把这一条里所有位姿都减去 \(\mathbf h_i\)。减完之后，第 0 帧头显的位置变成原点。再绕竖直轴转掉 \(\psi_i\)，第 0 帧头显的水平朝向变成 +X。双手在第 0 帧通常不在原点。原点是头显，手在头显前下方。

它不是 XR 启动时的头显，也不是房间里的固定点、桌子或机器人基座。

V1 导出的 LeRobot 与训练 MCAP 才使用 Eᵢ。先平移到第 0 帧头显，再绕竖直轴转到当时的水平朝向，重置时残留的水平位置就进不了训练集。只去掉平移和偏航，俯仰、侧倾保留。0.4.3 及更早的导出用另一套原点，和当前 V1 导出分开训练。PC 版 0.1.6 的 `tcp.*` 留在会话世界系 W。

![同一个 TCP 分别在世界系和本集初始头显系中表达](./figures/taccap-pose/episode-frame-v2.png)

**第 0 帧：确定本集原点和朝向。** 用头显在录制世界系中的位置作为第 i 集的原点，用它的初始偏航角 ψᵢ 确定本集水平朝向：

$$
\begin{aligned}
\mathbf h_i &= {}^{W_i}\mathbf p_H(0), \\
\mathbf Q_i &= R_z(\psi_i) = {}^{W_i}\mathbf R_{E_i}.
\end{aligned}
$$

**第 k 帧：导出 TCP 位姿。** 位置先减去本集原点，再换到本集坐标轴；朝向只需换轴。头显位姿用同一锚点：

$$
\begin{aligned}
{}^{E_i}\mathbf p_C(k)
 &= \mathbf Q_i^\top\bigl({}^{W_i}\mathbf p_C(k)-\mathbf h_i\bigr),\\
{}^{E_i}\mathbf R_C(k)
 &= \mathbf Q_i^\top\,{}^{W_i}\mathbf R_C(k).
\end{aligned}
$$

[查看这两步的高清公式图（PNG）](./figures/taccap-pose/episode-equations.png)

例如头显初始位置为 (1, 2, 1.5) m，初始偏航为 +90°；TCP 世界坐标是 (1, 2.4, 1.2) m。导出后得到 (0.4, 0, −0.3) m，即**初始头显前方 40 cm、下方 30 cm**。第 0 帧头显的位置和偏航归零，俯仰、侧倾保留；双手位置通常不为零。自行转换 PC 数据时，整集 state 和 action 使用同一锚点；仅凭 TCP 轨迹不能反推出缺失的初始头显位姿。

### 每条世界系不同，一致性从哪来

背包不保证「第 3 条和第 8 条的 `tcp.x = 0.30` 对应房间里同一个点」。它保证的是：V1 导出后，每条数据里的坐标说的是同一件事。

每条都做上面那套刚体变换之后：

- `tcp.x` 表示相对开录时头显的前方距离
- `tcp.y` 表示左右
- `tcp.z` 表示相对开录时头显的高度
- +X 表示开录时面朝的方向

第 3 条和第 8 条即使站位不同、XR 重启过、原始原点不同，导出后的 `0.30 m` 都表示「开录头显前方 30 cm」。这就是「同一数据集里每条的起点一致」。双手间距、相对姿态不变。

录头显画面的模式，开录前还会检查双手是否在头显前下方的范围里，见第 2.1 节。相对 TCP 运动不依赖世界系：

$$
\Delta\mathbf T(k)=\bigl({}^{A}\mathbf T_C(k)\bigr)^{-1}\,{}^{A}\mathbf T_C(k+1)
$$

在 \(W_i\) 和 Eᵢ 里结果相同。

导出变换对齐的是参考系含义。人离桌子远近、头显高度、开录时低头或歪头，仍会留在数据里。原始 XHE 的各条 \(W_i\) 不能直接把绝对坐标放在一起比。跨条比较绝对坐标时，用 V1 导出后的数据。

## 2.1 · 挂脖与戴头

背包版在新建项目时选「头显佩戴方式」：戴头（默认）或挂脖。只有「双爪 + 头显双目」和「双爪 + 头显右单目」能选。项目建完冻结，选错只能新建项目。一个数据集只能用一种佩戴方式，混在一起导出会报错。[选项目与任务](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/backpack/monitor-record/) · [系统设置](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/backpack/system/)

PC 版 0.1.6 没有挂脖分支。头显戴在头上还是挂在胸前，录制器都只读当时的头显位姿，写成 `head.*`。没有 `headset_mount` 字段，也没有按佩戴方式切换的开录范围。

| 项目 | 戴头 | 挂脖 |
| --- | --- | --- |
| 头显在哪 | 头上 | 胸前 |
| `head.*` | 头上那台头显 | 胸前那台头显 |
| 头显图像 | 第一视角 | 胸前视角 |
| 录制世界系原点 | 开录重置时的头上位置 | 开录重置时的胸前位置 |
| V1 导出原点 | 第 0 帧头上位置 | 第 0 帧胸前位置 |
| `meta/info.json` 的 `headset_mount` | `head` | `neck` |
| 开录初始范围 | 头显前下方，Z 为 −0.70 ~ −0.30 m | 胸前前下方，Z 为 −0.70 ~ −0.10 m |
| 追踪视野 | 头显视野较高，夹爪追踪器较容易留在视野里 | 视野更低，手臂更容易挡住夹爪顶部的追踪器 |

挂脖时，双手相对胸前原点会高出约 5–20 cm，所以开录检查把 Z 上限放到 −0.10 m，左右也放宽到 0.50 m。范围以开录时刻的头显为原点，单位米，与导出原点相同。右手取左手沿左右方向的镜像。

| 佩戴方式 | 前（X） | 左手向左（Y），右手取相反数 | 上（Z） |
| --- | --- | --- | --- |
| 戴头 | 0.10 ~ 0.50 | 0.05 ~ 0.40 | −0.70 ~ −0.30 |
| 挂脖 | 0.10 ~ 0.50 | 0.05 ~ 0.50 | −0.70 ~ −0.10 |

开录检查最多等 1.5 秒，连续约 3 帧都在范围内才通过。开录之后怎么动不受这道检查限制。导出时会对每条前 3 帧再算一次，越界只提示编号。位姿视图可打开「开录包围盒」：绿在内、橙越界、灰表示该手暂无位姿。PC 版没有这道检查，也没有这个框。

「双爪」模式不录头显画面，也不做 Eᵢ 变换。佩戴方式对这一档没有导出原点上的作用。

读背包 V1 数据时，先看 `meta/info.json` 的 `headset_mount`。XHE 的 `xhe.capture` 也可以带 `headset_mount`。0.4.6 之前的旧项目在系统页显示「戴头（旧项目未指定）」。0.4.6 起的导出不要和 0.4.3 及更早的数据混用：位姿原点和左手 TCP 约定都变了。

挂脖和戴头用同一套 TCP 公式。差别在头显参考点和开录范围，不在追踪器到 TCP 的安装外参。

## 3 · 从追踪器算 TCP：旋转偏移，再加位置

两边算 TCP 的几何关系相同：先有追踪器位姿，再右乘固定安装外参。差别在**什么时候算、写进哪一种文件、落在哪一套参考系**。

### PC 版 0.1.6：录制时就算好 TCP

每一帧按这个顺序：

1. 读 Pico 原始追踪器位姿，四元数从 `xyzw` 重排成 `wxyz`。
2. 用第 1 节的 \(G\) 换到会话世界系 W。
3. 右乘该侧 tracker→TCP 外参，得到 TCP。
4. 把位置和 6-D 旋转写成 `tcp.*`，直接落进 LeRobot。

$$
{}^{W}\mathbf T_C(k)
=
\mathbf G_4\,\mathbf T_{\rm raw}(k)\,\mathbf G_4^{-1}
\;
{}^{T}\mathbf T_C .
$$

头显位姿走同一套 \(G\)，写成 `head.*`，与 `tcp.*` 同在 W 里。PC 不在开新一集时重设原点，也不把 TCP 换到第 0 帧头显系。左右手 TCP 轴相同，见下文。

### 背包版 Collector 0.5.0：原始文件不算 TCP，V1 导出才算

原始 `.xhe.mcap` 只记设备给出的量。位姿话题是：

| 话题 | 内容 |
| --- | --- |
| `/pose/{left,right}/tracker` | 追踪器本体在本条 \(W_i\) 下的位姿，不是 TCP |
| `/pose/head` | 头显在本条 \(W_i\) 下的位姿。录头显的模式才有 |
| `/tf_static` | 录制开始时写一条。`{left,right}_tracker` → `{left,right}_tcp` 是这台夹爪当时的安装外参 |

要从 XHE 自己算 TCP，用与 PC 相同的右乘：

$$
{}^{W_i}\mathbf T_C(k)
=
{}^{W_i}\mathbf T_T(k)
\;
{}^{T}\mathbf T_C .
$$

这里的 \({}^{T}\mathbf T_C\) 以该条 `/tf_static` 为准。XHE 已经在 `world` 下，不要再乘 PC 的 \(G\)。

V1 导出的 LeRobot 和训练 MCAP 才写出 `tcp.*`。导出时：

1. 用追踪器位姿和安装外参得到录制世界系里的 TCP。
2. 若本条录了头显，且 Collector 为 0.4.6 或更高，再按第 2 节换到 Eᵢ。挂脖时，第 0 帧头显是胸前那台设备。
3. 「双爪」模式没有头显位姿，停在录制世界系。
4. 左手 TCP 改成 `mirrored-v1`，见下文。

所以同一条示范，XHE 里看到的是追踪器，V1 导出里看到的才是指尖。训练若读 V1 的 `tcp.*`，不要再乘一次 `/tf_static`。

对照截图 1、3、4。取 A = S 可读截图，取 A = W 可读本地 PC 默认输出；**安装外参必须和追踪器位姿采用相同的追踪器本体轴约定**。TCP 原点取夹指闭合时两指尖最远端顶面的中心。

$$
\underbrace{{}^{A}\mathbf T_C(k)}_{\text{TCP pose}}
=
\underbrace{{}^{A}\mathbf T_T(k)}_{\text{measured}}
\;
\underbrace{{}^{T}\mathbf T_C}_{\text{fixed mount}}.
$$

把乘法展开，就能看出截图中三个安装偏移分量的物理意义：

$$
\begin{aligned}
{}^{A}\mathbf p_C(k)
 &= {}^{A}\mathbf p_T(k)
  + {}^{A}\mathbf R_T(k)\,{}^{T}\mathbf p_C,\\
{}^{A}\mathbf R_C(k)
 &= {}^{A}\mathbf R_T(k)\,{}^{T}\mathbf R_C .
\end{aligned}
$$

固定安装偏移由三个分量组成，表示**从追踪器原点指向 TCP 原点、用追踪器自身轴表达**的向量：

$$
{}^{T}\mathbf p_C=\begin{bmatrix} t_x & t_y & t_z \end{bmatrix}^{\!\top}.
$$

假设它沿追踪器 +X 长 10 cm，追踪器在原地绕世界 +Z 左转 90°，那么 TCP 的世界偏移会从“向 +X 10 cm”变成“向 +Y 10 cm”。安装尺寸没有改变。

![同一段固定安装偏移，转动前后在世界系中的分量不同](./figures/taccap-pose/tracker-offset-v2.png)

**PC 版 0.1.6 的安装外参。** 当前主线对左右手分别读取 SolidWorks 装配体里 *Tracker frame* 与 *EE frame* 的测量，再右乘到追踪器位姿上。平移单位为米，四元数标量在前 (w, x, y, z)。两只手各自实测：绕 XZ 平面镜像后旋转只差 0.03°，平移差 1.27 mm，所以不能由一只推出另一只。下表是内置值；`--robot.{left,right}_tracker_to_ee_pos` 和 `_quat` 可以覆盖。支架重装或装配坐标系重画之后要重新核对。硬件上已确认这组数直接使用，不必再乘换轴矩阵 G。

| 手持端 | 平移 (m) | 四元数 (w, x, y, z) |
| --- | --- | --- |
| 左手 | (−0.160768654, −0.105859381, +0.024897320) | (0.136862131, −0.378705573, 0.913588080, −0.056636271) |
| 右手 | (−0.161933698, +0.106110099, +0.025322636) | (0.136839046, +0.378463784, 0.913688271, +0.056692009) |

这是主夹爪（序列号末位 `m`）的标定。从夹爪指尖大约再向外 21 mm，不能把这组数套到机械臂上的从夹爪。

**PC 版落盘的工具轴，左右相同。** 夹爪平放、指尖朝前、腕相机朝上时，Rerun `/world` 里的 TCP 三轴是 X 前、Y 左、Z 上。写到夹爪本体上：

| TCP 的轴 | 左手 | 右手 |
| --- | --- | --- |
| +X | 指向指尖 | 指向指尖 |
| +Y | 指向这只爪的左指 | 指向这只爪的左指 |
| +Z | 指向腕相机 | 指向腕相机 |

`meta/info.json` 的 `collection_stack` 为 `xense-taccap-lerobot`。0.1.6 的 `tcp.*` 使用上表这一套轴，左右手相同。

**背包版 V1 导出的工具轴是 `mirrored-v1`。** [导出说明](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/backpack/projects-export/)规定：右手与上表相同；左手是上表绕自身 +X 转 180°。+X 仍指向指尖，+Y 改为指向这只爪的右指，+Z 改为背向腕相机。落到数字上，左手的 `r1..r3` 不变，`r4..r6` 整体反号，state 和 action 一起改。`meta/info.json` 写 `tcp_frame_convention: mirrored-v1`、`collection_stack: taccap-collector`，以及 `headset_mount`（`head` 或 `neck`，一个数据集只能有一种）。例如 [Xense/xtac-umi-g1-pick-place-new-261211](https://huggingface.co/datasets/Xense/xtac-umi-g1-pick-place-new-261211)。0.4.3 及更早导出的左手轴和原点都不同，合并前先看这两个字段。原始 XHE 的 `/tf_static` 保存的是录制开始时的 tracker→TCP 标定；`mirrored-v1` 出现在导出后的 `tcp.*` 里。挂脖不改变这套左手轴，只改变头显参考点，见第 2.1 节。

**用 URDF 独立推导。** 打开[右手主夹爪 URDF](./XTac-UMI-Description/ros/taccap_master_description/urdf/taccap_g1_master_right.urdf)，找壳体根帧 L（`right_base_link`）、追踪器部件帧 P（`right_pico_link`）和末端帧 F（`right_eef_link`）。读两个 **fixed joint** 的 `origin xyz/rpy`，不要读网格的 visual origin。平移单位为米，角度单位为弧度。关节旋转的组合顺序，以及可用于核对的右手 EEF 位置如下：

$$
\begin{aligned}
\mathbf R_{\rm joint} &= R_z(\mathrm{yaw})\,R_y(\mathrm{pitch})\,R_x(\mathrm{roll}), \\
{}^{L}\mathbf p_F &= (0.036575,\;0,\;0.1894217)^{\top}\,\mathrm{m}.
\end{aligned}
$$

用根帧的两个已知位姿消去根帧，即可算出末端相对追踪器部件的位姿：

$$
{}^{P}\mathbf T_F
=\bigl({}^{L}\mathbf T_P\bigr)^{-1}{}^{L}\mathbf T_F,
\qquad
{}^{T}\mathbf T_C
={}^{T}\mathbf T_P\,{}^{P}\mathbf T_F\,{}^{F}\mathbf T_C .
$$

第一式给出 **URDF 的 F 在 P 中的位姿**。只有 P 与运行时 T、F 与运行时 C 的原点和轴向分别一致，才可直接用第一式当安装外参；否则保留第二式两端的对齐变换。在 PC 采集预览开启 `--display_data=true`：检查 Rerun 的 `/world` 中 TCP 是否落在两指中间，转动夹爪时追踪器到 TCP 的距离是否恒定。[模型坐标与指尖定义](./XTac-UMI-Description/docs/TACCAP_FLANGE_FRAMES-zh.md)

**截图 5 的相机路线。** 若另一套系统用 SLAM 测腕相机 K，改变的是实测对象和安装外参，计算 TCP 的原理相同：

$$
{}^{W}\mathbf T_C(k)={}^{W}\mathbf T_K(k)\,{}^{K}\mathbf T_C.
$$

## 4 · 从四元数直接得到六个 r

截图 6–7 的前半段是旋转合成：先把追踪器朝向与固定安装旋转合成。采用 Hamilton 乘法、单位四元数、标量在前 (w, x, y, z)，各项已统一轴约定：

$$
{}^{A}q_C(k)={}^{A}q_T(k)\otimes{}^{T}q_C .
$$

下面的 w、x、y、z 表示**最终 TCP 单位四元数**的四个分量，x、y、z 在此处不表示 TCP 位置。左列给出前三个旋转字段，右列给出后三个：

$$
\begin{aligned}
r_1 &= 1-2(y^2+z^2), & r_4 &= 2(xy-wz),\\
r_2 &= 2(xy+wz),     & r_5 &= 1-2(x^2+z^2),\\
r_3 &= 2(xz-wy),     & r_6 &= 2(yz+wx).
\end{aligned}
$$

$$
\mathbf a=(r_1,r_2,r_3)^\top,\qquad
\mathbf b=(r_4,r_5,r_6)^\top,\qquad
{}^{A}\mathbf R_C=[\,\mathbf a\;\;\mathbf b\;\;\mathbf a\times\mathbf b\,].
$$

第一列 a 回答“工具自身的 +X 指向哪里”，第二列 b 回答“自身的 +Y 指向哪里”。两个方向都用参考系 A 的轴表达。**6 个物理自由度**是 3 个平移加 3 个旋转自由度；**6D rotation** 是用六个数编码朝向。本数据用 3 个位置数加 6 个旋转数表示位姿，不需要截图 7 最后一步的欧拉角。

![两种朝向下，TCP 自身 X、Y 轴和六个旋转编码如何对应](./figures/taccap-pose/rotation-columns-v2.png)

**验算：绕 +Z 左转 90°。** 把下面的四元数代入，得到的六个分量正好与图中两根工具轴的方向一致：

$$
\begin{aligned}
q &= \bigl(\tfrac{\sqrt{2}}{2},\,0,\,0,\,\tfrac{\sqrt{2}}{2}\bigr), \\
(r_1,r_2,r_3,\;r_4,r_5,r_6) &= (0,1,0,\;-1,0,0).
\end{aligned}
$$

若只平移不转动，六个数不变。NumPy 取列可写成 `np.concatenate([R[:, 0], R[:, 1]])`；默认按行展开的 `R.flatten()[:6]` 会取错元素。对模型预测的两个向量，应先归一化第一列，再对第二列做正交化和归一化，最后叉乘；两向量近共线时不能稳定还原。[项目实际编码与解码函数](./xense-taccap-lerobot/src/lerobot/utils/robot_utils.py)

## 5 · 转到机械臂基座：外参放在哪一侧？

对照截图 1、4、7。**采用本文的列向量约定，基座外参左乘。** 输入在 Stage 系 S 时用第一式，输入在 PC 世界系 W 时用第二式；两者分别需要对应参考系到基座的标定：

$$
{}^{B}\mathbf T_C(k)={}^{B}\mathbf T_S\,{}^{S}\mathbf T_C(k),
\qquad
{}^{B}\mathbf T_C(k)={}^{B}\mathbf T_W\,{}^{W}\mathbf T_C(k).
$$

截图 1 第 4 步把外参写在右侧，和截图 4 的列向量公式不一致。检查中间字母：**B ← S 接 S ← C，结果才是 B ← C**。若手里是反方向的标定，先取逆；只计算朝向时，四元数也按同样的顺序相乘：

$$
\begin{aligned}
{}^{B}\mathbf T_S &= \bigl({}^{S}\mathbf T_B\bigr)^{-1}, \\
{}^{B}q_C &= {}^{B}q_S\otimes{}^{S}q_C.
\end{aligned}
$$

若数据已换到每集系，需接回对应的录制世界。背包 V1 的每条录制各有自己的 \(W_i\)，不能拿另一条的锚点来接：

$$
{}^{B}\mathbf T_C(k)={}^{B}\mathbf T_{W_i}\,{}^{W_i}\mathbf T_{E_i}\,{}^{E_i}\mathbf T_C(k).
$$

头显启动时与机器人同朝向不能替代基座标定。上述公式还假定采集端和部署端的 TCP 定义一致。

## 6 · 看数据行：绝对位姿和相对动作有什么区别？

当前 PC 录制器把第 k 次采样的观测和第 k + 1 次采样的示范动作写在**同一行**。两者的 TCP 部分都是固定参考系中的绝对位姿。即使参考系是第 0 帧头显所定的，“相对本集原点”也不等于“相对上一步”。

![三次采样对应两行：后一采样的绝对位置是前一行的动作标签](./figures/taccap-pose/sample-pairs-v2.png)

图中第 0 行的 state 是 **0.40 m**，action 是 **0.42 m**；若要世界 X 轴的位移增量，才计算 **+0.02 m**。若需要含旋转的**当前 TCP 自身坐标系下的增量**，就用当前时刻的工具系表示下一时刻的工具系：

$$
\Delta\mathbf T_k
={}^{C_k}\mathbf T_{C_{k+1}}
=\bigl({}^{A}\mathbf T_C(k)\bigr)^{-1}\,{}^{A}\mathbf T_C(k+1).
$$

**验算：** 当前位姿右乘这个局部增量，应当正好还原下一时刻的位姿：

$$
{}^{A}\mathbf T_C(k)\,\Delta\mathbf T_k={}^{A}\mathbf T_C(k+1).
$$

截图 1 的 current 与 target 必须先用**同一个固定参考系**表达。只要满足这个条件，计算上述局部增量不必先求基座外参。

- **训练绝对位姿策略：** 直接用同一行的 action，不再向后移一帧，不重复乘安装外参。
- **训练增量策略：** 只在同一集内配相邻位姿。局部旋转增量是当前旋转矩阵的转置乘下一旋转矩阵，不能用六个 r 逐项相减。
- **读向量：** `tcp.x/y/z` 单位为米；`gripper.pos` 是独立开度（0 闭合、1 张开）。双手字段有 `left_` 和 `right_` 前缀。PC 版 0.1.3 起头显位姿字段是 `head.*`，图像键是 `head_left` / `head_right`。背包版 V1 带头显时同样是这 9 个数，state 和 action 都是 29 维；双爪模式是 20 维。按 `meta/info.json` 的字段名和顺序读取。
- **先分清左手轴。** PC 版 0.1.6 左右同轴。背包版当前 V1 导出是 `mirrored-v1`，左手 `r4..r6` 已经反号。把两边放进同一个相对动作标签之前，先把其中一边的左手 `r4..r6` 取负，使 +Y、+Z 指向同一侧手指和同一侧腕相机。取负只改左手，右手保持原样。
- **先分清参考系。** PC 的 `tcp.*` 在会话世界系 W。背包 V1 且录了头显时，`tcp.*` 在本集 Eᵢ。背包「双爪」模式和原始 XHE 在本条 \(W_i\)。挂脖数据的 Eᵢ 原点在胸前，不要和戴头数据混进同一个绝对位姿训练集。
- **相对动作可以跨系。** 只要同一集内的相邻位姿用同一套固定参考系，局部增量 \(\Delta\mathbf T_k\) 在 W、\(W_i\)、Eᵢ 里相同。

[PC 每帧记录](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/pc/recording/) · [背包版导出](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/backpack/projects-export/) · [录制器时间配对](./xense-taccap-lerobot/src/lerobot/scripts/lerobot_record.py) · [夹爪动作字段](./xense-taccap-lerobot/src/lerobot/robots/taccap_gripper/taccap_gripper.py)。历史 TacVerse 或 0.4.3 以前的背包导出，另核实 `tcp_frame_convention`、`headset_mount` 和导出原点。
