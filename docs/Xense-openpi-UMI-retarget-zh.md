# Xense openpi：从 TacVerse 手持示范到 Gento RS00 的两套方案

2026-12-15 · 核对版本：[XenseRobotics-AI/xense-openpi `50c81969`](https://github.com/XenseRobotics-AI/xense-openpi/tree/50c81969873688f863df77e37b76b3233be39a6f)。官方示例是手持 XTac-UMI G1 → 双臂 Flexiv Rizon4，任务是清洗餐盘。本文说明官方做法，并给出在 Gento Skye v1 + 双 RS00 上复现的计划。尚未训练或实机验证，不涉及 IK。

**建议先跑方案一。** 保留 TacVerse 原始 29D 文件，让模型根据图像、指令和两手开度，预测每只手从当前姿态出发的局部运动。服务器仍然知道机器人双手的绝对 TCP，因此可以把相对运动还原成绝对目标。只有要让模型直接读取工作空间里的绝对位置时，再试方案二。

## 1. 先用同一个例子分清 Rebase 和 Relative Action

假设右手在一个会话里的平均起始高度为 −60 cm，机器人任务准备姿势的右手 TCP 高度为 90 cm。为方便心算，先假设两边轴向一致，右手局部 +Z 恰好朝上，只看高度。**所有高度都是算例，不是 Gento 标定参数。**

```text
                         当前帧     未来 1     未来 2     未来 3
UMI 会话中的绝对 Z         −58        −55        −52        −50  cm
方案二 Rebase 后的绝对 Z     92         95         98        100  cm
相对当前帧的 Z 位移           —         +3         +6         +8  cm
```

- **Rebase 问的是“这段轨迹放在哪里？”** 当前手比会话平均起点高 2 cm，放到机器人的 90 cm 起姿附近就是 92 cm。Rebase 的结果仍然是绝对位姿。
- **Relative Action 问的是“从当前手出发要走多远？”** 未来三个目标都减同一个当前值 92 cm，得到 `+3、+6、+8`，不是逐帧差 `+3、+3、+2`。第 3 步到达 100 cm，不是把三个增量相加。
- **方案一可以跳过 Rebase。** 直接用原始的 −58 cm 与未来三帧计算局部运动；假如推理时机器人的当前手在 92 cm，就能还原为 95、98、100 cm。这里不需要知道示范者的眼高、机器人眼高或会话平均起点。

两套方案在这个特例里给出相同的数字，不代表动作编码相同。把手腕转到指尖朝工位左侧：沿指尖前进 3 cm，方案一写成“手的 +X 方向 3 cm”，方案二写成“工位的 +Y 方向 3 cm”。两者的旋转编码也不同。

## 2. 两套方案共用的原始数据和通信接口

### 2.1 保留 TacVerse Head-view 原始格式

依据：[Head-view 合集](https://huggingface.co/collections/TacVerse/tacverse-xtac-umi-g1-head-view) · [官方字段定义 §5.2–5.4](https://huggingface.co/datasets/TacVerse/TacVerse) · [本次整理桌面任务的 info.json](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-arrange-desk-items-a/blob/main/meta/info.json)。

LeRobot v3.0、30 Hz。`observation.state` 和 `action` 都是 `float32[29]`，下列索引从 0 开始，切片不含右端：

- `[0:10]` 左手：位置 `[0:3]`、旋转 `[3:9]`、开度 `[9]`。
- `[10:20]` 右手：位置 `[10:13]`、旋转 `[13:19]`、开度 `[19]`。
- `[20:29]` 头显：位置 `[20:23]`、旋转 `[23:29]`，在同一个会话世界中表达。它不是机器人头部控制命令。

位置用米。旋转 6D 是旋转矩阵第一列接第二列。TCP 是闭合指尖端面中心，开爪时不移动 TCP 原点。开度是各自标定行程的绝对比例，`0` 闭合、`1` 全开。该任务是 `mirrored-v1`、`optical-v1`，原始左手已经按镜像轴定义编码，不能再翻转一次。

原始 `action[t]` 是同一集下一帧实测的 `observation.state[t+1]`，末帧保持。它不是机器人曾经执行的命令。保留原始 Parquet、双目头图、双腕 RGB、四路触觉、置信度和派生字段；训练时选哪些通道，是另一件事。

### 2.2 如何取到一整块未来数据

取当前观测 `t`，预测 `H` 步。下面是**在同一集内**、按帧排序后取满一个窗口的伪代码，省略了图像和归一化：

```python
current = state[t, :20]                  # (20,) 当前双手绝对状态
future = action[t:t + H, :20]           # (H, 20) 绝对目标
# 在 t + H 未越过本集末帧时，等价于 state[t + 1:t + H + 1, :20]
```

[官方加载器](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/training/data_loader.py#L297-L305) 从 `action[t]` 开始取。若再从 `action[t+1]` 起取，会错过未来第一帧。[默认 Parquet 统计路径](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/scripts/compute_norm_stats.py#L274-L296)将越界索引截到本集最后一行，因此会重复末帧。用完整窗口验证上述等式，另测集尾处理；不要跨集或跨追踪重定位点拼块。

**每只手的 H 步都使用这只手在 t 时刻的同一个实测 TCP。** 每一步监督值是左 10D + 右 10D，两手开度直接取未来值，不做差。下一次模型请求才换锚点。

### 2.3 为什么机器人发 20D，模型却可能只看 2D？

两套方案的机器人接口可以相同：客户端提供当前双手 20D 绝对状态、匹配图像与任务指令，服务器返回 `(H, 20)` 绝对双手目标。**通信数据、模型输入、模型预测、解码结果是四个不同的量。**

- 方案一：服务器保存 20D，模型只看其中 2 个开度作为数值状态；模型预测局部相对位姿，服务器用保存的当前 TCP 还原。
- 方案二：模型读完整 20D 绝对状态；模型预测 18 个位姿分量差和 2 个绝对开度，服务器把位姿差加回当前状态。

这里的维度指有效物理通道，不含模型内部填充。两套方案都需要图像和任务指令。两份官方示例都配置了 `tactile: false`，不能把“数据集含触觉”理解成“这两个模型已使用触觉”。

## 3. 方案一：Relative Pose Actions，先复现这套

### 3.1 模型到底学什么？

[官方训练 YAML](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/configs/_examples/pi05_base_bi_flexiv_umi_g1_clean_plates_1011_h100.yaml#L27-L43) 中与本方案有关的字段如下。这里只摘出数据配置，不是完整可启动的训练文件。

```yaml
data:
  type: LeRobotXtacUmiDataConfig
  drop_head_pose: true
  use_head_camera: true
  head_camera_key: observation.images.head_right
  use_delta_cartesian_actions: false
  use_relative_pose_actions: true
  base_config:
    tactile: false
    prompt_from_task: true
```

1. [`XtacUmiStateActions`](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/xtac_umi_policy.py#L44-L69) 在内存中从 29D 状态和动作各取前 20 维。丢弃头显位姿不等于丢弃头部图像。
2. [`XtacUmiRelativeActions`](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/xtac_umi_policy.py#L74-L102) 先利用完整当前 TCP 为每只手生成局部动作，再把模型数值输入缩为 `[左开度, 右开度]`。
3. 模型结合图像和指令预测各手的局部运动。单手每步是 `局部位移 3D + 相对旋转 6D + 未来绝对开度 1D`。没有显式输入双手间距或绝对桌面高度。

### 3.2 局部动作怎么计算、怎么还原？

以下对左右手各算一次。`p₀, R₀` 是当前姿态，`pⱼ, Rⱼ` 是未来第 `j` 个目标。`R` 的列是 TCP 的三个轴在外部参考系下的方向，`ᵀ` 表示转置。

```text
训练标签：ΔTⱼ = inverse(T₀) × Tⱼ
          Δpⱼ = R₀ᵀ (pⱼ − p₀)       ΔRⱼ = R₀ᵀ Rⱼ

推理解码：T目标ⱼ = T₀ × ΔTⱼ
          p目标ⱼ = p₀ + R₀ Δpⱼ       R目标ⱼ = R₀ ΔRⱼ
```

训练时先把 6D 还原为旋转矩阵，算出 `ΔR` 后再取前两列。零运动的相对旋转是单位矩阵，编码为 `(1, 0, 0, 0, 1, 0)`。不是六个零。

在会话内，若整段位置和方向都被同一个固定世界变换 `M` 改写，`inverse(M T₀) × (M Tⱼ) = inverse(T₀) × Tⱼ`。因此无需把五个会话的世界原点搬到 Gento 上。**这个结论不适用于跟踪中途跳变，也不能抵消工具安装差异或相机视角差异。**

### 3.3 真机推理时谁保存锚点？

服务器在请求上下文中保留原始 20D 绝对状态。模型只接收两个开度作为数值状态。模型输出反归一化后，服务器把预测的 6D 正交化，并按上述公式生成机器人绝对目标。整个块使用**发起这次请求时**的位姿，不能使用上一条预测结果或服务器返回时的新反馈。

依据：[策略保存和恢复上下文](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/policy.py#L80-L171) · [相对位姿与绝对位姿互转](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/xtac_umi_policy.py#L105-L146)。

**Gento 适配点：** 上述训练 YAML 选择右眼头图和两路腕图，但[官方 Flexiv 示例客户端](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/README.md#L1-L6)只发腕图。若开启 `use_head_camera`，[输入适配器](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/xtac_umi_policy.py#L178-L222)要求请求中有 `images.head`。不能把缺失图像伪装成有效黑图。Gento 首轮建议训练和部署都只用双腕，将 `use_head_camera` 设为 `false`，由适配器遮蔽头图槽位。这是本项目的视觉选择，不是官方原 YAML。

## 4. 方案二：Rebased Absolute State，先放置轨迹，再求动作差

### 4.1 三个不同的参考，不能混在一起

- **Anchor（示范会话锚点）**：同一会话内，一只手在所有有效示范首帧的平均位姿。每个会话左、右手各一个。
- **Home（机器人任务起姿）**：机器人在约定准备姿势时的实测左右 TCP。不是法兰、机器人眼睛、机械零位或预先指定的 100 cm。
- **Current（动作块锚点）**：每次取样或推理时的当前实测 TCP。它随请求更新。即使已经做了 Rebase，也不能用 Home 替代 Current。

从 Anchor 到 Home 的映射在一个稳定会话内固定。保留各集起点相对平均值的差异：某次示范起手偏高 2 cm，重定向后仍应比 Home 高 2 cm。

### 4.2 Xense 官方如何划分会话、计算 Anchor

本次 [TacVerse 整理桌面任务](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-arrange-desk-items-a/blob/main/meta/sessions.json) 有 **1,119 集、2,287,655 帧、5 个会话**。原始集号范围左闭右开：`[0,87)`、`[87,349)`、`[349,586)`、`[586,851)`、`[851,1119)`。不是之前 197 集的翻页任务。

1. [官方脚本](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L182-L246)支持显式 `--session-starts 0 87 349 586 851`。未传时，它按相邻集的初始双手中点跳变检测边界，默认超过 0.15 m 分段。**它不会自动读取这份 `sessions.json`**。已知边界时显式传入，并核对追踪重置。
2. 任一手相邻帧位置跳变超过 0.10 m，或旋转跳变超过 30°，默认丢弃整集。这是该版本的筛查规则，不是对所有任务都成立的物理限制。
3. 对每个会话的有效首帧，分别求左右手平均位置。旋转矩阵求和后用 SVD 投影回合法旋转矩阵，不能逐项平均 6D 后直接当旋转使用。
4. 若有 29D 头显位姿且启用 `yaw_from_head`，对首帧头部旋转求平均，再从平均旋转的 +X 轴提取水平偏航 `ψ`，使用 `Q = Rz(−ψ)`。未启用或无头部时 `Q = I`。头显 XYZ 与人的身高都不参与平移。

若五段都有有效示范，需要 **5 对手部 Anchor、最多 5 个偏航，以及一对机器人 Home TCP**。这只是所需参数数量，不代表已算出这些数值。

### 4.3 每只手的 Rebase 公式

记 `pₐ, Rₐ` 为这只手的 Anchor，`pₕ, Rₕ` 为同侧 Home，`p, R` 为这一帧的 UMI 绝对 TCP。对 `observation.state` 和 `action` 中各手位姿都使用相同规则：

```text
p′ = pₕ + Q (p − pₐ)
R′ = Q R Rₐᵀ Qᵀ Rₕ
g′ = g
```

最简单的自检：把 Anchor 自身代入，结果必须等于 Home。位置先绕会话起点转向，再平移到指定起点；旋转先求相对起始朝向的世界轴变化，换到目标轴后再作用于机器人 Home。**此处输出 `p′, R′` 仍然是绝对姿态。**

来源：[平均旋转、偏航和 rebase_poses](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L109-L155)。

### 4.4 官方派生数据集如何生成

**先检查内存。** [原脚本会一次读入全部 Parquet 列](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L193-L197)。按整理桌面任务的字段估算，仅四路 `marker2d` 展开就有 `2,287,655 × 4 × 1,400 × 4` 字节，约 **47.7 GiB**，还没算其余字段、排序和副本。这不是峰值实测。建议先在小样本上验证；全量处理可在训练机上先按列统计锚点，再分批转换，不要在板端直接尝试全量加载。

下面是离线转换模板，在已安装依赖的 `xense-openpi` 仓库根目录运行。`DATA_ROOT` 是包含 `TacVerse/` 的父目录；`LEFT_HOME` 和 `RIGHT_HOME` 是事先填好的 Bash 数组，每个数组依次为 **`x y z qw qx qy qz`**，平移用米，四元数标量在前。未取得实测 Home 时不要运行。模板使用原始完整集号；拆分或重编号后应重新核对会话边界，不能照抄这五个起始编号。

```bash
python -m examples.xtac_umi_bi_flexiv_rizon4_rt.rebase_umi_dataset \
  --lerobot-home "${DATA_ROOT:?需要本地 LeRobot 数据根目录}" \
  --src-repo-id TacVerse/xtac-umi-g1-arrange-desk-items-a \
  --dst-repo-id local/desk-items-a-rebased-v1 \
  --session-starts 0 87 349 586 851 \
  --left-home "${LEFT_HOME[@]}" \
  --right-home "${RIGHT_HOME[@]}"
```

- 使用不同的源和目标目录，不传 `--overwrite`。视频优先用硬链接，不要原地编辑派生视频；跨文件系统可能需要完整复制，事先核对可用空间。
- [输出逻辑](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L273-L335)将新数据的 `state/action` 写为 20D，保留开度，剔除异常集后重编号，重建位姿统计。`meta/rebase.json` 保存 Home、会话、锚点、偏航、丢弃原因和新旧集号映射。原始 29D 文件不变。
- **不能把脚本输出直接当作 Gento 已标定的数据。** 它按 Flexiv 各臂自身 World 和 Home 工具轴设计，输出说明也写死为 Flexiv。移植时须明确标注 Gento 使用的 `base_link`、RS00 TCP 轴和真实 Home，校验实际位姿列，不能仅凭继承的 `mirrored-v1` 元数据判定输出轴向。
- 若必须全程只读 29D 文件，可在自己的 DataLoader 中用固定的会话参数动态应用上述公式。这是项目适配，官方示例默认生成新数据集；两种路径不能叠加。

### 4.5 Rebase 后如何得到训练用的相对数据？

[官方 Rebased 训练 YAML](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/configs/_examples/pi05_base_xtac_umi_g1_clean_plates_fwd04_rebased_1014_h100.yaml#L28-L38) 读取上一步生成的 20D 数据。以下是相关字段，实际 `repo_id` 要指向自己的派生集。

```yaml
data:
  type: LeRobotXtacUmiDataConfig
  use_head_camera: false
  use_delta_cartesian_actions: true
  use_relative_pose_actions: false
  base_config:
    tactile: false
    prompt_from_task: true
```

模型数值输入为 20D 绝对状态。设 `current` 为 Rebase 后的当前状态，`future` 为 Rebase 后的未来绝对块。下面的切片表示**归一化之前**的标签：

```python
labels = future.copy()
labels[:, 0:9] -= current[0:9]       # 左手 XYZ + 6D
labels[:, 10:19] -= current[10:19]   # 右手 XYZ + 6D
# 第 9、19 维保留各未来时刻的绝对开度
```

服务器[先反归一化，再执行动作逆变换](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/policy_config.py#L75-L88)，对同样的两个切片加回请求时的当前状态。**不要把 6D 差值直接当作旋转。** 位姿不动时，方案二的 6D 差值为六个零；方案一的零旋转则编码为单位矩阵的前两列。方案二逐项相加只恢复六个数，不保证预测的两列已正交。Gento 端应在相加后检查有限值、拒绝零列或近共线列，再正交化得到旋转矩阵。

源码：[开关互斥与 9/1/9/1 掩码](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/training/config.py#L753-L768) · [DeltaActions / AbsoluteActions](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/transforms.py#L209-L246)。两个开关不能同时打开。`use_delta_cartesian_actions` 只做差值，**不会**自动运行 Rebase。

### 4.6 双手协作的限制

官方脚本分别对齐左右手，不是把整张桌子做一次刚体变换。若示范初始间距 30 cm、机器人 Home 间距 40 cm，两手随后各向内移 10 cm，示范最后相距 10 cm，分手映射后可能相距 20 cm。该例假设两手共线且方向一致。

对整理桌面、翻页等任务，需在同一基座系检查手间距离、相对朝向和接触位置。若误差过大，另做“左右手共享工作区变换”的实验，不能把它称作官方原版。相关推导见[双手几何和共享变换](./UMI-Gento-session-retarget-zh.md)。

## 5. Gento RS00 的复现顺序

### 第一步：固定工具约定和视觉输入

保持底盘静止、Lift = 660 mm。由关节反馈做 FK，按[本机法兰到 RS00 指尖的定义](./UMI-Gento-TCP-alignment-zh.md)得到左右 TCP，并与实际开度拼成 20D。确认左右次序、米制、6D 前两列、指尖原点和 `mirrored-v1`。客户端已经给出目标工具轴时，不再叠加 Flexiv 专用换轴或左手 180° 修正。

首轮以两路腕图和任务指令为共同输入，先不启用触觉。确认相机左右、安装朝向、裁剪、颜色和时间戳；不要直接复用餐盘任务提示词。若以后加头图或 N0 触觉分支，单独记录输入变更并重新训练对照。

### 第二步：先跑方案一，再决定是否做方案二

1. 在 `xense-openpi` 根目录，以第 3 节官方完整 YAML 为模板建立 `configs/gento_desk_relative.yaml`。将 `repo_id` 换为 `TacVerse/xtac-umi-g1-arrange-desk-items-a`，保持 `drop_head_pose: true`，双腕版改为 `use_head_camera: false`。根据训练机资源调整批量、并行设备和权重路径，不照搬 8 卡配置。
2. 若需要绝对位置输入，先按第 4 节核对 Home 与五个会话，再以官方第二份 YAML 建立 `configs/gento_desk_rebased.yaml`。指定派生集 `repo_id`，不要指回原始 29D 集。该模型部署时的工具轴和准备姿势必须与离线 Home 相符，参见[官方部署配置](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/runs/fwd04-rebased.yaml#L5-L15)。
3. 固定相同训练/验证集和相机条件。官方脚本默认用全部保留集算 Anchor；若要报告留出效果，应拆分后仅用训练集或独立标定样本拟合，再对验证集应用固定参数。不要用测试集估计锚点或归一化统计量。

### 第三步：分别算统计量、训练、验证服务

以下是[官方命令格式](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/README.md#L277-L305)的本地复现模板，不是运行记录。先准备完整训练集、对应 YAML 与权重。`DATA_ROOT` 是第 4.4 节的父目录，`OPENPI_LEROBOT_DATASET_ROOT` 则要指到包含 `meta/`、`data/`、`videos/` 的具体数据集。若 YAML 已指定 `data.base_config.dataset_root`，[它优先于环境变量](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/training/config.py#L118-L129)。避免两个路径指向不同数据，尤其不要用原始 29D 数据给方案二计算统计量。

```bash
CFG=gento_desk_relative  # 方案二改为 gento_desk_rebased
case "$CFG" in
  gento_desk_relative) DATASET=TacVerse/xtac-umi-g1-arrange-desk-items-a ;;
  gento_desk_rebased)  DATASET=local/desk-items-a-rebased-v1 ;;
  *) exit 1 ;;
esac
export OPENPI_LEROBOT_DATASET_ROOT="${DATA_ROOT:?需要本地 LeRobot 数据根目录}/$DATASET"
RUN=desk_v1
python scripts/compute_norm_stats.py --config-name "$CFG" --skip-hub-sync &&
  python scripts/train.py "$CFG" --exp-name="$RUN"
```

训练完成后选择实际存在的检查点目录名 `STEP`，在同一配置下加载：

```bash
python scripts/serve_policy.py policy:checkpoint \
  --policy.config="$CFG" \
  --policy.dir="checkpoints/$CFG/$RUN/${STEP:?指定已保存的检查点目录名}"
```

[统计脚本](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/scripts/compute_norm_stats.py#L48-L57)会选择对应的状态与动作转换。方案一应统计 2D 开度与局部动作，方案二应统计 20D 绝对状态与逐项差值。派生集 `meta/stats.json` 中的绝对动作统计不能替代训练统计量。两套权重、统计量、解码器和相机配置不可混用。

### 第四步：验收清单

- [ ] 抽查五个会话中多集的 `action[t]` 与 `state[t+1]` 对齐，末帧和集边界单独处理。
- [ ] 方案一：先做零动作，再用非零手腕偏航、非共轴旋转和多步开度变化测试编码与解码。两手整段一起平移并旋转世界参考轴后，局部动作应不变。
- [ ] 方案二：Anchor 代入后等于 Home；第 1 节的高度算例得到 92、95、98、100 cm；左右手开度没有被差分。检查弃集、重编号和实际输出工具轴。
- [ ] 两套方案都把已知绝对目标经过训练编码、归一化、反归一化、解码，检查目标位置、旋转角、开度和左右手顺序。用延迟请求测试是否误用了返回时的新状态。
- [ ] 用[只读客户端](./skye-umi-client.md)检查 `(H, 20)` 返回值和腕图输入。不要直接照搬官方 Flexiv 启动命令；其 `dry-run` 也可能在复位时移动机械臂。
- [ ] 记录留出任务的手间几何误差、接触点误差和实际任务成功次数。公式往返只证明编解码一致，不代表真实桌面和物体已对齐。

**如何选择下一步：** 若方案一在双手配合上表现不足，先确认腕图能否看到相关物体和另一只手，再比较方案二或显式增加手间状态。17D 手间状态、左右手共享场景映射、N0 世界轴矩阵增量都是[本项目的扩展实验](./UMI-Gento-session-retarget-zh.md)，不属于上述两份 Xense 官方配置。
