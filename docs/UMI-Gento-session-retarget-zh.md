# TacVerse UMI → Gento RS00：保留 29D 数据格式，训练相对 TCP 动作

2026-12-15 · 实验设计，尚未验证训练效果或实机成功率。适用：Gento Skye v1、双 Xense RS00、底盘静止、Lift 固定 660 mm。本文只讨论 TCP 重定向与 VLA 接口，不涉及 IK。

**固定的是 TacVerse Head-view 的文件格式，不是模型的输入输出表示。** 原始 Parquet 保留 29D 绝对 `observation.state` 和 29D 绝对 `action`。训练时由 DataLoader 构造相对动作；部署时由服务器还原为机器人可用的绝对 TCP 目标。不覆盖原始数据，不需要为三组实验各改写一份数据集。

**先复现 [Xense openpi 官方方案一：2D 开度 + 20D 局部相对动作](./Xense-openpi-UMI-retarget-zh.md)。** 下文 A/B/C 是本项目的扩展实验，不是官方配置。扩展时优先评估实验 C：用 17D 手间相对状态替换 2D 开度，动作定义不变。它不依赖不同采集会话的原点和水平朝向，但模型不能直接读取双手在工作区的绝对位置。实验 A 保留原方案作对照，实验 B 用来区分动作和状态各自的影响。

直接看第 4 节的数据约定、第 5 节的三个实验和第 6 节的验收方法。第 1–3 节保留四条技术路线、Xense 官方实现与双手几何算例。下文用“路线 1–4”指文献方法，用“实验 A/B/C”指本项目的训练组合。

## 1. 其他团队通常怎么做？

先分清三个问题：**文件存了什么，模型真正看到了什么，机器人怎样还原目标？** 文件有绝对 TCP，不代表模型一定读它。要把一段示范按原位置回放到真实桌面，必须知道桌面在哪里；要让模型根据腕图预测指尖下一步怎么动，则未必需要把两套世界坐标对齐。

### 路线 1：以当前 TCP 为参考，绕开两个世界的原点差异

**Stanford UMI。** 同一场景的双手示范定位到同一张地图，方便计算左手相对右手的位姿。模型读取腕图、相对当前手的历史运动、开度及双手相对位姿。它预测的是“从现在这只手出发，未来每一步要到哪里”。部署时，把同一段预测放到机器人当前实测的手上，不从上一条预测逐步累加。

这不要求把采集地图配准到机器人底盘，但双臂之间仍须有已知的空间关系，工具几何、腕相机视角和观测时延也要匹配。双臂配置里的 20D 是**动作**维数，不是双手绝对 State 的证据。

依据：[论文 PD2、图 6](https://arxiv.org/html/2402.10329) · [双臂配置](https://github.com/real-stanford/universal_manipulation_interface/blob/d095ba9590df789df5189eea5ee7e431689038a6/diffusion_policy/config/task/umi_bimanual.yaml#L78-L120) · [训练时选锚点](https://github.com/real-stanford/universal_manipulation_interface/blob/d095ba9590df789df5189eea5ee7e431689038a6/diffusion_policy/dataset/umi_dataset.py#L334-L367) · [真机观测和解码](https://github.com/real-stanford/universal_manipulation_interface/blob/d095ba9590df789df5189eea5ee7e431689038a6/umi/real_world/real_inference_util.py#L100-L206)。

- **[RDT2](https://arxiv.org/html/2602.03310)**：机器人起姿尽量复现采集时的腕相机视角。[公开 FM 推理入口](https://github.com/thu-ml/RDT2/blob/0797b4c65e588e088d41602685e00dc2bc95852f/deploy/inference_real_fm.py#L379-L404)给模型的 `state` 填零，却仍读取机器人 TCP，用于[转换工具参考点并还原绝对目标](https://github.com/thu-ml/RDT2/blob/0797b4c65e588e088d41602685e00dc2bc95852f/deploy/umi/real_world/real_inference_util.py#L155-L224)。这一结论限于该入口。
- **[HiFi-UMI，式 2](https://arxiv.org/html/2607.25895)**：头戴双目用于重建双手轨迹，策略视觉来自腕部。每手的预测块以当前手为共同锚点，平移在该手的局部轴上表达，开度保持绝对值。双手共 20 个有效动作通道。
- **[Robot-Matched Soft Fingers，§2.2](https://arxiv.org/html/2611.03779v1)**：采集 20D，模型只读 17D 数值状态，即手间相对位姿 9D、两个开度 2D、两手各自看到的竖直方向 6D。后者保留两手一起倾斜时的信息。
- **[UMI on Legs，图 3–4](https://arxiv.org/html/2407.10353)**：高层从腕图预测相机坐标下的未来末端轨迹，底层在任务系跟踪并补偿身体运动。这里的任务系不等于给采集桌面做标定。

**对 Gento 的意义**：只把动作改成局部增量，不能自动对齐绝对 State。实验 B 仍需要统一工作区；实验 C 连模型的数值状态也不依赖会话原点和偏航，才可以省去这一步。

### 路线 2：标定采集环境与机器人的共同工作空间

- **[TouchGuide，§III-B](https://arxiv.org/html/2601.20239v6)**：采集前标定 Vive 追踪世界与机器人基座的关系，再用工具几何得到追踪器到末端的外参。模型读取基座下的 **Absolute EE State**，预测相对块起点的 **Relative EE Action**。作者解释，只看一个时刻时，当前手相对自身永远是单位位姿。这一组合与实验 B 接近。
- **[HandUMI](https://arxiv.org/html/2611.22146)**：用 ChArUco 标定板定义桌面，分别标定控制器到指尖和桌面到机器人。其[部署文档第 4 节](https://murobotics-ai.github.io/handumi-sw/development/new_embodiment.html)要求实际测量 `robot_from_table`，不能拿仿真摆放参数代替。论文报告一次错误重标定导致 40 集需要事后补偿 1.9 cm 高度，说明还要用独立接触点验证。

**对 Gento 的意义**：如果能在示范和真机侧找到同一套静止参照，这是最直接的路线。工具外参决定“指尖在哪里”，场景外参决定“书在哪里”，不能用其中一个修正另一个。

### 路线 3：用首帧头部位置和双手前向建立参考系

**[EgoMI，§III-C、IV-A](https://arxiv.org/html/2511.00153v2)** 每集取起始头部的水平位置 `(head.x, head.y, 0)`，将左右手的前向投影到水平面后取平均偏航。没有把头部高度当作原点高度。磁盘保存 29D 绝对数据；训练时保留右手在对齐世界系下的姿态，左手和头部改为相对右手。

这说明可以利用头部提供的部分信息，不必让人的眼睛与机器人的眼睛重合。但 EgoMI 不会替我们恢复 TacVerse 中的桌面高度，也不能直接照抄其他夹爪的前向轴。

### 路线 4：用已知机器人起始 TCP 作为映射锚点

**[FastUMI，图 6、式 1–6](https://arxiv.org/html/2409.19499)** 使用已知的相机到抓手中心偏移，以及机器人基座下已知的初始抓手位姿，生成绝对 TCP 轨迹。它另列的相对轨迹使用相邻帧，不能直接当作本项目的整块相对动作。

**[Xense xense-openpi](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L1-L39)** 不要求把某位操作者的眼高对应到机器人的眼高。它从一批示范中找出典型起姿，再将动作放到机器人的指定起姿上。这是没有共同标定板的历史数据值得先验证的路线。

### 为什么不能用身高直接修正 Z？

假设两位操作者的眼睛分别离桌面 80 cm、105 cm，指尖都在桌面上方 5 cm。如果各自以眼睛为原点，指尖高度分别是 −75 cm、−100 cm；如果以桌面为零，两人都是 +5 cm。**25 cm 是这个例子的参考高度差，不是要给轨迹补上的身高差。**

如果两人共用同一个没有重置的追踪世界，桌子也没动，换人不会自动改变书角坐标。逐集减掉头显首帧反而可能引入差异。机器人腰部圆心 O 可用于描述机身，双眼可用于观察场景，但它们本身都不能告诉我们书放在哪里。固定 Lift 也不等于固定指尖高度。

## 2. Xense 官方到底怎么做？

### 2.1 保留 20D 绝对状态：训练前按会话重定向

关键源码：[rebase_umi_dataset.py 的方法说明](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L1-L39) · [会话划分与首帧统计](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L221-L278) · [位置和旋转的变换](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/rebase_umi_dataset.py#L138-L155)。

1. **按会话分组**：可以给出会话起始集编号，也可以按相邻示范的起始双手中点跳变估计边界。剔除追踪异常的示范。
2. **分别统计左右手**：每个会话取有效 Episode 的首帧，分别求左、右 TCP 的平均位置和平均旋转。
3. **校正水平前向**：29D 数据带头显时，可由各集起始头部的平均旋转提取偏航，让操作者前方对应机器人前方。没有使用头显 XYZ 或操作者身高。
4. **测量机器人 Home TCP**：机器人处在指定的起始关节姿势时，读取每只手在各自机械臂参考系中的真实 TCP 位姿。
5. **逐手放置轨迹**：每只手先减去自己的会话起点，将位移按偏航转向，再加上自己的 Home 位置。旋转也先求相对会话起姿的变化，换轴后再应用到对应 Home 朝向。
6. **一起转换状态和动作**：`observation.state` 与 `action` 使用相同的变换，开度不变。输出左 10D、右 10D，去掉头显 9D；在 `meta/rebase.json` 中保留起姿、会话和剔除记录。

**为什么不是每集重新归零？** 同一追踪世界里，某集起始时手离书近了 3 cm，这个差别可能是真实的。每集都把该手强行放回相同的 Home，会擦掉这 3 cm，也会把每集起始手腕朝向的差别传给整条轨迹。会话锚点固定，动作块锚点则随每次预测更新。

[官方绝对状态训练配置](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/configs/_examples/pi05_base_xtac_umi_g1_clean_plates_fwd04_rebased_1014_h100.yaml#L1-L34) 使用 `use_delta_cartesian_actions: true`。沿着[配置分支](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/training/config.py#L753-L768)追到 [DeltaActions](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/transforms.py#L209-L246)，可以看到每手 9 个位姿分量逐项相减，包括 6D 旋转；开度除外。**离线重定向用矩阵，不等于训练动作也用矩阵相对旋转。** 本项目只借鉴前者。

[对应部署配置](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/runs/fwd04-rebased.yaml#L5-L15)要求回到与重定向一致的起姿，并关闭重复的夹爪轴转换。Flexiv 的工具轴不能原样套到 Gento 上。

### 2.2 另一套配置：模型只看两个开度和图像

[另一份训练配置](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/configs/_examples/pi05_base_bi_flexiv_umi_g1_clean_plates_1011_h100.yaml#L27-L38) 开启 `use_relative_pose_actions`。[策略转换代码](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/src/openpi/policies/xtac_umi_policy.py#L74-L148)仍接收 20D，将完整绝对状态留给解码器，交给模型的数值状态只剩两个开度。动作在当前手的局部系里预测，服务器再还原到实测 TCP 上。

因此，不能看见客户端发送 20D 就判定模型读取绝对 TCP。[通用示例 README](https://github.com/XenseRobotics-AI/xense-openpi/blob/50c81969873688f863df77e37b76b3233be39a6f/examples/xtac_umi_bi_flexiv_rizon4_rt/README.md#L24-L43) 中的“不做世界系转换”也不排除专用配置提前离线换系。两份配置的视觉输入也不同，不能直接当作只改状态的对照实验。

## 3. 为什么 Gento 不照搬左右手分别映射？

**翻页的区别在于两只手要在同一本书上配合。** 假设双手在一条水平线上，示范开始时相距 30 cm，随后各向内移 10 cm，最后相距 10 cm。若机器人起姿相距 40 cm：

- 分别贴合两手起姿：两边各移 10 cm 后还隔着 **20 cm**。
- 两手共享变换：示范的间距仍从 **30 cm 变到 10 cm**；但中点对齐后，两个起点各距机器人指定起姿 5 cm。

这是几何算例，不是实测。一个刚体变换无法同时满足两种不同的手间距。应检查起姿是否对应，必要时重新选取机器人任务起姿，不靠缩放或分别平移两手消除误差。

<details>
<summary>换一个机器人起始间距，结果会怎样？</summary>

固定示范从 30 cm 收到 10 cm，两手对称，机器人和示范的水平轴一致。独立贴合时，最终间距等于机器人起始间距减去 20 cm；共享刚体变换时，最后始终是 10 cm。

- 起始 30 cm：独立贴合后 10 cm，共享变换后 10 cm。
- 起始 35 cm：独立贴合后 15 cm，共享变换后 10 cm；后者每手起点相差 2.5 cm。
- 起始 40 cm：独立贴合后 20 cm，共享变换后 10 cm；后者每手起点相差 5 cm。

这是一维演示。真实双臂应先换到同一基座系，比较完整的手间位置向量和相对旋转，不能仅比较距离。

</details>

### Stanford UMI 的消融实验说明了什么？

- **双手叠衣**：[论文 §V-C](https://arxiv.org/html/2402.10329) 中，保留手间相对位姿时成功 **14/20（70%）**，训练和评估都移除这项信息后为 **6/20（30%）**。说明手间关系有助于该任务的协调。它比较的是策略输入，不是直接比较 Xense 分手映射与本方案。
- **摆杯**：[论文 §V-A](https://arxiv.org/html/2402.10329) 中，整块相对当前手成功 20/20，逐步增量 16/20，绝对动作 5/20。绝对动作组用桌面标记对齐 SLAM 与机器人，作者怀疑标定误差导致偏差。它比较的是**动作表示**，不能推出绝对 State 不可用。

实验 A/B 让模型从同一参考系中的两个绝对 TCP 获得手间关系，实验 C 直接提供手间相对位姿。三者都以原始双手同步测量为准，不分别移动左右手来凑指定起姿。

## 4. 数据层：原始 TacVerse Head-view 不变

### 4.1 29D 文件里存了什么？

按 [Head-view 合集](https://huggingface.co/collections/TacVerse/tacverse-xtac-umi-g1-head-view)和 [TacVerse 官方规范 §5.2–5.4](https://huggingface.co/datasets/TacVerse/TacVerse)，LeRobot v3.0 的 `observation.state` 与 `action` 都是 `float32[29]`。以下切片含起点、不含终点：

- `[0:10]` 左手：位置 `[0:3]`、旋转 `[3:9]`、开度 `[9]`。
- `[10:20]` 右手：位置 `[10:13]`、旋转 `[13:19]`、开度 `[19]`。
- `[20:29]` 头显：位置 `[20:23]`、旋转 `[23:29]`。这是头显在会话世界中的位姿，不是手相对头部的位姿，也不是 Gento 头部的控制指令。

三个位姿都在同一会话世界系下，位置用米，6D 按顺序拼接旋转矩阵的前两列。TCP 固定在闭合指尖中心。保留 `mirrored-v1`，已导出的左手不再转 180°。开度按各夹爪标定行程归一化到 `[0,1]`。

**原始 `action[t]` 是同一集下一帧的实测 `observation.state[t+1]`，不是控制命令或增量。** 末帧保持最后状态。相对标签只在取训练样本时构造，不回写 `action` 列。

头部双目、双腕 RGB、四路触觉原图、`observation.tracker_confidence` 和触觉派生字段全部保留。首轮只预测双手，不把头显 9D 塞进动作。模型实际使用的图像和触觉视角要与实机匹配；是否使用头部图像与是否预测头部运动是两个不同的选择。

### 4.2 本轮主数据：整理桌面物品，5 个会话

[arrange-desk-items-a 的 info.json](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-arrange-desk-items-a/blob/main/meta/info.json) 记录 **1,119 集、2,287,655 帧、30 Hz**，`tracker_mount_revision` 为 `optical-v1`。[sessions.json](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-arrange-desk-items-a/blob/main/meta/sessions.json) 给出 5 段 `episode_index`，按左闭右开读取：

- `0909`：[0, 87)，87 集。
- `0910`：[87, 349)，262 集。
- `0911`：[349, 586)，237 集。
- `0914`：[586, 851)，265 集。
- `0915`：[851, 1119)，268 集。

这些是元数据边界，不是已验证的标定结果。不能假定五个会话共享同一原点或前向，也不能把一个任务的会话数推广到整个合集。检查双手时序同步、跟踪置信度、失跟跳变、左右互换和工位变化；不让样本块跨过重定位或集边界。

**另一个任务，仅作历史对照**：[翻页数据](https://huggingface.co/datasets/TacVerse/xtac-umi-g1-flip-bound-document/blob/main/meta/sessions.json) 是 1 个会话、197 集、639,580 帧。此前在前 5 集、17,052 帧上固定同一目标，仅替换用于对齐的首帧头显，目标位置就变化 4.65–6.35 cm。详见[历史复验](./UMI-Gento-TCP-alignment-zh.md#4-翻页任务从旧图到双眼对齐)。这不是整理桌面任务的测量结果。

### 4.3 哪些实验需要按会话对齐？

**实验 A/B 需要，实验 C 的数值状态和动作不需要。** A/B 要让同一工位上的同一点在训练和部署时具有相同的绝对坐标。记 `W` 为当前会话的采集世界，`B` 为 Gento 的 `base_link`。对每个稳定会话分别确定 `W → B` 的固定映射 `M`，由水平旋转 `Q` 与平移 `d` 组成。两边须已重力对齐，长度用米。

如果另接入已经逐集按首帧头显归零的[背包版导出](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/v0.5.0/common/coordinates/)，A/B 需先用保存的锚点恢复统一会话系，或逐集对齐到共同实物。不能直接平均不同原点下的首帧坐标。

#### 优先：能在两边找到同一实物参考

选定位垫的同一个角为原点，沿一条**有方向**的边指向前方，竖直向上为 +Z，+Y 向左。分别测该角在 W、B 中的位置 `a_W`、`a_B` 以及前向的水平角。桌面本身只能给高度和法向，不能确定平面内的原点或偏航。

将 W 的前向旋到 B 的前向得到 `Q`，再取 `d = a_B − Q a_W`。用没参与求解的另一个角检查。书如果会移动，就用固定定位垫建系，不要跟着翻动的书页更新映射。

#### 备选：旧数据没有标定板，但有可比的起姿

1. 在同一会话的训练数据中，先确认起始腕图、手间距和任务阶段相近。每集取一个有效起始帧，计算左右 TCP 中点，再对这些中点求平均，得到 `m_W`。Gento 固定 Lift = 660 mm，在相同任务阶段通过关节反馈和 FK 得到两手真实 TCP，中点记作 `m_B`。不指定 100 cm 高度，不用双眼高度代替 TCP。
2. 优先用作业区前向确定偏航。若采集者起始时确实面向工作区，可以用各集头显首帧水平朝向的圆均值估计前向；不使用头显 XYZ。只有中点、没有可靠朝向，不能唯一确定 `Q`。
3. 取 `d = m_B − Q m_W`。此时中点重合，但两手各自的位置、姿态和触桌高度仍须验证。没有独立场景参照时，这只是候选映射。

#### 只变换训练样本，不改原始文件

A/B 在 DataLoader 中对当前与未来的两手绝对位姿应用同一个 `M`。如果需要在 B 中分析头部轨迹，头部也应用相同的世界变换：

```text
位置：p_B = Q p_W + d
朝向：R_B = Q R_W
开度：g_B = g_W
```

`Q` 只改变参考轴，不把每只手的初始朝向单独替换成机器人的朝向。整段不重算 `M`，不缩放。另存会话范围、剔除原因、参考点、偏航来源、实测起姿、`M` 和单位，便于复验。

**为什么 A/B 不能等到预测完再对齐？** 假设示范与机器人前向相差 90°。在示范中沿 +X 移动 3 cm，换到机器人坐标可能是沿 +Y 移动 3 cm。世界系位置相减能消掉原点平移，却消不掉轴向差异。即使实验 B 的局部动作能消除这两种差异，它的绝对 State 仍然需要对齐。

## 5. 同一份数据，三种训练实验

- **实验 A · 基线：20D 绝对 State + 20D 世界系相对 Action。** 状态是映射到固定工位的双手 TCP 和开度。动作沿工位坐标轴表达，采用 N0 的矩阵相对旋转算法。
- **实验 B · 对照：20D 绝对 State + 20D 局部相对 Action。** 状态与 A 完全相同，只把每手的动作改为沿自身当前 TCP 轴表达。A 与 B 比较动作参考系。
- **实验 C · 优先评估：17D 相对 State + 20D 局部相对 Action。** 动作与 B 相同，模型改读手间位姿、两手各自看到的竖直方向和开度。B 与 C 比较状态表示。

例如手腕水平转了 90°，指尖前向恰好指向工位左侧。向指尖前方移动 3 cm，在 A 里写成“工位向左 3 cm”，在 B/C 里写成“这只手向前 3 cm”。解码后应到达同一个物理位置。

### 5.1 实验 C 的 17D 状态是什么？

参考 [Robot-Matched Soft Fingers §2.2](https://arxiv.org/html/2611.03779v1)。设 `p_L, R_L` 和 `p_R, R_R` 为同一时刻、同一参考系里的左右 TCP，`u = (0, 0, 1)` 表示竖直向上。训练用本会话的 W，推理用已重力对齐的 `base_link`。约定下列模型输入顺序：

- `[0:3]`：右手看左手的位置，`R_Rᵀ (p_L − p_R)`。
- `[3:9]`：右手看左手的旋转，取 `R_Rᵀ R_L` 的前两列。
- `[9:12]`、`[12:15]`：左手和右手各自看到的上方向，`R_Lᵀ u`、`R_Rᵀ u`。
- `[15:17]`：左、右绝对开度。

这里是**左手相对右手**，不是当前手相对自身。两手一起倾斜时，手间关系可能不变，上方向能补回这部分信息。两手一起平移或绕竖直轴整体转动时，17D 数值不变。因此 C 不需要求五个会话到 Gento 的映射，但也无法单靠这 17 个数判断双手离桌面多高、物体在哪里。需要可用的视觉信息，双手工具轴、基座关系和传感器时延仍须核对。

### 5.2 DataLoader 如何构造动作块

取当前观测时刻 `t`，未来步 `j = 1…H`。在同一集内，未来绝对目标取 `observation.state[t+j, :20]`，等价于 `action[t+j−1, :20]`。不要把 `action[t]` 当作当前锚点，也不要再错移一帧。末尾不足 `H` 步时截断并屏蔽无效步，或跳过该窗口。

以下对每只手分别运算。`p₀, R₀` 是该手在 `t` 的实测位姿，`pⱼ, Rⱼ` 是未来绝对位姿。**同一块的所有目标共享 `t`，不逐帧累加；下一次预测才换锚点。** 始终先从 6D 还原旋转矩阵，在物理单位下计算，最后才编码和归一化。

**实验 A：世界轴。** 平移直接相减，解码时增量旋转乘在当前旋转左边。

```text
训练：Δpⱼ = pⱼ − p₀             ΔRⱼ = Rⱼ R₀ᵀ
解码：pⱼ = p₀ + Δpⱼ            Rⱼ = ΔRⱼ R₀
```

**实验 B/C：当前 TCP 局部轴。** 平移需转到当前手的坐标轴，解码时增量旋转乘在当前旋转右边。

```text
训练：Δpⱼ = R₀ᵀ (pⱼ − p₀)      ΔRⱼ = R₀ᵀ Rⱼ
解码：pⱼ = p₀ + R₀ Δpⱼ         Rⱼ = R₀ ΔRⱼ
```

三组每步动作都是左手 10D、右手 10D。每手依次为 `Δp`（3D）、`ΔR` 的前两列（6D）、**未来绝对开度**（1D）。开度不做差。零旋转增量对应单位矩阵，6D 是 `(1, 0, 0, 0, 1, 0)`，不是六个零。

### 5.3 推理端仍然返回绝对 TCP

1. **机器人 → 服务器**：用 FK 和 RS00 工具外参得到 `base_link` 下的双手绝对 TCP，加左右开度，发送当前 20D 实测值、时间戳、匹配的图像与指令。这里的 20D 是通信数据，不是对模型输入维数的限制。
2. **服务器 → 模型**：按请求保存原始 20D 作为解码锚点。A/B 在训练时已统一到固定工位 B，直接使用同定义的 20D；C 从 20D 构造上述 17D。再使用对应训练统计量归一化。**17D 本身无法恢复绝对位置，不能丢掉请求时的 20D。**
3. **模型 → 服务器**：预测 `(H, 20)` 有效动作。反归一化后将 6D 正交化还原为旋转矩阵，用第 5.2 节对应公式和该请求的原始锚点解码。不能换成服务器返回时刻的新反馈。
4. **服务器 → 机器人**：返回 `base_link` 下 `(H, 20)` 绝对 TCP 目标和开度。客户端不再累加、旋转或重复换系。若沿用按原始 W 训练的旧权重，须按旧接口单独处理输入 `M⁻¹` 与输出 `M`，不能混用新方案。

### 5.4 为什么不能只写“跟 N0 一样”

- [N₀-Foundation 论文](https://arxiv.org/html/2608.29601)的 TacUMI 数据段采用 `T当前⁻¹ × T未来`，与原版 UMI 一样使用当前手的局部轴。解码是 `T当前 × ΔT`。
- 只有实验 A 采用 [N0-VTLA 的 ChunkDeltaToCurrentState](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/transforms.py#L411-L478) 的世界系矩阵约定。它不能直接处理实验 C 的 17D State。
- 该仓库的 [vtla_tactile_posttrain](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/training/config.py#L825-L852) [实际配置分支](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/training/config.py#L489-L502)则采用逐分量 `DeltaActions / AbsoluteActions`。仅打开 delta 开关不会启用矩阵版本。更换目标时要一起更换训练变换、统计量和解码方式。

[N0 的标准布局](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/policies/canonical_schema.py#L43-L57)使用 32D 容器，双臂动作前 20 维有效，其余填充并屏蔽。该后训练配置[读取原始状态](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/policies/canonical_tactile_policy.py#L143-L165)，π0.5 将归一化状态[离散化为提示词 Token](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/models/tokenizer.py#L22-L29)。实验 C 需显式适配状态、填充、统计量与分词；先用完整位姿生成动作标签，再压成 17D 模型输入。不能把头显 9D 填入预留动作槽，也不能把 17D 直接当作两个绝对 TCP。

还有一个容易漏掉的格式差异：[Stanford 的 6D](https://github.com/real-stanford/universal_manipulation_interface/blob/d095ba9590df789df5189eea5ee7e431689038a6/umi/common/pose_util.py#L86-L113) 取旋转矩阵前两**行**，[TacVerse](https://huggingface.co/datasets/TacVerse/TacVerse) 和 [N0-VTLA](https://github.com/neoteai/N0-VTLA/blob/5146e06499099fb14fcc44afdf037b6eeeeaeb89/n0vtla/transforms.py#L379-L410) 取前两**列**。跨实现应先按来源还原矩阵，再按目标约定编码。

## 6. 怎么判断方案能不能用

1. **固定对照条件**：三组用相同 Episode 划分、视觉与触觉输入、指令、预测长度、初始化权重和训练预算。只用训练集拟合统计量，每组单独保存状态定义、动作编码、归一化参数和解码器版本。不要用不同归一化空间里的 loss 直接排名。
2. **编码往返**：取留出集的已知未来目标，依次通过编码、归一化、反归一化和解码。用零运动、非零偏航、不同手腕朝向、多步旋转及开度变化检查每只手的绝对目标。往返正确只验证公式，不证明模型会完成任务。
3. **实验 C 的不变性**：给整段两手同时施加相同的平移和绕竖直轴旋转，检查 17D 状态与局部动作在数值容差内不变，解码后的绝对目标则应跟着整体移动。此检查不覆盖图像视角、触觉或工具外参差异。
4. **实验 A/B 的物理对齐**：检查双手间距和相对朝向是否保持，用未参与拟合的桌角、定位垫方向及触桌点测量位置和角度误差。不能用中点重合代替工位验证。缺少独立参照时，映射只能标为候选。
5. **跨会话与真机评估**：先按整集留出验证数据，再单独报告整会话留出的结果。若 A/B 需要为新会话标定，只能用独立参考或预留的标定样本，不能用测试集起姿拟合。报告每手位置误差（mm）、旋转角误差（°）、开度误差和手间几何误差，并在相同物品摆放下比较整理桌面任务的成功次数与总次数。

**决策依据**：先用 A 和 C 验证两端方案，再用 B 区分动作参考系与状态表示的影响。只有在跨会话表现和实际任务成功率支持时，才把 C 选为部署方案。本文没有更改训练代码、客户端或远端模型。

本机参考：[TCP 定义、SDK 与历史对齐实验](./UMI-Gento-TCP-alignment-zh.md) · [采集数据格式和实拍标注](./TacCap-LeRobot-TCP-state-action-zh.md) · [只读客户端与接口](./skye-umi-client.md)。
