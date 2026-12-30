# LESO 视线导引:需求、原理与实现方案

> **状态(2026-12-28/29)**:节点只有这一个导引(实现文档 P15)。它不依赖目标宽度先验,不依赖由宽度缩放的距离估计,也不读任何像素门限;2026-12-28 之前的第二个导引后端、它的相对 IMM-UKF 估计器和只供它们使用的参数已从包里删除。
> - 本文分三部分:需求(§1)、原理(§2)、实现方案(§3)。逐项的实现细节、参数全表、测试与验证、代码索引和带日期的研发记录在 [leso_dev_plan.md](leso_dev_plan.md),下文简称“实现文档”。
> - 代码是 drone_interceptor 的提交 `2f012bd`(含 P11–P14;去宽度的重构在 `ed6b916`)加上 2026-12-28/29 的单后端化(实现文档 P15),后者未提交;参数值取自 `config/interceptor_params.yaml`,真机与仿真共用这一份。文中标“剖面”的数值都是这份文件里的值。
> - 附录是 2026-11 的原方案(v1)和 2026-11-19 的 v2 修订,原文存档。其中已经被取代的说法在附录开头的对照表里逐条列出。

## 1. 需求

### 1.1 问题

导引在一个 ROS 2 节点里计算,指令经 `apm_bridge` 送到飞控。它要在下面的条件下把载具引导到与目标相撞,并且让目标始终留在画面里:

- **没有距离。** 相机量不到目标的距离和接近速度。导引是纯视觉的:剖面里雷达中段是关的,本机速度来自 IMU 积分。
- **不知道目标有多大。** 目标的实际尺寸事先不知道,同一套系统要对付不同的目标。“焦距 × 目标宽度 ÷ 框宽”这种测距需要宽度,宽度猜错,距离就按同样的比例错。
- **目标在机动。** 目标高速飞行并且会转弯,末段留给修正的时间很短。
- **量测噪声大。** 跟踪器给出的框,中心逐帧抖动。尺寸的快噪声不大,约 2%;但框过了界或者跟踪器换了框时,尺寸会跳变一到两成以上。
- **画面跟随机体和云台的转动而动。** 机体的滚转和俯仰、云台的转动都会让目标在画面里移动,单轴云台补偿不了滚转。

### 1.2 要求

1. **不依赖目标宽度,也不依赖由宽度得到的距离。** 用户 2026-12-18 的要求(实现文档 P8):“请改进 drone_interceptor 中的 leso 控制算法,彻底不依赖 estimation.w_guess(因为不可能事先知道目标的实际宽度),及相关距离估计。请研究、实现并验证。”(宽度先验 `estimation.w_guess` 这个参数本身已于 2026-12-28 删除,实现文档 P15。)
2. **只用手头真有的量。** 导引读什么、不读什么:

| 读取 | 用途 | 不读 |
|---|---|---|
| 框中心 `(u, v)` 和框的时间戳,配上时间戳对齐的相机位姿与 FC 姿态 | 实测视线角 (λ_az, λ_el) | 任何滤波后的相对状态(宽度先验时代的 IMM-UKF 估计器已于 2026-12-28 删除) |
| 每帧的框宽 `size_x` 和框高 `size_y`(像素) | 膨胀率 η | 目标宽度先验(2026-12-28 删除) |
| IMU:姿态 `R_b2n`、比力(算出 `a_world`)、加速度积分得到的本机速度 | 观测器的已知输入、本机闭合速度 `Vc_own` | 一切像素门限和逐像素增益(2026-12-28 删除) |

包里没有目标相对状态的估计器(2026-12-28 删除,实现文档 P15)。更早删除的参数:`leso.b0_source`、`leso.use_estimator_los`、`leso.sft_bpx_on`。

3. **通过 `LesoInput` 进入控制器。** 观测器的输出由节点填进这个结构;观测器没有输出时(第一帧之前、发射隔离期)它保持未激活,控制器走方位角率律和级联高度跟踪,与观测器的指令共用同一套尾段。(2026-12-28 之前节点还有第二个导引后端,由 `guidance.backend` 选择;它已删除,见实现文档 P15。)
4. **复用现有的基础设施。** 相机链(时间戳对齐的相机位姿、像素到视线的换算)、IMU 的姿态和比力、控制器的尾段(推力矢量、倾角帽、油门、角速率)照旧使用。新增的是观测器栈,以及它在控制器和节点里的接线。
5. **真机和仿真共用一套参数。** 调参只在 yaml 里。仿真任务脚本只写仿真自己的九个值:相机(`camera.width_px`、`height_px`、`fov_deg`)、`imu_bias`、`controller.v_des`、`controller.axis_drag_coeff`、`leso.debug_topic`、`leso.aim_drop_m`,以及脚本化悬停交接的 `controller.standing_start`。

### 1.3 术语

| 术语 | 含义 |
|---|---|
| 视线(LOS) | 从载具到目标的连线,由方位角 `λ_az` 和高低角 `λ_el` 给出 |
| 膨胀率 η | 框尺寸对数的变化率,等于到达时间的倒数 |
| 到达时间 `t_go` | 按当前的接近情况到达目标还需要的时间,`t_go = 1/η` |
| 本机闭合速度 `Vc_own` | 本机速度在视线上的投影,靠近为正。它只含本机的运动 |
| 尺度无关距离 `R_sf` | `Vc_own / η`,即本机闭合速度乘到达时间。它不含目标尺寸 |
| 观测器 | 每个视线角通道一个的三阶线性扩张状态观测器(LESO),估计视线角、视线角速度和集总扰动 |
| 通道 | 方位通道或高低通道:一个观测器加它的指令律 |
| 发射隔离期 | 任务起点之后 `leso.quarantine_s` 这段时间,观测器的角度通道还不更新 |
| 权限 | 通道指令的衰减系数,取值 0 到 1 |
| 剖面 | 一份参数文件。本文指 `config/interceptor_params.yaml` |

## 2. 原理

整个导引建立在下面几个式子上:

```
η       = d ln(size) / dt = Vc_true / R = 1/t_go        size = √(框宽 · 框高),单位像素
Vc_own  = v_own · ê_R                                   IMU 积分速度在视线上的投影,靠近为正
R_sf    = Vc_own / η                                    平滑之后;唯一的距离
b0      = clamp(1 / R_sf, 0.005, 2)                     观测器已知输入的尺度;没有距离时为 0

a_az    = clamp((N_eff · max(Vc_own, 6) · λ̇_f + a_sm) · cos(el), ±a_lat_max) · att
a_el    = clamp( N_eff · max(Vc_own, 6) · λ̇_f + a_sm,               ±a_lat_max) · att_el
```

其中 `a_sm` 是 §2.6 的平滑滑模项,`att` 和 `att_el` 是两个通道的权限,`λ̇_f` 是滤波后的视线角速度。

### 2.1 可观量与推理链

单目相机量不到距离 `R`,也量不到接近速度。能用的只有四样:视线角、框的像素尺寸、本机加速度和本机速度(短时间内积分加速度得到)。推理链是:

1. **膨胀率与目标大小无关。** 框的尺寸 `size ≈ L_eq / R`,`L_eq` 是未知的等效尺寸,焦距这个常数也在里面。取对数再求导,`L_eq` 被消掉:`η = d ln(size)/dt = −Ṙ/R`。对常速接近,`η = 1/t_go`。
2. **本机闭合速度只含本机运动。** `Vc_own = v_own · ê_R` 是 IMU 积分速度在视线上的投影。它不含目标自身的速度,也不含任何视觉尺度。
3. **两者相除得到距离。** `R_sf = Vc_own / η = Vc_own · t_go`,里面没有目标尺寸。
4. **观测器的已知输入需要 1/R。** 视线通道的动力学是 `λ̈ = −(1/R)·a_M⊥ + d`,其中 `a_M⊥` 是本机加速度在视线法向的投影,`d = a_T⊥/R + 2ηλ̇` 是集总扰动。代码把 `b0 = 1/R_sf` 作为已知输入的尺度。
5. **比例导引项直接写在 `Vc_own` 上。** 经典的比例导引是 `a = N·Vc·λ̇`,这里用 `Vc_own` 代替 `Vc`,不再经过 `η/b0`。

**`R_sf` 的误差**来自目标自身的径向运动:`R_sf` 与真实距离之比是 `Vc_own / Vc_true`,目标没有径向运动时它等于 1。这个比值偏离 1 的部分,再乘上膨胀率本身的误差。`src/leso_guidance.h` 文件头注释记着 2026-12-18 的仿真记录:轨道场景里气球沿视线远离,45 m 内 `R_sf` 偏高 8–40%;悬停交接里偏低 20–35%;两者 p10–p90 约 ±25%。

### 2.2 视线角

**在世界系里量视线角。** 世界系是 ENU,z 轴向上。视线单位向量 `q` 给出方位角 `λ_az = atan2(q_y, q_x)` 和高低角 `λ_el = +asin(q_z)`,仰角向上为正。与视线正交的两个单位向量各对应一个通道:

```
ê_R  = [ cos(el)·cos(az),   cos(el)·sin(az),   sin(el)  ]
ê_az = [ −sin(az),          cos(az),           0        ]      水平,在视线的逆时针一侧
ê_el = [ −sin(el)·cos(az),  −sin(el)·sin(az),  cos(el)  ]      z 分量为 +cos(el),向上为正
```

方位通道的指令沿 `ê_az`,高低通道的指令沿 `ê_el`,三个向量构成右手系。

**用曝光时刻的相机姿态把像素转到世界系。** 框中心减去主点,按针孔模型变成相机系里的一条射线;再用这一帧曝光时刻的相机姿态把射线转到世界系。相机姿态由云台姿态和机体姿态合成,按这一帧的时间戳去取。因为用的是曝光时刻的姿态,而不是收到这一帧时的姿态,机身的转动和云台的转动都不会变成视线角的虚假变化。姿态与像素之间的寄生回路从这里断开。

**观测器只吃实测的视线角。** 它不吃任何滤波后的方位:由宽度先验定尺度的滤波方位,离得近时会跟着先验偏移(2026-12-28 之前包里还有一个这样的估计器,已删除)。有尺度无关距离时,瞄准点可以下移到框中心下方 `leso.aim_drop_m` 米处:喂给观测器的是那一个点的方位。

**本机运动来自 IMU。** `a_world = R_b2n · (f_B − 零偏) − [0, 0, g]` 是本机在世界系里的加速度。把它投影到 `ê_az` 和 `ê_el` 上,就是两个通道的已知输入;把它积分,得到本机速度,用在 `Vc_own` 上。本机速度在任务起点清零。

### 2.3 膨胀率

η 是框尺寸对数的变化率。实现上不维护一个滤波器,而是对最近一段帧的 `ln(size)` 做局部的最小二乘抛物线拟合,取最新一帧处的斜率。这样做要处理四件事:

- **尺寸用什么。** 框宽和框高的几何平均,单位是像素。焦距不进入:它是常数,取对数再求导时就消掉了。
- **跟踪器的尺寸滤波要撤销。** 跟踪器对框尺寸做了一阶低通,发布的尺寸滞后于真实值,直接取斜率会低估膨胀率。估计器按 `leso.eta_size_tau` 把这一步反算回去。
- **尺寸跳台阶要认出来。** 跟踪器重初始化、换了框,或者框越过目标的一部分时,尺寸会突然跳一下。这不是膨胀率。每一帧先与上一次拟合的预测比对,偏差过大的帧不进拟合。连续几帧同向偏移、判成台阶之后,离得远就跳过一段沉降时间,离得近就把更早的帧平移到新的尺寸水平上。跟踪器自己报告的重初始化(帧上带 `Detection2D.id = "reanchored"`)在离得远、手头有拟合时直接进入同样的沉降跳过;离得近时照常过门控。
- **窗长随远近变。** 近处膨胀率大,尺寸变化快,窗要短;远处窗可以长一些。框不再增长时窗长保持不变,免得把飞过目标之前的增长也拟合进去。

拟合给出的是最新一帧时刻的 η。控制拍上把它外推到当前时刻,规律是 `dη/dt = η² + u·η`,这是常速接近时的精确式;`u` 是本机沿视线的加速度除以 `Vc_own`。

旧的尺寸 Kalman 滤波(假设 15% 的尺寸噪声,输出夹在 0.25 以上;2026-11-30 起只作兼容选项)已于 2026-12-28 删除,见实现文档 P15。

### 2.4 尺度无关距离

`R_sf = Vc_own / η`。原始的商噪声很大:η 是拟合端点的斜率,头几次拟合能差 2–4 倍。所以不直接用它,而是做成对离群值不敏感的形式:

```
X(t)   = 本机沿视线靠近的位移,观测器开始运行以来的积分
量测拍:  把 R_raw + X(t) 存进一个环
R_sf   = max( 中位数 − X(t), 0 )
```

目标没有径向运动时 `R + X` 是常数,所以在窗内取中位数既能剔掉离群值,又不给接近带来滞后。只在拟合新鲜、η 为正、本机闭合速度不低于 6 m/s、并且不在发射隔离期里时才记新的量测。拟合过期之后没有新的样本,但 `X(t)` 继续增长,`R_sf` 就按本机闭合速度继续推算。

**用在哪里。**

| 使用者 | 怎么用 |
|---|---|
| 观测器的已知输入 | `b0 = clamp(1/R_sf, 0.005, 2)`;没有距离时 `b0 = 0`,这时本机的横向加速度进了 `d̂`;`d̂` 不进指令 |
| 交给控制器的相对矢量 | `r_ctrl`:尺度无关距离为正时是 `R_sf · ê_R(λ_az, λ_el)`,方向取观测器的状态;没有距离或距离恰为 0 时取 `leso::kRangeUnknown = 1e4` 沿视线,并把 `range_valid` 置假(节点自己的捕获等规则仍读原值 `r_guid`,见实现文档 P15) |
| 瞄准下移 | 把 `aim_drop_m` 折算成高低角的降低量(§2.2) |
| 尺度无关终端减速的距离门 | `leso.sft_range_on`(剖面 35 m);剖面里终端减速本身是关的(`leso.sft_enable: false`),这个门不起作用 |

**它不是什么。** `R_sf` 不是任何估计器的状态,也不含目标宽度。它是“本机闭合速度 × 到达时间”。目标沿视线运动时它有偏,偏多少见 §2.1。

### 2.5 观测器

方位和高低各有一个三阶 LESO,状态是 `[λ, λ̇, d̂]`,`d̂` 是集总扰动。每个通道的动力学是 `λ̈ = −(1/R)·a_M⊥ + d`,`a_M⊥` 是本机加速度在该通道法向上的投影,IMU 直接量得到。

- **预测**在每个控制拍上做,以 `b0·a_M⊥` 为已知输入推进状态,`b0 = 1/R_sf`。预测只依赖 IMU,所以两帧之间状态是平滑的。
- **校正**每帧做一次,做在曝光时刻的状态上:三个按观测器带宽 `ω_o` 配置的增益乘上新息,之后再把中间经过的各拍重新推进一遍,回到当前时刻。在曝光时刻校正,框的传输延迟就不会变成相位滞后。
- **配套的防护。** 新息超过门限的帧不采纳,连续三帧被拒就在测量值处软复位;每帧状态的跳变有上限;新息的噪声水平变大时增益自动调小;量测角先经过一个 5 点的 Hampel 滤波;视觉断流超过 1 s 之后 `d̂` 慢慢衰减。
- **发射隔离期。** 任务起点之后的 `leso.quarantine_s` 里,两个角度通道不更新,只记录视线角。发射段的翻滚和检测离群角进不了观测器。膨胀率估计器不受影响。
- **`d̂` 不进指令。** 它的作用是让 `λ̇` 的估计不带偏。`d̂` 前馈默认关闭。

### 2.6 通道指令律

两个通道用同一条律:

```
a_sm = k_nl · tanh(λ̇_f / δ)
a    = clamp( (N_eff · max(Vc_own, 6) · λ̇_f + a_sm) · scale, ±a_lat_max )
```

`scale` 对方位通道是 `cos(el)`,对高低通道是 1。

- **比例导引项写在本机闭合速度上。** `Vc_own` 有一个 6 m/s 的下限。导航比 `N_eff` 随视线角速度调度:角速度小时取 `N`,大时降到 `N_low`(剖面是 5 降到 4)。慢视线用大的 `N` 保证前置,快视线用小的 `N` 保稳定。`λ̇_f` 是观测器的 `λ̇` 再经过一个 EMA 和死区之后的值。
- **平滑滑模项** `a_sm` 压住残余的视线角速度,末段它的作用最明显。
- **方位通道乘仰角因子。** 方位通道的指令是水平的法向指令。视线仰角越大,同样的本机横向加速度对应的视线角速度越大,所以要乘 `cos(el)`。这个因子在钳位之内:上限是 `a_lat_max` 本身,与仰角无关。高低通道的指令是沿 `ê_el` 的法向指令,不乘因子。
- **权限随远近和视觉新鲜度变化。** 远处 η 小,权限从 0.15 随 η 升到 1;视觉断流之后衰减;η 很大、已经很近时,方位通道的权限再降到一个下限。从静止起飞时,剖面把方位通道权限斜坡的起点和这个近距衰减的下限都设成 1,于是方位通道的权限斜坡和近距衰减都不起作用;高低通道不吃这两个下限,仍然走它自己的权限斜坡。
- **剖面里关着的可选项。** `d̂` 前馈、尺度无关 APN 偏置和尺度无关终端减速(SFT)都保留在代码里,剖面里都是关的。

### 2.7 控制器怎么用它

观测器的输出通过 `LesoInput` 进入控制器。其中最要紧的是一个标志:`range_valid`,它说明手头有没有尺度无关距离。

- **距离未知时,所有距离门都不动作。** 控制器由这个标志导出 `range_known` 和 `r_gate`。距离未知时 `r_gate` 是无穷大,每个按距离开关的律都当作目标还在很远。节点这时交进来的相对矢量幅值是 1e4,各个律读的是标志,不是幅值。
- **横向**指令就是方位通道的指令,再乘按坡度和按低头俯仰的两个衰减。观测器接管之后不再叠加方位角率律和它的几何 APN:几何 APN 重建的目标横向加速度,观测器的 `d̂` 也重建了,两者同时运行会重复计入。
- **轴向**是控制器的速度律,依次是转弯半径限速、图像限速、终端速度地板和垂直到达轴向限速。距离未知时只剩隔离期的速度封顶 `controller.quarantine_speed_ceiling`。
- **垂直**律就是高低通道。一条沿 `ê_el` 的法向指令分解成垂直部分 `a_el·cos(el)` 和沿视线部分 `−a_el·sin(el)`:目标在上方时,向上的法向指令同时是一份沿视线的刹车。目标在上方、视线又很陡时,高低通道不许指令下降。
- **轴向推力沿视线**(`controller.axial_along_los`)。目标在上方时,正的轴向指令 `a_fwd` 不再是水平推力,而是沿三维视线:`a_fwd·cos(el)` 留在视线方位上,`a_fwd·sin(el)` 并入垂直指令。这样朝上方的目标加速时,爬升率随水平速度同步建立(`v_z = v_h·tan(el)`),弹道是从发射点向上的直线,由下方接近目标;高低通道也就不必再去纠正一份水平推力造成的下沉。刹车、目标在下方或与载具平齐、视线仰角非有限值时,仍是原来的水平指令。推力轴(机体 +Z)与视线的夹角由重力决定:`atan(g·cos(el) / (a_fwd + g·sin(el)))`,沿视线的加速度越大越接近。
- **推力轴阻力前馈**(`controller.axis_drag_coeff`)。沿机体上轴的气动阻力按载具在该轴上的速度分量平方增长(仿真器里是桨盘),加速度计量到的比力已经扣掉它,所以各条律要来的加速度并没有全部落到载具上:轴向律的推力与阻力在低于需求的速度上平衡,而被控对象的推力大部分没用上。推力指令的幅值因此加上 `系数·v_up·|v_up|`(`v_up` 是自身速度在**实测**机体上轴上的分量),姿态参考和各通道存下来的指令不变。系数是被控对象自己的,都出自仿真器的同一个阻力模型:(机体顶面积 + 桨数 × 盘面积 × 桨盘阻力系数)× (1.3/4)/2 × 空气密度 / 质量。仿真器 0.0396(m/s²)/(m/s)²(桨盘阻力系数 4,即盘面积按四倍计),由任务脚本写入;真机 0.028,是末段(满油门、沿轴 20–30 m/s)的估计值,取在转子模型给出的范围(0.03–0.05)的低端,与载具自己那次轴向飞行的实测值一致。同一模型只算真实盘面积给出它的下界 0.0193(海平面空气密度 1.225、质量 1.067 kg):旋转的桨在轴向飞行中损失的推力比同尺寸实心盘的阻力大(12-23 那架次在 8 m/s 处实测是下界的 1.6–2.3 倍)。取低端是有意的:系数高于真损失会过推力,低于真损失只是让速度律的反馈多补一些(见研发计划 P14)。机体另外两轴的阻力(仿真器里是上轴的十分之一)留给反馈环。它只保证指令的加速度在被控对象满推力之内被交付;闭合速度高到阻力占掉大半推力时,剩余推力不够同时满足轴向推力和垂直指令,垂直一侧会亏(见研发计划 P13)。
- **观测器接管之前**(第一帧之前,以及剖面里每种任务都有的发射隔离期),横向走方位角率律,方位用实测视线角;垂直走级联高度跟踪。这条律只在观测器还没有输出时运行(距离在观测器的 `step` 里形成,观测器一有输出它就停),所以手头没有尺度无关距离,它的导航比不随距离调度:空中任务取代码常量 2.0(`kQuarantineN`),速度取 `min(controller.v_des, controller.v_pn_ref)`;从静止起飞的任务(`controller.ground_launch_pn`:地面发射,或 `controller.standing_start` 的悬停交接)取观测器的导航比 `leso.N` 和本机沿视线的水平速度(下限 `v_pn_ref`,上限 `v_des`),接管时增益不跳变。地面发射另受 `launch.lateral_rate_max`、`launch.los_rate_tau`、`launch.yaw_rate_max` 三个指向设置的约束。可选的几何 APN 前置(`controller.K_apn`)只在 `controller.K_apn_max_range` 为 0 时起作用:距离门非零时,这条没有距离的律永远打不开它。`controller.axial_along_los` 打开时,隔离期里两条爬升上限(`launch.climb_margin`、`controller.standing_start_climb_margin`)把爬升率定在碰撞航线自身的值,不再乘余量:余量是给水平推力超前爬升用的,接管时载具已在直线上。
- **航向**是比例律,可以再加上观测器 `λ̇_az` 的前馈。
- **让目标留在画面里。** 航向律让机头跟着视线转。单轴云台只能补偿俯仰,补偿不了滚转,所以横向权限随坡度衰减。抬头刹车受云台窗口下限(`gimbal.gimbal_window_min_deg`)的约束,使目标留在画面下沿以上;目标贴到画面上沿或下沿时,尾段用油门把高度拉回来。
- **相机的俯仰**(2026-12-29 追加;2026-12-30 起主剖面里开着)。MISSION 里相机绕俯仰关节的转动由本节点出指令、apm_bridge 执行(`gimbal.command_enable`;主剖面里是 true,声明默认仍是 false——关着时是桥自己的 LOS 律;`gimbal.command_require_observer` 是 false:第一帧框起就是节点的律,等观测器接管再发没有收益,见实现文档的第 10 波):目标取视线在关节平面上的投影——俯仰单轴能到达的、离视线最近的点,也是图像行居留的位置——而不是相机的世界仰角(规范 §4.1 的形式);比例项另有一个界(`gimbal.error_rate_max`):它要求的相机转速就是目标在画面里的移动速率,跟踪器要跟得上。律、执行器与证据见 [gimbal_command_implementation.md](gimbal_command_implementation.md)。

推力矢量、倾角帽、油门和角速率是观测器接管前后共用的尾段。各项律的公式、条件和剖面值见实现文档 §0.4.6。

## 3. 实现方案

### 3.1 总体结构与数据流

```
三个入口:

  bbox_callback,每一帧
    /fpv/target_bbox + /fpv/gimbal 在这一帧时间戳上的相机位姿(机体姿态在视线角里抵消)
      → 实测视线角(λ_az, λ_el):像素 + 时间戳对齐的相机位姿(pixelToLosNav,src/guidance_limits.h);有距离时再向下移瞄准点
      → LesoStack::visionUpdate:视线角交给两个观测器通道,框宽和框高的原始值交给膨胀率估计器
      (开了雷达时,锁定之前的框先过雷达方位门控,见 §3.7)

  imu_callback,每个 IMU 消息
    → R_b2n、a_world = R_b2n·(f_B − 零偏) − g,并把 a_world 积分成本机速度

控制定时器 control_timer_callback,每个控制拍(control.rate,剖面 100 Hz)
  ① 导引状态块:上一拍的观测器方位 × R_sf → r_guid(没有距离时沿视线取 1e4;节点自己的规则读它)
  ①′ 捕获判定与末段丢框的处理:读上一拍的输出;捕获或者末段丢了框时直接出指令并返回
  ② 观测器初始化之后:LesoStack::step(t, dt, a_world, v_des, Vc_own) → LesoOutput
  ③ 每一拍都填 LesoInput(观测器的指令等字段只在观测器有效时填)+ r_ctrl(距离为正时等于 r_guid,否则沿视线的 1e4 且 range_valid 为假)→ compute_control → 推力和三轴角速率
  ④ 调试数组、日志
```

三个入口各管一段。`bbox_callback` 在每一帧上算实测视线角并调用 `LesoStack::visionUpdate`。`imu_callback` 给出 `R_b2n` 和 `a_world`,并把 `a_world` 积分成本机速度。`control_timer_callback` 以控制环的速率调用 `LesoStack::step`,再填 `LesoInput` 并调用控制器;`step` 要等观测器初始化之后才调用,所以发射隔离期里它不跑。观测器的预测在控制定时器里,不在 IMU 回调里。

### 3.2 一次交战的时间线

| 阶段 | 进入与退出的判据 | 这段时间里导引在做什么 |
|---|---|---|
| 助推 | 触发时载具在地面(`launch.enable`)。机体轴加速度超过 `launch.release_accel`(2.0 m/s²)并保持 `release_debounce`(0.02 s)即脱扣;兜底是 `exit_speed` 和 `max_duration`(2.0 s) | 保持发射姿态,推力 `launch.thrust_g`(4.0 g),不跟导引 |
| 发射隔离期 | 从任务起点算起 `leso.quarantine_s`(2.5 s),助推段也在这段时间之内 | 观测器的两个角度通道不更新(`LesoOutput.valid` 为假)。横向走方位角率律(§2.7):空中任务导航比 2.0,从静止起步的任务用 `leso.N` 和本机闭合速度,地面发射另受 `launch.lateral_rate_max`、`launch.los_rate_tau`、`launch.yaw_rate_max` 约束;方位取实测视线并按实测角率外推到当前。垂直通道仍然飞级联高度跟踪,爬升率受 `launch.climb_margin` 约束,垂直加速度受 `launch.climb_accel` 约束。轴向封顶在 `controller.quarantine_speed_ceiling`(20 m/s)与 `v_des` 中较小的那个。膨胀率估计器照常吃每一帧。距离不量测 |
| 观测器接管 | 隔离期之后第一帧被两个通道接受 | 横向指令就是方位通道的指令,垂直律就是高低通道。接管后的第一个控制拍起量测距离,距离门从这时开始起作用 |
| 捕获与末段 | 距离小于 `controller.capture_range`(0.5 m),或者越过了目标,或者距离又持续变远(三个条件见实现文档 §0.4.7) | 锁定捕获,载具刹车到悬停。末段丢了框时先保持最后的指令,再把推力轴转回竖直 |

悬停交接的静止起步(`controller.standing_start`)没有助推。控制器从第一拍就归导引,隔离期里走同一套从静止起步的横向律,但不带地面发射隔离期的那五个设置:三个指向设置不生效,爬升界换成它自己的 `controller.standing_start_climb_margin`,`launch.climb_accel` 也不生效(它只跟着地面发射的爬升界)。

### 3.3 模块划分

| 模块 | 职责 | 位置 |
|---|---|---|
| `EtaSlopeEstimator` | 膨胀率:斜率拟合、门控、重锚定、外推到当前时刻 | `src/leso_guidance.h` |
| `MultiRateLESO3`(方位、高低各一个) | 视线角观测器:预测、在量测时刻校正、回放 | `src/leso_guidance.h` |
| `LesoStack` | 把上面两者与距离平滑、权限和指令律合在一起,对外是 `visionUpdate` 和 `step` 两个入口 | `src/leso_guidance.h` |
| `LesoInput` 和 `compute_control` | 控制器:观测器接管前的方位角率律、观测器的通道指令、轴向速度律、垂直律,以及共用的尾段 | `src/advanced_hybrid_controller.h` |
| 纯函数律 | 像素到视线 `pixelToLosNav`、终端速度地板、垂直到达轴向限速、穿越检测、重开判定等 | `src/guidance_limits.h` |
| 节点 `interceptor_node` | 量测链、`step` 的调用、导引状态块、捕获与终端、雷达中段(可选)、调试数组、日志 | `src/interceptor_node.{h,cpp}` |
| 启动文件与参数剖面 | `launch/launch_interceptor.py` 以 `config/interceptor_params.yaml` 启动节点(yaml 键 `interceptor_node:`) | `launch/launch_interceptor.py`、`config/interceptor_params.yaml` |
| 仿真任务脚本 | 只写仿真自己的参数 | betaflight 仓库的 `src/test/sitl/airsim_intercept_mission.py` |

### 3.4 关键设计决策

每一行的来由和被放弃方案的问题,记在最后一列指向的位置。

| 问题 | 采用的方案 | 放弃的方案 | 记录 |
|---|---|---|---|
| 视线角的坐标系 | ENU 世界系,`λ_el = +asin(q_z)` | NED 虚拟稳定系(把高低通道镜像了) | 实现文档 §4.2;附录 A.1 §3 |
| 像素到视线角 | 时间戳对齐的相机位姿(云台加机体)去旋转 | 500 Hz 的 IMU 环形缓冲 | 实现文档 §2 的表;附录 A.1 §4 |
| 观测器的校正 | 极点匹配的单次校正,做在量测时刻,再回放到当前 | 批式增益(过热,帧间隔大时发散);ZOH 保持新息(有阶梯偏置);一阶回推 | 实现文档 §4.1、§4.7、P6 |
| 膨胀率 | 框尺寸对数的斜率拟合,撤销跟踪器的尺寸滤波 | α-β 滤波;对数域 Kalman 滤波(假设 15% 尺寸噪声,输出夹在 0.25 以上) | 实现文档 §4.4、P7 续 28 |
| 观测器的输入尺度和距离 | `b0 = 1/R_sf`,`R_sf = Vc_own/η` | `b0 = s/L_nom`(需要宽度先验,先验错了增益跟着错) | 实现文档 §4.3、P7 续 27、P8 |
| 法向指令 | `a = N_eff·Vc_own·λ̇`,按 `a_lat_max` 钳位 | `a = N·η·λ̇/b0`(η 出尖峰时增益失控) | 实现文档 P4 终局 #3 |
| 钳位与仰角因子的先后 | `cos(el)` 在钳位之内 | 钳位在因子之前(仰角 60° 时上限只剩一半) | 实现文档 P9 |
| 观测器的量测 | 实测视线角 | IMM-UKF 滤波后的方位(`leso.use_estimator_los`,连同估计器已删除) | 实现文档 P8、P15 |
| 距离门 | 读“观测器方位 × `R_sf`”的相对矢量,距离未知时不动作 | IMM-UKF 的 `r_est`;像素门限(均已删除) | 实现文档 §4.6、P8、P15 |
| 垂直律 | 高低通道 PN,加沿视线分量和陡仰角爬升下限 | 级联高度跟踪加一个小的附加项;骑视线垂直律 | 实现文档 §4.5、P5、P6、P10 |
| 轴向 | 控制器的速度律,键于 `R_sf` | 切向追击通道;尺度无关终端减速接管轴向(保留为可选项) | 实现文档 §4.5、P4 终局 #3、P10 |
| 观测性抖振 | 不运行(2026-12-28 从代码删除) | 保留 | 实现文档 §4.5、P8、P15 |
| 发射段 | 发射隔离期:角度通道不更新,膨胀率估计器照常吃帧 | 没有隔离期(发射翻滚段的检测离群角不到 1 s 就把视线角速度的估计打满) | 实现文档 P4 续(2026-11-19)第 2 条、§0.4.4;附录 A.2 V2.2 |
| 控制分配 | 复用控制器的尾段 | 矢量分配 | 实现文档 §4.5;附录 A.1 §7.4 |

### 3.5 参数概览

下面是理解方案时用得上的参数。标“(默认)”的值 yaml 没有设,运行时取节点的声明默认值。全部参数(含用途和声明默认值)在实现文档 §0.5。

| 组 | 参数 | 剖面值 | 作用 |
|---|---|---|---|
| 观测器 | `leso.wo` | 8.0 | 观测器带宽 ω_o (rad/s) |
|  | `leso.d_max` | 15.0(默认) | d̂ 的钳位 (rad/s²) |
|  | `leso.innov_gate` | 0.35(默认) | 新息门的上限 (rad) |
| 通道指令律 | `leso.N` | 5.0 | 导航比 N |
|  | `leso.N_low` | 4.0 | \|λ̇\| 大时 N 降到的值 |
|  | `leso.a_lat_max` | 18.0 | 通道指令钳位 (m/s²) |
|  | `leso.x2_ctrl_tau` | 0.08 | 控制侧 λ̇ 的 EMA (s) |
|  | `leso.x2_deadband` | 0.004 | 控制侧 λ̇ 的死区 (rad/s) |
|  | `leso.az_zenith_cos2` | false | 方位通道的因子:false = cos(el) |
| 权限 | `leso.att_eta_on` | 0.5 | 权限斜坡:η 的 EMA 到此值权限升到 1 (1/s) |
|  | `leso.att_eta_tau` | 0.5 | 权限斜坡所用 η EMA 的时间常数 (s) |
|  | `leso.atten_floor` | 0.4 | η 键近距衰减的权限下限 |
|  | `leso.ground_launch_att_floor_az` | 1.0 | 从静止起飞时方位权限斜坡的起点 |
|  | `leso.ground_launch_atten_floor_az` | 1.0 | 从静止起飞时近距衰减的下限 |
| 发射隔离期 | `leso.quarantine_s` | 2.5 | 发射隔离期 (s) |
| 观测器接管前的横向律 | `controller.v_pn_ref` | 12.0 | 方位角率律的参考速度 (m/s),不超过 `v_des` |
|  | `controller.ground_launch_pn` | true | 从静止起飞的任务在隔离期里用 `leso.N` 和本机闭合速度;false = 空中任务的律(导航比 2.0) |
|  | `controller.K_apn` | 0.6 | 方位角率律的几何 APN 前置增益 |
|  | `controller.K_apn_max_range` | 40.0 | APN 的距离门 (m);这条律只在手头没有距离时运行,所以只有取 0 时 APN 才起作用 |
| 膨胀率 | `leso.eta_window_min` | 0.3(默认) | 拟合最短窗 (s) |
|  | `leso.eta_window_max` | 1.5(默认) | 拟合最长窗 (s) |
|  | `leso.eta_carry_max` | 0.5(默认) | 拟合最多外推多久 (s) |
|  | `leso.eta_size_tau` | 0.10(默认) | 被撤销的跟踪器尺寸滤波的时间常数 (s) |
| 距离 | `leso.range_window_s` | 0.6 | 尺度无关距离的平滑窗 (s) |
| 垂直与航向 | `leso.vertical_pn` | true | true:垂直律 = 高低通道 PN |
|  | `leso.el_along_los` | true | true:高低通道指令带沿视线分量 |
|  | `controller.vertical_floor_el_deg` | 55.0 | 陡仰角爬升下限的仰角门限 (°) |
|  | `controller.max_yaw_rate` | 0.15 | 航向速率上限 (rad/s) |
|  | `leso.yaw_ff_gain` | 0.0 | 航向的 λ̇_az 前馈增益;0 = 关 |
| 速度律 | `controller.v_des` | 30.0 | 巡航闭合速度上限 (m/s),也是终端速度地板的上界 |
|  | `controller.quarantine_speed_ceiling` | 20.0 | 没有距离时的闭合速度封顶 (m/s) |
|  | `controller.turn_radius_cap_factor` | 1.0 | 转弯半径限速的系数 |
|  | `controller.visual_speed_slope` | 1.4554137179594566 | 图像限速的斜率 ((m/s)/m) |
|  | `controller.visual_speed_floor` | 11.0 | 图像限速的地板 (m/s) |
|  | `controller.terminal_speed_floor` | 30.0 | 终端速度地板 (m/s) |
|  | `controller.terminal_speed_range` | 44.0 | 终端速度地板生效的距离 (m) |
|  | `controller.arrival_axial_margin` | 0.0 | 垂直到达轴向限速的裕度;剖面里关着:它限的是载具自身速度、没有目标速度项,目标沿视线退行时会把载具拖到与目标同速;0 = 关 |
|  | `controller.K_fwd` | 2.5 | 轴向增益 (1/s) |
|  | `controller.axial_along_los` | true | true:正的轴向指令沿三维视线作用(见 §2.7) |
|  | `controller.axial_speed_floor_frac` | 0.9 | 轴向律速度下限的单一取值;0 = 仍用按场景选取的三个值。阻力前馈打开时取 0.9:下限越低推进越猛,闭合速度高时推进要的推力会挤占垂直通道 |
|  | `controller.axis_drag_coeff` | 0.028 | (m/s²)/(m/s)²,机身上轴气动阻力系数,推力指令按 系数·v_up² 前馈;真机是末段的估计值(转子模型范围的低端;同一模型只算盘面积的下界是 0.0193),仿真器 0.0396 由任务脚本写入;0 = 不补偿 |
| 瞄准 | `leso.aim_drop_m` | 0.1 | 瞄准点在框中心下方多少米 |
| 剖面里关着的可选项 | `leso.d_ff_gain` | 0.0 | d̂ 前馈;0 = 关 |
|  | `leso.apn_kr` | 0.0 | 尺度无关 APN 偏置;0 = 关 |
|  | `leso.sft_enable` | false | 尺度无关终端减速(SFT) |

### 3.6 验证方案

**单元测试。** 与导引有关的主要几个:

- `guidance_chain_test`(`test/guidance_chain_golden.h`):观测器栈与控制器的逐位对照,在一个小型确定性被控对象上闭环运行,经测试里复述的节点 leso 接线(`bbox_callback` 的 leso 路径与控制节拍,到调用控制器为止;不复述终端丢框的 COAST/LEVELHOLD、冻结指令、越过与重开两个捕获触发、刹车保持、`ctrl_coeff_` 和任务状态机,测试文件头有清单)。对五个交战过程(发射架起飞、悬停交接的静止起步、空中起飞、可选项全开、丢框与跟踪器重初始化)与 2026-12-29 从提交 `2f012bd`(最后一个带第二后端的源码)重录的表(首录 2026-12-28)逐位相同。`kQuarantineN` 改 1e-12、远场权限斜坡改 1e-10、隔离限速或高低通道的竖直分量改 1e-7(相对)、`range_known` 恒真都会使它失败。
- `controller_scale_free_test`:距离未知和已知两种情况下速度律的行为(框的像素宽度已不是这条律的输入);空中任务的方位角率律;陡仰角爬升下限;有效距离恰为 0 的一种情形(控制器会因此抛异常,所以节点不把它交给控制器)。
- `leso_eta_slope_test`、`leso_eta_gate_test`:膨胀率估计器与一份 Python 参考实现逐帧一致;合成接近上的行为;门控对尺寸台阶、丢帧和飞过目标各自该做什么。
- `leso_guidance_test`:ENU 基底的符号、去旋转的不变性、本机加速度的符号、观测器的跟踪。
- `controller_rail_exit_test`:观测器栈的逐位对照表(哈希 `0x48e477f1c1cdb4f3`),以及从静止起步的方位角率律在隔离期里的行为。
- `controller_launch_quarantine_test` 和各条纯函数律的测试。

**静态不变量。** `leso_params_consistency_test.py` 直接对源码文本断言“栈里没有宽度”:`leso_guidance.h` 里不再有 `L_nom` 这类标识符;`LesoStack::step` 的参数里没有宽度;导引读的相对状态只来自导引状态块那一个地方;观测器喂的是实测视线;观测器闭合速度的投影基准不会跨任务残留;任务脚本写入的键集合;ROS harness 读的剖面键就是三份剖面用的那个;尺度无关距离被钳到 0 时它仍是节点自己的捕获条件、到不了控制器。

**变异检验。** 在源码的私有副本上做变异,确认每一个都被某条测试杀死。P8、P9、P10 三轮共 44 + 62 + 69 个变异体,全部杀死;P15 的金表变异 6 个里 5 个被杀死,唯一存活的是等价的乘法交换 `att_lat * att_bank`(2026-12-29,记录在验收证据目录)。

**飞行验证。** 在 AirSim 仿真里用 `airsim_scenario_batch.py` 批量飞行:

- 交错 A/B:两臂在同一台仿真器、同一批里交替飞行,只在批内比较。
- 六场景验收:验收、卡扣、快速无锁、用户、悬停、手持六个场景各飞 3 架,统计命中、返航和撞前脱靶。
- 撞前脱靶取自仿真器的真值。

去宽度(P8)完成时,六场景验收 18/18 命中、18/18 返航;交错 A/B 的 24 对里新旧两臂全部命中。宽度先验差 2.5 倍上下时,旧节点的撞前脱靶从 0.17 m 变到 0.32–1.05 m,先验错的时候它在用户场景 4 架里脱靶 3 架;新节点带着同样的错先验全部命中。之后方位钳位的顺序、陡仰角爬升下限和轴向限速三处改动(P9–P10 的源码)的六场景批(不返航)是 16/18:五个场景全部命中,用户场景 1/3。单后端化(P15,2026-12-28/29)之后的数字见实现文档 P15。各批的数字和分析在实现文档 P8–P15。

### 3.7 适用范围与已知限制

- **`R_sf` 只在本机闭合速度足够时才量测。** 低于 6 m/s 时不记样本,距离按最后一次的中位数和本机位移推算。目标沿视线运动时 `R_sf` 有偏(§2.1)。
- **隔离期里没有距离。** 这段时间里所有距离门都不动作,轴向只靠隔离封顶限速。
- **依赖 IMU 积分的速度。** 本机速度在任务起点清零,偏置误差随时间增长。真机的 `imu_bias` 要用标定值。
- **依赖框尺寸的稳定。** `leso.eta_size_tau` 要与跟踪器实际的尺寸滤波一致;撤销公式按 30 Hz 的帧周期计算。跟踪器换了实现时要重新核对这个值。
- **目标在正上方时方位通道退化。** 仰角接近 90° 时 `cos(el)` 趋于 0,方位指令被压到 0,这时靠高低通道和它的沿视线分量。
- **剖面里关着的项。** 尺度无关终端减速、APN 偏置、`d̂` 前馈、偏航前馈都是关的。`leso.sft_range_on` 取 0 时终端减速永不触发:代码要求距离门大于 0。
- **另外两份参数剖面不是现行的。** `config/harness_params.yaml` 是 2026-12-07 冻结的副本,没有之后新增的 `leso.*` 键(2026-12-28 只删掉了已删除的键,其余原样);`config/bench_rig_params.yaml` 停在 2026-12-07 之前,没有整个 `leso.*` 块。用它们启动节点,代码是同一份,飞的是旧的调参值。
- **雷达中段只保留了不需要估计器的部分,没有飞过。** 剖面里 `radar.enable` 是 false。开了雷达,节点用它的中段视线角和角率(由量测的相对速度算出)、锁定前对每个框的方位门控、`handover_frames` 帧且跨 `lock_min_duration` 的交接、本机速度的慢速修正和再拦截;导引的距离从不是雷达的。2026-12-28 之前的雷达融合读估计器的宽度做交接,已随估计器一起删除;留下来的这套只在 ROS harness 上跑过。
- **Python 原型不是 C++ 栈的镜像。** `prototype/leso_core.py` 还按 `b0 = s/L_nom` 给观测器的已知输入定尺度,η 用旧的尺寸 Kalman 滤波,轴向链是它自己的;它的横向通道律里 PN 项、d̂ 前馈和平滑项与现行形式相同;不同的是方位因子(钳位之后的 `cos²(el)`)、APN 偏置的门和权限(高低通道共用方位通道的权限)。文件头已注明它是 2026-11 的设计记录,不是 C++ 栈的镜像。

## 附录 A. 历史方案原文

A.1 是 2026-11 的原方案(v1),A.2 是 2026-11-19 的 v2 修订。两份的正文逐字保留,只把标题层级下调了三级,以便并入本文。它们记录的是当时的设计,其中一部分已经被取代。现行实现以 §2、§3 和实现文档 §0 为准。

### A.0 对照表

| 原文位置 | 原文的说法 | 现行实现 |
|---|---|---|
| v1 §1.3 | RK3576 单核上 500 Hz,与 IMU 同步 | 观测器的预测和导引在节点的控制定时器里运行(`control.rate`,剖面 100 Hz)。没有 RK3576 移植。见 §3.1 |
| v1 §3 | NED 虚拟稳定系,航向由陀螺积分 | ENU 世界系。像素射线用时间戳对齐的相机位姿去旋转。见 §2.2 |
| v1 §4 | 500 Hz 的 100 帧 IMU 环形缓冲做延迟对齐 | `camera_pose_history.h` 做位姿对齐。观测器自带 64 拍的状态历史,在量测时刻校正之后回放到当前。见 §2.2、§2.5 |
| v1 §5.1 | 尺度 s = √(w·h/(fx·fy)),单位弧度 | 尺寸用像素值 √(w·h),焦距不进入。见 §2.3 |
| v1 §5.2 | α-β 滤波,η 夹在 [0.25, 10] | 框尺寸的斜率拟合,并撤销跟踪器的尺寸滤波;η 夹在 [0, 20]。[0.25, 10] 只属于旧的 Kalman 滤波。见 §2.3 |
| v1 §6.1 | b₀ = s/L_nom,L_nom 是预设的标称尺寸 | b₀ = clamp(1/R_sf, 0.005, 2),没有距离时为 0。见 §2.4 |
| v1 §6.2 | 批式增益校正(β₁Δt、β₂Δt、β₃Δt) | 极点匹配的单次校正,在量测时刻做,带新息门、噪声调速器和每帧跳变帽。见 §2.5 |
| v1 §7.1 | 偏航律带微分项和 cosθ·secφ 换算 | 航向是 `K_yaw` 的比例项,加一个增益可调的 `λ̇_az` 前馈,剖面里增益为 0。见 §2.7 |
| v1 §7.2 | a = (N·η·λ̇ + d̂ + k_nl·tanh)/b₀ | a = N_eff·Vc_own·λ̇,按 `a_lat_max` 钳位;d̂ 前馈默认关闭。见 §2.6 |
| v1 §7.3 | 切向追击通道和垂直视场保护 | 没有这个通道。轴向是控制器共用的速度律;视场保护在尾段(云台窗口,实现文档 §0.4.6)。见 §2.7 |
| v1 §7.4 | 矢量分配,T = m‖f‖ | 弃用,复用控制器的尾段。见 §2.7 |
| v1 §8 | RK3576 的资源分配和带 `L_nom` 成员的 C++ 参考实现 | 实现在 `src/leso_guidance.h`,没有宽度成员。见实现文档 §0.7 |
| v1 §9 | 调参:把 ω_o 升到 25 rad/s,或者调小 L_nom | 节点只接受 ω_o ∈ [4, 22],剖面是 8。没有 L_nom,横向增益是 `leso.N`。见 §3.5、实现文档 §0.5 |
| v2 V2.1 | 坐标系与云台链 | 仍然成立。见 §2.2 |
| v2 V2.2 前两条 | 极点匹配单次校正与配套防护 | 仍然成立。2026-11-25 又把校正移到量测时刻并回放到当前。见 §2.5 |
| v2 V2.2 第三条 | 量测源双模式,`leso.use_estimator_los` | 已删除。观测器只吃实测视线角。见 §2.2 |
| v2 V2.3 | 对数域 Kalman 滤波;噪声 r 取两项之和 | 已取代:现行是框尺寸的斜率拟合(§2.3)。对数域 Kalman 滤波 2026-11-30 起只作旧配置,2026-12-28 删除(实现文档 P15);它代码里的 r 取三项的最大值,而不是相加 |
| v2 V2.4 第 1、3 条 | 复用尾段;偏航锁定 | 仍然成立。见 §2.7 |
| v2 V2.4 第 2、4、5 条 | b₀ = s/L_nom;b₀ 键的权限斜坡;cos² 守卫;增益按检测器等效宽度校准;`freeze_width` | 全部被取代:b₀ = 1/R_sf;权限斜坡按 η;`cos(el)` 在钳位之内;图像限速的斜率直接乘 `R_sf`;包里没有 `freeze_width` 和 `w_guess` 这两个参数(2026-12-28 删除)。见 §2.4、§2.6、§2.7 |
| v2 V2.5 | 2026-11-19 的验证数字和“根治路径” | 数字是当时的记录。之后走的路是斜率拟合、实测视线和尺度无关距离,见实现文档 P6–P10 |

### A.1 2026-11 原方案(v1)

#### 单目无 GNSS 高速无人机拦截导引控制研发方案
**—— 基于陀螺解耦视线滤波、三阶扩张状态观测器 (LESO) 与偏航锁定通道**

---

##### 1. 研发背景与设计目标

###### 1.1 硬件与传感器边界条件
本方案面向搭载 **RK3576** 异构计算平台的高速拦截无人机（重点针对大推重比四旋翼/倾转旋翼拦截机），系统处于严格的受限感知环境：
* **视觉传感器**：捷联式（固联机身）单目全局快门相机，输出帧率 $30\text{ Hz} \sim 60\text{ Hz}$，运行于 RK3576 NPU 的目标检测与跟踪算法输出目标边界框（Bounding Box）像素信息 $[u, v, w, h]^T$，存在 $30\text{ ms} \sim 50\text{ ms}$ 的图像采集与推理延迟，且边界框中心与尺寸存在像素级高频抖动。
* **惯性测量单元 (IMU)**：廉价消费级/工业级 MEMS IMU（陀螺仪输出角速度 $\boldsymbol{\omega}_B$，加速度计输出比力 $\mathbf{f}_B$），采样率 $500\text{ Hz} \sim 1000\text{ Hz}$。受零偏不稳定性限制，**严禁对加速度进行长时间二次积分获取绝对水平速度与位置**。
* **气压高度计**：仅提供低频垂直高度 $h_{baro}$ 与垂直升降率阻尼参考。
* **外部定位**：**无 GNSS、无光流、无外部动捕/UWB、无雷达/激光测距**。绝对距离 $R$ 与接近速度 $V_c$ 均不可直接测量。

###### 1.2 核心攻关痛点
1. **姿态-像素强耦合（寄生回路）**：单目相机与机体固联，当拦截机通过俯仰（Pitch）或横滚（Roll）产生机动加速度时，机身旋转会导致目标在图像平面内剧烈移动。传统像素差分比例导引（PNG）会将“自身姿态旋转”误判为“目标机动”，引发高频正反馈发散。
2. **深度不可观与微分噪声爆炸**：缺乏绝对距离 $R$ 和接近速度 $V_c$；若直接对含有抖动噪声的像素坐标求导计算视线角速度 $\dot{\lambda}$，噪声会被大幅放大，导致舵面/电机指令饱和。
3. **高机动目标相位滞后**：经典 PNG 仅对视线角速度做被动比例响应，面对大过载变向目标时存在固有滞后。
4. **单目相机视场角 (FOV) 丢失**：高速大过载机动时，目标极易飞出单目相机水平或垂直视场边界，导致拦截任务彻底失败。

###### 1.3 第一阶段研发性能指标
* **导引解算帧率**：在 RK3576 Cortex-A72 单核上达到 $500\text{ Hz}$（与 IMU 同步），单步计算耗时 $\le 0.05\text{ ms}$。
* **姿态去旋解耦精度**：机体以 $\pm 150^\circ/\text{s}$ 角速度做俯仰/横滚机动时，伪视线角速度抑制比 $\ge 20\text{ dB}$。
* **视场锁定能力**：在拦截全程中，目标水平视线偏角控制在相机中心 $\pm 10^\circ$ 以内。

---

##### 2. 系统总体架构与多速率数据流

系统在 RK3576 上采用**双线程异步耦合架构**：NPU 视觉线程以 $30\text{ Hz} \sim 60\text{ Hz}$ 异步运行，控制与观测主线程在 Cortex-A72 核心上以 $500\text{ Hz}$ 硬实时运行。

```
[单目相机 30~60Hz] ---> [RK3576 NPU 检测跟踪] ---> BBox [u, v, w, h, t_cam]
                                                          |
                                                          v
[廉价IMU 500Hz] ------> [姿态解算 & RingBuffer] ---> [时间戳对齐与陀螺去旋投影]
  (w_B, f_B)                     |                        |
      |                          |                        v
      |                          |            虚拟稳定系视线角 (lambda_az, lambda_el)
      |                          |            与归一化视觉尺度 s
      |                          v                        |
      |                 [视线法向比力投影 a_M]            +------------------+
      |                          |                        |                  |
      |                          v                        v                  v
      |                 [500Hz 多速率三阶 LESO 观测器] <--+       [视觉膨胀率滤波器]
      |                          |                                           |
      |             输出: 滤波视线角速度 d_lambda,                           |
      |                   目标机动总扰动 d_hat                  输出: 剩余时间倒数 eta_hat
      |                          |                                           |
      |                          +---------------------+---------------------+
      |                                                |
      v                                                v
[机体系角速度闭环] <---- [三通道解耦控制器: 偏航锁定(Yaw) + 法向LESO-APN + 切向追击]
```

---

##### 3. 坐标系定义与陀螺解耦虚拟稳定系投影

为了在不依赖磁力计和 GNSS 的前提下彻底剥离机身旋转对视觉像素的干扰，构建**虚拟惯性稳定系（Virtual Inertial / Level Frame, 简称 $V$ 系）**。

###### 3.1 四大核心坐标系定义
1. **像素坐标系 ($I$ 系)**：左上角为原点，水平向右为 $u$，垂直向下为 $v$，检测框中心为 $(u, v)$，宽高为 $(w, h)$。
2. **相机坐标系 ($C$ 系)**：光心为原点，光轴向前为 $Z_C$，水平向右为 $X_C$，垂直向下为 $Y_C$。
3. **机体坐标系 ($B$ 系，前右下 FRD)**：重心为原点，$X_B$ 沿机头向前，$Y_B$ 向右，$Z_B$ 向下。相机到机体的固定外参旋转矩阵为 $\mathbf{R}_C^B$（由结构安装角标定）。
4. **虚拟水平稳定系 ($V$ 系，局部北东地 NED)**：原点与机体光心瞬时重合，但**坐标轴姿态相对惯性空间保持水平稳定**：
   * $Z_V$ 轴严格沿着重力加速度方向指向地面（由 IMU 互补滤波/Mahony 滤波器通过重力矢量精确可观，滚转角 $\phi$ 与俯仰角 $\theta$ 无累积漂移）；
   * $X_V$ 轴为拦截模式激活瞬间机头水平朝向，后续仅由陀螺仪纯积分更新偏航角 $\psi_{gyro}$（无须磁力计绝对北向，拦截过程通常仅持续 $3\text{ s} \sim 10\text{ s}$，陀螺偏航漂移在 $0.1^\circ$ 量级，完全可忽略）。

###### 3.2 机体系视线向量解算
设相机内参矩阵为 $\mathbf{K} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$。去畸变后的归一化图像平面坐标 $(\bar{u}, \bar{v})$ 为：
$$\bar{u} = \frac{u - c_x}{f_x}, \quad \bar{v} = \frac{v - c_y}{f_y}$$

目标在相机系下的单位视线向量 $\mathbf{q}_C$ 为：
$$\mathbf{q}_C = \frac{1}{\sqrt{\bar{u}^2 + \bar{v}^2 + 1}} \begin{bmatrix} \bar{u} \\ \bar{v} \\ 1 \end{bmatrix}$$

转换至机体系下的单位视线向量 $\mathbf{q}_B$：
$$\mathbf{q}_B = \mathbf{R}_C^B \mathbf{q}_C = \begin{bmatrix} q_{Bx} & q_{By} & q_{Bz} \end{bmatrix}^T$$

###### 3.3 陀螺去旋投影（核心解耦步骤）
设当前时刻由 IMU 姿态四元数计算出的机体到虚拟稳定系的旋转矩阵为 $\mathbf{R}_B^V(\phi, \theta, \psi_{gyro})$：
$$\mathbf{q}_V = \mathbf{R}_B^V \mathbf{q}_B = \begin{bmatrix} q_{Vx} \\ q_{Vy} \\ q_{Vz} \end{bmatrix}$$

由此定义虚拟稳定系下**与机体姿态晃动完全解耦**的视线方位角 $\lambda_{az}$ 与视线高低角 $\lambda_{el}$：
$$\lambda_{az} = \text{atan2}(q_{Vy}, q_{Vx})$$
$$\lambda_{el} = -\text{asin}(q_{Vz})$$

> **物理意义验证**：当目标静止、无人机原地剧烈点头（俯仰角 $\theta$ 变化）时，$\mathbf{q}_B$ 随像素移动而改变，但 $\mathbf{R}_B^V$ 同步反向改变，二者相乘得到的 $\mathbf{q}_V$ 以及 $(\lambda_{az}, \lambda_{el})$ 保持恒定不变，从根源上切断了姿态-视觉寄生回路。

---

##### 4. 视觉延迟补偿机制（Ring Buffer 时间戳对齐）

RK3576 进行图像 ISP 处理与 NPU 目标检测通常消耗 $\Delta t_{delay} \approx 30\text{ ms} \sim 50\text{ ms}$。若拿当前时刻 $t_{now}$ 的 IMU 姿态 $\mathbf{R}_B^V(t_{now})$ 去左乘 $t_{cam} = t_{now} - \Delta t_{delay}$ 时刻曝光的图像视线向量 $\mathbf{q}_B(t_{cam})$，在高速旋转下会产生高达 $5^\circ \sim 8^\circ$ 的错位耦合误差。

###### 4.1 环形缓冲区 (Ring Buffer) 历史对齐
1. 在 $500\text{ Hz}$ 主线程中，开辟长度为 $N_{buf} = 100$（覆盖 $200\text{ ms}$ 历史）的环形队列，存储每个 IMU 周期的姿态矩阵、角速度与比力：
   $$\mathcal{B}_{imu}[k] = \{ t_k, \mathbf{R}_B^V(t_k), \boldsymbol{\omega}_B(t_k), \mathbf{f}_B(t_k) \}$$
2. 当视觉线程在 $t_{now}$ 输出一帧检测结果时，携带相机硬件曝光时间戳 $t_{cam}$。
3. 在 $\mathcal{B}_{imu}$ 中通过二分查找定位紧邻 $t_{cam}$ 的前后两帧 IMU 数据，对旋转矩阵进行球面线性插值（SLERP）得到精确的 $\mathbf{R}_B^V(t_{cam})$。
4. 使用对齐后的历史姿态计算 $t_{cam}$ 时刻的真实解耦视线角：
   $$\mathbf{q}_V(t_{cam}) = \mathbf{R}_B^V(t_{cam}) \mathbf{R}_C^B \mathbf{q}_C(t_{cam})$$

---

##### 5. 视觉膨胀率（$\tau$-导引）无测距剩余时间估计

在无雷达、无双目、未知目标真实物理尺寸 $L_{target}$ 的条件下，利用边界框视觉尺度的光学膨胀率估计剩余飞行时间倒数 $\eta = \frac{1}{t_{go}}$。

###### 5.1 抗旋转尺度特征构造
为降低目标自身姿态变化或长宽比变化带来的波动，定义无量纲视觉特征角尺度 $s$（单位：弧度）：
$$s = \sqrt{\frac{w \cdot h}{f_x \cdot f_y}}$$

根据小孔成像几何关系，当距离 $R$ 远大于目标尺寸时：
$$s(t) \approx \frac{L_{eq}}{R(t)}$$
其中 $L_{eq}$ 为目标等效特征尺寸（未知常数）。对时间求导并除以 $s(t)$，未知常数 $L_{eq}$ 被严格消去：
$$\eta(t) \triangleq \frac{\dot{s}(t)}{s(t)} = -\frac{\dot{R}(t)}{R(t)} = \frac{V_c(t)}{R(t)} = \frac{1}{t_{go}(t)}$$

###### 5.2 尺度膨胀率 $\alpha-\beta$ 滤波与安全钳位
由于检测框宽高 $(w, h)$ 存在像素级闪烁噪声，严禁直接差分计算 $\dot{s}$。设计对数尺度空间 $\xi = \ln(s)$ 的卡尔曼/$\alpha-\beta$ 滤波器（因为 $\dot{\xi} = \frac{\dot{s}}{s} = \eta$，将除法转化为线性导数估计）：
* 状态量：$\mathbf{z}_k = \begin{bmatrix} \hat{\xi}_k & \hat{\eta}_k \end{bmatrix}^T$
* 预测步（每帧视觉到达时，步长 $\Delta t_v = t_{cam,k} - t_{cam,k-1}$）：
  $$\hat{\xi}_{k|k-1} = \hat{\xi}_{k-1} + \hat{\eta}_{k-1} \Delta t_v$$
  $$\hat{\eta}_{k|k-1} = \hat{\eta}_{k-1}$$
* 更新步（设观测残差 $r_s = \ln(s_k) - \hat{\xi}_{k|k-1}$）：
  $$\hat{\xi}_k = \hat{\xi}_{k|k-1} + \alpha_s r_s$$
  $$\hat{\eta}_k = \hat{\eta}_{k|k-1} + \frac{\beta_s}{\Delta t_v} r_s$$
* **物理边界钳位（防止远距离噪声导致负值或末段除零爆炸）**：
  $$\hat{\eta}_{clamped} = \text{clip}(\hat{\eta}_k, \eta_{\min}, \eta_{\max})$$
  工程典型参数取 $\eta_{\min} = 0.25\text{ s}^{-1}$（对应最大 $t_{go} = 4.0\text{ s}$），$\eta_{\max} = 10.0\text{ s}^{-1}$（对应最小 $t_{go} = 0.1\text{ s}$）。

---

##### 6. 视线空间多速率三阶 LESO 观测器设计

为了在不依赖目标三维坐标的情况下同时完成**视线角速度去噪滤波**与**目标未知机动加速度实时估计**，在方位（Azimuth）和高低（Elevation）两个正交平面分别构建运行于 $500\text{ Hz}$ 的三阶线性扩张状态观测器（LESO）。

###### 6.1 视线空间动力学建模
在虚拟稳定系 $V$ 中，以高低通道 $\lambda_{el}$（简记为 $\lambda$）为例，球面视线角二阶动力学方程为：
$$\ddot{\lambda} = -2\frac{\dot{R}}{R}\dot{\lambda} - \frac{1}{R}a_{M\perp} + \frac{1}{R}a_{T\perp}$$
代入视觉膨胀率 $\eta = -\frac{\dot{R}}{R}$，并定义基于视觉尺度 $s$ 的动态控制增益系数 $b_0(s) = \frac{s}{\hat{L}_{nom}}$（其中 $\hat{L}_{nom}$ 为预设标称目标尺寸，如 $0.5\text{ m}$；尺度 $s$ 越大代表距离越近，$b_0$ 线性增大）：
$$\ddot{\lambda} = -b_0(s) a_{M\perp} + \underbrace{2\hat{\eta}\dot{\lambda} + \frac{1}{R}a_{T\perp} + (\frac{1}{R} - b_0(s))a_{M\perp}}_{\text{总扰动 } d(t)}$$

其中：
* $a_{M\perp}$ 为**拦截机自身在视线法向上的真实加速度**，可直接由廉价 IMU 的三轴比力计 $\mathbf{f}_B$ 精确投影获得（无需积分，无漂移）：
  1. 计算虚拟稳定系下的比力加速度：$\mathbf{a}_M^V = \mathbf{R}_B^V \mathbf{f}_B + \begin{bmatrix} 0 & 0 & g \end{bmatrix}^T$；
  2. 构建视线正交基：
     * 视线单位向量：$\mathbf{e}_R = \begin{bmatrix} \cos\lambda_{el}\cos\lambda_{az} & \cos\lambda_{el}\sin\lambda_{az} & -\sin\lambda_{el} \end{bmatrix}^T$
     * 方位法向单位向量：$\mathbf{e}_{az} = \begin{bmatrix} -\sin\lambda_{az} & \cos\lambda_{az} & 0 \end{bmatrix}^T$
     * 高低法向单位向量：$\mathbf{e}_{el} = \begin{bmatrix} -\sin\lambda_{el}\cos\lambda_{az} & -\sin\lambda_{el}\sin\lambda_{az} & -\cos\lambda_{el} \end{bmatrix}^T$
  3. 投影得到两个通道的已知控制输入：
     $$a_{M,az} = \mathbf{a}_M^V \cdot \mathbf{e}_{az}, \quad a_{M,el} = \mathbf{a}_M^V \cdot \mathbf{e}_{el}$$
* $d(t)$ 为**集总扰动（Lumped Disturbance）**，包含了目标高机动加速度项 $\frac{a_{T\perp}}{R}$、距离耦合项以及尺度标定误差。

###### 6.2 多速率预测-校正三阶 LESO 结构（解决 50Hz 视觉与 500Hz IMU 频率失配）
定义扩张状态向量 $\mathbf{x} = \begin{bmatrix} x_1 & x_2 & x_3 \end{bmatrix}^T = \begin{bmatrix} \lambda & \dot{\lambda} & d(t) \end{bmatrix}^T$。
如果直接将 $50\text{ Hz}$ 零阶保持的视觉观测角 $\lambda_{meas}$ 喂给 $500\text{ Hz}$ 的连续 LESO，会在每帧跳变沿激发出巨大的微分尖峰。因此采用**“500Hz IMU 驱动预测 + 视觉到达瞬时补偿延迟校正”**的多速率结构：

1. **500Hz 高频先验推进（每个 IMU 周期 $\Delta t_{imu} = 0.002\text{ s}$ 执行）**：
   利用 IMU 实测法向加速度 $a_{M\perp}$ 和当前估计的扰动 $\hat{x}_3$ 积分推进视线角与视线角速度，保证两帧图像之间状态平滑演进：
   $$\hat{x}_1(k|k-1) = \hat{x}_1(k-1) + \hat{x}_2(k-1)\Delta t_{imu}$$
   $$\hat{x}_2(k|k-1) = \hat{x}_2(k-1) + \left( \hat{x}_3(k-1) - b_0(s) a_{M\perp}(k) \right)\Delta t_{imu}$$
   $$\hat{x}_3(k|k-1) = \hat{x}_3(k-1)$$

2. **视觉测量到达时的后验校正与前向回放（当新图像帧解算出 $\lambda_{meas}(t_{cam})$ 时执行）**：
   设观测器带宽为 $\omega_o$（根据目标机动剧烈程度，通常取 $\omega_o \in [15, 35]\text{ rad/s}$），按极点配置法设置三阶观测器增益：
   $$\beta_1 = 3\omega_o, \quad \beta_2 = 3\omega_o^2, \quad \beta_3 = \omega_o^3$$
   * 计算相机曝光时刻 $t_{cam}$ 的新息残差（与缓冲区中 $t_{cam}$ 时刻的先验估计 $\hat{x}_1(t_{cam})$ 对齐）：
     $$e_{vis} = \lambda_{meas}(t_{cam}) - \hat{x}_1(t_{cam})$$
   * 按视觉帧间隔 $\Delta t_v$ 进行状态修正并补偿至当前时刻：
     $$\hat{x}_1 \leftarrow \hat{x}_1 + (1 - e^{-\beta_1 \Delta t_v}) e_{vis}$$
     $$\hat{x}_2 \leftarrow \hat{x}_2 + \beta_2 \Delta t_v e_{vis}$$
     $$\hat{x}_3 \leftarrow \text{clip}\left(\hat{x}_3 + \beta_3 \Delta t_v e_{vis}, -d_{\max}, d_{\max}\right)$$

---

##### 7. 三通道解耦导引与偏航锁定控制律

针对单目四旋翼高速拦截构型，共有 4 个独立控制自由度（总推力 $T_{cmd}$ 与三轴机体角速度 $p_{cmd}, q_{cmd}, r_{cmd}$ 或姿态角）。我们将控制分解为**偏航视场锁定通道**、**视线法向抗机动导引通道**与**视线切向高速逼近通道**。

###### 7.1 通道一：偏航锁定通道（Yaw-Locking，死锁水平 FOV）
四旋翼的偏航旋转（绕 $Z_B$ 轴）几乎不改变线加速度方向，但能直接改变单目相机的水平指向。因此，**将偏航通道专门用于消除目标在相机图像中的水平像素偏角**，使机头（及相机光轴水平分量）始终死死咬住目标，避免大横滚机动时目标飞出水平视野。

* 定义机体系水平视线偏角误差 $e_{yaw}$：
  $$e_{yaw} = \text{atan2}(q_{By}, q_{Bx}) \approx \bar{u}$$
* 引入 LESO 估计出的水平视线角速度 $\hat{\dot{\lambda}}_{az}$ 作为前馈，设计带前馈的偏航角速度指令 $r_{cmd}$（绕 $Z_B$ 轴角速度）：
  $$r_{cmd} = K_{p,yaw} e_{yaw} + K_{d,yaw} \dot{e}_{yaw} + \cos\theta \sec\phi \cdot \hat{\dot{\lambda}}_{az}$$
  其中 $K_{p,yaw} \in [4.0, 8.0]\text{ s}^{-1}$。该前馈项 $\hat{\dot{\lambda}}_{az}$ 的物理意义是：**当目标在惯性空间以角速度 $\hat{\dot{\lambda}}_{az}$ 横向移动时，机头立即以相同角速度同步旋转跟瞄，实现零稳态滞后锁死视野。**

###### 7.2 通道二：视线法向 LESO-APN 复合导引通道
在消除机身旋转并由 LESO 实时观测出视线角速度 $\hat{x}_2 = \hat{\dot{\lambda}}$ 与目标机动集总扰动 $\hat{x}_3 = \hat{d}$ 后，设计高低（Elevation）与方位（Azimuth）两个法向通道的期望加速度指令：

$$a_{cmd,az} = \frac{1}{b_0(s)} \left[ N_{az} \hat{\eta}_{clamped} \hat{\dot{\lambda}}_{az} + \hat{d}_{az} + k_{nl} \cdot \text{tanh}\left(\frac{\hat{\dot{\lambda}}_{az}}{\delta}\right) \right]$$
$$a_{cmd,el} = \frac{1}{b_0(s)} \left[ N_{el} \hat{\eta}_{clamped} \hat{\dot{\lambda}}_{el} + \hat{d}_{el} + k_{nl} \cdot \text{tanh}\left(\frac{\hat{\dot{\lambda}}_{el}}{\delta}\right) \right]$$

**控制律三项拆解**：
1. **无测距比例导引主项** $\frac{N \hat{\eta} \hat{\dot{\lambda}}}{b_0(s)}$：注意 $\frac{\hat{\eta}}{b_0(s)} = \frac{V_c / R}{1 / R_{est}} \approx V_c \cdot \frac{R_{est}}{R}$，在数学上完美复现了经典 PNG 的 $N V_c \dot{\lambda}$，但**全程无需测量真实距离 $R$ 与真实接近速度 $V_c$**！导引比取 $N \in [3.5, 5.0]$。
2. **LESO 机动扰动直接前馈抵消项** $\frac{\hat{d}}{b_0(s)}$：将 LESO 观测到的目标机动加速度实时反相注入控制端，消除了传统 PNG 必须等视线角速度显著发散后才开始反应的相位滞后。
3. **平滑滑模鲁棒项** $k_{nl}\text{tanh}(\hat{\dot{\lambda}}/\delta)$：在拦截末段强力压制残余视线角速度至零，实现直接碰撞。

###### 7.3 通道三：视线切向追击与垂直 FOV 保护通道
* 沿视线方向 $\mathbf{e}_R$ 施加恒定前向追击推力加速度 $a_{cmd,R}$：
  $$a_{cmd,R} = a_{pursuit,\max} \cdot \sigma(\theta_{FOV,\max} - |\text{atan}(\bar{v})|)$$
* **垂直视场角 (Vertical FOV) 耦合保护机制**：
  四旋翼向前加速必须低头（产生负俯仰角 $-\theta$），这会导致目标向相机画面上方边缘（$\bar{v} \to -\bar{v}_{\max}$）移动。当检测到 $|\bar{v}|$ 逼近垂直视场边界的 $80\%$ 时，平滑衰减前向追击加速度 $a_{cmd,R}$，优先保留法向拦截加速度 $a_{cmd,el}$ 与 $a_{cmd,az}$，防止目标从镜头上方丢失。

###### 7.4 三维期望比力合成与飞控姿态/推力映射
将虚拟稳定系下的三轴期望加速度合成为总期望加速度向量 $\mathbf{a}_{cmd}^V$，并抵消重力加速度：
$$\mathbf{f}_{cmd}^V = a_{cmd,R}\mathbf{e}_R + a_{cmd,az}\mathbf{e}_{az} + a_{cmd,el}\mathbf{e}_{el} - \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$

施加最大机体过载球面限幅（如 $\|\mathbf{f}_{cmd}^V\| \le 5.0 g$）后：
1. **期望总比力（油门推力指令）**：
   $$T_{cmd} = m \|\mathbf{f}_{cmd}^V\|$$
2. **期望机体 $Z_B$ 轴指向（推力方向单位向量）**：
   $$\mathbf{z}_{B,des}^V = -\frac{\mathbf{f}_{cmd}^V}{\|\mathbf{f}_{cmd}^V\|}$$
3. 结合偏航角 $\psi_{gyro}$ 与 $\mathbf{z}_{B,des}^V$ 即可通过几何姿态控制器（Geometric SO(3) Controller）解算出期望姿态四元数 $\mathbf{q}_{des}$ 及前馈机体角速度 $(p_{ff}, q_{ff}, r_{cmd})$，通过串口（MAVLink / 自定义高速协议，波特率 $\ge 921600$）以 $500\text{ Hz}$ 下发至底层飞控角速度环。

---

##### 8. RK3576 工程实现架构与核心代码模板

###### 8.1 RK3576 异构资源分配建议
* **Core 0 ~ 1 (Cortex-A53)**：运行 Linux 系统服务、日志记录、相机驱动采集（V4L2/MIPI-CSI）。
* **NPU (6 TOPS)** + **Core 4 (Cortex-A72)**：运行 YOLOv8n/v10n 检测器 + 轻量级卡尔曼/ByteTrack 跟踪器，输出带曝光时间戳的检测框。
* **Core 7 (Cortex-A72, 独占隔离核 `isolcpus=7`)**：设置 `SCHED_FIFO` 优先级 95，运行 **500Hz 陀螺解耦 + 多速率 LESO + 导引控制主循环**。

###### 8.2 核心算法 C++17 模块参考实现

```cpp
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <cmath>
#include <algorithm>

struct ImuSample {
    double timestamp;               // 秒 (s)
    Eigen::Quaterniond q_B_to_V;    // 机体到虚拟水平稳定系姿态四元数
    Eigen::Vector3d gyro_B;         // 机体系角速度 (rad/s)
    Eigen::Vector3d acc_B;          // 机体系比力计读数 (m/s^2)
};

struct VisionBBox {
    double timestamp;               // 相机硬件曝光时间戳 (s)
    double u, v, w, h;              // 像素坐标与宽高
    bool valid;
};

// 单通道多速率三阶线性扩张状态观测器 (LESO)
class MultiRateLESO3 {
public:
    double x1 = 0.0; // 估计视线角 lambda (rad)
    double x2 = 0.0; // 估计视线角速度 d_lambda (rad/s)
    double x3 = 0.0; // 估计目标机动集总扰动 d (rad/s^2)
    double wo = 22.0; // 观测器带宽 (rad/s)
    double d_max = 40.0;
    bool initialized = false;

    void reset(double init_lambda) {
        x1 = init_lambda;
        x2 = 0.0;
        x3 = 0.0;
        initialized = true;
    }

    // 500Hz 高频 IMU 预测步
    void predictImu(double dt_imu, double b0, double a_M_perp) {
        if (!initialized) return;
        x1 += x2 * dt_imu;
        x2 += (x3 - b0 * a_M_perp) * dt_imu;
    }

    // 30~60Hz 视觉到达校正步
    void correctVision(double lambda_meas, double lambda_pred_at_cam, double dt_vis) {
        if (!initialized) {
            reset(lambda_meas);
            return;
        }
        double err = lambda_meas - lambda_pred_at_cam;
        // 角度环绕处理 (-pi, pi]
        while (err > M_PI) err -= 2.0 * M_PI;
        while (err < -M_PI) err += 2.0 * M_PI;

        double b1 = 3.0 * wo;
        double b2 = 3.0 * wo * wo;
        double b3 = wo * wo * wo;

        x1 += (1.0 - std::exp(-b1 * dt_vis)) * err;
        x2 += b2 * dt_vis * err;
        x3 = std::clamp(x3 + b3 * dt_vis * err, -d_max, d_max);
    }
};

// 陀螺解耦 + LESO + 偏航锁定导引核心类
class MonocularLesoGuidance {
public:
    Eigen::Matrix3d R_C_to_B;
    double fx = 600.0, fy = 600.0, cx = 320.0, cy = 240.0;
    double L_nom = 0.45;       // 标称目标特征尺寸 (m)
    double N_az = 4.0, N_el = 4.2;
    double kp_yaw = 5.5;

    MultiRateLESO3 leso_az, leso_el;
    std::deque<ImuSample> imu_buffer;

    // 视觉膨胀率状态
    double xi_hat = -2.5;      // ln(s)
    double eta_hat = 0.5;      // 1 / t_go (s^-1)
    double current_s = 0.08;
    double last_vis_time = -1.0;
    double latest_u_norm = 0.0, latest_v_norm = 0.0;

    // 1. 500Hz IMU 入队与高频预测更新
    void stepImu500Hz(const ImuSample& imu, double dt_imu,
                      Eigen::Vector3d& out_acc_cmd_V, double& out_yaw_rate_cmd) {
        imu_buffer.push_back(imu);
        if (imu_buffer.size() > 120) imu_buffer.pop_front();

        // 计算虚拟稳定系下的机体实际比力加速度
        Eigen::Matrix3d R_B_to_V = imu.q_B_to_V.toRotationMatrix();
        Eigen::Vector3d g_V(0.0, 0.0, 9.81);
        Eigen::Vector3d a_M_V = R_B_to_V * imu.acc_B + g_V;

        // 构建当前视线正交基
        double az = leso_az.x1, el = leso_el.x1;
        Eigen::Vector3d e_R(std::cos(el)*std::cos(az), std::cos(el)*std::sin(az), -std::sin(el));
        Eigen::Vector3d e_az(-std::sin(az), std::cos(az), 0.0);
        Eigen::Vector3d e_el(-std::sin(el)*std::cos(az), -std::sin(el)*std::sin(az), -std::cos(el));

        double a_M_az = a_M_V.dot(e_az);
        double a_M_el = a_M_V.dot(e_el);
        double b0 = std::clamp(current_s / L_nom, 0.02, 2.0);

        // 500Hz LESO 预测推进
        leso_az.predictImu(dt_imu, b0, a_M_az);
        leso_el.predictImu(dt_imu, b0, a_M_el);

        // 计算三通道导引律
        double eta_c = std::clamp(eta_hat, 0.25, 10.0);
        double a_cmd_az = (N_az * eta_c * leso_az.x2 + leso_az.x3 + 0.5 * std::tanh(leso_az.x2 / 0.05)) / b0;
        double a_cmd_el = (N_el * eta_c * leso_el.x2 + leso_el.x3 + 0.5 * std::tanh(leso_el.x2 / 0.05)) / b0;

        // 切向追击加速度（带垂直 FOV 边界保护）
        double fov_margin = std::clamp(1.0 - std::abs(latest_v_norm) / 0.65, 0.1, 1.0);
        double a_cmd_R = 15.0 * fov_margin;

        out_acc_cmd_V = a_cmd_R * e_R + a_cmd_az * e_az + a_cmd_el * e_el;
        out_yaw_rate_cmd = kp_yaw * latest_u_norm + leso_az.x2;
    }

    // 2. 视觉检测帧到达时执行陀螺去旋与多速率校正
    void updateVisionFrame(const VisionBBox& box) {
        if (!box.valid || imu_buffer.empty()) return;

        // 查找匹配时间戳 t_cam 的历史 IMU 姿态
        ImuSample matched_imu = imu_buffer.front();
        for (const auto& s : imu_buffer) {
            if (s.timestamp <= box.timestamp) matched_imu = s;
            else break;
        }

        latest_u_norm = (box.u - cx) / fx;
        latest_v_norm = (box.v - cy) / fy;
        Eigen::Vector3d q_C(latest_u_norm, latest_v_norm, 1.0);
        q_C.normalize();

        // 陀螺去旋投影至虚拟稳定系
        Eigen::Vector3d q_B = R_C_to_B * q_C;
        Eigen::Vector3d q_V = matched_imu.q_B_to_V.toRotationMatrix() * q_B;

        double lambda_az_meas = std::atan2(q_V.y(), q_V.x());
        double lambda_el_meas = -std::asin(std::clamp(q_V.z(), -1.0, 1.0));

        double dt_vis = (last_vis_time > 0.0) ? std::clamp(box.timestamp - last_vis_time, 0.005, 0.1) : 0.02;
        last_vis_time = box.timestamp;

        // 更新视觉膨胀率 eta = ds / s
        current_s = std::sqrt((box.w * box.h) / (fx * fy));
        double xi_meas = std::log(std::max(current_s, 1e-4));
        double xi_pred = xi_hat + eta_hat * dt_vis;
        double r_xi = xi_meas - xi_pred;
        xi_hat = xi_pred + 0.35 * r_xi;
        eta_hat = eta_hat + (0.08 / dt_vis) * r_xi;

        // 执行 LESO 观测校正（补偿曝光到当前时刻的传输延迟 dt_delay）
        double dt_delay = std::clamp(imu_buffer.back().timestamp - box.timestamp, 0.0, 0.08);
        double az_at_cam = leso_az.x1 - leso_az.x2 * dt_delay;
        double el_at_cam = leso_el.x1 - leso_el.x2 * dt_delay;

        leso_az.correctVision(lambda_az_meas, az_at_cam, dt_vis);
        leso_el.correctVision(lambda_el_meas, el_at_cam, dt_vis);
    }
};
```

---

##### 9. 联调与实飞分步验证指南

在实际外场测试中，切忌直接开启全通道高速拦截。必须严格按照以下 4 个阶段逐级解耦标定：

###### 阶段一：地面手持摇晃去旋测试（最关键一步！）
* **测试方法**：将靶标静止放置在机身前方 $5\text{ m}$ 处，不启动电机，手持无人机以 $\pm 30^\circ$ 幅度快速做俯仰（点头）、横滚（摇摆）和偏航动作。
* **合格判据**：观察上位机波形，像素坐标 $(u,v)$ 大幅正弦波动，但解算出的虚拟稳定系视线角 $(\lambda_{az}, \lambda_{el})$ 必须接近一条直线（波动 $\le 1.5^\circ$），且 LESO 输出的视线角速度 $|\hat{\dot{\lambda}}| \le 0.05\text{ rad/s}$。
* **异常排查**：
  * 若机身低头时 $\lambda_{el}$ 同相或反相大幅波动 $\to$ 检查相机内参焦距 $f_x, f_y$ 及安装外参矩阵 $\mathbf{R}_C^B$ 的正负号；
  * 若仅在快速摇晃过零点时出现尖峰波动 $\to$ 说明视觉曝光时间戳延迟 $\Delta t_{delay}$ 补偿不足，以 $5\text{ ms}$ 为步长微调延迟参数直至相位完全重合。

###### 阶段二：空中悬停偏航锁定与靶标机动观测测试
* **测试方法**：将前向追击加速度 $a_{cmd,R}$ 和法向加速度指令置零，仅开启**偏航锁定通道 $r_{cmd}$**。无人机空中定高悬停，人工手持靶标或操控靶机在前方左右晃动。
* **合格判据**：拦截机机头能紧咬靶标快速转动，水平像素偏角 $|\bar{u}|$ 始终收敛在图像中心附近；同时观察 LESO 输出的集总扰动 $\hat{d}_{az}$ 曲线，应能清晰无滞后地反映靶标左右加减速的拐点。

###### 阶段三：固定/匀速靶标纯比例导引测试
* **测试方法**：暂时将 LESO 扰动前馈项 $\hat{d}$ 权重乘以 $0$（退化为带陀螺解耦与膨胀率估计的平滑 PNG），设置较低的追击加速度 $a_{cmd,R} = 4.0\text{ m/s}^2$，对悬停或匀速直线飞行的靶机进行拦截。
* **合格判据**：确认控制极性正确，视觉膨胀率 $\hat{\eta}$ 在接近过程中单调递增，无末端发散震荡。

###### 阶段四：高机动靶标全状态 LESO-APN 闭环拦截
* **测试方法**：逐步将 LESO 带宽 $\omega_o$ 从 $12\text{ rad/s}$ 上调至 $25\text{ rad/s}$，开启扰动前馈项 $\hat{d}$。
* **调参口诀**：
  * 若靶机急转弯时拦截机反应偏慢 $\to$ 增大 LESO 带宽 $\omega_o$ 或适当调小标称尺寸 $L_{nom}$（等效增大增益）；
  * 若拦截机机身出现高频抽动 $\to$ 说明检测框噪声穿透了观测器，适当降低 $\omega_o$ 并检查机体 IMU 减震海绵与软件二阶巴特沃斯低通滤波（截止频率建议设为 $30\text{ Hz}$）。

### A.2 2026-11-19 的 v2 修订

> **历史记录(2026-12-28)**:下面是 2026-11-19 的 v2 设计原文,记录的是当时的设计。文中提到的 IMM-UKF 估计器及其约定、`leso.use_estimator_los`、`freeze_width`、`w_guess`、对数域 Kalman η 滤波(`leso.eta_estimator`)和 `b0 = s/L_nom` 都已被取代或删除(见文首状态、A.0 对照表和实现文档 P15)。现行实现以 §2、§3 和实现文档 §0 为准。

#### v2 实现修订(2026-11-19,实现定案 — 对齐已验证 IMM-UKF 约定)

本节为 leso.md 原方案经三轮验证(对抗数学审查 + 纯 Python 闭环 + C++ harness + AirSim 实飞)后的**实现修订**。凡与原文冲突处以本节为准；坐标系、相机/云台链、量测管线全部对齐仓库中**正确性已经验证**的 IMM-UKF 设定。

##### V2.1 坐标系与云台(替代原文 §3)

* **世界系 = 现有 ENU 世界系 G**(z 轴向上),不另建 NED 虚拟稳定系。FC 姿态(IMU)即世界系姿态,FC↔AirSim 偏航差实测 ~2°(发射器对准保证)。
* **相机链完全复用 IMM-UKF 的已验证路径**: `/fpv/gimbal` q_C_W(FLU→RDF 入口转换)、`camera_pose_history` 时间戳环+SLERP 曝光时刻对齐、`pixel_to_los_nav` 像素→世界射线。云台运动在 q_C_W 中如实体现,解耦对捷联/云台两种安装天然成立。
* **ENU 视线角与基底**(右手系,单测含不变性断言): λ_az=atan2(q_y,q_x), λ_el=**+**asin(q_z)(正上); ê_R=[ce·ca, ce·sa, **+se**], ê_az=[−sa, ca, 0], ê_el=[−se·ca, −se·sa, **+ce**],ê_az×ê_el=ê_R。原文 NED 基底(z 分量取负、左手系)照抄会镜像俯仰通道——已列为已关闭风险。
* 比力投影: a_world = R_b2n·f_B − [0,0,g](复用 imu_callback 现有算式;原文 +[0,0,g] 为 NED 形式)。

##### V2.2 观测器(替代原文 §6.2 的批式校正)

* **极点匹配单次校正**(每帧一次): x += K·e, K=[1−m³, 3(1−m)²(1+m)/2T, (1−m)³/T²], m=e^(−ω_o·T), T=帧间隔。全部离散误差特征值精确落在 m(数值验证 1e-5),任意丢帧间隔无条件稳定。原文 b·T 批式增益过热 2.76×/3.29×,ω_o>25.5@30Hz 离散发散。
* **配套防护**(全部实测必要): 新息自适应门(10σ, 测量噪声+x₂ 漂移);间隔>0.3s 直接 reset;连拒 3 帧软复位;每帧状态跳变硬帽(Δx₂≤0.35rad/s, Δx₃≤1.5rad/s²);测量噪声调速器(|e| EMA 比例缩放增益);**发射检疫**(任务起点 ~2.5s 内接受帧但冻结观测器——俯冲翻滚段 ±0.9rad/0.4s 检测离群曾 0.6s 内打满 x₂)。
* **量测源双模式**: ① 原始解耦角(默认,harness);② `leso.use_estimator_los`——**IMM-UKF 滤波后 r_est 的方位/高低**(AirSim 部署剖面)。部署检测器 λ_az 帧间噪声实测 24.7°/max 359°(bbox u 抖 268px),固定增益观测器难以直接消化;UKF 的 IMM 似然+25px² 像素模型正是其克星,LESO 回归其真正增量(干净 λ̇ 微分 + d̂ 前置)。前置链: 尺寸中值预滤(5 点)+ 角度 Hampel 直通+替换(3.5σ_MAD;纯中值给快 LOS 加 66ms 滞后,已实测排除)。

##### V2.3 η 滤波(修订原文 §5.2)

* [ξ,η] 对数域稳态 Kalman;**η 预测 η̇=η²**(常速逼近精确式;CV 预测中段低估 30-50%,实测是最大单项改进——8m/s 轨道 1/5→5/5)。
* **测量噪声乘性模型**: r=(σ_px/size)²+σ_frac²,σ_frac≈0.15(部署跟踪器过界抖动 ±15-25%,实测 107.9→133→120px;纯像素模型低估 ~5× → η̂ 剪裁钉死下限 → PN 前置饿死)。

##### V2.4 控制分配(替代原文 §7)

* **复用现有验证尾段**(倾角帽/推力方位预算/EMA/slew/双通道速率律/垂直优先油门),弃原文 §7.4 矢量分配(T=m|f| 在倾角帽下垂直过爬 +3.5m/s²——历史 brake-climb 失效类)。
* 法向通道: a = (N·min(η,η_cap)·x₂_ctrl + d̂前馈 + k_nl·tanh)/b₀,N 按 |λ̇| 调度(慢视线高 N 精确前置/快视线低 N 保稳定);b₀=s/L_nom(尺寸无尺度距离代理);η 键近距衰减;b₀ 键远距权限斜坡;cos²(el) 天顶守卫。**d̂ 前馈默认关闭**(滞后反相净负)。
* 偏航锁定: ω_z += K_yaw·wrap(az_los−az_bore) + 成形后 x₂_az 前馈(EMA+帽;部署剖面暂 P-only)。
* **轴向穿透**(轨道目标关键): 轨道目标末段 λ̇ 物理上 ≥ v_⊥/r(~0.31rad/s),任何瞬时 λ̇ 门控的速度地板都会失活 → 图像帽把闭合速度刹到失速(实测完美瞄准下径向 miss 5.48m, Vc 15.5→−0.7)。部署剖面: 视觉帽地板 11m/s + 增益按检测器等效宽度校准 + λ̇ 门放宽 0.6。
* **宽度确定性**: 单目 w_est 收敛方差(实测 0.56↔0.81,3× r_est 尺度误差→末段门早刹)是运行间方差根因;已知尺寸目标用 freeze_width(台架已验证机制)按**检测器等效宽度**冻结。

##### V2.5 分阶段验证对照原文 §9

阶段一(去旋)已超额闭环: 静止目标±30°摇晃 **177.6dB 抑制**(指标≥20dB),|λ̇|<0.0001。阶段三/四由 ROS harness(理想检测)与 AirSim(部署检测)双轨承担: harness 下 maneuvering 0.18m / orbit_5 0.13m / orbit_8 0.47m 全命中(优于基线);AirSim 下与基线同级命中(0.68-0.95m 命中轮),方差受检测器角度质量与到达几何支配——根治路径(检测器置信度输出/新息自适应 Kalman)见 dev_plan。
