# LESO 视线导引研发实现与记录(Gyro-Decoupled LOS + 3rd-Order LESO)

**状态**: P17 已实现、未提交(2026-12-29):MISSION 的云台俯仰律搬进了节点(`src/gimbal_command.h`),apm_bridge 在指令有效且未过期时执行它;P17 完成时节点开关在剖面上是 false,行为与改动前相同。仿真两波(78 + 56 架,同实例交错)里图像行误差在每个场景都变小(中位:用户 1.88° → 1.42°、验收 0.97° → 0.71°);基线与 g3 在用户和验收全中(第 7 波用户 g6 10 / 12),撞前脱靶的配对差在 ±0.1 m 内;手持几何基线只有 1/6、1/8 命中,没有界时增益 6 把相机带偏(第 7 波),加界后 g3 2/8、g6 4/8、界关的 g3nb 0/8(第 8 波),界开对界关的脱靶 8 组里 6 组更小、2 组持平,机制没有量出来;终检之后的最终二进制另飞了一波确认(第 9 波)。P18 已实现、未提交(2026-12-30):按用户的决定主剖面默认开启云台指令(`gimbal.command_enable` 为 true,`topics.gimbal_command` 入表,键数 139 → 140;声明默认不变)。`gimbal.command_require_observer` 的 A/B(第 10 波,78 架)里,等观测器接管再发(ro1)对从第一帧框起就发(ro0)的命中是用户 10 对 9、验收 8 对 8、手持 4 对 1,都不显著,保持 false;悬停交接的三臂对照(第 12 波)里也没有收益。出货剖面对关掉(第 11 波):手持 10 组命中 5 对 4、都在 3 m 内的撞前脱靶 -0.06 m(5 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.699),卡扣与快速无锁各 4 组两臂全中;悬停交接 12 组命中 8 对 8、脱靶超过 3 m 的两臂各 4 架(跟踪器丢目标或重初始化到别的物体),头 3 s 的跟踪器事件 45 对 30(二项检验 p = 0.105);带指令的返航飞了 2 架(用户 returned、手持 returned)。主剖面就是真机剖面:真机带着指令飞之前,P17 列的真机门槛都还没有关。P19(2026-12-30,未提交):`camera.use_gimbal`、`controller.gimbal_window_min_deg`、`controller.gimbal_window_keep_frac` 三个参数移进 `gimbal:` 组(`gimbal.use_gimbal`、`gimbal.gimbal_window_min_deg`、`gimbal.gimbal_window_keep_frac`;叶名、声明默认、取值都没变),旧名节点不再声明、带了也不出声地被忽略。 见 [gimbal_command_implementation.md](gimbal_command_implementation.md) 和本文 P17、P18、P19。P16 已实现、未提交(2026-12-29):按 [so3_decoupled_control_spec.md](so3_decoupled_control_spec.md) 做了规范对照,实现了可选的相机方位保持(三个 `controller.yaw_hold_*` / `lateral_rate_max` 参数,剖面里都是 0,原律逐位不变);仿真里指向误差降 40–60%,命中与撞前脱靶没有改善,剖面不改。见 [so3_decoupled_implementation.md](so3_decoupled_implementation.md) 和本文 P16。P15 完成(2026-12-28/29):节点只保留 leso 导引。去宽度先验已提交(drone_interceptor `ed6b916`、`3ee66aa`);P11–P14 已提交(`0b11d36`、`e8f9f14`/`2d2f4bb`、`2f012bd`);P15(在私有副本里做)未提交。现行实现见 [leso.md](leso.md) 和本文 §0
**日期**: 2026-11-16 创建;2026-12-24 对齐文档(§0 是现状与实现细节);2026-12-28 单后端化之后更新 §0;2026-12-29 P16 之后更新 §0.2、§0.5–§0.7 并加 P16;同日 P17 之后更新 §0.2、§0.4.7、§0.5–§0.7(行号重取)并加 P17;2026-12-30 P18 之后更新 §0.2、§0.4.7、§0.5、§0.6 并加 P18;同日 P19 之后更新 §0.2、§0.4、§0.5、§0.6、§0.7 并加 P19;同日 P19 之后更新 §0.2、§0.4、§0.5、§0.6、§0.7 并加 P19
**输入**: [leso.md](leso.md)(需求、原理与实现方案)+ 现有 relative IMM-UKF 栈全部源码勘察

---

## 0. 现状(2026-12-30)

### 0.1 怎么读这份文档

这份文档是 leso 导引的具体研发实现。需求、原理和实现方案在 [leso.md](leso.md)。

- §0 是现状:§0.2 各阶段的日期和状态;§0.3 原计划与现行实现的对照;§0.4 现行实现的逐项细节;§0.5 参数全表;§0.6 测试与验证;§0.7 代码索引;§0.8 文档之外已清理和仍留着的。
- §1–§5 是 2026-11-16 创建、11-19 闭环的计划,原文保留,其中有 11-30 和 12-14 的就地更新。已经不是现行设计的条目旁边有带日期的旁注。
- §3–§5 之间和 §5 之后是按日期的研发记录(P1 结果 … P17),后面的条目取代前面的。各段里写的“未提交”是当时的状态,现在的提交状态以 `git log` 为准。P16 的规范对照、实现与验证单独成文([so3_decoupled_implementation.md](so3_decoupled_implementation.md)),本文的 P16 只留摘要;P17(MISSION 云台指令)同样单独成文([gimbal_command_implementation.md](gimbal_command_implementation.md)),本文只留摘要。
- P14 及更早的条目里的名字是当时的(2026-12-28 改名,见 P15):`interceptor_node_relative_imm_ukf` 现在是 `interceptor_node`(`src/interceptor_node.{h,cpp}`),`launch_relative_imm_ukf.py` 是 `launch/launch_interceptor.py`,`config/relative_imm_ukf_params.yaml` 是 `config/interceptor_params.yaml`(yaml 键 `interceptor_node:`),`test/relative_imm_ukf_topics_test.py` 是 `test/interceptor_topics_test.py`;`guidance.backend` 开关、`imm_ukf` 后端、relative IMM-UKF 估计器(`src/relative_imm_ukf.h`)和旧的尺寸 Kalman 滤波(`EtaFilter`,`leso.eta_estimator`)已不存在。
- 代码行号对应 2026-12-29 P17 之后的工作树(P15 已提交,P16、P17 未提交);参数值取自 `config/interceptor_params.yaml`,真机与仿真共用这一份。

### 0.2 分阶段与状态

| 阶段 | 日期 | 做了什么 | 状态 | 记录 |
|---|---|---|---|---|
| P0 设计定案 | 2026-11-16 | 离散校正公式、ENU 基底、归一化与限幅、控制分配、门控策略、η 滤波、丢帧策略、ω_o 默认值 | 完成。4.1、4.2 仍是现行设计;4.3–4.8 的一部分后来被取代(见 §4 的旁注) | §4 |
| P1 纯 Python 原型 | 2026-11-16 | `prototype/leso_core.py` 与闭环仿真 | 完成。它镜像的是当时的设计,与现在的 C++ 栈不再对应 | §3、P1 结果 |
| P2 C++ 实现与节点集成 | 2026-11-16 起 | `src/leso_guidance.h`;`guidance.backend` 开关(开关已于 2026-12-28 随第二后端删除,P15) | 完成,之后一直随日志里的各段修改。现行形态见 §0.4 | §3 |
| P3 ROS harness A/B | 2026-11-16 | `run_scenario.sh` 双后端同场景对比 | 完成 | P3 结果 |
| P4 AirSim 验证 | 2026-11-16 ~ 11-20 | 链路打通;orbit 终局;尺度无关架构(法向 Vc_own 乘积律、η 键权限斜坡、SFT) | 完成。SFT 和 APN 偏置保留在代码里,剖面里是关的 | P4 各段 |
| P5 90% 成功率攻关 | 2026-11-20 | 垂直过飞与横向脱靶的逐项修复 | 完成并被后续取代:现行垂直律是高低通道 PN(2026-11-25) | P5、P5 续 |
| 原计划的 P5 收尾 | — | 参数表、调参口诀、AGENTS.md / CLAUDE.md 增补、RK3576 移植要点 | 部分:参数全表在 §0.5(2026-12-24 补);AGENTS.md 和 CLAUDE.md 在 P8 时更新过,其余过时之处已于 2026-12-24 随 P11 修正(清单见 P11 第 2 节);调参口诀和 RK3576 移植要点没有写 | §3 |
| P6 根因定位 | 2026-11-25 | 全速率记录与离线回放;观测器校正移到量测历元并回放;高低通道改为垂直 PN;任务期间用陀螺积分姿态;瞄准下移 | 完成 | P6 |
| P7 收敛与 P7 续 1–32 | 2026-11-25 ~ 12-04 | 两个仿真链路的间歇性故障;云台窗口;去旋转位姿来源的清理;η 估计器换成斜率拟合(续 28);地面发射助推(续 29、31、32) | 完成。其中一部分是仿真器和发射机构的修复,不在导引栈里 | P7、P7 续 1–32 |
| P7 续 6–9 | 2026-12-07 | 返航判据、验收场景偏低、悬停交接的横向脱靶(续 6);撞球后与触地后的仿真器行为(续 7–9) | 完成。续 7–9 是仿真器的修复 | 同名的四段 |
| P8 去宽度先验 | 2026-12-18 ~ 12-21 | 尺度无关距离 `R_sf`,`b0 = 1/R_sf`,距离门改读 `R_sf` | 完成,已提交 `ed6b916` | P8 |
| P9 手持发射 20 m @ 8 m/s 脱靶 | 2026-12-21 下午 | 方位钳位的顺序(`cos(el)` 移到钳位之内);穿越检测的两道护栏 | 完成,已提交 `ed6b916` | P9 |
| P10 `a_lat_max` 定值与到达几何 | 2026-12-21 晚 | `a_lat_max` 18;陡仰角爬升下限 55°;`arrival_axial_margin` 1.15 写进剖面 | 完成,已提交 `ed6b916`、`3ee66aa` | P10 |
| P11 文档对齐与收尾 | 2026-12-24 | 两份文档按“需求、原理、方案”和“具体实现”分工重写;文档之外的过时说明和注释清理;观测器闭合速度的投影基准修正 | 完成,已提交 `0b11d36` | P11 |
| P12 云台窗口成对取 45、轴向推力沿视线、一套速度参数 | 2026-12-25 | `controller.axial_along_los`;`axial_speed_floor_frac`;剖面改为一套 20–25 m/s 的速度参数 | 完成,已提交 `e8f9f14`、`2d2f4bb` | P12 |
| P13 推力轴阻力前馈、期望速度 30、判定误记的修正 | 2026-12-25 | `controller.axis_drag_coeff`(任务脚本写仿真器的 0.0396);验收/手近期望速度 30;任务脚本与批次脚本的命中判定;话题测试补 `/fpv/attitude_increment` | 完成,已提交 `e8f9f14`、`2d2f4bb` | P13 |
| P14 仿真器桨盘面积公式与真机阻力系数 | 2026-12-28 | cosys_airsim 按上游形式修正、有效系数保留;真机 `controller.axis_drag_coeff` 按几何算下界,用户定为 0.028 | 完成,已提交 `2f012bd` | P14 |
| P15 单后端化 | 2026-12-28/29 | 删除 `imm_ukf` 后端、relative IMM-UKF 估计器、旧尺寸 Kalman 滤波和只供它们读的 41 个节点声明参数(三份剖面另去掉两个节点本就不声明的旧键);节点、launch、剖面改名;闭环金表 `guidance_chain_test` 与 10,003 架差分模糊证明观测器栈与控制器逐位不变(节点侧唯一的行为改动:尺度无关距离为 0 时不再交给控制器) | 完成,未提交;AirSim 六场景批的数字见该条;缩减后的雷达中段不再完成再拦截,只在 ROS harness 上跑过 | P15 |
| P16 规范对照与相机方位保持 | 2026-12-29 | 按半捷联 SO(3) 几何解耦规范逐条对照(规范的坐标与代数自洽,主体已实现;以机体偏航为基准的 `λ_az`、全姿态 `e_R` 的扭转项、1.5 rad/s 偏航预算不适用);实现观测器接管后的相机方位保持 `controller.yaw_hold_rate_max`、`yaw_hold_twist_frac`、`lateral_rate_max`(默认 0);新增 4 个测试与一个静态用例 | 实现与测试完成,未提交;剖面不改:仿真里指向误差降 40–60%,命中与撞前脱靶没有改善,而且依赖偏航速率环跟上 1 rad/s | [so3_decoupled_implementation.md](so3_decoupled_implementation.md)、P16 |
| P17 MISSION 云台指令搬进节点 | 2026-12-29 | 用户指令:MISSION 的云台控制在 drone_interceptor 里实现,apm_bridge 接收并执行。`src/gimbal_command.h`(相机轴到“视线在关节平面上的投影”的关节角 + 视线、机体两项前馈 → 关节速率)、`quadrotor_msgs/msg/GimbalCommand`、节点参数 `gimbal.command_enable` 等四个与 `topics.gimbal_command`、桥的执行器 `stepMission` 与两个参数;规范的 §4.1(相机世界仰角)经三份批评否掉。新增 `gimbal_command_test`、静态用例、话题与启动用例、桥包的 `gimbal_external_command_test`,三个既有测试加例;终审之后:误差项的界 `gimbal.error_rate_max`(15 deg/s,跟踪器跟不上更快的画面运动)、有效性只读最后一帧带框的时间、相机位姿 0.1 s 的年龄门、桥的回调拒收负数秒时间戳、切换日志写原因 | 实现与测试完成,未提交;P17 完成时剖面不改(开关 false),2026-12-30 起默认开启(P18)。真云台台架全部通过;仿真两波(78 + 56 架,同实例交错)里图像行误差在每个场景都变小(中位:用户 1.88° → 1.42°、验收 0.97° → 0.71°);基线与 g3 在用户和验收全中(第 7 波用户 g6 10 / 12),撞前脱靶的配对差在 ±0.1 m 内;手持几何基线只有 1/6、1/8 命中,没有界时增益 6 把相机带偏(第 7 波),加界后 g3 2/8、g6 4/8、界关的 g3nb 0/8(第 8 波),界开对界关的脱靶 8 组里 6 组更小、2 组持平,机制没有量出来;终检之后的最终二进制另飞了一波确认(第 9 波)。 | [gimbal_command_implementation.md](gimbal_command_implementation.md)、P17 |
| P18 云台指令默认开启与 `command_require_observer` 的 A/B | 2026-12-30 | 用户指令:默认开启 `gimbal.command_enable`,`command_require_observer` 做 A/B 后定默认。主剖面的开关改成 true、`topics.gimbal_command` 入表(声明默认不变);判据先于结果写定,三个交错波共 148 架:第 10 波(78 架,用户 10 组、验收 8 组、手持 8 组;base / ro0 / ro1)、第 11 波(44 架,出货剖面对关掉:手持 10 组、卡扣 4 组、快速无锁 4 组、悬停交接 4 组)、第 12 波(悬停交接 8 组三臂,24 架;两架带返航);启动、话题、静态三个测试随剖面的默认值改写 | 实现与测试完成,未提交;`command_require_observer` 保持 false:三个场景与悬停交接里等观测器接管再发都没有显著收益;默认开启在手持、卡扣、快速无锁里没有看到损失,悬停交接里没有显著的损失(两臂各三分之一架次是跟踪器的失败);真机门槛未关 | [gimbal_command_implementation.md](gimbal_command_implementation.md)、P18 |
| P19 三个云台参数移进 `gimbal:` 组 | 2026-12-30 | 用户指令:把 `camera.use_gimbal`、`controller.gimbal_window_min_deg`、`controller.gimbal_window_keep_frac` 移进 gimbal 组。节点的声明与读回、三份剖面、静态与启动测试、文档跟着改;桥的两份剖面只改了交叉引用的注释 | 完成,未提交;主工作区 ctest 27 / 27、静态 38、话题 9、启动三例,变异 13 个全杀,两架冒烟命中 | [gimbal_command_implementation.md](gimbal_command_implementation.md)、P19 |

### 0.3 与原计划(§1–§5)的对照

§1–§5 是 2026-11-16 创建的计划。之后设计主要变了四次:2026-11-25 观测器的校正移到量测历元并回放,高低通道成为垂直律(P6);η 换成框尺寸的斜率拟合(P7 续 28,2026-12-01 ~ 12-02;代码头注释记的是 11-30);2026-12-21 `leso` 后端不再读目标宽度先验和由它缩放的距离估计(P8–P10);2026-12-28 节点只保留这一个导引,估计器、第二后端和只供它们读的参数删除(P15)。被取代的条目在原文旁边有带日期的旁注。

| 计划里的说法(§1–§5) | 现行实现 | 详见 |
|---|---|---|
| η 滤波:§1 第 3 条写 α-β,§4.4 定案为对数域稳态 Kalman | 框尺寸对数的局部斜率拟合,并撤销跟踪器的尺寸滤波;对数域 Kalman 滤波已于 2026-12-28 删除(此前只作旧配置) | §0.4.2、P7 续 28、P15 |
| 法向通道 `a = N·η·λ̇/b₀`,`b₀ = s/L_nom`,`L_nom = w_guess`(§2 关键论断、§4.3) | `a = N_eff·Vc_own·λ̇`,按 `leso.a_lat_max` 钳位。`b₀ = clamp(1/R_sf, 0.005, 2)`,`R_sf = Vc_own/η` 是尺度无关距离,不含目标宽度 | §0.4.3、§0.4.5;P7 续 27、P8 |
| η 的输入是 `size_x/fx`(§2、§4.3) | 输入是像素尺寸 `√(宽·高)`,不除焦距 | §0.4.2;P7 续 28 |
| IMM-UKF 并行运行,供距离键控门控(§2、§4.6) | 门控读“观测器方位 × `R_sf`”的相对矢量,距离未知时都不动作。IMM-UKF 已于 2026-12-28 删除(此前只剩日志、调试数组、`imm_ukf` 后端和雷达宽度交接用它;调试数组里它的位置留作 NaN) | §0.4.6、§0.4.7;P8、P15 |
| 观测器喂 IMM-UKF 滤波后的方位(`use_estimator_los`,§5 第 5 行) | 观测器只吃实测视线角(像素 + 时间戳对齐的相机位姿) | §0.4.1;P8 |
| 预测挂在 `imu_callback`,500 Hz(§2) | 预测在控制定时器里,`control.rate`(剖面 100 Hz) | leso.md §3.1 |
| 高低通道是终端段内 ≤3 m/s² 的附加垂直项(§4.5) | 高低通道就是垂直律(`leso.vertical_pn`),另有沿视线分量和陡仰角爬升下限 | §0.4.6;P6、P10 |
| 观测性 dither 保留(§4.5) | 已删除(2026-12-21 起在 `leso` 后端上关闭,2026-12-28 连参数一起删除) | §0.4.6;P8、P15 |
| `guidance.backend` 两个后端并存,`guidance.backend=imm_ukf` 下输出不变(§3 P2、§4.6) | 节点只有 leso 导引;第二后端、估计器和开关已删除。观测器栈与控制器对删除前的源码逐位不变(闭环金表与差分模糊);节点侧唯一的行为改动是尺度无关距离为 0 时不再把它交给控制器 | §0.6;P15 |
| t_cam 对齐用一阶回推,修正按 ZOH 连续式(§4.7) | 校正移到量测历元,之后用存下的输入回放到当前(2026-11-25) | §0.4.4;P6 |
| 偏航前馈 `k_ff` 0.5→1.0(§4.5) | 机制在,剖面里 `leso.yaw_ff_gain: 0.0` | §0.4.6 |
| 图像限速的增益按检测器等效宽度校准(§5 第 8 行) | 导引不读像素门限:终端速度地板看 `controller.terminal_speed_range`,图像限速是 `controller.visual_speed_slope × R_sf` | §0.4.6;P8 |
| 轴向终端减速(SFT)接替轴向堆栈(P4 终局 #3) | 剖面里 `leso.sft_enable: false`;轴向律读 `R_sf` | §0.4.5、§0.4.6 |

### 0.4 现行实现详解

以下是逐项的实现细节,函数和行号见 §0.7。原理和整体方案见 [leso.md](leso.md)。

#### 0.4.1 坐标系与量测链

**基底。** 世界系是 ENU,z 轴向上。视线单位向量 `q` 给出两个角:`λ_az = atan2(q_y, q_x)`,`λ_el = +asin(q_z)`,仰角向上为正。三个正交的单位向量构成右手系,`ê_az × ê_el = ê_R`:

```
ê_R  = [ cos(el)·cos(az),   cos(el)·sin(az),   sin(el)  ]
ê_az = [ −sin(az),          cos(az),           0        ]      水平,在视线的逆时针一侧
ê_el = [ −sin(el)·cos(az),  −sin(el)·sin(az),  cos(el)  ]      z 分量为 +cos(el),向上为正
```

方位通道的指令沿 `ê_az`,高低通道的指令沿 `ê_el`。v1 原方案的 NED 基底把高低通道镜像了,见 leso.md 附录 A.0 的对照表。

**从像素到视线角。** 节点在每一帧上做四步(`bbox_callback`,函数是 `pixelToLosNav`,`src/guidance_limits.h`;2026-12-28 之前它是估计器的静态成员 `RelativeIMMUKFEstimator::pixel_to_los_nav`,内容相同):

1. `u = 框中心 x − c_x`,`v = 框中心 y − c_y`,主点来自相机内参。
2. 相机系(RDF:x 向右,y 向下,z 沿光轴)里的射线是 `normalize(u/fx, v/fy, 1)`。
3. 用这一帧时间戳上的相机姿态把射线转到世界系。相机姿态来自 `/fpv/gimbal` 的 `q_C_W`(消息是 FLU 约定,节点先转成 RDF),合成矩阵是 `R_b2c = q_C_Wᵀ · R_b2n`,于是 `q = q_C_W · 射线`,归一化。没有云台消息时退回发射架的安装角。
4. `λ_az = atan2(q_y, q_x)`,`λ_el = asin(clamp(q_z, −1, 1))`。

第 3 步把机身的旋转和云台的转动都从视线角里去掉了。时间戳对齐由 `camera_pose_history.h` 完成:先找时间戳完全相同的样本;找不到时,如果这一帧比最新样本晚不超过 50 ms,就用最新样本;否则在前后两个样本之间做球面插值,要求两个样本相隔不超过 0.2 s。都对不上时这一帧被跳过,并给出限频告警。

**本机运动。** `imu_callback` 在每个 IMU 消息上计算 `a_world = R_b2n · (f_IMU − imu_bias) − [0, 0, g]`,并把 `a_world` 积分成本机速度 `own_vel`。姿态 `R_b2n` 是机体(FLU)到世界系的旋转;剖面里 `estimation.gyro_attitude_during_mission` 为真,任务期间它从 FC 姿态出发用陀螺积分,不直接用每个消息里的姿态。本机速度在任务起点清零,只在一个任务的时间里有效;开了雷达时它还会向雷达速度缓慢修正(leso.md §3.7)。`a_world` 投影到 `ê_az` 和 `ê_el` 上,就是观测器两个通道的已知输入。

**喂给观测器的视线角。** 观测器只吃实测视线角,包里没有别的方位来源。有尺度无关距离时(`leso_.rangeValid()`),如果 `leso.aim_drop_m` 不为 0,喂进去的是“框中心下方 `aim_drop_m` 米处那个点”的方位:方位角不变,高低角降低。没有距离时喂框中心本身,并告警一次。剖面的值是 0.1 m;仿真任务脚本写 0.20 m。

**跟踪器重初始化的标记。** 跟踪器重初始化框的那一帧带 `Detection2D.id = "reanchored"`。节点看到它就置一个标志,随这一帧传给膨胀率估计器(§0.4.2),让估计器跳过框跳变之后的沉降时间。这一帧没能送到估计器时,标志留给之后被接受的第一帧;带标记的这一帧自己没有可用的框时,标志随之丢弃,这只在开了雷达时才会发生。

#### 0.4.2 膨胀率估计器

类名是 `EtaSlopeEstimator`。它对框尺寸的对数做局部的最小二乘抛物线拟合,取斜率。节点里只有这一个 η 估计器:旧的尺寸 Kalman 滤波 `EtaFilter` 和选它的参数 `leso.eta_estimator` 已于 2026-12-28 删除(P15)。

**输入。** 每一帧的原始宽 `w = size_x` 和高 `h = size_y`,缺高时用宽。尺寸取几何平均 `size = √(w·h)`,单位是像素,不乘也不除焦距。存下来的量是 `y = ln(size)` 和这一帧的时间戳。

**帧的接纳。** 以下四种帧被丢弃,估计器的状态不变:时间戳早于已存最新帧的;宽或高不超过 1 px 的;尺寸或时间戳不是有限数的;与最新帧相隔不到 0.12 个帧周期的,即 4 ms 以内的重放帧。

**窗口。** 框在增长时,窗长取 `clamp(eta_window_gain / η, eta_window_min, eta_window_max)`,剖面下是 0.3–1.5 s,`gain` 为 0.4 s,η 越大窗越短。这里的“在增长”指上一次拟合的斜率为正,并且没有在减速:拟合预期每帧增长 2% 以上而这一帧不到它的一半,或者这一帧缩小了 3% 以上,都算减速。框不增长或者在减速时,窗长保持上一次的值:按 η = 0 去算会跳到最长的窗,把飞过目标之前的增长也拟合进去。第一次拟合之前和一次跳过之后用 `η_start = 0.15` 代替 η。窗口不会越过最后一次丢帧之后的第一帧。存下来的跨度不到 `eta_window_min` 时不做拟合。

**拟合。** 对窗内未被门控的帧拟合 `y = a + b·x + c·x²`,`x = (t − t_ref)/窗长 ∈ [−1, 0]`,`t_ref` 是参与拟合的最新一帧的时间戳。至少要 5 帧,一次跳过之后的第一次拟合要 7 帧。参与拟合的点不少于 7 个时,拟合之后做一轮稳健剔除:残差超过 `max(eta_reject_sigma × 1.4826 × MAD, 0.004)` 的点被丢掉,剩余的点在 5 个以上时重新拟合。只有 5 或 6 个点的拟合原样采用。

**从斜率到 η。** 抛物线在最新帧处的斜率 `s = b/窗长` 是跟踪器滤波之后的尺寸的斜率。跟踪器对框尺寸做了一阶滤波(时间常数记为 τ,取 `leso.eta_size_tau`,默认 0.10 s),所以要先把它撤销:

```
D     = 1/30 s                                  帧周期,编译期常量
g     = e^(−clamp(s, −0.9/τ, 60/D) · D)
level = clamp(1 + (τ/D)·(1 − g), 0.5, 1 + τ/D)
K     = level / (τ · g)
B     = max(K − u, 2·√(K·s))                    u = (a_world · ê_R) / Vc_own
η     = 2·K·s / (B + √(B² − 4·K·s))             取 η² − (K − u)·η + K·s = 0 较小的那个根;B 只是把它写成这个形式的中间量,下限 2·√(K·s) 让根总是存在
```

`s ≤ 0`(框在缩小)时直接取 `η = s`。结果被夹在 `[0, 20]`。τ 设为 0 时不撤销。这个公式按 30 Hz 的帧周期计算,不是按实际的帧间隔。

**门控。** 每一帧先对照上一次拟合外推到这一帧时刻的预测值。偏差超过下面四个量的最大值时,这一帧被标记,不进入拟合:

```
max( 0.03,                        gate_min,ln 尺寸
     1.0 × η × D,                 gate_grow × η × 帧周期
     3 px / size,                 gate_px / 尺寸
     1.1 × 丢帧不确定度 )         只在交付的帧数比应有的少时才有这一项
```

连续至少 4 帧被标记、偏差同号,并且互相一致(或者跳变之后仍按原来速率的 25% 到 175% 继续增长,另加每帧 0.02 的余量),而且距上一次台阶已满 0.3 s,才判定为框的尺寸跳了一个台阶(跟踪器换了框,或者框越过了目标的一部分),做一次**重锚定**:离得远时(`η × 0.4 s ≤ 0.15`)直接跳过 0.4 s 的沉降时间;离得近时把这一串帧放回拟合,并把更早的帧整体平移到新的尺寸水平上。

不是台阶的情况分两种。偏差在拟合下方或者正负混杂(例如已经飞过目标,或者框不再增大)时,把这些帧放回拟合;其中连续两帧不增长并且都在拟合下方的,第 2 帧就放回,并记为“框已停止”,此后门控暂停,直到有一帧重新与拟合一致。偏差在拟合上方但不像台阶时(渐变,或者拟合已经过期),这些帧继续搁置,满 12 帧才放回。门控的这些阈值和帧数都是代码里的常量(`EtaSlopeConfig` 的结构体默认值、`EtaSlopeEstimator` 的类常量和函数里写死的数),不是节点参数。

**跟踪器重初始化的标记。** 带 `reanchored` 标记的帧到达时,如果手头有一次拟合并且离得足够远(条件同上面的“离得远”),估计器进入同样的沉降跳过;跳过的帧不存,上一次的拟合继续外推。跳过结束后的第一次拟合要 7 帧,并且门控在这次拟合做成之前不动作。

**丢帧。** 相邻两帧相隔达到 2.5 个帧周期,约 83 ms,就算一次中断。中断前后的帧不放在同一个拟合里。

**外推到当前时刻。** 拟合给出的是最新一帧时刻的 η。控制拍上用的是把它推到当前时刻的值,规律是 `dη/dt = η² + u·η`,`u = (a_world · ê_R)/Vc_own`(`|Vc_own|` 不超过 1 m/s 时取 0)。下面的 `e0` 是最新拟合帧处的膨胀率,按同一个 `u` 撤销尺寸滤波之后得到的值:

```
dt = clamp(t − t_fit, 0, eta_carry_max)                     eta_carry_max 默认 0.5 s
η(t) = e0 · g / (1 − e0 · (g − 1)/u)              u ≠ 0;g = e^(u·dt)
η(t) = e0 / (1 − e0 · dt)                         u = 0
```

超过 `eta_carry_max` 之后外推的时间不再增长,η 冻结在 `eta_carry_max` 那一刻的值上;这时 §0.4.3 的距离判为过期。`t_go = 1/η`。

**旧的 Kalman 滤波(已删除)。** `EtaFilter` 曾是 `[ξ, η]` 的对数域 Kalman 滤波,预测用 `η̇ = η²`,输入是最近 5 帧框宽的中值除以焦距,输出夹在 `[0.25, 10]`,由 `leso.eta_q`、`leso.eta_sigma_frac`、`leso.eta_r_floor` 调节。2026-11-30 起它只作兼容选项(`leso.eta_estimator: kalman`),结果作诊断量 `eta_legacy` 输出;2026-12-28 连同这三个参数一起删除(P15),调试数组里它的位置(下标 75)现在是 NaN。

**诊断量。** `LesoOutput` 里与它有关的量:`eta`(外推到当前的值)、`eta_meas`(最新一帧处的拟合值)、`eta_slope_raw`(撤销滤波之前的斜率)、`eta_window`、`eta_fit_sigma`(拟合的均方根残差)、`eta_fit_n`、`eta_fit_age`、`eta_gate_frames`、`eta_gate_reanchors`、`eta_gate_releases`、`eta_tracker_reinits`。

#### 0.4.3 尺度无关距离

`R_sf = Vc_own / η` 在 `LesoStack::updateRange` 里形成,每个控制拍运行一次。节点在观测器初始化之后才调用 `step`,所以发射隔离期里它不运行。

**什么时候量测。** 下面四个条件同时成立时,这一拍记一次量测:

- 不在发射隔离期内;
- 拟合是新鲜的,即最新拟合帧距现在不超过 `leso.eta_carry_max`(0.5 s);
- η 是有限数并且大于 0;
- `Vc_own ≥ 6 m/s`。这个下限是 `LesoParams::vc_own_floor` 的结构体默认值,不是节点参数,yaml 里调不了:再低时 `R_sf` 是两个小量之比。

**平滑。** 原始的商 `R_raw = Vc_own / η` 噪声大,头几次拟合能差 2–4 倍,所以不直接使用。做法如下:

```
X(t) = ∫ max(Vc_own, 0) dt                       观测器初始化以来本机沿视线靠近的位移,每拍累加;Vc_own 为负或不是有限数时按 0 计
量测拍:  把 R_raw + X(t) 存进一个 128 项的环
R_sf    = max( 中位数 − X(t), 0 )
          中位数取环里最近 range_window_s(0.6 s)内的样本;不足 5 个时直接用最新的一个;偶数个取中间两个的平均
```

目标没有径向运动时,`R + X` 是常数,所以中位数能剔掉离群值而不给接近引入滞后。目标自身有径向运动时,`R + X` 会漂移,中位数对这种漂移滞后半个窗。

**拟合过期时。** 拟合超过 `eta_carry_max` 没有更新时,不再往环里存样本,但 `X(t)` 继续增长,于是 `R_sf` 按本机闭合速度继续推算,不需要单独的分支。

**两个标志。** `range_valid` 在第一次量测时变成真,之后只有 `reset()` 能清除它;`range_measured` 说明这一拍的 `R_sf` 是否基于新鲜的拟合。

用途,以及 `R_sf` 不是什么,见 [leso.md](leso.md) §2.4。

#### 0.4.4 观测器

方位和高低各有一个 `MultiRateLESO3`,状态是 `[x1, x2, x3] = [λ, λ̇, d̂]`。下面带数值的常量,除了 `innov_gate`(节点参数 `leso.innov_gate`,声明默认值 0.35 rad)之外,都不是节点参数。一部分是 `LesoChannelConfig` 的字段:`ω_o`、`d_max`、`x2` 的钳位、`x3` 的弛豫、断流的判据、噪声调速器的三个量、软复位的帧数。其余是 `visionUpdate` 里写死的字面量:复位的间隔、回推和外推的上限、新息门的 σ 和下限、帧间隔的钳位、`x3` 的衰减和每帧的跳变帽。

**预测。** 每个控制拍做一步,已知输入是本机加速度在该通道法向上的投影:

```
x1 ← x1 + x2·dt
x2 ← clamp(x2 + (x3 − b0·a_M⊥)·dt, ±3)
x3 ← clamp(x3 + dx3·dt, ±d_max)                 dx3 = −x3/1.5,只在视觉年龄超过 1 s 之后;否则为 0
把 {t0, dt, u = b0·a_M⊥, x0} 存进一个 64 拍的历史环
```

`dt` 由节点给出,夹在 1–50 ms。两个通道的投影用的是预测之前的视线基底。长时间丢帧时,`x3` 以 1.5 s 的时间常数衰减到 0。

**校正。** 每一帧做一次,位置在量测的时刻:

```
入口      未初始化 → 复位到测量值;gap ≤ 0 → 丢弃这一帧;gap > 0.3 s → 复位到测量值
          gap = 这一帧的时间戳 − 上一帧被接受的时间戳
历元状态  在历史环里找到量测时刻所在的那一拍,从那一拍的开头(或同一拍里更早的一次校正点)按 Euler 推进到量测时刻
          量测时刻早于历史环 → 二阶回推,回推量不超过 0.2 s
          量测时刻晚于当前状态 → x1 按 x2 外推,不超过 0.05 s
e         = wrap(λ_meas − x1(量测时刻))
gate      = min( max(10·√(0.0015² + x2²·gap²), 0.05), innov_gate )  innov_gate = 0.35 rad
拒帧      |e| > gate 时:连续被拒不满 3 帧,状态不动,这一帧算被拒
          第 3 帧:在历元处复位为 (λ_meas, 0, 0),然后继续往下
接受      gap > 0.067 s 时先做 x3 ← x3·e^(−gap/0.5)
          gain_scale = clamp(0.02 / EMA(|e|), 0.15, 1)              EMA 的时间常数 0.5 s
          T = clamp(gap, 0.005, 0.3);m = e^(−ω_o·T)
          K = gain_scale · [ 1 − m³,  3·(1−m)²·(1+m)/(2T),  (1−m)³/T² ]
          x1 ← x1 + K1·e
          x2 ← clamp(clamp(x2 + K2·e, x2 ± 0.35), ±3)
          x3 ← clamp(clamp(x3 + K3·e, x3 ± 1.5), ±d_max)
回放      用历史环里存下的输入,把历元处的状态重新推进到当前时刻
```

三个增益把离散误差的全部特征值都放在 `m` 上,对任意帧间隔都稳定。新息门是 10 倍的 √(σ² + (x2·gap)²):σ 取 0.0015 rad,后一项是按原始间隔预测的 `x2` 漂移。下限 0.05 rad,上限 `innov_gate`。噪声调速器在新息变大时把增益降到最低 0.15 倍。每帧的跳变帽限制 `x2` 每帧最多变 0.35 rad/s,`x3` 最多变 1.5 rad/s²。

**前置滤波。** 量测角先进一个 5 点的 Hampel 滤波:与窗内中位数的偏差超过 `max(3.5 × 1.4826 × MAD, 0.03 rad)` 时用中位数代替,否则直通。复位后的前 4 帧不滤波,因为窗口还没有填满。每个通道吃自己那一路经过这个滤波的角。一帧只要被任一通道拒绝,这一帧就算被拒;另一个通道已经做过的更新保留。

**发射隔离期。** `leso.quarantine_s`(剖面 2.5 s)是任务起点之后的一段时间。这段时间里 `visionUpdate` 只记下视线角,不更新两个角度通道,也不做 Hampel 滤波,只把框的宽高交给膨胀率估计器。这样隔离期结束时拟合不必从头开始:估计器已经吃过隔离期里的帧,它只保留最近 1.7 s 的帧。隔离期里两个通道还没有接受过任何一帧,观测器算作未初始化,节点不调用 `step`,`LesoInput` 保持未激活,控制器走 leso.md §3.2 时间线里的隔离期横向律。`quarantine_s` 为 0 时没有隔离期。

**复位。** 任务开始时节点调用 `reset(t, from_rest)`,`from_rest` 在地面发射和静止起步时为真。它重建两个通道和 η 估计器,清空距离和全部窗口。`from_rest` 为真的唯一作用是把方位通道权限的两个下限换成 `leso.ground_launch_att_floor_az` 和 `leso.ground_launch_atten_floor_az`,直到下一次复位。这两个下限只作用于方位通道。剖面里它们都是 1.0,所以从静止起飞时方位通道的权限斜坡和近距衰减都不起作用,只剩断流衰减;高低通道不吃这两个下限,仍然走它自己的权限斜坡(§0.4.5 的 `att_el`)。

**`d̂` 的去向。** `x3` 让 `λ̇` 的估计不带偏,它不直接进指令:`leso.d_ff_gain` 的默认值和剖面值都是 0,尺度无关 APN 偏置 `leso.apn_kr` 在剖面里也是 0。

#### 0.4.5 通道指令律

两个通道用同一个函数 `LesoStack::channelCmd`,输入是观测器的 `λ̇` 和 `d̂`、η、`b0`、`Vc_own`,以及一个因子。

```
x2_f   = EMA(x2, x2_ctrl_tau)                                控制侧的 λ̇
|x2_f| < x2_deadband 时 x2_f = 0
N_eff  = N − (N − N_low)·clamp( (|x2_f| − N_ldot_lo) / (N_ldot_hi − N_ldot_lo), 0, 1 )
Vc_pn  = max(Vc_own, 6)                                      6 是 vc_own_floor,§0.4.3 已说明
a_pn   = N_eff · Vc_pn · x2_f
a_dff  = b0 > b0_ff_gate ? clamp(d_ff_gain · d̂ / b0, ±a_ff_max) : 0          默认关闭
a_sm   = k_nl · tanh(x2_f / delta_nl)                        平滑滑模项
a      = clamp( (a_pn + a_dff + a_sm) · scale, ±a_lat_max )
         方位通道 scale = cos(el);az_zenith_cos2 为 true 时是 cos²(el)。高低通道 scale = 1
a_az   = a · att                                             方位通道
a_el   = a · att_el                                          高低通道
```

剖面下 `N` 从 5.0 在 `|λ̇|` 的 0.4–1.0 rad/s 之间降到 `N_low = 4.0`,`a_lat_max` 是 18 m/s²,`az_zenith_cos2` 是 false。

**钳位与因子的顺序。** 方位通道的指令是水平的法向指令,视线仰角越大,同样的本机横向加速度对应的视线角速度越大,所以要乘一个 `cos(el)`。这个因子在钳位之内:上限是 `a_lat_max` 本身,与仰角无关;不饱和时指令等于需求乘 `cos(el)`。2026-12-21 之前钳位在因子之前,仰角 60° 时上限只剩 9 m/s²。高低通道的指令是沿 `ê_el` 的法向指令,不加因子,它的垂直分量是 `a_el·cos(el)`。

**权限衰减。** 钳位之后再乘三个系数:

```
η_ema      ← η_ema + clamp(dt / att_eta_tau, 0, 1)·(η − η_ema)
att_far    = 0.15 + 0.85·clamp(η_ema / att_eta_on, 0, 1)                  远处权限小
att_stale  = e^( −max(视觉年龄 − stale_taper_s, 0) / 1.0 )                断流之后衰减;1.0 s 是结构体默认值
att_eta_az = η > eta_atten_lo ?
               clamp( (eta_atten_hi − η) / (eta_atten_hi − eta_atten_lo), max(atten_floor, floor_close), 1 ) : 1
att        = att_eta_az · att_stale · max(att_far, floor_far)             方位通道
att_el     = att_stale · att_far                                          高低通道
```

- `att_far` 是权限斜坡:远处 η 小,指令的权限只有 0.15,随 η 的 EMA 升到 1。这样限制的理由是发射和翻滚段的检测最不可靠,导引还没有稳定时就给满权限,姿态会来回猛打;η 先经过 EMA 再进斜坡,是为了让这个门稳定。
- `att_stale` 在视觉断流 1.5 s 之后按 1 s 的时间常数衰减。
- `att_eta_az` 是近距衰减,只作用于方位通道:η 在 1–3 之间线性降到 `atten_floor`(0.4)。
- `floor_far` 和 `floor_close` 一般是 0.15 和 0.4;从静止起飞时换成 §0.4.4 说的两个下限。近距衰减的下限取 `atten_floor` 与 `floor_close` 的较大者,所以 `leso.ground_launch_atten_floor_az` 只能把下限往上提。

**另外两个可选的项。** 尺度无关 APN 偏置在 `apn_kr > 0` 且 `η_ema ≥ sft_eta_on`(`sft_eta_on` 同时是它的门限)时加上 `clamp(0.5·N_eff·apn_kr·R̂·d_eff, ±apn_a_max)`,其中 `R̂ = Vc_pn/η`,`d_eff = clamp(d̂ − 2η·x2_f, ±4)`。剖面里 `apn_kr` 是 0。尺度无关终端减速(SFT)在 `sft_enable` 为真、`η_ema ≥ sft_eta_on`、并且 `R_sf` 进入过 `sft_range_on` 之后接替轴向律,剖面里也是关的。

#### 0.4.6 控制器集成

观测器的输出通过 `LesoInput` 这个结构进入 `AdvancedHybridController::compute_control`。它默认构造时是未激活的(观测器还没有输出:第一帧之前,或隔离期里),这时横向走方位角率律、垂直走级联高度跟踪,其余尾段与观测器激活时相同。结构里没有选择后端的字段(2026-12-28 之前有 `backend`,随第二后端删除)。

**`LesoInput` 的内容。** 节点在每个控制拍上填写:

| 字段 | 来源与含义 |
|---|---|
| `active` | 观测器的输出有效:隔离期已过,并且之后已有至少一帧被两个通道接受 |
| `a_az`、`a_el` | 两个通道的指令(§0.4.5) |
| `lam_el` | 观测器的视线仰角 |
| `vc_own` | 本机闭合速度 |
| `range_valid` | 上一拍的 `range_valid` |
| `pn_n` | `leso.N`:从静止起步的任务在隔离期里的方位角率律用它,接管时增益不跳变 |
| `vertical_pn` | `leso.vertical_pn` 为真,并且最近一帧在 0.3 s 内被两个通道接受 |
| `el_along_los`、`a_el_max` | `leso.el_along_los`;沿视线分量的上限取 `leso.a_lat_max` |
| `el_term_max` | `leso.el_term_max`,附加垂直项的上限 |
| `yaw_rate_ff` | 方位通道的 `λ̇` 乘 `leso.yaw_ff_gain`,经 `yaw_ff_tau` 的 EMA,再夹到 `±yaw_ff_max` |
| `sft_active`、`a_R_tau` | 尺度无关终端减速的状态与轴向指令 |

**距离的两个导出量。** 控制器里由 `range_valid` 导出两个量,它们决定所有距离键控的门:

```
range_known = leso.range_valid
r_gate      = range_known ? |r| : ∞
```

`r` 是控制器收到的相对矢量(`compute_control` 的参数 `r_est`),即 §0.4.7 表里的 `r_guid`:观测器方位乘 `R_sf`。

距离未知时 `r_gate` 是无穷大,每个距离门都不动作,相当于目标在很远的地方。节点交进来的相对矢量在距离未知时幅值是 1e4,但各个门读的是 `range_known` 这个标志,不是幅值。

**横向。** 观测器接管后,横向指令是 `att_lat · att_bank · a_az`,沿视线水平方向的法向。`att_bank` 按机体坡度衰减横向权限(`a_lat_bank_start_deg` / `a_lat_bank_end_deg`,剖面 45/60),`att_lat` 按低头俯仰衰减(`a_lat_tilt_start_deg` / `a_lat_tilt_end_deg`,65/85)。观测器接管后不再叠加方位角率律和它的几何 APN:几何 APN 重建的目标横向加速度,观测器的 `x3` 也重建了,两者同时运行会重复计入。

**观测器接管之前的横向律(方位角率律)。** 它只在观测器还没有输出时运行(第一帧之前、发射隔离期),所以手头没有尺度无关距离(距离在观测器的 `step` 里形成,观测器一有输出它就停),导航比不随距离调度,也没有近距横向衰减:

```
λ̇        = 节点对实测视线方位率的 EMA(地面发射的隔离期里再过 launch.los_rate_tau 的 EMA);|λ̇| < 0.02 rad/s 时取 0
N_eff    = 2.0(代码常量 kQuarantineN);从静止起步的任务(controller.ground_launch_pn)取 leso.N(LesoInput::pn_n)
v_pn     = min(v_des, v_pn_ref);从静止起步的任务取 min(v_des, max(v_pn_ref, 本机速度在视线方位上的水平投影))
a_lat    = sign(λ̇) · N_eff · v_pn · min(|λ̇|, 1.0) · att_lat · att_bank
APN      = K_apn · att_lat · att_bank · a_t_perp,只在 K_apn_max_range = 0 时可能接入(r_gate 为无穷大时门不开)
           a_t_perp = 距离 × d(λ̇)/dt 的 EMA + 2·λ̇·v_fwd + 本机侧向加速度的 EMA,距离项在没有距离时取 0
```

从静止起步(`controller.ground_launch_pn`:地面发射,或 `controller.standing_start` 的悬停交接)与空中任务在律上的差别只有导航比和速度两项;地面发射另受 `launch.lateral_rate_max`、`launch.los_rate_tau`、`launch.yaw_rate_max` 三个指向设置的约束(§0.4.7)。观测性抖振已删除(2026-12-21 起不运行,2026-12-28 连参数一起删除)。

**轴向速度律。** 以下各条按顺序作用于 `v_des_eff`,它的初值是 `controller.v_des`:

| 顺序 | 律 | 公式与条件 | 剖面值 |
|---|---|---|---|
| 1 | 转弯半径限速 | `min(v_des_eff, factor·√(g·tan(倾角帽)·R_ema))`,只在距离已知时。`R_ema` 是距离的 EMA,时间常数 `range_smooth_tc`;倾角帽在 `R_ema < terminal_tilt_range` 时取终端值 | factor 1.0,倾角 65° / 68°,30 m,EMA 0.3 s |
| 1′ | 隔离封顶 | 距离未知时 `min(v_des_eff, quarantine_speed_ceiling)` 代替上一条 | 20 m/s |
| 2 | 图像限速 | `min(v_des_eff, max(visual_speed_floor, visual_speed_slope·R))`,只在距离已知时。`R` 是没有平滑的距离 | 斜率 1.4554 (m/s)/m,地板 11 m/s |
| 3 | 终端速度地板 | `R ≤ terminal_speed_range` 且 \|λ̇\| ≤ `terminal_speed_los_rate_threshold` 时 `v_des_eff` 不低于 `terminal_speed_floor`,也不超过 `v_des` | 44 m,0.6 rad/s,30 m/s |
| 4 | 垂直到达轴向限速 | `R < terminal_arrival_range`、\|dz\| > 0.5 m 且 `r_xy > 0.5 m` 时 `v_des_eff = max(min(v_des_eff, cap), arrival_axial_floor)`,`cap = arrival_axial_margin · max(\|v_z\|, 2)·r_xy/\|dz\|`。裕度为 0 时关闭 | 35 m,裕度 0(剖面里关,见 P12),下限 4 m/s |

第 3 条里的 `λ̇` 是节点对实测视线方位率的 EMA,不是观测器的 `x2`。第 4 条还要求 `terminal_arrival_margin` 和 `terminal_arrival_range` 都大于 0。它的意思是:闭合速度不要超过“按现在实现的爬升率,能在到达之前把高度差爬完”的那个值。视线平缓时 `r_xy/|dz|` 很大,它不起作用。

速度需求变成加速度指令:`a_fwd = K_fwd·(v_des_eff − v_fwd)`,带死区 `axial_deadband` 和速率限幅 `axial_jerk_max`,沿视线的水平方向。`v_fwd` 是本机速度在光轴方位上的投影,但有下限,分三档:隔离期里不低于 `0.88·v_des_eff`;之后,方位角率律里按几何 APN 重建的目标横向加速度的 EMA(`atp_ema_`)的绝对值超过 0.5 m/s² 时仍然是 0.88,否则横向运动的目标(`v_⊥ > 1 m/s`)取 0.82,其余取 0.8;剖面用 `controller.axial_speed_floor_frac` 把三档换成单一取值 0.9(P12)。`atp_ema_` 只在方位角率律里更新,观测器接管之后就冻结在隔离期结束时的值;隔离期里没有距离,它只剩 `2·λ̇·v_fwd` 和本机侧向加速度两项,这里的 `v_fwd` 是没有下限的那个。高于下限的刹车不受这个下限影响。目标轴向速度前馈(需要估计器的相对速度)已删除。

按剖面的值,转弯半径限速是 `4.59·√R`(30 m 以外)和 `4.93·√R`(30 m 以内):100 m 处 45.9 m/s,54 m 处 33.7 m/s,34 m 处 26.7 m/s。`v_des` 是 30,所以它只在约 43 m 以内起作用。图像限速是 1.4554·R,地板 11 m/s,它在 9.9 m 以外都高于转弯半径限速,所以按剖面的值它不起作用,是留给转弯半径系数调小或图像斜率调大时的第二道限速。44 m 以内只要 \|λ̇\| 不超过 0.6 rad/s,速度需求被终端速度地板托在 30 m/s,也就是 `v_des`。

**垂直。** `leso.vertical_pn` 为真时,高低通道就是垂直律,原来的级联高度跟踪不飞,只保持状态以便交回:

```
陡仰角爬升下限   目标在上方(dz > 0)且 λ_el ≥ vertical_floor_el_deg 时,a_el < 0 的指令取 0
速率限幅         (`el_along_los` 为真时)a_el 的变化率不超过 a_z_slew / max(cos(λ_el), 0.5),垂直部分与沿视线分量用同一个限幅后的 a_el
a_z              = clamp(a_el · cos(λ_el), ±a_z_limit),再受 a_z_slew 的速率限幅
沿视线分量       a_along = clamp(−a_el · sin(λ_el), ±a_lat_max),加在水平指令上,沿视线的水平方向,向前为正
```

`el_along_los` 为假时没有 a_el 那一级速率限幅,只剩 `a_z` 的。

一条沿 `ê_el` 的法向指令分解成垂直部分 `a_el·cos(el)` 和沿视线部分 `−a_el·sin(el)`:目标在上方时,向上的法向指令同时是一份沿视线的刹车。沿视线分量向后的那一半在低头俯仰(机头向下)超过约 49° 时被扣住不发,迟滞回线是 sin(俯仰) 的 0.75 / 0.70,约 48.6° / 44.4°;抬头时不触发这道门;它实际能发出多少还受云台窗口下限的约束(本节末尾)。

爬升下限解决的失效是:目标在头顶附近绕行时,视线的角速度会短时间变负,高低通道的指令顶到 `-a_lat_max`,而载具还在目标下方 10–30 m,于是爬升衰减,到靶时偏低。

`vertical_pn` 为假时垂直律是原来的级联高度跟踪:高度差乘 `K_dz` 得到爬升率需求,再乘 `K_az` 得到 `a_z`。观测器还没有输出时(隔离期)只有级联。参数为假、或者最近一帧已经超过 0.3 s 没有被接受时,级联之外高低通道还在终端段(`R < terminal_tilt_range`)内作为一个附加项加进 `a_z`,上限是 `el_term_max`,按 `(terminal_tilt_range − R)/terminal_tilt_range` 斜坡引入。

**推力矢量与油门。** 水平指令加上沿视线分量得到水平加速度,与 `a_z + g` 一起构成推力方向。倾角帽在 `R < terminal_tilt_range` 时从 65° 放宽到 68°。云台窗口下限 `gimbal.gimbal_window_min_deg`(45°,P12)限制抬头的程度,使目标留在画面下沿以上,这也限制了抬头刹车能发出多少。油门取自实际的姿态:`clamp((a_z + g)/cos(实际倾角), 2, 50)`,再加推力轴阻力前馈 `axis_drag_coeff·v_up·|v_up|`(P13)。尾段里还有几样本文不展开的机制:目标贴到画面上沿或下沿时对 `a_z` 的重新居中覆盖(最多 8 m/s²,只改油门)、深俯仰时的推力方位预算、姿态参考的 EMA 与限速。

**航向。** `ω_z += K_yaw·(方位误差)`。`leso.yaw_ff_gain` 大于 0 时再加上成形后的 `λ̇_az` 前馈;剖面里增益是 0,航向是纯比例的。`controller.max_yaw_rate` 限制航向速率。

**相机方位保持(可选,剖面里关;P16)。** `controller.yaw_hold_rate_max` 大于 0 且观测器已接管时,航向误差律取过限幅之后,再把两项加到机体角速率上:倾斜通道自身的指令旋转经俯仰关节给相机方位的摆动 `s`(`cameraAzimuthRate`,与隔离期那条补偿同一个式子),份额 `controller.yaw_hold_twist_frac` 以绕推力轴的旋转去抵(Tikhonov,预算钳位),其余在 `(1 − 份额) × 预算` 内以绕世界竖直的旋转去抵、超出预算的线性退让到三倍处。`controller.lateral_rate_max` 大于 0 时另把接管后横向倾角参考的限速压到这个值。三个都是 0 时新代码一行都不执行。律、代价与实飞证据见 [so3_decoupled_implementation.md](so3_decoupled_implementation.md)。

**输出。** 推力和三轴机体角速率,经 `apm_bridge` 送到飞控。

#### 0.4.7 节点集成

**节点的启动。** `launch/launch_interceptor.py` 以 `config/interceptor_params.yaml`(yaml 键 `interceptor_node:`)启动 `interceptor_node`(`src/interceptor_node.{h,cpp}`);launch 参数 `parameters`(默认打包的 `config/interceptor_params.yaml`)、`use_simulation`(为真时把 `imu_bias` 置零)、`use_radar`、`radar_reintercept_enable`、`extra_params`(`k=v,...` 的节点参数覆盖)。节点只有这一个导引,没有选择后端的参数(2026-12-28 之前是 `guidance.backend`)。`[LESO-CFG]` 日志行在加载参数时打印。

**导引状态块。** 控制定时器里 `[guidance-state:begin]` 到 `[guidance-state:end]` 之间的代码决定导引读到的目标相对状态:

| 量 | 观测器有效时 | 观测器没有输出时(隔离期) |
|---|---|---|
| 方位和高低 | 观测器两个通道的状态,即上一拍的值 | 最近一帧的实测视线角,按实测角率外推到当前 |
| 距离 | 节点自己的规则(捕获、重开检测、COAST 的最后有效距离)读上一拍的 `R_sf`,`range_valid` 为真时钳到 0 也是 0,否则读 `leso::kRangeUnknown`(1e4)。交给控制器的是另一组名字:距离为正时就是这个值,否则是沿视线的 1e4(`range_known_ctrl = range_valid_guid && range_guid > 0.0`,P15 的距离规则;终端到达律会除以 0) | 同左,即 1e4 |
| 闭合速度 | `max(上一拍的 Vc_own, 0)`,用来给捕获后的刹车播种 | 同左 |

导引只从这个块读目标的相对状态;块后面的部分、控制器和栈里没有任何别的来源。

**`step` 的调用。** 节点先算 `Vc_own = own_vel · ê_R(上一拍的 λ_az, λ_el)`,再调用 `leso_.step(t, dt, a_world, v_des, Vc_own)`。任务里的第一次 `step` 没有上一拍,这时用当拍导引读到的方位,也就是实测视线。`dt` 夹在 1–50 ms。观测器初始化之后才调用。

**捕获与终端。** 捕获在下面三种情况之一下锁定,前提是本次任务已经有过视觉帧,并且导引缓存有效:距离小于 `controller.capture_range`(0.5 m);视线方位偏离光轴超过 90°,并且最近一次有框时的距离小于 12 m;距离比视觉确认过的最小距离又远出 8 m 以上,而那个最小距离小于 15 m。`R_sf` 在擦过目标时会跳变,所以第三种情况有两道保护:

- 穿越检测不用像素门限。框在 1 s 内长到 1.8 倍以上时(`terminal_vision_range_grown`),把当时的距离记为已经到达过的最小距离;
- “距离又变远”要持续 0.4 s 才算数(`reopen_persisted`),否则擦过时 `R_sf` 的短时跳变会让任务提前 0.3–0.4 s 结束。

捕获之后载具刹车到悬停。末段没有框时(`last_good_range < 12 m`)先保持最后的指令 1.5 s,再把推力轴转回竖直。

**雷达中段(可选,剖面里关)。** `radar.enable` 为真时,外部雷达把目标和拦截器各报成一帧世界系 `nav_msgs/Odometry`。节点把一对时间戳相差不超过 `radar.pair_window` 的量测作差、按量测的相对速度外推到当前(`radar.max_delay_comp` 封顶),再按 `radar.yaw_offset_deg` 和在线估得的相机-雷达方位差旋转到导引的世界系,从它读四样东西,全是估计器出现之前就有的那几样(P15 删掉了读估计器宽度的交接):

- 视觉没有交付时(`radar.vision_lost_timeout`),雷达的视线角和由量测相对速度算出的角率(EMA 0.3)填进导引缓存,状态进 `BLIND_FLIGHT`;
- 视觉锁定之前,每个带框的消息先过方位门控 `bbox_matches_radar`:`handover_max_bearing_err` 加上按目标横向速度和雷达时延放宽的一项(`radar.motion_gate_factor`),偏差过大的框不进导引;锁定之后视觉说了算;
- 连续 `radar.handover_frames` 个通过门控的帧、且跨时不少于 `radar.lock_min_duration`,才算视觉锁定(`[HANDOVER]` 日志);之后视觉丢失超过 `vision_lost_timeout` 时雷达重新接管;
- 拦截器自己的雷达速度对本机积分速度做慢速修正(`radar.own_vel_aiding`,时间常数 `radar.own_vel_tc`)——它就是观测器的闭合速度,长时间等待飞控时不再无界漂移。

终端段丢掉目标(不是干净命中,`radar.reintercept_kill_range`)且雷达又看到目标回到 `radar.reintercept_min_range` 之外时,`radar.reintercept_enable` 允许再拦截,至多 `radar.reintercept_max` 次。导引的距离从来不是雷达的:距离门和捕获逻辑只读观测器的 `R_sf`。这一套只在 ROS harness 上跑过,没有在 AirSim 或真机上飞过。

**调试数组。** `leso.debug_topic` 不为空时,节点在每个控制拍上发布 90 个值的数组。剖面没有设这个键,声明默认值是空,也就是不发布;仿真任务脚本写 `/fpv/leso/debug`。各段的含义:

| 下标 | 内容 |
|---|---|
| 0 | 时间,IMU 时钟 |
| 1–26 | 观测器输出:`λ_az`、`λ_el`、`x2_az`、`d_az`、`x2_el`、`d_el`、控制侧的两个 `x2_f`、`η`、`η_ema`、`b0`、`a_az`、`a_el`、`att`、SFT 标志、`a_R_tau`、`Vc_own`、`R_sf`、两个新息、两个增益系数、喂进去的角及其时间戳和接受标志 |
| 27–30 | 最近的实测视线角、它的时间戳、传输时延 |
| 31–33 | 交给控制器的相对矢量 `r_guid` |
| 34–40 | NaN(2026-12-28 之前是 IMM-UKF 的速度、加速度和宽度;位置保留,使后面的下标不动) |
| 41–49 | 本机速度、`a_world`、陀螺 |
| 50–64 | 视线角率的 EMA、有没有框、框尺寸、导引读到的距离和方位、光轴方位与误差、光轴高低角、姿态、`v_z`、轴向速度、任务时间 |
| 65–68 | 指令:推力和三轴角速率 |
| 69–73 | 控制器的诊断量:`a_fwd`、`v_des_eff`、钳位前后的前倾角、超出云台窗口的量 |
| 74–89 | η 的诊断量(§0.4.2;下标 75 是 NaN,2026-12-28 之前是旧 Kalman 滤波的膨胀率)、`R_raw`、`t_go`、`range_valid`、`range_measured`、方位的来源(88:1 观测器状态,0 实测视线)、拟合是否存在 |

观测器没有输出之前,1–26 和 74–89 里的大部分是 NaN。记录器 `tools/airsim_diag/recorder.py` 按位置命名这些值,所以数量和位置不随值的来源删除而变。

**`[LESO-CFG]` 日志行。** 节点加载参数时打印全部 `leso.*` 的主要值、η 估计器的配置、速度律的五个值(`Rwin`、`imgFloor`、`launchV`、`termR`、`imgSlope`;2026-12-28 `imgFloor=` 加在 `launchV=` 之前,`etaEst=` 删除)、地面发射隔离期的五个设置、`hold=<预算>/<份额> lat=<限速>`(P16 的三个参数,在 `cap=` 之前)和尾部的 `axLos=`、`axFrac=`、`drg=`。核对一次飞行实际生效的参数时看这一行。节点另每 100 ms 记一行 `hold swing= sens= twist= world= fade= lat=`(保持的逐拍量;不能作用的拍 swing 为 nan;P16)。

**MISSION 云台指令(P17;2026-12-30 起主剖面里开着)。** `gimbal.command_enable` 为真时,节点在控制定时器自己的提前返回之后,到达那里的每一拍发布一帧 `quadrotor_msgs/msg/GimbalCommand`(话题 `topics.gimbal_command`);捕获后的刹车保持和末段丢框(COAST、LEVELHOLD)在观测器的 `step` 之前返回,那里的拍发无效指令,桥自己的律接手相机。它是一个关节速率:相机绕图像左轴(关节轴)的世界系转动,相机 FLU 俯仰(向下)为正,叠加在执行器自己的稳定之上。律在 `src/gimbal_command.h`(只被节点包含):俯仰单轴只能让相机轴在机体的 x-z 平面里转,所以目标是视线在这个平面上的投影(也是图像行居留、光轴与视线夹角最小的点),误差是相机轴到这个投影的关节角,按 `gimbal.tracking_gain` 成比例、另有 `gimbal.error_rate_max`(15 deg/s)的界——比例项要求的相机转速就是目标在画面里移动的速率,跟踪器跟不上就丢框,增益 6 在手持发射的几何里这样把相机带偏过。两项前馈是视线自身的运动(`ff_los`,总在)和机体指令转动带动这个平面的转动(`ff_body`,乘 `gimbal.body_feedforward`)。参考是导引读到的视线(观测器有效时是它的状态,之前是外推到当下的实测视线,观测器接管之前的无框帧也外推到当下),`gimbal.command_require_observer` 为真时观测器接管之前不发。有效性四件事同时成立:最近一帧带框的帧到达后 0.5 s 内(等于桥的 `gimbal.los_timeout`,只看那一帧的时间,后来的无框帧或被观测器门拒的帧都不管);相机位姿到达后 0.1 s 内(等于桥的 `gimbal.command_timeout`;桥在飞控姿态不新鲜时不发布位姿);视线不落在关节轴旁;所在的拍不是捕获后的保持或末段丢框。`gimbal.use_gimbal` 为假时没有相机位姿,指令永远无效(开关为真时加载告警一次)。任一不成立时 `valid` 为假、速率 0。apm_bridge 在 MISSION 里执行有效且未过期(它的 `gimbal.command_timeout`,0.1 s)的指令,其余时间用它自己的 LOS 律;律之后的保护(滚转保护带、无反馈停、MISSION 窗口、机械行程、限速)都留在桥里。发布在控制定时器自己的提前返回(没有可用的导引缓存,或缓存陈旧 2.5 s 以上)之后、任务自己的分支之前;提前返回的那些拍什么都不发。日志:`[GIMBAL-CMD]`(启动)、`gcmd`(起作用的拍每 100 ms 一行,角度是度)。不用相机世界仰角的原因、真云台台架与仿真对照见 [gimbal_command_implementation.md](gimbal_command_implementation.md)。

**任务脚本写入的参数。** 仿真任务脚本 `airsim_intercept_mission.py`(betaflight 仓库)不调参,只写仿真自己的九个值:相机(`camera.width_px`、`height_px`、`fov_deg`,并去掉 `camera.intrinsics`)、`imu_bias`(全 0)、`controller.v_des`(来自 `--guidance-speed`,默认 20)、`controller.axis_drag_coeff`(仿真器的 0.0396)、`leso.debug_topic` 和 `leso.aim_drop_m`(0.20),脚本化的悬停交接场景再写 `controller.standing_start`。脚本用 `launch_interceptor.py`(`use_simulation:=False use_radar:=False parameters:=<写好的剖面>`)起节点,等到 `Interceptor node ready`,从 yaml 的 `interceptor_node:` 读剖面。

### 0.5 参数全表

第一张表(`leso.*`)按节点声明参数的顺序排列;第二张按命名空间和作用分组。“剖面值”一栏与“声明默认”一栏不同的行,就是 yaml 实际改过的键。“—(用默认 x)”表示 yaml 没有设这个键,运行时用的是节点的声明默认值。

**`leso.*` 全部参数(48 个)。**

| 参数 | 剖面值 | 声明默认 | 用途 |
|---|---|---|---|
| `leso.wo` | 8.0 | 15.0 | 观测器带宽 ω_o (rad/s);节点只接受 [4, 22]。ω_o × 量测时延保持在约 0.7–1 以下 |
| `leso.N` | 5.0 | 5.5 | 导航比 N:PN 项 = N·Vc_own·λ̇ |
| `leso.N_low` | 4.0 | 4.5 | \|λ̇\| 大时 N 调度到的下限 |
| `leso.N_ldot_lo` | —(用默认 0.4) | 0.4 | \|λ̇\| 调度窗起点 (rad/s):\|λ̇\| ≤ 它时 N_eff = N |
| `leso.N_ldot_hi` | —(用默认 1.0) | 1.0 | \|λ̇\| 调度窗终点 (rad/s):\|λ̇\| ≥ 它时 N_eff = N_low |
| `leso.k_nl` | —(用默认 0.5) | 0.5 | 平滑滑模项增益 (m/s²):a_sm = k_nl·tanh(x2_f/δ) |
| `leso.delta_nl` | —(用默认 0.05) | 0.05 | tanh 的宽度 δ (rad/s) |
| `leso.d_ff_gain` | 0.0 | 0.0 | d̂ 前馈增益;0 = 关(默认与剖面都关) |
| `leso.b0_ff_gate` | —(用默认 0.10) | 0.10 | d̂ 前馈只在 b0 大于此值时接入 (1/m) |
| `leso.a_ff_max` | —(用默认 4.0) | 4.0 | d̂ 前馈的加速度钳位 (m/s²) |
| `leso.a_lat_max` | 18.0 | 12.0 | 通道指令钳位 (m/s²):方位通道 = 水平指令(因子 cos(el) 在钳位之内),高低通道 = 沿 ê_el 的法向指令 |
| `leso.eta_atten_lo` | —(用默认 1.0) | 1.0 | η 键近距衰减窗起点 (1/s):η 超过它,方位权限开始衰减 |
| `leso.eta_atten_hi` | —(用默认 3.0) | 3.0 | η 键近距衰减窗终点 (1/s):η 到它,方位权限降到下限 |
| `leso.atten_floor` | 0.4 | 0.4 | η 键近距衰减的权限下限 (0..1) |
| `leso.ground_launch_att_floor_az` | 1.0 | 1.0 | 从静止起飞(地面发射,或悬停交接的静止起步)时方位权限斜坡的起点,代替 0.15;1 = 无斜坡 |
| `leso.ground_launch_atten_floor_az` | 1.0 | 0.7 | 同上情形下 η 键近距衰减的下限:与 atten_floor 取较大者(只能往上提);1 = 不衰减 |
| `leso.az_zenith_cos2` | false | true | 方位通道的因子:false = cos(el)(运动学单因子),true = cos²(el)(天顶守卫) |
| `leso.x2_deadband` | 0.004 | 0.015 | 控制侧 λ̇ 的死区 (rad/s) |
| `leso.x2_ctrl_tau` | 0.08 | 0.02 | 控制侧 λ̇ 的 EMA 时间常数 (s) |
| `leso.d_max` | —(用默认 15.0) | 15.0 | d̂(x3) 的钳位 (rad/s²) |
| `leso.innov_gate` | —(用默认 0.35) | 0.35 | 新息门的上限 (rad) |
| `leso.quarantine_s` | 2.5 | 0.0 | 发射隔离期 (s):任务起点后这段时间内帧照收,但观测器的角度通道不更新、距离不量测;0 = 关 |
| `leso.stale_taper_s` | —(用默认 1.5) | 1.5 | 视觉断流多久之后权限开始衰减 (s) |
| `leso.att_eta_on` | 0.5 | 0.5 | 权限斜坡:η 的 EMA 到此值 (1/s) 权限升到 1 |
| `leso.att_eta_tau` | 0.5 | 0.5 | 权限斜坡所用 η EMA 的时间常数 (s) |
| `leso.el_term_max` | 3.0 | 3.0 | 高低通道附加垂直项的上限 (m/s²),只在 LesoInput.vertical_pn 为假时使用(参数为假,或最近一帧超过 0.3 s 未被接受) |
| `leso.yaw_ff_gain` | 0.0 | 1.0 | 航向指令的视线方位率前馈增益;0 = 关(剖面关,航向纯比例) |
| `leso.yaw_ff_tau` | 0.05 | 0.2 | 该前馈的 EMA 时间常数 (s) |
| `leso.yaw_ff_max` | 0.5 | 3.0 | 该前馈的限幅 (rad/s) |
| `leso.debug_topic` | —(用默认 "") | "" | 调试数组(90 个值)的发布话题;空 = 不发布。仿真任务脚本写 `/fpv/leso/debug` |
| `leso.range_window_s` | 0.6 | 0.6 | 尺度无关距离的鲁棒平滑窗 (s);0 = 用原始商 |
| `leso.eta_window_min` | —(用默认 0.3) | 0.3 | η 拟合的最短窗 (s) |
| `leso.eta_window_max` | —(用默认 1.5) | 1.5 | η 拟合的最长窗 (s) |
| `leso.eta_window_gain` | —(用默认 0.4) | 0.4 | 窗长 = clamp(gain/η, min, max) 里的 gain (s):窗内 ln(尺寸) 约变化这么多 |
| `leso.eta_reject_sigma` | —(用默认 3.0) | 3.0 | 拟合稳健剔除的 σ 数;0 = 不剔除 |
| `leso.eta_carry_max` | —(用默认 0.5) | 0.5 | 拟合最多外推多久 (s);拟合比它旧时不再量测距离,距离按本机闭合速度推算 |
| `leso.eta_size_tau` | —(用默认 0.10) | 0.10 | 被撤销的跟踪器框尺寸滤波的时间常数 (s);0 = 不撤销 |
| `leso.sft_enable` | false | false | 尺度无关终端减速(SFT)总开关 |
| `leso.sft_eta_on` | —(用默认 0.55) | 0.55 | SFT 触发的 η EMA 门限 (1/s);尺度无关 APN 偏置也以它为门 |
| `leso.sft_a_brk` | —(用默认 4.0) | 4.0 | SFT 的设计减速度 (m/s²) |
| `leso.sft_range_on` | 35.0 | 35.0 | SFT 的距离门 (m):平滑后的尺度无关距离进入此值之内,终端减速才可能触发;0 = 终端减速永不触发 |
| `leso.vertical_pn` | true | true | true:垂直律 = 高低通道 PN;false:级联高度跟踪(控制器的 K_dz_* / K_az) |
| `leso.el_along_los` | true | false | true:高低通道指令另带沿视线分量 −a_el·sin(el),上限 a_lat_max |
| `leso.aim_drop_m` | 0.1 | 0.0 | 瞄准点在框中心下方多少米(按尺度无关距离折算;与目标有关) |
| `leso.sft_k_ax` | —(用默认 1.5) | 1.5 | SFT 轴向速度环增益 |
| `leso.sft_a_ax_max` | —(用默认 8.0) | 8.0 | SFT 轴向加速度钳位 (m/s²) |
| `leso.apn_kr` | 0.0 | 0.5 | 尺度无关 APN 偏置的增益 kR;0 = 关(剖面关) |
| `leso.apn_a_max` | —(用默认 3.0) | 3.0 | APN 偏置的钳位 (m/s²) |

**`leso.*` 之外、与导引路径有关的参数。**

| 参数 | 剖面值 | 声明默认 | 用途 |
|---|---|---|---|
| `control.rate` | 100.0 | 100.0 | 控制环速率 (Hz):观测器预测与导引都在这一拍上运行 |
| `controller.v_des` | 30.0 | 15.0 | 巡航闭合速度上限 (m/s),也是终端速度地板的上界(仿真里任务脚本按 `--guidance-speed` 写入) |
| `controller.quarantine_speed_ceiling` | 20.0 | 18.0 | 尚无尺度无关距离时的闭合速度封顶 (m/s),不超过 v_des;0 = 无 |
| `controller.turn_radius_cap_factor` | 1.0 | 0.8 | 转弯半径限速的系数:限速 = 系数·√(g·tan(倾角帽)·距离),节点夹到 [0.3, 1.0] |
| `controller.range_smooth_tc` | 0.3 | 0.3 | 转弯半径限速所用距离的 EMA 时间常数 (s);0 = 关 |
| `controller.terminal_tilt_range` | 30.0 | 15.0 | 终端段的距离 (m):小于它,倾角帽与转弯半径限速改用 max_tilt_terminal_deg |
| `controller.visual_speed_slope` | 1.4554137179594566 | 0.0 | 图像限速的斜率 ((m/s)/m):限速 = max(地板, 斜率 × 尺度无关距离);0 = 关 |
| `controller.visual_speed_floor` | 11.0 | 0.0 | 图像限速的地板 (m/s) |
| `controller.terminal_speed_floor` | 30.0 | 0.0 | 终端速度地板 (m/s);0 = 关 |
| `controller.terminal_speed_range` | 44.0 | 34.0 | 终端速度地板生效的距离 (m);0 = 地板永不生效 |
| `controller.terminal_speed_los_rate_threshold` | 0.6 | 0.05 | 地板生效所要求的 \|λ̇\| 上限 (rad/s) |
| `controller.arrival_axial_margin` | 0.0 | 1.15 | 垂直到达轴向限速的裕度:闭合速度 ≤ 裕度·max(\|v_z\|, 2)·r_xy/\|dz\|;0 = 关 |
| `controller.arrival_axial_floor` | 4.0 | 4.0 | 该限速的下限 (m/s) |
| `controller.terminal_arrival_margin` | 1.4 | 0.0 | 垂直到达律的裕度:\|v_z\| ≥ 裕度·\|dz\|/t_go(级联垂直通道用,垂直 PN 接管时不飞);0 = 关,同时关掉轴向限速 |
| `controller.terminal_arrival_range` | 35.0 | 0.0 | 到达律的生效半径 (m);轴向限速也以它为门 |
| `controller.vertical_floor_el_deg` | 55.0 | 0.0 | 陡仰角爬升下限:目标在上方且视线仰角 ≥ 此值时,高低通道不得指令下降;0 = 关 |
| `controller.K_fwd` | 2.5 | 2.0 | 轴向增益:速度低于下限(见 `controller.axial_speed_floor_frac`)时 a_fwd = K_fwd·((1−下限)·v_des_eff − 死区),高于下限时 a_fwd = K_fwd·(v_des_eff − v_fwd − 死区) |
| `controller.axial_along_los` | true | false | true:目标在上方时,正的轴向指令沿三维视线作用(水平部分 a_fwd·cos(el),向上部分 a_fwd·sin(el) 并入垂直指令);刹车保持水平;隔离期里两条爬升上限不乘余量。false:轴向指令是水平的 |
| `controller.axial_speed_floor_frac` | 0.9 | 0.0 | 轴向律速度下限的单一取值(占速度需求的比例),代替按场景选取的 0.88/0.82/0.8;0 = 仍用那三个。阻力前馈打开后取 0.9(P13):0.8 的推进在闭合 25–30 m/s 时超出被控对象余量,挤占垂直通道 |
| `controller.axis_drag_coeff` | 0.028 | 0.0 | 机身上轴气动阻力系数 ((m/s²)/(m/s)²),推力指令幅值按 系数·v_up² 前馈;真机 0.028 是末段的估计值(转子模型范围的低端;同一模型只算盘面积的下界是 0.0193,见 P14),仿真器 0.0396 由任务脚本写入 |
| `controller.axial_deadband` | 0.05 | 1.5 | 轴向死区 (m/s) |
| `controller.axial_jerk_max` | 12.0 | 15.0 | 轴向加速度指令的速率限幅 (m/s³) |
| `controller.a_z_slew` | 20.0 | 20.0 | 垂直加速度指令的速率限幅 (m/s³),也是 a_el 速率限幅的来源;≤ 0 = 不限 |
| `controller.a_lat_bank_start_deg` | 45.0 | 20.0 | 横向权限按坡度衰减:start 以下全权限,end 以上为零(45/60 是仿真验证值;真机验证值 20/45) |
| `controller.a_lat_bank_end_deg` | 60.0 | 45.0 | 同上,end |
| `controller.a_lat_tilt_start_deg` | 65.0 | 65.0 | 横向权限按低头俯仰衰减:start 以下全权限,end 以上为零 |
| `controller.a_lat_tilt_end_deg` | 85.0 | 85.0 | 同上,end |
| `controller.capture_range` | 0.5 | 2.0 | 捕获判定的距离 (m):导引读到的距离小于它,是三个捕获条件之一 |
| `controller.max_yaw_rate` | 0.15 | 0.0 | 航向速率上限 (rad/s);0 = 只受 physics.max_body_rate 限制 |
| `controller.yaw_hold_rate_max` | 0.0 | 0.0 | 相机方位保持的预算 (rad/s):绕推力轴速率的钳位、世界竖直速率在乘份额之前的钳位;0 = 关(P16) |
| `controller.yaw_hold_twist_frac` | 0.0 | 0.0 | 相机方位保持里放到绕推力轴旋转上的份额 (0..1);世界竖直部分的预算是 (1 − 份额) × 预算 |
| `controller.lateral_rate_max` | 0.0 | 0.0 | 观测器接管后横向倾角参考的限速 (rad/s);0 = controller.max_att_rate |
| `controller.use_imu_axial_speed` | true | false | true:轴向律读 IMU 积分的本机速度在相机光轴方位上的投影;false:读本机沿视线的闭合速度(观测器上一拍的 Vc_own,下限 0) |
| `controller.ground_launch_pn` | true | true | 从静止起飞(地面发射,或悬停交接的静止起步)时启用从静止起步的导引律:观测器隔离期里的方位角率律用观测器的 N 和本机闭合速度;地面发射另接入 launch.* 的五个设置,静止起步另接入它自己的爬升界;false = 空中任务的律 |
| `controller.v_pn_ref` | 12.0 | 12.0 | m/s,方位角率律的参考速度,不超过 v_des;只有观测器接管之前的横向律读它(空中任务的速度;从静止起步时的下限) |
| `controller.K_apn` | 0.6 | 0.8 | 方位角率律的几何 APN 增益 a_lat += K_apn·a_t_perp(目标横向加速度的重建);只在 \|a_t_perp\| > 0.5 m/s² 时接入 |
| `controller.K_apn_max_range` | 40.0 | 40.0 | APN 的距离门 (m):r_gate 小于它才接入,0 = 不设门。这条律只在手头没有尺度无关距离时运行(r_gate 为无穷大),所以只有取 0 时 APN 才起作用 |
| `controller.standing_start` | false | false | 悬停交接的静止起步(触发时载具在空中静止;不是地面发射时生效;从静止起步的导引律还要求 controller.ground_launch_pn 为真) |
| `controller.standing_start_climb_margin` | 2.5 | 2.5 | 静止起步的爬升界:\|v_z\| ≤ margin × 碰撞航线爬升率,代替地面发射的 launch.climb_margin;0 = 关 |
| `physics.a_z_limit` | 25.0 | 8.0 | 垂直加速度钳位 (m/s²) |
| `physics.v_climb` | 20.0 | 8.0 | 最大指令爬升率 (m/s) |
| `physics.max_tilt_deg` | 65.0 | 35.0 | 中段倾角帽 (°) |
| `physics.max_tilt_terminal_deg` | 68.0 | 45.0 | 终端段倾角帽 (°),也是转弯半径限速所用的倾角 |
| `physics.max_body_rate` | 3.0 | 3.0 | 机体角速率硬上限 (rad/s) |
| `launch.enable` | true | true | 地面发射助推(保持发射姿态 + 定推力)的开关 |
| `launch.thrust_g` | 4.0 | 4.0 | 助推推力 (g) |
| `launch.release_accel` | 2.0 | 2.0 | m/s²,机体轴加速度超过它并保持一段时间就算脱扣 |
| `launch.release_debounce` | 0.02 | 0.02 | s,加速度要保持在门限之上这么久才算脱扣 |
| `launch.exit_speed` | 5.0 | 5.0 | m/s,兜底的退出条件:爬升率或沿发射轴的速度超过它 |
| `launch.max_duration` | 2.0 | 2.0 | s,安全超时:到时告警一次并交给导引 |
| `launch.climb_margin` | 1.5 | 0.0 | 地面发射隔离期的爬升界:\|v_z\| ≤ margin × 碰撞航线爬升率(本机沿视线的水平速度 × 高度差 / 水平距离);0 = 关 |
| `launch.climb_accel` | 10.0 | 0.0 | 地面发射爬升界生效期间的垂直指令钳位 (m/s²);0 = 用 physics.a_z_limit |
| `launch.lateral_rate_max` | 0.5 | 0.0 | 地面发射隔离期横向倾角参考的速率上限 (rad/s);0 = 关 |
| `launch.los_rate_tau` | 0.3 | 0.0 | 地面发射隔离期导引律所读实测 λ̇ 的 EMA 时间常数 (s);0 = 关 |
| `launch.yaw_rate_max` | 1.2 | 0.0 | 地面发射隔离期航向通道的速率预算 (rad/s);0 = 关 |
| `gimbal.use_gimbal` | true | false | 相机是否装在云台上(位姿来自 /fpv/gimbal);2026-12-30 从 `camera.` 移入(P19) |
| `gimbal.gimbal_window_min_deg` | 45.0 | 0.0 | 单轴云台的 MISSION 窗口下限:抬头(轴向刹车)受限,使目标留在画面下沿以上;0 = 关;2026-12-30 从 `controller.` 移入(P19) |
| `gimbal.gimbal_window_keep_frac` | 0.5 | 0.5 | 窗口计算保留的半视场比例;2026-12-30 从 `controller.` 移入(P19) |
| `gimbal.use_gimbal` | true | false | 相机是否装在云台上(位姿来自 /fpv/gimbal);2026-12-30 从 `camera.` 移入(P19) |
| `gimbal.gimbal_window_min_deg` | 45.0 | 0.0 | 单轴云台的 MISSION 窗口下限:抬头(轴向刹车)受限,使目标留在画面下沿以上;0 = 关;2026-12-30 从 `controller.` 移入(P19) |
| `gimbal.gimbal_window_keep_frac` | 0.5 | 0.5 | 窗口计算保留的半视场比例;2026-12-30 从 `controller.` 移入(P19) |
| `gimbal.command_enable` | true | false | 任务期间向 apm_bridge 发云台俯仰速率指令;false = 不发,相机由桥自己的 LOS 律带着走(P17;2026-12-30 起主剖面开启,声明默认不变) |
| `gimbal.tracking_gain` | 3.0 | 3.0 | 云台指令的比例增益 (1/s),作用在相机轴到视线投影的关节角上 |
| `gimbal.error_rate_max` | 0.2618 | 0.2618 | 比例项 `tracking_gain × 关节角误差` 的界 (rad/s,15 deg/s):跟踪器要跟得上的画面运动;前馈不受它限制 |
| `gimbal.body_feedforward` | 0.0 | 0.0 | 关节平面随机体指令旋转而转动的前馈 (0..1) |
| `gimbal.command_require_observer` | false | false | true:观测器接管之前不发云台指令(那段时间是桥自己的律);false:第一帧框起就是节点的律 |
| `topics.gimbal_command` | "/fpv/gimbal_command" | "/fpv/gimbal_command" | 云台指令的发布话题;开关为 false 时剖面不列它,打开时必须列 |

2026-12-28 删除了 41 个节点声明参数(P15;节点声明数 196 → 155,其中标量类型 194 → 153,两个向量参数 `camera.intrinsics`、`imu_bias` 不动):其中 39 个是旧主剖面的键,另两个(`leso.eta_estimator`、`controller.dither_radar_range`)只以声明默认值存在,三份剖面里都没有。三份剖面里都不再有这些键:`guidance.backend`;`estimation.w_guess`、`estimation.freeze_width`、`estimation.vel_smooth_tc`;`perception.bbox_size_std_dev`;`controller.N`、`controller.terminal_brake_range`、`controller.lateral_decay_floor`、`controller.lateral_decay_start`、`controller.target_axial_feedforward_limit`、`controller.visual_speed_gain`、`controller.terminal_speed_bbox_threshold`、`controller.dither_amp`、`controller.dither_freq`、`controller.dither_min_range`、`controller.dither_max_bbox`、`controller.dither_radar_range`;`leso.eta_estimator`、`leso.eta_q`、`leso.eta_sigma_frac`、`leso.eta_r_floor`、`leso.eta_gain_cap`;以及雷达融合的 `radar.pos_std`、`radar.vel_std`、`radar.max_range`、`radar.handover_max_range`、`radar.width_min`、`radar.width_max`、`radar.vel_aid_after_lock`、`radar.vel_aid_std`、`radar.width_window`、`radar.width_min_bbox`、`radar.width_scale`、`radar.bbox_range_ratio` 和七个 `radar.width_reanchor_*`。此外,三份剖面还去掉了 `perception.bbox_pos_std_dev`(节点从来不声明它),旧主剖面与台架剖面还去掉了 `physics.drag_coeff`(节点从来不声明它;它只留在 `config/harness_params.yaml` 里,ROS2 仿真的被控对象读它)。三份剖面的键数:主 172 → 131、harness 149 → 110、台架 113 → 77,保留下来的键取值不变。雷达剩下的 19 个参数见 §0.4.7 和 `src/interceptor_node.cpp` 的 `declare_parameters`。

2026-12-29 P16 另加了三个节点声明参数(`controller.yaw_hold_rate_max`、`controller.yaw_hold_twist_frac`、`controller.lateral_rate_max`,声明默认都是 0,主剖面里也都是 0):主剖面的键数 131 → 134;harness 与台架两份冻结剖面不带它们,运行时用声明默认值。P17 另加六个节点声明参数(`gimbal.command_enable`、`gimbal.tracking_gain`、`gimbal.error_rate_max`、`gimbal.body_feedforward`、`gimbal.command_require_observer`、`topics.gimbal_command`;声明数 158 → 164):主剖面多了 `gimbal:` 块的五个键(134 → 139,取值等于声明默认),`topics.gimbal_command` 不在剖面里;另两份剖面不带它们。2026-12-30 主剖面把 `gimbal.command_enable` 改成 true 并列出 `topics.gimbal_command`(139 → 140);声明默认都不变,harness 与台架两份冻结剖面不带这些键,照旧是关的。

另有不少量不是节点参数,改它们要改代码。控制器的代码常量 `AdvancedHybridController::kQuarantineN`(2.0,观测器接管之前方位角率律的导航比)。结构体的默认值:`LesoParams::vc_own_floor`(6 m/s),观测器的 `x2_max`(3 rad/s)、`tau_d_relax`(1.5 s)、`stale_hold_s`(1.0 s)、`stale_tau`(1.0 s)、`innov_noise_ref`(0.02 rad)、`innov_gain_floor`(0.15)、`innov_tau`(0.5 s)、`reject_reset_streak`(3),η 估计器的 `eta_max`(20)、`eta_start`(0.15)、门控的四个阈值、沉降时间(0.4 s)和 `settle_growth`(0.15)。此外还有直接写在函数里的字面量,例如 §0.4.4 的校正里那一些。

### 0.6 测试与验证

`CMakeLists.txt` 登记 27 个测试(P15 时的 22 个、P16 新增的四个、P17 新增的 `gimbal_command_test`):25 个主机上的 C++ 回归二进制、静态参数测试和节点启动冒烟测试;话题测试 `test/interceptor_topics_test.py`(8 个用例)在 source 过的工作区里用 unittest 单独跑。2026-12-24 重跑(`3ee66aa` 加上 P11 的改动)时是 18 个,全部通过;P15 的运行结果见该条;P16 的 26 / 26 见该条;P17 的 27 / 27(私有副本的构建,以及终审、终检的修正之后主工作区的最终构建)见该条。与导引有关的:

| 测试 | 钉住的内容 |
|---|---|
| `guidance_chain_test`(`test/guidance_chain_golden.h`,P15 新增) | 观测器栈与控制器的逐位对照,经测试里逐拍复述的节点 leso 接线(`bbox_callback` 的 leso 路径,以及控制节拍到调用控制器为止;不复述终端丢框的 COAST/LEVELHOLD、冻结指令、越过与重开两个捕获触发、刹车保持、`ctrl_coeff_`、任务状态机——清单在测试文件头),在一个小型确定性被控对象上闭环,对五个交战过程——发射架起飞(保持姿态的助推由加速度计脱扣、捷联姿态、50 m 高 5 m 轨道 2.5 m/s)、静止起步(悬停交接)、空中起飞(触发时在动、节点不知道本机速度、级联高度跟踪、20 m 轨道 4 m/s)、可选项全开(SFT、扰动前馈、APN 偏置、偏航前馈、cos² 天顶守卫开,沿视线分量关,60° 发射对 8 m/s 轨道)、丢框(无隔离期、无从静止律、闭合速度来自观测器、1 s 没有框和跟踪器重初始化、FC 姿态)——与 2026-12-29 从提交 `2f012bd` 重录的表(首录 2026-12-28)逐值相同(3386 项检查)。`kQuarantineN` 改 1e-12、远场权限斜坡改 1e-10、隔离限速或高低通道的竖直分量改 1e-7(相对)、`range_known` 恒真,都会使它失败(2026-12-29 在最终源码上重做,记录在验收证据目录);唯一存活的变异是交换乘法顺序的 `att_bank * att_lat`(等价) |(P16 对测试的场景结构只做了带默认值的加法扩展:保持设置、跟踪器框滞后与丢失、云台滞后与流速率、目标蛇形、指标;五张金表不变) |
| `controller_camera_hold_test`(P16 新增) | 相机方位保持:三个设置全 0 时每条指令与原律相同;`cameraAzimuthRate` 与隔离期四行逐位相等、与相机方位的中心差分一致;门控(观测器未激活、隔离期、悬停交接、助推保持期都不作用);份额 0 时就是隔离期的形式;误差律的限幅不被保持占用;世界竖直部分的三段与连续性;份额 1 时世界竖直部分为 0;规范 Test 2 的运动学;扭转的 Tikhonov 形式与跨过推力轴的连续性;近天顶渐隐;横向限速;校验。11 项 |
| `attitude_decoupling_bench`(`test/attitude_decoupling_golden.h`,P16 新增) | 保持的闭环台架:台架对 `guidance_chain_test` 场景的扩展全取默认值时 latch 交战的哈希仍是 `guidance_chain_golden::kLatch`;五个保持开的交战与 2026-12-29 录的表逐位一致(4991 项检查)。`--bench`、`--calib`、`--sens`、`--trace` 不进 ctest |
| `so3_spec_reference_test`(`test/so3_spec_reference.h`,P16 新增) | 规范参考实现的内部数学;规范 Test 2 的对照(规范逐字的律机头过冲 42.9°、推力轴偏离 7.7°,不满足它自己的 5° 判据);绕推力轴的灵敏度阶梯;飞行律尾部的复述与 `compute_control` 逐位一致 |
| `derotation_shake_test`(P16 新增) | 规范 Test 1:节点去旋转路径在滚转、俯仰抖动下的残余(42 Hz 位姿流、33 Hz 曝光、87 ms 延迟),p90 0.063–0.097°;反向对照(最新位姿、零阶保持、戳偏 15 ms)都不通过 |
| `gimbal_command_test`(P17 新增,18 项) | MISSION 云台指令的律:关节角与独立基向量夹角一致(1e-12)且符号正确、AIM 的 80° 对 60° 没有渐隐(默认参数下指令是误差项的界,不是 0);闭环一阶收敛(界关掉);误差项的界只包住比例项、界处连续、闭环里匀速段接一阶尾段;`losRateVector` 与两项前馈各是误差的中心差分(1e-9);绕推力轴、相机在目标上前馈恰为 0;图像行偏移与滚转无关;无效输入给出 `ok = false` 与速率 0;钳位 ±600°/s;参考的来源、0.5 s 的边界与跨帧保持(没有“当前帧有没有框”的入参)、相机位姿的年龄门 |
| `controller_scale_free_test` | 距离未知和已知两种情况下的速度律(框的像素宽度已不是这条律的输入,“栈里没有宽度”由静态测试钉住);隔离期里速度是封顶值;距离可信之后各个上限跟着距离走;空中任务的方位角率律在单独一拍上的形式;参数校验;陡仰角爬升下限;有效的尺度无关距离恰为 0(控制器会抛异常,按“没有距离”交给它时指令与距离未知的一拍逐位相同) |
| `leso_eta_slope_test` | η 估计器与 Python 参考实现(`test/leso_eta_slope_reference.py`)逐帧一致;合成接近上的行为;门控;经过 `LesoStack` 的 `R_sf` 与 `b0 = 1/R_sf` |
| `leso_eta_gate_test` | 门控对框的尺寸台阶该做什么,对丢帧和飞过目标不该做什么 |
| `controller_rail_exit_test`(`test/rail_exit_golden.h`) | 观测器栈的逐位对照表 `0x48e477f1c1cdb4f3`(2026-12-21 重录:去宽度与方位钳位顺序;单后端化不改它);从静止起步的方位角率律在隔离期里的行为、`v_pn_ref` 的上下界、`controller.ground_launch_pn` 开关、观测器的两个方位下限。(2026-12-28 之前另有两张旧后端横向律的表,随第二后端删除) |
| `controller_launch_quarantine_test` | 地面发射隔离期五个设置的生效范围 |
| `leso_guidance_test` | ENU 基底的符号、去旋转的不变性、本机加速度的符号、观测器的跟踪、丢帧 |
| `guidance_limits_test`(含 `pixelToLosNav`)、`controller_arrival_axial_cap_test`、`controller_leso_el_term_test`、`controller_leso_along_los_test`、`controller_axial_along_los_test`、`controller_axis_drag_test`、`controller_standing_start_climb_test`、`controller_launch_hold_test`、`controller_launch_release_test`、`controller_gimbal_window_test`、`controller_thrust_test` 等 | 各条纯函数律和各条设置 |
| `leso_params_consistency_test.py` | 静态检查,见下(38 个用例:P15 的 33 个,2026-12-29 加了“距离为 0 是节点的捕获、到不了控制器”“harness 读的剖面键”、P16 的“相机方位保持”和 P17 的“云台指令”,2026-12-30 加了 P19 的“云台组”) |
| `interceptor_node_startup_test.py` | 三例(P17 起两例,2026-12-30 随剖面的默认值改写、同日加了第三例):剖面原样(指令开着)——节点启动、打印以 `axLos= axFrac= drg=` 结尾的 `[LESO-CFG]` 记录(P12 加)、1 s 后还在、`[GIMBAL-CMD] topic= gain= ff= requireObserver=` 一行(期望值取自剖面)、约 2 s 后一次性的“没有订阅者”告警、没有“`gimbal.use_gimbal` 为假”的加载告警;`gimbal.command_enable:=false`——记录照旧,没有任何 `[GIMBAL-CMD]`;`gimbal.use_gimbal:=false`——记录照旧,那条点名的加载告警恰好一次 |
| `interceptor_topics_test.py`(原名 `relative_imm_ukf_topics_test.py`,P15 改名) | 节点订阅与发布的话题表(ROS 图;9 个用例:默认 7 个订阅 / 2 个发布,另测雷达两路订阅、调试数组与云台指令的发布,后者的话题名跟 ROS 规则、打包剖面(指令开着)下的图、开关压掉后的图) |

静态测试把“栈里没有宽度”写成了对源码的断言:`leso_guidance.h` 去掉注释后不含 `L_nom`、`b0_source`、`use_estimator_width` 等标识符;`LesoStack::step` 的参数恰好是 `[t_now, dt, a_world, v_des_cruise, vc_own]`;`b0` 和 `range_measured` 那两行的原文;导引状态只来自那个块;观测器喂的是实测视线;观测器闭合速度的投影基准不会跨任务残留;任务脚本写入的键集合(`apply_interceptor_profile` 的字面键,含 `controller.axis_drag_coeff`);各参数的声明默认值、转发和校验;ROS harness(`prototype/ros2_sim_node.py`)读参数的剖面键是三份剖面都用的那一个(2026-12-28 改名后 harness 读不到任何参数而照常运行,是验收复查发现的);节点的各条距离规则读的是钳到 0 也照原样的尺度无关距离,控制器拿到的是另一组名字(`range_known_ctrl` / `r_ctrl`)。P16 的用例(`test_camera_hold_settings`)另钉住三个保持参数的声明默认值、转发、校验文案、保持块逐行(含退让三行)、扭转项以机体 z 并入、并入在第一道钳位之后、`[LESO-CFG]` 的 `hold=` 段和 `hold` 日志格式。P17 的用例(`test_gimbal_command_settings`)钉住四个云台参数与话题的声明类型、默认值、读取与校验文案,发布者只在开关为真时创建,发布块逐片按序(框时间只在带框的新一帧上刷新、无效时不发 NaN),任务复位清框时间,律的头文件只被节点包含,主剖面的 `gimbal:` 块,以及两份桥剖面里执行这条指令要读的五个键。(2026-12-28 之前还有两条——`w_guess` 的读取限于 IMM-UKF、像素门只在 `imm_ukf` 后端上——随被断言的代码一起删除。)

变异检验在私有副本上做过:P8 44 个、P9 62 个、P10 69 个变异体,全部被杀死;P15 的金表变异(12-29,日志在验收证据目录)6 个里 5 个被杀死,唯一存活的是等价的乘法交换 `att_lat * att_bank`;12-29 新加静态用例的变异(含钉住行之后再写一次标志)全部被抓到。飞行验证的数字在本文的 P8–P10。去宽度(P8)完成时的源码上,六场景验收批 18/18 命中、18/18 返航;宽度先验差 2.5 倍上下时,旧节点的撞前脱靶从 0.17 m 变到 0.32–1.05 m,先验错的时候它在用户场景 4 架里脱靶 3 架;新节点带着同样的错先验全部命中。之后 P9(方位钳位的顺序)和 P10(陡仰角爬升下限、轴向限速)的六场景批都带 `--no-return`,在 P10 的源码上是 16/18:五个场景全部命中,用户场景 1/3。单后端化(P15)之后的六场景批与悬停交接的交错对照见 P15。 P16(12-29,私有副本;记录拷贝在证据目录的 `tests_review/mutation_records/`):单测 28 个里 27 个被杀死(存活的 M24 去掉门控里的 `omega_world.allFinite()`,等价),静态钉子 38/38,台架 23 个里 22 个(存活的 T11 在逐拍云台流下等价),规范参考与去旋转 19/19。同日晚间的对抗评审另做 25 个变异体,查出行为测试放过的 9 个(渐隐、退让终点、中间份额下的两个预算、机体 z 限幅、p/q 重钳、关节速率钳位的尺度、扭转钳位);单测补强后全部被杀死。P17(12-29,记录在 `gimbal_move/tests_review/`):律的头文件 18 个里 17 个(存活的一个是沿关节轴、与投影正交的惰性项,已从源码删去),静态 20 / 20,桥的执行器头文件 15 / 15,桥的接口 10 个里 9 个(存活的 `\|\| protection` 是死代码,提前返回已经处理了保护),桥的节点测试重建 12 / 12,剖面 6 / 6。终审之后的第二轮(同日,`tests_review/final_fix_mutations/`):针对界、有效性与位姿门,律的头文件 10 / 10、静态钉子 7 / 7;桥的回调与切换日志,节点测试重建 2 / 2;桥的执行器头文件 3 / 3(`gimbal_tracking_test` 杀死)。终检之后的修正(捕获保持与末段丢框的门、无框帧的参考外推、切换的原因同一把锁里定、目标框的负数秒时间戳)的变异记录在同一目录的 `after_check/`。

### 0.7 代码索引

行号对应 2026-12-29 P17 之后的工作树(P15 的行号在 P16、P17 之后已重取;`src/leso_guidance.h` 这两次都没有改)。

| 内容 | 位置 |
|---|---|
| 视线基底 `losRAz`、`losEAz`、`losEEl` | `src/leso_guidance.h:77-85` |
| 观测器 `MultiRateLESO3`:复位、校正、预测、历史环 | `src/leso_guidance.h:112-357`(`reset` 117,`step` 302) |
| 膨胀率估计器 `EtaSlopeConfig`、`EtaSlopeEstimator`:`update`、外推 `eta`、`undoSizeFilter` | `src/leso_guidance.h:467-1065`(`update` 559,`eta` 861,`undoSizeFilter` 958) |
| `LesoParams`、`kRangeUnknown`、`etaSlopeCfg`、`LesoOutput` | `src/leso_guidance.h:1070-1250` |
| `LesoStack`:复位、`visionUpdate`、`step`、`updateRange`、`channelCmd` | `src/leso_guidance.h:1252-1652`(`reset` 1267,`visionUpdate` 1304,`step` 1359,`updateRange` 1504,`channelCmd` 1590) |
| `cameraAzimuthRate`(P16) | `src/advanced_hybrid_controller.h:73-80`(隔离期那四行是它的第二份拷贝,测试钉住两者逐位相等;`boresightAzimuth`(光轴方位)紧随其后) |
| `LesoInput` | `src/advanced_hybrid_controller.h:111-172` |
| `range_known`、`r_gate` | `src/advanced_hybrid_controller.h:955-956` |
| 横向律(方位角率律与观测器接管) | `src/advanced_hybrid_controller.h:978-1108` |
| 轴向速度律 | `src/advanced_hybrid_controller.h:1110-1219` |
| 垂直律、沿视线分量 | `src/advanced_hybrid_controller.h:1221-1448` |
| 推力矢量 | `src/advanced_hybrid_controller.h:1493-1649` |
| 地面发射助推、姿态参考的 EMA 与限速 | `src/advanced_hybrid_controller.h:1651-1830` |
| 两通道角速率、相机方位保持(P16)、航向 | `src/advanced_hybrid_controller.h:1832-2013`(保持 1929-2012,航向 2000-2012) |
| 油门、机体速率的钳位、保持的并入 | `src/advanced_hybrid_controller.h:2015-2065` |
| MISSION 云台指令的律(P17) | `src/gimbal_command.h`(`gimbalPoseFresh` 97、`gimbalPitchRateCommand` 119、`gimbalCommandReference` 171) |
| 纯函数律(`pixelToLosNav` 在 17) | `src/guidance_limits.h` |
| 参数声明与加载、`[LESO-CFG]` | `src/interceptor_node.cpp:136-475、477-851`(日志在 766-780) |
| 雷达中段:`process_radar`、`fill_cache_from_radar`、`bbox_matches_radar`、`update_vision_handover` | `src/interceptor_node.cpp:944-1171` |
| `bbox_callback` | `src/interceptor_node.cpp:1173-1401` |
| 导引状态块 | `src/interceptor_node.cpp:1439-1484` |
| MISSION 云台指令的发布(P17;定时器自己的提前返回之后、任务自己的分支之前) | `src/interceptor_node.cpp:1553-1614` |
| 捕获与终端 | `src/interceptor_node.cpp:1733-1837` |
| `step` 的调用与 `LesoInput` 的填写 | `src/interceptor_node.cpp:1838-1918` |
| 调试数组 | `src/interceptor_node.cpp:2017-2117` |
| 任务起点的复位 | `src/interceptor_node.cpp:2206-2279`(云台指令的框时间在 2261-2262) |
| `imu_callback`(其中 `a_world` 与本机速度的积分在 2407-2410) | `src/interceptor_node.cpp:2352-2420` |
| `gimbal_callback`(其中云台位姿到达时间在 2436;P17 的位姿年龄门读它) | `src/interceptor_node.cpp:2422-2438` |
| 仿真任务脚本的参数写入(`apply_interceptor_profile`) | betaflight `src/test/sitl/airsim_intercept_mission.py:171-227` |

### 0.8 文档之外:已清理的和有意留着的

对齐文档时扫描了包里文档之外的全部说明文字和注释,过时的都已修正,清单在 P11 第 2 节。下面这些是有意留着的:

- `prototype/leso_core.py`:仍是 2026-11 的设计(`b0 = s/L_nom`、Kalman η、钳位之后的 cos²),没有移植。文件头已注明它是设计记录,不是 C++ 栈的镜像。
- `EtaSlopeEstimator::widthAt`:只有测试在读。
- `.github/copilot-instructions.md` 是 `AGENTS.md` 的节选(带着一份缩短的 Pitfalls 节),没有 leso 后端那一节,不是镜像(`CLAUDE.md` 已改口)。
- `tools/airsim_diag/`:整个目录被 git 忽略,只在本地;它的回放工具按录制时的参数工作。

## 1. 目标与范围

针对**高动态目标**(AirSim 轨道气球 ≤5 m/s / ROS harness CT 目标 15 m/s·ω0.3 / 正弦规避),实现 leso.md 定义的:

1. **陀螺解耦视线滤波** —— 像素射线经时间戳对齐的相机位姿(含云台运动)投影到世界系,得与机身旋转完全解耦的 (λ_az, λ_el);
2. **多速率三阶 LESO** —— IMU 速率预测(法向比力投影驱动)+ 视觉到达校正,同时输出滤波视线角速度 λ̇ 与目标机动集总扰动 d̂;
3. **无测距 τ-导引** —— 视觉尺度膨胀率 η = ṡ/s = 1/t_go 的 α-β 滤波;
4. **三通道控制** —— 偏航锁定(前馈 λ̇_az)+ 法向 LESO-APN(比例导引主项 + d̂ 前馈 + 平滑滑模项)+ 切向追击(垂直 FOV 保护)。

> **2026-12-24 旁注**:第 3、4 条不是现行实现。η 来自框尺寸的斜率拟合;法向律是 `N·Vc_own·λ̇`,`d̂` 前馈默认关闭;没有切向追击通道,轴向是控制器共用的速度律。第 1、2 条仍然成立,只是预测在控制定时器里,不在 IMU 速率上。详见 §0。

**不做**(本阶段): RK3576 500Hz 实机移植、NPU 检测器、雷达中段与 LESO 的融合(LESO 后端纯视觉;雷达路径不动)。

**交付顺序**(用户指定): 研发计划(本文) → Prototype(纯 Python) → C++ 集成 → AirSim 仿真验证。

## 2. 与现有系统的关系(集成映射)

现有栈(全部已读源码核实):

```text
airsim_tracker ──bbox 30Hz──┐
apm_bridge ──IMU(姿态+比力)─┤→ interceptor_node_relative_imm_ukf ──ControlCommand──→ apm_bridge → SITL betaflight
apm_bridge ──/fpv/gimbal────┘   (bbox→IMM-UKF 10D→PN/IBVS→倾转矢量+双通道速率律)
```

LESO 后端**插入导引路径,复用全部基础设施**:

| leso.md 概念 | 现有栈对应 | 复用/新建 |
|---|---|---|
| 虚拟稳定系 V(z 下) | 世界系 G(**ENU z 上**),FC 姿态即陀螺传播(§4.2 符号换算) | 复用 |
| Ring Buffer + SLERP 延迟对齐 | `camera_pose_history.h`(时间戳环+SLERP+50ms 新帧保持,已闭环修复过竞态) | 复用 |
| 像素→视线向量 | `pixel_to_los_nav()`(RDF 光轴系,R_b2c 合成自 q_C_W) | 复用 |
| 500Hz IMU 预测 | `imu_callback`(sim 100Hz / 真机更高;结构速率无关,dt 显式) | 新代码挂此 |
| 法向比力 a_M⊥ | `a_world = R_b2n·f_B − g·ê_z`(imu_callback 已算 dv_own 同源量)投影到 (ê_az, ê_el) | 新代码 |
| η 膨胀率滤波 | bbox `size_x` 通道(与 IMM-UKF 尺寸通道同源;**用 size_x/fx,不用 √(wh)/(fx·fy)** —— 与现有宽度锚定约定一致,免受姿态变化的高度通道污染) | 新代码 |
| 加速度→(推力+角速率) | `AdvancedHybridController` 尾段: 倾转矢量构造/倾角帽/EMA/slew/双通道速率律/油门 | **复用尾段**(§4.5) |
| 偏航锁定 | 现有航向通道 `omega_z += K_yaw·wrap(az_los−az_bore)`;增加 λ̇_az 前馈 | 扩展 |
| 任务门控(capture/brake/coast/fly-through,均键于 r_est) | IMM-UKF 的 r_est | **IMM-UKF 并行运行仅供门控与日志**,LESO 只换导引(§4.6) |

**关键论断——LESO 的尺度不变性**: b₀ = s/L_nom,其中 s = bbox_px/fx ≈ W_true/R。取 **L_nom ≡ estimation.w_guess** 则 b₀ ≈ (W_true/w_guess)·(1/R):宽度先验误差 k 仅使等效导航比 N_eff = N·V_c·(L_nom/W_true) 偏差 1/k —— 与 IMM-UKF 相同的宽度敏感性,但**不污染任何距离门控**(LESO 无距离状态),这是相对优点。

> **2026-12-24 旁注**:
> - 表里 `500Hz IMU 预测` 一行不成立:预测在 `control_timer_callback` 里,按 `control.rate`(剖面 100 Hz)运行,`dt` 显式。
> - 表里 `η 膨胀率滤波` 一行不成立:斜率拟合读像素尺寸 `√(宽·高)`,不除焦距。
> - 表里 `任务门控` 一行不成立:`leso` 后端的门控不读 IMM-UKF 的 `r_est`。
> - 上面的“关键论断”描述的是 2026-12-21 删除的设计。栈里没有 `L_nom`,`b₀ = clamp(1/R_sf, 0.005, 2)`;法向律是 `N·Vc_own·λ̇`。“不污染任何距离门控”现在以更强的形式成立:宽度先验不进导引的任何一条路径。详见 §0。

## 3. 分阶段计划

> **2026-12-24 旁注**:P0–P5 已于 2026-11-16 至 11-20 做完。各阶段的“产出”和“门”是当时的计划,实际形态见 §0 和下文的日志。

### P0 设计定案(本文件 §4,数学对抗验证工作流结论回填)
产出: 冻结的离散校正公式、ENU 基底与符号表、b₀/a_cmd 归一化、控制分配映射、门控策略、η 滤波增益、丢帧策略、ω_o 默认值。

### P1 纯 Python 原型(先行验证算法本体)

- `prototype/leso_core.py`: C++ 镜像 —— `MultiRateLESO3`(IMU 预测/视觉校正/丢帧策略/状态回放)、`EtaFilter`、`GyroDecoupledLos`(位姿历史+SLERP+ENU 角度)、`LesoGuidanceController`(三通道律 + 限幅)。
- `prototype/sim_test_leso.py`: 闭环仿真 —— 复用 ros2_sim_node 的四旋翼一阶速率模型+云台伺服+针孔投影+噪声;场景: `orbit_fast`(轨道 5/8 m/s)、`ct_15`(15 m/s 协调转弯)、`jink`(正弦横向 4 m/s²)、`hover`、`crossing`、`dropout`;对照基线 = 同动力学下的简化 PN(等效现有横向律)。
- **指标**: miss distance、全程 |λ̇| 残差、FOV 越界时长、d̂ vs 真值 a_T⊥/R 跟踪滞后、η vs 真值 1/t_go。
- **门**: 高动态场景 miss < 2 m(理想姿态跟踪下)、无 FOV 越界、丢帧 0.5s 不发散。

### P2 C++ 实现 + 节点集成

- 新头 `src/leso_guidance.h`(仅依赖 Eigen + 现有自由函数 `wrapAngle/tiltChannelRates/boresightAzimuth`): `MultiRateLESO3`、`EtaFilter`、`LesoGuidance`(输入 IMU/视觉/相机位姿,输出加速度矢量 + 偏航前馈)。
- 节点集成(最小侵入): 参数 `guidance.backend: "imm_ukf"(默认)|"leso"`;`imu_callback` 增加 LESO 预测分支(独立 `leso_mtx_`);`bbox_callback` 增加解耦视线解算+LESO 校正分支(IMM-UKF 路径原样);`control_timer_callback` 按 backend 分派到 LESO 导引 → 复用倾转矢量尾段。
- 单元测试 `test/leso_guidance_test.cpp`: 静止目标+机身剧烈旋转 → λ̇ 抑制 ≥20dB(当时 leso.md §1.3 的指标,现在是它附录 A.1 的 §1.3);阶跃机动 d̂ 收敛;角度环绕;η 钳位。
- **回归门**: `guidance.backend=imm_ukf` 下全部现有场景输出不变(行为级),`colcon test` 全绿。

### P3 ROS harness A/B

- 新增 harness 场景 `orbit_fast`(轨道 5→8 m/s 分档)、`jink`;`run_scenario.sh leso_*` 透传 `extra_params:=guidance.backend=leso`。
- A/B: 同场景同种子,backend 两档,比对 miss/min_range/单次通过/NaN 数。
- **门**: maneuvering 与 orbit_fast 上 LESO ≥ 基线(miss 或成功率),且名义场景不回归。

### P4 AirSim 验证

- 修改 `airsim_intercept_mission.py`: `apply_interceptor_profile` 增加 `--guidance-backend` CLI(默认不变);报告记录 backend。
- 标准统计命令(记忆定案): `/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py --config src/test/sitl/airsim_intercept_mission.yaml --balloon-motion orbit --balloon-orbit-radius 10 --balloon-orbit-speed {2.5,5.0} --no-interactive --guidance-backend {imm_ukf,leso}`;各 N=10,比对命中率/最近距分布/相机指向误差(mission 已监督 peak_camera_error,>vFOV/2+3° 即中止——直接检验偏航锁定)。
- **门**: orbit 5 m/s 档 LESO 命中率 ≥ 基线;2.5 m/s 档不回归;报告入 `report.json`。
- **2026-12-14 更新(上面的命令不能再照抄)**: 任务脚本不再调参, `--guidance-backend` 已删除。leso 臂去掉该参数即可(yaml 的 `guidance.backend` 就是 leso);要与历史的 imm_ukf 基线(当时任务脚本为 imm_ukf 强制 `gyro_attitude_during_mission=false`)可比, imm_ukf 臂写 `--param guidance.backend=imm_ukf --param estimation.gyro_attitude_during_mission=false`。

### P5 收尾

- 参数表(leso.* 全量)+ 调参口诀更新;AGENTS.md/CLAUDE.md 增补;遗留与 RK3576 移植要点(500Hz、isolcpus、延迟标定)。

## 4. 关键设计决策(已定案)

三视角对抗验证工作流(离散稳定性 / 几何符号 / 控制分配,数值复核)与 P1 原型闭环仿真共同定案。**已验证结论与文档 leso.md 的偏差均已实测**:

> **2026-12-24 旁注 —— §4 各条的现状**(详见 §0.4;2026-12-28 补第二后端与旧滤波的删除,见 P15):
> - **4.1、4.2** 仍是现行设计。4.1 之后(2026-11-25,P6)又把校正移到量测历元,并用存下的输入回放到当前;量测时刻早于历史环时改用二阶回推兜底(回推量不超过 0.2 s),一阶回推已弃用。
> - **4.3** 里已经失效的:`b₀ = s/L_nom` 和 `L_nom`(栈里没有宽度,`b₀ = clamp(1/R_sf, 0.005, 2)`)、`s = size_x/fx`(现在是像素尺寸 `√(w·h)`)、η 增益帽(`leso.eta_gain_cap` 加载但从不读;2026-12-28 删除,P15)、`cos²(el)` 天顶守卫(剖面 `leso.az_zenith_cos2: false`,单因子 `cos(el)` 且在钳位之内)、球面 5g 帽(没有,每通道钳位是 `leso.a_lat_max`,剖面 18)。仍然有效的:|λ̇| 调度 `N`、η 键近距衰减、`x₂` 死区、`d_max = 15`、`d̂` 前馈默认关闭。
> - **4.4**:默认和剖面的 η 估计器是斜率拟合(P7 续 28,2026-12-01 ~ 12-02;代码头注释记的是 11-30);对数域 Kalman 只作旧配置,2026-12-28 删除(P15)。`η̇ = η²` 留在拟合的外推律里。
> - **4.5**:高低通道不是附加项,而是垂直律本身(`leso.vertical_pn: true`,2026-11-25),另有沿视线分量;dither 在 `leso` 后端关闭(2026-12-28 连参数删除,P15);剖面 `leso.yaw_ff_gain: 0.0`。复用尾段和关闭几何 APN 两条仍然成立。
> - **4.6**:门控不再读 IMM-UKF(2026-12-21,P8;IMM-UKF 本身 2026-12-28 删除,P15):所有距离门读尺度无关的相对矢量,距离未知时 `r_gate = ∞`。“绝不用 dead-reckon 的角度”仍然成立。
> - **4.7**:一阶回推加 ZOH 连续修正是被放弃的变体(见 4.1 的 (a));现行是上面 4.1 旁注说的历元校正加回放。
> - **4.8**:没有 `L_nom`;`ω_o` 的声明默认仍是 15,节点上限 22,剖面飞 8;`η_gain_cap` 已删除(2026-12-28,P15)。丢帧策略里仍然有效的是弛豫那一半:视觉断流超过 1 s 后 `d̂` 以 1.5 s 的时间常数衰减。间隔超过 0.3 s 的帧不再由新息门拒收,而是直接让观测器复位到测量值。

- **4.1 多速率校正 = 极点匹配单次校正(pole-matched one-shot),弃文档批式与 ZOH 保持两种方案。**
  当时文档 §6.2(现在 leso.md 附录 A.1)的批式增益数值验证 **过热 2.76×/3.29×**,离散误差谱半径 **ω_o>25.5@30Hz 即发散**(ρ=18@100ms 丢帧);σ_x2=0.171 rad/s 超其自定指标 3.4×。
  会话内先后试了两种替代: (a) ZOH 保持新息连续修正——闭环稳定但**阶梯偏置** ~λ̇·T/2 经 β₃ 积分使 d̂ 在高 λ̇ 铁轨(实测 d̂ rms 12.5 vs 真值 1);且把 x₂ 外推进入新息会构成 +β₂·age 正反馈(x₂ 铁轨)。(b) **最终形式**: 每帧一次校正 x += K·e,K=[1−m³, 3(1−m)²(1+m)/(2T), (1−m)³/T²],m=e^(−ω_o·T),T=帧间隔——全部离散误差特征值精确落在 m(数值验证 1e-5, ω_o∈[12,26]×T∈[1/60,0.2] 全域),任意间隔无条件稳定,无帧间校正故无阶梯偏置;单测 x₂ rmse 0.019 rad/s、d̂ 误差 0.075 rad/s²(正弦 d=0.6cos(0.3t))。配套: 新息自适应门 10σ(测量噪声+x₂ 漂移)cap 0.35rad;间隔>0.3s 直接 reset;连拒 3 帧软复位(x₁ 吸到测量、x₂=x₃=0);**测量噪声调速器**( |e| EMA 比例缩放增益,AirSim 实测 λ_az 帧间 rms 24.7°/max 359° 时降档防铁轨)。

- **4.2 ENU 基底与符号表**(文档为 NED 系,直接照抄 = 俯仰通道镜像,同 1104 反向发射失效类):
  λ_az=atan2(q_y,q_x), λ_el=**+**asin(q_z)(ENU 正上);ê_R=[ce·ca, ce·sa, **+se**], ê_az=[−sa, ca, 0], ê_el=[−se·ca, −se·sa, **+ce**](右手系 ê_az×ê_el=ê_R;文档 NED 三基为左手系)。a_world=R_b2n·f_B−[0,0,g](复用 imu_callback 现有算式)。单元断言: 目标在上方⇒λ_el>0、垂直上加速度⇒a_M,el<0。

- **4.3 增益归一化与限幅**:
  b₀=s/L_nom,s=**bbox size_x/fx**(与现有尺寸通道同源,弃 √(wh)——高度通道受姿态污染);**L_nom=估计器锁定宽度 x(9)(w_guess 兜底)**(历史设计;2026-11-30 起代码里 L_nom 恒为固定的 estimation.w_guess,见"续 26")——L_nom=0.45 常数对 W=1.5 气球使 N_eff 塌缩到 1.2 ⇒ 3.15m 脱靶(验证代理闭式推演);η 增益帽(η_gain_cap=2.5,防 N·Vc/R 末端 16/s×姿态滞后失稳);η 键近距衰减(η∈[1,3]→floor 0.4,C++ lateral_decay 对应物);**|λ̇| 调度 N**(5.5→4.5 over |λ̇|∈[0.4,1.0]:慢视线高 N 精确前置、快视线低 N 保稳定——orbit_5 1.8m→0.9m 的关键);x₂ 死区 0.015;az 通道 cos²(el) 天顶守卫;球面 5g 比力帽 + 每通道 12 m/s² 帽;d_max=15 rad/s²(40 是纯噪声裕度)。**d̂ 前馈默认关闭**(d_ff_gain=0:扫描中净负贡献——d̂ 含 2ηλ̇ 且滞后 ω_o⁻¹,高动态下反相注入;保留 b₀>0.10 近距门控的实验开关)。

- **4.4 η 滤波**: [ξ,η] 对数域稳态 Kalman,**η 预测用 η̇=η²(常速逼近精确式)**——CV 预测中段低估 η 30-50%,直接饿死 N·η 前置(实测: orbit_fast 1/5→5/5 命中、orbit_5 1.8→0.9m 的最大单项改进);首帧测量初始化 ξ、η=0.3;测量噪声 r=(σ_px/size_px)² 自适应;η 钳位 [0.25,10]。
- **4.5 控制分配(C++ 集成形态)**: **复用现有尾段,弃当时文档 §7.4(现在 leso.md 附录 A.1)的矢量分配**(T=m|f|, z_B=−f/|f| 在倾角帽生效时垂直过爬 +3.5 m/s²——正是历史 brake-climb 失效)。映射: a_h = att_bank·(a_cmd_az·ê_az 水平投影) + 现有轴向链(K_fwd·(v_des_eff−v)+死区+转弯半径帽+终端地板,方向 ê_los_xy);a_z = 现有级联垂直;LESO el 通道作为终端段(r_est<terminal_tilt_range)内斜坡引入的 ≤3 m/s² 有界附加垂直项;倾角帽/推力方位预算/抬头帽/FOV 钳位/EMA/slew/双通道速率律/**垂直优先油门** (a_z+g)/cos(tilt_actual) 全部不动。**LESO 激活时关闭几何 APN 项**(x₃ 与 K_apn 重建同一量,双前馈≈1.8× 过前置);观测性 dither 保留(IMM-UKF 仍需单目尺度,b₀=s/W_locked 时 dither 对 x₃ 泄漏恒为零)。偏航锁定: ω_world(2) += K_yaw·wrap(az_los−az_bore) + k_ff·x₂_az(k_ff 0.5→1.0 分阶段,世界系速率=λ̇_az 无需文档的 cosθ·secφ 换算)。切向追击不超 tan(max_tilt)·(a_z+g)≈6.9 m/s²(文档 15 m/s² 超验证包线)。
- **4.6 门控策略: IMM-UKF 并行运行,仅供距离键控门控与日志,LESO 只换导引**(验证代理定量: η→距离在 capture_range 分辨率下不可解,η=2 对应 R∈[4,17.5]m 跨 Vc∈[8,35];capture/coast/fly-through/terminal_tilt/brake 全键于 r_est)。LESO 角度修正只用像素+位姿解算的 λ,绝不用 dead-reckon 的 cache 角度。
- **4.7 t_cam 对齐**: 相机位姿环(at+SLERP+50ms 新帧保持,现有)已覆盖;t_cam 时刻状态对齐用一阶回推 x₁(t_cam)≈x₁−x₂·lag 做新息门(0.35 rad),修正本身按 4.1 的 ZOH 连续式(无需状态历史回放,原型已验证足够)。
- **4.8 默认参数**(30Hz 视觉+100Hz IMU,原型扫定): ω_o=**15**(22 的 σ_x3 噪声经 1/b₀ 放大 22-43 m/s²,尾段 EMA 又把有效带宽压到 ~1Hz——高 ω_o 只喂噪声);N=5.5 调度;η_gain_cap=2.5;L_nom=动态 x(9)(同上,2026-11-30 起恒为固定的 w_guess);视觉时延对齐靠位姿环;丢帧 >1s 停修正+d̂ 弛豫(τ=1.5s),再捕获由 0.35 rad 新息门拒绝野帧。

### P1 结果(prototype/sim_test_leso.py,--seeds 5,共 100 次)

| 场景 | LESO miss | PNG 消融 | 备注 |
|---|---|---|---|
| hover/crossing/jink/dropout/noise/wrong_w | **5/5 命中** 0.83-1.00m | 5/5 | 全零 FOV 越界 |
| maneuvering(=C++ 基线场景 4.5m/s ω0.3) | **5/5 命中** 0.90-0.98m | 5/5 | C++ IMM-UKF 0.06m(其 harness 无 50ms 时延) |
| orbit_5(AirSim 上限 5m/s) | **5/5 命中** 0.88-0.96m | 4/5,最差 1.13m | |
| orbit_fast(8m/s) | **5/5 命中** 0.87-1.00m | 部分 | |
| ct_hard(10m/s²,2× AirSim 上限) | 1.04-1.60m 近失 | 1.09-1.44 | 物理极限区,双后端同级 |
| 解耦自检(±30° 摇晃+锁定平移) | **177.6 dB 抑制**(σ 43.4°→0.000°),λ̇ 残余 <0.0001 rad/s | — | 当时 leso.md §9 阶段一的指标(现在在它附录 A.1)≥20dB 超额达标 |

### P3 结果(真实 C++ 节点,run_scenario.sh 双后端同场景)

| 场景 | IMM-UKF 基线 | LESO 后端 | 结论 |
| --- | --- | --- | --- |
| nominal(回归) | 命中 5.14s 0.12m | — | 默认路径零改动 ✓ |
| maneuvering | 0.18m 命中 | **0.11m 命中 @4.56s** | LESO 更快更近 |
| orbit_5 | 0.22m 命中 | 0.23m 命中 | 平手 |
| orbit_8 | **1.36m 脱靶** | **0.64m 命中** | 高动态档决定性优势 |

`colcon test`: drone_interceptor 4/4 全过(含新增 leso_guidance_test;apm_bridge gimbal_node_test 1 失败为先前已存在、与本工作无关)。

> **阅读提示(2026-12-24)**:从这里到 P8 之前是按日期的调试日志,后面的条目取代前面的。其中几句话读起来像现行设计,实际已被取代:2026-11-19 的“终配置冻结于 apply_interceptor_profile”(12-14 起任务脚本不再写调参值,调参只在 yaml 里;它只写仿真自己的那几个键:相机、`imu_bias`、`controller.v_des`、`leso.debug_topic`、`leso.aim_drop_m`,以及脚本悬停交接的 `controller.standing_start`);11-20 的“SFT 替代 `r_est` 键控的全部轴向堆栈”(剖面里 SFT 关,轴向律读 `R_sf`)、“freeze_width 只影响 SFT 触发前的轴向帽”(`leso` 后端完全不读它)、“骑视线垂直律”(现行是高低通道 PN)、“APN 偏置 `kR` 0.5”(剖面 0)。现行设计以 §0 和 P8–P10 为准。

### P4 AirSim 调试记录(2026-11-16,链路打通过程)

1. **首轮失败三连**(miss 7.5m / 相机护栏中止 36-51°)。逐层定位:
   - 排除坐标系错误——诊断脚本两次掉进 ENU/NED 90° 轴换算陷阱(atan2(E,N) vs atan2(N,E));扣除换算后 λ 测量全程正确(el +37.3° vs 真值 +36.9°,FC↔AirSim 偏航差仅 ~2°)。
   - 任务中实测:**λ_az 帧间 rms 24.7°、max 359°、raw bbox u 抖 268px**(el 仅 2.2°)——AirSim 检测器在快速偏航下框中心极不稳定,远超 harness 1.5px 模型;单次校正 K₂≈11 把 0.4rad 跳变直接变 x₂/d̂ 铁轨,偏航前馈把噪声 x₂ 灌进 ω_z → 云台甩飞正反馈。
2. **部署级鲁棒化**(双端落码): 偏航前馈 EMA(τ0.2s)+帽 0.5rad/s;观测器增益噪声调速器(|e| EMA 降档,floor 0.15);连拒 3 帧软复位;控制侧 λ̇ EMA(τ0.25s)+死区 0.03;a_lat 帽 8;L_nom 默认固定 w_guess(AirSim 估计器宽度漂至 2.0 vs 气球 1.2)。
3. **接线 bug 教训**: 节点 declare_parameter 默认值覆盖 struct——首批参数未进 AirSim,修线后生效。
4. **修线后 orbit 2.5m/s 单轮**: 干净全程,最近距 **2.30m**(峰速 19.65m/s 穿过),中段指向峰差 13.6°,RTH 正常。距 1.0m 阈值差 1.3m——末段精度待调(η 帽 2.5 在 R<3m 截断前置;20m/s 穿越下 0.07s 时序差≈1.4m)。
5. **统计批 #1 结果**(orbit r=10,发射器剖面,每轮独立 workdir):

   | 档位 | 后端 | 结果 |
   | --- | --- | --- |
   | 2.5 m/s | LESO | (批次 2 轮因脚本目录撞名未跑;前述单轮 2.30m) |
   | 5.0 m/s | LESO(初调参 N=5.5/yaw_ff=1) | 3/3 中段相机护栏中止(45.3/38.5/67.2°) |
   | 5.0 m/s | **imm_ukf 基线** | miss 1.64m / **命中 0.748m** / 中止 29.2° |

   结论: 5.0 档对双后端都难(基线 1/3 干净命中);LESO 初调参在 AirSim 噪声下中段发散,基线的重平滑存活但末段精度一般。

6. **迭代 #2(v2 增益剖面)**: N 4.5/4.0、yaw_ff 关闭、ctrl_tau 0.35、固定宽度先验 → **仍 3/3 中止**(40.7/44.0/63.4°)——增益类调整治不了发射段。
7. **迭代 #3(v3 = b₀ 键远距权限斜坡)**: 结构修复——发射翻滚段检测最混乱而 b₀≈0.02 使 N·η/b₀≈70×,全权限即刻 bang-bang 姿态;新增 `att_far = floor + (1−floor)·clamp(b₀/0.10, 0, 1)`(b0_auth_floor 0.15/b0_auth_full 0.10,基线 N_eff 远距调度的无尺度对应物):

   | 后端@5.0 | 结果 |
   | --- | --- |
   | LESO v3 | **3/3 全程飞完**(miss 4.20/2.21/2.24m,零中止) |
   | imm_ukf 基线 | 2/3 飞完(miss 1.64m / **命中 0.748m** / 中止 29.2°) |

   飞行可靠性反超基线;末段精度差 ~1.5m,指向中段权限地板(0.15)饿死前置。

### P4 终局(orbit r=10 @5.0 m/s,最终配置 = v3)

| 后端 | 运行 | 结果 |
| --- | --- | --- |
| **LESO v3**(b0_auth_floor 0.15) | 3 | **3/3 全程飞完**,miss 4.20/2.21/2.24m,零中止 |
| LESO v4(b0_auth_floor 0.30) | 2 | 1 中止(43.6°) + 1 飞完(3.57m)——越过噪声稳定性边界 |
| imm_ukf 基线 | 3 | miss 1.64m / **命中 0.748m** / 中止 29.2° |
| LESO @2.5 m/s(修线后单轮) | 1 | miss 2.30m,干净全程 |

**P4 结论**: LESO 后端在 AirSim 全链路(发射器剖面、真实检测器、云台、SITL)可用且**飞行可靠性 3/3 反超基线 2/3**;命中数暂落后(0 vs 1)——末段 ~2.2m 系统性 miss 的根因是远距权限形状(0.15 地板饿死中段前置,0.30 又触发发射段噪声失稳),**下一步不是抬地板而是改形状**:如按 b₀ 分段(发射后 2s 内 0.1 → 中段 0.35 → b₀>0.06 全权限)或按新息质量自适应。harness 侧(理想检测)LESO 全面 ≥ 基线,含 orbit_8 决定性优势——差距纯在检测噪声调理,收敛路径明确。

### P4 续: 用户复测调试(2026-11-19, r=8 @2.5 m/s)

用户手动复测 miss 14.55m。取证与修复链(全部落码+单测):

1. **η 滤波器噪声模型错误(主因)**: 尺寸通道按 σ=2px 建模, 实测跟踪器过界抖动 ±15-25%(107.9→133→120px)→ r 低估 ~5× → η̂ 剪裁在 0.25 地板(真值 0.5-0.8)→ PN 前置饿死 2-3×。修复: 乘性噪声模型 r=(σ_px/size)²+σ_frac²(σ_frac=0.15, 加性组合而非 max——max 型饿死干净检测器的快 η)+ 尺寸 5 点中值预滤 + q_eta 分环境。
2. **发射段观测器毒化**: el 测量 0.4s 内摆 ±0.9rad(俯冲翻滚检测离群)→ x2_el 0.6s 内铁轨。修复: 发射检疫(quarantine_s=2.5, 接受帧但冻结观测器)+ 每帧状态跳变硬帽(Δx₂≤0.35rad/s、Δx₃≤1.5rad/s²; K₂·e 单帧原本可达 3.9rad/s)。
3. **角度通道尖峰**: 尺寸有中值而角度没有——Hampel 直通+替换(3.5σ_MAD, 平滑信号零滞后; 纯中值给快 LOS 加 66ms 滞后、harness 快场景全灭)。
4. **双剖面架构**: 加固曾静默击穿 harness(orbit_fast 5/5→0/3)——struct/声明默认=热(harness), 冷剖面收敛到 mission 脚本 apply_interceptor_profile 层(部署检测器知识的归属地), yaml 载热值。
   - **2026-12-07 更新**:yaml 改为载**部署剖面**(用户要求:把 AirSim 任务脚本 `apply_interceptor_profile` 的控制参数同步进 `config/relative_imm_ukf_params.yaml`,真机与仿真同一套;`leso.*` 改 10 个值、新增 6 个键,`controller.max_yaw_rate` / `terminal_speed_los_rate_threshold` / `visual_speed_gain` / `visual_speed_floor`,`estimation.freeze_width` / `w_guess`;相机参数不动;`guidance.backend` 当时仍是 `imm_ukf`,同日稍后用户改为 `leso`,见本条末)。任务脚本对 leso 后端仍写同值,仿真里 leso 各臂的有效参数逐键不变(158 键,与在飞批次落盘的 `interceptor_parameters.yaml` 一致)。harness 的热剖面起初由 `prototype/run_scenario.sh` 的 `extra_params` 覆盖层保留,当晚改为跑冻结副本 `config/harness_params.yaml`(见本条末)。任务脚本带 `imm_ukf` 的那一臂现在也吃到这些 controller/estimation 键(行为变化,未飞过)。**同日续**:用户把 yaml 的 `guidance.backend` 改为 `leso`、相机段改为真机(SC233HGS,1920×1200 / 71.51°),并定下 `imu_bias` 规则(AirSim 全 0、真机用标定值 `[0.0026, -0.0014, 0.0675]`):任务脚本改为自己写节点的 `camera.*`(取自 `--hfov/--img-w/--img-h`,即仿真相机)和 `imu_bias` `[0,0,0]`,leso 设置(含 `standing_start` 声明)改看"生效后端"(yaml 是 leso 时不带标志也按 leso 走);launch 在 `use_simulation:=true` 时把 `imu_bias` 置零;harness 默认臂不变。用户随后把 yaml 定为真机值并提交(45bfefd):`controller.visual_speed_gain` 2520(= 2000 × 1333/1057,只按焦距缩放)、`estimation.w_guess` 0.8(真目标在真机相机上的有效宽度)、`controller.v_des` 40;静态测试对这两个随相机/目标变的键设 `REAL_MACHINE_ONLY` 例外。19:46 与 21:56 两个回归批(各 15 架)的有效参数与 16:06 批逐键相同(158 键)。**独立评审后的跟进**(12 个只读代理:3 个方向找问题,前 8 条重要发现逐条反驳核实,7 条成立):(1) `--guidance-backend imm_ukf` 臂原本只在 leso 分支写 `w_guess` / `visual_speed_gain`,会从 yaml 吃到真机的 0.8(冻结)与 2520——任务脚本改为对每个后端都写仿真侧的 1.3 / 2000(`SIM_TARGET_WIDTH_M` / `SIM_VISUAL_SPEED_GAIN`);(2) ROS harness 改为跑冻结副本 `config/harness_params.yaml`(= 584e722 的那份 yaml;`run_scenario.sh` / `run_one.sh` / `sweep_fov.py` 与 `ros2_sim_node.py` 的图像模型都读它),不再靠覆盖层逐键钉——同一天 yaml 的两次改动(后端、`v_des`)都曾把 harness 带偏;(3) launch 按 YAML 布尔读 `use_simulation`,与节点收到的一致;(4) `--param` 的解析提成 `apply_param_overrides`:数组值按列表解析,经它改 `guidance.backend` 直接报错,动了相机时告警;(5) `test/fake_bbox_publisher.py` 默认分辨率改 1920×1200——原先的 (768,480) 在真机相机主点左 8.2°、上 5.1°,无桨台架测试会朝假目标转;(5 之二是) `ros2_sim_node.py` 说明里的两终端手工启动原本不带 `use_simulation:=true`、会拿标定偏置去减无偏的仿真 IMU,已改;(6) yaml 里 20 段过时或错误的注释改正(参数集不变)。遗留(待用户定):`controller.visual_speed_gain` 2520 对 0.8 m 目标的图像限速是仿真的 1.6 倍(图像限速 ∝ 增益 ÷ 焦距 ÷ 目标宽度;保持仿真速度剖面约为 1552);`leso.aim_drop_m` 0.20 是仿真评分原点的偏移,真目标上等于系统性偏低 0.20/k m;像素门限(`terminal_speed_bbox_threshold` 40 px、`dither_max_bbox` 80 px)对 0.8 m 目标在约 0.78 倍距离(更晚)触发、无一处起决定作用,不必缩放;`bench_rig_params.yaml` 仍是旧副本(偏置全 0、相机 1536×960、无 leso 段);真机 profile 没开 `leso.debug_topic`;真机飞悬停交接需自带 `controller.standing_start=true`;节点 `interceptor_node_relative_imm_ukf.cpp` 里标着 TEMP 的调试日志块(约 1967–1979 行)未加锁读估计器状态,既有问题。**2026-12-08(用户决定)**:`leso.aim_drop_m` 真机目标设 **0.1**(任务脚本仍对仿真写 0.20;静态测试把它列入 `REAL_MACHINE_ONLY`);`controller.visual_speed_gain` 改为**自动计算**——新增 `controller.visual_speed_slope`(图像限速 = 斜率 × 距离,单位 (m/s)/m;默认 0 = 关,此时照旧用手填的 px·m/s 值),节点用它乘以解析出的焦距和 `estimation.w_guess` 得出逐像素增益(`image_speed_gain_px`,`guidance_limits.h`;启动时打印 `image speed cap: slope … x fx … px x width … m = … px*m/s over a … m/s floor`,斜率与手填增益并存时告警、斜率为负时拒绝启动)。yaml 写 `visual_speed_slope: 1.4554137179594566`(= AirSim 的 2000 px·m/s ÷ (1057.06 px × 1.3 m),位数取满使仿真逐位还原 2000)、`visual_speed_gain: 0.0`。于是同一个值两边通用:仿真 2000 px·m/s,真机 1552.38 px·m/s(fx 1333.28、0.8 m),同一速度剖面(12 m/s 限速都在 8.25 m)。任务脚本改写斜率常量 `SIM_VISUAL_SPEED_SLOPE`(单测钉住 斜率 × 焦距 × 宽度 = 2000,精确相等),离线回放工具 `replay_ctrl.cpp` 同步(其 `build.sh` 已重跑)。验证:`colcon test` 14/14(`controller_rail_exit_test` 5844 项:原有路径逐位未变)、静态测试 14/14、任务脚本单测 156(仍只有那 5 个既有失败);节点级(隔离域)真机 1552.38、AirSim 2000、harness 冻结副本无斜率照旧 600;重建后的节点飞了两批共 8 架(五场景各 1 + 悬停 ×3):四个发射架场景 4/4 命中(撞前脱靶 0.11 / 0.21 / 0.19 / 0.31 m),悬停 3/4(脱靶那架是既有的"opening_range"模式,相位 15°、横向 0.78 m;昨天到今天 32 架悬停里此前已有 4 架),8/8 返航;8 架的节点日志都是 `= 2000 px*m/s`,落盘参数对之前同臂只差这两个键。
5. **harness 新增 AirSim 模拟场景**: orbit_5_noisy(乘性尺寸抖动 18%)/orbit_5_spiky(+12% 帧角度尖峰 ±0.35 帧)——噪声调理可在 harness 迭代。

**结果**: harness 全恢复且更优(maneuvering 0.18 / orbit_5 **0.13** / orbit_8 **0.47**, 全命中); AirSim 同命令: 14.55m → {9.29, 7.44} 干净飞完 + 仍有 ~1/3 中段指向发散方差(tau 0.15 激进档中止率更高, 已回退 0.35)。

**遗留根因(明确)**: 中段指向方差 = 角度通道质量(x2 噪声 0.1-0.4rad/s vs 基线 EMA'd λ̇ 0.05)× tau 两难(0.35 稳定但前置滞后 → 7-9m miss; 0.15 敏捷但失稳)。出路: (a) 检测器侧角度质量(跟踪器时域平滑/锁定置信度输出); (b) 观测器改新息自适应 Kalman(每帧噪声在线估计替代固定 β 极点); (c) 远距权限形状按 b₀ 分段。三者都比 knob 调参高一档。
## 5. 风险清单(2026-11-19 全项闭环)

| 风险 | 状态 | 闭环方式 |
|---|---|---|
| 批式校正增益过大引发 x2/x3 噪声放大 | ✅ 已闭环 | 极点匹配单次校正(全域特征值=e^(−ωoT) 验证 1e-5)+ 每帧跳变硬帽 + 噪声调速器 |
| ENU/NED 符号错换(文档为 NED 系) | ✅ 已闭环 | §4.2 ENU 右手基底 + 单测不变性断言;诊断两次踩 90° 轴换算陷阱后实测确认 λ 全程正确 |
| 云台与文档假设(捷联)不符 | ✅ 已闭环 | 完全复用 IMM-UKF 验证链(q_C_W+位姿环+pixel_to_los_nav);当时 leso.md 的 §V2.1(现在它的附录 A.2)已修订对齐 |
| L_nom=宽度先验误差放大导引增益 | ✅ 已闭环 | L_nom=固定 w_guess(部署);**升级发现**: w_est 收敛方差(0.56↔0.81)是运行间 miss 方差根因 → freeze_width 按检测器等效宽度冻结(当时 leso.md 的 §V2.4,现在附录 A.2) |
| 与 IMM-UKF 并行导致行为耦合 | ✅ 已闭环 | 门控只读 + 单向 UKF→LESO(use_estimator_los,坐标系/云台全对齐 IMM-UKF 设定);默认路径零改动(harness/基线回归全绿) |
| AirSim 场景上限 5 m/s 不够"高动态" | ✅ 已闭环 | harness orbit_8/orbit_5_noisy/orbit_5_spiky(乘性尺寸抖动+角度尖峰);8m/s 档 LESO 0.47m 全命中 vs 基线 1.36m 脱靶 |
| (新增)部署检测器角度噪声(24.7°/帧) | ✅ 已闭环 | 发射检疫 + Hampel + 噪声调速器 + UKF-LOS 量测源(AirSim 剖面);根治路径留档 |
| (新增)轴向末段失速(轨道目标 λ̇ 门反向) | ✅ 已闭环 | 视觉帽地板 11m/s + 等效宽度校准 + λ̇ 门 0.6(当时 leso.md 的 §V2.4,现在附录 A.2);Vc 失速(15.5→−0.7)消除 |

> **2026-12-24 旁注**:第 4、5、7、8 行描述的是宽度先验和 IMM-UKF 量测源那一版设计,已被取代(2026-12-21):`leso` 后端没有 `L_nom`,不读 `freeze_width`,不读 IMM-UKF 的状态(`use_estimator_los` 已删),观测器只吃实测视线;图像限速是斜率 × `R_sf`。第 1–3、6 行仍然成立。第 7 行留下的防护(发射检疫、Hampel、噪声调速器)都还在,第 1 行的每帧跳变帽也在。


### P4 终局 #2(2026-11-19 下午,r=8 @2.5 m/s,用户命令)

迭代链(每步实测驱动): η 乘性噪声模型 → 发射检疫+跳变帽 → 角度 Hampel → 双剖面 → **r_est 尺度方差根因**(w_est 0.56↔0.81, 3× 尺度误差致末段门早刹) → freeze_width(检测器等效 1.8) → 轴向穿透(视觉地板 11/增益 2000/λ̇ 门 0.6) → N_low 3.2 → UKF-LOS 量测源(用户定向: 对齐 IMM-UKF 验证设定) → N 5.0/tau 0.06。

| 配置 | 3-4 轮结果 | 命中 |
| --- | --- | --- |
| 初始(用户复测) | 14.55 | 0 |
| +检疫/帽/Hampel/双剖面 | 9.29 / 7.44 / 中止 | 0 |
| +视觉穿透(f11) | 1.35 / 6.82 / 6.18 | 0(0.33 真值见轨迹) |
| +N_low 3.2 | 1.52 / **0.94** / 1.14 | 1 |
| +freeze_width 1.8 | 2.99 / **0.84** / 1.21 | 1 |
| +UKF-LOS + N5.0/τ0.06(终配置) | **0.68** / 1.60 / 1.13 | 1 |

**终配置成绩**: 命中轮 0.68-0.95m(与基线最佳轮 0.74-0.98 同级,记忆已注明 1.0m 门限对该机体/场景本就"零裕量"),近失轮 1.1-1.6m;中止/失速/发散全部消除。剩余 0.3-0.6m 与运行间方差由到达几何+检测器角度质量支配——与基线的物理上限重合。所有配置冻结于 airsim_intercept_mission.py apply_interceptor_profile(leso 分支)。

### P4 终局 #3: 尺度无关架构(2026-11-20,用户新需求闭环)

**需求**: 应用场景无法预知目标尺寸,单目宽度估计不准(实测 w_est 漂移 0.56↔1.9 → 3× 距离尺度误差)→ 命中率不稳。要求导引不强依赖目标尺寸估计。

**调研**(scale-free-guidance-survey 工作流,被动导引头/τ-光学流两族完成,数值验证): 经典红外被动导引头几十年前就解决了无距离导引——**W 先验误差 k 只是等效导航比误差 N_eff=k·N**,稳态走廊 [2.5,6];**Vc 用本机速度投影替代**(k_own∈[0.6,1.6] 有界);**t_go=1/η、R̂=Vc_own/η 尺度无关**(η 的 W 在比率中严格消去);τ 到达律 Vc=2·a_brk/η(恒减速刹停律的 η 形式,W 严格消去)。

**实现(三层尺度免疫,全部落码)**:

1. **法向: Vc_own 乘积律** — a = N_eff·Vc_own·λ̇_f(Vc_own=本机带速度·ê_R,纯本机量测;η̂/b₀ 全部退出法向律)。调研数值验证: k_own∈[0.42,0.74] 下 miss 0.04-0.07m;旧 N·η̂·x₂/b₀ 形式在 η̂ 尖峰时有效增益 562× → 绕目标自旋(实测复现)。
2. **权限斜坡: η 键**(att_eta_on 0.5 + η EMA τ0.5)替代 b₀ 键——最后一条 W 泄漏路径(L_nom→b₀→触发点)清除;W 从导引全链路消失。
3. **终端(SFT, η_ema≥0.8 触发)**: 轴向 τ 律 Vc_des=2·a_brk/η_ema(地板 0.6·v_des 防残余高估刹停),替代 r_est 键控的全部轴向堆栈;垂直 el 通道帽加宽。η 尖峰误触发曾致 60m 处刹车(40.05m 确定性失速)——η_ema 触发修复。

**过程中发现并修复的三个 C++ 缺陷**: ①Hampel 窗零初始化污染(前 4 帧中值=0 → λ̂ 假负 → 反向转); ②LESO 基底 vs 估计器基底失配(横向/航向两通道基底分裂 → 滚转速率铁轨发散——二分定位,git stash 基线对照;**教训: 两通道必须共享单一基底**); ③Python τ 律符号错误(以 −dot 为正闭合 → 全速冲刺假命中,未真实验证律)。

**验证**:

| 环境 | 配置 | 结果 |
| --- | --- | --- |
| harness(理想检测) | Vc_own(无 SFT) | **6/6 命中** 0.09-0.68m(maneuvering/orbit_5/orbit_8 ×2) |
| harness **w_guess 6× 扫描**(0.5/1.0/3.0) | Vc_own+SFT | **3/3 命中** 0.19/0.53/0.23m — **尺寸先验免疫实证** |
| AirSim r=8 @2.5(诚实模式,无冻结) | Vc_own+SFT | 1.76/5.82/5.94 干净飞完 |
| AirSim + 冻结宽度(检测器过界标定 1.8) | Vc_own+SFT | **0.96 命中** + 2.4-3.85 |
| AirSim 同命令 | Vc_own(无 SFT)+冻结 | **0.81 命中** + 1.65/3.71 |

**结论**: 尺度问题已按架构层解决——W/尺寸先验从导引全链路(法向乘积/权限斜坡/终端轴向)清除;harness 下 6× 先验扫描全命中。AirSim 命中率与历史最佳调参同级(~1/3 + 1-4m 近失),残余方差为到达几何 × 检测器角度质量(与尺度无关,前已定位: 检测器置信度输出/新息自适应 Kalman 是下一步)。freeze_width 保留为**检测器过界标定**(固定传感器特性,非逐发估计),只影响 SFT 触发前的轴向帽。

### P5: 90% 成功率攻关(2026-11-20 下午,进行中)

**诊断链**(7 轮 miss 分解,全部数据驱动):

1. **全部 miss 为垂直过飞**(旧)——`vertical_closure_speed_limit` 用**指令**v_des_eff(11)算垂直闭合帽而实际水平闭合 21m/s → 垂直按 11 比例滞后 2×→ 过飞 1-3.3m。修复: **骑视线垂直律** `vz_des = Vc_own·sin(el)`(实测闭合+实测几何,同时到达由构造保证,W 零依赖)+ 闭合帽锚定 Vc_own。
2. **修复后 miss 转横向**(Rxy 2.7-4.7)——轨道目标前置缺口。修复: **尺度无关 APN 偏置** a_bias=(N/2)·kR·R̂·(d̂−2ηλ̇), R̂=Vc_own/η(kR=0.5 钳 ≤1,偏置帽 3m/s²;调研仿真 3.03→0.05m)。
3. **决定性统计规律**: 命中轮过靶速度 ~13m/s,miss 轮 21-24m/s——末段 20+ m/s 时横向需求超包线且时序预算仅 0.05s。修复: **慢终端** a_brk 6→4、速度地板 0.6→0.45·v_des(末段 5-9m/s,时序预算 4×;harness 验证 5/6,orbit_8 一轮 8m/s 目标对 9m/s 地板净闭合不足为已知权衡,用户场景 2.5m/s 无碍)。

**过程中教训**: AirSim 批运行期间禁跑 ROS harness(run_scenario.sh 清场 `pkill interceptor_node` 不分 ROS_DOMAIN,误杀批内节点→"did not acknowledge"假失败);批中 colcon 重建同样污染在跑批。

**慢终端批(6 轮)结果待回填。**

### P5 续: 全栈收敛与"APN 承重墙"发现(2026-11-20 晚)

**下午混乱的根因还原**(纪律性二分+种子确定性 harness 定位):
1. `setParams(p)` 在参数赋值**之前**调用——SFT/APN 参数从未进栈,全部实验跑在结构默认上(半天实验作废的元凶);
2. 修复后各"基线"测试误关了 **APN(kR=0.5)——它是承重墙**: 复现实验确证 SFT off + APN 0.5 = 0.21-0.30m 3/3,APN off = 20-60m 失速(轨道前置缺口无补偿→绕圈);
3. UE 后台运行并非根因(排除),harness 种子=42 确定性(排除运气)。

**全栈配置**(Vc_own 乘积律 + APN 0.5(η_ema 门) + SFT(双与触发: η_ema≥0.55 ∧ bbox≥40px; 慢终端 a_brk=4/地板 0.45·v_des) + 骑视线垂直 + 发射检疫 + Hampel):

| 验证 | 结果 |
| --- | --- |
| harness maneuvering/orbit_5/orbit_8 ×2 | **6/6 命中 0.08-0.96m** |
| Python W 先验扫描 0.6/1.5/2.5 | **9/9 命中 0.90-0.99m**(4× 先验不变) |
| AirSim p90 批(r1-3 旧刹车站, r4-6 早刹车 bpx40+剖面回热 τ0.12/N5.0) | 进行中 |

AirSim r1/r2(旧站): 垂直已完美(dz +0.04),纯横向 miss 4.0/2.6m@21m/s 穿越=SFT 刹车太晚(4 拍)。

### P6: 根因定位——全速率记录 + 离线回放(2026-11-25)

**起点**: 11-20 终批 fin(6 架次)与 v14(4 架次)均 0 命中,脱靶 1.2~4.9 m。降巡航速度的假设被数据否决。停止调参,改为"飞一次 → 离线分析 → 回放验证"。

**方法**(工具见 `tools/airsim_diag/`):
1. **全速率记录器** `recorder.py`: 以到达墙钟时间记录 /fpv/target_bbox、/fpv/gimbal、/mavros/imu/data、/fpv/control_command、节点 100 Hz 调试流 `/fpv/leso/debug`(69 个内部量),外加 AirSim 真值 40 Hz。
2. **判别分析** `analyze_rec.py`: 用不同时间偏移 δ 的相机位姿去旋转像素射线,对比同刻真值 → 时间对齐是否正确;按距离分带的方位/高低残差。
3. **离线回放** `replay.cpp`: 用真实 C++ 头文件(`leso_guidance.h`)重放记录数据,驱动方式与节点逐拍一致;改一行代码即可在同一份真实数据上对比修复前后。

**被数据否定的假设**(都曾写进过结论):
- ❌ "时间错位": δ*=0,原始"像素+位姿"视线在 12~70 m 全程只有 5~9 mrad 残差;强加 +80 ms 偏移反而让 std 涨到 55~78 mrad。
- ❌ "检测器抖动": 导引段测量干净。
- ❌ "UKF 污染方位": UKF 方位与同一帧图像的原始视线之差 0.1~0.2 mrad。
- ❌ 之前"喂入方位退化到 13°"的离线结论: 是分析脚本的时间对齐误差 × 视线转速造成的假象。

**根因(实测确认)**: LESO `visionUpdate()` 用**回推态** `x1 − x2·lag` 计算新息,却把按"量测时刻"设计的极点匹配增益直接加到**当前态**。bbox 到达比曝光晚 **87 ms**(p95 104 ms;harness 只有 50 ms,所以 harness 从未暴露)。新息衰减因子从设计的 0.22 变成 0.8~1.0(误差映射谱半径 lag=0: 0.607;80 ms: 1.172),x₁ 校正变慢而 x₂ 仍吃全额 K₂ 冲击:

| 证据 | 旧实现 | 修复后 |
|---|---|---|
| 合成用例(87 ms 时延)x₂ 误差 | 1.06~1.54 rad/s | 0.0055 |
| 真实飞行回放 x₂_az 误差(T−2.5~−0.7) | 0.699 rad/s,符号正确率 30~45% | 0.074(ω_o=8),100% |
| 同输入普通 α-β 滤波 | 0.061 | — |

此前所有单测都是 lag=0 那一行。**修复**: 量测到达时把状态回退到曝光时刻,在那里做 lag=0 的极点匹配校正,再用保存的本机加速度输入重放到当前时刻(历史环 64 拍);量测纪元略超前状态时先预测到纪元再算新息(否则 −λ̇·δ 偏差被 K₂/K₃ 放大成 3 帧极限环)。新增回归单测 `test_delayed_measurement`(50/87/120 ms 时延,含本机加速度输入)。

**同一轮里独立审计工作流(3 个只读视角)确认了该根因,并给出另外四条被记录数据证实的发现**:
1. **FC 姿态偏置**: 加速度计融合姿态在俯冲段比真值抬头 +5°~+9° → 惯性积分本机速度沿航向偏低 11~16%、爬升率虚高 0.8 m/s。改用陀螺积分姿态后误差降 6~14 倍(−2.19 → −0.34 m/s)。mission 脚本此前强制关闭该开关。
2. **瞄准点**: 气球视觉中心在被判分的 pawn 原点上方(蓝图网格偏移 45 cm × actor 缩放 1.5),且随距离变化(70→30 m:+0.45 m;12→6 m:+0.17 m)。
3. **SFT 参数从未生效**: `declare_parameter` 的默认值(η_on 0.8、a_brk 6.0)覆盖了结构体里调好的值(0.55、4.0)——与 setParams 顺序是同一类陷阱。
4. **指令推力的原始机体轴比力只兑现约 71%**(AirSim)——**2026-11-26 更正: 不是推力模型失配**。`sitl_parameters.yaml` 的 `motor_parameters`(10-10 标定的三次多项式,质量 2.0 kg)与 AirSim 机体(2.0 kg、4×22.76 N、推力与控制信号成正比、DShot 怠速映射)一致: 30 个架次实测交付推力/链路预测中位 0.991(稳态 1.00,增益与推力级别无关),多项式复现其标定 CSV 与现役机体都在 1% 内。0.71 的两个来源: (a) AirSim 沿机体上轴的气动阻力——`MultiRotorPhysicsBody.hpp` 顶/底阻力面按 π·D²/桨(4 倍桨盘面积),8~17 m/s 沿机体轴爬升时 2.5~11.4 m/s²,占指令推力平均 27.5%(0.99 − 0.275 = 0.72;主会话用另一种写法独立复算: 去阻力后 0.99~1.01,原始 0.70~0.72);(b) 桥的油门整形(1 s 满量程斜坡 + EMA)同样作用于力通道,4.9 g 发射的前 0.7 s 只交付 43%,而且是否生效取决于桥此刻的着陆状态(conf_r16 被旁路)。另一处真实不一致: FC 的 `ap_hover_throttle = 1275` 是固件默认值(与多项式和 AirSim 相称的是 1211~1213),ALT HOLD/GPS 返航的高度前馈因此要 1.28 g 而不是 1.0 g——不影响 OFFBOARD 拦截,待用户决定是否改。**判分用 60 ms 采样**,20~25 m/s 时会把真实最近距高估 0.1~0.5 m。

**逐轮效果**(同一命令: orbit r=8 m, 2.5 m/s, 巡航 20 m/s;真实最近距为 200 Hz 插值):

| 轮次 | 改动 | 判分 | 真实最近距 |
|---|---|---|---|
| 11-20 fin | 旧观测器 | 0/6 | 2.4~4.0 m |
| obs | 观测器修复 + 横向权限 8→14 + APN 关 | 1/4 | 0.84 / 1.60 / 1.14 / 1.05 m |
| v2 | 高低通道做垂直 PN + 陀螺姿态 + 瞄准下移 + SFT 轴向关 + W=1.3 | **4/4** | 0.62 / 0.55 / 0.51 / 0.60 m |

obs 轮的剩余误差: 垂直 +0.73~−0.78 m(方向不定)+ 沿迹 ±0.9 m(SFT 末端刹车);v2 轮: 垂直稳定 +0.25~+0.47 m(下移 0.675 m 过量,末端正确值约 0.17~0.27 m),横向 0.1~0.45 m(死区 0.015 rad/s 在 R=17 m 允许 ~0.3 m 残余)。

### P7: 收敛——两个仿真链路间歇性故障(2026-11-25 下午)

**逐轮效果(续)**:

| 轮次 | 改动 | 判分 | 真实最近距(200 Hz) |
|---|---|---|---|
| v3a / v3b | 瞄准下移 0.675→0.27,死区 0.015→0.004 | 1/1、**6/6** | 0.57;0.51 / 0.82 / 0.67 / 0.76 / 0.61 / 0.54(中位 0.64) |
| A | 瞄准下移 0.20,死区 0.004 | **4/4** | 0.82 / 0.78 / 0.56 / 0.52(中位 0.67) |
| B | A + `att_eta_on` 0.2 + `atten_floor` 0.8 | 3/4(第 4 架次被判 "dismissed",见下) | 0.79 / 0.52 / 0.78 / 0.57 |

A 与 B 在 n=4 下无差别 → **最终剖面取 A**(已写入 mission 脚本的 `apply_interceptor_profile`,用户的验收命令不再需要 `--param`)。脱靶分解(A):横向 0.49 m、沿迹 0.34 m、垂直 0.14 m(平均绝对值)——垂直已不是主项;瞄准下移 0.675/0.27/0.20 对应的平均垂直脱靶 +0.39/+0.20/+0.14 m(偏低),继续减小收益有限。

**故障 1:任务中途 OFFBOARD 被解除(B_r4,1/19)**。真值最近距 0.57 m(几何上命中),但飞控在离目标 2.2 m 时退出 OFFBOARD,桥随即发 DISMISS。逐项排除后定位到**仿真器 RC 源仲裁**:mission 脚本用 Python 线程以 50 Hz 向 SITL 的 UDP 9004 发 RC;UDP 桥静默超过 `UDP_BRIDGE_RC_FRESH_MS`(100 ms)后,固件改收 AirSim 插件的 0x23 HOST_RC 回退帧——那是一帧"所有开关都在低位"的默认值,其中 ARM 通道 1000 µs 被授权状态机当成"飞手关了 ARM 开关"(`pilotDisarmed`/`apiBlocked` 锁存)→ 主机权限被撤销。该架次的链路计数、主机控制流、IMU/云台/bbox 流在记录器里全程无断流(SITL 与桥都没停顿),所以缺口只能在 RC 的 UDP 通路(发送线程卡顿或 UDP 投递);记录器看不到这条通路,B_r4 的直接证据没有留下,下文用注入复现代替。

**确定性复现**(不改代码):任务开始后 4 s 对 mission 脚本进程 `SIGSTOP` 150 ms 再 `SIGCONT`。FC 侧 RC 镜像(`rc.csv`)在 +4.109~+4.161 s 出现 6 帧回退图样(1500/1500/1500/1000 + 开关全低),+4.14 s 桥打印 `Tracker OFF` → `Mission ended`,与 B_r4 签名一致。

**修复**(仅 SITL 代码,真机不编入):`src/main/rx/rx.c` 的仲裁窗口 100 ms → `MAX_INVALID_PULSE_TIME_MS`(300 ms)。依据:固件本身就会桥接短暂 RC 中断——RXLOSS 触发(150 ms)后**保持最后有效通道值 300 ms**;原窗口落在保持期之前,等于用一个"飞手关 ARM"的帧抢在保持逻辑前面。新窗口下 <300 ms 的发送端卡顿不改变任何通道;UDP 桥真停了时,回退落在保持期内(最后一次包后 300~320 ms < 450 ms),远早于 failsafe 第二阶段。代价:交互模式下摇杆桥停止后,回退从 ~100 ms 变为 ~300 ms(期间保持最后的杆量)。

**故障 2:跟踪器在末段自毁(23 架次中 21 架次)**。统计各架次 tracker.log:最近距前 0.1~0.3 s 几乎必然出现 `Box jump detected`,18 架次紧跟 `Persistent jump → re-initializing`。原因:近距离气球在画面里占 600~760 px,框中心因贴边裁剪/检测抖动游走 150~380 px,超过固定 150 px 阈值。按用户要求改为**位置跳变阈值随目标尺寸抬升**:`max(max_position_jump, position_jump_size_ratio × 两框较大长边)`,比例默认 1.0(跳变不到气球尺寸不判跳变);尺寸比例判据不变。新增参数 `position_jump_size_ratio`,单测 `airsim_tracker/test/test_box_jump.py`(含 B_r4 的 4 组真实框对)。

**遗留(未定位)**:RTH 期间 XY 位置估计失效(`navstate` 0x20 位掉落),B_r4(任务被解除后 3 s 起,持续 60 s)与 v3b_r3(下降段起,直到落地,落在离home 87 m 处)各一次;期间 GPS fix/卫星数/0x22 env 帧计数全部正常,机制未定位,下一批带 `SITL_RTH_TRACE=1` 复现。

#### P7 续: 确认批次 30 架次 = 24 命中(80%),新失效模式定位(2026-11-25 下午)

**批次 conf**(最终剖面 A + 跟踪器跳变新规 + RC 仲裁窗口 300 ms;SITL 带 `SITL_RTH_TRACE=1`):命中 24/30,真实最近距 0.49~0.94 m(中位 0.72)。两个已修的故障零复现(RC 回退帧 0/30;Box jump 0/30)。6 个失败架次全部与"相机指向"有关,经两路独立反驳验证(data / code)分成三类,**均与跟踪器跳变规则改动无关**(失败架次任务期间框 ≤ 115 px,判据与旧规则逐位相同):

| 类 | 架次 | 链路 | 证据 |
|---|---|---|---|
| A 云台窗口 | r8、r16、r18、r13 | 机头在 18~52 m 处就抬到视线方向 20° 以内 → 纯俯仰云台的静默限位(相机必须高于机头 20°,`airsim_gimbal.cpp:301-312`,来自任务剖面 `pitch_mission_max=70`,真机参数文件同值)把相机拖着上仰 → 气球滑出画面下缘 → 跟踪器丢失 / 脚本保护终止 | 关节角钉在 18.6~19.7° 达 1.2~4.4 s;跟踪器 LOS 全程正确(像素与真值差 0.3~5°);24 个命中架次也碰同一条限位,但只在最近距前 0.2~2.4 s、距离 17~29 m |
| B 跟踪器冻框 | r17(r18 中段) | 导引在 +3.25 s 指令横滚角速度 +1.68 / +2.20 rad/s,坡度 37~62°;纯俯仰云台在带坡度时机头指向偏出 atan(tan(关节角)·sin(坡度)) ≈ 21~29°,气球以 250~900 px/s 扫过画面,NanoTrack/DCF 框冻住约 1 s 仍按 valid 发布;YOLO 全图重检测到的真气球被"连续 3 次跳变"规则拒绝(中间一次漏检即清零) | 真值预测像素 (703,589) → (-43,878),发布框钉在 (765~786, 556~565) |
| C 发射交接 | r9 | +0.30 s 机体重力锁定(姿态置平、速度清零、冻结 0.1 s),陀螺却继续输出 −158.6 °/s 到 +0.405 s → SITL 飞控姿态估计偏 9~12°(命中架次 ≤ 2~5°)→ 比指令更低头、闭合更快 → 垂直律饱和太晚 → 从气球下方 2.1 m 掠过 | 真值 pitch −9.5° → 0.00°、速度恰为 0;陀螺 55 帧恒定 |

**A 类的上游(已核实的事实,因果仍在验证)**:这 4 架次里飞控/节点的姿态估计带 5~26° 偏差(r8 从 +0.2 s 起 +4.9~+7.8°;r16 从 +3 s 起 +7~+12.5°;r18 +3.5~+5.5 s 达 +18~+26°),命中架次平均 −0.3~−2.2°。偏差产生于快速俯仰瞬变(发射翻身约 160~200 °/s;检疫期 2.5 s 结束时的指令突跳,r16 −1.64 rad/s、r7 +1.31 rad/s),AirSim IMU 在这些瞬变中输出"保持值"(r18: −141.8 °/s 恒定 0.15 s 而真值 136 → 206 °/s)。待验证的机制: 偏差 → 节点惯性速度被重力泄漏污染 → 到达包络(35 m)内的"垂直可达性轴向限速"(爬升率取 max(|v_z|,2))把速度压到 ~8 m/s → 抬头刹车 → 相机出窗。

**RTH 的 XY 失效(r26,同类: B_r4、v3b_r3)已定位并修复**:不是数据源问题,是 **SITL 时基的数据竞争**。`sitl.c` 的 `micros64()/millis64()` 用非原子的静态累加器 `out += (now − last)·simRate; last = now`,被多个线程并发调用;读时钟较早的线程在别的线程已推进 `last` 之后才做加法,加进去的是负的 delta——双精度下几百 ns 的负 delta 就是 2^64−δ,四舍五入成 2^64,`out + 2^64` 超出 uint64,转换(未定义行为)在 x86-64 上得 0,时钟从零重计。r26 在飞行中 `millis()` 67831 → 0(`micros()` 不受影响),`updateVirtualGPS()` 的 `cmp32(now, nextUpdateTime) > 0` 门从此再不成立(截止时间被留在 68 s 之后),GPS 戳冻结 → `gpsHasNewData()` 恒假 → XY 量测超时 3 s → `FP_ABORT_ESTIMATOR`、下降锁存,落在离 home 68 m 处。r15(解锁状态下 16617 → 3)给出了定量证据:GPS 戳在 ms = nextUpdateTime+1 时恰好恢复。同一签名在 r4/r10/r25 出现在落地/上锁时(无害)。**修复**: `last` 只经 CAS 前移、每个区间只加一次(`simClockNanos`),host 压测: 旧实现 5 s 内 266 次倒退,新实现 0(`src/test/sitl/sitl_timebase_race_test.c`)。

**r9 的 RTH**是另一种签名:XY 始终有效,返航三次中止(前两次符合 30 s 无进展 `FP_ABORT_STALLED`,最后一次 `FP_ABORT_MAG_FAULT`=5),飞控姿态与真值相差约 30°/100°——该架次发射时的姿态偏差如何演变成返航阶段的大偏差未定位。

**脚本保护逻辑本身正确**:相机误差指标与记录重算一致(中位差 0.05°);"camera points away" 门限 27.4°、距离 >12 m、持续 0.5 s,在 6 个架次里行为都正确。

#### P7 续 2: 导引 respecting 云台窗口(2026-11-26)

用户决定: 真机上这扇窗口不是硬约束,但仍要导引尊重窗口(不靠放宽仿真参数过关)。

**改动**(`advanced_hybrid_controller.h`, `set_gimbal_window(window_min_deg, keep_frac)`;节点参数 `controller.gimbal_window_min_deg`(默认 0 = 关)与 `gimbal_window_keep_frac`(0.5)(两个键 2026-12-30 起在 `gimbal:` 组里,见 P19)(两个键 2026-12-30 起在 `gimbal:` 组里,见 P19);AirSim LESO 剖面设 `90 − pitch_mission_max = 20`):在静态抬头帽(35°)之后加一条**随目标高低角变化的低头下限**。相机贴在窗口下界时视轴仰角 = 机头仰角 + window_min,要让目标离画面下缘至少保留 keep(= keep_frac × 垂直半视场)的角度,前倾量必须满足

    tf ≥ window_min − los_el − keep      (tf 低头为正;负值即允许的抬头量)

目标越高仰角越大,下限越负(不约束);目标仰角低于 window_min − keep 时下限变正(要求低头)。它只改推力方向(姿态参考),不改轴向速度指令、也不改垂直通道;油门按实际倾角配平,垂直分量不变。节点新增量测诊断 `for_excess`(目标低于实测视轴 keep 区多少弧度)——这条下限是开环的,看不见姿态估计偏差,靠它在新架次里观察。调试流扩展到 74 个量(d69–73: a_fwd、v_des_eff、tilt_fwd_raw、tilt_fwd、for_excess)。

**为什么是这条公式**:在 30 架次记录上用 `节点俯仰 + wy/K_att` 反推姿态参考,任务段(12 m 以外)最抬头的参考与当时的下限:

| 架次 | 结果 | 最抬头参考 | 当时下限 | 超出下限时长 / 幅度 | 实测相机误差最大 |
|---|---|---|---|---|---|
| r16 | abort | −33°(+5.6 s) | −32.6°(目标已出画面,λ_el 失真) | 0.60 s / 17.9° | 63.7° |
| r13 | lost 6.1 m | −27.8° | −16.7° | 1.17 s / 16.0° | 55.6° |
| r18 | abort | −26.9° | −4.5° | 1.85 s | 65.9° |
| r8 | abort | −21.1° | −16.5° | 2.35 s / 6.8° | 54.2° |
| r4 / r22 / r23(命中里超出最多的三个) | hit | −18.7 / −17.0 / −17.2° | −10.1 / −9.8 / −10.4° | 0.5~0.6 s / 8.7 / 7.3 / 7.0° | 20.2 / 18.5 / 18.1° |
| 其余 21 个命中 | hit | −6~−16° | −9.5~−20° | 0~0.5 s / ≤ 5.5° | 7~18° |

即: 命中架次在 +6.1 s 前后也会把参考抬到下限之外(超出 1~9°、持续 0.2~0.6 s),失败架次超出 11~23°。加上限后失败架次的抬头被压到"目标仍在画面下半部"以内;命中架次只是少抬 1~9°,通过速度多出不到 1 m/s。

**单测** `test/controller_gimbal_window_test.cpp`(已登记 CMake): 窗口为 0 时指令逐位不变;低目标 + 超速刹车(原始需求 35.5° 抬头)被压到下限 +2.08°(略低头),轴向指令不变、俯仰角速度指令不再抬头;高目标(26.6°)时 17° 抬头需求逐位不变;诊断量在窗口关闭 / 无相机量测 / 目标在 keep 区内时为 0。原有 4 个 C++ 测试与节点单测不变(102 通过 + 1 个既有失败)。

**未做 / 待验证**: 闭环的低头恢复(按实测超出量平移姿态参考)做过又撤掉——它经过参考的 EMA(0.15 s)与姿态积分构成反馈,增益 1 时环路增益 K_att·τ ≈ 1.35 已过稳定裕度,而且对姿态偏差只能把超出量减半。r8 型(姿态估计偏 5~8° 使真实机头高于指令)在上限之内仍会有 keep + 偏差 的相机误差(约 19°),是否够要看新架次的 `for_excess`。

#### P7 续 3: 发射段"陀螺保持"——姿态偏差的来源(2026-11-26)

**现象**:试飞批 for1 的 r3 起飞后倒着飞(真实速度朝南,气球在北 62 m),73.8 m 外掠过。飞控姿态从 +0.1 s 起就偏:真值 0.31 s 内从低头 43.8° 转到抬头 11°,飞控只记到低头 17.8°——**漏记了 17° 的转动**。

**证据**(记录器全速率数据,66 个架次逐一扫描):
- 注入飞控的陀螺 y 在 +0.102~+0.198 s **一帧不差地恒为 −90.9 °/s**(20 帧),而同一批帧里的加速度计每帧都在变(−3.49 → −0.11 m/s²),真值姿态同一时间在以 152 → 245 °/s 旋转。也就是帧是新的、加速度是新的,只有角速度是旧的。
- 66 个架次里 14 个在发射翻身期间出现 ≥ 48 ms 的陀螺恒值(r9 313 ms、r18 178 ms、v3b_r5/for1_r3/r24 103 ms、r14 97 ms、rcfix150/r2 81 ms、v3b_r2 70 ms、r8/r25 65 ms…),其余 ≤ 40 ms。真值查询往返时间同时段中位 3.3 ms、最大 6.3 ms:仿真器游戏线程没有卡。
- 恒值期间飞控的姿态解按旧角速度积分,恒值结束后新值一次性跳到最新(−255 °/s): missed 的转动再也补不回来。后果与恒值期间"真值转了多少 − 旧值×时长"成正比:for1_r3 +15°、r9 −9.6°、r18 最大 20.5°、r8 +6.5°;v3b_r5/r24/r14 虽有 100 ms 恒值但当时转得慢,偏差 ≤ 5°,仍然命中。

**定位到仿真器的发射机构**(读插件源码 + 真值轨迹):载具停在仰角 44° 的发射架上,第一个控制指令就是满量程俯仰角速度(姿态 P 律 K_att·误差 饱和到 3 rad/s)+ 4.9 g;任务脚本在"第一个角速度指令"之后 50~100 ms 才释放发射架,桥的油门斜坡又让推力要 ~0.17 s 才超过重力,这期间载具沿托盘向下滑 10~14 cm。在托盘里就做翻身 → 尾部/机身上半身刮到托盘:物理引擎把刚体置于挂载/碰撞状态(`FastPhysicsEngine::updatePhysics` 的 `isKinematicsLocked()` 分支把 `twist` 原样保留、只清加速度),此时姿态照常变而 IMU 读不到转动;r3 在 +0.31 s 还有一次速度被清零(1.14 → 0.06 m/s)的碰撞。正常架次释放快、没刮到,恒值 ≤ 11 ms。

**处理**(导引节点):`control.launch_rate_delay_s` / `control.launch_rate_ramp_s`(默认 0 = 关;AirSim 剖面 0.15 / 0.25):任务开始后先把角速度指令压为零,再线性放开。任务脚本按"收到第一条 BODY_RATES 指令"释放发射架,不看角速度大小,所以零角速度指令同样触发释放;零角速度期间飞控的角速度环反而把载具姿态按住在托盘上。效果待 for2 批次验证。

**未做**:更干净的做法是让任务脚本先释放发射架、节点看到"已释放"再给角速度(需要脚本与节点之间的握手),或在插件里让挂载状态的 IMU 报出真实角速度——都在用户一侧,先记录。

#### P7 续 4: 控制器离线回放——抬头刹车来自"垂直可达性轴向限速"(2026-11-26)

子代理按节点的配置方式把 `AdvancedHybridController::compute_control` 原样编成主机程序,用 30 个架次的 100 Hz 调试流逐拍回放(`tools/airsim_diag` 之外的工作副本在 `/tmp/leso_forensics/replay_ctrl/`,非持久):回放与记录指令的相关系数 ≥ 0.986,推力在 12 个架次逐拍为零误差,其余 rms < 0.7 m/s²——回放可信。结论:

- **35 m 到达包络内绑定的一直是"垂直可达性轴向限速"**(`advanced_hybrid_controller.h` 的 `axial_speed_for_arrival`,爬升率取 max(|v_z|, 2)):入包络时 |v_z| 只有 1~2 m/s,限速值 7~10 m/s,而轴向速度 14~16 m/s,于是 a_fwd 由 jerk 限幅一路降到 −3.5 m/s²(命中)或 −9~−11.5 m/s²(r13/r16/r18),姿态参考被抬到 −7°~−12°(命中)或 −24°~−34°(失败)。垂直律已经换成高低角 PN,这条为级联垂直律设计的限速却仍在起作用。
- 开环反事实(回放输入不变,只看控制器会下什么指令): 垂直 PN 生效时跳过该限速,命中架次最抬头参考几乎不变(r7 −9.2 → −9.1°,r24 −7.9 → −7.7°),失败架次 r13 −22.8 → +8.7°、r16 −30.7 → +18.5°;本文的窗口下限同样把失败架次压到 −2.5°~−10.6° 而命中不变。
- 失败架次同时带姿态估计偏差(r16 +11.5°、r8 +8.6°):参考压住了,真实机头仍比节点以为的高,所以窗口下限要和发射段修复一起用。
- **尚未做的事**:是否在垂直 PN 生效时正式关掉这条限速,要看飞行 A/B——去掉它通过速度会从 ~15 m/s 回到 ~20 m/s,r9 那种"闭合太快、垂直律饱和太晚、低 2 m 掠过"的风险需要实测。可用 `--param controller.terminal_arrival_margin=0.0` 直接对比,不必先改代码。

#### P7 续 5: 验证批 for2(14 架次)与发射机构根因的再修正(2026-11-26)

**for2**(窗口下限 20°/keep 0.5 + 偏航限速 0.15 rad/s + 发射角速度斜坡 0.15/0.25 s + 时基修复):**12/14 命中(85.7%,95% 下界 61.5%)**;命中的真实最近距 0.51~0.74 m(中位 0.59,比 conf 批的 0.70 更紧)。两个失败都是发射段姿态偏差(r6:陀螺恒值 265 ms、偏差 +37°;r12:146 ms、−8°,闭合过快、垂直律饱和、低 1.9 m 掠过)。云台窗口、航向发散、RC 回退、RTH XY 失效四类各 0 次;`for_excess` 在所有命中架次为 0。

**发射段根因再修正**(逐帧对照 for2_r6 与正常的 for2_r1):
- 载具停在仰角 44° 的托盘上,推力沿机体上轴 = 托盘法向,对沿托盘的滑动没有分量;桥的 1 s 油门斜坡让推力要到 ~0.17 s 才超过重力的法向分量,这期间载具沿托盘**自由下滑**(无摩擦),典型 20~40 cm。
- 下滑到托盘下端时仍低头 35~44° 的机体撞到托盘/鞍座 → 仿真器的碰撞响应(`FastPhysicsEngine::getNextKinematicsOnCollision`,ground lock)把姿态**一步置平、速度清零**:for2_r6 在 +0.418 s 真值俯仰从低头 38.1° 跳到 −0.3°(1531 °/s)、|v| 2.41 → 0.17 m/s。陀螺只报角速度,这一步姿态跳变对积分式姿态估计不可见 → 偏差 37° 保持全程。conf_r9 同签名(+0.30 s 置平)。
- for1_r3 是另一种表现(挂载/锁定状态,陀螺恒值而姿态照常转),发生在 0.10~0.20 s。
- 油门斜坡是 11-13 为真机浪涌保护加的("全指令路径统一斜坡"),此前第一条指令(4.9 g)立即到位,不存在下滑——所以早期批次的发射是干净的。

**我的发射角速度斜坡适得其反**:不提前翻身 → 推力更久地垂直于托盘 → 下滑加倍(for1 12~17 cm → for2 20~46 cm),托盘碰撞的机会更大。正确做法是让发射架在推力建立前**保持锁定**。

**处理**:mission 脚本新增可选项 `--launcher-release-delay S`(默认 0 = 原行为):第一条控制指令之后继续保持发射架约束 S 秒再释放;节点侧角速度延迟相应加大(`control.launch_rate_delay_s` ≥ S + 监督循环粒度 ~0.1 s)。真机的导轨发射架本来就有保持机构,这样反而更接近真实;是否把它设为默认由用户决定。for3 批次:`--launcher-release-delay 0.20`,节点 0.38 / 0.20。

#### P7 续 6: 用户决定——验收场景的发射时序不改(2026-11-26)

用户明确要求**不改变验收场景的发射时序**。因此:
- 发射架保持 `--launcher-release-delay` 保持为默认 0 的可选项(行为与原设计一致:第一条 BODY_RATES 指令即释放);
- 节点的发射角速度斜坡 `control.launch_rate_delay_s` / `launch_rate_ramp_s` 在 AirSim 剖面里**改回 0**(参数保留、默认关闭):它改变了翻身时机,而且前面的数据表明它不保持发射架时反而让下滑加倍。

**诊断证据(不是验收结果)**:保持 0.20 s + 节点延迟 0.38 / 0.20 s 的 8 个架次(for3 的 2 个 + for4 的 6 个):下滑 ≤1 cm、"卡滞"(已下发角速度指令而陀螺恒定)≤11 ms、姿态偏差 ≤1.1°(+1~+4 s),**8/8 命中**,真实最近距中位 0.59 m、p90 0.69 m。对照:不保持时命中架次的卡滞也有 11~54 ms,失败架次 65~178 ms。所以验收场景里剩余的这一类失败来自发射机构的物理/仿真器碰撞响应,不是导引律。

**判别工具**:`tools/airsim_diag/launch_health.py <run>`(卡滞、真值姿态跳变、下滑距离、姿态偏差)。`summarize.py` 已能处理没进入拦截的架次。

**环境**:UE 离屏运行 26 小时后占 50 GB 内存、交换区用满,导致 3 个架次在气球就位阶段失败("balloon staging pose was not applied")。按用户要求重启后内存回到 4~5 GB;重启命令必须用 Blocks.uproject 的绝对路径。

**不改发射时序时,发射段问题可行的落点**(都未做,供决定):
1. 仿真器插件:挂载/碰撞状态下 `ImuSimple` 只报 `twist.angular`,可改报相邻两帧真值姿态的差分,让被置平/挂载时的转动进入陀螺;
2. SITL 飞控(仅仿真器编入):0x21 帧已带真值四元数,可用它在姿态解与真值偏差超过阈值时重对齐;节点自己的陀螺积分姿态也要同步;
3. 桥的 1 s 油门斜坡在 SITL 里缩短(真机浪涌保护在仿真器里没有对象)——但这同样改发射时序,需用户同意。

验证批 `acc1`(20 架次,标准命令、无任何发射时序选项)结果见下一节。

#### P7 续 7: 验收批 acc1——标准命令、发射时序未改(2026-11-26)

**配置** = 用户的验收命令原样(orbit r=8 m、2.5 m/s、巡航 20 m/s、LESO 后端),没有任何发射时序选项;生效的改动 = 云台窗口下限(20°/keep 0.5)、偏航限速(0.15 rad/s)、SITL 时基修复。20 架次,UE 重启后。

**结果:18/20 命中(90.0%,95% 置信下界 71.7%)**;与同配置的 for1(3/4)合计 **21/24 = 87.5%**。命中的真实最近距 0.54~0.82 m(中位 0.66 m,p90 0.80 m)。两个失败:

| 架次 | 现象 | 机制 |
|---|---|---|
| r7 | 相机指向目标外 40°,交战被终止 | 发射段:托盘卡滞 265 ms,飞控姿态偏 +46° 并保持全程(与 for2_r6 同类) |
| r19 | 从上方 1.35 m 掠过(最近距 1.50 m),随后俯冲到 68°、翻转,"safety envelope exceeded",RTH 也失败 | 跟踪器 bbox 锯齿:YOLO 每 4 帧一次重初始化,把发布的框中心单帧拉高约 13 px(该架次的框中心锯齿 p90 20.9 px,命中架次 4~7 px)。高低角量测因此在 5.65 s 跳了 +1.6°,LESO 的 λ̇_el 冲到 10.7 °/s(真值约 4.7),垂直律多给了一阵爬升(6.6 s 时爬升 7.9 m/s,命中架次 5.1),视线高低角从 17° 掉到 −60°,比例导引饱和下压(−14 m/s²、油门到下限)已来不及;过靶后仍追着下方的目标压到 68° 俯冲 |

**归因**:验收场景里剩下的失败不来自导引律本身——
- 2/24 是发射机构类(for1_r3、acc1_r7):载具在托盘里卡住或撞到下端,被仿真器碰撞响应置平,飞控姿态漏记并保持全程。发射段干净(卡滞 ≤59 ms)的 22 架次里 21 架命中,唯一脱靶是下面的 r19。
- 1/24 是跟踪器锯齿激发垂直通道(r19)。候选措施(都未实现,需要各自验证): 跟踪器在自身健康时不让每次 YOLO 检测重置发布的框;节点对送入 LESO 的高低角做三点中值(离线粗检:命中架次的高低角速率噪声 rms 11~13 → 7~9 °/s,但事故架次因脚本的时间对齐不可信未得出结论);垂直律指令加下限,不让推力矢量被指向下方。
- 发射段干净且跟踪正常的 21 架次 21/21 命中(最近距 0.54~0.82 m),说明云台窗口下限 + 偏航限速没有引入新的失效模式;21 个命中架次 RTH 全部回到家(离家 2.5~11.6 cm),RTH 失败的只有 r7、r19 这两个交战已失败的架次。

**样本量说明**:21/24 的 95% 置信下界是 70.8%;即使真实率是 90%,20 架次里出现 ≤18 次命中的概率也有 61%。所以这一批与"真实率 ≥90%"并不矛盾,但同样远不能证明它——要在 95% 置信下界上坐实 90%,零失败需要 ≥29 架次,1 个失败需要 ≥46 架次,2 个失败需要 ≥61 架次(每架次约 2.7 分钟)。

#### P7 续 8: 发射段姿态盲区闭环——带日期的姿态增量(2026-11-26 晚)

**用户决定**:发射段姿态盲区用方案 A(仿真器侧补出漏掉的转动);跟踪器锯齿自行核查;仿真里的 `ap_hover_throttle` 取相称值;真机启用 `controller.gimbal_window_min_deg: 20`(这个键 2026-12-30 起叫 `gimbal.gimbal_window_min_deg`,见 P19)。

**方案 A 的落地形态与字面不同,原因如下**。"挂载/碰撞状态下报出相邻两帧真值姿态差分"等价于把漏掉的转动当作角速度重发一遍,先试的就是这条路:约 1800 °/s 的角速度脉冲进了角速度环——飞控姿态任务 100 Hz、对陀螺零阶保持 10 ms,5 ms 的脉冲被积分 0/1/2 次,电机饱和,载具翻滚(ts1_r1)。所以改成**带日期的姿态增量**,不经过陀螺和角速度环:

| 环节 | 做法 |
|---|---|
| 插件 `AttitudeGyroCorrector` | 物理线程比对"真值转了多少 / twist 解释了多少",≥2° 开启校正(>90° 视为传送,丢弃);读线程每收到一帧 0x10 回一帧 0x21,尾部 12 字节 = `att_us` + 转动矢量(0.01°)+ magic,每帧 ≤9.5°,直到飞控姿态回到"事件前它自己的误差"(以飞控回传的姿态闭环) |
| 飞控(仅仿真器编入) | 0x10 帧带 `att_us`(姿态解最后更新时刻);`imuInsertBodyRotation` 把增量**插在 att_us 那个时刻**(记住姿态任务最近 8 步,q ← q·G⁻¹·step·G),随后发 0x17(`at_us` + 同一转动) |
| 桥 | 0x17 原样发布 `/fpv/attitude_increment`,stamp = `at_us` 换算的主机时刻 |
| 节点 | `AttitudeIncrementInserter` 把增量插进自己 strapdown 姿态的同一时刻(记住最近 16 个积分步) |

**为什么带日期**:转动矢量只在某一时刻的机体轴上才有意义,帧在途时机体还在转。直接加到"当前姿态"上,200/250 °/s 滚转-俯仰中的 60° 阶跃会在节点姿态里留下 2.6°。

**单元测试揪出的三处真缺陷**(此前测试一直"通过",是因为度量本身有问题——先改成世界系误差 `truth · estimate⁻¹`:机体系下被正确修正的阶跃会把消费者的滞后误差共轭转动,伪装成残差):
1. **参考误差的回声环从未填充**(函数在非活动态提前 return)——闭环实际把飞控误差拉到 0,而不是拉回事件前的值:机动里留下 0.6°;
2. **参考误差被冻结**:那是采样滞后,随机动在变(俯仰角加速度 5700 °/s² 时 10 ms 变 0.6°)——改为按事件前最近两个回声(间隔 ≥12 ms)的速率外推;
3. 增量不带日期(见上)。

修正后 `AirLibUnitTests --attitude-gyro` 25/25:单次阶跃残差 ≤0.006°,双阶跃机动 0.29°/0.25°(飞控/节点),60°@320 °/s 0.10°/0.42°,全部故障叠加(任务周期抖动 + 遥测停顿 + 丢帧 + 跳周期)0.28°/0.55°。固件 18+44、节点与桥的测试通过。

**故障注入实飞**(`--truth-snap T:R:P:Y`,T 自**发射**(首条角速度指令)起算;旧报告的 `done_s` 自触发脉冲起算,早 0.49 s——ts3/ts4 的"+0.6 s"其实落在发射后 0.13 s):

| 架次 | 注入 | 插件闭环 | 飞控误差:事件前 / +0.3 s / +1 s | 节点原始视线误差恢复到 ≤0.6° | 结果 |
|---|---|---|---|---|---|
| ts4_r1 | 20°,发射后 0.13 s | 5 帧 39 ms;65 ms 后托盘又漏转 3.6°,2 帧 23 ms | 0.58 / 0.54 / 0.06 | ~0.2 s | 命中 0.83 m |
| ts5_r1 | 20°,发射后 2.09 s | 4 帧 40 ms | 0.69 / 0.82 / 0.13 | ~0.12 s | 命中 0.62 m |
| ts6_r1 | 38°,发射后 2.05 s | 4 帧 38 ms | 0.67 / 1.79 / 0.58 | ~0.28 s | 命中 0.66 m |
| ts7_r1 | 8/−20/0°,发射后 3.03 s | 3 帧 36 ms | 0.36 / 0.24 / 1.15 | ~0.3 s | 交战被任务脚本终止(相机指离目标 30.4° 持续 0.5 s),RTH 正常 |

ts7 的终止不是估计问题:载具在 20 m/s 爬升中被瞬时**真实**转了 21.5°(含 8° 滚转,纯俯仰云台补不了),云台重新对准超过了脚本的保护门限(相机误差 >27.4° 且距离 >12 m 持续 0.5 s)。真实的托盘置平发生在发射后 0.1~0.3 s、速度还低的时候。对照上一版(增量直接加到当前姿态、参考误差恒为 0):ts3_r1 同样注入 20°,141 ms 才闭环,飞控误差峰值 15.8°、+0.3 s 仍有 0.88°。

**跟踪器锯齿的核查(修正 P7 续 7 的归因)**:"YOLO 每 4 帧重初始化把框中心拉高"不成立——YOLO 只在 IOU < 0.4 时才重初始化。单帧偏移是真实的图像内容:仿真相机有"拖影"(桥的云台环用渲染前约 23.7 ms 读到的机体位姿设置相对机体的相机位姿),`/fpv/gimbal` 42 Hz 与 30 Hz 采集混叠;节点用 slerp 的 `/fpv/gimbal` 位姿去旋转框,所有架次的原始视线高低角都有 +1.05~+2.4° 的单帧跳变(不是 acc1_r19 脱靶的原因:该架次没有任何跟踪器侧指标与众不同)。修复:跟踪器随每个框发布**采集时刻**的相机位姿(`/fpv/bbox_camera_pose`),节点优先用它去旋转(`cameraPoseForImage`),没有则退回 `/fpv/gimbal` 流。22 个跟踪器测试通过。

**其它**:
- `ap_hover_throttle = 1211`(2 kg 悬停集体推力 0.1695;固件默认 1275 对应 1.29 g),验收脚本与 `airsim_control_test.py` 都设。
- 真机 yaml:`controller.gimbal_window_min_deg: 20`(harness 不发 `/fpv/bbox_camera_pose`、也没有增量通道,行为不变)。
- 桥 `TelemetryStampGuard`:遥测帧的 hostUs 回退而本地时钟未跳变 → 该帧不处理;本地时钟真跳变或连续丢弃超过 0.5 s 才重新基线。只用于载荷以飞控 `ts_us` 开头的帧——0x13 电机帧开头是电机数据,客户端会把它当时间戳换算,进了保护会每秒造成 0.5 s 遥测中断(fx1_r1)。
- 故障注入与判别:`--truth-snap`、`tools/airsim_diag/attitude_error.py`、`launch_health.py`;记录器新增 `att_inc.csv`。
- 以上改动分布在 betaflight、cosys_airsim、apm_bridge、airsim_tracker、drone_interceptor 五个仓库,**均未提交**。

#### P7 续 9: 独立评审揪出的四处缺陷与验收批 acc2(2026-11-26 夜)

**评审方式**:3 个只读评审代理分别对固件、节点、插件+桥做反驳式审查(禁止跑 make/colcon/ROS/SITL),7 条候选发现,逐条核实后修掉 4 处真缺陷 + 3 处小问题:

| # | 位置 | 缺陷 | 后果 | 修法 |
|---|---|---|---|---|
| 1 | 插件 `AttitudeGyroCorrector` | 参考误差的回声环**从旧到新**遍历(注释写的是从新到旧) | 参考取的是事件前 ~160 ms 的误差,速率外推从未执行;俯仰速率斜坡里的 38° 阶跃留 0.64° | 改为从新到旧;速率只在"前一段速率一致"时才用(转动刚开始时滞后误差在建立,不能线性外推);`Stats` 暴露参考的年龄和速率 |
| 2 | 桥 `Client::handleFrame` | 把**每一帧**开头 4 字节当时间戳做换算和"时间线回退 = FC 重启"检测 | 0x13 电机帧开头是电机数据 → 对时模型被每一帧 0x13 重置;SITL 打开 `motors_stream` 后模型两次对时之间几乎一直无效,**所有 ROS 时间戳都是到达时刻**——增量的"日期"在实飞里没起作用 | 只对载荷以 `ts_us` 开头的帧做(`custom_link/frame_time.h`);修后桥日志每秒有 `Custom link: rtt ...` |
| 3 | 节点 `AttitudeIncrementInserter` | 种子规则"日期 ≤ 种子帧的增量丢弃" | 任务开始瞬间还在途的增量被永久吞掉(任务重启 + 校正正在进行时) | 按到达先后:种子帧**之前听到的**已在飞控姿态里(丢弃),之后听到的插入;节点在听到增量后 20 ms 内不从飞控姿态重新播种 |
| 4 | 节点 `AttitudeIncrementInserter` | 日期落在积分步中间时,整步算作"日期之后" | 飞控姿态任务的时钟不在 IMU 网格上;200/250 °/s 里 60° 阶跃偏约 1° | 该步按日期拆开(`onStep` 带角速度和 dt) |
| 5 | 插件在途判定 | 只看两帧回声的飞控时钟差 ≥ 0.8 周期 | 读线程被拖住时两帧回声一起处理,同一步发两次、都落地(±9.5° 瞬态) | 改为"回声在帧交出链路 3.5 ms 之后才产生"才算已含该增量 |
| 6 | 飞控 | 步骤选择用 32 位裸比较;`SITL_ATTITUDE_DIRECT` 旧式构建会重复施加 | 71.6 min 回绕窗口内选错步;旧构建无脚本使用 | `cmpTimeUs`;仅 `USE_IMU_CALC` 下插进姿态解 |

仿真器单元测试随之扩充到 29 个场景(姿态任务独立时钟 ±2 ms、3000 °/s² 斜坡后的 38°、在途分支可达、故障场景的峰值上限、持续性 twist≠truth 场景改为对各自的基线评分),全部通过;固件 18+44、节点、桥测试通过。复核架次 ts8(38°@+2 s,命中 0.65 m)、ts9(30°@发射后 0.15 s,命中 0.60 m,节点原始视线 0.15 s 内恢复)。

**验收批 acc2(30 架次,评审修正前的插件/桥)**:**28/30 命中 = 93.3%(95% 下界 80.5%)**,真实最近距中位 0.64 m、p90 0.80 m。两个失败是同一类:

| 架次 | 现象 |
|---|---|
| r11 | 卡滞 146 ms:机体真实地以 51→453 °/s 翻身,陀螺却恒为 −34.0 °/s;飞控姿态偏 +31° 全程;载具 1.5 s 才离架,"距离重新拉开"结束 |
| r20 | 卡滞 194 ms:陀螺冻在 −39.6 °/s;飞控姿态偏 +50°;相机指离目标 32.2°,被脚本保护终止 |

整批插件只启动了 2 次校正(r6 的 7.9°、r20 在 +4.7 s 的 2.0°)。已确认:**不是没收到帧**——同一帧里的加速度计在这段时间平滑变化,只有 twist 是常数;这是仿真器物理"姿态在转、twist 冻住"的状态,而插件的模型没有把它累加起来(原因待查)。为此在插件里加了诊断轨迹(`airsim.AttitudeDump.<vehicle> <file>`,任务脚本发射后 5 s 自动写 `attitude_trace.csv`;`tools/airsim_diag/attitude_trace.py <run>` 阅读),记录器新增真值角速度列。acc3(完整修正后的栈,带轨迹)结果见下一节。

#### P7 续 10: 验收批 acc3——完整修正后的栈 30/30(2026-11-27 凌晨)

**配置**:用户的验收命令原样;栈 = 方案 A 的带日期姿态增量链路 + 评审的四处修正(续 9);UE 重启后。

**结果:30/30 命中 = 100%(95% 置信下界 90.5%)**——这是首次在 95% 下界上达到 ≥90%。真实最近距中位 0.62 m、p90 0.80 m、最大 0.83 m;判分口径同为 30/30。发射段最长"卡滞"70 ms(30 架次的真值角速度都在 160~173 °/s 的正常范围),插件整批只启动 3 次校正,都是 2.0~2.1° 的小量。

**对"卡滞"类(acc2 的 r11/r20)的现状**:acc3 + acc4 前 11 架次 + 两个注入架次共 43 架次里**一次都没有出现** twist 冻住(轨迹里插件看到的 twist 与真实转动逐帧相符);此前各批约 8%(4/55)。若真实率仍是 8%,43 架次全不出现的概率约 3%——有统计意义上的迹象表明最终栈影响了它,但机制未明(acc2 那一批期间我同时在跑编译和 3 个评审代理,CPU 争用是否相关也待排除)。

**已经确认的事实**(acc3_r29 过靶后撞在场景结构上的一段,记录器新增的真值角速度列):
- 仿真器物理自身的 twist 是**活的**(−12→−77 / +39→+201 °/s,与真值姿态的变化率一致);
- 而飞控收到的陀螺在同一秒里**冻在 (+14.2, +25.6, 0) °/s**,加速度计却逐帧在变(帧是新的)。

所以"冻住"发生在物理状态与飞控陀螺之间(插件的 IMU 快照或飞控的陀螺通路),不在物理里;而 `ImuSimple` 的角速度、姿态、比力是同一时刻从同一个状态拷贝出来的,按代码读不出"角速度旧、比力新"。这一点还没有解释,是下一步要抓的。

**为抓它准备的工具**(源码已就绪,等 acc4 落地后重建):
- 插件诊断轨迹扩到约 30 s,每个物理 tick 除 IMU 报的姿态/twist 外再记**物理体自己的 twist 和姿态**(两者不一致 = IMU 停止上报),并记飞控是否已 arm、校正是否在进行;每次决策记累加器的值和被丢弃的原因(重新基线 / 未 arm / 传送)。
- 故障注入 `--twist-freeze T:MS[:attitude]`(插件命令 `airsim.TwistFreeze.<vehicle> <ms> [attitude]`):让插件报出的 twist 冻住而真值继续转——在真实链路里确定性地复现卡滞的**效果**,检验校正能否兜住。

#### P7 续 11: 验收批 acc4——最终栈 29/30,卡滞类再现 1 次(2026-11-27)

**acc4(30 架次,与 acc3 同栈)**:**29/30 命中 = 96.7%(95% 下界 85.1%)**;真实最近距中位 0.61 m、p90 0.77 m。与 acc3 合计 **59/60 = 98.3%**。失败的是 acc4_r26——卡滞类:

- 发射后 +0.10 s 起机体真实翻身,真值角速度 46→429 °/s(线性上升,即力矩恒定:飞控角速度环输出已饱和);飞控陀螺在 +0.12 s 以后冻在 **+62.0 °/s** 整整 200 ms,+0.35 s 才跳到 427;飞控姿态因此偏 +51.8°;载具还没离架,相机指离目标 28.9°,被脚本保护终止。
- 记录器新增的真值角速度列(RPC 读的仿真器物理状态)在这 200 ms 里是**活的**(99.6→160→207→…→438 °/s,与真值姿态的变化率一致),而飞控收到的陀螺是常数;同一帧里的加速度计逐帧在变(45 帧里 36 个不同的比力、3 个陀螺值)。
- 飞控自己的周期日志(RTHDBG,GPS 每 101 ms / EST 每 202 ms)在这段时间间隔正常——飞控调度线程没有停。
- 这一架次在 +5 s 的轨迹落盘之前就终止了,所以没有轨迹(任务脚本已改为任何退出路径都落盘)。

**与注入的对照**(`--twist-freeze 0.10:200`,插件报的 twist 冻在 148 °/s、真值照转,ts10_r1):插件模型 60 ms 内累积到 2° 启动校正,校正期间连续重启 4 次,飞控姿态始终跟住真值(≤0.5°),命中 0.63 m。所以自然卡滞时插件没有启动校正,原因不在"插件的真值是活的、twist 冻住"这一种情形;需要自然卡滞时的逐 tick 轨迹(IMU 报的姿态/twist/比力、物理体自己的 twist/姿态、每次决策的累加器值与丢弃原因)。工具已就绪,acc5(30 架次,带完整诊断)在飞。

**另两个观察到的事实**(来自新轨迹):插件的物理线程模型累加器在正常飞行里不归零,带着发射段的 1–2° 残留(刚好低于 2° 死区)——这就是各批里那些"started, 2.0–2.1° … done, 0.01° left"的无害小校正的来源;飞行中控制器自己的倾斜误差相对真值可达 12–17°(过靶后的剧烈机动),所以"控制器误差偏离真值就启动校正"这种兜底检测器的门限至少要 25–30°,只能兜住大偏差,没有做。

#### P7 续 12: 验收批 acc5——最终栈 30/30;三批合计 89/90(2026-11-27)

**acc5(30 架次,带完整诊断的同一最终栈)**:**30/30 命中 = 100%(95% 下界 90.5%)**;真实最近距中位 0.61 m、p90 0.77 m。逐 tick 轨迹显示 30 架次的发射段里插件 IMU 报的 twist 与物理体自己的 twist 没有一处相差超过 20 °/s——这一批里卡滞类没有出现。

**最终栈三批合计(acc3 + acc4 + acc5,验收命令原样):89/90 = 98.9%,95% 置信下界 94.8%**。唯一失败是 acc4_r26 的卡滞类。

**新增端到端验证**:`betaflight/src/test/sitl/sitl_attitude_increment_test.py` 对真实 SITL 二进制验证——0x10 尾部 `att_us`(模拟器会话的每一帧都带,且不超前于帧时间,以 100 Hz 推进);带 12 字节尾部的 0x21 → 0x17(带回所给的姿态时间与转动)且下一帧姿态即含该 20° 转动(0.5° 内);magic 错误或尾部尺寸不对 → 不当增量、姿态不动;**带日期的插入**:把日期定在 80 ms 前,增量落在该时刻前后的姿态更新之间(与"按日期插入"相差 0.05°,与"加到当前姿态"相差 5°)。连同已有的 `sitl_custom_link_sim_test.py`、`sitl_custom_link_frames_test.py` 全部通过。此前这条通路的固件部分只有单元测试覆盖(独立评审指出)。

#### P7 续 13: 验收批 acc6 29/30;“发射卡滞”真根因 = SITL 调度器饿死实时任务(2026-11-27)

**acc6(30 架次,带逐 tick 诊断的同一最终栈)**:**29/30 命中 = 96.7%(95% 下界 85.1%)**;真实最近距中位 0.62 m、p90 0.80 m。失败的是 acc6_r7——卡滞类:发射后 +0.314 s 起飞控陀螺冻在 (+16.0, −23.8, +0.8) °/s 整整 274 ms,真值俯仰角速度 25→136 °/s 线性上升,机体翻滚发散,+3 s 触发安全包络。最终栈四批合计(acc3–acc6)**118/120 = 98.3%**,两次失败(acc4_r26、acc6_r7)都是这一类。

**抓到了带插件轨迹的自然发作**(旁路监听器 `jam_catch.py`:记录器落盘的飞控陀螺连续 20 帧一字不变即通过控制台命令让插件立即落盘;acc6_r15 +2.851 s 的 121 ms、acc6_r27 +2.10 s 的 112 ms),结论与之前的假设相反:

- 插件在这两段里**每 5 ms 照常发帧**,帧里的角速度是活的(r15:俯仰 −13.4→−16.2 °/s),插件 IMU 的 twist == 物理体的 twist——**仿真器没有任何问题**;
- 飞控却把陀螺报成冻住的旧值,同一帧的加速度计是新的;释放时一步跳到当前值;
- 发作期间机体的角加速度是**常数**(r15 俯仰 +84 °/s²、滚转 −80 °/s²,持续 121 ms;acc6_r7 俯仰 +404 °/s² 持续 280 ms)——电机保持最后的输出,即 **PID 没有在跑**;
- 同时 0x10 遥测严格每 5 ms 一帧、姿态任务每 10 ms 更新、加速度计在变——其它任务都在跑。

**根因(`betaflight/src/main/scheduler/scheduler.c`)**:`scheduler()` 只在陀螺周期边界(虚拟陀螺 1 kHz)跑 GYRO/FILTER/PID;边界以它们上次运行为基准,某趟迟到超过一个周期时,越界恢复只把边界**整周期**前推(最多推到未来一整个周期),实时任务等它,低优先级任务先跑。真机上一趟只有几微秒,等到边界只是一次自旋;SITL 的 `run()` 每趟之间 `nanosleep`,一趟约 100 µs。只要有一趟多睡了 1 ms 以上(线程被 OS 调走几毫秒),之后**每趟都再次迟到**、边界再次被前推,实时任务只有当"距该边界的余量 < 12 µs"才跑——100 µs 的步长多半跨过这 12 µs,于是变成相位抽奖。给 SITL 加了调度器轨迹(`SITL_SCHED_TRACE=20 SITL_SCHED_GUARD=0`,sched0_r1):**一个架次 76 次饿死,22–269 ms**;每次的最后 256 趟里 255 趟"迟到 + 边界被前推",CUSTOM_LINK_F / ATTITUDE / ACC / GPS 等照常运行,直到某一趟余量恰好落进 12 µs 窗口才恢复。上电读配置的阶段也会发生(无害)。

**修复**:gap guard——一趟进来发现实时任务已经一个周期没跑,就把此刻当作边界立即运行,下一边界定在一周期之后(该趟之后照常跑一个低优先级任务)。只在仿真构建编译(`SIMULATOR_BUILD`;单元测试里默认关闭),**真机固件不变**。`scheduler_unittest.cc::TestRealtimeTaskGapGuard` 覆盖。带 guard 飞行(sched1,`SITL_SCHED_TRACE=5`):一个架次只有 2 条轨迹,都是单趟 4–5 ms 的停顿、**下一趟立即补跑**(`PFR-`),没有一次饿死。

**由此更正此前的归因**:

- 120 架次验收的发射窗口里,插件 twist 从未落后真值(`jam_scan.py` 全部 0 ms),方案A 的校正从未自然触发过(只在注入时工作)。方案A 保留为对"仿真器侧真实姿态跳变"(运动学锁、传送)的保护,注入验证有效;
- P7 续 7 起报告的"发射段姿态盲区 8–46°"就是同一个调度器饿死(150–290 ms × 60–200 °/s),不是"发射托盘不加 twist 地转动机体"。验收场景的发射时序无需也没有改动。
- 任务脚本里 +5 s / +12 s 的插件轨迹落盘会让仿真器物理与 IMU 停 50–330 ms(飞行中的一次传感器中断,每架次都有),改为 `--attitude-trace` 显式开启;落地时的 `_final` 落盘保留。

工具:`tools/airsim_diag/gyro_holds.py`(飞控陀螺停顿清单 + 调度器轨迹计数)、`sched_trace.py`(读 `[SCHEDDBG]`)。

#### P7 续 14: 验收批 acc7——调度器修复后的最终栈 30/30;五批合计 148/150(2026-11-27)

**acc7(30 架次,验收命令原样,SITL 带 gap guard、`SITL_SCHED_TRACE=10`、任务脚本不再在飞行中落盘插件轨迹)**:**30/30 命中 = 100%(95% 置信下界 90.5%)**,30 架次全部通过(含返航着陆);真实最近距中位 0.60 m、p90 0.76 m、最大 0.81 m;脱靶分量均值 |后方| 0.31 m、|侧向| 0.40 m、|上方| 0.28 m。`batch_qc`:跟踪器跳变 0、UDP RC 回退帧 0、返航段 XY 估计无效 0。

- **调度器轨迹**:30 架次(每架次约 110 s)里实时任务没有一次 ≥ 10 ms 没跑(修复前同一任务一个架次 76 次 22–269 ms)。`sched1` 用 5 ms 门限的 3 架次只有 3 条,都是单趟 4–6 ms 的停顿、下一趟立即补跑。
- **飞控陀螺停顿**(发射后 12 s 内,≥ 25 ms 且角速度 > 10 °/s):acc6 136 次(4.5 次/架次,累计 320 ms/架次,最长 804 ms)→ acc7 37 次(1.2 次/架次,累计 48 ms/架次,最长 88 ms)。剩下的都是对恒定角速度指令的稳态跟踪(例如 acc7_r26 +8.76 s:指令 (−90.7, +45.4, −8.6) °/s 保持 100 ms,陀螺读数 (−90.6, +45.3, −8.3) °/s 逐帧相同)——无噪声仿真里属正常,不是停摆。
- **合计**:最终栈五批 acc3–acc7 **148/150 = 98.7%(95% 置信下界 95.9%)**;两次失败(acc4_r26、acc6_r7)都在调度器修复前,都是同一类。

单元测试与检查:`make EXTRA_FLAGS=-Werror checks` 通过;`make EXTRA_FLAGS=-Werror test` 67 个测试程序全过(含新增的 `scheduler_unittest.cc::TestRealtimeTaskGapGuard`);SITL 端到端 `sitl_attitude_increment_test.py`、`sitl_custom_link_sim_test.py`、`sitl_custom_link_frames_test.py` 在修复后的二进制上通过(`frames_test` 的 `A_gyro_feed`/`A_past_vertical` 偶发失败在修复前后都见到过,门限 40 °/s 的单次采样,与本次改动无关)。

**真机固件不变的证据**:对硬件目标 `TARGET=STM32F405` 用构建系统自己的编译命令把 `scheduler.c` 预处理(`-E -P`),改动前后各 6168 行、`diff` 为空——调度器这个改动在真机构建里不产生任何代码。这是仿真构建专属的修复;真机上"实时任务被边界逻辑饿死"只是按代码推断不会发生(每趟只有几微秒、步长远小于 12 µs 窗口),没有在真机上测过。

#### P7 续 15: 独立评审推翻了 gap guard 的第一版实现——改成纯兜底;轨迹打印移出调度器(2026-11-27)

两个独立代理(只读)分别评审调度器改动、并从原始数据尝试反驳"卡滞 = 调度器饿死"的诊断。

**数据侧:五条主张全部在原始文件上复现,无一被推翻**(sched0_r1 的 76 个轨迹块逐行解析:每块最后 179–255 趟全部带 P、余量每趟约 −102 µs、其间 81–131 趟跑了低优先级任务;acc6_r15/r27 的飞控陀螺逐帧完全相同 25/23 帧、插件帧间隔中位 5.00 ms 且角速度逐帧在变;acc6_r7 陀螺冻 274.0 ms、真值俯仰角速度线性 +404.5 °/s²(残差 rms 0.24 °/s);acc7 30/30 含返航着陆)。它要求写清楚的保留意见:(a) `SITL_SCHED_*` 环境变量此前不落盘;(b) sched0(关 guard)与 sched1/acc7(开 guard)跨了两个二进制;(c) **acc6 那两架失败没有调度器轨迹**,其归因靠签名 + A/B,不是直接观测;(d) "电机保持最后输出"是按代码推断(PID 任务与陀螺任务同在被饿死的块里),没有电机日志;(e) 29/30 → 30/30 只差一架,不能单独当作因果证据。

**代码侧抓到一个重要缺陷(我的实现错误)**:第一版 guard 把下一边界设成"本趟入口 + 一个周期",该值又成为 `lastTargetCycles`,于是自然边界落在 +2 个周期处,而 guard 在 +1 周期的第一趟就触发——**guard 一旦第一次触发就成了永久节拍器**:sched1 的轨迹里 100% 的实时任务运行都带 F 标志,周期均值 1042–1044 µs(约 958 Hz,而不是 1 kHz),对齐边界的 12 µs 自旋从未用到,低优先级预算还多算了一个周期(只因 SITL 把任务耗时估计钳在 100 µs 才无害)。我自己写的注释和 README 说"调度器保持自己的节拍",与事实相反。

**修正**(`scheduler.c`):guard 只在"本趟本来就不会跑实时任务"(`schedLoopRemainingCycles >= schedLoopStartCycles`)且实时任务已一个周期没跑时介入;把网格锚在**本趟入口**(`nextTargetCycles = 入口`),跑完后 `lastTargetCycles = 入口`,再把 `nextTargetCycles` 加回一个周期——本趟因此仍有"(一个周期 − 实时任务耗时)"的预算跑一个低优先级任务,下一自然边界在 forced 运行之后一个周期。节拍正常时 guard 不介入;最坏间隔 = 一个周期 + 一趟。评审代理的仿真模型里:兜底版基线与不开 guard 完全相同(1000 次/s、均值 1000.0 µs),每次停顿只触发一次,5 ms 停顿后最坏 5.11 ms(第一版 5.91 ms)。

- 单元测试重写(`TestRealtimeTaskGapGuard`):自带 `schedulerInit()`;新增"不到一个周期不跑"(负例)、"forced 那一趟仍跑一个低优先级任务"、`lastTargetCycles == 本趟入口`(网格锚点)。变异检验:把锚点改回"入口 + 一个周期"→ 失败;去掉加回的一个周期(没有任务预算)→ 失败。
- `[SCHEDDBG]` 轨迹原先在调度器内、陀螺任务之前打 257 次 `fprintf`(约 2.8 ms,会拖延实时任务,门限 ≤ 3 ms 会自激)。改为只置一个标志,`run()` 在 `scheduler()` 返回后一次 `fwrite` 打印(表头带上恢复时刻的飞控时钟 `fc_us`);环预置 `taskId = -1`;门限换算走 `clockMicrosToCycles` 并限幅。
- 启动时把设置写进 `sitl.log`:`[SCHEDDBG] simulator scheduler: realtime task gap guard on|off (SITL_SCHED_GUARD=0); starvation trace armed|off` 与 `... threshold N ms`——每架次的 guard 状态和门限从此落盘。
- `sched_trace.py` 重写:每条轨迹给出间隔、相对发射的时刻、恢复趟是否为 guard(F)、以及**用桥的对时把恢复时刻放到记录器时间轴上后,飞控在停摆窗口内上报的陀螺离散度与加速度计变化**——轨迹与"陀螺冻住"逐条对上。
- README 的触发条件改准:进入病态需要某一趟耗时超过约**两个**周期(几毫秒),而不是"一个周期"。

硬件不变:`TARGET=STM32F405` 下 `scheduler.c`、`main.c` 预处理结果与 HEAD 逐字节相同。

**关掉 guard 的直接观测(sched2,6 架次,最终二进制 + `SITL_SCHED_GUARD=0 SITL_SCHED_TRACE=10`)**:6/6 命中(饿死通常不致命),但 **6 架次共 456 次饿死 ≥ 10 ms(飞行中 400 次)**,单架次 1–102 次(相位抽奖,差异极大),飞行中最长 257 ms;交战段(< 9.5 s)51 次(11–165 ms)。逐条对上记录器:273 条轨迹(窗口内 ≥ 3 帧)飞控陀螺离散度 < 0.11 °/s——**完全冻结**,其中 48 条加速度计在动。**发射窗口(0–1.5 s)直接抓到两次**:sched2_r2 +0.532 s(61 ms,陀螺冻在 (−0.7, −30.5, 1.1) °/s,加速度计变 1.78 m/s²)、sched2_r6 +0.459 s(29 ms)。这与 acc6_r7(发射后 +0.314 s 起 274 ms)是同一相位、同一签名——acc6 那两架失败本身没有调度器轨迹(二进制较早),其归因现在有了同相位的直接观测作支撑。设置行已落盘(`gap guard off (SITL_SCHED_GUARD=0); starvation trace armed`、`threshold 10 ms`)。

#### P7 续 16: 验收批 acc8——修正后的 gap guard,最终代码 30/30;带 guard 两批 60/60(2026-11-27)

**acc8(30 架次,验收命令原样;最终代码 = 兜底版 gap guard,`SITL_SCHED_TRACE=5`)**:**30/30 命中 = 100%(95% 置信下界 90.5%)**,30 架次全部通过(含返航着陆,'returned' 30/30);真实最近距中位 0.58 m、p90 0.82 m、最大 0.90 m;脱靶分量均值 |后方| 0.32、|侧向| 0.39、|上方| 0.30 m。`batch_qc` 30/30 干净(跟踪器跳变 0、UDP RC 回退帧 0、返航段 XY 估计始终有效)。每架次 sitl.log 都有 `gap guard on; starvation trace armed`、`threshold 5 ms`。

- **调度器轨迹**:30 架次共 32 条,全部是 5–8 ms 的**单趟**,每架次 0–3 条。原因:某一趟里一个低优先级任务占了 4–8 ms(GPS 19 次、ALTITUDE 5 次、CUSTOM_LINK_F 1 次),或线程/睡眠被 OS 拉长(7 次)——协作式调度不能抢占任务,这段时间实时任务本来就瞎;guard 在**下一趟**立即补跑(32 条里 30 条的恢复趟带 F,另 2 条自然节拍先到)。轨迹环里每条强制运行之前有约 28 次自然边界运行(831 次自然、1 次强制)——兜底版确实是兜底,不再是节拍器。
- **合计**:带 guard 两批 acc7+acc8 **60/60 = 100%(95% 下界 95.1%)**,真实最近距中位 0.59 m、p90 0.80 m、最大 0.90 m;最终栈六批 acc3–acc8 **178/180 = 98.9%(95% 下界 96.5%)**,两次失败都在调度器修复前。
- 飞控陀螺在交战段(0–9.5 s)"≥ 25 ms 且角速度 > 10 °/s"的停顿:acc6 116 次(3.9 次/架次,累计 259 ms/架次,最长 804 ms)→ acc8 37 次(1.2 次/架次,累计 52 ms/架次,最长 123 ms);剩下的都是恒定角速度指令下的稳态跟踪,不是停摆(5 ms 门限的调度器轨迹里没有任何一条 > 9 ms)。

仍未消除的:那 4–8 ms 的单趟(主机负载下 SITL 进程被 OS 调走,或个别任务偶发变慢——两者没有区分),每架次约 1 次。想让仿真里的控制环更干净,可以给 SITL 进程实时优先级或独占核(未做,需要主机权限,且不属于算法/固件问题)。真机上任务耗时是微秒级且有硬件中断,不存在这个前提。

#### P7 续 17: 仿真器补上云台被控对象(相机"拖影"修复);轴向限速加独立开关(2026-11-27)

**问题定量**(acc8,30 架次,发射后 +1 s 到进入 3 m 之前;扣掉 0.6 s 滑动平均的慢变偏置后做最小二乘):目标在图像里的俯仰偏移与机体俯仰角速度成正比,斜率(即拖影时间)各架次中位 **+21.6 ms**(四分位 18.6–26.6),俯仰角速度 p95 为 55 °/s,对应约 1.3° 的指向误差;方位向偏移对偏航角速度也同号。测量链不受它影响(跟踪器用图像响应自带的采集时刻相机姿态去旋转),所以这是仿真保真度问题:真云台自己稳像,而仿真相机在两次 `simSetCameraPose` 之间是刚性固定在机身上的。

**原因**:桥的 AirSim 云台环每 24 ms 一圈(`pimpc/gimbal.csv` 周期中位 24.0 ms),用"读到的机体姿态"算一个机体相对姿态去设置相机;仿真器里 `Gimbal.Stabilization=0`,相机 Tick 关闭,`setCameraPose()` 只做 `SetActorRelativeRotation`——之后随机体一起转,直到下一次设置。

**修复(仿真器侧,cosys_airsim)**:`AirSimSettings::GimbalSetting` 新增 `servo_time_constant`(JSON 键 `ServoTimeConstant`,默认 −1 = 关,行为不变);`APIPCamera`:
- `setCameraPose()` / `setCameraOrientation()`:把相对旋转换成"此刻它所指的世界姿态"(挂载父组件四元数 × 相对旋转)存为目标(`setGimbalTarget()`);
- `Tick()`(TG_PostPhysics,每帧):把相机放回它自己的世界姿态(抵消机体这一帧带走的旋转),并以一阶伺服 `k = 1 − exp(−dt/τ)` 逼近目标(τ = 0 为理想)。`simGetCameraInfo` 和图像响应里的 `camera_orientation` 都取相机 actor 的实际姿态,与渲染内容一致。
- 与自带的逐轴欧拉 `Stabilization` 互斥(两者都配时伺服生效并打日志);外部相机不启用。
- `~/Documents/AirSim/settings.json` 相机 "0" 加了 `"ServoTimeConstant": 0.02`(τ = 20 ms 是建模假设,真云台带宽未知;原文件备份为 `settings_before_gimbal_servo_20261127.json`)。

**验证**:
- RPC 直测(暂停仿真逐帧步进):设单位相对姿态 → 相机与机体 0.000°;机体转 40° → 相机在世界系只动了 0.000°(保持);再设一次 → 逐帧误差 17.84、7.96、3.55、1.59、0.71…°,每帧比值 0.446 = exp(−dt/τ) 对应 dt ≈ 16 ms(60 fps 步进帧;我最初写的"25 ms"是错的)。伺服状态每引擎帧推进一步,帧长 16–33 ms 时每帧走完新目标的 56–81%。
- 飞行 6 架次(plant1,限速保持默认):6/6 命中,真实最近距中位 0.63 m(p90 0.75,最大 0.75),`batch_qc` 6/6 干净;**拖影时间中位 −0.5 ms(四分位 −2.4..+6.5),对应误差 0.24°**;调度器轨迹只有单趟停顿。
- 工具:`tools/airsim_diag/camera_drag.py <run>...`(窗口止于真值距离首次小于 3 m)。

**更正**:此前说该偏移"能解释约 57% 的快速方差"是公式写错(无解释力时也会得 50%);正确值是约 32%(acc8),带云台被控对象后约 10%。

**轴向限速的独立开关**(为 A/B):`advanced_hybrid_controller.h` 新增 `set_arrival_axial_cap(margin, floor)`(原硬编码 1.15 / 4.0 m/s),节点参数 `controller.arrival_axial_margin`(默认 1.15,0 = 只关轴向限速、垂直到达律保留)与 `controller.arrival_axial_floor`(默认 4.0),yaml 同步;默认值下与原代码数值完全相同。新增 `test/controller_arrival_axial_cap_test.cpp`(默认值、关断、保底、系数、包络外/小高度差不介入、非法参数拒绝),`colcon test` 7 项全过。任务脚本用 `--param controller.arrival_axial_margin=0.0` / `--param controller.arrival_axial_floor=12.0` 分臂。

#### P7 续 18: 独立评审(云台被控对象 + 限速开关)与轴向限速 A/B 第一臂(2026-11-27)

**评审结论**(两个只读代理):
- 云台被控对象与限速开关的实现均无阻断性缺陷:四元数复合顺序、最短路径、τ/dt 边界、挂载语义、线程(全在游戏线程)、BeginPlay/setup 次序、设置解析、三份源码副本一致、默认值下控制器与原代码数值相同、参数已声明并加载、margin = 0 只关轴向限速、新测试有效。
- **数据侧抓到我上一条回答的两个错误**:
  1. **"过靶速度中位 9.3 m/s(2.8–16.8)"是测量假象**:气球接触瞬间真值速度在 20–30 ms 的一个采样里掉 3–19 m/s(30 架次里 28 架次),"最近点处的速度"取决于 40 Hz 采样落在接触前(16–17 m/s)还是接触后(3–10 m/s)。按固定位置计:进入 15 m 前 17.0 m/s、进入 3 m 前 16.5 m/s、接触前最后一样本 16.2 m/s(13.1–17.9)。所以快/慢两组的划分也是假象。
  2. **"指令速度被压到约 8 m/s"只对入包络段成立**:35–25 m 段 v_des_eff 中位 8.6 m/s,25–15 m 段 15.1,15–5 m 段 14.5;限速在交接段 69% 的拍上绑定(35–25 m 段 100%、25–15 m 段 98%、15–5 m 段 33%,其后 12 m/s 终端保底等接管)。
  拖影结论(修复前 +21.6 ms、修复后 −0.5 ms)被独立复现,并被一条不依赖跟踪器的测量(桥发布的相机世界姿态对真值视线)再次确认(+21.1 → +2.3 ms)。
- **云台被控对象没消掉的一项**:个别架次在机体角速度大的阶段仍有 +9–15 ms 的"随角速度偏移",仿真器自己报的相机姿态里就能看到,不是跟踪器的问题。原因:被控对象在设置指令**执行时**取机体姿态来换算世界目标,而桥的相对姿态是用**几毫秒前读到**的机体姿态算的,读写之间的机体旋转照样进了目标。要根除,应让桥直接下发世界姿态(已写好代码:仿真器新增 RPC `simSetCameraOrientationWorld`,桥参数 `airsim.world_orientation_commands`,默认关;等 A/B 结束后再编译、重启、验证——A/B 三臂必须在同一仿真器状态下飞)。
- 其它已处理:RPC 步进验证的帧长是 16 ms 而不是 25 ms(0.446 = exp(−dt/τ) 对应 dt ≈ 16 ms);离线回放工具 `replay_ctrl` 的锚点和字面量已跟上新开关;`ab_summary.py` 改用固定位置速度、按臂读取 margin;参数一致性测试注册进 CMake。复位/传送后相机保持原世界姿态直到下一条指令(约 3 帧,验收流程的预发射段足够长,不受影响)。

**A/B 第一臂 `capoff`(`controller.arrival_axial_margin=0.0`,30 架次,验收命令其余不变)**:

| 臂 | 命中 | 真实最近距 中位/p90/最大 | 高度偏差均值(目标在上方为 +) | 进 15 m 前 / 进 3 m 前 / 接触前速度 | 35→3 m 用时 |
|---|---|---|---|---|---|
| 限速开(acc8,30 架次) | 30/30 | 0.58 / 0.82 / 0.90 m | +0.22 m | 17.0 / 16.5 / 16.2 m/s | 2.11 s |
| 限速关(capoff,30 架次) | **30/30** | 0.60 / 0.69 / 0.75 m | +0.30 m | 20.4 / 19.0 / 18.5 m/s | 1.88 s |

限速关:**没有任何一架次低于或高于目标 0.5 m 以上**(担心的"低 1–2 m 掠过"没有出现),`batch_qc` 30/30 干净,调度器轨迹只有单趟停顿;代价与收益:交接快约 2.5 m/s、提前 0.23 s。注意 acc8 是在没有云台被控对象的仿真器上飞的,"限速开"的正式对照臂 `capon` 稍后在当前仿真器上飞。

另:桥的 `gimbal_node_test::test_rc_pulse_starts_and_stops_mission_only[True]` 失败是**原有问题**(在已提交的 HEAD 上单独构建同样失败),与本次改动无关。

#### P7 续 19: 轴向限速 A/B 三臂结果(2026-11-27)

三臂在同一 UE 实例上先后飞(都带云台被控对象 v1、相对姿态指令),验收命令原样 + `--param`,每臂 30 架次:

| 臂 | 命中 | 真实最近距 中位/p90/最大 | 过靶高度偏差 均值(标准差) | 低/高 0.5 m 掠过 | 进 15 m 前 / 进 3 m 前 / 接触前速度 | 35→3 m 用时 | v_des 35–25 / 25–15 / 15–5 m | 绑在限速上的拍 |
|---|---|---|---|---|---|---|---|---|
| 限速关 `capoff`(margin 0) | 30/30 | 0.60 / 0.69 / 0.75 m | +0.30 m(0.14) | 0 / 0 | 20.4 / 19.0 / 18.5 m/s | 1.88 s | 20.0 / 19.5 / 14.8 | – |
| 保底 12 `floor12` | 30/30 | 0.64 / 0.78 / 0.83 m | +0.23 m(0.16) | 0 / 0(40 Hz 采样上 1 架 +0.51) | 17.5 / 16.6 / 15.9 m/s | 2.06 s | 12.0 / 15.5 / 14.5 | 74% |
| 限速开 `capon`(默认) | 30/30 | 0.71 / 0.78 / 0.80 m | +0.17 m(0.14) | 0 / 0 | 17.8 / 17.2 / 16.9 m/s | 2.03 s | 8.6 / 15.7 / 14.7 | 59% |

- 垂直几何(`ab_vertical.py`):入包络(35 m)时目标在上方约 8.9–9.1 m(三臂相同);到 15 m 时还差 5.10(关)/ 4.83(保底 12)/ 4.79(开);到 3 m 时 1.06 / 0.96 / 0.95;过靶时 +0.29 / +0.23 / +0.17。即限速让 15 m 处的高度差少消掉约 0.3 m,但最后 15 m 里这点优势缩到 0.08–0.12 m。
- 臂间检验(Mann-Whitney U,双侧):`capon` 对 `capoff`——过靶高度偏差 p = 0.0005(+0.17 对 +0.30),横向偏差 p = 0.0005(−0.57 对 −0.44),最近距 p = 0.0002(0.69 对 0.61 m 均值);`floor12` 与两臂的差异均不显著(p ≥ 0.06)。**保底 12 不是有意义的折中**:它只改了 35–25 m 段,末段速度与默认臂相同。
- 三臂 90 架次里没有一架从目标上方或下方 0.5 m 外掠过:当初担心的"关掉后闭合太快、爬升跟不上、低 1–2 m 掠过"在验收几何里不成立。
- **横向系统偏差**:最近距里约 0.5 m 是同号的横向偏差(相对目标运动方向 −0.44…−0.57 m,90 架次全部同号),它才是最近距的主体,且批与批之间会漂(默认臂三批的均值 −0.57 / −0.50 / −0.50)。所以不同批之间的最近距差异不能干净地归到限速头上。

#### P7 续 20: 世界姿态指令落地、最终栈上的交错 A/B、发射前放弃的根因与修复(2026-11-27 晚)

**世界姿态指令(RPC `simSetCameraOrientationWorld`)为什么一度"不存在"**:源码三份副本都改了、插件也重编成功,但运行中的 UE 报 `server could not find function`。原因是 `AirSim.Build.cs` 以 `AIRLIB_HEADER_ONLY=1` 编译模块并链接**预编译静态库** `Plugins/AirSim/Source/AirLib/lib/libAirLib.a`;`AirLib/src` 下的 `.cpp` 全包在 `#ifndef AIRLIB_HEADER_ONLY` 里,模块编译它们得到的是空目标文件,RPC 服务端代码全部来自那个库。重建该库(`cmake --build build_release --target AirLib`,缓存的配置就是 UE 自带工具链)后:成员表与 7 月 22 日的旧库相同,只有依赖所改头文件的 8 个对象被重编,导出符号集只多了新 RPC 的 3 个 msgpack 转换器。把新库拷到 6 处(根目录两处、仓库级插件两处、Blocks 环境两处)再链接插件,RPC 出现。细节写进了 cosys_airsim `docs/betaflight_sitl.md`("Rebuilding")。
- 暂停逐帧直测:设世界姿态 30° → 被控对象保持;机体转 40° → 相机相对世界目标只动 0.000°;再设单位姿态 → 逐帧误差一阶收敛。
- 6 架次验证(`worldcmd`,默认限速):6/6 命中,最近距 0.71 / 0.77 / 0.78 m;桥日志每架次都有 `MISSION/HORIZON send world camera orientations`,云台 RPC 错误 0 次。**拖影时间中位 −2.6 ms(四分位 −2.8..−2.2),按相机自身姿态 −1.1 ms**,对应 0.12°;相对姿态指令时是 +5 ms(上四分位 +12)。

**最终栈上的交错 A/B(`plant2` 默认限速 对 `plant2_capoff` margin 0,同一 UE 实例,逐架次交替,30 对)**:`batch.sh` 加了 `FIRST=<i>` 以便两臂交错——交错后哪一臂都不独占仿真器实例的一段时间(横向偏差批间会漂)。

| 臂 | 结果 | 真实最近距 中位/p90/最大 | 过靶高度偏差 均值(标准差) | 进 15 m 前 / 进 3 m 前 / 接触前速度 | 35→3 m 用时 |
|---|---|---|---|---|---|
| 默认限速 `plant2` | 30/30 | 0.64 / 0.77 / 0.82 m | +0.24 m(0.15) | 17.6 / 16.9 / 16.5 m/s | 2.06 s |
| 限速关 `plant2_capoff` | 30 架次中 1 架发射前放弃(见下),29/29 | 0.60 / 0.73 / 0.74 m | +0.26 m(0.14) | 20.4 / 19.1 / 18.4 m/s | 1.88 s |

- 臂间检验(同上):过靶高度偏差 **p = 0.47**(中位 +0.26 对 +0.31),横向 p = 0.39,最近距 p = 0.041(均值 0.66 对 0.62 m),沿目标运动方向的"落后"量 p = 0.09。**先后各飞一批时看到的 0.13 m 高度偏差差,交错后只剩 0.02–0.05 m 且不显著**——那部分是批间漂移,不是限速。垂直几何:15 m 处还差 4.72(开)/ 5.06(关)m,3 m 处 0.95 / 1.01,过靶 +0.23 / +0.26。
- 拖影(最终栈 89 个命中架次):图像法斜率中位 −2.1 ms(四分位 −3.2..−1.2),相机自身姿态法 −1.9 ms;逐臂中位 −2.6 / −2.3 / −1.3 ms,89 架次全部落在 −6.8..+1.8 ms,没有一架超过 +5 ms(相对姿态指令时有 +9…+15 ms 的架次);对应指向误差中位 0.06–0.12°,最大 0.30°。

**发射前放弃的根因(`plant2_capoff_r25`,532 次记录在案的任务里第 1 次)**:`report.json` 为 `stage_reached: preflight`、`launch surface not reached safely: {... 'vel': (0, 0, 15.67) ...}`。与限速、导引、发射都无关。
- 录像特征:`truth.csv` 的位置列(取自 `simGetObjectPose`,即 pawn actor)在复位点与目的点连线的 34% 处停了 2.2 s(z ≈ −3.9 m),速度列(取自 `simGetGroundTruthKinematics`,即物理)却一路涨到 15.7 m/s;随后 pawn 跳到已经落到发射面以下 13 m 的物理姿态。即物理姿态穿过了发射面且没有碰撞。
- 机制(cosys_airsim `MultirotorPawnSimApi`):传送是两件事——API 线程 `setPose()` 设物理姿态并挂"pending",游戏线程每拍 `updateRenderedState()` 读物理姿态、`updateRendering()` 移动 pawn;**接地碰撞由 pawn 上报**。任务脚本复位后约 1.1 s 用 `simSetVehiclePose(0,0,-30)` 把机体放到发射面上方 30 m 让它自己落下。传送若恰好落在同一拍的两个读之间,pending 被用"传送前"的姿态消费,下一拍 pawn 改为从当前位置**扫掠**到新物理姿态(几百米):被发射架结构的**底面**挡住,pawn 卡住,物理姿态落穿。窗口只有微秒级,所以罕见。
- 复现:加测试钩子 `airsim.TeleportRace.Copter x y z`,让下一拍 `updateRendering()` 内部恰好施加一次传送。旧代码 **0/2** 落地(pawn 卡在 z = −3.7 m,速度 15.7 m/s,停在基准落点下方 47 m),与 r25 的特征一致。
- 修复:`pose_word_`(cosys_airsim `MultirotorPawnSimApi`)——一个原子字:4×计数 + 1(传送正在施加)+ 2(该传送忽略碰撞)。`setPose()/setKinematics()`(`teleport_mutex_` 保证同一时刻只有一个 API 线程)先置忙位,在机体锁下写物理姿态,再写入"计数 +1、忙位清零、该传送的碰撞标志放在同一个字里"。一拍里字的前后两次读不等、或读到忙位,就不动 pawn;读到的字自上次移动 pawn 后变过,则该姿态含传送,按同一个字里的碰撞标志整体移动,绝不扫掠。其余不变。新代码 **3/3** 落地。工具:`tools/airsim_diag/teleport_race_check.py N`。

**独立评审(两个只读代理)后的修正**:均无阻断性缺陷。改了四处:
- 无被控对象且用旧 `Stabilization` 模型的相机上,世界姿态指令原来会被下一拍丢弃;现在旧模型拿到的是**世界** rotator(它把欧拉角当世界角保持)——第一版按机体相对形式给它,实测重发后偏 40°,已更正。刚性相机则转到该姿态后随机体走。
- 零四元数、非有限四元数被忽略(原来零四元数会被归一化成单位姿态)。
- 未知的相机名或载具名被忽略。实测其它相机 RPC(`simSetCameraPose` 等)遇到未知名字会让 UE 崩溃/挂起——**原有行为,未改**;崩溃后还会留下 `CrashReportClientEditor` 占着 41451 端口,重启前要一并杀掉。
- 桥的错误日志原来只有 rpclib 的 `what()`(每次都是同一句),现在带上失败的 RPC 名和服务器原文。
- 新增单测 `gimbal_world_orientation_test`(apm_bridge,独立进程):路由(开时 MISSION/HORIZON 只发世界姿态、AIM 只发相对姿态)、机体不动时两条路径姿态相同、读写之间机体转 15° 时相对姿态偏 15° 而世界姿态不偏(实测 15° 对 ≤ 4e-5°)。对两种故意改坏的实现(坐标系错、悄悄回退到相对姿态)都能报错。`colcon test` 15 项里 14 过,失败的仍是原有的 `test_rc_pulse_starts_and_stops_mission_only[True]`。
- 相机指令的暂停逐帧直测合并为 `tools/airsim_diag/camera_command_check.py`(自动识别 plant / rigid / legacy),三种配置各 10/10。

**最终栈回归批 `final2`(默认限速,30 架次)**:**30/30**,真实最近距 0.62 / 0.77 / 0.80 m,过靶高度偏差 +0.23 m(0.13),进 15 m 前 17.9 m/s、进 3 m 前 17.2 m/s,35→3 m 2.03 s;`batch_qc` 30/30 干净(跟踪器跳变 0、RC 回退帧 0、RTH 段 XY 有效);调度器轨迹 30 架次共 30 条、最长 8 ms、没有超过 10 ms 的。与 `plant2` 逐项无差异(高度偏差 p = 0.56,最近距 p = 0.36),即最后几处修改没有改变飞行结果。

**最终栈合计**(世界姿态指令 + 传送修复):`plant2` 30/30、`plant2_capoff` 29/29(另有 1 架次在传送修复前于发射前放弃)、`final2` 30/30 —— 90 次尝试 89 次命中,89 个起飞的架次全部命中。

#### P7 续 21: 传送握手的对抗评审与加固;确认批 final3(2026-11-27 夜)

**第二次独立评审**(一个只读代理,任务是推翻上面的修复):逐条走了 18 种交错(A–R),没有找到"pawn 被扫掠过传送距离""pawn 追不上物理姿态""用错碰撞设置"或相对旧实现的退化;指出三处理论上的洞和两处无关紧要的事实,都已处理:
- **碰撞标志没有和序号配对**:同一帧里若来第二次传送(碰撞标志不同),游戏线程可能用"第一次传送的姿态 + 第二次的标志"去移动。现在标志与计数放在**同一个原子字**里(`pose_word_`:4×计数 + 忙位 + 标志位),读写都只看这一个字。现有调用方(任务脚本只用 `ignore_collision=True`)不会触发,属于把协议做严谨。
- **RPC 服务端是线程池**:两个工作线程理论上可能同时进入同一辆车的 `setPose()`。加 `teleport_mutex_` 保证一次只有一个 API 线程在施加传送(游戏线程只在测试钩子里取它,且取它时不等待别的)。
- **测试钩子在复位后仍然处于待触发状态**:复位时清掉。
- **四元数"模溢出成 NaN"**(评审提的)实测不成立:这个引擎版本的 `FQuat` 是**双精度**(`TQuat<double>`),RPC 的单精度输入里有限非单位的四元数会被正常归一化(例如 (x=1e20, w=1) 就是绕 x 的 180°),零、NaN、inf 被忽略。检查脚本相应改了,并多加一项"非单位四元数被归一化"。
- 读物理姿态时没有持机体锁,属于原有的形式上的数据竞争(与原代码相同);重叠的读会被握手判为不一致并丢弃,实际无害,未改。

**加固后的验证**:
- 直测:`teleport_race_check.py` 3/3;`camera_command_check.py` 在 plant / rigid / legacy 三种配置各 10/10。
- 确认批 `final3`(默认限速,10 架次):**10/10** 命中且全部返航,真实最近距 0.73 / 0.79 / 0.82 m,过靶高度偏差 +0.15 m(0.16),进 15 m 前 17.8 m/s、进 3 m 前 17.2 m/s,35→3 m 2.03 s;`batch_qc` 10/10 干净;调度器轨迹 13 条、最长 8 ms;拖影斜率中位 −2.9 ms(四分位 −3.1..−2.5);云台 RPC 错误 0。与 `final2` 相比过靶高度偏差 p = 0.28、沿目标运动方向落后量 p = 0.94;横向偏差 −0.59 对 −0.50(p = 0.03)又是那个批间漂移,所以最近距中位 0.73 对 0.62 m(p = 0.095)。
- 注意 30 架次的回归批 `final2` 飞在这次加固**之前**(那时碰撞标志还是单独的原子量);加固后的飞行证据是这 10 架次加上直测。

**合计(带世界姿态指令的栈,验收命令原样)**:`worldcmd` 6/6、`plant2` 30/30、`plant2_capoff` 29 命中 + 1 架次发射前放弃(传送握手修复之前)、`final2` 30/30、`final3` 10/10 —— 106 次尝试 105 次命中,**105 个起飞的架次全部命中并返航**。其中传送握手修复之后 40/40(`final2`、`final3`),默认限速 76/76。

#### P7 续 22: 修复 apm_bridge 的失败测试;相机 RPC 遇到未知名字不再让 UE 崩溃(2026-11-30)

**`gimbal_node_test::test_rc_pulse_starts_and_stops_mission_only[True]`**:不是节点坏了,是测试旧了。测试写于 10-19/20,期望"没有视觉锁定时脉冲什么都不发";11-09 的提交 74107fe 为解决"快速目标发射时 AUX4 脉冲丢了 MISSION"加了两条语义——(a) 视觉锁定宽限 1.0 s(`TRACKING_HOLDOVER_S`,覆盖跟踪器"丢失→重初始化"的 0.3–0.7 s 空档),(b) 被拒绝的脉冲不消耗锁存,通道保持高电平时每 0.5 s 重试、锁定一恢复就补发——但没有同步测试。`[True]` 分支(带 AirSim 未解锁预览)在脉冲前刚失去锁定,宽限期内脉冲发 MISSION 是**预期行为**,测试却断言为空。
- 改测试,不改节点:预览分支里"失去锁定后立刻打脉冲"改为断言宽限期内发 MISSION 并请求 OFFBOARD;等宽限期过去(1.5 s)后再断言无锁定脉冲被拒绝;并把原来"先松开再打一个新脉冲才发 MISSION"的一步改成"锁定在同一持续高电平里恢复 → 不松手即补发 MISSION",覆盖 (b)。README 的脉冲语义段落同步更新(它也停在 11-09 之前)。
- 变异检验:去掉宽限(`TRACKING_HOLDOVER_S = 0`)→ 两步都报错;让被拒绝的脉冲保留锁存 → 两个参数化用例都卡在"同一脉冲内补发 MISSION"。恢复后 2/2 通过,连跑 5 次稳定。
- 顺带:`gimbal_node_test.py` 六个用例全过时要 29.9 s,原来 30 s 的 `TIMEOUT` 只是靠 `[True]` 提前失败才没超;提到 60 s。`colcon test` 15 项全过(208 个测试,0 失败)。

**相机 RPC 遇到未知相机名/载具名**:此前实测过(11-27)`simSetCameraPose` 等会让 UE 崩溃。原因:RPC 层对未知载具名本来就有保护(`RpcLibServerBase::getVehicleSimApi()` 抛异常,rpclib 应答错误),但 28 个相机 RPC 都在 Unreal 模块里直接 `simmode_->getCamera()` 并解引用——未知载具名在 `getCamera()` 里空指针,未知相机名返回空后多数调用在**游戏线程**上解引用;`simGetImages` 里未知相机名则是 `std::map::at` 抛 `out_of_range`(服务端开了 `suppress_exceptions`,这条本来就变成错误应答)。修复前复现:`simSetCameraPose("no_such_camera", ...)` → `APIPCamera::setCameraPose` 空指针 → Fatal error,RPC 端口不再应答。
- 修复(cosys_airsim,只改 Unreal 模块,不用重建 `libAirLib.a`):`ASimModeBase::getCamera()/getImageCapture()` 对未知名字返回空;`WorldSimApi::requiredCamera()` 查不到就抛 `std::invalid_argument`(消息如 `There is no camera 'x' on vehicle 'y'`),在 RPC 线程上、排队到游戏线程之前;26 处相机调用统一走它,`getImages()` 先校验载具和每个请求的相机名。
- 检查:新增 `tools/airsim_diag/camera_rpc_names_check.py`——28 个相机 RPC ×(未知相机 / 未知载具)全部被拒且错误消息点名,连打 40 次后仿真器照常应答,合法调用照常;另外 4 个非相机 RPC 的未知载具名照旧被拒。`camera_command_check.py` 的 B5 改为断言"被拒且点名",三种相机配置各 11/11;`teleport_race_check.py` 3/3。
- 验证批 `final4`(10 架次,**限速已按新默认关闭**,见下):10/10 命中并返航,最近距 0.64 / 0.69 / 0.74 m,过靶高度偏差 +0.27 m,进 3 m 前 19.1 m/s;`batch_qc` 中 r6 有 3 次框跳变(1 次持续)仍命中,其余干净;调度器轨迹 9 条、最长 9 ms。
- 注:`config/relative_imm_ukf_params.yaml` 的 `arrival_axial_margin` 已于 11-30 改为 `0.0`(默认关闭限速),之后的批次都是限速关。

#### P7 续 23: `/fpv/bbox_camera_pose` 去旋转位姿来源的 A/B 与删除(2026-11-30)

**问题**:AirSim 跟踪器随每个框发布图像采集时刻的真值位姿(`/fpv/bbox_camera_pose`),节点优先用它去旋转;真机跟踪器(`drone_tracker_node.cpp`)从不发布,节点退回 `/fpv/gimbal` 流在框戳处的插值。控制律相同,变的是测量链——真机永远只走流这条路,仿真却在走另一条。(2026-12-15 更正:真机现用的跟踪器不是 `drone_tracker` 包;本文把它称作“真机跟踪器”是当时的说法,下同。)

**两条路径的位姿差多少**(`tools/airsim_diag/bbox_pose_compare.py`,10 架次 `bbp_on`;记录器新增 `bbox_pose.csv`):
- 全程中位 0.06°、p90 0.20°,零均值(符号均值各轴 ≤ 0.07°);流位姿比采集位姿晚 6–8 ms。查流时全部是 slerp(框戳是采集时刻,不与流样本重合),交付竞态从未改变查询结果,没有一个框因找不到位姿被丢。
- 按距离段的 p90:35 m 外 0.18°,35–15 m 0.28°,**15–3 m 0.51°(p99 1.9°,最大 4.3°)**——末段视线转得快,几毫秒的时间对齐就是几度。把流整体前移 6–8 ms 能把中位/p90 再压一半(15–3 m 段:0.13/0.51° → 0.07/0.33°),但尾部压不下去(p99 仍在 1.3–1.9°):除了固定的时间偏移,还有逐样本的抖动——推测来自桥的 `simGetCameraInfo` 要等游戏线程执行、每个样本等的时间不同(未单独验证)。
- 原始视线高低角单帧跳变 p95:0.42°(采集位姿)→ 0.60°(流)。

**交错配对 A/B(验收命令、限速关、同一 UE 实例逐架次交替,10 对;关臂用 `--param topics.bbox_camera_pose=/fpv/none` 实现,日志确认每架次 296–299 个框全部走流)**:

| 臂 | 命中 | 真实最近距 中位/均值 | 过靶高度偏差(目标在上方为 +) | 横向偏差 | 沿目标运动方向落后 |
|---|---|---|---|---|---|
| 采集位姿 `bbp_on` | 10/10 | 0.60 / 0.62 m | **+0.31 m**(标准差 0.14) | −0.47 m | +0.18 m |
| 只用流 `bbp_off`(= 真机路径) | 10/10 | 0.71 / 0.70 m | **+0.10 m**(0.15) | −0.57 m | +0.19 m |

- 过靶高度偏差配对差 −0.21 m(标准差 0.14),**10 对全部同向**,Wilcoxon p = 0.002;最近距配对差 +0.08 m,10 对里 9 对,p = 0.010(来自横向 −0.47 → −0.57 m,p ≈ 0.1);落后量无差异(p = 0.77)。
- 单看这一批,像是"走流之后过靶不再低于目标 0.3 m 而只剩 0.1 m";**但这个结论没有被随后的确认批复现,见续 24,不能采用。**
- 机制未查清:两条路径的位姿差是零均值的抖动而非偏置,垂直过靶却系统性地变了 0.2 m,更像是末段测量噪声经过估计器/导引后的系统性后果,而不是简单的测角偏差。这是下一个值得查的点。

**决定与改动(删除,让仿真走真机的路)**:
- `airsim_tracker`:不再创建/发布 `/fpv/bbox_camera_pose`;`test_bbox_pose.py` 换成 `test_publish_detections.py`(断言没有这个发布者,保留"戳不递增不发布""没有相机旋转不发 LOS"两条),`test_target_los.py` 里为该话题加的断言撤回。跟踪器 21 个测试通过。
- `drone_interceptor`:删除订阅、`bboxPoseCallback`、`bbox_pose_history_`、计数与日志、`cameraPoseForImage`,参数 `topics.bbox_camera_pose`(节点声明与 yaml);`bbox_callback` 直接用 `gimbal_history_.at(t_now)`;`camera_pose_history_test.cpp` 改为钉住"框戳处查流"的语义。`colcon test` 8 项通过。
- **后果**:删除本身不改变飞行结果(确认批见续 24:10/10,过靶高度偏差 +0.24 m、最近距均值 0.65 m,与删除前的批次没有差别)。

**同一处仍未对齐的仿真/真机差异**:AirSim 跟踪器自己算的 `/fpv/target_los`(桥的云台环在用)仍基于采集时刻位姿,真机跟踪器用的是**最近的 `/fpv/gimbal` 样本**;仿真里流只有 42 Hz(桥每圈 3 个 RPC),真机速率不同。真机上流位姿的时间对齐误差(相机驱动时间戳 vs 桥串口应答打戳)也未知。

#### P7 续 24: 删除后的确认批没有复现 A/B 的高度差(2026-11-30)

确认批 `final5`(话题已从跟踪器和节点里删除,10 架次顺序飞,其余同 A/B):**10/10** 命中并返航;每架次所有框都走 `/fpv/gimbal` 流(日志里已没有旧的两行),无一帧因找不到位姿被丢;`batch_qc` 10/10 干净;调度器轨迹 9 条、最长 7 ms。

| 批 | 路径 | 过靶高度偏差 均值(标准差) | 最近距均值 | 横向偏差 | 进 35 m 时目标在上方 |
|---|---|---|---|---|---|
| `final4`(10,顺序) | 采集位姿 | +0.27 m(0.13) | 0.63 m | −0.50 m | +8.65 m |
| `bbp_on`(10,每对第 1 架) | 采集位姿 | +0.31 m(0.14) | 0.62 m | −0.47 m | +8.64 m |
| `bbp_off`(10,每对第 2 架) | 只用流 | +0.10 m(0.15) | 0.70 m | −0.57 m | +9.02 m |
| `final5`(10,顺序) | 只用流 | **+0.24 m**(0.18) | 0.65 m | −0.51 m | +8.68 m |

- `final5` 对 `final4`:高度偏差差 −0.03 m、最近距 +0.02 m(p = 0.79);对 `bbp_on`:−0.07 m(p = 0.47);对 `bbp_off`:+0.14 m(p = 0.089)。
- **所以续 23 里"两条路径的过靶高度差 0.2 m"不成立为结论**:同样是流路径,`bbp_off` 是 +0.10,`final5` 是 +0.24;后者与所有采集位姿、限速关的批次(+0.26…+0.31)一致,`bbp_off` 才是离群的那一批。删除话题的理由只剩一条——真机永远只走流这条路,仿真不该验证一条真机不走的路——这条仍然成立。
- 已排除的解释:发射高度与俯仰(各批都是 3.478 m、−43.75°)、气球轨道相位(134–135°,p = 0.79)、各流的时延与频率(框时延 77–79 ms、流周期 23.5 ms、IMU 200 Hz、控制 100 Hz)、奇偶架次(更早的各顺序批次里都没有)、跟踪器跳变、分析脚本的 CPU 负载(只落在 3 个 `bbp_off` 架次上,其余 7 个同样低)。
- 没排除的:每对里"第 2 架"这个位置本身;`bbp_off` 用的是旧节点二进制 + 指向空话题的订阅(去旋转逻辑与新代码等价,但没有单独验证过);那一批所在的时间窗。
- 过靶高度在架次间像两族(约 +0.1 m 与约 +0.35 m),进 35 m 时就已分开(8.65 对 9.0 m),各批两族比例在 20%–80% 之间波动;哪一架属于哪一族由什么决定,未查。
- 要定论需要:把采集位姿路径临时加回来(开关式),做反平衡(ABBA)且样本更大的交错试验;或先查清两族的来源。(续 25:独立审计查清了其中一部分——上面这些"过靶高度"数字本身取自撞球之后,结论见续 25。)
#### P7 续 25: 独立审计——"最近距"量的是撞球之后;据此更正此前的几何结论(2026-11-30)

三个只读调查代理 + 七个复核代理(不飞、不构建,只读代码和录音)审计了续 23/24 的 A/B 与当天的改动。最重要的两条发现都复核成立:

**1. 命中架次的"最近距"及其 up/cross/behind 是撞球之后的量。** 12 个臂 235 个命中架次全部撞上了气球:拦截器以 17–19 m/s、5–6 m/s 爬升率从下方撞到碰撞体下缘——离目标真值原点约 0.74 m 处速度在一个 25 ms 采样里掉 3–19 m/s(约 30 g),爬升被冲量抹掉;之后机体继续从气球下方穿过,距离再缩小约 0.15 s。`summarize.true_cpa` 取全程最小距离,所以 **78–80% 的命中架次"最近点"落在撞击之后**(其余 20% 也只在撞击前 1–2 个采样)。撞后的数字——最近距 0.6–0.7 m、目标在机体上方 +0.2…+0.3 m、横向 −0.5 m——描述的是碰撞响应。

撞前几何(`summarize.contact_geometry`:撞前最后一个真值样本,相对位置和速度直线外推;235 个命中):**脱靶中位 0.163 m、p90 0.287 m、最大 0.409 m**(无一超过 0.5 m);相对真值原点垂直 −0.124 m(负 = 上方,235 里 214 架同号)、横向 −0.073 m(标准差 0.055)、沿目标航向 −0.016 m。

| 批次 | 限速 | 撞前脱靶 中位/p90/最大 | 撞前垂直 | 撞前横向 | (旧口径)最近距中位 |
|---|---|---|---|---|---|
| `capoff` | 关 | 0.14 / 0.25 / 0.40 m | −0.07 m | −0.07 m | 0.60 m |
| `capon` | 开 | 0.19 / 0.32 / 0.33 m | −0.16 m | −0.08 m | 0.71 m |
| `plant2`(交错,开) | 开 | 0.15 / 0.28 / 0.33 m | −0.11 m | −0.06 m | 0.64 m |
| `plant2_capoff`(交错,关) | 关 | 0.15 / 0.25 / 0.28 m | −0.11 m | −0.09 m | 0.60 m |
| `final4`(采集位姿混合) | 关 | 0.16 / 0.25 / 0.26 m | −0.12 m | −0.09 m | 0.64 m |
| `final5`(只用流) | 关 | 0.16 / 0.28 / 0.37 m | −0.14 m | −0.09 m | 0.61 m |
| `bbp_on`(采集位姿混合,每对第 1 架) | 关 | 0.12 / 0.22 / 0.26 m | −0.09 m | −0.06 m | 0.60 m |
| `bbp_off`(只用流,每对第 2 架) | 关 | 0.24 / 0.36 / 0.38 m | −0.21 m | −0.11 m | 0.71 m |

**据此更正此前报告过的结论**:
- "真实最近距 0.6–0.7 m" → 撞前脱靶 0.16 m。任务自己的判中分数(15 Hz 采样的最近距,≤1.0 m)是同一类数字:当判中测试可以,当精度指标不行。
- "过靶时低于目标 0.17–0.31 m" → 撞前其实从真值原点**上方** 0.07–0.21 m 掠过。
- "限速把过靶高度偏差从 +0.30 降到 +0.17(先后各批,p = 0.0005)" → 假象:限速开时"最近点落在撞击前"的架次更多(29% 对 8%),改变了撞后数字。撞前交错 29 对:脱靶 0.150 对 0.164 m(差 +0.014,p = 0.36),垂直 −0.104 对 −0.113 m(p = 0.77);关掉后沿目标航向 −0.043 m(p = 0.002)、横向 −0.035 m(p = 0.013),撞前速度 +2.05 m/s(28/29 对)。**"验收几何里限速不需要"不变**,但理由里不再有高度偏差。
- "同号横向系统偏差 −0.5 m,是最近距的主体,来源未查" → 不存在;撞前横向只有 −0.07 m。
- 续 23 里两条路径"过靶高度 +0.31 对 +0.10"同样是撞后量;撞前是 0.129 对 0.248 m(`bbp_off` 多出 0.12 m,p = 0.002),`final4` 对 `final5` 是 0.162 对 0.178 m(p = 0.79)。

**2. "采集位姿臂"从来不是纯的。** 位姿与框是两个话题、没有到达顺序保证;位姿常晚于框到达(亚毫秒级),`atExact` 找不到就走流。按节点原始视线逐框反推:`bbp_on` 约 20% 的有效框(每架次 10–31%)走了流,更早批次 13–15%。旧注释"先订阅位姿,所以处理框时它一定在缓冲里"是错的。节点日志里的 "M from the /fpv/gimbal stream" 还包含空框(约 17%),不能直接当有效框比例。所以 A/B 比的是"约 8:2 混合"对"纯流"。

**3. `bbp_off` 那批为什么离群——仍未查清,但范围缩小了**:差异在去旋转之前就有。发射后 0.5 s 起图像里的框就比真值投影高约 1 px(相机光轴、姿态、速度到 3 s 都与 `bbp_on` 相同),3–4 s 起中段多下俯 3.5–4°,在 35 m 处低 0.38 m,末段爬得更快,撞前多偏 0.12 m。同代码顺序飞的 `final5` 与 `final4` 每项撞前指标都在 0.02–0.04 m 内。已排除:参数、固件、桥配置、任务时间线、发射几何、气球相位、各流时延与速率、奇偶架次(199 个顺序架次)、跟踪器跳变、分析脚本负载。没排除:"每对第 2 架"与"带参数覆盖启动"完全共线,以及那一时段的会话状态。另外撞前脱靶的架次间散布(0.1–0.4 m)来源也未查清(线索:发射后 1.5 s 内像素项有亚像素到 1 px 的差异,可能与气球视觉摆动相位有关;LESO 在 2.6 s 首次输出时已分向)。

**4. 当天改动的代码审计**:删除正确、A/B 的"关"臂与删除后的代码在去旋转上功能等价(用删除前的源码快照和录音双向核对);AirSim 插件的相机 RPC 修复无缺陷(Blocks 副本与仓库源码逐文件一致);apm_bridge 的测试与文档正确。已顺手修掉的:`airsim_tracker` 里没用的 `Quaternion` import;`test_publish_detections.py` 改为在函数内导入 ROS 消息(没有 ROS 时逐个用例失败而不是整个会话中止);`README_TRACKER.md` 的测试命令与 `CLAUDE.md` 里"没有测试套件"的过时说法;`simGetImages` 对没有相机的载具恢复原来的 "camera is not set" 应答(之前被我改成抛异常)。

**审计顺带发现、未改的原有问题**(报给用户定夺):`leso.el_term_max` 参数在节点里声明了但从未读入成员变量(yaml 值被静默忽略;当前 yaml 里是 3.0,等于默认值,所以眼下无行为影响);yaml 里 `perception.bbox_pos_std_dev` 与 `physics.drag_coeff` 两个键节点并未声明(一致性测试里被列为仅仿真台架用);`WorldSimApi` 的 `setVehicleLightVisibility/Intensity` 遇到未知载具名仍会空指针崩溃(不是相机 RPC,同一类问题,各一行)。

**工具更正**:`summarize.py` 增加 `contact_geometry()`,逐架次表给出 `miss / mUp / mCross / mBehind` 与 `after`(最近点是否在撞击后);`ab_summary.py` 改为同时列出撞前(miss)与撞后(recCPA);`ab_vertical.py` 的 "at the pass" 改用撞前值。`flight.py`、`forensics.py` 仍在撞后最近点分解。

**冒烟批 `final6`(重建后的仿真器插件、拦截节点、跟踪器,4 架次,限速关)**:4/4 命中并返航,无丢帧、无云台 RPC 错误,`batch_qc` 4/4 干净;撞前脱靶 0.15 / 0.26 / 0.37 / 0.36 m,都在已知的架次间散布(0.03–0.41 m)内。4 架次里有 2 架是"高脱靶"一族(从原点上方 0.33 m 掠过,与 `final5_r10` 的 0.37 m 同类),所以小样本的臂均值不要直接比。

**仍未查清**:架次间撞前脱靶的散布由什么决定;`bbp_off` 那批为什么离群。

#### P7 续 26: 接上 `leso.el_term_max`、去掉宽度估计依赖、桥自己从框推视线、载具灯光 RPC 不再崩溃;桥的相机内参改成与拦截器同一套参数(2026-11-30)

**来源**:续 25 末尾审计列出的三项,加上用户要求对齐真机(桥不应依赖跟踪器算的 `/fpv/target_los`)。

**1. `leso.el_term_max` 接上**:此前节点声明了它却从未读入成员变量(yaml 值被静默忽略;值恰好等于默认 3.0,一直没有行为影响)。现在读入 `leso_el_term_max_`、校验(有限且 ≥ 0,否则 `std::invalid_argument`)、写入 `[LESO-CFG]`(`elTermMax=`)。它只在**非** `vertical_pn` 路径的"附加垂直项"里起作用(`advanced_hybrid_controller.h` 的 clamp);验收 profile 是 `vertical_pn: True`,所以对验收飞行没有影响。测试:新增 `test/controller_leso_el_term_test.cpp`(上限随参数、只限幅不缩放、对称、`vertical_pn` 下不起作用);`test/leso_params_consistency_test.py` 加静态检查"每个声明的参数都要被 `get_parameter` 读回"——对改动前的源码复跑,恰好只抓到 `leso.el_term_max`。

**2. `leso.use_estimator_width` 删除**(连同成员、日志字段 `estW=`、yaml 键、任务脚本 profile 里的键;`LesoOutput::vc_est` 这个没人读的宽度缩放量一并删掉)。验收 profile 本来就是 `use_estimator_width: False` + `w_guess` 1.3 + `freeze_width`,所以 L_nom 前后都是 1.3,行为不变。LESO 栈里**唯一**还用到宽度的地方是观测器已知输入的尺度 b0 = s/L_nom(≈ 1/R)和默认关闭的 d̂ 前馈门;主导引律(PN×Vc_own、APN 偏置的 r_hat = Vc/η、SFT)与宽度无关。考虑过换成尺度无关的 b0 = η/Vc_own,**没有采用**:在 134 架次录音上与真值 1/R 比较(按距离 >35 / 15–35 / 5–15 / <5 m 分段),s/L_nom 的误差中位是 +5% / −6% / −22% / −54%,η/Vc_own 是 +37% / −28% / −33% / −86%——η 滤波在远处有启动瞬态、近处跟不上 η² 增长。`leso_guidance.h` 头部注明 Python 镜像里的 `k_pursuit`/`vc_est` 轴向链是原型独有的。

**3. 桥的云台环视线改为桥自己从框推**(apm_bridge,最大的一项):
- 此前桥订阅 `/fpv/target_los`;仿真里它是 AirSim 跟踪器用图像**采集时刻真值位姿**算的,真机跟踪器用的是**最近的 `/fpv/gimbal` 样本**——同一条链路仿真和真机走的不是一条路。现在桥订阅 `/fpv/target_bbox`,用自己发在 `/fpv/gimbal` 上的姿态里时间戳最近的样本读框,推导逐式照搬真机跟踪器(`drone_tracker/src/hybrid_tracker/target_los.h`、`rotation_history.h`),落在 `apm_bridge/include/target_los.h`。
- 数值:`target_los_test` 260 项(沿用跟踪器的金标值);把桥的 C++ 实现和 Python 参考实现在 5 架次录音上逐步对比,角度差 5e-13 rad,角速度差 ≤ 1.2e-5 rad/s(来自 CSV 戳的舍入)。飞行录音上(`tools/airsim_diag/los_compare.py`,`boxlos1`+`boxlos2` 共 20 架次、9113 个有效框):桥推的角与跟踪器发的角逐框相等(差 0.0),有效性判定 0 处不一致;角速度差中位 0.006–0.007 rad/s、p95 0.07–0.08 rad/s(最近样本对采集位姿),最大 7–9 rad/s 全在过靶之后。框的到达延迟(到达到戳)中位约 90 ms、p99 140–150 ms,在 `gimbal.los_timeout` 0.5 s 之内。
- **重锚定标记**(独立评审揪出,成立):跟踪器被 YOLO 拉回时会把**它自己的**视线角速度清零再发出去;桥改为自己推之后看不到这件事,框的跳变会被当成几帧角速度尖峰。现在两个跟踪器在重锚定后的第一个框上写 `Detection2D.id = "reanchored"`,桥见到就把角速度滤波从零开始(`airsim_tracker_node.py` 的 `publish_detections(..., reanchored=)`,真机 `drone_tracker/src/target_observation.h` 一行)。桥的节点测试实测:俯仰视线以 0.3 rad/s 运动、框一次跳 0.12 rad 时,不打标记云台俯仰角速度指令从 120 爬到约 260(0.1°/s)并持续约 0.3 s,打标记则降到约 100 再慢慢恢复。真机跟踪器那一行在本机用主机 g++ 编译并运行了它的 `target_los_tests`(365 项检查;去掉该行则 1 项按预期失败);整个跟踪器节点需要 CUDA/VPI,本机没有编译。
- **相机内参**(用户要求与 drone_interceptor 保持一致):桥最初用的是 `gimbal.camera_fx_px` 这类像素值参数,已改成拦截器那套 `camera.width_px` / `camera.height_px` / `camera.fov_deg`(算 fx = fy = (W/2)/tan(fov/2),主点在图像中心)或 `camera.intrinsics`(9 元素行主序 K,直接用,两者都设时优先),规则、默认值、报错文案逐字照搬 `resolve_camera_intrinsics()`,`include/camera_intrinsics.h`;`camera_intrinsics_test` 42 项,7 个故意引入的缺陷全部被抓到;节点级测试覆盖 6 种无效配置都拒绝启动。**与拦截器有一处有意的不同**:桥只在云台跟踪目标时才要求内参有效(固定俯仰相机或没有云台时参数照常声明但不检查),拦截器任何时候都要。两份桥 yaml:仿真 1536×960 / 72°;真机 960×960 + K(fx = fy = 1098.3981693,按 `balloon_tracker_params.yaml` 的 6.0 mm / 3.45 µm / 1520→960 算出,须与跟踪器启动日志 `Camera Intrinsics:` 一致)。
- 测试工具的坑(各花了几轮):`gimbal_node_test.py` 原来发给假飞控的 0x10 帧只有 22 字节,节点要求 ≥24 字节,一直被整帧丢弃——以前无所谓,现在桥要靠它合成并发布 `/fpv/gimbal`,所以改成完整 24 字节(带水平姿态);我自己中断过的诊断脚本留下了两个桥节点进程在同一 ROS domain 上,把节点测试搅得忽过忽不过,清掉后 3/3 稳定。
- 仍然发布 `/fpv/target_los` 的地方:两个跟踪器(验收任务脚本还读它做视觉标定和轨迹记录列;台架的 `fake_bbox_publisher.py` 已不再发)。桥不再订阅。

**4. 载具灯光 RPC**(`simSetVehicleLightVisibility` / `simSetVehicleLightIntensity`):它们绕过 RPC 层的载具检查,直接在 Unreal 模块里对空指针解引用(未知载具名在 `WorldSimApi`,未知灯名在游戏线程上的 `PawnSimApi`)。修复:`WorldSimApi::requiredVehicle()`(与 `simGetImages` 共用)和 `PawnSimApi::requiredLight()` 在 RPC 线程上查,查不到抛 `std::invalid_argument`。`camera_rpc_names_check.py` 加了这两项:未知载具、未知灯名都被拒且点名;临时在 `settings.json` 里给 Copter 配了一个灯验证合法调用返回 `True`(14/14),随后原样恢复设置(md5 `345b906a…`);最后重建插件、重启 UE 后复查:名字检查通过、相机指令 11/11、传送竞态 20/20。AirSim 自带的 C++ 客户端绑定发这两个调用时漏发灯名(上游问题),只在文档里记了一句。

**验证飞行**(验收命令原样;精度一律看撞前指标,见续 25):

| 批次 | 桥 | 命中 / 返航 | 撞前脱靶 中位(p90,最大) | 过靶垂直偏移 | 相机指向误差中位 |
|---|---|---|---|---|---|
| `boxlos1` | 框推视线,像素内参参数 | 10/10 / 10 | 0.21 m(0.30,0.36) | −0.17 m | 1.50° |
| `boxlos2` | 同上,`camera.*` 参数 | 10/10 / 10 | 0.29 m(0.37,0.37) | −0.19 m | 1.61° |
| 交错 `losold` | 提交版桥(订阅 `/fpv/target_los`),3 架 | 3/3 / 3 | 0.10 / 0.18 / 0.36 m | −0.18 m | 1.47° |
| 交错 `losnew` | 最终代码(含重锚定标记),3 架 | 3/3 / 3 | 0.04 / 0.15 / 0.35 m | −0.15 m | 1.66° |

- `batch_qc`:四个批次全部 0 次框跳变、0 个 RC 回退帧、返航无 XY 失效区段。
- `boxlos1`/`boxlos2` 的撞前脱靶处在旧桥各批次(10 架一批:0.13–0.25 m;`final6` 4 架 0.29 m)的上沿,单看分不清是桥的代价还是批间散布,所以做了交错对比(同一 UE 实例逐对交替,每对内先后顺序交替;原计划 15 对,3 对后用户要求无问题即提前结束)。**3 对里新桥的撞前脱靶都不大于旧桥**(0.04 对 0.10、0.15 对 0.18、0.35 对 0.36;均值 0.18 对 0.21 m),第 3 对两臂同时偏大——说明 `boxlos2` 的 0.29 m 是会话级的散布,两臂都有,不是桥改动带来的。3 对只够排除明显退化,不够定论小差异。
- 相机指向(发射后 3 s 到过靶,`tools/airsim_diag/pointing.py`):新桥两批 1.50° / 1.61°,旧桥五批 1.45°–1.54°,交错里 1.66° 对 1.47°;相机角速度抖动相同。云台环本身没有变差。

**独立评审**(2 个评审 + 10 个复核,只读):10 条发现,4 条成立、6 条被驳回(其中 5 条是复核期间已按建议改掉)。成立的重要一条就是上面的重锚定标记;其余是 ROS 时钟回拨时桥没有一并清角速度(已改)、台架假目标发布器还在发没人读的 `/fpv/target_los` 且默认图像尺寸与桥的真机 camera 段不一致(已去掉发布、写明约束),以及拦截器里原有的 `[DBG]` 临时日志不加锁读估计器宽度(只影响日志,未动)。

**未改、留给用户定的**:`/fpv/target_los` 话题本身(两个跟踪器仍在发;任务脚本只在目标**悬停**的任务里用它做视觉标定,验收场景是 orbit,从不调用,所以验收结果里一直是 `visual n/a`,这个话题在验收链路里只剩轨迹记录的两列);桥是否也应像拦截器那样无条件要求内参;真机 camera 段的取值请对照跟踪器启动日志确认;`airsim_intercept_mission_unittest.py::test_yaml_uses_existing_range_and_mode_validation` 在改动前就失败(与参数范围有关)。

#### P7 续 27: 宽度先验到底影响什么——η/Vc_own 为什么不能当 1/R,先验差多少要紧(2026-11-30,纯离线)

**问题**(续 26 之后):LESO 里只剩观测器自身加速度输入的尺度 b0 = s/w_guess 用到宽度;为什么不用尺度无关的 η/Vc_own;目标真实宽度与固定先验差很多时怎么办。工具在 `tools/airsim_diag/width_prior/`(README 有方法与数字),全部基于录音,不飞。

**1. η/Vc_own 为什么差**(26 架次,交战窗内逐控制周期,真值来自 truth.csv):

| 真实距离 | 框尺寸/先验(在用)对 1/R 的误差 中位(p10,p90) | η/Vc_own 的误差 | η估/η真 | Vc真/Vc_own | η在下限 0.25 | b0 在下限 0.02 |
|---|---|---|---|---|---|---|
| 50–80 m | +10%(+3,+17)% | +72%(+36,+150)% | 2.26× | 0.77× | 60% | 83% |
| 35–50 m | −1%(−4,+3)% | +2%(−28,+45)% | 1.20× | 0.85× | 58% | 1% |
| 25–35 m | −4%(−8,0)% | −30%(−51,+37)% | 0.79× | 0.91× | 8% | 0 |
| 15–25 m | −12%(−17,−8)% | −33%(−46,+37)% | 0.71× | 0.94× | 0 | 0 |
| 5–10 m | −33%(−41,−27)% | −39%(−51,−29)% | 0.64× | 0.94× | 0 | 0 |
| 3–5 m | −48% | −46% | 0.57× | 0.96× | 0 | 0 |

- η 不是自由的膨胀率估计:它被设计钳在 ≥ 0.25(给权限爬坡/前置用),而 35 m 外真实膨胀率只有 0.11–0.23 → 六成时间里 η 贴着下限,不含距离信息(50–80 m 处是真值的 2.26 倍)。
- 离开下限后它的离散度是尺寸法的 5–10 倍(35–50 m:p10–p90 −28%…+45% 对 −4%…+3%):η 要对带 15% 乘性噪声的框尺寸做微分,滤波器又是按平滑调的。
- 末段真值按 1/t_go 爆发,滤波器跟不上(η估/η真 0.71 → 0.23×)。
- Vc_own 比真实闭合速度高(35–80 m 高 18–30%,25 m 内高 4–10%;目标的径向运动 + 捷联速度偏差)。
- 尺寸法自己也有错:50 m 外 b0 钳在 0.02(+10%);15 m 内滞后(五帧中值 + 框延迟,20 m/s 下约 0.26 s ≈ 5 m),到 1–2 m 处 −75%;但 80–25 m 之间误差在 4% 以内。所以在它有用的区间里,尺寸法又准又稳,η/Vc_own 两头都不行。**结论不变:不换。**

**2. 先验差多少,对 LESO 横向律要紧吗**(把真实的 `LesoStack` 按节点的方式在录音上重放,只把 L_nom 乘一个系数;重放对节点记录在 2.6–7.0 s 内一致:14 架次俯仰角中位差 1e-4 rad、角速度估计相对差 1.2%、指令相关中位 ≥0.9994,最差一架 0.986):

| 先验 | 横向指令 RMS 变化 az / el | 视线角速度估计变化 az / el | 指令最大偏差 | 角速度估计对真值的 RMS 误差(×1 时 az 0.0071、el 0.0156 rad/s) |
|---|---|---|---|---|
| ×0.5 | 22% / 21% | 18% / 14% | 2.5–2.8 m/s²(上限 14) | +28% / ±0 |
| ×0.7 | 10% / 9% | 8% / 6% | 1.1–1.4 | +10% / −3% |
| ×1.4 | 7% / 6% | 5% / 3% | 0.8–1.0 | −4% / +2% |
| ×2 | 12% / 10% | 10% / 6% | 1.3–1.5 | −4% / +4% |
| ×3 | 15% / 13% | 12% / 7% | 1.7–2.1 | +1% / +8% |

横向律对先验不敏感:先验差一倍,指令变化约一成、角速度估计误差变化不到一成;偏小比偏大更糟;1.3 m 对这个目标正好在最优点附近。现在每架次 15 m 内 b0 本来就因为滞后低了 12–48%,照样 0.16 m 脱靶命中,是同一件事的旁证。这是开环重放(同一条轨迹上的指令差),闭环脱靶差多少没有测。

**3. 真正经不起先验错的是距离键控的逻辑**:验收 profile 是 `freeze_width: True`,IMM-UKF 的距离就是 fx·w_guess/框宽,先验差 k 倍,所有距离门整体平移 k 倍(35 m 到达包络、30 m 倾角放宽、15 m 抖动、5 m 刹车)。用 1.3 m 时距离对真值:80–25 m 内 ±3%,10–15 m +7%,5–10 m +17%,3–5 m +37%(检测器等效宽度从 1.28 m 涨到 1.78 m)——也就是说先验按 25–80 m 标定是准的,近距偏大。

**4. 所以宽度不确定时怎么办**:
- 先验要标定的是**检测器等效宽度**(框宽 × 真距离 / 焦距),不是物理尺寸,而且在距离门起作用的 25–50 m 段标定。
- 真机有雷达:`estimation.freeze_width: false`,节点在交接时用"雷达距离 × 框宽 / fx"测宽度(中值/MAD 剔野值 × width_scale)并锁定,先验只在交接前有用。注意:删掉 `leso.use_estimator_width` 之后,LESO 的 b0 始终用配置的先验,雷达测到宽度也不会同步——按第 2 条影响很小(≤10%);要同步的话在雷达锁定处把节点的 `w_guess_` 一并更新即可(未做)。
- 没有雷达又不知道宽度:单目在线收敛的 W 在 AirSim 里逐架次漂 0.56–0.81,不可靠,所以才冻结;这种情况下只能取一个偏稳妥的值——对 LESO 宁大勿小,对距离门两个方向都会错,只能按第 3 条标定。
- 闭环影响要测的话:重启 UE 后 `batch.sh` 两臂 `--param estimation.w_guess=0.9` / `1.8` 交错各 10 架(未做)。

**续 27 补充:GPS/里程计能让 η/Vc_own 变好吗——不能**(用户问:有 3D Fix、`/fpv/odom` 有效时 Vc_own 是否就准了)。26 架次交战段,把节点的 Vc_own(IMU 捷联速度沿视线)与真实距离变化率之差拆开(`tools/airsim_diag/width_prior/vc_own_error.py`):

| 距离 | 真实距离变化率 | 节点捷联的 Vc_own | 真实的自机闭合速度 | 两者之差 = 目标自身的径向运动 | 捷联速度误差 | 
|---|---|---|---|---|---|
| 50–80 m | 6.5 m/s | 8.4 | 8.7 | +2.2 m/s(+33%) | 0.62 m/s |
| 35–50 m | 10.5 | 12.4 | 13.0 | +2.5(+23%) | 0.65 |
| 25–35 m | 15.3 | 17.0 | 17.6 | +2.3(+15%) | 0.68 |
| 15–25 m | 18.0 | 19.2 | 19.8 | +1.8(+10%) | 0.68 |
| 5–10 m | 18.1 | 19.3 | 19.8 | +1.7(+10%) | 0.67 |

- Vc_own 与真实距离变化率差的那 1.5–2.5 m/s 几乎全是**目标自己的径向运动**(气球 2.5 m/s 的轨道在远离),任何自机里程计都量不到;捷联速度本身只差 0.6–0.7 m/s(速度的 3–5%,沿视线还偏低约 3%)——任务从发射架静止起算、交战只有 8 s、加速度计零偏已标定,捷联在这个区间本来就准。
- 把 Vc_own 换成**真实的**自机速度,η/V 的误差只动 1–7 个百分点(50–80 m:+72% → +65%;35–50 m:+2% → −3%;25–35 m:−30% → −33%)。
- 即使分母换成真实距离变化率(连目标的径向运动都已知),剩下的就是 η 自己的误差:+125% / +20% / −21% / −29% / −29% / −36% / −44%(50–80 m … 3–5 m),离散度仍是尺寸法的 5–10 倍。瓶颈在 η,不在 Vc。(原写「帧间尺寸噪声 15%、要平均约 1.4 s」——**不对**,那是滤波器假设的噪声;实测发布框的快噪声只有约 2%,见下面「如何获得更好的 η」。)
- 续 27 表里"Vc_own 比真实闭合速度高 18–30%"的说法据此更正为:高出的部分来自目标径向运动,捷联速度本身略偏低。没量的:发射段 GPS 里程计本身的延迟与噪声(记录器不录 `/fpv/odom`)。

**续 27 补充 2:如何获得更好的 η**(用户问;纯离线,26 架次录音上按「因果」评估——每个采样时刻只用当时已到达的帧;`tools/airsim_diag/width_prior/eta_noise.py`、`eta_quality.py`;**没有改节点,没有飞**)

**先看数据够不够**(`eta_noise.py`):节点拿到的框尺寸(跟踪器 KF 平滑后发布的框)减去 0.3 s 滑动趋势,快噪声只有:宽 2.2%、高 1.4%、几何平均 √(宽×高) 1.7%(滞后一帧自相关 0.34–0.44)。而节点滤波器假设的是 15% 乘性噪声外加 10% 的方差下限——悲观了 7–50 倍。单架次逐帧看(boxlos1_r1),0.3 s 局部斜率与真值:0.235 对 0.230、0.319 对 0.315、0.677 对 0.706、1.24 对 1.35。**信息一直在,是估计器把它丢了。**

**现在的 η 差在哪**:
1. 噪声模型太悲观(`eta_sigma_frac` 0.15、`eta_r_floor` 0.01)而过程噪声太小(`eta_q` 0.01)→ 稳态增益极低,η 的时间常数在秒级。
2. 初值 η₀ = 0.3 配 P₁₁ = 0.25 → 起步乱跳(同一架次里 0.49 → 0.25 → 0.47)。
3. 钳在 ≥ 0.25:35 m 外真值 0.11–0.23,六成时间贴着下限。
4. 五帧中值预滤波再加 2 帧滞后。
5. 用的时刻比测量时刻晚(框延迟约 86 ms)却不按模型外推。
6. 尺寸的阶跃(检测器重初始化)被当成膨胀率的变化。

**实测(η估/η真,中位与 p10–p90)**:

| 距离 | 节点现在 | 只改现有滤波器的参数(r 0.3%、q ×100、去中值、下限 0.02、外推) | 0.4 s 二次拟合局部斜率 + 外推 |
|---|---|---|---|
| 50–80 m | 2.25(1.72–2.72) | 1.14(0.17–2.62) | 1.10(0.00–2.24);1.2 s 线性窗 1.11(0.84–1.74) |
| 35–50 m | 1.21(0.82–1.72) | 0.94(0.54–1.61) | **0.96(0.69–1.27)** |
| 25–35 m | 0.78(0.54–1.52) | 0.88(0.70–1.51) | **0.89(0.74–1.12)** |
| 15–25 m | 0.72(0.58–1.46) | 0.87(0.78–1.49) | **0.89(0.82–0.95)** |
| 10–15 m | 0.70(0.60–0.86) | 0.87(0.80–1.03) | **0.86(0.79–0.92)** |
| 5–10 m | 0.63(0.52–0.75) | 0.89(0.79–0.97) | 0.80(0.73–0.86) |
| 3–5 m | 0.56(0.42–0.65) | 0.80(0.51–0.88) | 0.67(0.57–0.76) |

- 局部斜率估计器:尺寸取 √(宽×高),对 ln(尺寸) 在最近 0.4 s 的帧上做二次拟合,取最新一帧戳处的斜率,再用 η̇=η² 外推到当前时刻。35–10 m 中位 0.86–0.96、散布 ±7–15%(现在是 ±40–50%);剩余约 10% 的偏低是「尺寸量到的膨胀率本来就比 −Ṙ/R 小」(近距检测器等效宽度变大)。
- 只调现有滤波器的参数能到中位 0.87–0.94,但散布仍然很宽(15–25 m:0.78–1.49):卡尔曼结构把尺寸阶跃当成膨胀率变化;不如局部斜率 + 稳健拟合。
- 远处(η≈0.12,框每帧只长约 0.1 px)任何 ≤0.4 s 的办法都不行(逐架次中位 0.2–2.0),要 1 s 以上的窗:0.84–1.74。窗口长度应随 η 自适应(远处长、近处短)。最后一秒仍低 20–35%:86 ms 的处理延迟是主因。

**更好的 η 换来什么**:
- 对它现在的用途(权限爬坡/衰减、门控):有意义——远处不再贴着 0.25。但这两处门是按现在这个 η 调的,换 η 会改变发射段和末段的权限,必须重新 A/B;建议先作为调试量并行输出。
- 对测距(R = Vc_own/η):散布缩小 3–5 倍(25–35 m:p10–p90 从 −51%…+37% 到 −33%…0%;15–25 m 到 −23%…−12%),但留下 −18…−24% 的一致偏差(目标在远离 + 近距视觉宽度变大;目标迎面飞来时偏差反号)。所以它还是不如「框尺寸/标定宽度」准,但**当宽度先验可能错 40% 以上时**(真机目标宽度未知)它更有把握;也可以两者结合,用 s·Vc_own/(fx·η) 在线估检测器宽度(带同样的 ±25% 偏差)。

**再往上**:降低跟踪器处理延迟(86 ms)、提高帧率、尺寸改用分割面积、稳健(Theil–Sen/Huber)拟合抗尺寸阶跃、对「视觉宽度随距离变大」做标定修正。

#### P7 续 28:η 估计器落地——斜率拟合、撤销跟踪器的尺寸滤波、跟踪器重初始化的框阶跃;交错 A/B、六轮评审与遗留(2026-12-01 ~ 12-02)

**任务**(用户 12-01):尽可能改进 η 的估计精度(暂不考虑降低处理延迟、提高帧率),效果不低于使用固定先验 w_guess。节点已改(`src/leso_guidance.h` 的 `EtaSlopeEstimator`、`src/interceptor_node_relative_imm_ukf.cpp` 的参数、调试数组和跟踪器标志的接线),**未提交**。Python 参考实现在 `test/leso_eta_slope_reference.py`,C++ 逐帧复现它(64 个带标志的合成目标 60975 个值,同精度输入下 0 差值,最大相对差 `4.06e-08`;原 `%.9f` 截断探针的 83 处差值均由 `1e-9 s` 舍入翻转窗边界所致;另有 4 张 golden 表钉在单元测试里)。

**1. 三处根因都不在数据,在跟踪器怎么发布框尺寸**:
- **nanotrack 的尺寸一阶滤波**:`size ← size(1−lr) + 回归值·lr`(仿真与真机 `nano_tracker.cpp` 同一行,lr = 0.348·score·scalePenalty,录音上 0.22–0.33),中心不滤波。发布的尺寸因此比自己的时间戳晚 0.07–0.12 s,框长得越快亏得越多:15 m 内让斜率法的 η 偏低 12–44%。估计器按 `leso.eta_size_tau`(0.10 s)把它撤销(`undoSizeFilter`)。
- **跟踪器重初始化是常态**(第五轮评审揪出来的;我此前只数到 13 架次,是把丢帧后的帧对排除掉了,也只数了门控抓到的那部分):138 架次录音按 tracker.log,任务触发后 2.6–4.5 s(节点隔离期结束后的 2 s 内,正是发射段)有 78 次重初始化,分布在 70 架次(一半),在 45–58 m。发布的框瞬间比原水平差 −2…+24%(中位 +12%),0.45 s 后 −6…+10%(中位 +4%)。当成膨胀读,η 会先掉到 ~0(中位 0.15 s,最长 0.44 s;回到 90% 需 0.2–0.7 s)再冲到真值的约 2 倍(三分之一达 2–4 倍)。
- **远处的 η 并非"不影响导引"**(第五轮评审揪出来的,我此前写反了):η < 0.5 时只有远处权限爬坡用到它,但这一道就乘在两路指令上——`att_far = 0.15 + 0.85·η_ema/0.5`(η_ema 是 0.5 s 的 EMA)。真值 0.2 时,估成 0 权限是真值该有的 0.3 倍,估成 0.4 是 1.7 倍。所以重初始化后的 η 误差会直接进指令。

**2. 最终估计器**:
- 每帧对 ln(√(宽×高)) 在窗内做稳健二次最小二乘,取最新一帧处的斜率。窗长 = clamp(0.4/η, 0.3, 1.5) s,按上一次拟合的 η 定;框不涨或明显变慢时窗保持;离群点按 3 个稳健 σ 剔一次。任何时刻按 η̇ = η² + uη 从最新拟合帧外推到当前(u = 自机沿视线的加速度 / 闭合速度),最多 0.5 s。
- **跟踪器的标志**(最终版,12-02):跟踪器重初始化后发布的第一帧带 `Detection2D.id == "reanchored"`(仿真跟踪器和真机 drone_tracker 的 `target_observation.h` 都打,桥已经在用)。节点记住标志,随 `LesoStack::visionUpdate` 的末位参数传给估计器——栈等到通道接受、且估计器未因 `<4 ms` 重复或 `<=1 px` 退化忽略的那一帧才清除它。远处(有拟合可以沿用,且沉降时间里框长得不到 15%:20 m/s 约 53 m 外)从带标志的这一帧起跳过 0.4 s:这些帧不入环,沿用上一次拟合,跳完按丢帧规则在落定后的帧上重新起拟合;新段第一次拟合等满 7 帧(稳健剔除要 7 帧才能剔掉一帧坏值;在它做成之前门控是盲的)。近处或还没有拟合时不跳(没有拟合可沿用就跳,量过并不更好:η 会是 0 约 0.6 s)。
- **门控**(给不打标志的跟踪器;也是标志出现前的全部):最新帧与"上一次拟合 + 跟踪器滤波"的预测相比,差超过 max(3%, η·帧周期, 3 px/尺寸, 丢帧时的停转余量) 就不进拟合。连续 4 帧同号且一致 = 框阶跃:近处把这 4 帧放回、旧帧整体平移到新水平(距上一次 0.3 s 内不认第二个);远处同样跳过沉降时间。只靠门控只能抓到 78 起里的 16 起(15 架次,其中 13 起在 50 m 外):阶跃不到框的 3 px(9–11%)时,框一开始沉降就落回门限以内,被拟合进去。
- b0:`leso.b0_source` = `size_median`(旧:五帧中值)/ `size_eta`(默认:最新未跳过帧的宽度按 1/(1−η·dt) 携带过延迟)/ `eta`(η/max(Vc_own, 下限),尺度无关,可选);`leso.eta_estimator` = `slope`(默认)/ `kalman`(旧)。旧配置(`kalman` + `size_median`)与 git HEAD 逐位一致(896 个控制周期的合成交战、7 行×29 字段的 pinned 值、一次门控触发 6 次的交战),也看不到跟踪器的标志。
- 节点参数不变:`leso.eta_window_min` 0.3、`eta_window_max` 1.5、`eta_window_gain` 0.4、`eta_reject_sigma` 3.0、`eta_carry_max` 0.5、`eta_size_tau` 0.10;调试数组 74–85(86 个值;74 η 测量值、75 旧 η、76–77 两种 b0[b0_eta、b0_median;生效 b0 在 d11]、78 窗长、79–81 拟合 σ/帧数/龄、82 原始斜率、83 门控帧数、84 重锚数、85 按标志跳过的次数)。记录器已跟上(`tools/airsim_diag/recorder.py`)。

**3. 录音回放**(真 C++ 栈按节点的方式重放,138 架次,任务触发后 7 s 内,因果;`tools/airsim_diag/width_prior/stack_validate.py`,标志取自 tracker.log):

| 真距离 | η估/η真 中位 (p10,p90):最终栈 | 旧滤波器(12-02 那批飞行时的记录) |
|---|---|---|
| 50–80 m | 0.84 (0.00–1.79) | 2.26 (1.72–3.25) |
| 35–50 m | 0.97 (0.83–1.26) | 1.19 (0.84–1.76) |
| 25–35 m | 1.01 (0.88–1.16) | 0.78 (0.55–1.46) |
| 15–25 m | 0.98 (0.90–1.04) | 0.72 (0.60–1.46) |
| 10–15 m | 0.98 (0.90–1.08) | 0.71 (0.60–1.33) |
| 5–10 m | 0.99 (0.88–1.08) | 0.64 (0.54–0.73) |
| 3–5 m | 0.90 (0.72–1.10) | 0.58 (0.36–0.68) |

50–80 m 的 p10 = 0.00 是第一次拟合之前的 0.3 s。78 起早期重初始化之后 1.5 s 内 η 的平均相对误差(各起的中位):有标志 0.28,没有标志 0.53,旧滤波器 1.08;最大误差的中位 0.75 / 1.10 / 8.73。标志让 62 起跳过沉降(其余 16 起:15 起来时还没有拟合可沿用,1 起带标志的帧没送到栈)。有了标志,门控在 4–80 m 零误拦(7 s 撞前在 2.5–80 m 仅 1/17,485 帧、含 2.5 m 内共 16/17,536 帧,其中 5 帧在物理撞击之后)。

**4. 飞行中的精度**(节点调试数组对真值,η估/η真 中位,50–80 … 3–5 m):tauC 16 架次(无标志的版本)0.89/0.94/1.01/0.97/0.99/1.00/0.96;newG 12 架次(同)0.89/0.98/1.00/0.99/0.99/0.97/0.96;同批旧滤波器 2.26/1.20/0.76/0.74/0.71/0.65/0.57。带标志的版本的飞行数字见第 5 节末行。

**5. 交错 A/B**(同一仿真实例、逐对交错、次序逐对交替;配对 Wilcoxon;脱靶取撞前几何 `summarize.contact_geometry`,不是记录里的最近距):

| 批次(旧 → 新) | 对数 | 撞前脱靶 中位 旧 → 新(p) | 垂直偏差 旧 → 新(p) | 命中 / 返航 |
|---|---|---|---|---|
| etaA → etaB(斜率拟合,未撤销滤波) | 12 | 0.223 → 0.175 m(0.18) | −0.181 → −0.116(0.064) | 24/24;23/24(etaA_r7 是脚本竞态,见记忆 [[mission-script-rth-disarm-race]]) |
| tauA → tauC(撤销滤波) | 16 | 0.235 → 0.198(0.093) | −0.184 → −0.116(0.034) | 32/32;32/32 |
| finA → finB(+ 门控) | 12 | 0.221 → 0.174(0.34) | −0.191 → −0.120(0.15) | 24/24;24/24 |
| oldF → newF(门控 v3) | 12 | 0.279 → 0.172(0.34) | −0.241 → −0.124(0.092) | 24/24;24/24 |
| oldG → newG(门控 + 远处跳过沉降,无标志) | 12 | 0.214 → 0.152(**0.005**) | −0.178 → −0.116(0.064);横向 −0.129 → −0.080(0.016) | 24/24;24/24 对 23/24(newG_r4:气球脚本在被撞后离开运动包络而退出,任务脚本随即中止返航监督——目标侧,命中 0.125 m) |
| oldH → newH(最终:加跟踪器标志) | 12 | (飞行后回填) | (飞行后回填) | (飞行后回填) |

前五批 128 架次全部命中;新臂的撞前脱靶每批都更小(16–38%),12–16 对里只有 oldG→newG 的脱靶本身和 tauC 的垂直偏差、oldG→newG 的横向偏差过了 5%。finB 有一项是新臂更差:沿飞行方向落在目标后面的量 −0.017 → −0.060 m(p = 0.003),量级 4 cm。两批返航未完成都是脚本侧的(解锁沿竞态、气球包络检查),不是载具故障。

**6. 飞过的构建不等于最终源码——回放里量出来的**:`newF` 批飞的是门控 v3;之后评审改出 v4(锁住"已越过"、门控只在丢帧时放宽、重锚后 0.3 s 内不认第二个阶跃、回放帧忽略)。把各构建在录音上逐控制周期对比:v3 与 v4 在 23 架次(20%)上不一样,差别全在 50–54 m 的跟踪器重初始化——v3 有一处真缺陷(阶跃后两帧略微回缩就被判成"框停涨",阶跃帧被放回拟合,η 冲到 3.4–6.6 倍),v4 修掉它,但改成读沉降过程本身(η 掉到 0 约 0.7 s)。v5(远处跳过沉降)只抓到其中 15 架次(16 起);v6(标志)才覆盖到 62 起。所以每一版的飞行证据都不能直接算到下一版头上,最终版单独补飞 oldH → newH。

**7. 合成目标上的门控与标志**(`test/leso_eta_gate_test.cpp` 203 项、`test/leso_eta_slope_test.cpp` 831 项;跟踪器尺寸滤波 0.10 s、2% 噪声):12–35 m 的瞬时阶跃 ±10…30%,第 5 帧起误差 18–38%(不门控 56–296%),携带的宽度 2–13% 跟上新水平;远处阶跃跳过期间 2–25%,重启后头 8 次拟合 4–24%;录音里的形状(瞬间 +13%、落定 +5%)在 50 m:有标志 32% 对没有 61%;门控放过去的 7–8% 阶跃经栈送入(精确尺寸):有标志 1% 对没有 148%;通道连续拒收或估计器忽略(`<4 ms`/`<=1 px`)的那帧带标志时,标志顺延交给下一帧;旧配置看不到标志;单帧偏 10–40% 误差 ≤7%;丢帧不触发门控、拟合在第 5 帧回来;目标被越过后 η 在一两帧内降下来;回归器的渐变在持续的整个过程里都被当成增长。

**8. 评审六轮改掉的问题**(每轮至少揪出一处会出错的行为或一句错话):v2 的"平帧旁路"把阶跃后的下降沿当平帧放行;阈值被误写成 `min(4σ, gate_min)` 丢了 3% 下限;拟合在最新帧处求值却取了最旧帧;强制重锚的测试序列自己有错;`n_still` 看原始帧间差(把阶跃后的回缩当停涨);越过后反复开关门控;重复帧被当成新量测;门控运行中停转余量把阈值放宽;重锚后滤波器重建滞后被判成第二个阶跃;第 5 轮:远处 η 会进指令(权限爬坡)、跟踪器重初始化有一半架次(不止 13 架次)且门控只抓到 16 起 → 加跟踪器标志;跳过后前 5 帧门控失明 → 新段首拟合等 7 帧;晚到的重锚决定不构成间隔 → 跳过至少到最后一帧之后 3 帧;events 脚本的窗口写成 1.0 s 却按 1.5 s 报数。第 6 轮(2026-12-03,41 代理完整正反复核):核心估计器与接线在 30 Hz 工况及 138–812 架次录像上无实质缺陷(全部 13 条代码/接线机制的实战后果均被量化证伪),唯一双视角成立的是 `width_prior/README.md` 中 `tracker_marks.py` 输出 JSON 却写成 `MARKS` 文本路径及 `0.04` 旧值(已修);同时按评审建议一并落地了防御性修补(`if (!has_fit_ || fresh_)` 防低频死锁、`!fresh_` 门控守卫与跳过结束清 `flagged_`/`stopped_`、`update` 返回 bool 保 `reinit_pending_`、`bool settling_` 替正时间哨兵、节点加锁与 `MISSION`/`stop` 清复位)及对应单测与文档口径更正(`13→16`、`1/17,485`/`16/17,536`、`d74–d85` 索引与同精度 `0/60,975` 一致性)。

**9. 仍然有的限制**:
- 45 m 外 η 的信息量就不够:因果的 0.3 s 框速率对真值均值的 p10–p90 在 45–60 m 是 0.63–1.54(35–45 m 0.97–1.20)。它经权限爬坡进指令,但估计器补不了。
- 第一次拟合(0.3 s 的窗)和重初始化后的第一秒是最弱的两段:2% 噪声下首拟合值 ±50%,跳过之后重启的头几次拟合 ±40%(录音上实际 0.3–0.6% 帧间散布,要小得多)。
- 重初始化来时还没有拟合的(138 架次里 15 架次,都在隔离期结束后的 0.5 s 内)只能照常拟合沉降帧;跳过并不更好(量过)。
- 约 35 m 外向下的阶跃、或不带标志的小阶跃,只要不超过门限(3 px 的增长余量:35 m 处 8%、53 m 处 11%)就会进门,读成一个窗口的"膨胀变慢"。录音上没出现过。
- η 键控的两道门(近距衰减 η∈[1,3]、远处爬坡 0.5)现在在真实 η 到位时就动作:近距稳态衰减从约 11–12 m 挪到 ~17.5–5.6 m(对齐真值 ~17.8–5.9 m);50–80 m 的权限系数从旧滤波器的 0.52 变成 0.29(真值口径 `0.292` 对实测 `0.295`)。交错 A/B 里净效果是好的,但爬坡的阈值(`att_eta_on`/`att_eta_tau`)是按旧 η 的口径调的,没有重调。
- IMM-UKF 的测距仍用固定宽度 `freeze_width`;`leso.eta_size_tau` 是跟踪器的属性,换跟踪器要重量;真机上若噪声比仿真大,重初始化后 0.15 s 内会有一次 ±50–100% 的抖动。

**10. 对续 27 补充 2 的更正**:"最后一秒仍低 20–35%,86 ms 的处理延迟是主因"——不对。主因是跟踪器的尺寸滤波(可以撤销);撤销后 5–3 m 是 0.96–0.97。"帧间尺寸噪声 1.7%"是"减 0.3 s 趋势"的口径;12-01 的录音上 ln(框×真距离) 的帧间散布是 0.3–0.6%,但 0.3 s 尺度上会漂 ±1%。

**11. 没做的**:任务脚本的解锁沿竞态;气球脚本被撞后的包络检查(应让返航监督继续);远距向下阶跃的门限;`att_eta_on`/`att_eta_tau` 按新 η 重调;跟踪器直接发布回归器的未滤波尺寸(能去掉尺寸滤波这处根因);`b0_source=eta` 的飞行验证;提交。

#### P7 续 29:地面发射助推——保持发射姿态(2026-12-02)

**用户的问题**:`launch.max_tilt_deg` 似乎意义不大——飞行器发射时卡在发射架上,要推力(一般大于 2 倍重力,防止掉落)才能起飞,所以无论发射倾角如何都需要发射助推;发射时的振动可能影响相机对目标的锁定,助推阶段应控制姿态、保持发射时的姿态角不变。要求分析是否合理并改进。

**1. 分析:两点都合理;原来的两个量都不是为导轨发射架定义的**(读代码 + 12-02 的飞行记录):

- 助推是否触发与倾角无关(看桥的落地检测),这点本来如此。`max_tilt_deg` 管的是助推期间**推力方向相对竖直方向**的倾角上限,不是相对发射姿态的。仿真里载具低头 43.8° 停在托盘上(推力轴离竖直 44°、朝向目标),上限 35° 的含义是"往回转到位":验收发射的第一条指令就是以饱和角速度 2.98 rad/s 回转 34°(P 律 K_att×误差;`newG` 12 架次 2.97–2.99),助推结束后(约 0.65 s)再往前压到导引姿态,一来一回约 112°/0.8 s。对卡在导轨上的载具,这条指令在离轨前既执行不了又有害(续 3:在托盘里翻身)。
- `accel`(垂直加速度下限 8 m/s²)换算成推力是 (8+g)/cos(倾角):0° 时 1.8 g、44° 时 2.5 g、70° 时 5.3 g——倾角越大要得越多,而要求是"沿机体轴至少 2 g",与倾角无关。
- 助推期间保持发射姿态:载具离轨时的姿态就是安装姿态;保持期间角速度指令≈0,受约束时飞控速率环不会积分饱和;相机不随姿态运动。
- 默认值不能一刀切:AirSim 的发射架是没有锁的斜托盘,载具靠在上面,推力沿托盘法向时对沿托盘方向的重力分量(约 6.8 m/s²)没有抵消,载具会往回滑到离地为止;提前回转正是下滑短一半的原因(续 5)。用户 11-26 已定验收场景发射时序不改。所以:主 yaml(真机)`attitude_hold: true`;验收剖面(任务脚本 `apply_interceptor_profile`,对**所有**导引后端)显式设回 `false`,原行为数值不变;`--launch-attitude-hold` 才在仿真里飞保持版,配 `--launcher-release-delay` 模拟锁扣。

**2. 最终实现**(第三版):

- `advanced_hybrid_controller.h`:助推第一拍记下完整发射姿态(`launch_R_` 机体到世界、`launch_z_` 推力轴)。`launch.attitude_hold` 为真时,助推期间用三维测地旋转矢量(`launch_R_ * R_b2n^T`,近 π 时用对称化 `(back + I)` 兜底)生成 `omega_world = K_att * rot_vec`,**完全不依赖相机方位 `az_bore`**(第二版曾用"推力轴+云台方位",评审发现当发射架倾斜且机载相机仰指 60° 时绕推力轴滚转通过 `1/sin(el)` 耦合云台方位,1° 扰动 1.5 s 发散到 4.2°,70° 时 30°;三维测地保持在 30°/60°/80° 相机下都衰减);导引的倾角、横向律、偏航前馈和 `max_yaw_rate_` 限幅在保持期一律不跟;**推力固定为 `launch.thrust_g` 沿机体轴**(用油门律同一个带下限的余弦换算,任何倾角/机体姿态下都是 `thrust_g·g`),不跟导引垂直需求;结束条件为 `held_for >= launch.min_duration` 且爬升率或沿发射轴速度 `>= launch.exit_speed`(新增 `compute_control` 末位参数 `v_own_world`,节点的捷联速度),或超时 `max_duration` 3 s(若超时仍未达速置位 `launch_stalled()`,节点报一次 WARN)。`attitude_hold: false` 时原路径逐位不变。
- 节点与配置:主 yaml(`config/relative_imm_ukf_params.yaml`)设 `launch.attitude_hold: true`、`launch.thrust_g: 2.5`(高于 2 倍重力留余量)、`launch.exit_speed: 3.0`、`launch.min_duration: 0.0`、`launch.max_duration: 3.0`、`launch.max_tilt_deg: 35.0`。任务脚本 `apply_interceptor_profile` 对**所有**导引后端强制写回 `attitude_hold: false`(冻结验收时序),`--launch-attitude-hold` 可开关,并修复 `--param` 类型推断避免整数字面量把浮点参数改写导致 `rclcpp` 崩溃。`bench_rig_params.yaml` 显式写回旧行为(`attitude_hold: false`、`max_tilt_deg: 25`),`test/bench_mission_runbook.md` 同步更新。
- 测试 `test/controller_launch_hold_test.cpp`(1096 项):0°–60° 俯仰、任意滚转、任意相机俯仰角下均保持三维姿态,2.5 g 恒定推力,航向与倾斜角速度通道闭环收敛,`min_duration` / `exit_speed` / `max_duration` / `launch_stalled`、近 π 兜底、原路径逐位一致;9 个故意变异全部被捕获。`controller_thrust_test.cpp` 修复旧测试死变量并真实断言横向滚转屏蔽,CTest 12/12 全部通过。

**3. 仿真对比**(同一实例逐对交错;两臂均带 `--launcher-release-delay 0.45` 模拟导轨锁扣——桥油门斜坡 1 s 到满,0.45 s 约 2 g;A = 旧助推 + 节点角速度斜坡 0.55/0.20 s,C = 保持版;脱靶取撞前几何 `summarize.contact_geometry`):

| 对比 | 对数 | A:命中 / 撞前脱靶中位 | C:命中 / 撞前脱靶中位 | 备注 |
|---|---|---|---|---|
| 第一次(`holdA`/`holdC`):C 推力跟导引垂直需求(取大) | 4 | 5/5 撞;0.04–0.17 m | 1/4 撞(0.70 m)+ 3 次 0.65–0.71 m 掠过 | C 沿 44° 轴 4.9 g 推逾 1 s,提前 1.3 s/21 m/s/爬升 12.7 m/s 到达,提前中止 |
| 第二次(`holdA2`/`holdC2`):C 固定 `2.0 g`(旧"推力轴+方位"保持) | 6 | 6/6 撞;0.122 m;RTH 6/6 | 6/6 撞;0.203 m(最大 0.459);RTH 6/6 | 脱靶 6/6 对 C 更大(p=0.031);保持期 0.8–0.9°,rate ≤ 0.12 rad/s,jam ≤ 5 ms |
| 第三次(`holdA3`/`holdC3`):最终 3D 保持 + 固定 `2.5 g` + 新托盘摩擦 | 6 | 6/6 撞;0.132 m;RTH 5/6 | 6/6 撞;0.459 m(最大 0.565);RTH 3/6 | C 在 2.5 g 下沿轴达 4.1–4.4 m/s 才翻身,提前约 1 s 到达且末段仍以 ~11 m/s 急爬,产生横向 +0.33 m / 滞后 +0.30 m 偏移(`holdC3_r3` 与 `holdA3_r6` 约 8% 概率因气压计武装前漂移未触 ON_GROUND);另外 `holdA3_r2` 气球提前退出,`holdC3_r4/r6` 撞球后停转约 2.8 s 才开 RESCUE 从 49 m 掉到地面拉起后偏出托盘 1.1–1.4 m 落草地(height=-2.2 m),`holdC3_r5` 自由落体 35 m/s 撞地诱发 AirSim 固有 Euler 角速度发散 |

- 总结:**保持本身干净有效**(保持期姿态漂移 0.7–0.9°,角速度指令 ≤ 0.09 rad/s,陀螺卡滞 5 ms,零下滑);保持期固定 `2.5 g` 留够了高于 2 g 锁扣阈值的安全余量,但比 `2.0 g` 更快沿低倾角前冲,当前按旧能量剖面整定的末段导引会出现约 0.43–0.57 m 脱靶(6/6 仍全部命中;在 12 对带锁仿真飞行中 12/12 命中)。

**4. 评审**:三轮评审完整跑完,第二、三轮揪出并已修复的全部缺陷包括:`attitude_hold=false` 曾漏在 `leso` 条件内、`--param` 先判整数导致浮点参数崩溃、`--launch-attitude-hold` 缺乏反转标志、第二版"推力轴+云台方位"闭环陡相机失稳、`controller_thrust_test.cpp` 死变量未测横向滚转、以及新测例首次未预留计时步。

**5. 没做/要用户定的**:真机导轨 `launch.thrust_g`(在 `2.0–2.5 g` 间取高于锁扣阈值的值)与 `launch.exit_speed` / `launch.min_duration`;真机带锁导轨实飞;若真机长期飞 2.5 g 保持发射,可按新能量剖面微调末段偏航限速/阻尼以进一步收紧脱靶;验收场景默认仍飞旧助推。

#### P7 续 30:无锁扣斜托盘库仑静/动摩擦与 `FastPhysicsEngine` 碰撞修正(2026-12-02)

**问题与需求**:UE+AirSim 虚拟发射架采用无锁扣斜托盘(`airsim_launcher.py`),此前(1) `BetaFlightParams` 未覆盖默认低摩擦(沿用基类 0.50、恢复系数 0.55);(2) `FastPhysicsEngine::getNextKinematicsOnCollision` 的 `ground_lock` 只查机体法向 `|normal_body.z| ~ 1`,在 44° 托盘上把机身误判为平地锁死并瞬移回水平,而关掉或跳过后只凭 30–60 Hz UE 碰撞事件在 800 Hz 物理步间无法抵消沿斜坡重力分量,导致无锁扣载具在起飞前持续沿托盘下滑(16–24 cm)甚至翻滚;(3) `BFLauncher_Saddle` 顶面在 `-0.45 m`,与 `MOUNT_OFFSET = 0.60` 存在 15 cm 悬空落差。

**1. 改进落地**(`cosys_airsim` 三份 `AirLib/include` 副本严格同步并重建 `BlocksEditor` 插件;`betaflight/src/test/sitl/airsim_launcher*`):

- **`BetaFlightParams.hpp`**:`params.friction = 1.6f`(静摩擦锥达 `atan(1.6) ~ 58°`),`params.restitution = 0.1f`。
- **`PhysicsBody.hpp`**:补充 `#include <mutex>`;新增 `SurfaceContact` 状态(法向、锚点、时间戳、脱离后滞后碰撞屏蔽字段),在 `resetImplementation()`、`setKinematicsLocked()` 及 `setGrounded()` 中清零。
- **`FastPhysicsEngine.hpp`**:
  - `ground_lock` 改查世界法向 `-normal_world.z() > 0.94f`(仅 ≤ 20° 近水平地面生效,杜绝 44° 托盘瞬移),仅支持面法向 `normal.z() < -0.32f` 可激活 `SurfaceContact`,并对缓速同向支持面设 `restitution = 0`、零杠杆臂 `r_body` 防三角形角点假力矩。
  - 修复原库伦切向冲量与杠杆臂坐标系错误(`r_body = transformToBodyFrame(r_world, orientation)`、补 `/ body.getMass()` 与正确正负号)。
  - 新增 `applySurfaceContact()`(800 Hz 连续支反力 + 库伦静/动摩擦 + 逆坡越零与微超摩擦起滑前向积分 + 低力矩广面角速度阻尼):在 `a_n <= 0` 且处于摩擦锥内时保持静止,超过静摩擦锥时按 `a - mu*|a_n|*v_dir` 滑动;`a_n > 0`、`v_n > 0.1`、`dp_n > 0.05 m` 或滑出 `dp_tang > 0.25 m` 时 cleanly 释放。
  - 在 `updatePhysics()` 中理顺状态机顺序:先识别并在 0.25 s 内丢弃滞后的 UE 渲染碰撞(`stale_released_hit`);对连续同面支撑滑移(`same_support_slide`,法向速度门限统一为 `-0.2f`)做纯法向穿透推回而不回拉切向位置或乘 `0.9x` 阻尼,水平近零倾角彻底停稳后直接无回拉锁入 `ground_lock`;对其余新碰撞先于 `applySurfaceContact()` 执行 `getNextKinematicsOnCollision()`(并对静止侧面护栏/墙接触用支撑约束速度预判防误钳);非支撑面不覆盖更平缓主支撑。
- **`airsim_launcher.py`**:`SADDLE_OFFSET = .335, SADDLE_HEIGHT = .55`,底面严格贴合托盘顶面(`-0.06 m`),顶面在 `-0.61 m`(贴近 M4T 在 `MOUNT_OFFSET = 0.60` 时约 `-0.615 m` 的碰撞底面下约 5 mm,消除 15 cm 悬空)。

**2. 评审与测试闭环**:经过四轮对抗评审(含独立 C++ 探针重现 UE 20 ms 碰撞滞后回拉、弯曲网格穿隧、静止侧栏误阻尼、平地滑停死循环、脱离后滞后碰撞拉回、上坡反转 Verlet 踢脚等 7 类实证缺陷并逐项修复):
- `AirLibUnitTests --betaflight-params / --friction / --attitude-gyro` 全部通过(`FastPhysicsFrictionTest.hpp` 扩展至 12 组用例 1..12k,在 `g++ -std=gnu++17 -Wall -Wextra -Werror` 下零警告并杀死全部对应变异);`airsim_launcher_unittest.py` 14/14 通过(含 `build`、`aim_at`、`stow` 托垫贴合断言)。
- 最终重建插件后标准无锁扣验收(`fric_acc4_r1..3`, `fric_acc5_r1..2`,共 5/5):全部 **INTERCEPT + 撞击 + RTH 归位**(`miss = 0.042..0.206 m`),托盘发射下滑从摩擦前 16–24 cm 减半至 **7.1–11.2 cm**,真值最大跳变降至 149–174 °/s(彻底消除 1500+ °/s 假平地锁扣);配合 `--launcher-release-delay 0.45 --launch-attitude-hold` 复测(`fric_hold3_r1`, `fric_hold5_r1`)均命中并完成 RTH(发射滑动仅 0.1 cm,姿态保持 0.9°)。所有仓库改动均**未提交**,UE 与 SITL 已关闭。


#### P7 续 31:地面发射助推改为“只保证脱扣”——轴向加速度判据,脱扣即交给导引(2026-12-03)

**用户的需求**:“请彻底修改助推机制,其作用仅仅是保证起飞。因为飞行器在发射架上通过一个卡扣固定,需要一定的推力才能发射。一旦飞行器脱离卡扣(可通过轴向加速度评估),助推机制就立即结束,不要影响拦截控制。”(此前同日:开启 `--launch-attitude-hold` 效果较差,要求分析原因并改进。)

**1. 保持发射为什么脱靶(根因;两个独立复核视角 + 两个反方代理,再用记录数据逐项核对)**

- 用户场景:orbit r=10 m @ 3 m/s、`--guidance-speed 60`、`--launcher-release-delay 0.5 --launch-attitude-hold`(yaml:`thrust_g 4.0`、`exit_speed 5.0`)。HEAD 构建 3 架次 0/3,最近距 1.34–1.41 m,t+6.3 s;同场景不加保持 3/3,0.63–0.72 m,t+7.9 s。
- 撞前几何 100% 横向:插值最近距 1.21 m = 横向 1.21 / 纵向 0.08 / 高度 0.02;过靶时横向速度 4.5–6.3 m/s。
- **机理是一条链**:卡扣 t+0.54 s 才开;旧规则要助推到沿发射轴 5 m/s 才结束(t+0.79–0.86),即**脱扣后还沿 47° 发射轴(仰角 10°+视线仰角)再推了 0.25 s**。此时电机本来就在爬升(实测推力 t+0.55 s 的 11 m/s² → t+1.0 s 的 37 m/s²),这 0.25 s 多给约 **+5 m/s 水平速度**:交战从 7.4 s 缩到 5.1 s。目标横向 3 m/s,观测器隔离期(2.5 s)结束时横向偏差 4.6 m;随后垂直通道为了泄掉 20 m/s 爬升上限带来的过量爬升,把指令推力降到 0.7 g,**实际推力在 t+2.5–3.4 s 近零(弹道段)**——横向通道恰恰在这 1 s 没有权限(横向加速度 = 实际推力 × sin(倾角));推力回来时推力轴已预倾到 38°,一下多出横向速度,再叠加姿态参考 0.15 s EMA + 2 rad/s 限速带来的约 0.4 s 滞后 → 横向过冲 1.0–1.4 m。
- **此前报告里的错误(已更正)**:第一版分析归因于垂直级联;所谓“stale vision 收敛”其实是方位通道的 `att_eta`;路径只比视线低 ≤10.5°,不是 10–19°。针对隔离期之后调参的 12 个探索臂全部脱靶(1.24–1.63 m)——量是在隔离期内积累的,事后调参无用。
- 中间一步:先在旧助推上只做“隔离期横向修正”(见 §3):脱靶 1.31 → 约 1.0 m,12 架次中 1——它动的只是隔离期之后的收敛,不是关键。真正解决的是把助推结束提前到脱扣(本次改法)。

**2. 实现**(`drone_interceptor`,未提交;验收路径逐位不变)

- **判据的物理**:卡扣锁住时载具不动,加速度计沿机体 up 轴的比力恒为 g·cos(倾角),与推力无关(余下的由卡扣承担);脱扣后整份推力用来加速载具,同一读数抬高出的量就是沿轴加速度。记录数据验证(railH0_r1):锁住 0.45 s 内 az = 7.16–7.20(= g·cos 42.8° = 7.19),|f| = 9.81;脱扣后 az = 8.87 → 14.4 → 18.1 → … m/s²。
- **控制器**(`advanced_hybrid_controller.h`):`compute_control(..., v_own_world, f_axis_up)`;`a_axis = f_axis_up − g·R_b2n(2,2)`;`a_axis > launch_release_accel_` 持续 `launch_release_debounce_` 即判定脱扣(`launch_released()`),助推在该拍结束;`exit_speed` / `min_duration` 降级为“没有加速度计读数时的后备”;超时 → `launch_stalled()`(加速度计已在门限之上、只是防抖未满,不算卡死)。另记录卡扣期间 `a_axis` 的最小/最大(`launch_axis_accel_lo/hi()`,只统计未触发判据的拍)。
- **节点**:`launch.release_accel`(2.0 m/s²)、`launch.release_debounce`(0.02 s,< `max_duration`);IMU 回调保存 `latest_f_axis_ = linear_acceleration.z − imu_bias_(2)`(FLU,机体 up 轴),控制拍读取传入;一次性日志:`Ground launch detected … until the latch releases …` / `Launch boost ended at t+… by the latch release …` / `… by the fallback speed exit` / `… at the timeout` / `Launch boost timed out …`。后两类带“卡扣期间 a_axis 范围”,供真机定门限。
- **测试**:`test/controller_launch_release_test.cpp`(91 项,−O0…−O3;27 个变异全部杀死);`controller_rail_exit_test` 第一部分 = 默认路径、无加速度计读数的保持助推、观测器栈对 HEAD(0a37aaa)录制金表的逐位一致(4000 + 4000 + 5400 个值的 FNV-1a);`controller_launch_hold_test` 不变(它不传加速度计读数,钉的是后备退出)。包内 ctest 14/14。

**3. 仿真验证**(AirSim,用户窗口内的同一 UE 实例,交错;orbit r=10 m @ 3 m/s,`--guidance-speed 60`)

| 对比 | 架次 | 结果 |
|---|---|---|
| **助推=脱扣即结束**(默认)| l0_d 3 + m0_railon 4 + f0_hold + f2_hold 4 | ****16/16** 命中**;撞前脱靶 0.02–0.31 m(中位 0.12);t+6.7–6.9 s;RTH 11/16 归位(见 §5) |
| 同上,横向修正关闭(3 个参数回到原值)| m1_railoff 4 | 4/4 命中;撞前脱靶 0.26/0.37/0.28/0.46 m(中位 0.33) |
| 同上,`physics.v_climb=12` | l1_vc12 3 | 3/3;0.18–0.35 m |
| 同上,`physics.v_climb=10` | l2_vc10 3 | 0/3;2.0–2.26 m,过靶低 1.4–1.6 m |
| 验收场景(无保持,默认)| a0_accept 4 + f1_accept + f1_accept 5 | ****9/9** 命中**;撞前脱靶 0.06–0.14 m;t+7.9 s 不变 |
| 改动前:旧保持助推 + 横向修正 | q1_full / q3_qonly / q2_close04 / q0_off 各 3 | 1/12;最近距 0.88–1.50 m |
| 改动前:旧保持助推(HEAD)| railH0 3 | 0/3;1.34–1.41 m |

- **判据时序**(逐架次,全速率记录):卡扣期间 `a_axis` 在 ±0.04 m/s² 内;卡扣打开后 **17–22 ms** 助推结束(20 ms 防抖按控制拍量化),载具沿发射轴 0.2–0.5 m/s、位移 1.4–2.6 cm(旧规则:5 m/s、t+0.78–0.86);下一拍指令推力就是导引的 47.5 m/s²。节点日志示例:`Launch boost ended at t+0.569 s by the latch release: body-axis acceleration 8.20 m/s^2 … (threshold 2.00 for 20 ms; -0.01 .. 1.62 while the latch held); craft at 0.17 m/s along the launch axis`。
- **轨迹变化**:交战 5.1 s → 6.8 s(先爬升再水平加速,与无保持发射同形,水平闭合 9.5 → 14.7 m/s);横向偏差在 t+2.4 s 停在 4.3 m 后单调收敛,不再过冲。
- **脱扣后的间隙**:推力轴偏开发射姿态 20 cm 处 ≤1.5°、40 cm 处 ≤4.5°、0.57 m 处 9°、0.88 m 处 19°。
- **横向修正(保留,默认开)**:`controller.rail_quarantine_pn`(隔离期内传统横向律用观测器的导航常数 + 载具自身闭合速度)与 `leso.rail_att_floor_az` / `rail_atten_floor_az`(方位通道权限不从 15% 起步、近距衰减下限 0.7)。新助推下开关都 100% 命中,但撞前脱靶中位 0.12 m 对 0.33 m(开 7 架次对关 4 架次;曼-惠特尼 U=26/28)。它是针对旧助推 5.1 s 交战打的补丁(当时只把 1.3 m 脱靶降到 1.0 m),一度按“前提已不存在”撤掉,看到完整对比后恢复。三个参数即可关闭。
- **最终二进制(评审修正之后)**:卡扣发射 f0_hold + f2_hold **9/9 命中**,撞前脱靶 0.06–0.23 m(中位 0.11);验收场景 f1_accept 5/5(0.11–0.21 m)。横向修正开/关的撞前脱靶:16 架次对 4 架次,曼-惠特尼 U=2/64(单侧 p=0.0008)。
- **撞后阶段的一个既有现象(与本次改动无关,两臂都有)**:每次撞球,机体被碰撞响应甩到 40–60 rad/s 并完全倒扣(body up 轴 z 分量到 −1.00),随后 0.8–3.1 s 导引指令饱和;载具在下坠 20–45 m 后才由一键返航接管。接管时高度 ≤5 m 的架次返航在低空进行,落在发射架旁的地面上(离 home 0.7–1.0 m,高度 −2.0…−2.2 m)→ 脚本报 `RTH FAIL: disarmed before home landing`。今天:卡扣发射 16 架次中 5 次(其中最终批 f0_hold 一批就占 4 次,紧接着同二进制的 f2_hold 4/4 归位,属于随机聚集),验收场景 9 架次中 2 次,更早的无保持/无助推 9 架次中 1 次。可改的方向:撞后到返航接管之间给一条“水平+悬停推力”的指令,而不是让饱和的角速度指令继续发;以及仿真里气球碰撞响应本身。
- 分析脚本(临时,`/tmp/rail_scratch/`):`latch_check.py`(助推结束 vs 卡扣打开)、`clearance.py`(脱扣后间隙)、`lat_dump.py` / `lat_accel.py` / `lat_budget.py`(横向与推力预算)、`imu_budget.py`(指令推力 vs 加速度计比力)。

**4. 评审**:三个只读评审代理(控制器逻辑 / 节点管线 / 测试+参数文件+物理),0 个重要缺陷;次要与提示级 6 项全部已修:超时与防抖窗口重叠时把“已脱扣”误报成卡死;任务被 dismissed 后日志标志不复位、下一次任务首拍误报;`release_debounce=0` 且首拍即结束时日志丢失;`release_accel=0` 时日志措辞与数值自相矛盾;测试里两处断言没钉住它声称的行为(继续时钟下的重新武装、`begin_ground_launch` 单独清除判定)、一处恒真断言;yaml 对柔性卡扣谐振与门限上界说明不足。实现过程中自己发现并修掉的两处:节点日志块少一个花括号(日志嵌进了超时分支,控制不受影响)、变异脚本的副本目录不完整。

**5. 留给真机 / 未做的事**

- **`release_accel` 的两侧**:下侧是“卡扣锁住、推力 = `thrust_g`”时加速度计的读数范围(振动、柔性卡扣让载具沿轴晃动、加速度计零偏/标度);上侧是脱扣后的稳态加速度 `(thrust_g − cos(发射倾角))·g`(4 g、43° → 32 m/s²;`thrust_g` 0.85 的近竖直卡扣只有 1.1 m/s²,判据永远不触发,只能走速度后备)。建议在台架上按住卡扣跑一次让助推超时,节点告警会打印锁住期间的范围。
- **柔性卡扣**:防抖只能挡住“持续时间短于它自己”的扰动。有弹性的卡扣(约 10–15 Hz 谐振,推力下位移几毫米)会让读数在锁住时就超过 2 m/s² 且持续超过 20 ms → 助推在卡扣上提前结束(导引的姿态指令顶在锁住的载具上)。对策:加长 `release_debounce`(代价是晚那么久交给导引)或提高 `release_accel`,以台架实测为准。
- **发射架间隙**:脱扣后立刻开始转姿态(见 §3 的间隙数字);若发射架有长导轨/护罩,需核对 20–40 cm 内的余量。
- 未飞过的角落:近头顶几何(发射仰角 63–90°)、更快或机动更强的目标、`thrust_g` 的其它取值、`release_accel` / `release_debounce` 的其它取值(仿真卡扣是刚性定时器,`--launcher-release-delay 0.5`,打开时电机还在爬升,实际推力约 1 g)。
- 返航失败不是着陆漂移,而是上面说的撞后翻滚把高度耗尽(起初按“既有偶发着陆漂移”记下,查到机理后更正)。

#### P7 续 32:地面发射助推只保留“保持发射姿态”一种(2026-12-04)

**用户的需求**:“当前测试证明有保持助推的正确性。请将Ground-launch boost一律使用有保持助推,去除无保持部分,精简参数和不使用的代码”。

**1. 改动**(`drone_interceptor` 未提交,HEAD 948629b 是重构前;`betaflight` 任务脚本的改动也未提交)

- **控制器** `advanced_hybrid_controller.h`:只剩一种助推——保持发射姿态,直到加速度计显示载具已自由。删除:无保持分支(`a_z` 下限、竖直倾角上限、滚转中和)及其成员 `launch_attitude_hold_ / launch_accel_ / launch_max_tilt_rad_ / launch_min_duration_`、`cancel_launch()`(没有生产调用者)。接口收敛为 `set_launch_boost(thrust_g, exit_speed, max_duration)` + `set_launch_release(accel, debounce)`;退出 = 脱扣 | 后备速度(爬升率或沿发射轴速度 ≥ `exit_speed`)| 超时。
- **地面发射专属横向设置改成动态门控**:`controller.ground_launch_pn`(原 `rail_quarantine_pn`)、`leso.ground_launch_att_floor_az` / `leso.ground_launch_atten_floor_az`(原 `rail_*`;结构体默认值改成 yaml 的 1.0 / 0.7,一致性测试里的 `RAIL_SELECTED` 例外随之取消)。只在“本次任务从地面发射”时生效:控制器里 `ground_launch_` 由 `begin_ground_launch()` 锁存;观测器栈 `LesoStack::reset(t, ground_launch)` 的第二个参数——节点在 `mission_launch_callback` 里**先**取落地判定、再 reset(评审的建议:门控做成 reset 的参数,不存在“先置标志、后被 reset 清掉”的顺序隐患)。12-03 的做法是按 yaml 的 `attitude_hold` 静态拷贝,空中起飞的悬停交接任务也会用到这两个下限,从未验证过;现在回到 12-03 之前的调度。
- **节点**:`launch.*` 六个参数(`enable / thrust_g / release_accel / release_debounce / exit_speed / max_duration`),声明默认值改成 yaml 的值(4.0 / 2.0 / 0.02 / 5.0 / 2.0)。删除 `control.launch_rate_delay_s / launch_rate_ramp_s`:所有剖面都是 0,11-26 的试验里它让托盘下滑翻倍,有了保持之后它会削掉保持自身用来纠正扰动的角速度。
- **任务脚本**(`betaflight` `airsim_intercept_mission.py` / `.yaml`,定点编辑,没有碰用户未提交的场景改动):删 `--launch-attitude-hold`、`launch.attitude_hold` 注入、报告字段和 yaml 键;注释、帮助、日志措辞改为“发射架在第一条控制指令时释放”(节点日志前缀 `Ground launch detected` 保留,工具靠它 grep)。
- **测试**:`controller_launch_hold_test` 重写(347 项:任意倾角不转、推力沿机体轴、保持期间姿态参考冻结在发射姿态、横向 PN 需求不引起滚转、后备速度沿发射轴而非当前机体轴、超时与卡死标志、重新武装与门控锁存、非有限姿态不捕获、参数校验);`controller_launch_release_test` 87 项(去掉 `min_duration` 和无保持部分,退出时序的断言不再恒真);`controller_thrust_test` 删掉无保持助推一节(保留“没有地面发射就不助推”);`controller_rail_exit_test`(文件名保留)第一部分改为三张金表——`kAirborne`(新:不武装助推的同一交战)、`kHeldBoost`、`kLesoStack`,都取自重构前的源码 948629b,重构后逐位一致(5404 项);第二部分覆盖地面发射专属的横向律和两个下限(沿视线投影、`v_des` 上限、与 `atten_floor` 取大、钳位、`setParams` 不动任务标志)。`leso_params_consistency_test` 6 项(新增门控管线、`launch.*` 默认值 = yaml)。四个控制器/栈测试合计 39 个变异全部杀死;评审另跑了 68 个变异,当时存活的几处正是上面补的断言。包内 ctest 14/14。
- **其它**:Python 原型里从未被调用的旧助推镜像删除;`tools/airsim_diag`(gitignore)的 `replay_ctrl` 改用新接口,助推窗口镜像改成保持式,并把记录里的自身速度和由 a_world 还原的机体轴向比力喂给控制器(判据才能按 recorded 的时序回放),传统横向律补上地面发射形态;`replay_leso` 加 `ground=1`;`AGENTS.md`、`CLAUDE.md`、台架 runbook 同步(台架跑助推用 `extra_params:="launch.enable=true"`)。

**2. 设计取舍**(动手前三个只读评审:设计 / 发射机构 / 死代码与测试)

- 保留 `exit_speed` 后备:判据不触发(没有读数、`release_accel` 为 0、门限高于载具的加速度)时约 0.2 s 内交给导引,否则会开环飞满 `max_duration`。两条速度判据都保留(竖直发射爬升率先到,倾斜发射沿轴速度先到;金表也依赖它)。
- `rail_*` 参数与标识符改名 `ground_launch_*`;两个测试文件名保留(金表的出处)。
- 未改:仿真卡扣替身在保持期间仍随目标转动(`--launcher-release-delay` 下快速几何里解锁时姿态可差约 9°,场景侧问题)。

**3. 仿真验证**(同一 UE 实例交错;气球 80 m / −50 m 是用户未提交的场景改动;判据先写再飞:每架次有 `Ground launch detected`、助推以 `by the latch release` 结束、`launch_health.py` 卡滞 ≤ 48 ms / 跳变 < 500 °/s / +1…+6 s 姿态误差 < 5°、命中 + 撞前脱靶)

| 臂 | a_z_limit | 架次 | 结果 |
|---|---|---|---|
| 验收场景(r=8 @ 2.5,g20,无锁托盘) | 25(已提交值) | 4 + 1(最终二进制) | **5/5 命中**;撞前脱靶 0.13 / 0.19 / 0.30 / 0.13 / 0.27;RTH 全部归位 |
| 验收场景 | 40(工作树里的值) | 4 + 1 | 5/5 命中,但撞前脱靶 0.36 / 0.36 / 0.36 / 0.47 / 0.59,全部偏高 |
| 卡扣(r=10 @ 3,g60,0.5 s) | 25 | 4 + 1 | **4/4 命中**;0.83 / 0.27 / 0.31 / 0.52;另有 1 架次桥报 IN_AIR、没进助推(作废;它也命中了,脱靶 0.14) |
| 卡扣 | 40 | 4 + 1 | 3/5;0.42 / 0.42 / 0.32 / 0.97 / 1.07,两次脱靶后翻滚触发安全包络 |
| 快速无锁(r=10 @ 3,g60) | 40 | 3(另 1 架次起飞前武装检查超时,未起飞) | 2/3;0.06 / 0.63 / 0.90 |
| 用户当前场景(r=20 @ 5,g40) | 40 | 4 | 2/4;0.54 / 0.45 / 0.40 / 0.21 |
| 悬停交接(`--no-launcher`) | 40 | 2 | 0 次 `Ground launch detected`、0 次助推(正确);观测器方位权限从 0.15 起步(门控没有误开);1 中(脱靶 0.74),1 次 0.67 后翻滚 |

- **发射段**(27 个起飞的地面发射架次,含最终二进制的 4 个确认架次):26 次判定为地面发射,这 26 次的助推全部 `by the latch release`——无锁托盘上在离地时结束(t+0.26–0.28 s),卡扣替身 0.56–0.61 s;卡滞 ≤ 11 ms,真值跳变 ≤ 109 °/s(就是导引离地后的翻身),飞控姿态误差 ≤ 2.5°。托盘坐标系里:离地前沿坡向下滑 8–13 cm(推力沿托盘法向,压不住坡向分量),离托盘 ≤ 6 cm 时姿态偏差 ≤ 0.5°,没有托盘撞击或卡滞。
- **`a_z_limit` 40 的影响**(用户 12-04 09:35 的未提交改动,当时在调更大的轨道;真值数据,`below` = 目标高度 − 载具高度):爬升率环(K_az 4,前 2.5 s 目标爬升率 = 上限 20 m/s)的指令被钳在 `a_z_limit`,25 时载具到 t+2 s 只爬到 15.6–18.6 m/s(峰值 16.5–19.1),40 时爬到 22.2–23.7 m/s——冲过了 20 m/s 的上限。多余的爬升动量只能靠重力卸掉(油门下限 2 m/s²,约 0.8 g),所以 25 时载具全程在目标高度下方(t+4 s 还低 13–17 m),末段以 8–14 m/s 从下方爬上来、正好在撞球时穿过目标高度;40 时载具在中段越过目标高度 2–3 m(快速/大半径场景 4–8 m),再从上方压回来,到靶时仍高出 0.4–1.1 m、垂直速度 ≈ 0(真值判据 HIT_DISTANCE 1.0 m,所以高出 1.0–1.1 m 的架次判脱靶)。横向不受影响(|cross| ≤ 0.5 m)。同一个二进制只差这一个参数,与本次重构无关。更正:初稿写成“偏低”,符号读反了。
- 撞后翻滚(撞球 → 40–60 rad/s → 倒扣 → 安全包络 FAIL 或返航失败)仍是既有现象。

**4. 评审**:动手前三个评审决定了上面的取舍;动手后三个评审加交叉验证:0 个重要缺陷。次要与提示级已全部处理:台架 runbook 里 `launch.enable:=true` 不是 launch 参数(改成 `extra_params:="launch.enable=true"`)、AGENTS.md 的占位符与落地判定门限、金表测试里下限钳位 / 沿视线投影 / `v_des` 上限 / 与 `atten_floor` 取大 / `setParams` 不清标志 / 姿态捕获的非有限保护此前没有测试(补上后变异全部杀死)、`compare()` 的提示文字、`replay_ctrl` 传统横向律缺地面发射形态。评审的等价性探针:重构前后的控制器在 16 个场景、129,164 个数值上 0 差异。

**5. 留给用户**

- 工作树里未提交的 `physics.a_z_limit: 40` 会让保持发射的架次普遍偏高、脱靶更大(见上)。评估发射/导引改动时把 25 和 40 分开统计,或考虑回到 25 / 重新调垂直环。
- 落地判定偶发失败:桥在载具武装后停着不动时因气压计漂移报 IN_AIR,那一架次就没有助推、没有保持(用户 12-04 早上 13 个起飞架次里 5 个,当天这 27 个里 1 个)。节点和脚本都没法强制判定——可选的做法是节点加 `launch.force`(带发射架的场景由脚本置 true),或在桥侧修 IN_AIR 的判定;需要用户定。
- `betaflight` 任务脚本的单测 `airsim_intercept_mission_unittest` 在 HEAD 171d24c46 上有 5 个失败(2 个早于气球提速的提交,3 个来自它的半径/几何校验改动),本次没有动。
- 真机:`release_accel` 的两侧(锁住时的读数范围、脱扣后的稳态加速度 `(thrust_g − cos 倾角)·g`)、柔性卡扣的防抖、发射架间隙(脱扣后 20 cm 内推力轴偏 ≤ 1.5°、40 cm 内 ≤ 4.5°);速度后备依赖没有静止归零的 strapdown 速度,强振动下可能提前触发——每次真机发射都应以 `by the latch release` 结束,出现 `by the fallback speed exit` 就是这个签名。

### P7 续 6(2026-12-07):用户五场景批处理之后——返航判据、验收偏低、悬停交接横向脱靶

**0. 起点**:用户 09:29 跑 `airsim_scenario_batch.py --repeats 3`(15 架):验收 1/3(另两架偏低 +1.30 / +1.08 m);卡扣、快速无锁、用户场景各有一两架 `RTH FAIL: disarmed before home landing … height=-2.0..-2.2`;悬停交接 1/3(横向 +0.94 / +0.85 / +0.95 m)。用户的要求:返航落点距 Home 2 m 内算成功;验收偏低和悬停交接横向偏差要分析并改进;若确认是 `release_accel` / `release_debounce` 造成的,改成合适的值。

**1. 变更(均未提交)**

- **返航判据**(betaflight 任务脚本):完成条件改为“FC 解锁时载具静止(地速 < 0.3 m/s)在 Home 水平 2 m 内、高度 −3.5…+1 m(Home 是发射架上的安装点)”,解锁后再看 6 个样本确认没有坠落;不再要求碰撞事件(有一次真值没登记触地)。
- **`launch.release_accel` 5.0 → 2.0、`release_debounce` 0.1 → 0.02**(撤回用户 12-04 17:38 的未提交改动,恢复成提交里的值,节点声明默认值与 yaml 重新一致)。`controller.arrival_axial_margin` **保持 0**:试过设成 1.15,整批复测前 3 架就看出它让 60 m/s 场景晚约 1 s 到靶,中断后改回;注释里记成“助推再变长时的后备”。
- **`controller.standing_start`(新,默认 false)**:空中触发且不是地面发射时,按“从静止起步”处理——`LesoStack::reset(t, true)` 的两个方位下限 + 控制器的隔离期律 `controller.ground_launch_pn`,**不助推**(`begin_standing_start()` 只锁存 `ground_launch_`,不置 `launch_pending_`/`launch_active_`)。地面发射优先,需要 leso 后端(否则节点不认,也不打日志)。日志 `Standing start (triggered in the air, controller.standing_start): from-rest lateral laws, no launch boost`,批处理按这一行判定交接是否走了新律。
- **任务脚本**:脚本化的 `--no-launcher` + leso 后端自动声明 standing start;`--handover-phase DEG`(悬停等到气球到该轨道角才触发;0 = 轨道入点,配置里 `balloon_y = 0` 时即离起飞点最远、气球全速横穿视线的点);`phases.hover_handover` 记交接前、交接时、MISSION 确认时刻的相位与方位误差(触发本身约 0.65 s,相位差约 8–15°)。`--face-target`(默认关):悬停中用偏航杆把气球对到机头 ±3°。
- **批处理脚本**:悬停场景固定 `--handover-phase 0`;交接的发射段判定要求 `Standing start`(缺了记“交接没有按静止起步导引”);摘要写出 MISSION 时刻的轨道相位和“气球偏离机头”;两个会让脚本扫描并停止进程的单测改成只看测试自己临时目录里的进程,有任务在跑就跳过(12-07 它们误杀了一架正在飞的真实架次)。

**2. 验证(同一台仿真器,交错)**

验收(2×2,各 3–4 架):

| 臂 | release | arrival_axial_margin | 命中 | 撞前脱靶中位 | 上下中位 |
|---|---|---|---|---|---|
| a0 | 5.0 / 0.1 | 0 | 3/4 | 0.56 m | +0.33(偏低) |
| a1 | 5.0 / 0.1 | 1.15 | 4/4 | 0.12 m | −0.07 |
| c0 | 2.0 / 0.02 | 0 | 3/3 | 0.09 m | −0.03 |
| c1 | 2.0 / 0.02 | 1.15 | 3/3 | 0.26 m | −0.16 |

根因:5.0 / 0.1 让脱扣判定晚 0.15 s(桥的油门 1 s 斜坡下,机体轴加速度 0.25 s 过 2.0、0.32 s 过 5.0,再加防抖),助推 0.27 → 0.42 s,离架水平速度 +1.7 m/s;爬升剖面不变,于是提前 0.5 s 飞到目标下方,终段俯仰通道被 `a_lat_max` 钳住、AirSim 实际垂直加速度只有指令的约 0.6 倍,拉不回来。独立分析代理另提了 `leso.a_el_max`(单独抬高俯仰通道钳位),未做。

悬停交接(气球相位 −7…−9°,等价于用户那批的最坏情况):

| 臂 | 对准 | 横向律 | 命中 | 撞前脱靶 | 横向 |
|---|---|---|---|---|---|
| 用户 09:29 | 否 | 旧空中律 | 1/3 | 0.95 / 0.93 / 1.47 | +0.94 / +0.85 / +0.95 |
| hP0 | 否 | 旧空中律 | 2/3 | 0.79 / 0.98 / 1.00 | +0.76 / +0.94 / +0.84 |
| hP1 | 否 | 静止起步 | 3/3 | 0.42 / 0.26 / 0.34 | +0.04 / +0.25 / +0.24 |
| hK0 | 是 | 旧空中律 | 1/2 | 0.66 / 0.96 | +0.65 / +0.85 |
| hK1 | 是 | 静止起步 | 1/3(2 架丢失) | 0.17 | +0.08 |

横向偏差的根因有两层:交接相位(起飞后 6–12 s 才“悬停就绪”,气球每秒走 14°,之前我的对照恰好落在容易的相位)和空中起步没用到地面发射那套横向律(隔离期只有 1–1.5 m/s²,之后权限从 15% 慢慢爬)。对准目标能把气球对到机头 ±1° 以内,但跟踪器照样在触发后 3 s 内丢 16×20 px 的气球,所以默认关。

最终整批复测(13:25,`--repeats 3`):**15/15 命中**。验收 3/3(脱靶 0.08–0.14 m,助推 0.26–0.27 s)、卡扣 3/3(0.17–0.40)、快速无锁 3/3(0.05–0.17)、用户场景 3/3(0.27–0.36)、悬停交接 3/3(0.23–0.37,横向 +0.22 / +0.22 / −0.28,`静止起步交接 3`,返航 3/3)。返航:验收、卡扣、快速无锁、悬停交接 4/4 场景全部返回;用户场景 1/3——两架是撞后异常(见下)。

**3. 评审**:两轮 workflow(控制器逻辑 / 节点管线 / 测试与脚本,每条发现一个对抗核查),确认并已处理:静止起步的判定要带 leso 后端;交互模式不声明静止起步;`--handover-phase` 起飞前就校验;相位记录取 MISSION 确认时刻;对准循环的符号自检在“气球只是扫过机头”后不能永久失效;偏航符号、±3° 相位窗、非有限角度、确认次序都有单测;单测隔离。批处理单测 32 个全过,任务脚本单测 149 个(其中 5 个是用户未提交场景改动和 HEAD 上原有的失败,与本次无关);`controller_rail_exit_test` 5844 项检查通过(空中路径与金表逐位一致),`leso_params_consistency_test` 7/7。

**4. 遗留**

- **跟踪器在悬停交接里不可靠**:触发后头 3 s 会重初始化到别的物体上,或者框逐帧游走 5–11°,导引照单全收后猛滚。节点侧试了两种框门控(速度界、逐帧一致性),前者没用、后者离线回放会误杀验收场景发射瞬态的真框,都已撤掉。分析工具在 `tools/airsim_diag/hover/`。
- `--face-target` 是可选项,最终形态没有再飞过。
- 发射段偶发没有地面发射判定(桥在载具静止时因气压计漂移报 IN_AIR):本批 0/12,用户那批 1/12,既有问题。

### P7 续 7(2026-12-07):撞球后“状态异常、无法返航”——仿真器把气球当成一堵墙

**0. 现象(用户报告)**:整批复测里 `user_r1` / `user_r3` 撞球后翻滚下坠,触地后仿真器状态发散(下一帧 367 m/s,随后 1e8 m),返航永不收敛。查真值发现不止这两架:修复前每一次命中都在掉速、翻滚。

**1. 根因(33 架次真值;`tools/airsim_diag/poststrike/striketable.py`,修复前的表存在同目录)**

| | 修复前(13:25 批,15 架) | 修复后(16:06 批,15 架) |
|---|---|---|
| 撞前 0.2 s → 撞后 0.1 s 的速度 | 掉 5–15 m/s(17–23 → 7–12 m/s) | −0.2…+1.3 m/s |
| 0.5 s 内姿态角速度峰值 | 1500–7300 °/s | 35–216 °/s |
| MISSION 结束时高度(撞时约 53 m) | 8–56 m(下坠 8–46 m) | 50–95 m |
| 之后 | 6/35 次在 20 s 内到地面,2 次把仿真器撞发散 | 无一架到地面 |

`FastPhysicsEngine::getNextKinematicsOnCollision` 对任何接触都按刚体冲量响应,把被撞物当成静止的无限大质量:偏心接触的杠杆臂项 `I⁻¹(r×n)J` 给出巨大的角速度。气球(`TargetDrone`)因此成了一堵墙。没碰到气球的架次(擦过)只有 100–200 °/s。这是仿真保真度问题,与导引、返航无关:用户早上那批的“RTH FAIL”也是载具摔在发射架旁地面上。

**2. 修复(cosys_airsim,未提交;插件已重编,UE 已重启)**
- `AirLib/include/physics/FastPhysicsEngine.hpp`:`object_name == "TargetDrone"` 的接触在首次出现时被“消费”(盖时间戳、松开 `SurfaceContact`),并且不进入碰撞响应分支。气球自己的引擎照旧响应接触(被撞离轨道后飞回)。
- `Unreal/Plugins/AirSim/Source/SimMode/SimModeBase.cpp`(`createVehicleApi`):每个载具 pawn 的根组件 `IgnoreActorWhenMoving(TargetDrone, true)`。这版 UE(5.8)没有 `AActor::MoveIgnoreActors`;不忽略的话引擎不响应时 UE 的扫掠会把 pawn 卡在气球表面。
- 单测 `AirLibUnitTests/FastPhysicsFrictionTest.hpp` 6 / 6b / 6c(气球接触 = 无冲量、无自旋、无位移;其它物体仍是精确的刚体冲量;停在表面上时的松开与盖章)。关掉规则或删掉松开都会被杀死。
- 命中判定不依赖碰撞事件(真值最近距离;气球脚本的距离 ≤ 3 m 后备)。

**3. 验证**:`--repeats 3` 整批(16:06)**15/15 命中、15/15 返航、无完成情况异常**。验收 3/3(撞前脱靶中位 0.16 m、最大 0.60 m)、卡扣 3/3(0.24 / 0.24)、快速无锁 3/3(0.22 / 0.24)、用户场景 3/3(0.25 / 0.30)、悬停交接 3/3(0.20 / 0.32)。四场景通过;用户场景未通过只因为 `user_r3` 没有地面发射判定(见遗留)。另加 2 架用户场景单飞(同步 yaml 之后 1 架):命中、RTH 从 64–67 m 高度接管并返回。

**4. 评审**:三视角 + 逐条对抗核查。确认并已修:发散阈值的单测没从下方钉住;降级返航循环没有发散检查、清理还会等 90 s;注释把“摔到地面”说重了。驳回:引擎里“松开表面接触没写 released_* 标记”(无行为后果,注释按建议改了)。两条核查因账户限额没跑完(单测对盖时间戳的覆盖——已补 6c;气球撞离轨道依赖会被轮询清掉的碰撞记录——既有竞态,量过不影响命中)。

**5. 配套(betaflight,未提交)**:批处理的“仿真物理发散”只从本架次起点判定(记录器在任务脚本复位仿真器之前就开始记,上一架发散后的残值曾把两架悬停交接误判);撞前脱靶在没有掉速时取外推的最近点;任务脚本两个返航监督循环见 |v| > 100 m/s 即以“simulator physics diverged”结束,清理时对这种状态直接解锁。

**6. 遗留**
- ~~**旋转积分器给翻滚注入能量**(触地发散的深层原因)~~:同日晚已修,见 P7 续 8。
- **发射段偶发没有地面发射判定**(桥的落地判定在载具静止时因气压高度漂移报 IN_AIR,节点于是不助推、不保持):今日 66 架里 3 架(用户早上 fast_r2、16:06 批 user_r3、19:46 批 latch_r2)。既有问题;节点加 `launch.force`,或桥侧修判定,需要用户定。
- 命中后载具继续上冲 15–40 m(brake-to-hold 只保持高度,不阻尼已有的爬升率),返航从 80–95 m 下降要 40 多秒。

### P7 续 8(2026-12-07):触地后仿真器发散——自由旋转积分器给翻滚注入能量

**0. 现象**:撞球后翻滚下坠的载具一触地就发散(13:25 批 `user_r1/r3`:下一帧 367 m/s,随后 1e8 m)。气球墙(P7 续 7)修掉之后命中不再产生大翻滚,但"翻滚的载具触地"这条路径本身没有修:把载具放到 30 m 高、带 319 rad/s 翻滚自由落下,修复前 3 次里 2 次发散(t≈1.77 s),另 1 次载具以 17.5 m/s 停在地面以下 6.8 m。

**1. 根因**(离线用真实引擎复现,`tools/airsim_diag/poststrike/blowup/`)
- 自由旋转这一步(`getNextKinematicsNoCollision`:速度 Verlet 积分欧拉方程,陀螺项取在 w + a/2·dt)在自旋不在主轴上时每一步都增加转动能量,每步增量 ((Ixx−Izz)/Ixx·w_z·dt)²/4,与 w_z² 成正比;两次触地之间没有任何角阻尼(六个阻力面 r ∥ n,阻力矩恒为 0)。2 s 内 +160…260%,一路跑到光速钳位 3e8 rad/s。
- 触地时的刚体冲量抵消的是接触点速度 (v + w×r)·n:翻滚快时它接近 0 或反向,冲量为 0 或很小,载具以约 29 m/s 继续扎进地面(pawn 被 UE 扫掠钉住,物理体继续下沉);下一步 w×r 变成 1e3–1e8 m/s。
- 离线蒙特卡洛(真实引擎,900 次翻滚触地):原版 9 次发散,最大 45,767 m/s。

**2. 修复(cosys_airsim,未提交)**:两道护栏,门限以下引擎逐位不变
- **A**(`getNextKinematicsNoCollision`):|w| > 30 rad/s(1719°/s)时,把这一步之后的转动能量限制到"之前的能量 + 外力矩做的功"——只缩放角速度的大小,方向不变。
- **B**(`getNextKinematicsOnCollision`):近水平地面(法向 z < −0.9,约 25° 内)上的硬撞击(质心以 > 3 m/s 接近)之后,质心速度沿地面法向的分量不再为负。**B 不能单独上**:没有 A,翻滚照样跑到光速(离线:只上 B 仍然发散)。
- 门限远离正常飞行:15 架真值里姿态角速度最大 492°/s;返航着陆下降 0.42–0.54 m/s;正常任务里唯一满足 B 条件的是悬停交接开头的 30 m 空投(15.2 m/s 砸在沙地上),修复前后逐帧一样(就地停住,不弹不转)。
- 单测 `AirLibUnitTests/FastPhysicsPostStrikeTest.hpp`(`--post-strike`)。同日晚按独立评审又补了四条规则和一批断言,见 P7 续 9 第 3 节;插件最后一次重编是 23:45。

**3. 验证(最终版)**

| | 修复前 | 修复后 |
|---|---|---|
| 离线 1800 次随机坠击(评审台架,6–30 m/s、20–300 rad/s、随机姿态) | 286 次发散;其余 64% 8 s 内静止,38 架永久自旋 | 0 次发散,1800/1800 8 s 内静止;滑行中位 2.5–3.5 m(修复前 9–10 m) |
| 自由翻滚 2 s 的转动能量 | +160…260% | +0.16% |
| 实飞:构造的发散案例(30 m 高、319 rad/s) | 3 次里 2 次发散,1 次沉到地面下 | 5 次都不发散:峰值 \|v\| 25.7 m/s、\|w\| 319 rad/s(不再增长),随后静止 |
| 实飞:48 次随机坠击(15–45 m 高、52–399 rad/s、随机姿态) | — | 48/48 触地后 2.3 s 内静止,滑行 0–6 m,峰值速度不超过撞地速度 |
| 整批复飞(19:46,护栏第一版) | — | 12/15 命中、15/15 返航、无发散 |

19:46 批明细:卡扣 3/3(撞前脱靶 0.21 / 0.24 m)、快速无锁 3/3(0.16 / 0.33)、用户场景 3/3(0.32 / 0.32)、验收 2/3(`acceptance_r3` 从气球下方 1.54 m 掠过:整段进近垂直方向都偏慢,与 16:06 批 0.60 m 那架同族)、悬停交接 1/3(`hover_r1` 交接后 3.5 s 跟踪器丢目标;`hover_r2` 触发时跟踪器已丢,0.13 s 后任务结束)。三个未命中都与引擎无关:15 架真值姿态角速度最大 492°/s,远低于 1719°/s 的门限。另:`user_r2` 跟踪器的 TensorRT 工作线程死了又重启 1261 次(该架检测器全程不可用,nanotrack 仍带到命中),此前各架 0–5 次,原因未查。

**4. 遗留**
- 残骸原地自转、摔机后弹跳滑行 4 s/23 m:护栏第一版的问题,已修,见 P7 续 9 第 3 节。
- 发射段偶发没有地面发射判定、命中后继续上冲 15–40 m:见 P7 续 7。

### P7 续 9(2026-12-07 晚):撞球后的有限质量碰撞;触地护栏按独立评审修正

**0. 用户要求**:"现在目标气球拦截时完全没有碰撞效果,还是希望有一定碰撞效果(不要像撞墙就行)"。查现状:气球墙修复之后两架载具之间其实没有任何物理交互——三批真值里撞前撞后气球速度都不变,批处理备注的"被撞离轨道 2–11 m"是气球脚本按 3 m 距离判了命中之后的跟踪误差;气球静止悬停时载具更是直接穿过去(载具的扫掠忽略气球,气球不动就没有 UE 接触)。

**1. 实现(cosys_airsim,未提交;插件最后一次重编 23:45)**
- `FastPhysicsEngine::applySoftTargetContacts`:每个物理步(800 Hz)直接用两个物体的运动学状态算几何,不依赖 UE 的接触。气球是一个球(半径 0.68 m,球心在 pawn 原点上方 0.2 m:按"远处框宽 1.26–1.48 m"和"瞄准框心下方 0.2 m、却从原点高度掠过"推得),载具是一个盒(0.36×0.36×0.16 m,按电机位置和 7 寸桨)。球碰到盒且在靠近时按两体冲量交换动量,气球用**等效质量 0.1 kg** 应答:载具掉 m_t/(m+m_t) ≈ 4.8% 的闭合速度(20 m/s 时约 1 m/s;墙是 110%),并绕接触点转一个小角度。
- 力臂按 0.1 缩放:气球包络是载具的 4 倍,合力作用在质心附近。不缩放的话,偏心 0.18 m 的一击是 28 rad/s(偏航惯量只有 0.0065 kg·m²),又是撞墙的翻滚。缩放后偏 0.3 m 的一击是 3.6 rad/s。
- 气球拿走的速度 = 同一冲量 ÷ 等效质量(≈载具的速度)× **0.3**。仿真里的气球其实是一架位置控制的四旋翼:拿满时飞出 25 m、掉高 11 m 才被控制器拉回;0.3 时约 6 m/s,飞出 2–5 m,约 3 s 回位,与之前批处理里的量级相同。
- 一次进入只交换一次:载具比被扔出去的气球快,会在包络里再追上它。
- UE 里两边的 pawn 互相忽略。原先只有载具忽略气球;气球那边的扫掠撞到载具会被当成墙,把刚被扔出去的气球弹回来再撞一次。
- 气球的运动学状态在它自己的坐标系里(AirSim 每个载具有自己的原点;气球的比世界坐标偏 (8, 0, −1.5) m)。`ASimModeWorldBase::registerSoftTarget` 注册时量出偏移交给引擎。第一版漏了这一条:载具在可见气球以西 8 m 处"撞"上了,气球脚本随即报"balloon left motion envelope"并把气球停放。
- 参数在 settings.json 的 `FastPhysicsEngine.SoftTarget`(`Vehicle` / `Radius` / `CentreUp` / `EffectiveMass` / `Restitution` / `ArmScale` / `BalloonShare` / `StrikerHalfX·Y·Z`),改完重启 UE 即可,不用重编;半径或等效质量 ≤ 0 关闭。默认值就是上面的数。
- 单测 `AirLibUnitTests/FastPhysicsSoftTargetTest.hpp`(`--soft-target`)。每个用例把同一对物体各跑两遍(引擎知道 / 不知道气球),看差值,重力和阻力两边抵消:1 正中 20 m/s(掉 4.76%、不转、气球拿默认份额;之后追上气球不再交换);1a 份额 1.0(气球拿走近乎载具的速度,两者不再靠近);1b 坐标系偏移;2 偏心(线速度和角速度都等于冲量公式——测试里有一份独立的双精度实现;转角几个 rad/s,主要是偏航);3 重叠但不靠近:不交换;4 气球撞静止载具,离开后再撞一次:再推一次;5 未注册 / 半径 0 / 质量 0 / 载具锁住 / 气球停放 / 擦过:两遍完全相同;6 球心进入盒内:沿最近面的法向、有界;7 真 BetaFlight 机体(阻力、重力)正中穿过悬停气球:差值恰是那一次交换。24 个变异(不交换、法向反、撞墙、力臂 0 或 1、质量 0.05 或 0.2、去掉靠近判据、去掉停放或锁定检查、半径 0.5、心高 0、恢复系数 0.5、去力臂项、盒尺寸、气球份额不乘 / 0.1 / 1.0、不调用、一次进入规则)全部被杀。

**2. 验证**
- 注入探针(气球悬停,把载具按 20 m/s 扔过去):19.6 → 18.6 m/s,|w| 0.12 rad/s,气球 5.4 m/s;气球脚本 "struck by the interceptor … back on the hover reference 3.0 s after the strike (largest offset 3.5 m)"。横向偏 0.9 m 是擦过(不交换),偏 0.6 m 还撞得到。
- 整批 `--repeats 3`(21:56):**15/15 命中、15/15 返航、无完成异常**。撞前脱靶中位 / 最大:验收 0.09 / 0.28、卡扣 0.18 / 0.21、快速无锁 0.37 / 0.47、用户 0.32 / 0.34、悬停 0.28 / 0.48 m。撞球掉速 0.6–2.3 m/s(无接触时是 −0.4…1.4 m/s)、0.5 s 内姿态角速度 58–313 °/s(撞墙是 1500–7300)、气球飞出 2.2–5.0 m、2.7–3.4 s 回位。用户场景未通过只因 `user_r3` 没有地面发射判定。悬停交接 `hover_r1` 撞后掉了 18 m 才被返航接管(290 °/s),仍返回。
- 之后带着第 3 节的修正又飞了两轮短回归:22:42 批(悬停、验收、卡扣各 2 架)5/6 命中、6/6 返航(悬停 `hover_r1` 交接后 3.5 s 跟踪器丢目标,是该臂已知问题;验收 0.12 / 0.15 m、卡扣 0.25 / 0.32 m、悬停 `hover_r2` 0.72 m,着陆下降 0.36–0.50 m/s 不变);最终版(23:05 重编之后)23:15 批各 1 架 3/3 命中、3/3 返航、三场景通过(悬停 0.39 m、验收 0.12 m、卡扣 0.23 m),撞球掉速 0.8–1.5 m/s,气球飞出 2.9–4 m、约 3 s 回位;按最终评审补完测试和两处加固、23:45 最后一次重编之后,23:48 批再飞各 1 架,同样 3/3 命中、3/3 返航、三场景通过(悬停 0.35 m、验收 0.19 m、卡扣 0.18 m,撞球掉速 0.7–2.1 m/s),注入坠击 12/12 静止。两轮的有效参数与 21:56 批逐键相同(158 键,另一个会话独立核对)。

**3. 触地护栏按独立评审修正**(workflow 四视角 + 逐条对抗核查;评审代理自己写了离线随机坠击台架)
- **确认的缺陷**:硬撞击护栏把法向速度留成恰好 0,正好落进"已坐稳"的窗口(±0.05 m/s)→ 表面接触挂上 → 之后每次触地都走"同一支撑面滑行"(不再响应,没有 0.9 衰减),`is_landing` 为假(不再地面锁),而表面接触只给"平躺"的物体衰减角速度,护栏 A 又钉住能量 → 不是平躺的残骸停在原地永远自转。评审台架 1800 次随机坠击:第一版 51% 静止、91 架永久自旋(30 架 ≥ 30 rad/s,最大 207);只上护栏 A 是 60% / 60 架;修复前(不计发散的)64% / 38 架。这就是续 8 报的"4/48 残骸原地自转",而且是护栏 B 造成的。
- 护栏 A 只让力矩做正功(负功被丢掉):电机还在转时能量只升不降。前两电机满油门 1 s 实测 +20%,而它们的净功是 −16%。
- 修(都在 `FastPhysicsEngine.hpp`,四条规则):
  1. 硬撞击补的冲量带上库伦摩擦。否则残骸保留全部切向速度,触地点在滚,没有东西刹它(42% 的坠击 8 s 后还在滚)。
  2. "残骸"(挨过硬撞击、之后没有地面锁)在表面接触里如果不是平躺,角速度按每帧 0.9 衰减。没有这一条,900 次坠击里还有 7 次停在原地 9–21 rad/s 自转。
  3. 残骸每次再碰到支撑面损失 20% 转速、10% 速度;慢到 2 m/s、15 rad/s 以内就在原地停住(不找平的地面锁)。单点接触表达不了一个盒子架在棱上:没有这一条时残骸不转了,却有一半在原地以 1.2 m/s、7 rad/s 抖个不停。
  4. 护栏 A 的能量上界改为"之前的能量 + 力矩的功",正负都算。
- 评审建议的"翻滚中(|w| > 30 rad/s)的撞击不算坐稳"试过,有了上面三条它是多余的(900 次坠击有无它结果相同),已去掉。每条规则都有一个去掉它的变异被单测杀死。
- 结果:评审台架 1800 次 1800 静止(0 永久自旋、0 还在动、0 发散),滑行中位 2.5–3.5 m;单测自带的地面模型 900 次同样 900 静止。正常任务不受影响:评审的 39 个正常场景(悬停空投、发射架 20 m 空投、0.5 m/s 着陆、5–44° 坡、带 8.6 rad/s 的 4 m/s 落地、撞球)里 28 个逐位相同,其余 11 个都是横着或斜着摔到地上的场景,结果同样静止,只是路径不同。最终版实飞注入 48 次随机坠击:48/48 静止(2.3 s 内),滑行 0–6 m,峰值速度不超过撞地速度;构造的发散案例再飞 3 次都不发散、静止(最后 12 次随机坠击和 1 次构造案例是在 23:45 那个二进制上重做的,结果相同)。
- 评审的四个视角里"能量"那个因账户限额没跑完,所以最终版另起了一个只读评审(护栏 A 的数学、残骸规则的作用范围、气球交换的坐标系与符号、三个测试头文件的变异)。结论:没有破坏正常飞行、坠击收敛或气球交换的缺陷;护栏 A 各量都在机体系、功的正负两边都对(前两电机 −45 J、后两电机 +51 J,残差只有容差),未重标加速度不会再注入能量(200 rad/s 翻滚 10 s 只降 0.5%),气球的球-盒几何、法向和各项符号一致,对载具从不加能量(215 rad/s 自转的载具撞后转动能量比 1.0008)。它指出 5 处单测没钉住的地方,都已补上:残骸"原地停住"要同时满足速度和转速两个上限、残骸规则只对支撑面(撞墙不算)、地面锁要清掉残骸标记(否则空投之后每架飞机终生带着它)、硬撞击护栏不吞掉弹起、载具自转计入气球交换的闭合速度;变异全部被杀(第一版"停住范围"的断言在变异上也通过——地面其实没接触上,变异检查把它揪了出来)。另按它的备注做了两处小加固:物体被移出引擎时清掉按地址记的标记;气球对之后才创建的载具也忽略(启动顺序反过来时原来只有一边忽略)。
- 护栏 B 的作用范围是"任何 > 3 m/s、撞在 25° 以内斜面上的物体",不限于翻滚:一架还能飞的载具以 20 m/s 平飞蹭到 10° 的上坡(法向 3.4 m/s)会被当成硬撞击,掉 6.1 m/s 而不是 2.4 m/s,并带上残骸标记直到下次地面锁。正常任务里没有这种接触(着陆 0.5 m/s、发射架 44°),按设计接受。
- 单测补钉(`FastPhysicsPostStrikeTest.hpp`):块 1 加能量下界;块 1c 上界放宽到 1.25(实测 +10%,原上界只余 1.7% 余量);块 2 加终态断言(静止、被地面托住)和落地前角速度的上下界;块 3 两边钉(不弹起、补的冲量带摩擦、角速度只乘 0.9);新增 1d(电机做的功 = 能量变化,正负两种)、3b(2.5 m/s 不算硬撞击、3.5 m/s 算;20° 坡算、35° 不算)、5(13 个坠击:11 个在第一版里永久自转或滚个不停,2 个在去掉表面接触衰减时自转;现在全部静止)。新增 3c(斜着硬撞时弹起与摩擦冲量是刚体响应的,护栏不动它们)、6a–6c(残骸规则的作用范围);气球单测新增 2b(自转的载具)、4c(移出引擎再放回的物体会被重新撞)。变异 23 个(关 B、B 不带摩擦、B 吞掉弹起、速度/法向门限各两个方向、护栏 A 把能量清零/减半/去功/功×2/只算正功、四条残骸规则各去掉一个、停住的两个上限各放宽、残骸规则扩到任何接触、地面锁不清标记、只在护栏动手时才打标记、气球交换去掉自转项、移除时不清单)全部被杀。

**4. 遗留**
- 撞球后气球是"被扔出去再飞回来",不会破。
- 气球包络的半径和球心高度是推得的,不是从 UE 资产量的;settings 可调。
- 悬停交接撞后掉高约 18 m(`hover_r1`):是导引和返航接管的时序,不是碰撞本身。

### P8(2026-12-18 ~ 12-21):leso 后端去宽度先验——尺度无关距离 `R_sf = Vc_own / η`

**0. 用户要求**:“请改进 drone_interceptor 中的 leso 控制算法,彻底不依赖 estimation.w_guess(因为不可能事先知道目标的实际宽度),及相关距离估计。请研究、实现并验证。使用 airsim_scenario_batch.py 验收”。基线:drone_interceptor `8b74d94`、betaflight `befc1c66d`,12-18 的验收批 17/18(悬停 2/3,已知的跟踪器丢目标)。调查报告、离线台架和每一批的原始记录都在 `~/workspace/intercept_scalefree_20261218/`(`analysis/<调查名>/report.md`、`batches/<批次>/`),本文只引结论。全部改动未提交(2026-12-24 注:已提交,`ed6b916`)。

**结论**:`guidance.backend: leso` 不再读目标宽度先验、由它缩放的 IMM-UKF 距离,也不读任何像素门。它唯一的距离是尺度无关距离 `R_sf`(本机闭合速度 ÷ 光学膨胀率):观测器的输入尺度 `b0 = 1/R_sf`,距离门都读它,距离未知时所有距离门不动作。最终源码的六场景验收批 **18/18 命中、18/18 返航、六个场景全部通过**(基线 17/18)。同批交错 A/B 的 24 对里两臂全部命中,撞前脱靶中位相差 −19…+6 cm(只有验收场景的 +4 cm 在统计上分得出来);先验差 2.5 倍时基线脱靶从 0.17 m 变到 0.32–1.05 m(一架脱靶),新节点不变。先验错的时候基线在用户场景 4 架里脱靶 3 架,新节点带着同样的错先验 4 架都命中;气球视觉尺寸 0.6× / 2× 时两节点都命中,新节点脱靶 0.14 / 0.65 m,基线 0.27 / 0.84 m。代价:`R_sf` 的误差 p10–p90 约 ±25 %,中段一次约 0.5 s 的偏高到 1.5 倍,距离门因此偏 4–6 m;都是软门限。

**1. 调查:宽度先验原来进了哪里**(2026-12-18/19,只读;`analysis/inventory`、`ukf-bearing`、`kinematic-range`、`gates-timeline`、`quarantine-eta`、`eta-range-quality`)

| # | 位置(HEAD `8b74d94`) | 读的是什么 |
|---|---|---|
| 1 | `LesoStack::step(…, L_nom, …)`,`L_nom = w_guess_` | 观测器已知输入尺度 `b0` = 框宽 / 焦距 / `L_nom` |
| 2 | 节点图像限速的逐像素增益 | `斜率 × 焦距 × w_guess`,限速 = 增益 / 框宽 |
| 3 | 节点交给 `compute_control` 的 `r_est`、`v_est`(IMM-UKF;`freeze_width` 下距离 = 焦距 × `w_guess` / 框宽) | 转弯半径限速、终端到达包络、N 调度、终端倾角放宽、横向衰减、APN 距离门、FOV 钳位、捕获 / 丢帧 / 刹车种子 |
| 4 | 像素门 | 终端限速 40 px、尺度无关终端律 40 px、抖振最大框 80 px |
| 5 | `leso.aim_drop_m` | 加在按宽度缩放的估计向量上 |
| 6 | 目标轴向前馈 | 估计器的相对速度(宽度缩放) |
| 7 | `leso.use_estimator_los: true` | 观测器的量测 = IMM-UKF 的方位 |

定方向的数字:
- 横向律对先验不敏感,距离门随先验线性平移(P7 续 27:先验 ×0.5 → 指令变 22 %)。仿真里 `w_guess = 1.3`、气球有效视觉宽度约 1.49 m,基线大部分航程的 `r_est / R` 在 0.73–1.05。
- IMM-UKF 方位与实测视线(像素 + 匹配位姿)在 285 架记录上中位差 0.5 mrad;10 m 内滤波方位随先验走,先验差 1/4 时差 15–80 mrad。→ 量测改用实测视线。
- 本机闭合速度 `Vc_own`(IMU 捷联速度在视线上的投影)÷ 膨胀率 η:记录上 `R_sf / R` 0.85–1.4,p10–p90 约 ±25 %;误差主体是目标自身的径向运动(`Vc_own / Vc_true`)。
- 按框尺寸曲率、按视线运动学回归估距:记录上不可用(噪声与目标机动分不开)。
- 发射后 2.5 s 内 η 不可靠:框的生长滞后发射加速,η 误差 −77 %…+240 % → 发射隔离期内不量测距离。
- 隔离期的冲刺段 26 架 100 % 贴在轴向速度下限 0.88 上,转弯半径限速在这段不起作用 → 距离未知期间不需要转弯半径限速,改用 18 m/s 的闭合速度封顶。

**2. 设计**(定稿;`notes/design.md` 的第一版草稿已被取代)
- **尺度无关距离** `R_sf = Vc_own / η`(`LesoStack::updateRange`):本机闭合速度 ÷ 框尺寸斜率拟合的膨胀率 = 本机闭合速度 × 到达时间,不含任何目标尺度。量测条件:拟合新鲜(≤ `leso.eta_carry_max`)、η > 0、`Vc_own ≥ vc_own_floor`(6 m/s:再低就是两个小数之比;这是 `LesoParams` 结构体的默认值,不是节点参数,2026-12-24 更正),且不在发射隔离期内。原始商噪声大、头几次拟合差 2–4 倍,所以用无斜坡的鲁棒平滑:对“`R` + 本机闭合位移 `X`”在 `leso.range_window_s`(0.6 s)窗内取中位数,再减去 `X`(目标没有径向运动时 `R + X` 是常数:中位数剔得掉离群值,又不滞后接近);拟合过期时按本机闭合速度推算。`range_valid` 只有一个标志:量测过一次即为真。隔离期内什么都不记,距离在隔离期结束后的第一次量测时才有(实测 2.58–2.62 s)。
- **观测器**:`step(t, dt, a_world, v_des, vc_own)`,不再收宽度;`b0 = clamp(1 / R_sf, 0.005, 2)`,没有距离时为 0。膨胀估计器从第一个框起就喂(隔离期在内),隔离期结束时拟合已有 2 s 历史。
- **量测**:实测视线;`leso.aim_drop_m` 的下移在 `R_sf` 处换算成角度;没有距离时瞄框心,告警一次。
- **节点 `[guidance-state:begin] … [guidance-state:end]` 块**:交给控制器的相对向量 = 观测器状态的方向 × `R_sf`(观测器未激活时是实测视线按实测角速度外推)。没有距离时幅值给 `leso::kRangeUnknown`(1e4),由 `LesoInput::range_valid` 告诉控制器:各条律读标志,不读幅值。捕获、丢帧、刹车种子都读这个向量;IMM-UKF 的状态只进日志和调试数组。
- **控制器**(`LesoInput::backend`、`range_valid`):`range_known` 与 `r_gate = range_known ? r_norm : ∞`,所有距离比较走 `r_gate`;像素门全部在 `!scale_free` 之后。终端限速的门由 40 px 改成 `controller.terminal_speed_range`(34 m);图像限速 = `controller.visual_speed_slope × R_sf`;抖振和目标轴向前馈关;没有距离时速度需求封顶在 `controller.quarantine_speed_ceiling`(18 m/s),距离 EMA 不更新;隔离期轴向速度下限保持 0.88。尺度无关终端律的门由 `leso.sft_bpx_on`(40 px)改成 `leso.sft_range_on`(35 m)。
- **删掉的**:`leso.b0_source`、`leso.use_estimator_los`。**保留的**:`estimation.w_guess`、`freeze_width` 只给 imm_ukf 后端和雷达的宽度交接;harness、bench 剖面不动;任务脚本对 leso 飞行不再写这两个参数。
- **两个范围标志合并成一个**:第一版有“隔离期内已形成”和“可信”两个标志。节点只在观测器初始化之后才步进栈,“已形成但不可信”在飞行里从未出现过,于是并成 `range_valid`。合并前后节点行为相同(第 5 节 b2 飞的是合并前的二进制,b3、P、S、L 飞的是合并后的)。
- **试过并放弃的**(都在记录上离线重放):
  - 平滑窗从 0.6 s 加宽到 0.9–2.0 s(`analysis/sf_window.py`):35–25 m 的偏高只从 1.49 降到 1.31,却把它拖进 25–15 m(1.05 → 1.26),30 m 的门反而更晚(真实 24.1 → 22.5 m)。
  - 商改用 `t − L` 时刻的 `Vc_own`(`analysis/eta_lag.py`,L 到 0.6 s):几乎不变。中段这次偏高不是本机速度滞后,而是 η 在 4.0–4.75 s 的一次下探(表观框宽 × 距离在 1 s 内起伏 2 %;基线节点里同样存在,只是基线不拿它定距离)。
  - 继续喂 IMM-UKF 方位、按曲率或运动学估距:见第 1 节。

**3. 实现**(drone_interceptor,当时未提交;2026-12-24 注:已提交 `ed6b916`)
- `src/leso_guidance.h`:栈去 `L_nom`;`updateRange`;`LesoOutput::range_sf / range_raw / range_valid / range_measured / t_go`;`LesoParams::range_window_s`、`sft_range_on`;`kRangeUnknown`。
- `src/guidance_limits.h`:`terminal_speed_floor_cap_observable`(可观测性条件不再读像素)、`scaleFreeRange`。
- `src/advanced_hybrid_controller.h`:`LesoInput::range_valid`;`r_gate`;`set_scale_free_speed_laws(斜率, 隔离封顶, 终端限速门)`。
- `src/interceptor_node_relative_imm_ukf.{h,cpp}`:新参数 `leso.range_window_s`、`leso.sft_range_on`、`controller.terminal_speed_range`、`controller.quarantine_speed_ceiling`;`[LESO-CFG]` 打 `sftR= Rwin= launchV= termR= imgSlope=`,不再打宽度;调试数组 90 个值(d18 `R_sf`,d31–33 导引拿到的相对向量,d53–55 距离和方位,d76–77 原始商和到达时间,d86–89 `range_valid / range_measured / 方位来源 / 拟合存在`)。
- `config/relative_imm_ukf_params.yaml`:上述四个键;注释只写用途。
- betaflight `airsim_intercept_mission.py`:`apply_interceptor_profile` 只在 imm_ukf 后端写 `estimation.w_guess` 和 `freeze_width`。
- `AGENTS.md`、`CLAUDE.md`、`tools/airsim_diag/README.md`、`tools/airsim_diag/width_prior/README.md`(后者标为历史:`replay_b0.cpp` 要旧的 `L_nom`,已编不过);`replay_leso.cpp`、`replay_ctrl.cpp` 跟着移植。

**4. 离线验证**(最终源码)
- `colcon test`:18 / 18。新增 `controller_scale_free_test`(166 项:框宽 8 / 40 / 200 px 同指令、隔离封顶、0.88 下限、距离 EMA 重新播种、标志决定而非幅值、APN 的哨兵和门、可信距离下的各上限、终端限速门的距离条件、图像限速 = 斜率 × 距离、抖振、imm_ukf 后端不受这些标志影响、参数校验)。`leso_eta_slope_test` 915 项(距离和 `b0 = 1/R_sf` 一节重写,含隔离期不量测、复位清距离、宽度 ×3 不变)。静态测试 25 项(2026-12-24 注:P9 增加穿越检测那条之后是 26 项;新增 7 项钉住“栈里没有宽度”“导引状态只来自这个块”“观测器喂的是实测视线”“先验只到估计器和 imm_ukf 后端”等)。2026-12-24 在 `3ee66aa` 上复跑:`colcon test` 18 / 18,`controller_scale_free_test` 297 项、`leso_eta_slope_test` 924 项、`controller_rail_exit_test` 5882 项、`leso_eta_gate_test` 203 项(含之后 P9、P10 增加的断言)。
- 金表:`controller_rail_exit_test` 的 kLesoStack 重录(`0x4275eac24856e328`,用构建自己的旗标 -O3 -DNDEBUG;同日 P9 因方位钳位的顺序再次重录,现在是 `0x48e477f1c1cdb4f3`,2026-12-24 注);两张旧表的哈希不变(`0xcddc1cebf04b1048`、`0x07d734de74cea34c`)。
- 变异(`mutation/mutate.py`,私有副本,`mutate_run2.log`):44 个变异体全部杀死;其中 10 个(节点 control timer 里的 9 个和 `r_gate` 换成 `r_norm` 的那个)只有静态测试杀得死。
- betaflight 任务脚本单测 205 / 205。

**5. 飞行验证**(同一台仿真器,各批之内按臂交错;撞前脱靶取自真值)

| 批次 | 时间 | 内容 | 结果 |
|---|---|---|---|
| `batches/final_accept` | 11:59–12:32 | 最终二进制,`airsim_scenario_batch.py --repeats 3`,六场景 | **18/18 命中、18/18 返航、六场景通过** |
| `batches/b2_base_new` | 11:12–11:58 | 验收 / 快速无锁 / 用户 / 悬停 × 基线 / 新 × 3 | 24/24 命中、24/24 返航 |
| `batches/p_prior_sweep` | 12:32–12:53 | 验收,基线带四种先验、新节点带错先验,各 2 | 12 架 11 命中:脱靶的是基线 |
| `batches/s_balloon_size` | 12:54–12:59 | 验收,气球视觉尺寸 0.6× / 2×,两节点各 2(`--no-return`) | 8/8 命中 |
| `batches/l_latch_handheld` | 13:00–13:06 | 卡扣 / 手持 × 基线 / 新 × 2(`--no-return`) | 8/8 命中 |
| `batches/b3_acc_fast` | 13:06–13:17 | 验收 / 快速无锁 × 基线 / 新 × 4(`--no-return`) | 16/16 命中 |
| `batches/u_prior_user` | 13:18–13:25 | 用户场景,基线带三种先验、新节点带错先验,各 2(`--no-return`) | 10 架 9 命中:脱靶的 3 架都是基线 |

最终验收批对 12-18 基线(不同日、未交错,只作量级参照;配对比较看下面的 A/B):

| 场景 | 12-18 基线 `8b74d94` | 12-21 新节点(最终源码) |
|---|---|---|
| 验收 | 3/3,中位 0.19 / 最大 0.31 m | 3/3,0.27 / 0.30 m |
| 手持发射器 | 3/3,0.19 / 0.20 m | 3/3,0.33 / 0.39 m |
| 卡扣 | 3/3,0.26 / 0.38 m | 3/3,0.15 / 0.16 m |
| 快速无锁 | 3/3,0.17 / 0.19 m | 3/3,0.21 / 0.27 m |
| 用户场景 | 3/3,0.43 / 0.51 m | 3/3,0.22 / 0.32 m |
| 悬停交接 | 2/3,0.08 / 46.87 m | 3/3,0.17 / 0.27 m |
| 合计 | 17/18 命中,18/18 返航,五场景通过 | **18/18 命中,18/18 返航,六场景通过** |

这一批里节点参数文件中的 `estimation.w_guess` 是主 yaml 的真机值 0.8(对仿真气球是错的先验),任务脚本不再改写它。

同批交错 A/B,撞前脱靶中位 / 最大(m):

| 场景 | 架(每臂) | 基线(先验 1.3 m) | 新 | 差(中位) |
|---|---|---|---|---|
| 验收,b2 | 3 | 0.139 / 0.184 | 0.204 / 0.254 | +0.065 |
| 快速无锁,b2 | 3 | 0.203 / 0.221 | 0.244 / 0.288 | +0.041 |
| 用户,b2 | 3 | 0.692 / 0.865 | 0.501 / 0.829 | −0.191 |
| 悬停交接,b2 | 3 | 0.086 / 0.111 | 0.099 / 0.179 | +0.013 |
| 卡扣,L | 2 | 0.287 / 0.292 | 0.199 / 0.262 | −0.088 |
| 手持发射器,L | 2 | 0.232 / 0.241 | 0.287 / 0.296 | +0.055 |
| 验收,b3 | 4 | 0.168 / 0.222 | 0.203 / 0.236 | +0.035 |
| 快速无锁,b3 | 4 | 0.230 / 0.234 | 0.214 / 0.252 | −0.016 |

合计 24 对,两臂全部命中(b2 的 24 架返航也都返回)。按对配(`analysis/paired.py`):

| 场景 | 对数 | 基线中位 | 新中位 | 配对差中位 [最小, 最大] | 新臂较大的对数 | 符号检验 p |
|---|---|---|---|---|---|---|
| 验收 | 7 | 0.139 m | 0.204 m | +0.039 [+0.01, +0.07] | 7/7 | 0.016 |
| 快速无锁 | 7 | 0.221 m | 0.221 m | +0.023 [−0.07, +0.09] | 5/7 | 0.45 |
| 手持发射器 | 2 | 0.232 m | 0.287 m | +0.055 [+0.05, +0.06] | 2/2 | 0.5 |
| 悬停交接 | 3 | 0.086 m | 0.099 m | +0.013 [−0.06, +0.12] | 2/3 | 1.0 |
| 卡扣 | 2 | 0.287 m | 0.199 m | −0.087 [−0.16, −0.02] | 0/2 | 0.5 |
| 用户场景 | 3 | 0.692 m | 0.501 m | −0.190 [−0.30, −0.04] | 0/3 | 0.25 |

只有验收场景的差别是统计上分得出来的:新臂大 4 cm 左右。b2 的用户场景两臂都偏大(基线 0.69 m,12-18 是 0.43 m),同批的其它三个场景没有这个量级的漂移;新节点的用户场景在验收批里是 0.22 m——这个场景在两批之间自己就摆动很大。

先验扫描(`p_prior_sweep`,验收几何,先验 = 节点参数文件里的 `w_guess`,真宽约 1.49 m;每个臂的 `interceptor_parameters.yaml` 和 `[LESO-CFG]` 行都核对过):

| 臂 | 先验 / 真宽 | 命中 | 撞前脱靶中位 / 最大 |
|---|---|---|---|
| 基线 `w_guess = 1.30` | 0.87 | 2/2 | 0.169 / 0.176 m |
| 基线 `w_guess = 0.80`(主 yaml 的值) | 0.54 | 2/2 | 0.405 / 0.462 m |
| 基线 `w_guess = 0.52` | 0.35 | **1/2**(另一架最近距 0.99 m) | 1.046 / 1.063 m |
| 基线 `w_guess = 3.25` | 2.18 | 2/2 | 0.318 / 0.377 m |
| 新,`w_guess = 0.52` | — | 2/2 | 0.179 / 0.237 m |
| 新,`w_guess = 3.25` | — | 2/2 | 0.232 / 0.244 m |

基线节点随先验变差(0.17 → 0.41 → 1.05 m 并有一架脱靶;偏大 2.5 倍时 0.32 m),新节点带着同样的错先验与带对先验时一样。新节点两个臂的 `R_sf / R` 分带中位数也和标准气球上的一样(35–25 m 1.34–1.46,15–8 m 1.05–1.13)。
用户场景上的同一批(`u_prior_user`):

| 臂 | 先验 / 真宽 | 命中 | 撞前脱靶中位 / 最大 |
|---|---|---|---|
| 基线 `w_guess = 1.30` | 0.87 | 2/2 | 0.234 / 0.393 m |
| 基线 `w_guess = 0.52` | 0.35 | **0/2** | 1.544 / 1.878 m |
| 基线 `w_guess = 3.25` | 2.18 | **1/2** | 1.203 / 1.405 m |
| 新,`w_guess = 0.52` | — | 2/2 | 0.582 / 0.833 m |
| 新,`w_guess = 3.25` | — | 2/2 | 0.394 / 0.716 m |

先验错了的时候,基线在这个场景 4 架里脱靶 3 架;新节点 4 架都命中,但脱靶 0.07–0.83 m,比带着对先验的基线(今天 0.07、0.39 m)宽——这个场景里 `R_sf` 的偏差最大(遗留 3)。

今天一共 96 架:新节点 54 架全部命中(验收批 18 架在内);基线 42 架命中 38 架,4 架脱靶全是先验错了的基线(先验 0.35× 的 3 架、2.2× 的 1 架)。`--no-return` 的批次(用户 12-21 下午要求)每架 37–43 s,带返航的每架 95–126 s。

气球尺寸(`s_balloon_size`,验收几何,两节点都带着对标准气球的先验 1.3 m / 0.8 m;引擎的接触球和命中判据不变):

| 气球视觉尺寸 | 基线(先验 1.3 m) | 新 |
|---|---|---|
| 0.6× | 2/2,0.270 / 0.304 m | 2/2,0.138 / 0.152 m |
| 2× | 2/2,0.837 / 0.968 m | 2/2,0.648 / 0.664 m |

新节点在 2× 气球上的 `R_sf / R` 分带中位数是 1.00 / 0.90 / 1.57 / 1.15 / 1.14(80–50 … 15–8 m),与标准气球上同一形状:距离确实与目标宽度无关。两臂在 2× 气球上都变差(见遗留 4)。

`R_sf` 的精度(b2 新臂 12 架,按真实距离分带的中位数;`analysis/sf_gates.py`):

| 场景 | 80–50 m | 50–35 m | 35–25 m | 25–15 m | 15–8 m | 节点距离降到 35 / 34 / 30 / 15 m 时的真实距离 |
|---|---|---|---|---|---|---|
| 验收 | 0.82 | 0.92 | 1.49 | 1.05 | 1.09 | 39.5 / 37.5 / 24.1 / 14.7 m |
| 快速无锁 | 0.75 | 0.87 | 1.48 | 1.09 | 1.09 | 41.3 / 40.1 / 37.0 / 13.9 m |
| 用户 | — | 1.09 | 0.76 | 1.87 | 1.51 | 35.4 / 35.3 / 34.3 / 10.6 m |
| 悬停交接 | 0.84 | 0.91 | 0.76 | 0.85 | 0.83 | 39.2 / 39.2 / 38.9 / 17.4 m |

`R_sf / R = (Vc_own / Vc_true) ÷ (η / η_true)`。验收、快速无锁的 `Vc_own / Vc_true` 是 1.06–1.21(气球沿视线远离),悬停交接 0.74–0.83;35–25 m 上 η 的一次下探(真值的 0.65–0.90 倍)把距离抬到 1.5 倍,末段 η 准到 ±5 %。观测器输入尺度的误差 `b0 × R` 在末段是 0.92–0.99,在 35–25 m 是 0.64–0.74。

**6. 遗留**
1. **`R_sf` 的误差**:±25 %(p10–p90),中段 0.5 s 偏高到 1.5 倍,所以 35 m 的门早 4 m、30 m 的门晚 6 m 触发,悬停交接里各门晚 2–4 m。它只喂有余量的软门限;没有任何一处拿它做除数或在 5 m 内使用。假设目标的表观尺寸不变:目标转动、姿态变化造成的表观宽度变化与距离变化分不开,这是这种方法本身的边界。
2. **验收上新臂的撞前脱靶比基线大 4 cm**(7/7 对,配对差中位 +3.9 cm,p = 0.016;快速无锁分不出,5/7 对,+2.3 cm,p = 0.45)。可能的来源有三个,没有逐个分离:观测器输入尺度在中段偏小 26–36 %;终端速度律拿不到目标的径向运动(基线的轴向前馈来自估计器的相对速度);速度剖面晚 0.1 s(隔离期封顶 18 m/s 对基线的 20 m/s 需求)。把终端速度律改用到达时间 `t_go = 1/η` 表达可以吃进目标径向运动,未做。
3. **用户场景 25–15 m 的 `R_sf / R` 中位 1.87**:那一段的闭合速度只有 3.5–7 m/s,贴着 6 m/s 的量测下限,且气球沿视线远离(`Vc_own / Vc_true` 1.24)。今天两臂在这个场景的脱靶都偏大(见上表),不是新节点独有的。
4. **2× 视觉尺寸的气球上两臂都变差**(0.65–0.84 m,都命中):框在几米内占满画面、瞄准几何随视觉尺寸变,与先验无关;没有细查。
5. **只飞过仿真**:真机没有飞过;真机剖面就是现在这份 yaml。真机跟踪器不是 `drone_tracker`(用户 12-15 说明),框尺寸的噪声特性不同,`leso.eta_size_tau`(撤销跟踪器尺寸滤波的时间常数)要按真机跟踪器重标。
6. **独立评审没有做完**:设计评审和行为评审的子代理 12-21 09:40 起因账户配额中断,只留下半成品(`analysis/review-*`)。这次改动只有我自己的评审、单测、变异和飞行验证。
7. **未提交**:drone_interceptor 17 个文件改动、`test/controller_scale_free_test.cpp` 未 `git add`;betaflight 任务脚本和它的单测未提交。(2026-12-24 注:drone_interceptor 的改动已提交 `ed6b916`,那个测试文件已在库中;betaflight 的已提交 `af186e71f`。)

### P9(2026-12-21 下午):手持发射拦截 20 m 轨道 @ 8 m/s 气球脱靶——末段横向上限、假捕获与“爬升慢”

**0. 用户问题**:“为了视野更好,我修改了发射和目标气球的位置。在测试 `airsim_intercept_mission.py --balloon-motion orbit --balloon-orbit-radius 20.0 --balloon-orbit-speed 8.0 --no-interactive --guidance-speed 40.0 --handheld-launcher --no-return` 时,不能拦截成功,请分析原因,如何改进?”随后:“拦截器爬升速度有点慢,是否可以尝试 `leso.att_eta_on` 调低让爬升早开始?”yaml 的改动:`balloon_x 60 → 70`、`balloon_z −50 → −60`(轨道中心远了 10 m、高了 10 m)、`launcher_forward 8 → 158`。(2026-12-24 注:提交的任务 yaml `af186e71f` 里是 `balloon_x` 60、`balloon_z` −50、`launcher_forward` 158;本段和 P10 里的 70 / −60、40 / −50 是当时没有提交的值。)用户那一架:最近距 1.82 m(命中判据 1.0 m)。证据目录 `~/workspace/intercept_miss_20261221/`(`notes/status_20261221.md` 是工作记录;五个只读读者加逐条对抗核查的产物在 `analysis/`,结论汇总 `analysis/readers_results.txt`)。全部改动未提交(2026-12-24 注:已提交 `ed6b916`)。这一段的批次都带 `--no-return`,只判命中与撞前脱靶。

**结论**
1. **不是位置改动、也不是 P8 的去宽度先验造成的**:同一命令下冻结的基线节点(宽度先验 1.3 m)6 架命中 2 架,去宽度节点 6 架命中 1 架;去宽度节点自然相位合计 19 架命中 3 架。
2. **主因是末段横向指令的上限**:方位通道在乘运动学因子之前就被钳在 `leso.a_lat_max`(18),视线仰角 60° 时只剩 9 m/s²,而这一段需要 11–14 m/s²。把钳位移到因子之后(`a_lat_max` 仍是 18):用户测试 14 架命中 11 架;六个标准场景(新位置)18/18。再往上提 `a_lat_max` 没有增益(交错 6 架各 5/6)。
3. **用户提的 `att_eta_on` 调低没有用**:单独调到 0.25 / 0.15 各 4 架全部脱靶,爬升只早了约 1 m/s;叠在放宽的上限上反而不如只放宽上限(4/8 对 8/8)。读者提的 `launch.climb_margin` 1.5 → 1.0 有害(4 架全脱靶,5–6 m)。
4. **修掉了 P8 引入的两个假捕获**(尺度无关距离的瞬变让节点提前结束拦截)。

**1. 脱靶形态**(用户那一架;`analysis/geometry.py`、`range_vs_truth.py`)

最近距 1.82 m 时载具比气球只低 0.27 m、水平差 1.79 m:脱靶在横向。载具 2.7–4.4 s 平飞(爬升 7 m/s),4.6 s 起转入近垂直爬升(爬升 15–17 m/s,水平速度 15 → 3.3 m/s),视线仰角 35° → 60°;最后 1 s 视线方位角速度从 0.2 涨到 1.9 rad/s,方位指令从 5.5 s 起一直贴在 9.0–9.4 m/s²(= 18 × cos 60°)。按真值算,t_go = 1 s 时水平零控脱靶 4.7–6.3 m,要消掉它需要 9–12 m/s²;t_go = 0.7 s 时 10–14。基线臂的脱靶形态不同(偏低 0.5–0.8 m,仰角通道同样饱和在 18)。

**2. 原因**(读者 `lateral` / `vertical` / `axial` / `launch`,文件与行号见各自输出;都经对抗核查)

| 机理 | 贡献 |
|---|---|
| **L1** `channelCmd` 把指令钳在 ±`a_lat_max`,`step()` 再乘 cos(el)(`az_zenith_cos2` 为假时一次):仰角 60° 时横向指令上限 9 m/s²。这是指令上限,5.48 s(真实距离 24.6 m)起一直贴着 | 直接主因 |
| **V1 + V2 爬升晚**:隔离期结束(2.6 s)时级联律指令 a_z = +7.8 m/s²(`launch.climb_margin` 1.5),观测器的仰角 PN 以 x2_el ≈ 0 接管(a_z ≈ 0),油门指令 18.3 → 10.4 m/s²,实现推力下陷到 3.6:0.9 s 内丢 3.2 m/s 爬升;随后远距权限斜坡 `att_far = 0.15 + 0.85·eta_ema/att_eta_on` 因 `eta_ema_` 从 0 起步,3.2–4.4 s 只有 47–68% 权限。载具因此掉到视线之下 10–17°,末段只能饱和爬升,视线仰角被推到 60°(L1 的上限减半),水平速度被转成爬升 | 几何上的主因 |
| **V3** 水平速度塌缩是指令的另一半:`el_along_los` 的沿视线分量 −a_el·sin(el),占沿视线减速量的 89%(设计如此,去掉它会回到 12-16 的 1–4 m 偏低通过) | 机理说明 |
| **L2** 最后 0.6 s 只实现了指令的 44–75%:油门 = (a_z + g)/cos(tilt) 只跟垂直需求,a_el 回落时推力跟着掉,横向分量(指令的副产物)从 12 掉到 4 m/s² | 放大因素 |
| **L3** 末段要消的 4.8 m 横向零控脱靶是 4.0–5.0 s 攒下的:观测器 x2_az 在 4.04–4.24 s 变号(真实方位率 +3–5°/s),姿态参考滞后约 0.45 s,没有目标加速度前馈(`apn_kr`、`d_ff_gain` 都是 0) | 前置条件 |
| **相位带**:脚本操作手在 −51…+6° 触发(12/12),通过时气球刚转向西,中段的前置量变成向东越过其航迹 1.7–2.3 m。发射隔离期的各条律不是原因(命中的 3 架与脱靶的 9 架前 2.6 s 相同到 ±0.3 m/s) | 设定终端几何 |
| **A1 / A5**:新节点距离门早开 0.4–0.8 s(R_sf 0.63–0.83 × 真值)、隔离期封顶 18 m/s:速度需求低 1.3–2.6 m/s 约 2 s;纵向、横向指令没有因此改变 | 次要 |
| **A4**:`0.88` 轴向下限在隔离期之后仍被冻结(`atp_ema_` 只在旧律分支写),a_fwd 全程 ≤ 2–3 m/s²。两个节点都有 | 未知,未做 A/B |

L1 之所以以前不要紧:34 架记录的标准场景里,观测器接管之后到最后 1.5 s 之前,方位需求最大 7 m/s²(`analysis/lateral_demand.py`),钳位只在最后 1.5 s 的少数架上起作用。

**3. 试过的改法**(触发相位固定在 −47° 的批次 4 架/臂;自然相位 6–8 架/臂;同批交错)

| 改法 | 固定相位 | 自然相位 |
|---|---|---|
| 不改(`a_lat_max` 18) | 0/8 | 3/19 |
| `leso.a_lat_max` 24 / 30 / 40 | 1/4、2/4、**8/8** | 40:**13/13**(撞前脱靶中位 0.33–0.49 m) |
| `leso.att_eta_on` 0.25 / 0.15(用户提议) | 0/4、0/4 | — |
| `att_eta_on` 0.25(+`att_eta_tau` 0.25)叠在 `a_lat_max` 40 上 | 4/8 | — |
| `launch.climb_margin` 1.5 → 1.0(+att) | 0/4、0/4(脱靶 5–6 m / 2.7–3.4 m) | — |
| **钳位移到因子之后**(`a_lat_max` 18) | — | 11/14(8 架 6 中,另 6 架 5 中) |
| 钳位顺序修正之上 `a_lat_max` 30 / 40 | — | 5/6、5/6 |

`a_lat_max` 40 在六个标准场景(新位置)里 16/18,对不改的 17/18:卡扣 3 架里丢 1 架(通过前 0.92 s 触发“越过”捕获,之前视线方位率摆到 −1.48 rad/s);两臂各有 1 架悬停交接没触发。参数把所有仰角的上限一起抬高,记录里没见过的大指令在发射段瞬态里也放得过去,所以改成律的修正。

**4. 修复**(drone_interceptor,当时未提交;2026-12-24 注:已提交 `ed6b916`)
- **方位钳位的顺序**(`leso_guidance.h`):`channelCmd(…, scale, …)` 把运动学因子放进钳位里,`out.a_az = clamp(需求 × cos(el), ±a_lat_max) × att`;上限是 `a_lat_max × att`,与视线仰角无关。仰角通道不变(`scale` = 1)。单测 `leso_eta_slope_test`:0° / 60° / 75° 都饱和在 18(原来 18 / 9 / 4.7),不饱和时指令 = 需求 × cos(el),衰减仍按比例压上限。金表:kLesoStack 重录(`0x48e477f1c1cdb4f3`,每拍的舍入不同),LEGACY_PINNED 第 702 拍第 0 个值 7.9788 → 8.1213(那一拍钳位起作用),两张旧表不变。
- **穿越检测的两个护栏**(P8 的缺陷,`interceptor_node_relative_imm_ukf.cpp`、`guidance_limits.h`):
  - 机理 1:跟踪器的框跳一下,膨胀率从 0.35 窜到 0.86,R_sf 掉到真值的 0.4 倍约 0.3 s;P8 把 `min_vision_range_` 的锚从“框 ≥ 80 px”换成“有距离就锚”,它掉到 15 m 以下又回升 8 m,节点判成穿越:`b2_alat/a18_r3` 在真实距离 28 m 处捕获,提前 1.2 s,脱靶 9.15 m;`a30_r2` 提前 0.42 s,7.37 m。
    修:锚要求框在一秒内长到 1.8 倍以上(`terminal_vision_range_grown`:同一个目标的框之比,不含宽度)。60 次真实通过在 15 m 处读到 1.98 以上,那次假下陷读到 1.54。
  - 机理 2:通过前膨胀率一绊,R_sf 向上跳 8 m 以上,同样被判成穿越(`b5_natural/n18_r1`、`r3`:提前 0.33–0.40 s,3.7–4.2 m)。修:leso 后端的“重新拉开”要持续 0.4 s(`reopen_persisted`)才算。
  - 单测 `guidance_limits_test`、静态测试 `test_the_fly_through_detector_anchors_on_a_grown_box_on_the_leso_backend`;变异 62 个全部杀死(`~/workspace/intercept_scalefree_20261218/mutation/mutate_run4.log`)。
- **试过并撤掉**:对距离本身加可信门(新商与平滑值差 30% 以上不采,持续 0.5 s 才采)。它会在起始阶段锁住垃圾的最初几拍(旧配置的金表全变),`analysis/gate/`。

**5. 验证**(都是 `--no-return` 的批次,只判命中与撞前脱靶)

| 批次 | 内容 | 结果 |
|---|---|---|
| `h20x8_base_new` | 用户的测试,基线 / 去宽度,各 6 | 基线 2/6,去宽度 1/6 |
| `b2_alat`、`b3_att`、`b4_climb` | 第 3 节的固定相位各臂 | 见上表 |
| `b5_natural`、`b5b_natural` | 用户的测试,18 / 40,各 7 + 6 | 18:1/7、1/6;40:7/7、6/6 |
| `b6_standard` | 六个标准场景(新位置),18 / 40,各 3 | 17/18、16/18 |
| `b7_law` | 用户的测试,钳位顺序修正 | 6/8(脱靶 1.09、2.39 m) |
| `b8_law_standard` | 六个标准场景(新位置),钳位顺序修正 | **18/18**,撞前脱靶中位 0.19 m、最大 0.44 m |
| `b9_law_alat` | 用户的测试,钳位顺序修正之上 `a_lat_max` 18 / 30 / 40,各 6,交错 | 5/6、5/6、5/6(撞前脱靶中位 0.55 / 0.64 / 0.71 m) |
`colcon test` 18/18。

**6. 遗留**
- 钳位顺序修正后用户测试仍有约 1/5 脱靶(3/14,最近距 1.0–2.4 m):t_go = 0.7 s 时需要 10–17 m/s²,而 L2 让末段只实现指令的 44–75%;把 `a_lat_max` 提到 30 / 40 也还是 5/6。下一个杠杆是推力下限(横向需求也进油门,`throttle = max((a_z+g)/cos(tilt), |a_h|/sin(tilt))`)或末段横向优先;它动每个场景的垂直环,要先过标准批。
- L3:4–5 s 的横向零控脱靶(观测器 x2 变号、姿态参考滞后 0.45 s、无目标加速度前馈)。`controller.att_ref_tc` 0.15 → 0.08 或真正以目标加速度为主项的 APN,都要重飞标准批。
- 相位:这个场景的脚本操作手固定落在“越过带”。比较控制改法时用 `--handheld-phase -60`(迎头带)另飞一组。
- 新节点比基线早到的距离门(R_sf 0.63–0.83)与隔离期封顶 18 m/s:速度需求低 1.3–2.6 m/s 约 2 s,对这一架的脱靶贡献小;要动的话按 η(到达时间)开门,先 A/B。
- `0.88` 轴向下限在隔离期之后被冻结(两个节点都有)。
- 刹车种子把三维闭合速度沿机头方向当成水平速度:爬升通过后载具以 11 m/s 倒飞(真机风险,两个节点都有,P9 没改)。
- 手持发射的 4 g 助推实际只送到约 1 g 就结束(0.23 s),载具先掉 0.5 m;仿真里相机的偏航是世界稳定的,机头偏视线 11–19° 也没人管——手持的仿真结果搬上真机之前要先改这两处。(2026-12-29 注:前半句不成立。仿真里相机的偏航不是世界稳定的——`apm_bridge/src/airsim_gimbal.cpp` 的 MISSION 路径每拍把世界姿态表达成机体系相对姿态后只提取俯仰关节角并重建成纯关节旋转,相机方位随机体的滚转和偏航,与真机的俯仰单轴云台同一机理;12-29 录制的验收/用户场景里中段光轴误差 7.7–23.3°。见 P16。)
- R_sf 在这个几何里瞬变很大(30–45 m 处 0.4 倍到 2.5 倍,持续 0.2–0.6 s);可信门的第一版失败,见第 4 节。
- 真机没飞过;独立评审只做了读者这一层(五个读者 + 对抗核查),改动本身没有另起评审。

### P10(2026-12-21 晚):`a_lat_max` 定值、再次改位的气球,与"云台越陡垂直加速度越大"的分析、实现与验证

**0. 用户两个要求**:(a)"请重飞一遍不带返航的六场景验收,需要修改 a_lat_max";(b)"云台与水平夹角越大,垂直加速度应该就越大,这样是否合理?请分析并改进"。期间用户又改了一次 `airsim_intercept_mission.yaml`(17:26):`balloon_x` 70 → **40**、`balloon_z` 回到 **−50**(`launcher_forward` 仍 158;2026-12-24 注:提交的 yaml `af186e71f` 里是 60 / −50 / 158)——所以 (a) 的批次全在当时的新位置:轨道中心在发射点前 40 m、上 50 m,"user"场景(轨道 20 m @ 5 m/s)的脚本时序 × 轨道周期使气球每次都转到**近侧**触发(15/15 架:水平 20.1–21.0 m、距离 54 m、仰角 67–68°)——一发近乎垂直的 5–6 s 短打。证据 `~/workspace/intercept_miss_20261221/`(`notes/status_20261221.md` 的傍晚部分、`analysis/initial_geometry.py`、`arrival_deficit.py`、`ael_sign.py`、`floor_gate.py`)。

**1. `a_lat_max` 的定值**(新位置,同批交错,`batches/c1_alat_newgeom`)

| 臂 | handheld(8 m @ 2.5) | user(20 m @ 5) |
|---|---|---|
| 18 | **4/4(0.24 m)** | 0/4(5.2) |
| 24 | 2/4(0.63) | 2/4(2.7) |
| 40 | 2/4(0.79) | 0/4(4.5) |

第四轮三个臂以几乎相同的几何同时脱靶 4.9–5.3 m——相位决定,与上限无关。**结论:`a_lat_max` 保持 18**(此前为验证用户提议临时改成过 40,18:08 改回):13:57 那套几何里钳位顺序修正之后 30/40 也无增益(b9:5/6=5/6),新位置里 18 最好;六场景验收 40 是 12/17(final_law_a40)对 18 的 16/18(final_law_a18)。

**2. "云台越陡垂直加速度越大"的分析**

- **字面形式不成立**:`a_el` 是垂直于视线的加速度,`a_z = a_el·cos(el)`——视线越陡"垂直于视线"越接近水平,按仰角放大 `a_z` 会把几何算两遍。
- **按"到达律"加也不行**(`arrival_deficit.py`):`v_arr = margin·dz/t_go` 是追踪律,带前置角的接近(P8/P9 里能过的场景)不需要爬那么陡,b8 的验收架末段该项会凭空要 +4.6…+7.8 m/s²,把能过的推到气球上方;而且新几何里测得的闭合速度中段为负(气球几乎在头顶)、尺度无关 dz 在 0.25 s 内跳 2 倍,输入不可用。
- **真正量到的缺陷**:新几何里,仰角通道在**目标还高 10–30 m 时有 44–59% 的拍在指令下降**(幅度到 −a_lat_max;头顶打转的目标把视线仰角率甩到 ±1 rad/s,通道跟着甩到满舵),载具爬升从 12.9 衰减到 9.6 m/s,到点低 2–3 m。P8/P9 里能过的场景同样的拍只占 10–23%、幅度 −0.7…−3.4(`ael_sign.py`);这些拍 93% 在仰角 < 55° 以下,失败批 62% 在 ≥ 55°(`floor_gate.py`)。

**3. 实现**:陡仰角爬升下限 `controller.vertical_floor_el_deg`(deg,0 = 关;剖面 55)。目标在上方(`dz_target > 0`)且视线仰角 ≥ 门限时,仰角通道不得指令下降(`a_el` 下限 0),作用在通道指令上、`el_along_los` 斜坡之前,垂直与沿视线两半仍一起动。节点声明/校验/设置齐;`controller_scale_free_test` 增至 297 项(下限 = 恰好等于 a_el=0 的指令、门限以下不变、目标在下方时下降照旧、爬升指令不受影响、0 = 旧律、斜坡锁步等价、校验);变异 69/69(`mutate_run5.log`)。

**4. 飞行验证**(新位置;基线 = 同几何下限关)

| 批 | 下限关 | 下限 55 |
|---|---|---|
| `d1_floor`(user+handheld 交错 4 对) | 4/8;user 中位 1.92、handheld 0.64 | **5/8;user 1.16、handheld 0.43** |
| `d2_floor_accept`(六场景 × 3) | 16/18(user 1/3,中位 2.62;handheld 3/3,0.27) | 16/18(**user 2/3,0.68**;handheld 2/3,0.98;latch 0.10 对 0.31) |

中位与 user 场景两次都变好,handheld 在验收批丢 1 架(1.20 m,与其已知相位敏感同族);`d1` 的 f55_r4 触发在 176° 相位,两臂同轮都脱靶(6.9 对 3.1 m)。**取舍:留在剖面 55**——用户关心的场景两次受益、总量持平;要旧律改 0 即可。

**4b. `v_des` 剂量-响应(用户观察到"降 v_des 提高命中率",19:05–19:25)**:机理 = 67° 视线下"到达一致"的闭合速度只有爬升×cot(el) ≈ 6 m/s,而载具飞 13–17(命中的也带 13–27° 路径角亏损);但 `v_des` ≥ 18 时 `min(v_des, 转弯半径限速 16.7@54 m)` 让 40 与 24 逐拍相同、16 只差隔离期,真正减速从 ≤12 开始。`e1_vdes`(user 场景交错 4 架/臂):g40 1/4(中位 2.15 m)、g16 2/4(1.34)、g12 3/4(0.65)、**cap115 4/4(0.44/0.72)**——单调,且原理律 `controller.arrival_axial_margin` 1.15(垂直到达轴向限速,11-30 起关闭)最好:cap = margin×实际爬升×cot(el),只在陡视线咬合。给用户的立即可用项:`--guidance-speed=12` 或 `--param=controller.arrival_axial_margin=1.15`;写进剖面需先过六场景回归(旧几何里它亏 2 m/s 无收益,这正是当年关它的原因)。
**4c. 写进剖面与六场景回归(19:24–19:38,用户拍板)**:`arrival_axial_margin` 0.0 → 1.15 进 `relative_imm_ukf_params.yaml`(节点声明默认本为 1.15,是剖面的 0 关的它;已提交 `3ee66aa`),静态 26/26、任务脚本 205/205。`f1_cap115_accept`(新位置,--no-return):**16/18**——验收 3/3(中位 0.23,当晚三批里最好)、手持 3/3(0.69)、卡扣 3/3(0.46)、快速 3/3(0.41)、悬停 3/3(0.34)、user 1/3(3.87/6.06)。带 cap 的接敌时间被拉长(验收 t+7.7–8.4 s 对 5.7),五场景全部命中、多数中位更好;user 的 1/3 与 e1 同臂 4/4 触发几何相同(水平 25.4、仰角 63°),参数确认到节点——小样本噪声叠在难几何上,合并 5/7 对其它臂合计 ~10/25。
**5. 遗留**
- 新位置的 user 场景是确定性的 67°/54 m 短打:任何 `a_lat_max`、加不加下限都在 2/4–2/3 徘徊,根子是触发相位与 0.3 s 的末段余量。要稳定命中,把气球挪远(13:57 的 70/−60 位置六场景 18/18)或把 user 场景的触发相位固定到远侧,是几何决定。
- 下限在 13:57 位置(70/−60)的批次上没验证过。
- "垂直加速度随仰角"的另一种实现(观测器仰角通道在陡角下的 b0/投影误差)未动:新几何里观测器视线率误差是信号的 30–100%(老几何 10%),值得单独查。
- fast 场景中位 0.59 > 0.50 的判据线两次都未过(与本次改动无关,新位置里本来就贴线)。

### P11(2026-12-24):文档对齐与收尾——两份文档的分工、过时之处的清理、三个代码侧观察的处置

**0. 用户要求**:“目前leso算法已完全不依赖w_guess和距离估计，请更新leso.md和leso_dev_plan.md实现文档”;“请将 leso.md 作为介绍需求、原理及实现方案的文档,将 leso_dev_plan.md 作为具体研发实现的文档”;“请一并改掉其他过时的地方,并修正代码侧发现的问题”。

**1. 两份文档**:[leso.md](leso.md) 重写为需求(§1)、原理(§2)、实现方案(§3),2026-11 的原方案和 11-19 的 v2 修订逐字保留为附录,开头一张对照表;本文新增 §0(分阶段与状态、与原计划的对照、逐项实现细节、参数全表、测试、代码索引),原计划和日志不删不改,被取代的条目旁加带日期的旁注。写作前按代码逐项取事实;写成后四轮只读核查(按范围分读者,每条发现再由独立读者反驳),核对约 2100 条陈述,改了 94 处。教训:每一轮为修复而新写的句子都要再查一轮——细节段里两个公式笔误(`60·D` 应为 `60/D`;求根方程多写了一个开头的 K,是从代码注释抄来的)到第三轮才被另一个视角的读者发现。

**2. 文档之外的过时之处**:扫描后逐条核对,都已修正。`src/` 下的改动都是说明和注释,不改任何可执行语句(`src/` 去掉注释后与 `3ee66aa` 逐行相同,只有节点文件差下面 (A) 那一处;三份参数文件的取值不变)。测试和原型文件里另有两处不是注释:一个测试函数改名(`test_zoh_noise_bounded` → `test_observer_noise_bounded`),静态测试的豁免集合里去掉了一个节点其实已声明的键。
- `AGENTS.md`、`CLAUDE.md`:`leso.vc_own_floor` 写成了节点参数;“IMU-rate”预测;`LesoInput` 被称作 `compute_control` 的最后一个参数;三张金表都被说成录自 `948629b`;指向两份文档的旧定位;`focal_length_` 这个不存在的成员,以及“宽度交接只准到焦距”的说法(焦距先取 `camera.intrinsics`;两份说明和 copilot 节选共三处);调试数组的说法(节点至多每 5 s 记一条错误日志,而且只有设了调试话题才有;真机的剖面没有设);“此外什么都不写”漏了悬停交接场景写的 `controller.standing_start`;`/mavros/statustext/send` 这个早已不存在的发布者;“空闲时在线标定加速度计零偏”(零偏是 `imu_bias` 参数,离线标定);只写了 `imm_ukf` 后端的控制流。`.github/copilot-instructions.md` 是 `AGENTS.md` 的节选而不是镜像(`CLAUDE.md` 已改口),其中同一句零偏的话也已改。
- `src/leso_guidance.h` 的注释:文件头(ZOH 校正、mirror of record、守卫清单里的 η 增益帽和 cos²);`b0` 和“为 b0 携带宽度”的几处说法;撤销滤波公式里多写了开头 K 的方程(代码是对的);`sft_range_on` 的“0 = 不设距离门”;SFT 触发的像素门描述;重初始化标记“随下一帧”;`atten_floor otherwise`(代码取较大者);`quarantine_s` 的“接受但忽略”。
- `src/advanced_hybrid_controller.h`:“观测性抖振在 `leso` 后端仍然运行”“两个后端共用”;SFT“加宽垂直项的上限”(代码里没有);距离 EMA 的注释说它还给终端减速用(只给转弯半径限速用)。
- `test/controller_rail_exit_test.cpp` 的文件头:三张表都写成录自 `948629b`。
- 节点:`b0 = s/L_nom`、“从宽度取距离尺度”、“ZOH 形式”三处;`ctrl_coeff_` 被三处说成 EMA(实际是固定增益);几个参数注释里过时的剖面值。
- 参数文件的注释:`sft_range_on` 的 0;到达律“以停止包络为门”(实际以 `terminal_arrival_range`、各自的裕度和已知距离为门)和 `range_smooth_tc`“喂给终端减速”两句,主剖面和冻结的 harness、台架两份副本里都改了;台架副本头部“少 52 个键”(现为 56)和漏列的三个键。
- `CMakeLists.txt`、`test/leso_params_consistency_test.py`、`test/leso_guidance_test.cpp`、`test/leso_eta_slope_test.cpp` 的注释;`tools/airsim_diag/README.md` 里已不存在的 `b0_source` 键(本地文件,不在库里)。

**3. 代码侧的三个观察**:
- **(A,已修)** `leso_prev_az_` / `leso_prev_el_` 在任务起点不复位。同一次开机里的第二次任务,观测器第一次 `step` 的 `Vc_own` 投影在上一次任务最后的视线上;第一次任务用的是成员初值 (0, 0),即世界 x 轴,与目标无关。只影响任务里的一拍(10 ms):闭合速度可以差到两倍本机速度,甚至变号,进而影响那一拍的比例导引项,以及尺度无关距离的第一个样本和位移累积。仿真里每架次是新进程,所以从未暴露;真机上节点跨任务常驻。修法:`step` 用自己的时间戳判断是不是本任务的第一次(时间戳随观测器复位),是的话用当拍导引读到的方位(`az_guid`、`el_guid`,即实测视线)作投影基准,之后仍用上一拍的观测器输出。静态测试新增一条(`test_the_closing_speed_basis_belongs_to_this_mission`);11 个变异里 10 个杀死,剩下 1 个与修正后的代码等价、按预期存活。
- **(B,改注释)** `leso.sft_range_on` 取 0:三处注释写“0 = 不设距离门”,代码里 0 让尺度无关终端减速永不触发。这个语义从像素门那一代起就是如此(2026-12-21 之前的 `sft_bpx_on > 0.0` 同样)。不改行为,理由有三:没有哪份剖面把它设成 0;终端减速在剖面里是关的,2026-11-25 因为末端的轴向刹车带来沿迹误差被关掉之后一直没有打开(P6),也没有任何测试打开过它;把 0 改成“不设距离门”是对一个没有测试的可选功能改行为。三处注释和两份文档改为与代码一致。复核时还纠正了一处代码注释里的理由:原注释说距离门挡住膨胀率尖峰在半途误触发刹车,那是 2026-12-21 之前像素门的作用。现行的距离门由膨胀率算出来(`R_sf = Vc_own/η`),η 偏高只会让估计的距离偏小、更容易通过这道门,它并不独立于 η。触发条件里的两道门平滑的是同一个膨胀率(η 的 EMA 和距离的中位数),一起推迟触发、挡住小的或短时的尖峰,但都不是对膨胀率的独立校验,持续的大偏差两道门都会通过。
- **(C,不是缺陷)** `bbox_callback` 在 IMM-UKF 初始化之前直接返回。IMM-UKF 在第一个带可用框的帧上必然初始化,而观测器正是在那一帧才第一次被喂,两者不会分叉;带框却被雷达在锁定前拒掉的帧,观测器本来就不该吃。加了一句注释说明,不改结构。

**评审**:改动完成后做了两轮对抗性复核。第一轮(三个只读读者:代码与注释、维护说明与参数注释、两份文档)发现并改掉 35 处,多数是改写时新带进来的不准确:一个写错的日期、一句把两个互相矛盾的数字并在一起的话、两份参数副本里到达律的门写错、第一版静态测试没有钉住的顺序和配对。第二轮只查这些修正和文档里的记录,又改了 23 处:同一句话在别处还有一份没有改到的副本,以及上面 (B) 里那个写错的理由。第三轮只查第二轮的修正,又改了 6 处:(B) 的说明仍然把作用归给了其中一道门,重排一行注释时漏掉半句,代码索引两个区间的终点,两处同义的注释。

**4. 验证**:`colcon build` 无警告;`colcon test` 18 / 18(静态测试 27 个用例;`controller_scale_free_test` 297、`leso_eta_slope_test` 924、`leso_eta_gate_test` 203、`controller_rail_exit_test` 5882 项断言,`controller_launch_quarantine_test` 15 个用例);任务脚本单测 205 / 205。**没有重飞**:(A) 只改任务里的第一拍,(B)(C) 和其余改动不改行为。证据目录 `~/workspace/leso_doc_sync_20261224/`(`fix/` 是这次的补丁脚本、扫描结果和变异检验用的私有副本)。

**5. 遗留**:`leso.eta_gain_cap` 仍是加载但不读的参数(为了剖面兼容留着);`prototype/leso_core.py` 没有移植;`EtaSlopeEstimator::widthAt` 只有测试在读;(A) 在真机上的效果没有实测。

### P12(2026-12-25):云台窗口成对取 45、轴向推力沿视线、一套速度参数(20–25 m/s,由下向上接近)

**0. 用户要求**:“请把 45/45 写进 yaml;想一套参数通吃并继续提速,速度要求达到20至25m/s;允许修改代码;Z 轴不需要严格对准,能基本对准即可;要求拦截器飞行轨迹由下向上接近目标,这样的好处是相机看到基本是净空,有利于检测跟踪”

**1. 起点**(前一日四批交错对照,147 架,证据目录 `~/workspace/gimbal_window_validation_20261224/`,README 有总表):
- 水平速度上不去的原因在导引律,不在机体:末段是到达轴向限速(`arrival_axial_margin` 1.15,限的是载具自身速度、没有目标速度项,目标沿视线退行时把载具拖到停住并在真值 7–8 m 处假捕获),其次是末段速度地板 12 与转弯半径限速系数 0.5,再其次是写死的加速比例(速度低于需求的 88% 时推力只有需求的 12%)。
- 45/45 窗口对只限制抬头减速,Z 轴与视线夹角不变(约 57–58°);悬停交接(仰角 22°)因强制低头而低飞 0.4 m。
- 一套参数通吃不了:带发射架的场景要放宽到达限速,悬停交接却靠它。

**2. 窗口成对取 45**。桥的两个 yaml(`custom_link_parameters.yaml`、`sitl_parameters.yaml`)的 `pitch_mission_max`、拦截器的 `gimbal_window_min_deg`、两处测试(`gimbal_mount_window_test.py`、窗口单测的注释)、桥的 README、云台台架脚本及其说明(台架最低一级目标 45 → 48,因为 45 正好压在窗口下界上)、`AGENTS.md`、`CLAUDE.md`、本文的参数表。`harness_params.yaml` 是冻结副本,没有动。

**3. 新律 `controller.axial_along_los`**(默认关;`AdvancedHybridController::set_axial_along_los`):
- 目标在上方(`los_el > 0`)且轴向指令为正(推进)时,`a_fwd` 沿三维视线作用:`a_fwd·cos(los_el)` 沿视线方位,`a_fwd·sin(los_el)` 并入 `a_z`,在 `a_z` 的斜率限幅之前。朝上方的目标加速时,爬升率随水平速度同步建立,弹道是从发射点向上的直线;高低通道不再需要去纠正一份水平推力造成的下沉(水平推力下它的稳态回答是 `a_el = a_fwd·sin(los_el)`,同时是一份沿视线的刹车)。
- 刹车(`a_fwd < 0`)保持水平:沿视线分解出来的向下分量是一份下降,绕过了陡仰角爬升下限和所有保持推力直立的保护。非有限的轴向指令不分解。
- 隔离期里两条爬升上限(`launch.climb_margin`、`controller.standing_start_climb_margin`)把级联的爬升率定在碰撞航线自身的值,不乘余量:余量是给水平推力超前爬升用的,开关打开时叠加向上分量会爬到直线上方约 5 m(e1)。推进的向上分量在隔离期同样并入 `a_z`(否则推进一强,隔离期的爬升被 `launch.climb_accel` 10 m/s² 卡住,载具飞得比视线平,末段从下方 1 m 掠过)。
- 推力轴(机体 +Z)与视线的夹角由重力决定:`atan(g·cos(el) / (a_∥ + g·sin(el)))`,巡航(推进只抵阻力)时仰角 22° / 33° / 40° / 50° 约为 58° / 45° / 39° / 31°;要更准只能沿视线持续加速(到靶更快)或更陡的进入角。

**4. 一套速度参数**(`config/relative_imm_ukf_params.yaml`,括号里是原值):

| 参数 | 取值 | 作用 |
|---|---|---|
| `controller.axial_along_los` | true(新参数) | 见上 |
| `controller.axial_speed_floor_frac` | 0.8(新参数;0 = 原来的 0.88/0.82/0.8) | 轴向律速度下限的单一取值:低于需求的 80% 时推力是 `K_fwd·(0.2·需求 − 死区)`,由 12% 提到 20% |
| `controller.K_fwd` | 2.5(1.5) | 轴向增益 |
| `controller.turn_radius_cap_factor` | 1.0(0.5) | 转弯半径限速取物理极限 |
| `controller.terminal_speed_floor` | 26.0(12.0) | 到靶速度(受 `v_des` 约束) |
| `controller.v_des` | 30.0(40.0) | 巡航上限;让接管后的速度需求是 30 → 26 的平剖面 |
| `controller.quarantine_speed_ceiling` | 20.0(18.0) | 隔离期的推进 `K_fwd·0.2·20` |
| `controller.arrival_axial_margin` | 0.0(1.15) | 关:见第 1 节;推进沿视线后爬升随速度同步建立,不再靠它 |

静态测试里原先“隔离上限大于地板、小于 20”两条不等式换成:地板的距离门必须大于转弯限速降到地板的距离 `(地板 / (系数·√(g·tan(终端倾角))))²`(26 m/s、系数 1.0 时 27.9 m,门是 34 m),隔离上限不超过 `v_des`。

**5. 试飞过程**(同一目录,`batch_e*`;均为运行时覆盖,最终批除外):

| 批 | 臂 | 结论 |
|---|---|---|
| `batch_e1` | 新律,隔离期余量仍是 1.5/2.5 | 带发射架 5 架命中(脱靶 0.03–0.54 m),但前 2.5 s 爬到直线上方 4–5.4 m → 余量写进代码(不乘) |
| `batch_e2` | 余量 1.0 | 21 架 19 次撞球;命中架撞前脱靶中位 0.06–0.45 m;2 架失败 = 悬停跟踪器垃圾框 + 起飞后被 DISMISS(RC 静默)。到靶 5.2–6.1 s,命中时水平速度 16–19 m/s |
| `batch_e3` | 加爬升率跟踪项 `a_z += K_az·(v_h·dz/r_xy − v_z)` | **被否**:它把速度矢量转向“当前”视线,等于垂直面的纯追踪,吃掉高低通道的前置量;12 架里验收中位 0.06 → 0.27 m,陡峭单架 0.41 → 0.76 m。已删,代码里留了原因 |
| `batch_e5` | 速度下限 0.6,隔离期尚无向上分量 | 2 架从下方 1 m 掠过 → 向上一半在隔离期也并入 `a_z` |
| `batch_e6` | 下限 0.6 对 0.75 | 0.6 太猛(10 架 5 次撞球,低飞 1–1.9 m);0.75 8/10(2 架悬停跟踪器) |
| `batch_e7` | 下限 0.75 对 0.8,七场景各 2 架 | 按真值 0.75 是 14/14、0.8 是 13/14(1 架悬停跟踪器垃圾框);撞前脱靶中位 0.8 更小(卡扣 0.15 对 0.27、陡峭 0.21 对 0.63、用户 0.46 对 0.75) → 取 0.8 |
| `batch_final` | 只用写好的剖面,不加覆盖 | 见下 |

**6. 最终批(`batch_final`,七场景各 3 架,21 架)**:

| 场景 | 撞球(真值) | 撞前脱靶中位 / 最大 | 命中时水平速度 | 沿视线闭合速度 | 到靶时间 | 推力轴与视线夹角(中位) |
|---|---|---|---|---|---|---|
| 验收 | 3/3 | 0.17 / 0.28 m | 17.6 m/s | 19.4 m/s | 5.1 s | 35° |
| 手持 | 3/3 | 0.12 / 0.23 m | 17.3 m/s | 20.6 m/s | 5.1 s | 36–37° |
| 卡扣 | 3/3 | 0.19 / 0.29 m | 21.8 m/s | 26.5 m/s | 4.9 s | 31–32° |
| 快速无锁 | 3/3 | 0.11 / 0.21 m | 22.2 m/s | 25.8 m/s | 4.7 s | 33° |
| 用户 | 3/3 | 0.40 / 0.47 m | 17.9 m/s | 23.6 m/s | 4.5 s | 31° |
| 陡峭(60 m 高) | 3/3 | 0.18 / 0.22 m | 15.7 m/s | 24.9 m/s | 5.2 s | 24° |
| 悬停交接 | 3/3(1 架擦过,0.98 m) | 0.71 / 0.99 m | — | — | 5.0 s | 39–40° |

对照原剖面(45/45、旧律):命中时水平速度 9–13 m/s,到靶 7.1–7.8 s,推力轴偏离 57–58°。带发射架的场景里载具全程贴着发射点—目标的直线(偏离不超过 0.8 m),视线仰角从 33–34° 缓慢升到 36–38°,由下方进入;悬停交接三架都从下方 0.4–0.7 m 掠过,横向偏 0.4–0.5 m,是最弱的一环。

**7. 评审**(两个只读代理:代码与设计)后的修改:刹车不分解(否则是一份下降);非有限的轴向指令不分解(否则 `clamp` 把 `a_z` 钉在 +25);向上分量并入斜率限幅之前(否则视线乱跳时垂直指令没有速率限制)。向上一半若在存斜率状态之后才相加会逐拍累积(单测抓到)。

**8. 验证**:`colcon build` 无警告;`colcon test` 20 / 20(18 个 C++ 回归二进制、静态参数测试、新增的节点启动冒烟测试);静态测试 27 个用例;新律单测的 12 个变异体全部杀死(私有副本,`mutate_along_los.py`)。节点启动冒烟测试是为这一天的一个错误加的:`[LESO-CFG]` 的新字段曾写成逗号分隔的独立字符串,成了格式化参数,后面全部错位,节点启动即段错误,而控制器单测全过。

**9. 遗留**:
- 悬停交接(仰角 22°、空中起步)脱靶 0.7–1.0 m,偏低、偏横。
- 仿真器里节点指令的推力只实现约 71%(两代律都如此),所以推进沿视线之后载具仍会掉到直线下方 1–3 m,由高低通道(爬升 + 刹车)拉回;推力标定属于仿真器一侧。(P13 更正:是沿机体上轴的气动阻力,不是标定;已加阻力前馈。)
- 任务脚本的“脱靶”判定在 25 m/s 闭合时会把撞球记成未命中(它轮询的距离错过最近点,本日 4 架),批次的命中数要按真值复核(`recount.py`)。(P13 已修:判定改用插值最近点,批次按真值复核。)
- 验收、手持两个场景在批处理脚本里的期望闭合速度是 20 m/s,任务脚本照此写 `v_des`,这两个场景的水平速度因此是 17–18 m/s(沿视线 19–21 m/s)。(P13 起是 30 m/s。)
- `tools/airsim_diag/replay_ctrl` 的控制器副本没有新律,同步脚本早已失效;`test/relative_imm_ukf_topics_test.py` 在 HEAD 就是失败的(节点订阅 `/fpv/attitude_increment`,测试没列)。(后者 P13 已修;前者仍在,副本也没有阻力前馈。)
- 轴向指令在控制器的第一拍(或间隔 1 s 以上之后)为非有限值时会留在斜率限幅的状态里,本条没有处理。
- 新增的两个测试文件未入库;所有改动未提交;真机没有飞过。

### P13(2026-12-25 晚):“推力标定”审计、推力轴阻力前馈、验收/手近期望速度 30、判定误记的修正

**0. 用户要求**:“验收、手持两个场景的期望速度从 20 提到 30,所有场景的命中水平速度都要超过20m/s;请解决仿真器一侧的推力标定问题;请解决批次脚本的“脱靶”判定在高速下会误记的问题;修正test/relative_imm_ukf_topics_test.py 测试失败的问题”

**1. 推力审计**(三个只读读码代理加逐架实测;证据目录 `~/workspace/gimbal_window_validation_20261224/review_thrust/`,汇总 `digest_full.txt`,脚本与输出在 `thrust_path_audit/`、`agent_bridge_thrust/`、`verdict_scripts/`):
- 链路:桥的力通道是 力 = collective_thrust × 质量(仿真 2.0 kg),每拍用台架三次曲线的牛顿反解换成占空比,再减去怠速占空比换成 collective;固件的 `mixTable` 直接取这个 collective(越过 RC 油门、boost、限幅各级);SITL 下电机 1055–2000 µs 经 0x13 流到 AirSim,转子推力与信号成线性:4 × 22.76 N / 2 kg = 45.5 m/s²。
- 静止与低速的交付/指令是 0.97–1.06(hover 9.84–9.94 m/s²)。**没有可重标的量。**
- “0.71”的两个来源:(a) AirSim 的面阻力模型(`MultiRotorPhysicsBody::createDragVertices`)把四个桨盘加进机体的上、下两面:沿机体上轴的阻力是 0.0396·v_up² m/s²(10 / 15 / 20 / 25 / 30 m/s → 4 / 9 / 16 / 25 / 36,30 m/s 时占满推力的 79%),加速度计量到的比力已经扣掉它;(b) 桥的 1 s 油门斜坡对力通道也生效(`custom_link_vehicle_node.cpp` 的 `pushControl`;两份 yaml 的注释和日志文字“仅 raw 通道”已过时):4 g 助推在 0.25 s 松开时只到位约 0.15,峰值 0.62。真机有同一道斜坡(带桨浪涌保护)。
- 数据:`batch_final` 21 架、26,448 个样本,IMU 沿上轴比力 = 0.988 × 指令 − 0.0391·v_up²(逐架尺度 0.94–1.03、阻力系数 0.037–0.041、滞后 0.10–0.13 s);全链路模型(三次曲线反解 → EMA → 斜坡 → 线性转子 → 阻力)复现实测,相关系数 0.997–0.999。
- 仿真器相对真机偏保守的两处,**都没有改**(要重编 UE 插件并重启仿真器):桨盘面积在代码里按 π·D² 计(上游 AirSim 的写法,是真实盘面积的 4 倍);仿真载具 2.0 kg / 91 N(推重比 4.6 g),真机 1.067 kg / 69.4 N 限流(6.6 g)。真旋翼轴向爬升的推力损失没有实测数据,没有依据说其中哪一个值“对”。
- P12 第 9 节“推力标定属于仿真器一侧”的说法到此更正:是阻力,不是标定。

**2. 推力轴阻力前馈 `controller.axis_drag_coeff`**(默认 0;`AdvancedHybridController::set_axis_drag_coeff`):
- 推力指令的幅值加 `系数·v_up·|v_up|`,`v_up` 是自身速度(IMU 捷积,任务开始时清零)在**实测**机体上轴上的分量。只加在推力幅值上:姿态参考、各通道存下来的指令、助推逻辑都不动。有符号:沿上轴下沉时阻力向上,推力相应减小。系数非有限或非正即关;速度非有限时加量为 0。
- 系数是被控对象自己的:主 yaml 里是真机的,未辨识,取 0;任务脚本为仿真飞行写入 `SIM_AXIS_DRAG_COEFF = 0.0396`(任务脚本单测按被控对象的常数重算核对)。它属于“仿真器自身的值”,进了静态测试的白名单 `MISSION_WRITES`。
- 闭环质点仿真(单测第 9 节):带被控对象阻力时,前馈开的飞行与无阻力的飞行逐项相同;系数减半变慢,加倍过推(饱和 1.95 s)。
- 它只保证指令的加速度在满推力之内被交付。闭合速度高时阻力占掉大半推力,剩下的 10–20 m/s² 要同时供轴向推进和垂直指令,见第 4 节。

**3. 判定误记的修正**:
- 根因:任务脚本以约 15 Hz(60–90 ms)轮询真值距离,25–30 m/s 闭合时距离小于 1 m 的窗口只有 25–50 ms,两个采样点跨过最近点(例如 1.09 → 1.02 m,真值最小 0.26 m),采样最小值大于 1 m 就记成“脱靶(距离重新拉开)”。
- 任务脚本:判定前先用已记录的采样做三次插值求最近点(`interp_cpa`,原先只写进 report、不参与判定);插值最近点 ≤ 1 m 且小于采样最小值即判命中,日志写明来源(`interpolated` / `sampled`)。仿真器的碰撞记录只写进日志,不参与判定(已有单测钉住“碰撞记录不能单独推翻距离门限”)。90 架历史记录离线核对:插值最近点与 40 Hz 真值相差中位 0.05 m、最大 0.37 m;8 架被误记的全部纠正,没有把真脱靶判成命中。
- 批次脚本:任务判定不是命中、而真值最近点 ≤ 1 m 或气球记录了撞破时,按真值改记命中并写明证据(`hit_evidence`),汇总里注明“任务脚本记为…”。
- `test/relative_imm_ukf_topics_test.py`:节点订阅 `/fpv/attitude_increment`(`geometry_msgs/msg/Vector3Stamped`),测试清单里缺这一项,已补。

**4. 场景期望速度与试飞**(批处理脚本里验收、手持的 `--guidance-speed` 20 → 30;其余不变:卡扣、快速 60,用户、悬停 40。各批都在 `~/workspace/gimbal_window_validation_20261224/`):

| 批 | 臂 | 结论 |
|---|---|---|
| `precheck_ff`(4 架) | `ref`:前馈关。`ff30`:前馈开 + 地板 30 / 门 44,下限仍是 0.8 | `ff30` 的验收架水平速度 30.6 m/s,但低飞 0.84 m:末段推进 12.9 m/s²,推力轴压到 47–50°,推力顶到饱和,爬升率停在 12–14 m/s |
| `batch_ff` | `ff26`:前馈开,其余同 P12 的剖面(地板 26、下限 0.8) | 5 架里 1 架干净命中;3 架低飞 0.76–1.88 m,1 架横向偏 1.44 m。命中时水平速度 28.7–31.2 m/s,最后一秒有 42–83% 的时间推力顶在饱和。第一轮飞完即停 |
| `batch_ff` | `ff30s`:前馈开 + 地板 30 / 门 44 / 下限 0.9 | 21 / 21 撞球,除陡峭外无饱和;水平速度 23.0–28.5 m/s |
| `batch_final2` | `set`:写进 yaml 的剖面,不加覆盖 | 21 / 21 撞球,见下表 |
| `batch_final2` | `aim45`:`set` 加 `leso.aim_drop_m` 0.45(想把偏高的通过点居中) | 没有更好:用户场景 1 架脱靶 1.21 m,悬停 1 架因“桥重启后没有云台反馈”没有飞。未采用 |

下限 0.8 → 0.9 是前馈打开之后的必要改动:推进由 12.9 降到 7.4 m/s²,末段不再饱和。

`batch_final2` 的 `set` 臂(七场景各 3 架;水平速度取撞球前最后一个真值样本):

| 场景 | 撞球(真值) | 撞前脱靶中位 / 最大 | 命中时水平速度 | 到靶时间 | 最后一秒推力饱和(≥ 43 m/s²)的时间份额 |
|---|---|---|---|---|---|
| 验收 | 3/3 | 0.45 / 0.63 m | 24.7–27.3 m/s | 5.1 s | 0 |
| 手持 | 3/3 | 0.33 / 0.53 m | 25.5–27.4 m/s | 4.9–5.0 s | 0–0.16 |
| 卡扣 | 3/3 | 0.42 / 0.43 m | 26.5–28.1 m/s | 5.3–5.4 s | 0–0.10 |
| 快速无锁 | 3/3 | 0.42 / 0.44 m | 25.3–26.7 m/s | 5.0–5.1 s | 0 |
| 用户 | 3/3 | 0.45 / 0.46 m | 23.3–26.6 m/s | 4.8–5.1 s | 0 |
| 陡峭 | 3/3 | 0.35 / 0.43 m | 23.0–23.5 m/s | 5.3 s | 0.43–0.56 |
| 悬停交接 | 3/3 | 0.08 / 0.17 m | 24.8–26.6 m/s | 5.6 s | 0.17–0.28 |

同一剖面 30 分钟前在 `batch_ff` 里以运行时覆盖的方式飞过 21 架:全部撞球,撞前脱靶中位 0.22–0.56 m。与 P12 的最终批(没有前馈,验收、手近期望速度 20)相比:命中时水平速度 16.3–22.9 → 23.0–28.1 m/s,到靶时间 4.4–5.2 → 4.8–5.6 s;**带发射架场景的撞前脱靶中位由 0.11–0.19 m 升到 0.33–0.45 m**(偏高 0.1–0.4 m、偏向一侧 0.15–0.4 m),悬停交接由 0.71 m 降到 0.08 m。跟踪连续性:41 架任务段没有 COAST,重初始化只出现在悬停交接触发后的头 1 s。

“期望速度 30”是被控对象的上限而不是稳态:沿 30–35° 的视线爬升时阻力是 25–30 m/s²,到靶前 10 m 的闭合速度是 28–29 m/s;陡峭场景(仰角 50°)有 43–56% 的时间推力顶在饱和,水平速度 23 m/s。

**5. 验证**:`colcon test` 21 / 21。新增 `controller_axis_drag_test`,19 个变异体全部杀死(私有副本,`mutate_axis_drag.py`;“设置函数放过负系数”的变异体是等价的,律自己的 `> 0` 判断会把它关掉)。静态参数测试 28 个用例(新参数的声明默认值、转发、校验、前馈代码块、`[LESO-CFG]` 尾部的 `drg=`、白名单);任务脚本单测 208、批次脚本单测 64、气球目标单测 18;`relative_imm_ukf_topics_test` 4 / 4。

**6. 遗留**:
- 精度与速度的取舍见第 4 节。偏高和偏向一侧都是系统性偏置(方位一侧的偏置在提速前就有,量级相近)。要让被控对象在高速下自己分配推力,得给速度律加推力预算(按剩余推力限制推进),没有做。
- 仿真器的阻力模型和推重比没有动(第 1 节);真机的阻力系数没有辨识。(P14:桨盘面积公式已按上游改法修正、有效面积保留;真机系数先取 0.028,按几何算出的下界是 0.0193。)
- 前馈用的是地速,有风时应该是空速。
- `batch_final2` 里 `latch__set_r2` 撞球后 MISSION 没有按 dismiss 脉冲退出,载具 30 s 没有落地,被 `--no-return` 的收尾路径空中解锁(当晚带 `--no-return` 的 71 架里 1 架);`hover__aim45_r2` 因桥重启后没有云台反馈没有飞(42 架里 1 架)。
- 桥的两份 yaml 注释和日志文字“仅 raw 通道”已过时(力通道也过斜坡),apm_bridge 没有改。
- 新增的测试文件未入库;所有改动未提交;真机没有飞过。

### P14(2026-12-28):仿真器桨盘面积公式的修正(有效面积保留)与真机阻力系数按几何计算

**0. 用户要求**:“真机的阻力系数不方便辨识,能否通过几何尺寸计算获得;请重新仿真器中桨盘面积计算是否有问题,如有问题,请修正”

**1. 结论**
- **公式确实错了**。仿真器 `MultiRotorPhysicsBody::createDragVertices` 里 `propeller_area = π·D²` 是真实盘面积 π·D²/4 的 4 倍,`propeller_xsection = π·D·h` 是侧视矩形 D·h 的 π 倍。来源是 2017 年上游 AirSim 首版把存放直径的变量命名为 `propeller_radius`,之后的重命名只改了标识符。microsoft/AirSim 主线至今未改(issue #3444,2021 年起);Cosys-AirSim 上游 2026-11-10 的 bc657f4067(issue #126)改回真实面积,并把倍数显式化成两个参数 `rotor_disc_drag_factor`(默认 4)、`rotor_side_drag_factor`(默认 π),默认值下数值与旧代码逐位相同。
- **倍数不能去掉**。真实旋翼在轴向飞行中损失的推力远大于同尺寸实心盘的阻力,而仿真器的推力模型没有空速项,这个“面积偏大”恰好补上了它(下面的范围取自评审代理对各个模型的独立复算,证据目录 `review/physics/`):
  - UIUC 7×4 螺旋桨风洞数据(推力比随前进比下降,零推力在 J ≈ 0.64)按前进比映射到仿真器的转子(19338 rpm):轴向速度 20 / 25 / 30 m/s 时只剩约 57% / 42% / 26% 的静推力,等效系数 0.049 / 0.042 / 0.037。这是各模型里最悲观的:那条曲线是两叶桨在 6020 rpm 下测的,雷诺数更高、三叶桨都会让剩余推力再高 0.02–0.08。叶素-动量理论(零升角 −6°…0°,恒定转速)给出满油门下的损失 13–25 / 19–33 / 24–41 m/s²(每单位质量,2 kg),等效系数 0.027–0.063;理想旋翼(恒定功率)是损失的下界:14.9 / 18.0 / 20.8 m/s²,等效 0.023–0.037。
  - 仿真器现值 0.0396 在 20 / 25 / 30 m/s 对应损失 16 / 25 / 36 m/s²(剩余 65% / 46% / 22%),落在上述范围的 −30%…+40% 之内:同一量级,20 m/s 处略偏乐观。纯几何值 0.0103 只有 4 / 6 / 9 m/s²,比下界还低 2.2–3.6 倍。沿 35° 视线的稳态轴向速度现在是 31.6 m/s(真实转子的各种估算是 28–39),改成纯几何会变成 62 m/s。
  - 真机转子(HQ 7×4×3,油门限位,场地密度 1.036)加上台架电机模型(恒定油门下转速在 30 m/s 时升约 10%):损失 14–28 / 19–36 / 25–46 m/s²,等效系数 0.028–0.051;理想旋翼下界 0.029–0.042。纯几何值 0.0163(场地)比它低 1.8–2.6 倍。
  - 真机唯一可用的架次(2026-12-23,手持发射,沿推力轴 6–10 m/s、约 8300 rpm):实测比力是同转速静推力的 0.84 ± 0.06 倍(台架基准),等效系数约 0.026–0.037;纯几何值在那里是 0.0163,即实测是它的 1.6–2.3 倍。这一点偏向“损失较小”的那几个模型,但够不到 15–30 m/s。
  - 这个常数对应的是满油门、15–30 m/s 的末段;低油门、低速时真实旋翼损失的推力比例更大(悬停转速下 5–10 m/s 时等效 0.05–0.13),仿真器在那里偏乐观。上游注释里“induced/momentum drag”的叫法并不准确(有动力的旋翼没有净的动量阻力,损失来自恒定功率下推力随轴向速度下降),结论不受影响。
- 仿真器里的气球(SimpleFlightQuadXParams)共用这段代码,改成纯几何也会把它的下落末速从 8.5 m/s 改成 16.4 m/s,它的轨道与就位逻辑是按现值调的。
- **所以修正的是公式,不是数值**:cosys_airsim 按上游的形式移植(见第 2 节),仿真器载具的 0.0396、上一节的全部飞行结果都不变。要纯几何阻力,把 `BetaFlightParams` 里的两个系数改成 1 即可,但任务脚本的系数要随之改为 0.0103,导引参数要全部重飞。
- 上一节第 1 节“仿真器相对真机偏保守的两处”里的第一处到此撤回:桨盘面积按 4 倍计不是偏保守,是与真实旋翼的推力损失同一量级;推重比(仿真 4.6 g,真机 6.6 g)那一处仍在。
- 这个决定经过一个专门的“反驳者”评审(试图推翻“保留系数”,结论:量级上成立,附上面三条定量修正:风洞曲线偏悲观、恒定油门下转速会上升、单一常数只在末段吻合)。

**2. 仿真器侧的改动**(cosys_airsim,未提交;脚本化的编辑在证据目录的 `apply_disc_fix.py`):
- `MultiRotorParams.hpp`:新增 `rotor_disc_drag_factor = 4.0f`、`rotor_side_drag_factor = M_PIf`(上游原文,保留 CRLF)。
- `MultiRotorPhysicsBody.hpp`:桨盘按真实面积 π·D²/4、侧面按 D·h 计,各乘以上述系数;三个轴向的阻力因子收拢成一个公开静态函数 `dragFactorUnit(params, rotor_count)`,`createDragVertices` 和两个单测替身(`FastPhysicsPostStrikeTest`、`FastPhysicsSoftTargetTest`)都调它,不再各抄一份。
- `BetaFlightParams.hpp`:显式写出两个系数取默认值,并注明为什么保留。
- 新增主机单测 `AirLibUnitTests/FastPhysicsDragTest.hpp`(`--drag`):面积、调参时的系数(钉住 0.065241 / 0.0067995 N/(m/s)²)、纯几何系数(0.016825 / 0.0043245)、机体的六个阻力面、发动机在五种工况下的减速(沿推力轴 25 m/s 爬升 24.975 m/s²、下沉同值反向、沿 x 轴 20 m/s 1.666、倾斜 40° 时阻力只沿机体轴、纯几何时 6.441 / 1.0595)、气球载具取默认值(0.109930);`BetaFlightParamsTest` 钉住载具的阻力因子;`docs/betaflight_sitl.md`、`docs/flight_controller.md` 补充说明。
- 三份头文件副本(根目录 AirLib、`Unreal/Plugins/AirSim/Source/AirLib/include`、`Unreal/Environments/Blocks/Plugins/AirSim/Source/AirLib/include`)已同步,Blocks 插件已重编(`libUnrealEditor-AirSim.so`,md5 d425eceb… → 268bc44f…;反汇编可见 `π·D·D × 0.25 × 系数`)。

**3. 真机的系数按几何计算**(`config/relative_imm_ukf_params.yaml`:`controller.axis_drag_coeff` 0 → 0.0193):
- 公式就是仿真器的阻力模型:`k = (S_顶 + n·S_盘) × (1.3/4)/2 × ρ / m`,`S_盘 = π·D²/4`。代入 HQ 7×4×3(D = 0.1778 m)、4 个转子、机体顶面积 0.065 × 0.065 m(真机机架尺寸没有文档,用仿真器的机身体积箱代替,只占面积的 4%)、海平面空气密度 1.225、质量 1.067 kg(桥的 `custom_link_parameters.yaml`):**0.0193 (m/s²)/(m/s)²**。场地密度(12-23:1.036)下是 0.0163;机体顶面积取 0.04 m² 时是 0.0260。
- 这是**下界**:只算了实心盘的阻力,没有算旋转的桨在轴向飞行中多损失的那部分。前馈取不大于真值的数是安全的方向(补偿不足由速度律的反馈补;补偿过量会让载具沿机轴持续加速)。按第 1 节的估算,真机在 20–30 m/s 的等效系数可能是它的 2–3 倍,所以真机上前馈之后速度仍会低于需求。
- 静态测试(`test_axis_drag_coeff`)用同一公式复算两个值:真机 0.0193(盘面积 ×1)、仿真器 0.0396(盘面积 ×4、2 kg,允许 1%)。
- 任务脚本写进仿真飞行的仍是 0.0396(注释改成了新的公式表述;任务脚本单测按“盘面积 ×4”复算)。

**3a. 用户决定(同日):先写 0.028,并在注释里说明**(`controller.axis_drag_coeff`:0.0193 → 0.028):
- 0.028 是末段(满油门、沿轴 20–30 m/s)估计范围的最低值:评审把叶素-动量理论与台架电机模型合在一起(恒定油门、场地密度 1.036)得到 0.028–0.051、中位 0.034–0.040;12-23 那架次按指令推力参照的实测值是 0.0287。它高于纯几何下界 0.0193(海平面)/ 0.0163(场地),不高于任何一个模型给出的最低值。
- 取最低值而不取中位的理由不变:系数高于真损失会过推力(载具沿机轴加速得比指令快),低于真损失只是让速度律的反馈多补一些。按这个值,真机末段前馈之后仍欠 0–9(20 m/s)到 0–21 m/s²(30 m/s)(取模型范围的另一端),闭合速度仍会低于 30 m/s。
- 静态测试钉住三件事:剖面里就是 0.028、它高于按公式算出的下界、它低于仿真器的 0.0396。注释只写取值的含义和为什么取低端(不带日期与架次统计)。

**4. 验证**
- 主机单测:`--drag`、`--betaflight-params`、`--friction`、`--post-strike`、`--soft-target`、`--attitude-gyro` 全部通过;无参数运行时的 `Sun azimuth is not correct` 是旧二进制上就有的(与时间有关),未改。
- 变异检验(私有副本,`mutate_disc_area.py`):23 个变异体杀死 22 个。评审先找出五个漏网的(四个侧面的 x/y 因子对调——BetaFlight 的机体箱在 x、y 上是正方形;`createDragVertices` 把桨数写死成 4;桨盘系数当成 1/4 的开关;负系数取绝对值;盘面积用双精度算再转单精度),`--drag` 补了四节(桨数 0 / 6、系数 0 / 2 / −2、机体箱 0.065 × 0.080 m 的六旋翼、默认系数的逐位钉子)之后全部杀死。仍存活的那个只是参数测试里一条与 `--drag` 重复的断言。
- 重编后的仿真器上飞确认批(`batch_confirm`,只用剖面,七场景各 3 架,`--no-return`):20 / 21 撞球,唯一失败是悬停交接的跟踪器垃圾框(指向误差中位 11.8°、重初始化 3 次),与上一节同类。带发射架场景命中时水平速度 20.1–25.8 m/s,撞前脱靶中位 0.27–0.47 m,与 `batch_final2` 同一水平。确认批飞在 md5 268bc44f… 的插件上;之后只改了注释,最终构建(md5 c47e46e1…,完整日志 `ubt_build_output_final.txt`:两次编译加一次链接)的 `.text` 与 `.rodata` 与它逐字节相同。
- 阻力拟合(全速率记录,25,337 个样本):`az = −0.53 + 1.031 × 指令 − 0.0402·v_up²`;按速度分箱,(指令 − 实测)与 0.03996·v_up² 逐箱吻合(10–15 m/s:6.23 对 6.15;20–25:19.45 对 19.81)。修正前是 0.0391。被控对象没有变。
- drone_interceptor:静态测试 28、`colcon test` 21 / 21;任务脚本单测 208、批次脚本 64、气球目标 18。

**5. 评审**(三个只读代理各看一面——代码与上游的一致性、试图推翻“保留系数”的反驳者、测试充分性——再加一个核实代理,19 条发现全部核实):
- 物理:结论在量级上成立;修正意见是第 1 节写进去的三条(风洞曲线是各模型里最悲观的、恒定油门下转速会升、单一常数只在满油门末段吻合)。
- 代码:与上游 bc657f4067 逐字一致(`MultiRotorParams.hpp` 新增的 8 行含 CRLF),默认系数下两个载具的因子与旧代码逐位相同(float32 模型和编译探针都验过);没有别的行为变化。
- 测试:先找出三个漏网的变异体,`--drag` 补了四节之后连同评审自己找到的两个全部杀死;`--drag` 现在还钉住第二步(阻力取半步平均速度处的值)、沿 y 轴与斜向的运动、系数为 0 和负数时的行为、默认系数的逐位结果。

**6. 遗留**
- 真机系数 0.028 是估计值,没有辨识。它取在各模型的最低值上,但“最低”也只是模型说的:若真损失在某些工况下比它还低(恒定油门下电机能多出力时,30 m/s 附近的模型值已接近 0.028),前馈会略为过量,由速度律的刹车和垂直通道承担。要定准,需要一次沿推力轴 20–30 m/s 的直线冲刺记录(指令、IMU、转速、气压)。
- 真机的速度需求:HQ 7×4×3 在油门限位的转速下,轴向 25–30 m/s 时推力只剩三成到一成(按风洞数据映射),沿 30–35° 视线未必能交付 30 m/s 的闭合速度。剖面里的地板 30 是按仿真器验证的,真机首飞前要定一个更低的期望速度。
- 仿真器的推重比仍低于真机(4.6 g 对 6.6 g)。
- 仿真器载具的阻力因子是“上游默认值 + 一段实测吻合”,不是从转子数据辨识出来的;若以后要按前进比建推力损失模型,应替换这段等效阻力而不是在它之上再叠加。上游注释里“induced/momentum drag”的说法不准确,按上游原文保留,没有改。
- 两个单测替身(`FastPhysicsPostStrikeTest`、`FastPhysicsSoftTargetTest`)已经调用 `dragFactorUnit`,但六个阻力面的那几行仍各抄一份;`drone_interceptor/tools/airsim_diag/poststrike/blowup/` 里被 git 忽略的旧诊断副本还是旧公式(默认系数下数值相同)。
- `AirLibUnitTests` 不带参数的默认运行在 `Sun azimuth is not correct` 上中止(改动之前就如此,与时间有关),所以 `--drag`、`--betaflight-params` 等开关要单独跑。
- cosys_airsim 里被 git 忽略的 `ros2/build/airsim_ros_pkgs`(2026-04 的旧 ROS2 封装构建)是按旧的 `Params` 布局编的;没有东西用到它,要用得重编。
- cosys_airsim 的改动未提交(`FastPhysicsDragTest.hpp` 是新文件);本包与 betaflight 任务脚本的改动未提交;真机没有飞过。

### P15(2026-12-28/29):单后端化——删除 imm_ukf 后端、relative IMM-UKF 估计器与旧尺寸 Kalman 滤波,节点改名

**0. 用户决定**:节点只保留 leso 这一个导引;删掉过时的第二后端(`guidance.backend: imm_ukf`)和只供它、估计器或旧滤波用的参数;节点、launch 文件、参数剖面与测试改名;雷达中段保留为不需要估计器的缩减版;旧的尺寸 Kalman 膨胀率滤波(`EtaFilter`)一并删除。改动都在私有副本里做,未提交。

**1. 删除了什么**
- **估计器与第二后端**:`src/relative_imm_ukf.h`;`guidance.backend` 开关与 `imm_ukf` 后端,以及只供它们运行的路径(目标轴向速度前馈、逐像素图像限速、像素门限、观测性抖振、近距横向衰减、估计器到雷达的宽度交接 `fuse_radar` / `lock_width` / `width_reanchor_*`)。节点里没有目标相对状态的估计器了。
- **41 个节点声明参数**(196 → 155;只数标量类型是 194 → 153,另两个向量参数 `camera.intrinsics`、`imu_bias` 不动),分组如下:
  - `guidance.backend`;`estimation.w_guess`、`estimation.freeze_width`、`estimation.vel_smooth_tc`;`perception.bbox_size_std_dev`;
  - `controller.N`、`terminal_brake_range`、`lateral_decay_floor`、`lateral_decay_start`、`target_axial_feedforward_limit`、`visual_speed_gain`、`terminal_speed_bbox_threshold`、`dither_amp`、`dither_freq`、`dither_min_range`、`dither_max_bbox`、`dither_radar_range`;
  - `leso.eta_estimator`、`eta_q`、`eta_sigma_frac`、`eta_r_floor`、`eta_gain_cap`;
  - 雷达融合 19 个:`radar.pos_std`、`vel_std`、`max_range`、`handover_max_range`、`width_min`、`width_max`、`vel_aid_after_lock`、`vel_aid_std`、`width_window`、`width_min_bbox`、`width_scale`、`bbox_range_ratio` 和七个 `radar.width_reanchor_*`。
  - 其中 39 个是旧主剖面的键;`leso.eta_estimator` 与 `controller.dither_radar_range` 只以声明默认值存在,三份剖面里都没有(`leso.eta_estimator` 的声明默认值 `slope` 一直是实际运行的那个)。
- **旧尺寸 Kalman 滤波**:`leso::EtaFilter`、选它的 `leso.eta_estimator` 与 `leso.eta_q/eta_sigma_frac/eta_r_floor/eta_gain_cap`、`LesoOutput::eta_legacy`;节点里只有 `EtaSlopeEstimator`。
- **剖面键**:三份剖面里都不再有上面这些键;此外去掉两个节点从来不声明的旧键:`perception.bbox_pos_std_dev`(三份都有)和 `physics.drag_coeff`(旧主剖面与台架有;只留在 `config/harness_params.yaml`,ROS2 仿真的被控对象读它)。
  - 键数主 172 → 131、harness 149 → 110、台架 113 → 77,保留下来的键取值全不变;`config/interceptor_params.yaml` 的注释同步。
- **Python 镜像与场景**:`prototype/sim_test_relative_imm_ukf.py` 连同 `target_ekf.py`、`exp_filter.py`、`camera_model.py`;harness 的 `wrong_w` 场景(`prototype/ros2_sim_node.py` 的 `SCENARIOS`、`run_all_scenarios.sh`);汇总标签 `Dither ...` 改为 `Lateral |v_lat| mean (true r<15m)` / `Lateral 0.2-0.4Hz frac (true r<15m)`。

**2. 改名与新接线**
- 节点 `interceptor_node`(`src/interceptor_node.{h,cpp}`,类 `InterceptorNode`,ROS 节点与可执行同名,就绪行 `Interceptor node ready`);launch `launch/launch_interceptor.py`;主剖面 `config/interceptor_params.yaml`(yaml 键 `interceptor_node:`);话题测试 `test/interceptor_topics_test.py`。launch 参数为 `parameters`、`use_simulation`、`use_radar`、`radar_reintercept_enable`、`extra_params`。
- betaflight 的 `src/test/sitl/airsim_intercept_mission.py` 用 `launch_interceptor.py`(`use_simulation:=False use_radar:=False parameters:=<写好的剖面>`)起节点,等 `Interceptor node ready`,从 `interceptor_node:` 读剖面,写九个仿真值(相机三键、`imu_bias`、`controller.v_des`、`controller.axis_drag_coeff`、`leso.debug_topic`、`leso.aim_drop_m`、脚本化悬停交接的 `controller.standing_start`)并去掉 `camera.intrinsics`;`airsim_scenario_batch.py` 认 `interceptor_node`,并保留旧名 `interceptor_node_relative_imm_ukf` 以识别残留进程。
- **视觉门**:`vision_initialized_` 与 `vision_mtx_` 取代 `estimator_->initialized` 与 `estimator_mtx_`;第一帧可用框(或第一帧雷达修正)开门,任务起点关门;开门的那个框同时武装终端段(`had_terminal_attempt_`)。
- **距离为 0 的规则**(12-28 加入,12-29 收窄):观测器把尺度无关距离钳在 0 而 `range_valid` 仍为真(`leso_guidance.h` 里 `range_sf_ = std::max(d_hat - range_closed_, 0.0)`)。导引状态块里节点自己的距离规则照读原值——`range_valid_guid = lout.range_valid`,`range_guid` 是尺度无关距离或 `kRangeUnknown`;0 小于 `controller.capture_range`,捕获锁存照常接住,重开检测、`min_vision_range_` 和 COAST 的最后有效距离也照读。只有控制器拿不到这个 0:`range_known_ctrl = range_valid_guid && range_guid > 0.0`,`r_ctrl` 在距离为正时就是 `r_guid`,否则是沿视线的 `kRangeUnknown`。这是节点侧唯一的行为改动。控制器的终端到达律除以距离,前向速度输入超过 1 m/s 时在 0 上抛未捕获的 `std::invalid_argument`:删除前的节点在 ROS harness 的 69 架里有 3 架因此死掉,12-28 的新节点在 `radar_reintercept` 上 3 架里 2 架。
  - 雷达关闭时这条规则不改任何指令:有效的缓存意味着 `had_terminal_attempt_`(纯视觉路径在第一帧就武装捕获),捕获锁存在控制器被调用之前接住 0 距离。删除前的节点也是这样锁定捕获的(12-28 上午它的一架悬停里,`[LESO] … R=0.0` 的下一拍就是 `CAPTURE … range=0.0m`)。
  - 0 距离只在雷达开启、捕获锁不上的两个状态到得了控制器:视觉交接前(雷达修正打开了视觉门,过门的框在喂观测器)和再拦截(它清掉 `had_terminal_attempt_`)。此前节点在这里死掉,现在控制器按无距离律(中段的那一套)继续飞。
  - 12-28 的第一版把 0 也从节点的捕获条件里拿掉了(`range_valid_guid = lout.range_valid && lout.range_sf > 0.0`),会改掉视觉路径上的行为;验收复查发现,12-29 收窄成现在的形式。
- **接口收缩**:`LesoInput` 没有 `backend` 字段(`range_valid` 默认 `false`);`LesoStack::visionUpdate` 去掉 `fx` 参数;`LesoOutput::eta_legacy` 删除;调试数组保持 90 个位置,下标 34–40 与 75 按设计为 NaN。调试数组的 31..33 是 `r_ctrl`(交给控制器的相对矢量),53 是节点自己读的距离(钳到 0 时就是 0)。
- **雷达中段缩减版**(`process_radar` 等):一对量测作差、按量测相对速度外推到当前、在线相机-雷达方位差;只做不需要估计器的几件事——视觉丢失时把雷达视线与角率(EMA 0.3)填进导引缓存、锁定前对框做方位门控 `bbox_matches_radar`、`handover_frames` 帧且跨 `lock_min_duration` 的视觉交接(`vision_delivering`)、本机速度的慢速修正(`own_vel_aiding`),以及再拦截。导引的距离从来不是雷达的;雷达参数剩 19 个。缩减后的中段不再完成再拦截(见 §3)。
- **新测试 `guidance_chain_test`**(`test/guidance_chain_test.cpp` + `test/guidance_chain_golden.h`):观测器栈与控制器在五个合成交战上逐位对照,在一个小型确定性被控对象上闭环运行,经测试里逐拍复述的节点 leso 接线(`bbox_callback` 的 leso 路径;控制节拍到调用控制器为止,含导引状态块和捕获锁存的第一个触发)。不复述终端丢框的 COAST/LEVELHOLD、冻结指令、越过与重开两个捕获触发、刹车保持、`ctrl_coeff_` 和任务状态机——那部分在 `interceptor_node.cpp` 里靠逐块对照(§3 的源码差分)。五个交战:`latch`(发射架起飞,0.45 s 加速度计脱扣、捷联姿态、50 m 高 5 m 轨道 2.5 m/s)、`standing`(悬停交接静止起步)、`airborne`(触发时在动、节点不知本机速度、级联高度跟踪、20 m 轨道 4 m/s)、`features`(SFT、扰动前馈、APN 偏置、偏航前馈、cos² 天顶守卫开,沿视线分量关,60° 发射对 8 m/s 轨道)、`dropout`(无隔离期、无从静止律、闭合速度来自观测器、1 s 没框与跟踪器重初始化、FC 姿态);3386 项检查。
  - 表是 2026-12-28 从提交 `2f012bd`(最后一个带第二后端的源码)录的,12-29 从同一提交重录:第一版把 `leso.N_low` 留在结构体默认值 4.5(剖面里是 4.0),哈希的基准常数少写了一位。现行哈希(latch / standing / airborne / features / dropout):`0x2f83cdcd2b049a30`、`0x5079a9b921015439`、`0x814ac1fbf57df8d2`、`0x715e988552e9573c`、`0xa9e3bd586061e272`。
  - 变异检验(12-29 在最终源码上重做,日志在验收证据目录):`kQuarantineN` +1e-12、远场权限斜坡 +1e-10、隔离限速 ×(1+1e-7)、高低通道的竖直分量 ×(1+1e-7)、`range_known` 恒真,全部失败;唯一存活的是交换乘法顺序的 `att_lat * att_bank`(等价)。五个交战都到不了 0 距离(逼近的四个里捕获在 0.5 m 先接住;`airborne` 的尺度无关距离最小 69 m,真实距离 31 m),复述里那条规则本身由 `controller_scale_free_test` 第 8 节和静态测试负责。
  - **差分模糊**(同一套复述;10,000 个随机种子加 3 个照录下的失败形态,随机的几何、起步方式和可选项,注入断框与重初始化、框中心跳走、尺寸异常、帧抖动、仰角掉到地平线):两套源码 10,003 架输出逐字节相同。12-28 那一轮的 7 个单行变异里 6 个被模糊检出(59–10,003 架),第七个是复述里当时没有的规则。
  - **同一套模糊换成飞行参数**(仿真相机 1536×960 / 72°、`controller.axis_drag_coeff` 0.0396、零偏置;其余控制器设置本来就等于飞行剖面):5 个交战的哈希两套源码相同,10,003 架输出逐字节相同。
  - **去掉捕获锁存**(交接前与再拦截的状态),同一批种子:删除前的形式 6,338/10,003 架抛 `invalid terminal arrival geometry`;落地的规则 0 架,单独套在删除前的源码上也是 0 架,并且两者逐架相同。没抛的 3,665 架里 3,461 架与旧形式相同、204 架不同(前向速度输入不超过 1 m/s:旧形式让控制器读 0 距离,新规则给“没有距离”)。
  - **删除前的节点自身**(带捕获)对最终源码:10,003 架逐架相同。
- `controller_rail_exit_test` 只保留观测器栈金表(`0x48e477f1c1cdb4f3`,5400 个值,未变)与从静止律的测试;旧后端横向律的两张表(`kAirborne`、`kHeldBoost`)删除。静态测试 28 → 35 个用例(P15 的 33 个:剖面不含已删键、改名、视觉门、雷达不带距离、调试数组位置;2026-12-29 加了两条:距离为 0 是节点的捕获、到不了控制器,harness 读的剖面键)。

**3. 验证**(2026-12-29 的最终源码与最终节点,除非另注;证据在 `~/workspace/intercept_accept_20261228_leso_only/README.md`)

- **源码差分**(`2f012bd` 对工作区,逐块):leso 路径上输入→指令的映射相同,唯一例外是上面那条规则;删掉的机制在这条路径可达的状态里都是死的。
- `ctest` 22 / 22(原 21 个加 `guidance_chain_test`);`leso_params_consistency_test.py` 35 个用例;话题测试 `interceptor_topics_test.py` 6 / 6(手动跑,不在 `ctest` 里);节点启动冒烟测试在主、harness、台架三份剖面上各通过一次;betaflight 任务脚本单测 209 个、批次脚本单测 64 个。
- **ROS harness 对比**(12-28;基线节点跑在 `guidance.backend=leso` 上对新节点,每场景 3 架;两臂都跑在冻结的 `config/harness_params.yaml` 上)。视觉场景都在噪声内:
  - nominal、crossing、maneuvering、dropout、orbit_5、dive 都是 3/3 → 3/3;noise 1/3 → 2/3;orbit_8 0/3 → 0/3;
  - terminal_v10/v15/v15_cross/v20 命中数与接敌时间相同(时间差 ≤ 0.01 s);rig_90_sweep/rig_pitch_sweep 两臂都 0/3。
  - 冻结剖面里 `controller.axial_along_los`、`controller.axis_drag_coeff`、`controller.visual_speed_slope` 都没设(即声明默认值 0),坡度削减是 20/45 而不是飞行剖面的 45/60,这些律由 AirSim 的交错 A/B 和换成飞行参数的差分模糊覆盖。把飞行剖面直接喂给 harness 不成立:它的被控对象是线性阻力(`0.1125·v`,没有推力上限),飞行剖面的速度律让载具跑到几百 m/s,同一个节点同一场景两架的结果都不同。
- **雷达场景有差别,是预期之内的**(中段按无估计器重写):
  - radar_close 3/3 → 3/3;radar_far 2/3 → 3/3;radar_maneuver 1/3 → 1/3;radar_overbound 0/3 → 1/3;
  - radar_only 1/3 → 0/3;radar_falsepos 0/3 → 0/3(最小距离中位 2.09 → 26.08 m,雷达方位路径变了);radar_relay 0/3 → 0/3;
  - radar_reintercept 3/3 → 0/3(旧节点靠旧估计器融合的中段在旧 relay 上 3/3 命中,缩减后的 relay 不行;首批 2/3 崩溃由上面的距离规则修掉,重跑 0/3 不再崩,最小距离 5.8–16.6 m)。
  - 基线那 3 架未命中其实是崩溃(`radar_far_2`、`radar_maneuver_1`、`radar_falsepos_1`,同一种未捕获的异常)。12-29 的最终节点在 `radar_reintercept` 上 3 架 0 崩溃,都不命中,终点离目标 202 / 448 / 1374 m。
- **AirSim 六场景批**(带返航;`betaflight/src/test/sitl/airsim_scenario_batch.py`):
  - 12-29 代码定版的二进制(与最终源码只差注释;用户场景 A/B 飞的是重编后的最终二进制):18/18 命中、18/18 返航。验收 3/3(命中架撞前脱靶的中位/最大 0.36/0.39 m)、手持 3/3(0.42/0.42)、卡扣 3/3(0.45/0.54)、快速无锁 3/3(0.44/0.47)、悬停交接 3/3(0.37/0.40)、用户 3/3(0.58/0.64)。按批处理脚本的判据 5/6 通过:用户场景的撞前脱靶中位 0.58 m 超过 0.50 m。
  - 12-28 第一版二进制:16/18 命中、18/18 返航;悬停交接 1/3,两架脱靶都是跟踪器先把框跟到别的物体上。
- **AirSim 交错 A/B**(同一台仿真器上两臂背靠背交替,带 `--no-return`;旧节点是 `2f012bd`):
  - 悬停交接(12-28,第一版二进制):新 8/10(命中架撞前脱靶中位 0.31 m)对旧 10/11(0.35 m),Fisher 精确检验 p = 0.59;A/B 里两臂的 3 个非命中架(`new_r2`、`new_r4`、`base_r10`)连同 `batch1` 的两架,全是跟踪器所致(框跳到别的物体上,或交接瞬间丢目标)。命中架到靶时刻中位 6.07 对 6.07 s(旧节点不含冒烟架);同序号、两臂都命中的 7 对里撞前脱靶新−旧中位 −0.06 m(p = 0.44)。
  - 用户场景(12-29,最终二进制):新 10/10(中位 0.47 m)对旧 9/10(0.45 m);同序号、两臂都命中的 9 对里新−旧的中位 +0.01 m、均值 +0.05 m(配对符号翻转检验 p = 0.53,两样本精确置换检验 p = 0.60)。旧节点那一架脱靶时跟踪是连续的。
  - 用户场景的撞前脱靶在现行参数下就贴着 0.50 m:旧节点此前几批命中架的撞前脱靶中位是 0.38–0.51 m(12-25 `gimbal_window_validation_20261224/batch_ff` 的 `ff30s` 臂 0.51 m、`batch_final2` 的 `set` 臂 0.45 m,12-28 上午 `prop_disc_area_20261228/batch_confirm` 的 `set` 臂 0.38 m;同日更早的 `batch_final` 还是提速前的剖面,26/34/0.8)。
- 旧节点近十天的悬停交接(`analysis/audit/A3_history/report.md`,在验收证据目录):88 架,64 命中;11 架交战中被跟踪器带丢,4 架交接时无目标,8 架是跟踪连续的 0.8–2.2 m 擦过。

**4. 遗留**

- **雷达中段**只在 ROS harness 上跑过(AirSim 的任务脚本写死 `use_radar:=False`,真机没有开过)。缩减后不再完成再拦截:`radar_reintercept` 0/3(原 3/3),`radar_only` 0/3(原 1/3);距离为 0 时按无距离律继续飞。`radar.reintercept_enable` 保留、关掉还是连同代码一起删掉,待定。
- `leso.aim_drop_m` 的下移在观测器距离为 0 时会喂给观测器一个坏方位(`atan2(0, 0)`、`asin(-1)`)。删除前后相同;只在雷达路径上、捕获之后到得了,重新再拦截会接着用坏掉的观测器。没有改。
- 悬停交接的命中率受跟踪器限制,用户场景的撞前脱靶贴着判据。两者都不是这次改动引入的,也没有在这次改动里处理。
- `config/harness_params.yaml` 与 `config/bench_rig_params.yaml` 仍冻结为旧副本:只删掉了上面这些已删除的键,值不变,也没有补之后新增的 `leso.*` 键。
- 记录上的缺口:任务脚本不记录节点二进制的路径或哈希;`/fpv/leso/debug` 没有落盘(日志里只有 10 Hz 的 `ctrl` 和 5 Hz 的 `[LESO]`);话题测试没进 `ctest`。
- 改动都未提交;真机没有飞。

### P16(2026-12-29):按 SO(3) 几何解耦规范的审计、相机方位保持及其执行分配的实飞对照

**0. 用户要求**:“请根据半捷联四旋翼拦截机SO(3)几何解耦控制开发实现文档,优化现在的drone_interceptor项目,实现半捷联(Pitch 单轴云台)四旋翼拦截机在高速、大倾角机动下的 PN + IBVS + SO(3) 几何姿态控制 闭环,彻底消除大倾角下的横航向耦合(Roll/Yaw 串扰)与视觉测量混叠,提升命中率和可靠性”。规范是 `doc/so3_decoupled_control_spec.md`(未入库,原文未动)。证据目录 `~/workspace/so3_decoupled_20261229/`(`README.md` 是导航)。完整论述在 `doc/so3_decoupled_implementation.md`;这里是摘要和飞行结果。

**1. 规范对照**(实现文档 §1)
- 规范的坐标与 SO(3) 代数在节点的 ENU/FLU 约定下自洽;它的测量端去旋转、时间同步、3D-PN、“飞控不重复混控”节点里已经实现(形式更强);它的协调偏航前馈 `R^T[0,0,ψ̇]` 就是现行两通道律的每个航向项。
- 不适用于本机的三项:以机体偏航为基准的 `λ_az`(带坡度时相机方位偏离机体偏航 14–50°)、全姿态 `e_R` 的绕推力轴扭转项、1.5 rad/s 的偏航预算(2026-12-16 已 A/B)。把规范 `step()` 逐字转写后跑它自己的 Test 2:机头过冲 42.9°、推力轴偏 7.7°,不满足它自己的 5° 判据——`R_d` 的构造让 `e_R` 项与前馈互相对拉。§7.2 的 `atan2(−R01, R11)` 带滚转时偏最多 59°。一位没有看过任何已有结论的工程师独立得出同一结论。
- 现行两通道律已经是几何律:推力轴走 S² 测地旋转,航向是世界竖直方向的旋转并经 `R^T` 映射到机体(对机体 z 的 0.15 rad/s 限幅不动推力轴:`ḃ3 = R[q, −p, 0]`)。

**2. 本机的耦合机理**(实现文档 §2)
- 俯仰单轴云台的相机方位由机体携带。倾斜通道自身的旋转(压坡、带坡度的俯仰)经俯仰关节让相机方位以 `s = λ̇_c(ω_tilt)` 摆动,跟踪器的框滞后图像运动,滞后的视线角以虚假视线率进入观测器。公式(`cameraAzimuthRate`,即隔离期 `yaw_roll_comp` 的算术)代数精确,但关节项的正则化让它带坡度时偏低(关节权限约 0.75 时最多约 10%,推力轴附近更多);用实测机体角速率代入,预测的相机方位率与实测的相关系数 0.89–0.96。
- 隔离期里已有补偿(`launch.yaw_rate_max`),观测器接管之后没有:验收场景中段光轴 5–11°,用户场景接管后方位误差 10–28°(横向机动以约 1 rad/s 把相机方位往回拖,航向环顶在 0.15 rad/s 限幅;任务脚本的中止线是 27.4°)。
- “彻底消除”不成立:相机离推力轴 0–45°,能转动相机方位的机体旋转只有绕世界竖直(1:1,但推力矢量的方位跟着转)和绕推力轴(不动推力轴,但相机只在离轴时跟得上:灵敏度 `g = cos ε / cos(ε − θ)`,实测 0.45–0.92;并滚转图像)两种,保持指向只能拿横向权限或图像滚转来换。
- 更正:P9 里“仿真里相机的偏航是世界稳定的”不成立——仿真桥的 MISSION 路径只提取俯仰关节角并重建成纯关节旋转,相机方位随机体的滚转和偏航,与真机同一机理(那里已加旁注)。

**3. 实现**(实现文档 §3;默认全 0,关闭路径与改动前逐位相同)
- `controller.yaw_hold_rate_max`(预算,rad/s)、`controller.yaw_hold_twist_frac`(放到绕推力轴旋转上的份额)、`controller.lateral_rate_max`(观测器接管后横向倾角参考的限速)。观测器接管后:先绕推力轴 `k = clamp(−frac·s·g/(g² + 0.25²), ±B)`,剩余的摆动走世界竖直方向,预算 `(1 − frac)·B`,预算内全补偿、超出预算线性退让到 3 倍处归零;并入在航向误差律取完 0.15 限幅之后,机体 z 限幅只多出预算。输入是指令形式的倾斜旋转,相机轴取最新云台样本。
- 代码:`src/advanced_hybrid_controller.h`(`cameraAzimuthRate()`、成员与 setter、`compute_control` 的保持块与返回处、横向限速两行)、`src/interceptor_node.cpp`(声明、转发、`[LESO-CFG]` 的 `hold=`、10 Hz `hold` 日志行)、`config/interceptor_params.yaml`(三个键,0.0)。隔离期的四行与推力线不动。
- 过程中改过两次:(a) 世界竖直部分第一版是硬钳位——冒烟架里末段摆动 2–3 rad/s 时与横向机动正反馈(光轴 24°,撞前脱靶 0.70/0.98 m),改为退让;(b) 绕推力轴的部分第一版把世界向量 `z_meas × k` 加进了机体角速率(读成机体速率是一次 `k·sin(tilt)` 的俯仰类转动,会动推力轴),单测代理抓到,改为机体 z,静态钉子拒绝世界向量形式。第一波 A/B 的扭转两臂因此作废。

**4. 测试**(实现文档 §4)
- 新增 `controller_camera_hold_test`(12 项;评审后补了精确关节速率下的中心差分、退让终点、两个部分都乘渐隐、份额 0.5 时的两个预算、机体 z 限幅与 p/q 重钳、关节速率钳位的尺度)、静态 `test_camera_hold_settings`、`attitude_decoupling_bench`(闭环台架 + law-on 金表 `attitude_decoupling_golden.h`)、`so3_spec_reference_test`(规范参考实现、规范 Test 2 对照、飞行律尾部与 `compute_control` 逐位一致)、`derotation_shake_test`(规范 Test 1)。`guidance_chain_test.cpp` 只做了带默认值的加法扩展,五张金表不变。
- 规范 Test 1:节点去旋转路径在滚转 ±41°/±28°、俯仰 ±30° 下 p90 0.063–0.097°,时间偏移 0 ms;反向对照(最新位姿 11.6°/23.1°,戳偏 15 ms 在 400°/s 下 4.3°)全部不通过。
- 规范 Test 2 对照表(相机离推力轴 30°):飞行律无保持 3 s 内不收敛、积分误差 41.3°·s;绕世界竖直(预算 1.0)0.76 s、10.5、推力轴偏离 18.1°(无保持 14.3°);绕推力轴(预算 1.0/2.0)0.60/0.49 s、9.5/8.2、推力轴 13.0/12.9°。
- 规范 Test 3(15 m/s、2 g 蛇形)在闭环台架里:0.5 g 在这副植物横向权限的边上(基线 8 个相位 7 个命中、中位 0.53 m),2 g 够不着(只记录)。
- 闭环台架保持关时对 AirSim 基线:撞前脱靶在 10% 内,光轴误差低 38–60%(云台关节滞后取 0.5 s 用户场景进 30% 内、验收超出)。台架把绕推力轴排在第一,实飞没有证实——它的云台关节 0.02 s 就跟上、偏航环各轴独立、跟踪器对图像滚转不敏感。

**5. 飞行**(AirSim,同一实例,`--no-return`,每对内各臂相邻、臂序每对轮换、按架次序号配对;撞前脱靶与命中按批处理脚本的真值判定;`airsim/ab_table.py`)
- **绕世界竖直的保持**(验收 8 对,预算 0.6 rad/s):命中 8/8 对 8/8;指向配对 −0.59°(8/8,p = 0.008);撞前脱靶 0.45 → 0.62 m(配对 +0.20 m,2 对更好/6 对更差,p = 0.047)。不采用。
- **绕推力轴的保持,仿真器自带的偏航环**(纯 P,`p_yaw` 10 / `i_yaw` 0):验收 8 对,预算 1.0 / 1.5 / 2.0 rad/s 都是 8/8 命中,撞前脱靶与指向的配对差都不显著,中段光轴误差峰值从 8° 涨到 12–14°;用户 4 对,base 4/4,三档预算合计 3/11(脱靶 0.77–1.40 m,全是横向)。原因在偏航环:机体 z 的指令 0.7–1.1 rad/s 只兑现 71–74%,rms 跟踪误差 0.45–0.75 rad/s;滚转、俯仰的跟踪与 base 相同。
- **绕推力轴的保持,真机的偏航环**(预算 1.0 rad/s;`--fc-cli` 装 p 28 / i 46 / f 84,兑现 0.99):

| 场景 | 对数 | 命中 base / twist | 撞前脱靶中位 base / twist(m) | 光轴误差均值 base / twist(°)与配对差 |
|---|---|---|---|---|
| 验收(8 m @ 2.5 m/s) | 6 | 6 / 6 | 0.36 / 0.46(配对 −0.01,p = 0.66) | 2.60 / 1.07,−1.50°(6/6,p = 0.031) |
| 用户(20 m @ 5 m/s) | 16 | 15 / 15 | 0.45 / 0.57(+0.15,4 对更好/10 对更差,p = 0.27) | 6.16 / 3.37,−2.66°(16/16,p < 0.001) |
| 手持(10 m @ 6 m/s,相位 −45°) | 8 | 2 / 2 | 命中架 0.58 / 0.90 | 6.20 / 2.50,−3.69°(8/8,p = 0.008) |

  光轴误差在三个几何里都显著变小(40–60%),命中与撞前脱靶没有。手持的脱靶构成从横向(base 横向 +0.3…+1.2 m)变成上下(twist 上下 −0.42…−1.39 m,比 base 高 0.5 m)。代价:图像以 1–1.8 rad/s 滚转、相机仰角有到 7° 的瞬态、验收 6 架末段进 COAST 的日志行 35 条(base 0)。
- **两臂的脱靶差在哪里**(只用真值;实现文档 §5.5):观测器接管前(发射后 0–3.0 s)两臂的横向加速度逐 0.5 s 配对无差别;接管后 0.4–0.9 s 起扭转臂向右的加速多 1.56 m/s²(16 对,p < 0.001),最近点前 1.0 s 的直线零控脱靶用户 −1.20 m(p = 0.003)、验收 −1.21 m(p = 0.031)、手持 +1.72 m(p = 0.008)。base 自己的横向脱靶是系统性的:三个几何里都从气球后面通过(30 架里 28 架,沿气球速度的落后量中位 0.06 / 0.21 / 0.85 m)。分叉的来源没有查清(用户场景里扭转臂观测器的方位视线率在接管后 0.2–0.6 s 比真值低 0.025 rad/s,p = 0.006;验收里没有这个偏置)。
- **探索性对照**(`airsim/wave6/`,同上,三臂 base、`leso.apn_kr` 0.5、`apn_kr` 1.0,手持与用户各 8 对):手持 2/8 对 2/8 对 2/8,用户 7/8 对 7/8 对 6/8,撞前脱靶的配对差 −0.02 / +0.03 m(p ≥ 0.84);`apn_kr` 1.0 在用户场景有一架 15 m 脱靶(中段光轴背向目标,跟踪丢失)。APN 偏置不是基线横向落后的缺口,剖面不动。

**6. 决定与遗留**
- **剖面不改**:三个参数在所有剖面里都是 0。指向不是撞前脱靶的限制因素(指向降了 40–60%,命中与脱靶没有变好);保持依赖偏航速率环跟上 1 rad/s 的指令——仿真器的纯 P 环下它把用户场景从 4/4 打到 3/11,真机的偏航环目前不跟指令(2026-12-11 的两份 rosbag:指令 0.12–0.13 rad/s,实测 0.52–0.57 rad/s,方向常相反)。
- 写进真机剖面的门槛(实现文档 §6):真机偏航环跟上指令;仿真器装真机偏航环、三个几何各 ≥ 24 对、撞前脱靶的配对差在 0.10 m 内且命中率不低于 base;六场景验收批在两个时段各飞一轮;真机录像回放看跟踪器在图像滚转下的框滞后。
- 仿真器与真机的一处差异:仿真器飞控的偏航环是纯 P,1–2 rad/s 的机体偏航指令只兑现七成;`--fc-cli` 可以装真机的环,是否把它定成仿真基线待用户定。
- 改动都未提交;8 个新文件未跟踪(清单在实现文档的遗留里,含用户写的规范);规范 Test 3 没有进 AirSim;横向限速 0.5 rad/s 在台架上转弯几何不可飞,参数留在代码里;两臂脱靶差的来源没有查清。

### P17(2026-12-29):MISSION 云台指令搬进节点,apm_bridge 执行

**0. 用户指令**:“在MISSION模式下,云台控制应该在drone_interceptor实现更为合理;当MISSION时,在apm_bridge中接收并执行drone_interceptor的云台控制指令”;随后提示 C20-S 云台接在 `/dev/ttyUSB0`,可以连接做调试和验证。单独成文:[gimbal_command_implementation.md](gimbal_command_implementation.md)(律、执行器、测试、真云台台架与仿真对照);证据目录 `~/workspace/so3_decoupled_20261229/gimbal_move/`(说明在它的 `README.md`)。这里留摘要,仿真两波的表由 `docsync/fill_gimbal_doc.py` 的同目录脚本从逐架产物生成。

**1. 结论**(那份文档的 §0–§2)
- MISSION 的俯仰律在节点里(§0.4.7)。目标是视线在关节平面(机体 x-z 平面)上的投影——俯仰单轴能到达的、离视线最近的点,也是图像行居留的位置;误差是相机轴到这个投影的关节角,按 `gimbal.tracking_gain` 成比例、另有 `gimbal.error_rate_max`(15 deg/s)的界,再加视线自身运动、机体指令转动带动这个平面的两项前馈,输出相机绕关节轴的世界系转动速率。apm_bridge 在指令有效且未过期(它的 `gimbal.command_timeout`)时执行它,其余时间用它自己的 LOS 律;律之后的保护(滚转保护带、无反馈停、MISSION 窗口、机械行程、限速)都留在桥里,两个来源一视同仁。
- 规范 §4.1 的世界仰角形式不适用于俯仰单轴云台。设计的第一版照它做了,被三位批评者否掉:AIM 姿态是仰角 80°,近天顶渐隐在 71.6° 以上让指令恰为 0 而有效标志仍为真,气球从下面降过去也没人把相机放下来;机体绕推力轴自转时相机的世界仰角在变,但相机轴始终在它能到达的平面里离视线最近的点上,关节再动只会更远(相机在目标上时这项前馈恰为 0);“世界仰角误差 = 图像行误差”不成立——图像行为零的点是 `atan(tan λ / cos Δaz)`,桥的 `1/cos` 项是正确做法。
- P17 完成时剖面不改:`gimbal.command_enable` 是 false;2026-12-30 起主剖面默认开启(用户的决定),`gimbal.command_require_observer` 经 A/B 保持 false,见 P18。仿真两波(78 + 56 架,同实例交错)里图像行误差在每个场景都变小(中位:用户 1.88° → 1.42°、验收 0.97° → 0.71°);基线与 g3 在用户和验收全中(第 7 波用户 g6 10 / 12),撞前脱靶的配对差在 ±0.1 m 内;手持几何基线只有 1/6、1/8 命中,没有界时增益 6 把相机带偏(第 7 波),加界后 g3 2/8、g6 4/8、界关的 g3nb 0/8(第 8 波),界开对界关的脱靶 8 组里 6 组更小、2 组持平,机制没有量出来;终检之后的最终二进制另飞了一波确认(第 9 波)。

**2. 实现**(那份文档的 §2–§3)
- 节点:`src/gimbal_command.h`(纯头文件,只被节点包含)、`src/interceptor_node.{h,cpp}`(六个声明参数、发布者、控制定时器里的发布块——定时器自己的提前返回之后、任务自己的分支之前,捕获后的刹车保持和末段 COAST 也发;提前返回的拍不发——任务起点的复位、`[GIMBAL-CMD]` 与 10 Hz 的 `gcmd` 日志)、`config/interceptor_params.yaml` 的 `gimbal:` 块。
- 有效性四件事:最近一帧带框的帧到达后 0.5 s(等于桥的 `gimbal.los_timeout`;只看那一帧的时间,后来的无框帧或被观测器门拒的帧都不管)、相机位姿到达后 0.1 s(等于桥的 `gimbal.command_timeout`)、视线不落在关节轴旁、所在的拍不是捕获后的保持或末段丢框(这两支分支在观测器的 `step` 之前返回,它的输出在那里是冻结的)。第一版设计用观测器的 `fed_ok` 当门(观测器每拒一帧指令就失效一拍,两条律以帧率来回切换);第 7 波飞的版本按当前帧有没有框来判(跟踪器每报一次丢目标两条律就换一次),位姿也没有年龄门——后两处是终审揪出来的;捕获后的保持与末段丢框里指令还有效是终检揪出来的。
- 误差项的界也是终审之后加的:比例项要求的相机转速就是目标在画面里移动的速率,跟踪器跟不上就丢框,框停在原处、读到的视线随相机转,指令把相机越带越远。第 7 波(没有界)里增益 6 在手持发射约 8° 的初始偏差上失控。
- 桥(apm_bridge,HEAD `41358d4` 之上未提交):`GimbalTrackingController::stepMission` 在一把锁里决定用外部指令还是自己的律;外部路径不低通,缺轴置 0,每轴按 `gimbal.tracking_max_rate` 限幅(保方向比例),与自己的律共用斜率状态,切换连续;`stepExternal` 是只给测试用的原语,开关为关时抛异常;串口与 AirSim 两个执行器的 MISSION 分支;节点订阅 `/fpv/gimbal_command`(参数 `gimbal.mission_command_from_interceptor` 为真才建),回调把读消息的每一步都放在 try 里,拒收非有限速率、负数秒和超前于时钟的时间戳;切换日志写回到自己律的原因(指令无效,还是没有新鲜指令),原因与那一拍的律在同一把锁里定下;一直就有的目标框回调同样拒收负数秒的时间戳。消息 `quadrotor_msgs/msg/GimbalCommand`。
- 仿真任务脚本(betaflight):`trajectory.csv` 追加相机姿态四列(`TRAJECTORY_COLUMNS`,47 列)。

**3. 测试**(§0.6;三个测试编写代理的报告与两轮变异记录在 `gimbal_move/tests_review/`)
- 节点包:`gimbal_command_test`(18 项)、静态 `test_gimbal_command_settings`、话题测试加 2 例、启动测试改为两例;桥包:`gimbal_external_command_test`,`gimbal_tracking_test`(+10 个函数)、`gimbal_node_test`(8 → 14,TIMEOUT 60 → 120)、`gimbal_mount_window_test` 加例;betaflight 的任务脚本单测加 1 例。私有副本的构建上节点 ctest 27 / 27、静态 37、话题 8,桥 ctest 20 / 20;终审修正之后在主工作区的最终构建上重跑,结果相同(`gimbal_move/main_*_final.log`)。
- 第一轮代理抓到并已改的三处:框时间原来每拍按 `has_bbox` 续期(0.5 s 的窗口实际用不上:无框帧 0 s 就失效,静默要 2.5 s 才失效);`gimbal_node_test` 加例后 61 s,超过 60 s 的 TIMEOUT;`ff_body` 里一项沿关节轴、与投影正交的惰性项(头文件变异里唯一存活的那个,已删)。发现的两处既有缺陷当时未改,2026-12-30 已修(apm_bridge,未提交):`updateMissionControl` 每轴门里的 `|| protection` 是死代码,已删;桥节点退出时在途的 motor_idle CLI 查询把退出拖到 `cli.timeout_s`,现在析构先停链路的 CLI(`Client::stopCli()`)再 join 工作线程,测试 `cli_exit_test`、`custom_link_cli_stop_test`。
- 终审(四个只读视角加逐条批驳,`gimbal_move/final_review.json`)确认了 26 条,其中行为上的三条按设计改了代码(上一节的有效性与位姿门),另外改了桥的回调、切换日志、`stepExternal`,文档与注释里的十来处数字和措辞。第二轮变异:律的头文件 10 / 10、静态钉子 7 / 7、桥的节点测试 2 / 2、桥的执行器头文件 3 / 3。终检(`gimbal_move/final_check.json`,同样的四个视角)确认了 38 条:行为上的一条是捕获后的保持与末段丢框里指令还有效(第 8 波因此带着它飞),按“那些拍发无效指令”改了;其余是数字与措辞——界开对界关的脱靶是 8 组里 6 组更小、2 组持平,两臂读到的视线同样准,这个差别没有机制上的证据;速率阶跃的行程混了两种口径;第一轮桥的节点测试重建是 12 个不是 9 个;另外补了 `stepMissionLaw`(原因与那一拍的律同一把锁)、目标框的负数秒时间戳拒收、`camera.use_gimbal` 为假时的告警。

**4. 真云台台架**(C20S fw38,`/dev/ttyUSB0`;台架脚本充当导引节点,桥二进制是新的;那份文档的 §5)
- `mission_live.py --command-law 1.5` ALL PASS(终审、终检的修正之后各又跑了一遍,结果相同):目标梯形每级与目标差不超过 0.03°;NaN 速率、超前 1 s 的时间戳、负数秒的时间戳被拒收,节点仍在目标上;指令断流后回退到桥自己的律并保持,恢复后重新执行;指向窗口下界之外时相机停在下界,回 AIM 正常。
- 速率阶跃:到指令速率一半用 50–100 ms,停指令后多余行程 1.5–5.4°。
- 没有做:底座被手动转动时锁定的残差(用户当时不方便)——它决定 `gimbal.body_feedforward` 开不开、开多少。相机用完放回原位(水平、机尾侧)。

**5. 仿真交错对照**(同一实例、`--no-return`、每臂装真机的偏航环 p 28 / i 46 / f 84;`gimbal_move/airsim/wave7.sh` 与 `wave8.sh`,汇总脚本 `gimbal_move/airsim/tools/wave_summary.py`;数字由脚本生成)

第 7 波,终审修正之前的代码:g3 = `gimbal.command_enable=true`,g6 = 再加 `gimbal.tracking_gain=6.0`。

| 场景 | 组数 | 命中 base / g3 / g6 | 撞前脱靶中位 base / g3 / g6(m) | 图像行误差 base / g3 / g6(°) | 配对差 |
|---|---|---|---|---|---|
| 用户（20 m @ 5 m/s） | 12 | base 12/12、g3 12/12、g6 10/12 | 0.56 / 0.50 / 0.48 | 1.88 / 1.42 / 1.00 | g3 命中 12 对 12,撞前脱靶 +0.00 m(6 对更好 / 6 对更差,p = 1.00),图像行 -0.49°(11-1-0,p = 0.006);g6 命中 10 对 12,撞前脱靶 +0.01 m(5 对更好 / 5 对更差,p = 1.00),图像行 -0.88°(11-1-0,p = 0.006) |
| 验收（8 m @ 2.5 m/s） | 8 | base 8/8、g3 8/8、g6 8/8 | 0.34 / 0.35 / 0.38 | 0.97 / 0.71 / 0.64 | g3 命中 8 对 8,撞前脱靶 +0.00 m(4 对更好 / 3 对更差 / 1 对持平,p = 1.00),图像行 -0.23°(8-0-0,p = 0.008);g6 命中 8 对 8,撞前脱靶 +0.03 m(3 对更好 / 5 对更差,p = 0.73),图像行 -0.31°(8-0-0,p = 0.008) |
| 手持（10 m @ 6 m/s，相位 −45°） | 6 | base 1/6、g3 0/6、g6 0/6 | 0.76 / — / — | 1.22 / 1.04 / 0.82 | g3 命中 0 对 1,图像行 -0.20°(6-0-0,p = 0.031);g6 命中 0 对 1,图像行 -0.42°(4-2-0,p = 0.688) |

读数在第 8 波的表之后,两波一起读。

第 8 波,最终代码(跨帧保持的有效性、位姿年龄门、15 deg/s 的界):g3 = 界开(声明默认),g3nb = `gimbal.error_rate_max=1000`(界关,即第 7 波的 g3),g6 = 增益 6、界开。

| 场景 | 组数 | 命中 base / g3 / g3nb / g6 | 撞前脱靶中位 base / g3 / g3nb / g6(m) | 图像行误差 base / g3 / g3nb / g6(°) | 配对差 |
|---|---|---|---|---|---|
| 手持（10 m @ 6 m/s，相位 −45°） | 8 | base 1/8、g3 2/8、g3nb 0/8、g6 4/8 | 0.73 / 0.80 / — / 0.83 | 1.23 / 0.98 / 0.90 / 0.75 | g3 命中 2 对 1,图像行 -0.30°(8-0-0,p = 0.008);g3nb 命中 0 对 1,图像行 -0.32°(8-0-0,p = 0.008);g6 命中 4 对 1,图像行 -0.49°(8-0-0,p = 0.008) |
| 用户（20 m @ 5 m/s） | 6 | base 6/6、g3 6/6、g3nb 6/6、g6 6/6 | 0.45 / 0.45 / 0.36 / 0.62 | 1.89 / 1.35 / 1.37 / 0.98 | g3 命中 6 对 6,撞前脱靶 -0.05 m(5 对更好 / 1 对更差,p = 0.22),图像行 -0.63°(6-0-0,p = 0.031);g3nb 命中 6 对 6,撞前脱靶 -0.08 m(4 对更好 / 1 对更差 / 1 对持平,p = 0.38),图像行 -0.50°(6-0-0,p = 0.031);g6 命中 6 对 6,撞前脱靶 +0.05 m(3 对更好 / 3 对更差,p = 1.00),图像行 -0.88°(6-0-0,p = 0.031) |

**第 9 波:最终二进制的确认

终检之后又改了两处(捕获后的保持与末段丢框的拍发无效指令;观测器接管之前的无框帧,参考外推到当下),桥的切换日志改成一把锁里出的原因。这里不是对照:只看链路没坏、该是零的量是零。臂:用户 base、g3,3 组;手持 base、g3、g6(界开),4 组。

**用户(20 m @ 5 m/s),3 组**

| 臂 | 命中 | 撞前脱靶中位(m,命中架) | 图像行误差中位(°) | 相机指偏的架次 | 交战内的无效拍 | 捕获后 3 s 内仍有效的拍(架次) | COAST 里仍有效的拍(有 COAST 的架次) | 起飞后 1.6 s 内最大指令(rad/s) |
|---|---|---|---|---|---|---|---|---|
| base | 3 / 3 | 0.49 | 1.81 | 0 | 0 | 0(0) | 0(0) | — |
| g3 | 3 / 3 | 0.51 | 1.37 | 0 | 0 | 0(0) | 0(0) | 0.09–0.12 |

- **g3 对 base**:命中 3 对 3;撞前脱靶(两臂都命中的 3 组)+0.01 m(1 组更好 / 1 组更差 / 1 组持平,符号检验 p = 1.000,符号翻转检验 p = 1.000);都在 3 m 内的 3 组 +0.01 m(1 组更好 / 1 组更差 / 1 组持平,符号检验 p = 1.000,符号翻转检验 p = 1.000);图像行误差 -0.37 °(3 组更好 / 0 组更差,符号检验 p = 0.250,符号翻转检验 p = 0.250);图像列误差 +0.17 °(1 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.750);总夹角 +0.04 °(1 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.750)。

**手持(10 m @ 6 m/s,相位 −45°),4 组**

| 臂 | 命中 | 撞前脱靶中位(m,命中架) | 图像行误差中位(°) | 相机指偏的架次 | 交战内的无效拍 | 捕获后 3 s 内仍有效的拍(架次) | COAST 里仍有效的拍(有 COAST 的架次) | 起飞后 1.6 s 内最大指令(rad/s) |
|---|---|---|---|---|---|---|---|---|
| base | 0 / 4 | — | 1.26 | 0 | 0 | 0(0) | 0(1) | — |
| g3 | 0 / 4 | — | 0.95 | 0 | 0 | 0(0) | 0(0) | 0.39–0.60 |
| g6 | 0 / 4 | — | 0.77 | 0 | 4 | 0(0) | 0(1) | 0.46–0.59 |

- **g3 对 base**:命中 0 对 0;都在 3 m 内的 4 组 +0.28 m(1 组更好 / 3 组更差,符号检验 p = 0.625,符号翻转检验 p = 0.625);图像行误差 -0.33 °(4 组更好 / 0 组更差,符号检验 p = 0.125,符号翻转检验 p = 0.125);图像列误差 -0.20 °(3 组更好 / 1 组更差,符号检验 p = 0.625,符号翻转检验 p = 0.375);总夹角 -0.25 °(3 组更好 / 1 组更差,符号检验 p = 0.625,符号翻转检验 p = 0.250)。
- **g6 对 base**:命中 0 对 0;都在 3 m 内的 3 组 -0.42 m(2 组更好 / 1 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.500);图像行误差 -0.49 °(3 组更好 / 1 组更差,符号检验 p = 0.625,符号翻转检验 p = 0.250);图像列误差 -0.24 °(3 组更好 / 1 组更差,符号检验 p = 0.625,符号翻转检验 p = 0.375);总夹角 -0.16 °(2 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.500)。


**读数**

- **图像行误差**(相机轴到视线投影的关节角,最近点前 3 s、12 m 以外,按组配对,臂减 base;括号里是更好-更差-持平的组数)在每个场景里都变小,除了第 7 波手持的 g6(相机被带偏的两架在里面),每个指令臂的组数里至多 1 组更差:第 7 波用户(12 组)g3 -0.49°(11-1-0,符号检验 p = 0.006),g6 -0.88°(11-1-0,符号检验 p = 0.006);第 7 波验收(8 组)g3 -0.23°(8-0-0,符号检验 p = 0.008),g6 -0.31°(8-0-0,符号检验 p = 0.008);第 7 波手持(6 组)g3 -0.20°(6-0-0,符号检验 p = 0.031),g6 -0.42°(4-2-0,符号检验 p = 0.688);第 8 波手持(8 组)g3 -0.30°(8-0-0,符号检验 p = 0.008),g3nb -0.32°(8-0-0,符号检验 p = 0.008),g6 -0.49°(8-0-0,符号检验 p = 0.008);第 8 波用户(6 组)g3 -0.63°(6-0-0,符号检验 p = 0.031),g3nb -0.50°(6-0-0,符号检验 p = 0.031),g6 -0.88°(6-0-0,符号检验 p = 0.031)。上引的是组数的符号检验;按均值做的符号翻转检验在 p = 0.008 到 p = 0.500 之间,超过 0.05 的有第 7 波用户 g3(p = 0.093)、第 7 波用户 g6(p = 0.066)、第 7 波手持 g6(p = 0.500)——第 7 波用户场景的那两个是被带偏后假捕获的一架把均值拉了回去,手持的 g6 是相机被带偏的两架。
- **图像列误差**(视线偏离关节平面的角度,机体带着相机方位才能减小的那一项)没有一致的变化(臂减 base 的中位:第 7 波用户 g3 -0.02°,g6 -0.14°;第 7 波手持 g3 -0.31°,g6 -0.90°;第 8 波手持 g3 +0.12°,g3nb +0.03°,g6 +0.67°;第 8 波用户 g3 -0.02°,g3nb -0.34°,g6 +0.60°)。这个几何里限制指向的是它,不是图像行:用户场景最近点前 3 s、12 m 以外,相机方位落后视线各臂 12–13°,最后一秒各臂 16–18°,俯仰关节帮不上。
- **用户与验收**:第 7 波用户 12 组:命中 base 12 / g3 12 / g6 10;g3 的撞前脱靶(两臂都命中的 12 组)+0.00 m(6 组更好 / 6 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.366);g6 的撞前脱靶(两臂都命中的 10 组)+0.01 m(5 组更好 / 5 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.641)。第 7 波验收 8 组:命中 base 8 / g3 8 / g6 8;g3 的撞前脱靶(两臂都命中的 8 组)+0.00 m(4 组更好 / 3 组更差 / 1 组持平,符号检验 p = 1.000,符号翻转检验 p = 0.703);g6 的撞前脱靶(两臂都命中的 8 组)+0.03 m(3 组更好 / 5 组更差,符号检验 p = 0.727,符号翻转检验 p = 0.539)。第 8 波用户 6 组:命中 base 6 / g3 6 / g3nb 6 / g6 6;g3 的撞前脱靶(两臂都命中的 6 组)-0.05 m(5 组更好 / 1 组更差,符号检验 p = 0.219,符号翻转检验 p = 0.344);g3nb 的撞前脱靶(两臂都命中的 6 组)-0.08 m(4 组更好 / 1 组更差 / 1 组持平,符号检验 p = 0.375,符号翻转检验 p = 0.125);g6 的撞前脱靶(两臂都命中的 6 组)+0.05 m(3 组更好 / 3 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.562)。
- 第 7 波用户场景 g6 少的两架:r5 是跟踪器重初始化之后的假捕获(读到的距离 103 m),随后机体被带着猛转、任务脚本以相机偏离目标结束这一架;r6 脱靶 1.3 m。前者的起头不在俯仰指令:起头那一秒、前三次跳框处的指令在 ±0.3 rad/s 以内,第四次重初始化之前到 −0.58、假捕获前 0.1 s 才到 +0.82 rad/s——那时读到的方位已经被跟踪器带着跳了 20°,导引把机体带着猛转。
- **手持(10 m @ 6 m/s,相位 −45°)**:基线两波都只有个位数里的 1——第 7 波 1 / 6,第 8 波 1 / 8;脱靶全是横向的。第 7 波(没有界)g3 0 / 6、g6 0 / 6,g6 有 2 架相机被带到偏离气球 60°。第 8 波(终审修正之后的代码)g3 2 / 8、g6 4 / 8、界关的 g3nb 0 / 8;相机指偏的架次三臂都是 0。命中数的差别都不显著(g6 对基线 Fisher p = 0.282;界开对界关 McNemar p = 0.500)。
- **界的必要性来自第 7 波,不来自第 8 波的对照。** 相机的实际转速(真值:起飞后 1.6 s 内最大的 0.3 s 平均转速;先是各架的中位,后是各架的最大):第 7 波手持 base 22、26°/s,g3(没有界)22、26,g6(没有界)45、119——g6 有 2 架的框停在原处、相机被带偏;基线自己的律在同一处已经让相机转得比 15°/s 快,跟踪器跟得上(每架 0.83 次重初始化);增益 3 没有界也没有失控(每架 1.17 次)。所以 15°/s 的界对仿真器的跟踪器是保守的:它保证比例项不再要到跟踪器跟不上的转速,代价是 5° 以上的初始偏差先匀速再线性。
- **第 8 波里界开对界关**(同一批的 g3 对 g3nb,其余相同):命中 2 对 0;都在 3 m 内的 8 组 -0.36 m(6 组更好 / 0 组更差 / 2 组持平,符号检验 p = 0.031,符号翻转检验 p = 0.031);图像行误差 +0.00 °(4 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.555)。这个差别**没有机制上的证据**:两臂读到的视线同样准,相机实际的转动也差不多(21 对 22°/s 的中位;终检的独立重算);g3nb 多出的重初始化(每架 0.25 对 0.88)和 12 m 外的捕获(1 对 3)不是“跟不上相机”的那一种(终检的事件核对:发射前就开始的检测失败、过靶后的重捕、各臂都有的中段事件);两臂起飞后头 1.6 s 的指令只差在界上(0.36–0.49 对 0.46–0.66 rad/s)。而且 8 组里有 6 组 g3 先于 g3nb 起飞(臂序每组轮转),组内的漂移没有排除。能说的只有:界开的脱靶更小,原因未明。第 8 波用户场景里增益 6 对增益 3:都在 3 m 内的 6 组 +0.13 m(0 组更好 / 4 组更差 / 2 组持平,符号检验 p = 0.125,符号翻转检验 p = 0.125),图像行误差 -0.26 °(6 组更好 / 0 组更差,符号检验 p = 0.031,符号翻转检验 p = 0.031)——增益从 3 往上,线误差换不来脱靶。
- **交战内指令无效的拍**(10 Hz 日志):第 7 波 g6 在手持 56 拍(4 架)、用户 3 拍(1 架)——跟踪器每报一次丢目标,指令立刻无效、桥换回自己的律;第 8 波四个臂两个场景都是 0——有效性跨帧保持之后,指令只在最后一帧之后 0.5 s 才失效。
- **捕获之后的保持与末段丢框(COAST)里指令还有效**:第 8 波的指令臂里共 562 拍(捕获后 3 s 内,41 架)、COAST 里 5 拍(2 架),指令最大到 4.1 rad/s。这两支分支在观测器的 `step` 之前就返回,它的输出冻在撞前最后一步,角速率在近距离很大,前馈照着它把相机甩。终检揪出。最终的代码在这些拍发无效指令,桥自己的律接手相机(没有框就保持),与指令出现之前相同;第 9 波里这两个数是零。
- **第 9 波(最终二进制)**:指令臂合计 11 架,捕获后 3 s 内仍有效的拍 0、COAST 里 0(有 COAST 的 1 架),相机指偏 0 架;命中 用户 base 3/3 / g3 3/3,手持 base 0/4 / g3 0/4 / g6 0/4。交战内指令无效的拍只有手持 g6 4 拍——是中段丢框超过 0.5 s 之后的到期,不是这两种分支里的漏网。

两波各在同一实例上交错、按组配对;波与波之间不比(同一天的命中率也会漂)。命中按批处理脚本的真值判定;图像行/列误差由 `pointing_parts.py` 从 `trajectory.csv` 的相机姿态与真值算出;相机转速与最后一秒的方位误差由同一份轨迹算出。

**6. 决定与遗留**:改动未提交,涉及四个包(drone_interceptor:`src/gimbal_command.h`、节点、剖面、五个测试与两份文档;apm_bridge:执行器、回调、两份剖面、四个测试与 README;quadrotor_msgs:消息;betaflight:任务脚本的轨迹列与单测),新文件要 `git add`。

- **剖面默认开启(2026-12-30)**:主剖面里 `gimbal.command_enable` 为 true、`topics.gimbal_command` 入表,声明默认仍是 false;`gimbal.command_require_observer` 经第 10 波(三个场景)与第 12 波(悬停交接)的对照保持 false。图像行误差的改善是实的;命中率和撞前脱靶在仿真里既没有稳定的收益,也没有稳定的损失(§6 的第 10–12 波)。主剖面就是真机剖面——真机带着指令飞之前,§7 的门槛都还没有关;仿真器的相机对速率指令几乎没有滞后,真机 C20S 对带前馈的速率指令的响应没有飞过。
- **悬停交接受跟踪器限制**:12 组里脱靶超过 3 m 的两臂是 4 对 4 架,都是跟踪器丢了目标或重初始化到别的物体,导引和相机追着它走;带指令时头 3 s 的跟踪器事件多出一半(45 对 30,二项检验 p = 0.105),没有达到显著,也没有机制上的解释(两条律下相机在交接后的转动相同);都命中的 5 组撞前脱靶名义上偏向关掉的那一臂(0 组更好 / 4 组更差 / 1 组持平)。
- **手持那一块只读到“没有看到损失”**:第 11 波 10 组命中 on 5 / 10 对 off 4 / 10(McNemar p = 1.000;on 多出的那一架是擦过,按真值击中是 4 对 4),都在 3 m 内的撞前脱靶 -0.06 m(5 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.699);同一个种子在两批里的结果并不重复,10 组只能看出大的效果。
- **三个云台参数已移进 `gimbal:` 组(2026-12-30)**:`gimbal.use_gimbal`、`gimbal.gimbal_window_min_deg`、`gimbal.gimbal_window_keep_frac`(原 `camera.use_gimbal`、`controller.gimbal_window_min_deg`、`controller.gimbal_window_keep_frac`;叶名、声明默认、取值都没变)。旧名节点不再声明,带了也不出声地被忽略:带旧名的剖面副本或 `--param` 写法既不报错也不生效。
- **既有问题,2026-12-30 的数据里看到、没有改**:(1)捕获判定只看尺度无关距离——跟踪器重初始化让框尺寸跳了 24 % 时 η 估计把它当成接近,距离估计坍缩,在真值 25 m 处判了捕获(第 10 波 ro0 用户 r8,脱靶 8.48 m;与云台律无关,重初始化在三个臂里都有);可能的修法是给捕获判定加一个“框在变大”的见证,动的是导引核心,要单独做。(2)用户场景三个臂都没过它自己的判据(命中架的撞前脱靶中位 0.63 / 0.51 / 0.645 m,判据 ≤ 0.50 m)。(3)节点量到的视线比真值高约 0.39°(只在一架上量过)。
- **手持几何的样本太小**:基线自己两波是 1 / 6、1 / 8,指令臂界之前 0 / 6、0 / 6,带界之后 2 / 8、4 / 8(第 7、8 波);第 10 波是 base 4 / 8 对 ro0 1 / 8,40 分钟后第 11 波的同一几何是 off 4 / 10 对 on 5 / 10;命中数的差别都不显著,能说的只有“界开对界关,都在 3 m 内的 8 组脱靶 6 组更小、2 组持平”,而且它的原因没有量出来(实现文档 §6)。
- **界的证据只有一头**:它挡住的是第 7 波增益 6 那种失控(相机转得比跟踪器跟得上的快);增益 3 没有界时并没有失控,15°/s 的界对仿真器的跟踪器是保守的,在真机上该取多少没有量(实现文档 §7 第 2 条)。
- **第 8 波的数字是终检之前的代码飞出来的**:捕获后的保持与 COAST 里指令还有效(参考冻结);最终的代码在这些拍发无效指令,第 9 波是最终二进制的确认,不是对照。
- **“两条律互换时相机不跳”只在 `leso.aim_drop_m` 为 0 时成立**(实现文档 §1)。
- **相机位姿是律的输入**:`gimbal.use_gimbal` 为假时节点的每一条指令都是无效的(加载时告警一次)。
- **`gimbal.body_feedforward` 打开之前**还有一处要看:机体前馈读的是节点**发布**的机体角速率,`control.rate_control_attenuation` 打开时它是乘过衰减系数的(0.39),不是物理指令;剖面上这个衰减是关的,前馈也是 0。
- **两处既有问题已于 2026-12-30 修复**(apm_bridge,未提交):节点退出不再等在途的 motor_idle CLI 查询(析构先让链路把在途请求以 `client stopping` 失败,再唤醒并 join 工作线程;此前退出那一刻恰有请求在途的桥要多活到该请求超时,至多 `cli.timeout_s`);`updateMissionControl` 每轴门里的 `|| protection` 是死代码(它成立的那拍已在函数开头归零并返回),已删,行为不变。
- **多轴机型**:指令新鲜时它就是整条律,滚转保持与偏航跟踪不再跑;这条指令只属于俯仰单轴的 C20S。
- **P16 的三个保持参数**也仍是 0。

**真机上还没关的门槛**(实现文档 §7;主剖面 2026-12-30 起指令是开的,它就是真机剖面):实测镜头内参写进两份 yaml;真机跟踪器跟得上的画面速度,它定 `gimbal.error_rate_max`(真机焦距约是仿真器的两倍,增益不要再往上加);锁定在底座转动下的残差,它定 `gimbal.body_feedforward`;带真实飞控的闭环;节点与桥用同一个时钟;飞后检查看桥日志里**有没有** `executing`(一条都没执行时两行切换日志都不出现)。

### P18(2026-12-30):云台指令默认开启;`command_require_observer` 的 A/B

**0. 用户指令**:“请默认开启gimbal.command_enable,command_require_observer做A/B测试,看效果决定是否默认开启。”证据目录 `~/workspace/gimbal_command_default_20261230/`:设计与判据(都写在读结果之前;悬停交接的补飞是事后加的,文件里注明了)、三波的脚本与逐架产物、分析脚本、两组独立复核(五个盲算、五个批驳、两份缺口清单,`analysis/`)与变异记录(`mutation/`)。表与读数在 [gimbal_command_implementation.md](gimbal_command_implementation.md) 的 §6,由 `docsync/fill_gimbal_doc.py` 与 `later_waves.py` 从逐架产物生成;这一条里的配对行也由它们生成。

**1. 剖面**(`config/interceptor_params.yaml`,未提交):`gimbal.command_enable` 改为 true,`topics.gimbal_command` 列进 `topics:`(键数 139 → 140);声明默认都不变——与桥的 `gimbal.mission_command_from_interceptor` 同一个约定:代码默认关、剖面写 true。harness 与台架两份冻结剖面不带这些键,照旧是关的。`gimbal.command_require_observer` 保持 false。主剖面就是真机剖面:真机的下一次 MISSION 起指令就是开的,而 P17 列的真机门槛都还没有关(那份文档的 §7)。同一个剖面的未提交改动里还有 P16 的三个保持参数(都是 0,行为不变)。

**2. 决定**
- **`gimbal.command_require_observer` 保持 false。** 这是规则的“否则”一支:ro1 没有在任何场景的任何主指标或起飞段次指标上显著好于 ro0。用户命中 ro1 10 对 ro0 9(不一致的组:只在 ro1 命中 r8,只在 ro0 命中 0 组;McNemar p = 1.000);撞前脱靶(都命中的 9 组)+0.18 m(2 组更好 / 7 组更差,符号检验 p = 0.180,符号翻转检验 p = 0.039);验收命中 ro1 8 对 ro0 8(没有不一致的组;McNemar p = 1.000);撞前脱靶(都命中的 8 组)+0.00 m(4 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.750);手持命中 ro1 4 对 ro0 1(不一致的组:只在 ro1 命中 r1、r2、r8,只在 ro0 命中 0 组;McNemar p = 0.250);撞前脱靶(都命中的 1 组)+0.04 m(0 组更好 / 1 组更差,符号检验 p = 1.000,符号翻转检验 p = 1.000);都在 3 m 内的 8 组 -0.03 m(4 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.391);悬停交接(第 12 波)ro1 对 on: 命中 6 对 6(只在 ro1 命中: r9、r12;只在 on 命中: r7、r10;McNemar p = 1.000);跟踪失败 1 对 2(只在 ro1: r10;只在 on: r9、r12;McNemar p = 1.000);头 3 s 的跟踪器事件合计 27 对 28(ro1 多的 1 组、少的 3 组、相同的 4 组,符号检验 p = 0.625,合计数的二项检验 p = 1.000)。名义结果是分开的(手持命中偏向 ro1,用户的撞前脱靶与交接段的图像行误差偏向 ro0,都不显著),不是“ro1 更差”。
- **默认开启在仿真里的对照**(三波飞的是同一对二进制:节点 2026-12-29 23:36 构建、桥 2026-12-30 10:36 构建;第 7–9 波是别的构建,跨波不比)。
  - 第 10 波,ro0(默认开启的律)对 base(桥自己的律):
    - **用户(20 m @ 5 m/s),ro0 对 base**:命中 9 对 9(真值击中 9 对 9;ro0 命中而 base 脱靶 r7,反之 r8;McNemar p = 1.000);撞前脱靶(都命中的 8 组)-0.09 m(5 组更好 / 3 组更差,符号检验 p = 0.727,符号翻转检验 p = 0.523);都在 3 m 内的 9 组 -0.09 m(6 组更好 / 3 组更差,符号检验 p = 0.508,符号翻转检验 p = 0.371);起飞段 0.3–2.5 s 图像行误差 -0.19 °(10 组更好 / 0 组更差,符号检验 p = 0.002,符号翻转检验 p = 0.002);起飞段 0.3–2.5 s 图像列误差 +0.04 °(3 组更好 / 7 组更差,符号检验 p = 0.344,符号翻转检验 p = 0.135);交接段 2.5–3.0 s 图像行误差 -0.24 °(9 组更好 / 1 组更差,符号检验 p = 0.021,符号翻转检验 p = 0.004);交接段 2.5–3.0 s 图像列误差 -0.18 °(6 组更好 / 4 组更差,符号检验 p = 0.754,符号翻转检验 p = 0.459)。
    - **验收(8 m @ 2.5 m/s),ro0 对 base**:命中 8 对 8(真值击中 8 对 8;ro0 命中而 base 脱靶 0 组,反之 0 组;McNemar p = 1.000);撞前脱靶(都命中的 8 组)-0.04 m(6 组更好 / 1 组更差 / 1 组持平,符号检验 p = 0.125,符号翻转检验 p = 0.031);起飞段 0.3–2.5 s 图像行误差 -0.06 °(6 组更好 / 2 组更差,符号检验 p = 0.289,符号翻转检验 p = 0.039);起飞段 0.3–2.5 s 图像列误差 +0.01 °(2 组更好 / 4 组更差 / 2 组持平,符号检验 p = 0.688,符号翻转检验 p = 0.500);交接段 2.5–3.0 s 图像行误差 -0.16 °(7 组更好 / 1 组更差,符号检验 p = 0.070,符号翻转检验 p = 0.016);交接段 2.5–3.0 s 图像列误差 -0.02 °(5 组更好 / 3 组更差,符号检验 p = 0.727,符号翻转检验 p = 0.602)。
    - **手持(10 m @ 6 m/s,相位 −45°),ro0 对 base**:命中 1 对 4(真值击中 1 对 2;ro0 命中而 base 脱靶 r4,反之 r1、r5、r7、r8;McNemar p = 0.375);都在 3 m 内的 8 组 +0.09 m(3 组更好 / 5 组更差,符号检验 p = 0.727,符号翻转检验 p = 0.680);起飞段 0.3–2.5 s 图像行误差 -0.14 °(6 组更好 / 2 组更差,符号检验 p = 0.289,符号翻转检验 p = 0.062);起飞段 0.3–2.5 s 图像列误差 -0.08 °(6 组更好 / 2 组更差,符号检验 p = 0.289,符号翻转检验 p = 0.094);交接段 2.5–3.0 s 图像行误差 +0.14 °(1 组更好 / 7 组更差,符号检验 p = 0.070,符号翻转检验 p = 0.391);交接段 2.5–3.0 s 图像列误差 -0.20 °(4 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.867)。
  - 第 11 波,出货剖面(on,不带任何参数覆盖)对关掉(off),按块:
    - **手持(10 m @ 6 m/s,相位 −45°),on 对 off**:命中 5 对 4(真值击中 4 对 4;on 命中而 off 脱靶 r3、r7,反之 r4;McNemar p = 1.000);撞前脱靶(都命中的 3 组)+0.05 m(1 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.750);都在 3 m 内的 9 组 -0.06 m(5 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.699);最近点前 3 s 的图像行误差 -0.38 °(10 组更好 / 0 组更差,符号检验 p = 0.002,符号翻转检验 p = 0.002);图像列误差 -0.50 °(7 组更好 / 3 组更差,符号检验 p = 0.344,符号翻转检验 p = 0.094)。
    - **卡扣(10 m @ 3 m/s,60 m/s,托盘 0.5 s),on 对 off**:命中 4 对 4(真值击中 4 对 4;on 命中而 off 脱靶 0 组,反之 0 组;McNemar p = 1.000);撞前脱靶(都命中的 4 组)-0.03 m(2 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.750);最近点前 3 s 的图像行误差 -0.36 °(4 组更好 / 0 组更差,符号检验 p = 0.125,符号翻转检验 p = 0.125);图像列误差 -0.04 °(2 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.875)。
    - **快速无锁(10 m @ 3 m/s,60 m/s),on 对 off**:命中 4 对 4(真值击中 4 对 4;on 命中而 off 脱靶 0 组,反之 0 组;McNemar p = 1.000);撞前脱靶(都命中的 4 组)-0.06 m(3 组更好 / 0 组更差 / 1 组持平,符号检验 p = 0.250,符号翻转检验 p = 0.250);最近点前 3 s 的图像行误差 -0.27 °(4 组更好 / 0 组更差,符号检验 p = 0.125,符号翻转检验 p = 0.125);图像列误差 +0.04 °(2 组更好 / 2 组更差,符号检验 p = 1.000,符号翻转检验 p = 1.000)。
  手持那一块按写定的判据读:没有看到损失(命中与都在 3 m 内的撞前脱靶都没有显著偏向 off);on 多出的那一架(r3)是一次擦过,按真值击中是 4 对 4,优势只是名义上的。卡扣、快速无锁:没有看到大的故障(两臂全中,4 组只能看出这个)。这一波的读法写在前三组判定行已经看过之后,只是部分的预注册。
- **悬停交接**(第 11 波的 4 组没有过“没有看到大的故障”的条件:命中判定不一致 3 组,两臂都有超过 3 m 的脱靶;补飞第 12 波的 8 组三臂,与第 11 波的 4 组读成 12 组):
    - on 对 off,12 组(第 11 波的 4 组加第 12 波的 8 组): 命中 8 对 8(只在 on 命中: r2、r8、r10;只在 off 命中: r1、r4、r9;McNemar p = 1.000);跟踪失败 4 对 3(只在 on: r1、r4、r9;只在 off: r2、r8;McNemar p = 1.000);头 3 s 的跟踪器事件合计 45 对 30(on 多的 6 组、少的 4 组、相同的 2 组,符号检验 p = 0.754,合计数的二项检验 p = 0.105)
    - 只看第 12 波的 8 组: 命中 6 对 5(只在 on 命中: r8、r10;只在 off 命中: r9;McNemar p = 1.000);跟踪失败 2 对 2(只在 on: r9;只在 off: r8;McNemar p = 1.000);头 3 s 的跟踪器事件合计 28 对 21(on 多的 4 组、少的 3 组、相同的 1 组,符号检验 p = 1.000,合计数的二项检验 p = 0.392)
    - ro1 对 on,第 12 波的 8 组: 命中 6 对 6(只在 ro1 命中: r9、r12;只在 on 命中: r7、r10;McNemar p = 1.000);跟踪失败 1 对 2(只在 ro1: r10;只在 on: r9、r12;McNemar p = 1.000);头 3 s 的跟踪器事件合计 27 对 28(ro1 多的 1 组、少的 3 组、相同的 4 组,符号检验 p = 0.625,合计数的二项检验 p = 1.000)
  读法:默认开启在悬停交接里没有显著的损失,但写定的“没有看到损失”也没有满足——它还要求 on 的跟踪失败架数不高于 off,按判据是 4 对 3;按“脱靶超过 3 m”算两臂各 4 架(off 的一架是非目标碰撞后的紧急停车)。都命中的 5 组撞前脱靶名义上偏向 off。这个场景本身受跟踪器限制:交接距离(约 92 m)上检测器的置信度贴着门限,跟踪器丢了目标或重初始化到别的物体,观测器接受了那个框,导引和相机都追着它走。头 3 s 的跟踪器事件 on 多出一半,没有达到显著,也没有机制上的解释(我原先猜是节点的律在交接后转动相机扰动了跟踪器;复核量了两条律下相机的转动,相同,ro1 在头 2.6 s 用的是桥自己的律,事件数与 on 相同,这个猜测不成立)。判据(`tools/hover_failure.py`,读结果之前定的)漏掉两架——off r10、ro1 r7:跟踪器丢了目标之后观测器开环外推到假捕获,量到的视线偏离真值没有持续 0.5 s;判据不改,记在这里。要求观测器(ro1)在这一段也没有收益。
- **带着指令的返航**:到第 11 波为止带指令的架次全部跳过了返航。写定的四条(任务末尾桥切回自己的律、没有拒收、节点的指令流随任务结束、返航完成)两架都满足:
  - 用户:命中 0.74 m,返航 returned。桥日志 `executing` 1 次、回到自己律 2 次,拒收 0 条;任务最后一条 `[LESO]` 之后的切换:+0.22 s 回到自己律,+0.74 s 目标视线丢失、锁定保持,+3.01 s 目标视线丢失、锁定保持。节点的有效指令 48 行,最后一行在 `[LESO]` 之后 +0.17 s(捕获那一拍起发的是无效指令);任务中止在 `[LESO]` 之后 +3.25 s(触发之后 +8.08 s、捕获之后 +3.06 s),之后有效指令 0 行,返航全程 MISSION 云台的切换 0 次。返航是从捕获上方约 51 m 接手的:捕获时载具在 55.5 m 还以 20.2 m/s 爬升,中止时 106.5 m、11.2 m/s——刹车保持拦不住 20 m/s 的爬升,这是指令出现之前就有的。
    - 几何:轨道 20.0 m @ 5.0 m/s、期望速度 40.0 m/s。
  - 批处理自带的手持场景:命中 0.51 m,返航 returned。桥日志 `executing` 1 次、回到自己律 2 次,拒收 0 条;任务最后一条 `[LESO]` 之后的切换:+0.12 s 回到自己律,+0.64 s 目标视线丢失、锁定保持,+2.66 s 目标视线丢失、锁定保持。节点的有效指令 47 行,最后一行在 `[LESO]` 之后 +0.05 s(捕获那一拍起发的是无效指令);任务中止在 `[LESO]` 之后 +3.23 s(触发之后 +8.11 s、捕获之后 +3.15 s),之后有效指令 0 行,返航全程 MISSION 云台的切换 0 次。返航是从捕获上方约 54 m 接手的:捕获时载具在 54.3 m 还以 19.5 m/s 爬升,中止时 107.9 m、11.5 m/s——刹车保持拦不住 20 m/s 的爬升,这是指令出现之前就有的。
    - 几何:轨道 8.0 m @ 2.5 m/s、期望速度 30.0 m/s、手的种子随机(365939575)——不是手持对照块的那套 10 m @ 6 m/s、相位 −45°。


**3. 测试**(主工作区,剖面默认开启之后重跑:节点包 ctest 27 / 27、静态 37、话题 9、启动两例连跑 3 次;桥包当天另有 ctest 22 / 22):三个测试随剖面的默认值改写:静态 `test_gimbal_command_settings` 钉住剖面里开关为 true、`command_require_observer` 为 false、`topics.gimbal_command` 在 `topics:` 里(声明默认仍是 false);话题测试加 1 例(共 9):打包剖面下的图恰好多出 `/fpv/gimbal_command`,开关从命令行压掉后没有它;启动测试改为两例:剖面原样要看到取自剖面的 `[GIMBAL-CMD]` 行与一次性的“没有订阅者”告警,`gimbal.command_enable:=false` 时什么都不记。私有副本上针对这三个测试的变异(`mutation/`,基线先跑通):静态钉子 5 个全杀(开关改回 false、去掉话题键、要求改成 true、声明默认改成 true、话题改名,各自栽在对应的断言上);节点重建 8 个全杀(发布者恒建、永不建、告警每拍重复、话题写死、`[GIMBAL-CMD]` 换标签、告警推到 6 s、增益与前馈对调、增益多一位小数)。踩到的两处:只构建节点目标时私有 share 里没有剖面,读打包剖面的两个话题用例在基线里就报错;`rsync -a` 保留时间戳,恢复后不 `touch` 就不重编。

**4. 顺带看到的既有问题**(与这次的决定无关,都没有在这次改;根因、修法与风险记在证据目录 README 的“结果”里):(1) 捕获判定只看尺度无关距离:跟踪器重初始化让框尺寸跳 24% 时,η 估计把台阶当成接近,尺度无关距离坍缩,在真值 25 m 处判了捕获(第 10 波 ro0 用户 r8,脱靶 8.48 m;第 7–9 波的同一指令臂在用户场景 27 架里没有过)。修法:捕获判定另要一个“框在变大”的见证(与 `min_vision_range` 的做法一样),或让 η 的门挡掉重初始化带来的尺寸台阶;动的是导引核心(金表、捕获时序),要单独做。(2) 用户场景在三个臂里都没过它自己的判据(命中架的撞前脱靶中位 0.63 / 0.51 / 0.645 m,判据 ≤ 0.50 m):几何贴着判据。(3) 节点量到的视线比真值高约 0.39°(只在 ro0 用户 r1 一架上量过),把框对到光轴上的律因此让气球离光轴约 0.4°。(4) 悬停交接的失败是跟踪器的:丢失后重初始化到别的物体,观测器接受了那个框;12 组里两臂各有 4 架。

**5. 遗留**:

- **剖面默认开启(2026-12-30)**:主剖面里 `gimbal.command_enable` 为 true、`topics.gimbal_command` 入表,声明默认仍是 false;`gimbal.command_require_observer` 经第 10 波(三个场景)与第 12 波(悬停交接)的对照保持 false。图像行误差的改善是实的;命中率和撞前脱靶在仿真里既没有稳定的收益,也没有稳定的损失(实现文档 §6 的第 10–12 波)。主剖面就是真机剖面——真机带着指令飞之前,实现文档 §7 的门槛都还没有关;仿真器的相机对速率指令几乎没有滞后,真机 C20S 对带前馈的速率指令的响应没有飞过。

- **悬停交接受跟踪器限制**:12 组里脱靶超过 3 m 的两臂是 4 对 4 架,都是跟踪器丢了目标或重初始化到别的物体,导引和相机追着它走;带指令时头 3 s 的跟踪器事件多出一半(45 对 30,二项检验 p = 0.105),没有达到显著,也没有机制上的解释(两条律下相机在交接后的转动相同);都命中的 5 组撞前脱靶名义上偏向关掉的那一臂(0 组更好 / 4 组更差 / 1 组持平)。

- **手持那一块只读到“没有看到损失”**:第 11 波 10 组命中 on 5 / 10 对 off 4 / 10(McNemar p = 1.000;on 多出的那一架是擦过,按真值击中是 4 对 4),都在 3 m 内的撞前脱靶 -0.06 m(5 组更好 / 4 组更差,符号检验 p = 1.000,符号翻转检验 p = 0.699);同一个种子在两批里的结果并不重复,10 组只能看出大的效果。

- **三个云台参数已移进 `gimbal:` 组(2026-12-30)**:`gimbal.use_gimbal`、`gimbal.gimbal_window_min_deg`、`gimbal.gimbal_window_keep_frac`(原 `camera.use_gimbal`、`controller.gimbal_window_min_deg`、`controller.gimbal_window_keep_frac`;叶名、声明默认、取值都没变)。旧名节点不再声明,带了也不出声地被忽略:带旧名的剖面副本或 `--param` 写法既不报错也不生效。

- **既有问题,2026-12-30 的数据里看到、没有改**:(1)捕获判定只看尺度无关距离——跟踪器重初始化让框尺寸跳了 24 % 时 η 估计把它当成接近,距离估计坍缩,在真值 25 m 处判了捕获(第 10 波 ro0 用户 r8,脱靶 8.48 m;与云台律无关,重初始化在三个臂里都有);可能的修法是给捕获判定加一个“框在变大”的见证,动的是导引核心,要单独做。(2)用户场景三个臂都没过它自己的判据(命中架的撞前脱靶中位 0.63 / 0.51 / 0.645 m,判据 ≤ 0.50 m)。(3)节点量到的视线比真值高约 0.39°(只在一架上量过)。

**真机上还没关的门槛**(实现文档 §7;主剖面 2026-12-30 起指令是开的,它就是真机剖面):实测镜头内参写进两份 yaml;真机跟踪器跟得上的画面速度,它定 `gimbal.error_rate_max`(真机焦距约是仿真器的两倍,增益不要再往上加);锁定在底座转动下的残差,它定 `gimbal.body_feedforward`;带真实飞控的闭环;节点与桥用同一个时钟;飞后检查看桥日志里**有没有** `executing`(一条都没执行时两行切换日志都不出现)。

### P19(2026-12-30):三个云台参数移进 `gimbal:` 组

**0. 用户指令**:“请将camera.use_gimbal, controller.gimbal_window_min_deg和controller.gimbal_window_keep_frac参数,移至gimbal组中”。证据目录 `~/workspace/gimbal_group_move_20261230/`(改动前的备份 `before/`、主工作区的构建与测试日志、变异日志、两架冒烟飞行)。未提交。

**1. 改动**:组名变了,叶名、声明默认、取值都没变(表由 `later_waves.py` 从节点源码与三份剖面生成)。

| 原名 | 新名 | 声明默认 | 主剖面 | harness | 台架 |
|---|---|---|---|---|---|
| `camera.use_gimbal` | `gimbal.use_gimbal` | false | true | true | true |
| `controller.gimbal_window_min_deg` | `gimbal.gimbal_window_min_deg` | 0.0 | 45.0 | 20.0 | — |
| `controller.gimbal_window_keep_frac` | `gimbal.gimbal_window_keep_frac` | 0.5 | 0.5 | 0.5 | — |

- 节点 `src/interceptor_node.cpp`:三个 `declare_parameter` 挪到 `gimbal:` 块,排在指令律的五个参数之前;读回的名字跟着改,读回的位置、次数和控制器里的用法都没动。命令律加载时那条“没有相机位姿”的告警写的是新名。
- 三份剖面:键从 `camera:` / `controller:` 块挪到 `gimbal:` 块。主剖面原来就有 `gimbal:` 块,三个键排在最前;harness 与台架两份原来没有,新建(排在 `camera:` 之后)。逐键核对过:除了这三个键换了组,其余键与取值不变(主剖面 140、harness 110、台架 77 个键)。
- `gimbal:` 块现在的八个键与顺序:`use_gimbal`、`gimbal_window_min_deg`、`gimbal_window_keep_frac`、`command_enable`、`tracking_gain`、`error_rate_max`、`body_feedforward`、`command_require_observer`。
- **旧名不再有任何地方读**。节点对一个不声明的键不出声地忽略:带旧名的剖面副本或 `--param camera.use_gimbal=…` 这样的写法既不报错也不生效——相机会按固定安装算,MISSION 窗口是关的。静态测试 `test_gimbal_group` 钉住节点与三份剖面里都没有旧名。
- 一并改的外部引用:apm_bridge 两份剖面里“成对修改”的注释;betaflight 任务脚本单测里的两个夹具(只是样本数据,任务脚本本身不读这三个键);被 git 忽略的本地回放工具 `tools/airsim_diag/replay_ctrl/`(`replay_ctrl.cpp` 新旧名都读,`gen_cfg.py` 在新名旁边同时输出旧名,当前头文件一代的二进制放在 `gen_20261230/`;那个目录的 `build.sh` 按它的 README 不能在该目录里跑,我跑过一次,它只改写了 `header_md5.txt`,已按保存的对照头文件逐字节复核后恢复)。历史飞行的参数快照带着旧名,不受影响。

**2. 测试与变异**:主工作区(重建之后的节点):节点包 ctest 27 / 27、静态 38 例、话题 9、启动三例,连跑 3 次;betaflight 的任务脚本单测 210。随这次移动改的测试:静态加 `test_gimbal_group`(三个键各声明一次、声明默认与控制器自己的成员相同、各读回恰好一次并送到用它们的地方、标志先读回再被两个读者用、三个键一起声明在 `gimbal:` 块且排在指令律之前、主剖面 `gimbal:` 块恰好是这八个键且顺序如此、三份剖面的取值、节点与三份剖面里都没有旧名);启动加第三例(`gimbal.use_gimbal:=false`:记录照旧、那条告警恰好一次),原样那一例多一条“没有这条告警”。变异在私有副本上(`~/workspace/gimbal_command_default_20261230/mutation/run_p19.py`,日志在同目录;基线先跑通):静态 11 个全杀,都由 `test_gimbal_group` 杀在对应的断言上(节点改回旧名那一个另被三个旧用例杀)——节点改回旧名、主剖面把键挪回 `camera:`、保留比例的声明默认改成 0.4、窗口下限读两次、声明顺序对调、harness 的窗口改成 45、标志的读回挪到它的读者之后、台架剖面多出窗口键、控制器的成员默认漂移、台架的 `use_gimbal` 改成 false、主剖面的窗口改成 44;节点重建 2 个全杀,都由启动测试杀(标志写死为 true:覆盖成 false 的那一例没有告警;写死为 false:原样那一例出现了告警)

**3. 冒烟**(出货剖面、重建后的节点、没有参数覆盖,只装真机的偏航环;`--no-return`):用户场景:命中(最近 0.46 m、撞前脱靶 0.57 m);节点日志里“gimbal.use_gimbal false”的告警 0 条、旧名 0 处,`gcmd valid=1` 48 行;桥日志 `executing` 1 次、拒收 0 条;这一架的参数快照里 `gimbal:` 块的键是 `body_feedforward`、`command_enable`、`command_require_observer`、`error_rate_max`、`gimbal_window_keep_frac`、`gimbal_window_min_deg`、`tracking_gain`、`use_gimbal`(快照按键名排序);验收场景:命中(最近 0.34 m、撞前脱靶 0.35 m);节点日志里“gimbal.use_gimbal false”的告警 0 条、旧名 0 处,`gcmd valid=1` 50 行;桥日志 `executing` 1 次、拒收 0 条;这一架的参数快照里 `gimbal:` 块的键是 `body_feedforward`、`command_enable`、`command_require_observer`、`error_rate_max`、`gimbal_window_keep_frac`、`gimbal_window_min_deg`、`tracking_gain`、`use_gimbal`(快照按键名排序)。飞行的参数快照由任务脚本从剖面生成:三个键在 `gimbal:` 块里,`camera:` 与 `controller:` 块里没有它们。

窗口那两个键在飞行里没有可以直接看的读数(设置器只做钳位、不记日志):它们靠静态钉子(读回恰好一次、送进 `set_gimbal_window`、剖面取值与两份桥剖面的配对)。`gimbal.use_gimbal` 有运行时的证据:启动测试用 `gimbal.use_gimbal:=false` 覆盖时节点打出那条告警,按剖面原样启动时没有这条告警。
