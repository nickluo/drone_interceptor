# 半捷联四旋翼拦截机 $\text{SO}(3)$ 几何解耦控制开发实现文档

> **文档用途**：本规范旨在指导开发工程师及下游 AI Agent 实现半捷联（Pitch 单轴云台）四旋翼拦截机在高速、大倾角机动下的 **PN + IBVS + $\text{SO}(3)$ 几何姿态控制** 闭环，彻底消除大倾角下的横航向耦合（Roll/Yaw 串扰）与视觉测量混叠。

---

## 1. 问题定义与系统解耦架构

### 1.1 核心痛点
当四旋翼拦截机高速前飞（俯仰角 $\theta \in [40^\circ, 75^\circ]$）或大坡度侧向机动时：
1. **运动学耦合**：机体 $Z$ 轴严重偏向水平面，直接对机体系偏航角速率 $r$ 闭环会引发强烈的非预期滚转（Roll）与推力矢量扭转。
2. **视觉测量混叠**：半捷联云台仅解耦了俯仰轴（Pitch），机身滚转仍会导致单目图像平面绕光轴旋转，使图像水平误差 $e_x$ 与垂直误差 $e_y$ 发生串扰。
3. **通道抢占**：PN 过载指令与 IBVS 视觉锁头指令若直接叠加在欧拉角或机体系角速率上，容易在饱和区引发剧烈振荡。

### 1.2 职责划分与控制架构
系统将 4 个控制自由度（机身 3 轴角速率 + 总推力）与 1 个云台自由度（Pitch）严格正交解耦：

| 执行/控制通道 | 负责模块 | 核心物理职责 |
| :--- | :--- | :--- |
| **云台 Pitch 轴** | 云台伺服环 | 机械补偿机身大俯仰角 $\theta$，锁定目标垂直视线角 $\lambda_{el}$，消除目标出视野风险 |
| **期望推力轴 $\mathbf{b}_{3d}$ 与总推力 $T_{cmd}$** | PN 制导外环 + $\text{SO}(3)$ | 将 PN 输出的期望加速度 $\mathbf{a}_{des}$ 转化为推力矢量方向，独占滚转/俯仰过载分配 |
| **期望航向矢量 $\mathbf{b}_{1c}$ 与前馈 $\dot{\psi}_{des}$** | IBVS 视觉锁头环 | 基于去旋转后的水平视线误差 $\lambda_{az}$，输出低/中带宽大地系偏航指令，无扰动地映射到机体系 |
| **机体系角速率 $\boldsymbol{\omega}_{cmd} = [p, q, r]^T$** | $\text{SO}(3)$ 几何内环 | 在流形上直接计算姿态误差 $\mathbf{e}_R$ 并叠加协调偏航前馈，输出给底层飞控（如 PX4/Betaflight Rate 环） |

---

## 2. 坐标系定义与时间同步规范

**坐标系仅供参考，以经过验证的坐标系实现为准，严禁混用 NED/FRD 与 ENU/FLU 符号。**

### 2.1 坐标系定义
1. **世界系（惯性系）$\mathcal{F}_W$**：采用 **ENU**（$X_W$ 东，$Y_W$ 北，$Z_W$ 天）。重力加速度矢量定义为 $\mathbf{g}_W = [0, 0, -g]^T$，其中 $g = 9.80665\ \text{m/s}^2$。
2. **机体系 $\mathcal{F}_B$**：采用 **FLU**（$X_B$ 机头前，$Y_B$ 机身左，$Z_B$ 机身垂直向上，即总推力正方向）。
   * IMU 输出的当前机体姿态旋转矩阵记为 $\mathbf{R} = \mathbf{R}_B^W \in \text{SO}(3)$，将机体系矢量映射至世界系。
3. **航向对齐水平系（虚拟云台系）$\mathcal{F}_L$**：原点与机体一致，$Z_L$ 与世界系 $Z_W$ 重合（竖直向上），$X_L$ 为机体 $X_B$ 在水平面上的投影方向（即仅保留当前大地系偏航角 $\psi$，清零 Roll 和 Pitch）。
   * 定义旋转矩阵 $\mathbf{R}_L^W = \mathbf{R}_z(\psi)$，则机体到水平系的旋转矩阵为：
     $$\mathbf{R}_B^L = (\mathbf{R}_L^W)^T \mathbf{R}_B^W$$
4. **相机光学系 $\mathcal{F}_C$**：采用标准计算机视觉 **RDF**（$X_C$ 图像右，$Y_C$ 图像下，$Z_C$ 沿光轴前）。
   * 设云台零位（$\alpha_g = 0$，光轴水平向前与 $X_B$ 同向）时，相机到机体的静态安装矩阵为：
     $$\mathbf{R}_{C0}^B = \begin{bmatrix} 0 & 0 & 1 \\ -1 & 0 & 0 \\ 0 & -1 & 0 \end{bmatrix}$$
   * 当 Pitch 单轴云台绕机体系 $Y_B$ 轴旋转角度 $\alpha_g$（规定抬头为 $\alpha_g < 0$，低头为 $\alpha_g > 0$，遵循右手定则绕 $Y_B$ 旋转）时，动态外参矩阵为：
     $$\mathbf{R}_C^B(\alpha_g) = \mathbf{R}_y(\alpha_g) \mathbf{R}_{C0}^B = \begin{bmatrix} \cos\alpha_g & 0 & \sin\alpha_g \\ 0 & 1 & 0 \\ -\sin\alpha_g & 0 & \cos\alpha_g \end{bmatrix} \mathbf{R}_{C0}^B$$

### 2.2 多传感器时间同步（硬性要求）
大倾角高机动下角速率可达 $200^\circ/\text{s} \sim 400^\circ/\text{s}$，15 ms 的时间错位即可引入 $3^\circ \sim 6^\circ$ 的虚假视线角噪声。
* **实现要求**：必须维护一个长度至少覆盖 200 ms 的环形缓冲区（Ring Buffer），缓存带单调时间戳的高频 IMU 姿态四元数 $\mathbf{q}_B^W(t)$ 与云台编码器角度 $\alpha_g(t)$。
* **对齐逻辑**：当视觉检测模块输出目标框（对应图像曝光中点时间戳 $t_{img}$）时，**禁止使用当前最新时刻的 IMU/云台数据**，必须对缓冲队列执行 SLERP（四元数球面线性插值）与线性插值，提取 $t_{img}$ 时刻对应的 $\mathbf{R}_B^W(t_{img})$ 和 $\alpha_g(t_{img})$。

---

## 3. 模块一：测量端解耦（软件虚拟云台）

目标：将受机身滚转污染的图像像素坐标 $(u, v)$ 转换为无滚转串扰的正交视线角 $(\lambda_{az}, \lambda_{el})$。

1. **像素反投影**：利用相机内参矩阵 $\mathbf{K}$ 计算归一化相机系视线单位矢量 $\mathbf{r}_C$：
   $$\tilde{\mathbf{r}}_C = \mathbf{K}^{-1} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \qquad \mathbf{r}_C = \frac{\tilde{\mathbf{r}}_C}{\|\tilde{\mathbf{r}}_C\|}$$
2. **动态外参与去旋转映射**：利用 $t_{img}$ 对齐后的云台角与姿态矩阵，将视线矢量转至世界系 $\mathcal{F}_W$ 与航向对齐水平系 $\mathcal{F}_L$：
   $$\mathbf{r}_W = \mathbf{R}_B^W(t_{img}) \, \mathbf{R}_C^B(\alpha_g(t_{img})) \, \mathbf{r}_C$$
   $$\mathbf{r}_L = \mathbf{R}_B^L(t_{img}) \, \mathbf{R}_C^B(\alpha_g(t_{img})) \, \mathbf{r}_C = [r_{Lx}, r_{Ly}, r_{Lz}]^T$$
3. **提取正交视线角**：在 $\mathcal{F}_L$ 中，水平方位误差角（左正右负）与高低俯仰角（上正下负）完全正交：
   $$\lambda_{az} = \operatorname{atan2}(r_{Ly}, r_{Lx}), \qquad \lambda_{el} = \operatorname{atan2}\left(r_{Lz}, \sqrt{r_{Lx}^2 + r_{Ly}^2}\right)$$
4. **惯性系视线角速率**：供 PN 制导使用的惯性视线矢量变化率 $\dot{\mathbf{r}}_W$ 应直接对 $\mathbf{r}_W$ 进行卡尔曼滤波（如 $\alpha$-$\beta$ 滤波或 EKF）估计，避免在机体系内直接微分导致角速度耦合。

---

## 4. 模块二：混合制导与三通道指令分配

### 4.1 云台 Pitch 轴伺服控制（机械解耦）
云台独立闭环，目标是消除机身俯仰扰动并跟踪 $\lambda_{el}$：
$$\alpha_{g, cmd} = -\theta_{body} - \lambda_{el} + K_{p,g} e_{el}$$
其中 $\theta_{body}$ 为当前机身俯仰角（用于前馈抵消机身低头），$e_{el}$ 为图像垂直视线误差（低通滤波后微调），并施加机械限位 $\alpha_{g, cmd} \in [\alpha_{min}, \alpha_{max}]$。

### 4.2 PN 制导外环（生成期望加速度 $\mathbf{a}_{des}$）
利用惯性系视线单位矢量 $\mathbf{r}_W$ 及其滤波角速率 $\boldsymbol{\omega}_{LOS} = \mathbf{r}_W \times \dot{\mathbf{r}}_W$，通过三维比例导引律（3D-PN）计算世界系期望过载加速度：
$$\mathbf{a}_{PN} = N \, V_c \, (\boldsymbol{\omega}_{LOS} \times \mathbf{r}_W)$$
其中 $N \in [3, 5]$ 为导航比，$V_c$ 为估计接近速度（或前向巡航速度标量）。
叠加前向推力/速度维持项（如需要）后，得到世界系总期望加速度 $\mathbf{a}_{des}$，并进行最大过载模长限幅 $\|\mathbf{a}_{des}\| \le a_{max}$。

### 4.3 IBVS 偏航锁头环（生成 $\psi_{des}$ 与 $\dot{\psi}_{des}$）
IBVS **仅控制大地系偏航**，严禁直接向滚转通道注入指令：
1. 计算期望大地系偏航角速率：
   $$\dot{\psi}_{des} = \operatorname{clamp}\left( K_{p,\psi} \lambda_{az} + K_{d,\psi} \dot{\lambda}_{az},\; -\dot{\psi}_{max},\; \dot{\psi}_{max} \right)$$
2. 结合当前大地系偏航角 $\psi_{curr}$ 积分或前瞻生成期望偏航角（避免静态误差累积）：
   $$\psi_{des} = \operatorname{wrap\_pi}\left(\psi_{curr} + \dot{\psi}_{des} \cdot \Delta t_{lookahead}\right)$$
   *注：当机身倾角极大（如 $\theta > 65^\circ$）或推力接近饱和时，按比例衰减 $\dot{\psi}_{max}$，确保推力矢量方向优先于机头对准。*

---

## 5. 模块三：$\text{SO}(3)$ 几何姿态控制与协调偏航映射

本模块是彻底消除大倾角 Roll/Yaw 串扰的核心算法，在 $\text{SO}(3)$ 流形上运行，无欧拉角万向节死锁。

### 5.1 构造期望推力矢量 $\mathbf{b}_{3d}$ 与总推力 $T_{cmd}$
计算需要抵消重力并产生期望加速度的比力矢量 $\mathbf{f}_{des}$：
$$\mathbf{f}_{des} = \mathbf{a}_{des} - \mathbf{g}_W = \mathbf{a}_{des} + [0, 0, g]^T$$

* **防零矢量保护**：若 $\|\mathbf{f}_{des}\| < f_{min}$（如 $1.0\ \text{m/s}^2$），则保持上一拍的 $\mathbf{b}_{3d}$。
* **期望推力轴**：
  $$\mathbf{b}_{3d} = \frac{\mathbf{f}_{des}}{\|\mathbf{f}_{des}\|}$$
* **最大倾角安全限幅**（可选，推荐开启）：若 $\arccos(\mathbf{b}_{3d} \cdot [0, 0, 1]^T) > \gamma_{max}$（例如 $\gamma_{max} = 75^\circ$），将 $\mathbf{b}_{3d}$ 沿垂面投影截断至 $\gamma_{max}$ 锥面内。
* **标量总推力指令**（投影到当前实际机体推力轴 $\mathbf{b}_3 = \mathbf{R} [0, 0, 1]^T$，防止大姿态误差时向错误方向猛推）：
  $$T_{cmd} = \operatorname{clamp}\left( m \, (\mathbf{f}_{des} \cdot \mathbf{b}_3),\; T_{min},\; T_{max} \right)$$
  *注：若拦截机要求高速突防时维持最小推力，可对 $\mathbf{f}_{des} \cdot \mathbf{b}_3$ 设置正下界，或直接使用 $m \|\mathbf{f}_{des}\|$ 配合姿态误差衰减因子。*

### 5.2 构造期望旋转矩阵 $\mathbf{R}_d \in \text{SO}(3)$
定义 IBVS 给出的水平参考航向矢量：
$$\mathbf{b}_{1c} = [\cos\psi_{des}, \sin\psi_{des}, 0]^T$$

通过施密特正交化构造期望姿态的左轴 $\mathbf{b}_{2d}$ 与前轴 $\mathbf{b}_{1d}$：
$$\mathbf{c} = \mathbf{b}_{3d} \times \mathbf{b}_{1c}$$

* **奇异点保护**：当 $\mathbf{b}_{3d}$ 接近平行于 $\mathbf{b}_{1c}$ 时（$\|\mathbf{c}\| < \epsilon$，取 $\epsilon = 10^{-3}$），直接使用上一拍有效的 $\mathbf{b}_{2d, prev}$ 并重新正交化；否则：
  $$\mathbf{b}_{2d} = \frac{\mathbf{c}}{\|\mathbf{c}\|}, \qquad \mathbf{b}_{1d} = \mathbf{b}_{2d} \times \mathbf{b}_{3d}$$

拼装期望旋转矩阵：
$$\mathbf{R}_d = \begin{bmatrix} \mathbf{b}_{1d} & \mathbf{b}_{2d} & \mathbf{b}_{3d} \end{bmatrix}$$

### 5.3 姿态误差与协调偏航角速率前馈
1. **$\text{SO}(3)$ 几何姿态误差**（机体系表达）：
   $$\mathbf{e}_R = \frac{1}{2} \left( \mathbf{R}_d^T \mathbf{R} - \mathbf{R}^T \mathbf{R}_d \right)^\vee$$
   其中 $(\cdot)^\vee : \mathfrak{so}(3) \to \mathbb{R}^3$ 为反对称矩阵的逆映射：对于反对称矩阵 $\mathbf{S}$，$\mathbf{S}^\vee = [S_{32}, S_{13}, S_{21}]^T$。

2. **大倾角协调偏航前馈（关键解耦项）**：
   因为 PN 末制导噪声较大，**不建议**使用微分平坦计算高阶 Jerk/Snap 前馈；但**必须**注入 IBVS 偏航速率的协调前馈。将世界系期望偏航角速度矢量 $\boldsymbol{\omega}_{yaw, W} = [0, 0, \dot{\psi}_{des}]^T$ 投影至当前机体系：
   $$\boldsymbol{\omega}_{ff, B} = \mathbf{R}^T \begin{bmatrix} 0 \\ 0 \\ \dot{\psi}_{des} \end{bmatrix}$$
   * **物理解释**：当机身大俯仰前倾角为 $\theta$ 且横滚角为 $0$ 时，$\mathbf{R}^T [0, 0, \dot{\psi}_{des}]^T = [-\dot{\psi}_{des}\sin\theta,\; 0,\; \dot{\psi}_{des}\cos\theta]^T$。它**自动**向滚转轴注入协同角速度 $p_{ff} = -\dot{\psi}_{des}\sin\theta$，并按 $\cos\theta$ 缩放偏航角速度 $r_{ff}$，实现无串扰的纯水平偏航跟踪（Tilt-Compensated Yaw）。

3. **最终机体系三轴角速率指令**：
   $$\boldsymbol{\omega}_{cmd} = -\mathbf{K}_R \mathbf{e}_R + \boldsymbol{\omega}_{ff, B}$$
   其中 $\mathbf{K}_R = \operatorname{diag}(k_{Rx}, k_{Ry}, k_{Rz})$。典型带宽设置：$k_{Rx}, k_{Ry} \in [6.0, 12.0]\ \text{s}^{-1}$，$k_{Rz} \in [2.5, 5.0]\ \text{s}^{-1}$（偏航带宽应显著低于滚转/俯仰，防止偏航力矩饱和抢占姿态控制裕度）。

4. **输出限幅**：对 $\boldsymbol{\omega}_{cmd} = [p_{cmd}, q_{cmd}, r_{cmd}]^T$ 按机体物理极限限幅后，连同归一化油门指令 $u_T = \text{ThrustToThrottle}(T_{cmd})$ 下发给飞控内环。

---

## 6. 接口数据结构与核心伪代码实现

以下为可直接翻译为 C++（Eigen/ROS2）或 Python（NumPy）的标准实现模板：

```python
from dataclasses import dataclass
import numpy as np

@dataclass
class StateInput:
    R_bw: np.ndarray          # 3x3 当前时刻机体系到世界系(ENU)旋转矩阵
    R_bw_img: np.ndarray      # 3x3 图像曝光中点 t_img 对应的旋转矩阵(已插值对齐)
    alpha_g_img: float        # rad t_img 时刻云台 Pitch 编码器角度(低头为正)
    body_pitch: float         # rad 当前机身俯仰角
    psi_curr: float           # rad 当前大地系偏航角
    uv: np.ndarray            # 2x1 目标检测框中心像素坐标 [u, v]
    K_inv: np.ndarray         # 3x3 相机内参逆矩阵
    a_des_w: np.ndarray       # 3x1 PN 制导输出的世界系期望加速度 [ax, ay, az]

@dataclass
class ControlParams:
    mass: float = 1.5
    g: float = 9.80665
    kr: np.ndarray = None     # [k_roll, k_pitch, k_yaw], e.g., [8.0, 8.0, 3.5]
    kp_yaw_ibvs: float = 2.0
    max_yaw_rate: float = 1.5 # rad/s
    max_tilt_rad: float = np.deg2rad(75.0)
    max_omega: np.ndarray = None # [4.0, 4.0, 2.0] rad/s
    t_min: float = 2.0        # N
    t_max: float = 45.0       # N

@dataclass
class ControlOutput:
    omega_cmd: np.ndarray     # 3x1 机体系角速率指令 [p, q, r] (FLU)
    thrust_cmd: float         # N 总推力指令
    gimbal_pitch_cmd: float   # rad 云台 Pitch 目标角
    lambda_az: float          # rad 调试用：去旋转后水平视线误差
    lambda_el: float          # rad 调试用：去旋转后垂直视线误差

def vee(S: np.ndarray) -> np.ndarray:
    """反对称矩阵映射到 3D 矢量"""
    return np.array([S[2, 1], S[0, 2], S[1, 0]])

def rot_y(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[ c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])

def rot_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0],
                     [s,  c, 0.0],
                     [0.0, 0.0, 1.0]])

class SO3DecoupledController:
    def __init__(self, params: ControlParams):
        self.p = params
        self.R_c0_b = np.array([[ 0.0,  0.0, 1.0],
                                [-1.0,  0.0, 0.0],
                                [ 0.0, -1.0, 0.0]])
        self.b3d_prev = np.array([0.0, 0.0, 1.0])
        self.b2d_prev = np.array([0.0, 1.0, 0.0])

    def step(self, s: StateInput, dt_lookahead: float = 0.05) -> ControlOutput:
        # ---------------------------------------------------------
        # 1. 测量端解耦：软件虚拟云台去旋转
        # ---------------------------------------------------------
        r_c = s.K_inv @ np.array([s.uv[0], s.uv[1], 1.0])
        r_c /= np.linalg.norm(r_c)

        # 动态外参 R_c^b(alpha_g)
        R_cb = rot_y(s.alpha_g_img) @ self.R_c0_b

        # 计算 t_img 时刻的航向对齐水平系旋转矩阵 R_b^l
        # 从 R_bw_img 提取当时的偏航角 psi_img
        psi_img = np.arctan2(s.R_bw_img[1, 0], s.R_bw_img[0, 0])
        R_bl_img = rot_z(psi_img).T @ s.R_bw_img

        # 将射线映射到无 Roll/Pitch 的水平系 F_L
        r_l = R_bl_img @ R_cb @ r_c
        lambda_az = np.arctan2(r_l[1], r_l[0])
        lambda_el = np.arctan2(r_l[2], np.hypot(r_l[0], r_l[1]))

        # ---------------------------------------------------------
        # 2. 云台 Pitch 轴解耦指令与 IBVS 偏航指令
        # ---------------------------------------------------------
        gimbal_pitch_cmd = np.clip(-s.body_pitch - lambda_el,
                                   np.deg2rad(-80.0), np.deg2rad(30.0))

        # 大倾角下动态衰减偏航速率上限，保护 Roll/Pitch 控制裕度
        current_tilt = np.arccos(np.clip(s.R_bw[2, 2], -1.0, 1.0))
        yaw_scale = np.clip(1.0 - max(0.0, current_tilt - np.deg2rad(55.0)) / np.deg2rad(30.0),
                            0.3, 1.0)
        psi_dot_des = np.clip(self.p.kp_yaw_ibvs * lambda_az,
                              -self.p.max_yaw_rate * yaw_scale,
                               self.p.max_yaw_rate * yaw_scale)
        psi_des = s.psi_curr + psi_dot_des * dt_lookahead

        # ---------------------------------------------------------
        # 3. SO(3) 几何姿态构造
        # ---------------------------------------------------------
        f_des = s.a_des_w + np.array([0.0, 0.0, self.p.g])
        f_norm = np.linalg.norm(f_des)

        if f_norm < 1.0:
            b3d = self.b3d_prev.copy()
        else:
            b3d = f_des / f_norm
            # 最大倾角锥面限幅
            e3 = np.array([0.0, 0.0, 1.0])
            cos_tilt = np.clip(np.dot(b3d, e3), -1.0, 1.0)
            if np.arccos(cos_tilt) > self.p.max_tilt_rad:
                horiz = b3d - cos_tilt * e3
                horiz_norm = np.linalg.norm(horiz)
                if horiz_norm > 1e-6:
                    b3d = (np.sin(self.p.max_tilt_rad) * (horiz / horiz_norm) +
                           np.cos(self.p.max_tilt_rad) * e3)
            self.b3d_prev = b3d.copy()

        # 期望航向矢量与施密特正交化（含防奇异保护）
        b1c = np.array([np.cos(psi_des), np.sin(psi_des), 0.0])
        c = np.cross(b3d, b1c)
        c_norm = np.linalg.norm(c)
        if c_norm < 1e-3:
            # 退化保护：复用上一拍 b2d 并重新正交化
            b2d = self.b2d_prev - np.dot(self.b2d_prev, b3d) * b3d
            b2d /= np.linalg.norm(b2d)
        else:
            b2d = c / c_norm
            self.b2d_prev = b2d.copy()

        b1d = np.cross(b2d, b3d)
        R_d = np.column_stack((b1d, b2d, b3d))

        # ---------------------------------------------------------
        # 4. 姿态误差与协调偏航前馈
        # ---------------------------------------------------------
        e_R = 0.5 * vee(R_d.T @ s.R_bw - s.R_bw.T @ R_d)

        # 将大地系偏航角速率投影到机体系，自动产生协调滚转前馈
        omega_ff_b = s.R_bw.T @ np.array([0.0, 0.0, psi_dot_des])

        omega_cmd = -self.p.kr * e_R + omega_ff_b
        omega_cmd = np.clip(omega_cmd, -self.p.max_omega, self.p.max_omega)

        # 总推力投影到当前实际推力轴
        b3_curr = s.R_bw[:, 2]
        thrust_cmd = np.clip(self.p.mass * np.dot(f_des, b3_curr),
                             self.p.t_min, self.p.t_max)

        return ControlOutput(
            omega_cmd=omega_cmd,
            thrust_cmd=thrust_cmd,
            gimbal_pitch_cmd=gimbal_pitch_cmd,
            lambda_az=lambda_az,
            lambda_el=lambda_el
        )
```

---

## 7. 工程落地与避坑清单（Agent 检查项）

在将上述代码接入实机或仿真器（PX4 / Betaflight / Gazebo / Isaac Sim）时，必须逐项核对：

1. **禁止底层飞控重复做姿态/偏航混控**：
   * 本算法输出的是**机体系三轴角速率** $\boldsymbol{\omega}_{cmd}$ 和总推力 $T_{cmd}$。
   * 接入 PX4 时，使用 `VehicleRatesSetpoint`（Offboard Body Rate 模式）；接入 Betaflight 时，进入 Acro 模式且关闭 `yaw_spin_recovery` 或非标准倾角补偿，避免上下游双重补偿导致过矫。
2. **偏航角提取奇异点处理**：
   * 伪代码中 `psi_img = arctan2(R_bw_img[1, 0], R_bw_img[0, 0])` 仅在俯仰角未达到 $\pm 90^\circ$ 时有效。若拦截机可能进入接近竖直俯冲（$|\theta| > 80^\circ$），应改用机体系 $Y_B$ 轴在水平面的投影来计算 $\psi_{img} = \operatorname{atan2}(-R_{01}, R_{11})$。
3. **云台编码器零点与极性标定**：
   * 务必在地面静止测试中确认：手动低头倾斜机身 $30^\circ$ 时，云台应自动抬头 $30^\circ$，且经过 $\mathbf{R}_B^L \mathbf{R}_C^B(\alpha_g) \mathbf{r}_C$ 计算出的 $\lambda_{el}$ 变化量应小于 $0.5^\circ$；手动左右滚转机身 $45^\circ$ 时，$\lambda_{az}$ 和 $\lambda_{el}$ 的波动应小于 $1.0^\circ$。
4. **电机混控优先级（Mixer Priority）**：
   * 大过载拦截时油门接近 100%，底层飞控必须开启 **Airmode / 姿态优先于油门，Roll & Pitch 优先于 Yaw** 的混控策略，否则偏航力矩请求会拉低对角电机推力，引发高速翻滚炸机。

---

## 8. 自动化测试与验收标准

开发 Agent 在完成代码集成后，需在 SIL（软件在环）仿真中通过以下 3 项基准测试：

| 测试用例 | 激励条件 | 验收标准（Pass Criteria） |
| :--- | :--- | :--- |
| **Test 1：虚拟云台静/动态去旋转测试** | 固定空间静态目标点，令无人机在原地做 $\pm 45^\circ$ 正弦滚转与 $\pm 60^\circ$ 俯仰晃动 | 解算出的 $\lambda_{az}, \lambda_{el}$ 峰峰值误差 $< 1.5^\circ$；确认无明显相位滞后 |
| **Test 2：大倾角纯偏航阶跃解耦测试** | 无人机以 $60^\circ$ 前倾角高速前飞（$\mathbf{a}_{des}$ 恒定），对 IBVS 施加 $30^\circ$ 偏航阶跃 | 1. 机体系同时输出预期 $p_{cmd} \approx -\dot{\psi}\sin 60^\circ$ 与 $r_{cmd} \approx \dot{\psi}\cos 60^\circ$；<br>2. 世界系推力矢量方向 $\mathbf{b}_3$ 偏离期望 $\mathbf{b}_{3d}$ 的最大瞬态夹角 $< 5^\circ$；<br>3. 无非预期掉高或剧烈侧滑 |
| **Test 3：高速机动目标末制导拦截测试** | 目标以 $15\ \text{m/s}$ 做横向 $2g$ 蛇形机动，拦截机初始距离 $100\ \text{m}$、高速大倾角切入 | 1. 全程目标保持在相机视野（FOV）内不丢失；<br>2. 命中脱靶量（Miss Distance）$< 0.5\ \text{m}$；<br>3. 无 Roll/Yaw 高频发散振荡 |