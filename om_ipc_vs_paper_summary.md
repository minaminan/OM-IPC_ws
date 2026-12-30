# OM-IPC 流形 MPC 工程实践改动与原论文对照总结

本文档系统梳理 `OM-IPC_ws` 工程中 **On-Manifold MPC + 安全飞行走廊（SFC）** 闭环避障框架的完整求解逻辑，并逐项对照参考原论文，明确我们为了在工程中落地所做的全部实践改动与理论衔接。

- **核心参考原论文**：Guozheng Lu, Wei Xu, and Fu Zhang, *"On-Manifold Model Predictive Control for Trajectory Tracking on Robotic Systems"*, *IEEE Transactions on Industrial Electronics (TIE)*, vol. 70, no. 9, pp. 9192–9202, Sept. 2023（IEEE Doc `9917382`, DOI: `10.1109/TIE.2022.3213038`）。
- **核心代码位置**：
  - 流形运算与线性化：[manifold_ops.h](src/om-ipc/include/manifold_ops.h)
  - 流形 MPC + SFC 求解器：[manifold_mpc.h](src/om-ipc/include/manifold_mpc.h)、[manifold_mpc.cpp](src/om-ipc/include/manifold_mpc.cpp)
  - 规划主循环与 CTBR 输出：[planner.cpp](src/om-ipc/src/planner.cpp)
  - 默认参数配置：[param.yaml](src/om-ipc/config/param.yaml)

---

## 一、核心背景：为什么不能直接照搬原文？

理解本文所有改动的**总钥匙**只有一句话：

> **原论文 `9917382` 解决的是“已知完整光滑轨迹的跟踪（Trajectory Tracking）”，而我们的 `OM-IPC_ws` 解决的是“只有前端 A* 折线点 + 实时安全走廊的规划-控制一体化避障（IPC + SFC）”。**

两者的上游输入存在本质区别：
- **原论文场景**：假设上游轨迹生成器已经给出一条**动力学严格自洽**的光滑参考轨迹 $(x_k^d, u_k^d)$，包含全套参考位置、速度、姿态、推力和角速度，且满足 $x_{k+1}^d = f(x_k^d, u_k^d)$。因此，论文可以直接把参考轨迹 $(x_k^d, u_k^d)$ 当作线性化展开点，流形扰动 $\delta x_k = x_k \boxminus x_k^d$ 天然就等于跟踪误差。
- **我们工程场景**：前端 A* 仅给出局部路径折线点 $(p_{d,i}, v_{d,i})$ 与标量偏航角 $\psi_{d,i}$，**既不满足四旋翼刚体动力学，也不提供参考姿态 $R_k^d$ 与参考控制量 $u_k^d$**，同时还需实时满足 EMVP 生成的凸多面体安全走廊（SFC）空间避障约束。

因此，我们在完整保留原论文 **复合流形 $\mathcal{M} = \mathbb{R}^3 \times \mathbb{R}^3 \times SO(3)$ 上的 $\boxplus / \boxminus$ 运算及单步误差动力学线性化 $(F_k, G_k)$** 的前提下，必须把“线性化基准”与“跟踪目标”彻底解耦，并补充一系列面向在线避障与实时求解的工程机制。

---

## 二、三个状态量与两个误差量的分工

工程中最容易与原文混淆的，是 **当前真实状态 $x_0$**、**名义轨迹 $(\bar{x}_i, \bar{u}_k)$**、**参考目标 $x_{d,i}$** 三个量，以及 **线性化扰动 $\delta x_i$** 与 **跟踪误差 $e_i$** 两个误差向量。

### 2.1 三个核心量的对照

| 核心量 | 符号 | 原论文 `9917382`（轨迹跟踪） | `OM-IPC_ws` 工程（避障规划） |
| :--- | :---: | :--- | :--- |
| **当前真实状态** | $x_0$ | 里程计测得的当前状态 $(p_0, v_0, R_0)$；一般 $x_0 \neq x_{d,0}$，初始误差 $\delta x_0 = x_0 \boxminus x_{d,0} \neq \mathbf{0}$ | 同样为当前真实状态 $(p_0, v_0, R_0)$；**直接作为名义轨迹起点**（$\bar{x}_0 = x_0$），故 $\delta x_0 = x_0 \boxminus \bar{x}_0 = \mathbf{0}$ |
| **名义轨迹**（线性化展开点） | $(\bar{x}_i, \bar{u}_k)$ | **与参考轨迹合二为一**（$\bar{x}_i \equiv x_{d,i},\; \bar{u}_k \equiv u_{d,k}$），天然满足动力学 | **独立在线构造**：从 $x_0$ 出发，用上一帧最优控制 `opt_u_` 经 `QuadrotorStep` 前滚生成，严格满足 $\bar{x}_{k+1} = f(\bar{x}_k, \bar{u}_k)$ |
| **参考目标点**（追逐目标） | $x_{d,i}$ | 既是线性化基准，又是目标函数追逐的目标 | A* 截取的参考点 $(p_{d,i}, v_{d,i}, \psi_{d,i})$，**只负责在目标函数里指路**，不参与动力学线性化 |

> **关键说明：$\delta x_0 = \mathbf{0}$ 会丢失闭环反馈吗？**  
> **完全不会。** 每一帧的名义轨迹 $\bar{x}_1, \dots, \bar{x}_N$ 都是从**当前最新里程计 $x_0$** 重新前滚出来的。任何外扰、跟踪滞后或姿态偏差都会直接体现在 $\bar{x}_1, \dots, \bar{x}_N$ 上，并立即通过“固有偏差” $\bar{x}_i \boxminus x_{d,i}$（`err_free`）与约束自由项（`p_free`、`theta_free`）传入 QP 形成完整闭环。

### 2.2 两个误差量 $\delta x_i$ 与 $e_i$ 的严格区分

1. **线性化扰动 $\delta x_i = x_i \boxminus \bar{x}_i$ —— 仅用于动力学线性化（与原文 100% 相同）**  
   一阶泰勒展开能化简为齐次线性系统 $\delta x_{k+1} = F_k \delta x_k + G_k \delta u_k$，**充要前提是零阶项 $\bar{x}_{k+1} = f(\bar{x}_k, \bar{u}_k)$ 严格抵消**。因为 A* 折线 $x_{d,k}$ 不满足动力学，所以绝对不能对 $e_k$ 直接写 $e_{k+1} = F_k e_k + G_k \delta u_k$，动力学传播必须严格围绕满足动力学的名义轨迹 $\bar{x}_k$ 对 $\delta x_k$ 展开。
2. **跟踪误差 $e_i = x_i \boxminus x_{d,i}$ —— 仅用于目标函数**  
   由真实状态 $x_i = \bar{x}_i \boxplus \delta x_i$ 与目标 $x_{d,i}$ 换算得到：
   - 位置与速度（欧氏空间严格相等）：
     $$e_{p,i} = (\bar{p}_i - p_{d,i}) + \delta p_i, \qquad e_{v,i} = (\bar{v}_i - v_{d,i}) + \delta v_i$$
   - 姿态（$SO(3)$ 右扰动一阶 BCH 近似）：
     真实误差 $\mathrm{Log}(R_{d,i}^\top \bar{R}_i \exp(\delta\theta_i^\wedge)) \approx \bar{e}_{R,i} + J_r^{-1}(\bar{e}_{R,i})\,\delta\theta_i$，其中 $\bar{e}_{R,i} = \mathrm{Log}(R_{d,i}^\top \bar{R}_i)$。在偏差适中时取 $J_r^{-1}(\bar{e}_{R,i}) \approx I$，写作：
     $$e_{R,i} \approx \mathrm{Log}(R_{d,i}^\top \bar{R}_i) + \delta\theta_i$$

**结论**：原论文只是 $\bar{x}_i \equiv x_{d,i}$ 的特例（固有偏移 $\bar{x}_i \boxminus x_{d,i} \equiv \mathbf{0}$，使得 $e_i \equiv \delta x_i$）；在我们的避障工程中，两者相差一个已知的常数偏移量 $(\bar{x}_i \boxminus x_{d,i})$，而正是这个偏移量在目标函数展开后产生了驱动无人机追向 A* 路径的一次梯度项 `g_u`。

---

## 三、工程闭环求解全流程（6 步端到端逻辑链）

在 `om_ipc_node` 的 `100 Hz`（`10 ms` 周期）主循环中，流形 MPC 按以下 6 步串行推进：

```text
[输入] 当前真实状态 x0 + 15步参考点 (goal_p, goal_v, goal_yaw) + 15步 EMVP 走廊平面 planes
   │
   ▼
Step 1: 名义轨迹在线前滚 (BuildNominalHorizon)       → 构造动力学自洽基准 (nom_x, nom_u)
   │
   ▼
Step 2: 流形动力学线性化 + 多步提升消元 (Phi, Gamma) → 消除状态变量，得 δx_i = Φ_i δx_0 + Γ_i δU
   │
   ▼
Step 3: 构造目标函数 (阶段Q + 终端P + 控制代价)      → 展开为标准二次型 0.5 δU^T H_u δU + g_u^T δU
   │
   ▼
Step 4: 统一拼装 3 类线性约束 (自由项移项模板)       → 形成稀疏不等式 l <= A z <= u
   │
   ▼
Step 5: 两阶段 OSQP 求解 (硬约束优先 / 软松弛兜底)   → 解出最优控制增量 δU*
   │
   ▼
Step 6: 非线性 QuadrotorStep 前滚审计 + 滚动时域执行 → 还原 opt_x_，仅执行第 0 步 CTBR，热启动下帧
```

### Step 1：名义轨迹在线前滚与异常倾角保护
- **代码位置**：[manifold_mpc.cpp#L118-L143](src/om-ipc/include/manifold_mpc.cpp#L118-L143)
- 设 $\bar{x}_0 = x_0$，优先拿上一帧保存的最优控制序列 `opt_u_[0..N-1]`（限幅在 $[u_{\min}, u_{\max}]$ 内），代入精确流形离散动力学 `QuadrotorStep` 前滚 $N = 15$ 步（$\Delta t = 0.05\text{ s}$）：
  $$\bar{p}_{k+1} = \bar{p}_k + \Delta t\,\bar{v}_k, \qquad \bar{v}_{k+1} = \bar{v}_k + \Delta t(\bar{a}_{T,k}\bar{R}_k e_3 - g_{\text{enu}}), \qquad \bar{R}_{k+1} = \bar{R}_k \exp(\Delta t\,\bar{\omega}_k^\wedge)$$
- **保护机制**：若首帧无历史解，或前滚过程中某步机体倾角过大（`nom_x_[k+1].R(2, 2) < min_cos_tilt`），立即丢弃历史控制并回退为悬停输入 $u_{\text{hover}} = [9.81, 0, 0, 0]^\top$ 重新前滚，防止发散或翻转的名义轨迹污染后续线性化。

### Step 2：ENU (+Z) 流形线性化与多步提升消元（Lifting / Condensing）
- **代码位置**：[manifold_ops.h#L145-L170](src/om-ipc/include/manifold_ops.h#L145-L170)、[manifold_mpc.cpp#L160-L176](src/om-ipc/include/manifold_mpc.cpp#L160-L176)
- **单步误差动力学**：在每步 $(\bar{x}_k, \bar{u}_k)$ 处，采用与论文 `9917382` Table II 一致的复合流形雅可比公式（统一转换到 ROS/PX4 的 ENU `+Z` 向上坐标系）：
  $$\delta x_{k+1} = F_k \delta x_k + G_k \delta u_k, \qquad F_k = G_x + \Delta t\, G_f J_x, \qquad G_k = \Delta t\, G_f J_u$$
  其中速度对姿态扰动偏导在 ENU 下为 $J_{x,v\theta} = -\bar{a}_{T,k}\bar{R}_k [e_3]_\times$，`Gx` 姿态块为 $\exp(-\Delta t\,\bar{\omega}_k^\wedge)$，`Gf` 姿态块为右雅可比转置 `RightJacobianT(dt * omega)`。
- **多步提升消元（论文未展开、但数学严格等价）**：  
  将未来 $N$ 步控制增量打包为 $\delta U = [\delta u_0^\top, \dots, \delta u_{N-1}^\top]^\top \in \mathbb{R}^{4N}$，通过递推：
  $$\Phi_{k+1} = F_k \Phi_k, \qquad \Gamma_{k+1} = F_k \Gamma_k + [\,0,\dots,G_k,\dots,0\,]$$
  把所有预测步状态扰动显式表达为 $\delta U$ 的仿射函数：
  $$\delta x_i = \underbrace{\Phi_i \delta x_0}_{\text{自由项 free\_dx}} + \underbrace{\Gamma_i \delta U}_{\text{控制强迫项}}, \qquad i = 1, \dots, N$$
- **两个核心收益与物理解释**：
  1. **状态变量如何处理**：$\delta x_1 \dots \delta x_N$ 并非被丢弃，而是通过上式**完全代入消元**，不再作为 OSQP 变量；决策变量从稀疏 QP 的 $13N = 195$ 维压缩到 $4N = 60$ 维，同时**消除了全部 $9N = 135$ 条动力学等式约束**，与原论文稀疏形式的最优解 $\delta U^*$ 严格 100% 等价。
  2. **为何单步 $G_k$ 位置行为 0，最终位置约束仍与控制有关**：单步 $\delta p_{k+1} = \delta p_k + \Delta t\,\delta v_k$ 确实不直接含 $\delta u_k$（故 `Gamma[1]` 位置块全 0）；但经多步级联后，形成传导链：
     $$\delta\omega_0 \xrightarrow{\text{第1步}} \delta\theta_1 \xrightarrow{\text{第2步}} \delta v_2 \xrightarrow{\text{第3步}} \delta p_3$$
     因此从第 2 步起 $\Gamma_{p,i}$ 与推力 $\delta a_T$ 耦合，从第 3 步起同时与推力和角速度 $\delta\omega$ 全部耦合。

### Step 3：目标函数构造与完全平方展开（含阶段与终端状态代价）
- **代码位置**：[manifold_mpc.cpp#L178-L242](src/om-ipc/include/manifold_mpc.cpp#L178-L242)
- 完整目标函数由 **阶段状态代价 + 终端状态代价 + 三类控制代价** 构成：

$$J(\delta U) = \underbrace{\sum_{i=1}^{N-1} \|e_i(\delta U)\|_Q^2}_{\text{阶段状态代价}} + \underbrace{\|e_N(\delta U)\|_P^2}_{\text{终端状态代价}} + \underbrace{\sum_{k=0}^{N-1} \|u_k - u_{\text{hover}}\|_{R_u}^2}_{\text{悬停偏离代价}} + \underbrace{\sum_{k=0}^{N-1} R_{du}\|\delta u_k\|_2^2}_{\text{信任域步长正则}} + \underbrace{\sum_{k=1}^{N-1} R_{u,\text{con}}\|u_k - u_{k-1}\|_2^2}_{\text{控制平滑项}}$$

- **关键说明**：
  1. **终端状态代价**：在代码循环中通过 `q_vec = (i == N) ? q_term : q_stage` 显式区分，`param.yaml` 中取 `P_p=30 > Q_p=15`、`P_v=25 > Q_v=12`、`P_rp=25 > Q_rp=18`、`P_yaw=8 > Q_yaw=6`，以近似无限时域剩余代价、抑制末端发散与超调。
  2. **为什么没有“输入终端代价”**：在 $N$ 步有限时域 MPC 中，状态涵盖 $i = 0 \dots N$（含终端状态 $x_N$），而控制输入仅存在于 $k = 0 \dots N-1$（$u_{N-1}$ 驱动 $x_{N-1} \to x_N$，不存在 $u_N$），因此理论上和工程上都不存在输入终端代价。
  3. **展开进 `H_u, g_u`**：将 $e_i(\delta U) = e_{\text{free},i} + \Gamma_i \delta U$ 代入 $e_i^\top Q_i e_i$ 做完全平方展开，丢弃与 $\delta U$ 无关的常数项，并按 OSQP 的 $\frac{1}{2}\delta U^\top H_u \delta U + g_u^\top \delta U$ 约定乘以 2：
     - `H_u += 2.0 * Gamma[i].transpose() * Q_i * Gamma[i]`
     - `g_u += 2.0 * Gamma[i].transpose() * Q_i * err_free`
     三项控制代价中将 $u_k = \bar{u}_k + \delta u_k$ 同样展开并累加到 `H_u, g_u` 中。

### Step 4：约束统一转化（自由项移项万能模板）
- **代码位置**：[manifold_mpc.cpp#L261-L330](src/om-ipc/include/manifold_mpc.cpp#L261-L330)
- **万能转化模板**：在消元框架下，任何关于第 $i$ 步状态 $x_i$ 的非线性约束 $h(x_i) \le 0$，只需在 $\bar{x}_i$ 处线性化并代入 $\delta x_i = \Phi_i\delta x_0 + \Gamma_i\delta U$，将含 $\delta U$ 的项留左边（写入矩阵 `A_sparse`），不含 $\delta U$ 的自由项全移到右边（写入上下界 `lower/upper`）：
  $$\big(J_h(\bar{x}_i)\,\Gamma_i\big)\,\delta U \;\le\; -h(\bar{x}_i) - J_h(\bar{x}_i)\,\Phi_i \delta x_0$$
- 最终 OSQP 约束矩阵 $l \le A z \le u$ 按 3 块自上而下堆叠（零等式约束）：
  1. **控制输入盒约束（$4N$ 行）**：基准由原文的 $u_k^d$ 换为名义输入 $\bar{u}_k$：
     $$u_{\min} - \bar{u}_k \;\le\; \delta u_k \;\le\; u_{\max} - \bar{u}_k$$
     其中 `aT_max = 12.4 m/s²` 与 `planner.cpp` 中 `BodyrateCtrlPub` 悬停油门上限（`0.9 * 9.81 / hover_perc(0.7) = 12.61 m/s²`）严格对齐，避免底层油门饱和导致姿态耦合失稳。
  2. **`x0_` 锚定防外扩姿态倾角约束（$2N$ 行，原文无）**：限制 roll/pitch 不超过 `max_tilt_rad`，且松弛边界严格锚定当前真实状态倾角 $\text{lim} = \max(\text{max\_tilt\_rad}, |\theta_0|)$（绝不锚定前滚后的 `theta_free`），防止单步 RTI 倾角越放越宽导致翻转：
     $$-\text{lim} - \theta_{\text{free},i}^{(xy)} \;\le\; \Gamma_{\theta,i}^{(xy)} \delta U \;\le\; \text{lim} - \theta_{\text{free},i}^{(xy)}$$
  3. **安全飞行走廊 SFC 半空间约束（$\sum M_k$ 行，原文无）**：
     - **当前球体膨胀版**（EMVP 已按 `sfc_dis = 0.3 m` 内缩）：
       $$-\infty \;\le\; \big(c^\top \Gamma_{p,i}\big)\delta U \;\le\; -d - m\|c\|_2 - c^\top p_{\text{free},i}$$
     - **后续姿态感知机身椭球版**（保留每面 1 行线性约束）：
       $$-\infty \;\le\; \big(c^\top \Gamma_{p,i} + g_{\theta,i}^\top \Gamma_{\theta,i}\big)\delta U \;\le\; -d - m\|c\|_2 - c^\top p_{\text{free},i} - h_0 - g_{\theta,i}^\top \delta\theta_{\text{free},i}$$
       其中 $u = \bar{R}_i^\top c$、$h_0 = \sqrt{\|E_b u\|_2^2 + \epsilon^2}$、$g_{\theta,i} = ((E_b^2 u) \times u) / h_0$。

### Step 5：两阶段 OSQP 求解（硬约束优先 + 软松弛兜底）
- **代码位置**：[manifold_mpc.cpp#L247-L374](src/om-ipc/include/manifold_mpc.cpp#L247-L374)
- **第一阶段（`solve_qp(false)`）**：不带松弛变量，严格求解硬约束 QP（60 维），绝大多数周期（>99%）直接收敛，平均耗时 `2.8–3.5 ms`。
- **第二阶段（`solve_qp(true)`，仅硬约束无解时触发）**：增加 1 个非负标量松弛变量 $s \ge 0$，放宽 SFC 不等式为 $A_{\text{sfc}}\delta U - s \le \text{rhs}$，并在目标函数施加极大惩罚（$w_s s^2 + 5000s$，$w_s = 10^4$），确保在突发动态障碍或定位噪点蹭出边界时，求解器不崩溃并以最小违约量尽快拉回走廊。
- **RTI 与后续 SQP 的衔接**：当前常规飞行每帧跑 1 次线性化 + 1 次 QP（RTI）；未来启用大倾角椭球穿窄缝时，可在单帧内对 Step 1–5 套用 2–3 轮条件 SQP 外循环。

### Step 6：解后非线性 `QuadrotorStep` 前滚审计与滚动时域推进
- **代码位置**：[manifold_mpc.cpp#L376-L401](src/om-ipc/include/manifold_mpc.cpp#L376-L401)、[planner.cpp#L156-L195](src/om-ipc/src/planner.cpp#L156-L195)
- 拿到最优解 $\delta U^*$ 后，先还原并限幅控制序列 $u_k^* = \mathrm{clip}(\bar{u}_k + \delta u_k^*, u_{\min}, u_{\max})$，再调用精确非线性动力学 `QuadrotorStep` 从真实状态 `x0_` 前滚生成 `opt_x_[1..N]`。这一步承担 **4 项实质作用**：
  1. **消除线性化误差、回归流形 $SO(3)$**：得到真正满足刚体物理动力学和输入限幅的可行预测轨迹，而不是带线性近似误差的 $\bar{x}_i \boxplus (\Gamma_i\delta U^*)$；
  2. **真实走廊违约审计**：用真实 `opt_x_[k+1].p` 代入 `planes_[k]` 计算 `last_max_violation_`，校验非线性还原后是否真正留在安全走廊内；
  3. **可视化与延迟补偿输出**：向 RViz 发布 `/mpc/path` 橙色预测轨迹，并支持按 `ctrl_delay_` 索引读取前瞻控制量与状态；
  4. **为跨帧热启动与多步 SQP 提供基准**：保存 `opt_u_` 供下一周期 Step 1 从最新里程计 `x0_` 重新前滚（若升级多步 SQP，则 `opt_x_, opt_u_` 直接作为本帧下一轮迭代的新线性化点）。
- **闭环滚动执行**：仅取出第 0 步（或延迟补偿步）的 $(a_T^*, \omega^*)$ 经 `BodyrateCtrlPub` 发送 CTBR 指令，随后 `ClearFSC()` 清空本帧走廊，等待 `10 ms` 后进入下一周期。

---

## 四、与原论文 `9917382` 的实践改动对照总表

| 编号 | 实践改动项 | 原论文 `9917382` 的设定 | `OM-IPC_ws` 的改动与工程原因 | 对应文件 |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **名义轨迹在线前滚 + 倾角保护** | 直接围绕动力学自洽参考轨迹 $(x_k^d, u_k^d)$ 展开，无需在线前滚 | A* 折线不满足动力学；每帧从 `x0_` 用上帧 `opt_u_` 前滚构造自洽基准 `nom_x_`，倾角超限时回退悬停 | [manifold_mpc.cpp#L118-L143](src/om-ipc/include/manifold_mpc.cpp#L118-L143) |
| **2** | **多步提升消元（`Phi`, `Gamma`）** | 给出单步误差方程与标准 QP 形式，未写消元步骤 | 递推消去全部 $\delta x_1\dots\delta x_N$，优化变量从 $13N$ 降至 $4N=60$ 且零等式约束，短时域 OSQP 更快（与稀疏 QP 数学等价） | [manifold_mpc.cpp#L160-L176](src/om-ipc/include/manifold_mpc.cpp#L160-L176) |
| **3** | **线性化点与目标点分离的目标函数** | $\bar{x}_k \equiv x_k^d$，仅含 $\delta x^\top Q \delta x$ 与 $\delta u^\top R \delta u$ | 引入固有偏差 `err_free` 导出一次梯度 `g_u`；新增悬停控制偏离 `R_aT/R_omega`、信任域 `R_du` 与步间平滑 `R_u_con` | [manifold_mpc.cpp#L178-L242](src/om-ipc/include/manifold_mpc.cpp#L178-L242) |
| **4** | **ENU (+Z) 动力学与油门上限对齐** | 多采用 NED 或抽象推力符号，未绑定飞控油门映射 | 在 ENU (+Z) 下统一推导 $J_{x,v\theta} = -a_T R [e_3]_\times$；将 `aT_max` 对齐 `BodyrateCtrlPub` 悬停油门上限，防执行器饱和失稳 | [manifold_ops.h#L145-L170](src/om-ipc/include/manifold_ops.h#L145-L170), [param.yaml#L56-L58](src/om-ipc/config/param.yaml#L56-L58) |
| **5** | **EMVP 安全走廊（SFC）空间约束** | 无障碍轨迹跟踪，仅含输入盒约束 | 将每步凸多面体半空间经自由项模板线性化写入 OSQP，支持球体膨胀及后续姿态感知机身椭球扩展 | [manifold_mpc.cpp#L300-L330](src/om-ipc/include/manifold_mpc.cpp#L300-L330) |
| **6** | **`x0_` 锚定防外扩倾角约束** | 无姿态倾角状态约束 | 对 roll/pitch 施加双边约束并锚定真实状态 `x0_` 倾角，防止避障急加速时单步 RTI 倾角外扩翻转 | [manifold_mpc.cpp#L279-L298](src/om-ipc/include/manifold_mpc.cpp#L279-L298) |
| **7** | **两阶段 OSQP 硬/软兜底求解** | 单次常规 QP 求解 | 硬约束优先；无解时自动加 1 个重罚非负松弛变量 $s \ge 0$ 兜底拉回走廊，提升动态避障鲁棒性 | [manifold_mpc.cpp#L247-L374](src/om-ipc/include/manifold_mpc.cpp#L247-L374) |
| **8** | **解后非线性前滚审计 & 预留 SQP** | 高频单步跟踪为主 | 用 `QuadrotorStep` 还原 `opt_x_` 审计真实违约并可视化；预留条件多步 SQP 与对称破缺接口用于大倾角穿缝 | [manifold_mpc.cpp#L376-L401](src/om-ipc/include/manifold_mpc.cpp#L376-L401) |

---

## 五、后续扩展接口：参考姿态 $R_{\text{goal}}$ 与姿态感知椭球避障

当前代码在 [manifold_mpc.cpp#L198-L208](src/om-ipc/include/manifold_mpc.cpp#L198-L208) 中，`SetGoal` 仅接收标量 `yaw_goal` 并默认构造水平参考姿态 $R_d = R_z(\psi_d)$。后续要实现**利用姿态穿越窄缝/窄门**，可在当前框架上平滑演进：

1. **支持完整参考姿态 $R_{\text{goal},i} \in SO(3)$**：只需重载 `SetGoal` 传入旋转矩阵 `R_goal`，将代价函数中的 `R_yaw` 替换为 `goal_R_[i-1]`，流形动力学线性化与提升框架**无需任何改动**。
2. **参考姿态的三种构建路径（按工程复杂度递进）**：
   - **走廊主轴几何启发式（最适配当前 `OM-IPC_ws`）**：从 EMVP 平面 `planes_[k]` 找出净宽 $W < 2 r_{xy}$ 的最紧对向墙面，按椭球投影宽解出最小侧倾角 $\phi_{\text{req}} = \arccos\big(\sqrt{((W/2 - m)^2 - r_z^2)/(r_{xy}^2 - r_z^2)}\big)$ 并叠加平滑过渡窗，结合较低 `Q_rp` 引导破除对称零梯度鞍点；
   - **微分平坦性映射**：由平滑期望加速度 $a_{d,k}$ 与偏航 $\psi_{d,k}$ 经 $z_B = (a_{d,k} + g_{\text{enu}})/\|a_{d,k} + g_{\text{enu}}\|_2$ 构造动力学匹配的参考姿态（适合常规高速过弯）；
   - **前端 $SE(3)$ 多分辨率搜索**：仅在窄区对离散姿态做图搜索直接输出 $(p_k, R_k)$（适合极端连续三维异形窄洞）。
3. **协同机制与延伸文档**：参考姿态负责指明翻滚方向、打破对称零梯度并提供提前预倾引导，**姿态感知机身椭球 SFC 约束 + 条件多步 SQP** 负责精确动力学耦合与硬安全兜底（该扩展模块将在后续版本中实现）。

### 延伸参考文献
1. **流形 MPC 理论原论文**：G. Lu, W. Xu, and F. Zhang, *"On-Manifold Model Predictive Control for Trajectory Tracking on Robotic Systems"*, *IEEE Trans. Ind. Electron.*, vol. 70, no. 9, pp. 9192–9202, 2023 (`DOI: 10.1109/TIE.2022.3213038`).
2. **椭球支撑函数 + 窄缝走廊核心精读**：Y. Ren, S. Liang, F. Zhu, G. Lu, and F. Zhang, *"Online Whole-Body Motion Planning for Quadrotor using Multi-Resolution Search"*, *IEEE ICRA*, 2023, pp. 1594–1600 (`arXiv:2209.06761`).
3. **全身几何约束顶刊对照**：Z. Wang, X. Zhou, C. Xu, and F. Gao, *"Geometrically Constrained Trajectory Optimization for Multicopters"*, *IEEE Trans. Robot. (T-RO)*, vol. 38, no. 5, pp. 3259–3278, 2022 (`arXiv:2103.00190`).
