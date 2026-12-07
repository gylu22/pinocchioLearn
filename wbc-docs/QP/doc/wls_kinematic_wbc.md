# 运动学加权最小二乘（WLS）WBC 全流程与原理总结

本文梳理本仓库中 **加权最小二乘（Weighted Damped Least Squares, WLS）** 在运动学全身控制（WBC）中的完整链路：从任务定义、末端参考生成、目标函数与正则项组装、约束处理、闭式求解到输出执行，并与动力学 WBC-QP 做简要对照。

> 核心源码位置：
> - 控制器组装：[wbc_function/wbc_controller.py](../wbc_function/wbc_controller.py)
> - 问题与目标函数：[wbc_function/problem.py](../wbc_function/problem.py)
> - 任务与误差工具：[wbc_function/tasks.py](../wbc_function/tasks.py)
> - 运动学接口：[wbc_function/kinematics.py](../wbc_function/kinematics.py)
> - WLS 求解器：[wbc_function/wls_solver.py](../wbc_function/wls_solver.py)

---

## 1. 全流程总览与运行频率

### 1.1 运行频率
- **物理仿真频率**：**500 Hz**（`model.opt.timestep = 0.002 s`，见 `assets/galaxea_r1pro_standalone/galaxea_r1pro.xml` 与 `robots.py`）。
- **WBC 求解频率**：
  - `demo_hqp_interactive.py`：默认 **100 Hz**（`control_dt = 0.01 s`），每次求解对应 `substeps = 5` 步物理仿真（1:5 子步）。
  - `simulate.py`：默认 **500 Hz**（`dt = model.opt.timestep = 0.002 s`），求解与仿真同频。
  - `WholeBodyController` 默认取 `model.opt.timestep`，外层控制周期更长时通过 `dt` 参数显式传入。

### 1.2 单周期数据流

```text
Task (FrameTask / CustomTask)
  │  读取当前位姿 & 雅可比 J (MujocoKinematics)
  │  计算误差 e_pos, e_rot → 限幅 → 合成参考速度 xdot_des = Kp * e + xdot_ff
  ▼
WBCProblem
  │  task_objective()  → 累加各任务的 J_i^T W_i J_i 与 -J_i^T W_i xdot_des,i
  │  regularization()  → 全局阻尼 λI + 姿态正则 W_p, -W_p v_posture
  │  freeze()          → 将冻结自由度上下界设为 lb = ub = 0（忽略其他线性/不等式约束）
  ▼
WLSSolver.solve(problem)
  │  固定自由度消元 → 闭式求解线性方程组 H_ff v_f = -(g_f + H_fx v_x)
  ▼
WholeBodyController.step()
  │  _saturate(qd)     → 关节逐个裁剪 + 底盘平移向量等比例缩放
  ▼
下游执行
  ├─ 运动学模式：q_new = clip(q + qd * dt, lower, upper)
  └─ 动力学模式：积分生成 q_cmd（限幅防超前）→ 写入 data.ctrl → mj_step
```

---

## 2. 任务定义与末端参考生成

入口为 `WholeBodyController.compute()` / `step()`，其内部调用 `build_problem()` 遍历所有 `enabled=True` 的任务。

### 2.1 读取运动学量
通过 `MujocoKinematics` 读取：
- 受控自由度当前关节位置 $q$；
- 目标 `site` 或 `body` 在世界坐标系下的当前位置 $p$ 与四元数 $q_{\text{cur}}$（MuJoCo 顺序 `[w, x, y, z]`）；
- $6 \times n$ 世界坐标系几何雅可比 $J_6$（前 3 行为线速度，后 3 行为角速度，列按 `dofadr` 对应受控自由度）。

### 2.2 误差计算与参考速度合成（`_add_frame_task_to`）
1. **位置与姿态误差**：
   - 位置误差：$e_{\text{pos}} = p_{\text{des}} - p$
   - 姿态误差：$e_{\text{rot}} = \text{quat\_error}(q_{\text{cur}}, q_{\text{des}}) = \log(R_{\text{des}} R_{\text{cur}}^\top)$，取最短路径旋转向量（`tasks.quat_error`）。
2. **可选局部坐标系变换**：
   若设置了 `task.rotation`（旋转矩阵 $R$），通过 $R_6 = \text{diag}(R, R)$ 将误差 $e$、雅可比 $J_6$ 和前馈速度 $\dot{x}_{\text{ff}}$ 变换到指定坐标系下，用于实现诸如“仅跟踪底盘前方与高度”的部分分量控制。
3. **误差限幅与参考速度**：
   对选中跟踪的分量，分别用 `max_pos_error` 与 `max_rot_error` 做范数限幅（避免目标不可达时参考速度过大引起奇异点震荡；返回给用户的 `errors` 仍保留真实误差），再合成为任务期望速度：
   $$\dot{x}_{\text{des}} = \begin{bmatrix} K_{p,\text{pos}}\, e_{\text{pos}} \\ K_{p,\text{rot}}\, e_{\text{rot}} \end{bmatrix} + \dot{x}_{\text{ff}}$$
4. **切片封装**：
   按 `task.rows` 选取有效行，构造 `Task(name, J, xdot[rows], weight, task_w[rows], priority)` 加入 `WBCProblem`。自定义任务 `CustomTask` 则通过用户回调返回 `TaskOutput(J, xdot, w_diag, error)` 后同样包装为 `Task`。

---

## 3. 最小二乘目标函数的组装与正则项

`WBCProblem`（`wbc_function/problem.py`）以关节速度 $v = \dot{q} \in \mathbb{R}^n$ 为决策变量，构造无约束二次型目标函数：
$$J(v) = \underbrace{\sum_i \frac{1}{2} \|J_i v - \dot{x}_{\text{des},i}\|_{W_i}^2}_{\text{任务项}} + \underbrace{\frac{\lambda}{2}\|v\|^2}_{\text{全局阻尼}} + \underbrace{\frac{1}{2}\|v - v_{\text{posture}}\|_{W_p}^2}_{\text{姿态/分组正则项}}$$

去掉与 $v$ 无关的常数项，整理为标准二次型 $\frac{1}{2} v^\top H v + g^\top v$。

### 3.1 任务项：`task_objective()`
对单个任务 $i$，令对角权重矩阵 $W_i = \text{diag}(\text{weight}_i \cdot w_{\text{diag},i})$（例如位置分量权重 `1.0`、姿态分量权重 `0.4`），展开：
$$\frac{1}{2}(J_i v - \dot{x}_{\text{des},i})^\top W_i (J_i v - \dot{x}_{\text{des},i}) = \frac{1}{2} v^\top (J_i^\top W_i J_i) v - (J_i^\top W_i \dot{x}_{\text{des},i})^\top v + \text{const}$$

遍历全部开启的任务累加：
$$H_{\text{task}} = \sum_i J_i^\top W_i J_i, \qquad g_{\text{task}} = -\sum_i J_i^\top W_i \dot{x}_{\text{des},i}$$

**运动学直觉**：多个任务把 $H_i$ 与 $g_i$ 直接相加，等价于把所有任务误差按权重堆叠在一起做加权最小二乘。

### 3.2 正则项：`regularization()`
仅靠任务项时，$J_i^\top W_i J_i$ 在机器人冗余（$n > m$）或接近奇异位形时半正定/病态。正则项从两方面解决这一问题：

1. **全局阻尼（Damped Least Squares, DLS）**：$\frac{\lambda}{2}\|v\|^2$
   - **贡献**：$H \mathrel{+}= \lambda I$（默认 `lambda_reg = 1e-4`），$g$ 无贡献。
   - **运动学意义**：在雅可比奇异值 $\sigma \to 0$ 附近抬高矩阵特征值，保证 $H$ 严格正定可逆，把原本会趋向无穷大的关节速度平滑“阻尼”掉（用微小跟踪误差换取奇异点附近的稳定性）。

2. **姿态 / 分组正则项**：$\frac{1}{2}\|v - v_{\text{posture}}\|_{W_p}^2$
   - **展开贡献**：$H \mathrel{+}= W_p$，$g \mathrel{-}= W_p v_{\text{posture}}$（其中 $W_p = \text{diag}(\text{wp\_diag})$；若 `posture=False`，则取 $v_{\text{posture}} = 0$，只留权重正则）。
   - **分组权重 $W_p$（`_posture_weights()`）**：决定冗余自由度“谁懒谁勤快”。由于 $W_p \ll J_i^\top W_i J_i$，给底盘/躯干设置比手臂更大的 $w_p$，求解器会优先用手臂完成任务，手臂不够用时才动底盘/躯干。
   - **姿态速度 $v_{\text{posture}}$（`_posture_velocity(q)`）**：为任务管不到的冗余方向提供期望速度，由**回中**和**限位斥力**两项组成：
     - **关节回中**（防止零空间构型漂移）：
       $$v_{\text{center}, j} = k_j (q_{\text{ref}, j} - q_j)$$
       $q_{\text{ref}}$ 默认取限位中点 $\frac{1}{2}(q_{\min} + q_{\max})$（底盘设为 `0` 且默认增益 $k_j = 0$）。
     - **限位斥力**（软避障）：当关节进入距上下限 `limit_zone` 比例的缓冲区 $m_j = \text{limit\_zone}\cdot(q_{\max, j} - q_{\min, j})$ 内时，产生向内推的速度：
       $$v_{\text{repel}, j} = k_l \max\!\left(0,\, 1 - \frac{q_j - q_{\min, j}}{m_j}\right) - k_l \max\!\left(0,\, 1 - \frac{q_{\max, j} - q_j}{m_j}\right)$$

### 3.3 合并与物理意义：`objective()`
$$H = \sum_i J_i^\top W_i J_i + \lambda I + W_p, \qquad g = -\sum_i J_i^\top W_i \dot{x}_{\text{des},i} - W_p v_{\text{posture}}$$

令梯度 $\nabla_v J(v) = Hv + g = 0$，无约束最优解为：
$$v^* = -H^{-1}g = \left(\sum_i J_i^\top W_i J_i + \lambda I + W_p\right)^{-1}\left(\sum_i J_i^\top W_i \dot{x}_{\text{des},i} + W_p v_{\text{posture}}\right)$$
- 在主任务张成的空间内，由高权重的 $J_i^\top W_i \dot{x}_{\text{des},i}$ 主导末端跟踪；
- 在主任务的零空间（冗余方向）内，由 $W_p v_{\text{posture}}$ 接管，实现“不干扰（或极少干扰）主任务的姿态优化”。

---

## 4. 约束处理与求解（`WLSSolver`）

### 4.1 约束边界
在 `WholeBodyController.build_problem()` 中，`solver="wls"` 时与 QP 的差异如下：
- **线性不等式约束（`problem.constraints`）**：**不处理**。`WLSSolver.solve()` 会在首次遇到时发出警告并忽略。
- **关节速度/位置上下界**：`build_problem()` 仅在 `solver_kind in ("wqp", "hqp")` 时调用 `_velocity_bounds(q)` 写入速度上下界；WLS 模式下 `lb`、`ub` 默认保持 $\pm\infty$。
- **冻结自由度（唯一参与求解的约束）**：`problem.freeze(self.frozen)` 会把被冻结自由度设为 `lb = ub = 0.0`。因为它是严格等式约束，WLS 可通过变量消元精确处理。

### 4.2 闭式求解与求解后饱和
1. **变量消元与线性求解**（`WLSSolver.solve`）：
   将自由度分为固定集合 $x$（`isfinite(lb) & (lb == ub)`）和自由集合 $f$（`~fixed`）：
   $$v_x = lb_x, \qquad H_{ff}\, v_f = -\left(g_f + H_{fx}\, v_x\right)$$
   直接通过 `np.linalg.solve(H_ff, rhs)` 一步得到闭式解。若 $H_{ff}$ 奇异（通常是 `lambda_reg = 0`），返回 `ok=False, status="singular"` 并将速度置零。
2. **求解后饱和（Post-hoc Saturation）**：
   `WholeBodyController` 初始化 `WLSSolver(saturation=None)`，统一在控制器自己的 `_saturate(qd)` 中处理速度超限：
   - 所有关节逐自由度裁剪到 `[-max_joint_vel, max_joint_vel]`；
   - 若底盘自由，将底盘平移二维向量 $(v_x, v_y)$ 按范数整体缩放至不超过 `max_base_vel`（保持底盘移动方向）。
   > **局限性**：先求解再逐轴裁剪会改变合速度方向，导致末端偏离期望轨迹；若需要严格满足关节位置/速度限位和线性不等式约束且尽量保方向，需使用 `WQPSolver` / `HQPSolver`。

---

## 5. 输出与下游执行

1. **返回信息**：
   `WLSSolver.solve()` 构造 `WBCResult`（存入 `wbc.last_result`），记录最优速度 `v`、求解耗时 `solve_time` 及各任务残差 $\|J_i v - \dot{x}_{\text{des},i}\|$；`step()` 返回 `(qd, errors)`。
2. **执行方式**（以 `simulate.py` 为例）：
   - **纯运动学模式**：`wbc.integrate(qd, dt)` 执行 $q_{\text{new}} = \text{clip}(q + \dot{q}\Delta t,\, q_{\min},\, q_{\max})$ 并调用 `mj_forward` 刷新状态，在积分阶段硬保位置不越界。
   - **动力学模式**：将 `qd` 积分为位置指令 `q_cmd`（限制相对实测位置 `q_meas` 的最大超前量 `MAX_LEAD` 以防积分饱和），写入 `data.ctrl` 由关节位置伺服驱动物理引擎 `mj_step`。

---

## 6. 延伸对照：运动学 WLS vs 动力学 WBC-QP

| 对比维度 | 本项目 WLS（运动学） | 动力学 WBC-QP |
|---|---|---|
| **决策变量** | 关节速度 $v = \dot{q}$ | 广义加速度 $\ddot{q}$、关节力矩 $\tau$、接触力 $f$ |
| **任务跟踪方程** | $J\dot{q} = \dot{x}_{\text{des}}$ | $J\ddot{q} + \dot{J}\dot{q} = \ddot{x}_{\text{des}}$ |
| **核心物理约束** | 仅支持冻结关节消元；其余靠后处理裁剪 | 浮动基动力学 $M\ddot{q} + h = S^\top\tau + J_c^\top f$（等式）<br>摩擦锥、接触力边界、力矩限位、关节限位（不等式） |
| **求解形式** | 闭式线性方程 $Hv = -g$ | 带不等式约束的 QP（或按优先级分层求解的 HQP） |
