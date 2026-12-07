# 运动学加权二次规划（WQP）全流程与约束组装总结

本文梳理本仓库中 **加权二次规划（Weighted QP, WQP）** 的完整求解流程，重点说明它与 WLS（加权最小二乘）的区别，以及各类硬/软约束如何一步步组装进 `qpOASES` 进行求解。

> 核心源码位置：
> - WQP 求解器：[wbc_function/wqp_solver.py](../wbc_function/wqp_solver.py)
> - QP 组装与缓存：[wbc_function/qp_builder.py](../wbc_function/qp_builder.py)
> - qpOASES 桥接：[wbc_function/qpoases_interface.py](../wbc_function/qpoases_interface.py)
> - 控制器与边界计算：[wbc_function/wbc_controller.py](../wbc_function/wbc_controller.py)
> - 线性化约束工具：[wbc_function/tasks.py](../wbc_function/tasks.py)

---

## 1. WQP 与 WLS 的关系及核心区别

在 `WholeBodyController.build_problem()` 中，WQP 与 WLS 的**任务参考速度 $\dot{x}_{\text{des}}$ 和目标函数 $(H_v, g_v)$ 完全相同**（均由 `WBCProblem.objective()` 组装）。二者真正的分水岭在于**可行域约束**：

| 对比维度 | WLS（`WLSSolver`） | WQP（`WQPSolver`） |
|---|---|---|
| **目标函数** | $\frac{1}{2}v^\top H_v v + g_v^\top v$ | 相同（有软约束时额外加松弛变量惩罚） |
| **关节位置/速度限位** | 求解时不参与，仅求解后 `_saturate` 裁剪 | 作为 Box 硬约束 $lb \le v \le ub$ 参与求解 |
| **线性约束** | 忽略（发警告） | 完整支持硬约束与软约束（松弛变量 $s \ge 0$） |
| **触及限位时的行为** | 逐轴硬截断，**破坏末端运动方向** | 求解器内重新分配冗余自由度，**尽量保住方向** |
| **位置限位前瞻性** | 无（靠斥力项与积分后裁剪） | 速度界随距限位距离动态收窄，提前硬减速 |
| **底盘平移速度限制** | 后处理按**圆形**等比例缩放 | 线性化为**内接正方形** $|v_x|, |v_y| \le v_{\max}/\sqrt{2}$ |
| **求解机制与失败风险** | 闭式方程 $Hv = -g$，必有解 | Active-Set 迭代求解；硬约束冲突时可能 `infeasible` |
| **诊断信息** | 仅残差 | 额外输出松弛量 `slack`、约束 `active` 状态（对偶乘子） |

> 注：WQP 与 WLS 一样只有**单层优先级**，均忽略 `Task.priority`，多任务之间通过权重折中。

---

## 2. 约束如何进入求解过程

从 `WholeBodyController.build_problem()` 到 `qpOASES` 求解，约束依次经过 **4 个阶段**：

### 2.1 第 1 步：回调生成线性约束（`self.constraints`）
在 `build_problem()` 中遍历通过 `wbc.add_constraint(name, fn)` 注册的回调函数：
```python
for name, fn in self.constraints.items():
    c = fn(self)
    if c is not None:
        problem.add_constraint(c)
```
因为约束雅可比 $J_c$ 和当前量 $c(q)$ 随关节角每周期变化，回调通常调用 `tasks.linearized_constraint()`，将位置空间的约束 $c_{\min} \le c(q) \le c_{\max}$ 线性化为速度域不等式：
$$\beta \frac{c_{\min} - c(q)}{\Delta t} \le J_c v \le \beta \frac{c_{\max} - c(q)}{\Delta t}$$
并返回 `LinearConstraint(name, A=Jc, lb=..., ub=..., soft=..., w_lin=..., w_quad=...)`。若本周期无需启用该约束，回调可返回 `None`。

### 2.2 第 2 步：写入变量上下界（Box 约束与冻结）
当 `solver_kind in ("wqp", "hqp")` 时，`build_problem()` 调用：
1. **`_velocity_bounds(q)` → `joint_velocity_bounds()`**：
   将关节位置限位 $[q_{\min}, q_{\max}]$ 与最大速度 $\dot{q}_{\max}$ 合并为速度上下界：
   $$lb_j = \text{clip}\!\left(\beta \frac{q_{\min,j} - q_j}{\Delta t},\; -\dot{q}_{\max,j},\; +\dot{q}_{\max,j}\right), \qquad ub_j = \text{clip}\!\left(\beta \frac{q_{\max,j} - q_j}{\Delta t},\; -\dot{q}_{\max,j},\; +\dot{q}_{\max,j}\right)$$
   其中底盘平移速度上限设为 `max_base_vel / sqrt(2)`，保证合速度不超过圆形上限。
2. **`problem.freeze(self.frozen)`**：
   将被冻结自由度的 `lb` 和 `ub` 强制设为 `0.0`（即 $0 \le v_i \le 0$）。

---

### 2.3 第 3 步：扩展组装成 qpOASES 标准形式（`qp_builder.build_qp`）

`WQPSolver.solve()` 先将 `problem.constraints` 按 `c.soft` 拆分为 `hard` 与 `soft` 两组，再调用 `qp_builder.build_qp()` 组装成 qpOASES 的标准形式：
$$\min_{z} \; \frac{1}{2} z^\top H z + g^\top z \qquad \text{s.t.} \quad lb \le z \le ub, \quad lb_A \le A z \le ub_A$$

矩阵拼装细节如下：

1. **决策变量扩展**：
   将原速度 $v \in \mathbb{R}^n$ 与所有软约束的松弛变量 $s \in \mathbb{R}^{n_{\text{slack}}}$ 拼接为 $z = [v;\, s]$。
2. **目标函数扩展（惩罚松弛量）**：
   $$\frac{1}{2} v^\top H_v v + g_v^\top v + \sum_{c \in \text{soft}} \left( w_{\text{lin},c}\,\mathbf{1}^\top s_c + \frac{w_{\text{quad},c}}{2}\|s_c\|^2 \right)$$
   - `H[:n, :n] = H_v`，`g[:n] = g_v`；
   - `H[s_idx, s_idx] = c.w_quad`（二次罚，保证 $w_{\text{quad}} > 0$ 时扩展后的 Hessian 仍严格正定）；
   - `g[s_idx] = c.w_lin`（L1 线性罚，保证**只要约束可行，最优解一定严格满足 $s = 0$**）。
3. **Box 约束（`lb, ub`）**：
   - 前 $n$ 维填入 `finite(problem.lb)`、`finite(problem.ub)`（`finite()` 将 $\pm\infty$ 截断为 `±QP_INF = ±1e20`）；
   - 后 $n_{\text{slack}}$ 维填入 $0 \le s \le 10^{20}$。
4. **线性约束矩阵（`A, lbA, ubA`）**：
   - **硬约束**（$k$ 行）：直接填入前 $n$ 列，松弛列为 0：
     $$\begin{bmatrix} A_c & 0 \end{bmatrix} z \in [lb_c,\; ub_c]$$
   - **软约束**（每行拆成 **2 行单边约束**，共 $2k$ 行）：
     - 下界行：$\begin{bmatrix} A_s & +I \end{bmatrix} z \ge lb_s$（即 $A_s v + s \ge lb_s$，上界为 `+1e20`）
     - 上界行：$\begin{bmatrix} A_s & -I \end{bmatrix} z \le ub_s$（即 $A_s v - s \le ub_s$，下界为 `-1e20`）

#### 为什么软约束要把松弛变量 $s$ 加进决策变量 $z = [v;\, s]$？
1. **消除不可导的 `max(0, 越界量)`**：
   软约束本质上是按越界量 $\max(0,\; lb - Av,\; Av - ub)$ 罚钱，但 `max(0, ...)` 是分段非光滑函数，标准 QP 求解器无法直接写进目标函数。引入非负变量 $s \ge 0$ 与两条线性不等式 $Av + s \ge lb$、$Av - s \le ub$（等价于 $s \ge \max(0, lb - Av, Av - ub)$），再在目标函数里最小化 $s$，就把非光滑惩罚 **100% 等价转化成了标准光滑 QP**：
   - 约束能满足时，目标函数把 $s$ 压到 $s^* = 0$；
   - 约束被迫越界时，$s^*$ 紧贴下界，正好等于最小越界量。
2. **保证永远可行**：由于 $s$ 上界为 `1e20`，即使安全盒与关节限位冲突，QP 也不会无解停机。
3. **为什么需要一次项 $w_{\text{lin}} s$ + 二次项 $\frac{w_{\text{quad}}}{2}s^2$**：
   - 若只有二次项，在 $s = 0$ 处导数为 0，求解器容易“偷懒”容忍微小违背；加上较大的线性罚 $w_{\text{lin}}$（L1 精确罚函数）后，$s = 0$ 处有陡峭斜率，保证**只要能满足约束就严格有 $s^* = 0$**；
   - 二次项 $w_{\text{quad}} > 0$ 则保证扩展后的 Hessian 右下角对角线为正、整体保持正定。

---

### 2.4 第 4 步：Active-Set 热启动求解（`QPCache` + `QpOasesSQP`）

1. **对象缓存与热启动**：
   `WQPSolver` 持有 `QPCache`（键 `"wqp"`），内部封装 qpOASES 的 `SQProblem`（支持每步 $H, g, A, lb, ub, lb_A, ub_A$ 同时变化）。
   - 首次求解调用 `qp_init`（冷启动）；
   - 若后续周期问题形状 `(nV, nC, hessian_posdef)` 不变，复用对象调用 `qp_hotstart`（利用上一周期的有效集热启动，大幅减少迭代次数）；
   - 若形状变化（如增删了约束，导致 `nC` 或 `nV` 改变）或热启动失败，自动重建或退回冷启动。
2. **失败保护**：
   若求解返回 `status != "solved"`（如硬约束冲突导致 `infeasible` 或超出 `max_iter`），`result.ok = False`，输出速度置为全 `0`。

---

## 3. 结果回读与输出

1. **对偶与松弛量回读（`qp_builder.read_back`）**：
   - 最优关节速度取 `v = z[:n]`；
   - 通过拉格朗日乘子 `dual`（前 `nV` 对应变量边界，后 `nC` 对应线性约束）与 `active_tol` 比较，写出 `active_bounds` 和 `active_constraints`（`-1` 下界 active、`+1` 上界 active、`0` inactive）；
   - 将每个软约束的松弛量写入 `result.slack[c.name] = z[s_col : s_col + k]`。
2. **无求解后裁剪**：
   在 `WholeBodyController.step()` 中，WQP **不会**再调用 `_saturate(qd)`，因为所有速度与位置边界已在 QP 内部严格满足。下游积分或伺服执行方式与 WLS 一致。
