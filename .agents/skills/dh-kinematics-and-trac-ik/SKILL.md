---
name: dh-kinematics-and-trac-ik
description: Implements Standard and Modified Denavit-Hartenberg forward kinematics, geometric Jacobians, and a pure-Rust TRAC-IK dual-solver inverse kinematics engine. Use whenever writing or modifying kinematics math, DH parameter tables, or IK solvers.
---

# DH Kinematics & Pure-Rust TRAC-IK Rules

## 1. Supported DH Conventions
Support both conventions per robot configuration and allow switching cleanly:

- **Standard DH (`DhConvention::Standard`):**
  $$T_i^{i-1} = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$$
  $$T_i^{i-1} = \begin{bmatrix} \cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

- **Modified DH / Craig (`DhConvention::Modified`):**
  $$T_i^{i-1} = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$$
  $$T_i^{i-1} = \begin{bmatrix} \cos\theta_i & -\sin\theta_i & 0 & a_{i-1} \\ \sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & -d_i\sin\alpha_{i-1} \\ \sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1} \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

- Support both **Revolute** ($\theta_i = \theta_{i,0} + q_i$) and **Prismatic** ($d_i = d_{i,0} + q_i$) joints, enforcing `[q_min, q_max]` limits on every joint.

## 2. Geometric Jacobian ($6 \times n$)
Compute the Jacobian in the base frame using the accumulated transforms $T_k^0$:
- For **Revolute** joint $i$: $J_{v,i} = \hat{z}_i \times (p_{\text{ee}} - p_i)$, $J_{\omega,i} = \hat{z}_i$
- For **Prismatic** joint $i$: $J_{v,i} = \hat{z}_i$, $J_{\omega,i} = \vec{0}$
- Note: In Standard DH, joint $i$ actuates around the $z_{i-1}$ axis; in Modified DH, joint $i$ actuates around the $z_i$ axis. Keep axis indexing strictly aligned with the active convention.

## 3. Pure-Rust TRAC-IK Architecture
- **No C/C++ FFI:** Never depend on `nlopt-sys`, `orocos_kdl`, or `bindgen` crates. Everything must compile to `wasm32-unknown-unknown`.
- **Dual-Solver Race:**
  1. **Solver A (KDL-RR):** Damped Least Squares / SVD pseudoinverse step $\Delta q = J^T (J J^T + \lambda^2 I)^{-1} \vec{e}$ with hard joint-limit clamping, stall detection (when $\|\Delta q\| < \epsilon$ while $\|\vec{e}\| > \text{tol}$), and uniform random restarts inside `[q_min, q_max]`.
  2. **Solver B (Constrained Non-Linear Optimizer):** Minimize squared 6D pose error (position residual + quaternion log-map orientation residual) subject to box bounds `[q_min, q_max]` using a pure-Rust solver (e.g., `argmin` L-BFGS-B / projected gradient or custom SQP/Gauss-Newton with box projection).
- **Solve Modes:** Support `Speed` (return first valid solution within tolerance) and `Distance` / `Manipulability` (run until timeout budget and return the lowest-cost valid candidate).