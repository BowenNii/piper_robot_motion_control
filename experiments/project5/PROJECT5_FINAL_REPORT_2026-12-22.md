# Project 5 — Sensorless Cartesian Hybrid Force-Position Control & 3D Step-Climbing Wipe Report

**Date**: 2026-12-22  
**Branch**: `feat/project5-hybrid-force-position`  
**Hardware**: AgileX PiPER 6-DOF Manipulator (Zero F/T Sensor — Pure Motor-Current 3D GMO, 200 Hz Hybrid MIT)

---

## 1. Engineering Problem & Control Architecture

Industrial polishing, surface wiping, and compliant assembly require simultaneous control of **tangent-plane motion (XY + 3D tool orientation)** and **normal contact force ($F_z$)** without slamming into rigid surfaces or stalling on sudden height steps.

We implemented a complete **Sensorless Cartesian Hybrid Force-Position Control** stack in both **C++17 / Eigen3** (`core/src/control/hybrid_force_position.cpp`, **222 ns/tick**, zero heap allocation) and **Python 200 Hz ROS 2** (`tools/project5/mit_hybrid_wipe_daemon.py`):

1. **Task-Space Orthogonal Decomposition (Raibert & Craig 1981)**:
   - **Position Subspace $(I - S)$**: Smooth XY wiping trajectory (`circle` or `line`, cosine velocity ramp-in/out) + locked 3D vertical tool orientation, mapped to joint targets via **6-DOF Damped Least Squares CLIK**:
     $$\dot{q}_c = J^T (J J^T + \lambda^2 I_6)^{-1} \begin{bmatrix} v_{\text{des}} + K_p e_p \\ \omega_{\text{des}} + K_o e_o \end{bmatrix}$$
   - **Normal Force Subspace $S$**: Unconditionally stable **1st-order viscous damping admittance** ($\dot{z}_c = \frac{1}{B_z}\,\text{deadband}(F_z - F_{\text{des}})$, eliminating 2nd-order + integral limit cycles on rigid tabletops with $K_{\text{env}} \approx 10^4\text{ N/m}$), fed by 200 Hz in-process Pinocchio GMO (`~9 μs/tick`) + 3-axis hover auto-tare.
2. **3D Tangential-to-Normal Step-Climbing Coupling (Vertical Edge Handling)**:
   - When the end-effector collides laterally with a **90° vertical book/obstacle edge** ($F_{xy} = \sqrt{F_x^2 + F_y^2} > 3.2\text{ N}$), the controller automatically slows XY progression to `0.12×` (preventing pushing the obstacle away) and drives upward climb velocity $\dot{z}_{\text{climb}}$ up to `+3.8 cm/s` until $F_{xy}$ clears, then smoothly glides onto the top surface and resumes constant `5.0 N` wiping!

---

## 2. Real-Hardware Experimental Results (AgileX PiPER, Zero F/T Sensor)

| Real-Hardware Experiment | Target $F_z$ | Mean $F_z$ | $F_z$ RMSE | XY RMS Error | Z Surface Adaptation |
|---|---:|---:|---:|---:|---:|
| **Exp A: Flat-Desk Constant-Force Wipe** (`line:5.0`) | `5.00 N` | **`4.86 N`** | **`1.07 N`** | **`1.73 mm`** | `2.6 mm` (flat) |
| **Exp B: 90° Vertical Book Step-Climbing** (`line:5.0`) | `5.00 N` | `2.12 N` (incl. climb/drop) | — | **`1.67 mm`** | **`17.3 mm` (1.73 cm automatic climb × 2!)** |
| **Exp C: XY Circle Hybrid Wipe** (`circle:5.0`, $R=4.5\text{ cm}$) | `5.00 N` | **`5.03 N`** | `3.69 N` (2nd-order pre-tune) | **`2.79–3.21 mm`** | `10.5 mm` |

### 3D Step-Climbing Over a 1.7 cm Vertical Book Edge (Live Hardware)

![Project 5 3D Step-Climbing Wipe](project5_hybrid_wipe_summary.png)

*At `t = 21.8 s`, the gripper contacts the 90° vertical edge of a 1.7 cm hardcover book (`F_xy > 3.2 N`), automatically climbs `+1.73 cm` (`z: 12.1 → 13.8 cm`), wipes smoothly across the book cover (`t = 22–29 s`), drops back down to the desk when sliding off (`t = 29 s`), and automatically climbs back up a second time on the return stroke (`t = 30.8 s`)!*

### Flat-Desk 1st-Order Viscous Damping Force Regulation (`4.86 N` Mean, `1.07 N` RMSE)

![Project 5 Flat-Desk Wipe](project5_flat_wipe_summary.png)

---

## 3. C++17 Zero-Heap Core & CI Verification

- `core/include/piper_control/control/hybrid_force_position.hpp` & `core/src/control/hybrid_force_position.cpp`
- `tests/unit/test_project5_hybrid_force.cpp`: compiled with `-O2 -Wall -Wextra` (zero warnings), verifies `+1.5 cm` step-surface convergence and benchmarks full 6-DOF DLS-CLIK at **`222 ns/tick`**.
- `tests/integration/test_project5_hybrid_force.py`: integrated into GitHub Actions CI (`58 passed`).
