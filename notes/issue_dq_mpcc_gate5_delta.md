# DQ-MPCC reproduction: gate-crossing offset δ_max ≈ 29.5 cm at gate 5 (paper: 24.5 cm)

## Summary

Reproduction of [LASER-Robotics/dq_mpcc](https://github.com/LASER-Robotics/dq_mpcc) (RA-L 2026) at commit `c34c72c`, with the deployed gains (MPCC trial 76, DQ-MPCC trial 46).

- **MPCC** reproduces Table III to within ±0.6 cm / ±0.007 s on every metric.
- **DQ-MPCC** matches on lap time (−6.1 % vs MPCC; paper −6.7 %), e_c, e_l, v_max and L_p. It does **not** match on the gate-crossing offset:
  - δ_max = **29.52 ± 0.62 cm** against 24.53 ± 0.73 cm in the paper.
  - 5/20 runs exceed R_safe = 30 cm.
  - The worst crossing is **always gate 5** (20/20 runs).
- The exact-J_l⁻¹ variant (`dq_mpcc`) shows the same thing: δ_max 30.29 cm, 14/20 runs over R_safe, always gate 5. Its lap-time gain over the ablation is only 0.7 % (paper 2.6 %).
- **The authors' own model-in-the-loop (`dq_mpcc_ablation_mil`, RK4 plant, deterministic, none of my code) gives the same thing: 29.8 cm at gate 5 on all three laps.** So the gap is already in the released controller, gains and reference, not in my simulator.

## Setup

| | |
|--|--|
| Repo | `LASER-Robotics/dq_mpcc` @ `c34c72c` (2026-11-13), unmodified |
| Solver | acados **v0.5.4**, CasADi **3.7.2** (versions tested by the authors) |
| Environment | Docker, ROS 2 Humble (Ubuntu 22.04), numpy 1.26.4, scipy 1.15.3, MuJoCo 3.17.0, x86 laptop |
| Gains | `config/mpcc_deployed.json` (t76), `config/dq_mpcc_deployed.json` (t46); `scripts/validate_release.py` passes |
| Not released, written by me | `quadrotor_msgs` / `mav_manager_srv` (stub message packages), MuJoCo SIL simulator |

**My SIL simulator** follows the interface in `controller/include/quadrotor_mpc/mujoco/` and Table II. It uses m = 1.08 kg, T ∈ [0, 49.05] N and |ω_cmd| ≤ 20 rad/s. The first-order rate loop (τ_rc = 30 ms) is realised by feedback-linearised body torque. The physics runs in real time at 500 Hz, with odom/IMU at 250 Hz. The gates are pass-through. Odometry noise as in Sec. VI (σ = 1 cm, 0.5°, 0.01 m/s, 0.035 rad/s).

## Metric definitions

These follow the Table III notes. Two of them are my own choices:

- Gate crossing: sign change of nₖᵀ(p − gₖ) within 2·R_gate (1.0 m) of the centre. δ is the in-plane offset from the centre.
- Laps: timed between successive gate-0 crossings inside [s_analysis_start, s_analysis_end].
  ⚠ In `ref_flat_waypoints.json`, `s_lap` = 31.7 m and `N_analysis_laps` = 2 do not match the gate sequence: one gate-0 to gate-0 lap is ~21 m of s, and the window holds 3 laps.
- e_c / e_l: against the nearest path point (`s_nearest`, `*_ref_sn`), split along the path tangent.

## Results

### SIL, n = 20 seeds per controller (median ± std over completed runs)

| Metric | MPCC (ours) | MPCC (paper) | DQ-MPCC (ours) | DQ-MPCC (paper) | exact J_l⁻¹ (ours) | exact J_l⁻¹ (paper) |
|--|--:|--:|--:|--:|--:|--:|
| completed | 20/20 | 92/100 | 20/20 | 90/100 | 20/20 | – |
| T_min [s] | 3.463 ± 0.007 | 3.457 | 3.253 ± 0.004 | 3.226 | 3.231 ± 0.003 | 3.141 |
| T_avg [s] | 3.478 ± 0.004 | 3.478 | 3.273 ± 0.002 | 3.252 | 3.241 ± 0.001 | 3.164 |
| **δ_max [cm]** | 18.21 ± 0.52 | 17.88 | **29.52 ± 0.62** | **24.53** | **30.29 ± 0.84** | **24.55** |
| δ_avg [cm] | 12.57 ± 0.17 | 12.01 | 17.51 ± 0.17 | 15.85 | 17.82 ± 0.25 | 15.44 |
| e_c RMSE [cm] | 5.07 ± 0.06 | 5.23 | 12.94 ± 0.05 | 12.70 | 13.05 ± 0.05 | 12.04 |
| e_l RMSE [cm] | 1.44 ± 0.02 | 1.44 | 1.49 ± 0.02 | 1.60 | 1.47 ± 0.02 | 1.57 |
| v_max [m/s] | 11.26 | 11.19 | 11.05 | 11.00 | 11.10 | 11.09 |
| ω_rms [rad/s] | 5.06 | 5.28 | 5.46 | 5.68 | 5.52 | 5.73 |
| L_p [m/lap] | 22.50 | 22.44 | 22.03 | 21.80 | 21.96 | 21.80 |
| runs with δ_max > R_safe | 0/20 | – | **5/20** | – | **14/20** | – |
| worst gate | 6 (18), 2, 5 | – | **5 (20/20)** | – | **5 (20/20)** | – |

### MIL: the authors' plant, no simulator of mine

```bash
ros2 run quadrotor_mpc mpcc_mil --pareto <repo>/config/mpcc_deployed.json t76
ros2 run quadrotor_mpc dq_mpcc_ablation_mil --pareto <repo>/config/dq_mpcc_deployed.json t46
```

| | T_min [s] | δ_max [cm] | worst gate |
|--|--:|--:|--:|
| MPCC MIL | 3.540 | 17.47 | 5 |
| DQ-MPCC MIL | 3.289 | **29.81** | **5** |

DQ-MPCC MIL δ per gate, on the three timed laps [cm]:

| gate | 0 | 1 | 2 | 3 | 4 | **5** | 6 | 7 |
|--|--|--|--|--|--|--|--|--|
| δ | 24.8 / 25.0 / 25.4 | 14.2 / 12.7 / 12.7 | 16.4 / 15.8 / 15.8 | 5.2 / 4.9 / 4.9 | 16.7 / 16.7 / 16.8 | **29.8 / 29.7 / 29.7** | 23.0 / 23.0 / 23.8 | 24.3 / 24.2 / 23.5 |

## Is the gate-5 pose wrong?

- `gates.npz` and the gate fields of `ref_flat_waypoints.json` are identical.
- The reference passes 10–14 cm from **every** gate centre (gate 5: 10 cm), so the gates and the reference agree.
- **Gates 2 and 5 are crossed at ~44° to their normal.** The other gates are crossed at 1–20°. Gates 2 and 5 share the same normal (a point-symmetric pair of the figure-8), which looks deliberate, not a typo.
- Re-measuring δ with every gate normal set to the reference tangent (gates perpendicular to the path):

  | | released normals | path-aligned normals |
  |--|--:|--:|
  | MPCC | 18.21 | 17.99 |
  | DQ-MPCC | 29.52 | 27.31 (still gate 5) |
  | exact J_l⁻¹ | 30.29 | 28.71 (still gate 5) |

  The 44° tilt explains only ~2 cm of the ~5 cm gap. DQ-MPCC really swings wide at gate 5.

## Open questions (for the authors)

1. Are the gate layout, `ref_flat_waypoints.json` and the deployed gains in the repo the ones behind Table III? An earlier layout or reference, for example with gates 2/5 less oblique, could explain both gaps.
2. How is δ computed in the tuning and validation scripts (not released): in the gate plane with these normals, or another way?
3. What does "randomized warm-start" (Sec. VI) randomise: `SIL_P0_RANDOM`, the solver initial guess, or something else?
4. Could the MuJoCo simulator, or at least its model (inertia, motor/thrust dynamics, drag, latency), be released?

## Next steps

- [ ] Post questions 1–4 as an issue on LASER-Robotics/dq_mpcc (optional)
- [ ] Investigate gate 5: DQ-MPCC vs MPCC trajectories, and the lag/contour split around the gate-5 crossing
- [ ] n = 100 campaign (optional: the std is already small at n = 20)
