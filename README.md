# dqmpcc_ws: reproducing DQ-MPCC (LASER-Robotics/dq_mpcc, RA-L 2026)

Everything runs in Docker (`dqmpcc:humble`), so it never touches ~/acados (v0.6, used by px4-mpc).

| | |
|--|--|
| Image | ROS 2 Humble, acados v0.5.4 in /opt/acados, CasADi 3.7.2, numpy 1.26, scipy 1.15, mujoco 3.17, optuna |
| Workspace | this folder, mounted at /ws; build as user `dev` (same UID as the host) |
| ROS_DOMAIN_ID | 42 (kept apart from px4-mpc) |

## Layout

| Path | Contents |
|--|--|
| `docker/` | Dockerfile and `run.sh` |
| `src/dq_mpcc/` | authors' repo (submodule, commit c34c72c, unmodified) |
| `src/dq_stub_msgs/` | stub `quadrotor_msgs` / `mav_manager_srv` (see Notes) |
| `sim/` | our MuJoCo SIL simulator: `quad_sim.py` (model), `mujoco_sim_node.py` (ROS 2 node), `test_quad_sim.py` |
| `tools/` | `mil_metrics.py` (metrics of one run), `run_campaign.py` (n-seed SIL campaign), `summarize_campaign.py` |
| `runs/` | results; only campaign `runs.csv` / `args.txt` are tracked |
| `notes/` | write-up of [issue #1](https://github.com/JavierDustin/dqmpcc-reproduction/issues/1) |

## Start the container

```bash
git clone --recurse-submodules https://github.com/JavierDustin/dqmpcc-reproduction.git ~/dqmpcc_ws
docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) -t dqmpcc:humble ~/dqmpcc_ws/docker   # once
~/dqmpcc_ws/docker/run.sh          # start the container (extra terminals: docker exec -it dqmpcc bash)
```

ROS and `/ws/install` are sourced by `.bashrc` inside the container. `build/` and `install/` live in the
mounted folder, so a new container needs no rebuild.

## Build (inside the container)

```bash
cd /ws/src/dq_mpcc/controller
python3 ocp_generation/generate_mpcc_ocp.py
python3 ocp_generation/generate_dq_mpcc_ablation_ocp.py
python3 ocp_generation/generate_dq_mpcc_ocp.py
cd /ws
colcon build --packages-select quadrotor_msgs mav_manager_srv     # first: quadrotor_mpc doesn't declare mav_manager_srv
source install/setup.bash
colcon build --packages-select quadrotor_mpc --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Check the simulator: `python3 /ws/sim/test_quad_sim.py` (6 offline checks).

## Run

Each controller writes its CSV to the current folder, always under the same name, so `cd` into a results
folder first and rename a CSV before the next run if you want to keep it.

| Controller | MIL executable | SIL launch | CSV |
|--|--|--|--|
| MPCC | `mpcc_mil` | `sil_mpcc.launch.py` | `mpcc_{mil,sil}_results.csv` |
| DQ-MPCC deployed (J_l⁻¹ = I) | `dq_mpcc_ablation_mil` | `sil_dq_ablation.launch.py` | `dq_mpcc_ablation_{mil,sil}_results.csv` |
| DQ-MPCC exact J_l⁻¹ | — | `sil_dq_mpcc.launch.py` | `dq_mpcc_sil_results.csv` |

### MIL (authors' RK4 plant, no simulator)

```bash
mkdir -p /ws/runs/mil && cd /ws/runs/mil
ros2 run quadrotor_mpc mpcc_mil --pareto /ws/src/dq_mpcc/config/mpcc_deployed.json t76
ros2 run quadrotor_mpc dq_mpcc_ablation_mil --pareto /ws/src/dq_mpcc/config/dq_mpcc_deployed.json t46
python3 /ws/tools/mil_metrics.py mpcc_mil_results.csv
```

### SIL, one run with the MuJoCo viewer (two terminals)

```bash
# terminal A: simulator (pass-through gates, paper odometry noise)
python3 /ws/sim/mujoco_sim_node.py --noise --seed 1

# terminal B: controller
mkdir -p /ws/runs/sil && cd /ws/runs/sil
ros2 launch quadrotor_mpc sil_dq_ablation.launch.py     # or sil_mpcc / sil_dq_mpcc
python3 /ws/tools/mil_metrics.py dq_mpcc_ablation_sil_results.csv
```

Restart the simulator (Ctrl-C, run again) before every run: the drone must start on the floor at the origin.
In the viewer, the orange rings are the gates and the thin blue line is the reference path (visual only);
the flown trajectory is in the CSV.

Simulator options: `--headless` (no viewer), `--solid-gates` (gates collide; default pass-through as in
Table III), `--seed`, `--pub-rate` (odom/IMU rate, default 250 Hz).

### SIL campaign (n seeds, headless, one terminal)

```bash
python3 /ws/tools/run_campaign.py --n 20                          # mpcc + dq_ablation, interleaved per seed
python3 /ws/tools/run_campaign.py --controllers dq_exact --n 20
python3 /ws/tools/summarize_campaign.py /ws/runs/campaign_<date>_<time>
```

Each run starts a fresh simulator. Campaigns use ROS_DOMAIN_ID 43, so they don't see interactive work on 42.
Other options: `--no-noise`, `--p0-random` (authors' random start), `--seed0`, `--out`, `--run-timeout`.
`summarize_campaign.py` prints median ± std over completed runs next to the paper's Table III values.

## Results (SIL, n = 20, median)

| | T_min [s] | δ_max [cm] | e_c [cm] | e_l [cm] | runs δ_max > 30 cm |
|--|--|--|--|--|--|
| MPCC | 3.463 (paper 3.457) | 18.21 (17.88) | 5.07 (5.23) | 1.44 (1.44) | 0/20 |
| DQ-MPCC deployed | 3.253 (3.226) | 29.52 (24.53) | 12.94 (12.70) | 1.49 (1.60) | 5/20 |
| DQ-MPCC exact | 3.231 (3.141) | 30.29 (24.55) | 13.05 (12.04) | 1.47 (1.57) | 14/20 |

MPCC matches the paper. Both DQ-MPCC variants have δ_max about 5 cm above the paper, always at gate 5; see
[issue #1](https://github.com/JavierDustin/dqmpcc-reproduction/issues/1) and
`notes/issue_dq_mpcc_gate5_delta.md`.

## Notes

- `src/dq_stub_msgs/`: `quadrotor_msgs` and `mav_manager_srv` are not released anywhere public, so these
  are stubs. Fields come from kr_mav_control. dq_mpcc uses only TRPYCommand.thrust / angular_velocity /
  aux.enable_motors and the Vec4 type.
- "NMPC generated code NOT found" at build time is expected: the repo has no NMPC generator.
- "Gauss-Newton Hessian approximation with EXTERNAL cost type" warning at codegen: comes from the authors' setup, same acados version.
- MuJoCo simulator: not released by the authors, so `sim/` is ours. Rigid body (1.08 kg,
  J = diag(4e-3, 4e-3, 7e-3)) with the rate loop τ = J(ω_cmd − ω)/τ_rc + ω × Jω, 2 ms RK4 step, paced to the
  wall clock (the controller uses steady_clock).
