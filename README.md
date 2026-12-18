# dqmpcc_ws: reproducing DQ-MPCC (LASER-Robotics/dq_mpcc, RA-L 2026)

Everything runs in Docker (`dqmpcc:humble`), so it never touches ~/acados (v0.6, used by px4-mpc).

| | |
|--|--|
| Image | ROS 2 Humble, acados v0.5.4 in /opt/acados, CasADi 3.7.2, numpy 1.26, scipy 1.15, mujoco 3.17, optuna |
| Workspace | this folder, mounted at /ws; build as user `dev` (same UID as the host) |
| ROS_DOMAIN_ID | 42 (kept apart from px4-mpc) |

## Use

```bash
~/dqmpcc_ws/docker/run.sh          # start the container (extra terminals: docker exec -it dqmpcc bash)
```

Rebuild image: `docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) -t dqmpcc:humble ~/dqmpcc_ws/docker`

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
```

## Notes

- `src/dq_stub_msgs/`: `quadrotor_msgs` and `mav_manager_srv` are not released anywhere public, so these
  are stubs. Fields come from kr_mav_control. dq_mpcc uses only TRPYCommand.thrust / angular_velocity /
  aux.enable_motors and the Vec4 type.
- "NMPC generated code NOT found" at build time is expected: the repo has no NMPC generator.
- "Gauss-Newton Hessian approximation with EXTERNAL cost type" warning at codegen: comes from the authors' setup, same acados version.
- MuJoCo simulator: not released by the authors, to be written (stage 3).
