"""MuJoCo quadrotor for the dq_mpcc SIL: model, actuation and sensors, no ROS.

Plant matches the OCP / MIL model of the authors (quad_config.py, Table II):
  m = 1.08 kg, thrust T in [0, 49.05] N along body z,
  rate controller  w_dot = (w_cmd - w) / tau_rc,  tau_rc = 0.03 s,  |w_cmd| <= 20 rad/s.
The rate loop is realised with a body torque (feedback linearisation),
so the inertia J only sets the torque size, not the response.
"""
import json

import mujoco
import numpy as np

MASS = 1.08
G = 9.81
T_MAX = 5 * G               # 49.05 N
W_MAX = 20.0                # rad/s
TAU_RC = 0.03               # s
J = np.diag([4e-3, 4e-3, 7e-3])   # kg m^2, estimate for a 6-inch racer (not given in the paper)
R_DRONE = 0.20              # m, prop tip to centre
H_DRONE = 0.03              # m, half height of the collision cylinder
TUBE = 0.03                 # m, radius of the gate tube


def _basis(n):
    """Two unit vectors spanning the plane normal to n."""
    n = n / np.linalg.norm(n)
    a = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def build_mjcf(ref, solid_gates=False, show_path=True, n_seg=16, timestep=0.002):
    """MJCF string: floor, drone, 8 gate rings (and the reference path, visual only)."""
    gc = 1 if solid_gates else 0
    geoms = []
    r_ring = ref['gate_radius'] + TUBE          # tube centre, so the inner edge sits at R_gate
    for g, (c, n) in enumerate(zip(np.array(ref['gate_pos']), np.array(ref['gate_normal']))):
        u, v = _basis(n)
        ang = np.linspace(0, 2 * np.pi, n_seg + 1)
        pts = [c + r_ring * (np.cos(a) * u + np.sin(a) * v) for a in ang]
        for k in range(n_seg):
            ft = ' '.join(f'{x:.4f}' for x in np.concatenate([pts[k], pts[k + 1]]))
            geoms.append(f'<geom name="gate{g}_{k}" type="capsule" size="{TUBE}" fromto="{ft}" '
                         f'contype="{gc}" conaffinity="{gc}" rgba="1 0.5 0 1"/>')
    if show_path:
        pos = np.array(ref['pos'])[::4]
        for k in range(len(pos) - 1):
            ft = ' '.join(f'{x:.4f}' for x in np.concatenate([pos[k], pos[k + 1]]))
            geoms.append(f'<geom type="capsule" size="0.008" fromto="{ft}" '
                         f'contype="0" conaffinity="0" rgba="0.2 0.6 1 0.5"/>')
    ixx, iyy, izz = np.diag(J)
    return f"""
<mujoco model="dq_mpcc_quad">
  <option timestep="{timestep}" gravity="0 0 {-G}" integrator="RK4"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <worldbody>
    <light pos="2.5 0 8" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="12 12 0.1" rgba="0.85 0.85 0.85 1"/>
    {chr(10).join(geoms)}
    <body name="quad" pos="0 0 {H_DRONE + 1e-3}">
      <freejoint/>
      <inertial pos="0 0 0" mass="{MASS}" diaginertia="{ixx} {iyy} {izz}"/>
      <geom name="quad_body" type="cylinder" size="{R_DRONE} {H_DRONE}" rgba="0.1 0.1 0.1 0.25"/>
      <geom type="box" size="{R_DRONE * 0.95} 0.012 0.01" euler="0 0 45" contype="0" conaffinity="0" rgba="0.2 0.2 0.2 1"/>
      <geom type="box" size="{R_DRONE * 0.95} 0.012 0.01" euler="0 0 -45" contype="0" conaffinity="0" rgba="0.2 0.2 0.2 1"/>
      <geom type="box" size="0.05 0.012 0.012" pos="0.06 0 0.02" contype="0" conaffinity="0" rgba="1 0 0 1"/>
      <site name="imu"/>
    </body>
  </worldbody>
  <sensor>
    <accelerometer name="acc" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>
"""


class QuadSim:
    """Steps the quadrotor; state in the conventions of dq_mpcc's MujocoInterface."""

    def __init__(self, ref_path, solid_gates=False, show_path=True, timestep=0.002):
        ref = json.load(open(ref_path))
        self.model = mujoco.MjModel.from_xml_string(build_mjcf(ref, solid_gates, show_path, timestep=timestep))
        self.data = mujoco.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.bid = self.model.body('quad').id
        self.quad_geom = self.model.geom('quad_body').id
        self.floor_geom = self.model.geom('floor').id
        self.reset()

    def reset(self):
        """Drone on the floor at the origin, level, at rest (what SilProtocol's RELOAD expects)."""
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.cmd = np.zeros(4)                    # [T, wx, wy, wz]

    def set_cmd(self, thrust, w_cmd):
        self.cmd = np.array([np.clip(thrust, 0.0, T_MAX), *np.clip(w_cmd, -W_MAX, W_MAX)])

    def step(self):
        d = self.data
        R = d.xmat[self.bid].reshape(3, 3)        # body -> world
        w = d.qvel[3:6].copy()                    # body-frame angular velocity (freejoint)
        T, w_cmd = self.cmd[0], self.cmd[1:]
        tau_b = J @ ((w_cmd - w) / TAU_RC) + np.cross(w, J @ w)   # gives w_dot = (w_cmd - w)/tau_rc
        d.xfrc_applied[self.bid, :3] = R @ np.array([0.0, 0.0, T])
        d.xfrc_applied[self.bid, 3:] = R @ tau_b
        mujoco.mj_step(self.model, self.data)

    # --- state, in the conventions of MujocoInterface ---
    def pos(self):
        return self.data.qpos[0:3].copy()          # world [m]

    def quat(self):
        return self.data.qpos[3:7].copy()          # [w, x, y, z], body -> world

    def vel(self):
        return self.data.qvel[0:3].copy()          # world [m/s]

    def omega(self):
        return self.data.qvel[3:6].copy()          # body [rad/s] (freejoint angular velocity is body-frame)

    def accel(self):
        return self.data.sensor('acc').data.copy()    # body specific force, +g at rest [m/s^2]

    def contacts(self):
        """Names of what the drone touches now: 'floor', 'gate<k>'."""
        out = set()
        for c in self.data.contact[:self.data.ncon]:
            if self.quad_geom in (c.geom1, c.geom2):
                other = c.geom2 if c.geom1 == self.quad_geom else c.geom1
                name = self.model.geom(other).name
                out.add(name.split('_')[0] if name else 'other')
        return out