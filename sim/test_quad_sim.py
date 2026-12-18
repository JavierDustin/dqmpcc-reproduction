#!/usr/bin/env python3
"""Offline checks of quad_sim.py (no ROS, faster than real time)."""
import argparse

import numpy as np

from quad_sim import MASS, G, TAU_RC, QuadSim


def run(sim, seconds, thrust, w_cmd=(0, 0, 0)):
    sim.set_cmd(thrust, w_cmd)
    for _ in range(int(round(seconds / sim.dt))):
        sim.step()


def check(name, ok, detail):
    print(f'[{"PASS" if ok else "FAIL"}] {name}: {detail}')
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ref', default='/ws/src/dq_mpcc/controller/path_planing/ref_flat_waypoints.json')
    args = ap.parse_args()
    sim = QuadSim(args.ref, show_path=False)
    ok = True

    # 1. At rest on the floor: contact with the floor, accelerometer reads +g
    run(sim, 0.5, 0.0)
    ok &= check('rest', 'floor' in sim.contacts() and abs(sim.accel()[2] - G) < 0.05,
                f'contacts={sim.contacts()}, acc_z={sim.accel()[2]:.3f} (expect {G})')

    # 2. Climb: T = 1.2 m g for 1 s  ->  a = 0.2 g, so v_z = 1.96 m/s and z rises ~0.98 m
    z0 = sim.pos()[2]
    run(sim, 1.0, 1.2 * MASS * G)
    vz, dz = sim.vel()[2], sim.pos()[2] - z0
    ok &= check('climb', abs(vz - 0.2 * G) < 0.05 and abs(dz - 0.1 * G) < 0.05,
                f'v_z={vz:.3f} (expect {0.2 * G:.3f}), dz={dz:.3f} (expect {0.1 * G:.3f})')

    # 3. Hover thrust: velocity stays constant
    v_before = sim.vel()[2]
    run(sim, 1.0, MASS * G)
    ok &= check('hover thrust', abs(sim.vel()[2] - v_before) < 0.02,
                f'v_z {v_before:.3f} -> {sim.vel()[2]:.3f}')

    # 4. Yaw-rate step 2 rad/s: 63 % of the step after tau_rc
    run(sim, TAU_RC, MASS * G, (0, 0, 2.0))
    wz = sim.omega()[2]
    ok &= check('rate step (tau_rc)', abs(wz - 2.0 * (1 - np.exp(-1))) < 0.05,
                f'w_z(tau)={wz:.3f} (expect {2.0 * (1 - np.exp(-1)):.3f})')
    run(sim, 0.5, MASS * G, (0, 0, 0))

    # 5. Conventions: positive roll rate tilts body z toward -y (right-hand rule about x)
    run(sim, 0.2, MASS * G, (1.0, 0, 0))
    q = sim.quat()                                  # [w, x, y, z]
    ok &= check('quat order [w,x,y,z]', q[1] > 0.05 and abs(np.linalg.norm(q) - 1) < 1e-6,
                f'q={np.round(q, 3)} (qx > 0 after a positive roll)')
    run(sim, 0.3, 0.0, (0, 0, 0))

    # 6. Reset puts the drone back where RELOAD expects it
    sim.reset()
    ok &= check('reset', np.linalg.norm(sim.pos()[:2]) < 0.3 and np.linalg.norm(sim.vel()) < 0.1,
                f'pos={np.round(sim.pos(), 3)}')

    print('ALL PASS' if ok else 'SOME CHECKS FAILED')


if __name__ == '__main__':
    main()