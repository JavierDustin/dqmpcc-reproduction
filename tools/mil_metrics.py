#!/usr/bin/env python3
"""Paper metrics (Table III) from a dq_mpcc MIL/SIL CSV.

Use as a script (prints one run) or import compute() (returns a dict).
"""
import argparse
import json

import numpy as np
import pandas as pd

REF_DEFAULT = '/ws/src/dq_mpcc/controller/path_planing/ref_flat_waypoints.json'


def crossing_times(t, s, levels):
    """Time at which s first reaches each level (linear interpolation).
    s must be (nearly) monotonic: s_nearest or theta from the CSV."""
    out = []
    for lv in levels:
        i = np.argmax(s >= lv)
        if s[i] < lv or i == 0:
            out.append(np.nan)
            continue
        a = (lv - s[i - 1]) / (s[i] - s[i - 1])
        out.append(t[i - 1] + a * (t[i] - t[i - 1]))
    return np.array(out)


def gate_offsets(t, p, gate_pos, gate_normal, near=1.0):
    """For every gate-plane crossing near the gate: (time, gate id, offset from the centre)."""
    rows = []
    for g, (c, n) in enumerate(zip(gate_pos, gate_normal)):
        n = n / np.linalg.norm(n)
        d = (p - c) @ n                                  # signed distance to the gate plane
        idx = np.where(np.sign(d[:-1]) != np.sign(d[1:]))[0]
        for i in idx:
            a = d[i] / (d[i] - d[i + 1])
            pc = p[i] + a * (p[i + 1] - p[i])            # crossing point in the plane
            off = np.linalg.norm(pc - c)
            if off < near:                               # paper: within 2 R_gate of the centre
                rows.append((t[i] + a * (t[i + 1] - t[i]), g, off))
    return sorted(rows)


def compute(csv_path, ref_path=REF_DEFAULT):
    """All metrics of one run, as a dict (NaN where a run has no timed laps)."""
    df = pd.read_csv(csv_path)
    ref = json.load(open(ref_path))
    t = df.t.to_numpy()
    s = df.s_nearest.to_numpy()
    p = df[['px', 'py', 'pz']].to_numpy()
    v = df[['vx', 'vy', 'vz']].to_numpy()
    w = df[['wx', 'wy', 'wz']].to_numpy()

    # Analysis window of the planner: s in [s_analysis_start, s_analysis_end] (entry and exit excluded).
    # 's_lap' and 'N_analysis_laps' in the JSON do not match the gate sequence (one gate-0 to
    # gate-0 lap is ~21 m of s, and the window holds 3 laps), so laps are timed at gate 0 instead.
    ta, tb = crossing_times(t, s, [ref['s_analysis_start'], ref['s_analysis_end']])
    tol = 0.2                                            # [s] the window edges sit on gate 0
    all_cross = gate_offsets(t, p, np.array(ref['gate_pos']), np.array(ref['gate_normal']))
    g0 = np.array([r[0] for r in all_cross if r[1] == 0 and ta - tol <= r[0] <= tb + tol])
    laps = np.diff(g0)
    if len(laps) == 0:
        return dict(n_laps=0)
    t0, t1 = g0[0], g0[-1]
    win = (t >= t0) & (t <= t1)

    # Gate offsets inside the timed laps
    gates = [r for r in all_cross if t0 <= r[0] < t1]
    offs = np.array([r[2] for r in gates])
    worst = max(gates, key=lambda r: r[2]) if gates else (np.nan, -1, np.nan)

    # Contouring / lag error against the nearest path point (paper, Table III)
    s_ref = np.array(ref['s'])
    tang = np.array(ref['tang'])
    tan_sn = np.stack([np.interp(df.s_nearest, s_ref, tang[:, k]) for k in range(3)], axis=1)
    tan_sn /= np.linalg.norm(tan_sn, axis=1, keepdims=True)
    e = p - df[['px_ref_sn', 'py_ref_sn', 'pz_ref_sn']].to_numpy()
    e_l = np.einsum('ij,ij->i', e, tan_sn)
    e_c = np.linalg.norm(e - e_l[:, None] * tan_sn, axis=1)

    path_len = np.linalg.norm(np.diff(p[win], axis=0), axis=1).sum()
    return dict(
        n_laps=len(laps),
        laps=np.round(laps, 3).tolist(),
        T_min=float(np.min(laps)),
        T_avg=float(np.mean(laps)),
        n_gates=len(offs),
        delta_max=100 * float(offs.max()) if len(offs) else np.nan,     # cm
        delta_avg=100 * float(offs.mean()) if len(offs) else np.nan,    # cm
        worst_gate=int(worst[1]),
        e_c_rmse=100 * float(np.sqrt(np.mean(e_c[win] ** 2))),          # cm
        e_l_rmse=100 * float(np.sqrt(np.mean(e_l[win] ** 2))),          # cm
        v_max=float(np.linalg.norm(v[win], axis=1).max()),
        omega_rms=float(np.sqrt(np.mean(np.sum(w[win] ** 2, axis=1)))),
        L_p=float(path_len / len(laps)),                                # m per lap
        solve_median=float(df.solve_ms[win].median()),
        solve_p99=float(df.solve_ms[win].quantile(0.99)),
        R_safe=100 * ref['gate_safe_radius'],
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--ref', default=REF_DEFAULT)
    args = ap.parse_args()
    m = compute(args.csv, args.ref)
    print(f'file          {args.csv}')
    if m['n_laps'] == 0:
        print('no timed laps (run did not reach the analysis window)')
        return
    print(f'laps          {m["laps"]}  ->  T_min = {m["T_min"]:.3f} s, T_avg = {m["T_avg"]:.3f} s')
    print(f'gate crossings {m["n_gates"]} (expected {8 * m["n_laps"]} = 8 gates x {m["n_laps"]} laps)')
    print(f'delta_max     {m["delta_max"]:.2f} cm at gate {m["worst_gate"]}   (R_safe = {m["R_safe"]:.0f} cm)')
    print(f'delta_avg     {m["delta_avg"]:.2f} cm')
    print(f'e_c_rmse      {m["e_c_rmse"]:.2f} cm')
    print(f'e_l_rmse      {m["e_l_rmse"]:.2f} cm')
    print(f'v_max         {m["v_max"]:.2f} m/s')
    print(f'omega_rms     {m["omega_rms"]:.2f} rad/s')
    print(f'L_p           {m["L_p"]:.2f} m/lap')
    print(f'solve_ms      median {m["solve_median"]:.2f}, p99 {m["solve_p99"]:.2f}')


if __name__ == '__main__':
    main()