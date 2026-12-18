#!/usr/bin/env python3
"""SIL Monte Carlo campaign: n seeds per controller, one fresh simulator per run.

Per run: start mujoco_sim_node (headless, noise, seed k) -> run the authors' SIL executable
-> stop the simulator -> keep the CSV and logs -> compute the metrics -> append a row to runs.csv.
Run summarize_campaign.py on the output folder afterwards (or while it runs).
"""
import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, '/ws/tools')
from mil_metrics import compute  # noqa: E402

CONTROLLERS = {   # name: (SIL executable, deployed gains from the paper)
    'mpcc': ('mpcc_sil', '/ws/src/dq_mpcc/config/mpcc_deployed.json'),
    'dq_ablation': ('dq_mpcc_ablation_sil', '/ws/src/dq_mpcc/config/dq_mpcc_deployed.json'),
    'dq_exact': ('dq_mpcc_sil', '/ws/src/dq_mpcc/config/dq_mpcc_deployed.json'),
}
SIM = '/ws/sim/mujoco_sim_node.py'
FIELDS = ['controller', 'seed', 'stop_reason', 'wall_s', 'n_laps', 'T_min', 'T_avg', 'n_gates',
          'delta_max', 'delta_avg', 'worst_gate', 'e_c_rmse', 'e_l_rmse', 'v_max', 'omega_rms',
          'L_p', 'solve_median', 'solve_p99', 'csv']


def stop(proc, timeout=10):
    """SIGTERM the whole process group (ros2 run starts a child), SIGKILL if it hangs."""
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def one_run(ctrl, seed, out, args, env):
    exe, gains = CONTROLLERS[ctrl]
    tag = f'{ctrl}_s{seed:03d}'
    run_dir = out / 'work' / tag
    run_dir.mkdir(parents=True, exist_ok=True)
    sim_cmd = ['python3', SIM, '--headless', '--seed', str(seed)]
    if not args.no_noise:
        sim_cmd.append('--noise')
    sil_env = dict(env, QUAD_NAME='quadrotor', QUADROTOR_RESULTS_DIR=str(run_dir / 'results'))
    if args.p0_random:
        sil_env.update(SIL_P0_RANDOM='1', SIL_P0_SEED=str(seed))

    t0 = time.monotonic()
    with open(run_dir / 'sim.log', 'w') as sim_log, open(run_dir / 'sil.log', 'w') as sil_log:
        sim = subprocess.Popen(sim_cmd, stdout=sim_log, stderr=subprocess.STDOUT,
                               env=env, cwd=run_dir, start_new_session=True)
        time.sleep(args.sim_warmup)
        sil = subprocess.Popen(['ros2', 'run', 'quadrotor_mpc', exe, '--pareto', gains],
                               stdout=sil_log, stderr=subprocess.STDOUT,
                               env=sil_env, cwd=run_dir, start_new_session=True)
        try:
            sil.wait(timeout=args.run_timeout)
        except subprocess.TimeoutExpired:
            pass
        stop(sil)
        stop(sim)
    wall = time.monotonic() - t0

    log = (run_dir / 'sil.log').read_text(errors='replace')
    m = re.search(r'RUN ended — reason: ([A-Z_]+)', log)
    reason = m.group(1) if m else ('TIMEOUT' if wall >= args.run_timeout else 'NO_RESULT')
    lag = (run_dir / 'sim.log').read_text(errors='replace').count('behind real time')
    if lag:
        reason += f'+SIM_LAG{lag}'

    row = dict(controller=ctrl, seed=seed, stop_reason=reason, wall_s=round(wall, 1))
    src = run_dir / f'{exe}_results.csv'
    if src.exists():
        dst = out / f'{tag}.csv'
        src.replace(dst)
        row['csv'] = dst.name
        met = compute(dst)
        row.update({k: met[k] for k in FIELDS if k in met})
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--controllers', nargs='+', default=['mpcc', 'dq_ablation'], choices=list(CONTROLLERS))
    ap.add_argument('--n', type=int, default=20, help='seeds per controller')
    ap.add_argument('--seed0', type=int, default=1)
    ap.add_argument('--out', default=None, help='default: /ws/runs/campaign_<date>_<time>')
    ap.add_argument('--domain', type=int, default=43, help='ROS_DOMAIN_ID, apart from interactive work (42)')
    ap.add_argument('--no-noise', action='store_true')
    ap.add_argument('--p0-random', action='store_true', help="authors' SIL_P0_RANDOM start (off by default)")
    ap.add_argument('--sim-warmup', type=float, default=2.0)
    ap.add_argument('--run-timeout', type=float, default=120.0)
    args = ap.parse_args()

    out = Path(args.out or time.strftime('/ws/runs/campaign_%Y%m%d_%H%M%S'))
    out.mkdir(parents=True, exist_ok=True)
    (out / 'args.txt').write_text(' '.join(sys.argv) + '\n')
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    table = out / 'runs.csv'
    new = not table.exists()
    seeds = range(args.seed0, args.seed0 + args.n)
    total, k = len(seeds) * len(args.controllers), 0
    with open(table, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction='ignore')
        if new:
            w.writeheader()
        for seed in seeds:                       # interleave controllers: drift affects both alike
            for ctrl in args.controllers:
                k += 1
                row = one_run(ctrl, seed, out, args, env)
                w.writerow(row)
                f.flush()
                tm = row.get('T_min', float('nan'))
                dm = row.get('delta_max', float('nan'))
                print(f'[{k}/{total}] {ctrl:12s} seed {seed:3d}  {row["stop_reason"]:15s} '
                      f'T_min {tm:.3f}  delta_max {dm:5.1f} cm  ({row["wall_s"]:.0f} s)', flush=True)
    print(f'done -> {table}')


if __name__ == '__main__':
    main()