#!/usr/bin/env python3
"""Median ± std per controller over completed runs, next to the paper's Table III."""
import argparse
from pathlib import Path

import pandas as pd

PAPER = {   # Table III (SiL, n=100, median ± std over completed runs)
    'mpcc':        dict(T_min=3.457, T_avg=3.478, delta_max=17.88, delta_avg=12.01, e_c_rmse=5.23,
                        e_l_rmse=1.44, v_max=11.19, omega_rms=5.28, L_p=22.44, solve_median=5.88),
    'dq_ablation': dict(T_min=3.226, T_avg=3.252, delta_max=24.53, delta_avg=15.85, e_c_rmse=12.70,
                        e_l_rmse=1.60, v_max=11.00, omega_rms=5.68, L_p=21.80, solve_median=7.60),
    'dq_exact':    dict(T_min=3.141, T_avg=3.164, delta_max=24.55, delta_avg=15.44, e_c_rmse=12.04,
                        e_l_rmse=1.57, v_max=11.09, omega_rms=5.73, L_p=21.80),
}
METRICS = ['T_min', 'T_avg', 'delta_max', 'delta_avg', 'e_c_rmse', 'e_l_rmse', 'v_max',
           'omega_rms', 'L_p', 'solve_median']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder', help='campaign folder with runs.csv')
    args = ap.parse_args()
    df = pd.read_csv(Path(args.folder) / 'runs.csv')
    for ctrl, g in df.groupby('controller', sort=False):
        ok = g[(g.stop_reason == 'PATH_COMPLETE') & (g.n_laps == 3)]
        print(f'\n=== {ctrl}: {len(ok)}/{len(g)} completed   '
              f'stop reasons: {g.stop_reason.value_counts().to_dict()}')
        if ok.empty:
            continue
        over = (ok.delta_max > 30).sum()
        print(f'    runs with delta_max > R_safe (30 cm): {over}/{len(ok)}   '
              f'worst gate counts: {ok.worst_gate.value_counts().to_dict()}')
        print(f'    {"metric":14s}{"ours (median ± std)":>22s}{"paper":>10s}')
        for mtr in METRICS:
            paper = PAPER.get(ctrl, {}).get(mtr)
            pv = f'{paper:10.3f}' if paper is not None else f'{"-":>10s}'
            print(f'    {mtr:14s}{ok[mtr].median():12.3f} ± {ok[mtr].std():7.3f}{pv}')


if __name__ == '__main__':
    main()