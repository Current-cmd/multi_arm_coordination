#!/usr/bin/env python3
"""Plot a sysmon.py CSV: CPU usage (total + per process group), GPU usage, temperatures.

Usage: plot_sysmon.py IN.csv OUT.png [--title TEXT] [--marks marks.csv]
marks.csv (optional): elapsed_s,label rows drawn as vertical lines (e.g. round starts).
"""
import argparse
import csv

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('png')
    ap.add_argument('--title', default='System load during the simulation')
    ap.add_argument('--marks')
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.csv)))
    t = [num(r['elapsed_s']) for r in rows]
    col = lambda k: [num(r[k]) for r in rows]  # noqa: E731
    groups = [k for k in rows[0] if k.startswith('cpu_') and k.endswith('_pct') and k != 'cpu_total_pct']

    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    ax[0].plot(t, col('cpu_total_pct'), color='black', lw=1.6, label='total')
    for k in groups:
        ax[0].plot(t, col(k), lw=1.0, label=k[4:-4])
    ax[0].set_ylabel('CPU % (all 12 threads)')
    ax[0].legend(loc='upper right', fontsize=8, ncol=3)

    ax[1].plot(t, col('gpu_util_pct'), color='tab:green', label='GPU util %')
    ax1b = ax[1].twinx()
    ax1b.plot(t, col('gpu_power_w'), color='tab:olive', lw=0.9, label='GPU power W')
    ax[1].set_ylabel('GPU util %')
    ax1b.set_ylabel('GPU power W')
    ax[1].legend(loc='upper left', fontsize=8)
    ax1b.legend(loc='upper right', fontsize=8)

    ax[2].plot(t, col('cpu_pkg_temp_c'), color='tab:red', label='CPU package')
    ax[2].plot(t, col('cpu_core_max_temp_c'), color='tab:orange', lw=0.8, label='CPU hottest core')
    ax[2].plot(t, col('gpu_temp_c'), color='tab:green', label='GPU')
    ax[2].set_ylabel('Temperature °C')
    ax[2].set_xlabel('time since monitoring started [s]')
    ax[2].legend(loc='upper left', fontsize=8)

    if a.marks:
        epoch0 = num(rows[0]['epoch']) - t[0]
        for r in csv.reader(open(a.marks)):
            x = num(r[0])
            if x > 1e9:  # epoch seconds -> seconds since monitoring started
                x -= epoch0
            for axis in ax:
                axis.axvline(x, color='grey', ls=':', lw=0.8)
            ax[0].text(x, ax[0].get_ylim()[1] * 0.97, r[1], rotation=90, va='top', fontsize=7, color='grey')
    for axis in ax:
        axis.grid(alpha=0.3)
    fig.suptitle(a.title)
    fig.tight_layout()
    fig.savefig(a.png, dpi=110)


if __name__ == '__main__':
    main()
