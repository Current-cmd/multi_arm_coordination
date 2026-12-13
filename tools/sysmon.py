#!/usr/bin/env python3
"""Sample CPU/GPU usage and temperatures to a CSV until interrupted (SIGINT/SIGTERM).

Usage: sysmon.py OUT.csv [--interval 1.0] [--match lib/franka_coord/,rviz2,robot_state_publisher,ffmpeg]
Columns: wall time, elapsed s, total CPU %, per-group CPU % (of one core x ncores = 100% each core),
load1, mem used %, CPU package temp, max core temp, GPU util %, GPU mem MiB, GPU temp, GPU power W.
"""
import argparse
import csv
import glob
import os
import signal
import subprocess
import time

TICK = os.sysconf('SC_CLK_TCK')


def cpu_times():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    idle = v[3] + v[4]
    return sum(v), idle


def proc_ticks(patterns):
    """{pattern: utime+stime ticks summed over processes whose cmdline contains it}."""
    out = {p: 0 for p in patterns}
    for d in glob.glob('/proc/[0-9]*'):
        try:
            with open(d + '/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
            if not cmd or 'sysmon.py' in cmd:
                continue
            with open(d + '/stat') as f:
                st = f.read().rsplit(')', 1)[1].split()
            ticks = int(st[11]) + int(st[12])
        except (OSError, IndexError, ValueError):
            continue
        for p in patterns:
            if p in cmd:
                out[p] += ticks
                break
    return out


def thermal():
    pkg = None
    cores = []
    for z in glob.glob('/sys/class/thermal/thermal_zone*'):
        try:
            t = open(z + '/type').read().strip()
            v = int(open(z + '/temp').read()) / 1000.0
        except (OSError, ValueError):
            continue
        if t == 'x86_pkg_temp':
            pkg = v
    for h in glob.glob('/sys/class/hwmon/hwmon*'):
        try:
            if open(h + '/name').read().strip() != 'coretemp':
                continue
        except OSError:
            continue
        for f in glob.glob(h + '/temp*_input'):
            try:
                cores.append(int(open(f).read()) / 1000.0)
            except (OSError, ValueError):
                pass
    return pkg, (max(cores) if cores else None)


def gpu():
    try:
        r = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,temperature.gpu,power.draw',
                            '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=5)
        return [float(x) for x in r.stdout.strip().split(',')]
    except Exception:
        return [None] * 4


def mem_used_pct():
    m = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':')
            m[k] = int(v.split()[0])
    return 100.0 * (m['MemTotal'] - m['MemAvailable']) / m['MemTotal']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--interval', type=float, default=1.0)
    ap.add_argument('--match', default='lib/franka_coord/,rviz2,robot_state_publisher,ffmpeg')
    a = ap.parse_args()
    groups = [p for p in a.match.split(',') if p]
    ncpu = os.cpu_count()

    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))

    names = {p: 'cpu_' + p.strip('/').split('/')[-1] for p in groups}
    cols = ['time', 'epoch', 'elapsed_s', 'cpu_total_pct'] + [names[p] + '_pct' for p in groups] + [
        'load1', 'mem_used_pct', 'cpu_pkg_temp_c', 'cpu_core_max_temp_c',
        'gpu_util_pct', 'gpu_mem_mib', 'gpu_temp_c', 'gpu_power_w']
    t0 = time.time()
    tot0, idle0 = cpu_times()
    pt0 = proc_ticks(groups)
    w0 = time.time()
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(cols)
        while not stop[0]:
            time.sleep(a.interval)
            tot, idle = cpu_times()
            pt = proc_ticks(groups)
            now = time.time()
            dt = now - w0
            cpu = 100.0 * (1 - (idle - idle0) / max(1, tot - tot0))
            # per group: % of the whole machine (all cores), comparable with cpu_total_pct
            grp = [100.0 * max(0, pt[p] - pt0[p]) / TICK / dt / ncpu for p in groups]
            tot0, idle0, pt0, w0 = tot, idle, pt, now
            pkg, core = thermal()
            g = gpu()
            w.writerow([time.strftime('%H:%M:%S'), round(now, 2), round(now - t0, 1), round(cpu, 1)] +
                       [round(x, 1) for x in grp] +
                       [os.getloadavg()[0], round(mem_used_pct(), 1), pkg, core] + g)
            f.flush()


if __name__ == '__main__':
    main()
