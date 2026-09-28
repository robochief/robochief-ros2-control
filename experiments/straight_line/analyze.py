#!/usr/bin/env python3
"""Analyse straight-line runs.

  analyze.py RUN_DIR            RUN_DIR/{bag/, meta.json} -> metrics.json, run.png
  analyze.py --summary DIR      every metrics.json under DIR -> summary.csv,
                                summary.md, summary_*.png

Ground truth is Vicon: position is resampled to 200 Hz, differentiated and
low-passed at 10 Hz. Phases come from the runner's own timing in meta.json.
"""
import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

FS = 200.0
LP_HZ = 10.0
TOPICS = {
    'cmd': '/cmd_vel',
    'odom': '/odom',
    'gyro': '/omni_drive_controller/controlled_cmd',
    'batt': '/battery_state_broadcaster/battery_state',
}


def lowpass(x):
    from scipy.signal import butter, filtfilt
    if len(x) < 20:
        return x
    b, a = butter(2, LP_HZ / (FS / 2))
    return filtfilt(b, a, x)


def read_bag(path, vicon_topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    m = re.search(r'storage_identifier:\s*(\w+)', (Path(path) / 'metadata.yaml').read_text())
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=m.group(1) if m else 'sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    wanted = dict(TOPICS, vicon=vicon_topic)
    by_topic = {v: k for k, v in wanted.items()}
    raw = {k: [] for k in wanted}
    while r.has_next():
        name, data, t_ns = r.read_next()
        if name in by_topic:
            raw[by_topic[name]].append((t_ns * 1e-9, deserialize_message(data, get_message(types[name]))))

    def stamp(bag_t, msg):
        h = getattr(msg, 'header', None)
        return h.stamp.sec + h.stamp.nanosec * 1e-9 if h and h.stamp.sec else bag_t

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    rows = {
        'vicon': [(stamp(t, m), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
                  for t, m in raw['vicon']],
        'cmd': [(t, m.linear.x) for t, m in raw['cmd']],  # plain Twist: bag receive time
        'odom': [(stamp(t, m), m.twist.twist.linear.x) for t, m in raw['odom']],
        'gyro': [(stamp(t, m), m.twist.linear.x) for t, m in raw['gyro']],
        'batt': [(stamp(t, m), m.voltage, m.current) for t, m in raw['batt']],
    }
    return {k: np.array(sorted(v)).T if v else None for k, v in rows.items()}


def fit_slope(t, v):
    """Least-squares slope over the middle 80% of a window."""
    n = len(t)
    if n < 10:
        return float('nan')
    i, j = int(0.1 * n), int(0.9 * n)
    return float(np.polyfit(t[i:j], v[i:j], 1)[0])


def compute(sig, meta):
    """Metrics + resampled series for one run. Pure: no bag, no plotting."""
    go = meta['go_time']
    t1, t2, t3 = meta['phases']
    end = meta.get('abort_offset', t3)
    args = meta['args']
    v_set, d = args['speed'], args['direction']
    x0, y0, yaw0 = meta['start']
    h = meta['heading']

    tv, x, y, yaw = sig['vicon']
    tg = np.arange(tv[0], tv[-1], 1 / FS)
    X, Y = np.interp(tg, tv, x), np.interp(tg, tv, y)
    YAW = np.interp(tg, tv, np.unwrap(yaw))
    s = (X - x0) * math.cos(h) + (Y - y0) * math.sin(h)
    e = -(X - x0) * math.sin(h) + (Y - y0) * math.cos(h)
    v = lowpass(np.gradient(s, tg))
    r = lowpass(np.gradient(YAW, tg))
    tr = tg - go

    def on_grid(key, col=1):
        a = sig.get(key)
        return np.interp(tg, a[0], a[col], left=np.nan, right=np.nan) if a is not None and a.shape[1] > 1 else np.full_like(tg, np.nan)

    cmd = np.abs(on_grid('cmd'))
    wheel = np.abs(on_grid('odom'))
    gyro = on_grid('gyro') - meta.get('gyro_bias', 0.0)
    volts, amps = on_grid('batt', 1), on_grid('batt', 2)

    windows = {'accel': (0.0, min(t1, end)), 'cruise': (t1 + 0.5, min(t2, end)), 'brake': (t2, min(t3, end))}
    run = (tr >= 0) & (tr <= end + 2.0)
    m = {'completed': 'abort' not in meta, 'abort': meta.get('abort', '')}

    for name, (a, b) in windows.items():
        w = (tr >= a) & (tr < b)
        if w.sum() < 10:
            continue
        m[f'{name}_yaw_rate_mean'] = float(r[w].mean())
        m[f'{name}_yaw_rate_rms'] = float(np.sqrt((r[w] ** 2).mean()))
        if np.isfinite(gyro[w]).any():
            m[f'{name}_gyro_mean'] = float(np.nanmean(gyro[w]))
        if np.isfinite(wheel[w]).any():
            m[f'{name}_slip_pct'] = float(100 * (np.nanmean(wheel[w]) - v[w].mean()) / max(v[w].mean(), 0.1))
        if name == 'cruise':
            m['cruise_speed'] = float(v[w].mean())
            m['cruise_speed_err_pct'] = float(100 * (v[w].mean() - v_set) / v_set)
        if name == 'accel':
            m['accel_achieved'] = fit_slope(tr[w], v[w])
        if name == 'brake':
            m['brake_achieved'] = -fit_slope(tr[w], v[w])

    if t2 <= end:
        m['lateral_end_cruise'] = float(np.interp(t2, tr, e))
    m['lateral_stop'] = float(e[run][-1])
    m['distance'] = float(s[run][-1])
    m['heading_change_deg'] = float(math.degrees(YAW[run][-1] - YAW[run][0]))
    if np.isfinite(volts[run]).any():
        m['battery_v_min'] = float(np.nanmin(volts[run]))
        m['battery_i_peak'] = float(np.nanmax(np.abs(amps[run])))

    labels = meta.get('labels', {})
    m.update(speed=v_set, accel=args['accel'], direction=d,
             load_kg=float(labels.get('load_kg', 'nan')), com=labels.get('com', ''),
             yaw_mode=labels.get('yaw', ''), battery_v_start=meta.get('battery_v_start'))
    series = dict(t=tr[run], cmd=cmd[run], v=v[run], wheel=wheel[run], r=r[run], gyro=gyro[run],
                  s=s[run], e=e[run], volts=volts[run], amps=amps[run])
    return m, series


def plot_run(series, meta, m, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t1, t2, t3 = meta['phases']
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    ax[0, 1].sharex(ax[0, 0])
    for a in (ax[0, 0], ax[0, 1], ax[1, 1]):
        a.axvspan(0, t1, color='tab:green', alpha=0.08)
        a.axvspan(t1, t2, color='tab:blue', alpha=0.08)
        a.axvspan(t2, t3, color='tab:red', alpha=0.08)
        if 'abort_offset' in meta:
            a.axvline(meta['abort_offset'], color='k', ls='--')
        a.set_xlabel('time from go (s)')
        a.grid(alpha=0.3)
    t = series['t']
    ax[0, 0].plot(t, series['cmd'], 'k--', label='command')
    ax[0, 0].plot(t, series['v'], label='Vicon')
    ax[0, 0].plot(t, series['wheel'], alpha=0.7, label='wheel odom')
    ax[0, 0].set_ylabel('speed along track (m/s)')
    ax[0, 0].legend()
    ax[0, 1].plot(t, series['r'], label='Vicon')
    ax[0, 1].plot(t, series['gyro'], alpha=0.6, label='gyro - bias')
    ax[0, 1].set_ylabel('yaw rate (rad/s)')
    ax[0, 1].legend()
    ax[1, 0].plot(series['s'], series['e'])
    ax[1, 0].set_xlabel('along track (m)')
    ax[1, 0].set_ylabel('cross track (m)')
    ax[1, 0].grid(alpha=0.3)
    ax[1, 1].set_xlim(ax[0, 0].get_xlim())
    if not np.isfinite(series['volts']).any():
        ax[1, 1].text(0.5, 0.5, 'no battery data', ha='center', transform=ax[1, 1].transAxes)
    ax[1, 1].plot(t, series['volts'], 'tab:purple')
    ax[1, 1].set_ylabel('battery (V)', color='tab:purple')
    ax2 = ax[1, 1].twinx()
    ax2.plot(t, series['amps'], 'tab:orange', alpha=0.7)
    ax2.set_ylabel('battery (A)', color='tab:orange')
    title = (f"{m['speed']} m/s @ {m['accel']} m/s², {m['load_kg']:g} kg, yaw {m['yaw_mode'] or '?'}, "
             f"dir {m['direction']:+d} | cruise yaw {m.get('cruise_yaw_rate_mean', float('nan')):+.3f} rad/s, "
             f"lateral {m['lateral_stop']:+.2f} m")
    if not m['completed']:
        title += f" | ABORT: {m['abort']}"
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


def analyze_run(run_dir):
    run_dir = Path(run_dir)
    meta = json.loads((run_dir / 'meta.json').read_text())
    if 'go_time' not in meta:
        print(f'{run_dir}: never started ({meta.get("abort", "no go")}), nothing to analyse')
        return None
    sig = read_bag(run_dir / 'bag', meta['args']['vicon_topic'])
    if sig['vicon'] is None:
        sys.exit(f'{run_dir}: no Vicon samples in the bag')
    m, series = compute(sig, meta)
    m['run'] = run_dir.name
    (run_dir / 'metrics.json').write_text(json.dumps(m, indent=2))
    plot_run(series, meta, m, run_dir / 'run.png')
    for k, v in m.items():
        print(f'  {k:24s} {v:.3f}' if isinstance(v, float) else f'  {k:24s} {v}')
    return m


COLUMNS = ['run', 'speed', 'accel', 'load_kg', 'com', 'yaw_mode', 'direction', 'completed',
           'cruise_speed', 'cruise_speed_err_pct', 'accel_achieved', 'brake_achieved',
           'accel_yaw_rate_mean', 'cruise_yaw_rate_mean', 'cruise_yaw_rate_rms', 'cruise_gyro_mean',
           'lateral_end_cruise', 'lateral_stop', 'heading_change_deg',
           'accel_slip_pct', 'cruise_slip_pct', 'brake_slip_pct',
           'battery_v_start', 'battery_v_min', 'battery_i_peak', 'abort']


def summarize(root):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    root = Path(root)
    rows = [json.loads(p.read_text()) for p in sorted(root.rglob('metrics.json'))]
    if not rows:
        sys.exit(f'no metrics.json under {root}')
    with open(root / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, COLUMNS, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)

    def fmt(v):
        return f'{v:.3f}' if isinstance(v, float) else str(v)
    md_cols = ['run', 'speed', 'accel', 'load_kg', 'yaw_mode', 'direction', 'cruise_speed_err_pct',
               'accel_achieved', 'cruise_yaw_rate_mean', 'lateral_stop', 'cruise_slip_pct', 'abort']
    lines = ['| ' + ' | '.join(md_cols) + ' |', '|' + ' --- |' * len(md_cols)]
    lines += ['| ' + ' | '.join(fmt(r.get(c, '')) for c in md_cols) + ' |' for r in rows]
    (root / 'summary.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # One series per (load, yaw mode, direction).
    groups = {}
    for r in rows:
        if not r['completed']:
            continue  # partial phases; listed in the table, kept out of the fits
        groups.setdefault((r['load_kg'], r['yaw_mode'], r['direction']), []).append(r)
    plots = [('speed', 'cruise_yaw_rate_mean', 'cruise yaw rate vs speed (H1/H2)', 'rad/s'),
             ('speed', 'lateral_stop', 'cross-track at stop vs speed (H1)', 'm'),
             ('accel', 'accel_achieved', 'achieved vs commanded acceleration (H4)', 'm/s²')]
    for xk, yk, title, unit in plots:
        fig, ax = plt.subplots(figsize=(7, 5))
        for (load, mode, d), rs in sorted(groups.items(), key=str):
            pts = [(r[xk], r[yk]) for r in rs if r.get(yk) is not None and math.isfinite(r[yk])]
            if not pts:
                continue
            xs, ys = np.array(pts).T
            label = f'{load:g} kg, {mode or "?"}, dir {d:+d}'
            if yk == 'cruise_yaw_rate_mean' and len(set(xs)) > 1:
                k = np.polyfit(xs, ys, 1)[0]
                label += f' (slope {k:+.3f} per m/s)'
            ax.plot(xs, ys, 'o', label=label)
        if yk == 'accel_achieved':
            lim = max(r['accel'] for r in rows)
            ax.plot([0, lim], [0, lim], 'k:', label='commanded')
        ax.set_xlabel(f'{xk} setpoint')
        ax.set_ylabel(f'{yk} ({unit})')
        ax.set_title(title)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(root / f'summary_{yk}.png', dpi=110)
        plt.close(fig)
    print(f'\nwrote {root}/summary.csv, summary.md, summary_*.png ({len(rows)} runs)')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('path')
    p.add_argument('--summary', action='store_true')
    a = p.parse_args()
    summarize(a.path) if a.summary else analyze_run(a.path)
