"""Top-down replay video of one recorded run (logs only; nothing is re-simulated).

Draws the frozen SLAM map, the true path (from the supervisor's log, shown for
evaluation only), the robot's own estimate, temperature stops, confirmed and
true hotspots and, if present, the moving cart.

    python tools/replay_video.py RUN_DIR OUT.mp4 [--step 1.0] [--fps 20]
"""
import argparse
import glob
import json
import math
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def rows(path, kind='sample'):
    with open(path) as stream:
        for line in stream:
            row = json.loads(line)
            if row.get('type') == kind:
                yield row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--step', type=float, default=1.0, help='simulated seconds per frame')
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--title', default='')
    parser.add_argument('--rotate', action='store_true', help='turn the map 90 degrees to fill a wide frame')
    args = parser.parse_args()
    logs = args.run / 'logs'
    sys.path.insert(0, str(args.run))
    from temperature_mapping.evaluate import load_field, hot_radius

    grid = json.loads(Path(glob.glob(str(logs / 'slam_*/map.json'))[0]).read_text())
    occ = np.array(grid['data'], dtype=float)
    res, (ox, oy) = grid['resolution_m'], grid['origin_xy_m']
    shade = np.where(occ < 0, 0.82, 1.0 - 0.85 * np.clip(occ, 0, 1))
    height, width = occ.shape
    if args.rotate:
        # display (u, v) = (y, -x): a tall map fills a 16:9 frame
        shade = shade.T[::-1, :]
        extent = [oy, oy + height * res, -(ox + width * res), -ox]
    else:
        extent = [ox, ox + width * res, oy, oy + height * res]

    def view(x, y):
        return (y, -x) if args.rotate else (x, y)

    truth = list(rows(glob.glob(str(logs / 'ground_truth_*.jsonl'))[0]))
    p0 = truth[0]['true_pose']
    x0, y0, th0 = p0['x_m'], p0['y_m'], p0['theta_rad']
    c, s = math.cos(-th0), math.sin(-th0)

    def to_map(x, y):
        dx, dy = x - x0, y - y0
        return view(c * dx - s * dy, s * dx + c * dy)

    robot = list(rows(glob.glob(str(logs / 'robot_data_*.jsonl'))[0]))
    final = sorted(glob.glob(str(logs / 'inspection_*.json')), key=lambda p: int(p.rsplit('_', 1)[1][:-5]))[-1]
    ins = json.loads(Path(final).read_text())
    field_name = 'experiment_field.json' if (args.run / 'config/experiment_field.json').exists() else 'temperature_field.json'
    field = load_field(args.run / 'config' / field_name)
    true_hot = [(*to_map(h['x_m'], h['y_m']), hot_radius(field, h)) for h in field['hotspots']]

    t_truth = np.array([r['simulation_time_s'] for r in truth])
    xy_truth = np.array([to_map(r['true_pose']['x_m'], r['true_pose']['y_m']) for r in truth])
    cart = [r.get('actor_position_m') for r in truth]
    t_rob = np.array([r['simulation_time_s'] for r in robot])
    est = [((r.get('pose_estimate') or {}).get('pose') or {}) for r in robot]
    xy_est = np.array([view(e.get('x_m', np.nan), e.get('y_m', np.nan)) for e in est])
    phase = [r.get('inspection_state') or r.get('exploration_state') or '' for r in robot]

    end = min(t_truth[-1], t_rob[-1])
    times = np.arange(0, end + args.step, args.step)
    frames = args.out.with_suffix('')
    frames.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=100)
    fig.subplots_adjust(left=.01, right=.80, bottom=.02, top=.93)
    for k, t in enumerate(times):
        ax.clear()
        ax.imshow(shade, cmap='gray', vmin=0, vmax=1, origin='lower', extent=extent, interpolation='nearest')
        i = np.searchsorted(t_truth, t, side='right')
        j = np.searchsorted(t_rob, t, side='right')
        ax.plot(*xy_truth[:i].T, color='#2a9d55', lw=1.4, label='true path (truth, for evaluation)')
        ax.plot(*xy_est[:j].T, color='#2266cc', lw=1.0, ls='--', label="robot's estimate")
        if i:
            x, y = xy_truth[i - 1]
            th = truth[i - 1]['true_pose']['theta_rad'] - th0 - (math.pi / 2 if args.rotate else 0.)
            ax.add_patch(plt.Circle((x, y), 0.23, color='#2a9d55', alpha=.85))
            ax.plot([x, x + .35 * math.cos(th)], [y, y + .35 * math.sin(th)], color='k', lw=2)
            if cart[i - 1] and cart[i - 1][2] > 0:
                cx, cy = to_map(cart[i - 1][0], cart[i - 1][1])
                ax.add_patch(plt.Rectangle((cx - .225, cy - .225), .45, .45, angle=0, color='#e07020', label='moving cart'))
        done = [p for p in ins['samples'] if p['time_s'] <= t]
        if done:
            pts = np.array([view(*p['position_m']) for p in done])
            sc = ax.scatter(*pts.T, c=[p['mean_c'] for p in done], cmap='coolwarm', vmin=19, vmax=27, s=36,
                            edgecolors='k', linewidths=.4, zorder=5)
        for hx, hy, hr in true_hot:
            ax.add_patch(plt.Circle((hx, hy), hr, fill=False, ls=':', color='#c0392b', lw=1.5))
        for h in ins['hotspots']:
            first = min((p['time_s'] for p in ins['samples']
                         if p['confirmed_above_threshold'] and math.dist(p['position_m'], h['position_m']) < .5), default=0)
            if first <= t:
                ax.plot(*view(*h['position_m']), marker='*', ms=20, color='#c0392b', mec='k', zorder=6)
        ax.set_xlim(extent[0], extent[1]); ax.set_ylim(extent[2], extent[3]); ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        state = phase[j - 1] if j else 'starting'
        ax.set_title(f'{args.title}   t = {t:5.0f} s simulated   phase: {state}   stops: {len(done)}', fontsize=13)
        handles, labels = ax.get_legend_handles_labels()
        uniq = dict(zip(labels, handles))
        uniq['true hotspot (dotted)'] = plt.Line2D([], [], ls=':', color='#c0392b')
        uniq['confirmed hotspot'] = plt.Line2D([], [], marker='*', ls='', ms=12, color='#c0392b', mec='k')
        ax.legend(uniq.values(), uniq.keys(), loc='upper left', bbox_to_anchor=(1.005, 1), fontsize=10, framealpha=.9)
        ax.text(1.005, 0.0, 'Replay of recorded logs\n(nothing re-simulated).\nDots: temperature stops,\nblue 19 C ... red 27 C.',
                transform=ax.transAxes, fontsize=10, va='bottom')
        fig.savefig(frames / f'{k:05d}.png')
    plt.close(fig)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(args.fps), '-i', str(frames / '%05d.png'),
                    '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-vf', 'scale=1280:720', str(args.out)],
                   check=True)
    print(args.out, len(times), 'frames')


if __name__ == '__main__':
    main()
