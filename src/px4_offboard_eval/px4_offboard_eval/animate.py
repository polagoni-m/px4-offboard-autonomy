"""Render a GIF of one recorded run: 3D trajectory, reference and obstacles.

Gazebo runs server-only (no rendering) in this setup, so the demo animation is
drawn from the recorded state with matplotlib instead of a Gazebo camera.

Usage:
  ros2 run px4_offboard_eval animate --run runs/nominal/nominal_mpc_seed1 \
      --compare runs/nominal/nominal_baseline_pos_seed1 --out results/demo.gif
"""

import argparse

import matplotlib

matplotlib.use('Agg')
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from px4_offboard_eval.analyze import _cylinder, COLORS, mission_config  # noqa: E402
from px4_offboard_eval.metrics import load_run  # noqa: E402


def _flight(run):
    s = load_run(run)['status']
    s = s[s['state'].isin(['TAKEOFF', 'MISSION', 'LANDING'])].reset_index(drop=True)
    s['t'] = s['recv_time_s'] - s['recv_time_s'].iloc[0]
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run', required=True)
    p.add_argument('--compare', help='optional second run drawn alongside')
    p.add_argument('--out', required=True)
    p.add_argument('--fps', type=int, default=12)
    p.add_argument('--speedup', type=float, default=3.0, help='playback speed vs. real time')
    args = p.parse_args()

    runs = [_flight(args.run)]
    if args.compare:
        runs.append(_flight(args.compare))
    wps, cyl, _, _ = mission_config()
    t_end = max(r['t'].iloc[-1] for r in runs)
    frames = np.arange(0.0, t_end, args.speedup / args.fps)

    fig = plt.figure(figsize=(6.4, 5.2))
    ax = fig.add_subplot(projection='3d')
    for (x, y, r, h) in cyl:
        _cylinder(ax, x, y, r, h)
    ax.scatter(wps[:, 0], wps[:, 1], wps[:, 2], color='k', s=12)
    m = runs[0]['state'] == 'MISSION'
    ax.plot(runs[0].loc[m, 'rx'], runs[0].loc[m, 'ry'], runs[0].loc[m, 'rz'], 'k--', lw=0.8,
            label='min-snap reference')
    lines, dots = [], []
    for r in runs:
        c = r['controller'].iloc[0]
        (ln,) = ax.plot([], [], [], color=COLORS.get(c, 'C0'), lw=1.6, label=c)
        (dt,) = ax.plot([], [], [], 'o', color=COLORS.get(c, 'C0'), ms=5)
        lines.append(ln)
        dots.append(dt)
    ax.set_xlim(-5, 14)
    ax.set_ylim(-4, 13)
    ax.set_zlim(0, 7)
    ax.set_xlabel('x East [m]')
    ax.set_ylabel('y North [m]')
    ax.set_zlabel('z Up [m]')
    ax.legend(loc='upper left', fontsize=7)
    title = ax.set_title('')

    def update(tf):
        for r, ln, dt in zip(runs, lines, dots):
            k = int(np.searchsorted(r['t'].to_numpy(), tf))
            k = max(1, min(k, len(r) - 1))
            ln.set_data_3d(r['px'][:k], r['py'][:k], r['pz'][:k])
            dt.set_data_3d([r['px'][k]], [r['py'][k]], [r['pz'][k]])
        state = runs[0]['state'].iloc[min(int(np.searchsorted(runs[0]['t'], tf)),
                                          len(runs[0]) - 1)]
        title.set_text(f'PX4 SITL (Gazebo, headless)  t = {tf:5.1f} s  [{state}]  '
                       f'x{args.speedup:g}')
        ax.view_init(elev=28, azim=-60 + 25 * tf / t_end)
        return lines + dots + [title]

    anim = FuncAnimation(fig, update, frames=frames, blit=False)
    anim.save(args.out, writer=PillowWriter(fps=args.fps), dpi=80)
    print(f'wrote {args.out} ({len(frames)} frames)')


if __name__ == '__main__':
    main()
