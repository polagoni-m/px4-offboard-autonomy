"""Turn recorded runs into the tables and figures in results/.

Usage:
  ros2 run px4_offboard_eval analyze --nominal runs/nominal --failsafe runs/failsafe \
      --out results

Writes (under --out):
  runs_summary.csv                one row of metrics per run
  metrics_by_controller.{csv,md}  mean ± std over seeds, per controller
  failsafe_summary.{csv,md}       failsafe scenarios: what triggered, how PX4 / the node reacted
  plots/*.png                     tracking error, 3D / top-down trajectories, RMSE spread,
                                  latency and setpoint-period histograms, failsafe timelines
"""

import argparse
import glob
import json
import os

from ament_index_python.packages import get_package_share_directory
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from px4_offboard_eval import metrics  # noqa: E402
import yaml  # noqa: E402

CONTROLLER_ORDER = ['baseline_pos', 'baseline_ff', 'mpc']
CONTROLLER_LABEL = {
    'baseline_pos': 'PX4 position ctrl, position-only setpoints',
    'baseline_ff': 'PX4 position ctrl + vel/acc feed-forward',
    'mpc': 'Linear MPC (OSQP) -> velocity setpoints',
}
COLORS = {'baseline_pos': '#7f7f7f', 'baseline_ff': '#1f77b4', 'mpc': '#d62728'}
NAV_STATE_NAMES = {2: 'POSCTL', 4: 'AUTO_LOITER', 5: 'AUTO_RTL', 12: 'DESCEND',
                   14: 'OFFBOARD', 18: 'AUTO_LAND'}

TABLE_KEYS = [
    'mission_rmse_m', 'mission_max_error_m', 'mission_rmse_xy_m', 'mission_rmse_z_m',
    'takeoff_rmse_m', 'mission_time_s', 'completion_time_s',
    'setpoint_mean_rate_hz', 'setpoint_std_period_ms', 'setpoint_p99_abs_dev_ms',
    'setpoint_max_period_ms', 'loop_period_std_ms', 'loop_period_p99_abs_dev_ms',
    'latency_median_ms', 'latency_p99_ms', 'latency_sync_outlier_fraction',
    'latency_sync_valid',
    'command_rtt_median_ms', 'command_rtt_max_ms',
    'mpc_solve_mean_ms', 'mpc_solve_p99_ms', 'mpc_solve_max_ms',
]


def run_dirs(root):
    return sorted(os.path.dirname(p) for p in glob.glob(os.path.join(root, '*', 'status.csv')))


def mission_config():
    share = get_package_share_directory('px4_offboard_bringup')
    with open(os.path.join(share, 'config', 'mission.yaml')) as f:
        p = yaml.safe_load(f)['offboard_controller']['ros__parameters']
    wps = np.array(p['mission']['waypoints'], dtype=float).reshape(-1, 3)
    cyl = np.array(p['obstacles']['cylinders'], dtype=float).reshape(-1, 4)
    fence = (np.array(p['geofence']['min']), np.array(p['geofence']['max']))
    return wps, cyl, p['obstacles']['names'], fence


# --------------------------------------------------------------------------- tables

def markdown_table(df, columns, headers):
    lines = ['| ' + ' | '.join(headers) + ' |', '|' + '---|' * len(headers)]
    for _, row in df.iterrows():
        lines.append('| ' + ' | '.join(str(row[c]) for c in columns) + ' |')
    return '\n'.join(lines) + '\n'


def controller_table(summaries, out_dir):
    agg = metrics.aggregate(summaries, TABLE_KEYS)
    agg['order'] = agg['controller'].map({c: i for i, c in enumerate(CONTROLLER_ORDER)})
    agg = agg.sort_values('order').drop(columns='order')
    agg.to_csv(os.path.join(out_dir, 'metrics_by_controller.csv'), index=False)

    def ms(k, d=3):
        return agg.apply(lambda r: metrics.format_mean_std(r.get(f'{k}_mean'),
                                                           r.get(f'{k}_std'), d), axis=1)

    def pair(k1, k2, d=3):
        return [f'{a} / {b}' for a, b in zip(ms(k1, d), ms(k2, d))]

    t = pd.DataFrame({
        'Controller': agg['controller'],
        'Runs (complete)': agg.apply(lambda r: f"{r['runs']} ({r['successes']})", axis=1),
        'Mission RMSE [m]': ms('mission_rmse_m'),
        'Max error [m]': ms('mission_max_error_m'),
        'RMSE xy / z [m]': pair('mission_rmse_xy_m', 'mission_rmse_z_m'),
        'Mission time [s]': ms('mission_time_s', 1),
        'Arm-to-disarm [s]': ms('completion_time_s', 1),
    })
    timing = pd.DataFrame({
        'Controller': agg['controller'],
        'Setpoint rate [Hz]': ms('setpoint_mean_rate_hz', 2),
        'Setpoint period std [ms]': ms('setpoint_std_period_ms', 2),
        'Setpoint period p99 |dev| [ms]': ms('setpoint_p99_abs_dev_ms', 2),
        'Max gap [ms]': ms('setpoint_max_period_ms', 1),
        'Loop period std [ms]': ms('loop_period_std_ms', 2),
        'Latency median / p99 [ms]': pair('latency_median_ms', 'latency_p99_ms', 2),
        'Runs with usable time sync': agg.apply(
            lambda r: f"{int(round(r['latency_sync_valid_mean'] * r['runs']))}/{r['runs']}",
            axis=1),
        'Latency samples excluded (time-sync)': ms('latency_sync_outlier_fraction', 3),
        'Command RTT median / max [ms]': pair('command_rtt_median_ms', 'command_rtt_max_ms', 1),
        'MPC solve mean / p99 [ms]': pair('mpc_solve_mean_ms', 'mpc_solve_p99_ms', 3),
    })
    with open(os.path.join(out_dir, 'metrics_by_controller.md'), 'w') as f:
        f.write('## Tracking (MISSION phase), mean ± std over seeds\n\n')
        f.write(markdown_table(t, t.columns, t.columns))
        f.write('\n## Timing\n\n')
        f.write(markdown_table(timing, timing.columns, timing.columns))
    return agg


# --------------------------------------------------------------------------- plots

def _cylinder(ax, x, y, r, h, color='0.6'):
    th = np.linspace(0, 2 * np.pi, 30)
    z = np.linspace(0, h, 2)
    th_g, z_g = np.meshgrid(th, z)
    ax.plot_surface(x + r * np.cos(th_g), y + r * np.sin(th_g), z_g, color=color, alpha=0.35,
                    linewidth=0)


def plot_runs(nominal, out_dir):
    plots = os.path.join(out_dir, 'plots')
    os.makedirs(plots, exist_ok=True)
    wps, cyl, names, fence = mission_config()
    by_ctrl = {}
    for d in nominal:
        data = metrics.load_run(d)
        c = data['meta'].get('controller')
        by_ctrl.setdefault(c, []).append((data['meta'].get('seed'), data))
    controllers = [c for c in CONTROLLER_ORDER if c in by_ctrl]

    # Tracking error vs. time along the mission, all seeds.
    fig, ax = plt.subplots(figsize=(9, 4))
    for c in controllers:
        for i, (_, data) in enumerate(sorted(by_ctrl[c], key=lambda x: x[0])):
            s = data['status']
            m = s['state'] == 'MISSION'
            if not m.any():
                continue
            ax.plot(s.loc[m, 'traj_t'], s.loc[m, 'error'], color=COLORS[c], alpha=0.7, lw=1,
                    label=CONTROLLER_LABEL[c] if i == 0 else None)
    ax.set_xlabel('time along mission trajectory [s]')
    ax.set_ylabel('position error |p - p_ref| [m]')
    ax.set_title('Tracking error during the waypoint mission (all seeds)')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(plots, 'tracking_error_vs_time.png'), dpi=130)
    plt.close(fig)

    # 3D trajectories (first seed of each controller).
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(projection='3d')
    ref_drawn = False
    for c in controllers:
        _, data = sorted(by_ctrl[c], key=lambda x: x[0])[0]
        s = data['status']
        air = s['state'].isin(['TAKEOFF', 'MISSION', 'LANDING'])
        if not ref_drawn:
            m = s['state'] == 'MISSION'
            ax.plot(s.loc[m, 'rx'], s.loc[m, 'ry'], s.loc[m, 'rz'], 'k--', lw=1.2,
                    label='min-snap reference')
            ref_drawn = True
        ax.plot(s.loc[air, 'px'], s.loc[air, 'py'], s.loc[air, 'pz'], color=COLORS[c], lw=1.4,
                label=CONTROLLER_LABEL[c])
    ax.scatter(wps[:, 0], wps[:, 1], wps[:, 2], color='k', s=18, label='waypoints')
    for (x, y, r, h) in cyl:
        _cylinder(ax, x, y, r, h)
    ax.set_xlabel('x East [m]')
    ax.set_ylabel('y North [m]')
    ax.set_zlabel('z Up [m]')
    ax.set_title('SITL trajectories (ENU), obstacles in grey')
    ax.legend(loc='upper left', fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(plots, 'trajectory_3d.png'), dpi=130)
    plt.close(fig)

    # Top-down view with obstacles and geofence.
    fig, ax = plt.subplots(figsize=(7, 7))
    for c in controllers:
        _, data = sorted(by_ctrl[c], key=lambda x: x[0])[0]
        s = data['status']
        air = s['state'].isin(['TAKEOFF', 'MISSION', 'LANDING'])
        ax.plot(s.loc[air, 'px'], s.loc[air, 'py'], color=COLORS[c], lw=1.3,
                label=CONTROLLER_LABEL[c])
    s0 = sorted(by_ctrl[controllers[0]], key=lambda x: x[0])[0][1]['status']
    m = s0['state'] == 'MISSION'
    ax.plot(s0.loc[m, 'rx'], s0.loc[m, 'ry'], 'k--', lw=1, label='reference')
    ax.scatter(wps[:, 0], wps[:, 1], color='k', s=15, zorder=5)
    for (x, y, r, h), n in zip(cyl, names):
        ax.add_patch(plt.Circle((x, y), r, color='0.5', alpha=0.6))
        ax.annotate(f'{n} (h={h:g} m)', (x, y), textcoords='offset points', xytext=(6, 6),
                    fontsize=7)
    (fmin, fmax) = fence
    ax.add_patch(plt.Rectangle(fmin[:2], *(fmax[:2] - fmin[:2]), fill=False, ls=':',
                               color='r', label='geofence'))
    ax.set_aspect('equal')
    ax.set_xlabel('x East [m]')
    ax.set_ylabel('y North [m]')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='lower right')
    ax.set_title('Top-down view (seed 1)')
    fig.tight_layout()
    fig.savefig(os.path.join(plots, 'trajectory_topdown.png'), dpi=130)
    plt.close(fig)

    # Latency / setpoint period histograms (all runs pooled per controller).
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for c in controllers:
        lat, per = [], []
        for _, data in by_ctrl[c]:
            s = data['status'].drop_duplicates(subset=['px4_ts_us'])
            run_lat = s.loc[s['px4_ts_us'] > 0, 'latency_ms'].to_numpy()
            kept, excluded = metrics.filter_sync_outliers(run_lat)
            if metrics.sync_valid(metrics.latency_stats(kept), excluded):
                lat.append(run_lat)
            sp = data['setpoints']
            if not sp.empty:
                per.append(np.diff(np.sort(sp['recv_time_s'].to_numpy())) * 1e3)
        lat = np.concatenate(lat) if lat else np.array([])
        per = np.concatenate(per) if per else np.array([])
        if lat.size:
            hi = np.percentile(lat, 99.5)
            axes[0].hist(lat[lat <= hi], bins=80, alpha=0.5, color=COLORS[c], label=c,
                         density=True)
        if per.size:
            axes[1].hist(per[per < 60], bins=120, alpha=0.5, color=COLORS[c], label=c,
                         density=True)
    axes[0].set_xlabel('vehicle_local_position: node receipt - PX4 timestamp [ms]')
    axes[0].set_title('Latency (SIL, WSL2; runs with usable sync, <= p99.5)')
    axes[1].set_xlabel('trajectory_setpoint inter-arrival at recorder [ms]')
    axes[1].set_title('Setpoint stream period (nominal 20 ms)')
    for a in axes:
        a.legend()
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(plots, 'latency_and_period_hist.png'), dpi=130)
    plt.close(fig)


def plot_rmse_spread(summaries, out_dir):
    df = pd.DataFrame(summaries)
    if 'mission_rmse_m' not in df:
        return
    controllers = [c for c in CONTROLLER_ORDER if c in set(df['controller'])]
    fig, ax = plt.subplots(figsize=(7, 4))
    for i, c in enumerate(controllers):
        v = df.loc[df['controller'] == c, 'mission_rmse_m'].dropna().to_numpy()
        ax.scatter(np.full(v.size, i) + np.linspace(-0.08, 0.08, v.size), v, color=COLORS[c],
                   zorder=3)
        ax.bar(i, v.mean(), color=COLORS[c], alpha=0.35, width=0.5)
    ax.set_xticks(range(len(controllers)))
    ax.set_xticklabels(controllers)
    ax.set_ylabel('mission RMSE [m]')
    ax.set_title('Position-tracking RMSE per run (bars = mean)')
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'plots', 'rmse_per_run.png'), dpi=130)
    plt.close(fig)


# --------------------------------------------------------------------------- failsafes

def failsafe_summary(failsafe_runs, out_dir):
    if not failsafe_runs:
        print('[analyze] no failsafe runs found (expected <dir>/<run>/status.csv); skipping')
        return pd.DataFrame()
    rows = []
    fig, axes = plt.subplots(len(failsafe_runs), 1, figsize=(9, 2.6 * len(failsafe_runs)),
                             squeeze=False)
    for ax, d in zip(axes[:, 0], failsafe_runs):
        data = metrics.load_run(d)
        meta, s, vs, ev = data['meta'], data['status'], data['vehicle_status'], data['events']
        scen = meta.get('scenario', '?')
        row = {'scenario': scen, 'controller': meta.get('controller'), 'seed': meta.get('seed'),
               'final_state': s['state'].iloc[-1] if not s.empty else 'NO_DATA'}
        t0 = s['recv_time_s'].iloc[0] if not s.empty else 0.0
        mission = s[s['state'] == 'MISSION']
        t_mission = mission['recv_time_s'].iloc[0] if not mission.empty else np.nan
        trigger_t = np.nan
        if scen == 'link_loss':
            stopped = s[(s['published'] == 0) & s['recv_time_s'].gt(t_mission)]
            trigger_t = stopped['recv_time_s'].iloc[0] if not stopped.empty else np.nan
            row['trigger'] = 'setpoint stream stopped'
        elif scen == 'position_loss':
            ts = s[s['recv_time_s'] > t_mission]
            frozen = ts[ts['px4_ts_us'].diff() == 0]
            trigger_t = frozen['recv_time_s'].iloc[0] if not frozen.empty else np.nan
            row['trigger'] = 'vehicle_local_position input dropped at node'
        elif scen == 'geofence':
            br = s[s['geofence_breach'] == 1]
            trigger_t = br['recv_time_s'].iloc[0] if not br.empty else np.nan
            row['trigger'] = 'geofence (x_max = 9 m) predicted/actual breach'
            row['max_x_m'] = float(s['px'].max())
        row['trigger_after_mission_start_s'] = trigger_t - t_mission
        # PX4 reaction: first nav_state change away from OFFBOARD after the trigger.
        if not vs.empty and np.isfinite(trigger_t):
            after = vs[(vs['recv_time_s'] >= trigger_t) & (vs['nav_state'] != 14)]
            if not after.empty:
                row['px4_mode_after'] = NAV_STATE_NAMES.get(int(after['nav_state'].iloc[0]),
                                                            str(int(after['nav_state'].iloc[0])))
                row['px4_mode_change_delay_s'] = after['recv_time_s'].iloc[0] - trigger_t
            disarmed = vs[(vs['recv_time_s'] >= trigger_t) & (vs['arming_state'] == 1)]
            if not disarmed.empty:
                row['landed_disarmed_after_s'] = disarmed['recv_time_s'].iloc[0] - trigger_t
        if not ev.empty:
            fs = ev[ev['event'].str.contains('FAILSAFE|PX4_FAILSAFE', regex=True)]
            if not fs.empty:
                row['node_event'] = fs['event'].iloc[0]
                row['node_reaction_delay_s'] = fs['recv_time_s'].iloc[0] - trigger_t
        rows.append(row)

        ax.plot(s['recv_time_s'] - t0, s['pz'], 'k', lw=1.2, label='altitude z [m]')
        ax.set_ylabel('z [m]')
        if np.isfinite(trigger_t):
            ax.axvline(trigger_t - t0, color='r', ls='--', label='fault / trigger')
        ax2 = ax.twinx()
        if not vs.empty:
            ax2.step(vs['recv_time_s'] - t0, vs['nav_state'], where='post', color='C0', lw=1,
                     label='PX4 nav_state')
        ax2.set_ylabel('nav_state', color='C0')
        ax2.set_yticks([14, 18])
        ax2.set_yticklabels(['OFFBOARD', 'AUTO_LAND'])
        ax.set_title(f'{scen}: final controller state {row["final_state"]}')
        ax.grid(alpha=0.3)
        ax.legend(loc='upper right', fontsize=8)
    axes[-1, 0].set_xlabel('time since recorder start [s]')
    fig.tight_layout()
    os.makedirs(os.path.join(out_dir, 'plots'), exist_ok=True)
    fig.savefig(os.path.join(out_dir, 'plots', 'failsafe_timelines.png'), dpi=130)
    plt.close(fig)

    df = pd.DataFrame(rows)
    df.to_csv(os.path.join(out_dir, 'failsafe_summary.csv'), index=False)
    cols = [c for c in ['scenario', 'controller', 'trigger', 'trigger_after_mission_start_s',
                        'node_event', 'node_reaction_delay_s', 'px4_mode_after',
                        'px4_mode_change_delay_s', 'landed_disarmed_after_s', 'final_state',
                        'max_x_m'] if c in df]
    fmt = df[cols].copy()
    for c in fmt.columns:
        if fmt[c].dtype.kind == 'f':
            fmt[c] = fmt[c].map(lambda v: 'n/a' if pd.isna(v) else f'{v:.2f}')
    fmt = fmt.fillna('n/a')
    with open(os.path.join(out_dir, 'failsafe_summary.md'), 'w') as f:
        f.write(markdown_table(fmt, cols, cols))
    return df


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--nominal', help='folder with nominal runs')
    p.add_argument('--failsafe', help='folder with failsafe-scenario runs')
    p.add_argument('--out', required=True)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

    if args.nominal:
        dirs = run_dirs(args.nominal)
        summaries = [metrics.summarize_run(d) for d in dirs]
        pd.DataFrame(summaries).to_csv(os.path.join(args.out, 'runs_summary.csv'), index=False)
        with open(os.path.join(args.out, 'runs_summary.json'), 'w') as f:
            json.dump(summaries, f, indent=1, default=str)
        agg = controller_table(summaries, args.out)
        plot_runs(dirs, args.out)
        plot_rmse_spread(summaries, args.out)
        print(open(os.path.join(args.out, 'metrics_by_controller.md')).read())
        print(agg.to_string())
    if args.failsafe:
        df = failsafe_summary(run_dirs(args.failsafe), args.out)
        print(df.to_string())


if __name__ == '__main__':
    main()
