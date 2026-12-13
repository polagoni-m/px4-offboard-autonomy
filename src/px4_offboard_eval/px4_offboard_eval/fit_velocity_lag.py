"""Fit the MPC's first-order velocity-loop model to SITL logs (diagnostic).

The MPC itself uses a hand-tuned tau (mpc.tau_xy / mpc.tau_z); this fit is
closed-loop and ill-conditioned, so its result is reported, not applied.

Model (per axis):  v' = (u(t - d) - v) / tau
where u is the velocity setpoint sent to PX4 and v the estimated velocity.
Output-error fit: for every (d, tau) on a grid the model is simulated from
the logged setpoints and the RMS difference to the logged velocity is
computed; the best pair is reported per axis. Uses the MISSION
phase of MPC runs (where the node commands velocities) and the recorder's
monotonic receive times as the time base.

Usage:
  ros2 run px4_offboard_eval fit_velocity_lag --runs runs/sysid --out results/sysid
"""

import argparse
import glob
import json
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402


def fit_axis(t, u, v, taus=None, max_delay_steps=25):
    """Grid-search output-error fit; returns dict with tau_s, delay_steps, rmse, r2."""
    if taus is None:
        taus = np.arange(0.02, 1.5, 0.01)
    best = None
    var = float(np.var(v))
    for d in range(max_delay_steps + 1):
        for tau in taus:
            err = float(np.sqrt(np.mean((simulate(t, u, v[0], tau, d) - v) ** 2)))
            if best is None or err < best['rmse']:
                best = {'delay_steps': d, 'tau_s': float(tau), 'rmse': err}
    best['r2'] = 1.0 - best['rmse'] ** 2 / var if var > 0 else float('nan')
    return best


def simulate(t, u, v0, tau, delay_steps):
    v = np.empty_like(u)
    v[0] = v0
    for k in range(len(u) - 1):
        uk = u[max(k - delay_steps, 0)]
        v[k + 1] = v[k] + (t[k + 1] - t[k]) * (uk - v[k]) / tau
    return v


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--runs', required=True, help='folder containing MPC run folders')
    p.add_argument('--out', required=True)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

    frames = []
    for path in sorted(glob.glob(os.path.join(args.runs, '*', 'status.csv'))):
        s = pd.read_csv(path)
        if s.empty or s['controller'].iloc[0] != 'mpc':
            continue
        s = s[s['state'].isin(['MISSION']) & (s['published'] == 1)]
        frames.append(s.reset_index(drop=True))
    if not frames:
        raise SystemExit('no MPC runs found')

    result = {'runs_used': len(frames), 'model': "v' = (u(t-d) - v)/tau"}
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    first = frames[0]
    for i, (axis, uc, vc) in enumerate([('x', 'cvx', 'vx'), ('y', 'cvy', 'vy'),
                                        ('z', 'cvz', 'vz')]):
        fits = []
        for s in frames:
            t = s['recv_time_s'].to_numpy()
            fits.append(fit_axis(t, s[uc].to_numpy(), s[vc].to_numpy()))
        taus = np.array([f['tau_s'] for f in fits])
        delays = np.array([f['delay_steps'] for f in fits])
        r2 = np.array([f['r2'] for f in fits])
        t = first['recv_time_s'].to_numpy()
        period = float(np.median(np.diff(t)))
        rm = np.array([f['rmse'] for f in fits])
        # The MPC model has no dead time, so also report the best pure lag.
        lag_only = [fit_axis(s['recv_time_s'].to_numpy(), s[uc].to_numpy(), s[vc].to_numpy(),
                             max_delay_steps=0) for s in frames]
        result[axis] = {'tau_s_mean': float(taus.mean()), 'tau_s_std': float(taus.std()),
                        'rmse_mps_mean': float(rm.mean()),
                        'delay_steps_median': int(np.median(delays)),
                        'sample_period_s': period,
                        'delay_s_median': float(np.median(delays) * period),
                        'r2_mean': float(r2.mean()),
                        'no_delay_tau_s_mean': float(np.mean([f['tau_s'] for f in lag_only])),
                        'no_delay_rmse_mps_mean': float(np.mean([f['rmse'] for f in lag_only]))}
        sim = simulate(t, first[uc].to_numpy(), first[vc].iloc[0], fits[0]['tau_s'],
                       fits[0]['delay_steps'])
        axes[i].plot(t - t[0], first[uc], 'k:', lw=1, label='setpoint u (MPC)')
        axes[i].plot(t - t[0], first[vc], 'C0', lw=1.2, label='PX4 velocity estimate')
        axes[i].plot(t - t[0], sim, 'C3--', lw=1, label=f'fitted lag, tau={fits[0]["tau_s"]:.2f}s')
        axes[i].set_ylabel(f'v{axis} [m/s] (ENU)')
        axes[i].grid(alpha=0.3)
    axes[0].legend(fontsize=8)
    axes[-1].set_xlabel('time [s]')
    axes[0].set_title('First-order velocity-loop fit (first MPC run)')
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, 'velocity_lag_fit.png'), dpi=130)
    with open(os.path.join(args.out, 'velocity_lag.json'), 'w') as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
