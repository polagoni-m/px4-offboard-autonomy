"""Identify the first-order velocity-loop model used by the MPC from SITL logs.

Model (per axis):  v' = (u(t - d) - v) / tau
where u is the velocity setpoint sent to PX4 and v the estimated velocity.
For each candidate dead time d (multiples of the logging period) tau is
fitted by least squares on finite differences; the (d, tau) pair with the
best R^2 is reported. Uses the TAKEOFF and MISSION phases of MPC runs, where
the node commands velocities directly.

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


def fit_axis(t, u, v, max_delay_steps=15):
    """Return best fit dict for one axis given equally indexed samples."""
    dt = np.diff(t)
    dv = np.diff(v)
    best = None
    for d in range(max_delay_steps + 1):
        if d >= len(u) - 2:
            break
        # v[k+1] - v[k] = dt_k / tau * (u[k-d] - v[k])
        x = (dt[d:] * (u[:len(u) - 1 - d] - v[d:-1]))
        y = dv[d:]
        if np.dot(x, x) <= 0:
            continue
        k = float(np.dot(x, y) / np.dot(x, x))  # 1/tau
        resid = y - k * x
        ss_tot = float(np.sum((y - y.mean()) ** 2))
        r2 = 1.0 - float(np.sum(resid ** 2)) / ss_tot if ss_tot > 0 else float('nan')
        cand = {'delay_steps': d, 'tau_s': 1.0 / k if k > 0 else float('inf'), 'r2': r2}
        if best is None or r2 > best['r2']:
            best = cand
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
        s = s[s['state'].isin(['TAKEOFF', 'MISSION']) & (s['published'] == 1)]
        # Only rows with a fresh estimate (PX4 publishes local position at ~50-100 Hz).
        s = s.drop_duplicates(subset=['px4_ts_us'])
        frames.append(s)
    if not frames:
        raise SystemExit('no MPC runs found')

    result = {'runs_used': len(frames), 'model': "v' = (u(t-d) - v)/tau"}
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    first = frames[0]
    for i, (axis, uc, vc) in enumerate([('x', 'cvx', 'vx'), ('y', 'cvy', 'vy'),
                                        ('z', 'cvz', 'vz')]):
        fits = []
        for s in frames:
            # Timestamps of the PX4 samples give the true spacing of the velocity data.
            t = s['px4_sample_us'].to_numpy() * 1e-6
            fits.append(fit_axis(t, s[uc].to_numpy(), s[vc].to_numpy()))
        taus = np.array([f['tau_s'] for f in fits])
        delays = np.array([f['delay_steps'] for f in fits])
        r2 = np.array([f['r2'] for f in fits])
        t = first['px4_sample_us'].to_numpy() * 1e-6
        period = float(np.median(np.diff(t)))
        result[axis] = {'tau_s_mean': float(taus.mean()), 'tau_s_std': float(taus.std()),
                        'delay_steps_median': int(np.median(delays)),
                        'sample_period_s': period,
                        'delay_s_median': float(np.median(delays) * period),
                        'r2_mean': float(r2.mean())}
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
