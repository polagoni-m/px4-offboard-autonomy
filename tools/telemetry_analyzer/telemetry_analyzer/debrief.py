"""One-page test debrief (Markdown + standalone HTML) from an Analysis."""

import base64
import datetime
import html
import math
import os
from typing import List

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from telemetry_analyzer.analyze import Analysis  # noqa: E402

# PX4 v1.16 defaults of parameters that commonly explain a flag; the debrief
# lists any that differ in the run's ULog.
WATCHED_PARAMS = {
    'MPC_XY_VEL_P_ACC': 1.8, 'MPC_XY_VEL_I_ACC': 0.4, 'MPC_XY_VEL_D_ACC': 0.2,
    'MPC_Z_VEL_P_ACC': 4.0, 'MPC_XY_P': 0.95, 'MPC_Z_P': 1.0, 'MPC_THR_MAX': 1.0,
    'MPC_THR_HOVER': 0.60, 'MC_ROLLRATE_P': 0.15, 'MC_PITCHRATE_P': 0.15,
    'COM_OF_LOSS_T': 1.0,
}

NEXT_STEPS = {
    'tracking': ('Tracking error above limit: look at the lag and oscillation rows for the '
                 "mechanism, compare with the controller's nominal runs, and re-fly the same "
                 'seed to tell a one-off from a regression.'),
    'lag': ('Response lags the command: check the command round trip and loop period in '
            'status.csv for added transport or executor delay; for the MPC, compare the '
            'model time constant with the identified lag (fit_velocity_lag).'),
    'oscillation': ('Sustained oscillation at {peak:.2f} Hz: compare PX4 velocity/rate gains '
                    'with their defaults (listed below if changed) and look for added delay, '
                    'which erodes phase margin. Reduce the gain or remove the delay and re-fly.'),
    'saturation': ('Thrust or motors at their limit for {duty:.0f} % of the flight: check '
                   'MPC_THR_MAX / MPC_THR_HOVER and vehicle mass, or lower the trajectory '
                   'acceleration limits to restore control margin.'),
    'dropouts': ('{count} setpoint gaps while streaming: check host load and timer overruns '
                 '(loop_period_ms), and the DDS transport. Gaps longer than COM_OF_LOSS_T '
                 "trigger PX4's offboard-loss failsafe."),
}


def _timeline(a: Analysis) -> List[str]:
    ev = a.run.events
    s = a.run.status
    t0 = float(s['recv_time_s'].iloc[0]) if not s.empty else 0.0
    lines = []
    if not ev.empty:
        for t, e in zip(ev['recv_time_s'], ev['event'].astype(str)):
            lines.append(f't+{t - t0:6.1f} s  {e}')
    return lines


def _changed_params(a: Analysis):
    u = a.run.ulog
    if u is None:
        return []
    out = []
    for k, d in WATCHED_PARAMS.items():
        v = u.params.get(k)
        if v is not None and not math.isclose(v, d, rel_tol=1e-3, abs_tol=1e-4):
            out.append((k, v, d))
    return out


def plot(a: Analysis, path: str):
    se = a.series
    fig, ax = plt.subplots(3, 2, figsize=(11, 9.5))
    status = se.get('status')
    # 1. reference vs measured position
    p = ax[0, 0]
    if 't' in se and len(se['t']):
        t = se['t'] - se['t'][0]
        for i, (lab, c) in enumerate(zip('xyz', ('C0', 'C1', 'C2'))):
            p.plot(t, se['ref'][:, i], '--', color=c, lw=1, label=f'{lab} ref')
            p.plot(t, se['pos'][:, i], color=c, lw=1.2, label=f'{lab} meas')
        p.legend(fontsize=7, ncol=3)
    p.set_title(f'Commanded vs measured position ({a.phase})', fontsize=9)
    p.set_xlabel('t [s]')
    p.set_ylabel('[m]')
    # 2. tracking error and high-passed error
    p = ax[0, 1]
    if 't' in se and len(se['t']):
        e = np.linalg.norm(se['pos'] - se['ref'], axis=1)
        p.plot(se['t'] - se['t'][0], e, 'k', lw=1, label='|p - p_ref|')
        if 'err_hp' in se:
            g, hp = se['err_hp']
            p.plot(g - se['t'][0], np.linalg.norm(hp, axis=1), color='C3', lw=0.8,
                   label='high-passed error')
        p.legend(fontsize=7)
    p.set_title('Tracking error', fontsize=9)
    p.set_xlabel('t [s]')
    p.set_ylabel('[m]')
    # 3. cross-correlation
    p = ax[1, 0]
    if 'lag' in se and se['lag'].lags_s:
        le = se['lag']
        p.plot(le.lags_s, le.correlation, 'C0')
        p.axvline(le.lag_s, color='C3', ls='--', label=f'lag {le.lag_s * 1e3:.0f} ms')
        p.legend(fontsize=7)
    p.set_title('Cross-correlation: reference vs measured velocity', fontsize=9)
    p.set_xlabel('lag [s]')
    # 4. PSD of the high-passed error
    p = ax[1, 1]
    if 'osc' in se and se['osc'].freqs_hz:
        o = se['osc']
        f = np.asarray(o.freqs_hz)
        m = f > 0
        p.semilogy(f[m], np.asarray(o.psd)[m] + 1e-12, 'C0')
        if np.isfinite(o.peak_hz):
            p.axvline(o.peak_hz, color='C3', ls='--', label=f'peak {o.peak_hz:.2f} Hz')
            p.legend(fontsize=7)
        p.set_xlim(0, 12)
    p.set_title('Error spectrum (high-passed, Welch)', fontsize=9)
    p.set_xlabel('f [Hz]')
    # 5. setpoint inter-arrival times
    p = ax[2, 0]
    sp = a.run.setpoints
    if not sp.empty and status is not None and not status.empty:
        rt = np.sort(sp['recv_time_s'].to_numpy())
        t0 = float(status['recv_time_s'].iloc[0])
        p.plot(rt[1:] - t0, np.diff(rt) * 1e3, 'C0', lw=0.8)
        if 'dropouts' in se:
            p.axhline(se['dropouts'].gap_threshold_s * 1e3, color='C3', ls='--',
                      label='dropout threshold')
            w0, w1 = se['setpoint_window']
            p.axvspan(w0 - t0, w1 - t0, color='0.9', label='streaming window')
            p.legend(fontsize=7)
        p.set_yscale('log')
    p.set_title('Setpoint inter-arrival time', fontsize=9)
    p.set_xlabel('t since start [s]')
    p.set_ylabel('[ms]')
    # 6. thrust and motors
    p = ax[2, 1]
    u = se.get('ulog')
    if u is not None and u.t_s.size:
        tt = u.t_s - u.t_s[0]
        p.plot(tt, u.thrust, 'C0', lw=0.8, label='|thrust setpoint|')
        if u.motors.size:
            p.plot(u.motors_t_s - u.t_s[0], np.nanmax(u.motors, axis=1), 'C1', lw=0.6,
                   label='max motor')
        p.axhline(se['thr_max'], color='C3', ls='--', label='MPC_THR_MAX')
        p.set_ylim(0, 1.05)
        p.legend(fontsize=7)
    else:
        p.text(0.5, 0.5, 'no PX4 ULog', ha='center', transform=p.transAxes)
    p.set_title('Thrust / motors (PX4 ULog)', fontsize=9)
    p.set_xlabel('t since log start [s]')
    for row in ax:
        for x in row:
            x.grid(alpha=0.3)
            x.tick_params(labelsize=7)
    fig.suptitle(f'{a.run.name}: {a.verdict}', fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _fmt(v):
    if isinstance(v, float):
        return 'n/a' if math.isnan(v) else f'{v:.4g}'
    return str(v)


def write(a: Analysis, out_dir: str, stem: str = 'debrief') -> dict:
    os.makedirs(out_dir, exist_ok=True)
    png = os.path.join(out_dir, f'{stem}.png')
    plot(a, png)
    m = a.run.meta
    s = a.run.status
    dur = (float(s['recv_time_s'].iloc[-1] - s['recv_time_s'].iloc[0])
           if not s.empty else math.nan)
    final = str(s['state'].iloc[-1]) if not s.empty else 'NO_DATA'
    rows = [(r.check, r.verdict, r.detail, r.limit) for r in a.results]
    steps = []
    for r in a.results:
        if r.verdict != 'FLAG':
            continue
        x = r.extra
        steps.append(NEXT_STEPS[r.check].format(
            peak=x.get('peak_hz', float('nan')), duty=100 * x.get('duty', float('nan')),
            count=int(x.get('count', 0))))
    if not steps:
        steps.append('No check flagged. Archive the run as a nominal reference; nothing to '
                     'follow up from this flight.')
    na = [r.check for r in a.results if r.verdict == 'N/A']
    if na:
        steps.append('Not evaluated: ' + ', '.join(na) + ' (missing data, see table).')
    changed = _changed_params(a)
    timeline = _timeline(a)
    when = datetime.datetime.now().isoformat(timespec='seconds')

    md = [f'# Test debrief: {a.run.name}', '',
          f'**Verdict: {a.verdict}**' + (f' ({", ".join(a.flags)})' if a.flags else ''), '',
          '| Scenario | Controller | Seed | Final state | Run length | Analysed phase |',
          '|---|---|---|---|---|---|',
          f'| {m.get("scenario", "?")} | {m.get("controller", "?")} | {m.get("seed", "?")} '
          f'| {final} | {dur:.1f} s | {a.phase or "none"} |', '',
          '## What happened', '']
    md += ['```'] + (timeline or ['(no events recorded)']) + ['```', '']
    if changed:
        md += ['Non-default PX4 parameters in the ULog: ' +
               ', '.join(f'`{k}` = {v:g} (default {d:g})' for k, v, d in changed), '']
    md += ['## Checks', '', '| Check | Verdict | Measured | Limit |', '|---|---|---|---|']
    md += [f'| {c} | **{v}** | {d} | {lim} |' for c, v, d, lim in rows]
    md += ['', f'![debrief plots]({os.path.basename(png)})', '', '## Suggested next steps', '']
    md += [f'{i + 1}. {t}' for i, t in enumerate(steps)]
    md += ['', f'<sub>telemetry_analyzer, {when}; sources: {", ".join(_sources(a))}</sub>', '']
    md_path = os.path.join(out_dir, f'{stem}.md')
    with open(md_path, 'w') as f:
        f.write('\n'.join(md))

    with open(png, 'rb') as f:
        img = base64.b64encode(f.read()).decode()
    color = {'OK': '#1a7f37', 'FLAG': '#cf222e', 'N/A': '#6e7781'}
    trs = ''.join(
        f'<tr><td>{html.escape(c)}</td><td style="color:{color[v]};font-weight:bold">{v}</td>'
        f'<td>{html.escape(d)}</td><td>{html.escape(lim)}</td></tr>' for c, v, d, lim in rows)
    lis = ''.join(f'<li>{html.escape(t)}</li>' for t in steps)
    params = ''
    if changed:
        params = '<p>Non-default PX4 parameters: ' + ', '.join(
            f'<code>{k}</code> = {v:g} (default {d:g})' for k, v, d in changed) + '</p>'
    page = f"""<!DOCTYPE html><html><head><meta charset="utf-8">
<title>Debrief {html.escape(a.run.name)}</title>
<style>body{{font-family:system-ui,sans-serif;max-width:1000px;margin:1em auto;font-size:13px}}
table{{border-collapse:collapse}}td,th{{border:1px solid #ccc;padding:3px 6px}}
pre{{background:#f6f8fa;padding:6px;font-size:11px}}img{{width:100%}}</style></head><body>
<h2>Test debrief: {html.escape(a.run.name)}</h2>
<p><b>Verdict: {a.verdict}</b> {html.escape(', '.join(a.flags))}</p>
<table><tr><th>Scenario</th><th>Controller</th><th>Seed</th><th>Final state</th>
<th>Run length</th><th>Analysed phase</th></tr><tr><td>{m.get("scenario", "?")}</td>
<td>{m.get("controller", "?")}</td><td>{m.get("seed", "?")}</td><td>{final}</td>
<td>{dur:.1f} s</td><td>{a.phase or "none"}</td></tr></table>
<h3>What happened</h3><pre>{html.escape(chr(10).join(timeline))}</pre>{params}
<h3>Checks</h3><table><tr><th>Check</th><th>Verdict</th><th>Measured</th><th>Limit</th></tr>
{trs}</table><img src="data:image/png;base64,{img}">
<h3>Suggested next steps</h3><ol>{lis}</ol>
<p style="color:#6e7781">telemetry_analyzer, {when}</p></body></html>"""
    html_path = os.path.join(out_dir, f'{stem}.html')
    with open(html_path, 'w') as f:
        f.write(page)
    return {'md': md_path, 'html': html_path, 'png': png}


def _sources(a: Analysis):
    out = ['status.csv', 'setpoints.csv', 'events.csv']
    if a.run.ulog is not None:
        out.append('px4.ulg')
    return out
