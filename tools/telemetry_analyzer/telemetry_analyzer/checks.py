"""
Signal metrics behind the analyzer checks. Pure numpy, unit tested on synthetic data.

tracking_error:  RMS / max of |p - p_ref|
estimate_lag:    delay of the measured signal behind the commanded one, from the
                 peak of the cross-correlation
oscillation:     spectral peak and zero-crossing rate of the high-passed error
saturation_duty: fraction of airborne time with thrust or a motor at its limit
dropouts:        gaps in a periodic message stream
"""

from dataclasses import asdict, dataclass, field
import math
from typing import Dict, List, Optional, Sequence

import numpy as np


# --------------------------------------------------------------------------- helpers

def resample(t: np.ndarray, x: np.ndarray, rate_hz: float):
    """Linear interpolation of x(t) (N, ...) onto a uniform grid."""
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    if t.size < 2:
        return t, x
    order = np.argsort(t)
    t, x = t[order], x[order]
    keep = np.concatenate([[True], np.diff(t) > 0])
    t, x = t[keep], x[keep]
    grid = np.arange(t[0], t[-1], 1.0 / rate_hz)
    if x.ndim == 1:
        return grid, np.interp(grid, t, x)
    return grid, np.stack([np.interp(grid, t, x[:, i]) for i in range(x.shape[1])], axis=1)


def moving_average(x: np.ndarray, n: int) -> np.ndarray:
    """Centred moving average with edge padding (same length as x)."""
    if n <= 1:
        return np.asarray(x, dtype=float)
    x = np.asarray(x, dtype=float)
    pad_l, pad_r = n // 2, n - 1 - n // 2
    xp = np.concatenate([np.full(pad_l, x[0]), x, np.full(pad_r, x[-1])])
    c = np.cumsum(np.concatenate([[0.0], xp]))
    return (c[n:] - c[:-n]) / n


def high_pass(x: np.ndarray, rate_hz: float, window_s: float) -> np.ndarray:
    """Return x minus its centred moving average over window_s (removes slow trends)."""
    n = max(1, int(round(window_s * rate_hz)))
    return np.asarray(x, dtype=float) - moving_average(x, n)


# --------------------------------------------------------------------------- tracking

@dataclass
class TrackingStats:
    samples: int
    rmse_m: float
    max_error_m: float
    rmse_xy_m: float
    rmse_z_m: float


def tracking_error(position: np.ndarray, reference: np.ndarray) -> TrackingStats:
    p = np.asarray(position, dtype=float)
    r = np.asarray(reference, dtype=float)
    if p.size == 0:
        nan = math.nan
        return TrackingStats(0, nan, nan, nan, nan)
    e = np.linalg.norm(p - r, axis=1)
    exy = np.linalg.norm(p[:, :2] - r[:, :2], axis=1)
    ez = np.abs(p[:, 2] - r[:, 2])
    return TrackingStats(int(e.size), float(np.sqrt(np.mean(e ** 2))), float(np.max(e)),
                         float(np.sqrt(np.mean(exy ** 2))), float(np.sqrt(np.mean(ez ** 2))))


# --------------------------------------------------------------------------- lag

@dataclass
class LagEstimate:
    lag_s: float                 # positive: measured lags commanded
    peak_correlation: float      # correlation coefficient at the peak (-1..1)
    lags_s: List[float] = field(default_factory=list)
    correlation: List[float] = field(default_factory=list)


def estimate_lag(commanded: np.ndarray, measured: np.ndarray, rate_hz: float,
                 max_lag_s: float = 2.0) -> LagEstimate:
    """Delay of `measured` behind `commanded` (uniformly sampled, (N,) or (N, k)).

    The signals are mean-removed per axis. For every candidate lag k the
    overlapping parts are correlated (Pearson, summed over axes), so the
    shrinking overlap at large |k| does not bias the peak towards zero. The
    peak is searched within +-max_lag_s and refined with a parabolic fit.
    """
    c = np.asarray(commanded, dtype=float)
    m = np.asarray(measured, dtype=float)
    if c.ndim == 1:
        c, m = c[:, None], m[:, None]
    if not (np.all(np.isfinite(c)) and np.all(np.isfinite(m))):
        return LagEstimate(math.nan, math.nan)
    c = c - c.mean(axis=0)
    m = m - m.mean(axis=0)
    n = c.shape[0]
    max_k = int(min(max_lag_s * rate_hz, n - 2))
    if n < 4 or max_k < 1:
        return LagEstimate(math.nan, math.nan)
    if float(np.sum(c ** 2)) <= 0.0 or float(np.sum(m ** 2)) <= 0.0:
        return LagEstimate(math.nan, math.nan)
    ks = np.arange(-max_k, max_k + 1)
    r = np.empty(ks.size)
    for i, k in enumerate(ks):
        a, b = (c[:n - k], m[k:]) if k >= 0 else (c[-k:], m[:n + k])
        den = math.sqrt(float(np.sum(a ** 2)) * float(np.sum(b ** 2)))
        r[i] = float(np.sum(a * b)) / den if den > 0 else 0.0
    j = int(np.argmax(r))
    shift = 0.0
    if 0 < j < r.size - 1:
        denom = r[j - 1] - 2 * r[j] + r[j + 1]
        if denom != 0:
            shift = 0.5 * (r[j - 1] - r[j + 1]) / denom
    lag = (ks[j] + shift) / rate_hz
    return LagEstimate(float(lag), float(r[j]), (ks / rate_hz).tolist(), r.tolist())


# --------------------------------------------------------------------------- oscillation

@dataclass
class OscillationStats:
    hp_rms_m: float              # RMS of the high-passed error
    peak_hz: float               # frequency of the largest spectral peak in the band
    peak_fraction: float         # share of in-band power within +-bw of the peak
    zero_crossing_hz: float      # zero crossings of the high-passed error per second / 2
    freqs_hz: List[float] = field(default_factory=list)
    psd: List[float] = field(default_factory=list)


def oscillation(error: np.ndarray, rate_hz: float, band_hz=(0.3, 10.0),
                hp_window_s: float = 2.0, peak_bw_hz: float = 0.25) -> OscillationStats:
    """Spectral peak and zero-crossing rate of the high-passed error.

    `error` is (N,) or (N, k); for k axes the PSDs are summed and the zero
    crossings are taken on the axis with the largest high-passed RMS.
    A sustained oscillation puts a large share of the in-band power into one
    narrow peak; broadband noise and slow tracking error do not.
    """
    e = np.asarray(error, dtype=float)
    if e.ndim == 1:
        e = e[:, None]
    n = e.shape[0]
    if n < int(4 * rate_hz):
        nan = math.nan
        return OscillationStats(nan, nan, nan, nan)
    hp = np.stack([high_pass(e[:, i], rate_hz, hp_window_s) for i in range(e.shape[1])], axis=1)
    rms_axis = np.sqrt(np.mean(hp ** 2, axis=0))
    hp_rms = float(np.sqrt(np.sum(rms_axis ** 2)))
    # Welch: 4 s Hann segments, 50 % overlap.
    seg = int(min(n, 4 * rate_hz))
    step = seg // 2
    win = np.hanning(seg)
    scale = 1.0 / (rate_hz * np.sum(win ** 2))
    freqs = np.fft.rfftfreq(seg, 1.0 / rate_hz)
    psd = np.zeros(freqs.size)
    count = 0
    for start in range(0, n - seg + 1, step):
        chunk = hp[start:start + seg] * win[:, None]
        spec = np.abs(np.fft.rfft(chunk, axis=0)) ** 2 * scale
        psd += spec.sum(axis=1)
        count += 1
    psd /= max(count, 1)
    band = (freqs >= band_hz[0]) & (freqs <= band_hz[1])
    if not band.any() or psd[band].sum() <= 0:
        return OscillationStats(hp_rms, math.nan, math.nan, math.nan, freqs.tolist(), psd.tolist())
    fb, pb = freqs[band], psd[band]
    peak = float(fb[int(np.argmax(pb))])
    near = np.abs(fb - peak) <= peak_bw_hz
    frac = float(pb[near].sum() / pb.sum())
    main = hp[:, int(np.argmax(rms_axis))]
    signs = np.signbit(main)
    zc = int(np.count_nonzero(signs[1:] != signs[:-1]))
    zc_hz = zc / (n / rate_hz) / 2.0
    return OscillationStats(hp_rms, peak, frac, float(zc_hz), freqs.tolist(), psd.tolist())


# --------------------------------------------------------------------------- saturation

@dataclass
class SaturationStats:
    samples: int
    duty: float                  # fraction of airborne samples saturated
    thrust_duty: float           # collective thrust at its limit
    motor_duty: float            # any motor at >= motor_limit
    thrust_limit: float


def saturation_duty(thrust: np.ndarray, thrust_limit: float, motors: Optional[np.ndarray] = None,
                    motor_limit: float = 0.99, thrust_tol: float = 0.01) -> SaturationStats:
    """Fraction of samples where |thrust| >= thrust_limit - tol or any motor >= motor_limit.

    `thrust` is the normalised collective thrust magnitude per sample; `motors`
    (same sample count, (N, m)) are normalised motor commands, NaN for unused.
    """
    th = np.asarray(thrust, dtype=float)
    if th.size == 0:
        return SaturationStats(0, math.nan, math.nan, math.nan, thrust_limit)
    t_sat = th >= thrust_limit - thrust_tol
    m_sat = np.zeros_like(t_sat)
    if motors is not None and np.asarray(motors).size:
        mm = np.nan_to_num(np.asarray(motors, dtype=float), nan=0.0)
        m_sat = np.max(mm, axis=1) >= motor_limit
    sat = t_sat | m_sat
    return SaturationStats(int(th.size), float(sat.mean()), float(t_sat.mean()),
                           float(m_sat.mean()), float(thrust_limit))


# --------------------------------------------------------------------------- dropouts

@dataclass
class DropoutStats:
    count: int                   # gaps longer than gap_factor * nominal period
    total_s: float               # summed length of those gaps beyond one period
    longest_s: float
    gap_threshold_s: float
    gap_times_s: List[float] = field(default_factory=list)


def dropouts(times_s: Sequence[float], nominal_hz: float, gap_factor: float = 3.0,
             window=None) -> DropoutStats:
    """Gaps in a periodic stream given its arrival times (monotonic seconds).

    With `window` = (t0, t1), only that window is considered and a stream that
    starts late or stops early counts as a gap at the edge.
    """
    t = np.sort(np.asarray(list(times_s), dtype=float))
    period = 1.0 / nominal_hz
    thr = gap_factor * period
    if window is not None:
        t0, t1 = window
        t = t[(t >= t0) & (t <= t1)]
        t = np.concatenate([[t0], t, [t1]])
    if t.size < 2:
        return DropoutStats(0, 0.0, 0.0, thr)
    d = np.diff(t)
    gaps = d > thr
    return DropoutStats(int(gaps.sum()), float(np.sum(d[gaps] - period)),
                        float(d.max()), thr, t[:-1][gaps].tolist())


def as_dict(obj, drop=('lags_s', 'correlation', 'freqs_hz', 'psd', 'gap_times_s')) -> Dict:
    d = asdict(obj)
    for k in drop:
        d.pop(k, None)
    return d
