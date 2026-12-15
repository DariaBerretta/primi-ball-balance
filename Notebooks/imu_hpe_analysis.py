"""Shared, offline readers and timing/kinematics helpers for PRIMI recordings."""
from pathlib import Path
import io
import re
import tarfile
import zipfile

import numpy as np
import pandas as pd
from scipy.integrate import cumulative_trapezoid

G = 9.80665
STREAMS = ('imu', 'imu_filtered', 'events', 'movenet', 'ofk')
LABELS = {'imu': 'IMU raw', 'imu_filtered': 'IMU filtered', 'events': 'Events',
          'movenet': 'MoveEnet', 'ofk': 'OF+KF'}
COLORS = {'imu': '#0072B2', 'imu_filtered': '#009E73', 'events': '#777777',
          'movenet': '#D55E00', 'ofk': '#7B3294'}
# The AE payload is a YARP-escaped binary string, not a list of numeric events.
# Parse only packet headers: sequence, envelope time, recorder time, duration (us).
AE_HEADER = re.compile(rb'^(\d+)\s+(\d+\.\d+)\s+(\d+\.\d+)\s+AE\s+(\d+)\s+"')


def find_session(name):
    """Resolve an extracted recording or archive from repo root or Notebooks/."""
    path = Path(name).expanduser()
    for base in (path, Path('data') / path, Path('../data') / path):
        for candidate in (base, Path(str(base)+'.zip'), Path(str(base)+'.tar.gz')):
            if candidate.exists():
                return candidate.resolve()
    raise FileNotFoundError(f'Cannot find {name}; set SESSION to the recording directory or archive.')


def read_session(session):
    """Read the five existing streams. No YARP runtime or velocity port is needed."""
    session = Path(session)
    def read_logs(read):
        rows = {}
        for stream in STREAMS:
            with read(stream) as f:
                if stream == 'events':
                    # YARP escapes embedded newlines; validate every record instead of
                    # decoding the binary string as UTF-8 or silently skipping bad rows.
                    headers = []
                    for i, line in enumerate(f, 1):
                        match = AE_HEADER.match(line)
                        if not match or not line.rstrip(b'\r\n').endswith(b'"'):
                            raise ValueError(f'Unsupported AE packet format at line {i}')
                        headers.append(tuple(map(float, match.groups())))
                    data = np.asarray(headers, dtype=float)
                else:
                    raw = f.read().decode('ascii')
                    if stream in ('movenet', 'ofk'):
                        raw = raw.replace('SKLT', '').replace('(', '').replace(')', '')
                    data = np.loadtxt(io.StringIO(raw), ndmin=2)
                expected = {'imu': 8, 'imu_filtered': 10, 'events': 4,
                            'movenet': 42, 'ofk': 42}[stream]
                if data.ndim != 2 or data.shape[1] != expected or len(data) < 2:
                    raise ValueError(f'{stream}: expected at least two rows and {expected} columns')
                if not np.isfinite(data[:, :3]).all():
                    raise ValueError(f'{stream}: invalid header timestamps')
                rows[stream] = data
        return rows
    if session.is_dir():
        return read_logs(lambda s: (session / s / 'data.log').open('rb'))
    def member(names, stream):
        matches = [n for n in names if n.lstrip('./') == f'{stream}/data.log'
                   or n.endswith(f'/{stream}/data.log')]
        if len(matches) != 1:
            raise ValueError(f'Expected exactly one {stream}/data.log, got {len(matches)}')
        return matches[0]
    if zipfile.is_zipfile(session):
        with zipfile.ZipFile(session) as z:
            return read_logs(lambda s: z.open(member(z.namelist(), s)))
    with tarfile.open(session) as z:
        names = z.getnames()
        return read_logs(lambda s: z.extractfile(member(names, s)))


def exact_pairs(a, b):
    """Match unique source IDs exactly; refuse ambiguous duplicate keys."""
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('Nonfinite source key')
    if len(np.unique(a)) != len(a) or len(np.unique(b)) != len(b):
        raise ValueError('Duplicate source keys: split sessions or inspect clocks before matching')
    _, ia, ib = np.intersect1d(a, b, return_indices=True)
    return ia, ib


def imu_pairs(rows):
    # Feather acquisition timestamp, not row index or YARP reception timestamp.
    return exact_pairs(rows['imu'][:, 3], rows['imu_filtered'][:, 3])


def event_pairs(events, hpe):
    # Both logs serialize envelope timestamps to six decimal places. Match only
    # unique exact times; never pretend the nearest packet is the source packet.
    key = np.rint(events[:, 1] * 1e6).astype(np.int64)
    query = np.rint(hpe[:, 1] * 1e6).astype(np.int64)
    unique, first, counts = np.unique(key, return_index=True, return_counts=True)
    lookup = dict(zip(unique[counts == 1], first[counts == 1]))
    ih = np.array([i for i, k in enumerate(query) if k in lookup], dtype=int)
    ie = np.array([lookup[query[i]] for i in ih], dtype=int)
    return ie, ih


def wrist_position(data, wrist=8):
    """Return upward image coordinate (pixels); zero confidence is missing."""
    y = -data[:, 3:29].reshape(-1, 13, 2)[:, wrist, 1].copy()
    confidence = data[:, 29 + wrist]
    y[(confidence <= 0) | ~np.isfinite(confidence)] = np.nan
    return y


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return dict(N=0, mean=np.nan, median=np.nan, p95=np.nan, p99=np.nan, std=np.nan)
    return dict(N=len(a), mean=a.mean(), median=np.median(a), p95=np.percentile(a, 95),
                p99=np.percentile(a, 99), std=a.std())


def require_increasing(t, name):
    if np.any(~np.isfinite(t)) or np.any(np.diff(t) <= 0):
        raise ValueError(f'{name}: timestamps must be strictly increasing')


def feather_time(data):
    # Unsigned 32-bit microsecond clock. Unwrap normal rollover, reject reversals.
    us = data[:, 3].astype(np.int64)
    delta = np.diff(us)
    delta = np.where(delta < -(2**31), delta + 2**32, delta)
    if np.any(delta <= 0) or np.any(delta >= 2**31):
        raise ValueError('Feather timestamps contain duplicates or a clock reset')
    return np.r_[0., np.cumsum(delta * 1e-6)]


def causal_derivatives(t, y, window=0.6, degree=2):
    """Trailing local polynomial, evaluated at newest source sample, not centered."""
    require_increasing(t, 'HPE source')
    v = np.full(len(t), np.nan)
    a = np.full(len(t), np.nan)
    gap = 3 * np.median(np.diff(t))
    for i, end in enumerate(t):
        start = np.searchsorted(t, end-window, side='left')
        tt, yy = t[start:i+1], y[start:i+1]
        # Do not bridge invalid detections, large gaps or insufficient support.
        if len(tt) < max(4, degree+1) or tt[-1]-tt[0] < .65*window:
            continue
        if np.any(~np.isfinite(yy)) or np.any(np.diff(tt) > gap):
            continue
        coeff = np.polynomial.polynomial.polyfit(tt-end, yy, degree)
        v[i], a[i] = coeff[1], 2*coeff[2]
    return v, a


def interp_valid(t, y, grid):
    """Offline interpolation only between adjacent valid observations, no extrapolation."""
    require_increasing(t, 'interpolation time')
    j = np.searchsorted(t, grid, side='right') - 1
    j = np.clip(j, 0, len(t)-2)
    gap = 3 * np.median(np.diff(t))
    ok = ((grid >= t[j]) & (grid <= t[j+1]) & (t[j+1]-t[j] <= gap)
          & np.isfinite(y[j]) & np.isfinite(y[j+1]))
    out = np.full(len(grid), np.nan)
    out[ok] = y[j[ok]] + (y[j[ok]+1]-y[j[ok]]) * (grid[ok]-t[j[ok]]) / (t[j[ok]+1]-t[j[ok]])
    return out


def lag_curve(t_ref, ref, t_test, test, grid_step=.02, max_lag=.6):
    """Positive lag means test follows reference. Use identical valid times for all lags."""
    shifts = np.arange(-round(max_lag/grid_step), round(max_lag/grid_step)+1)*grid_step
    lo = max(t_ref[0], t_test[0]+max_lag)
    hi = min(t_ref[-1], t_test[-1]-max_lag)
    grid = np.arange(lo, hi, grid_step)
    x = interp_valid(t_ref, ref, grid)
    ys = np.array([interp_valid(t_test, test, grid+d) for d in shifts])
    valid = np.isfinite(x) & np.all(np.isfinite(ys), axis=0)
    corr = np.full(len(shifts), np.nan)
    if valid.sum() >= 20 and np.std(x[valid]) > 0:
        for i, y in enumerate(ys):
            if np.std(y[valid]) > 0:
                corr[i] = np.corrcoef(x[valid], y[valid])[0, 1]
    return shifts, corr, int(valid.sum())


def integrate_vertical(data, bias=0., initial_velocity=0.):
    t = feather_time(data)
    return t, initial_velocity + cumulative_trapezoid(data[:, 8]-bias, t, initial=0.)


def age_curve(data, grid, t0):
    """Age of latest available source timestamp, with no look-ahead."""
    rx = data[:, 2]-t0
    require_increasing(rx, 'recorder reception')
    latest = np.maximum.accumulate(data[:, 1]-t0)
    j = np.searchsorted(rx, grid, side='right')-1
    result = np.full(len(grid), np.nan)
    ok = j >= 0
    result[ok] = (grid[ok]-latest[j[ok]])*1000
    return result


def common_lag_curves(t_ref, ref, tests, grid_step=.02, max_lag=.6):
    """Use exactly the same reference instants for every lag and test signal."""
    shifts = np.arange(-round(max_lag/grid_step), round(max_lag/grid_step)+1)*grid_step
    lo = max(t_ref[0], max(t[0]+max_lag for t, _ in tests.values()))
    hi = min(t_ref[-1], min(t[-1]-max_lag for t, _ in tests.values()))
    grid = np.arange(lo, hi, grid_step)
    x = interp_valid(t_ref, ref, grid)
    ys = {name: np.array([interp_valid(t, y, grid+d) for d in shifts])
          for name, (t, y) in tests.items()}
    valid = np.isfinite(x)
    for y in ys.values():
        valid &= np.all(np.isfinite(y), axis=0)
    out = {}
    for name, y in ys.items():
        corr = np.full(len(shifts), np.nan)
        if valid.sum() >= 20 and np.std(x[valid]) > 0:
            for i, v in enumerate(y):
                if np.std(v[valid]) > 0:
                    corr[i] = np.corrcoef(x[valid], v[valid])[0, 1]
        out[name] = (shifts, corr, int(valid.sum()))
    return out
