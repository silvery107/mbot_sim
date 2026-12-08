"""Pure statistics helpers (no ROS imports)."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class RateStats:
    """Publish rate measured from a sequence of arrival times."""

    count: int
    mean_hz: float
    median_hz: float
    max_gap_s: float
    span_s: float


def rate_stats(times):
    """
    Return RateStats for arrival times in seconds, or None with fewer than two samples.

    The mean rate is (count - 1) / span, which is robust to a late first message.
    The median rate is 1 / median period, which ignores isolated gaps.
    """
    t = np.sort(np.asarray(times, dtype=float))
    if t.size < 2 or t[-1] <= t[0]:
        return None
    periods = np.diff(t)
    span = float(t[-1] - t[0])
    median_period = float(np.median(periods))
    return RateStats(
        count=int(t.size),
        mean_hz=(t.size - 1) / span,
        median_hz=1.0 / median_period if median_period > 0.0 else math.inf,
        max_gap_s=float(periods.max()),
        span_s=span,
    )


def summarize(values):
    """Return count, mean, rmse, median, p1, p5, p95, p99, min and max of the finite values."""
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if v.size == 0:
        return None
    p1, p5, p50, p95, p99 = np.percentile(v, [1, 5, 50, 95, 99])
    return {
        'count': int(v.size),
        'mean': float(v.mean()),
        'rmse': float(np.sqrt(np.mean(v * v))),
        'median': float(p50),
        'p1': float(p1),
        'p5': float(p5),
        'p95': float(p95),
        'p99': float(p99),
        'min': float(v.min()),
        'max': float(v.max()),
    }


def count_non_increasing(stamps):
    """Count consecutive pairs whose stamp does not increase (back steps or duplicates)."""
    s = np.asarray(stamps, dtype=float)
    if s.size < 2:
        return 0
    return int(np.count_nonzero(np.diff(s) <= 0.0))


def round_sig(x, digits=6):
    """Round to a number of significant digits, keeping zeros and non-finite values."""
    x = float(x)
    if x == 0.0 or not math.isfinite(x):
        return x
    return round(x, digits - 1 - int(math.floor(math.log10(abs(x)))))
