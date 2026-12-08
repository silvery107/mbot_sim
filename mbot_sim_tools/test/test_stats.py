import math

from mbot_sim_tools.stats import count_non_increasing, rate_stats, round_sig, summarize
import numpy as np
import pytest


def test_rate_stats_uniform():
    r = rate_stats(np.arange(101) * 0.1)
    assert r.count == 101
    assert r.mean_hz == pytest.approx(10.0)
    assert r.median_hz == pytest.approx(10.0)
    assert r.max_gap_s == pytest.approx(0.1)
    assert r.span_s == pytest.approx(10.0)


def test_rate_stats_gap_lowers_mean_not_median():
    t = np.concatenate([np.arange(50) * 0.1, 6.0 + np.arange(50) * 0.1])
    r = rate_stats(t)
    assert r.median_hz == pytest.approx(10.0)
    assert r.mean_hz == pytest.approx(99 / t[-1])
    assert r.max_gap_s == pytest.approx(6.0 - 4.9)


def test_rate_stats_unsorted_and_jitter():
    rng = np.random.default_rng(0)
    t = np.arange(1000) * 0.04 + rng.normal(0.0, 0.002, 1000)
    r = rate_stats(rng.permutation(t))
    assert r.mean_hz == pytest.approx(25.0, rel=0.01)


@pytest.mark.parametrize('times', [[], [1.0], [2.0, 2.0]])
def test_rate_stats_degenerate(times):
    assert rate_stats(times) is None


def test_summarize_ignores_non_finite():
    s = summarize([1.0, -1.0, math.inf, math.nan, 3.0, -3.0])
    assert s['count'] == 4
    assert s['mean'] == pytest.approx(0.0)
    assert s['rmse'] == pytest.approx(math.sqrt(5.0))
    assert s['min'] == -3.0 and s['max'] == 3.0
    assert summarize([math.inf]) is None


def test_count_non_increasing():
    assert count_non_increasing([0.0, 1.0, 1.0, 2.0, 1.5, 3.0]) == 2
    assert count_non_increasing([0.0, 0.1, 0.2]) == 0
    assert count_non_increasing([5.0]) == 0


def test_round_sig():
    assert round_sig(23.630267425) == 23.6303
    assert round_sig(8.942488e-05) == 8.94249e-05
    assert round_sig(0.0) == 0.0
    assert math.isinf(round_sig(math.inf))
