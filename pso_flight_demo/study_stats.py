"""Statistics for multi-seed studies: bootstrap CI and paired Wilcoxon.

Uses SciPy for the Wilcoxon test; only the study/report scripts import this module.
"""
import numpy as np


def bootstrap_ci(values, statistic=np.median, n_boot=10000, level=0.95, rng_seed=0):
    """Percentile bootstrap CI of ``statistic``; NaNs dropped, empty -> (nan, nan)."""
    x = np.asarray(values, dtype=float).ravel()
    x = x[~np.isnan(x)]
    if not len(x):
        return (float('nan'), float('nan'))
    rng = np.random.default_rng(rng_seed)
    samples = x[rng.integers(0, len(x), size=(n_boot, len(x)))]
    stats = statistic(samples, axis=1)
    tail = (1.0 - level) / 2.0 * 100.0
    low, high = np.percentile(stats, [tail, 100.0 - tail])
    return (float(low), float(high))


def paired_wilcoxon(a, b):
    """Two-sided Wilcoxon signed-rank test on pairs (a_i, b_i).

    Pairs with a NaN are dropped. ``n`` is the number of remaining pairs; with
    ``n < 6`` or all differences zero, statistic and p-value are ``None``.
    """
    from scipy.stats import wilcoxon
    a, b = np.asarray(a, dtype=float).ravel(), np.asarray(b, dtype=float).ravel()
    if a.shape != b.shape:
        raise ValueError("Paired samples must have equal length")
    keep = ~(np.isnan(a) | np.isnan(b))
    a, b = a[keep], b[keep]
    n = int(len(a))
    if n < 6 or np.all(a - b == 0):
        return dict(n=n, statistic=None, p_value=None)
    result = wilcoxon(a, b)
    return dict(n=n, statistic=float(result.statistic), p_value=float(result.pvalue))
