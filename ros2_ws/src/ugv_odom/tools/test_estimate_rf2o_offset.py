"""Checks for the sign, timing conventions and observability of the RF2O fit."""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from estimate_rf2o_offset import BASE, LASER, SCAN, analyze, combine, intervals  # noqa: E402


def example(shift=80, sign=-1):
    t = np.arange(0., 42., .02)
    s = np.arange(.24, 41.77, .101)
    heading = .55*np.sin(1.4*t) + .1*np.cos(3.6*t)
    observed = np.interp(s + shift*.001, t, heading)
    return {
        BASE: np.column_stack((t, np.ones_like(t), heading)),
        LASER: np.column_stack((s, np.full_like(s, 117.), observed)),
        SCAN: np.column_stack((s, np.full_like(s, 106.),
                               np.full_like(s, sign*.0125), np.full_like(s, .1008))),
    }


@pytest.mark.parametrize('shift,sign,ref', [(86, -1, 80), (-72, 1, -75)])
def test_signed_correction_and_independent_reference(shift, sign, ref):
    data = example(shift, sign)
    fit = analyze(data)
    assert fit['offset_ms'] == shift
    assert fit['reference_ms'] == ref
    assert fit['clock'] == ('first_ray' if sign < 0 else 'publication')
    assert fit['mae_deg'] < 1.e-10 < fit['reference_mae_deg']
    assert bool(fit['warnings']) == (sign > 0)
    assert analyze(data, reference_ms=0)['offset_ms'] == shift


def test_gaps_and_unmatched_scans():
    data = example()
    b, l = data[BASE], data[LASER]
    valid = (b[:, 0] < 12.) | (b[:, 0] > 12.6)
    data[BASE] = b[valid]
    data[SCAN] = data[SCAN][12:]
    fit = analyze(data)
    assert fit['offset_ms'] == 80
    assert fit['matched'] == len(l)-12
    assert fit['warnings'] and fit['intervals'] < len(l)-12
    x, y, _, _ = intervals(b[valid, 0], b[valid, 2], l[:, 0], l[:, 2],
                            np.ones(len(l), dtype=bool))
    assert np.all((y+.2 < 12.) | (x-.2 > 12.6))


def test_constant_rate_and_mixed_clocks():
    data = example()
    data[BASE][:, 2] = data[BASE][:, 0]*.3
    with pytest.raises(ValueError, match='turn transitions'):
        analyze(data)
    data[SCAN][0, 2] *= -1
    with pytest.raises(ValueError, match='Mixed'):
        analyze(data)


def test_combined_fit_does_not_cross_recording_boundaries():
    a, b = example(78), example(82)
    b[BASE][:, 2] += 3.
    b[LASER][:, 2] -= 2.
    for series in b.values():
        series[:, 0] -= .6
    result = combine([a, b], reference_ms=0)
    assert result['offset_ms'] == 80
    assert result['intervals'] == analyze(a)['intervals'] + analyze(b)['intervals']
    assert result['recordings'] == 2 and not result['warnings']
    assert result['reference_ms'] == 0
    assert result['reference_excited_mae_deg'] > result['excited_mae_deg']


def test_combined_fit_rejects_mixed_or_single_recording():
    with pytest.raises(ValueError, match='first-ray'):
        combine([example(), example(-75, 1)])
    with pytest.raises(ValueError, match='At least two'):
        combine([example()])
