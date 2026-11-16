"""Tests for the counter-based random numbers of the plant."""

import numpy as np
import pytest

from softplc_lab.plant import rng


def check(got, expected, what, tol):
    assert abs(got - expected) <= tol, f"ECHEC {what}: obtenu {got!r}, attendu {expected!r} +/- {tol}"


def test_same_keys_give_the_same_value():
    a = rng.normal(7, 5, 3, rng.Stream.Y1_NOISE)
    b = rng.normal(7, 5, 3, rng.Stream.Y1_NOISE)
    assert a == b, f"ECHEC repeat: obtenu {a!r} puis {b!r}"


def test_value_does_not_depend_on_the_batch_around_it():
    # Line (seed 7, cycle 5, step 3) alone, then in the middle of other lines.
    alone = rng.normal(7, 5, 3, rng.Stream.Y1_NOISE)
    batch = rng.normal(np.array([1, 7, 9]), np.array([0, 5, 2]), 3, rng.Stream.Y1_NOISE)
    assert batch[1] == alone, f"ECHEC batch: obtenu {batch[1]!r}, attendu {alone!r}"


def test_normal_moments():
    # 10^6 draws: standard error of the mean 0.001, of the std about 0.0007.
    z = rng.normal(11, np.arange(1_000_000), 0, rng.Stream.Y1_NOISE)
    check(float(z.mean()), 0.0, "mean", 0.005)
    check(float(z.std()), 1.0, "std", 0.005)
    # P(|Z| > 3) = 0.0027 for a true normal.
    check(float(np.mean(np.abs(z) > 3.0)), 0.0027, "3-sigma tail", 0.0003)


def test_uniform_range_and_mean():
    u = rng.uniform(11, np.arange(1_000_000), 0, rng.Stream.RECIPE)
    assert u.min() >= 0.0 and u.max() < 1.0, f"ECHEC range: [{u.min()}, {u.max()}]"
    # Standard error of the mean of U(0,1): sqrt(1/12) / 1000 = 0.00029.
    check(float(u.mean()), 0.5, "uniform mean", 0.0015)


def test_streams_and_neighbour_keys_are_uncorrelated():
    n = np.arange(200_000)
    z1 = rng.normal(3, n, 0, rng.Stream.Y1_NOISE)
    z2 = rng.normal(3, n, 0, rng.Stream.Y2_NOISE)
    z_next_seed = rng.normal(4, n, 0, rng.Stream.Y1_NOISE)
    # |r| of independent series of 2e5 points stays below 4 / sqrt(2e5) = 0.009.
    check(float(np.corrcoef(z1, z2)[0, 1]), 0.0, "streams", 0.009)
    check(float(np.corrcoef(z1, z_next_seed)[0, 1]), 0.0, "seeds", 0.009)
    check(float(np.corrcoef(z1[:-1], z1[1:])[0, 1]), 0.0, "lag-1", 0.009)


def test_negative_key_is_rejected():
    with pytest.raises(ValueError):
        rng.normal(-1, 0, 0, rng.Stream.Y1_NOISE)
