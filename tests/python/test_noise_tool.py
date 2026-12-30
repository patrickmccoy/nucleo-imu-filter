"""tools/noise.py: the Allan deviation and the figures read off it, on synthetic noise of known size."""
import numpy as np


FS = 400.0


def white(n, density, rng):
    """White noise of the given density (units/sqrt(Hz)) sampled at FS."""
    return rng.normal(0.0, density * np.sqrt(FS), (n, 1))


def test_white_noise_density_and_slope(noise):
    rng = np.random.default_rng(1)
    x = white(400_000, 0.01, rng)
    tau, sig = noise.allan(x, FS)
    dens, slope = noise.white_density(tau, sig)
    assert abs(dens[0] / 0.01 - 1) < 0.03
    assert abs(slope[0] + 0.5) < 0.05
    i = np.argmin(abs(tau - 1.0))
    assert abs(sig[i, 0] * np.sqrt(tau[i]) / 0.01 - 1) < 0.05  # sigma(tau) = N / sqrt(tau)


def test_taus_span_one_sample_to_a_ninth_of_the_record(noise):
    rng = np.random.default_rng(2)
    n = 90_000
    tau, _ = noise.allan(white(n, 0.01, rng), FS)
    assert tau[0] == 1 / FS
    assert abs(tau[-1] - (n // 9) / FS) < 1 / FS
    assert np.all(np.diff(tau) > 0)


def test_random_walk_turns_the_curve_up(noise):
    """White noise plus a slow random walk: the minimum lies between the two, and is bounded."""
    rng = np.random.default_rng(3)
    n = 800_000
    x = white(n, 0.01, rng) + np.cumsum(rng.normal(0.0, 2e-5, (n, 1)), axis=0)
    tau, sig = noise.allan(x, FS)
    (bi,) = noise.bias_instability(tau, sig)
    assert bi["bounded"]
    assert 1.0 < bi["tau_s"] < tau[-1]
    assert np.isclose(bi["value"], np.nanmin(sig[tau >= 1.0, 0]) / 0.664)


def test_pure_white_noise_minimum_is_an_upper_bound(noise):
    rng = np.random.default_rng(4)
    tau, sig = noise.allan(white(200_000, 0.01, rng), FS)
    (bi,) = noise.bias_instability(tau, sig)
    assert not bi["bounded"]  # still falling at the end of the record


def test_gaps_are_left_out(noise):
    """Dropping a block of samples and closing up the hole would read a step as noise; with the
    sample times, windows across the hole are skipped and the result matches the gap-free one."""
    rng = np.random.default_rng(5)
    n = 200_000
    x = white(n, 0.01, rng) + 1.0 * (np.arange(n) >= n // 2)[:, None]  # a step where samples are lost
    t = np.arange(n) / FS
    keep = np.ones(n, dtype=bool)
    keep[n // 2 - 200:n // 2 + 200] = False  # 1 s of samples lost across the step
    xs, ts = x[keep], t[keep]
    tau, with_t = noise.allan(xs, FS, ts)
    _, without_t = noise.allan(xs, FS)
    i = np.argmin(abs(tau - 1.0))
    assert abs(with_t[i, 0] * np.sqrt(tau[i]) / 0.01 - 1) < 0.1
    assert without_t[i, 0] > 2 * with_t[i, 0]


def test_block_means_drop_the_partial_block(noise):
    t = np.arange(0, 250.0, 0.5)
    x = np.column_stack([t, 2 * t])
    m = noise.block_means(t, x, 60.0)
    assert m.shape == (4, 2)
    assert np.allclose(m[:, 0], [29.75, 89.75, 149.75, 209.75])
