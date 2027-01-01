"""tools/imu_compare.py: the agreement score between two IMUs' attitudes, on synthetic attitudes
with known offsets and errors."""
import numpy as np


def axis_angle(axis, deg):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    h = np.radians(deg) / 2
    return np.concatenate([[np.cos(h)], np.sin(h) * axis])


def rotation(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tumbling(compare, n=4000, rate=400.0, seed=1):
    """A board at rest for 5 s, then tumbling about all axes: q_nb for each sample."""
    rng = np.random.default_rng(seed)
    t = np.arange(n) / rate
    w = np.where(t[:, None] > 5.0, np.sin(t[:, None] * [1.3, 0.7, 2.1] + rng.uniform(0, 6, 3)) * 2.0, 0.0)
    q = np.empty((n, 4))
    q[0] = axis_angle([0.2, -0.3, 1.0], 40.0)
    for k in range(1, n):
        ang = np.linalg.norm(w[k]) / rate
        dq = axis_angle(w[k], np.degrees(ang)) if ang > 0 else np.array([1.0, 0, 0, 0])
        q[k] = compare.qmul(q[k - 1], dq)
        q[k] /= np.linalg.norm(q[k])
    return t, q, t <= 5.0


def est(t, q):
    return {"t": (t * 1e6).astype(np.int64), "q": q, "init": np.ones(len(t), bool)}


def test_fixed_offsets_are_removed(compare):
    t, qa, rest = tumbling(compare)
    heading = axis_angle([0, 0, 1], 75.0)   # nav-frame: B's magnetometer sets another heading
    body = axis_angle([1, 2, 0.5], 2.5)     # body frame: B's chip sits 2.5 deg off A's
    qb = compare.qmul(compare.qmul(heading, qa), body)
    # The body offset from gravity: each chip's accelerometer at rest in four orientations.
    Rb = rotation(body)
    pairs = []
    for g in ([0, 0, -9.8], [0, -9.8, 0], [9.8, 0, 0], [5, 5, -7]):
        a_b = np.array(g, float)
        pairs.append((Rb @ a_b, a_b))
    d = compare.body_offset(pairs)
    assert np.degrees(2 * np.arccos(min(1.0, abs(np.dot(d, body))))) < 0.01
    a = compare.agreement(est(t, qa), est(t, qb), rest, d)
    assert abs(a["offset_deg"] - 2.5) < 0.01
    assert abs(a["heading_offset_deg"] - 75.0) < 0.01
    for part in ("rest", "moving"):
        assert a[part]["tilt"]["max"] < 0.01 and a[part]["yaw"]["max"] < 0.01
    # Without it, the start pose can't separate the body offset's vertical part from heading,
    # and the misbooked part shows while the board tumbles.
    a = compare.agreement(est(t, qa), est(t, qb), rest)
    assert a["rest"]["tilt"]["max"] < 0.05 and a["moving"]["tilt"]["max"] > 0.05


def test_body_offset_needs_two_directions(compare):
    pairs = [(np.array([0, 0, -9.8]), np.array([0, 0.1, -9.8]))] * 3
    assert compare.body_offset(pairs) is None


def test_drift_is_measured(compare):
    t, qa, rest = tumbling(compare)
    # B's yaw drifts 1 deg/s after the start window: a body-z rotation growing with time.
    drift = np.stack([axis_angle([0, 0, 1], max(0.0, tt - 4.0)) for tt in t])
    qb = compare.qmul(drift, qa)
    a = compare.agreement(est(t, qa), est(t, qb), rest, np.array([1.0, 0, 0, 0]))
    assert a["moving"]["yaw"]["max"] > 5.0 and a["moving"]["tilt"]["max"] < 0.1
    # A tilt error instead: a nav-frame rotation about north.
    tilt = np.stack([axis_angle([1, 0, 0], max(0.0, tt - 4.0)) for tt in t])
    a = compare.agreement(est(t, qa), est(t, compare.qmul(tilt, qa)), rest, np.array([1.0, 0, 0, 0]))
    assert a["moving"]["tilt"]["max"] > 5.0
