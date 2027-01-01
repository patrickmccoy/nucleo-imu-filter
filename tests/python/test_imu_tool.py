"""tools/imu.py: frame decoding (against the firmware encoder's golden file), log decoding,
the calibration fits and the generated calibration header."""
import json
import struct

import numpy as np
import pytest

from conftest import ROOT


# --- framing -------------------------------------------------------------------------------

def cobs_encode(raw: bytes) -> bytes:
    out, block = bytearray(), bytearray()
    for b in raw:
        if b == 0:
            out += bytes([len(block) + 1]) + block
            block.clear()
        else:
            block.append(b)
            if len(block) == 254:
                out += bytes([255]) + block
                block.clear()
    out += bytes([len(block) + 1]) + block
    return bytes(out)


def frame(imu, ftype, payload):
    raw = bytes([ftype]) + payload
    return cobs_encode(raw + struct.pack("<H", imu.crc16(raw))) + b"\x00"


def test_crc16_check_value(imu):
    assert imu.crc16(b"123456789") == 0x29B1
    assert imu.crc16(b"") == 0xFFFF


@pytest.mark.parametrize("raw", [b"", b"\x00", b"\x00\x00", b"\x11\x00\x22", bytes(range(1, 256)) * 2,
                                 bytes(300), b"\xff" * 254])
def test_cobs_round_trip(imu, raw):
    enc = cobs_encode(raw)
    assert 0 not in enc
    assert imu.cobs_decode(enc) == raw


def test_cobs_rejects_truncated(imu):
    assert imu.cobs_decode(b"\x05\x01\x02") is None


def test_decoder_skips_until_first_delimiter_then_resyncs(imu):
    dec = imu.FrameDecoder()
    good = frame(imu, imu.FT_TEXT, b"hi")
    data = b"partial-junk" + b"\x00" + good + b"\x12\x34\x00" + good
    got = list(dec.feed(data))
    assert got == [(imu.FT_TEXT, b"hi"), (imu.FT_TEXT, b"hi")]
    assert dec.bad == 1


def test_decoder_handles_byte_by_byte_input(imu):
    dec = imu.FrameDecoder()
    data = b"\x00" + frame(imu, imu.FT_TEXT, b"one") + frame(imu, imu.FT_TEXT, b"\x00two\x00")
    got = []
    for b in data:
        got += list(dec.feed(bytes([b])))
    assert [p for _, p in got] == [b"one", b"\x00two\x00"]


# --- the firmware's own frames (tests/data/golden_log.bin, written by tests/host) ----------

def test_golden_log_decodes(imu, golden):
    log = imu.read_log(golden)
    info = log["info"]
    assert info.version == 10 and info.version in imu.PROTOCOL_VERSIONS
    assert info.imu_id == 1 and info.baro_id == 1 and info.gyro_bias_valid
    assert info.rate_hz == pytest.approx(562.5)
    assert info.accel_scale == pytest.approx(9.80665 / 8192)
    assert info.gyro_bias == pytest.approx([0.001, -0.002, 0.003])

    assert len(log["t_imu"]) == 4
    assert np.allclose(log["accel"][:, 2], -9.80665, atol=1e-5)
    assert list(log["t_imu"] - log["t_imu"][0]) == [0, 1778, 3556, 5334]
    assert log["temp"][0] == pytest.approx(21 + 334 / 333.87, abs=1e-3)

    assert log["mag"][0] == pytest.approx([15.0, -30.0, 45.0])
    assert not log["mag_overflow"][0]
    assert log["pressure"][0] == pytest.approx(83500.25)
    assert log["baro_temp"][0] == pytest.approx(22.5)

    att = log["att"][0]
    assert att[1:5] == pytest.approx([1, 0, 0, 0])
    assert imu.filter_name(att[11]) == "mekf"
    assert att[12:15] == pytest.approx([0.0015, 0.0025, 0.0001])

    alt = log["alt"][0]
    assert alt[1:7] == pytest.approx([0.25, -0.01, 0.06, 0.3, 0.02, 0.003])
    assert int(alt[7]) == 3  # initialized | at rest

    assert log["stats"][0][1] == 562 and log["stats"][0][9] == 7  # rejected
    assert log["texts"] == ["hello from the board"]
    assert log["frames"] == 16  # Info, 4 IMU, Mag, Baro, Attitude, Altitude, Stats, Info2, 2 Imu2, Mag2, Stats2, Text

    # The second IMU, converted with Info2's scales, in its chip axes.
    i2 = log["info2"]
    assert i2.as_dict()["imu"] == "LSM6DSOX" and i2.as_dict()["mag"] == "LIS3MDL"
    assert i2.rate_hz == pytest.approx(416) and i2.gyro_bias == pytest.approx([0, 0.004, 0])
    assert len(log["t_imu2"]) == 2
    assert log["accel2"][0, 2] == pytest.approx(8197 * 0.122e-3 * 9.80665, rel=1e-6)
    assert log["temp2"][0] == pytest.approx(23.0)
    assert log["gyro2"][1, 1] == pytest.approx(-17.5e-3 * np.pi / 180, rel=1e-6)
    assert log["mag2"][0] == pytest.approx([684 * 100 / 6842, -100.0, 0.0], rel=1e-5)
    assert log["mag2_overrun"][0]
    assert list(log["stats2"][0][1:]) == [405, 79, 1, 2, 0, 3, 4]
    assert log["bad_frames"] == 1


def test_decode_writes_csvs(imu, golden, tmp_path):
    # Hard iron (5, 0, 0) and the identity soft iron; this board's mounting rotation.
    cal = {"accel": {"bias_mps2": [0, 0, 0], "scale": [1, 1, 1]},
           "mag": {"hard_iron_uT": [5, 0, 0], "soft_iron": np.eye(3).tolist()},
           "mount": {"chip_to_body": [[0, -1, 0], [1, 0, 0], [0, 0, 1]], "note": "test"}}
    cal_path = tmp_path / "cal.json"
    cal_path.write_text(json.dumps(cal))
    imu.decode(golden, quiet=True, cal_path=cal_path, out_dir=tmp_path)
    names = {p.name for p in tmp_path.iterdir()}
    for suffix in ["_imu.csv", "_mag.csv", "_baro.csv", "_imu2.csv", "_mag2.csv", "_board_mekf.csv", "_board_alt.csv",
                   "_imu_cal.csv", "_mag_cal.csv", ".json"]:
        assert f"golden_log{suffix}" in names
    imu_csv = np.genfromtxt(tmp_path / "golden_log_imu.csv", delimiter=",", names=True)
    assert len(imu_csv) == 4
    meta = json.loads((tmp_path / "golden_log.json").read_text())
    assert meta["protocol_version"] == 10
    assert meta["imu2"]["imu"] == "LSM6DSOX"
    summary = meta["summary"]
    assert summary["imu2_samples"] == 2 and summary["imu2_board_bus_errors"] == 2
    assert summary["board_rejected"] == 7 and summary["imu2_board_rejected"] == 4
    assert summary["board_filter_imu"] == ["LSM6DSOX + LIS3MDL"]
    assert meta["baro"] == "BMP388"
    # Calibrated IMU: the board's gyro bias removed, then rotated (gyro chip (x, -1, 2) counts).
    imu_cal = np.genfromtxt(tmp_path / "golden_log_imu_cal.csv", delimiter=",", names=True)
    assert imu_cal["az_mps2"] == pytest.approx(-9.80665, abs=1e-4)
    # Calibrated and in the body frame: chip (15, -30, 45) - (5, 0, 0) -> body (30, 10, 45).
    mag_cal = np.genfromtxt(tmp_path / "golden_log_mag_cal.csv", delimiter=",", names=True)
    row = np.atleast_1d(mag_cal)[0]
    assert [row[n] for n in mag_cal.dtype.names[1:4]] == pytest.approx([30, 10, 45])


def test_older_payload_versions(imu):
    att3 = imu.ATT3_FMT.pack(*([1] + [0.0] * 7 + [1, 0, 100, 1]))
    assert len(imu.unpack_attitude(att3)) == imu.ATT_FIELDS
    att2 = imu.ATT2_FMT.pack(*([1] + [0.0] * 7 + [1, 0, 100]))
    assert imu.unpack_attitude(att2)[11] == 0
    assert imu.unpack_attitude(b"\x00" * 5) is None
    assert imu.unpack_stats(imu.STATS4_FMT.pack(*range(7)))[-3:] == (0, 0, 0)
    assert imu.unpack_stats(imu.STATS5_FMT.pack(*range(9))) == tuple(range(9)) + (0,)
    assert imu.unpack_stats(b"") is None


def test_unwrap_us_handles_the_32_bit_wrap(imu):
    t = np.array([2**32 - 2000, 2**32 - 222, 1556, 3334], dtype=np.int64)
    u = imu.unwrap_us(t)
    assert list(np.diff(u)) == [1778, 1778, 1778]


# --- calibration fits ---------------------------------------------------------------------

def test_fit_accel_recovers_bias_and_scale(imu):
    rng = np.random.default_rng(1)
    b_true = np.array([0.09, -0.19, 0.06])
    s_true = np.array([0.998, 1.003, 0.975])
    dirs = [np.array(d, float) for d in
            [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 1, 0), (0, 1, -1), (1, -1, 1)]]
    poses = [imu.GRAVITY * d / np.linalg.norm(d) / s_true + b_true + rng.normal(0, 0.001, 3) for d in dirs]
    b, s, res = imu.fit_accel(poses)
    assert b == pytest.approx(b_true, abs=2e-3)
    assert s == pytest.approx(s_true, abs=2e-4)
    assert np.sqrt(np.mean(res**2)) < 0.003


def test_up_axis(imu):
    assert imu.up_axis(np.array([0.0, 0.0, -9.8]))[0] == "-Z"
    axis, tilt = imu.up_axis(np.array([9.8 * np.cos(0.1), 9.8 * np.sin(0.1), 0.0]))
    assert axis == "+X" and tilt == pytest.approx(np.degrees(0.1), abs=1e-6)


def test_fit_ellipsoid_recovers_hard_and_soft_iron(imu):
    rng = np.random.default_rng(2)
    field = 48.0
    u = rng.normal(size=(3000, 3))
    u /= np.linalg.norm(u, axis=1)[:, None]
    A_true = np.array([[1.10, 0.02, -0.12], [0.02, 0.98, -0.01], [-0.12, -0.01, 0.94]])
    h_true = np.array([-32.8, -22.7, 35.5])
    m = (np.linalg.solve(A_true, (field * u).T)).T + h_true + rng.normal(0, 0.2, (3000, 3))
    h, A, R, radii = imu.fit_ellipsoid(m)
    assert h == pytest.approx(h_true, abs=0.1)
    n = np.linalg.norm((A @ (m - h).T).T, axis=1)
    assert np.std(n) / np.mean(n) < 0.01
    assert imu.coverage(m) == 26


def test_fit_ellipsoid_rejects_a_plane(imu):
    rng = np.random.default_rng(3)
    a = rng.uniform(0, 2 * np.pi, 500)
    m = np.column_stack([40 * np.cos(a), 40 * np.sin(a), rng.normal(0, 0.1, 500)])
    with pytest.raises(ValueError, match="plane"):
        imu.fit_ellipsoid(m)


def test_coverage_of_a_flat_turn(imu):
    a = np.linspace(0, 2 * np.pi, 400)
    m = np.column_stack([40 * np.cos(a), 40 * np.sin(a), np.zeros_like(a)])
    assert imu.coverage(m) == 8
    assert imu.coverage(m[:5]) == 0


# --- generated header ---------------------------------------------------------------------

def test_fmt_float_literals(imu):
    assert imu.fmt(52) == "52.0f"
    assert imu.fmt(1e-05) == "1e-05f"
    assert imu.fmt(-0.0884842) == "-0.0884842f"


def test_committed_header_matches_the_calibration_json(imu, tmp_path, monkeypatch):
    """src/calibration_data.hpp must be what tools/imu.py generates from calibration/icm20948.json
    and calibration/lsm6dsox.json."""
    out = tmp_path / "calibration_data.hpp"
    monkeypatch.setattr(imu, "CAL_HEADER", out)
    imu.write_header(json.loads((ROOT / "calibration" / "icm20948.json").read_text()),
                     json.loads((ROOT / "calibration" / "lsm6dsox.json").read_text()))
    assert out.read_text() == (ROOT / "src" / "calibration_data.hpp").read_text()


def test_header_without_calibration(imu, tmp_path, monkeypatch):
    out = tmp_path / "calibration_data.hpp"
    monkeypatch.setattr(imu, "CAL_HEADER", out)
    imu.write_header({})
    text = out.read_text()
    assert "inline constexpr AccelCalibration kAccel{};" in text
    assert "inline constexpr MagCalibration kMag{};" in text
    assert "inline constexpr AccelCalibration kAccel2{};" in text  # the second IMU
    assert "inline constexpr MagCalibration kMag2{};" in text
    assert "kChipToBody2" in text
    assert "Vec3{1.0f, 0.0f, 0.0f}" in text  # identity mounting


# --- mounting -----------------------------------------------------------------------------

def rot(axis, deg):
    a = np.radians(deg)
    c, s_ = np.cos(a), np.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]]),
            "y": np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]),
            "z": np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])}[axis]


def poses_for(chip_to_body, tilt=np.eye(3)):
    """Specific force in chip axes for level, nose up 40 deg, right side down 35 deg."""
    up_n = np.array([0.0, 0.0, -9.80665])  # NED: specific force at rest points up
    out = []
    for q in [np.eye(3), rot("y", 40), rot("x", 35)]:  # body -> NED: pitch up, roll right
        f_body = (q @ tilt).T @ up_n
        out.append(chip_to_body.T @ f_body)
    return out


@pytest.mark.parametrize("S", [
    np.eye(3),
    np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]]),  # this breakout now: forward -Y, right -X, down -Z
    np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]]),   # LSM6DSOX: forward +X, Z up
    np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),    # phase 1-2 ICM-20948
])
def test_mount_from_poses_recovers_the_mounting(imu, S):
    R, S_fit, angle, skew = imu.mount_from_poses(*poses_for(S))
    assert np.array_equal(S_fit, S)
    assert angle < 1e-6 and skew < 1e-6


def test_mount_from_poses_with_a_small_tilt(imu):
    S = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]])
    tilt = rot("x", 2.0) @ rot("y", -1.5)  # the board sits slightly off level
    R, S_fit, angle, skew = imu.mount_from_poses(*poses_for(S, tilt))
    assert np.array_equal(S_fit, S)
    assert angle < 3.0
    assert imu.describe_mount(S_fit) == ("forward (body x) is chip +X, right (body y) is chip -Y, "
                                         "down (body z) is chip -Z")


def test_mount_from_poses_rejects_bad_poses(imu):
    level, nose, right = poses_for(np.eye(3))
    with pytest.raises(ValueError, match="15 deg"):
        imu.mount_from_poses(level, level * 1.001, right)
    with pytest.raises(ValueError, match="apart"):
        imu.mount_from_poses(level, nose, nose)


def test_mount_poses_finds_the_sequence_in_a_recording(imu):
    S = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]])
    level, nose, right = poses_for(S)
    rate = 400
    rng = np.random.default_rng(4)
    seq = [level, nose, level, right, level]
    parts_a, parts_g = [], []
    for p in seq:  # 3 s still, then 1 s of moving to the next pose
        parts_a += [np.tile(p, (rate * 3, 1)) + rng.normal(0, 0.01, (rate * 3, 3)), p + rng.normal(0, 2.0, (rate, 3))]
        parts_g += [rng.normal(0, 0.002, (rate * 3, 3)), rng.normal(0, 0.5, (rate, 3))]
    accel, gyro = np.vstack(parts_a), np.vstack(parts_g)
    lv, nu, rd = imu.mount_poses(accel, gyro, rate)
    assert nu == pytest.approx(nose, abs=0.01) and rd == pytest.approx(right, abs=0.01)
    with pytest.raises(ValueError):
        imu.mount_poses(accel[: rate * 10], gyro[: rate * 10], rate)  # no right-down pose


def test_mount_poses_accepts_hand_held_poses_with_corrupt_samples(imu):
    # Held by hand: the gyro wobbles by ~2 deg/s and the accel by ~0.1 m/s^2, too much for the
    # accel calibration's still test; and a few samples are corrupt (a byte read as zero), as from
    # a marginal I2C contact. The poses must still come out right.
    S = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]])
    level, nose, right = poses_for(S)
    rate = 500
    rng = np.random.default_rng(7)
    parts_a, parts_g = [], []
    for p in [level, nose, level, right, level]:
        parts_a += [np.tile(p, (rate * 3, 1)) + rng.normal(0, 0.1, (rate * 3, 3)), p + rng.normal(0, 2.0, (rate, 3))]
        parts_g += [rng.normal(0, np.radians(2.0), (rate * 3, 3)), rng.normal(0, 0.5, (rate, 3))]
    accel, gyro = np.vstack(parts_a), np.vstack(parts_g)
    bad = rng.choice(len(accel), 60, replace=False)
    accel[bad, 1] = 0.0
    assert imu.still_segments(accel, gyro, rate) == []  # the accel calibration's test: nothing still
    lv, nu, rd = imu.mount_poses(accel, gyro, rate)
    assert nu == pytest.approx(nose, abs=0.05) and rd == pytest.approx(right, abs=0.05)
    _, snapped, _, _ = imu.mount_from_poses(lv, nu, rd)
    assert np.array_equal(snapped, S)


# --- second IMU calibration (--sensor lsm) --------------------------------------------------

def test_sensor_table_reads_each_imu_from_a_log(imu, golden):
    log = imu.read_log(golden)
    icm, lsm = imu.SENSORS["icm"], imu.SENSORS["lsm"]
    assert icm.info(log) is log["info"] and lsm.info(log) is log["info2"]
    assert icm.accel(log)[0] is log["accel"] and lsm.accel(log)[0] is log["accel2"]
    # The AK09916's flag is an overflow (sample dropped); the LIS3MDL's an overrun (sample kept).
    m, _ = lsm.mag_samples(log)
    assert len(m) == len(log["mag2"]) and log["mag2_overrun"].any()
    m, _ = icm.mag_samples(log)
    assert len(m) == int((~log["mag_overflow"]).sum())


def test_decode_writes_the_second_imus_calibrated_csvs(imu, golden, tmp_path):
    ident = {"accel": {"bias_mps2": [0, 0, 0], "scale": [1, 1, 1]},
             "mag": {"hard_iron_uT": [0, 0, 0], "soft_iron": np.eye(3).tolist()}}
    cal2 = dict(ident, mount={"chip_to_body": [[1, 0, 0], [0, -1, 0], [0, 0, -1]], "note": "test"})
    (tmp_path / "c1.json").write_text(json.dumps(ident))
    (tmp_path / "c2.json").write_text(json.dumps(cal2))
    imu.decode(golden, quiet=True, cal_path=tmp_path / "c1.json", cal2_path=tmp_path / "c2.json", out_dir=tmp_path)
    acc = np.atleast_1d(np.genfromtxt(tmp_path / "golden_log_imu2_cal.csv", delimiter=",", names=True))
    log = imu.read_log(golden)
    assert acc["az_mps2"][0] == pytest.approx(-log["accel2"][0, 2], rel=1e-5)  # chip +Z up -> body down
    mag = np.atleast_1d(np.genfromtxt(tmp_path / "golden_log_mag2_cal.csv", delimiter=",", names=True))
    assert mag["my_uT"][0] == pytest.approx(-log["mag2"][0, 1], rel=1e-5)
    meta = json.loads((tmp_path / "golden_log.json").read_text())
    assert meta["calibration_file2"]["mount"]["note"] == "test"


def dip_data(rng, mag_axes=np.eye(3), n=2000):
    """A field with a 64 deg dip seen in many orientations, by an accelerometer and a
    magnetometer whose axes are mag_axes relative to the accelerometer's."""
    dip = np.radians(64)
    field = 48 * np.array([np.cos(dip), 0, np.sin(dip)])  # world NED: north and down
    up = np.array([0, 0, -9.80665])  # specific force at rest, world frame
    q = rng.normal(size=(n, 4))
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    accel, mag = [], []
    for w, x, y, z in q:
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        accel.append(R.T @ up)
        mag.append(mag_axes @ (R.T @ field))
    t = np.arange(n, dtype=np.int64) * 10000
    return np.array(mag), t, np.array(accel), t


def test_dip_check_confirms_matching_axes_and_flags_mismatched_ones(imu):
    rng = np.random.default_rng(3)
    med, spread = imu.dip_check(*dip_data(rng), imu.SENSORS["lsm"], quiet=True)
    assert med == pytest.approx(64, abs=0.1) and spread < 0.1
    turned = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])  # magnetometer turned 90 deg about z
    _, spread = imu.dip_check(*dip_data(rng, turned), imu.SENSORS["lsm"], quiet=True)
    assert spread > 8
    assert imu.dip_check(np.zeros((0, 3)), [], np.zeros((0, 3)), [], imu.SENSORS["lsm"]) is None


def test_log_without_the_icm20948_decodes(imu, tmp_path):
    # Protocol 10: with no ICM-20948 the sensor task sends Info frames with imu_id 0 (and Stats
    # frames) once a second; the barometer still logs. Times start at the first sample there is.
    info = imu.INFO_FMT.pack(10, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    stats = imu.STATS_FMT.pack(2_000_000, 0, 0, 0, 0, 0, 0, 2, 0, 0)
    data = frame(imu, imu.FT_INFO, info)
    for k in range(3):
        data += frame(imu, imu.FT_BARO, imu.BARO_FMT.pack(1_000_000 + 20_000 * k, 82000.0 + k, 22.5))
    data += frame(imu, imu.FT_STATS, stats) + frame(imu, imu.FT_INFO, info)
    path = tmp_path / "no_icm.bin"
    path.write_bytes(data)
    log = imu.decode(path, quiet=True, cal_path=tmp_path / "none.json", cal2_path=tmp_path / "none.json")
    assert log["info"].imu_id == 0 and len(log["t_imu"]) == 0
    assert log["pressure"].tolist() == [82000.0, 82001.0, 82002.0]
    baro = np.loadtxt(tmp_path / "no_icm_baro.csv", delimiter=",", skiprows=1)
    assert baro[:, 0].tolist() == [0, 20_000, 40_000]
    summary = imu.summarize(log)
    assert summary["imu_samples"] == 0 and summary["imu_gaps"] == 0 and summary["baro_samples"] == 3
    assert summary["duration_s"] == pytest.approx(0.04)


def test_info_with_the_imu_wins_over_info_without(imu, tmp_path):
    # The ICM-20948 came back during the log: its scales come from the Info frame that has it.
    none = imu.INFO_FMT.pack(10, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    icm = imu.INFO_FMT.pack(10, 1, 1, 1, 562.5, 9.80665 / 8192, 1e-3, 0.15, 1 / 333.87, 21.0, 0, 0, 0)
    path = tmp_path / "back.bin"
    path.write_bytes(frame(imu, imu.FT_INFO, none) + frame(imu, imu.FT_INFO, icm))
    assert imu.read_log(path)["info"].imu_id == 1
