#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = ["pyserial>=3.5", "numpy>=1.24"]
# ///
"""Host tool for the nucleo-imu-filter firmware: serial monitor, binary log recording and
decoding, and accelerometer / magnetometer calibration.

    uv run tools/imu.py monitor               text console; type commands (help, log on, ...)
    uv run tools/imu.py record [-s SECONDS]   record a binary log to logs/, then decode it
    uv run tools/imu.py decode LOG.bin        LOG.bin -> LOG_imu.csv, LOG_mag.csv, LOG_baro.csv, LOG.json
                                              (and LOG_imu2.csv, LOG_mag2.csv: the second IMU)
    uv run tools/imu.py cal accel             guided six-position accelerometer calibration
    uv run tools/imu.py cal mag               magnetometer ellipsoid fit (rotate the board)
    uv run tools/imu.py cal accel --sensor lsm the same for the LSM6DSOX (and cal mag --sensor lsm: LIS3MDL)
    uv run tools/imu.py cal accel --log F.bin fit from an earlier recording instead
    uv run tools/imu.py cal mount --log F.bin mounting of both IMUs from a level / nose-up / right-down log
    uv run tools/imu.py view [--record]       live 3D attitude in the browser (tools/viewer)

Calibration results go to calibration/icm20948.json, and src/calibration_data.hpp is generated
from it; rebuild and flash the firmware to use them. The frame format is defined in
src/log_protocol.hpp; keep the two in step.
"""

import argparse
import binascii
import datetime as dt
import glob
import json
import os
import select
import signal
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import serial
import serial.tools.list_ports

ROOT = Path(__file__).resolve().parent.parent
CAL_JSON = ROOT / "calibration" / "icm20948.json"
CAL2_JSON = ROOT / "calibration" / "lsm6dsox.json"  # the second IMU: LSM6DSOX and its LIS3MDL
CAL_HEADER = ROOT / "src" / "calibration_data.hpp"


class Sensor:
    """One IMU and its magnetometer: where its samples are in a log and on the link, and its
    calibration file. Calibrations are in that chip's own axes; the mounting rotates them into
    the body frame."""

    def __init__(self, key, imu, mag, cal_json, log_suffix, ft_imu, ft_mag, mag_flag_unusable, header_suffix):
        self.key, self.imu, self.mag, self.cal_json = key, imu, mag, cal_json
        self.sfx = log_suffix  # "" or "2": the read_log keys and CSV names
        self.ft_imu, self.ft_mag = ft_imu, ft_mag
        # The ICM-20948's mag flag is an overflow (sample unusable); the LIS3MDL's an overrun (a
        # sample was overwritten before it was read; this one is fine).
        self.mag_flag_unusable = mag_flag_unusable
        self.header_suffix = header_suffix  # kAccel / kAccel2 ...

    def info(self, log_or_link):
        return log_or_link["info" + self.sfx] if isinstance(log_or_link, dict) else getattr(log_or_link, "info" + self.sfx)

    def accel(self, log):
        return log["accel" + self.sfx], log["gyro" + self.sfx], log["t_imu" + self.sfx]

    def mag_samples(self, log):
        """Usable magnetometer samples and their times."""
        m, t, flag = log["mag" + self.sfx], log["t_mag" + self.sfx], log["mag" + ("_overflow" if not self.sfx else "2_overrun")]
        ok = ~flag if self.mag_flag_unusable else np.ones(len(m), dtype=bool)
        return m[ok], t[ok]

    def load(self):
        return json.loads(self.cal_json.read_text()) if self.cal_json.exists() else {"imu": self.imu}

LOG_DIR = ROOT / "logs"

BAUD = 921600
GRAVITY = 9.80665
PROTOCOL_VERSIONS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10)  # 2 added Attitude frames, 3 a filter id in them,
                                              # 4 uncertainties, 5 Baro frames and baro counters in
                                              # Stats, 6 Altitude frames, 7 the second IMU (Imu2, Mag2,
                                              # Info2, Stats2), 8 rejected counts, 9 which IMU feeds
                                              # the filters (Attitude byte 37), 10 Info frames with no
                                              # IMU while the ICM-20948 is missing
ATT_IMU_OFFSET = 37  # in a full-size Attitude frame; 0 (the ICM-20948) before protocol 9
FILTER_IMU_NAMES = {0: "ICM-20948", 1: "LSM6DSOX + LIS3MDL"}

FT_IMU, FT_MAG, FT_ATT, FT_BARO, FT_ALT, FT_INFO, FT_STATS, FT_TEXT = 0x01, 0x02, 0x03, 0x04, 0x05, 0x10, 0x11, 0x20
FT_IMU2, FT_MAG2, FT_INFO2, FT_STATS2 = 0x06, 0x07, 0x12, 0x13  # second IMU (LSM6DSOX + LIS3MDL)

SENSORS = {
    "icm": Sensor("icm", "ICM-20948", "AK09916", CAL_JSON, "", FT_IMU, FT_MAG, True, ""),
    "lsm": Sensor("lsm", "LSM6DSOX", "LIS3MDL", CAL2_JSON, "2", FT_IMU2, FT_MAG2, False, "2"),
}
INFO2_FMT = struct.Struct("<BBBB7f3f")  # imu id, mag id, bias valid, -, rates, scales, temp, gyro bias
STATS2_FMT = struct.Struct("<8I")       # t_us, imu samples, mag samples, missed, bus errors, glitches, mag overruns,
                                        # rejected (protocol 8)
STATS2_7_FMT = struct.Struct("<7I")     # protocol 7
IMU_FMT = struct.Struct("<I3h3hh")
MAG_FMT = struct.Struct("<I3hB")
BARO_FMT = struct.Struct("<Iff")          # t_us, pressure Pa, temperature C
ALT_FMT = struct.Struct("<I6fBBH")       # t_us, height, vz, accel bias, baro height, sigma h, sigma vz, flags, status, cycles
ATT2_FMT = struct.Struct("<I4f3fBBH")      # protocol 2: Mahony only
ATT3_FMT = struct.Struct("<I4f3fBBHB3x")   # protocol 3: + filter id
ATT_FMT = struct.Struct("<I4f3fBBHB3x3f")  # protocol 4: + tilt, heading and z bias sigma
ATT_FIELDS = 15
FILTER_NAMES = {0: "mahony", 1: "mekf"}    # logproto::FilterId


def unpack_attitude(p):
    """(t_us, qw, qx, qy, qz, bx, by, bz, flags, status, cycles, filter, tilt_sigma, heading_sigma,
    bias_sigma_z) from any frame version; older frames get filter 0 (Mahony) and zero sigmas."""
    if len(p) == ATT_FMT.size:
        return ATT_FMT.unpack(p)
    if len(p) == ATT3_FMT.size:
        return ATT3_FMT.unpack(p) + (0.0, 0.0, 0.0)
    if len(p) == ATT2_FMT.size:
        return ATT2_FMT.unpack(p) + (0, 0.0, 0.0, 0.0)
    return None


def filter_name(i):
    return FILTER_NAMES.get(int(i), f"filter{int(i)}")
INFO_FMT = struct.Struct("<BBBBffffff3f")
STATS_FMT = struct.Struct("<10I")  # protocol 8: + rejected samples
STATS5_FMT = struct.Struct("<9I")  # protocols 5-7: + baro samples, baro errors
STATS4_FMT = struct.Struct("<7I")  # protocols 1-4


def unpack_stats(p):
    """Stats frame as 10 counters; older frames get zeros for the counters they lack. None if not a
    Stats payload."""
    if len(p) == STATS_FMT.size:
        return STATS_FMT.unpack(p)
    if len(p) == STATS5_FMT.size:
        return STATS5_FMT.unpack(p) + (0,)
    if len(p) == STATS4_FMT.size:
        return STATS4_FMT.unpack(p) + (0, 0, 0)
    return None


# ---------------------------------------------------------------------------------------------
# Frame decoding (COBS + CRC-16/CCITT-FALSE)


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), as the firmware computes it; binascii's C
    implementation is the same CRC and keeps multi-hour logs quick to decode."""
    return binascii.crc_hqx(data, 0xFFFF)


def cobs_decode(data: bytes):
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        code = data[i]
        if code == 0 or i + code > n:
            return None
        out += data[i + 1 : i + code]
        i += code
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


class Info:
    def __init__(self, payload: bytes):
        f = INFO_FMT.unpack(payload)
        self.version, self.imu_id, self.gyro_bias_valid = f[0], f[1], bool(f[2])
        self.baro_id = f[3]  # 0 = none, 1 = BMP388 (reserved, always 0, before protocol 5)
        self.rate_hz, self.accel_scale, self.gyro_scale, self.mag_scale, self.temp_scale, self.temp_offset = f[4:10]
        self.gyro_bias = list(f[10:13])

    def as_dict(self):
        return {
            "protocol_version": self.version,
            "imu": {0: "none", 1: "ICM-20948"}.get(self.imu_id, f"id {self.imu_id}"),
            "imu_rate_hz": self.rate_hz,
            "accel_scale_mps2_per_count": self.accel_scale,
            "gyro_scale_rps_per_count": self.gyro_scale,
            "mag_scale_uT_per_count": self.mag_scale,
            "temp_scale_C_per_count": self.temp_scale,
            "temp_offset_C": self.temp_offset,
            "gyro_bias_rps": self.gyro_bias,
            "gyro_bias_valid": self.gyro_bias_valid,
            "baro": {0: None, 1: "BMP388"}.get(self.baro_id, f"id {self.baro_id}"),
        }


class Info2:
    """The second IMU's Info2 frame."""

    def __init__(self, payload: bytes):
        f = INFO2_FMT.unpack(payload)
        self.imu_id, self.mag_id, self.gyro_bias_valid = f[0], f[1], bool(f[2])
        (self.rate_hz, self.mag_rate_hz, self.accel_scale, self.gyro_scale, self.mag_scale, self.temp_scale,
         self.temp_offset) = f[4:11]
        self.gyro_bias = list(f[11:14])

    def as_dict(self):
        return {
            "imu": {2: "LSM6DSOX"}.get(self.imu_id, f"id {self.imu_id}"),
            "mag": {0: None, 1: "LIS3MDL"}.get(self.mag_id, f"id {self.mag_id}"),
            "imu_rate_hz": self.rate_hz,
            "mag_rate_hz": self.mag_rate_hz,
            "accel_scale_mps2_per_count": self.accel_scale,
            "gyro_scale_rps_per_count": self.gyro_scale,
            "mag_scale_uT_per_count": self.mag_scale,
            "temp_scale_C_per_count": self.temp_scale,
            "temp_offset_C": self.temp_offset,
            "gyro_bias_rps": self.gyro_bias,
            "gyro_bias_valid": self.gyro_bias_valid,
            "axes": "chip axes (as marked on the breakout)",
        }


class FrameDecoder:
    """Splits a byte stream on 0x00 and yields (type, payload) for frames that pass the CRC."""

    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.bad = 0
        self.synced = False

    def feed(self, data: bytes):
        self.buf += data
        while True:
            end = self.buf.find(0)
            if end < 0:
                if len(self.buf) > 4096:  # no delimiter in sight: text, not frames
                    del self.buf[:-1]
                return
            chunk = bytes(self.buf[:end])
            del self.buf[: end + 1]
            if not self.synced:  # whatever preceded the first delimiter is text or a partial frame
                self.synced = True
                continue
            if not chunk:
                continue
            raw = cobs_decode(chunk)
            if raw is None or len(raw) < 3 or crc16(raw[:-2]) != (raw[-2] | (raw[-1] << 8)):
                self.bad += 1
                continue
            self.frames += 1
            yield raw[0], raw[1:-2]


# ---------------------------------------------------------------------------------------------
# Serial link


def find_port(explicit=None):
    if explicit:
        return explicit
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x0483:  # STMicroelectronics ST-LINK
            dev = p.device.replace("/dev/tty.", "/dev/cu.")
            return dev
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if ports:
        return ports[0]
    sys.exit("no ST-LINK serial port found; pass --port")


class Link:
    """Owns the serial port. A background thread reads it, writes the raw bytes to a file when
    asked, decodes frames, prints Text frames and hands samples to a callback."""

    def __init__(self, port, raw_file=None, on_frame=None, echo_text=True):
        self.ser = serial.Serial(port, BAUD, timeout=0.05)
        self.raw_file = raw_file
        self.on_frame = on_frame
        self.echo_text = echo_text
        self.decoder = FrameDecoder()
        self.info = None
        self.info2 = None  # the second IMU's Info2 frame, if it sends one
        self.stop = threading.Event()
        self.bytes_in = 0
        self.text = ""  # board text not yet ended by a newline (Text frames carry up to 120 bytes)
        self.want_log = False
        self.thread = threading.Thread(target=self._run, daemon=True)

    # The log runs on a lease: the board stops streaming LEASE_S seconds after the last
    # "log on LEASE_S", and the reader thread renews it every RENEW_S while the log is wanted.
    # The tool never sends "log off": with the ST-LINK firmware on this Nucleo (V2J27), a stream
    # that stops right after the host sends something leaves the ST-LINK unable to pass any more
    # data to the board until it is unplugged. A stream that ends by itself does not.
    LEASE_S = 2
    RENEW_S = 1.0

    def start_log(self, need_info2=False):
        self.ser.reset_input_buffer()
        self.want_log = True
        self.thread.start()
        t0 = time.time()
        while self.info is None or (need_info2 and self.info2 is None):
            if self.info is not None and need_info2 and time.time() - t0 > 3:
                self.close()
                sys.exit("no frames from the second IMU: is the LSM6DSOX connected (see the boot messages)?")
            if time.time() - t0 > 3:
                self.close()
                sys.exit("no log frames from the board: is the firmware flashed, the port right, and the\n"
                         "board able to receive? (if 'help' gets no answer in 'imu.py monitor', unplug the board)")
            time.sleep(0.05)

    def _run(self):
        last_renew = 0.0
        while not self.stop.is_set():
            # All writes happen here, on the one thread that also reads the port.
            if self.want_log and time.time() - last_renew >= self.RENEW_S:
                self.ser.write(f"log on {self.LEASE_S}\n".encode())
                last_renew = time.time()
            data = self.ser.read(8192)
            if not data:
                continue
            self.bytes_in += len(data)
            if self.raw_file:
                self.raw_file.write(data)
            for ftype, payload in self.decoder.feed(data):
                if ftype == FT_INFO and len(payload) == INFO_FMT.size:
                    self.info = Info(payload)
                elif ftype == FT_INFO2 and len(payload) == INFO2_FMT.size:
                    self.info2 = Info2(payload)
                elif ftype == FT_TEXT and self.echo_text:
                    self.text += payload.decode(errors="replace").replace("\r", "")
                    *lines, self.text = self.text.split("\n")
                    for line in lines:
                        if line.strip():
                            sys.stderr.write("\r\033[K[board] " + line + "\n")
                if self.on_frame:
                    self.on_frame(ftype, payload)

    def close(self):
        """Stops renewing the lease, waits for the board to end the stream, then closes the port."""
        self.want_log = False
        try:
            if self.thread.is_alive():
                t0 = time.time()
                last = self.decoder.frames
                quiet_since = time.time()
                while time.time() - t0 < self.LEASE_S + 2.0 and time.time() - quiet_since < 0.5:
                    time.sleep(0.05)
                    if self.decoder.frames != last:
                        last = self.decoder.frames
                        quiet_since = time.time()
        finally:
            self.stop.set()
            if self.thread.is_alive():
                self.thread.join(1)
            self.ser.close()


# ---------------------------------------------------------------------------------------------
# Log files


def read_log(path):
    """Decodes a raw .bin recording into arrays of SI values (uncalibrated, gyro bias not removed)."""
    dec = FrameDecoder()
    # The recording starts with the "log on" reply; frames start after its delimiter.
    # The high-rate frames are collected as raw bytes and unpacked by numpy at the end, so a
    # multi-hour log needs a few hundred bytes of memory per second of recording, not kilobytes.
    imu, mag, baro, imu2, mag2 = bytearray(), bytearray(), bytearray(), bytearray(), bytearray()
    alt, att, stats, infos, texts = [], [], [], [], []
    stats2, infos2 = [], []
    att_imu = set()
    with open(path, "rb") as f:
        data = f.read()
    for ftype, p in dec.feed(data):
        if ftype == FT_IMU and len(p) == IMU_FMT.size:
            imu += p
        elif ftype == FT_MAG and len(p) == MAG_FMT.size:
            mag += p
        elif ftype == FT_BARO and len(p) == BARO_FMT.size:
            baro += p
        elif ftype == FT_ALT and len(p) == ALT_FMT.size:
            alt.append(ALT_FMT.unpack(p))
        elif ftype == FT_ATT and unpack_attitude(p) is not None:
            att.append(unpack_attitude(p))
            if len(p) == ATT_FMT.size:
                att_imu.add(p[ATT_IMU_OFFSET])
        elif ftype == FT_INFO and len(p) == INFO_FMT.size:
            infos.append(Info(p))
        elif ftype == FT_STATS and unpack_stats(p) is not None:
            stats.append(unpack_stats(p))
        elif ftype == FT_IMU2 and len(p) == IMU_FMT.size:
            imu2 += p
        elif ftype == FT_MAG2 and len(p) == MAG_FMT.size:
            mag2 += p
        elif ftype == FT_INFO2 and len(p) == INFO2_FMT.size:
            infos2.append(Info2(p))
        elif ftype == FT_STATS2 and len(p) == STATS2_FMT.size:
            stats2.append(STATS2_FMT.unpack(p))
        elif ftype == FT_STATS2 and len(p) == STATS2_7_FMT.size:
            stats2.append(STATS2_7_FMT.unpack(p) + (0,))
        elif ftype == FT_TEXT:
            texts.append(p.decode(errors="replace"))
    if not infos:
        sys.exit(f"{path}: no Info frame; not a log from this firmware?")
    # Protocol 10: Info frames with no IMU (imu_id 0) while the ICM-20948 is missing; its scales
    # come from the first Info that has it.
    info = next((i for i in infos if i.imu_id != 0), infos[0])
    if info.version not in PROTOCOL_VERSIONS:
        sys.exit(f"{path}: protocol version {info.version}, this tool reads {PROTOCOL_VERSIONS}")
    del data
    imu = unpack_rows(imu, IMU_DTYPE, np.int64)
    mag = unpack_rows(mag, MAG_DTYPE, np.int64)
    baro = unpack_rows(baro, BARO_DTYPE, np.float64)
    out = {
        "info": info,
        "infos": infos,
        "t_imu": unwrap_us(imu[:, 0]),
        "accel": imu[:, 1:4] * info.accel_scale,
        "gyro": imu[:, 4:7] * info.gyro_scale,
        "temp": imu[:, 7] * info.temp_scale + info.temp_offset,
        "t_mag": unwrap_us(mag[:, 0]),
        "mag": mag[:, 1:4] * info.mag_scale,
        "mag_overflow": (mag[:, 4] & 1).astype(bool),
        "t_baro": unwrap_us(baro[:, 0].astype(np.int64)),
        "pressure": baro[:, 1],
        "baro_temp": baro[:, 2],
        "alt": np.array(alt, dtype=np.float64).reshape(-1, 10),
        "stats": np.array(stats, dtype=np.int64).reshape(-1, 10),
        "att": np.array(att, dtype=np.float64).reshape(-1, ATT_FIELDS),
        "att_imu": sorted(att_imu),
        "texts": texts,
        "info2": infos2[0] if infos2 else None,
        "stats2": np.array(stats2, dtype=np.int64).reshape(-1, 8),
        "frames": dec.frames,
        "bad_frames": dec.bad,
    }
    imu2 = unpack_rows(imu2, IMU_DTYPE, np.int64)
    mag2 = unpack_rows(mag2, MAG_DTYPE, np.int64)
    i2 = out["info2"]
    if i2 is None and (len(imu2) or len(mag2)):
        sys.exit(f"{path}: second-IMU samples without an Info2 frame")
    out.update({
        "t_imu2": unwrap_us(imu2[:, 0]),
        "accel2": imu2[:, 1:4] * (i2.accel_scale if i2 else 0.0),
        "gyro2": imu2[:, 4:7] * (i2.gyro_scale if i2 else 0.0),
        "temp2": imu2[:, 7] * (i2.temp_scale if i2 else 0.0) + (i2.temp_offset if i2 else 0.0),
        "t_mag2": unwrap_us(mag2[:, 0]),
        "mag2": mag2[:, 1:4] * (i2.mag_scale if i2 else 0.0),
        "mag2_overrun": (mag2[:, 4] & 1).astype(bool),
    })
    return out


# numpy layouts of the fixed-size frames above (little-endian, packed like the struct formats)
IMU_DTYPE = np.dtype([("t", "<u4")] + [(f"v{i}", "<i2") for i in range(7)])
MAG_DTYPE = np.dtype([("t", "<u4"), ("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("flags", "u1")])
BARO_DTYPE = np.dtype([("t", "<u4"), ("p", "<f4"), ("c", "<f4")])
assert IMU_DTYPE.itemsize == IMU_FMT.size and MAG_DTYPE.itemsize == MAG_FMT.size
assert BARO_DTYPE.itemsize == BARO_FMT.size


def unpack_rows(buf, dtype, out_type):
    """Concatenated payloads of one frame type -> 2-D array, one row per frame."""
    rec = np.frombuffer(bytes(buf), dtype=dtype)
    return np.stack([rec[n].astype(out_type) for n in dtype.names], axis=1).reshape(-1, len(dtype.names))


def unwrap_us(t):
    """32-bit microsecond timestamps -> monotonic int64, handling the 71.6-minute wrap."""
    if len(t) == 0:
        return t
    d = np.diff(t) % (1 << 32)
    return np.concatenate([[t[0]], t[0] + np.cumsum(d)])


def summarize(log):
    info, t, tm, tb = log["info"], log["t_imu"], log["t_mag"], log["t_baro"]
    dur = (t[-1] - t[0]) * 1e-6 if len(t) > 1 else 0.0
    # Length of the recording: the ICM-20948's samples, or without them the longest other stream.
    span = dur or max([(x[-1] - x[0]) * 1e-6 for x in (log["t_imu2"], tb) if len(x) > 1], default=0.0)
    gaps = int(np.sum(np.diff(t) > 1.5 * 1e6 / info.rate_hz)) if len(t) > 1 and info.rate_hz > 0 else 0
    st = log["stats"]
    s = {
        "duration_s": round(span, 3),
        "imu_samples": int(len(t)),
        "imu_rate_hz": round((len(t) - 1) / dur, 2) if dur > 0 else 0,
        "imu_gaps": gaps,
        "mag_samples": int(len(tm)),
        "mag_rate_hz": round((len(tm) - 1) / ((tm[-1] - tm[0]) * 1e-6), 2) if len(tm) > 1 else 0,
        "mag_overflows": int(log["mag_overflow"].sum()),
        "frames": log["frames"],
        "bad_frames": log["bad_frames"],
        "board_missed": int(st[:, 3].sum()) if len(st) else 0,
        "board_bus_errors": int(st[:, 4].sum()) if len(st) else 0,
        "board_rejected": int(st[:, 9].sum()) if len(st) else 0,
        "board_int_glitches": int(st[:, 5].sum()) if len(st) else 0,
        "uart_dropped_bytes": int(st[-1, 6] - st[0, 6]) if len(st) > 1 else 0,
        "baro_samples": int(len(tb)),
        "board_filter_imu": [FILTER_IMU_NAMES.get(i, f"IMU {i}") for i in log.get("att_imu", [])],
        "baro_rate_hz": round((len(tb) - 1) / ((tb[-1] - tb[0]) * 1e-6), 2) if len(tb) > 1 else 0,
        "baro_errors": int(st[:, 8].sum()) if len(st) else 0,
    }
    t2, tm2, st2 = log["t_imu2"], log["t_mag2"], log["stats2"]
    if len(t2) > 1:
        d2 = (t2[-1] - t2[0]) * 1e-6
        s.update({
            "imu2_samples": int(len(t2)),
            "imu2_rate_hz": round((len(t2) - 1) / d2, 2),
            "imu2_gaps": int(np.sum(np.diff(t2) > 1.5 * 1e6 / log["info2"].rate_hz)),
            "mag2_samples": int(len(tm2)),
            "mag2_rate_hz": round((len(tm2) - 1) / ((tm2[-1] - tm2[0]) * 1e-6), 2) if len(tm2) > 1 else 0,
            "imu2_board_missed": int(st2[:, 3].sum()) if len(st2) else 0,
            "imu2_board_bus_errors": int(st2[:, 4].sum()) if len(st2) else 0,
            "imu2_board_rejected": int(st2[:, 7].sum()) if len(st2) else 0,
            "imu2_board_int_glitches": int(st2[:, 5].sum()) if len(st2) else 0,
        })
    return s


def print_summary(s):
    if not s["imu_samples"]:
        print("  no ICM-20948 samples")
    print(
        f"  {s['duration_s']:.1f} s | imu {s['imu_samples']} samples, {s['imu_rate_hz']} Hz, {s['imu_gaps']} gaps | "
        f"mag {s['mag_samples']} samples, {s['mag_rate_hz']} Hz, {s['mag_overflows']} overflows\n"
        f"  frames {s['frames']} ok, {s['bad_frames']} bad | board: missed {s['board_missed']}, "
        f"bus errors {s['board_bus_errors']}, rejected {s['board_rejected']}, INT glitches {s['board_int_glitches']}, "
        f"dropped {s['uart_dropped_bytes']} B"
    )
    if s.get("board_filter_imu"):
        print(f"  board filters on the {', '.join(s['board_filter_imu'])}")
    if s["baro_samples"]:
        print(f"  baro {s['baro_samples']} samples, {s['baro_rate_hz']} Hz, {s['baro_errors']} errors")
    if "imu2_samples" in s:
        print(f"  imu2 {s['imu2_samples']} samples, {s['imu2_rate_hz']} Hz, {s['imu2_gaps']} gaps | "
              f"mag2 {s['mag2_samples']} samples, {s['mag2_rate_hz']} Hz | board: missed {s['imu2_board_missed']}, "
              f"bus errors {s['imu2_board_bus_errors']}, rejected {s['imu2_board_rejected']}, "
              f"INT glitches {s['imu2_board_int_glitches']}")
    if s["imu_gaps"] or s["bad_frames"] or s["uart_dropped_bytes"] or s.get("imu2_gaps"):
        print("  warning: the log has gaps or lost frames")
    if s["mag_rate_hz"] > 110:
        print("  warning: magnetometer above 100 Hz: torn reads?")


def mount_matrix(cal):
    """Chip axes -> body (FRD) axes, from calibration/icm20948.json; identity if not set."""
    return np.array(cal.get("mount", {}).get("chip_to_body", np.eye(3)), dtype=float)


def write_calibrated(log, cal, stem, t0, sensor=None):
    """Writes one sensor's samples with its calibration applied, the board's gyro bias removed and
    the axes rotated into the body frame (FRD): what the filters take as input. Needs both accel
    and mag calibrations. Files: <stem>_imu_cal.csv / _mag_cal.csv, or _imu2_cal.csv / _mag2_cal.csv
    for the second IMU. Returns the file names written."""
    sensor = sensor or SENSORS["icm"]
    if "accel" not in cal or "mag" not in cal or sensor.info(log) is None:
        return []
    acc, gyr, t_imu = sensor.accel(log)
    if not len(acc):
        return []
    R = mount_matrix(cal)
    a = ((acc - np.array(cal["accel"]["bias_mps2"])) * np.array(cal["accel"]["scale"])) @ R.T
    g = (gyr - np.array(sensor.info(log).gyro_bias)) @ R.T
    mag, t_mag = sensor.mag_samples(log)
    m = ((mag - np.array(cal["mag"]["hard_iron_uT"])) @ np.array(cal["mag"]["soft_iron"]).T) @ R.T
    sfx = sensor.sfx
    with open(f"{stem}_imu{sfx}_cal.csv", "w") as f:
        f.write("t_us,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,temp_c\n")
        for t, ai, gi, tc in zip(t_imu, a, g, log["temp" + sfx]):
            f.write(f"{t - t0},{ai[0]:.6g},{ai[1]:.6g},{ai[2]:.6g},{gi[0]:.6g},{gi[1]:.6g},{gi[2]:.6g},{tc:.3f}\n")
    with open(f"{stem}_mag{sfx}_cal.csv", "w") as f:
        f.write("t_us,mx_uT,my_uT,mz_uT\n")
        for t, mi in zip(t_mag, m):
            f.write(f"{t - t0},{mi[0]:.6g},{mi[1]:.6g},{mi[2]:.6g}\n")
    return [f"{stem.name}_imu{sfx}_cal.csv", f"{stem.name}_mag{sfx}_cal.csv"]


def quat_to_euler_deg(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(np.column_stack([roll, pitch, yaw]))


def write_attitude(att, stem, t0):
    """The on-board filters' estimates, one <log>_board_<filter>.csv each, in the same columns as
    fusion-replay's output. Returns the file names."""
    names = []
    for fid in np.unique(att[:, 11]):
        name = f"{stem.name}_board_{filter_name(fid)}.csv"
        write_attitude_one(att[att[:, 11] == fid], stem.parent / name, t0)
        names.append(name)
    return names


def write_attitude_one(att, path, t0):
    t = unwrap_us(att[:, 0].astype(np.int64))
    q = att[:, 1:5]
    e = quat_to_euler_deg(q)
    b = np.degrees(att[:, 5:8])
    sg = np.degrees(att[:, 12:15])
    with open(path, "w") as f:
        f.write("t_us,qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg,bias_x_dps,bias_y_dps,bias_z_dps,flags,update_us,"
                "tilt_sigma_deg,heading_sigma_deg,bias_sigma_z_dps\n")
        for i in range(len(att)):
            f.write(f"{t[i] - t0},{q[i,0]:.7f},{q[i,1]:.7f},{q[i,2]:.7f},{q[i,3]:.7f},{e[i,0]:.4f},{e[i,1]:.4f},"
                    f"{e[i,2]:.4f},{b[i,0]:.5f},{b[i,1]:.5f},{b[i,2]:.5f},{int(att[i,8])},{att[i,10] / 100:.2f},"
                    f"{sg[i,0]:.4f},{sg[i,1]:.4f},{sg[i,2]:.5f}\n")


def write_altitude(alt, stem, t0):
    """The on-board vertical filter's estimates as <log>_board_alt.csv, in fusion-replay --alt's
    columns (plus update time). Heights are from where the board's filter started, which is not
    the start of the log."""
    name = f"{stem.name}_board_alt.csv"
    t = unwrap_us(alt[:, 0].astype(np.int64))
    with open(stem.parent / name, "w") as f:
        f.write("t_us,height_m,vz_mps,accel_bias_mps2,baro_height_m,height_sigma_m,vz_sigma_mps,flags,update_us,"
                "at_rest\n")
        for i in range(len(alt)):
            a = alt[i]
            f.write(f"{t[i] - t0},{a[1]:.4f},{a[2]:.4f},{a[3]:.5f},{a[4]:.4f},{a[5]:.4f},{a[6]:.4f},"
                    f"{int(a[7])},{a[9] / 100:.2f},{(int(a[7]) >> 1) & 1}\n")
    return name


def log_t0(log):
    """Time zero of the CSVs: the first ICM-20948 sample, or without one the first LSM6DSOX or
    barometer sample."""
    for k in ("t_imu", "t_imu2", "t_baro"):
        if len(log[k]):
            return log[k][0]
    return 0


def decode(path, quiet=False, cal_path=None, out_dir=None, cal2_path=None):
    """Decodes a .bin log. cal_path / cal2_path: calibration JSON to apply to each IMU (default
    calibration/icm20948.json and calibration/lsm6dsox.json); out_dir: where to write the CSVs and
    JSON (default: next to the log)."""
    path = Path(path)
    cal_path = Path(cal_path) if cal_path else CAL_JSON
    log = read_log(path)
    stem = (Path(out_dir) / path.stem) if out_dir else path.with_suffix("")
    t0 = log_t0(log)
    with open(f"{stem}_imu.csv", "w") as f:
        f.write("t_us,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,temp_c\n")
        for t, a, g, tc in zip(log["t_imu"], log["accel"], log["gyro"], log["temp"]):
            f.write(f"{t - t0},{a[0]:.6g},{a[1]:.6g},{a[2]:.6g},{g[0]:.6g},{g[1]:.6g},{g[2]:.6g},{tc:.3f}\n")
    with open(f"{stem}_mag.csv", "w") as f:
        f.write("t_us,mx_uT,my_uT,mz_uT,overflow\n")
        for t, m, ovf in zip(log["t_mag"], log["mag"], log["mag_overflow"]):
            f.write(f"{t - t0},{m[0]:.6g},{m[1]:.6g},{m[2]:.6g},{int(ovf)}\n")
    summary = summarize(log)
    meta = {
        "source": path.name,
        "frame": "_imu.csv/_mag.csv, _imu2.csv/_mag2.csv: each chip's axes; _cal.csv: body frame (FRD) via its mount",
        "units": "SI, uncalibrated; gyro bias not removed (see gyro_bias_rps)",
        "t_us": "microseconds since the first ICM-20948 sample (without one, the first LSM6DSOX or barometer sample)",
        **log["info"].as_dict(),
        "summary": summary,
        "board_text": log["texts"],
    }
    outputs = [f"{stem.name}_imu.csv", f"{stem.name}_mag.csv"]
    if len(log["t_baro"]):
        with open(f"{stem}_baro.csv", "w") as f:
            f.write("t_us,pressure_pa,temp_c\n")
            for t, pr, tc in zip(log["t_baro"], log["pressure"], log["baro_temp"]):
                f.write(f"{t - t0},{pr:.3f},{tc:.3f}\n")
        outputs.append(f"{stem.name}_baro.csv")
    if len(log["t_imu2"]):
        with open(f"{stem}_imu2.csv", "w") as f:
            f.write("t_us,ax_mps2,ay_mps2,az_mps2,gx_rps,gy_rps,gz_rps,temp_c\n")
            for t, a, g, tc in zip(log["t_imu2"], log["accel2"], log["gyro2"], log["temp2"]):
                f.write(f"{t - t0},{a[0]:.6g},{a[1]:.6g},{a[2]:.6g},{g[0]:.6g},{g[1]:.6g},{g[2]:.6g},{tc:.3f}\n")
        outputs.append(f"{stem.name}_imu2.csv")
    if len(log["t_mag2"]):
        with open(f"{stem}_mag2.csv", "w") as f:
            f.write("t_us,mx_uT,my_uT,mz_uT,overrun\n")
            for t, m, ovr in zip(log["t_mag2"], log["mag2"], log["mag2_overrun"]):
                f.write(f"{t - t0},{m[0]:.6g},{m[1]:.6g},{m[2]:.6g},{int(ovr)}\n")
        outputs.append(f"{stem.name}_mag2.csv")
    if log["info2"] is not None:
        meta["imu2"] = log["info2"].as_dict()
    if len(log["att"]):
        outputs += write_attitude(log["att"], stem, t0)
    if len(log["alt"]):
        outputs.append(write_altitude(log["alt"], stem, t0))
    if cal_path.exists():
        cal = json.loads(cal_path.read_text())
        meta["calibration_file"] = cal
        outputs += write_calibrated(log, cal, stem, t0)
    cal2_path = Path(cal2_path) if cal2_path else CAL2_JSON
    if cal2_path.exists() and log["info2"] is not None:
        cal2 = json.loads(cal2_path.read_text())
        meta["calibration_file2"] = cal2
        outputs += write_calibrated(log, cal2, stem, t0, SENSORS["lsm"])
    Path(f"{stem}.json").write_text(json.dumps(meta, indent=2) + "\n")
    if not quiet:
        print(f"decoded {path.name} -> {', '.join(outputs)}, {stem.name}.json")
        print_summary(summary)
    return log


# ---------------------------------------------------------------------------------------------
# Live sample collection


class Collector:
    """Collects one sensor's samples from Link frames; thread-safe snapshots for the main thread."""

    def __init__(self, sensor, keep_s=3.0):
        self.sensor = sensor
        self.lock = threading.Lock()
        self.recent = deque(maxlen=int(keep_s * 1200))  # (accel_counts, gyro_counts)
        self.capture = None  # list while capturing IMU samples
        self.mag = None  # list of (t_us, counts) while capturing mag samples
        self.mag_accel = []  # (t_us, accel counts) while capturing mag samples, for the dip check

    def on_frame(self, ftype, p):
        if ftype == self.sensor.ft_imu and len(p) == IMU_FMT.size:
            f = IMU_FMT.unpack(p)
            with self.lock:
                self.recent.append((f[1:4], f[4:7]))
                if self.capture is not None:
                    self.capture.append((f[1:4], f[4:7]))
                if self.mag is not None:
                    self.mag_accel.append((f[0], f[1:4]))
        elif ftype == self.sensor.ft_mag and len(p) == MAG_FMT.size and self.mag is not None:
            f = MAG_FMT.unpack(p)
            if not (self.sensor.mag_flag_unusable and f[4] & 1):
                with self.lock:
                    self.mag.append((f[0], f[1:4]))

    def latest(self, n):
        with self.lock:
            items = list(self.recent)[-n:]
        return items


_stdin_pending = bytearray()
_stdin_eof = False


def stdin_line_ready(timeout):
    """Returns the next typed line (stripped, lower case), or None if none arrives within timeout.
    Reads the file descriptor directly: sys.stdin's own buffer can hold a line that select()
    no longer reports, which made answers arrive one keypress late."""
    global _stdin_eof
    fd = sys.stdin.fileno()
    if b"\n" not in _stdin_pending:
        if _stdin_eof:
            time.sleep(timeout)
            return None
        r, _, _ = select.select([fd], [], [], timeout)
        if r:
            data = os.read(fd, 1024)
            if not data:  # end of input (stdin closed): stop polling it
                _stdin_eof = True
                return None
            _stdin_pending.extend(data)
    if b"\n" in _stdin_pending:
        i = _stdin_pending.index(b"\n")
        line = bytes(_stdin_pending[:i])
        del _stdin_pending[: i + 1]
        return line.decode(errors="replace").strip().lower()
    return None


def discard_typed_input():
    """Drops lines typed while the tool was busy (e.g. during a capture), so they are not
    mistaken for answers to the next prompt."""
    fd = sys.stdin.fileno()
    while not _stdin_eof and select.select([fd], [], [], 0)[0]:
        if not os.read(fd, 1024):
            break
    _stdin_pending.clear()


def new_log_path(kind):
    LOG_DIR.mkdir(exist_ok=True)
    return LOG_DIR / f"{kind}_{dt.datetime.now().strftime('%Y%m%d_%H%M%S')}.bin"


# ---------------------------------------------------------------------------------------------
# Accelerometer calibration


AXES = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]
STILL_ACCEL_STD = 0.06  # m/s^2, per axis
STILL_GYRO_STD = np.radians(0.5)  # rad/s, per axis
POSE_SECONDS = 2.0
MOUNT_ACCEL_STD = 0.3  # m/s^2: hand-held poses for cal mount
MOUNT_GYRO_STD = np.radians(4.0)
MOUNT_POSE_SECONDS = 1.5


def up_axis(a):
    """Which sensor axis points up (+ means the axis reads +g), and its tilt from vertical in degrees."""
    i = int(np.argmax(np.abs(a)))
    n = np.linalg.norm(a)
    tilt = np.degrees(np.arccos(min(1.0, abs(a[i]) / n))) if n > 0 else 90.0
    return ("+" if a[i] > 0 else "-") + "XYZ"[i], tilt


def fit_accel(poses):
    """poses: (N, 3) mean specific force per still pose, m/s^2. Model a = S (raw - b), S diagonal.
    Least squares on | S (raw - b) | = g, solved by Gauss-Newton from the per-axis estimate."""
    P = np.asarray(poses, dtype=float)
    b = np.zeros(3)
    s = np.ones(3)
    for i in range(3):  # start: midpoint and half-range of the poses along each axis
        hi, lo = P[:, i].max(), P[:, i].min()
        if hi > GRAVITY / 2 and lo < -GRAVITY / 2:
            b[i] = (hi + lo) / 2
            s[i] = 2 * GRAVITY / (hi - lo)
    for _ in range(50):
        d = P - b
        u = d * s
        n = np.linalg.norm(u, axis=1)
        r = n - GRAVITY
        J = np.hstack([-(u * s) / n[:, None], (u * d) / n[:, None]])  # d n / d b, d n / d s
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        b += step[:3]
        s += step[3:]
        if np.max(np.abs(step)) < 1e-9:
            break
    res = np.linalg.norm((P - b) * s, axis=1) - GRAVITY
    return b, s, res


def accel_report(poses, b, s, res):
    print("\n  pose  raw |a| m/s2   calibrated |a|   error mg")
    for p, r in zip(poses, res):
        ax, tilt = up_axis(p)
        print(f"  {ax:>3} {tilt:4.0f}deg  {np.linalg.norm(p):8.4f}   {np.linalg.norm((p - b) * s):8.4f}   {r / GRAVITY * 1000:+7.2f}")
    rms = float(np.sqrt(np.mean(res**2)))
    print(f"\n  bias  {b[0]:+.4f} {b[1]:+.4f} {b[2]:+.4f} m/s2")
    print(f"  scale {s[0]:.5f} {s[1]:.5f} {s[2]:.5f}")
    print(f"  residual {rms / GRAVITY * 1000:.2f} mg RMS over {len(poses)} poses")
    if len(poses) <= 6:
        print("  (6 poses fit 6 parameters exactly; tilted extra poses make the residual meaningful)")
    elif rms / GRAVITY > 0.01:
        print("  warning: residual above 10 mg; a pose may not have been still")
    return rms


def still_segments(accel, gyro, rate_hz, accel_std=STILL_ACCEL_STD, gyro_std=STILL_GYRO_STD,
                   seconds=POSE_SECONDS, robust=False):
    """Finds still stretches of at least `seconds` in a recording; returns their mean accel.

    robust: spread from the median absolute deviation and the pose from the median, so a few
    corrupt samples neither break a still stretch nor shift its pose."""
    win = int(rate_hz * 0.5)
    n = len(accel) // win

    def spread(x):
        if robust:
            return (1.4826 * np.median(np.abs(x - np.median(x, axis=0)), axis=0)).max()
        return x.std(axis=0).max()

    still = []
    for k in range(n):
        a, g = accel[k * win : (k + 1) * win], gyro[k * win : (k + 1) * win]
        still.append(spread(a) < accel_std and spread(g) < gyro_std)
    poses, k = [], 0
    need = int(seconds / 0.5)
    while k < n:
        if still[k]:
            j = k
            while j < n and still[j]:
                j += 1
            if j - k >= need:
                seg = accel[k * win : j * win]
                m = np.median(seg, axis=0) if robust else seg.mean(axis=0)
                if not poses or np.degrees(np.arccos(np.clip(np.dot(m, poses[-1]) / np.linalg.norm(m) / np.linalg.norm(poses[-1]), -1, 1))) > 10:
                    poses.append(m)
            k = j
        else:
            k += 1
    return poses


def cal_accel(args):
    sensor = SENSORS[args.sensor]
    if args.log:
        log = read_log(args.log)
        if sensor.info(log) is None or not len(sensor.accel(log)[0]):
            sys.exit(f"{args.log}: no {sensor.imu} samples")
        accel, gyro, _ = sensor.accel(log)
        poses = still_segments(accel, gyro, sensor.info(log).rate_hz)
        print(f"{args.log}: {len(poses)} still poses found")
        source = Path(args.log).name
    else:
        poses, source = accel_live(args, sensor)
    covered = {up_axis(p)[0] for p in poses}
    missing = [a for a in AXES if a not in covered]
    if missing:
        sys.exit(f"not enough poses: no pose with {', '.join(missing)} up")
    b, s, res = fit_accel(poses)
    rms = accel_report(poses, b, s, res)
    save_calibration(
        sensor,
        "accel",
        {
            "bias_mps2": b.tolist(),
            "scale": s.tolist(),
            "residual_rms_mg": rms / GRAVITY * 1000,
            "poses": len(poses),
            "source": source,
            "date": dt.date.today().isoformat(),
        },
    )


def accel_live(args, sensor):
    path = new_log_path("accel" if sensor.key == "icm" else f"accel_{sensor.key}")
    col = Collector(sensor)
    with open(path, "wb") as raw:
        link = Link(find_port(args.port), raw_file=raw, on_frame=col.on_frame, echo_text=False)
        link.start_log(need_info2=sensor.sfx == "2")
        info = sensor.info(link)
        print(
            f"{sensor.imu} accelerometer calibration. Hold the board still in each orientation and press Enter.\n"
            "Needed: each sensor axis pointing straight up once (+X, -X, +Y, -Y, +Z, -Z), then at\n"
            "least 2 extra poses tilted at odd angles to check the fit. Type 'd' + Enter when done,\n"
            "'q' + Enter to abort. The status line shows which axis currently points up.\n"
        )
        poses = []
        try:
            while True:
                covered = {up_axis(p)[0] for p in poses if up_axis(p)[1] < 20}
                missing = [a for a in AXES if a not in covered]
                extra = len(poses) - len(covered)
                recent = col.latest(int(info.rate_hz * 0.2))
                if recent:
                    a = np.mean([r[0] for r in recent], axis=0) * info.accel_scale
                    ax, tilt = up_axis(a)
                    if missing:
                        need = f"still needed: {' '.join(missing)}"
                    elif extra < 2:
                        need = f"tilted poses: {extra} of 2"
                    else:
                        need = f"tilted poses: {extra}; type d + Enter to fit"
                    sys.stdout.write(f"\r\033[K  up: {ax} ({tilt:4.1f} deg off)  | poses {len(poses)} | {need}  > ")
                    sys.stdout.flush()
                cmd = stdin_line_ready(0.2)
                if cmd is None:
                    continue
                if cmd == "q":
                    sys.exit("aborted")
                if cmd == "d":
                    if missing or extra < 2:
                        print("  not done yet: " + (f"missing {' '.join(missing)}" if missing else "need 2 tilted poses"))
                        continue
                    break
                with col.lock:
                    col.capture = []
                time.sleep(POSE_SECONDS)
                with col.lock:
                    cap, col.capture = col.capture, None
                discard_typed_input()
                acc = np.array([c[0] for c in cap]) * info.accel_scale
                gyr = np.array([c[1] for c in cap]) * info.gyro_scale
                if len(acc) < info.rate_hz * POSE_SECONDS * 0.9:
                    print(f"\n  only {len(acc)} samples; try again")
                    continue
                a_std, g_std = acc.std(axis=0).max(), gyr.std(axis=0).max()
                if a_std > STILL_ACCEL_STD or g_std > STILL_GYRO_STD:
                    print(f"\n  moved during capture ({a_std:.3f} m/s2, {np.degrees(g_std):.2f} dps spread); try again")
                    continue
                m = acc.mean(axis=0)
                ax, tilt = up_axis(m)
                if any(np.degrees(np.arccos(np.clip(np.dot(m, p) / np.linalg.norm(m) / np.linalg.norm(p), -1, 1))) < 10 for p in poses):
                    print("\n  same orientation as an earlier pose; turn the board")
                    continue
                kind = "axis" if tilt < 20 else "tilted"
                if tilt >= 5 and tilt < 20:
                    print(f"\n  note: {ax} is {tilt:.1f} deg off vertical; within 5 deg is better for an axis pose")
                poses.append(m)
                print(f"\n  pose {len(poses)}: {ax} up, {tilt:.1f} deg off ({kind}), |a| = {np.linalg.norm(m):.4f} m/s2")
        finally:
            link.close()
    print(f"recorded {path.relative_to(ROOT)}")
    return poses, path.name


# ---------------------------------------------------------------------------------------------
# Mounting: chip axes -> body axes (FRD), measured from three still poses


def axis_name(v):
    """'+X', '-Y', ... for a unit vector along a chip axis."""
    i = int(np.argmax(np.abs(v)))
    return ("+" if v[i] > 0 else "-") + "XYZ"[i]


def mount_from_poses(level, nose_up, right_down):
    """Chip-to-body rotation from mean specific force (chip axes) with the board level, nose
    raised, and right side lowered. At rest the specific force points up; raising the nose tips
    up toward +forward, lowering the right side tips it toward -right. Returns the fitted
    rotation, the nearest axis-aligned one, the angle between them (deg), and how far the
    measured forward and right axes are from perpendicular (deg)."""
    u = np.asarray(level, float) / np.linalg.norm(level)

    def horizontal(v):
        v = np.asarray(v, float) / np.linalg.norm(v)
        h = v - (v @ u) * u
        n = np.linalg.norm(h)
        if n < np.sin(np.radians(15)):
            raise ValueError("a tilted pose is less than 15 deg from level: tilt the board further")
        return h / n

    f = horizontal(nose_up)
    r = -horizontal(right_down)
    skew = abs(90.0 - np.degrees(np.arccos(np.clip(f @ r, -1, 1))))
    if skew > 30:
        raise ValueError(f"the two tilts are {90 - skew:.0f} deg apart, not ~90: nose up, then right side down")
    y = r - (r @ f) * f
    y /= np.linalg.norm(y)
    R = np.array([f, y, np.cross(f, y)])  # rows: forward, right, down in chip axes
    S = np.zeros((3, 3))
    for i in range(3):
        j = int(np.argmax(np.abs(R[i])))
        S[i, j] = np.sign(R[i, j])
    if sorted(np.argmax(np.abs(S), axis=1)) != [0, 1, 2] or round(np.linalg.det(S)) != 1:
        raise ValueError("the mounting is not close to axis-aligned")
    angle = float(np.degrees(np.arccos(np.clip((np.trace(R @ S.T) - 1) / 2, -1, 1))))
    return R, S, angle, skew


def describe_mount(S):
    return (f"forward (body x) is chip {axis_name(S[0])}, right (body y) is chip {axis_name(S[1])}, "
            f"down (body z) is chip {axis_name(S[2])}")


def mount_poses(accel, gyro, rate_hz):
    """The level, nose-up and right-down poses of a mounting recording, in that order.

    The tilts are held by hand, so "still" is looser than for accel calibration: the pose only
    needs gravity's direction to within a degree or so, and the result is snapped to the axes."""
    poses = still_segments(accel, gyro, rate_hz, accel_std=MOUNT_ACCEL_STD, gyro_std=MOUNT_GYRO_STD,
                           seconds=MOUNT_POSE_SECONDS, robust=True)
    if not poses:
        raise ValueError("no still stretch of 1.5 s or more")
    level = poses[0]

    def tilt(p):
        return np.degrees(np.arccos(np.clip(p @ level / np.linalg.norm(p) / np.linalg.norm(level), -1, 1)))

    tilted = [p for p in poses[1:] if tilt(p) > 15]
    if len(tilted) < 2:
        raise ValueError(f"found {len(tilted)} tilted pose(s); need nose up, then right side down")
    nose = tilted[0]
    hn = nose - (nose @ level) * level / (level @ level)
    for p in tilted[1:]:
        hp = p - (p @ level) * level / (level @ level)
        if abs(hp @ hn) / np.linalg.norm(hp) / np.linalg.norm(hn) < np.cos(np.radians(45)):
            return level, nose, p
    raise ValueError("no second tilt about the other axis; nose up, then right side down")


def cal_mount(args):
    log = read_log(args.log)
    sensors = [("ICM-20948", CAL_JSON, log["accel"], log["gyro"], log["info"].rate_hz)]
    if log["info2"] is not None and len(log["accel2"]):
        sensors.append(("LSM6DSOX", CAL2_JSON, log["accel2"], log["gyro2"], log["info2"].rate_hz))
    results = {}
    for name, path, accel, gyro, rate in sensors:
        try:
            level, nose, right = mount_poses(accel, gyro, rate)
            R, S, angle, skew = mount_from_poses(level, nose, right)
        except ValueError as e:
            sys.exit(f"{name}: {e}")
        results[name] = (R, S)
        print(f"{name}: {describe_mount(S)}")
        print(f"  fitted mounting is {angle:.1f} deg from that (board and chip tilt); tilts {skew:.1f} deg from square")
        data = json.loads(path.read_text()) if path.exists() else {"imu": name}
        data["mount"] = {
            "chip_to_body": S.astype(int).tolist(),
            "note": f"{describe_mount(S)}. Measured with cal mount ({Path(args.log).name}, {dt.date.today().isoformat()}).",
            "fitted": R.round(4).tolist(),
        }
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps(data, indent=2) + "\n")
        print(f"  saved {path.relative_to(ROOT)}")
    if len(results) == 2:
        (Ra, Sa), (Rb, Sb) = results.values()
        # Each fitted mounting's tilt away from its axis-aligned one, in the body frame; the angle
        # between the two tilts is how far the chips sit from square with each other.
        Qa, Qb = Ra @ Sa.T, Rb @ Sb.T
        rel = np.degrees(np.arccos(np.clip((np.trace(Qa @ Qb.T) - 1) / 2, -1, 1)))
        print(f"once their axes are mapped, the two chips sit {rel:.1f} deg from parallel")
    write_all_headers()
    print(f"wrote {CAL_HEADER.relative_to(ROOT)}; rebuild and flash to use the mountings")


# ---------------------------------------------------------------------------------------------
# Magnetometer calibration


def fit_ellipsoid(m):
    """General ellipsoid fit. Returns hard iron h, soft iron A (symmetric) and field radius R so
    that |A (m - h)| ~= R for every sample."""
    # Samples from a flat turn lie near a plane: the fit is then undetermined and can return
    # anything, depending on the numpy build. Require spread in every direction.
    w_cov = np.linalg.eigvalsh(np.cov(m.T))
    if w_cov[0] < 1e-2 * w_cov[-1]:
        raise ValueError("samples lie close to a plane: rotate the board through more orientations")
    x, y, z = m[:, 0], m[:, 1], m[:, 2]
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z])
    v, *_ = np.linalg.lstsq(D, np.ones(len(m)), rcond=None)
    Q = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
    u = v[6:9]
    h = -np.linalg.solve(Q, u)
    k = 1.0 + h @ Q @ h
    M = Q / k  # (m - h)^T M (m - h) = 1
    w, V = np.linalg.eigh(M)
    if np.any(w <= 0):
        raise ValueError("fit is not an ellipsoid: rotate the board through more orientations")
    radii = 1 / np.sqrt(w)
    R = float(np.prod(radii) ** (1 / 3))  # geometric mean radius keeps the field magnitude
    A = R * (V @ np.diag(np.sqrt(w)) @ V.T)
    return h, A, R, radii


def coverage(m):
    """How many of 26 directions (cube faces, edges, corners) the samples reach around the centre."""
    if len(m) < 10:
        return 0
    c = (m.max(axis=0) + m.min(axis=0)) / 2
    r = (m.max(axis=0) - m.min(axis=0)) / 2
    r[r == 0] = 1
    q = np.round(np.clip((m - c) / r, -1, 1) * 1.0).astype(int)
    dirs = {tuple(d) for d in q if any(d)}
    return len(dirs)


def mag_report(m, h, A, R, radii):
    n_raw = np.linalg.norm(m - h, axis=1)
    n_cal = np.linalg.norm((m - h) @ A.T, axis=1)
    print(f"\n  samples {len(m)} | directions covered {coverage(m)}/26")
    print(f"  hard iron {h[0]:+.2f} {h[1]:+.2f} {h[2]:+.2f} uT")
    print("  soft iron " + "\n            ".join(" ".join(f"{a:+.4f}" for a in row) for row in A))
    print(f"  ellipsoid semi-axes {radii[0]:.1f} {radii[1]:.1f} {radii[2]:.1f} uT")
    print(f"  field {R:.1f} uT (Earth: about 25-65 uT)")
    spread_raw = 100 * n_raw.std() / n_raw.mean()
    spread_cal = 100 * n_cal.std() / n_cal.mean()
    print(f"  |m| spread: {spread_raw:.1f}% after hard-iron only, {spread_cal:.2f}% after full fit")
    if not 20 < R < 70:
        print("  warning: field strength outside 20-70 uT; magnetic material near the sensor?")
    if spread_cal > 3:
        print("  warning: spread above 3%; rotate through more orientations, away from metal")
    return spread_cal


def cal_mag(args):
    sensor = SENSORS[args.sensor]
    if args.log:
        log = read_log(args.log)
        if sensor.info(log) is None:
            sys.exit(f"{args.log}: no {sensor.imu} samples")
        m, tm = sensor.mag_samples(log)
        accel, _, ta = sensor.accel(log)
        source = Path(args.log).name
    else:
        m, tm, accel, ta, source = mag_live(args, sensor)
    if len(m) < 300:
        sys.exit(f"only {len(m)} magnetometer samples; need 300+")
    try:
        h, A, R, radii = fit_ellipsoid(m)
    except (ValueError, np.linalg.LinAlgError) as e:
        sys.exit(f"magnetometer fit failed: {e}")
    spread = mag_report(m, h, A, R, radii)
    dip = dip_check((m - h) @ A.T, tm, accel, ta, sensor)
    save_calibration(
        sensor,
        "mag",
        {
            "hard_iron_uT": h.tolist(),
            "soft_iron": A.tolist(),
            "field_uT": R,
            "norm_spread_pct": spread,
            "samples": int(len(m)),
            "coverage_of_26": coverage(m),
            **({"dip_deg": dip[0], "dip_spread_deg": dip[1]} if dip else {}),
            "source": source,
            "date": dt.date.today().isoformat(),
        },
    )


def dip_check(m_cal, tm, accel, ta, sensor, quiet=False):
    """The field's dip below horizontal for each calibrated magnetometer sample, against gravity
    from the accelerometer sample nearest in time. The dip is the same in every orientation only
    if the magnetometer's axes match the accelerometer's, so its spread checks that (and how still
    the board was). Uses samples where |a| is within 0.5 m/s^2 of g. Returns (median, spread) in
    degrees, or None with too few samples."""
    if len(m_cal) == 0 or len(accel) == 0:
        return None
    ta_u, tm_u = unwrap_us(np.asarray(ta, dtype=np.int64)), unwrap_us(np.asarray(tm, dtype=np.int64))
    idx = np.clip(np.searchsorted(ta_u, tm_u), 0, len(ta_u) - 1)
    a = np.asarray(accel, dtype=float)[idx]
    an = np.linalg.norm(a, axis=1)
    keep = np.abs(an - GRAVITY) < 0.5
    if keep.sum() < 100:
        return None
    m = np.asarray(m_cal, dtype=float)[keep]
    down = -a[keep] / an[keep, None]  # the accelerometer reads +g upward
    dip = np.degrees(np.arcsin(np.clip(np.sum(m * down, axis=1) / np.linalg.norm(m, axis=1), -1, 1)))
    med, spread = float(np.median(dip)), float(np.std(dip))
    if not quiet:
        print(f"  dip {med:.1f} deg, spread {spread:.1f} deg over {int(keep.sum())} samples")
        if spread > 8:
            print(f"  warning: the dip changes with orientation: the {sensor.mag}'s axes may not match the "
                  f"{sensor.imu}'s, or the board moved fast")
    return med, spread


def mag_live(args, sensor):
    path = new_log_path("mag" if sensor.key == "icm" else f"mag_{sensor.key}")
    col = Collector(sensor)
    col.mag = []
    with open(path, "wb") as raw:
        link = Link(find_port(args.port), raw_file=raw, on_frame=col.on_frame, echo_text=False)
        link.start_log(need_info2=sensor.sfx == "2")
        info = sensor.info(link)
        print(
            f"{sensor.mag} magnetometer calibration: for up to {args.seconds:.0f} s, slowly turn the board through every\n"
            "orientation (roll it over on all sides, spin it flat, tumble it), away from metal and magnets.\n"
            "Press Enter to stop early once coverage is 24/26 or better.\n"
        )
        t0 = time.time()
        try:
            while time.time() - t0 < args.seconds:
                with col.lock:
                    m = np.array([c for _, c in col.mag], dtype=float).reshape(-1, 3) * info.mag_scale
                sys.stdout.write(f"\r\033[K  {time.time() - t0:4.0f} s | {len(m)} samples | directions {coverage(m)}/26  ")
                sys.stdout.flush()
                if stdin_line_ready(0.3) is not None:
                    break
        finally:
            link.close()
    print(f"\nrecorded {path.relative_to(ROOT)}")
    with col.lock:
        tm = np.array([t for t, _ in col.mag], dtype=np.int64)
        m = np.array([c for _, c in col.mag], dtype=float).reshape(-1, 3) * info.mag_scale
        ta = np.array([t for t, _ in col.mag_accel], dtype=np.int64)
        accel = np.array([c for _, c in col.mag_accel], dtype=float).reshape(-1, 3) * info.accel_scale
    return m, tm, accel, ta, path.name


# ---------------------------------------------------------------------------------------------
# Calibration file and generated header


def save_calibration(sensor, kind, values):
    data = sensor.load()
    data[kind] = values
    sensor.cal_json.parent.mkdir(exist_ok=True)
    sensor.cal_json.write_text(json.dumps(data, indent=2) + "\n")
    write_all_headers()
    print(f"\nsaved {sensor.cal_json.relative_to(ROOT)} and {CAL_HEADER.relative_to(ROOT)}; rebuild and flash to use it")


def fmt(x):
    """A C++ float literal: 52 -> 52.0f, 1e-05 -> 1e-05f."""
    s = f"{float(x):.7g}"
    if not any(c in s for c in ".e"):
        s += ".0"
    return s + "f"


def header_block(data, suffix, imu, mag):
    """The calibration constants for one sensor: kAccel{suffix}, kMag{suffix}, kChipToBody{suffix}."""
    lines = []
    a = data.get("accel")
    if a:
        lines += [
            f"// {imu} accelerometer: {a['poses']} poses, residual {a['residual_rms_mg']:.2f} mg RMS ({a['source']}, {a['date']})",
            f"inline constexpr AccelCalibration kAccel{suffix}{{",
            f"    Vec3{{{', '.join(fmt(v) for v in a['bias_mps2'])}}},",
            f"    Vec3{{{', '.join(fmt(v) for v in a['scale'])}}},",
            "};",
        ]
    else:
        lines += [f"// {imu} accelerometer: not calibrated", f"inline constexpr AccelCalibration kAccel{suffix}{{}};"]
    lines.append("")
    m = data.get("mag")
    if m:
        rows = ",\n          ".join(f"Vec3{{{', '.join(fmt(v) for v in row)}}}" for row in m["soft_iron"])
        lines += [
            f"// {mag} magnetometer: {m['samples']} samples, |m| spread {m['norm_spread_pct']:.2f}% ({m['source']}, {m['date']})",
            f"inline constexpr MagCalibration kMag{suffix}{{",
            f"    Vec3{{{', '.join(fmt(v) for v in m['hard_iron_uT'])}}},",
            f"    Mat3{{{rows}}},",
            f"    {fmt(m['field_uT'])},",
            "};",
        ]
    else:
        lines += [f"// {mag} magnetometer: not calibrated", f"inline constexpr MagCalibration kMag{suffix}{{}};"]
    R = mount_matrix(data)
    rows = ",\n          ".join(f"Vec3{{{', '.join(fmt(v) for v in row)}}}" for row in R)
    note = data.get("mount", {}).get("note", "not set: chip axes are the body axes")
    lines += ["", f"// {imu} mounting: chip axes -> body axes (FRD). {note}",
              f"inline constexpr Mat3 kChipToBody{suffix}{{{rows}}};"]
    return lines


def write_header(data, data2=None):
    """src/calibration_data.hpp from the ICM-20948's calibration (data) and the second IMU's
    (data2: the LSM6DSOX and its LIS3MDL, suffix 2)."""
    lines = [
        "// Generated by tools/imu.py from calibration/icm20948.json and calibration/lsm6dsox.json.",
        "// Do not edit by hand.",
        "#pragma once",
        "",
        '#include "calibration.hpp"',
        "",
        "namespace cal {",
        "",
    ]
    lines += header_block(data, "", "ICM-20948", "AK09916")
    lines += ["", "// Second IMU: LSM6DSOX accelerometer and gyro, LIS3MDL magnetometer, in the LSM6DSOX's axes.", ""]
    lines += header_block(data2 or {}, "2", "LSM6DSOX", "LIS3MDL")
    lines += ["", "}  // namespace cal", ""]
    CAL_HEADER.write_text("\n".join(lines))


def write_all_headers():
    write_header(SENSORS["icm"].load(), SENSORS["lsm"].load())


# ---------------------------------------------------------------------------------------------
# Commands


def ignore_interrupts():
    """Called once shutdown has begun: a second Ctrl-C (or SIGTERM) would cut short the careful
    close that keeps the ST-LINK able to receive."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    sys.stderr.write("\r\033[Kclosing (waiting for the board to end the stream)...\n")


def cmd_monitor(args):
    port = find_port(args.port)
    ser = serial.Serial(port, BAUD, timeout=0.05)
    print(f"{port} at {BAUD} baud. Type a command and Enter (help lists them); Ctrl-C quits.\n"
          "Use 'log on SECONDS' rather than 'log off' to end a log (see README: ST-LINK firmware).")
    try:
        while True:
            data = ser.read(4096)
            if data:
                sys.stdout.write(data.replace(b"\r", b"").decode(errors="replace"))
                sys.stdout.flush()
            line = stdin_line_ready(0)
            if line is not None:
                ser.write(line.encode() + b"\n")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


def cmd_record(args):
    path = Path(args.out) if args.out else new_log_path("log")
    with open(path, "wb") as raw:
        link = Link(find_port(args.port), raw_file=raw)
        link.start_log()
        print(f"recording to {path} ({'until Ctrl-C' if not args.seconds else f'{args.seconds:.0f} s'})")
        t0 = time.time()
        try:
            while not args.seconds or time.time() - t0 < args.seconds:
                time.sleep(0.5)
                sys.stdout.write(
                    f"\r\033[K  {time.time() - t0:6.1f} s | {link.bytes_in / 1024:8.1f} KiB | "
                    f"{link.decoder.frames} frames, {link.decoder.bad} bad"
                )
                sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            ignore_interrupts()
            link.close()
    print()
    if args.no_decode:
        print(f"saved {path}; decode it later with: uv run tools/imu.py decode {path}")
    else:
        decode(path)


class LiveFeed:
    """Board data for the live view, shared between the serial thread and the web server: the
    latest estimate of every filter the board runs, and live versions of the scores that
    tools/bench.py computes on the reference logs (docs/filter-results.md), so filters can be
    compared on the board as well as on recordings."""

    REST_GYRO_DPS = 3.0   # same rest test as tools/bench.py
    REST_ACCEL = 0.2
    REST_WINDOW_S = 0.3
    NOISE_S = 5.0         # noise over the last 5 s of rest
    DRIFT_MIN_S = 10.0    # yaw drift once at rest this long...
    DRIFT_MAX_S = 120.0   # ...over at most the last 2 minutes

    def __init__(self, cal):
        self.lock = threading.Lock()
        self.info = None
        self.R = mount_matrix(cal)
        acc = cal.get("accel", {})
        self.a_bias = np.array(acc.get("bias_mps2", [0.0, 0.0, 0.0]))
        self.a_scale = np.array(acc.get("scale", [1.0, 1.0, 1.0]))
        self.accel = deque(maxlen=int(self.REST_WINDOW_S * 600))  # (t_s, accel in body axes)
        self.last_moving = None  # time of the last sample that failed the rest test
        self.filters = {}  # name -> {"latest": dict, "hist": deque of (t_s, roll, pitch, yaw), "times": deque}
        self.altitude = None  # latest Altitude frame as a dict
        self.alt_hist = deque(maxlen=120 * 60)  # (t_s, height, vz) for the last minute
        self.dropped = 0
        self.t_last = 0.0

    def on_frame(self, ftype, p):
        if ftype == FT_INFO and len(p) == INFO_FMT.size:
            self.info = Info(p)
        elif ftype == FT_IMU and len(p) == IMU_FMT.size and self.info is not None:
            v = IMU_FMT.unpack(p)
            t = v[0] * 1e-6
            a = ((np.array(v[1:4]) * self.info.accel_scale - self.a_bias) * self.a_scale) @ self.R.T
            g = np.array(v[4:7]) * self.info.gyro_scale - np.array(self.info.gyro_bias)
            moving = (np.degrees(np.linalg.norm(g)) >= self.REST_GYRO_DPS
                      or abs(np.linalg.norm(a) - 9.80665) >= self.REST_ACCEL)
            with self.lock:
                if self.last_moving is None or t < self.t_last:  # start, or the us counter wrapped
                    self.accel.clear()
                    self.last_moving = t
                self.accel.append((t, a))
                self.t_last = t
                if moving:
                    self.last_moving = t
        elif ftype == FT_ATT:
            v = unpack_attitude(p)
            if v is None:
                return
            name = filter_name(v[11])
            q = np.array(v[1:5])
            e = quat_to_euler_deg(q[None, :])[0]
            now = time.time()
            with self.lock:
                fl = self.filters.setdefault(name, {"hist": deque(maxlen=int(self.DRIFT_MAX_S * 120)),
                                                    "times": deque(maxlen=200)})
                fl["times"].append(now)
                fl["hist"].append((v[0] * 1e-6, *e))
                fl["latest"] = {
                    "t_us": v[0], "q": q.tolist(), "bias": [float(np.degrees(b)) for b in v[5:8]],
                    "initialized": bool(v[8] & 1), "heading": bool(v[8] & 2), "status": v[9],
                    "update_us": v[10] / 100,
                    # 1-sigma from filters with a covariance (None from the others)
                    "sigma": ({"tilt": float(np.degrees(v[12])), "heading": float(np.degrees(v[13])),
                               "bias_z": float(np.degrees(v[14]))} if v[12] > 0 else None),
                }
        elif ftype == FT_ALT and len(p) == ALT_FMT.size:
            v = ALT_FMT.unpack(p)
            with self.lock:
                self.alt_hist.append((v[0] * 1e-6, v[1], v[2]))
                self.altitude = {"height": v[1], "vz": v[2], "accel_bias": v[3], "baro_height": v[4],
                                 "sigma_height": v[5], "sigma_vz": v[6], "initialized": bool(v[7] & 1),
                                 "at_rest": bool(v[7] & 2),
                                 "update_us": v[9] / 100}
        elif ftype == FT_STATS and unpack_stats(p) is not None:
            self.dropped = unpack_stats(p)[6]

    def _metrics(self, fl, rest_s, a_mean):
        out = {"tilt_deg": None, "noise_deg": None, "drift_deg_per_min": None}
        if not fl["hist"] or rest_s < 0.5:
            return out
        q = np.array(fl["latest"]["q"])
        w, x, y, z = q
        down = np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])
        meas = -a_mean / np.linalg.norm(a_mean)
        out["tilt_deg"] = float(np.degrees(np.arccos(np.clip(down @ meas, -1, 1))))
        h = np.array(fl["hist"])
        t_now = h[-1, 0]
        if rest_s >= self.NOISE_S:
            seg = h[h[:, 0] > t_now - self.NOISE_S]
            yaw = np.degrees(np.unwrap(np.radians(seg[:, 3])))
            out["noise_deg"] = [float(seg[:, 1].std()), float(seg[:, 2].std()), float(yaw.std())]
        if rest_s >= self.DRIFT_MIN_S:
            seg = h[h[:, 0] > t_now - min(rest_s, self.DRIFT_MAX_S)]
            yaw = np.degrees(np.unwrap(np.radians(seg[:, 3])))
            out["drift_deg_per_min"] = float(np.polyfit(seg[:, 0] - seg[0, 0], yaw, 1)[0] * 60.0)
        return out

    def snapshot(self, link):
        with self.lock:
            if not self.filters:
                return None
            # At rest once no sample has moved for REST_WINDOW_S; rest_s counts from then.
            rest_s = 0.0
            if self.last_moving is not None:
                rest_s = max(0.0, self.t_last - self.last_moving - self.REST_WINDOW_S)
            win = [x[1] for x in self.accel if x[0] > self.t_last - self.REST_WINDOW_S]
            a_mean = np.mean(win, axis=0) if win else np.array([0.0, 0.0, -9.80665])
            filters = {}
            for name, fl in self.filters.items():
                ts = fl["times"]
                rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
                filters[name] = dict(fl["latest"], rate=rate, metrics=self._metrics(fl, rest_s, a_mean))
            altitude = None
            if self.altitude is not None:
                h = list(self.alt_hist)
                t_end = h[-1][0]
                # The last 30 s at ~10 Hz for the page's strip chart.
                trace = [(round(x[0] - t_end, 2), round(x[1], 3)) for x in h[::11] if x[0] > t_end - 30.0]
                altitude = dict(self.altitude, trace=trace)
            return {"filters": filters, "altitude": altitude, "rest_s": rest_s, "bad": link.decoder.bad,
                    "dropped": self.dropped}


def cmd_view(args):
    import http.server
    import webbrowser

    page_path = ROOT / "tools" / "viewer" / "index.html"  # read per request, so edits show on reload
    feed = LiveFeed(json.loads(CAL_JSON.read_text()) if CAL_JSON.exists() else {})
    raw = open(Path(args.record) if args.record else new_log_path("view"), "wb") if args.record is not None else None
    link = Link(find_port(args.port), raw_file=raw, on_frame=feed.on_frame)
    link.start_log()
    stopping = threading.Event()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                page = page_path.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while not stopping.is_set():
                        snap = feed.snapshot(link)
                        if snap is not None:
                            self.wfile.write(f"data: {json.dumps(snap)}\n\n".encode())
                            self.wfile.flush()
                        time.sleep(1 / 60)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

    server = http.server.ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    server.daemon_threads = True
    url = f"http://127.0.0.1:{args.http_port}/"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"live attitude at {url}" + (f", recording to {raw.name}" if raw else "") + "; Ctrl-C quits")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        ignore_interrupts()
        stopping.set()
        server.shutdown()
        link.close()
        if raw:
            raw.close()
    print()
    if raw:
        decode(raw.name)


def main():
    # Treat SIGTERM like Ctrl-C, so the port is closed the same careful way.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: the ST-LINK virtual COM port)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("monitor", help="text console")
    r = sub.add_parser("record", help="record a binary log and decode it")
    r.add_argument("-s", "--seconds", type=float, default=0, help="stop after this long (default: Ctrl-C)")
    r.add_argument("-o", "--out", help="output .bin path (default: logs/log_<time>.bin)")
    r.add_argument("--no-decode", action="store_true",
                   help="only save the .bin (for multi-hour logs, whose CSVs run to gigabytes)")
    d = sub.add_parser("decode", help="decode a .bin log to CSV")
    d.add_argument("log", nargs="+")
    c = sub.add_parser("cal", help="calibrate the accelerometer or magnetometer, or measure the mounting")
    c.add_argument("what", choices=["accel", "mag", "mount"])
    c.add_argument("--sensor", choices=list(SENSORS), default="icm",
                   help="accel/mag: icm = ICM-20948 and its AK09916 (default), lsm = LSM6DSOX and LIS3MDL")
    c.add_argument("--log", help="fit from this recording instead of recording now")
    c.add_argument("-s", "--seconds", type=float, default=90, help="mag: longest recording (default 90)")
    h = sub.add_parser("header", help="regenerate src/calibration_data.hpp from the JSON")
    v = sub.add_parser("view", help="live 3D attitude in the browser")
    v.add_argument("--http-port", type=int, default=8765, help="local web server port (default 8765)")
    v.add_argument("--no-browser", action="store_true", help="don't open a browser tab")
    v.add_argument("--record", nargs="?", const="", default=None, metavar="FILE",
                   help="also record the log (default name: logs/view_<time>.bin)")
    args = ap.parse_args()

    if args.cmd == "monitor":
        cmd_monitor(args)
    elif args.cmd == "record":
        cmd_record(args)
    elif args.cmd == "decode":
        for p in args.log:
            decode(p)
    elif args.cmd == "cal":
        if args.what == "mount" and not args.log:
            sys.exit("cal mount fits a recording: record one first (see README), then pass --log")
        {"accel": cal_accel, "mag": cal_mag, "mount": cal_mount}[args.what](args)
    elif args.cmd == "view":
        cmd_view(args)
    elif args.cmd == "header":
        write_all_headers()
        print(f"wrote {CAL_HEADER.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
