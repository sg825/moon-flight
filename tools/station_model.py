"""Telemetry state, decoded on the Tk thread from validated complete frames."""

import math
import struct
import time
from collections import deque

from station_link import AnoStream, ano_verify_checksum, decode_rate_pid


class Telemetry:
    def reset_data(self):
        self.euler_angles = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self.quaternion = [1, 0, 0, 0]
        self.imu_raw = {"acc": [0.0] * 3, "gyro": [0.0] * 3}
        self.shock_status = 0
        self.rc_channels = [0] * 14
        self.sensor_data = {"mag": (0, 0, 0), "alt_bar": 0, "temp": 0, "bar_sta": 1, "mag_sta": 1}
        self.gps_data = dict.fromkeys(
            (
                "fix_sta",
                "s_num",
                "lng",
                "lat",
                "alt_gps",
                "n_spe",
                "e_spe",
                "d_spe",
                "pdop",
                "sacc",
                "vacc",
            ),
            0,
        )
        self.stamps = {}
        self.history = deque(maxlen=3100)
        self._pid_lines = {}
        self._last_pid = None
        self.diagnostics = {}
        self.diagnostic_at = 0

    @staticmethod
    def ano_verify_checksum(frame):
        return ano_verify_checksum(frame)

    def parse_ano_frame(self, frame):
        if not ano_verify_checksum(frame) or frame[3] != AnoStream.LENGTHS.get(frame[2]):
            return False
        code = frame[2]
        if code == 3:
            p, r, y = struct.unpack_from("<3h", frame, 4)
            self.euler_angles.update(roll=r / 100, pitch=p / 100, yaw=y / 100)
        elif code == 1:
            values = struct.unpack_from("<6hB", frame, 4)
            # The onboard ICM42688 streams counts with ±16g and ±2000 dps ranges.
            self.imu_raw["acc"] = [v / 2048 for v in values[:3]]
            self.imu_raw["gyro"] = [v * 2000 / 32768 for v in values[3:6]]
            self.shock_status = values[6]
        elif code == 4:
            q = struct.unpack_from("<4h", frame, 4)
            norm = math.hypot(*q)
            if norm < 10:
                return False
            self.quaternion = [v / norm for v in q]
            a, b, c, d = self.quaternion
            self.euler_angles.update(
                roll=math.degrees(math.atan2(2 * (a * c + b * d), 1 - 2 * (c * c + b * b))),
                pitch=-math.degrees(math.asin(max(-1, min(1, 2 * (a * b - d * c))))),
                yaw=math.degrees(math.atan2(2 * (a * d + b * c), 1 - 2 * (c * c + d * d))),
            )
        elif code == 2:
            x, y, z, alt, temp, bar, mag = struct.unpack_from("<3hihBB", frame, 4)
            self.sensor_data.update(mag=(x, y, z), alt_bar=alt, temp=temp / 10, bar_sta=bar, mag_sta=mag)
        elif code == 0x40:
            self.rc_channels[:10] = struct.unpack_from("<10h", frame, 4)
        elif code == 0x41:
            self.rc_channels[10:] = struct.unpack_from("<4h", frame, 4)
        elif code == 0x30:
            fix, num, lon, lat, alt, n, e, d, pdop, sacc, vacc = struct.unpack_from(
                "<BB3i3h3B", frame, 4
            )
            if abs(lon) > 1800000000 or abs(lat) > 900000000:
                fix = 0
            self.gps_data.update(
                fix_sta=fix,
                s_num=num,
                lng=lon,
                lat=lat,
                alt_gps=alt,
                n_spe=n,
                e_spe=e,
                d_spe=d,
                pdop=pdop,
                sacc=sacc * 100,
                vacc=vacc * 100,
            )
        elif code in (0xF1, 0xF4):
            self._update_pid_display(*decode_rate_pid(frame))
        return True

    def parse_pid_response(self, line):
        try:
            key, _, text = line.partition(":")
            key = key.strip()
            if key == "Rate Limit":
                value = float(text.split()[0])
                if not 1 <= value <= 2000 or not value.is_integer():
                    return False
            elif key in ("Roll", "Pitch", "Yaw"):
                fields = dict(pair.strip().split("=", 1) for pair in text.split(","))
                value = tuple(float(fields[k]) for k in ("Kp", "Ki", "Kd"))
                if any(not 0 <= v <= 3.2767 for v in value):
                    return False
            else:
                return False
        except (IndexError, ValueError, KeyError):
            return False
        now = time.monotonic()
        if now - getattr(self, "_pid_stamp", 0) > 1 or key in self._pid_lines:
            self._pid_lines.clear()
        self._pid_stamp = now
        self._pid_lines[key] = value
        if len(self._pid_lines) == 4:
            gains = [self._pid_lines[a][k] for k in range(3) for a in ("Roll", "Pitch", "Yaw")]
            self._update_pid_display(*gains, self._pid_lines["Rate Limit"])
            self._pid_lines.clear()
        return True

    def fresh(self, code, now):
        return now - self.stamps.get(code, -math.inf) < (0.75 if code == 48 else 0.5)

    def sample(self, now):
        if self.history and now - self.history[-1][0] < 0.015:
            return
        a = self.euler_angles
        angles = (a["roll"], a["pitch"], a["yaw"]) if self.fresh(3, now) else (None,) * 3
        imu = self.fresh(1, now)
        gyro = self.imu_raw["gyro"] if imu else (None,) * 3
        acc = self.imu_raw["acc"] if imu else (None,) * 3
        pressure = self.sensor_data
        alt = pressure["alt_bar"] if self.fresh(2, now) and not pressure["bar_sta"] else None
        self.history.append((now, *angles, *gyro, *acc, alt / 100 if alt is not None else None))
        if (
            self.recorder
            and now >= self.record_start
            and not self.recorder.stop.is_set()
            and angles[0] is not None
        ):
            gps = self.gps_data
            fix = gps["fix_sta"] if self.fresh(48, now) else 0
            latlon = (gps["lat"] / 1e7, gps["lng"] / 1e7) if fix in (2, 3, 4) else (None, None)
            primary = self.rc_channels[:10] if self.fresh(64, now) else [None] * 10
            extra = self.rc_channels[10:] if self.fresh(65, now) else [None] * 4
            row = (
                round(now - self.record_start, 4),
                *angles,
                *acc,
                *gyro,
                self.shock_status if imu else None,
                *primary,
                *extra,
                alt,
                fix,
                *latlon,
                "demo" if self.simulate_mode else "serial",
            )
            self.recorder.put(row)

    def simulate(self, now):
        t = now - self.connected_at
        wave = math.sin
        self.euler_angles.update(
            roll=17 * wave(0.85 * t + 0.6), pitch=9 * wave(0.63 * t - 0.4), yaw=32 * wave(0.39 * t + 0.1)
        )
        self.imu_raw.update(
            acc=[0.16 * wave(t), -0.1 * wave(0.83 * t), 0.98 + 0.04 * wave(1.1 * t)],
            gyro=[14 * wave(t + 0.7), 6 * wave(0.72 * t), 12 * wave(t * 0.4 + 0.3)],
        )
        self.sensor_data.update(alt_bar=round(1640 + 135 * wave(0.5 * t)), temp=26.4, bar_sta=0)
        self.rc_channels[:4] = [
            round(x * 900)
            for x in (
                0.48 * wave(0.8 * t),
                0.26 * wave(0.6 * t),
                -0.22 + 0.12 * wave(t),
                0.28 * wave(0.5 * t),
            )
        ]
        self.rc_channels[4:] = [-1000, 0, 0, -1000, 0, 0, 0, 0, 0, 0]
        self.gps_data.update(
            fix_sta=3,
            s_num=14,
            lng=1214737010,
            lat=312304060,
            alt_gps=23140,
            n_spe=79,
            e_spe=45,
            d_spe=-11,
        )
        self.stamps.update(dict.fromkeys((1, 2, 3, 48, 64, 65), now))
