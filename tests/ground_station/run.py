"""Standalone tests. No Tk, serial device or third-party Python modules required."""
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import drone_ground_station as station


def packet(code, payload):
    body = b"\xaa\xff" + bytes([code, len(payload)]) + payload
    # Independent form of the additive checksum.
    return body + bytes([sum(body) % 256, sum((i + 1) * v for i, v in enumerate(body[::-1])) % 256])


ATTITUDE = packet(3, b"\n\x00\xaa\xff\x0d\x0a\x00")
PID = packet(0xf4, struct.pack("<10h", 17, 17, 25, 0, 0, 0, 0, 0, 0, 360))


class StreamTests(unittest.TestCase):
    def test_newline_and_header_in_payload(self):
        for data in (ATTITUDE, PID, ATTITUDE + PID + ATTITUDE):
            expected = [data] if len(data) <= len(PID) else [ATTITUDE, PID, ATTITUDE]
            for i in range(1, len(data)):
                stream = station.AnoStream()
                self.assertEqual(stream.feed(data[:i], 0) + stream.feed(data[i:], .01), expected)

    def test_newline_in_checksum(self):
        for index in (-1, -2):
            for byte in range(256):
                frame = packet(3, bytes([byte]) + bytes(6))
                if frame[index] == 10:
                    self.assertEqual(station.AnoStream().feed(frame), [frame])
                    break
            else:
                self.fail("missing newline checksum fixture")

    def test_text_and_binary_bytewise(self):
        data = "连接\r\n".encode() + b"Roll" + ATTITUDE + b": OK\n" + PID + b"done\n"
        stream = station.AnoStream()
        self.assertEqual([item for v in data for item in stream.feed(bytes([v]), 0)],
                         ["连接", ATTITUDE, "Roll: OK", PID, "done"])

    def test_checksum_and_lengths(self):
        for i in (-2, -1):
            bad = bytearray(PID)
            bad[i] ^= 1
            self.assertFalse(station.ano_verify_checksum(bad))
            self.assertEqual(station.AnoStream().feed(bad + PID), [PID])
        for length in range(256):
            if length != 20:
                wrong = b'\xaa\xff\xf4' + bytes([length])
                self.assertEqual(station.AnoStream().feed(wrong + PID), [PID])
        for invalid in (PID[:-1], PID + b"x", b"", b"\xaa\xff"):
            self.assertFalse(station.ano_verify_checksum(invalid))
            with self.assertRaises(ValueError):
                station.decode_rate_pid(invalid)

    def test_prefix_recovery_and_timeout(self):
        for cut in range(1, len(PID)):
            stream = station.AnoStream()
            self.assertEqual(stream.feed(PID[:cut] + PID, 0), [PID])
        stream = station.AnoStream()
        self.assertEqual(stream.feed(PID[:5] + ATTITUDE, 0), [])
        self.assertEqual(stream.feed(b"", .3), [ATTITUDE])
        self.assertEqual(stream.feed(PID[:12], 1), [])
        self.assertEqual(stream.feed(PID, 2), [PID])
        self.assertEqual(stream.feed(b"z" * 100000 + ATTITUDE), [ATTITUDE])
        self.assertLessEqual(len(stream.text), 2048)


class ParameterTests(unittest.TestCase):
    def test_old_and_new_precision(self):
        self.assertEqual(station.decode_rate_pid(PID), station.RATE_DEFAULTS)
        values = (11, 22, 33, 4, 5, 6, 7, 8, -9, 360)
        for code, scale in [(0xf1, 100), (0xf4, 10000)]:
            pkt = packet(code, struct.pack("<10h", *values))
            self.assertEqual(station.decode_rate_pid(pkt),
                             tuple(v / scale for v in values[:9]) + (360,))

    def test_send_and_validation(self):
        fields = list(map(str, station.RATE_DEFAULTS))
        self.assertEqual(station.rate_commands(fields), [
            "fc_set_rate_kp 0.0017 0.0017 0.0025\r\n",
            "fc_set_rate_ki 0.0000 0.0000 0.0000\r\n",
            "fc_set_rate_kd 0.0000 0.0000 0.0000\r\n",
            "fc_set_rate_limit 360\r\n"])
        for value in ("NaN", "Infinity", "-0.0001", "0.00001", "3.2768", "", "0.0\nfoo"):
            with self.assertRaises(ValueError):
                station.rate_commands([value] + fields[1:])
        for value in ("0", "2001", "360.5", "NaN"):
            with self.assertRaises(ValueError):
                station.rate_commands(fields[:-1] + [value])

    def test_display_and_msh_text(self):
        gs = station.DroneGroundStation.__new__(station.DroneGroundStation)
        gs.root = SimpleNamespace(after=lambda delay, callback, *args: callback(*args))
        gs._pid_lines = {}
        gs._last_pid = None
        gs.append_data_log = Mock()
        gs.parse_ano_frame(PID)
        self.assertEqual(gs._last_pid, station.RATE_DEFAULTS)
        gs.current_params_label = Mock()
        for name in station.PID_FIELDS:
            setattr(gs, name, Mock())
        for line in ("Rate Limit: 365 deg/s",
                     "Roll: Kp=0.0017, Ki=0.0001, Kd=0.0002",
                     "Pitch: Kp=0.0017, Ki=0.0003, Kd=0.0004",
                     "Yaw: Kp=0.0025, Ki=0.0005, Kd=0.0006"):
            self.assertTrue(gs.parse_pid_response(line))
        gs.kp_roll.insert.assert_called_once_with(0, "0.0017")
        gs.kp_yaw.insert.assert_called_once_with(0, "0.0025")
        gs.ki_pitch.insert.assert_called_once_with(0, "0.0003")
        gs.kd_yaw.insert.assert_called_once_with(0, "0.0006")
        gs.rate_limit.insert.assert_called_once_with(0, "365")


if __name__ == "__main__":
    unittest.main(verbosity=2)
