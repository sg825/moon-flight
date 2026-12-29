"""Optional Tk checks, using only standard Python, a hidden window and a fake serial queue."""

import csv
import struct
import sys
import time
import tkinter as tk
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import drone_ground_station as g


class Hidden(tk.Tk):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.withdraw()


def frame(code, payload):
    buf = b"\xaa\xff" + bytes((code, len(payload))) + payload
    return buf + bytes((sum(buf) % 256, sum(i * b for i, b in enumerate(reversed(buf), 1)) % 256))


def run(x):
    x.root.update_idletasks()
    x.root.after_cancel(x._job)
    x._job = None
    assert not x.is_connected and x.serial_port is None
    for _ in range(3):
        x.toggle_simulate()
        assert x.is_connected and x.simulate_mode and x.session is None
        x.toggle_simulate()
        assert not x.is_connected and not x.stamps and not x.history
    x.toggle_simulate()
    now = time.monotonic()
    for i in range(510):
        x.step(now + i * 0.02)
    assert len(x.history) > 300 and not x.last_failure
    x.show_tune_view()
    for key in x.modes:
        x.select_trace(key)
        x.update_display()
    x.span.set(5)
    x.pan(-1)
    assert x.manual is not None
    x.pan(0)
    assert x.manual is None
    x.toggle_simulate()
    x.show_main_view()
    print("PASS simulation lifecycle, page switches, bounded history and chart controls")

    session = g.SerialSession("mock", 115200)
    x.session = session
    session.opened.set()
    t = time.monotonic()
    att = frame(3, struct.pack("<3hB", -201, 567, 90, 0))
    imu = frame(1, struct.pack("<6hB", 2048, 0, 0, 16384, 0, -8192, 0))
    pid = frame(0xF4, struct.pack("<10h", 17, 17, 25, 0, 0, 0, 0, 0, 0, 360))
    session._publish([att, imu, pid], t - 1)
    x._receive(t)
    assert not x.stamps and x._last_pid is None and session.dropped == 3
    session._publish([att, imu, pid], t)
    x._receive(t)
    assert x._last_pid == g.RATE_DEFAULTS
    assert x.euler_angles["roll"] == 5.67 and x.imu_raw["acc"] == [1.0, 0.0, 0.0]
    assert x.imu_raw["gyro"] == [1000.0, 0.0, -500.0]
    x.stamps.update({48: t, 2: t})
    x.gps_data.update(fix_sta=3, lat=123456789, alt_gps=12340)
    x.update_display(t)
    assert x.gps_fix_label.cget("text") == "3D定位"
    assert x.gps_lat_label.cget("text") == "12.345679 °"
    assert x.gps_alt_label.cget("text") == "12.3 m"
    x.gps_data["fix_sta"] = 2
    x.update_display(t)
    assert x.gps_fix_label.cget("text") == "2D定位" and x.gps_alt_label.cget("text") == "—"
    x.gps_data["fix_sta"] = 0
    x.sensor_data["bar_sta"] = 1
    x.update_display(t)
    assert x.gps_lat_label.cget("text") == "—" and x.alt_label.cget("text") == "无效"
    x.update_display(t + 1)
    assert x.angles[0].cget("text") == "—" and x.imu_labels[0].cget("text") == "—"
    print("PASS packet age, real IMU scales, GPS 3D/2D/no fix and invalid pressure")

    x.show_tune_view()
    x.kp_roll.delete(0, "end")
    x.kp_roll.insert(0, "0.0020")
    x.mark_edit()
    x.parse_ano_frame(pid)
    assert x.kp_roll.get() == "0.0020"
    x.send_tune_params()
    assert session.tx.get_nowait().startswith(b"fc_rates ")
    assert session.tx.get_nowait() == b"fc_show_rate_params\r\n"
    new_pid = frame(0xF4, struct.pack("<10h", 20, 17, 25, 0, 0, 0, 0, 0, 0, 360))
    x.parse_ano_frame(new_pid)
    assert x.pending
    x._text("Updated fc_rates", time.monotonic())
    x.parse_ano_frame(new_pid)
    assert not x.pending and not x.editing
    x.send_tune_params()
    x._text("Rejected: disarm before tuning", time.monotonic())
    assert not x.pending
    print("PASS PID edits survive telemetry, atomic send, acknowledgement and rejection")

    x.switch("log")
    x.query_status()
    x._text(
        "msh > period_cycles=36000 wake_max=2880 jitter_max=1440 response_max=7200", time.monotonic()
    )
    assert x.diag_fields["wake_max"].cget("text") == "10.0 µs"
    assert x.diag_fields["jitter_max"].cget("text") == "5.0 µs"
    x._text("missed=3 spi_errors=4 telemetry_missed=5", time.monotonic())
    assert str(x.diag_fields["spi_errors"].cget("text")) == "4"
    x._text("imu_empty=123 imu_stale=2 stale_output=1 dshot_errors=4", time.monotonic())
    for key, count in (("imu_empty", 123), ("imu_stale", 2), ("stale_output", 1), ("dshot_errors", 4)):
        assert str(x.diag_fields[key].cget("text")) == str(count)
    assert x.diag_fields["imu_empty"].cget("fg") != x.diag_fields["imu_stale"].cget("fg")
    for i in range(405):
        x.log_message(str(i), notice=False)
    assert int(x.log_text.index("end-1c").split(".")[0]) <= 401
    x.clear_log()
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "demo.csv"
        with patch("tkinter.filedialog.asksaveasfilename", return_value=str(path)):
            x.toggle_recording()
        r = x.recorder
        session._publish([att], time.monotonic() + 0.05)
        x._receive(time.monotonic() + 0.06)
        x.disconnect_serial()
        r.worker.join(timeout=2)
        with path.open(encoding="utf8") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 1 and rows[0]["roll"] == "5.67" and rows[0]["source"] == "serial"
    session.closed.set()
    x.step(time.monotonic())
    assert x.session is None and not x.is_connected
    print("PASS RT diagnostics, bounded log, recording finalization and disconnect")


if __name__ == "__main__":
    tk.Tk = Hidden
    x = g.DroneGroundStation()
    try:
        run(x)
    finally:
        x.on_close()
