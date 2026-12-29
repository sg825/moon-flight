"""Replay production CSV records using a simulated clock and Tk event queue."""
import csv
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import data_player
from station_link import Recorder


class Clock:
    now = 0.0
    pending = None

    def after(self, delay, callback):
        assert self.pending is None, "duplicate playback timer"
        self.pending = delay, callback
        return "active"

    def after_cancel(self, handle):
        assert handle == "active" and self.pending
        self.pending = None

    def fire(self, delay, late=0):
        actual, callback = self.pending
        assert actual == delay, (actual, delay)
        self.pending = None
        self.now += (delay + late) / 1000
        callback()


with TemporaryDirectory() as tmp:
    path = Path(tmp) / "flight.csv"
    path.write_text("时间(s),Roll(°),Pitch(°),Yaw(°),AccX(g),GyroY(°/s)\n"
                    "1.0,1.5,-2,3,0.2,-0.1\n"
                    "0.9,1,2,3,4,5\n"
                    "1.0,1,2,3,,nan\n"
                    "1.1,,2,3,4,5\n"
                    "inf,1,2,3,4,5\n", encoding="utf-8-sig")
    rows, skipped = data_player.read_recording(path)
    assert skipped == 3 and len(rows) == 2
    assert rows[0]["acc_x"] == .2 and rows[0]["gyro_y"] == -.1
    assert rows[1]["acc_x"] is None and rows[1]["gyro_y"] is None
    print("PASS legacy CSV, BOM, duplicate times, backwards times and invalid values")

    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=Recorder.HEADER)
        writer.writeheader()
        for t in (2, 2.02, 2.08, 2.12, 2.16):
            writer.writerow(dict(timestamp=t, roll=5, pitch=-2, yaw=30, acc_x="bad"))

    clock = Clock()
    with patch.object(data_player.DataPlayer, "setup_gui"), \
         patch.object(data_player.filedialog, "askopenfilename", return_value=str(path)), \
         patch.object(data_player.time, "monotonic", side_effect=lambda: clock.now):
        app = data_player.DataPlayer()
        app.root = clock
        for name in ("progress_scale", "progress_var", "file_label", "info_text", "roll_label",
                     "pitch_label", "yaw_label", "status_label", "speed_var", "ax", "canvas"):
            setattr(app, name, Mock())
        app.acc_labels, app.gyro_labels = [Mock() for _ in range(3)], [Mock() for _ in range(3)]
        app.load_data_file()
        assert len(app.data) == 5 and app.current_line is not None
        app.acc_labels[0].config.assert_called_with(text="AX: —")
        app.toggle_playback()
        clock.fire(20)
        assert app.current_index == 1
        clock.now += .01
        app.toggle_playback()
        assert not clock.pending and not app.is_playing
        clock.now += 60
        app.toggle_playback()
        assert clock.pending[0] == 50
        app.speed_var.get.return_value = "2.0"
        app.update_play_speed()
        clock.fire(25, late=25)
        assert app.current_index == 3
        app.seek_data(1)
        clock.fire(30)
        assert app.current_index == 2
        app.stop_playback()
        assert app.current_index == 0 and not clock.pending
        app.toggle_playback()
        clock.fire(10, late=100)
        assert app.current_index == 4 and not app.is_playing and not clock.pending
        app.toggle_playback()
        assert app.current_index == 0 and clock.pending
        path.write_text("timestamp,roll,pitch,yaw\n0,1,2,3\n", encoding="utf-8")
        app.load_data_file()
        app.toggle_playback()
        assert len(app.data) == 1 and not clock.pending and not app.is_playing
        assert all("失败" not in str(call) for call in app.info_text.insert.call_args_list)
        print("PASS Recorder header, 50 Hz, irregular intervals, pause, speed, seek, lag, EOF and reload")
