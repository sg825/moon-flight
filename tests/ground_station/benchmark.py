"""Optional Tk full-refresh microbenchmark. No serial I/O, no display FPS claims."""

import math
import os
import statistics
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path


def main():
    sys.dont_write_bytecode = True
    directory = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2] / "tools"
    sys.path.insert(0, str(directory.resolve()))
    import drone_ground_station as station

    class BackgroundWindow(tk.Tk):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.overrideredirect(True)
            self.lower()

    tk.Tk = BackgroundWindow
    app = station.DroneGroundStation()
    try:
        app.root.geometry("1440x900+65+45")
        app.root.update()
        app.root.lower()
        if hasattr(app, "_job") and app._job:
            app.root.after_cancel(app._job)
            app._job = None
        app.is_connected = True
        timings = []
        for i in range(35):
            app.euler_angles.update(
                roll=24 * math.sin(i * 0.15), pitch=-10 * math.cos(i * 0.22), yaw=20 + i
            )
            if hasattr(app, "stamps"):
                now = time.monotonic()
                app.stamps.update(dict.fromkeys((1, 2, 3, 48, 64, 65), now))
                app.sample(now)
            start = time.perf_counter()
            app.update_display()
            app.root.update_idletasks()
            if i >= 5:
                timings.append((time.perf_counter() - start) * 1000)
        print(
            f"Tk {tk.TkVersion}, {app.root.winfo_width()}x{app.root.winfo_height()}, 5 warmups, 30 updates"
        )
        print("ms:", " ".join(f"{v:.3f}" for v in timings))
        print(f"median {statistics.median(timings):.3f} ms, p95 {sorted(timings)[28]:.3f} ms")
    finally:
        app.root.destroy()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["MPLCONFIGDIR"] = tmp
        os.environ["MPLBACKEND"] = "Agg"
        main()
