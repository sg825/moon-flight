"""Host validation. Run tests/run_all.bat on a Windows PC with MSVC."""
from pathlib import Path
import os
import subprocess
import sys
from tempfile import TemporaryDirectory

here = Path(__file__).resolve().parent
cases = ["schedule/test_schedule.py", "telemetry/test_telemetry.py",
         "imu/test_imu.py", "uart/test_uart.py", "navigation/test.bat",
         "receiver_control/run.py", "control/run.py", "runtime/test_runtime.py", "dshot/run.py",
         "storage/test_storage.py", "ground_station/run.py", "ground_station/transport.py", "ground_station/player.py",
         "ground_station/loopback.py"]
for case in cases:
    print("=== " + case + " ===", flush=True)
    with TemporaryDirectory() as tmp:
        env = dict(os.environ, NAV_TEST_DIR=tmp)
        cmd = ([os.environ["COMSPEC"], "/d", "/c", "test.bat"] if case.endswith(".bat")
               else [sys.executable, "-B", "-S", str(here/case)])
        subprocess.run(cmd, cwd=(here/case).parent, env=env, check=True, timeout=90)
print("PASS all host suites")
