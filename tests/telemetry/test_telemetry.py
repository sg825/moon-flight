"""Compile the actual scheduler and encoder. Uses MSVC, no UART or GUI needed."""
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[1]
includes = ["fc", "communication", "rx", "flight", "driver/gps", "driver/baro", "driver/accgyro"]
env = runpy.run_path(str(here.parent / "receiver_control/run.py"))["msvc_environment"]()
compiler = shutil.which("cl.exe", path=env.get("Path", env.get("PATH")))
with tempfile.TemporaryDirectory(prefix="moon-telemetry-") as tmp:
    working = Path(tmp)
    for header in ("at32f435_437_spi", "at32f435_437_wk_config", "drv_gpio", "drv_spi",
                   "rtthread", "rtdevice"):
        (working / (header + ".h")).write_text('#include "mock_platform.h"\n', encoding="ascii")
    for binary, text in ((1, 0), (1, 1), (0, 1), (0, 0)):
        subprocess.run([compiler, "/nologo", "/utf-8", "/O2", "/std:c11", "/W3", "/WX",
                        f"/DMOON_BINARY={binary}", f"/DMOON_TEXT={text}", "/I.", f"/I{here}",
                        *(f"/I{root / p}" for p in includes),
                        str(root / "communication/ano_data.c"),
                        str(root / "communication/ano_update.c"),
                        str(here / "test_telemetry.c"), "/Fe:telemetry.exe"],
                       cwd=tmp, env=env, check=True)
        subprocess.run([str(working / "telemetry.exe")], cwd=tmp, check=True, timeout=5)
