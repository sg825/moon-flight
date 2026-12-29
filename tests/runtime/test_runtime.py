"""Run tests/runtime/run.bat or python test_runtime.py from an MSVC developer prompt."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

here = Path(__file__).resolve().parent
root = here.parents[1]
paths = ["fc", "rx", "flight", "navigation", "communication", "driver/gps", "driver/baro", "driver/dshot"]

with TemporaryDirectory(dir=here, prefix="build-") as temp:
    work = Path(temp)
    for header in ("rtthread", "rtdevice", "rthw", "drv_gpio", "drv_spi", "at32f435_437",
                   "at32f435_437_wk_config", "at32f435_437_conf"):
        (work / f"{header}.h").write_text('#pragma once\n#include "mock_platform.h"\n', encoding="ascii")
    subprocess.run([
        "cl", "/nologo", "/utf-8", "/std:c11", "/W4", "/O2", "/fp:precise",
        "/I.", f"/I{here / 'stubs'}", *(f"/I{root / p}" for p in paths),
        str(here / "test_runtime.c"), str(root / "fc/flight_control.c"), "/Fe:runtime.exe"
    ], cwd=work, check=True)
    subprocess.run([str(work / "runtime.exe")], cwd=work, check=True, timeout=10)
