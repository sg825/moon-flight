"""Host test of the firmware's tick scheduler. Use run.bat or the MSVC developer prompt."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import os

here = Path(__file__).resolve().parent
fc = here.parents[1] / "fc"
with TemporaryDirectory(prefix="moon-schedule-") as work:
    if os.name == "nt":
        binary = Path(work) / "schedule.exe"
        cmd = ["cl", "/nologo", "/utf-8", "/W4", "/WX", "/std:c11", "/O2",
               f"/I{fc}", f"/I{here}", str(here / "schedule.c"), f"/Fe:{binary}"]
    else:
        binary = Path(work) / "schedule"
        cmd = [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-O2", f"-I{fc}", f"-I{here}", str(here / "schedule.c"), "-o", str(binary)]
    subprocess.run(cmd, cwd=work, check=True)
    subprocess.run([str(binary)], cwd=work, check=True, timeout=10)
