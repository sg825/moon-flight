"""Run tests/storage/run.bat or invoke this file from a VS 2022 developer prompt."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

here = Path(__file__).resolve().parent
root = here.parents[1]
src = root / "blackbox"
fatfs = root / "fatfs" / "ff15b" / "source"
with TemporaryDirectory(prefix="moon-storage-") as tmp:
    work = Path(tmp)
    # Only stub RT-Thread and the external FatFs operations. Compile the firmware
    # sources in separate translation units against the actual FatFs headers.
    (work / "rtthread.h").write_text("#pragma once\n", encoding="ascii")
    (work / "rtdbg.h").write_text(
        "#pragma once\n#define LOG_I(...)\n#define LOG_E(...)\n#define LOG_W(...)\n",
        encoding="ascii",
    )
    subprocess.run([
        "cl", "/nologo", "/utf-8", "/std:c11", "/O2", "/DWIN32_LEAN_AND_MEAN",
        "/I.", f"/I{src}", f"/I{fatfs}", str(here / "test_storage.c"),
        str(src / "blackbox.c"), str(src / "blackbox_encode.c"),
        str(src / "blackbox_fatfs.c"), "/Fe:storage.exe",
    ], check=True, cwd=work)
    subprocess.run([str(work / "storage.exe")], check=True, cwd=work)
