"""Run the real DShot driver against a simulated AT32 DMA controller."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
DRIVER = HERE.parents[1] / "driver" / "dshot"
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent / "receiver_control"))
from run import msvc_environment


def main():
    with tempfile.TemporaryDirectory(prefix="moon-dshot-") as temp:
        work = Path(temp)
        for header in ("at32f435_437.h", "at32f435_437_crm.h", "at32f435_437_dma.h",
                       "at32f435_437_wk_config.h", "rtthread.h"):
            (work / header).touch()
        source = str(HERE / "test_dshot.c")
        if os.name == "nt":
            env = msvc_environment()
            exe = work / "test_dshot.exe"
            compiler = shutil.which("cl.exe", path=env.get("Path", env.get("PATH")))
            if not compiler:
                raise SystemExit("MSVC compiler not found")
            cmd = [compiler, "/nologo", "/std:c11", "/utf-8", "/W3", "/WX", "/O2",
                   "/I.", "/I" + str(DRIVER), source, "/Fe:" + str(exe)]
        else:
            env = os.environ.copy()
            exe = work / "test_dshot"
            cmd = [env.get("CC", "cc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                   "-I.", "-I" + str(DRIVER), source, "-o", str(exe)]
        subprocess.run(cmd, check=True, cwd=work, env=env)
        subprocess.run([str(exe)], check=True, cwd=work, env=env, timeout=10)


if __name__ == "__main__":
    main()
