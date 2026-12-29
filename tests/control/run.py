"""Exercise the flight controller with no board, ports or RT-Thread."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
FC = HERE.parents[1] / "fc"
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent / "receiver_control"))
from run import msvc_environment


def main():
    sources = [str(FC / "flight_control.c"), str(HERE / "control.c")]
    with tempfile.TemporaryDirectory(prefix="moon-control-") as temp:
        if os.name == "nt":
            env = msvc_environment()
            exe = Path(temp) / "control.exe"
            compiler = shutil.which("cl.exe", path=env.get("Path", env.get("PATH")))
            if not compiler:
                raise SystemExit("MSVC compiler not found")
            cmd = [compiler, "/nologo", "/std:c11", "/utf-8", "/W3", "/WX", "/O2",
                   "/I" + str(FC), *sources, "/Fe:" + str(exe)]
        else:
            env = os.environ.copy()
            exe = Path(temp) / "control"
            cmd = [env.get("CC", "cc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                   "-I" + str(FC), *sources, "-lm", "-o", str(exe)]
        subprocess.run(cmd, check=True, cwd=temp, env=env)
        subprocess.run([str(exe)], check=True, cwd=temp, env=env)


if __name__ == "__main__":
    main()
