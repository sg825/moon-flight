"""Build the real receiver/control sources and run host tests in a temporary directory."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def msvc_environment():
    if shutil.which("cl.exe") and os.environ.get("INCLUDE"):
        return os.environ.copy()
    vswhere = Path(os.environ["ProgramFiles(x86)"]) / "Microsoft Visual Studio/Installer/vswhere.exe"
    installation = subprocess.check_output(
        [str(vswhere), "-latest", "-products", "*", "-requires",
         "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath", "-utf8"],
        encoding="utf-8",
    ).strip()
    setup = Path(installation) / "VC/Auxiliary/Build/vcvars64.bat"
    if not installation or not setup.is_file():
        raise SystemExit("Install the MSVC x64 build tools and Windows SDK first.")
    output = subprocess.check_output(
        [os.environ.get("COMSPEC", "cmd.exe"), "/d", "/u", "/c",
         "call vcvars64.bat >nul && set"], cwd=setup.parent, encoding="utf-16le",
    )
    return dict(line.split("=", 1) for line in output.splitlines()
                if "=" in line and not line.startswith("="))


def main():
    includes = [HERE, ROOT / "rx", ROOT / "fc"]
    sources = [HERE / "regression.c", ROOT / "rx/elrs.c", ROOT / "fc/flight_control.c"]
    with tempfile.TemporaryDirectory(prefix="moon-flight-test-") as temp:
        if os.name == "nt":
            env = msvc_environment()
            exe = Path(temp) / "regression.exe"
            compiler = shutil.which("cl.exe", path=env.get("Path", env.get("PATH")))
            if not compiler:
                raise SystemExit("MSVC compiler not found in the configured environment.")
            cmd = [compiler, "/nologo", "/std:c11", "/utf-8", "/W3", "/WX",
                   *("/I" + str(p) for p in includes), *map(str, sources), "/Fe:" + str(exe)]
        else:
            env = os.environ.copy()
            exe = Path(temp) / "regression"
            cmd = [env.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra",
                   *("-I" + str(p) for p in includes), *map(str, sources), "-lm", "-o", str(exe)]
        subprocess.run(cmd, check=True, cwd=temp, env=env)
        subprocess.run([str(exe)], check=True, cwd=temp)


if __name__ == "__main__":
    main()
