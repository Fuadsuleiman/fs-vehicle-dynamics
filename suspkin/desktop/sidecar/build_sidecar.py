"""Build the sidecar with PyInstaller and copy it to ``src-tauri/binaries/suspkin-server-<target triple>[.exe]``
(the name Tauri's ``externalBin`` expects). Run from ``suspkin/``: ``python desktop/sidecar/build_sidecar.py``.
Needs ``pip install pyinstaller`` and ``rustc`` (for the target triple) on the build machine."""
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]          # suspkin/
HERE = Path(__file__).resolve().parent


def triple() -> str:
    out = subprocess.run(["rustc", "-vV"], capture_output=True, text=True, check=True).stdout
    return next(line.split(": ")[1] for line in out.splitlines() if line.startswith("host: "))


def main() -> int:
    sep = ";" if os.name == "nt" else ":"
    data = ROOT / "data"
    work = ROOT / "desktop" / "sidecar" / "build"
    args = [sys.executable, "-m", "PyInstaller", "--noconfirm", "--onefile", "--name", "suspkin-server",
            "--distpath", str(work / "dist"), "--workpath", str(work / "tmp"), "--specpath", str(work),
            "--paths", str(ROOT / "src"), "--collect-data", "suspkin", "--collect-submodules", "suspkin",
            "--exclude-module", "matplotlib", "--exclude-module", "OCP", "--exclude-module", "tkinter",
            "--add-data", f"{data / 'ulm019_front.yaml'}{sep}data",
            "--add-data", f"{data / 'ulm019_rear.yaml'}{sep}data",
            "--add-data", f"{data / 'examples' / 'ulm019'}{sep}data/examples/ulm019",
            "--add-data", f"{data / 'examples' / 'generic_fs_car'}{sep}data/examples/generic_fs_car",
            str(HERE / "suspkin_server.py")]
    subprocess.run(args, check=True, cwd=ROOT)
    exe = ".exe" if os.name == "nt" else ""
    dest = ROOT / "desktop" / "src-tauri" / "binaries"
    dest.mkdir(parents=True, exist_ok=True)
    target = dest / f"suspkin-server-{triple()}{exe}"
    shutil.copy2(work / "dist" / f"suspkin-server{exe}", target)
    print(f"sidecar: {target}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
