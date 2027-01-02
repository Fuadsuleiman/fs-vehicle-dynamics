"""Build the sidecar with PyInstaller and copy it to ``src-tauri/binaries/suspkin-server-<target triple>[.exe]``
(the name Tauri's ``externalBin`` expects). Run from ``suspkin/``: ``python desktop/sidecar/build_sidecar.py``.
Needs ``pip install pyinstaller`` and ``rustc`` (for the target triple) on the build machine."""
import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]          # suspkin/
HERE = Path(__file__).resolve().parent


def triple() -> str:
    out = subprocess.run(["rustc", "-vV"], capture_output=True, text=True, check=True, encoding="utf-8").stdout
    return next(line.split(": ")[1] for line in out.splitlines() if line.startswith("host: "))


#: the tyre files that may leave the repository inside the app
PUBLIC_TYRES = ("synthetic_generic_fs.tir", "synthetic_generic_fs_mf61.tir", "fs_tyre_harsh_shyrokau_2019.tir")


def bundled_data(data: Path) -> list[tuple[Path, str]]:
    """(file, folder inside the bundle) for every example project ``data/examples/<id>/project.yaml`` and every file
    it references (corners and the other sections), at the same relative place under ``data/``. Discovered by folder,
    so no car is named here."""
    import yaml
    out: dict[Path, str] = {}
    for proj in sorted((data / "examples").glob("*/project.yaml")):
        out[proj] = str(proj.parent.relative_to(data.parent))
        doc = yaml.safe_load(proj.read_text(encoding="utf-8")) or {}
        refs: list[str] = list((doc.get("corners") or {}).values())
        for sec in ("load_cases", "design_problems", "clearance_envelopes", "arb_studies", "compliance_studies", "axles"):
            refs += [v for v in (doc.get(sec) or {}).values() if isinstance(v, str)]
        refs += [v["file"] for v in (doc.get("tolerance_specs") or {}).values() if isinstance(v, dict) and "file" in v]
        for r in refs:
            f = (proj.parent / r).resolve()
            if f.is_file() and data.resolve() in f.parents:
                out[f] = str(f.parent.relative_to(data.resolve().parent))
    # everything else under the examples (dynamics setups, ARB geometry, tracks, CAD) and the synthetic tyre the
    # simulator uses for a car without a setup of its own (suspkin.dynamics.setup finds it through SUSPKIN_DATA)
    for sub in ("examples", "tyres"):
        for f in sorted((data / sub).rglob("*")):
            # only the tyres named here are bundled: the invented synthetic ones, and the one published under an
            # open licence (data/tyres/README.md). Any other .tir in the folder is someone's own and stays out.
            private_tyre = f.suffix.lower() == ".tir" and f.name not in PUBLIC_TYRES
            if f.is_file() and "__pycache__" not in f.parts and not private_tyre:
                out[f.resolve()] = str(f.resolve().parent.relative_to(data.resolve().parent))
    return sorted(out.items())


def main() -> int:
    sep = ";" if os.name == "nt" else ":"
    data = ROOT / "data"
    work = ROOT / "desktop" / "sidecar" / "build"
    # one folder, not one file: a one-file build unpacks itself to a temporary folder on every start (slow, and
    # with OpenCascade several hundred MB); the folder ships as a Tauri resource (src-tauri/engine)
    args = [sys.executable, "-m", "PyInstaller", "--noconfirm", "--onedir", "--name", "suspkin-server",
            "--distpath", str(work / "dist"), "--workpath", str(work / "tmp"), "--specpath", str(work),
            "--paths", str(ROOT / "src"), "--collect-data", "suspkin", "--collect-submodules", "suspkin",
            "--exclude-module", "matplotlib", "--exclude-module", "tkinter",
            "--exclude-module", "pkg_resources", "--exclude-module", "setuptools",
            "--exclude-module", "vtk", "--exclude-module", "vtkmodules"]          # OCP's optional VTK viewer
    if importlib.util.find_spec("OCP") is not None:          # STEP import and CAD parts (suspkin[cad])
        args += ["--collect-all", "OCP", "--collect-all", "cadquery_ocp", "--collect-all", "cadquery_ocp_proxy"]
        print("sidecar: with OpenCascade (STEP import)")
    else:
        args += ["--exclude-module", "OCP"]
        print("sidecar: WITHOUT OpenCascade: STEP import will report that CAD support is not installed")
    # the package's own data (library YAML, report fonts), added explicitly: --collect-data finds nothing when the
    # build environment's suspkin is an editable install of another checkout
    # one glob per folder and extension, not one argument per file: hundreds of files (the workbook pictures)
    # pushed the command line past Windows' 32 767-character limit (WinError 206)
    globs: set[tuple[Path, str]] = set()
    for f in sorted((ROOT / "src" / "suspkin").rglob("*")):
        if f.is_file() and f.suffix not in (".py", ".pyc") and "__pycache__" not in f.parts:
            globs.add((f.parent, f"*{f.suffix}" if f.suffix else f.name))
    for folder, pattern in sorted(globs):
        args += ["--add-data", f"{folder / pattern}{sep}{folder.relative_to(ROOT / 'src')}"]
    for f, dest in bundled_data(data):
        args += ["--add-data", f"{f}{sep}{dest}"]
    args.append(str(HERE / "suspkin_server.py"))
    subprocess.run(args, check=True, cwd=ROOT)
    exe = ".exe" if os.name == "nt" else ""
    dest = ROOT / "desktop" / "src-tauri" / "engine"
    if dest.exists():
        shutil.rmtree(dest)
    shutil.copytree(work / "dist" / "suspkin-server", dest)
    # OpenCascade links VTK's shared libraries (kept) but suspkin never imports VTK's Python package (~300 MB)
    shutil.rmtree(dest / "_internal" / "vtkmodules", ignore_errors=True)
    print(f"sidecar: {dest / ('suspkin-server' + exe)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
