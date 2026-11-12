"""PyInstaller entry point of the desktop sidecar: ``suspkin-server serve --port 0`` = ``python -m suspkin serve``.

In a frozen build the bundled data (example cars, tracks, synthetic tyres) is unpacked to ``sys._MEIPASS/data``, a
temporary folder deleted when the app closes. So the examples can be opened, edited and saved like any project, it
is copied once to the user's documents (``Documents/suspkin/data``, or ``SUSPKIN_USER_DATA``) and ``SUSPKIN_DATA``
points there. A file that is already there is never overwritten: the user's edits survive app updates; files new in
an update are added.
"""
import os
import shutil
import sys
from pathlib import Path


def user_data_dir() -> Path:
    env = os.environ.get("SUSPKIN_USER_DATA")
    if env:
        return Path(env)
    home = Path.home()
    docs = home / "Documents"
    return (docs if docs.is_dir() else home) / "suspkin" / "data"


def install_user_data(bundled: Path, target: Path) -> Path:
    """Copy every bundled file that ``target`` does not have yet; returns the folder to use (``bundled`` when the
    copy is impossible, e.g. a read-only home)."""
    try:
        for f in bundled.rglob("*"):
            if f.is_file():
                dest = target / f.relative_to(bundled)
                if not dest.exists():
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(f, dest)
        return target
    except OSError as exc:
        print(f"suspkin: could not copy the examples to {target} ({exc}); using the read-only bundle", file=sys.stderr)
        return bundled


if getattr(sys, "frozen", False) and not os.environ.get("SUSPKIN_DATA"):
    os.environ["SUSPKIN_DATA"] = str(install_user_data(Path(sys._MEIPASS) / "data", user_data_dir()))  # type: ignore[attr-defined]

from suspkin.__main__ import main  # noqa: E402

if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()     # simulation runs (server.sim) and the CAD tessellation worker (server/visuals.py) are child processes
    sys.exit(main())
