"""PyInstaller entry point of the desktop sidecar: ``suspkin-server serve --port 0`` = ``python -m suspkin serve``.

In a frozen build the bundled example cars are under ``sys._MEIPASS/data`` (``--add-data``); ``SUSPKIN_DATA``
points the server there.
"""
import os
import sys

if getattr(sys, "frozen", False):
    os.environ.setdefault("SUSPKIN_DATA", os.path.join(sys._MEIPASS, "data"))  # type: ignore[attr-defined]

from suspkin.__main__ import main  # noqa: E402

if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()     # simulation runs (server.sim) and the CAD tessellation worker (server/visuals.py) are child processes
    sys.exit(main())
