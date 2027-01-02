"""Is a newer version of the desktop app released? One question to the project's public release list.

The engine asks (the page may only talk to the engine): a GET with no identifying data, at most once a day unless
asked again by hand, answered from a small cache otherwise. Offline, behind a proxy or with ``SUSPKIN_UPDATE_CHECK=0``
the answer is "not checked", never an error the user has to deal with.
"""
from __future__ import annotations

import json
import os
import re
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

#: the public release list of the project and the prefix of the desktop app's release tags
RELEASES_URL = "https://api.github.com/repos/Fuadsuleiman/fs-vehicle-dynamics/releases?per_page=30"
RELEASE_PAGE = "https://github.com/Fuadsuleiman/fs-vehicle-dynamics/releases"
TAG = "suspkin-desktop-v"
DAY_S = 24 * 3600.0


def _cache() -> Path:
    env = os.environ.get("SUSPKIN_UPDATE_CACHE")
    return Path(env) if env else Path.home() / ".suspkin" / "update.json"


def parse(v: str) -> tuple[int, ...] | None:
    """(major, minor, patch, …) of "0.4.0" or "suspkin-desktop-v0.4.1"; None when it is not a version."""
    m = re.search(r"(\d+(?:\.\d+)+)", str(v or ""))
    return tuple(int(x) for x in m.group(1).split(".")) if m else None


def newest(releases: Any) -> dict[str, Any] | None:
    """The newest published desktop release in a release list (drafts and pre-releases are not offered)."""
    best: tuple[tuple[int, ...], dict[str, Any]] | None = None
    for r in releases if isinstance(releases, list) else []:
        if not isinstance(r, dict) or r.get("draft") or r.get("prerelease"):
            continue
        tag = str(r.get("tag_name") or "")
        ver = parse(tag) if tag.startswith(TAG) else None
        if ver is None:
            continue
        if best is None or ver > best[0]:
            url = str(r.get("html_url") or "")
            best = (ver, {"version": ".".join(map(str, ver)), "tag": tag, "published": str(r.get("published_at") or "")[:10],
                          "url": url if url.startswith("https://github.com/") else RELEASE_PAGE})
    return best[1] if best else None


def check(current: str, force: bool = False, timeout_s: float = 4.0) -> dict[str, Any]:
    """{checked, current, latest?, newer?, url?, when, reason?}. ``force`` asks now; otherwise once a day."""
    cur = parse(current)
    out: dict[str, Any] = {"checked": False, "current": str(current or ""), "page": RELEASE_PAGE}
    if os.environ.get("SUSPKIN_UPDATE_CHECK", "1").strip().lower() in ("0", "off", "false", "no"):
        return {**out, "reason": "the check is switched off on this installation"}
    cached: dict[str, Any] = {}
    try:
        cached = json.loads(_cache().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        cached = {}
    latest = cached.get("latest") if isinstance(cached, dict) else None
    age = time.time() - float(cached.get("at", 0.0)) if isinstance(cached, dict) else 1e18
    when = str(cached.get("when", "")) if isinstance(cached, dict) else ""
    if force or age > DAY_S or not isinstance(latest, dict):
        try:
            req = urllib.request.Request(os.environ.get("SUSPKIN_RELEASES_URL", RELEASES_URL),
                                         headers={"Accept": "application/vnd.github+json", "User-Agent": "suspkin"})
            with urllib.request.urlopen(req, timeout=timeout_s) as r:  # noqa: S310 - a fixed https address
                latest = newest(json.loads(r.read(2_000_000).decode("utf-8", "replace")))
            when = time.strftime("%Y-%m-%d %H:%M")
            try:
                from suspkin.app.saving import write_atomic
                write_atomic(_cache(), json.dumps({"at": time.time(), "when": when, "latest": latest}))
            except OSError:
                pass
        except (urllib.error.URLError, OSError, ValueError) as exc:
            if not isinstance(latest, dict):
                return {**out, "reason": f"the release list could not be reached ({type(exc).__name__})"}
            # an older answer is better than none: say how old it is
    if not isinstance(latest, dict):
        return {**out, "checked": True, "when": when, "latest": None, "newer": False}
    lv = parse(str(latest.get("version", "")))
    return {**out, "checked": True, "when": when, "latest": latest.get("version"), "published": latest.get("published"),
            "url": latest.get("url") or RELEASE_PAGE, "newer": bool(cur and lv and lv > cur)}
