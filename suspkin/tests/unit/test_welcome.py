"""The start screen's server routes: a new car copied from the bundled template, and the existence of recent files."""
from __future__ import annotations

import json
import urllib.error
import urllib.request

import pytest
import yaml

from suspkin.app.saving import bundled_root
from suspkin.server.http import start_in_thread
from suspkin.server.session import Session, SessionError
from suspkin.server.welcome import existing, new_from_template

TOKEN = "welcome-token"


@pytest.fixture(scope="module")
def server():
    httpd, app, port = start_in_thread(TOKEN)
    yield f"http://127.0.0.1:{port}"
    httpd.shutdown()


def call(base, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, method="GET" if body is None else "POST",
                                 headers={"X-Suspkin-Token": TOKEN, "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_template_copy_opens_with_the_template_geometry(tmp_path):
    out = new_from_template(str(tmp_path / "my_car.yaml"))
    p = tmp_path / "my_car.yaml"
    assert out["path"] == str(p.resolve()) and out["name"] == "my_car" and out["template"] == "generic_fs_car"
    assert {q.name for q in tmp_path.iterdir()} == {"my_car.yaml", "my_car_front.yaml", "my_car_rear.yaml"}
    doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    assert doc["name"] == "my_car"
    a, b = Session(), Session()
    da, db = a.open(path=str(p)), b.open(example="generic_fs_car")
    assert da["name"] == "my_car"
    for ax in ("front", "rear"):
        pa, pb = da["axles"][ax]["points"], db["axles"][ax]["points"]
        assert pa.keys() == pb.keys()
        for k in pa:
            assert pa[k]["xyz"] == pytest.approx(pb[k]["xyz"], abs=1e-9)


def test_template_named_after_the_folder_for_project_yaml(tmp_path):
    d = tmp_path / "team car"
    out = new_from_template(str(d / "project.yaml"))
    assert out["name"] == "team car" and (d / "project.yaml").is_file()


def test_template_refuses_bad_input_and_keeps_existing_files(tmp_path):
    for bad in (None, "", 3, "relative/car.yaml", "/x\x00y.yaml", "/" + "a" * 5000):
        with pytest.raises(SessionError):
            new_from_template(bad)
    with pytest.raises(SessionError, match="unknown template"):
        new_from_template(str(tmp_path / "c.yaml"), "no_such_car")
    with pytest.raises(SessionError, match="folder"):
        new_from_template(str(tmp_path))
    with pytest.raises(SessionError, match="overwrite"):
        new_from_template(str(tmp_path / "c.yaml"), overwrite="yes")
    new_from_template(str(tmp_path / "c.yaml"))
    before = (tmp_path / "c_front.yaml").read_text(encoding="utf-8")
    with pytest.raises(SessionError, match="already exist"):
        new_from_template(str(tmp_path / "c.yaml"))
    assert (tmp_path / "c_front.yaml").read_text(encoding="utf-8") == before
    assert new_from_template(str(tmp_path / "c.yaml"), overwrite=True)["path"]
    # never into the bundled data folder
    with pytest.raises(SessionError):
        new_from_template(str(bundled_root() / "examples" / "copy_here.yaml"))
    assert not (bundled_root() / "examples" / "copy_here.yaml").exists()


def test_existing_flags_missing_files(tmp_path):
    f = tmp_path / "a.yaml"
    f.write_text("x: 1\n", encoding="utf-8")
    assert existing([str(f), str(tmp_path / "gone.yaml"), str(tmp_path), "", "a\x00b"]) == \
        {"exists": [True, False, False, False, False]}
    for bad in (None, "a.yaml", [1], ["x"] * 51):
        with pytest.raises(SessionError):
            existing(bad)


def test_routes(server, tmp_path):
    code, h = call(server, "/api/health")
    assert code == 200 and isinstance(h["cad"], bool)
    code, out = call(server, "/api/new_from_template", {"path": str(tmp_path / "new_car.yaml")})
    assert code == 200 and out["name"] == "new_car"
    code, out = call(server, "/api/new_from_template", {"path": "relative.yaml"})
    assert code == 400 and "full path" in out["error"]
    code, out = call(server, "/api/exists", {"paths": [str(tmp_path / "new_car.yaml"), str(tmp_path / "nope.yaml")]})
    assert code == 200 and out["exists"] == [True, False]
    code, out = call(server, "/api/exists", {"paths": "x"})
    assert code == 400
    code, out = call(server, "/api/open", {"path": str(tmp_path / "new_car.yaml")})
    assert code == 200 and out["name"] == "new_car"
