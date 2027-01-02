"""Engine caches are keyed on the engine's code: a map, influence table, compliance table, GG-V envelope or
tessellation built by another engine version is never reused, and an update clears the old version's folders."""
import suspkin.dynamics.maps as maps


def test_the_cache_folder_follows_the_engine_code(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_CACHE", str(tmp_path))
    (tmp_path / "maps").mkdir()                       # a pre-fingerprint cache (0.2.8 and older)
    (tmp_path / "maps" / "old.pkl").write_bytes(b"x")
    (tmp_path / "engine-000000000000").mkdir()        # another engine version
    monkeypatch.setattr(maps, "_FINGERPRINT", None)
    d = maps.cache_dir()
    assert d.parent.name == f"engine-{maps.engine_fingerprint()}" and d.is_dir()
    assert not (tmp_path / "maps").exists() and not (tmp_path / "engine-000000000000").exists()
    monkeypatch.setattr(maps, "_FINGERPRINT", "ffffffffffff")       # the code changes: a new, empty folder
    assert maps.cache_dir() != d and not d.exists()


def test_the_fingerprint_changes_with_the_source(tmp_path, monkeypatch):
    import suspkin
    monkeypatch.setattr(maps, "_FINGERPRINT", None)
    a = maps.engine_fingerprint()
    pkg = tmp_path / "suspkin"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("x = 1\n")
    monkeypatch.setattr(suspkin, "__file__", str(pkg / "__init__.py"))
    monkeypatch.setattr(maps, "_FINGERPRINT", None)
    b = maps.engine_fingerprint()
    (pkg / "__init__.py").write_text("x = 2\n")
    monkeypatch.setattr(maps, "_FINGERPRINT", None)
    assert len({a, b, maps.engine_fingerprint()}) == 3


def test_the_tessellation_cache_name_carries_the_fingerprint(monkeypatch):
    from suspkin.server import visuals
    monkeypatch.setattr(maps, "_FINGERPRINT", "abcdefabcdef")
    assert visuals.cache_file("0" * 64).name.endswith("_abcdefabcdef.npz")
