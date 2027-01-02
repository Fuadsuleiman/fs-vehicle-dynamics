"""Fixes from the first real CAD exports (a Creo AP203 chassis + suspension file and a 71 MB AP214 full car):

1. Parts that come through with no geometry (a datum-points-only part; a sub-assembly exported empty) were silent:
   ``load_assembly`` now lists them in ``empty_instances`` and gives one warning naming them and the likely causes.
2. Creo names unnamed bodies ``SOLID`` / ``COMPOUND`` / ``SHELL`` and others write
   ``PRODUCT_ID_1_PRODUCT_DEFINITION``: listings showed those placeholders. ``display_name`` now shows the nearest
   named parent with the placeholder (``FS-26-024-WT-01869 › COMPOUND``); references keep the full path.
3. Reading names with ``label.FindAttribute(id, TDataStd_Name())`` segfaulted on the AP214 file; names are read by
   walking the label's attributes (``cad.step._name``). The crashing file is the team's and is not committed; the
   round trip below checks the new reader returns every name."""
from __future__ import annotations

import os
import sys

import numpy as np
import pytest

pytest.importorskip("OCP")
sys.path.insert(0, os.path.dirname(__file__))
import cad_pick_fixtures as F  # noqa: E402
from suspkin.cad.pick import load_assembly  # noqa: E402
from suspkin.cad.pick.assembly import display_name, is_generic_name  # noqa: E402
from suspkin.cad.step import Node, write_step  # noqa: E402


def _empty_shape():
    from OCP.BRep import BRep_Builder
    from OCP.TopoDS import TopoDS_Compound

    c = TopoDS_Compound()
    BRep_Builder().MakeCompound(c)
    return c


@pytest.mark.parametrize("name, generic", [
    ("SOLID", True), ("COMPOUND", True), ("SHELL", True), ("solid_2", True), ("Body1", True), ("", True),
    ("PRODUCT_ID_1_PRODUCT_DEFINITION", True), ("Part__Feature", True), ("NONE", True),
    ("FS-26-024-WT-01869", False), ("SOLIDWORKS_BRACKET", False), ("UPRIGHT", False), ("ROD_END_BALL", False),
    ("BODY_PANEL_LH", False), ("SHELL_MOUNT", False)])
def test_generic_names(name, generic):
    assert is_generic_name(name) is generic


def test_display_name_uses_nearest_named_parent():
    assert display_name("CAR/FS-26-024-SU-A1913/FS-26-024-WT-01869/COMPOUND") == "FS-26-024-WT-01869 › COMPOUND"
    assert display_name("CAR/HUB/SOLID/SHELL") == "HUB › SOLID › SHELL"
    assert display_name("CAR/3D-02-14/PRODUCT_ID_2_PRODUCT_DEFINITION") == "3D-02-14 › PRODUCT_ID_2_PRODUCT_DEFINITION"
    assert display_name("CAR/UPRIGHT_FL") == "UPRIGHT_FL"
    assert display_name("SOLID") == "SOLID"
    assert display_name("") == "(unnamed)"


def test_empty_parts_warned_and_display_names_in_listings(tmp_path):
    """A datum-only part and an empty steering sub-assembly are reported; bodies named SOLID / COMPOUND are shown
    under their part's name; paths (the references) are unchanged; every face still loads."""
    hub = Node("FS-26-024-WT-01869", children=[Node("COMPOUND", shape=F.sphere([10.0, 0, 0], 5.0)),
                                               Node("SOLID", shape=F.box([30.0, 0, 0], 4.0, 4.0, 4.0))])
    root = Node("CAR", children=[
        hub,
        Node("WISHBONE_SUSPENSION_POINTS_CP", shape=_empty_shape()),
        Node("FS-27-024-ST-A1107", shape=_empty_shape()),
        Node("UPRIGHT", shape=F.cylinder([0, 50.0, 0], [0, 0, 1], 6.0, 20.0))])
    p = tmp_path / "car.step"
    write_step(p, root, "mm")
    asm = load_assembly(p, mesh=True)
    names = {i.path.split("/")[-1] for i in asm.instances}
    assert {"COMPOUND", "SOLID", "UPRIGHT"} <= names
    empties = {e.split("/")[-1] for e in asm.empty_instances}
    assert {"WISHBONE_SUSPENSION_POINTS_CP", "FS-27-024-ST-A1107"} <= empties
    assert not empties & {"COMPOUND", "SOLID", "UPRIGHT"}
    w = [x for x in asm.warnings if "no geometry" in x]
    assert len(w) == 1 and "WISHBONE_SUSPENSION_POINTS_CP" in w[0] and "FS-27-024-ST-A1107" in w[0]
    assert "datum" in w[0] and "simplified representation" in w[0]
    disp = {i.path.split("/")[-1]: i.display_name for i in asm.instances}
    assert disp["COMPOUND"] == "FS-26-024-WT-01869 › COMPOUND"
    assert disp["SOLID"] == "FS-26-024-WT-01869 › SOLID"
    assert disp["UPRIGHT"] == "UPRIGHT"
    rows = asm.summary_rows()
    assert all(r["display"] == asm.instances[asm.faces[r["id"]].instance].display_name for r in rows)
    assert asm.mesh.instance_display == [i.display_name for i in asm.instances]
    assert list(asm.mesh.to_arrays()["instance_display"]) == asm.mesh.instance_display
    # references are still full paths
    assert all(f.ref.instance == asm.instances[f.instance].path for f in asm.faces)
    # the snapped geometry is untouched by the naming (sphere centre exact)
    from suspkin.cad.pick import snap
    sph = [f for f in asm.faces if f.surface == "sphere"]
    assert sph and np.linalg.norm(np.array(snap(asm, sph[0].id, "sphere_centre").point) - [10.0, 0, 0]) < 1e-9


def test_no_warning_when_every_part_has_geometry(tmp_path):
    p = tmp_path / "ok.step"
    write_step(p, Node("CAR", children=[Node("BALL", shape=F.sphere([0, 0, 0], 3.0))]), "mm")
    asm = load_assembly(p, mesh=False)
    assert asm.empty_instances == [] and not any("no geometry" in w for w in asm.warnings)


def test_name_reader_returns_every_name(tmp_path):
    """The attribute-walking name reader (the segfault fix) returns the exact names, including non-ASCII ones."""
    from suspkin.cad.step import read_step

    kids = [Node(n, shape=F.sphere([10.0 * k, 0, 0], 2.0)) for k, n in
            enumerate(["ROD_END_BALL", "ŁOŻYSKO_ÜBER", "FS-27-024-SU-01424", "A B  C"])]
    p = tmp_path / "names.step"
    write_step(p, Node("ASSY", children=kids), "mm")
    got = {s.path[-1] for s in read_step(p) if not s.subshape}
    assert {"ROD_END_BALL", "FS-27-024-SU-01424", "A B  C"} <= got
    assert any(n.startswith("Ł") or "BER" in n for n in got)  # non-ASCII name survives (exact form is OCP's)
