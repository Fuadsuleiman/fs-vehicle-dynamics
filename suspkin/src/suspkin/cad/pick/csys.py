"""Named coordinate systems of a STEP file as candidate hardpoints.

OpenCascade's XCAF shape tree holds shapes, and a STEP coordinate system (an ``AXIS2_PLACEMENT_3D`` item of a shape
representation, which is how CAD systems export a named csys) has no shape, so XCAF drops it (``docs/cad_link.md``,
D28). OCP does expose the STEP entity model, so this module reads it there:

1. every ``AXIS2_PLACEMENT_3D`` with a non-empty name that is an item of a shape representation;
2. the representation's product, through ``SHAPE_DEFINITION_REPRESENTATION`` (following shape-representation
   relationships without a transformation, which link a part's B-rep representation to its shape representation);
3. every XCAF node (assembly or part) of that product name, whose global placement places the csys.

The local coordinates are in the file's length unit and are scaled to mm with the unit read from the file. A
product name that the XCAF tree does not show, or an unknown unit, is reported, never guessed. Tested on synthetic
files whose csys entities are written the way a CAD export writes them; not yet checked on a real Creo export.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np

from suspkin.cad.pick.assembly import CoordinateSystem


class _Numbers:
    """Entity numbers by object identity: OCP returns the same Python wrapper for the same entity while it is
    alive (``Interface_InterfaceModel.Number`` returns 0 for entities read here)."""

    def __init__(self, model) -> None:  # noqa: ANN001
        self.keep = [model.Value(i) for i in range(1, model.NbEntities() + 1)]
        self.map = {id(e): i for i, e in enumerate(self.keep, start=1)}

    def __call__(self, e) -> int:  # noqa: ANN001
        return self.map.get(id(e), 0)


def _product_name(sdr) -> str | None:  # noqa: ANN001
    try:
        pd = sdr.Definition().PropertyDefinition().Definition().ProductDefinition()
        return pd.Formation().OfProduct().Name().ToCString()
    except Exception:  # noqa: BLE001 - a definition that is not a product definition
        return None


def _vec(h) -> np.ndarray:  # noqa: ANN001
    if isinstance(h, (list, tuple)):
        return np.array(h, float)
    return np.array([h.Value(i) for i in range(1, h.Length() + 1)], float)


def _length_units(step: str | Path) -> set[str]:
    """The distinct length units assigned by the file's representation contexts (GLOBAL_UNIT_ASSIGNED_CONTEXT):
    the unit entity's definition, normalised. A conversion-based unit's own SI base is not counted."""
    import re

    flat = re.sub(r"\s+", " ", Path(step).read_text(errors="ignore", encoding="utf-8"))
    ents = {m.group(1): m.group(2) for m in re.finditer(r"#(\d+)\s*=\s*(.*?);(?=\s*#\d+\s*=|\s*ENDSEC)", flat)}
    out = set()
    for body in ents.values():
        for m in re.finditer(r"GLOBAL_UNIT_ASSIGNED_CONTEXT\s*\(\s*\(([^)]*)\)", body):
            for ref in re.findall(r"#(\d+)", m.group(1)):
                d = ents.get(ref, "")
                if "LENGTH_UNIT" in d:
                    out.add(re.sub(r"#\d+", "#", d.replace(" ", "")))
    return out


def read_coordinate_systems(step: str | Path, nodes: list[dict], mm_per_unit: float | None
                            ) -> tuple[list[CoordinateSystem], str]:
    """Named coordinate systems placed at every instance of their product (global, mm), and a note on what was
    read. ``nodes`` is the node list of ``read_step``."""
    try:
        from OCP.IFSelect import IFSelect_RetDone
        from OCP.STEPControl import STEPControl_Reader
        from OCP.StepGeom import StepGeom_Axis2Placement3d
        from OCP.StepRepr import (StepRepr_Representation, StepRepr_RepresentationRelationshipWithTransformation,
                                  StepRepr_ShapeRepresentationRelationship)
        from OCP.StepShape import StepShape_ShapeDefinitionRepresentation
        from OCP.StepBasic import StepBasic_Product
    except ImportError as exc:  # pragma: no cover - an OCP build without the STEP entity classes
        return [], f"coordinate systems not read: OCP lacks the STEP entity classes ({exc})"
    from suspkin.cad.step import _quiet

    r = STEPControl_Reader()
    with _quiet():
        if r.ReadFile(str(step)) != IFSelect_RetDone:
            return [], "coordinate systems not read: the STEP entity model could not be loaded"
    model = r.StepModel()
    num = _Numbers(model)
    named: dict[int, list[Any]] = {}          # representation number -> named placements
    rep_product: dict[int, str] = {}
    links: list[tuple[int, int]] = []
    n_products: dict[str, int] = {}
    for i, e in enumerate(num.keep, start=1):
        if isinstance(e, StepRepr_Representation):
            items = e.Items()
            for k in range(1, items.Length() + 1):
                it = items.Value(k)
                if isinstance(it, StepGeom_Axis2Placement3d):
                    nm = it.Name().ToCString().strip()
                    if nm:
                        named.setdefault(i, []).append((num(it), nm, it))
        elif isinstance(e, StepBasic_Product):
            pname = e.Name().ToCString()
            n_products[pname] = n_products.get(pname, 0) + 1
        elif isinstance(e, StepShape_ShapeDefinitionRepresentation):
            pn = _product_name(e)
            if pn is not None:
                rep_product[num(e.UsedRepresentation())] = pn
        elif isinstance(e, StepRepr_ShapeRepresentationRelationship) and \
                not isinstance(e, StepRepr_RepresentationRelationshipWithTransformation):
            links.append((num(e.Rep1()), num(e.Rep2())))
    if not named:
        return [], "no named coordinate system (AXIS2_PLACEMENT_3D item with a name) in the file"
    if mm_per_unit is None:
        return [], "named coordinate systems found but not placed: the file's length unit is not recognised"
    units = _length_units(step)
    if len(units) > 1:
        return [], ("named coordinate systems found but not placed: the file mixes length units "
                    f"({', '.join(sorted(units))}) and the csys reader scales by one file unit")
    for _ in range(len(links) + 1):            # propagate product names across representation relationships
        changed = False
        for a, b in links:
            for x, y in ((a, b), (b, a)):
                if x in rep_product and y not in rep_product:
                    rep_product[y] = rep_product[x]
                    changed = True
        if not changed:
            break
    occ: dict[tuple, int] = {}
    placed: dict[str, list[tuple[str, int, np.ndarray]]] = {}
    for n in nodes:
        occ[n["path"]] = occ.get(n["path"], 0) + 1
        placed.setdefault(n["part"], []).append(("/".join(n["path"]), occ[n["path"]], n["placement"]))
    out: list[CoordinateSystem] = []
    unplaced = []
    for rep, lst in named.items():
        prod = rep_product.get(rep)
        for num, nm, ax in lst:
            o = mm_per_unit * _vec(ax.Location().Coordinates())
            z = _vec(ax.Axis().DirectionRatios()) if ax.HasAxis() else np.array([0.0, 0.0, 1.0])
            z = z / np.linalg.norm(z)
            x = _vec(ax.RefDirection().DirectionRatios()) if ax.HasRefDirection() else (
                np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0]))
            x = x - (x @ z) * z
            x = x / np.linalg.norm(x)
            A = np.vstack([x, np.cross(z, x), z])
            if prod is not None and n_products.get(prod, 0) > 1:
                unplaced.append(f"{nm} (product name {prod!r} is shared by {n_products[prod]} products: not guessed)")
                continue
            where = placed.get(prod or "", [])
            if not where:
                unplaced.append(f"{nm} (product {prod!r})")
                continue
            for path, k, T in where:
                out.append(CoordinateSystem(nm, path, k, prod or "", T[:3, :3] @ o + T[:3, 3], A @ T[:3, :3].T, num,
                                            np.asarray(T, float).copy()))
    note = f"{len(out)} named coordinate system placement(s) read from the STEP entity model"
    if unplaced:
        note += "; not placed: " + ", ".join(unplaced)
    return out, note
