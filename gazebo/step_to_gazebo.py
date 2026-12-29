#!/usr/bin/env python3
"""Convert the SolidWorks STEP export of the pendulum into Gazebo meshes.

Reads the STEP assembly (names, colours, placements), sorts every part into the three rigid
bodies of the model (base, arm, pendulum), finds the two joint axes from the shafts, moves
everything into the Gazebo frames (z up, arm along +x, pendulum hanging) and writes one binary
GLB (binary glTF, SolidWorks colours) per body into gazebo/models/rotary_pendulum/meshes/, plus meshes.json, which
codegen.py reads to put the meshes into model.sdf. Only the LOOK comes from CAD: masses,
inertias and joint positions stay those of sim/rip_sim/params.py. The CAD mass properties are
printed for comparison (the STEP file has no materials, so densities are assumptions).

Needs cadquery-ocp (pip install -r gazebo/requirements-cad.txt into the repo .venv).

Usage
  .venv/bin/python gazebo/step_to_gazebo.py Minhve3D/Minhvelap3D.STEP
  .venv/bin/python sim/01_verify_design.py --write-headers      # regenerate model.sdf
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

try:
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.collections import Sequence_TDF_Label
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_ColorTool, XCAFDoc_ColorType, XCAFDoc_DocumentTool
except ImportError as e:  # pragma: no cover
    sys.exit(f"{e}\ninstall the CAD reader: .venv/bin/python -m pip install -r gazebo/requirements-cad.txt")

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "gazebo/models/rotary_pendulum/meshes"

# --- which part moves with which body: substrings of "assembly/part" names, first match wins.
# Everything not listed is the fixed base. Edit these when the CAD tree changes.
RULES = [
    ("pendulum", ["laprapcum1/", "Khoigiatrong", "Truc8mms2", "laprapcum2/Phegai", "ISO 4762 M3 x 20"]),
    ("arm", ["/Arm", "laprapcum2/", "GT2Puly40", "truc8cum4", "Laprapcum4/Phegai",
             "Laprapcum4/socket head cap screw_iso_ISO 4762 M2", "Laprapcum4/hex thin nut"]),
]
MAIN_SHAFT = "truc8cum4"   # its cylinder gives the main (arm) axis
PIVOT_SHAFT = "Truc8mms2"  # its cylinder gives the pendulum axis
PENDULUM_ROD = "conlac"    # its centre of mass locates the pivot along the pendulum axis

# assumed densities [kg/m^3] for the mass-property comparison only (STEP carries no material)
# With aluminium rod + weight block the pendulum gives mp, lp, Jp0 within 1 % of thesis Table 3.15.
DENSITY_RULES = [(["screw", "nut", "Phegai", "truc", "Truc", "F688"], 7850.0),  # steel
                 (["conlac", "Khoigiatrong"], 2700.0)]                         # aluminium
DENSITY_DEFAULT = 1240.0  # PLA, 3D printed parts
# parts on the pendulum axis: they rotate with the pendulum but do not change mp*lp; Table 3.15
# is the pendulum alone (rod, weight block, its screw), so they are left out of the comparison
ON_PIVOT_AXIS = [PIVOT_SHAFT, "Phegai"]

LIN_DEFLECTION = 0.25  # mm, tessellation chord error
ANG_DEFLECTION = 0.5   # rad
DETAILED_FACES = 1000  # parts with more faces (vendor models: motor, encoders) get a coarser mesh
LIN_DEFLECTION_DETAILED = 0.6
ANG_DEFLECTION_DETAILED = 0.9


# ----------------------------------------------------------------------------- STEP reading
def read_step(path: Path):
    doc = TDocStd_Document(TCollection_ExtendedString("step"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        sys.exit(f"cannot read {path}")
    reader.Transfer(doc)
    return doc


def _name(label) -> str:
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else "?"


def _label_color(label):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if XCAFDoc_ColorTool.GetColor_s(label, t, c):
            return (c.Red(), c.Green(), c.Blue())
    return None


def leaf_parts(doc):
    """Yield (path, prototype shape, instance location, part colour, colour tool) for every leaf part."""
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def walk(label, path, loc, inherited):
        if st.IsReference_s(label):
            ref = TDF_Label()
            st.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(st.GetLocation_s(label))
            col = _label_color(label) or _label_color(ref) or inherited
            label = ref
        else:
            col = _label_color(label) or inherited
        path = f"{path}/{_name(label)}" if path else _name(label)
        kids = Sequence_TDF_Label()
        st.GetComponents_s(label, kids, False)
        if kids.Length() == 0:
            yield path, st.GetShape_s(label), loc, col, ct
        for i in range(1, kids.Length() + 1):
            yield from walk(kids.Value(i), path, loc, col)

    free = Sequence_TDF_Label()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        yield from walk(free.Value(i), "", TopLoc_Location(), None)


def body_of(path: str) -> str:
    for body, keys in RULES:
        if any(k in path for k in keys):
            return body
    return "base"


def density_of(path: str) -> float:
    leaf = path.rsplit("/", 1)[-1]
    for keys, rho in DENSITY_RULES:
        if any(k in leaf for k in keys):
            return rho
    return DENSITY_DEFAULT


def trsf_matrix(loc: TopLoc_Location) -> np.ndarray:
    t = loc.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


def largest_cylinder_axis(shape, loc):
    """(point, direction) of the largest cylindrical face of a part, in assembly coordinates [mm]."""
    best, best_area = None, -1.0
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        surf = BRepAdaptor_Surface(face)
        if surf.GetType() == GeomAbs_Cylinder:
            props = GProp_GProps()
            BRepGProp.SurfaceProperties_s(face, props)
            if props.Mass() > best_area:
                ax = surf.Cylinder().Axis()
                best_area = props.Mass()
                best = (np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()]),
                        np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()]))
        exp.Next()
    if best is None:
        sys.exit("no cylindrical face found on a shaft part")
    m = trsf_matrix(loc)
    return m[:3, :3] @ best[0] + m[:3, 3], m[:3, :3] @ best[1]


def tessellate(shape, loc, part_color, ct):
    """Triangulated faces of a part: list of (rgb, nodes (n,3) mm, normals (n,3), triangles (m,3)),
    in assembly coordinates. Each face keeps its own vertices: smooth inside a face, sharp edges."""
    n_faces, exp = 0, TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        n_faces += 1
        exp.Next()
    if n_faces > DETAILED_FACES:
        BRepMesh_IncrementalMesh(shape, LIN_DEFLECTION_DETAILED, False, ANG_DEFLECTION_DETAILED, True)
    else:
        BRepMesh_IncrementalMesh(shape, LIN_DEFLECTION, False, ANG_DEFLECTION, True)
    inst = trsf_matrix(loc)
    out = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        floc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, floc)
        if tri is not None and tri.NbTriangles() > 0:
            c = Quantity_Color()
            col = part_color
            if ct.GetColor(face, XCAFDoc_ColorType.XCAFDoc_ColorSurf, c) or \
                    ct.GetColor(face, XCAFDoc_ColorType.XCAFDoc_ColorGen, c):
                col = (c.Red(), c.Green(), c.Blue())
            col = col or (0.7, 0.7, 0.7)
            if not tri.HasNormals():
                tri.ComputeNormals()
            m = inst @ trsf_matrix(floc)
            n_nodes = tri.NbNodes()
            nodes = np.array([[q.X(), q.Y(), q.Z()] for q in (tri.Node(i) for i in range(1, n_nodes + 1))])
            normals = np.array([[q.X(), q.Y(), q.Z()] for q in (tri.Normal(i) for i in range(1, n_nodes + 1))])
            idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
            nodes = nodes @ m[:3, :3].T + m[:3, 3]
            normals = normals @ m[:3, :3].T
            if face.Orientation() == TopAbs_REVERSED:
                idx, normals = idx[:, [0, 2, 1]], -normals
            out.append((col, nodes, normals, idx))
        exp.Next()
    return out


def merge_colors(weights: dict, tol: float = 0.04) -> dict:
    """Map every colour to a representative: colours closer than tol (per channel) are merged,
    the most used colour of a cluster wins."""
    reps, mapping = [], {}
    for col, _w in sorted(weights.items(), key=lambda kv: -kv[1]):
        for r in reps:
            if max(abs(a - b) for a, b in zip(col, r)) < tol:
                mapping[col] = r
                break
        else:
            reps.append(col)
            mapping[col] = col
    return mapping


def write_glb(path: Path, prims):
    """Binary glTF 2.0: one mesh, one primitive per colour.
    prims: list of (rgb, positions (n,3) m, normals (n,3), indices (m,) )."""
    blob, views, accessors, materials, primitives = bytearray(), [], [], [], []

    def view(data: bytes, target: int) -> int:
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target})
        blob.extend(data)
        blob.extend(b"\0" * (-len(blob) % 4))
        return len(views) - 1

    for k, (rgb, pos, nrm, idx) in enumerate(prims):
        pos, nrm, idx = pos.astype("<f4"), nrm.astype("<f4"), idx.astype("<u4")
        accessors.append({"bufferView": view(pos.tobytes(), 34962), "componentType": 5126, "count": len(pos),
                          "type": "VEC3", "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
        accessors.append({"bufferView": view(nrm.tobytes(), 34962), "componentType": 5126, "count": len(nrm),
                          "type": "VEC3"})
        accessors.append({"bufferView": view(idx.tobytes(), 34963), "componentType": 5125, "count": len(idx),
                          "type": "SCALAR"})
        materials.append({"name": "#%02x%02x%02x" % tuple(int(round(c * 255)) for c in rgb),
                          "pbrMetallicRoughness": {"baseColorFactor": [*rgb, 1.0], "metallicFactor": 0.0,
                                                   "roughnessFactor": 0.6}})
        primitives.append({"attributes": {"POSITION": 3 * k, "NORMAL": 3 * k + 1}, "indices": 3 * k + 2,
                           "material": k})
    gltf = {"asset": {"version": "2.0", "generator": "gazebo/step_to_gazebo.py"}, "scene": 0,
            "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0, "name": path.stem}],
            "meshes": [{"name": path.stem, "primitives": primitives}], "materials": materials,
            "accessors": accessors, "bufferViews": views, "buffers": [{"byteLength": len(blob)}]}
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + bytes(blob))


# ----------------------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step", type=Path)
    args = ap.parse_args()

    print(f"reading {args.step} ...")
    doc = read_step(args.step)
    parts = list(leaf_parts(doc))
    print(f"{len(parts)} parts")

    # ---- joint axes from the shafts, frame of the Gazebo model
    main = next(p for p in parts if MAIN_SHAFT in p[0])
    pivot = next(p for p in parts if PIVOT_SHAFT in p[0])
    rod = next(p for p in parts if PENDULUM_ROD in p[0].rsplit("/", 1)[-1])
    a0, up = largest_cylinder_axis(main[1], main[2])
    p0, px = largest_cylinder_axis(pivot[1], pivot[2])
    up /= np.linalg.norm(up)
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(rod[1].Moved(rod[2]), props)
    rc = props.CentreOfMass()
    rod_com = np.array([rc.X(), rc.Y(), rc.Z()])
    if np.dot(rod_com - p0, up) > 0:  # the pendulum hangs below its pivot: up points away from it
        up = -up
    # pivot point: the rod's centre of mass projected on the pendulum axis
    px /= np.linalg.norm(px)
    pivot_pt = p0 + np.dot(rod_com - p0, px) * px
    # arm direction: from the main axis to the pivot, horizontal
    foot = a0 + np.dot(pivot_pt - a0, up) * up
    ex = pivot_pt - foot
    lr_cad = np.linalg.norm(ex)
    ex /= lr_cad
    ey = np.cross(up, ex)
    R = np.vstack([ex, ey, up])  # rows: Gazebo axes in CAD coordinates

    # ---- tessellate and sort
    faces = defaultdict(list)   # body -> [(rgb, nodes, normals, idx)]
    mass = defaultdict(lambda: {"parts": []})
    for path, shape, loc, col, ct in parts:
        body = body_of(path)
        faces[body] += tessellate(shape, loc, col, ct)
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape.Moved(loc), g)
        mass[body]["parts"].append((path, g, density_of(path)))

    # model origin: main axis at the lowest point of the base
    base_nodes = np.concatenate([f[1] for f in faces["base"]])
    origin = foot + np.min((base_nodes - foot) @ up) * up

    def to_model(p):  # CAD mm -> Gazebo model frame m
        return ((p - origin) @ R.T) * 1e-3

    pivot_m = to_model(pivot_pt)
    h = float(pivot_m[2])
    link_origin = {"base": np.zeros(3), "arm": np.array([0.0, 0.0, h]), "pendulum": pivot_m}

    # ---- one GLB per body, one primitive per (merged) colour
    weights = defaultdict(int)
    for fl in faces.values():
        for col, _n, _nn, idx in fl:
            weights[col] += len(idx)
    cmap = merge_colors(weights)
    OUT.mkdir(parents=True, exist_ok=True)
    for old in list(OUT.glob("*.stl")) + list(OUT.glob("*.glb")):
        old.unlink()
    visuals, total = [], 0
    for body in ("base", "arm", "pendulum"):
        groups = defaultdict(lambda: ([], [], [], [0]))
        for col, nodes, normals, idx in faces[body]:
            P, N, I, off = groups[cmap[col]]
            P.append(to_model(nodes) - link_origin[body])
            N.append(normals @ R.T)
            I.append(idx.reshape(-1) + off[0])
            off[0] += len(nodes)
        prims = [(rgb, np.concatenate(P), np.concatenate(N), np.concatenate(I))
                 for rgb, (P, N, I, _o) in sorted(groups.items())]
        name = f"{body}.glb"
        write_glb(OUT / name, prims)
        total += (OUT / name).stat().st_size
        visuals.append({"body": body, "file": name, "colors": len(prims),
                        "triangles": int(sum(len(p[3]) for p in prims) // 3)})
    meta = {"source": args.step.name, "pivot_height": round(h, 6), "lr_cad": round(lr_cad * 1e-3, 6),
            "visuals": visuals}
    (OUT / "meshes.json").write_text(json.dumps(meta, indent=1) + "\n")

    print(f"\nframes: up = CAD {np.round(up, 4)}, arm = CAD {np.round(ex, 4)}")
    print(f"pivot height above the base {h * 1e3:.1f} mm, CAD Lr = {lr_cad:.2f} mm")
    print(f"{len(visuals)} meshes, {sum(v['triangles'] for v in visuals)} triangles, "
          f"{len(set(cmap.values()))} colours, {total / 1e6:.1f} MB")
    for body in ("base", "arm", "pendulum"):
        names = sorted({p.rsplit('/', 1)[-1] for p, _g, _r in mass[body]["parts"]})
        print(f"  {body:8s} {len(mass[body]['parts']):3d} parts: {', '.join(names)}")

    # ---- mass properties (assumed densities) in Gazebo frames, for comparison with params.py
    def body_props(body, about, skip=()):
        m, mc, J = 0.0, np.zeros(3), np.zeros((3, 3))
        for path, g, rho in mass[body]["parts"]:
            if any(k in path for k in skip):
                continue
            mi = g.Mass() * 1e-9 * rho                         # mm^3 -> m^3
            c = g.CentreOfMass()
            ci = to_model(np.array([c.X(), c.Y(), c.Z()]))
            Im = g.MatrixOfInertia()                          # about the part COM, CAD axes, per unit density
            Ic = np.array([[Im.Value(i + 1, j + 1) for j in range(3)] for i in range(3)]) * 1e-15 * rho
            Ic = R @ Ic @ R.T
            d = ci - about
            J += Ic + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
            m += mi
            mc += mi * ci
        return m, mc / max(m, 1e-12), J

    m_p, c_p, J_p = body_props("pendulum", pivot_m, skip=ON_PIVOT_AXIS)
    m_a, _c_a, J_a = body_props("arm", np.zeros(3))
    lp = float(np.dot(pivot_m - c_p, [0, 0, 1]))
    print("\nmass properties from CAD (ASSUMED densities, the STEP has no materials:")
    print("  steel 7850 for shafts/screws/bearings, aluminium 2700 for rod + weight block, PLA 1240 otherwise)")
    print(f"  pendulum (without its shaft): mp = {m_p:.4f} kg, lp = {lp * 1e3:.1f} mm, "
          f"Jp0 = {J_p[0, 0]:.3e} kg m^2 about the pivot")
    print(f"  arm (rotating, without pendulum): Jr = {J_a[2, 2]:.3e} kg m^2 about the main axis "
          "(params Jr also holds the motor rotor seen through the 1:38 drive)")
    meta["cad_mass_properties"] = {"assumed_density": "steel 7850, aluminium rod+block 2700, other PLA 1240",
                                   "mp": round(m_p, 5), "lp": round(lp, 5), "Jp0": float(f"{J_p[0, 0]:.4e}"),
                                   "Jr": float(f"{J_a[2, 2]:.4e}")}
    (OUT / "meshes.json").write_text(json.dumps(meta, indent=1) + "\n")
    print(f"\nwrote {OUT.relative_to(ROOT)}/ ; now run: .venv/bin/python sim/01_verify_design.py --write-headers")
    return 0


if __name__ == "__main__":
    sys.exit(main())
