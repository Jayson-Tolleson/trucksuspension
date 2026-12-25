import argparse
import gzip
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections import Counter, defaultdict
from pathlib import Path

import cadquery as cq
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import (
    GeomAbs_BezierSurface,
    GeomAbs_BSplineSurface,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_OffsetSurface,
    GeomAbs_OtherSurface,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_SurfaceOfExtrusion,
    GeomAbs_SurfaceOfRevolution,
    GeomAbs_Torus,
)
from OCP.gp import gp_Quaternion, gp_Trsf
from OCP.Interface import Interface_Static
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_Location, XCAFDoc_ShapeTool

SURF_NAMES = {
    GeomAbs_Plane: "plane",
    GeomAbs_Cylinder: "cylinder",
    GeomAbs_Cone: "cone",
    GeomAbs_Sphere: "sphere",
    GeomAbs_Torus: "torus",
    GeomAbs_BezierSurface: "bezier",
    GeomAbs_BSplineSurface: "bspline",
    GeomAbs_SurfaceOfRevolution: "revolution",
    GeomAbs_SurfaceOfExtrusion: "extrusion",
    GeomAbs_OffsetSurface: "offset",
    GeomAbs_OtherSurface: "other",
}

SLIM_MAX_CYLINDERS = 8
SLIM_MAX_PLANES = 5


def r3(x):
    return round(float(x), 3)


def r6(x):
    return round(float(x), 6)


def slugify(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "_", name.strip())
    return cleaned.strip("_") or "part"


def find_freecad_cmd(explicit: str = "") -> str:
    candidates = [
        explicit,
        shutil.which("freecadcmd"),
        shutil.which("FreeCADCmd"),
        "/usr/bin/freecadcmd",
        "/usr/local/bin/freecadcmd",
        "/Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd",
    ]
    for c in candidates:
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    raise RuntimeError(
        "Could not find freecadcmd. Pass --freecad-cmd /path/to/freecadcmd or set FREECAD_CMD."
    )


def convert_fcstd_to_step(
    fcstd_path: Path,
    step_out: Path,
    freecad_cmd: str,
    recompute: bool = False,
) -> Path:
    step_out.parent.mkdir(parents=True, exist_ok=True)
    script = f"""
import FreeCAD
import Import

doc = FreeCAD.openDocument({str(fcstd_path)!r})
if {recompute!r}:
    doc.recompute()

# Prefer top-level objects (Parts, Bodies, Links, Compounds) so hierarchy isn't doubled.
roots = [
    o for o in doc.Objects
    if not getattr(o, "InList", None)
    or all(getattr(p, "TypeId", "") in ("App::DocumentObjectGroup", "App::Part") for p in o.InList)
]
objs = [
    o for o in (roots or doc.Objects)
    if getattr(o, "ViewObject", None) is None or o.ViewObject.Visibility
]
if not objs:
    objs = [o for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()]

# Ensure AP214 scheme if the preference key exists in this FreeCAD build.
try:
    grp = FreeCAD.ParamGet("User parameter:BaseApp/Preferences/Mod/Import/hSTEP")
    grp.SetInt("ReadSTEPScheme", 0)
    pgrp = FreeCAD.ParamGet("User parameter:BaseApp/Preferences/Mod/Part/STEP")
    pgrp.SetInt("Scheme", 0)
except Exception:
    pass

Import.export(objs, {str(step_out)!r})
FreeCAD.closeDocument(doc.Name)
"""
    with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False) as tf:
        tf.write(script)
        script_path = Path(tf.name)

    try:
        subprocess.run([freecad_cmd, str(script_path)], check=True)
    finally:
        script_path.unlink(missing_ok=True)

    if not step_out.is_file() or step_out.stat().st_size == 0:
        raise RuntimeError(f"freecadcmd did not produce a valid STEP file: {step_out}")
    return step_out


def write_brep(shape: cq.Shape, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ok = BRepTools.Write_s(shape.wrapped, str(out_path))
    if not ok:
        raise RuntimeError(f"Failed to write BREP cache: {out_path}")


def read_brep(brep_path: Path) -> cq.Shape:
    shape = TopoDS_Shape()
    builder = BRep_Builder()
    ok = BRepTools.Read_s(shape, str(brep_path), builder)
    if not ok or shape.IsNull():
        raise RuntimeError(f"Failed to read BREP cache: {brep_path}")
    return cq.Shape.cast(shape)


def unify_shape(shape: cq.Shape) -> cq.Shape:
    unifier = ShapeUpgrade_UnifySameDomain(shape.wrapped, True, True, True)
    unifier.Build()
    unified = unifier.Shape()
    return cq.Shape.cast(unified) if not unified.IsNull() else shape


def _load_xcaf(step_path: str):
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    status = reader.ReadFile(step_path)
    if status != 1:
        raise RuntimeError(f"Failed to read STEP file: {step_path} (status={status})")
    reader.Transfer(doc)
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    return doc, shape_tool


def _label_name(label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        val = attr.Get().ToExtString()
        if val:
            return val
    return "<unnamed>"


def _label_entry_tag(label: TDF_Label) -> str:
    try:
        s = TCollection_AsciiString()
        TDF_Tool.Entry_s(label, s)
        val = s.ToCString()
        if val:
            return val
    except Exception:
        pass
    return str(label.Tag())


def _component_location(comp_label) -> TopLoc_Location:
    loc_attr = XCAFDoc_Location()
    if comp_label.FindAttribute(XCAFDoc_Location.GetID_s(), loc_attr):
        return loc_attr.Get()

    loc = TopLoc_Location()
    if hasattr(XCAFDoc_ShapeTool, "GetLocation_s"):
        try:
            if XCAFDoc_ShapeTool.GetLocation_s(comp_label, loc):
                return loc
        except TypeError:
            pass
    return TopLoc_Location()


def serialize_trsf(trsf: gp_Trsf) -> dict:
    t = trsf.TranslationPart()
    q: gp_Quaternion = trsf.GetRotation()
    matrix_3x4 = [
        [r6(trsf.Value(row, col)) for col in range(1, 5)]
        for row in range(1, 4)
    ]
    return {
        "is_identity": trsf.Form() == 0,
        "scale": r6(trsf.ScaleFactor()),
        "translation_mm": [r3(t.X()), r3(t.Y()), r3(t.Z())],
        "quaternion_xyzw": [r6(q.X()), r6(q.Y()), r6(q.Z()), r6(q.W())],
        "matrix_3x4": matrix_3x4,
    }


def trsf_from_matrix_3x4(m: list[list[float]]) -> gp_Trsf:
    if len(m) != 3 or any(len(row) != 4 for row in m):
        raise ValueError(f"Expected 3x4 matrix, got: {m}")
    trsf = gp_Trsf()
    trsf.SetValues(
        m[0][0], m[0][1], m[0][2], m[0][3],
        m[1][0], m[1][1], m[1][2], m[1][3],
        m[2][0], m[2][1], m[2][2], m[2][3],
    )
    return trsf


def get_assembly_manifest(step_path: str):
    """Walk XCAF assembly tree and deduplicate repeated part references by definition."""
    _, shape_tool = _load_xcaf(step_path)
    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)

    definitions = {}
    instances = []

    def get_or_register_def(def_label: TDF_Label, name: str, shape):
        key = _label_entry_tag(def_label)
        if key not in definitions:
            solids = []
            exp = TopExp_Explorer(shape, TopAbs_SOLID)
            while exp.More():
                solids.append(exp.Current())
                exp.Next()

            def_id = len(definitions)
            definitions[key] = {
                "def_id": def_id,
                "def_key": key,
                "name": name,
                "solid_count": len(solids),
                "shape": shape,
                "instance_ids": [],
                "cache_brep": None,
                "analysis": None,
            }
        return definitions[key]

    def walk(label: TDF_Label, depth: int, loc: TopLoc_Location, path: list[str]):
        name = _label_name(label)
        cur_path = path + [name]
        comps = TDF_LabelSequence()
        has_comps = shape_tool.GetComponents_s(label, comps) and comps.Length() > 0

        if has_comps:
            for i in range(1, comps.Length() + 1):
                comp = comps.Value(i)
                comp_loc = loc.Multiplied(_component_location(comp))
                ref_lbl = TDF_Label()
                if shape_tool.GetReferredShape_s(comp, ref_lbl):
                    walk(ref_lbl, depth + 1, comp_loc, cur_path)
                else:
                    walk(comp, depth + 1, comp_loc, cur_path)
        else:
            shape = shape_tool.GetShape_s(label)
            if shape.IsNull():
                return

            defn = get_or_register_def(label, name, shape)
            inst_id = len(instances)
            trsf = loc.Transformation()
            instances.append(
                {
                    "instance_id": inst_id,
                    "def_id": defn["def_id"],
                    "def_key": defn["def_key"],
                    "depth": depth,
                    "name": name,
                    "path": " / ".join(cur_path),
                    "transform": serialize_trsf(trsf),
                }
            )
            defn["instance_ids"].append(inst_id)

    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), 0, TopLoc_Location(), [])

    if not definitions:
        wp = cq.importers.importStep(step_path)
        solids = wp.solids().vals()
        for idx, s in enumerate(solids):
            key = f"flat_solid_{idx}"
            def_id = len(definitions)
            definitions[key] = {
                "def_id": def_id,
                "def_key": key,
                "name": f"solid_{idx}",
                "solid_count": 1,
                "shape": s.wrapped,
                "instance_ids": [idx],
                "cache_brep": None,
                "analysis": None,
            }
            instances.append(
                {
                    "instance_id": idx,
                    "def_id": def_id,
                    "def_key": key,
                    "depth": 0,
                    "name": f"solid_{idx}",
                    "path": f"flat / solid_{idx}",
                    "transform": serialize_trsf(gp_Trsf()),
                }
            )

    def_list = sorted(definitions.values(), key=lambda d: d["def_id"])
    return def_list, instances


def get_definition_shape(defn: dict, unify_faces: bool = False) -> cq.Shape:
    shape = defn["shape"]
    solids = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solids.append(cq.Shape.cast(exp.Current()))
        exp.Next()
    if solids:
        out = solids[0] if len(solids) == 1 else cq.Compound.makeCompound(solids)
    else:
        shells = []
        exp = TopExp_Explorer(shape, TopAbs_SHELL)
        while exp.More():
            shells.append(cq.Shape.cast(exp.Current()))
            exp.Next()
        out = shells[0] if len(shells) == 1 else (
            cq.Compound.makeCompound(shells) if shells else cq.Shape.cast(shape)
        )

    return unify_shape(out) if unify_faces else out


def analyze_shape(shape: cq.Shape) -> dict:
    type_counts = Counter()
    cyl_buckets = defaultdict(lambda: {"count": 0, "axes": Counter(), "sample_locs": []})
    plane_buckets = defaultdict(lambda: {"count": 0, "area": 0.0, "offsets": []})
    cone_buckets = Counter()
    torus_buckets = Counter()
    sphere_buckets = Counter()
    errors = Counter()

    faces = shape.Faces()
    for f in faces:
        try:
            adapt = BRepAdaptor_Surface(f.wrapped)
            st = adapt.GetType()
            sname = SURF_NAMES.get(st, f"enum_{int(st)}")
            type_counts[sname] += 1

            if st == GeomAbs_Cylinder:
                cyl = adapt.Cylinder()
                dia = round(cyl.Radius() * 2.0, 2)
                d = cyl.Axis().Direction()
                loc = cyl.Location()
                ax_key = f"({round(abs(d.X()),2)},{round(abs(d.Y()),2)},{round(abs(d.Z()),2)})"
                b = cyl_buckets[dia]
                b["count"] += 1
                b["axes"][ax_key] += 1
                if len(b["sample_locs"]) < 6:
                    b["sample_locs"].append([r3(loc.X()), r3(loc.Y()), r3(loc.Z())])

            elif st == GeomAbs_Plane:
                pln = adapt.Plane()
                n = pln.Axis().Direction()
                loc = pln.Location()
                nkey = f"({round(n.X(),2)},{round(n.Y(),2)},{round(n.Z(),2)})"
                offset = round(n.X() * loc.X() + n.Y() * loc.Y() + n.Z() * loc.Z(), 1)
                pb = plane_buckets[nkey]
                pb["count"] += 1
                pb["area"] += f.Area()
                if len(pb["offsets"]) < 10 and offset not in pb["offsets"]:
                    pb["offsets"].append(offset)

            elif st == GeomAbs_Cone:
                cone = adapt.Cone()
                key = f"r={round(cone.RefRadius(),1)},ang={round(math.degrees(cone.SemiAngle()),1)}"
                cone_buckets[key] += 1

            elif st == GeomAbs_Torus:
                tor = adapt.Torus()
                key = f"R={round(tor.MajorRadius(),1)},r={round(tor.MinorRadius(),1)}"
                torus_buckets[key] += 1

            elif st == GeomAbs_Sphere:
                sph = adapt.Sphere()
                sphere_buckets[f"dia={round(sph.Radius()*2,1)}"] += 1

        except Exception as exc:
            errors[type(exc).__name__] += 1

    top_cyls = [
        {
            "dia_mm": dia,
            "count": info["count"],
            "main_axis": info["axes"].most_common(1)[0][0] if info["axes"] else "",
            "sample_locs": info["sample_locs"][:4],
        }
        for dia, info in sorted(cyl_buckets.items(), key=lambda kv: (-kv[1]["count"], -kv[0]))[:25]
    ]

    top_planes = [
        {
            "normal": nkey,
            "count": info["count"],
            "area_cm2": round(info["area"] / 100.0, 2),
            "sample_offsets_mm": sorted(info["offsets"])[:8],
        }
        for nkey, info in sorted(plane_buckets.items(), key=lambda kv: -kv[1]["area"])[:12]
    ]

    bb = shape.BoundingBox()
    try:
        vol_cm3 = round(shape.Volume() / 1000.0, 3)
    except Exception:
        vol_cm3 = None

    try:
        c = shape.Center()
        center_mm = [r3(c.x), r3(c.y), r3(c.z)]
    except Exception:
        center_mm = None

    return {
        "face_count": len(faces),
        "volume_cm3": vol_cm3,
        "center_mm": center_mm,
        "surface_types": dict(type_counts),
        "error_types": dict(errors),
        "bbox_mm": {
            "x": [r3(bb.xmin), r3(bb.xmax), r3(bb.xlen)],
            "y": [r3(bb.ymin), r3(bb.ymax), r3(bb.ylen)],
            "z": [r3(bb.zmin), r3(bb.zmax), r3(bb.zlen)],
        },
        "top_cylinders": top_cyls,
        "top_planes": top_planes,
        "top_cones": dict(cone_buckets.most_common(10)),
        "top_tori": dict(torus_buckets.most_common(10)),
        "top_spheres": dict(sphere_buckets.most_common(10)),
    }


def slim_analysis(
    info: dict,
    max_cylinders: int = SLIM_MAX_CYLINDERS,
    max_planes: int = SLIM_MAX_PLANES,
) -> dict:
    trimmed = dict(info)
    trimmed["top_cylinders"] = [
        {k: v for k, v in cyl.items() if k != "sample_locs"}
        for cyl in info.get("top_cylinders", [])[:max_cylinders]
    ]
    trimmed["top_planes"] = [
        {k: v for k, v in plane.items() if k != "sample_locs"}
        for plane in info.get("top_planes", [])[:max_planes]
    ]
    return trimmed


def serialize_manifest(source_path: str, definitions: list[dict], instances: list[dict]) -> dict:
    return {
        "file": source_path,
        "unique_definition_count": len(definitions),
        "instance_count": len(instances),
        "definitions": [
            {
                "def_id": d["def_id"],
                "def_key": d["def_key"],
                "name": d["name"],
                "solid_count": d["solid_count"],
                "instance_count": len(d["instance_ids"]),
                "instance_ids": d["instance_ids"],
                "cache_brep": d["cache_brep"],
            }
            for d in definitions
        ],
        "instances": instances,
    }


def resolve_brep_path(cache_brep: str, manifest_path: Path, cache_dir: Path | None) -> Path:
    p = Path(cache_brep)
    if p.is_file():
        return p
    candidate = manifest_path.parent / p
    if candidate.is_file():
        return candidate
    if cache_dir is not None:
        candidate = cache_dir / p.name
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"Could not locate cached BREP: {cache_brep}")


def rebuild_assembly_from_manifest(
    manifest_payload: dict,
    manifest_path: Path,
    cache_dir: Path | None = None,
    only_def_ids: set[int] | None = None,
    in_memory_shapes: dict[int, cq.Shape] | None = None,
) -> cq.Assembly:
    definitions = {d["def_id"]: d for d in manifest_payload.get("definitions", [])}
    instances = manifest_payload.get("instances", [])

    base_cache: dict[int, cq.Shape] = {}
    for def_id, defn in definitions.items():
        if only_def_ids is not None and def_id not in only_def_ids:
            continue
        if in_memory_shapes and def_id in in_memory_shapes:
            base_cache[def_id] = in_memory_shapes[def_id]
            continue
        cache_brep = defn.get("cache_brep")
        if not cache_brep:
            continue
        brep_path = resolve_brep_path(cache_brep, manifest_path, cache_dir)
        base_cache[def_id] = read_brep(brep_path)

    assy = cq.Assembly(name=Path(manifest_payload.get("file", "assembly")).stem)
    placed_count = 0
    for inst in instances:
        def_id = inst["def_id"]
        if only_def_ids is not None and def_id not in only_def_ids:
            continue
        base_shape = base_cache.get(def_id)
        if base_shape is None:
            continue
        trsf_meta = inst.get("transform", {})
        matrix = trsf_meta.get("matrix_3x4")
        if matrix is None:
            continue

        # Place via cq.Location instead of BRepBuilderAPI_Transform so repeated parts share geometry
        loc = cq.Location(trsf_from_matrix_3x4(matrix))
        assy.add(
            cq.Workplane(obj=base_shape),
            name=f"{inst['instance_id']:03d}_{inst['name']}",
            loc=loc,
        )
        placed_count += 1

    print(f"Reassembled {placed_count} instances from {len(base_cache)} cached BREP definitions.")
    return assy


def export_ap214_step(assy: cq.Assembly, out_path: Path, keep_pcurves: bool = False) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    Interface_Static.SetIVal_s("write.surfacecurve.mode", 1 if keep_pcurves else 0)

    gzip_out = out_path.suffix.lower() == ".gz"
    if gzip_out:
        with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as tmp:
            tmp_path = Path(tmp.name)
        try:
            assy.save(str(tmp_path), exportType="STEP")
            with open(tmp_path, "rb") as src, gzip.open(out_path, "wb", compresslevel=6) as dst:
                shutil.copyfileobj(src, dst)
        finally:
            tmp_path.unlink(missing_ok=True)
    else:
        assy.save(str(out_path), exportType="STEP")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Compact STEP/.FCStd inspector: .brep cache, slim JSON report, AP214 instanced STEP output."
    )
    parser.add_argument(
        "step_file",
        nargs="?",
        default="~/Downloads/rebuild.step",
        help="Input STEP or FreeCAD .FCStd path",
    )
    parser.add_argument(
        "--freecad-cmd",
        default=os.environ.get("FREECAD_CMD", ""),
        help="Path to freecadcmd binary for .fcstd conversion (or set FREECAD_CMD)",
    )
    parser.add_argument(
        "--freecad-recompute",
        action="store_true",
        help="Recompute the FreeCAD document before exporting STEP (slower, riskier on complex assemblies)",
    )
    parser.add_argument(
        "--converted-step",
        default=None,
        help="Optional path to keep the intermediate STEP converted from .fcstd (default: temp file)",
    )
    parser.add_argument("--manifest-out", default="assembly_manifest.json", help="Manifest JSON output path")
    parser.add_argument("--dump-manifest", action="store_true", help="Write manifest and exit")

    target = parser.add_mutually_exclusive_group()
    target.add_argument("--def-id", type=int, default=None, help="Target one definition ID")
    target.add_argument("--instance-id", type=int, default=None, help="Target one instance ID")
    target.add_argument("--part-name", type=str, default=None, help="Case-insensitive substring match on part name")
    target.add_argument("--all", action="store_true", help="Target all deduplicated definitions")

    parser.add_argument("--no-cache", action="store_true", help="Skip writing deduplicated .brep cache files")
    parser.add_argument("--cache-dir", default="brep_cache", help="Directory for deduplicated .brep files")
    parser.add_argument("--unify-faces", action="store_true", help="Merge coplanar/collinear faces before caching/export")
    parser.add_argument("--keep-pcurves", action="store_true", help="Keep 2D UV pcurves in AP214 STEP export")
    parser.add_argument("--report-out", default="step_part_report.json", help="Analysis report JSON path")
    parser.add_argument("--slim-report", action="store_true", help="Drop sample_locs and cap cylinder/plane lists")
    parser.add_argument("--assembly-out", default=None, help="Export AP214 STEP (or .step.gz if ending in .gz)")
    parser.add_argument(
        "--assembly-scope",
        choices=["all", "selected"],
        default="all",
        help="Place all manifest instances or only the filtered selection",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    original_path = str(Path(args.step_file).expanduser())
    if not os.path.isfile(original_path):
        raise SystemExit(f"Input file not found: {original_path}")

    temp_step_dir: tempfile.TemporaryDirectory | None = None
    step_path = original_path

    try:
        input_path = Path(original_path)
        if input_path.suffix.lower() == ".fcstd":
            freecad_cmd = find_freecad_cmd(args.freecad_cmd)
            if args.converted_step:
                converted_path = Path(args.converted_step).expanduser()
            else:
                temp_step_dir = tempfile.TemporaryDirectory(prefix="fcstd_step_")
                converted_path = Path(temp_step_dir.name) / f"{input_path.stem}.step"

            print(f"Converting {input_path} -> {converted_path} via {freecad_cmd}...")
            try:
                step_path = str(
                    convert_fcstd_to_step(
                        fcstd_path=input_path,
                        step_out=converted_path,
                        freecad_cmd=freecad_cmd,
                        recompute=args.freecad_recompute,
                    )
                )
            except subprocess.CalledProcessError as exc:
                raise SystemExit(f"freecadcmd failed with exit code {exc.returncode}") from exc

        definitions, instances = get_assembly_manifest(step_path)
        cache_dir = Path(args.cache_dir).expanduser()

        selected_defs = []
        selected_instances = instances

        if args.def_id is not None:
            if args.def_id < 0 or args.def_id >= len(definitions):
                raise SystemExit(f"--def-id {args.def_id} out of range (0..{len(definitions) - 1})")
            selected_defs = [definitions[args.def_id]]
            selected_instances = [i for i in instances if i["def_id"] == args.def_id]
        elif args.instance_id is not None:
            if args.instance_id < 0 or args.instance_id >= len(instances):
                raise SystemExit(f"--instance-id {args.instance_id} out of range (0..{len(instances) - 1})")
            inst = instances[args.instance_id]
            selected_defs = [definitions[inst["def_id"]]]
            selected_instances = [inst]
        elif args.part_name:
            needle = args.part_name.lower()
            selected_defs = [d for d in definitions if needle in d["name"].lower()]
            if not selected_defs:
                raise SystemExit(f"No definition matched --part-name {args.part_name!r}")
            matched_ids = {d["def_id"] for d in selected_defs}
            selected_instances = [i for i in instances if i["def_id"] in matched_ids]
        elif args.all:
            selected_defs = definitions

        in_memory_shapes: dict[int, cq.Shape] = {}
        def_records = []

        if not args.dump_manifest and selected_defs:
            for d in selected_defs:
                base_shape = get_definition_shape(d, unify_faces=args.unify_faces)
                in_memory_shapes[d["def_id"]] = base_shape
                info = analyze_shape(base_shape)
                d["analysis"] = info

                if not args.no_cache:
                    fname = f"def_{d['def_id']:03d}_{slugify(d['name'])}.brep"
                    out_path = cache_dir / fname
                    write_brep(base_shape, out_path)
                    d["cache_brep"] = str(out_path)

                report_analysis = slim_analysis(info) if args.slim_report else info
                def_records.append(
                    {
                        "def_id": d["def_id"],
                        "def_key": d["def_key"],
                        "name": d["name"],
                        "solid_count": d["solid_count"],
                        "instance_count": len(d["instance_ids"]),
                        "instance_ids": d["instance_ids"],
                        "cache_brep": d["cache_brep"],
                        "analysis": report_analysis,
                    }
                )
                print(
                    f"Def [{d['def_id']:3d}] {d['name']} (x{len(d['instance_ids'])}, "
                    f"faces={info['face_count']}, vol_cm3={info['volume_cm3']})"
                )

        manifest_path = Path(args.manifest_out).expanduser()
        manifest_payload = serialize_manifest(original_path, definitions, instances)
        manifest_path.parent.mkdir(parents=True, exist_ok=True)
        manifest_path.write_text(json.dumps(manifest_payload, indent=2))
        print(f"Wrote manifest ({len(definitions)} defs, {len(instances)} instances) -> {manifest_path}")

        if args.dump_manifest or not selected_defs:
            for d in manifest_payload["definitions"]:
                print(f"DEF [{d['def_id']:3d}] {d['name']} (instances={d['instance_count']})")
            return

        report_path = Path(args.report_out).expanduser()
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report = {
            "file": original_path,
            "selected_definition_count": len(def_records),
            "definitions": def_records,
            "instances": selected_instances,
        }
        report_path.write_text(json.dumps(report, indent=2))
        print(f"Wrote report -> {report_path}")

        if args.assembly_out:
            only_defs = (
                {d["def_id"] for d in selected_defs}
                if args.assembly_scope == "selected"
                else None
            )
            assy = rebuild_assembly_from_manifest(
                manifest_payload,
                manifest_path=manifest_path,
                cache_dir=cache_dir,
                only_def_ids=only_defs,
                in_memory_shapes=in_memory_shapes,
            )
            assy_out = Path(args.assembly_out).expanduser()
            export_ap214_step(assy, assy_out, keep_pcurves=args.keep_pcurves)
            print(f"Wrote AP214 assembly -> {assy_out}")
    finally:
        if temp_step_dir is not None:
            temp_step_dir.cleanup()


if __name__ == "__main__":
    main()
