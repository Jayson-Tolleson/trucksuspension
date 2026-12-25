"""Part injection helpers for HM290 + NP205 CadQuery v9.

Supports four workflows:
1. Direct external STEP injection (`inject_step_part`, `inject_step_parts_from_json`).
2. Assembly manifest BRep injection (`inject_from_manifest_json`).
3. Report bounding-box keep-out envelopes (`inject_report_bboxes_from_json`).
4. Parametric recipe JSON using the existing `core.primitives` builders
   (`inject_parametric_part`, `inject_parametric_parts_from_json`).
"""

import json
import os
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple
import cadquery as cq
from OCP.gp import gp_Trsf
from config.params import INJECTION
from core.exporter import DrivetrainExporter
from core.step_optimizer import import_step_optimized
from core.primitives import (
    make_bearing_sleeve,
    make_gear,
    make_o_ring_groove_ring,
    make_splined_cylinder,
)


def make_location(
    translation_mm: Sequence[float] = (0.0, 0.0, 0.0),
    rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
) -> cq.Location:
    """Build a location from translation (mm) and XYZ Euler angles (degrees).

    CadQuery's multi-argument Location constructor takes an axis and a single
    angle, not an XYZ Euler triple. Compose explicit axis-angle rotations in
    the documented fixed-axis order X, then Y, then Z (matrix Rz * Ry * Rx),
    followed by the global translation.
    """
    tx, ty, tz = (float(translation_mm[0]), float(translation_mm[1]), float(translation_mm[2]))
    rx, ry, rz = (float(rotation_deg[0]), float(rotation_deg[1]), float(rotation_deg[2]))

    rot_x = cq.Location((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), rx) if abs(rx) >= 1e-9 else cq.Location()
    rot_y = cq.Location((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), ry) if abs(ry) >= 1e-9 else cq.Location()
    rot_z = cq.Location((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), rz) if abs(rz) >= 1e-9 else cq.Location()
    translation = cq.Location((tx, ty, tz))
    return translation * rot_z * rot_y * rot_x


def make_manifest_location(
    transform_meta: Dict[str, Any],
    datum_offset_mm: Sequence[float] = (0.0, 0.0, 0.0),
    datum_rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
) -> cq.Location:
    """Build a placement from the helper's complete 3x4 transform matrix.

    The v8 manifest injector used translation only. v9 preserves component
    rotations (and uniform scale when present) and then applies the configured
    global datum transform.
    """
    matrix = transform_meta.get("matrix_3x4")
    if matrix is not None:
        if len(matrix) != 3 or any(len(row) != 4 for row in matrix):
            raise ValueError(f"Invalid manifest 3x4 transform matrix: {matrix}")
        trsf = gp_Trsf()
        trsf.SetValues(
            float(matrix[0][0]), float(matrix[0][1]), float(matrix[0][2]), float(matrix[0][3]),
            float(matrix[1][0]), float(matrix[1][1]), float(matrix[1][2]), float(matrix[1][3]),
            float(matrix[2][0]), float(matrix[2][1]), float(matrix[2][2]), float(matrix[2][3]),
        )
        instance_loc = cq.Location(trsf)
    else:
        translation = transform_meta.get("translation_mm", (0.0, 0.0, 0.0))
        rotation = transform_meta.get("rotation_deg", (0.0, 0.0, 0.0))
        instance_loc = make_location(translation, rotation)

    datum_loc = make_location(datum_offset_mm, datum_rotation_deg)
    return datum_loc * instance_loc


def _shape_counts(solid: cq.Workplane) -> Tuple[int, int]:
    """Return (solid_count, face_count) safely."""
    try:
        shape = solid.val()
        solids = len(shape.Solids()) if hasattr(shape, "Solids") else 0
        faces = len(shape.Faces()) if hasattr(shape, "Faces") else 0
        return solids, faces
    except Exception:
        return 0, 0


def check_bbox_overlap(
    name_a: str,
    solid_a: cq.Workplane,
    name_b: str,
    solid_b: cq.Workplane,
    tol_mm: float = 0.01,
) -> bool:
    """Fast axis-aligned bounding-box overlap check safe for high-face-count meshes."""
    ba = solid_a.val().BoundingBox()
    bb = solid_b.val().BoundingBox()
    overlap = (
        (ba.xmin < bb.xmax - tol_mm and ba.xmax > bb.xmin + tol_mm)
        and (ba.ymin < bb.ymax - tol_mm and ba.ymax > bb.ymin + tol_mm)
        and (ba.zmin < bb.zmax - tol_mm and ba.zmax > bb.zmin + tol_mm)
    )
    status = "BBOX_OVERLAP" if overlap else "CLEAR"
    print(f"[BBox Check] {name_a} vs {name_b}: {status}")
    return overlap


def inject_step_part(
    exporter: DrivetrainExporter,
    step_path: str,
    part_id: str,
    part_name: str,
    sub_assembly: str = "11_Injected_STEP",
    material_key: str = "AL_6061_T651",
    translation_mm: Sequence[float] = (0.0, 0.0, 0.0),
    rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
    export_individual_step: bool = False,
    notes: str = "",
    optimize_step: Optional[bool] = None,
    optimizer_options: Optional[Dict[str, Any]] = None,
) -> Optional[cq.Workplane]:
    """Import, safely optimize, and add an external STEP part.

    v9 defaults to same-domain B-rep unification. This merges coplanar
    triangulated patches into planar n-gon faces and joins faces/edges that
    already share a support surface. It does not decimate mesh or remove
    real thread geometry.
    """
    if not os.path.isfile(step_path):
        print(f"[Injector] Missing STEP file, skipping: {step_path}")
        return None

    cfg = dict(INJECTION.get("step_optimizer", {}))
    if optimizer_options:
        cfg.update(optimizer_options)
    if optimize_step is None:
        optimize_step = bool(cfg.get("enabled", True))

    if optimize_step:
        solid, optimization_report = import_step_optimized(step_path, cfg, verbose=True)
        opt_note = (
            f"; v9 topology optimization={optimization_report.get('optimized')}, "
            f"faces_reduced={optimization_report.get('face_reduction', 0)}, "
            f"edges_reduced={optimization_report.get('edge_reduction', 0)}"
        )
    else:
        solid = cq.importers.importStep(step_path)
        optimization_report = None
        opt_note = "; v9 STEP optimization disabled"

    solid_count, face_count = _shape_counts(solid)
    is_shell = solid_count == 0
    loc = make_location(translation_mm, rotation_deg)

    meta_note = (
        f"Imported STEP ({os.path.basename(step_path)}, solids={solid_count}, "
        f"faces={face_count}{opt_note})"
    )
    full_note = f"{meta_note}. {notes}".strip() if notes else meta_note

    if is_shell:
        print(f"[Injector] Notice: {part_id}_{part_name} has solid_count=0 ({face_count} faces); skipping volume/mass calc.")

    exporter.add_part(
        solid=solid,
        part_id=part_id,
        part_name=part_name,
        sub_assembly=sub_assembly,
        material_key=material_key,
        location=loc,
        export_individual_step=export_individual_step,
        notes=full_note,
        skip_volume_for_shell=is_shell,
    )
    print(f"[Injector] Injected STEP: {part_id}_{part_name} (solids={solid_count}, faces={face_count})")
    return solid


def inject_brep_part(
    exporter: DrivetrainExporter,
    brep_path: str,
    part_id: str,
    part_name: str,
    sub_assembly: str = "11_Injected_BRep",
    material_key: str = "AL_6061_T651",
    translation_mm: Sequence[float] = (0.0, 0.0, 0.0),
    rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
    export_individual_step: bool = False,
    notes: str = "",
) -> Optional[cq.Workplane]:
    """Import a cached OCCT .brep file and add it to `exporter` safely."""
    if not os.path.isfile(brep_path):
        print(f"[Injector] Missing BRep file, skipping: {brep_path}")
        return None

    shape = cq.Shape.importBrep(brep_path)
    solid = cq.Workplane("XY").newObject([shape])
    solid_count, face_count = _shape_counts(solid)
    is_shell = solid_count == 0
    loc = make_location(translation_mm, rotation_deg)

    meta_note = f"Imported BRep ({os.path.basename(brep_path)}, solids={solid_count}, faces={face_count})"
    full_note = f"{meta_note}. {notes}".strip() if notes else meta_note

    exporter.add_part(
        solid=solid,
        part_id=part_id,
        part_name=part_name,
        sub_assembly=sub_assembly,
        material_key=material_key,
        location=loc,
        export_individual_step=export_individual_step,
        notes=full_note,
        skip_volume_for_shell=is_shell,
    )
    print(f"[Injector] Injected BRep: {part_id}_{part_name} (solids={solid_count}, faces={face_count})")
    return solid


def inject_step_parts_from_json(
    exporter: DrivetrainExporter,
    config_path: str,
) -> List[cq.Workplane]:
    """Inject a list of external STEP parts described by a JSON file."""
    if not os.path.isfile(config_path):
        print(f"[Injector] STEP config JSON not found, skipping: {config_path}")
        return []

    with open(config_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    base_dir = os.path.dirname(os.path.abspath(config_path))
    injected: List[cq.Workplane] = []
    for entry in data.get("parts", []):
        raw_path = entry["step_file"]
        step_path = raw_path if os.path.isabs(raw_path) else os.path.join(base_dir, raw_path)
        loc_cfg = entry.get("location", {})
        solid = inject_step_part(
            exporter=exporter,
            step_path=step_path,
            part_id=entry["part_id"],
            part_name=entry["part_name"],
            sub_assembly=entry.get("sub_assembly", "11_Injected_STEP"),
            material_key=entry.get("material_key", INJECTION["step_default_material_key"]),
            translation_mm=loc_cfg.get("translation_mm", (0.0, 0.0, 0.0)),
            rotation_deg=loc_cfg.get("rotation_deg", (0.0, 0.0, 0.0)),
            export_individual_step=entry.get("export_individual_step", False),
            notes=entry.get("notes", ""),
            optimize_step=entry.get("optimize_step"),
            optimizer_options=entry.get("optimizer_options"),
        )
        if solid is not None:
            injected.append(solid)
    return injected


def inject_from_manifest_json(
    exporter: DrivetrainExporter,
    manifest_path: str,
    brep_base_dir: str = ".",
    def_ids: Optional[Iterable[int]] = None,
    datum_offset_mm: Sequence[float] = (0.0, 0.0, 0.0),
    datum_rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
    material_key: str = "AL_6061_T651",
    sub_assembly: str = "11_Injected_Manifest",
) -> List[cq.Workplane]:
    """Inject manifest instances while reusing one B-rep shape per definition.

    Geometry is loaded once for each unique definition and shared by all of
    its placed instances. The instance's complete 3x4 transform is honored.
    This is the compact path for STEP assemblies with repeated components.
    """
    if not os.path.isfile(manifest_path):
        print(f"[Injector] Manifest JSON not found, skipping: {manifest_path}")
        return []

    with open(manifest_path, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    allowed = set(def_ids) if def_ids is not None else None
    defs_by_id = {int(d["def_id"]): d for d in manifest.get("definitions", [])}
    base_shapes: Dict[int, cq.Workplane] = {}
    injected: List[cq.Workplane] = []
    base_dir = os.path.abspath(os.path.expanduser(brep_base_dir))

    for inst in manifest.get("instances", []):
        def_id = int(inst["def_id"])
        if allowed is not None and def_id not in allowed:
            continue
        defn = defs_by_id.get(def_id)
        if not defn:
            print(f"[Injector] Manifest instance references missing def_id={def_id}; skipping")
            continue

        if def_id not in base_shapes:
            rel_brep = defn.get("cache_brep", "")
            if not rel_brep:
                print(f"[Injector] Definition {def_id} has no BRep cache path; skipping")
                continue
            brep_path = rel_brep if os.path.isabs(rel_brep) else os.path.join(base_dir, rel_brep)
            if not os.path.isfile(brep_path):
                # Also handle manifests whose cache path is relative to the
                # manifest location rather than brep_base_dir.
                alt = os.path.join(os.path.dirname(os.path.abspath(manifest_path)), rel_brep)
                if os.path.isfile(alt):
                    brep_path = alt
                else:
                    print(f"[Injector] Missing BRep cache for def_id={def_id}: {brep_path}")
                    continue
            try:
                cached_shape = cq.Shape.importBrep(brep_path)
                base_shapes[def_id] = cq.Workplane("XY").newObject([cached_shape])
                print(
                    f"[Injector] Loaded shared BRep def={def_id} "
                    f"{defn.get('name', '')} ({len(cached_shape.Solids())} solids, "
                    f"{len(cached_shape.Faces())} faces)"
                )
            except Exception as exc:
                print(f"[Injector] Could not load BRep def_id={def_id}: {exc}")
                continue

        base_shape = base_shapes[def_id]
        loc = make_manifest_location(
            inst.get("transform", {}),
            datum_offset_mm=datum_offset_mm,
            datum_rotation_deg=datum_rotation_deg,
        )
        part_id = f"MAN-{int(inst['instance_id']):03d}"
        part_name = inst.get("name", defn.get("name", f"def_{def_id}"))
        solid_count, face_count = _shape_counts(base_shape)
        is_shell = solid_count == 0
        note = (
            f"Manifest definition={def_id}; shared BRep geometry; "
            f"path={inst.get('path', '')}; faces={face_count}"
        )
        exporter.add_part(
            solid=base_shape,
            part_id=part_id,
            part_name=part_name,
            sub_assembly=sub_assembly,
            material_key=material_key,
            location=loc,
            export_individual_step=False,
            notes=note,
            skip_volume_for_shell=is_shell,
        )
        injected.append(base_shape)

    print(
        f"[Injector] Manifest injection: {len(injected)} instances from "
        f"{len(base_shapes)} unique BRep definitions (shared geometry)."
    )
    return injected


def inject_report_bboxes_from_json(
    exporter: DrivetrainExporter,
    report_path: str,
    def_ids: Optional[Iterable[int]] = None,
    datum_offset_mm: Sequence[float] = (0.0, 0.0, 0.0),
    datum_rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
    material_key: str = "AL_6061_T651",
    sub_assembly: str = "11_Report_KeepOut_BBoxes",
) -> List[cq.Workplane]:
    """Create bounding-box keep-out envelopes from `step_part_report.json`."""
    if not os.path.isfile(report_path):
        print(f"[Injector] Report JSON not found, skipping: {report_path}")
        return []

    with open(report_path, "r", encoding="utf-8") as f:
        report = json.load(f)

    allowed = set(def_ids) if def_ids is not None else None
    ox, oy, oz = (float(datum_offset_mm[0]), float(datum_offset_mm[1]), float(datum_offset_mm[2]))
    injected: List[cq.Workplane] = []

    for defn in report.get("definitions", []):
        def_id = defn["def_id"]
        if allowed is not None and def_id not in allowed:
            continue

        analysis = defn.get("analysis", {})
        bbox = analysis.get("bbox_mm")
        if not bbox:
            continue

        xmin, xmax, sx = (float(v) for v in bbox["x"])
        ymin, ymax, sy = (float(v) for v in bbox["y"])
        zmin, zmax, sz = (float(v) for v in bbox["z"])

        cx = ((xmin + xmax) / 2.0) + ox
        cy = ((ymin + ymax) / 2.0) + oy
        cz = ((zmin + zmax) / 2.0) + oz

        box = cq.Workplane("XY").box(max(sx, 0.1), max(sy, 0.1), max(sz, 0.1))
        loc = make_location((cx, cy, cz), datum_rotation_deg)

        part_id = f"BBOX-{def_id:03d}"
        part_name = f"{defn.get('name', f'def_{def_id}')}_KeepOut"
        vol_override = analysis.get("volume_cm3")
        note = (
            f"Keep-out bbox from {report.get('file', 'report')} "
            f"(faces={analysis.get('face_count', 0)}, solid_count={defn.get('solid_count', 0)}, "
            f"span_mm=({sx:.2f}, {sy:.2f}, {sz:.2f}))"
        )

        exporter.add_part(
            solid=box,
            part_id=part_id,
            part_name=part_name,
            sub_assembly=sub_assembly,
            material_key=material_key,
            location=loc,
            export_individual_step=False,
            notes=note,
            volume_override_cm3=float(vol_override) if vol_override is not None else None,
        )
        injected.append(box)
        print(f"[Injector] Added bbox keep-out: {part_id}_{part_name}")

    return injected


def _build_parametric_solid(builder: str, params: Dict[str, Any]) -> cq.Workplane:
    """Dispatch a recipe builder name to existing `core.primitives` generators."""
    key = builder.strip().lower()
    if key == "gear":
        return make_gear(
            module_mm=float(params["module_mm"]),
            teeth=int(params["teeth"]),
            width_mm=float(params["width_mm"]),
            bore_dia_mm=float(params["bore_dia_mm"]),
            helix_angle_deg=float(params.get("helix_angle_deg", 0.0)),
            pressure_angle_deg=float(params.get("pressure_angle_deg", 20.0)),
            phase_deg=float(params.get("phase_deg", 0.0)),
            detail_level=str(params.get("detail_level", "FAST")),
        )
    if key == "splined_cylinder":
        return make_splined_cylinder(
            major_dia_mm=float(params["major_dia_mm"]),
            spline_count=int(params["spline_count"]),
            length_mm=float(params["length_mm"]),
            is_internal=bool(params.get("is_internal", False)),
            outer_shell_dia_mm=float(params.get("outer_shell_dia_mm", 0.0)),
            detail_level=str(params.get("detail_level", "FAST")),
        )
    if key == "bearing_sleeve":
        sleeve, _ = make_bearing_sleeve(
            bearing_od_mm=float(params["bearing_od_mm"]),
            sleeve_wall_mm=float(params["sleeve_wall_mm"]),
            width_mm=float(params["width_mm"]),
        )
        return sleeve
    if key == "o_ring_groove":
        return make_o_ring_groove_ring(
            mean_dia_mm=float(params["mean_dia_mm"]),
            groove_width_mm=float(params.get("groove_width_mm", 3.2)),
            groove_depth_mm=float(params.get("groove_depth_mm", 2.0)),
        )
    if key == "box":
        return cq.Workplane("XY").box(
            float(params["length_x_mm"]),
            float(params["width_y_mm"]),
            float(params["height_z_mm"]),
        )
    if key == "cylinder":
        outer_r = float(params["outer_dia_mm"]) / 2.0
        inner_d = float(params.get("inner_dia_mm", 0.0))
        wp = cq.Workplane("YZ").circle(outer_r)
        if inner_d > 0.0:
            wp = wp.circle(inner_d / 2.0)
        return wp.extrude(float(params["length_x_mm"]))
    raise ValueError(
        f"Unknown parametric builder '{builder}'. "
        "Valid: gear, splined_cylinder, bearing_sleeve, o_ring_groove, box, cylinder"
    )


def inject_parametric_part(
    exporter: DrivetrainExporter,
    part_id: str,
    part_name: str,
    builder: str,
    params: Dict[str, Any],
    sub_assembly: str = "12_Injected_Parametric",
    material_key: str = "STEEL_8620_CARB",
    translation_mm: Sequence[float] = (0.0, 0.0, 0.0),
    rotation_deg: Sequence[float] = (0.0, 0.0, 0.0),
    export_individual_step: bool = True,
    notes: str = "",
) -> cq.Workplane:
    """Build a parametric solid using the existing v8-derived primitives and register it."""
    solid = _build_parametric_solid(builder, params)
    loc = make_location(translation_mm, rotation_deg)
    exporter.add_part(
        solid=solid,
        part_id=part_id,
        part_name=part_name,
        sub_assembly=sub_assembly,
        material_key=material_key,
        location=loc,
        export_individual_step=export_individual_step,
        notes=notes or f"Parametric recipe ({builder})",
    )
    print(f"[Injector] Built parametric part: {part_id}_{part_name} ({builder})")
    return solid


def inject_parametric_parts_from_json(
    exporter: DrivetrainExporter,
    recipe_path: str,
) -> List[cq.Workplane]:
    """Read a parametric recipe JSON file and generate parts using the existing parametric primitives."""
    if not os.path.isfile(recipe_path):
        print(f"[Injector] Parametric recipe JSON not found, skipping: {recipe_path}")
        return []

    with open(recipe_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    built: List[cq.Workplane] = []
    for entry in data.get("parts", []):
        loc_cfg = entry.get("location", {})
        solid = inject_parametric_part(
            exporter=exporter,
            part_id=entry["part_id"],
            part_name=entry["part_name"],
            builder=entry["builder"],
            params=entry.get("params", {}),
            sub_assembly=entry.get("sub_assembly", "12_Injected_Parametric"),
            material_key=entry.get("material_key", "STEEL_8620_CARB"),
            translation_mm=loc_cfg.get("translation_mm", (0.0, 0.0, 0.0)),
            rotation_deg=loc_cfg.get("rotation_deg", (0.0, 0.0, 0.0)),
            export_individual_step=entry.get("export_individual_step", True),
            notes=entry.get("notes", ""),
        )
        built.append(solid)
    return built


def inject_configured_parts(exporter: DrivetrainExporter) -> int:
    """Run all enabled injection sources configured in `config.params.INJECTION`."""
    if not INJECTION.get("enabled", False):
        return 0

    count = 0
    for entry in INJECTION.get("step_parts", []):
        loc_cfg = entry.get("location", {})
        res = inject_step_part(
            exporter=exporter,
            step_path=entry["step_file"],
            part_id=entry["part_id"],
            part_name=entry["part_name"],
            sub_assembly=entry.get("sub_assembly", "11_Injected_STEP"),
            material_key=entry.get("material_key", INJECTION["step_default_material_key"]),
            translation_mm=loc_cfg.get("translation_mm", INJECTION["datum_offset_mm"]),
            rotation_deg=loc_cfg.get("rotation_deg", INJECTION["datum_rotation_deg"]),
            export_individual_step=entry.get("export_individual_step", False),
            notes=entry.get("notes", ""),
            optimize_step=entry.get("optimize_step"),
            optimizer_options=entry.get("optimizer_options"),
        )
        if res is not None:
            count += 1

    step_json = INJECTION.get("step_config_json")
    if step_json:
        count += len(inject_step_parts_from_json(exporter, step_json))

    recipe_json = INJECTION.get("parametric_recipe_json")
    if recipe_json:
        count += len(inject_parametric_parts_from_json(exporter, recipe_json))

    manifest_json = INJECTION.get("manifest_json")
    if manifest_json:
        count += len(
            inject_from_manifest_json(
                exporter=exporter,
                manifest_path=manifest_json,
                brep_base_dir=INJECTION.get("brep_base_dir", "."),
                def_ids=INJECTION.get("def_ids"),
                datum_offset_mm=INJECTION.get("datum_offset_mm", (0.0, 0.0, 0.0)),
                datum_rotation_deg=INJECTION.get("datum_rotation_deg", (0.0, 0.0, 0.0)),
                material_key=INJECTION.get("step_default_material_key", "AL_6061_T651"),
            )
        )

    report_bbox_json = INJECTION.get("report_bbox_json")
    if report_bbox_json:
        count += len(
            inject_report_bboxes_from_json(
                exporter=exporter,
                report_path=report_bbox_json,
                def_ids=INJECTION.get("def_ids"),
                datum_offset_mm=INJECTION.get("datum_offset_mm", (0.0, 0.0, 0.0)),
                datum_rotation_deg=INJECTION.get("datum_rotation_deg", (0.0, 0.0, 0.0)),
                material_key=INJECTION.get("bbox_material_key", "AL_6061_T651"),
            )
        )

    print(f"[Injector] Total injected parts added: {count}")
    return count
