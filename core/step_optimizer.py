"""Conservative STEP geometry optimizer for HM290 + NP205 CadQuery v9.

The optimizer preserves analytic B-rep geometry and makes only topology-level
reductions that Open CASCADE can prove safe:
  * merge adjacent faces that lie on the same support surface;
  * merge compatible same-domain edges;
  * concatenate compatible C1 B-spline / Bezier edges;
  * optionally run ShapeFix_Shape before/after unification;
  * validate the result and fall back to the original imported shape if needed.

Important: this does NOT magically recover an exact cylinder from a cloud of
non-coplanar triangles. Coplanar triangles can merge into one planar n-gon
face; a triangulated curved patch needs a separate surface-fitting/replacement
stage. No thread-detail suppression or mesh decimation is performed here.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Optional, Tuple
import json

import cadquery as cq
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.Interface import Interface_Static
from OCP.ShapeFix import ShapeFix_Shape
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain


@dataclass
class ShapeStats:
    solids: int
    shells: int
    faces: int
    edges: int
    volume_mm3: Optional[float]
    bbox_mm: Optional[Tuple[float, float, float, float, float, float]]
    valid: Optional[bool]


def _shape_stats(shape: cq.Shape, check_validity: bool = True) -> ShapeStats:
    try:
        solids = len(shape.Solids())
    except Exception:
        solids = 0
    try:
        shells = len(shape.Shells())
    except Exception:
        shells = 0
    try:
        faces = len(shape.Faces())
    except Exception:
        faces = 0
    try:
        edges = len(shape.Edges())
    except Exception:
        edges = 0
    try:
        volume = float(shape.Volume()) if solids else None
    except Exception:
        volume = None
    try:
        bb = shape.BoundingBox()
        bbox = (
            float(bb.xmin), float(bb.ymin), float(bb.zmin),
            float(bb.xmax), float(bb.ymax), float(bb.zmax),
        )
    except Exception:
        bbox = None
    try:
        valid = bool(BRepCheck_Analyzer(shape.wrapped, True).IsValid()) if check_validity else None
    except Exception:
        valid = None
    return ShapeStats(solids, shells, faces, edges, volume, bbox, valid)


def _apply_shape_fix(shape: cq.Shape, options: Dict[str, Any]) -> cq.Shape:
    fixer = ShapeFix_Shape(shape.wrapped)
    precision = options.get("fix_precision_mm")
    max_tol = options.get("fix_max_tolerance_mm")
    min_tol = options.get("fix_min_tolerance_mm")
    if precision is not None:
        fixer.SetPrecision(float(precision))
    if max_tol is not None:
        fixer.SetMaxTolerance(float(max_tol))
    if min_tol is not None:
        fixer.SetMinTolerance(float(min_tol))
    fixer.Perform()
    fixed = fixer.Shape()
    if fixed.IsNull():
        raise RuntimeError("ShapeFix_Shape returned a null shape")
    return cq.Shape.cast(fixed)


def _metric_delta_ok(before: ShapeStats, after: ShapeStats, options: Dict[str, Any]) -> Tuple[bool, str]:
    # Do not allow an optimizer to silently change the number of solid bodies.
    if before.solids and after.solids != before.solids:
        return False, f"solid count changed {before.solids} -> {after.solids}"

    # Same-domain unification should not move the model. A small explicit
    # tolerance accommodates OCCT floating-point/tolerance bookkeeping.
    bbox_tol = float(options.get("max_bbox_delta_mm", 1e-5))
    if before.bbox_mm is not None and after.bbox_mm is not None:
        delta = max(abs(a - b) for a, b in zip(before.bbox_mm, after.bbox_mm))
        if delta > bbox_tol:
            return False, f"bounding-box drift {delta:.9g} mm exceeds {bbox_tol:g} mm"

    volume_tol = float(options.get("max_relative_volume_delta", 1e-7))
    if before.volume_mm3 is not None and after.volume_mm3 is not None:
        scale = max(abs(before.volume_mm3), 1.0)
        rel = abs(after.volume_mm3 - before.volume_mm3) / scale
        if rel > volume_tol:
            return False, f"relative volume drift {rel:.9g} exceeds {volume_tol:g}"

    # If the source was valid, the result must remain valid.
    if before.valid is True and after.valid is not True:
        return False, "valid source became invalid after optimization"

    return True, "geometry invariants passed"


def optimize_shape(shape: cq.Shape, options: Optional[Dict[str, Any]] = None) -> Tuple[cq.Shape, Dict[str, Any]]:
    """Return a topology-optimized shape and a before/after report.

    Defaults are deliberately conservative. Unification operates only on
    same-domain geometry; it does not approximate or remove thread geometry.
    """
    cfg: Dict[str, Any] = {
        "enabled": True,
        "unify_edges": True,
        "unify_faces": True,
        "concat_bspline_edges": True,
        "shape_fix_before": True,
        "shape_fix_after": True,
        "validate": True,
        "fix_precision_mm": None,
        "fix_max_tolerance_mm": None,
        "fix_min_tolerance_mm": None,
        "unify_linear_tolerance_mm": None,
        "unify_angular_tolerance_rad": None,
        "max_bbox_delta_mm": 1e-5,
        "max_relative_volume_delta": 1e-7,
    }
    if options:
        cfg.update(options)

    before = _shape_stats(shape, check_validity=bool(cfg["validate"]))
    if not cfg["enabled"]:
        return shape, {"optimized": False, "reason": "optimizer disabled", "before": asdict(before), "after": asdict(before)}

    candidate = shape
    operations = []
    try:
        if cfg["shape_fix_before"]:
            candidate = _apply_shape_fix(candidate, cfg)
            operations.append("shape_fix_before")

        unifier = ShapeUpgrade_UnifySameDomain(
            candidate.wrapped,
            bool(cfg["unify_edges"]),
            bool(cfg["unify_faces"]),
            bool(cfg["concat_bspline_edges"]),
        )
        linear_tol = cfg.get("unify_linear_tolerance_mm")
        angular_tol = cfg.get("unify_angular_tolerance_rad")
        if linear_tol is not None:
            unifier.SetLinearTolerance(float(linear_tol))
        if angular_tol is not None:
            unifier.SetAngularTolerance(float(angular_tol))
        unifier.Build()
        unified = unifier.Shape()
        if unified.IsNull():
            raise RuntimeError("ShapeUpgrade_UnifySameDomain returned a null shape")
        candidate = cq.Shape.cast(unified)
        operations.append("unify_same_domain")

        if cfg["shape_fix_after"]:
            candidate = _apply_shape_fix(candidate, cfg)
            operations.append("shape_fix_after")

        after = _shape_stats(candidate, check_validity=bool(cfg["validate"]))
        safe, reason = _metric_delta_ok(before, after, cfg)
        if not safe:
            return shape, {
                "optimized": False,
                "fallback": True,
                "reason": reason,
                "operations": operations,
                "before": asdict(before),
                "after": asdict(before),
                "rejected_candidate": asdict(after),
            }

        return candidate, {
            "optimized": True,
            "fallback": False,
            "reason": reason,
            "operations": operations,
            "before": asdict(before),
            "after": asdict(after),
            "face_reduction": before.faces - after.faces,
            "edge_reduction": before.edges - after.edges,
        }
    except Exception as exc:
        return shape, {
            "optimized": False,
            "fallback": True,
            "reason": f"optimizer exception: {type(exc).__name__}: {exc}",
            "operations": operations,
            "before": asdict(before),
            "after": asdict(before),
        }


def import_step_optimized(
    step_path: str | Path,
    options: Optional[Dict[str, Any]] = None,
    verbose: bool = True,
) -> Tuple[cq.Workplane, Dict[str, Any]]:
    """Import STEP through CadQuery/OCCT, then safely unify same-domain faces."""
    path = Path(step_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"STEP input not found: {path}")
    raw_wp = cq.importers.importStep(str(path))
    raw_shape = raw_wp.val()
    optimized_shape, report = optimize_shape(raw_shape, options)
    out_wp = cq.Workplane("XY").newObject([optimized_shape])
    report["source_file"] = str(path)
    report["source_bytes"] = path.stat().st_size
    if verbose:
        b = report["before"]
        a = report["after"]
        print(
            f"[STEP v9] {path.name}: solids {b['solids']}->{a['solids']}, "
            f"faces {b['faces']}->{a['faces']}, edges {b['edges']}->{a['edges']}, "
            f"optimized={report['optimized']} ({report['reason']})"
        )
    return out_wp, report


def configure_compact_step_export(schema: str = "AP214", keep_pcurves: bool = False) -> None:
    """Set conservative STEP writer preferences used by CadQuery's exporter."""
    schema = schema.upper()
    if schema not in {"AP203", "AP214", "AP242"}:
        raise ValueError(f"Unsupported STEP schema: {schema}")
    Interface_Static.SetCVal_s("write.step.schema", schema)
    # Avoid redundant p-curve output by default; analytic support surfaces and
    # 3D edge curves remain in the STEP B-rep. Enable for consumers that need it.
    Interface_Static.SetIVal_s("write.surfacecurve.mode", 1 if keep_pcurves else 0)


def optimize_step_file(
    input_path: str | Path,
    output_path: str | Path,
    options: Optional[Dict[str, Any]] = None,
    schema: str = "AP214",
    keep_pcurves: bool = False,
    report_path: Optional[str | Path] = None,
) -> Dict[str, Any]:
    """Optimize a STEP file and export a compact STEP B-rep plus optional JSON report."""
    out = Path(output_path).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    wp, report = import_step_optimized(input_path, options, verbose=True)
    configure_compact_step_export(schema=schema, keep_pcurves=keep_pcurves)
    cq.exporters.export(wp, str(out), exportType="STEP")
    report["output_file"] = str(out)
    report["output_bytes"] = out.stat().st_size
    report["size_ratio"] = round(report["output_bytes"] / max(report["source_bytes"], 1), 6)
    report["size_change_bytes"] = report["output_bytes"] - report["source_bytes"]
    if report_path:
        rp = Path(report_path).expanduser().resolve()
        rp.parent.mkdir(parents=True, exist_ok=True)
        report["report_file"] = str(rp)
        rp.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(
        f"[STEP v9] Wrote {out} ({report['output_bytes']:,} bytes; "
        f"source {report['source_bytes']:,} bytes; ratio {report['size_ratio']:.3f})"
    )
    return report
