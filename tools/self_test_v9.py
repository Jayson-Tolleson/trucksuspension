#!/usr/bin/env python3
"""Synthetic smoke test for v9 n-gon merging and STEP round-trip."""

from pathlib import Path
import sys
import tempfile

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import cadquery as cq
from OCP.gp import gp_Pnt
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_Sewing,
)
from core.step_optimizer import import_step_optimized, optimize_shape
from core.injector import make_location


def triangle(points):
    polygon = BRepBuilderAPI_MakePolygon()
    for point in points:
        polygon.Add(gp_Pnt(*point))
    polygon.Close()
    return BRepBuilderAPI_MakeFace(polygon.Wire()).Face()


def main():
    # Two topologically sewn coplanar triangles should become one planar face.
    face_a = triangle([(0, 0, 0), (10, 0, 0), (10, 10, 0)])
    face_b = triangle([(0, 0, 0), (10, 10, 0), (0, 10, 0)])
    sewing = BRepBuilderAPI_Sewing(1e-7)
    sewing.Add(face_a)
    sewing.Add(face_b)
    sewing.Perform()
    source_shape = cq.Shape.cast(sewing.SewedShape())

    result, report = optimize_shape(source_shape)
    if not report["optimized"] or report["after"]["faces"] != 1:
        raise RuntimeError(f"Coplanar n-gon test failed: {report}")
    print("PASS: 2 coplanar triangles -> 1 planar n-gon face")

    # A non-square footprint makes a 90-degree Z rotation measurable.
    test_box = cq.Workplane("XY").box(10.0, 20.0, 30.0).val()
    placed = test_box.located(make_location((100.0, 200.0, 300.0), (0.0, 0.0, 90.0)))
    bb = placed.BoundingBox()
    dims = (round(bb.xlen, 6), round(bb.ylen, 6), round(bb.zlen, 6))
    if dims != (20.0, 10.0, 30.0):
        raise RuntimeError(f"XYZ placement rotation test failed: bbox dimensions={dims}")
    if (round(bb.xmin, 6), round(bb.ymin, 6), round(bb.zmin, 6)) != (90.0, 195.0, 285.0):
        raise RuntimeError("XYZ placement translation test failed")
    print("PASS: STEP placement applies 90-degree Z rotation and XYZ translation")

    with tempfile.TemporaryDirectory(prefix="v9_step_test_") as temp_dir:
        source = Path(temp_dir) / "source.step"
        cq.exporters.export(cq.Workplane("XY").newObject([source_shape]), str(source), exportType="STEP")
        _, step_report = import_step_optimized(source)
        if not step_report["optimized"] or step_report["after"]["faces"] != 1:
            raise RuntimeError(f"STEP round-trip test failed: {step_report}")
        print("PASS: STEP import -> OCCT optimization preserves merged planar face")

    print("v9 smoke test completed successfully")


if __name__ == "__main__":
    main()
