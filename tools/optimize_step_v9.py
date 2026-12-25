#!/usr/bin/env python3
"""Standalone conservative STEP surface/topology optimizer for v9."""

import argparse
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from core.step_optimizer import optimize_step_file


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Import STEP, merge compatible same-domain faces/edges (including "
            "coplanar triangle patches into planar n-gons), validate, and re-export."
        )
    )
    parser.add_argument("input_step", help="Input .step/.stp file")
    parser.add_argument("output_step", nargs="?", help="Output STEP path (default: <name>_v9.step)")
    parser.add_argument("--schema", choices=("AP203", "AP214", "AP242"), default="AP214")
    parser.add_argument("--keep-pcurves", action="store_true", help="Keep redundant 2D p-curves for compatibility")
    parser.add_argument("--no-shape-fix", action="store_true", help="Skip ShapeFix_Shape pre/post repair")
    parser.add_argument("--no-unify-edges", action="store_true", help="Do not merge same-domain edges")
    parser.add_argument("--no-unify-faces", action="store_true", help="Do not merge same-domain faces")
    parser.add_argument("--no-concat-bsplines", action="store_true", help="Do not concatenate compatible B-spline edges")
    parser.add_argument("--linear-tolerance-mm", type=float, default=None,
                        help="Optional OCCT same-domain linear tolerance in mm; leave unset for conservative OCCT default")
    parser.add_argument("--angular-tolerance-rad", type=float, default=None,
                        help="Optional same-domain angular tolerance in radians")
    parser.add_argument("--report", default=None, help="Optional JSON report path")
    args = parser.parse_args()

    source = Path(args.input_step).expanduser()
    output = Path(args.output_step).expanduser() if args.output_step else source.with_name(source.stem + "_v9.step")
    options = {
        "shape_fix_before": not args.no_shape_fix,
        "shape_fix_after": not args.no_shape_fix,
        "unify_edges": not args.no_unify_edges,
        "unify_faces": not args.no_unify_faces,
        "concat_bspline_edges": not args.no_concat_bsplines,
        "unify_linear_tolerance_mm": args.linear_tolerance_mm,
        "unify_angular_tolerance_rad": args.angular_tolerance_rad,
    }
    optimize_step_file(
        source,
        output,
        options=options,
        schema=args.schema,
        keep_pcurves=args.keep_pcurves,
        report_path=args.report,
    )


if __name__ == "__main__":
    main()
