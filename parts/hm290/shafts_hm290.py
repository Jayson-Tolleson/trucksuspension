from typing import Dict
import cadquery as cq
from config.params import DETAIL_LEVEL, HM290
from core.primitives import make_splined_cylinder


def build_hm290_shafts() -> Dict[str, cq.Workplane]:
    cd = HM290["center_distance_mm"]
    stickout = HM290["output_stickout_mm"]

    # Input Shaft (X = -585.0 to -345.0)
    pilot = cq.Workplane("YZ").workplane(offset=-585.0).circle(7.5).extrude(25.0)
    in_spline = make_splined_cylinder(
        HM290["input_spline"]["od_mm"],
        HM290["input_spline"]["count"],
        90.0,
        detail_level=DETAIL_LEVEL,
    ).translate((-560.0, 0, 0))
    in_journal = cq.Workplane("YZ").workplane(offset=-470.0).circle(16.5).extrude(55.0)
    in_hub = cq.Workplane("YZ").workplane(offset=-415.0).circle(22.0).extrude(70.0)
    input_shaft = pilot.union(in_spline).union(in_journal).union(in_hub)

    # Mainshaft / 32-Spline 4WD Output (X = -342.0 to +52.0)
    main_core = cq.Workplane("YZ").workplane(offset=-342.0).circle(19.0).extrude(307.0)
    rear_journal = cq.Workplane("YZ").workplane(offset=-35.0).circle(17.5).extrude(35.0)
    out_spline = make_splined_cylinder(
        HM290["output_spline"]["od_mm"],
        HM290["output_spline"]["count"],
        stickout,
        detail_level=DETAIL_LEVEL,
    )
    mainshaft = main_core.union(rear_journal).union(out_spline)

    # Countershaft Core (Z = -85.0, X = -425.0 to -15.0)
    cs_front = cq.Workplane("YZ").workplane(offset=-425.0).center(0, -cd).circle(15.0).extrude(30.0)
    cs_body = cq.Workplane("YZ").workplane(offset=-395.0).center(0, -cd).circle(18.0).extrude(350.0)
    cs_rear = cq.Workplane("YZ").workplane(offset=-45.0).center(0, -cd).circle(15.0).extrude(30.0)
    countershaft = cs_front.union(cs_body).union(cs_rear)

    return {"input_shaft": input_shaft, "mainshaft": mainshaft, "countershaft": countershaft}
