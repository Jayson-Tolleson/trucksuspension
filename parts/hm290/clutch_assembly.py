import math
from typing import Dict
import cadquery as cq
from config.params import DETAIL_LEVEL
from core.primitives import make_gear


def build_clutch_assembly() -> Dict[str, cq.Workplane]:
    """
    v6 Full Manual Clutch Assembly + Toothed Flywheel Ring Gear & Clean Integrated BLDC "TOW" Motor:
    - Billet flywheel with real spur starter ring gear (112T, m=2.5, 280 mm pitch dia)
    - Splined clutch friction disc + diaphragm pressure plate + hydraulic CSC & line
    - Continuous-duty ribbed BLDC "TOW" electric creep motor with 3-bolt bellhousing flange,
      cooling fins, integrated inverter/controller end-cap, and 11T meshing pinion
    """
    mod = 2.5
    z_ring = 112          # 280.0 mm pitch dia
    z_pinion = 11         # 27.5 mm pitch dia
    cd_starter = (mod * (z_ring + z_pinion)) / 2.0  # 153.75 mm

    flywheel = cq.Workplane("YZ").workplane(offset=-568.0).circle(136.0).circle(32.0).extrude(22.0)
    starter_ring = make_gear(mod, z_ring, 12.0, 268.0, helix_angle_deg=0.0, detail_level=DETAIL_LEVEL).translate((-568.0, 0.0, 0.0))

    disc_lining = cq.Workplane("YZ").workplane(offset=-544.0).circle(122.0).circle(78.0).extrude(10.0)
    disc_hub = cq.Workplane("YZ").workplane(offset=-546.0).circle(78.0).circle(14.5).extrude(14.0)

    pp_outer = cq.Workplane("YZ").workplane(offset=-532.0).circle(134.0).circle(86.0).extrude(22.0)
    pp_cap = cq.Workplane("YZ").workplane(offset=-514.0).circle(116.0).circle(38.0).extrude(10.0)
    pressure_plate = pp_outer.union(pp_cap)

    csc = (
        cq.Workplane("YZ").workplane(offset=-498.0).circle(46.0).circle(18.0).extrude(40.0)
        .union(cq.Workplane("YZ").workplane(offset=-468.0).circle(60.0).circle(18.0).extrude(10.0))
    )

    # Hydraulic supply line exiting driver side (-Y -> XZ offset=+42.0)
    hydro_line = cq.Workplane("XZ").workplane(offset=42.0).center(-476.0, 0.0).circle(4.5).extrude(115.0)

    # --- CLEAN CONTINUOUS-DUTY BLDC "TOW" CREEP MOTOR (-22 deg lower passenger bellhousing) ---
    ang_rad = math.radians(-22.0)
    sy = cd_starter * math.cos(ang_rad)
    sz = cd_starter * math.sin(ang_rad)

    pinion = make_gear(
        mod, z_pinion, 14.0, 10.0, helix_angle_deg=0.0, phase_deg=180.0 / z_pinion, detail_level=DETAIL_LEVEL
    ).translate((-569.0, sy, sz))

    bldc_shaft = cq.Workplane("YZ").workplane(offset=-555.0).center(sy, sz).circle(8.0).extrude(32.0)
    bldc_flange = (
        cq.Workplane("YZ")
        .workplane(offset=-524.0)
        .center(sy, sz)
        .circle(48.0)
        .extrude(12.0)
    )
    bldc_can = cq.Workplane("YZ").workplane(offset=-512.0).center(sy, sz).circle(40.0).extrude(98.0)
    for x_fin in (-498.0, -486.0, -474.0, -462.0, -450.0, -438.0):
        fin = cq.Workplane("YZ").workplane(offset=x_fin).center(sy, sz).circle(44.5).extrude(4.0)
        bldc_can = bldc_can.union(fin)

    # Integrated inverter/controller end-cap + high-current connector block
    bldc_inverter = (
        cq.Workplane("YZ")
        .workplane(offset=-414.0)
        .center(sy, sz)
        .rect(68.0, 68.0)
        .extrude(26.0)
        .edges("|X")
        .fillet(10.0)
        .union(cq.Workplane("YZ").workplane(offset=-404.0).center(sy - 30.0, sz + 22.0).rect(20.0, 18.0).extrude(16.0))
    )
    bldc_motor = bldc_shaft.union(bldc_flange).union(bldc_can).union(bldc_inverter)

    return {
        "clutch_flywheel": flywheel.union(starter_ring),
        "clutch_friction_disc": disc_lining,
        "clutch_disc_hub": disc_hub,
        "clutch_pressure_plate": pressure_plate,
        "clutch_csc_bearing": csc,
        "clutch_hydro_line": hydro_line,
        "starter_pinion_11t": pinion,
        "bldc_tow_motor": bldc_motor,
    }
