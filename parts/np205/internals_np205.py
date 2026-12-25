import math
from typing import Dict
import cadquery as cq
from config.params import ADAPTER_SPACER, DETAIL_LEVEL, NP205
from core.primitives import make_gear, make_splined_cylinder, normal_module_for_cd


def build_np205_internals() -> Dict[str, cq.Workplane]:
    """
    v5.2 NP205 Internals:
    - Fixed front-to-rear transfer ratio to exact 1.00:1 (25T Input -> 29T Idler -> 25T Front Output)
    - Shrunk idler pitch diameter from 157.8 mm down to 128.1 mm (~30 mm more case clearance)
    - Unified one-piece hubbed idler cluster with 58 mm connecting barrel & 68 mm thrust shoulders
    """
    x0 = ADAPTER_SPACER["thickness_mm"]
    case_len = NP205["case_length_mm"]    # 385.0 mm
    iy = NP205["idler_offset_y_mm"]
    iz = NP205["idler_offset_z_mm"]
    fy = NP205["front_out_offset_y_mm"]
    fz = NP205["front_out_offset_z_mm"]

    cd_drop = math.hypot(iy, iz)          # 119.2812 mm
    helix_deg = 16.0

    # --- SHAFTS ---
    in_shaft = make_splined_cylinder(
        NP205["input_spline"]["id_mm"],
        NP205["input_spline"]["count"],
        length_mm=95.0,
        is_internal=True,
        outer_shell_dia_mm=56.0,
        detail_level=DETAIL_LEVEL,
    ).translate((x0, 0, 0))

    rear_out = cq.Workplane("YZ").workplane(offset=x0 + 95.0).circle(20.0).extrude(case_len - 105.0).union(
        make_splined_cylinder(
            NP205["rear_output_spline"]["od_mm"],
            NP205["rear_output_spline"]["count"],
            length_mm=70.0,
            detail_level=DETAIL_LEVEL,
        ).translate((x0 + case_len - 10.0, 0, 0))
    )

    idler_shaft = (
        cq.Workplane("YZ")
        .workplane(offset=x0 + 25.0)
        .center(iy, iz)
        .circle(19.0)
        .extrude(case_len - 50.0)
    )

    front_out = (
        cq.Workplane("YZ")
        .workplane(offset=x0 + 15.0)
        .center(fy, fz)
        .circle(19.0)
        .extrude(case_len - 40.0)
        .union(
            make_splined_cylinder(
                NP205["front_output_spline"]["od_mm"],
                NP205["front_output_spline"]["count"],
                length_mm=65.0,
                detail_level=DETAIL_LEVEL,
            ).translate((x0 - 50.0, fy, fz))
        )
    )

    # --- GEARS: Exact 1.00:1 Front/Rear Match (25T -> 29T -> 25T) ---
    z_in = 25
    z_idler = 29
    z_front = 25
    mn = normal_module_for_cd(z_in, z_idler, cd_drop, helix_deg)

    g_in_x = x0 + 115.0
    g_in_w = 34.0
    g_drv_x = x0 + 245.0
    g_drv_w = 32.0

    input_gear = make_gear(mn, z_in, g_in_w, 38.0, helix_angle_deg=helix_deg, detail_level=DETAIL_LEVEL).translate((g_in_x, 0, 0))
    idler_front_gear = make_gear(mn, z_idler, g_in_w, 38.0, helix_angle_deg=-helix_deg, phase_deg=180.0 / z_idler, detail_level=DETAIL_LEVEL).translate((g_in_x, iy, iz))
    idler_rear_gear = make_gear(mn, z_idler, g_drv_w, 38.0, helix_angle_deg=-helix_deg, detail_level=DETAIL_LEVEL).translate((g_drv_x, iy, iz))
    front_out_gear = make_gear(mn, z_front, g_drv_w, 38.0, helix_angle_deg=helix_deg, phase_deg=180.0 / z_front, detail_level=DETAIL_LEVEL).translate((g_drv_x, fy, fz))

    # One-piece stepped connecting hub barrel between the two idler gears (zero air gap)
    hub_barrel = (
        cq.Workplane("YZ")
        .workplane(offset=g_in_x + g_in_w)
        .center(iy, iz)
        .circle(58.0 / 2.0)
        .circle(38.0 / 2.0)
        .extrude(g_drv_x - (g_in_x + g_in_w))
    )
    shoulder_f = (
        cq.Workplane("YZ")
        .workplane(offset=g_in_x + g_in_w)
        .center(iy, iz)
        .circle(68.0 / 2.0)
        .circle(38.0 / 2.0)
        .extrude(8.0)
    )
    shoulder_r = (
        cq.Workplane("YZ")
        .workplane(offset=g_drv_x - 8.0)
        .center(iy, iz)
        .circle(68.0 / 2.0)
        .circle(38.0 / 2.0)
        .extrude(8.0)
    )
    idler_cluster = idler_front_gear.union(hub_barrel).union(shoulder_f).union(shoulder_r).union(idler_rear_gear)

    return {
        "input_shaft": in_shaft,
        "rear_output_shaft": rear_out,
        "idler_shaft": idler_shaft,
        "front_output_shaft": front_out,
        "input_gear": input_gear,
        "idler_gear_cluster": idler_cluster,
        "front_output_gear": front_out_gear,
    }
