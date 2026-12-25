from typing import Dict
import cadquery as cq
from config.params import DETAIL_LEVEL, HM290
from core.primitives import make_gear, normal_module_for_cd


def build_hm290_gears() -> Dict[str, cq.Workplane]:
    cd = HM290["center_distance_mm"]
    helix_deg = 22.0
    main_bore = 38.0
    cs_bore = 36.0

    # (name, x_pos, width_mm, z_main, z_counter)
    gear_stack = [
        ("input_head", -385.0, 28.0, 26, 34),
        ("gear_3rd", -310.0, 24.0, 31, 29),
        ("gear_2nd", -255.0, 26.0, 38, 22),
        ("gear_1st", -195.0, 28.0, 44, 14),
        ("gear_5th_od", -115.0, 24.0, 21, 39),
    ]

    gears: Dict[str, cq.Workplane] = {}
    counter_cluster = None

    for name, x_pos, width_mm, z_main, z_counter in gear_stack:
        mn = normal_module_for_cd(z_main, z_counter, cd, helix_deg)
        main_g = make_gear(mn, z_main, width_mm, main_bore, helix_angle_deg=helix_deg, detail_level=DETAIL_LEVEL).translate((x_pos, 0, 0))
        cs_g = make_gear(
            mn,
            z_counter,
            width_mm,
            cs_bore,
            helix_angle_deg=-helix_deg,
            phase_deg=180.0 / z_counter,
            detail_level=DETAIL_LEVEL,
        ).translate((x_pos, 0, -cd))

        gears[name] = main_g
        counter_cluster = cs_g if counter_cluster is None else counter_cluster.union(cs_g)

    rev_idler = make_gear(2.8, 17, 22.0, 20.0, helix_angle_deg=0.0, detail_level=DETAIL_LEVEL).translate((-80.0, 68.0, -45.0))
    gears["reverse_idler"] = rev_idler
    gears["counter_cluster"] = counter_cluster
    return gears
