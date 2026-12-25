from typing import Dict
import cadquery as cq
from config.params import (
    BELLHOUSING_ROUND_FLANGE,
    GM_ROUND_FLANGE,
    HELICOIL_STI_TAP_MM,
    HM290,
)
from core.primitives import (
    get_gm_round_bolt_coords,
    get_rect_perimeter_bolt_coords,
    get_round_bolt_coords,
    make_bearing_sleeve,
)


def build_hm290_housing() -> Dict[str, cq.Workplane]:
    """
    Multi-piece machinable 6061-T651 HM290 assembly:
    - Front case half (X = -435.0 to -215.0) with split flange & front 4140 sleeves
    - Rear case half (X = -215.0 to 0.0) with split flange, GM 6-bolt rear flange & shift-tower pad
    - Separate bolt-on bellhousing cone (X = -600.0 to -435.0) with round engine bolt pattern
    - Bolt-on shift tower cover plate
    """
    cd = HM290["center_distance_mm"]
    case_len = HM290["case_length_mm"]
    split_x = HM290["case_split_x_mm"]     # -215.0
    front_len = split_x - (-case_len)      # 220.0 mm
    rear_len = 0.0 - split_x               # 215.0 mm
    bell_len = HM290["bellhousing_depth_mm"]
    wall = HM290["wall_thickness_mm"]
    sleeve_wall = HM290["sleeve_wall_mm"]
    flange_w = HM290["split_flange_width_mm"]
    flange_t = HM290["split_flange_thick_mm"]

    outer_y = 190.0 + (2.0 * wall)
    outer_z = 255.0 + (2.0 * wall)
    inner_y = 168.0
    inner_z = 232.0
    split_y = outer_y + (2.0 * flange_w)
    split_z = outer_z + (2.0 * flange_w)
    tap_38 = HELICOIL_STI_TAP_MM["3/8-16_HELICOIL"]
    tap_516 = HELICOIL_STI_TAP_MM["5/16-18_HELICOIL"]

    # --- 4140 Pre-Hard Steel Bearing Sleeves ---
    in_sleeve, in_al_bore = make_bearing_sleeve(72.0, sleeve_wall, 24.0)
    in_sleeve = in_sleeve.translate((-case_len, 0, 0))

    rear_sleeve, rear_al_bore = make_bearing_sleeve(80.0, sleeve_wall, 26.0)
    rear_sleeve = rear_sleeve.translate((-26.0, 0, 0))

    cs_f_sleeve, cs_f_al_bore = make_bearing_sleeve(62.0, sleeve_wall, 22.0)
    cs_f_sleeve = cs_f_sleeve.translate((-case_len, 0, -cd))

    cs_r_sleeve, cs_r_al_bore = make_bearing_sleeve(62.0, sleeve_wall, 22.0)
    cs_r_sleeve = cs_r_sleeve.translate((-22.0, 0, -cd))

    # --- 1. FRONT CASE HALF (X = -435.0 to -215.0) ---
    front_outer = (
        cq.Workplane("YZ")
        .workplane(offset=-case_len)
        .center(0, -cd / 2.0)
        .rect(outer_y, outer_z)
        .extrude(front_len)
        .edges("|X")
        .fillet(22.0)
    )
    front_split_flange = (
        cq.Workplane("YZ")
        .workplane(offset=split_x - flange_t)
        .center(0, -cd / 2.0)
        .rect(split_y, split_z)
        .extrude(flange_t)
        .edges("|X")
        .fillet(16.0)
    )
    front_cavity = (
        cq.Workplane("YZ")
        .workplane(offset=-case_len + 24.0)
        .center(0, -cd / 2.0)
        .rect(inner_y, inner_z)
        .extrude(front_len - 24.0)
        .edges("|X")
        .fillet(16.0)
    )
    front_half = front_outer.union(front_split_flange).cut(front_cavity)

    # Front bearing bores + input lip-seal counterbore + bellhousing bolt face holes
    front_half = (
        front_half.cut(cq.Workplane("YZ").workplane(offset=-case_len).circle(in_al_bore / 2.0).extrude(26.0))
        .cut(cq.Workplane("YZ").workplane(offset=-case_len).circle(52.0 / 2.0).extrude(10.0))
        .cut(cq.Workplane("YZ").workplane(offset=-case_len).center(0, -cd).circle(cs_f_al_bore / 2.0).extrude(24.0))
    )

    # Front split-flange Helicoil STI tapped holes (facing +X)
    split_pts_world = get_rect_perimeter_bolt_coords(split_y, split_z, 11.0, nx=4, ny=4)
    split_pts_rel = [(y, z - (cd / 2.0)) for (y, z) in split_pts_world]
    front_half = (
        front_half.cut(
            cq.Workplane("YZ")
            .workplane(offset=split_x)
            .pushPoints(split_pts_rel)
            .circle(tap_38 / 2.0)
            .extrude(-flange_t)
        )
    )

    # Front face round bolt pattern for bolt-on bellhousing
    bell_mount_pts = get_round_bolt_coords(230.0, 6, start_angle_deg=30.0)
    front_half = (
        front_half.cut(
            cq.Workplane("YZ")
            .workplane(offset=-case_len)
            .pushPoints(bell_mount_pts)
            .circle(tap_38 / 2.0)
            .extrude(20.0)
        )
    )

    # --- 2. REAR CASE HALF (X = -215.0 to 0.0) ---
    rear_outer = (
        cq.Workplane("YZ")
        .workplane(offset=split_x)
        .center(0, -cd / 2.0)
        .rect(outer_y, outer_z)
        .extrude(rear_len)
        .edges("|X")
        .fillet(22.0)
    )
    rear_split_flange = (
        cq.Workplane("YZ")
        .workplane(offset=split_x)
        .center(0, -cd / 2.0)
        .rect(split_y, split_z)
        .extrude(flange_t)
        .edges("|X")
        .fillet(16.0)
    )
    rear_cavity = (
        cq.Workplane("YZ")
        .workplane(offset=split_x)
        .center(0, -cd / 2.0)
        .rect(inner_y, inner_z)
        .extrude(rear_len - 26.0)
        .edges("|X")
        .fillet(16.0)
    )
    rear_half = rear_outer.union(rear_split_flange).cut(rear_cavity)

    # Rear GM 6-bolt round flange at X = 0.0
    rear_flange = cq.Workplane("YZ").workplane(offset=-24.0).circle(127.0).extrude(24.0)
    rear_half = rear_half.union(rear_flange)

    # Bearing bores + rear pilot register + split flange clearance holes
    rear_half = (
        rear_half.cut(cq.Workplane("YZ").workplane(offset=-26.0).circle(rear_al_bore / 2.0).extrude(26.0))
        .cut(cq.Workplane("YZ").workplane(offset=-6.35).circle(GM_ROUND_FLANGE["pilot_bore_dia_mm"] / 2.0).extrude(6.35))
        .cut(cq.Workplane("YZ").workplane(offset=-24.0).center(0, -cd).circle(cs_r_al_bore / 2.0).extrude(24.0))
        .cut(
            cq.Workplane("YZ")
            .workplane(offset=split_x)
            .pushPoints(split_pts_rel)
            .circle(10.3 / 2.0)
            .extrude(flange_t)
        )
    )

    # Rear GM 6-bolt Helicoil STI tapped holes
    rear_half = (
        rear_half.faces(">X")
        .workplane()
        .pushPoints(get_gm_round_bolt_coords())
        .hole(diameter=tap_38, depth=22.0)
    )

    # Shift tower opening & bolt-on mounting pad (+Z top face)
    tower_z_top = (outer_z / 2.0) - (cd / 2.0)
    tower_cut = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top - 25.0)
        .center(-115.0, 0.0)
        .rect(86.0, 74.0)
        .extrude(35.0)
    )
    rear_half = rear_half.cut(tower_cut)

    tower_bolt_pts = get_rect_perimeter_bolt_coords(116.0, 104.0, 9.0, nx=3, ny=3)
    tower_bolt_abs = [(-115.0 + x, y) for (x, y) in tower_bolt_pts]
    rear_half = (
        rear_half.cut(
            cq.Workplane("XY")
            .workplane(offset=tower_z_top)
            .pushPoints(tower_bolt_abs)
            .circle(tap_516 / 2.0)
            .extrude(-14.0)
        )
    )

    # --- 3. SHIFT TOWER COVER PLATE (Bolt-on 6061-T651) ---
    shift_cover = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top)
        .center(-115.0, 0.0)
        .rect(116.0, 104.0)
        .extrude(12.0)
        .edges("|Z")
        .fillet(8.0)
    )
    turret_boss = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top + 12.0)
        .center(-115.0, 0.0)
        .circle(26.0)
        .circle(16.0)
        .extrude(26.0)
    )
    shift_cover = (
        shift_cover.union(turret_boss)
        .cut(cq.Workplane("XY").workplane(offset=tower_z_top).center(-115.0, 0.0).circle(16.0).extrude(12.0))
        .cut(cq.Workplane("XY").workplane(offset=tower_z_top).pushPoints(tower_bolt_abs).circle(8.6 / 2.0).extrude(12.0))
    )

    # --- 4. BOLT-ON BELLHOUSING CONE WITH ROUND ENGINE PATTERN (X = -600.0 to -435.0) ---
    bh = BELLHOUSING_ROUND_FLANGE
    bell_x0 = -case_len - bell_len
    bell_cone_outer = (
        cq.Workplane("YZ")
        .workplane(offset=bell_x0)
        .circle(bh["pilot_bore_dia_mm"] / 2.0 + 18.0)
        .workplane(offset=bell_len)
        .circle(132.0)
        .loft()
    )
    bell_cone_inner = (
        cq.Workplane("YZ")
        .workplane(offset=bell_x0)
        .circle(bh["pilot_bore_dia_mm"] / 2.0)
        .workplane(offset=bell_len - 18.0)
        .circle(114.0)
        .loft()
    )
    bellhousing = bell_cone_outer.cut(bell_cone_inner)

    # Engine-side round mounting flange at X = -600.0
    eng_flange = (
        cq.Workplane("YZ")
        .workplane(offset=bell_x0)
        .circle(bh["outer_dia_mm"] / 2.0)
        .circle(bh["pilot_bore_dia_mm"] / 2.0)
        .extrude(bh["flange_thick_mm"])
    )
    eng_bolt_pts = get_round_bolt_coords(bh["bolt_circle_dia_mm"], bh["bolt_count"], start_angle_deg=22.5)
    eng_dowel_pts = get_round_bolt_coords(bh["bolt_circle_dia_mm"], 2, start_angle_deg=0.0)
    eng_flange = (
        eng_flange.cut(
            cq.Workplane("YZ").workplane(offset=bell_x0).pushPoints(eng_bolt_pts).circle(10.3 / 2.0).extrude(bh["flange_thick_mm"])
        ).cut(
            cq.Workplane("YZ").workplane(offset=bell_x0).pushPoints(eng_dowel_pts).circle(bh["dowel_dia_mm"] / 2.0).extrude(bh["flange_thick_mm"])
        )
    )

    # Rear bolt-on flange mating to HM290 front face at X = -435.0
    bell_rear_flange = (
        cq.Workplane("YZ")
        .workplane(offset=-case_len - 14.0)
        .circle(134.0)
        .circle(92.0)
        .extrude(14.0)
        .cut(cq.Workplane("YZ").workplane(offset=-case_len - 14.0).pushPoints(bell_mount_pts).circle(10.3 / 2.0).extrude(14.0))
    )

    bellhousing = bellhousing.union(eng_flange).union(bell_rear_flange)

    # HM290 Fill Plug Boss (+Y side of rear half) & Drain Plug Boss (-Z bottom of rear half)
    hm_y_side = outer_y / 2.0
    hm_z_bot = -(outer_z / 2.0) - (cd / 2.0)
    hm_fill_boss = (
        cq.Workplane("XZ")
        .workplane(offset=-hm_y_side)
        .center(-115.0, -35.0)
        .circle(15.0)
        .extrude(-9.0)
    )
    hm_drain_boss = (
        cq.Workplane("XY")
        .workplane(offset=hm_z_bot)
        .center(-115.0, 0.0)
        .circle(15.0)
        .extrude(-9.0)
    )
    rear_half = rear_half.union(hm_fill_boss).union(hm_drain_boss)

    hm_fill_plug = (
        cq.Workplane("XZ")
        .workplane(offset=-(hm_y_side + 9.0))
        .center(-115.0, -35.0)
        .polygon(6, 20.0)
        .extrude(-9.0)
    )
    hm_drain_plug = (
        cq.Workplane("XY")
        .workplane(offset=hm_z_bot - 9.0)
        .center(-115.0, 0.0)
        .polygon(6, 20.0)
        .extrude(-9.0)
    )

    # Integrated BLDC "TOW" motor mounting boss/pocket on lower passenger bellhousing (-22 deg)
    import math as _m
    _ang = _m.radians(-22.0)
    _by = 153.75 * _m.cos(_ang)
    _bz = 153.75 * _m.sin(_ang)
    bldc_pocket = (
        cq.Workplane("YZ")
        .workplane(offset=-528.0)
        .center(_by, _bz)
        .circle(46.0)
        .circle(22.0)
        .extrude(26.0)
    )
    bellhousing = bellhousing.union(bldc_pocket)

    return {
        "case_front": front_half,
        "hm_fill_plug": hm_fill_plug,
        "hm_drain_plug": hm_drain_plug,
        "case_rear": rear_half,
        "shift_tower_cover": shift_cover,
        "bellhousing": bellhousing,
        "input_sleeve": in_sleeve,
        "rear_main_sleeve": rear_sleeve,
        "cs_front_sleeve": cs_f_sleeve,
        "cs_rear_sleeve": cs_r_sleeve,
    }
