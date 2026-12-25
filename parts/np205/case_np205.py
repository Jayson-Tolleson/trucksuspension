from typing import Dict
import cadquery as cq
from config.params import ADAPTER_SPACER, GM_ROUND_FLANGE, HELICOIL_STI_TAP_MM, NP205
from core.primitives import (
    get_gm_round_bolt_coords,
    get_rect_perimeter_bolt_coords,
    get_round_bolt_coords,
    make_bearing_sleeve,
)


def build_np205_housing() -> Dict[str, cq.Workplane]:
    """
    Multi-piece machinable 7075-T651 NP205 assembly:
    - Main billet housing (X = +44.45 to +374.45) with PTO window, rear inspection window,
      drain/fill port bosses, bottom crossmember pad, and 4140 steel bearing sleeves.
    - Bolt-on PTO cover plate
    - Bolt-on rear inspection cover plate
    - Front output bolt-on bearing retainer (with lip-seal counterbore)
    - Rear output bolt-on bearing retainer (with lip-seal counterbore)
    """
    x0 = ADAPTER_SPACER["thickness_mm"]
    case_len = NP205["case_length_mm"]
    wall = NP205["wall_thickness_mm"]
    sleeve_wall = NP205["sleeve_wall_mm"]
    iy, iz = NP205["idler_offset_y_mm"], NP205["idler_offset_z_mm"]
    fy, fz = NP205["front_out_offset_y_mm"], NP205["front_out_offset_z_mm"]
    ret_t = NP205["retainer_flange_thick_mm"]
    seal_d = NP205["seal_bore_dia_mm"]
    seal_h = NP205["seal_depth_mm"]
    tap_516 = HELICOIL_STI_TAP_MM["5/16-18_HELICOIL"]
    tap_38 = HELICOIL_STI_TAP_MM["3/8-16_HELICOIL"]

    outer_y = 186.0 + (2.0 * wall)   # 208.0 mm narrow vertical width
    outer_z = 398.0 + (2.0 * wall)   # 420.0 mm vertical drop height
    inner_y = 184.0
    inner_z = 396.0

    # --- 4140 Pre-Hard Steel Bearing Sleeves (0.1875" wall) ---
    in_sleeve, in_al_bore = make_bearing_sleeve(NP205["input_bearing_od_mm"], sleeve_wall, 30.0)
    in_sleeve = in_sleeve.translate((x0, 0, 0))

    rear_sleeve, rear_al_bore = make_bearing_sleeve(72.0, sleeve_wall, 28.0)
    rear_sleeve = rear_sleeve.translate((x0 + case_len - 28.0, 0, 0))

    idler_f_sleeve, idler_al_bore = make_bearing_sleeve(68.0, sleeve_wall, 24.0)
    idler_f_sleeve = idler_f_sleeve.translate((x0, iy, iz))

    idler_r_sleeve, _ = make_bearing_sleeve(68.0, sleeve_wall, 24.0)
    idler_r_sleeve = idler_r_sleeve.translate((x0 + case_len - 24.0, iy, iz))

    front_out_sleeve, front_al_bore = make_bearing_sleeve(72.0, sleeve_wall, 28.0)
    front_out_sleeve = front_out_sleeve.translate((x0, fy, fz))

    # --- MAIN 7075-T651 BILLET CASE ---
    outer = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(iy, iz)
        .rect(outer_y, outer_z)
        .extrude(case_len)
        .edges("|X")
        .fillet(24.0)
    )
    inner = (
        cq.Workplane("YZ")
        .workplane(offset=x0 + 28.0)
        .center(iy, iz)
        .rect(inner_y, inner_z)
        .extrude(case_len - 56.0)
        .edges("|X")
        .fillet(18.0)
    )
    case_body = outer.cut(inner)

    # Bearing bores + GM 6-bolt front face holes
    case_body = (
        case_body.cut(cq.Workplane("YZ").workplane(offset=x0).circle(in_al_bore / 2.0).extrude(30.0))
        .cut(cq.Workplane("YZ").workplane(offset=x0 + case_len - 28.0).circle(rear_al_bore / 2.0).extrude(28.0))
        .cut(cq.Workplane("YZ").workplane(offset=x0).center(iy, iz).circle(idler_al_bore / 2.0).extrude(26.0))
        .cut(cq.Workplane("YZ").workplane(offset=x0 + case_len - 26.0).center(iy, iz).circle(idler_al_bore / 2.0).extrude(26.0))
        .cut(cq.Workplane("YZ").workplane(offset=x0).center(fy, fz).circle(front_al_bore / 2.0).extrude(28.0))
        .cut(cq.Workplane("YZ").workplane(offset=x0).pushPoints(get_gm_round_bolt_coords()).circle(tap_38 / 2.0).extrude(24.0))
    )

    # Front 139.7 mm male pilot register lip for adapter mating
    front_pilot = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 6.0)
        .circle(GM_ROUND_FLANGE["pilot_bore_dia_mm"] / 2.0)
        .circle(in_al_bore / 2.0)
        .extrude(6.0)
    )
    case_body = case_body.union(front_pilot)

    # Passenger-side PTO window (+Y face) & bolt pattern
    # Note: cq.Workplane("XZ") normal points along -Y, so world +Y uses offset=-pto_y_face
    pto_len, pto_h, pto_t = NP205["pto_cover_size_mm"]
    pto_y_face = iy + (outer_y / 2.0)
    pto_x_ctr = x0 + (case_len / 2.0)
    pto_cut = (
        cq.Workplane("XZ")
        .workplane(offset=-pto_y_face)
        .center(pto_x_ctr, iz)
        .rect(pto_len - 34.0, pto_h - 34.0)
        .extrude(36.0)
    )
    pto_bolt_pts = get_rect_perimeter_bolt_coords(pto_len, pto_h, 9.0, nx=4, ny=3)
    pto_bolt_abs = [(pto_x_ctr + x, iz + z) for (x, z) in pto_bolt_pts]
    case_body = (
        case_body.cut(pto_cut)
        .cut(cq.Workplane("XZ").workplane(offset=-pto_y_face).pushPoints(pto_bolt_abs).circle(tap_516 / 2.0).extrude(16.0))
    )

    # PTO cover plate flush on passenger-side +Y face
    pto_cover = (
        cq.Workplane("XZ")
        .workplane(offset=-pto_y_face)
        .center(pto_x_ctr, iz)
        .rect(pto_len, pto_h)
        .extrude(-pto_t)
        .edges("|Y")
        .fillet(8.0)
        .cut(cq.Workplane("XZ").workplane(offset=-pto_y_face).pushPoints(pto_bolt_abs).circle(8.6 / 2.0).extrude(-pto_t))
    )

    # Rear inspection window (+X face below rear output)
    insp_w, insp_h, insp_t = 120.0, 90.0, 12.0
    insp_x_face = x0 + case_len
    insp_y_ctr, insp_z_ctr = 0.0, iz - 45.0   # centered straight below rear output yoke
    insp_bolt_pts = get_rect_perimeter_bolt_coords(insp_w, insp_h, 9.0, nx=3, ny=3)
    insp_bolt_abs = [(insp_y_ctr + y, insp_z_ctr + z) for (y, z) in insp_bolt_pts]
    case_body = (
        case_body.cut(
            cq.Workplane("YZ").workplane(offset=insp_x_face).center(insp_y_ctr, insp_z_ctr).rect(insp_w - 30.0, insp_h - 30.0).extrude(-32.0)
        )
        .cut(cq.Workplane("YZ").workplane(offset=insp_x_face).pushPoints(insp_bolt_abs).circle(tap_516 / 2.0).extrude(-16.0))
    )

    inspection_cover = (
        cq.Workplane("YZ")
        .workplane(offset=insp_x_face)
        .center(insp_y_ctr, insp_z_ctr)
        .rect(insp_w, insp_h)
        .extrude(insp_t)
        .edges("|X")
        .fillet(8.0)
        .cut(cq.Workplane("YZ").workplane(offset=insp_x_face).pushPoints(insp_bolt_abs).circle(8.6 / 2.0).extrude(insp_t))
    )

    # Front output bearing retainer (bolt-on at X = x0 - ret_t)
    ret_f_bolts = get_round_bolt_coords(112.0, 6)
    ret_f_bolts_abs = [(fy + y, fz + z) for (y, z) in ret_f_bolts]
    case_body = case_body.cut(
        cq.Workplane("YZ").workplane(offset=x0).pushPoints(ret_f_bolts_abs).circle(tap_516 / 2.0).extrude(16.0)
    )
    front_retainer = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - ret_t)
        .center(fy, fz)
        .circle(68.0)
        .circle(36.0 / 2.0)
        .extrude(ret_t)
        .cut(cq.Workplane("YZ").workplane(offset=x0 - ret_t).center(fy, fz).circle(seal_d / 2.0).extrude(seal_h))
        .cut(cq.Workplane("YZ").workplane(offset=x0 - ret_t).pushPoints(ret_f_bolts_abs).circle(8.6 / 2.0).extrude(ret_t))
    )

    # Rear output bearing retainer (bolt-on at X = x0 + case_len)
    ret_r_bolts = get_round_bolt_coords(112.0, 6)
    case_body = case_body.cut(
        cq.Workplane("YZ").workplane(offset=insp_x_face).pushPoints(ret_r_bolts).circle(tap_516 / 2.0).extrude(-16.0)
    )
    rear_retainer = (
        cq.Workplane("YZ")
        .workplane(offset=insp_x_face)
        .circle(68.0)
        .circle(38.0 / 2.0)
        .extrude(ret_t)
        .cut(cq.Workplane("YZ").workplane(offset=insp_x_face + ret_t - seal_h).circle(seal_d / 2.0).extrude(seal_h))
        .cut(cq.Workplane("YZ").workplane(offset=insp_x_face).pushPoints(ret_r_bolts).circle(8.6 / 2.0).extrude(ret_t))
    )

    # Bottom crossmember mount pad (-Z face)
    case_z_bot = iz - (outer_z / 2.0)
    mount_pad = (
        cq.Workplane("XY")
        .workplane(offset=case_z_bot)
        .center(x0 + case_len * 0.5, iy)
        .rect(120.0, 140.0)
        .extrude(-16.0)
        .cut(
            cq.Workplane("XY")
            .workplane(offset=case_z_bot - 16.0)
            .pushPoints([(x0 + case_len * 0.5, iy - 40.0), (x0 + case_len * 0.5, iy + 40.0)])
            .circle(11.5 / 2.0)
            .extrude(16.0)
        )
    )
    case_body = case_body.union(mount_pad)

    # NP205 Fill Plug Boss (+Y side) & Drain Plug Boss (-Z bottom)
    # Fill plug at idler centerline height (Z = iz = -119.28 mm) so upper range pack splashes without flooding seals
    np_fill_boss = (
        cq.Workplane("XZ")
        .workplane(offset=-pto_y_face)
        .center(x0 + 85.0, iz)
        .circle(16.0)
        .extrude(-10.0)
    )
    np_drain_boss = (
        cq.Workplane("XY")
        .workplane(offset=case_z_bot)
        .center(x0 + 95.0, iy)
        .circle(16.0)
        .extrude(-10.0)
    )
    case_body = case_body.union(np_fill_boss).union(np_drain_boss)

    np_fill_plug = (
        cq.Workplane("XZ")
        .workplane(offset=-(pto_y_face + 10.0))
        .center(x0 + 85.0, iz)
        .polygon(6, 22.0)
        .extrude(-10.0)
    )
    np_drain_plug = (
        cq.Workplane("XY")
        .workplane(offset=case_z_bot - 10.0)
        .center(x0 + 95.0, iy)
        .polygon(6, 22.0)
        .extrude(-10.0)
    )

    return {
        "case_body": case_body,
        "np_fill_plug": np_fill_plug,
        "np_drain_plug": np_drain_plug,
        "pto_cover": pto_cover,
        "inspection_cover": inspection_cover,
        "front_retainer": front_retainer,
        "rear_retainer": rear_retainer,
        "input_sleeve": in_sleeve,
        "rear_sleeve": rear_sleeve,
        "idler_front_sleeve": idler_f_sleeve,
        "idler_rear_sleeve": idler_r_sleeve,
        "front_output_sleeve": front_out_sleeve,
    }
