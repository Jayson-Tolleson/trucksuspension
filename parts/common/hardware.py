from typing import List, Tuple
import cadquery as cq


def make_bearing_envelope(
    id_mm: float,
    od_mm: float,
    width_mm: float,
    axis_center_yz: Tuple[float, float] = (0.0, 0.0),
    x_pos_mm: float = 0.0,
) -> cq.Workplane:
    """
    Creates a realistic bearing visual solid (outer race, inner race, and recessed cage/ball band)
    extruded along +X starting at `x_pos_mm`.
    """
    cy, cz = axis_center_yz
    r_in = id_mm / 2.0
    r_out = od_mm / 2.0
    radial_span = r_out - r_in
    r_inner_race_out = r_in + (radial_span * 0.32)
    r_outer_race_in = r_out - (radial_span * 0.32)

    inner_race = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm)
        .center(cy, cz)
        .circle(r_inner_race_out)
        .circle(r_in)
        .extrude(width_mm)
    )
    outer_race = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm)
        .center(cy, cz)
        .circle(r_out)
        .circle(r_outer_race_in)
        .extrude(width_mm)
    )
    cage_band = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm + (width_mm * 0.15))
        .center(cy, cz)
        .circle(r_outer_race_in)
        .circle(r_inner_race_out)
        .extrude(width_mm * 0.70)
    )
    return inner_race.union(outer_race).union(cage_band)


def make_lip_seal(
    shaft_dia_mm: float,
    bore_dia_mm: float,
    width_mm: float,
    axis_center_yz: Tuple[float, float] = (0.0, 0.0),
    x_pos_mm: float = 0.0,
) -> cq.Workplane:
    """Creates a radial oil lip seal ring along +X."""
    cy, cz = axis_center_yz
    return (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm)
        .center(cy, cz)
        .circle(bore_dia_mm / 2.0)
        .circle(shaft_dia_mm / 2.0)
        .extrude(width_mm)
    )


def make_synchro_assembly(
    bore_dia_mm: float,
    outer_dia_mm: float,
    width_mm: float,
    x_pos_mm: float,
) -> Tuple[cq.Workplane, cq.Workplane]:
    """
    Creates an HM290 synchronizer unit along X:
    - Returns (steel_hub_and_sleeve, bronze_blocker_rings)
    """
    sleeve_w = width_mm * 0.56
    ring_w = width_mm * 0.18
    sleeve = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm + ((width_mm - sleeve_w) / 2.0))
        .circle(outer_dia_mm / 2.0)
        .circle(bore_dia_mm / 2.0)
        .extrude(sleeve_w)
    )
    ring_f = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm)
        .circle((outer_dia_mm - 8.0) / 2.0)
        .circle((bore_dia_mm + 4.0) / 2.0)
        .extrude(ring_w)
    )
    ring_r = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm + width_mm - ring_w)
        .circle((outer_dia_mm - 8.0) / 2.0)
        .circle((bore_dia_mm + 4.0) / 2.0)
        .extrude(ring_w)
    )
    return sleeve, ring_f.union(ring_r)


def make_companion_yoke(
    spline_od_mm: float,
    length_mm: float,
    axis_center_yz: Tuple[float, float],
    x_pos_mm: float,
    flange_dia_mm: float = 96.0,
) -> cq.Workplane:
    """Creates a companion output yoke/flange coupling along +X."""
    cy, cz = axis_center_yz
    hub = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm)
        .center(cy, cz)
        .circle((spline_od_mm + 24.0) / 2.0)
        .circle(spline_od_mm / 2.0)
        .extrude(length_mm)
    )
    flange = (
        cq.Workplane("YZ")
        .workplane(offset=x_pos_mm + length_mm - 12.0)
        .center(cy, cz)
        .circle(flange_dia_mm / 2.0)
        .circle(spline_od_mm / 2.0)
        .extrude(12.0)
    )
    return hub.union(flange)


def make_shcs_array_x(
    bolt_pts_yz: List[Tuple[float, float]],
    x_head_face_mm: float,
    shank_dia_mm: float = 9.525,
    head_dia_mm: float = 14.3,
    head_height_mm: float = 9.5,
    shank_len_mm: float = 28.0,
    direction: float = 1.0,
) -> cq.Workplane:
    """
    Creates a fused array of Socket Head Cap Screws aligned along the X axis.
    `direction = +1.0` means shank points +X, head extends -X from `x_head_face_mm`.
    `direction = -1.0` means shank points -X, head extends +X from `x_head_face_mm`.
    """
    heads = (
        cq.Workplane("YZ")
        .workplane(offset=x_head_face_mm)
        .pushPoints(bolt_pts_yz)
        .circle(head_dia_mm / 2.0)
        .extrude(-direction * head_height_mm)
    )
    shanks = (
        cq.Workplane("YZ")
        .workplane(offset=x_head_face_mm)
        .pushPoints(bolt_pts_yz)
        .circle(shank_dia_mm / 2.0)
        .extrude(direction * shank_len_mm)
    )
    return heads.union(shanks)


def make_shcs_array_y(
    bolt_pts_xz: List[Tuple[float, float]],
    y_head_face_mm: float,
    shank_dia_mm: float = 7.9,
    head_dia_mm: float = 12.0,
    head_height_mm: float = 7.9,
    shank_len_mm: float = 18.0,
    direction: float = -1.0,
) -> cq.Workplane:
    """Creates a fused array of SHCS aligned along the Y axis."""
    heads = (
        cq.Workplane("XZ")
        .workplane(offset=y_head_face_mm)
        .pushPoints(bolt_pts_xz)
        .circle(head_dia_mm / 2.0)
        .extrude(-direction * head_height_mm)
    )
    shanks = (
        cq.Workplane("XZ")
        .workplane(offset=y_head_face_mm)
        .pushPoints(bolt_pts_xz)
        .circle(shank_dia_mm / 2.0)
        .extrude(direction * shank_len_mm)
    )
    return heads.union(shanks)


def make_shcs_array_z(
    bolt_pts_xy: List[Tuple[float, float]],
    z_head_face_mm: float,
    shank_dia_mm: float = 7.9,
    head_dia_mm: float = 12.0,
    head_height_mm: float = 7.9,
    shank_len_mm: float = 18.0,
    direction: float = -1.0,
) -> cq.Workplane:
    """Creates a fused array of SHCS aligned along the Z axis."""
    heads = (
        cq.Workplane("XY")
        .workplane(offset=z_head_face_mm)
        .pushPoints(bolt_pts_xy)
        .circle(head_dia_mm / 2.0)
        .extrude(-direction * head_height_mm)
    )
    shanks = (
        cq.Workplane("XY")
        .workplane(offset=z_head_face_mm)
        .pushPoints(bolt_pts_xy)
        .circle(shank_dia_mm / 2.0)
        .extrude(direction * shank_len_mm)
    )
    return heads.union(shanks)
