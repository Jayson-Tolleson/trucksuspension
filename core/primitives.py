import math
from typing import List, Tuple
import cadquery as cq
from config.params import DETAIL_LEVEL, GM_ROUND_FLANGE


def normal_module_for_cd(z1: int, z2: int, cd_mm: float, helix_deg: float) -> float:
    """Solves exact normal module so pitch radii sum precisely to `cd_mm`."""
    transverse_module = (2.0 * cd_mm) / (z1 + z2)
    return transverse_module * math.cos(math.radians(helix_deg))


def _involute_point(base_radius: float, angle_rad: float) -> Tuple[float, float]:
    x = base_radius * (math.cos(angle_rad) + angle_rad * math.sin(angle_rad))
    y = base_radius * (math.sin(angle_rad) - angle_rad * math.cos(angle_rad))
    return (x, y)


def make_gear(
    module_mm: float,
    teeth: int,
    width_mm: float,
    bore_dia_mm: float,
    helix_angle_deg: float = 0.0,
    pressure_angle_deg: float = 20.0,
    phase_deg: float = 0.0,
    detail_level: str = DETAIL_LEVEL,
) -> cq.Workplane:
    """Generates a spur or helical gear centered on the X-axis (extruded along +X)."""
    alpha = math.radians(pressure_angle_deg)
    beta = math.radians(helix_angle_deg)
    transverse_module = module_mm / math.cos(beta)
    pitch_dia = transverse_module * teeth
    pitch_rad = pitch_dia / 2.0
    base_rad = pitch_rad * math.cos(alpha)
    outer_rad = pitch_rad + module_mm
    root_rad = max(pitch_rad - (1.25 * module_mm), (bore_dia_mm / 2.0) + 2.0)

    if detail_level.upper() == "FAST":
        return (
            cq.Workplane("YZ")
            .circle(pitch_rad)
            .circle(bore_dia_mm / 2.0)
            .extrude(width_mm)
        )

    inv_alpha = math.tan(alpha) - alpha
    half_tooth_angle = (math.pi / (2.0 * teeth)) + inv_alpha
    t_max = math.sqrt(max((outer_rad / base_rad) ** 2 - 1.0, 0.01))
    t_min = math.sqrt(max((root_rad / base_rad) ** 2 - 1.0, 0.0))

    steps = 8
    right_flank: List[Tuple[float, float]] = []
    left_flank: List[Tuple[float, float]] = []

    for i in range(steps + 1):
        t = t_min + (t_max - t_min) * (i / steps)
        ix, iy = _involute_point(base_rad, t)
        r = math.hypot(ix, iy)
        theta = math.atan2(iy, ix) - half_tooth_angle
        right_flank.append((r * math.cos(theta), r * math.sin(theta)))
        left_flank.append((r * math.cos(-theta), r * math.sin(-theta)))

    r0 = math.atan2(right_flank[0][1], right_flank[0][0])
    l0 = math.atan2(left_flank[0][1], left_flank[0][0])
    tooth_pts = (
        [(root_rad * 0.98 * math.cos(r0), root_rad * 0.98 * math.sin(r0))]
        + right_flank
        + list(reversed(left_flank))
        + [(root_rad * 0.98 * math.cos(l0), root_rad * 0.98 * math.sin(l0))]
    )

    single_tooth = cq.Workplane("YZ").polyline(tooth_pts).close()
    twist_deg = math.degrees((width_mm * math.tan(beta)) / pitch_rad) if abs(helix_angle_deg) > 1e-4 else 0.0
    tooth_solid = single_tooth.twistExtrude(width_mm, twist_deg) if abs(twist_deg) > 1e-4 else single_tooth.extrude(width_mm)

    full_gear = cq.Workplane("YZ").circle(root_rad).circle(bore_dia_mm / 2.0).extrude(width_mm)
    for k in range(teeth):
        angle = phase_deg + (360.0 / teeth) * k
        full_gear = full_gear.union(tooth_solid.rotate((0, 0, 0), (1, 0, 0), angle))
    return full_gear


def make_splined_cylinder(
    major_dia_mm: float,
    spline_count: int,
    length_mm: float,
    is_internal: bool = False,
    outer_shell_dia_mm: float = 0.0,
    detail_level: str = DETAIL_LEVEL,
) -> cq.Workplane:
    """Generates an external splined shaft or internal splined coupling along +X."""
    major_r = major_dia_mm / 2.0
    minor_r = major_r - ((major_dia_mm / spline_count) * 0.75)

    if detail_level.upper() == "FAST":
        if is_internal:
            if outer_shell_dia_mm <= major_dia_mm:
                raise ValueError("outer_shell_dia_mm must exceed major_dia_mm for internal spline.")
            return cq.Workplane("YZ").circle(outer_shell_dia_mm / 2.0).circle(minor_r).extrude(length_mm)
        return cq.Workplane("YZ").circle(major_r).extrude(length_mm)

    pts = []
    step_angle = (2.0 * math.pi) / spline_count
    for i in range(spline_count):
        a0 = i * step_angle
        pts.extend([
            (minor_r * math.cos(a0), minor_r * math.sin(a0)),
            (major_r * math.cos(a0 + step_angle * 0.22), major_r * math.sin(a0 + step_angle * 0.22)),
            (major_r * math.cos(a0 + step_angle * 0.48), major_r * math.sin(a0 + step_angle * 0.48)),
            (minor_r * math.cos(a0 + step_angle * 0.70), minor_r * math.sin(a0 + step_angle * 0.70)),
        ])

    spline_profile = cq.Workplane("YZ").polyline(pts).close()
    if is_internal:
        if outer_shell_dia_mm <= major_dia_mm:
            raise ValueError("outer_shell_dia_mm must exceed major_dia_mm for internal spline.")
        return cq.Workplane("YZ").circle(outer_shell_dia_mm / 2.0).extrude(length_mm).cut(spline_profile.extrude(length_mm))
    return spline_profile.extrude(length_mm)


def make_bearing_sleeve(
    bearing_od_mm: float,
    sleeve_wall_mm: float,
    width_mm: float,
) -> Tuple[cq.Workplane, float]:
    """Creates a 4140 Pre-Hard steel bearing bore sleeve. Returns (sleeve_solid, al_parent_bore_dia_mm)."""
    al_bore_dia = bearing_od_mm + (2.0 * sleeve_wall_mm)
    sleeve = cq.Workplane("YZ").circle(al_bore_dia / 2.0).circle(bearing_od_mm / 2.0).extrude(width_mm)
    return sleeve, al_bore_dia


def get_gm_round_bolt_coords(
    bolt_circle_dia_mm: float = GM_ROUND_FLANGE["bolt_circle_dia_mm"],
    clocking_deg: float = 0.0,
) -> List[Tuple[float, float]]:
    """Returns (Y, Z) coordinates on the YZ plane for the asymmetric GM 6-bolt round pattern."""
    radius = bolt_circle_dia_mm / 2.0
    return [
        (radius * math.cos(math.radians(a + clocking_deg)), radius * math.sin(math.radians(a + clocking_deg)))
        for a in GM_ROUND_FLANGE["bolt_angles_deg"]
    ]


def get_round_bolt_coords(
    bolt_circle_dia_mm: float,
    count: int,
    start_angle_deg: float = 0.0,
) -> List[Tuple[float, float]]:
    """Returns (u, v) coordinates for an evenly spaced circular bolt pattern."""
    radius = bolt_circle_dia_mm / 2.0
    step = 360.0 / count
    return [
        (radius * math.cos(math.radians(start_angle_deg + i * step)),
         radius * math.sin(math.radians(start_angle_deg + i * step)))
        for i in range(count)
    ]


def get_rect_perimeter_bolt_coords(
    width_mm: float,
    height_mm: float,
    inset_mm: float,
    nx: int = 4,
    ny: int = 4,
) -> List[Tuple[float, float]]:
    """Returns unique perimeter bolt coordinates around a centered rectangle."""
    hw = (width_mm / 2.0) - inset_mm
    hh = (height_mm / 2.0) - inset_mm
    pts = set()
    for i in range(nx):
        x = -hw + (2.0 * hw) * (i / max(nx - 1, 1))
        pts.add((round(x, 4), round(hh, 4)))
        pts.add((round(x, 4), round(-hh, 4)))
    for j in range(ny):
        y = -hh + (2.0 * hh) * (j / max(ny - 1, 1))
        pts.add((round(hw, 4), round(y, 4)))
        pts.add((round(-hw, 4), round(y, 4)))
    return sorted(pts)


def make_o_ring_groove_ring(
    mean_dia_mm: float,
    groove_width_mm: float = 3.2,
    groove_depth_mm: float = 2.0,
) -> cq.Workplane:
    """Creates a cylindrical ring cut solid for face O-ring grooves along +X from X=0."""
    outer_r = (mean_dia_mm + groove_width_mm) / 2.0
    inner_r = (mean_dia_mm - groove_width_mm) / 2.0
    return cq.Workplane("YZ").circle(outer_r).circle(inner_r).extrude(groove_depth_mm)
