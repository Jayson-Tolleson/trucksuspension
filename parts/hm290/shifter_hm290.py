from typing import Dict
import cadquery as cq
from config.params import HM290


def _make_shift_fork(x_center: float, rail_y: float, rail_z: float, sleeve_od: float) -> cq.Workplane:
    """Creates a shift fork dropping from a shift rail to straddle a synchro sleeve."""
    arm = (
        cq.Workplane("YZ")
        .workplane(offset=x_center - 5.0)
        .center(rail_y, rail_z - ((rail_z - (sleeve_od / 2.0)) / 2.0))
        .rect(14.0, rail_z - (sleeve_od / 2.0) + 8.0)
        .extrude(10.0)
    )
    collar = (
        cq.Workplane("YZ")
        .workplane(offset=x_center - 6.0)
        .center(0.0, 0.0)
        .circle((sleeve_od / 2.0) + 12.0)
        .circle((sleeve_od / 2.0) + 1.5)
        .extrude(12.0)
    )
    rail_boss = (
        cq.Workplane("YZ")
        .workplane(offset=x_center - 9.0)
        .center(rail_y, rail_z)
        .circle(13.0)
        .extrude(18.0)
    )
    return arm.union(collar).union(rail_boss)


def build_hm290_shifter() -> Dict[str, cq.Workplane]:
    """
    HM290 complete shift linkage:
    - 3 parallel internal shift rails (1-2, 3-4, 5-R)
    - 3 shift forks straddling the synchro sleeves
    - Selector finger & pivot ball inside the top shift-tower turret
    - External shift lever stalk + threaded shift knob
    """
    wall = HM290["wall_thickness_mm"]
    cd = HM290["center_distance_mm"]
    tower_z_top = ((255.0 + (2.0 * wall)) / 2.0) - (cd / 2.0)
    rail_z = 64.0

    rail_34 = cq.Workplane("YZ").workplane(offset=-365.0).center(-28.0, rail_z).circle(7.5).extrude(300.0)
    rail_12 = cq.Workplane("YZ").workplane(offset=-365.0).center(0.0, rail_z).circle(7.5).extrude(300.0)
    rail_5r = cq.Workplane("YZ").workplane(offset=-365.0).center(28.0, rail_z).circle(7.5).extrude(300.0)

    fork_34 = _make_shift_fork(-330.0, -28.0, rail_z, 92.0)
    fork_12 = _make_shift_fork(-212.0, 0.0, rail_z, 98.0)
    fork_5r = _make_shift_fork(-141.0, 28.0, rail_z, 92.0)

    # Turret selector finger & pivot ball (centered at X = -115, Y = 0)
    selector_finger = (
        cq.Workplane("YZ")
        .workplane(offset=-122.0)
        .center(0.0, (tower_z_top + rail_z) / 2.0)
        .rect(18.0, (tower_z_top + 24.0) - rail_z)
        .extrude(14.0)
    )
    pivot_ball = cq.Workplane("XY").workplane(offset=tower_z_top + 26.0).center(-115.0, 0.0).sphere(15.5)
    dust_collar = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top + 38.0)
        .center(-115.0, 0.0)
        .circle(28.0)
        .circle(12.0)
        .extrude(10.0)
    )

    # Shift lever stalk rising upward & slightly rearward
    stalk = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top + 26.0)
        .center(-115.0, 0.0)
        .circle(9.5)
        .workplane(offset=170.0)
        .center(45.0, 0.0)
        .circle(7.5)
        .loft()
    )
    # Round shift knob at top of lever
    shift_knob = (
        cq.Workplane("XY")
        .workplane(offset=tower_z_top + 206.0)
        .center(-70.0, 0.0)
        .sphere(24.0)
    )

    return {
        "hm_shift_rails": rail_34.union(rail_12).union(rail_5r),
        "hm_shift_forks": fork_34.union(fork_12).union(fork_5r),
        "hm_selector_linkage": selector_finger.union(pivot_ball).union(dust_collar),
        "hm_shift_lever": stalk,
        "hm_shift_knob": shift_knob,
    }
