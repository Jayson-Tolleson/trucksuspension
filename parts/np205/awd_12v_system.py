import math
from typing import Dict
import cadquery as cq
from config.params import ADAPTER_SPACER, EXPLODED_VIEW, NP205


def _make_lugged_ring(
    inner_r: float,
    outer_r: float,
    thickness: float,
    lug_count: int,
    lug_radial: float,
    lug_width: float,
    external: bool = True,
) -> cq.Workplane:
    ring = cq.Workplane("YZ").circle(outer_r).circle(inner_r).extrude(thickness)
    for k in range(lug_count):
        ang = (360.0 / lug_count) * k
        cy = (outer_r + lug_radial * 0.4) if external else (inner_r - lug_radial * 0.4)
        lug = (
            cq.Workplane("YZ").center(cy, 0.0).rect(lug_radial, lug_width).extrude(thickness)
            .rotate((0, 0, 0), (1, 0, 0), ang)
        )
        ring = ring.union(lug)
    return ring


def _make_grooved_collar(
    id_mm: float,
    od_mm: float,
    width_mm: float,
    tooth_count: int = 12,
    groove_depth_mm: float = 3.5,
) -> cq.Workplane:
    r_in = id_mm / 2.0
    r_out = od_mm / 2.0
    body = cq.Workplane("YZ").circle(r_out).circle(r_in).extrude(width_mm)
    groove_w = width_mm * 0.36
    body = body.cut(
        cq.Workplane("YZ").workplane(offset=(width_mm - groove_w) / 2.0)
        .circle(r_out + 1.0).circle(r_out - groove_depth_mm).extrude(groove_w)
    )
    for k in range(tooth_count):
        ang = (360.0 / tooth_count) * k
        notch = (
            cq.Workplane("YZ").center(r_out - 0.5, 0.0).rect(5.0, 3.8).extrude(width_mm)
            .rotate((0, 0, 0), (1, 0, 0), ang)
        )
        body = body.cut(notch)
    return body


def build_awd_12v_system() -> Dict[str, cq.Workplane]:
    """
    v7 Vertical-Drop 12V Electronic AWD & Single-Motor Crossover Linkage:
    - Mainshaft (0, 0), Idler (0, -119.28), Front Output (0, -238.56) aligned in one vertical plane.
    - ONE external AWD-012 worm-gear motor driving a dual-track cam drum (AWD-009).
    - AWD-015 crossover pushrod + bellcrank shaft drops straight down past the idler cluster
      (Y = -74 mm, clear of 128.12 mm idler pitch dia) to actuate the 4H mechanical lock fork.
    - Clean 4-branch wiring harness joined with a sealed Y-junction splice boot (zero dangling ends).
    """
    x0 = ADAPTER_SPACER["thickness_mm"]
    wall = NP205["wall_thickness_mm"]
    iy, iz = NP205["idler_offset_y_mm"], NP205["idler_offset_z_mm"]
    fy, fz = NP205["front_out_offset_y_mm"], NP205["front_out_offset_z_mm"]
    exp = 30.0 if EXPLODED_VIEW else 0.0

    # --- 1. AWD-001: SLOTTED WET CLUTCH BASKET (Clear bay x0+54 to x0+94) ---
    clutch_x = x0 + 54.0
    basket = (
        cq.Workplane("YZ").circle(66.0).circle(59.0).extrude(38.0)
        .union(cq.Workplane("YZ").workplane(offset=34.0).circle(66.0).circle(28.0).extrude(4.0))
    )
    for k in range(8):
        slot = (
            cq.Workplane("YZ").workplane(offset=3.0).center(63.0, 0.0).rect(18.0, 11.0).extrude(28.0)
            .rotate((0, 0, 0), (1, 0, 0), 45.0 * k)
        )
        basket = basket.cut(slot)
    clutch_basket = basket.translate((clutch_x + 2.0, fy, fz))

    # --- 2. AWD-002 & AWD-003: LUGGED FRICTION & STEEL PLATES ---
    friction_plates = None
    steel_plates = None
    plate_step = 5.6 + (4.0 if EXPLODED_VIEW else 0.0)
    for i in range(6):
        px = clutch_x + 4.0 + (i * plate_step)
        if i % 2 == 0:
            p = _make_lugged_ring(26.0, 56.0, 3.2, 8, 6.0, 9.0, external=True).translate((px, fy, fz))
            friction_plates = p if friction_plates is None else friction_plates.union(p)
        else:
            p = _make_lugged_ring(24.0, 54.0, 3.2, 8, 5.5, 6.5, external=False).translate((px, fy, fz))
            steel_plates = p if steel_plates is None else steel_plates.union(p)

    # --- 3. AWD-004: SCALLOPED 6-BALL RAMP ACTUATOR ---
    br_x = clutch_x - 5.0 - (exp * 0.5)
    ball_ramp = cq.Workplane("YZ").circle(54.0).circle(26.0).extrude(7.0)
    ball_pts = [(40.0 * math.cos(math.radians(60.0 * k)), 40.0 * math.sin(math.radians(60.0 * k))) for k in range(6)]
    ball_ramp = ball_ramp.cut(cq.Workplane("YZ").workplane(offset=3.0).pushPoints(ball_pts).circle(5.5).extrude(5.0))
    for by, bz in ball_pts:
        ball_ramp = ball_ramp.union(cq.Workplane("YZ").workplane(offset=1.0).center(by, bz).sphere(4.6))
    ball_ramp = ball_ramp.translate((br_x, fy, fz))

    # --- 4. AWD-005: STEPPED 12V COPPER COIL BOBBIN ---
    cx = clutch_x - 24.0 - exp
    coil_12v = (
        cq.Workplane("YZ").circle(59.0).circle(32.0).extrude(3.0)
        .union(cq.Workplane("YZ").workplane(offset=3.0).circle(55.5).circle(32.0).extrude(12.0))
        .union(cq.Workplane("YZ").workplane(offset=15.0).circle(59.0).circle(32.0).extrude(3.0))
        .union(cq.Workplane("YZ").workplane(offset=5.0).center(-54.0, 0.0).rect(14.0, 12.0).extrude(8.0))
        .translate((cx, fy, fz))
    )

    # --- 5. AWD-006: 4H MECHANICAL LOCK COLLAR ---
    lock_4h_x = x0 + 178.0 + exp
    lock_4h_collar = _make_grooved_collar(38.0, 88.0, 20.0, tooth_count=12, groove_depth_mm=4.0).translate(
        (lock_4h_x, fy, fz)
    )

    # --- 6. AWD-007 & AWD-008: DUAL-CONE 4L SYNCHRO ---
    syn_x = x0 + 158.0
    syn_w = 46.0
    syn_4l_steel = _make_grooved_collar(40.0, 112.0, syn_w - 20.0, tooth_count=16, groove_depth_mm=4.5).translate(
        (syn_x + 10.0, 0.0, 0.0)
    )

    def _make_blocker_ring(x_off: float) -> cq.Workplane:
        ring = (
            cq.Workplane("YZ").circle(51.0).circle(24.0).extrude(5.0)
            .union(cq.Workplane("YZ").workplane(offset=5.0).circle(46.0).circle(24.0).extrude(4.0))
        )
        for k in range(12):
            notch = (
                cq.Workplane("YZ").center(50.0, 0.0).rect(5.0, 4.0).extrude(6.0)
                .rotate((0, 0, 0), (1, 0, 0), 30.0 * k)
            )
            ring = ring.cut(notch)
        return ring.translate((x_off, 0.0, 0.0))

    syn_4l_bronze = _make_blocker_ring(syn_x).union(_make_blocker_ring(syn_x + syn_w - 9.0))

    # --- 7. AWD-009: DUAL-TRACK SHIFT CAM DRUM (Driver side -Y wall of narrow 208 mm case) ---
    outer_y = 186.0 + (2.0 * wall)          # 208.0 mm
    motor_y_world = iy - (outer_y / 2.0)    # -104.0 mm (driver side -Y)
    xz_off = -motor_y_world                 # +104.0 mm on XZ plane -> world Y = -104.0 mm
    cam_x = x0 + 181.0
    cam_z = -48.0                           # positioned between 4L synchro (Z=0) and idler (Z=-119.28)
    drum_len = 86.0
    shift_cam_drum = (
        cq.Workplane("XZ").workplane(offset=xz_off).center(cam_x, cam_z).circle(20.0).extrude(-drum_len)
        # Track 1: H-N-L range groove (at Y = -84 mm)
        .cut(cq.Workplane("XZ").workplane(offset=xz_off - 20.0).center(cam_x, cam_z).circle(21.0).extrude(-8.0)
             .cut(cq.Workplane("XZ").workplane(offset=xz_off - 20.0).center(cam_x, cam_z).circle(14.0).extrude(-8.0)))
        # Track 2: 4H mechanical lock groove (at Y = -50 mm)
        .cut(cq.Workplane("XZ").workplane(offset=xz_off - 54.0).center(cam_x, cam_z).circle(21.0).extrude(-8.0)
             .cut(cq.Workplane("XZ").workplane(offset=xz_off - 54.0).center(cam_x, cam_z).circle(14.0).extrude(-8.0)))
    )

    # --- 8. AWD-010 & AWD-011: CONTOURED CRESCENT FORKS ---
    range_fork_4l = (
        cq.Workplane("YZ").circle(65.0).circle(56.2).extrude(10.0)
        .cut(cq.Workplane("YZ").center(0.0, 48.0).rect(140.0, 68.0).extrude(10.0))
        .union(cq.Workplane("YZ").center(-40.0, -48.0).rect(14.0, 32.0).extrude(10.0))
        .union(cq.Workplane("YZ").workplane(offset=2.0).center(-50.0, -48.0).circle(5.5).extrude(6.0))
        .translate((cam_x - 5.0, 0.0, 0.0))
    )
    lock_fork_4h = (
        cq.Workplane("YZ").circle(51.5).circle(44.2).extrude(9.0)
        .cut(cq.Workplane("YZ").center(0.0, -38.0).rect(112.0, 54.0).extrude(9.0))
        .union(cq.Workplane("YZ").center(-36.0, 26.0).rect(14.0, 52.0).extrude(9.0))
        .union(cq.Workplane("YZ").workplane(offset=1.5).center(-56.0, 36.0).rect(40.0, 12.0).extrude(6.0))
        .translate((lock_4h_x + 5.5, fy, fz))
    )

    # --- 8B. AWD-015: VERTICAL CROSSOVER LINKAGE (Dual-Track Cam Drum -> 4H Lock Fork) ---
    # Runs at Y = -74 mm (clear outside the 128.12 mm idler gear pitch radius = 64.06 mm!)
    link_y = -76.0
    link_x = lock_4h_x + 9.0
    # Upper cam-follower arm from Track 2 (-50..-76 mm) at Z = cam_z (-48 mm)
    upper_arm = (
        cq.Workplane("YZ").workplane(offset=cam_x - 5.0)
        .center(-64.0, cam_z)
        .rect(28.0, 12.0)
        .extrude(10.0)
    )
    # Follower pin riding directly inside Track 2 groove
    cam_pin = (
        cq.Workplane("YZ").workplane(offset=cam_x - 3.0)
        .center(-52.0, cam_z)
        .circle(4.5)
        .extrude(6.0)
    )
    # Vertical crossover pushrod dropping straight down past NP-016 idler gear to 4H fork
    rod_top_z = cam_z
    rod_bot_z = fz + 36.0   # -202.56 mm, meets lock_fork_4h clevis tab
    pushrod = (
        cq.Workplane("XY")
        .workplane(offset=rod_bot_z)
        .center(link_x, link_y)
        .circle(6.0)
        .extrude(rod_top_z - rod_bot_z)
    )
    # Lower clevis boss tying pushrod cleanly to lock_fork_4h
    lower_clevis = (
        cq.Workplane("YZ").workplane(offset=link_x - 5.0)
        .center(link_y, rod_bot_z)
        .circle(10.0)
        .extrude(10.0)
    )
    crossover_linkage_4h = upper_arm.union(cam_pin).union(pushrod).union(lower_clevis)

    # --- 9. AWD-012: RIBBED BW/GM NP246-STYLE 12V SHIFT MOTOR (flush on driver -Y face) ---
    motor_base = (
        cq.Workplane("XZ").workplane(offset=xz_off + exp).center(cam_x, cam_z).rect(86.0, 86.0).extrude(10.0)
        .edges("|Y").fillet(10.0)
    )
    gearbox_body = cq.Workplane("XZ").workplane(offset=xz_off + 10.0 + exp).center(cam_x, cam_z).circle(36.0).extrude(20.0)
    motor_can = cq.Workplane("XZ").workplane(offset=xz_off + 30.0 + exp).center(cam_x + 38.0, cam_z).circle(22.0).extrude(58.0)
    for fin_off in (40.0, 50.0, 60.0, 70.0):
        motor_can = motor_can.union(
            cq.Workplane("XZ").workplane(offset=xz_off + fin_off + exp).center(cam_x + 38.0, cam_z).circle(25.0).extrude(3.0)
        )
    encoder_cap = (
        cq.Workplane("XZ").workplane(offset=xz_off + 30.0 + exp).center(cam_x, cam_z).rect(42.0, 42.0).extrude(18.0)
        .edges("|Y").fillet(6.0)
        .union(cq.Workplane("XZ").workplane(offset=xz_off + 48.0 + exp).center(cam_x - 10.0, cam_z + 6.0).rect(20.0, 14.0).extrude(12.0))
    )
    motor_housing = motor_base.union(gearbox_body).union(motor_can).union(encoder_cap)

    # --- 10. AWD-013: MULTI-PIN DEUTSCH BULKHEAD (flush on driver -Y face) ---
    bh_x = x0 + 108.0
    bh_z = -178.0
    elec_bulkhead = (
        cq.Workplane("XZ").workplane(offset=xz_off).center(bh_x, bh_z).rect(40.0, 28.0).extrude(8.0)
        .union(cq.Workplane("XZ").workplane(offset=xz_off + 8.0).center(bh_x, bh_z).polygon(6, 26.0).extrude(8.0))
        .union(
            cq.Workplane("XZ").workplane(offset=xz_off + 16.0)
            .pushPoints([(bh_x - 6.0, bh_z), (bh_x + 6.0, bh_z)])
            .circle(4.2).extrude(12.0)
        )
    )

    # --- 11. AWD-014: HEX-BODY -6 AN COOLER FITTINGS (upper return splashes H-N-L pack!) ---
    cooler_ports = None
    for px, pz in [(x0 + 275.0, -210.0), (x0 + 225.0, 18.0)]:
        fit = (
            cq.Workplane("XZ").workplane(offset=xz_off).center(px, pz).polygon(6, 20.0).extrude(12.0)
            .union(cq.Workplane("XZ").workplane(offset=xz_off + 12.0).center(px, pz).circle(7.2).extrude(12.0))
            .cut(cq.Workplane("XZ").workplane(offset=xz_off).center(px, pz).circle(3.8).extrude(26.0))
        )
        cooler_ports = fit if cooler_ports is None else cooler_ports.union(fit)

    # --- 12. DASH DUAL-CONTROL PANEL: ROTARY KNOB + DEPRESSABLE "TOW" BUTTON ---
    kx, ky, kz = -20.0, 0.0, 235.0
    tx, ty = 78.0, 0.0

    bezel = (
        cq.Workplane("XY").workplane(offset=kz).center(28.0, 0.0).rect(210.0, 120.0).extrude(8.0)
        .edges("|Z").fillet(16.0)
    )
    detent_angles = [-120.0, -60.0, 0.0, 60.0, 120.0]
    detent_pts = [
        (kx + 42.0 * math.cos(math.radians(a + 90.0)), ky + 42.0 * math.sin(math.radians(a + 90.0)))
        for a in detent_angles
    ]
    detents = cq.Workplane("XY").workplane(offset=kz + 8.0).pushPoints(detent_pts).circle(3.8).extrude(3.5)
    knob_body = cq.Workplane("XY").workplane(offset=kz + 8.0).center(kx, ky).circle(26.0).extrude(24.0)
    pointer_tab = cq.Workplane("XY").workplane(offset=kz + 26.0).center(kx, ky + 14.0).rect(7.0, 28.0).extrude(6.0)
    tension_arc = cq.Workplane("XY").workplane(offset=kz + 8.0).center(kx, ky).circle(35.0).circle(31.5).extrude(2.0)

    tow_collar = cq.Workplane("XY").workplane(offset=kz + 8.0).center(tx, ty).circle(32.0).circle(25.0).extrude(10.0)
    tow_plunger = cq.Workplane("XY").workplane(offset=kz + 8.0).center(tx, ty).circle(23.5).extrude(15.0)
    try:
        tow_text = cq.Workplane("XY").workplane(offset=kz + 23.0).center(tx, ty).text("TOW", 12.0, 2.2)
        tow_plunger = tow_plunger.union(tow_text)
    except Exception:
        pass

    # --- 13. COMPLETE 4-BRANCH BRAIDED WIRING HARNESS (WITH SEALED Y-JUNCTION SPLICE) ---
    splice_pt = (x0 + 80.0, motor_y_world - 56.0, 110.0)
    splice_boot = cq.Workplane("XY").center(splice_pt[0], splice_pt[1]).circle(9.5).extrude(18.0).translate((0, 0, splice_pt[2] - 9.0))

    # Trunk: Dash Knob -> Splice Boot
    harness_trunk = cq.Workplane("XY").circle(6.0).sweep(
        cq.Workplane("XY").spline([
            (kx, -56.0, kz + 4.0),
            (kx + 45.0, motor_y_world - 56.0, 185.0),
            splice_pt,
        ]),
        isFrenet=False,
    )
    # Branch A: Splice Boot -> AWD-012 12V Shift Motor Encoder Connector
    harness_to_motor = cq.Workplane("XY").circle(5.5).sweep(
        cq.Workplane("XY").spline([
            splice_pt,
            (cam_x - 10.0, motor_y_world - 56.0, cam_z + 25.0),
            (cam_x - 10.0, motor_y_world - 54.0, cam_z + 6.0),
        ]),
        isFrenet=False,
    )
    # Branch B: Splice Boot -> AWD-013 Sealed Deutsch Bulkhead
    harness_to_bulkhead = cq.Workplane("XY").circle(4.6).sweep(
        cq.Workplane("XY").spline([
            splice_pt,
            (bh_x, motor_y_world - 48.0, bh_z + 60.0),
            (bh_x, motor_y_world - 26.0, bh_z),
        ]),
        isFrenet=False,
    )
    # Branch C: Internal Coil Lead Pigtail (Bulkhead inside case -> 12V Copper Coil Boss)
    internal_coil_lead = cq.Workplane("XY").circle(3.8).sweep(
        cq.Workplane("XY").spline([
            (bh_x, motor_y_world + 8.0, bh_z),
            (x0 + 62.0, motor_y_world + 26.0, fz + 24.0),
            (cx + 9.0, fy - 54.0, fz),
        ]),
        isFrenet=False,
    )
    # Branch D: High-Current Armored Cable (Dash TOW Button -> BLDC Bellhousing Inverter)
    _ang = math.radians(-22.0)
    _by = 153.75 * math.cos(_ang) - 30.0
    _bz = 153.75 * math.sin(_ang) + 22.0
    harness_to_bldc = cq.Workplane("XY").circle(6.8).sweep(
        cq.Workplane("XY").spline([
            (tx, -56.0, kz + 4.0),
            (-180.0, -135.0, 155.0),
            (-360.0, 130.0, -10.0),
            (-396.0, _by, _bz),
        ]),
        isFrenet=False,
    )

    return {
        "np_wet_clutch_basket": clutch_basket,
        "np_wet_clutch_friction": friction_plates,
        "np_wet_clutch_steel": steel_plates,
        "np_ball_ramp_ring": ball_ramp,
        "np_12v_coil_ring": coil_12v,
        "np_4h_lock_collar": lock_4h_collar,
        "np_4l_dual_synchro_steel": syn_4l_steel,
        "np_4l_dual_synchro_bronze": syn_4l_bronze,
        "np_shift_cam_drum": shift_cam_drum,
        "np_range_fork_4l": range_fork_4l,
        "np_lock_fork_4h": lock_fork_4h,
        "np_crossover_linkage_4h": crossover_linkage_4h,
        "np_12v_shift_motor": motor_housing,
        "np_elec_bulkhead": elec_bulkhead,
        "np_cooler_ports": cooler_ports,
        "dash_knob_bezel": bezel.union(tension_arc).union(tow_collar),
        "dash_knob_detents": detents,
        "dash_knob_dial": knob_body.union(pointer_tab),
        "dash_tow_button": tow_plunger,
        "harness_main_loom": harness_trunk.union(splice_boot).union(harness_to_motor).union(harness_to_bulkhead),
        "harness_internal_coil_lead": internal_coil_lead,
        "harness_bldc_power_cable": harness_to_bldc,
    }
