from typing import Dict
import cadquery as cq
from config.params import ADAPTER_SPACER, BELLHOUSING_ROUND_FLANGE, GM_ROUND_FLANGE, HM290, NP205
from core.exporter import DrivetrainExporter
from core.injector import check_bbox_overlap, inject_configured_parts
from core.primitives import (
    get_gm_round_bolt_coords,
    get_rect_perimeter_bolt_coords,
    get_round_bolt_coords,
)
from parts.adapter.spacer_ring import build_adapter_assembly
from parts.common.hardware import (
    make_bearing_envelope,
    make_companion_yoke,
    make_lip_seal,
    make_shcs_array_x,
    make_shcs_array_y,
    make_shcs_array_z,
    make_synchro_assembly,
)
from parts.hm290.case_hm290 import build_hm290_housing
from parts.hm290.clutch_assembly import build_clutch_assembly
from parts.hm290.gears_hm290 import build_hm290_gears
from parts.hm290.shafts_hm290 import build_hm290_shafts
from parts.hm290.shifter_hm290 import build_hm290_shifter
from parts.np205.awd_12v_system import build_awd_12v_system
from parts.np205.case_np205 import build_np205_housing
from parts.np205.internals_np205 import build_np205_internals


def check_interference(name_a: str, solid_a: cq.Workplane, name_b: str, solid_b: cq.Workplane) -> float:
    vol_mm3 = solid_a.intersect(solid_b).val().Volume()
    status = "PASS" if vol_mm3 < 1e-2 else f"OVERLAP ({vol_mm3:.2f} mm^3)"
    print(f"[Interference] {name_a} vs {name_b}: {status}")
    return vol_mm3


def build_v5_hardware() -> Dict[str, cq.Workplane]:
    cd = HM290["center_distance_mm"]
    x0 = ADAPTER_SPACER["thickness_mm"]
    case_len_hm = HM290["case_length_mm"]
    case_len_np = NP205["case_length_mm"]
    iy, iz = NP205["idler_offset_y_mm"], NP205["idler_offset_z_mm"]
    fy, fz = NP205["front_out_offset_y_mm"], NP205["front_out_offset_z_mm"]

    bearings = {
        "brg_hm_input": make_bearing_envelope(33.0, 72.0, 19.0, (0.0, 0.0), -case_len_hm + 2.5),
        "brg_hm_pocket": make_bearing_envelope(22.0, 38.0, 18.0, (0.0, 0.0), -360.0),
        "brg_hm_rear_main": make_bearing_envelope(35.0, 80.0, 21.0, (0.0, 0.0), -23.5),
        "brg_hm_cs_front": make_bearing_envelope(30.0, 62.0, 16.0, (0.0, -cd), -case_len_hm + 3.0),
        "brg_hm_cs_rear": make_bearing_envelope(30.0, 62.0, 16.0, (0.0, -cd), -19.0),
        "brg_adp_center": make_bearing_envelope(35.0, 72.0, 17.0, (0.0, 0.0), 13.7),
        "brg_np_input": make_bearing_envelope(50.0, 90.0, 20.0, (0.0, 0.0), x0 + 5.0),
        "brg_np_rear_out": make_bearing_envelope(40.0, 72.0, 19.0, (0.0, 0.0), x0 + case_len_np - 23.5),
        "brg_np_idler_front": make_bearing_envelope(38.0, 68.0, 18.0, (iy, iz), x0 + 3.0),
        "brg_np_idler_rear": make_bearing_envelope(38.0, 68.0, 18.0, (iy, iz), x0 + case_len_np - 21.0),
        "brg_np_front_out": make_bearing_envelope(38.0, 72.0, 19.0, (fy, fz), x0 + 4.5),
    }

    syn34_s, syn34_b = make_synchro_assembly(38.0, 92.0, 32.0, -346.0)
    syn12_s, syn12_b = make_synchro_assembly(38.0, 98.0, 30.0, -227.0)
    syn5r_s, syn5r_b = make_synchro_assembly(38.0, 92.0, 28.0, -155.0)
    rev_idler_pin = cq.Workplane("YZ").workplane(offset=-110.0).center(68.0, -45.0).circle(10.0).extrude(86.0)

    seals = {
        "seal_hm_input": make_lip_seal(33.0, 52.0, 8.0, (0.0, 0.0), -case_len_hm + 1.0),
        "seal_np_front_out": make_lip_seal(33.35, 54.0, 8.0, (fy, fz), x0 - 13.0),
        "seal_np_rear_out": make_lip_seal(34.925, 54.0, 8.0, (0.0, 0.0), x0 + case_len_np + 5.0),
    }

    rear_yoke = make_companion_yoke(34.925, 55.0, (0.0, 0.0), x0 + case_len_np + 15.0, flange_dia_mm=106.0)
    front_yoke = make_companion_yoke(33.35, 50.0, (fy, fz), x0 - 65.0, flange_dia_mm=98.0)

    wall_hm = HM290["wall_thickness_mm"]
    split_y = 190.0 + (2.0 * wall_hm) + (2.0 * HM290["split_flange_width_mm"])
    split_z = 255.0 + (2.0 * wall_hm) + (2.0 * HM290["split_flange_width_mm"])
    split_pts_rel = [(y, z - (cd / 2.0)) for (y, z) in get_rect_perimeter_bolt_coords(split_y, split_z, 11.0, nx=4, ny=4)]
    bolts_hm_split = make_shcs_array_x(split_pts_rel, HM290["case_split_x_mm"] + HM290["split_flange_thick_mm"], direction=-1.0)

    bh = BELLHOUSING_ROUND_FLANGE
    bolts_bell_eng = make_shcs_array_x(
        get_round_bolt_coords(bh["bolt_circle_dia_mm"], bh["bolt_count"], start_angle_deg=22.5),
        -case_len_hm - HM290["bellhousing_depth_mm"],
        direction=1.0,
    )
    bolts_gm_adapter = make_shcs_array_x(get_gm_round_bolt_coords(), 0.0, shank_len_mm=38.0, direction=1.0)

    outer_y_np = 186.0 + (2.0 * NP205["wall_thickness_mm"])
    pto_len, pto_h, pto_t = NP205["pto_cover_size_mm"]
    pto_y_face = iy + (outer_y_np / 2.0) + pto_t
    pto_x_ctr = x0 + (case_len_np / 2.0)
    pto_bolts = [(pto_x_ctr + x, iz + z) for (x, z) in get_rect_perimeter_bolt_coords(pto_len, pto_h, 9.0, nx=4, ny=3)]
    bolts_np_pto = make_shcs_array_y(pto_bolts, -pto_y_face, direction=1.0)

    tower_z_top = ((255.0 + (2.0 * wall_hm)) / 2.0) - (cd / 2.0) + 12.0
    tower_bolts = [(-115.0 + x, y) for (x, y) in get_rect_perimeter_bolt_coords(116.0, 104.0, 9.0, nx=3, ny=3)]
    bolts_hm_tower = make_shcs_array_z(tower_bolts, tower_z_top, direction=-1.0)

    insp_x_face = x0 + case_len_np
    ret_r_bolts = get_round_bolt_coords(112.0, 6)
    bolts_np_rear_ret = make_shcs_array_x(ret_r_bolts, insp_x_face + NP205["retainer_flange_thick_mm"], shank_dia_mm=7.9, head_dia_mm=12.0, head_height_mm=7.9, shank_len_mm=24.0, direction=-1.0)

    return {
        **bearings,
        "synchro_34_steel": syn34_s,
        "synchro_34_bronze": syn34_b,
        "synchro_12_steel": syn12_s,
        "synchro_12_bronze": syn12_b,
        "synchro_5r_steel": syn5r_s,
        "synchro_5r_bronze": syn5r_b,
        "reverse_idler_pin": rev_idler_pin,
        **seals,
        "np_rear_yoke": rear_yoke,
        "np_front_yoke": front_yoke,
        "bolts_hm_split": bolts_hm_split,
        "bolts_bell_eng": bolts_bell_eng,
        "bolts_gm_adapter": bolts_gm_adapter,
        "bolts_np_pto": bolts_np_pto,
        "bolts_hm_tower": bolts_hm_tower,
        "bolts_np_rear_ret": bolts_np_rear_ret,
    }


def main() -> None:
    hm_case = build_hm290_housing()
    hm_shafts = build_hm290_shafts()
    hm_gears = build_hm290_gears()
    hm_shifter = build_hm290_shifter()
    clutch = build_clutch_assembly()
    adapter = build_adapter_assembly()
    np_case = build_np205_housing()
    np_internals = build_np205_internals()
    hw = build_v5_hardware()
    awd = build_awd_12v_system()

    check_interference("HM290_Front", hm_case["case_front"], "HM290_Rear", hm_case["case_rear"])
    check_interference("HM290_Front", hm_case["case_front"], "Bellhousing_Round", hm_case["bellhousing"])
    check_interference("HM290_Rear", hm_case["case_rear"], "Shift_Tower_Cover", hm_case["shift_tower_cover"])
    check_interference("HM290_Rear", hm_case["case_rear"], "Adapter_Spacer", adapter["spacer_body"])
    check_interference("Adapter_Spacer", adapter["spacer_body"], "NP205_Case", np_case["case_body"])
    check_interference("NP205_Case", np_case["case_body"], "NP205_PTO_Cover", np_case["pto_cover"])
    check_interference("NP205_Case", np_case["case_body"], "NP205_Inspection_Cover", np_case["inspection_cover"])
    check_interference("NP205_Case", np_case["case_body"], "NP205_Front_Retainer", np_case["front_retainer"])
    check_interference("NP205_Case", np_case["case_body"], "NP205_Rear_Retainer", np_case["rear_retainer"])
    check_interference("Wet_Clutch_Basket", awd["np_wet_clutch_basket"], "NP016_Idler_Cluster", np_internals["idler_gear_cluster"])
    check_interference("12V_Coil_Ring", awd["np_12v_coil_ring"], "NP016_Idler_Cluster", np_internals["idler_gear_cluster"])
    check_interference("Crossover_Linkage_4H", awd["np_crossover_linkage_4h"], "NP016_Idler_Cluster", np_internals["idler_gear_cluster"])

    awd_map = [
        ("AWD-001", "FrontOut_WetClutch_Slotted_Basket", awd["np_wet_clutch_basket"], "STEEL_4140_PH", "Front output outer slotted basket with 8 oil-flow/drive windows holding the wet clutch stack."),
        ("AWD-002", "FrontOut_WetClutch_Friction_Plates", awd["np_wet_clutch_friction"], "CLUTCH_FRICTION", "3 Kevlar-organic friction plates with 8 external drive tabs engaging basket slots (10-90% PWM AWD)."),
        ("AWD-003", "FrontOut_WetClutch_Steel_Plates", awd["np_wet_clutch_steel"], "STEEL_8620_CARB", "3 interleaved steel reaction plates with 8 internal spline lugs engaging front output shaft."),
        ("AWD-004", "FrontOut_BallRamp_Actuator", awd["np_ball_ramp_ring"], "STEEL_4140_PH", "6-ball ramp cam ring converting 12V coil magnetic drag into axial clutch clamping force."),
        ("AWD-005", "FrontOut_12V_PWM_Coil_Bobbin", awd["np_12v_coil_ring"], "COPPER_COIL", "Stepped epoxy-potted copper coil bobbin with terminal boss (0%=2H, 10-90%=AWD tension)."),
        ("AWD-006", "FrontOut_4H_Mechanical_Lock_Collar", awd["np_4h_lock_collar"], "STEEL_8620_CARB", "12-tooth locking collar with machined fork groove providing zero-slip 4H LOCK."),
        ("AWD-007", "Main_4L_DualCone_Synchro_Hub", awd["np_4l_dual_synchro_steel"], "STEEL_8620_CARB", "16-tooth H-N-L range synchro sleeve with fork groove on mainshaft (1.00:1 / N / 1.96:1)."),
        ("AWD-008", "Main_4L_DualCone_Blocker_Rings", awd["np_4l_dual_synchro_bronze"], "BRONZE_SYNCHRO", "Dual 12-notch manganese-bronze blocker rings for synchronized low-speed (<5 mph) 4L shifts."),
        ("AWD-009", "Upper_Shift_Cam_Drum", awd["np_shift_cam_drum"], "STEEL_4140_PH", "Grooved barrel cam rotated by the 12V shift motor to sequence both forks without manual rails."),
        ("AWD-010", "Main_Range_Shift_Fork_4L", awd["np_range_fork_4l"], "STEEL_4140_PH", "Contoured crescent fork with follower pin riding in AWD-007 groove for H-N-4L."),
        ("AWD-011", "FrontOut_Lock_Shift_Fork_4H", awd["np_lock_fork_4h"], "STEEL_4140_PH", "Contoured crescent fork engaging AWD-006 for mechanical 4H lockup."),
        ("AWD-015", "Vertical_Crossover_Linkage_4H", awd["np_crossover_linkage_4h"], "STEEL_4140_PH", "Single-motor dual-track cam follower arm + vertical pushrod + clevis linking AWD-009 cam drum directly to AWD-011 4H fork (clears NP-016 idler)."),
        ("AWD-012", "Side_12V_WormGear_Shift_Motor_BW246", awd["np_12v_shift_motor"], "STEEL_4140_PH", "BorgWarner/GM NP246-style 12V self-locking worm-gear encoder motor (Dorman 600-908/600-910 ref, ~45-120 USD) with 4-bolt flange, cooling ribs, encoder cap & 6-pin connector driving AWD-009."),
        ("AWD-013", "Side_Sealed_Bulkhead_Deutsch", awd["np_elec_bulkhead"], "FASTENER_GR8", "Multi-pin oil-tight Deutsch bulkhead with hex nut passing 12V coil power inside case."),
        ("AWD-014", "Side_AN6_OilCooler_Fittings", awd["np_cooler_ports"], "AL_6061_T651", "Hex-body -6 AN flared supply/return fittings with internal fluid bore for AWD cooling."),
        ("DASH-001", "Traction_Range_Knob_Bezel", awd["dash_knob_bezel"], "AL_6061_T651", "Dash control bezel with LED tension arc."),
        ("DASH-002", "Knob_Zone_Detents", awd["dash_knob_detents"], "BEARING_52100", "5 detent markers: 2H, Tension AWD, 4H Lock, N, Synced 4L."),
        ("DASH-003", "Traction_Range_Rotary_Dial_Red", awd["dash_knob_dial"], "ANODIZED_KNOB", "Hard-anodized red rotary dial with pointer index."),
        ("WIR-001", "12V_Main_Wiring_Harness", awd["harness_main_loom"], "HARNESS_BRAID", "Braided harness routing knob signals to shift motor & bulkhead."),
        ("DASH-004", "Depressable_TOW_Button", awd["dash_tow_button"], "BRONZE_SYNCHRO", "Guarded depressable TOW pushbutton activating the bellhousing BLDC creep motor."),
        ("WIR-002", "Internal_Coil_Lead_Pigtail", awd["harness_internal_coil_lead"], "COPPER_COIL", "Internal wire connecting sealed bulkhead directly to 12V copper coil."),
        ("WIR-003", "BLDC_TOW_HighCurrent_Cable", awd["harness_bldc_power_cable"], "HARNESS_BRAID", "Armored high-current harness connecting TOW button to BLDC bellhousing inverter."),
    ]

    # Isolated sub-assembly export for crystal-clear FreeCAD inspection of AWD 1-14 + Knob + Harness
    awd_exp = DrivetrainExporter(build_dir="build", assembly_name="NP205_12V_AWD_SubAssembly_v9")
    for pid, name, solid, mat, note in awd_map:
        awd_exp.add_part(solid, pid, name, "10_12V_AWD_&_Harness", mat, export_individual_step=False, notes=note)
    awd_out = awd_exp.export_all("NP205_12V_AWD_SubAssembly.step", "awd_bom_manifest.json")
    print(f"Isolated AWD sub-assembly exported: {awd_out}")

    # Master Full Drivetrain Export
    full_exp = DrivetrainExporter(build_dir="build", assembly_name="HM290_NP205_Full_Drivetrain_v9")

    for pid, name, solid in [
        ("HM-001", "HM290_Case_Front_6061", hm_case["case_front"]),
        ("HM-002", "HM290_Case_Rear_6061", hm_case["case_rear"]),
        ("HM-003", "HM290_Shift_Tower_Cover_6061", hm_case["shift_tower_cover"]),
        ("HM-004", "HM290_Bellhousing_Round_6061", hm_case["bellhousing"]),
    ]:
        full_exp.add_part(solid, pid, name, "01_HM290", "AL_6061_T651", export_individual_step=False)
    for idx, k in enumerate(["input_sleeve", "rear_main_sleeve", "cs_front_sleeve", "cs_rear_sleeve"], start=5):
        full_exp.add_part(hm_case[k], f"HM-00{idx}", k, "01_HM290", "STEEL_4140_PH", export_individual_step=False)
    for idx, (k, s) in enumerate({**hm_shafts, **hm_gears}.items(), start=10):
        full_exp.add_part(s, f"HM-0{idx}", k, "01_HM290", "STEEL_8620_CARB", export_individual_step=False)

    for idx, (k, s) in enumerate(hm_shifter.items(), start=1):
        mat = "ANODIZED_KNOB" if k == "hm_shift_knob" else "STEEL_4140_PH"
        full_exp.add_part(s, f"SHF-{idx:03d}", k, "02_HM290_Shifter", mat, export_individual_step=False)

    full_exp.add_part(clutch["clutch_flywheel"], "CLT-001", "Billet_Flywheel_Starter_Ring", "03_Clutch", "STEEL_4140_PH", export_individual_step=False)
    full_exp.add_part(clutch["clutch_friction_disc"], "CLT-002", "Clutch_Friction_Disc", "03_Clutch", "CLUTCH_FRICTION", export_individual_step=False)
    full_exp.add_part(clutch["clutch_disc_hub"], "CLT-003", "Clutch_Splined_Hub", "03_Clutch", "STEEL_8620_CARB", export_individual_step=False)
    full_exp.add_part(clutch["clutch_pressure_plate"], "CLT-004", "Diaphragm_Pressure_Plate", "03_Clutch", "STEEL_4140_PH", export_individual_step=False)
    full_exp.add_part(clutch["clutch_csc_bearing"], "CLT-005", "Concentric_Hydraulic_CSC", "03_Clutch", "BEARING_52100", export_individual_step=False)
    full_exp.add_part(clutch["clutch_hydro_line"], "CLT-006", "Hydraulic_Supply_Line", "03_Clutch", "HARNESS_BRAID", export_individual_step=False)
    full_exp.add_part(clutch["starter_pinion_11t"], "CLT-007", "Starter_Pinion_Gear_11T", "03_Clutch", "STEEL_8620_CARB", export_individual_step=False, notes="11T spur pinion (m=2.5, 27.5 mm pitch dia) meshing with 112T flywheel starter ring gear (~10.18:1 starter reduction).")
    full_exp.add_part(clutch["bldc_tow_motor"], "CLT-008", "BLDC_Tow_Creep_Motor_Integrated", "03_Clutch", "STEEL_4140_PH", export_individual_step=False, notes="Continuous-duty finned BLDC electric TOW/creep motor with integrated inverter end-cap bolted into bellhousing pocket (-22 deg).")

    full_exp.add_part(adapter["spacer_body"], "ADP-001", "GM_Round_Adapter_Spacer_6061", "04_Adapter", "AL_6061_T651")
    full_exp.add_part(adapter["bearing_sleeve"], "ADP-002", "Adapter_Center_Bearing_Sleeve_4140", "04_Adapter", "STEEL_4140_PH")

    for pid, name, solid in [
        ("NP-001", "NP205_Case_Main_7075", np_case["case_body"]),
        ("NP-002", "NP205_PTO_Cover_7075", np_case["pto_cover"]),
        ("NP-003", "NP205_Inspection_Cover_7075", np_case["inspection_cover"]),
        ("NP-004", "NP205_Front_Retainer_7075", np_case["front_retainer"]),
        ("NP-005", "NP205_Rear_Retainer_7075", np_case["rear_retainer"]),
    ]:
        full_exp.add_part(solid, pid, name, "05_NP205", "AL_7075_T651", export_individual_step=False)
    for idx, k in enumerate(["input_sleeve", "rear_sleeve", "idler_front_sleeve", "idler_rear_sleeve", "front_output_sleeve"], start=6):
        full_exp.add_part(np_case[k], f"NP-0{idx:02d}", k, "05_NP205", "STEEL_4140_PH", export_individual_step=False)
    np_notes = {
        "input_shaft": "32-spline female NP205 input sleeve coupling to HM290 output shaft.",
        "rear_output_shaft": "32-spline rear output shaft exiting rear bearing retainer.",
        "idler_shaft": "Fixed intermediate shaft at Y=0.0 mm, Z=-119.28 mm (vertical drop) supporting NP-016.",
        "front_output_shaft": "30-spline vertical-drop front output shaft at Y=0.0 mm, Z=-238.56 mm.",
        "input_gear": "25T helical transfer input gear (110.45 mm pitch dia, exact 1.00:1 match with front output).",
        "idler_gear_cluster": "Compact 29T/29T one-piece hubbed idler cluster (128.12 mm pitch dia, 58 mm connecting barrel, 68 mm shoulders, exact 1.00:1 front/rear transfer).",
        "front_output_gear": "25T helical front output gear (110.45 mm pitch dia, exact 1.00:1 match with input).",
    }
    for idx, (k, s) in enumerate(np_internals.items(), start=11):
        full_exp.add_part(s, f"NP-0{idx}", k, "05_NP205", "STEEL_8620_CARB", export_individual_step=False, notes=np_notes.get(k, ""))

    for idx, k in enumerate([k for k in hw if k.startswith("brg_")], start=1):
        full_exp.add_part(hw[k], f"BRG-{idx:03d}", k, "06_Bearings", "BEARING_52100", export_individual_step=False)
    full_exp.add_part(hm_case["hm_fill_plug"], "PLG-001", "HM290_NPT_Fill_Plug", "07_Hardware", "BRONZE_SYNCHRO", export_individual_step=False, notes="Side NPT oil fill plug on HM290 rear case half.")
    full_exp.add_part(hm_case["hm_drain_plug"], "PLG-002", "HM290_NPT_Drain_Plug_Magnetic", "07_Hardware", "BRONZE_SYNCHRO", export_individual_step=False, notes="Bottom magnetic NPT drain plug on HM290 rear case half.")
    full_exp.add_part(np_case["np_fill_plug"], "PLG-003", "NP205_NPT_Fill_Plug", "07_Hardware", "BRONZE_SYNCHRO", export_individual_step=False, notes="Passenger-side NPT fill plug at idler centerline height (Z=-119.28 mm).")
    full_exp.add_part(np_case["np_drain_plug"], "PLG-004", "NP205_NPT_Drain_Plug_Magnetic", "07_Hardware", "BRONZE_SYNCHRO", export_individual_step=False, notes="Bottom magnetic NPT drain plug next to crossmember pad.")
    for idx, k in enumerate(["synchro_34_steel", "synchro_12_steel", "synchro_5r_steel", "reverse_idler_pin", "np_rear_yoke", "np_front_yoke"], start=1):
        full_exp.add_part(hw[k], f"HW-{idx:03d}", k, "07_Hardware", "STEEL_8620_CARB", export_individual_step=False)
    for idx, k in enumerate(["synchro_34_bronze", "synchro_12_bronze", "synchro_5r_bronze"], start=1):
        full_exp.add_part(hw[k], f"SYN-{idx:03d}", k, "07_Hardware", "BRONZE_SYNCHRO", export_individual_step=False)
    for idx, k in enumerate([k for k in hw if k.startswith("seal_")], start=1):
        full_exp.add_part(hw[k], f"SL-{idx:03d}", k, "08_Seals", "RUBBER_VITON", export_individual_step=False)
    for idx, k in enumerate([k for k in hw if k.startswith("bolts_")], start=1):
        full_exp.add_part(hw[k], f"BLT-{idx:03d}", k, "09_Fasteners", "FASTENER_GR8", export_individual_step=False)

    for pid, name, solid, mat, note in awd_map:
        full_exp.add_part(solid, pid, name, "10_12V_AWD_&_Harness", mat, export_individual_step=False, notes=note)

    inject_configured_parts(full_exp)

    out = full_exp.export_all("Full_Drivetrain.step", "bom_manifest.json")
    print(f"Master v9 assembly exported: {out}")
    print("BOM manifest exported: build/bom_manifest.json")


if __name__ == "__main__":
    main()
