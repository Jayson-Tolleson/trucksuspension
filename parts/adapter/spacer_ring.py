from typing import Dict
import cadquery as cq
from config.params import ADAPTER_SPACER, GM_ROUND_FLANGE, HELICOIL_STI_TAP_MM, HM290
from core.exporter import DrivetrainExporter
from core.primitives import get_gm_round_bolt_coords, make_bearing_sleeve, make_o_ring_groove_ring


def build_adapter_assembly() -> Dict[str, cq.Workplane]:
    thickness = ADAPTER_SPACER["thickness_mm"]
    clocking = ADAPTER_SPACER["clocking_deg"]
    outer_dia = 254.0
    pilot_dia = GM_ROUND_FLANGE["pilot_bore_dia_mm"]
    pilot_step_depth = 6.35
    center_bearing_od = 72.0

    steel_sleeve, al_center_bore_dia = make_bearing_sleeve(
        bearing_od_mm=center_bearing_od,
        sleeve_wall_mm=HM290["sleeve_wall_mm"],
        width_mm=thickness - (2.0 * pilot_step_depth),
    )
    steel_sleeve = steel_sleeve.translate((pilot_step_depth, 0, 0))

    spacer = (
        cq.Workplane("YZ")
        .circle(outer_dia / 2.0)
        .circle(al_center_bore_dia / 2.0)
        .extrude(thickness)
    )
    male_pilot = (
        cq.Workplane("YZ")
        .circle(pilot_dia / 2.0)
        .circle(al_center_bore_dia / 2.0)
        .extrude(-pilot_step_depth)
    )
    spacer = spacer.union(male_pilot)

    female_pilot_cut = (
        cq.Workplane("YZ")
        .workplane(offset=thickness - pilot_step_depth)
        .circle(pilot_dia / 2.0)
        .extrude(pilot_step_depth)
    )
    spacer = spacer.cut(female_pilot_cut)

    # Face O-ring sealing grooves (front & rear mating faces)
    spacer = spacer.cut(make_o_ring_groove_ring(168.0, 3.2, 2.0))
    spacer = spacer.cut(make_o_ring_groove_ring(168.0, 3.2, 2.0).translate((thickness - 2.0, 0, 0)))

    # Shift-rail clearance pocket on rear face
    rail_relief = (
        cq.Workplane("YZ")
        .workplane(offset=thickness - 14.0)
        .center(48.0, 52.0)
        .slot2D(58.0, 26.0, angle=25.0)
        .extrude(14.0)
    )
    spacer = spacer.cut(rail_relief)

    spacer = (
        spacer.faces("<X")
        .workplane()
        .pushPoints(get_gm_round_bolt_coords(clocking_deg=0.0))
        .cboreHole(diameter=10.3, cboreDiameter=16.5, cboreDepth=11.0)
    )

    if abs(clocking) > 1e-3:
        tap_dia = HELICOIL_STI_TAP_MM[GM_ROUND_FLANGE["thread_spec"]]
        spacer = (
            spacer.faces(">X")
            .workplane()
            .pushPoints(get_gm_round_bolt_coords(clocking_deg=clocking))
            .hole(diameter=tap_dia, depth=22.0)
        )

    return {"spacer_body": spacer, "bearing_sleeve": steel_sleeve}


if __name__ == "__main__":
    parts = build_adapter_assembly()
    exporter = DrivetrainExporter(build_dir="build", assembly_name="Adapter_Interface_Check")
    exporter.add_part(parts["spacer_body"], "ADP-001", "GM_Round_Adapter_Spacer_6061", "03_Mating_Interface", "AL_6061_T651")
    exporter.add_part(parts["bearing_sleeve"], "ADP-002", "Adapter_Center_Bearing_Sleeve_4140", "03_Mating_Interface", "STEEL_4140_PH")
    print(f"Exported: {exporter.export_all('01_Adapter_Interface_Check.step')}")
