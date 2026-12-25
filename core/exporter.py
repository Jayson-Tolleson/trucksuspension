import json
import os
from dataclasses import asdict, dataclass
from typing import List, Optional
import cadquery as cq
from core.step_optimizer import configure_compact_step_export
from config.materials import MATERIALS, MaterialSpec


@dataclass
class PartRecord:
    part_id: str
    part_name: str
    sub_assembly: str
    material_code: str
    material_name: str
    heat_treat: str
    hardness_hrc: str
    volume_cm3: float
    mass_kg: float
    mass_lbs: float
    step_file: str
    notes: str = ""


class DrivetrainExporter:
    def __init__(
        self,
        build_dir: str = "build",
        assembly_name: str = "HM290_NP205_Billet_Drivetrain_v9",
        step_schema: str = "AP214",
        keep_pcurves: bool = False,
    ):
        self.build_dir = build_dir
        self.step_schema = step_schema
        self.keep_pcurves = keep_pcurves
        configure_compact_step_export(schema=self.step_schema, keep_pcurves=self.keep_pcurves)
        self.step_dir = os.path.join(build_dir, "step")
        os.makedirs(self.step_dir, exist_ok=True)
        self.assembly = cq.Assembly(name=assembly_name)
        self.bom: List[PartRecord] = []

    def add_part(
        self,
        solid: cq.Workplane,
        part_id: str,
        part_name: str,
        sub_assembly: str,
        material_key: str,
        location: Optional[cq.Location] = None,
        export_individual_step: bool = True,
        notes: str = "",
        skip_volume_for_shell: bool = False,
        volume_override_cm3: Optional[float] = None,
    ) -> None:
        if material_key not in MATERIALS:
            raise KeyError(f"Unknown material key '{material_key}'. Valid: {list(MATERIALS.keys())}")

        mat: MaterialSpec = MATERIALS[material_key]
        loc = location if location is not None else cq.Location()

        if volume_override_cm3 is not None:
            vol_cm3 = float(volume_override_cm3)
        elif skip_volume_for_shell:
            vol_cm3 = 0.0
        else:
            try:
                raw_vol = solid.val().Volume()
                vol_cm3 = (raw_vol / 1000.0) if raw_vol > 0 else 0.0
            except Exception as exc:
                print(f"[Exporter] Warning: could not compute volume for {part_id}_{part_name}: {exc}")
                vol_cm3 = 0.0

        mass_kg = (vol_cm3 * mat.density_g_cm3) / 1000.0
        mass_lbs = mass_kg * 2.20462

        step_path = os.path.join(self.step_dir, f"{part_id}_{part_name}.step")
        if export_individual_step:
            configure_compact_step_export(schema=self.step_schema, keep_pcurves=self.keep_pcurves)
            cq.exporters.export(solid, step_path, exportType="STEP")

        r, g, b = mat.rgb
        self.assembly.add(solid, name=f"{part_id}_{part_name}", loc=loc, color=cq.Color(r, g, b, 1.0))

        self.bom.append(
            PartRecord(
                part_id=part_id,
                part_name=part_name,
                sub_assembly=sub_assembly,
                material_code=mat.code,
                material_name=mat.name,
                heat_treat=mat.heat_treat,
                hardness_hrc=mat.hardness_hrc,
                volume_cm3=round(vol_cm3, 3),
                mass_kg=round(mass_kg, 3),
                mass_lbs=round(mass_lbs, 3),
                step_file=step_path if export_individual_step else "INCLUDED_IN_ASSEMBLY_ONLY",
                notes=notes,
            )
        )

    def export_all(
        self,
        assembly_filename: str = "Full_Drivetrain.step",
        manifest_filename: str = "bom_manifest.json",
    ) -> str:
        asm_path = os.path.join(self.step_dir, assembly_filename)
        configure_compact_step_export(schema=self.step_schema, keep_pcurves=self.keep_pcurves)
        self.assembly.save(asm_path, exportType="STEP")

        manifest = {
            "project": "Getrag HM290 + GM NP205 Billet Aluminum Multi-Piece Drivetrain (v9)",
            "total_mass_kg": round(sum(p.mass_kg for p in self.bom), 3),
            "total_mass_lbs": round(sum(p.mass_lbs for p in self.bom), 3),
            "part_count": len(self.bom),
            "parts": [asdict(p) for p in self.bom],
        }
        with open(os.path.join(self.build_dir, manifest_filename), "w", encoding="utf-8") as f:
            json.dump(manifest, f, indent=2)
        return asm_path
