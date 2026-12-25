from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class MaterialSpec:
    code: str
    name: str
    density_g_cm3: float
    heat_treat: str
    hardness_hrc: str
    rgb: Tuple[float, float, float]


MATERIALS = {
    "AL_6061_T651": MaterialSpec(
        code="AL_6061_T651",
        name="6061-T651 Stress-Relieved Billet Aluminum",
        density_g_cm3=2.70,
        heat_treat="Solution heat-treated & artificially aged (T651)",
        hardness_hrc="95 HB (non-HRC)",
        rgb=(0.75, 0.80, 0.85),
    ),
    "AL_7075_T651": MaterialSpec(
        code="AL_7075_T651",
        name="7075-T651 Stress-Relieved Billet Aluminum",
        density_g_cm3=2.81,
        heat_treat="Solution heat-treated & artificially aged (T651)",
        hardness_hrc="150 HB (non-HRC)",
        rgb=(0.82, 0.78, 0.68),
    ),
    "STEEL_4140_PH": MaterialSpec(
        code="STEEL_4140_PH",
        name="4140 Alloy Steel (Pre-Hardened)",
        density_g_cm3=7.85,
        heat_treat="Quenched & tempered",
        hardness_hrc="28-32 HRC",
        rgb=(0.45, 0.48, 0.52),
    ),
    "STEEL_8620_CARB": MaterialSpec(
        code="STEEL_8620_CARB",
        name="8620 Alloy Steel (Carburized & Ground)",
        density_g_cm3=7.85,
        heat_treat="Carburized 0.040-0.050 in case depth, oil quenched",
        hardness_hrc="58-62 HRC case / 32-38 HRC core",
        rgb=(0.25, 0.27, 0.30),
    ),
    "BEARING_52100": MaterialSpec(
        code="BEARING_52100",
        name="52100 Chrome Bearing Steel",
        density_g_cm3=7.81,
        heat_treat="Through-hardened & tempered",
        hardness_hrc="60-64 HRC",
        rgb=(0.85, 0.87, 0.90),
    ),
    "BRONZE_SYNCHRO": MaterialSpec(
        code="BRONZE_SYNCHRO",
        name="Manganese Bronze Synchronizer Alloy",
        density_g_cm3=8.50,
        heat_treat="Stress-relieved / forged",
        hardness_hrc="85-95 HRB",
        rgb=(0.82, 0.64, 0.24),
    ),
    "RUBBER_VITON": MaterialSpec(
        code="RUBBER_VITON",
        name="Viton (FKM) Radial Lip Seal",
        density_g_cm3=1.85,
        heat_treat="N/A (Elastomer)",
        hardness_hrc="75 Shore A",
        rgb=(0.12, 0.12, 0.14),
    ),
    "FASTENER_GR8": MaterialSpec(
        code="FASTENER_GR8",
        name="Grade 8 / Class 12.9 Socket Head Cap Screw",
        density_g_cm3=7.85,
        heat_treat="Quenched & tempered, black oxide",
        hardness_hrc="38-44 HRC",
        rgb=(0.18, 0.19, 0.21),
    ),
    "COPPER_COIL": MaterialSpec(
        code="COPPER_COIL",
        name="Enameled Copper 12V Electromagnetic Coil",
        density_g_cm3=8.96,
        heat_treat="Annealed magnet wire, epoxy potted",
        hardness_hrc="N/A",
        rgb=(0.78, 0.42, 0.22),
    ),
    "ANODIZED_KNOB": MaterialSpec(
        code="ANODIZED_KNOB",
        name="6061-T6 Type III Hard-Anodized Red/Crimson Control Dial",
        density_g_cm3=2.70,
        heat_treat="T6 aged, hard-anodized",
        hardness_hrc="95 HB (non-HRC)",
        rgb=(0.78, 0.18, 0.18),
    ),
    "CLUTCH_FRICTION": MaterialSpec(
        code="CLUTCH_FRICTION",
        name="Kevlar-Organic / Sintered Wet-Clutch Friction Lining",
        density_g_cm3=2.10,
        heat_treat="Cured friction composite",
        hardness_hrc="N/A",
        rgb=(0.38, 0.27, 0.18),
    ),
    "HARNESS_BRAID": MaterialSpec(
        code="HARNESS_BRAID",
        name="DR-25 / Braided Automotive Wiring Harness Loom",
        density_g_cm3=1.35,
        heat_treat="N/A",
        hardness_hrc="N/A",
        rgb=(0.14, 0.17, 0.22),
    ),
}
