DETAIL_LEVEL = "FAST"   # Switch to "FULL" for involute tooth & spline generation
EXPLODED_VIEW = False   # Set True to space out NP205 covers & clutch plates for inspection

HELICOIL_STI_TAP_MM = {
    "3/8-16_HELICOIL": 9.90,    # 25/64" STI tap drill
    "7/16-14_HELICOIL": 11.50,  # 29/64" STI tap drill
    "5/16-18_HELICOIL": 8.30,   # 21/64" STI tap drill
    "M10x1.5_HELICOIL": 10.40,
}

# --- GLOBAL DATUM: (0, 0, 0) = HM290 Rear Flange Face on Mainshaft Axis ---
# +X: Rearward | -X: Forward | +Z: Upward | +Y: Passenger side (RH drop)
HM290 = {
    "center_distance_mm": 85.0,
    "case_length_mm": 435.0,             # X = -435.0 to 0.0
    "case_split_x_mm": -215.0,
    "split_flange_width_mm": 22.0,
    "split_flange_thick_mm": 14.0,
    "bellhousing_depth_mm": 165.0,       # X = -600.0 to -435.0
    "wall_thickness_mm": 9.5,
    "sleeve_wall_mm": 3.175,             # 0.125" 4140 bearing sleeve wall
    "input_spline": {"count": 10, "od_mm": 28.575},
    "output_spline": {"count": 32, "od_mm": 34.925},
    "output_stickout_mm": 52.0,
    "ratios": {"1st": 4.02, "2nd": 2.32, "3rd": 1.40, "4th": 1.00, "5th": 0.73, "Rev": 3.74},
}

BELLHOUSING_ROUND_FLANGE = {
    "outer_dia_mm": 420.0,
    "pilot_bore_dia_mm": 310.0,
    "bolt_circle_dia_mm": 385.0,
    "bolt_count": 8,
    "flange_thick_mm": 18.0,
    "dowel_dia_mm": 12.0,
    "thread_spec": "3/8-16_HELICOIL",
}

GM_ROUND_FLANGE = {
    "bolt_circle_dia_mm": 215.9,
    "pilot_bore_dia_mm": 139.7,
    "bolt_angles_deg": [0.0, 59.0, 118.0, 177.0, 236.0, 300.0],
    "thread_spec": "3/8-16_HELICOIL",
}

ADAPTER_SPACER = {
    "thickness_mm": 44.45,
    "clocking_deg": 0.0,
}

NP205 = {
    "case_length_mm": 385.0,             # X = +44.45 to +429.45
    "case_width_mm": 208.0,
    "case_height_mm": 420.0,
    "wall_thickness_mm": 11.0,
    "sleeve_wall_mm": 4.76,              # 0.1875" 4140 bearing sleeve wall
    "input_bearing_od_mm": 90.0,
    "input_spline": {"count": 32, "id_mm": 34.925},
    "front_output_spline": {"count": 30, "od_mm": 33.35},
    "rear_output_spline": {"count": 32, "od_mm": 34.925},
    # v7 Vertical drop (-55.24 deg clocking from v6 RH drop): exact same 119.28 mm stage CD
    "idler_offset_y_mm": 0.0,
    "idler_offset_z_mm": -119.28,
    "front_out_offset_y_mm": 0.0,
    "front_out_offset_z_mm": -238.56,
    "low_range_ratio": 1.96,
    "pto_cover_size_mm": (150.0, 115.0, 12.0),
    "retainer_flange_thick_mm": 14.0,
    "seal_bore_dia_mm": 54.0,
    "seal_depth_mm": 10.0,
}

# --- v9 External Part Injection Configuration ---
# Set "enabled": True and supply paths below to inject external STEP/BRep files,
# step_part_report.json keep-out bounding boxes, or parametric JSON recipes.
INJECTION = {
    "enabled": False,
    "step_parts": [],                  # Inline list of dicts with step_file, part_id, part_name, etc.
    "step_config_json": None,          # Path to JSON matching examples/step_injection_example.json
    "parametric_recipe_json": None,    # Path to JSON matching examples/parametric_parts_example.json
    "manifest_json": None,             # Path to assembly_manifest.json (uses cache_brep files)
    "brep_base_dir": ".",              # Base folder containing brep_cache/
    "report_bbox_json": None,          # Path to step_part_report.json for keep-out bbox envelopes
    "def_ids": None,                   # Optional list of def_id ints to filter manifest/report imports
    "datum_offset_mm": (0.0, 0.0, 0.0),
    "datum_rotation_deg": (0.0, 0.0, 0.0),
    "step_default_material_key": "AL_6061_T651",
    "bbox_material_key": "AL_6061_T651",
    # v9 conservative B-rep cleanup. Per-part entries may override these keys.
    "step_optimizer": {
        "enabled": True,
        "unify_edges": True,
        "unify_faces": True,
        "concat_bspline_edges": True,
        "shape_fix_before": True,
        "shape_fix_after": True,
        "validate": True,
        # Leave tolerances unset for the conservative OCCT defaults.
        "unify_linear_tolerance_mm": None,
        "unify_angular_tolerance_rad": None,
        "max_bbox_delta_mm": 1e-5,
        "max_relative_volume_delta": 1e-7,
    },
}
