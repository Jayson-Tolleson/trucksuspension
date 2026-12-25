# HM290 + GM NP205 Billet CadQuery Generator — v9

v9 retains the v8 drivetrain generator and adds a conservative STEP surface/topology import path, plus the XCAF/B-rep assembly-deduplication workflow from `step_inspect2_fcstd_step_import.py`.

## What v9 changes

### 1. STEP injection now runs through OCCT B-rep cleanup

`core/injector.py::inject_step_part()` imports STEP and, by default, calls `core/step_optimizer.py` before adding the part to the drivetrain assembly.

The optimizer can:

- Merge adjacent faces that lie on the same geometric support surface.
- Merge compatible same-domain edges.
- Concatenate compatible C1 B-spline/Bezier edges.
- Run OCCT `ShapeFix_Shape` before and after unification.
- Check solid count, bounding box, volume, and B-rep validity; if the candidate fails the configured invariants, it falls back to the original imported shape.
- Preserve modeled thread geometry. No mesh decimation, hole removal, thread suppression, or feature deletion is performed.

**Planar n-gons:** coplanar triangles that share topological edges can be merged into one planar face with an n-sided boundary. This removes internal face/edge divisions while retaining the same planar support surface.

**Curved triangulated patches:** a cylinder approximated by many non-coplanar triangles is not one same-domain surface. The unifier cannot turn those triangles into an exact cylinder. That requires an additional surface-fitting/reconstruction stage (cylinder/cone/torus/NURBS fitting, patch boundary reconstruction, and sewing). v9 deliberately does not guess that geometry or silently alter thread flanks.

### 2. Repeated assembly geometry is cached once

`tools/step_inspect2_fcstd_step_import.py` is the supplied XCAF inspection/cache helper. It:

- Walks the STEP/FCStd assembly hierarchy.
- Identifies unique component definitions and repeated instances.
- Optionally unifies same-domain faces before caching.
- Writes one `.brep` cache per unique definition and an `assembly_manifest.json` containing the instance transforms.
- Can rebuild an AP214 STEP assembly from the shared definitions and placements.

v9's `inject_from_manifest_json()` now loads each definition B-rep once and reuses that same geometry for all occurrences. It also applies the manifest's full 3x4 transform matrix, rather than translation alone as v8 did.

## Quick start

From the project root:

```bash
python3 -m pip install -r requirements.txt
python3 -m assemblies.build_full_drivetrain
```

The baseline drivetrain build remains unchanged unless `INJECTION["enabled"]` is set to `True` in `config/params.py`.

## Option A — inject one STEP part directly

Set `INJECTION["enabled"] = True` and configure `step_parts` or `step_config_json`. The `step_optimizer` dictionary controls the conservative cleanup.

Example JSON entry:

```json
{
  "parts": [
    {
      "step_file": "input_parts/threaded_housing.step",
      "part_id": "EXT-001",
      "part_name": "Threaded_Housing",
      "sub_assembly": "11_Injected_STEP",
      "material_key": "AL_6061_T651",
      "optimize_step": true,
      "optimizer_options": {
        "unify_faces": true,
        "unify_edges": true,
        "concat_bspline_edges": true,
        "shape_fix_before": true,
        "shape_fix_after": true
      },
      "location": {
        "translation_mm": [0, 0, 0],
        "rotation_deg": [0, 0, 0]
      }
    }
  ]
}
```

A part may opt out with `"optimize_step": false`.

## Option B — reduce a standalone STEP file

This produces a new STEP file and leaves the source untouched:

```bash
python3 tools/optimize_step_v9.py input.step output_v9.step --report output_v9_report.json
```

Useful options:

```bash
python3 tools/optimize_step_v9.py input.step output_v9.step \
  --schema AP214 \
  --keep-pcurves \
  --linear-tolerance-mm 0.000001 \
  --angular-tolerance-rad 0.000001
```

Leave tolerance overrides unset for the conservative OCCT defaults. Tolerances should not be increased merely to force a lower face count, especially on threads, gear teeth, bearing fits, and sealing surfaces.

## Option C — deduplicate a STEP assembly into shared B-rep definitions

For an assembly STEP with repeated components:

```bash
python3 tools/step_inspect2_fcstd_step_import.py input_assembly.step \
  --all \
  --unify-faces \
  --cache-dir brep_cache \
  --manifest-out assembly_manifest.json \
  --assembly-out deduplicated_assembly.step
```

Then use the manifest route in `config/params.py`:

```python
INJECTION = {
    "enabled": True,
    "manifest_json": "assembly_manifest.json",
    "brep_base_dir": ".",
    "datum_offset_mm": (0.0, 0.0, 0.0),
    "datum_rotation_deg": (0.0, 0.0, 0.0),
    # Keep other existing injection keys as required.
}
```

If the source is `.FCStd`, pass that file instead; the helper uses `freecadcmd` (or `--freecad-cmd`) to create a temporary STEP first.

## Validation and expectations

- Same-domain unification is lossless within OCCT's exact/common-support geometry model; it is not a general reverse-engineering engine.
- A result may not be smaller for every source STEP. The report records input/output bytes and before/after topology counts so the result is measurable rather than assumed.
- A faceted curved thread remains faceted unless it is rebuilt from a true thread definition or separately reconstructed as analytic/NURBS surfaces.
- A true modeled thread stays present. For a compact, accurate threaded part, the preferred source is native parametric thread geometry exported as B-rep, not a dense triangle mesh.
- Always inspect the optimized STEP and compare dimensions, solid count, face count, bounding box, volume, and thread flank/root geometry before treating it as a manufacturing model.

## Requirements

```bash
pip install -r requirements.txt
```

The project uses CadQuery and Open CASCADE/OCP. `freecadcmd` is only needed when the helper is asked to convert an `.FCStd` file.

## Inject exactly two STEP files in one drivetrain build

1. Put the STEP files in `input_parts/` (or change the paths in `step_injection_pair.example.json`).
2. Copy `step_injection_pair.example.json` to `step_injection_pair.json` in the project root.
3. In `config/params.py`, set:

   ```python
   INJECTION["enabled"] = True
   INJECTION["step_config_json"] = "step_injection_pair.json"
   ```

   Keep `INJECTION["step_parts"] = []` unless additional inline imports are intended.
4. From the project root, run `python3 -m assemblies.build_full_drivetrain`.

The master output is `build/step/Full_Drivetrain.step`; the BOM is `build/bom_manifest.json`. Each STEP is optimized during injection. The two injected parts remain separate assembly components; this is not a Boolean fuse. Paths inside the JSON are resolved relative to the JSON file. Zero translations/rotations preserve source STEP placement, so use zero pose when both source files are already in a common coordinate system. Translation is in millimetres. Rotation is fixed-axis X, then Y, then Z in degrees.
