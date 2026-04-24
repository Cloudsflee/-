# URDF Model Pipeline (Demo1)

This directory now uses `Demo1/urdf/Try.SLDASM.urdf` as the primary model source.

## Outputs

- `Demo1.Try.SLDASM.urdf`  
  Source URDF copied from `Demo1`.
- `Demo1.Try.SLDASM.csv`  
  Source CSV copied from `Demo1`.
- `demo1_model.json`  
  Parsed link/joint structure with resolved world pivots and axis vectors.
- `arm_from_joints.urdf`  
  Runtime URDF generated from current `front/web/joints.json`.

## Rebuild Command

Run from workspace root:

```bash
node front/web/tools/rebuild_model_from_demo1.js
node front/web/tools/generate_urdf_from_joints.js
```

## What `rebuild_model_from_demo1.js` does

1. Parse `Demo1` URDF + joint hierarchy.
2. Bake each link mesh into assembly-global STL:
   - `front/web/raw/demo1_global_*.STL`
   - `teach_front/web/models/raw/demo1_global_*.STL`
3. Rewrite:
   - `front/web/joints.json`
   - `teach_front/web/joints.json`
4. Inject URDF metadata (`urdfModel`) and parent-target hierarchy.

## Notes

- `front` runtime now supports joint `parentTarget` hierarchy for modeling.
- Axis vectors from URDF are persisted in:
  - `motionLocks.parentAxisByTarget` (front)
  - `joints[*].axis` as vector (teach_front)
- If you update `Demo1` and rerun the script, model assets and pivots stay in sync.
