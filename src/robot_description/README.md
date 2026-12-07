# Robot description and welding-tool profiles

This package supplies the shared MJCF models, meshes, motor inventories,
calibration candidates and visual Xacro macros. The original APW503 water-cooled
model remains in `mujoco/`, with its historical scene identity unchanged.

| Path | Responsibility |
| --- | --- |
| `mujoco/` | Original water-cooled robot, scenes and meshes |
| `tool_profiles/apw503_water/profile.json` | Original tool identity and descriptive metadata |
| `tool_profiles/apg35f_air/` | Corrected D6 bracket, authoritative STEP cap, APG35F gun, TCP, inertia and separate demo standby |
| `robot_description/tool_profiles.py` | Profile validation, source identity and complete model materialization |
| `config/` | Existing motor inventories, calibration candidates, bounds and cable policies |
| `urdf/` | Motor visual macros; not a calibrated full-robot URDF |

Air source assets are copied into a complete cache alongside the required
unchanged base assets. Source-checkout caches live in
`build/simulation/tool-models/`; installed use defaults to the XDG cache.
The cache identity includes geometry, tool data and demo/control policy. Source
changes require a fresh session; altered caches and stale plans are rejected.
Both profiles and all overlay assets are installed with the package.

The new tool uses the corrected bracket mounting direction and the replacement
37 x 22 mm STEP cap hole pattern. All seven replacement solids use the
operator's homogeneous 6061 aluminum estimate (2700 kg/m3, 0.571891 kg total).
This does not identify the physical gun's actual materials, cables or dynamics.
Model poses remain distinct from raw encoder coordinates and measured startup.

The approved air floor demo uses seam X=-0.460 m and a separate standby. Its
1.694460 Hz offline result preserves a 20 mm stroke and 6 mm feed per cycle;
the water baseline remains 1.729910 Hz. Saved native wall poses still overlap
the longer tool and require separate posing before dynamic use.

Use the existing weld panel's gun dropdown or:

```bash
.venv/bin/python scripts/control_weld.py --simulate --arm --profile weld --gun apg35f_air
```

See [selection, assumptions and comparison](../../docs/WELDING_GUN_SELECTION.md),
[model/viewer behavior](../../docs/ONSHAPE_ARM_PREVIEW.md),
[calibration boundaries](ARM_COMMISSIONING.md) and
[offline checks](../../tests/README.md#welding-gun-selection-2026-12-07).
