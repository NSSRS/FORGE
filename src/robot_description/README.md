# Robot description and welding-tool profiles

This package supplies the shared MJCF models, meshes, motor inventories,
calibration candidates and visual Xacro macros. The original APW503 water-cooled
model remains in `mujoco/`, with its historical scene identity unchanged.

| Path | Responsibility |
| --- | --- |
| `mujoco/` | Original water-cooled robot, scenes and meshes |
| `tool_profiles/apw503_water/profile.json` | 1.96 kg water assembly and the source mass for inertia scaling |
| `tool_profiles/apg35f_air/` | Corrected D6 bracket, authoritative STEP cap, APG35F gun, TCP, inertia and separate demo standby |
| `robot_description/tool_profiles.py` | Profile validation, source identity and complete model materialization |
| `config/` | Existing motor inventories, calibration candidates, bounds and cable policies |
| `urdf/` | Motor visual macros; not a calibrated full-robot URDF |

Each tool uses its own cache. The water model keeps the CAD center of mass,
sets D6 to 1.96 kg in all five variants and scales its inertia tensor by
`1.96 / 0.197009`. The historical v7 response remains bound to the original
model. Source-checkout caches live in
`build/simulation/tool-models/`; installed use defaults to the XDG cache.
The cache identity includes geometry, tool data and demo/control policy. Source
changes require a fresh session; altered caches and stale plans are rejected.
Both profiles and all overlay assets are installed with the package.

The new tool uses the corrected bracket mounting direction and the replacement
37 x 22 mm STEP cap hole pattern. The operator measured its total mass as
**1.75 kg on 2026-12-07**, replacing the 0.571891 kg CAD estimate in the profile
and all five air MJCF variants. Part masses and inertia are scaled uniformly
by 3.06002594845; center of mass and tensor remain CAD-based estimates.
This does not identify individual materials, cable loads or physical dynamics.
Model poses remain distinct from raw encoder coordinates and measured startup.

The approved air floor demo uses seam X=-0.460 m and a separate standby. Its
previous 1.694460 Hz offline result used the old CAD mass. At 1.75 kg, the
air tool passes settling with the preview floor advisory and reaches
1.372 Hz offline with the gun-load profile. Saved native wall poses still overlap
the longer tool and require separate posing before dynamic use.

The weld panel and arm mirror default to APG35F. Use `--gun apw503_water` to
select the corrected water model. To open the air panel offline, run

```bash
.venv/bin/python scripts/control_weld.py --simulate --arm --profile weld
```

See [selection, assumptions and comparison](../../docs/WELDING_GUN_SELECTION.md),
[model/viewer behavior](../../docs/ONSHAPE_ARM_PREVIEW.md),
[calibration boundaries](ARM_COMMISSIONING.md) and
[offline checks](../../tests/README.md#welding-gun-selection-2026-12-07).
