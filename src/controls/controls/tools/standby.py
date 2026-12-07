"""Derive the air demo standby for an existing operator-selected calibration.

Only a cached pose is written. Calibration, authored model angles and original
pose files are never changed; a derived target is not a measured hardware pose.
"""
import hashlib
import json
import math
from pathlib import Path

from motors.arm_calibration import CalibrationMap, DRIVES, digest, number
from robot_description.tool_profiles import profile_fingerprint, profile_initial_pose


TOOL_ID = "apg35f_air"


def _read_pose(path):
    source = path.read_bytes()
    pose = json.loads(source)
    angles = pose.get("joint_angles_rad", {})
    if not isinstance(angles, dict) or set(angles) != set(DRIVES):
        raise ValueError("Air standby requires exactly six authored model angles")
    angles = {name: number(angles[name], "air standby model angle") for name in DRIVES}
    fingerprint = pose.get("mapping_fingerprint")
    if not isinstance(fingerprint, str) or len(fingerprint) != 64:
        raise ValueError("Air standby requires its source mapping fingerprint")
    raw = pose.get("raw_output_shaft_deg")
    if not isinstance(raw, list) or len(raw) != 6:
        raise ValueError("Air standby requires six source raw targets")
    raw = [number(value, "air standby source raw angle") for value in raw]
    return source, pose, angles, raw


def initial_pose_for_mapping(mapping_path=None, *, cache_root=None):
    """Return the authored or separately cached air pose for this unchanged map.

    A1 encoder branch selection still occurs later in the existing controller.
    Explicit operator initial-pose files must bypass this default-only helper.
    """
    source_path = profile_initial_pose(TOOL_ID)
    if source_path is None:
        raise ValueError("APG35F requires its authored demo standby")
    source_path = Path(source_path).resolve()
    source_bytes, source, angles, source_raw = _read_pose(source_path)
    if mapping_path is None:
        mapping_path = source_path.parents[2] / "config/arm_calibration_measured.json"
    mapping_path = Path(mapping_path).expanduser().resolve()
    mapping = CalibrationMap(json.loads(mapping_path.read_text(encoding="utf-8")))
    raw = [mapping.raw(index, math.degrees(angles[name]))
           for index, name in enumerate(DRIVES, 1)]
    # raw() performs conversion only; model() also enforces the saved raw/cable
    # bounds. Never wrap or clamp a target to make a selected map fit.
    for index, value in enumerate(raw, 1):
        mapping.model(index, value)
    if source["mapping_fingerprint"] == mapping.fingerprint:
        if any(not math.isclose(a, b, rel_tol=0.0, abs_tol=1e-9)
               for a, b in zip(source_raw, raw)):
            raise ValueError("Air standby raw targets disagree with its mapping fingerprint")
        return source_path
    document = dict(
        schema="forge.tool_standby", version=1,
        description="Authored air demo model pose converted through the selected unchanged calibration; not a measured hardware pose.",
        joint_angles_rad=angles, raw_output_shaft_deg=raw,
        mapping_fingerprint=mapping.fingerprint,
        welding_gun=dict(id=TOOL_ID, profile_fingerprint=profile_fingerprint(TOOL_ID)),
        derivation=dict(
            source_pose_file=str(source_path),
            source_pose_sha256=hashlib.sha256(source_bytes).hexdigest(),
            source_mapping_fingerprint=source["mapping_fingerprint"],
            selected_mapping_file=str(mapping_path),
            selected_mapping_fingerprint=mapping.fingerprint,
            method="Existing CalibrationMap.raw conversion of unchanged authored model angles",
            calibration_changed=False, model_angles_changed=False,
            physical_pose_measured=False,
            requires_fresh_full_path_validation=True,
        ),
        hardware_qualified=False, production_qualified=False,
    )
    if cache_root is None:
        workspace = Path(__file__).resolve().parents[4]
        if not (workspace / "scripts").is_dir():
            workspace = Path.cwd()
        cache_root = workspace / "build/weld/apg35f_air/standby"
    directory = Path(cache_root).expanduser().resolve()
    destination = directory / (digest(document) + ".json")
    payload = json.dumps(document, indent=2, allow_nan=False) + "\n"
    # Existing content-addressed entries are verified rather than overwritten.
    # A partial/altered cache must not silently become a motion input.
    directory.mkdir(parents=True, exist_ok=True)
    try:
        with destination.open("x", encoding="utf-8") as stream:
            stream.write(payload)
    except FileExistsError:
        if destination.read_text(encoding="utf-8") != payload:
            raise ValueError("Derived air standby cache changed; remove that cache entry and calculate again")
    return destination
