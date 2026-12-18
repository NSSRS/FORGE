"""Remounted arm observations. No transport, operating limits or deployable map."""
from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path
import tempfile

from motors.arm_bench import read_arm_plan
from motors.arm_calibration import CalibrationMap, CHASSIS_MAPPING, digest
from motors.arm_capture import _write
from .calibration import fit_alignment


STEPS = ((2, "CW"), (2, "CCW"), (3, "CW"), (3, "CCW"),
         (4, "initial"), (5, "straight"), (6, "initial"))


class ReferenceSession:
    def __init__(self, root, directory, *, a2_only=False):
        self.a2_only = a2_only
        self.steps = STEPS[:2] if a2_only else STEPS
        config = Path(root) / "src/robot_description/config"
        self.plan, joints = read_arm_plan(config / "arm_rig_gun_a2_a6_load.json")
        prior = CalibrationMap(json.loads((config / "arm_calibration_a1_forward_20261216.json").read_text()))
        self.mapping = CalibrationMap(json.loads((config / CHASSIS_MAPPING).read_text()))
        self.mapping.require_current_a4()
        self.geometry = CalibrationMap(json.loads((config / "arm_calibration_candidate.json").read_text()))
        a1 = json.loads((Path(root) / self.mapping.document["a1_observation"]["record"]).read_text())
        if (joints != tuple(range(1, 7)) or prior.fingerprint != a1["mapping_fingerprint"]
                or self.mapping.document["a4_observation"]["source_mapping_fingerprint"] != prior.fingerprint
                or any(self.mapping.joints[k] != prior.joints[k] for k in "12356")
                or digest(self.plan) != a1["profile_digest"] or self.mapping.model(1, a1["reference_raw_deg"]) != 0):
            raise ValueError("The approved A1 observation, map or six-axis profile changed. Review before capture.")
        self.directory = Path(directory)
        self.path = None
        self.record = dict(schema="forge.disabled_arm_references", version=1,
            created_utc=datetime.now(timezone.utc).isoformat(), profile_digest=digest(self.plan),
            mapping_fingerprint=self.mapping.fingerprint, cad_reference_fingerprint=self.geometry.fingerprint,
            a1_source=self.mapping.document["a1_observation"]["record"], a1_forward_raw_deg=a1["reference_raw_deg"],
            viewing_convention="Output shaft toward motor body", captures=[], selected={}, review={},
            references_complete=False, production_qualified=False, hardware_qualified=False,
            motion_authorized=False, motor_targets_sent=False, motor_parameter_writes=False,
            encoder_zero_written=False, calibration_applied=False,
            scope="Operator-identified poses for review. Clearance ends are not verified stops. Cable limits stay fixed.")

        if a2_only:
            self.record.update(schema="forge.disabled_a2_retake", a2_pair_complete=False,
                               scope="Independent A2 retake. Keep physical labels as observed. No signed fit or active map change.")

    def warnings(self, raw):
        notes = []
        for joint, (lo, hi) in ((4, self.mapping.a4_bounds), (6, self.mapping.a6_bounds),
                                (5, self.mapping.raw_limits(5))):
            q = raw[joint-1]
            if not lo <= q <= hi:
                notes.append(f"A{joint} {q:+.2f}° outside cable range [{lo:+.2f}°, {hi:+.2f}°]")
        return notes

    def value(self, index):
        n = self.record["selected"].get(str(index))
        return None if n is None else self.record["captures"][n]["raw_deg"]

    def comparison(self, index, q):
        joint, kind = STEPS[index]
        if joint in (2, 3):
            if kind == "CW":
                return dict(status="CCW required")
            cw = self.value(index-1)
            if self.a2_only:
                if cw is None or not .5 <= abs(q-cw) < 180:
                    raise ValueError("Keep the two distinct endpoints on the same encoder branch, 0.5° to under 180° apart.")
                return dict(cw_raw_deg=cw, ccw_raw_deg=q, raw_deg=[cw, q], span_deg=abs(q-cw),
                            ccw_minus_cw_deg=q-cw, provisional_fit=None, applied=False,
                            physical_alignment_verified=False)
            if cw is None or not .5 <= q-cw < 180:
                raise ValueError("Check CW and CCW labels. Ends must be distinct, increasing, and less than 180° apart. No wrapping.")
            old = self.geometry
            model = [old.model(joint, a) for a in old.raw_limits(joint)]
            raw = [cw, q]
            basis = "Previous CAD stop estimates paired with usable ends. Verify clearance and alignment independently."
        else:
            target = 0.
            if joint == 5:
                straight = self.mapping.document["a5_observations"]["straight_raw_deg"]
                target = self.mapping.model(5, straight)
            raw, model = [q], [target]
            basis = "Independent straight pose" if joint == 5 else "Operator-identified original alignment mark"
        fit = fit_alignment(raw, model, direction=self.mapping.joints[str(joint)]["model_per_raw"])
        return dict(basis=basis, provisional_fit=fit, raw_deg=raw, model_deg=model,
                    previous_offset_deg=self.mapping.joints[str(joint)]["model_intercept_deg"],
                    applied=False, physical_alignment_verified=False)

    def save(self, index, reading):
        if index not in range(len(self.steps)) or any(self.value(i) is None for i in range(index)):
            raise ValueError("Record the earlier references first.")
        joint, kind = STEPS[index]
        raw = reading["mean_raw_deg"]
        comparison = self.comparison(index, raw[joint-1])
        data = deepcopy(self.record)
        if data["captures"]:
            first = data["captures"][0]
            if (reading["port"] != first["port"] or
                    reading["controller"]["base_info"]["build_id"] != first["controller"]["base_info"]["build_id"]):
                raise ValueError("Controller or port changed. Start a separate session.")
        if kind == "CW":
            data["selected"].pop(str(index+1), None)
        data["selected"][str(index)] = len(data["captures"])
        data["captures"].append(dict(reading, joint=joint, kind=kind, raw_deg=raw[joint-1],
                                     cable_warnings=self.warnings(raw),
                                     reading_review=[self.mapping.review_reading(i, q)
                                                     for i, q in enumerate(raw, 1)]))
        data["review"][str(joint)] = comparison
        data["references_complete"] = len(data["selected"]) == len(STEPS)
        if self.a2_only:
            data["a2_pair_complete"] = len(data["selected"]) == 2
        if self.path is None:
            self.directory.mkdir(parents=True, exist_ok=True)
            prefix = "a2-retake-" if self.a2_only else "disabled-"
            folder = tempfile.mkdtemp(prefix=prefix+datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=self.directory)
            self.path = Path(folder) / "references.json"
        _write(self.path, data)
        self.record = data
