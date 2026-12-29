"""CLI validation and feature selection for the primary Main 3 application.

Parsing never opens a motor owner. The wall and standard motion workflows share
one application; simulated welder permission cannot authorize physical motors.
"""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path

from controls.controller.limits import MAX_PREPARATION_SPEED_DEG_S
from controls.controller.preparation import MAIN_PREPARATION_DEADLINE_S
from controls.tools.main_entry import normalize_main_arguments


@dataclass(frozen=True)
class MainFeatures:
    motion_mode: str
    welder: str

    @property
    def wall(self):
        return self.motion_mode == "wall"

    @property
    def simulated_welder(self):
        return self.welder == "simulated"


def main_features(args):
    mode = getattr(args, "motion_mode", "wall")
    welder = getattr(args, "welder", None) or ("off" if args.execute else "simulated")
    if mode not in ("wall", "standard") or welder not in ("simulated", "off"):
        raise ValueError("Unknown Main workflow or welder mode")
    if args.execute and welder != "off":
        raise ValueError("Simulated welder permission cannot authorize hardware motion; use --welder off")
    return MainFeatures(mode, welder)


def parse_main_options(argv, root):
    parser = argparse.ArgumentParser(description="FORGE MAIN 3 — unified arm, chassis and simulated welding control")
    parser.add_argument("--mounted-recovery-report", type=Path,
                        help="opt-in static-hang study for Main simulation/plan-only; fresh planning, no saved path replay")
    parser.add_argument("--mount-case", default="tilt_135_head_up",
                        help="checked case in the mounted report (default tilt_135_head_up)")
    parser.add_argument("--motion-mode", choices=("wall", "standard"), default="wall",
                        help="wall commissioning (default), or standard arm/chassis motion")
    parser.add_argument("--welder", choices=("simulated", "off"), default=None,
                        help="simulated sequencer by default offline; off by default with --execute")
    parser.add_argument("--wheel-torque-nm", type=float, default=None, help="wall wheel cap, 12-20 Nm; default from wall profile")
    parser.add_argument("--manual-speed-mm-s", type=float, default=3.0)
    parser.add_argument("--manual-yaw-rad-s", type=float, default=.03)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--simulate", action="store_true")
    mode.add_argument(
        "--audit",
        action="store_true",
        help="offline initial-pose and speed audit; opens no hardware",
    )
    mode.add_argument(
        "--plan-only",
        action="store_true",
        help="solve and validate complete motion offline, without motor owners",
    )
    parser.add_argument(
        "--arm",
        action="store_true",
        help="make the arm owner available; UI motion starts OFF",
    )
    parser.add_argument(
        "--chassis",
        action="store_true",
        help="make the chassis owner available; UI feed starts OFF",
    )
    parser.add_argument("--supported", action="store_true")
    parser.add_argument("--a2-rest-recovery", action="store_true",
                        help="explicit supported retreat from the recorded mounted A2 CW rest stop, inward only at <=1 deg/s")
    parser.add_argument("--mapping-confirmed", action="store_true")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument(
        "--mapping",
        type=Path,
        default=None,
    )
    parser.add_argument(
        "--initial-pose",
        type=Path,
        default=None,
    )
    parser.add_argument(
        "--a1-encoder-turns",
        type=int,
        choices=(-1, 0, 1),
        default=0,
        help="initial A1 branch relative to the saved mapping; hardware Calculate selects the nearest equivalent target from fresh feedback; simulation keeps this branch",
    )
    start_mode = parser.add_mutually_exclusive_group()
    start_mode.add_argument(
        "--demo-initial",
        action="store_true",
        help="simulation-only interior pose; never a hardware substitute",
    )
    start_mode.add_argument(
        "--start-report",
        type=Path,
        help="offline only: initialize fake shafts from a saved six-axis disabled diagnostic",
    )
    parser.add_argument(
        "--no-preview", action="store_true", help="disable the embedded 3D renderer"
    )
    parser.add_argument(
        "--arm-profile",
        type=Path,
        help="arm rig file (default: 125%% rated-torque welding profile for planning and hardware)",
    )
    parser.add_argument(
        "--chassis-profile", type=Path,
        default=None,
        help="wheel mapping and limits; wall mode uses the Nm wall profile; standard mode uses the commissioned bench profile",
    )
    parser.add_argument(
        "--profile",
        choices=("debug", "weld"),
        default="debug",
        help="weld uses the original 2 Hz target and native guarded model limits; debug retains low-speed policy",
    )
    parser.add_argument("--hz", type=float)
    parser.add_argument("--amplitude-mm", type=float, default=10.0)
    parser.add_argument("--feed-mm-s", type=float)
    parser.add_argument(
        "--cycles", type=int, default=6,
        help="cycles in the checked plan/preview block; the panel repeats it until Pause unless --single-pass is set",
    )
    parser.add_argument(
        "--tracker", choices=("pid", "paced"), default="pid",
        help="PID position tracking with bounded velocity feedforward (default), or legacy feedback-paced preparation",
    )
    parser.add_argument(
        "--weld-a1-shaper-only", action="store_true",
        help="Arm-only PID trial: omit A1 host correction during welding and retain command shaping",
    )
    parser.add_argument(
        "--weld-response-profile", type=Path,
        help="Explicit provisional A1/A6 periodic response profile for continuous arm-only welding",
    )
    parser.add_argument(
        "--single-pass", action="store_true",
        help="stop and hold after the planned --cycles; by default welding repeats until Pause / Hold",
    )
    parser.add_argument(
        "--optimize-preparation",
        action="store_true",
        help="compare shorter checked staging poses within selected limits; explicitly permits them on hardware",
    )
    parser.add_argument("--preparation-planner", choices=("direct-first", "staged"),
                        default="direct-first", help="prefer a checked direct raised approach, or compare all staging candidates")
    parser.add_argument(
        "--approach-lift-mm",
        type=float,
        default=0.0,
        help="require a checked raised-tool approach at this height above the weld point (0–150 mm); 0 retains automatic route selection",
    )
    parser.add_argument(
        "--lowering-seconds",
        type=float,
        default=0.0,
        help="minimum duration of the final lowering move; requires --approach-lift-mm, leaves earlier moves unchanged (0 keeps existing timing)",
    )
    parser.add_argument(
        "--prep-seconds",
        type=float,
        help="required recovery-to-weld-ready deadline, including settling (default/max 10 s); does not override motor limits",
    )
    parser.add_argument(
        "--time-scale",
        type=float,
        default=1.0,
        help="explicit common slowdown of arm frequency and chassis feed",
    )
    parser.add_argument(
        "--strict-timing",
        action="store_true",
        help="reject infeasible timing instead of automatically slowing it",
    )
    parser.add_argument(
        "--lock-base-yaw",
        action="store_true",
        help="retain the old fixed-D1 experiment instead of using D1 redundancy",
    )
    parser.add_argument(
        "--max-speed-deg-s",
        type=float,
        help=f"preparation speed request (default/max {MAX_PREPARATION_SPEED_DEG_S:g} deg/s); each axis remains capped by its guarded native speed and torque-derived acceleration",
    )
    parser.add_argument(
        "--solution",
        type=Path,
        help="reuse a CMA-ES candidate; revalidate fingerprints and the complete route",
    )
    parser.add_argument(
        "--output", type=Path,
        help="optional new report path (default under per-user forge/main3 state, separated by tool)",
    )
    args = parser.parse_args(normalize_main_arguments(argv))
    try:
        features = main_features(args)
    except ValueError as exc:
        parser.error(str(exc))
    args.welder = features.welder
    if not args.execute:
        os.environ["ROS_DOMAIN_ID"] = "97"
    if features.wall:
        if args.execute and not args.supported:
            parser.error("Wall hardware requires --supported, including chassis-only operation")
        if not 0 < args.manual_speed_mm_s <= 12 or not 0 < args.manual_yaw_rad_s <= .07:
            parser.error("Manual wall speed must be 0-12 mm/s and yaw 0-0.07 rad/s")
        if args.wheel_torque_nm is not None and not 12 <= args.wheel_torque_nm <= 20:
            parser.error("Wheel torque selection must be 12-20 Nm")
        if args.feed_mm_s is None:
            args.feed_mm_s = 3.0
    if args.chassis_profile is None:
        args.chassis_profile = root / "src/bringup/config" / (
            "chassis_wall_test.yaml" if features.wall else "chassis_four_motor_bench.yaml")
    from controls.tools.context import current_tool_id
    if current_tool_id() == "apg35f_air" and args.weld_response_profile is not None:
        parser.error("APG35F has no measured response profile; APW503 compensation belongs to the water-cooled gun only")
    # Main's recovery deadline applies to every workflow and selected gun.
    # The request reaches the existing per-axis guard, never the 100 deg/s
    # ceiling itself when the selected motor's guard is lower.
    if args.max_speed_deg_s is None:
        args.max_speed_deg_s = MAX_PREPARATION_SPEED_DEG_S
    if args.prep_seconds is None:
        args.prep_seconds = MAIN_PREPARATION_DEADLINE_S
    if not 0 < args.prep_seconds <= MAIN_PREPARATION_DEADLINE_S:
        parser.error("Main recovery must finish within 10 seconds; --prep-seconds must be >0 and <=10")
    experiment = json.loads(
        (root / "src/controls/config/weld_experiment.json").read_text()
    )
    if args.hz is None:
        args.hz = experiment["frequency_hz"] if args.profile == "weld" else 2.0
    if args.feed_mm_s is None:
        args.feed_mm_s = (
            args.hz * experiment["feed_distance_per_cycle_mm"]
            if args.profile == "weld"
            else 12.0
        )
    if args.optimize_preparation and args.audit:
        parser.error("--optimize-preparation requires planning; it is unavailable with --audit")
    if args.weld_a1_shaper_only and (
        args.tracker != "pid" or not args.arm or args.chassis or args.plan_only or args.audit
    ):
        parser.error("--weld-a1-shaper-only requires a live panel with --arm alone and --tracker pid")
    args.weld_response_document = None
    if args.weld_response_profile is not None:
        if (args.tracker != "pid" or not args.arm or args.chassis or args.plan_only
                or args.audit or args.single_pass or args.weld_a1_shaper_only):
            parser.error("--weld-response-profile requires continuous --arm alone, --tracker pid, and no A1 isolation switch")
        try:
            args.weld_response_document = json.loads(args.weld_response_profile.read_text())
            if not isinstance(args.weld_response_document, dict):
                raise ValueError("Expected a response profile object")
        except (OSError, ValueError) as exc:
            parser.error(f"Cannot read weld response profile: {exc}")
    if args.a2_rest_recovery and not (args.execute and args.arm and args.supported):
        parser.error("--a2-rest-recovery requires --execute --arm --supported")
    if args.execute:
        if not (args.arm or args.chassis):
            parser.error("Select --arm and/or --chassis explicitly for hardware")
        if args.arm and not args.supported:
            parser.error("Arm hardware requires --supported")
        if args.chassis and not args.mapping_confirmed:
            parser.error("Chassis hardware requires --mapping-confirmed")
        if args.demo_initial:
            parser.error("--demo-initial is simulation-only")
        if args.start_report:
            parser.error(
                "--start-report is offline-only; hardware always uses fresh feedback"
            )
    else:
        if not (args.arm or args.chassis):
            args.arm = args.chassis = True
    if args.start_report and args.audit:
        parser.error("--start-report requires simulation or --plan-only")
    return args
