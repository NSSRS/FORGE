"""Select immutable gun data before importing model-dependent control code."""
import argparse
import importlib
import json
import os
from pathlib import Path
import sys

from robot_description.tool_profiles import BASE_TOOL, DEFAULT_TOOL, TOOL_IDS, materialize_model


def split_selection(argv):
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    # A preselected legacy model directory still means water unless the
    # operator explicitly selects a gun. Never label that model as air.
    default = BASE_TOOL if os.environ.get("FORGE_MODEL_DIR") else DEFAULT_TOOL
    parser.add_argument("--gun", choices=TOOL_IDS,
                        default=os.environ.get("FORGE_WELDING_GUN", default))
    args, remaining = parser.parse_known_args(argv)
    if args.gun not in TOOL_IDS:
        raise ValueError(f"Unknown welding gun: {args.gun}")
    explicit = any(x == "--gun" or x.startswith("--gun=") for x in argv)
    return args.gun, remaining, explicit


def configure(tool_id, *, explicit=True):
    # Model modules cache their directory at import time. Never switch an active
    # session in place; planner children inherit this selection through env.
    managed = os.environ.get("FORGE_TOOL_MANAGED_CONTEXT") == "1"
    keep_override = tool_id == BASE_TOOL and not explicit and not managed
    workspace = Path(__file__).resolve().parents[4]
    cache_root = (workspace / "build/simulation/tool-models"
                  if (workspace / "scripts").is_dir() else None)
    model = (Path(os.environ["FORGE_MODEL_DIR"]).expanduser().resolve()
             if keep_override and os.environ.get("FORGE_MODEL_DIR")
             else materialize_model(tool_id, cache_root=cache_root))
    loaded = sys.modules.get("simulation.paths")
    if loaded is not None and loaded.MODEL_DIR.resolve() != model.resolve():
        raise RuntimeError("Changing welding guns requires a fresh control session")
    os.environ["FORGE_WELDING_GUN"] = tool_id
    os.environ["FORGE_MODEL_DIR"] = str(model)
    os.environ["FORGE_TOOL_MANAGED_CONTEXT"] = "1"
    return model


def _has_option(argv, name):
    # The legacy control parser accepts unique long-option abbreviations.
    # Recognize them before injecting defaults or rejecting old compensation.
    return any(token.startswith("--") and len(token) > 2 and name.startswith(token)
               for token in (x.partition("=")[0] for x in argv))


def validate_options(tool_id, argv):
    if tool_id == "apg35f_air" and _has_option(argv, "--weld-response-profile"):
        raise ValueError("APG35F has no measured response profile. Remove "
                         "--weld-response-profile; APW503 compensation belongs "
                         "to the water-cooled gun only.")


def arguments_for_switch(arguments, next_tool):
    """Keep user-supplied tuning/search options with their selected gun."""
    active, remaining, _ = split_selection(arguments)
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=True)
    parser.add_argument("--output")
    parser.add_argument("--weld-response-profile")
    parser.add_argument("--solution")
    parser.add_argument("--initial-pose")
    parser.add_argument("--start-report")
    parser.add_argument("--mounted-recovery-report")
    parser.add_argument("--mount-case")
    parser.add_argument("--demo-initial", action="store_true")
    options, common = parser.parse_known_args(remaining)
    remembered = json.loads(os.environ.get("FORGE_GUN_SESSION_OPTIONS", "{}"))
    if not isinstance(remembered, dict):
        raise ValueError("Invalid per-gun session options")
    profile_options = ("weld_response_profile", "solution", "initial_pose", "start_report",
                       "mounted_recovery_report", "mount_case")
    remembered[active] = {name: getattr(options, name) for name in
                          (*profile_options, "demo_initial") if getattr(options, name)}
    selected = remembered.get(next_tool, {})
    if not isinstance(selected, dict):
        raise ValueError("Invalid selected-gun session options")
    for name in profile_options:
        value = selected.get(name)
        if value is not None:
            if not isinstance(value, str):
                raise ValueError("Invalid selected-gun option value")
            common += ["--" + name.replace("_", "-"), value]
    demo_initial = selected.get("demo_initial", False)
    if type(demo_initial) is not bool:
        raise ValueError("Invalid selected-gun demo-start switch")
    if demo_initial:
        common.append("--demo-initial")
    validate_options(next_tool, common)
    os.environ["FORGE_GUN_SESSION_OPTIONS"] = json.dumps(remembered)
    return ["--gun", next_tool, *common]


def _run_selected(module_name, argv):
    if module_name in ("controls.hardware.main_app", "controls.hardware.weld_app"):
        from .main_entry import normalize_main_arguments
        argv = normalize_main_arguments(argv)
    tool_id, remaining, explicit = split_selection(argv)
    validate_options(tool_id, remaining)
    # --help does not need to create a model cache or import a motor owner.
    help_requested = "--help" in remaining or "-h" in remaining
    if help_requested:
        print(f"Gun selection: --gun {{{','.join(TOOL_IDS)}}}; default: {DEFAULT_TOOL}")
    else:
        configure(tool_id, explicit=explicit)
    if module_name in ("controls.hardware.main_app", "controls.hardware.weld_app"):
        mounted = None
        if not help_requested:
            from .mounted_session import configure_runtime
            mounted = configure_runtime(tool_id, remaining)
        if tool_id == "apg35f_air" and not help_requested and mounted is None and not _has_option(remaining, "--initial-pose"):
            from .standby import initial_pose_for_mapping
            mapping_parser = argparse.ArgumentParser(add_help=False)
            mapping_parser.add_argument("--mapping")
            mapping_parser.add_argument("--motion-mode", default="wall")
            mapping_options, _ = mapping_parser.parse_known_args(remaining)
            if mapping_options.mapping is None and (mapping_options.motion_mode == "wall" or (_has_option(remaining, "--execute") and _has_option(remaining, "--arm"))):
                from motors.arm_calibration import CHASSIS_MAPPING
                from robot_description.tool_profiles import profile_initial_pose
                mapping_options.mapping = profile_initial_pose(tool_id).parents[2] / "config" / CHASSIS_MAPPING
            remaining = [*remaining, "--initial-pose",
                         str(initial_pose_for_mapping(mapping_options.mapping))]
        if not help_requested and not _has_option(remaining, "--output"):
            from .session_paths import main_output_path
            remaining = [*remaining, "--output", str(main_output_path(tool_id=tool_id))]
        module = importlib.import_module(module_name)
        return module.main(remaining)
    module = importlib.import_module(module_name)
    previous = sys.argv
    try:
        sys.argv = [previous[0], *remaining]
        return module.main()
    finally:
        sys.argv = previous


def main(argv=None):
    from .main_entry import normalize_main_arguments
    try:
        arguments = normalize_main_arguments(sys.argv[1:] if argv is None else argv)
        if not _has_option(arguments, "--execute"):
            os.environ["ROS_DOMAIN_ID"] = "97"
        result = _run_selected("controls.hardware.main_app", arguments)
        # Headless audit/plan-only runs must retain the legacy no-Qt path.
        selection = sys.modules.get("controls.tools.selection")
        next_tool = selection.consume_pending_tool() if selection is not None else None
        if next_tool is not None and result == 0:
            # main has joined the owner thread, completed teardown and saved its
            # report. Replace this process before any new model module imports.
            switched = arguments_for_switch(arguments, next_tool)
            entry = (["-m", "controls.tools.runtime"] if
                     Path(sys.argv[0]).resolve() == Path(__file__).resolve()
                     else [sys.argv[0]])
            os.execv(sys.executable, [sys.executable, *entry, *switched])
        return result
    except (ValueError, RuntimeError, OSError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


def main2(argv=None):
    """Archived launch name; use the primary Main 3 simulated welding workflow."""
    print("Main 2 is archived; opening Main 3 with simulated welding.", file=sys.stderr)
    return main([*list(sys.argv[1:] if argv is None else argv), "--welder", "simulated"])


def main3(argv=None):
    """Alias for the primary Main Program."""
    return main(argv)


def weave_main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    try:
        return _run_selected("controls.simulation.weave_xy_z", arguments)
    except (ValueError, RuntimeError, OSError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


def mirror_main(argv=None):
    return _run_selected("visualization.arm_pose_mirror",
                         list(sys.argv[1:] if argv is None else argv))


def analysis_main(argv=None):
    return _run_selected("controls.hardware.weld_accuracy",
                         list(sys.argv[1:] if argv is None else argv))


def optimize_main(argv=None):
    return _run_selected("controls.controller.weld_search",
                         list(sys.argv[1:] if argv is None else argv))


def render_main(argv=None):
    return _run_selected("simulation.weld_animation",
                         list(sys.argv[1:] if argv is None else argv))


if __name__ == "__main__":
    raise SystemExit(main())
