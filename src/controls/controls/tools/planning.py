"""Selection-aware planner routing with a separate APG35F execution adapter."""

from pathlib import Path
import json

from controls.hardware.weld_control import WeldController
from .context import current_tool_id, profile_identity, uses_tool_profile


def selected_tool_identity():
    """Identify source tool data and the exact active model; call before motion."""
    from simulation.arm_calibration import scene_fingerprint
    from simulation.paths import MODEL_DIR

    identity = dict(profile_identity())
    try:
        cache = json.loads((MODEL_DIR / "tool_profile_cache.json").read_text())
    except (OSError, ValueError) as exc:
        raise ValueError("Select a gun with --gun to load its validated tool model") from exc
    if (cache.get("tool_id") != identity["id"]
            or cache.get("profile_fingerprint") != identity["profile_fingerprint"]):
        raise ValueError("Welding gun source settings changed. Reopen the session before planning.")
    identity["scene_fingerprint"] = scene_fingerprint(MODEL_DIR / "robot.xml")
    return identity


def build_plan(request):
    """Picklable worker entry; spawn inherits the selected process environment."""
    from controls.controller.weld_plan import build_plan as legacy_build_plan

    tool_id = current_tool_id()
    if not uses_tool_profile(tool_id):
        return legacy_build_plan(request)
    if tool_id == "apg35f_air":
        if request.get("weld_response_profile") is not None:
            raise ValueError("APG35F has no measured response profile; APW503 compensation cannot be reused")
        from .air_cooled import AirCooledTool

        AirCooledTool.load()
    identity = selected_tool_identity()
    supplied = request.get("welding_gun")
    if supplied is not None and supplied != identity:
        raise ValueError("Planning request belongs to a different welding gun or model")
    plan = legacy_build_plan(request)
    if selected_tool_identity() != identity:
        raise ValueError("Welding gun data changed while planning; calculate again")
    if plan.get("scene_fingerprint") != identity["scene_fingerprint"]:
        raise ValueError("Planner returned a different model identity")
    # Preserve legacy request hashing: the panel compares it with its original
    # request. Tool identity is additional plan evidence, not a request rewrite.
    plan["welding_gun"] = identity
    return plan


def _active_model_file_state(directory):
    """Cheap freshness check; full content hashing belongs in the planner worker."""
    directory = Path(directory)
    files = set(directory.glob("*.xml")) | set(directory.glob("*.json"))
    files.update(p for p in (directory / "assets").rglob("*")
                 if p.is_file() and p.suffix.lower() in (".obj", ".stl", ".msh"))
    result = []
    for path in sorted(files):
        stat = path.stat()
        result.append((str(path), stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns, stat.st_ino))
    return tuple(result)


class AirCooledWeldController(WeldController):
    """Use the shared motor state machine only for this selected APG35F model."""

    def __init__(self, *args, **kwargs):
        if current_tool_id() != "apg35f_air":
            raise ValueError("Air-cooled controller requires the APG35F process context")
        if kwargs.get("weld_response_profile") is not None:
            raise ValueError("APG35F cannot use the water-cooled gun's measured response profile")
        from .tracking import AirCooledTrackingSettings
        tracking = kwargs.get("tracking_settings")
        if tracking is not None and not isinstance(tracking, AirCooledTrackingSettings):
            raise ValueError("APG35F requires its own tracking settings; old gun lag cannot be reused")
        from .air_cooled import AirCooledTool
        from robot_description.tool_profiles import profile_file_state
        tool = AirCooledTool.load()
        self.model_directory = tool.model_directory.resolve()
        self.welding_gun = selected_tool_identity()
        self._profile_file_state = profile_file_state("apg35f_air")
        self._model_file_state = _active_model_file_state(self.model_directory)
        super().__init__(*args, **kwargs)

    def load_plan(self, plan):
        from robot_description.paths import model_directory
        from robot_description.tool_profiles import profile_file_state
        if (current_tool_id() != "apg35f_air"
                or model_directory().resolve() != self.model_directory):
            raise ValueError("Welding gun selection changed; reopen the control session")
        if (profile_file_state("apg35f_air") != self._profile_file_state
                or _active_model_file_state(self.model_directory) != self._model_file_state):
            raise ValueError("Welding gun data changed; reopen the control session")
        if plan.get("welding_gun") != self.welding_gun:
            raise ValueError("Plan belongs to a different welding gun or model; calculate again")
        if plan.get("scene_fingerprint") != self.welding_gun["scene_fingerprint"]:
            raise ValueError("APG35F plan model identity does not match this controller")
        if plan.get("weld_response") is not None or plan.get("weld_entry") is not None:
            raise ValueError("APG35F plan cannot contain unqualified gun response compensation")
        return super().load_plan(plan)


def controller_class():
    """Leave the legacy water-cooled execution class unchanged."""
    return AirCooledWeldController if current_tool_id() == "apg35f_air" else WeldController
