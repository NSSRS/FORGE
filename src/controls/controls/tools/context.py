"""Small, import-safe selection context shared by tool-specific adapters."""
import os
from robot_description.tool_profiles import BASE_TOOL, TOOL_IDS, profile_fingerprint


def current_tool_id():
    # All weld launchers set the selected tool before loading simulation.paths.
    # Unmanaged library callers still load the original, unmodified MJCF.
    tool_id = os.environ.get("FORGE_WELDING_GUN", BASE_TOOL)
    if tool_id not in TOOL_IDS:
        raise ValueError(f"Unknown welding gun: {tool_id}")
    return tool_id


def profile_identity():
    tool_id = current_tool_id()
    return {"id": tool_id, "profile_fingerprint": profile_fingerprint(tool_id)}


def uses_tool_profile(tool_id):
    """Unmanaged offline library calls can still replay the original CAD scene."""
    return tool_id != BASE_TOOL or os.environ.get("FORGE_TOOL_MANAGED_CONTEXT") == "1"
