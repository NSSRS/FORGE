"""Small, import-safe selection context shared by tool-specific adapters."""
import os
from robot_description.tool_profiles import DEFAULT_TOOL, TOOL_IDS, profile_fingerprint


def current_tool_id():
    tool_id = os.environ.get("FORGE_WELDING_GUN", DEFAULT_TOOL)
    if tool_id not in TOOL_IDS:
        raise ValueError(f"Unknown welding gun: {tool_id}")
    return tool_id


def profile_identity():
    tool_id = current_tool_id()
    return {"id": tool_id, "profile_fingerprint": profile_fingerprint(tool_id)}
