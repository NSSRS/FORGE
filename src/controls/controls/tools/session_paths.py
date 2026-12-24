"""Per-user MAIN 2.0 session paths; path selection does not create files."""

from datetime import datetime, timezone
import os
from pathlib import Path
import uuid


def main2_output_path(*, tool_id=None, directory=None):
    """Allocate a unique name outside the shared sudo-owned motion log tree.

    Actual directory creation/open belongs to the owner so storage errors can
    be recovered in the interface before any motion owner is initialized.
    A selected directory receives a separate main2 subtree; no evidence is moved.
    """
    if tool_id is None:
        from .context import current_tool_id
        tool_id = current_tool_id()
    if tool_id not in ("apg35f_air", "apw503_water"):
        raise ValueError("Unknown welding tool for session storage")
    if directory is None:
        configured = os.environ.get("XDG_STATE_HOME", "")
        state = Path(configured) if configured and Path(configured).is_absolute() else Path.home() / ".local/state"
        base = state / "forge/main2"
    else:
        base = Path(directory).expanduser().resolve() / "main2"
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    return base / tool_id / "sessions" / (stamp + "-" + uuid.uuid4().hex[:8]) / "session.json"
