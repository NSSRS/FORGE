"""Per-user primary Main 3 session paths; path selection does not create files."""

from datetime import datetime, timezone
import os
from pathlib import Path
import uuid


def _output_path(namespace, *, tool_id=None, directory=None):
    """Allocate a unique name outside the shared sudo-owned motion log tree.

    Actual directory creation/open belongs to the owner so storage errors can
    be recovered in the interface before any motion owner is initialized.
    A selected directory receives a separate main3 subtree; no evidence is moved.
    """
    if tool_id is None:
        from .context import current_tool_id
        tool_id = current_tool_id()
    if tool_id not in ("apg35f_air", "apw503_water"):
        raise ValueError("Unknown welding tool for session storage")
    if directory is None:
        configured = os.environ.get("XDG_STATE_HOME", "")
        state = Path(configured) if configured and Path(configured).is_absolute() else Path.home() / ".local/state"
        base = state / "forge" / namespace
    else:
        base = Path(directory).expanduser().resolve() / namespace
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    return base / tool_id / "sessions" / (stamp + "-" + uuid.uuid4().hex[:8]) / "session.json"


def main_output_path(**kwargs):
    return _output_path("main3", **kwargs)


# Historical imports remain compatible; all new sessions use one namespace.
main3_output_path = main_output_path
main2_output_path = main_output_path
