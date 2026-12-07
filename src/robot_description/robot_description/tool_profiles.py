"""Independent welding-tool data and complete, content-addressed MJCF views.

The water-cooled model stays in its original package directory. Air-cooled
files are stored outside that directory so they cannot change its historical
scene fingerprint. Selection does not mutate either source model or globals.
"""
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile

DEFAULT_TOOL = "apw503_water"
TOOL_IDS = (DEFAULT_TOOL, "apg35f_air")
_MODEL_SUFFIXES = {".xml", ".json", ".obj", ".stl", ".msh"}


def _package_directory():
    candidates = [Path(__file__).resolve().parents[1],
                  Path(__file__).resolve().parents[1] / "share/robot_description",
                  Path(sys.prefix) / "share/robot_description"]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("robot_description")))
    except (ImportError, LookupError):
        pass
    for path in candidates:
        if (path / "mujoco/robot.xml").is_file() and (path / "tool_profiles").is_dir():
            return path
    raise FileNotFoundError("Welding-tool data not found; install robot_description.")


def _validated_id(tool_id):
    if tool_id not in TOOL_IDS:
        raise ValueError(f"Unknown welding gun {tool_id!r}; choose one of {TOOL_IDS}.")
    return tool_id


def _raw_document(tool_id):
    tool_id = _validated_id(tool_id)
    folder = _package_directory() / "tool_profiles" / tool_id
    document = json.loads((folder / "profile.json").read_text(encoding="utf-8"))
    if (document.get("schema") != "forge.welding_tool_profile"
            or document.get("version") != 1 or document.get("id") != tool_id):
        raise ValueError(f"Invalid welding-tool profile: {folder}")
    return folder, document


def profile_document(tool_id=DEFAULT_TOOL):
    """Return fresh selected-tool data, including CAD assumptions and corrections."""
    folder, document = _raw_document(tool_id)
    if document.get("geometry_file"):
        path = (folder / document["geometry_file"]).resolve()
        if not path.is_relative_to(folder.resolve()):
            raise ValueError("Tool geometry must stay within its profile directory")
        geometry = json.loads(path.read_text(encoding="utf-8"))
        document["geometry"] = geometry
        document["material_assumption"] = geometry["material_assumption"]
        document["mounting"] = geometry["mounting"]
        document["inertia"] = geometry["inertia"]
    return document


def _profile_references(folder, document):
    references = {"profile.json": folder / "profile.json"}
    for field in ("geometry_file", "initial_pose_file"):
        if document.get(field):
            path = (folder / document[field]).resolve()
            if not path.is_relative_to(folder.resolve()):
                raise ValueError("Referenced tool data must stay within its profile directory")
            if not path.is_file():
                raise FileNotFoundError(f"Missing tool data: {path}")
            references[path.relative_to(folder.resolve()).as_posix()] = path
    return references


def profile_initial_pose(tool_id=DEFAULT_TOOL):
    """Resolve a tool-specific demo standby; None preserves the legacy default."""
    folder, document = _raw_document(tool_id)
    if not document.get("initial_pose_file"):
        return None
    references = _profile_references(folder, document)
    return references[document["initial_pose_file"]]


@dataclass(frozen=True)
class DemoSettings:
    seam_xy_m: tuple[float, float]
    initial_pose: Path | None
    source: str
    calibration_changed: bool = False


def get_demo_settings(tool_id=DEFAULT_TOOL):
    """Read an immutable demo-settings snapshot; source changes are not memoized."""
    _, document = _raw_document(tool_id)
    demo = document.get("demo")
    if demo is None:
        return None
    seam = demo.get("seam_xy_m")
    if (not isinstance(seam, list) or len(seam) != 2
            or any(isinstance(value, bool) or not isinstance(value, (int, float))
                   or not math.isfinite(value) for value in seam)):
        raise ValueError("Demo seam_xy_m must contain two finite coordinates")
    if demo.get("calibration_changed") is not False:
        raise ValueError("Demo settings must not change measured calibration")
    return DemoSettings(tuple(float(value) for value in seam),
                        profile_initial_pose(tool_id), str(demo.get("source", "")))


@dataclass(frozen=True)
class ToolProfile:
    id: str
    label: str
    description: str

    def metadata(self):
        return profile_document(self.id)


def get_profile(tool_id=DEFAULT_TOOL):
    document = profile_document(tool_id)
    return ToolProfile(document["id"], document["label"], document["description"])


def list_profiles():
    return tuple(get_profile(tool_id) for tool_id in TOOL_IDS)


def _model_files(folder):
    """Only public model inputs; never credentials or export configuration."""
    result = {}
    for path in sorted(folder.rglob("*")):
        if not path.is_file() or path.suffix.lower() not in _MODEL_SUFFIXES:
            continue
        relative = path.relative_to(folder)
        if path.name == "config.json" or (len(relative.parts) > 1 and relative.parts[0] != "assets"):
            continue
        result[relative.as_posix()] = path
    return result


def _model_inputs(tool_id):
    folder, document = _raw_document(tool_id)
    base = _package_directory() / "mujoco"
    inputs = _model_files(base)
    overlay_name = document.get("model_overlay")
    if overlay_name:
        overlay = (folder / overlay_name).resolve()
        if not overlay.is_relative_to(folder.resolve()):
            raise ValueError("Tool overlay must stay within its profile directory")
        for name in document.get("remove_base_assets", ()):
            if Path(name).name != name:
                raise ValueError("Removed model assets must be plain filenames")
            inputs.pop("assets/" + name, None)
        inputs.update(_model_files(overlay))
    if "robot.xml" not in inputs or "scene.xml" not in inputs:
        raise ValueError(f"Incomplete model for {tool_id}")
    return base, folder, document, inputs


def _identity(folder, document, inputs):
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest()
              for name, path in sorted(inputs.items())}
    # Include profile settings as well as every selected geometry/model byte.
    references = {name: hashlib.sha256(path.read_bytes()).hexdigest()
                  for name, path in sorted(_profile_references(folder, document).items())}
    payload = {"materialization_version": 2, "profile": document,
               "profile_files": references, "files": hashes}
    digest = hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":"),
                                      ensure_ascii=False).encode("utf-8")).hexdigest()
    return digest, hashes


def profile_fingerprint(tool_id=DEFAULT_TOOL):
    """Identity of the selected model plus its tool-specific configuration."""
    _, folder, document, inputs = _model_inputs(tool_id)
    return _identity(folder, document, inputs)[0]



def profile_file_state(tool_id=DEFAULT_TOOL):
    """Cheap immutable source-file state for a previously identified tool.

    This supplements the content fingerprint captured during selection. It does
    not replace that fingerprint when calculating a new plan. Controller owners
    can compare the tuple without re-reading every mesh in their command loop.
    Removed or added model inputs also change the returned state.
    """
    _, folder, document, inputs = _model_inputs(tool_id)
    paths = set(inputs.values()) | set(_profile_references(folder, document).values())
    rows = []
    for path in sorted(paths):
        stat = path.stat()
        rows.append((str(path), stat.st_size, stat.st_mtime_ns,
                     stat.st_ctime_ns, stat.st_ino))
    return tuple(rows)


def _check_materialized(folder, hashes):
    actual = _model_files(folder)
    # A cache manifest is provenance rather than a model input.
    actual.pop("tool_profile_cache.json", None)
    if set(actual) != set(hashes):
        raise RuntimeError(f"Welding-tool cache contents changed: {folder}")
    for name, path in actual.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != hashes[name]:
            raise RuntimeError(f"Welding-tool cache file changed: {path}")


def materialize_model(tool_id=DEFAULT_TOOL, cache_root=None):
    """Resolve a gun without changing the legacy model or environment.

    Water-cooled selection returns the original package model directly. The
    air-cooled model is a complete private copy, shared only by identical input
    content. Source changes create a new cache directory; modified cached model
    files are rejected instead of silently reused or overwriting an active view.
    """
    base, folder, document, inputs = _model_inputs(tool_id)
    if tool_id == DEFAULT_TOOL:
        return base
    identity, hashes = _identity(folder, document, inputs)
    # Existing planning consumers hash every top-level XML in the model folder.
    # This marker binds demo/profile data to that identity without changing any
    # legacy model or adding tool metadata to physical geometry.
    marker_name = "welding_tool_profile.xml"
    if marker_name in inputs:
        raise ValueError("Source model cannot override the generated tool identity marker")
    marker = (f'<mujoco model="{tool_id}"><custom><text name="welding_tool_profile" '
              f'data="{identity}"/></custom></mujoco>\n').encode("utf-8")
    hashes[marker_name] = hashlib.sha256(marker).hexdigest()
    if cache_root is None:
        cache_root = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "forge/tool-models"
    cache_root = Path(cache_root).expanduser().resolve()
    cache_root.mkdir(parents=True, exist_ok=True)
    destination = cache_root / (tool_id + "-" + identity)
    if destination.exists():
        _check_materialized(destination, hashes)
        return destination
    with tempfile.TemporaryDirectory(prefix=".tool-model-", dir=cache_root) as scratch:
        scratch = Path(scratch)
        for name, source in inputs.items():
            target = scratch / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
        (scratch / marker_name).write_bytes(marker)
        # Detect an input changing during the copy before exposing a partial view.
        _check_materialized(scratch, hashes)
        (scratch / "tool_profile_cache.json").write_text(json.dumps(
            {"tool_id": tool_id, "profile_fingerprint": identity, "files": hashes,
             "profile_files": {name: hashlib.sha256(path.read_bytes()).hexdigest()
                               for name, path in _profile_references(folder, document).items()}},
            indent=2) + "\n", encoding="utf-8")
        try:
            scratch.rename(destination)
        except OSError:
            if not destination.exists():
                raise
            _check_materialized(destination, hashes)
    return destination
