"""Shared model location and explicit source-only export workspace."""
from pathlib import Path
import sys
from robot_description.paths import model_directory

MODEL_DIR = model_directory()


def load_model_spec(path):
    """Load a robot MJCF, including Unicode CAD filenames on Windows."""
    import mujoco

    spec = mujoco.MjSpec.from_file(str(path))
    if sys.platform == "win32":
        names = {Path(mesh.file).name for mesh in spec.meshes if mesh.file}
        spec.assets.update({name: (path.parent / spec.meshdir / name).read_bytes()
                            for name in names})
    return spec


def source_workspace():
    root = Path(__file__).resolve().parents[3]
    if not (root / 'scripts/export_onshape.py').is_file():
        raise RuntimeError('CAD export/integration requires a source checkout; use scripts/ launchers.')
    return root
