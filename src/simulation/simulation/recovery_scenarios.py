"""Offline mounted recovery scenes; CAD clearance overlays and explicit gravity frames."""
import hashlib
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def mounting_scenarios():
    """Tilt from floor: 90 vertical; 135/150/165 are 45/60/75 past vertical."""
    rows = [dict(name='upright_reference', tilt_deg=0., heading_deg=0.)]
    for tilt in (90., 135., 150., 165.):
        for heading, label in ((0., 'head_up'), (90., 'left_up'), (180., 'head_down'), (270., 'right_up')):
            rows.append(dict(name=f'tilt_{int(tilt)}_{label}', tilt_deg=tilt, heading_deg=heading))
    rows.append(dict(name='ceiling', tilt_deg=180., heading_deg=0.))
    for row in rows:
        row['gravity_surface_frame_m_s2'] = gravity_vector(row['tilt_deg'], row['heading_deg'])
    return rows


def gravity_vector(tilt_deg, heading_deg):
    """Surface frame: X forward, Y left, Z away from steel; head-up gravity is -X."""
    if not all(math.isfinite(v) for v in (tilt_deg, heading_deg)) or not 0 <= tilt_deg <= 180:
        raise ValueError('Require finite heading and tilt in [0, 180] degrees')
    tilt, heading = map(math.radians, (tilt_deg, heading_deg))
    return [-9.81*math.sin(tilt)*math.cos(heading),
            -9.81*math.sin(tilt)*math.sin(heading), -9.81*math.cos(tilt)]


def load_platform(path):
    document = json.loads(Path(path).read_text(encoding='utf-8'))
    if document.get('schema') != 'forge.electronics_clearance' or document.get('version') != 1:
        raise ValueError('Unsupported electronics overlay')
    padding = document['padding_m']
    if not math.isfinite(padding) or not 0 <= padding <= .02 or not document['components']:
        raise ValueError('Invalid electronics clearance padding/components')
    names = set()
    for row in document['components']:
        lo, hi = row['study_bounds_m']
        if len(lo) != 3 or len(hi) != 3 or any(not math.isfinite(v) for v in lo+hi):
            raise ValueError('Invalid CAD bounds')
        if any(a >= b for a, b in zip(lo, hi)) or row['name'] in names:
            raise ValueError('Empty CAD bounds or duplicate component')
        names.add(row['name'])
    return document


def materialize_scene(tool_id, platform_path, destination):
    """Copy the selected gun cache, add CAD boxes and a strict steel plane.

    Source models and production caches remain immutable. This function must run
    before importing simulation.paths in the study process.
    """
    from robot_description.tool_profiles import materialize_model, profile_fingerprint
    document = load_platform(platform_path)
    destination = Path(destination).resolve()
    source = materialize_model(tool_id)
    identity = hashlib.sha256((profile_fingerprint(tool_id)+Path(platform_path).read_text(encoding='utf-8')+'recovery-scene-v2-strict-floor').encode()).hexdigest()
    target = destination / identity
    marker = target / 'recovery_scene.json'
    if marker.exists():
        saved = json.loads(marker.read_text())
        if saved['identity'] != identity:
            raise ValueError('Recovery scene identity mismatch')
        for name, expected in saved['xml_sha256'].items():
            if hashlib.sha256((target/name).read_bytes()).hexdigest() != expected:
                raise ValueError('Recovery scene changed; use a new output directory')
        return target, saved
    if target.exists():
        raise ValueError('Incomplete recovery scene; use a new output directory')
    shutil.copytree(source, target)
    changed = []
    for path in target.glob('*.xml'):
        tree = ET.parse(path)
        body = tree.find(".//body[@name='body']")
        if body is None:
            continue
        for row in document['components']:
            lo, hi = row['study_bounds_m']
            position = [(a+b)/2 for a,b in zip(lo,hi)]
            size = [(b-a)/2+document['padding_m'] for a,b in zip(lo,hi)]
            ET.SubElement(body, 'geom', name=row['name'], type='box',
                          pos=' '.join(map(str,position)), size=' '.join(map(str,size)),
                          rgba=' '.join(map(str,row['color'])), group='1', mass='0',
                          contype='1', conaffinity='1')
        # Use the authored preview_floor at its compiled location. The offline
        # MountedGeometry treats it as strict and independently checks mesh vertices.
        tree.write(path, encoding='utf-8', xml_declaration=True)
        changed.append(path.name)
    if 'robot.xml' not in changed:
        raise ValueError('No robot body available for CAD overlay')
    saved = dict(identity=identity, tool_id=tool_id, tool_profile_fingerprint=profile_fingerprint(tool_id),
                 platform_sha256=hashlib.sha256(Path(platform_path).read_bytes()).hexdigest(),
                 component_count=len(document['components']), model_variants=changed,
                 xml_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in target.glob('*.xml')},
                 hardware_qualified=False)
    marker.write_text(json.dumps(saved,indent=2)+'\n')
    return target, saved
