"""Load C4 URDF and mesh assets for simulation and verification."""
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent


def description(path):
    root = ET.parse(path).getroot()
    # Keep the fixed Tool 0 frame. Import the collision shapes for inertia
    # placeholders only.
    ET.SubElement(ET.SubElement(root, 'mujoco'), 'compiler',
                  fusestatic='false', discardvisual='false',
                  inertiafromgeom='true', inertiagrouprange='0 0')
    assets = {}
    for i, node in enumerate(root.iter('mesh')):
        key = f'part{i}.stl'
        assets[key] = (path.parent / node.get('filename')).read_bytes()
        node.set('filename', key)
    return ET.tostring(root, encoding='unicode'), assets
