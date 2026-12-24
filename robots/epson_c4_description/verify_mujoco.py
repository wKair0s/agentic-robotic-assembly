"""Offline RC+ Tool 0 cross-check using MuJoCo forward kinematics only."""
import argparse
import csv
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent


def description(path):
    root = ET.parse(path).getroot()
    # Keep the fixed Tool 0 frame. Import the collision shapes for inertia
    # placeholders only. This test never steps the dynamics.
    ET.SubElement(ET.SubElement(root, 'mujoco'), 'compiler',
                  fusestatic='false', discardvisual='false',
                  inertiafromgeom='true', inertiagrouprange='0 0')
    assets = {}
    for i, node in enumerate(root.iter('mesh')):
        key = f'part{i}.stl'
        assets[key] = (path.parent / node.get('filename')).read_bytes()
        node.set('filename', key)
    return ET.tostring(root, encoding='unicode'), assets


def load_model(path):
    xml, assets = description(path)
    return mj.MjModel.from_xml_string(xml, assets=assets)


def verify(path, report, lite):
    name = 'epson_c4_a601s_lite.urdf' if lite else 'epson_c4_a601s.urdf'
    model = load_model(HERE / name)
    state = mj.MjData(model)
    if model.nq != 6 or any(model.joint(i).name != f'joint_{i+1}' for i in range(6)):
        raise ValueError('Unexpected joint order')
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as src:
        reader = csv.DictReader(src, skipinitialspace=True)
        for row in reader:
            q = np.array([float(row[f'J{i}']) for i in range(1, 7)])
            pose = np.array([float(row[k]) for k in 'XYZUVW'])
            angles = np.radians(q)
            if not np.isfinite(np.r_[q, pose]).all() or np.any(
                    (angles < model.jnt_range[:, 0]) | (angles > model.jnt_range[:, 1])):
                raise ValueError(f'Invalid row {reader.line_num}')
            state.qpos[:] = angles
            mj.mj_forward(model, state)
            tool = state.body('tool0')
            xyz = tool.xpos * 1000
            reference = Rotation.from_euler('ZYX', pose[3:], degrees=True)
            actual = Rotation.from_matrix(tool.xmat.reshape(3, 3))
            mm = np.linalg.norm(xyz - pose[:3])
            deg = np.degrees((reference.inv() * actual).magnitude())
            rows.append([*q, *pose, *xyz, mm, deg])
    if not rows:
        raise ValueError('No samples')
    if report:
        with report.open('x', encoding='utf-8', newline='') as dst:
            writer = csv.writer(dst)
            writer.writerow('J1 J2 J3 J4 J5 J6 X Y Z U V W mj_X mj_Y mj_Z error_mm error_deg'.split())
            writer.writerows(rows)
    errors = np.array(rows)[:, -2:]
    print(name, mj.__version__, 'samples', len(rows), 'max mm/deg', errors.max(axis=0))
    if not np.all(errors <= [0.1, 0.05]):
        raise SystemExit('FAIL: RC+ mismatch')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples', type=Path)
    parser.add_argument('--report', type=Path, help='New CSV file for individual results')
    parser.add_argument('--lite', action='store_true')
    args = parser.parse_args()
    verify(args.samples, args.report, args.lite)
