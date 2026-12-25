"""Offline URDF checks and optional comparison with RC+ Tool 0 samples."""
import argparse
import csv
import math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from yourdfpy import URDF

ROOT = Path(__file__).resolve().parents[1]
NAMES = [f'joint_{i}' for i in range(1,7)]
LIMITS = np.array([[-170,170,450],[-160,65,450],[-51,225,514],
                   [-200,200,555],[-135,135,555],[-360,360,720]])
FIELDS = 'J1 J2 J3 J4 J5 J6 X Y Z U V W'.split()


def fk(robot, q):
    if len(q)!=6 or not np.isfinite(q).all() or np.any(q<LIMITS[:,0]) or np.any(q>LIMITS[:,1]):
        raise ValueError(f'Invalid joint angles in deg: {q}')
    robot.update_cfg(dict(zip(NAMES,np.radians(q))))
    t = robot.get_transform('tool0','base_link')
    return t[:3,3]*1000, t[:3,:3], robot.get_transform('wrist_center','base_link')[:3,3]*1000


def check(robot, cad):
    if not robot.validate() or robot.base_link!='base_link' or robot.actuated_joint_names!=NAMES:
        raise ValueError('Invalid URDF or unexpected joint tree')
    for name,limit in zip(NAMES,LIMITS):
        j = robot.joint_map[name]
        np.testing.assert_allclose(np.degrees([j.limit.lower,j.limit.upper,j.limit.velocity]),limit)
    if cad:
        if len(robot.scene.geometry)!=7 or len(robot.collision_scene.geometry)!=7:
            raise ValueError('Incomplete mesh loading')
        # Independent bounds of the old station model in millimetres, reordered by joint.
        bounds = [
            [[-90,-199.5,0],[90,90,196.5]], [[-99,-80,197.58],[99,158.36,378.37]],
            [[-99,41,261],[99,159,619]], [[-69,14,492.1],[65,162,640.5]],
            [[-55.5,163,523],[55.5,381.45,633.5]], [[-30,318.5,538.5],[30,410,601.5]],
            [[-30,405.8,540],[30,415,600]]]
        for scene in [robot.scene,robot.collision_scene]:
            for i,expected in enumerate(bounds):
                link = 'base_link' if not i else f'link_{i}'
                geometry = [n for n in scene.graph.nodes_geometry if scene.graph.transforms.parents[n]==link]
                if len(geometry)!=1:
                    raise ValueError(f'Missing mesh on {link}')
                t,g = scene.graph[geometry[0]]
                world = scene.geometry[g].copy().apply_transform(t)
                np.testing.assert_allclose(world.bounds*1000,expected,atol=0.4)
    zero = np.zeros(6)
    tcp,orient,p = fk(robot,zero)
    np.testing.assert_allclose(tcp,[0,415,570],atol=1e-8)
    np.testing.assert_allclose(p,[0,350,570],atol=1e-8)
    np.testing.assert_allclose(orient,[[0,1,0],[0,0,1],[1,0,0]],atol=1e-10)
    tcp,_,p = fk(robot,[0,-90,90,0,0,0])
    np.testing.assert_allclose([tcp,p],[[0,665,320],[0,600,320]],atol=1e-8)
    # Two radii from the official DXF (P relative to J2 at J3 limits).
    for q3, radius in [(-51,166.9034296169),(225,191.3417161825)]:
        _,_,p = fk(robot,[0,0,q3,0,0,0])
        np.testing.assert_allclose(np.linalg.norm(p-[0,100,320]),radius,atol=1e-7)
    # Analytic planar arm + spherical wrist, independent of XML origins and link frames.
    rng = np.random.default_rng(601)
    for q in rng.uniform(LIMITS[:,0],LIMITS[:,1],(256,6)):
        a,b,c,d,e,f = np.radians(q)
        reach = 100-250*math.sin(b)+250*math.cos(b+c)
        h = 320+250*math.cos(b)+250*math.sin(b+c)
        ref_p = np.array([-reach*math.sin(a), reach*math.cos(a), h])
        ref_R = Rotation.from_euler('ZX', [a,b+c]).as_matrix() @ (
            Rotation.from_euler('YXY',[-d,e,-f]).as_matrix() @ orient)
        tcp,actual,p = fk(robot,q)
        np.testing.assert_allclose(p,ref_p,atol=1e-7)
        np.testing.assert_allclose(actual,ref_R,atol=1e-10)
        np.testing.assert_allclose(tcp,ref_p+65*ref_R[:,2],atol=1e-7)
    print('PASS limits, zero, extension, DXF radii, 256 analytical FK comparisons (internal only)')


def compare(robot, path, mm, deg):
    errors = []
    with path.open(encoding='utf-8-sig',newline='') as src:
        reader = csv.DictReader(src,skipinitialspace=True)
        if reader.fieldnames:
            reader.fieldnames = [key.strip().upper() for key in reader.fieldnames]
        if not reader.fieldnames or not set(FIELDS).issubset(reader.fieldnames):
            raise ValueError('Required columns: '+','.join(FIELDS))
        for row in reader:
            n = reader.line_num
            try:
                data = np.array([float(row[key]) for key in FIELDS])
            except (TypeError,ValueError) as exc:
                raise ValueError(f'Incomplete sample on line {n}') from exc
            if not np.isfinite(data).all():
                raise ValueError(f'Non-finite sample on line {n}')
            xyz,rot,_ = fk(robot,data[:6])
            expected = Rotation.from_euler('ZYX',data[9:],degrees=True).as_matrix()
            pos = np.linalg.norm(xyz-data[6:9])
            angle = np.degrees(Rotation.from_matrix(expected.T @ rot).magnitude())
            print(f'line {n}: {pos:.5f} mm, {angle:.5f} deg')
            errors.append((pos,angle))
    if not errors:
        raise ValueError('No RC+ samples found')
    peak = np.max(errors,axis=0)
    print(f'{len(errors)} samples, max {peak[0]:.5f} mm / {peak[1]:.5f} deg')
    if not np.all(peak<=[mm,deg]):
        raise SystemExit('FAIL: mismatch with RC+ samples')


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--lite',action='store_true',help='Check the primitive-only version')
    ap.add_argument('--rcplus',type=Path,help='CSV with synchronized joint and Tool 0 poses')
    ap.add_argument('--mm',type=float,default=0.1)
    ap.add_argument('--deg',type=float,default=0.05)
    args = ap.parse_args()
    file = ROOT/('epson_c4_a601s_lite.urdf' if args.lite else 'epson_c4_a601s.urdf')
    robot = URDF.load(str(file),build_collision_scene_graph=True,load_collision_meshes=True)
    print(file.name,len(robot.scene.geometry),'visuals,',len(robot.collision_scene.geometry),'collisions')
    check(robot,not args.lite)
    if args.rcplus:
        compare(robot,args.rcplus,args.mm,args.deg)
    else:
        print('RC+ data not supplied, external pose validation skipped')
