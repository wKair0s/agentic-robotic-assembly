"""Build the offline model. No controller or camera access. Lengths here in mm."""
import argparse
import hashlib
import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAME = 'epson_c4_a601s'
SHA256 = 'e21c7659bc7cf3664ebf991bb8fceb55cf9a35c31e1878a09f44fc95ff92cca0'
LINKS = ['base_link'] + [f'link_{i}' for i in range(1, 7)]
# All link axes align with the base at zero. Points along a revolute axis are equivalent.
CENTERS = [(0,0,0), (0,0,197), (0,100,320), (0,100,570),
           (0,162.5,570), (0,350,570), (0,415,570)]
AXES = [(0,0,1), (1,0,0), (1,0,0), (0,-1,0), (1,0,0), (0,-1,0)]
LIMITS = [(-170,170,450), (-160,65,450), (-51,225,514),
          (-200,200,555), (-135,135,555), (-360,360,720)]
# Primitive fallback, independent of the vendor STEP. Centers in the zero-pose base frame.
SHAPES = [
    [('z',(0,0,98),(86,196)), ('box',(0,-141,94),(100,117,92))],
    [('z',(0,0,255),(78,114)), ('x',(0,100,320),(58,198)),
     ('box',(0,48,282),(115,125,94))],
    [('x',(0,100,320),(59,122)), ('box',(0,100,445),(106,106,250)),
     ('x',(0,100,570),(49,135))],
    [('x',(0,100,570),(62,130)), ('box',(0,56,570),(116,84,112))],
    [('y',(0,236,570),(48,146)), ('box',(0,330,570),(78,88,62))],
    [('x',(0,350,570),(31.5,60)), ('y',(0,383,570),(27,50))],
    [('y',(0,410.5,570),(30,9))],
]
COLORS = ['344d63','c1d4e4','e3ebf1','cddce9','edf3f7','91acbf','304456']


def fmt(v):
    return ' '.join(f'{x:.15g}' for x in v)


def metres(v, origin=(0,0,0)):
    return fmt([(a-b)/1000 for a,b in zip(v, origin)])


def build_xml(cad):
    root = ET.Element('robot', name=NAME)
    root.append(ET.Comment(' Tabletop, SI. Kinematics only. effort=0 is unknown. No controller interface. '))
    element = ET.SubElement
    for i, link in enumerate(LINKS):
        node = element(root, 'link', name=link)
        for kind in ('visual','collision'):
            for n, (form,center,size) in enumerate([('mesh',None,None)] if cad else SHAPES[i]):
                part = element(node,kind,name=f'{link}_{kind}_{n}')
                if form != 'mesh':
                    rpy = {'x':(0,math.pi/2,0), 'y':(-math.pi/2,0,0)}.get(form,(0,0,0))
                    element(part,'origin',xyz=metres(center,CENTERS[i]),rpy=fmt(rpy))
                geom = element(part,'geometry')
                if form == 'mesh':
                    element(geom,'mesh',filename=f'meshes/{kind}/{link}.stl')
                elif form == 'box':
                    element(geom,'box',size=metres(size))
                else:
                    element(geom,'cylinder',radius=str(size[0]/1000),length=str(size[1]/1000))
                if kind == 'visual':
                    mat = element(part,'material',name=f'coat_{i}_{n}')
                    rgb = bytes.fromhex(COLORS[i])
                    element(mat,'color',rgba=fmt([v/255 for v in rgb]+[1]))
        if i:
            j = element(root,'joint',name=f'joint_{i}',type='revolute')
            element(j,'parent',link=LINKS[i-1])
            element(j,'child',link=link)
            element(j,'origin',xyz=metres(CENTERS[i],CENTERS[i-1]),rpy='0 0 0')
            element(j,'axis',xyz=fmt(AXES[i-1]))
            lo,hi,speed = map(math.radians,LIMITS[i-1])
            element(j,'limit',lower=str(lo),upper=str(hi),velocity=str(speed),effort='0')
    for name, parent, rpy in [('wrist_center','link_4',(0,0,0)),
                              ('flange','link_6',(-math.pi/2,-math.pi/2,0)),
                              ('tool0','flange',(0,0,0))]:
        element(root,'link',name=name)
        j = element(root,'joint',name=f'{name}_fixed',type='fixed')
        element(j,'parent',link=parent)
        element(j,'child',link=name)
        xyz = metres(CENTERS[5],CENTERS[4]) if name=='wrist_center' else '0 0 0'
        element(j,'origin',xyz=xyz,rpy=fmt(rpy))
    ET.indent(root,space='  ')
    output = ROOT / (NAME + ('.urdf' if cad else '_lite.urdf'))
    output.write_text('<?xml version="1.0"?>\n'+ET.tostring(root,encoding='unicode')+'\n', encoding='utf-8')


def read_step(path):
    """Exact file pin protects against applying an index map to a different STEP assembly."""
    from OCP.STEPControl import STEPControl_Reader
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.TopoDS import TopoDS_Iterator
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.StlAPI import StlAPI_Writer
    import numpy as np
    import trimesh

    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA256:
        raise ValueError('Expected the verified c4-a600s_asm.stp. Check revision and link order before changing SHA.')
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path.resolve())) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError('STEP read failed')
    it = TopoDS_Iterator(reader.OneShape())
    parts = []
    while it.More():
        parts.append(it.Value())
        it.Next()
    if len(parts) != 7:
        raise ValueError('Unexpected STEP part count')
    with tempfile.TemporaryDirectory() as td:
        stl = Path(td)/'part.stl'
        writer = StlAPI_Writer()
        writer.ASCIIMode = False
        # Station/src/build.py and C4_BASE, C4_J1, J2, J3, J5, J6, J4 STEP products
        for index in [0,1,2,3,6,4,5]:
            part = parts[index]
            mesh = BRepMesh_IncrementalMesh(part,0.24,False,0.14,True)
            if not mesh.IsDone() or not writer.Write(part,str(stl)):
                raise ValueError(f'STEP tessellation failed, part {index}')
            vertices = trimesh.load_mesh(stl,process=False).triangles
            yield vertices @ np.array([[1,0,0],[0,0,1],[0,-1,0]])


def generate_meshes(source):
    import numpy as np
    import trimesh
    from scipy.spatial import ConvexHull, HalfspaceIntersection
    for group in ['visual','collision']:
        (ROOT/'meshes'/group).mkdir(parents=True,exist_ok=True)
    # Each link's collision polytope surrounds its original sampled CAD vertices.
    # Fibonacci directions plus axis planes. The small padding absorbs STL rounding.
    k = np.arange(256)
    z = 1-(2*k+1)/len(k)
    a = k*math.pi*(3-math.sqrt(5))
    r = np.sqrt(1-z*z)
    directions = np.vstack([np.eye(3),-np.eye(3),np.column_stack((r*np.cos(a),r*np.sin(a),z))])
    for i,tri in enumerate(read_step(source)):
        name = LINKS[i]
        points,faces = np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
        points = points - CENTERS[i]
        hull = points[ConvexHull(points).vertices]
        planes = np.column_stack((directions,-(directions @ hull.T).max(axis=1)-0.05))
        outer = HalfspaceIntersection(planes,hull.mean(axis=0)).intersections
        # Form the hull on the actual float32 metre vertices that STL will store.
        collision = trimesh.convex.convex_hull((outer/1000).astype('f4').astype(float))
        collision.apply_scale(1000)
        full = trimesh.Trimesh(vertices=points,faces=faces.reshape(-1,3),process=False)
        visual = full.simplify_quadric_decimation(face_count=min(len(full.faces)//2,60000 if i==4 else 26000))
        # QEM can place replacement vertices above the original contact surfaces.
        # Snap only vertices outside the original bounding planes back to the CAD.
        outside = ((visual.vertices < full.bounds[0]) | (visual.vertices > full.bounds[1])).any(axis=1)
        if outside.any():
            visual.vertices[outside] = full.nearest.on_surface(visual.vertices[outside])[0]
        for group,shape in [('visual',visual),('collision',collision)]:
            shape.update_faces(shape.nondegenerate_faces())
            shape.remove_unreferenced_vertices()
            shape.apply_scale(0.001)
            out = ROOT/'meshes'/group/f'{name}.stl'
            shape.export(str(out))
            check = trimesh.load_mesh(out)
            if not np.allclose(check.bounds*1000,full.bounds,atol=0.35):
                raise ValueError(f'Inconsistent dimensions on {name} {group}: {check.bounds*1000} / {full.bounds}')
            if group=='collision':
                if not check.is_volume or abs(check.volume/check.convex_hull.volume-1)>1e-7:
                    raise ValueError(f'Invalid convex hull: {name}')
                eq = ConvexHull(check.vertices*1000).equations
                if (hull @ eq[:,:3].T + eq[:,3]).max()>1e-4:
                    raise ValueError(f'Collision hull does not enclose source vertices: {name}')
        print(name,len(full.faces),'->',len(visual.faces),'visual,',len(collision.faces),'collision',flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step',type=Path,help='Verified Epson c4-a600s_asm.stp for full CAD version')
    args = parser.parse_args()
    build_xml(False)
    if args.step:
        generate_meshes(args.step)
        build_xml(True)
