"""Make a standalone browser preview from the actual URDF and binary STLs."""
import argparse
import base64
import json
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]


def array(v):
    return [float(x) for x in v.split()]


def build(three):
    root = ET.parse(HERE/'epson_c4_a601s.urdf')
    data = {'links':{},'joints':[]}
    for link in root.findall('link'):
        if link.find('visual') is None:
            continue
        obj = {'color':array(link.find('visual/material/color').get('rgba'))[:3]}
        for kind in ['visual','collision']:
            file = HERE/link.find(kind+'/geometry/mesh').get('filename')
            obj[kind] = base64.b64encode(file.read_bytes()).decode('ascii')
        data['links'][link.get('name')] = obj
    for j in root.findall('joint'):
        item = {'name':j.get('name'),'from':j.find('parent').get('link'),
                'to':j.find('child').get('link'),'offset':array(j.find('origin').get('xyz')),
                'rpy':array(j.find('origin').get('rpy'))}
        if j.get('type')=='revolute':
            item.update(axis=array(j.find('axis').get('xyz')),
                        limits=[float(j.find('limit').get(x)) for x in ['lower','upper']])
        data['joints'].append(item)
    html = (Path(__file__).with_name('preview.html.in')).read_text('utf-8')
    html = html.replace('/*LIBRARY*/',three.read_text('utf-8'))
    html = html.replace('/*NOTICE*/',(three.parent/'LICENSE-three.txt').read_text('utf-8'))
    html = html.replace('/*MODEL*/',json.dumps(data,separators=(',',':')))
    (HERE/'C4-preview.html').write_text(html,encoding='utf-8')


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('three',type=Path,help='Three.js classic global build with LICENSE-three.txt beside it')
    build(ap.parse_args().three)
