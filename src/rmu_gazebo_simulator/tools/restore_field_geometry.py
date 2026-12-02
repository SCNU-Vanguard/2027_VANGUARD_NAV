#!/usr/bin/env python3
"""Export original CAD triangles for the whole field; preserve the navigation map.

No vertex welding, rounding or decimation. Every nondegenerate source triangle is
kept in its original material, on both halves of the field. Only collision triangles
coincident with the analytic floor within 1 mm are omitted.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import numpy as np
from import_rmuc2027 import read_ply, SHA256
from restore_tunnel_geometry import DTYPE


def collision_keys(data):
    center = data['vertices'].mean(axis=1)
    ix = np.clip(np.floor(center[:, 0] / 2).astype(int), 0, 13)
    iy = np.clip(np.floor(center[:, 1] / 2).astype(int), 0, 7)
    return ix * 8 + iy


def write_collision_tiles(folder, collision_path):
    """Partition faces without changing a vertex or splitting any triangle."""
    with collision_path.open('rb') as stream:
        stream.read(80)
        data = np.fromfile(stream, DTYPE, int(np.fromfile(stream, '<u4', 1)[0]))
    keys = collision_keys(data)
    tiles = []
    for key in np.unique(keys):
        part = data[keys == key]
        name = f'collision_{key // 8}_{key % 8}'
        with (folder / (name + '.stl')).open('wb') as stream:
            stream.write(b'Original CAD spatial collision'.ljust(80, b'\0'))
            stream.write(np.uint32(len(part)).tobytes())
            stream.write(part.tobytes())
        tiles.append(dict(name=name, triangles=len(part)))
    return tiles


def records(triangles):
    triangles=triangles.astype(float)
    normal=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    length=np.linalg.norm(normal,axis=1)
    keep=length>1e-12
    data=np.zeros(np.count_nonzero(keep),DTYPE)
    data['normal']=normal[keep]/length[keep,None]
    data['vertices']=triangles[keep]
    return data


def export(model, vertices, faces, rgb, backup):
    folder=model/'meshes'
    backup.mkdir(parents=True,exist_ok=True)
    for path in [*folder.glob('cad_*.stl'),folder/'rmuc_2027_collision.stl',model/'model.sdf',model/'source.json']:
        if not (backup/path.name).exists():shutil.copy2(path,backup/path.name)
    tree=ET.parse(model/'model.sdf');link=tree.find('.//link')
    # Keep analytic ground slabs; replace the field mesh collisions on each import.
    field_collision = None
    for collision in link.findall('collision'):
        name = collision.get('name', '')
        if name == 'field_collision' or name.startswith('collision_'):
            field_collision = copy.deepcopy(collision)
            link.remove(collision)
    if field_collision is None:
        raise ValueError('Missing field collision template')
    for visual in link.findall('visual'):link.remove(visual)
    colors=np.unique(rgb,axis=0);counts=[]
    collision_path=folder/'rmuc_2027_collision.stl'
    total_collision=0
    with collision_path.open('wb') as collision:
        collision.write(b'Original full-field CAD collision'.ljust(80,b'\0'))
        collision.write(np.uint32(0).tobytes())
        for index,color in enumerate(colors):
            data=records(vertices[faces[np.all(rgb==color,axis=1)]])
            name=f'cad_{index}'
            with (folder/(name+'.stl')).open('wb') as stream:
                stream.write(b'Original full-field CAD visual'.ljust(80,b'\0'))
                stream.write(np.uint32(len(data)).tobytes());stream.write(data.tobytes())
            tri=data['vertices'].astype(float)
            ground=-np.abs(tri[:,:,1]-7.5)*np.tan(np.deg2rad(1.5))
            keep=~np.all(np.abs(tri[:,:,2]-ground)<.001,axis=1)
            collision.write(data[keep].tobytes());total_collision+=np.count_nonzero(keep)
            visual=ET.SubElement(link,'visual',name=name)
            mesh=ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
            ET.SubElement(mesh,'uri').text=f'model://rmuc_2027/meshes/{name}.stl'
            material=ET.SubElement(visual,'material');value=' '.join(f'{v/255:.8f}' for v in color)+' 1'
            ET.SubElement(material,'ambient').text=value;ET.SubElement(material,'diffuse').text=value
            ET.SubElement(material,'specular').text='.03 .03 .03 1'
            counts.append(dict(material=name,rgb=color.tolist(),visual_triangles=len(data),collision_triangles=int(np.count_nonzero(keep))))
            print(name,len(data),int(np.count_nonzero(keep)),flush=True)
        collision.seek(80);collision.write(np.uint32(total_collision).tobytes())
    tiles = write_collision_tiles(folder, collision_path)
    for tile in tiles:
        collision = copy.deepcopy(field_collision)
        collision.set('name', tile['name'])
        collision.find('.//uri').text = f"model://rmuc_2027/meshes/{tile['name']}.stl"
        link.append(collision)
    ET.indent(tree,space='  ');tree.write(model/'model.sdf',encoding='utf-8',xml_declaration=True)
    manifest=json.loads((backup/'source.json').read_text())
    for key in ['north_tunnel_restoration','tunnel_road_restoration']:manifest.pop(key,None)
    manifest.update(source_triangles=len(faces),simulation_triangles=sum(c['visual_triangles'] for c in counts),collision_triangles=int(total_collision),bounds_m=[vertices.min(0).tolist(),vertices.max(0).tolist()],source_ply_sha256=SHA256,
                    collision_ground='Analytic floor slabs replace only original triangles within 1 mm of floor',
                    full_field_restoration=dict(method='Original triangles without welding, rounding or decimation',materials=counts,navigation_map_modified=False),
                    collision_tiles=tiles)
    (model/'source.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-ply',type=Path,required=True)
    args=parser.parse_args();root=Path(__file__).resolve().parents[3]
    model=root/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027'
    image=root/'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.pgm'
    before=hashlib.sha256(image.read_bytes()).hexdigest()
    manifest=export(model,*read_ply(args.source_ply),root/'log/field_mesh_before_full_restoration')
    assert hashlib.sha256(image.read_bytes()).hexdigest()==before
    print(json.dumps({key:manifest[key] for key in ['simulation_triangles','collision_triangles','bounds_m']}))


if __name__=='__main__':main()
