#!/usr/bin/env python3
"""Restore exact upstream triangles at both tunnels and their adjoining roads, without touching navigation maps.

Clips both old and upstream meshes at a shared boundary; preserves material colours.
Run with --source-ply /path/to/field_geometry_m.ply. Original files are backed up once.
"""
import argparse
from pathlib import Path
import shutil
import numpy as np
from import_rmuc2027 import read_ply

# A full approach/ramp/platform strip on each half, beyond the old narrow patch.
REGIONS = {
    'north': (9.0, 19.0, 11.7, 14.8),
    'south': (9.0, 19.0, 0.2, 3.3),
}
DTYPE = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])


def read_stl(path):
    with path.open('rb') as stream:
        stream.read(80)
        return np.fromfile(stream, DTYPE, int(np.fromfile(stream, '<u4', 1)[0]))['vertices'].astype(float)


def write_stl(path, triangles):
    triangles = np.asarray(triangles).reshape(-1, 3, 3)
    normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-12
    data = np.zeros(np.count_nonzero(valid), DTYPE)
    data['normal'] = normals[valid]/lengths[valid, None]
    data['vertices'] = triangles[valid]
    with path.open('wb') as stream:
        stream.write(b'Exact upstream tunnel restoration'.ljust(80, b'\0'))
        stream.write(np.uint32(len(data)).tobytes())
        stream.write(data.tobytes())


def split(poly, axis, boundary, sign):
    inside, outside = [], []
    for a, b in zip(poly, poly[1:]+poly[:1]):
        da, db = sign*(a[axis]-boundary), sign*(b[axis]-boundary)
        (inside if da >= 0 else outside).append(a)
        if (da >= 0) != (db >= 0):
            p = a + da/(da-db)*(b-a)
            inside.append(p); outside.append(p)
    return inside, outside


def triangles(poly):
    return [[poly[0], poly[i], poly[i+1]] for i in range(1, len(poly)-1)]


def clip(mesh, keep_inside, bounds):
    """Split a triangle soup exactly, with fast paths for uncut triangles."""
    mesh = np.asarray(mesh).reshape(-1,3,3)
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    contained = (lo[:,0]>=bounds[0]) & (hi[:,0]<=bounds[1]) & (lo[:,1]>=bounds[2]) & (hi[:,1]<=bounds[3])
    disjoint = (hi[:,0]<bounds[0]) | (lo[:,0]>bounds[1]) | (hi[:,1]<bounds[2]) | (lo[:,1]>bounds[3])
    uncut = mesh[contained if keep_inside else disjoint]
    output = []
    for tri in mesh[~(contained | disjoint)]:
        poly = list(tri)
        for axis, boundary, sign in [(0,bounds[0],1),(0,bounds[1],-1),(1,bounds[2],1),(1,bounds[3],-1)]:
            if not poly: break
            poly, outside = split(poly, axis, boundary, sign)
            if not keep_inside: output.extend(triangles(outside))
        if keep_inside: output.extend(triangles(poly))
    return np.concatenate([uncut,np.asarray(output).reshape(-1,3,3)])


def replace_regions(old, raw):
    patches=[]
    for bounds in REGIONS.values():
        old=clip(old,False,bounds)
        patches.append(clip(raw,True,bounds))
    return old,np.concatenate(patches)


def restore(model, vertices, faces, rgb, backup):
    folder = model/'meshes'
    paths = list(folder.glob('cad_*.stl')) + [folder/'rmuc_2027_collision.stl']
    backup.mkdir(parents=True, exist_ok=True)
    for path in paths:
        if not (backup/path.name).exists(): shutil.copy2(path,backup/path.name)
    # Match importer material numbering exactly.
    colors = np.unique(rgb, axis=0)
    exact_collision = []
    for index,color in enumerate(colors):
        raw = vertices[faces[np.all(rgb == color, axis=1)]].astype(float)
        path = folder/f'cad_{index}.stl'
        outside,patch = replace_regions(read_stl(path),raw)
        write_stl(path, np.concatenate([outside, patch]))
        exact_collision.append(patch)
    patch = np.concatenate(exact_collision)
    # Ground is already represented by the simulator's analytic solid slabs.
    ground_z = -np.abs(patch[:,:,1]-7.5)*np.tan(np.deg2rad(1.5))
    patch = patch[~np.all(np.abs(patch[:,:,2]-ground_z)<.001,axis=1)]
    path = folder/'rmuc_2027_collision.stl'
    outside=read_stl(path)
    for bounds in REGIONS.values(): outside=clip(outside,False,bounds)
    write_stl(path,np.concatenate([outside,patch]))
    print(f'Restored both tunnel/road strips: {len(patch)} exact collision triangles; map unchanged')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-ply',type=Path,required=True)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[3]
    model=root/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027'
    restore(model,*read_ply(args.source_ply),root/'log/tunnel_mesh_before_bilateral_restoration')


if __name__ == '__main__': main()
