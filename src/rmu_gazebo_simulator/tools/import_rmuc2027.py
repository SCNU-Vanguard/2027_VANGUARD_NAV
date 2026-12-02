#!/usr/bin/env python3
"""Convert upstream CAD PLY (field coordinates, metres) to Gazebo assets.

Dependencies: numpy; optional navigation regeneration also needs scipy and Pillow.
Run with --source <RMUC_2027map_unity checkout>; generated files stay in this workspace.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np

SHA256 = '794d1736e76f3092f08aa268097fc1cfa3e39cd4d6a034b86b19f72229681076'


def read_ply(path):
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA256:
        raise ValueError('Unexpected upstream PLY checksum')
    with path.open('rb') as f:
        header = []
        while True:
            line = f.readline().decode('ascii').strip()
            header.append(line)
            if line == 'end_header':
                break
        nv = int(next(x for x in header if x.startswith('element vertex')).split()[-1])
        nf = int(next(x for x in header if x.startswith('element face')).split()[-1])
        v = np.fromfile(f, '<f4', nv * 3).reshape(-1, 3)
        data = np.fromfile(f, dtype=[('n', 'u1'), ('indices', '<i4', (3,)), ('rgb', 'u1', (3,))], count=nf)
    if len(data) != nf or np.any(data['n'] != 3):
        raise ValueError('Expected triangular binary PLY')
    return v, data['indices'], data['rgb']


def generate_navigation(root, vertices, faces):
    """Sample CAD surfaces and derive 5 cm traversability in the same map frame."""
    from scipy import ndimage
    from PIL import Image
    nav = root / 'src/pb2025_sentry_nav/pb2025_nav_bringup'
    triangles = vertices[faces]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    area = np.linalg.norm(normals, axis=1) / 2
    rng = np.random.default_rng(2027)
    selected = rng.choice(len(faces), size=3500000, p=area.astype(float) / area.sum(dtype=float))
    a, b = rng.random((len(selected), 1)), rng.random((len(selected), 1))
    flip = a + b > 1
    a[flip], b[flip] = 1 - a[flip], 1 - b[flip]
    points = triangles[selected, 0] + a * (triangles[selected, 1] - triangles[selected, 0]) + b * (triangles[selected, 2] - triangles[selected, 0])
    normal = normals[selected]
    normal /= np.maximum(np.linalg.norm(normal, axis=1)[:, None], 1e-15)
    resolution, nx, ny = .05, 560, 300
    ground = lambda y: -np.abs(y - 7.5) * np.tan(np.deg2rad(1.5))
    ix, iy = np.floor(points[:, 0] / resolution).astype(int), np.floor(points[:, 1] / resolution).astype(int)
    valid = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    points, normal, ix, iy = points[valid], normal[valid], ix[valid], iy[valid]
    height = np.broadcast_to(ground((np.arange(ny) + .5) * resolution)[:, None], (ny, nx)).copy()
    up = (np.abs(normal[:, 2]) > .90) & (points[:, 2] < ground(points[:, 1]) + .55) & (points[:, 2] > ground(points[:, 1]) - .03)
    np.maximum.at(height, (iy[up], ix[up]), points[up, 2])
    height = ndimage.median_filter(height, size=3)
    obstacle = (points[:, 2] > height[iy, ix] + .12) & (points[:, 2] < height[iy, ix] + .65)
    occupied = np.zeros((ny, nx), bool)
    occupied[iy[obstacle], ix[obstacle]] = True
    for axis in (0, 1):
        step = np.abs(np.diff(height, axis=axis)) > .075
        if axis == 0:
            occupied[:-1] |= step
            occupied[1:] |= step
        else:
            occupied[:, :-1] |= step
            occupied[:, 1:] |= step
    occupied = ndimage.binary_closing(occupied, structure=np.ones((3, 3)))
    occupied[[0, -1], :], occupied[:, [0, -1]] = True, True
    Image.fromarray(np.flipud(np.where(occupied, 0, 254).astype('uint8'))).save(nav / 'map/simulation/rmuc_2027.pgm')
    _, keep = np.unique(np.floor(points / .05).astype('int32'), axis=0, return_index=True)
    points = points[keep].astype('<f4')
    with (nav / 'pcd/simulation/rmuc_2027.pcd').open('wb') as output:
        output.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n' % (len(points), len(points))).encode())
        output.write(points.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--regenerate-navigation', action='store_true',
                        help='Explicitly replace PGM/PCD; default preserves existing navigation resources')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    model = root / 'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027'
    v, f, rgb = read_ply(args.source / 'Project/Assets/Field/field_geometry_m.ply')
    from restore_field_geometry import export
    manifest = export(model, v, f, rgb, root / 'log/field_mesh_before_full_restoration')
    (model / 'field_geometry.json').write_bytes((args.source / 'Project/Assets/Field/field_geometry.json').read_bytes())
    (model / 'field_reference.json').write_bytes((args.source / 'reference/field.json').read_bytes())
    (model / 'UPSTREAM_README.md').write_bytes((args.source / 'README.md').read_bytes())
    if args.regenerate_navigation:
        generate_navigation(root, v, f)
    print(json.dumps({key:manifest[key] for key in ['simulation_triangles','collision_triangles']}))


if __name__ == '__main__':
    main()
