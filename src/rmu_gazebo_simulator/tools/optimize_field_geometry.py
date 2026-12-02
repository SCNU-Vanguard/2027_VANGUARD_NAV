#!/usr/bin/env python3
"""Build an error-limited runtime mesh, keeping the full CAD and navigation assets.

Requires numpy and meshoptimizer 0.2.30a0. Full-detail cad_*.stl files are inputs;
outputs have distinct names so optimization can be repeated or reverted.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from restore_tunnel_geometry import DTYPE, read_stl, write_stl, split, triangles as triangulate
from restore_field_geometry import write_collision_tiles

ROOT = Path(__file__).resolve().parents[3]
MODEL = ROOT / 'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027'


def clip_terrain(mesh, inside):
    """Clip at x=3/25 and z=0.8, with shared exact boundaries on both meshes."""
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    contained = (lo[:, 0] >= 3) & (hi[:, 0] <= 25) & (hi[:, 2] <= .8)
    disjoint = (hi[:, 0] < 3) | (lo[:, 0] > 25) | (lo[:, 2] > .8)
    output = [mesh[contained if inside else disjoint]]
    cut = []
    for triangle in mesh[~(contained | disjoint)]:
        polygon = list(triangle)
        for axis, boundary, sign in ((0, 3, 1), (0, 25, -1), (2, .8, -1)):
            if not polygon:
                break
            polygon, outside = split(polygon, axis, boundary, sign)
            if not inside:
                cut.extend(triangulate(outside))
        if inside:
            cut.extend(triangulate(polygon))
    output.append(np.asarray(cut).reshape(-1, 3, 3))
    return np.concatenate(output)


def preserve_terrain(original, candidate):
    return np.concatenate([clip_terrain(candidate, False), clip_terrain(original, True)])


def polydata(triangles):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    vertices, mapping = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(vertices.astype(float), deep=True))
    indices = np.column_stack([np.full(len(triangles), 3),
                               mapping.reshape(-1, 3)]).astype(np.int64)
    cells = vtk.vtkCellArray()
    cells.SetCells(len(triangles), numpy_to_vtkIdTypeArray(indices.ravel(), deep=True))
    mesh = vtk.vtkPolyData()
    mesh.SetPoints(points)
    mesh.SetPolys(cells)
    return mesh


def distances(source, target):
    """Measure every vertex and triangle centre against the other surface."""
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    distance = vtk.vtkDistancePolyDataFilter()
    distance.SetInputData(0, polydata(source))
    distance.SetInputData(1, polydata(target))
    distance.SignedDistanceOff()
    distance.ComputeSecondDistanceOff()
    distance.ComputeCellCenterDistanceOn()
    distance.Update()
    output = distance.GetOutput()
    cells = vtk_to_numpy(output.GetPolys().GetData()).reshape(-1, 4)[:, 1:]
    corners = vtk_to_numpy(output.GetPointData().GetArray('Distance'))[cells]
    centers = vtk_to_numpy(output.GetCellData().GetArray('Distance'))
    return np.maximum(corners.max(axis=1), centers)


def repair_surfaces(original, candidate, tolerance=.003):
    # The simplifier's quadratic metric alone can miss a thin structure. Reject
    # shortcut faces, then restore every source face whose corners/centre are
    # farther than tolerance. Original patches preserve thin walls and low steps.
    candidate_error = distances(candidate, original)
    candidate = candidate[candidate_error <= tolerance]
    if not len(candidate):
        return original, dict(restored_triangles=len(original), rejected_triangles=len(candidate_error),
                              candidate_sample_error_m=0, source_sample_error_m=0)
    source_error = distances(original, candidate)
    restore = source_error > tolerance
    result = np.concatenate([candidate, original[restore]])
    stats = dict(restored_triangles=int(np.count_nonzero(restore)),
                 rejected_triangles=int(np.count_nonzero(candidate_error > tolerance)),
                 candidate_sample_error_m=float(candidate_error[candidate_error <= tolerance].max()),
                 source_sample_error_m=float(source_error[~restore].max()) if np.any(~restore) else 0,
                 distance_limit_m=tolerance)
    return result, stats


def optimize(module_path, grid=.001, error=.002):
    if module_path:
        sys.path.insert(0, str(module_path))
    import meshoptimizer as mo

    folder = MODEL / 'meshes'
    nav = ROOT / 'src/pb2025_sentry_nav/pb2025_nav_bringup'
    resources = [nav/'map/simulation/rmuc_2027.pgm', nav/'pcd/simulation/rmuc_2027.pcd']
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in resources}
    tree = ET.parse(MODEL / 'model.sdf')
    link = tree.find('.//link')
    template = copy.deepcopy(next(c for c in link.findall('collision') if c.find('.//mesh') is not None))
    backup = ROOT / 'log/field_full_detail_runtime'
    backup.mkdir(exist_ok=True)
    for name in ('model.sdf', 'source.json'):
        if not (backup/name).exists():
            (backup/name).write_bytes((MODEL/name).read_bytes())
    for collision in link.findall('collision'):
        if collision.find('.//mesh') is not None:
            link.remove(collision)
    for visual in link.findall('visual'):
        link.remove(visual)
    manifest = json.loads((MODEL / 'source.json').read_text())
    materials = manifest['full_field_restoration']['materials']
    stats = []
    # Keep the reference collision file intact. Tiles get their own directory.
    runtime = folder / 'performance'
    runtime.mkdir(exist_ok=True)
    total = 0
    with (runtime/'rmuc_2027_collision.stl').open('wb') as collision:
        collision.write(b'Error-limited field collision'.ljust(80, b'\0'))
        collision.write(np.uint32(0).tobytes())
        for material in materials:
            name = material['material']
            original = read_stl(folder / (name+'.stl')).astype(np.float32)
            vertices, indices = np.unique(np.round(original.reshape(-1, 3)/grid)*grid,
                                         axis=0, return_inverse=True)
            faces = indices.reshape(-1, 3)
            faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) &
                          (faces[:, 0] != faces[:, 2])]
            indices = faces.astype(np.uint32).ravel()
            output = np.empty_like(indices)
            result_error = np.zeros(1, np.float32)
            count = mo.simplify(output, indices, vertices, target_index_count=0,
                                target_error=error,
                                options=mo.SIMPLIFY_ERROR_ABSOLUTE | mo.SIMPLIFY_LOCK_BORDER,
                                result_error=result_error)
            triangles = vertices[output[:count].reshape(-1, 3)]
            triangles, repair = repair_surfaces(original, triangles)
            triangles = preserve_terrain(original, triangles)
            write_stl(runtime/(name+'.stl'), triangles)
            # Use the actual exported records (degenerate triangles excluded).
            with (runtime/(name+'.stl')).open('rb') as stream:
                stream.read(80)
                data = np.fromfile(stream, DTYPE, int(np.fromfile(stream, '<u4', 1)[0]))
            t = data['vertices'].astype(float)
            floor = -np.abs(t[:, :, 1]-7.5)*np.tan(np.deg2rad(1.5))
            keep = ~np.all(np.abs(t[:, :, 2]-floor) < .001, axis=1)
            collision.write(data[keep].tobytes())
            total += int(np.count_nonzero(keep))
            visual = ET.SubElement(link, 'visual', name=name)
            mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
            ET.SubElement(mesh, 'uri').text = f'model://rmuc_2027/meshes/performance/{name}.stl'
            ET.SubElement(visual, 'cast_shadows').text = 'false'
            mat = ET.SubElement(visual, 'material')
            color = ' '.join(f'{v/255:.8f}' for v in material['rgb'])+' 1'
            ET.SubElement(mat, 'ambient').text = color
            ET.SubElement(mat, 'diffuse').text = color
            ET.SubElement(mat, 'specular').text = '.03 .03 .03 1'
            record = dict(material=name, original_triangles=len(original),
                          triangles=len(data), collision_triangles=int(np.count_nonzero(keep)),
                          simplifier_error_m=float(result_error[0]), surface_check=repair)
            stats.append(record)
            print(json.dumps(record), flush=True)
        collision.seek(80)
        collision.write(np.uint32(total).tobytes())
    tiles = write_collision_tiles(runtime, runtime/'rmuc_2027_collision.stl')
    for tile in tiles:
        collision = copy.deepcopy(template)
        collision.set('name', tile['name'])
        collision.find('.//uri').text = f"model://rmuc_2027/meshes/performance/{tile['name']}.stl"
        link.append(collision)
    result = dict(method='meshoptimizer 0.2.30a0 with locked borders and absolute error metric',
                  vertex_grid_m=grid, simplifier_limit_m=error,
                  visual_triangles=sum(s['triangles'] for s in stats),
                  collision_triangles=total, collision_tiles=tiles, materials=stats,
                  navigation_sha256=hashes, reference_meshes_preserved=True,
                  field_shadows=False)
    result['exact_terrain'] = dict(x_min=3, x_max=25, z_max=.8,
                                   method='Source triangles clipped at shared planes; no simplification')
    manifest['runtime_optimization'] = result
    for p in resources:
        assert hashlib.sha256(p.read_bytes()).hexdigest() == hashes[str(p)]
    ET.indent(tree, space='  ')
    tree.write(MODEL/'model.sdf', encoding='utf-8', xml_declaration=True)
    (MODEL/'source.json').write_text(json.dumps(manifest, indent=2)+'\n')
    (ROOT/'log/field_optimization.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--module-path', type=Path, default=ROOT/'log/meshoptimizer_src')
    args = p.parse_args()
    result = optimize(args.module_path)
    print(json.dumps({k: result[k] for k in ('visual_triangles', 'collision_triangles')}))


if __name__ == '__main__':
    main()
