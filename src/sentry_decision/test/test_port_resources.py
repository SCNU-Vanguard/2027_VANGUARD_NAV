from pathlib import Path
import hashlib
import xml.etree.ElementTree as ET
import yaml

ROOT=Path(__file__).resolve().parents[3]


def test_runtime_model_resources_are_local_and_have_roof_collision():
    resources=ROOT/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource'
    model=ET.parse(resources/'models/rmuc_2027/model.sdf')
    meshes=model.findall('.//collision/geometry/mesh/uri')
    assert len(meshes)>100
    for uri in model.iter('uri'):
        if uri.text.startswith('model://'):
            path=resources/'models'/uri.text.removeprefix('model://')
            assert path.is_file() and not path.is_symlink()
    # Exact collision tile containing the north roof is shipped as a real STL.
    assert (resources/'models/rmuc_2027/meshes/performance/collision_6_6.stl').is_file()


def test_new_launch_chain_preserves_existing_zloc_interface():
    launch=ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/launch'
    assert 'use_zloc' in (launch/'localization_launch.py').read_text()
    assert 'localization_rmuc_2027.launch.py' in (launch/'bringup_rmuc_2027.launch.py').read_text()
    assert '<traversability_annotation>' in (launch/'bringup_rmuc_2027.launch.py').read_text()
    assert 'rmuc_2027_navigation.launch.py' in (ROOT/'src/sentry_decision/launch/mpc_simulation.launch.py').read_text()


def test_both_corrugated_regions_remain_lethal():
    path=ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/rmuc_2027_traversability.grid'
    cells={tuple(map(int,a[:2])):int(a[2]) for line in path.read_text().splitlines()[1:] if (a:=line.split())}
    for x0,x1,y0,y1 in [(5.15,7.55,.05,2.12),(20.45,22.85,12.88,14.95)]:
        costs=[cells[(x,y)] for x in range(560) for y in range(300) if x0<(x+.5)*.05<x1 and y0<(y+.5)*.05<y1]
        assert len(costs)==1968 and set(costs)=={254}
