#!/usr/bin/env python3
"""Check roof and ramp against the original CAD after local mesh restoration."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from import_rmuc2027 import read_ply
from restore_tunnel_geometry import read_stl, REGIONS, clip


def heights(tri, x, y):
    a,b,c=tri[:,0],tri[:,1],tri[:,2]
    denominator=(b[:,1]-c[:,1])*(a[:,0]-c[:,0])+(c[:,0]-b[:,0])*(a[:,1]-c[:,1])
    valid=np.abs(denominator)>1e-10
    denominator=np.where(valid,denominator,1)
    u=((b[:,1]-c[:,1])*(x-c[:,0])+(c[:,0]-b[:,0])*(y-c[:,1]))/denominator
    v=((c[:,1]-a[:,1])*(x-c[:,0])+(a[:,0]-c[:,0])*(y-c[:,1]))/denominator
    hit=valid & (u>=-1e-6) & (v>=-1e-6) & (u+v<=1+1e-6)
    return np.unique(np.round((u*a[:,2]+v*b[:,2]+(1-u-v)*c[:,2])[hit],4))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-ply',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[3]
    folder=root/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027/meshes'
    vertices,faces,_=read_ply(args.source_ply)
    raw=vertices[faces].astype(float)
    collision=read_stl(folder/'rmuc_2027_collision.stl')
    visual=np.concatenate([read_stl(path) for path in folder.glob('cad_*.stl')])
    samples=[]
    # Dense checks cover each opening and the road all the way beyond the ramp.
    for side,bounds in REGIONS.items():
        def select(tri):
            return tri[(tri[:,:,0].max(1)>=bounds[0]) & (tri[:,:,0].min(1)<=bounds[1]) &
                       (tri[:,:,1].max(1)>=bounds[2]) & (tri[:,:,1].min(1)<=bounds[3])]
        expected_mesh, visual_mesh, collision_mesh=map(select,[raw,visual,collision])
        expected_mesh=clip(expected_mesh,True,bounds)
        areas=np.linalg.norm(np.cross(expected_mesh[:,1]-expected_mesh[:,0],expected_mesh[:,2]-expected_mesh[:,0]),axis=1)
        expected_mesh=expected_mesh[areas>1e-12]
        ground_z=-np.abs(expected_mesh[:,:,1]-7.5)*np.tan(np.deg2rad(1.5))
        collision_expected_mesh=expected_mesh[~np.all(np.abs(expected_mesh[:,:,2]-ground_z)<.001,axis=1)]
        for north_x in np.arange(9.125,18.876,.25):
            for north_y in np.arange(11.825,14.701,.25):
                x,y=(north_x,north_y) if side=='north' else (28-north_x,15-north_y)
                expected=heights(expected_mesh,x,y)
                actual_visual=heights(visual_mesh,x,y)
                actual_collision=heights(collision_mesh,x,y)
                expected_collision=heights(collision_expected_mesh,x,y)
                assert len(expected)==len(actual_visual) and np.allclose(expected,actual_visual,atol=.0005), (side,x,y,'visual',expected,actual_visual)
                for z in expected_collision:
                    assert np.any(np.abs(actual_collision-z)<.0005),(side,x,y,'collision',z,actual_collision)
                for z in actual_collision:
                    assert np.any(np.abs(expected-z)<.0005),(side,x,y,'extra_collision',z,expected)
                samples.append(dict(side=side,x=float(x),y=float(y),cad_z=expected.tolist(),visual_z=actual_visual.tolist(),collision_z=actual_collision.tolist()))
    image=root/'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.pgm'
    checksum=hashlib.sha256(image.read_bytes()).hexdigest()
    assert checksum=='48da965625b840853e319e16c7a373b8676c8816512697d24932ce704c5fcb2c'
    result=dict(passed=True,regions=REGIONS,sample_count=len(samples),original_map_sha256=checksum,samples=samples)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({key:value for key,value in result.items() if key != 'samples'}))


if __name__=='__main__':main()
