#!/usr/bin/env python3
"""Add non-climbable step edges from the actual Gazebo collision mesh to the 2027 map.

Rasterizes triangles deterministically; random surface sampling misses thin step
boundaries. Keeps existing walls and marks discontinuities above max_step metres.
"""
import argparse
from pathlib import Path
import struct
import numpy as np
from PIL import Image
from scipy.ndimage import binary_dilation


def raster_height(stl, resolution=.05, max_step=.045):
    width, height = 560, 300
    ground = -np.abs((np.arange(height)+.5)*resolution-7.5)*np.tan(np.deg2rad(1.5))
    surface = np.broadcast_to(ground[:, None], (height,width)).copy()
    with Path(stl).open('rb') as f:
        f.read(80)
        count=struct.unpack('<I',f.read(4))[0]
        data=np.fromfile(f,dtype=[('normal','<f4',3),('vertices','<f4',(3,3)),('attribute','<u2')],count=count)
    for tri in data['vertices']:
        a,b,c=tri.astype(float)
        normal=np.cross(b-a,c-a);norm=np.linalg.norm(normal)
        if norm<1e-10 or abs(normal[2])/norm<.9:
            continue
        lo=np.floor(tri[:,:2].min(0)/resolution).astype(int)
        hi=np.floor(tri[:,:2].max(0)/resolution).astype(int)
        x0,y0=max(0,lo[0]),max(0,lo[1]);x1,y1=min(width-1,hi[0]),min(height-1,hi[1])
        if x0>x1 or y0>y1:continue
        yy,xx=np.mgrid[y0:y1+1,x0:x1+1];x=(xx+.5)*resolution;y=(yy+.5)*resolution
        det=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
        if abs(det)<1e-10:continue
        u=((b[1]-c[1])*(x-c[0])+(c[0]-b[0])*(y-c[1]))/det
        v=((c[1]-a[1])*(x-c[0])+(a[0]-c[0])*(y-c[1]))/det
        z=u*a[2]+v*b[2]+(1-u-v)*c[2]
        valid=(u>=-1e-7)&(v>=-1e-7)&(u+v<=1.0000001)&(z>=ground[yy]-.03)&(z<ground[yy]+.55)
        view=surface[y0:y1+1,x0:x1+1]
        np.maximum(view,np.where(valid,z,view),out=view)
    steps=np.zeros_like(surface,dtype=bool)
    for axis in (0,1):
        delta=np.abs(np.diff(surface,axis=axis))>max_step
        if axis==0:
            steps[:-1]|=delta;steps[1:]|=delta
        else:
            steps[:,:-1]|=delta;steps[:,1:]|=delta
    return surface,binary_dilation(steps,iterations=1)


def main():
    root=Path(__file__).resolve().parents[3]
    p=argparse.ArgumentParser();p.add_argument('--map',type=Path,default=root/'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.pgm');p.add_argument('--max-step',type=float,default=.045)
    args=p.parse_args()
    surface,steps=raster_height(root/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027/meshes/rmuc_2027_collision.stl',max_step=args.max_step)
    old=np.flipud(np.array(Image.open(args.map)))
    added=steps&(old>200)
    old[steps]=0
    Image.fromarray(np.flipud(old)).save(args.map)
    # Height is only an intermediate; the installed map remains a standard PGM.
    print(f'Added {added.sum()} step boundary cells; maximum climbable step {args.max_step:.3f} m')
if __name__=='__main__':main()
