#!/usr/bin/env python3
"""Annotate both tunnel interiors and corrugated ramps; never edit PGM/PCD."""
from pathlib import Path
import hashlib,json
import numpy as np
import vtk
from optimize_field_geometry import polydata
from restore_tunnel_geometry import read_stl, split
from check_tunnel_geometry import heights

ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/rmuc_2027_traversability.grid'

def main():
    mesh_path=ROOT/'src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/models/rmuc_2027/meshes/rmuc_2027_collision.stl'
    if mesh_path.exists():
        tri=read_stl(mesh_path)
    else:
        # Portable checkout ships the exact runtime collision tiles, whose tunnel
        # CAD faces are retained. Full original reference mesh is optional.
        model=mesh_path.parents[1]
        import xml.etree.ElementTree as ET
        paths=[model/uri.text.split('rmuc_2027/')[1]
               for uri in ET.parse(model/'model.sdf').findall('.//collision/geometry/mesh/uri')]
        tri=np.concatenate([read_stl(path) for path in paths])
    locator=vtk.vtkStaticCellLocator();mesh=polydata(tri);locator.SetDataSet(mesh);locator.BuildLocator();ids=vtk.vtkIdList()
    def elevations(x,y):
        ids.Reset();locator.FindCellsAlongLine([x,y,-.25],[x,y,.65],.00001,ids)
        return heights(tri[[ids.GetId(i) for i in range(ids.GetNumberOfIds())]],x,y)
    def roof_envelope(x,y,floor):
        # A centre ray misses the vertical fascia when the roof starts inside
        # a grid cell. Clip CAD faces to the entire cell, including its edges.
        ids.Reset()
        # Include the 2 cm registration margin at vertical roof edges too.
        # Otherwise a return just across a cell boundary becomes a false wall.
        half_cell = .025 + .02
        locator.FindCellsWithinBounds([x-half_cell,x+half_cell,y-half_cell,y+half_cell,
                                      floor+.23,floor+.44],ids)
        roof=[]
        for i in range(ids.GetNumberOfIds()):
            poly=list(tri[ids.GetId(i)])
            if min(p[2] for p in poly)<floor+.23 or max(p[2] for p in poly)>floor+.44:
                continue
            for axis,boundary,sign in [(0,x-half_cell,1),(0,x+half_cell,-1),
                                       (1,y-half_cell,1),(1,y+half_cell,-1)]:
                if not poly:break
                poly,_=split(poly,axis,boundary,sign)
            roof.extend(p[2] for p in poly)
        return (float(min(roof)),float(max(roof))) if roof else (1.,0.)
    regions=[('north_tunnel',12.35,13.75,13.15,13.80,5),('south_tunnel',14.25,15.65,1.20,1.85,5),
             ('south_corrugation',5.15,7.55,.05,2.12,254),('north_corrugation',20.45,22.85,12.88,14.95,254)]
    rows=[];summary={}
    for name,x0,x1,y0,y1,cost in regions:
        count=0
        for iy in range(300):
            y=(iy+.5)*.05
            if not y0<y<y1:continue
            for ix in range(560):
                x=(ix+.5)*.05
                if not x0<x<x1:continue
                floor=-abs(y-7.5)*np.tan(np.deg2rad(1.5));z=elevations(x,y)
                if 'tunnel' in name:
                    # Only actual underpass interior. Walls beside it stay lethal.
                    ground=floor;low,high=roof_envelope(x,y,floor)
                    # Restrict removal to the CAD roof height interval, not all overhead returns.
                else:
                    # User-designated no-go region, including gaps between ridges.
                    ground=floor;low=1.;high=0.
                rows.append((ix,iy,cost,ground,low,high));count+=1
        summary[name]=dict(bounds=[x0,x1,y0,y1],cost=cost,cells=count)
    OUT.write_text('.05 560 300\n'+''.join('%d %d %d %.6f %.6f %.6f\n'%r for r in rows))
    pgm=ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.pgm'
    result=dict(regions=summary,cells=len(rows),map_sha256=hashlib.sha256(pgm.read_bytes()).hexdigest(),annotation_file=str(OUT))
    (ROOT/'log').mkdir(exist_ok=True)
    (ROOT/'log/traversability_annotation.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
if __name__=='__main__':main()
