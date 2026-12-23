"""Bottom cover: the vented cover made 10 mm deeper, with battery rails and cable-tie arches.

Why: the 10AWG battery adapter with its 90-degree boots needs room to bend inside the bay.
Body frame (mm): x to the tail, y to the robot's right, z up. Bay floor top z = -50.6.
Run: python3 hardware/make_b_cover.py   (needs trimesh, manifold3d, shapely)
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent
import trimesh, numpy as np
from shapely.geometry import Polygon
DEEP=10.0; ZC=-38.0
src=trimesh.load(HERE / 'B_cover_vented_body_frame.stl')
up=trimesh.intersections.slice_mesh_plane(src,[0,0,1],[0,0,ZC],cap=True)
lo=trimesh.intersections.slice_mesh_plane(src,[0,0,-1],[0,0,ZC],cap=True); lo.apply_translation([0,0,-DEEP])
s=src.section(plane_origin=[0,0,ZC],plane_normal=[0,0,1])
mid=[]
for d in s.discrete:
    if len(d)<4: continue
    p=Polygon([tuple(q[:2]) for q in d]).buffer(0)
    if p.area<1: continue
    e=trimesh.creation.extrude_polygon(p,DEEP+0.2); e.apply_translation([0,0,ZC-DEEP-0.1]); mid.append(e)
m=trimesh.boolean.union([up,lo]+mid,engine='manifold')
FT=-40.6-DEEP
def box(x,y,z):
    b=trimesh.creation.box(extents=[x[1]-x[0],y[1]-y[0],z[1]-z[0]]); b.apply_translation([sum(x)/2,sum(y)/2,sum(z)/2]); return b
C=0.6; BY=(-27-C,19+C); add=[]
# battery (label up) 96 x 46 x 24 at x -66..30, y -27..19: side rails 5 mm tall, rear stop posts past the battery end
for y0,y1 in ((BY[0]-2,BY[0]),(BY[1],BY[1]+2)): add.append(box((-60,24),(y0,y1),(FT-0.5,FT+5)))
for y0,y1 in ((BY[0],BY[0]+4),(BY[1]-4,BY[1])): add.append(box((30+C,30+C+2),(y0,y1),(FT-0.5,FT+8)))
# cable-tie arches in the rear zone (x 34..62): 5 mm wide x 2.5 mm high slot for the XT60 splitter bundle
def tie_arch(xc,yc):
    w,sl,h,t=3.0,5.0,2.5,1.6   # pillar width, slot width, slot height, bar thickness
    r=[]
    for s_ in (-1,1): r.append(box((xc-w/2,xc+w/2),sorted((yc+s_*sl/2,yc+s_*(sl/2+w))),(FT-0.5,FT+h)))
    r.append(box((xc-w/2,xc+w/2),(yc-sl/2-w,yc+sl/2+w),(FT+h,FT+h+t)))
    return r
for yc in (-18.0,10.0): add+=tie_arch(48.0,yc)
out=trimesh.boolean.union([m]+add,engine='manifold')
print('watertight',out.is_watertight,out.bounds.round(1),len(out.vertices))
p=out.copy(); p.vertices=np.c_[p.vertices[:,0]-3.1,-p.vertices[:,1]-4.6,-p.vertices[:,2]-0.1]; p.apply_translation([0,0,-p.bounds[0,2]])
p.export(HERE / 'B_cover_deep_xt60.stl'); print('print',p.extents.round(1),p.is_watertight)
