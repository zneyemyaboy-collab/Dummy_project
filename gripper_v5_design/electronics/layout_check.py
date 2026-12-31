"""Independent 2-D checks in board coordinates, before and after routing."""
import json, math, sys
from pathlib import Path
from itertools import combinations
from shapely.geometry import Polygon, Point, LineString, box
from shapely.ops import unary_union
import shapely
from design import *
def rect(x,y,w,h):return box(x-w/2,y-h/2,x+w/2,y+h/2)
def padshape(p):
 if p.kind in ('oval','npth'):
  dx=max(0,(p.w-p.h)/2);dy=max(0,(p.h-p.w)/2)
  return LineString([(p.x-dx,p.y-dy),(p.x+dx,p.y+dy)]).buffer(min(p.w,p.h)/2)
 return rect(p.x,p.y,p.w,p.h)
def layout(b):
 edge=Polygon(b.outline)
 problems=[]
 for ref,u in b.parts.items():
  g=rect(*u.body[:4])
  if not ref.startswith('H') and not edge.buffer(1e-7).covers(g):problems.append(('body to edge',ref,round(g.difference(edge).area,2)))
  for p in u.pads:
   if not edge.buffer(-.25).covers(padshape(p)):problems.append(('pad to edge',ref,p.num))
 def keep(c):
  if c.ref.startswith('H'):return Point(*c.body[:2]).buffer(c.body[2]/2)
  return unary_union([rect(*c.body[:4])]+[padshape(p) for p in c.pads])
 shapes={r:keep(u) for r,u in b.parts.items()}
 for a,c in combinations(b.parts,2):
  x=shapes[a];y=shapes[c]
  if x.distance(y)<.18-1e-5:
   problems.append(('cmp',a,c,round(x.distance(y),3),round(x.intersection(y).area,2)))
 for (ref,p),(r,q) in combinations(b.pads(),2):
  if abs(p.x-q.x)>(p.w+q.w)/2+.16 or abs(p.y-q.y)>(p.h+q.h)/2+.16:continue
  if padshape(p).distance(padshape(q))<.16-1e-6:problems.append(('pad',ref,r))
 if b.tag=='A':
  for k,u in b.parts.items():
   if u.body[-1]>13.45:problems.append(('height',k))
  for ref,c in b.parts.items():
   for j,x,y,w,h in [('J1',6.6,15.1,13.0,8),('J2',69.2,16.85,9.8,6.2),('J3',38,3.35,15.2,6.3)]:
    if ref!=j and shapes[ref].intersects(rect(x,y,w,h)):problems.append(('mate',j,ref))
 for net,labels in b.nets().items():
  if len(labels)<2:problems.append(('single',net,labels))
 return problems
if __name__=='__main__':
 for b in [controller(),pickup()]:
  issues=layout(b)
  print(b.tag,len(issues),*issues,sep='\n')
