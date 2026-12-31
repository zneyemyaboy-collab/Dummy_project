"""Lightened V2 cradle, both frame sides interconnected via the ear pedestals."""
from reuse import *
def window(xz):
 a=poly_y(xz,-21,42)
 return a.fillet(1.85,[e for e in a.Edges() if e.Length()>41.9])
def skeleton():
 # Two structural cheeks: 3.8 mm wall plus mount rims.
 pts=[(-32,4),(32,4),(41.5,31),(41.5,40),(-41.5,40),(-41.5,31)]
 wall=poly_y(pts,10.5,3.8)
 a=fuse(wall,wall.mirror('XZ'),
       box(-39.05,-31.1,-14.25,14.25,25.4,34,.8),
       box(10.85,18.55,-14.25,14.25,25.4,34,.8),
       box(-41.5,-38.35,-14.20,14.20,31,40,.7),
       box(38.35,41.5,-14.2,14.2,31,40,.7))
 # Corner pads carry the axial brass inserts.
 for x,y in four(25,12.85):a=fuse(a,cyl(3.65,4,11,x,y))
 for x,y in four(30,13.1):a=fuse(a,cyl(3.4,32.7,40,x,y))
 # Rounded triangular openings preserve two continuous diagonal webs.
 a=cut(a,window([(-21,9),(8,9),(-6.5,26.5)]),
  window([(-25.8,10.8),(-10.3,30.4),(-26.3,30.4)]),
  window([(-2.3,30.4),(13,10.8),(23.2,30.4)]),
  window([(18,10.7),(25.7,13),(26,26.8)]))
 a=cut(a,box(-31.15,10.85,-10.4,10.4,3,41,1.1),
       box(-38.25,17.9,-10.45,10.45,34,41,1),
       *insert_holes(servo_pts(),2.05,27.6,35),
       *insert_holes(four(25,12.85),2.05,3,9.5),
       *insert_holes(four(30,13.1),2.05,33.6,41))
 return a
