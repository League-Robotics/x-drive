"""Extract the 2D outline (outer boundary + holes) of a flat vendor plate STEP as JSON.
Run with FreeCAD:  freecadcmd tools/plate_outline.py <in.STEP> <out.json>
Picks the largest planar face; discretizes each wire to points (mm) in that face's plane
(x, y as in the STEP; the face normal is assumed along Z)."""
import sys, json, Part
src, out = sys.argv[-2], sys.argv[-1]
s = Part.Shape(); s.read(src)
face = max((f for f in s.Faces if f.Surface.TypeId == 'Part::GeomPlane'), key=lambda f: f.Area)
n = face.Surface.Axis
wires = []
for w in face.Wires:
    pts = [(round(p.x, 3), round(p.y, 3), round(p.z, 3)) for p in w.discretize(Deflection=0.02)]
    wires.append({'outer': w.isSame(face.OuterWire), 'pts': pts})
bb = s.BoundBox
json.dump({'normal': [n.x, n.y, n.z], 'thickness': round(min(bb.XLength, bb.YLength, bb.ZLength), 3),
           'bbox': [bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax], 'wires': wires}, open(out, 'w'))
print('normal', n, 'thickness', min(bb.XLength, bb.YLength, bb.ZLength), 'wires', len(wires))
