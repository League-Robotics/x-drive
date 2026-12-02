"""Convert every vendor STEP file to STL (for OpenSCAD import()).

Run with FreeCAD's interpreter:
  /Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd design/tools/step_to_stl.py
Writes design/vendor/<brand>/stl/<name>.stl next to each STEP. Units: mm, as in the STEP.
"""
import glob, os, Part, Mesh, MeshPart

# Parts with many curved faces, meshed coarser so the viewer pages stay small.
COARSE = {"3624-0014-0096": 0.3, "5202-0002-0019": 0.2, "am-3974_AM14U_Family_Cross_Plate": 0.2,
          "am-3974_AM14U4_Cross_Plate": 0.2, "am-3920_AM14U_Family_End_Plate": 0.2, "am-3920_AM14U4_End_Plate": 0.2}

here = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.path.join(os.getcwd(), "design", "tools")
vendor = os.path.normpath(os.path.join(here, "..", "vendor"))
for step in sorted(glob.glob(os.path.join(vendor, "*", "*.STEP")) + glob.glob(os.path.join(vendor, "*", "*.step"))):
    out_dir = os.path.join(os.path.dirname(step), "stl")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.splitext(os.path.basename(step))[0] + ".stl")
    shape = Part.Shape(); shape.read(step)
    name = os.path.splitext(os.path.basename(step))[0]
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=COARSE.get(name, 0.05), AngularDeflection=0.5 if name in COARSE else 0.2)
    mesh.write(out)
    bb = shape.BoundBox
    print(f"{os.path.relpath(out, vendor)}  {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm, {mesh.CountFacets} facets")
