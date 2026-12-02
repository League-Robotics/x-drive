"""Make a light copy of a heavy vendor STL for the viewers.

    uv run --with trimesh --with fast-simplification --with numpy python design/tools/decimate_stl.py IN.stl OUT.stl FACES

Prints the size and centre of the result, so the part can be placed.
"""
import sys
import trimesh

src, dst, faces = sys.argv[1], sys.argv[2], int(sys.argv[3])
m = trimesh.load(src, force="mesh")
lo = m.simplify_quadric_decimation(face_count=faces)
lo.export(dst)
print(f"{dst}: {len(m.faces)} -> {len(lo.faces)} faces, extents {lo.extents.round(2)}, "
      f"centre {lo.bounds.mean(0).round(2)}, watertight {lo.is_watertight}")
