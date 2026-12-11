# STEP (mm) -> STL (m) + bbox/volume/CoM/principal axes, one solid each.
import sys, json
from build123d import import_step, export_stl, scale
out = {}
for name in sys.argv[1:]:
    shape = import_step(f"{name}.stp")
    solids = shape.solids()
    assert len(solids) == 1, (name, len(solids))
    s = solids[0]
    bb = s.bounding_box()
    com = s.center()  # mass center (uniform density)
    out[name] = dict(
        bbox_min_mm=[bb.min.X, bb.min.Y, bb.min.Z], bbox_max_mm=[bb.max.X, bb.max.Y, bb.max.Z],
        size_mm=[bb.size.X, bb.size.Y, bb.size.Z], volume_mm3=s.volume, com_mm=[com.X, com.Y, com.Z],
        faces=len(s.faces()))
    export_stl(scale(s, 0.001), f"{name}.stl", tolerance=0.0001, angular_tolerance=0.2)
print(json.dumps(out, indent=1))
