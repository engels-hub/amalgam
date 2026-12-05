"""S04 SOL-05 goldens (fillet and chamfer) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_fillet.rs`` (module ``occt``), compared with
``tests/golden/solid/sol05_*.toml``. Edges and faces are picked by the centroid nearest a
point, as the Rust tests do.
"""

import time

import amalgam

import _scripts as sc


def cube(name):
    """A 20 mm cube at the origin."""
    doc = amalgam.new(name)
    s = doc.sketches.add("xy")
    with s.edit() as e:
        e.rectangle((0.0, 0.0), (20.0, 20.0))
    doc.features.solid.extrude(profiles=s, distance=20)
    return doc, doc.bodies[0]


def edges(body, *near):
    sel = body.edges()
    return [sc.nearest(sel, p) for p in near]


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []

    doc, b = cube("cube_edge")
    doc.features.solid.fillet(edges=edges(b, (10, 0, 20)), radius="2 mm")
    results.append(("sol05_cube_edge", doc, b))

    doc, b = cube("top_loop")
    doc.features.solid.fillet(edges=edges(b, (10, 0, 20), (20, 10, 20), (10, 20, 20),
                                          (0, 10, 20)), radius="2 mm")
    results.append(("sol05_top_loop", doc, b))

    doc, b = cube("chamfer_equal")
    doc.features.solid.chamfer(edges=edges(b, (10, 0, 20)), distance="2 mm")
    results.append(("sol05_chamfer_equal", doc, b))

    doc, b = cube("chamfer_two_distances")
    top = sc.nearest(b.faces(), (10, 10, 20))
    doc.features.solid.chamfer(edges=edges(b, (10, 0, 20)), chamfer_type="two_distances",
                               distance="2 mm", distance2="3 mm", face=top)
    results.append(("sol05_chamfer_two_distances", doc, b))

    doc, b = cube("chamfer_distance_angle")
    top = sc.nearest(b.faces(), (10, 10, 20))
    doc.features.solid.chamfer(edges=edges(b, (10, 0, 20)), chamfer_type="distance_angle",
                               distance="2 mm", angle="30 deg", face=top)
    results.append(("sol05_chamfer_distance_angle", doc, b))

    doc = amalgam.new("concave_edge")
    s = doc.sketches.add("xy")
    with s.edit() as e:
        pts = [(0, 0), (40, 0), (40, 20), (20, 20), (20, 40), (0, 40)]
        corners = [e.point(p) for p in pts]
        for a, c in zip(corners, corners[1:] + corners[:1]):
            e.line(a, c)
    doc.features.solid.extrude(profiles=s, distance=10)
    b = doc.bodies[0]
    doc.features.solid.fillet(edges=edges(b, (20, 20, 5)), radius="3 mm")
    results.append(("sol05_concave_edge", doc, b))

    doc = amalgam.new("cylinder_rim")
    s = doc.sketches.add("xy")
    with s.edit() as e:
        e.circle((0.0, 0.0), 10.0)
    doc.features.solid.extrude(profiles=s, distance=20)
    b = doc.bodies[0]
    doc.features.solid.fillet(edges=edges(b, (0, 0, 20)), radius="2 mm")
    results.append(("sol05_cylinder_rim", doc, b))

    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
