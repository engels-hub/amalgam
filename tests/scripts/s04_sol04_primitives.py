"""S04 SOL-04 goldens (box, cylinder, sphere, torus primitives) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_primitive/occt.rs``, compared with
``tests/golden/solid/sol04_*.toml``.
"""

import time

import amalgam

import _scripts as sc


def alone(results):
    for case, kind, sizes in [
        ("box", "box", dict(length=10, width=20, height=30)),
        ("cylinder", "cylinder", dict(radius=5, height=10)),
        ("sphere", "sphere", dict(radius=5)),
        ("torus", "torus", dict(major_radius=10, minor_radius=2)),
    ]:
        doc = amalgam.new(case)
        getattr(doc.features.solid, kind)(**sizes)
        results.append((f"sol04_{case}", doc, doc.bodies[0]))


def on_a_plate(results):
    """A box on the construction plane z = 10 (the plate's top), joined to or cut from a
    40 x 40 x 10 plate; a negative height goes below the plane (a pocket)."""
    for case, op, height in [("box_join", "join", 10), ("box_cut", "cut", -4)]:
        doc = amalgam.new(case)
        s = doc.sketches.add("xy")
        with s.edit() as e:
            e.rectangle((0.0, 0.0), (40.0, 40.0))
        plate = doc.features.solid.extrude(profiles=s, distance=10)
        body = doc.bodies[0]
        top = doc.features.construct.plane(type="offset", offset_base_from="origin_xy",
                                           offset_distance=10)
        doc.features.solid.box(plane="picked", plane_ref=top, offset_x=5, offset_y=5,
                               length=10, width=10, height=height, operation=op, bodies=body)
        assert len(doc.bodies) == 1, "no new body"
        results.append((f"sol04_{case}", doc, next(b for b in doc.bodies
                                                    if b.id == (plate.id, 0))))


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []
    alone(results)
    on_a_plate(results)
    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
