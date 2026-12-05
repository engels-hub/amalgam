"""S04 SOL-01 goldens (extrude and its body operations) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_extrude.rs``, compared with
``tests/golden/solid/sol01_*.toml`` (volume, area, face/edge/vertex counts, bbox).
"""

import time

import amalgam

import _scripts as sc

PLATE = (0.0, 0.0, 40.0, 40.0)
INNER = (5.0, 5.0, 15.0, 25.0)


def rect_sketch(doc, r, lines=()):
    s = doc.sketches.add("xy")
    with s.edit() as e:
        e.rectangle((r[0], r[1]), (r[2], r[3]))
        for x0, y0, x1, y1 in lines:
            e.line((x0, y0), (x1, y1))
    return s


def body_of(doc, feature, slot=0):
    return next(b for b in doc.bodies if b.id == (feature.id, slot))


def booleans(results):
    for case, op in [("join_box", "join"), ("cut_box", "cut"), ("intersect_box", "intersect")]:
        doc = amalgam.new(case)
        plate = doc.features.solid.extrude(profiles=rect_sketch(doc, PLATE), distance=10)
        body = body_of(doc, plate)
        doc.features.solid.extrude(profiles=rect_sketch(doc, INNER), distance=30,
                                   operation=op, bodies=body)
        results.append((f"sol01_{case}", doc, body_of(doc, plate)))


def new_body_split_and_regions(results):
    doc = amalgam.new("new_body")
    f = doc.features.solid.extrude(profiles=rect_sketch(doc, (0, 0, 10, 20)), distance=30)
    results.append(("sol01_new_body", doc, body_of(doc, f)))

    doc = amalgam.new("split")
    bar = doc.features.solid.extrude(profiles=rect_sketch(doc, (0, 0, 100, 10)), distance=10)
    cut = doc.features.solid.extrude(profiles=rect_sketch(doc, (60, -5, 70, 15)), distance=20,
                                     operation="cut", bodies=body_of(doc, bar))
    results.append(("sol01_cut_split_piece0", doc, body_of(doc, bar)))
    results.append(("sol01_cut_split_piece1", doc, body_of(doc, cut, 1)))

    doc = amalgam.new("regions")
    s = rect_sketch(doc, (0, 0, 10, 20), lines=[(5, 0, 5, 20)])
    assert len(s.profiles) == 2
    f = doc.features.solid.extrude(profiles=s, distance=30)
    results.append(("sol01_two_regions", doc, body_of(doc, f)))


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []
    booleans(results)
    new_body_split_and_regions(results)
    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
