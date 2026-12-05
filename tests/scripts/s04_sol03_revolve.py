"""S04 SOL-03 goldens (revolve) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_revolve/occt.rs``, compared with
``tests/golden/solid/sol03_*.toml``. Profiles are sketched on XZ (u = X, v = Z) and revolved
about the Z axis.
"""

import time

import amalgam

import _scripts as sc

RECT = (10.0, 0.0, 30.0, 20.0)


def xz_rect(doc, r):
    s = doc.sketches.add("xz")
    with s.edit() as e:
        e.rectangle((r[0], r[1]), (r[2], r[3]))
    return s


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []

    doc = amalgam.new("rect_90")
    doc.features.solid.revolve(profiles=xz_rect(doc, RECT), axis="z", extent="angle",
                               angle="90 deg")
    results.append(("sol03_rect_90", doc, doc.bodies[0]))

    doc = amalgam.new("rect_360")
    doc.features.solid.revolve(profiles=xz_rect(doc, RECT), axis="z", extent="full")
    results.append(("sol03_rect_360", doc, doc.bodies[0]))

    doc = amalgam.new("cone")
    s = doc.sketches.add("xz")
    with s.edit() as e:
        pts = [(0.0, 0.0), (10.0, 0.0), (0.0, 20.0)]
        for a, b in zip(pts, pts[1:] + pts[:1]):
            e.line(a, b)
    doc.features.solid.revolve(profiles=s, axis="z", extent="full")
    results.append(("sol03_cone", doc, doc.bodies[0]))

    doc = amalgam.new("cut_groove")
    doc.features.solid.revolve(profiles=xz_rect(doc, (0.0, 0.0, 30.0, 20.0)), axis="z",
                               extent="full")
    cylinder = doc.bodies[0]
    doc.features.solid.revolve(profiles=xz_rect(doc, (25.0, 5.0, 30.0, 15.0)), axis="z",
                               extent="full", operation="cut", bodies=cylinder)
    results.append(("sol03_cut_groove", doc, doc.bodies[0]))

    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
