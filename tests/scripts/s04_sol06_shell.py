"""S04 SOL-06 goldens (shell) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_shell/occt.rs``, compared with
``tests/golden/solid/sol06_*.toml``: a 40 x 30 x 20 block shelled 1 mm inside, outside and
both ways, open at the top or hollow (a closed void).
"""

import time

import amalgam

import _scripts as sc


def block(name):
    doc = amalgam.new(name)
    s = doc.sketches.add("xy")
    with s.edit() as e:
        e.rectangle((0.0, 0.0), (40.0, 30.0))
    doc.features.solid.extrude(profiles=s, distance=20)
    return doc, doc.bodies[0]


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []
    for direction in ("inside", "outside", "both"):
        doc, b = block(f"box_top_{direction}")
        top = sc.nearest(b.faces(), (20, 15, 20))
        doc.features.solid.shell(faces=[top], direction=direction, inside="1 mm",
                                 outside="1 mm")
        results.append((f"sol06_box_top_{direction}", doc, b))

        doc, b = block(f"hollow_{direction}")
        doc.features.solid.shell(bodies=b, direction=direction, inside="1 mm", outside="1 mm")
        results.append((f"sol06_hollow_{direction}", doc, b))
    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
