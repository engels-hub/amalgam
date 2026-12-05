"""S04 SOL-07 goldens (combine) rebuilt in Python (S18 SCR-11).

The designs of ``crates/amg-features/tests/solid_combine/occt.rs``, compared with
``tests/golden/solid/sol07_*.toml``: two overlapping 20 x 10 x 10 blocks combined by join,
cut and intersect (tools not kept).
"""

import time

import amalgam

import _scripts as sc


def block(doc, x0):
    s = doc.sketches.add("xy")
    with s.edit() as e:
        e.rectangle((x0, 0.0), (x0 + 20.0, 10.0))
    f = doc.features.solid.extrude(profiles=s, distance=10)
    return next(b for b in doc.bodies if b.id == (f.id, 0))


def main():
    args = sc.options(__doc__.splitlines()[0])
    started = time.perf_counter()
    results = []
    for op in ("join", "cut", "intersect"):
        doc = amalgam.new(op)
        a, b = block(doc, 0.0), block(doc, 10.0)
        doc.features.solid.combine(target=a, tools=b, operation=op)
        assert len(doc.bodies) == 1, "the tool is consumed"
        results.append((f"sol07_{op}", doc, a))
    sc.check_goldens(results, args, started)


if __name__ == "__main__":
    main()
