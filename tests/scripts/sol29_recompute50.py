"""SOL-29's 50-feature bench part, built in Python (S18 SCR-11).

Python twin of ``build_part`` in ``crates/amg-features/tests/solid_recompute/part.rs``: a
filleted, shelled enclosure with bosses, bored holes, ribs, a vent-hole pattern, a pin
pattern, wall cut-outs (one sketched on a model face), fillets, chamfers and a rim notch. The
first sketch drives the width through a dimension. The parity test
(``crates/amg-cli/tests/scripts.rs``) checks that it saves the same ``design.json`` as the
Rust script and the same volume.

``--edits`` re-checks the part through edits of the width (as ``solid_recompute_50.rs``).
``--bench N`` measures N edits of the first sketch (S18 SCR-11 Done-when 4, the vision budget
< 500 ms of SOL-29): per edit the wall time of the Python calls, the recompute's own time
(``doc.recompute()["millis"]``) and the sketch commit, so the script overhead is reported
separately; the slowest features are listed.
"""

import statistics
import time

import amalgam

import _scripts as sc

FEATURES = 50
WIDTH = 100.0
BUDGET_MS = 500.0


def extra(p):
    p.add_argument("--edits", action="store_true", help="check the part through width edits")
    p.add_argument("--bench", type=int, default=0, metavar="N",
                   help="time N edits of the first sketch")


class Part:
    def __init__(self):
        self.doc = amalgam.new("sol-recompute-50")
        self.features = []
        self.width = None  # the width dimension of the first sketch

    def check(self, f):
        if f.health != "ok":
            raise AssertionError(f"{f.name}: {f.health} {f.messages}")
        self.features.append(f)
        return f

    def sketch(self, label, plane, draw):
        s = self.doc.sketches.add(plane, name=label)
        with s.edit() as e:
            draw(e)
        self.check(s.feature)
        return s

    def extruded(self, label, plane, draw, operation, distance, **shape):
        """A sketch plus an extrude of all its profiles (the Rust ``Builder::extruded``)."""
        s = self.sketch(f"{label} sketch", plane, draw)
        bodies = [] if operation == "new_body" else self.body
        f = self.doc.features.solid.extrude(name=label, profiles=s, distance=distance,
                                            operation=operation, bodies=bodies, **shape)
        return self.check(f)

    def pick(self, selection, near, key):
        return sc.keyed(sc.nearest_largest(selection, near), key)

    def edges(self, near):
        sel = self.body.edges()
        return [self.pick(sel, p, k) for k, p in enumerate(near, 1)]

    def add(self, creator, label, **fields):
        return self.check(creator(name=label, **fields))


def rect(r):
    return lambda e: e.rectangle((r[0], r[1]), (r[2], r[3]))


def circle(c, radius):
    return lambda e: e.circle(c, radius)


def build_part() -> Part:
    p = Part()
    doc = p.doc
    solid = doc.features.solid
    offset = lambda z: {"start": "offset", "start_offset": z}  # noqa: E731
    through = {"direction": "symmetric", "whole_length": True}
    every = {"extent": "all"}

    # The shell of the enclosure: 100 x 60 x 20, corners r6, 2 mm walls, open at the top.
    def outline(e):
        r = e.rectangle((0.0, 0.0), (WIDTH, 60.0))
        e.constraint("fix", r.points[0])
        p.width = e.dimension(r.lines[0], f"{WIDTH:g} mm")

    s = p.sketch("outline sketch", "xy", outline)
    p.check(solid.extrude(name="base extrude", profiles=s, distance=20.0))
    p.body = doc.bodies[0]
    corners = p.edges([(0.0, 0.0, 10.0), (WIDTH, 0.0, 10.0), (WIDTH, 60.0, 10.0), (0.0, 60.0, 10.0)])
    p.add(solid.fillet, "corner fillet", edges=corners, radius="6 mm")
    top = p.pick(p.body.faces(), (WIDTH / 2.0, 30.0, 20.0), 1)
    # `Shell::inside` sets the (unused) outside thickness to the same value.
    p.add(solid.shell, "shell", faces=[top], inside="2 mm", outside="2 mm")

    # Four bosses on the floor, each with a blind bore.
    bosses = [(12.0, 12.0), (88.0, 12.0), (12.0, 48.0), (88.0, 48.0)]
    for i, c in enumerate(bosses, 1):
        p.extruded(f"boss {i}", "xy", circle(c, 4.0), "join", 11.0, **offset(1.0))
    for i, c in enumerate(bosses, 1):
        p.extruded(f"boss hole {i}", "xy", circle(c, 1.5), "cut", 10.0, **offset(4.0))

    # A 6 x 4 pattern of vent holes through the floor.
    vent = p.extruded("vent hole", "xy", circle((30.0, 20.0), 1.5), "cut", 1.0, **every)
    pattern = dict(object_type="features", d1_axis="x", d1_distance=8.0, d2_enabled=True,
                   d2_axis="y", d2_distance=8.0)
    p.add(solid.pattern, "vent pattern", features=str(vent.id), d1_count=6, d2_count=4,
          **pattern)

    # Four ribs.
    ribs = [(18.0, 18.0, 19.5, 42.0), (80.5, 18.0, 82.0, 42.0), (30.0, 8.0, 70.0, 9.5),
            (30.0, 50.5, 70.0, 52.0)]
    for i, r in enumerate(ribs, 1):
        p.extruded(f"rib {i}", "xy", rect(r), "join", 5.0, **offset(1.0))

    # Cut-outs: two in the front wall, one in the back wall (sketched on that face), one in
    # the left wall.
    for i, u in enumerate([30.0, 60.0], 1):
        p.extruded(f"front cut-out {i}", "xz", rect((u, 8.0, u + 10.0, 14.0)), "cut", 6.0,
                   **through)
    back = p.pick(p.body.faces(), (WIDTH / 2.0, 60.0, 10.0), 1)
    # The face frame of the back wall has x along world X and y along world -Z.
    p.extruded("back cut-out", back, rect((40.0, -14.0, 60.0, -8.0)), "cut", 4.0, flip=True)
    p.extruded("side hole", "yz", circle((30.0, 11.0), 3.0), "cut", 6.0, **through)

    # Fillets at the boss roots and round the bottom, chamfers on the boss tops and the rim.
    for i in range(2):
        pair = bosses[2 * i:2 * i + 2]
        edges = p.edges([(c[0], c[1], 2.0) for c in pair])
        p.add(solid.fillet, f"boss fillet {i + 1}", edges=edges, radius="1 mm")
    p.add(solid.fillet, "bottom fillet", edges=p.edges([(WIDTH / 2.0, 0.0, 0.0)]),
          radius="1.5 mm")
    for i in range(2):
        pair = bosses[2 * i:2 * i + 2]
        edges = p.edges([(c[0], c[1], 12.0) for c in pair])
        p.add(solid.chamfer, f"boss chamfer {i + 1}", edges=edges, distance="0.5 mm")
    p.add(solid.chamfer, "rim chamfer", edges=p.edges([(WIDTH / 2.0, 0.0, 20.0)]),
          distance="0.5 mm")

    # A second pattern: pins between the vent holes.
    pin = p.extruded("pin", "xy", circle((34.0, 24.0), 1.5), "join", 4.0, **offset(1.0))
    p.add(solid.pattern, "pin pattern", features=str(pin.id), d1_count=5, d2_count=3,
          **pattern)

    # A notch in the front rim.
    p.extruded("rim notch", "xy", rect((45.0, -1.0, 55.0, 3.0)), "cut", 4.0, **offset(18.0))
    assert len(p.features) == FEATURES, len(p.features)
    return p


def set_width(p: Part, width: float) -> dict:
    """Edits the first sketch's width dimension and recomputes: the measured operation.
    Returns the timings (ms): ``edit`` (the Python call that edits the sketch: solve, command),
    ``recompute`` (the Rust recompute, from its report), ``wall`` (both Python calls)."""
    t0 = time.perf_counter()
    p.width.expression = f"{width!r} mm"
    t1 = time.perf_counter()
    report = p.doc.recompute()
    t2 = time.perf_counter()
    if any(f["health"] != "ok" for f in report["features"]):
        raise AssertionError([f for f in report["features"] if f["health"] != "ok"])
    return {"edit": (t1 - t0) * 1e3, "recompute": report["millis"],
            "recompute_call": (t2 - t1) * 1e3, "wall": (t2 - t0) * 1e3, "report": report}


def check_width(p: Part, width: float) -> float:
    sc.check_health(p.doc)
    [body] = p.doc.bodies
    lo, hi = body.bbox
    assert abs(lo[0]) < 1e-6 and abs(hi[0] - width) < 1e-6, (width, lo, hi)
    return body.volume


def edits(p: Part) -> dict:
    """The width edits of ``solid_recompute_50.rs``."""
    v0 = check_width(p, WIDTH)
    set_width(p, 104.0)
    v1 = check_width(p, 104.0)
    assert 740.0 < v1 - v0 < 768.0, v1 - v0
    set_width(p, WIDTH)
    back = check_width(p, WIDTH)
    assert abs(back - v0) <= 1e-9 * v0, (back, v0)
    set_width(p, 101.5)
    check_width(p, 101.5)
    set_width(p, WIDTH)
    return {"volume_100": v0, "volume_104": v1}


def bench(p: Part, n: int) -> dict:
    """N edits to widths never seen before (no cache hits downstream), as the Rust bench."""
    names = {f["id"]: f["name"] for f in p.doc.recompute()["features"]}
    width = lambda k: WIDTH + (k % 40_000) * 1e-4  # noqa: E731
    set_width(p, width(1))  # warm-up
    runs = [set_width(p, width(k)) for k in range(2, n + 2)]
    med = {k: statistics.median(r[k] for r in runs) for k in ("edit", "recompute", "recompute_call", "wall")}
    per_feature = {}
    for r in runs:
        for f in r["report"]["features"]:
            per_feature.setdefault(f["id"], []).append(f["millis"])
    slowest = sorted(((statistics.median(v), names.get(i, str(i))) for i, v in per_feature.items()),
                     reverse=True)[:5]
    computed = sum(1 for v in per_feature.values() if statistics.median(v) > 0.0)
    measured = med["edit"] + med["recompute"]
    out = {
        "edits": n,
        "median_ms": med,
        "min_recompute_ms": min(r["recompute"] for r in runs),
        "max_recompute_ms": max(r["recompute"] for r in runs),
        "measured_ms": measured,
        "script_overhead_ms": med["wall"] - measured,
        "recompute_call_overhead_ms": med["recompute_call"] - med["recompute"],
        "computed_features": computed,
        "slowest": slowest,
        "budget_ms": BUDGET_MS,
    }
    print(f"sol-recompute-50 (Python): median recompute {med['recompute']:.1f} ms "
          f"(min {out['min_recompute_ms']:.1f}, max {out['max_recompute_ms']:.1f}; {n} edits), "
          f"sketch edit {med['edit']:.1f} ms, recompute call {med['recompute_call']:.1f} ms "
          f"(overhead {out['recompute_call_overhead_ms']:.2f} ms), budget < {BUDGET_MS:.0f} ms "
          f"for edit + recompute = {measured:.1f} ms; {computed} of {FEATURES} features computed")
    print("5 slowest features (median compute time):")
    for ms, name in slowest:
        print(f"  {ms:8.1f} ms  {name}")
    return out


def main():
    args = sc.options(__doc__.splitlines()[0], extra)
    started = time.perf_counter()
    p = build_part()
    built_ms = (time.perf_counter() - started) * 1e3
    extra_report = {"build_ms": built_ms}
    if args.edits:
        extra_report["edits"] = edits(p)
    if args.bench:
        extra_report["bench"] = bench(p, args.bench)
    report = sc.finish(p.doc, args, started, extra_report)
    [body] = report["bodies"]
    print(f"sol-recompute-50: {report['features']} features, {body['faces']} faces, "
          f"volume {body['volume']:.6f} mm3, built in {built_ms:.0f} ms")


if __name__ == "__main__":
    main()
