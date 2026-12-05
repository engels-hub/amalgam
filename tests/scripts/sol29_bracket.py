"""SOL-29's self-made Fusion stand-in, the bracket, rebuilt in Python (S18 SCR-11).

Python twin of ``bracket_with`` in ``crates/amg-features/tests/solid_fusion/selfmade.rs``: a
60 x 40 x 10 plate with filleted vertical edges (r 5), a boss (dia. 16) from the top face up
to ``--boss-top``, a through bore of radius ``--bore`` in the boss and two dia. 5 mounting
holes. With the defaults it is ``bracket``; ``--boss-top 22.01`` is ``bracket_taller``,
``--bore 3.05`` is ``bracket_wider_bore`` and ``--broken`` is ``bracket_broken`` (a last cut
that misses the part and fails). The parity test (``crates/amg-cli/tests/scripts.rs``)
checks that it saves the same ``design.json`` as the Rust script and the same volume.
"""

import math
import time

import amalgam

import _scripts as sc


def extra(p):
    p.add_argument("--boss-top", type=float, default=22.0, help="height of the boss top, mm")
    p.add_argument("--bore", type=float, default=3.0, help="radius of the bore, mm")
    p.add_argument("--name", default="bracket", help="design name")
    p.add_argument("--broken", action="store_true", help="add a failing cut at the end")


def circles(doc, centres, r):
    """A sketch on XY with circles of radius ``r`` (the Rust ``circle_profiles``)."""
    s = doc.sketches.add("xy")
    with s.edit() as e:
        for c in centres:
            e.circle(c, r)
    return s


def bracket(doc, boss_top: float, bore: float):
    solid = doc.features.solid
    base = doc.sketches.add("xy")
    with base.edit() as e:
        e.rectangle((0.0, 0.0), (60.0, 40.0))
    solid.extrude(profiles=base, distance=10.0)
    body = doc.bodies[0]

    # The four vertical edges, picked by their centroids, keys 1..4 as the Rust script.
    corners = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (0.0, 40.0)]
    edges = body.edges()
    picks = [sc.keyed(sc.nearest(edges, (x, y, 5.0)), k) for k, (x, y) in enumerate(corners, 1)]
    solid.fillet(edges=picks, radius="5 mm")

    boss = circles(doc, [(30.0, 20.0)], 8.0)
    solid.extrude(profiles=boss, start="offset", start_offset="10 mm",
                  distance=boss_top - 10.0, operation="join", bodies=body)

    centre = circles(doc, [(30.0, 20.0)], bore)
    solid.extrude(profiles=centre, distance="1 mm", extent="all", operation="cut", bodies=body)

    mounting = circles(doc, [(10.0, 20.0), (50.0, 20.0)], 2.5)
    solid.extrude(profiles=mounting, distance="1 mm", extent="all", operation="cut",
                  bodies=body)


def analytic_volume(boss_top: float, bore: float) -> float:
    """The volume of the design (the Rust ``bracket_analytic``, any boss top and bore)."""
    plate = 60.0 * 40.0 * 10.0 - 4.0 * (25.0 - math.pi * 25.0 / 4.0) * 10.0
    boss = math.pi * 64.0 * (boss_top - 10.0)
    bore_v = math.pi * bore * bore * boss_top
    mounting = 2.0 * math.pi * 6.25 * 10.0
    return plate + boss - bore_v - mounting


def main():
    args = sc.options(__doc__.splitlines()[0], extra)
    started = time.perf_counter()
    doc = amalgam.new(args.name)
    bracket(doc, args.boss_top, args.bore)
    if args.broken:
        far = circles(doc, [(500.0, 500.0)], 1.0)
        cut = doc.features.solid.extrude(profiles=far, distance="1 mm", operation="cut",
                                         bodies=doc.bodies[0])
        assert cut.health == "error", (cut.health, cut.messages)
        sc.finish(doc, args, started, healthy=False)
        print(f"{args.name}: the last cut fails: {cut.messages}")
        return
    report = sc.finish(doc, args, started)
    [body] = report["bodies"]
    want = analytic_volume(args.boss_top, args.bore)
    assert abs(body["volume"] - want) <= 1e-9 * want, (body["volume"], want)
    assert abs(body["bbox_max"][2] - args.boss_top) <= 1e-6, body["bbox_max"]
    print(f"{args.name}: volume {body['volume']:.6f} mm3 (analytic {want:.6f}), "
          f"{body['faces']} faces")


if __name__ == "__main__":
    main()
