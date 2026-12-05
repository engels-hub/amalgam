"""Shared helpers of the SCR-11 scripts in ``tests/scripts/`` (not a script itself).

Every script takes the same options (``amg-cli run <script.py> -- --out x.amg --report x.json``
or ``python <script.py> --out ...`` with the wheel installed):

- ``--out PATH``: save the finished design there (``design.json`` is what the parity test
  compares with the Rust twin).
- ``--report PATH``: write a JSON report: the bodies' volume, area, bbox and entity counts,
  feature count and timings.

Picking helpers reproduce the picks of the Rust scripts they twin (nearest entity centroid),
and :func:`keyed` sets the selection key a Rust script gives a reference.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import time
import tomllib

import amalgam

#: The repository root (this file is ``tests/scripts/_scripts.py``).
ROOT = pathlib.Path(__file__).resolve().parents[2]
#: The golden values of the S04 solid features.
SOLID_GOLDENS = ROOT / "tests" / "golden" / "solid"


def options(description: str, extra=None) -> argparse.Namespace:
    """The common command line (``--out``, ``--report``), plus what ``extra(parser)`` adds."""
    p = argparse.ArgumentParser(description=description)
    p.add_argument("--out", type=pathlib.Path, help="save the design to this .amg file")
    p.add_argument("--report", type=pathlib.Path, help="write a JSON report to this file")
    if extra is not None:
        extra(p)
    return p.parse_args()


def _dist(a, b) -> float:
    return math.dist(a, b)


def nearest(selection, near):
    """The entity whose centroid is nearest to ``near``; the first one on a tie (Rust
    ``min_by``)."""
    best, best_d = None, math.inf
    for e in selection:
        d = _dist(e.centroid, near)
        if d < best_d:
            best, best_d = e, d
    if best is None:
        raise ValueError("nothing to pick from")
    return best


def nearest_largest(selection, near):
    """The entity whose centroid is nearest to ``near``; of entities within 1e-6 mm of the
    nearest distance (a boss rim and its bore), the one with the largest measure, the last
    one on a tie (Rust ``max_by``)."""
    found = sorted(((_dist(e.centroid, near), e.measure, i, e) for i, e in enumerate(selection)),
                   key=lambda t: (t[0], t[2]))
    if not found:
        raise ValueError("nothing to pick from")
    first = found[0][0]
    best = None
    for d, m, _, e in found:
        if d - first > 1e-6:
            break
        if best is None or m >= best[0]:
            best = (m, e)
    return best[1]


def keyed(entity, key: int) -> dict:
    """``entity.to_ref()`` with selection key ``key``, as a Rust script numbers its picks
    (``TopoRef.key``; 0, what a dialog or ``to_ref`` gives, means "position + 1")."""
    r = entity.to_ref()
    r["Topo"]["key"] = key
    return r


def check_health(doc) -> None:
    """Every feature computes without error or warning."""
    bad = [(f.name, f.health, f.messages) for f in doc.timeline if f.health != "ok"]
    if bad:
        raise AssertionError(f"features not healthy: {bad}")


def body_metrics(body) -> dict:
    """Volume, area, bbox and entity counts of a solid body."""
    lo, hi = body.bbox
    return {
        "name": body.name,
        "volume": body.volume,
        "area": body.area,
        "faces": len(body.faces()),
        "edges": len(body.edges()),
        "vertices": len(body.vertices()),
        "bbox_min": list(lo),
        "bbox_max": list(hi),
    }


def finish(doc, args: argparse.Namespace, started: float, extra: dict | None = None,
           healthy: bool = True) -> dict:
    """Checks health (unless ``healthy`` is false), saves (``--out``) and writes the report
    (``--report``)."""
    if healthy:
        check_health(doc)
    report = {
        "design": doc.name,
        "features": len(doc.timeline),
        "bodies": [body_metrics(b) for b in doc.bodies],
        "script_ms": (time.perf_counter() - started) * 1e3,
    }
    if extra:
        report.update(extra)
    if args.out is not None:
        doc.save(args.out)
    if args.report is not None:
        args.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def golden(name: str) -> dict:
    """``tests/golden/solid/<name>.toml``: ``{"tolerances": {"rel"}, "metrics": {...}}``."""
    with open(SOLID_GOLDENS / f"{name}.toml", "rb") as f:
        return tomllib.load(f)


def check_golden(name: str, body) -> list[str]:
    """Compares a body with its S04 golden: volume and area within the golden's relative
    tolerance, the same face, edge and vertex counts, as the Rust
    golden check: bbox within 1e-6 mm). Returns the mismatches (empty: it matches)."""
    g = golden(name)
    rel = g["tolerances"]["rel"]
    want = g["metrics"]
    got = body_metrics(body)
    bad = []

    def close(a: float, b: float) -> bool:
        return abs(a - b) <= rel * max(abs(b), 1.0)

    for k in ("volume", "area"):
        if not close(got[k], want[k]):
            bad.append(f"{name}: {k} {got[k]!r}, golden {want[k]!r} (rel {rel})")
    for k in ("faces", "edges", "vertices"):
        if got[k] != want[k]:
            bad.append(f"{name}: {k} {got[k]}, golden {want[k]}")
    for k in ("bbox_min", "bbox_max"):
        if not all(abs(a - b) <= 1e-6 for a, b in zip(got[k], want[k])):
            bad.append(f"{name}: {k} {got[k]}, golden {want[k]}")
    return bad


def check_goldens(results, args: argparse.Namespace, started: float) -> dict:
    """Checks ``(golden name, document, body)`` triples against their S04 goldens: every
    document healthy, every body within its golden. Writes the report (``--report``; with
    ``--out``, each document is saved as ``<out stem>-<golden>.amg``) and raises
    ``AssertionError`` listing every mismatch."""
    bad = []
    seen = set()
    for name, doc, body in results:
        if id(doc) not in seen:
            seen.add(id(doc))
            check_health(doc)
            if args.out is not None:
                doc.save(args.out.with_name(f"{args.out.stem}-{name}.amg"))
        bad.extend(check_golden(name, body))
    report = {
        "goldens": [name for name, _, _ in results],
        "bodies": [body_metrics(body) for _, _, body in results],
        "script_ms": (time.perf_counter() - started) * 1e3,
    }
    if args.report is not None:
        args.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
    if bad:
        raise AssertionError("golden mismatches:\n" + "\n".join(bad))
    print(f"{len(results)} goldens match: " + ", ".join(name for name, _, _ in results))
    return report
