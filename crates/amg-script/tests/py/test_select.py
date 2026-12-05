"""Selectors from Python (S18 SCR-09): ``Selection``, ``Face`` / ``Edge`` / ``Vertex``,
``StaleEntityError``, ``Entity.to_ref()``, ``Feature.resolutions``, ``Document.accept_matches``,
``amalgam.measure``.

Needs a module built with the solid features (OCCT); the conftest ``box_doc`` fixture is a
30 x 20 x 10 mm ``solid.box`` with its corner at the origin and ``w = 30 mm``.
"""

import math

import pytest

import amalgam
from conftest import add_feature, inline, needs_solids

pytestmark = needs_solids


def body(doc):
    return doc.bodies[0]


def close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_entities_of_a_box(box_doc):
    b = body(box_doc)
    assert len(b.faces()) == 6
    assert len(b.edges()) == 12
    assert len(b.vertices()) == 8
    assert all(isinstance(f, amalgam.Face) for f in b.faces())
    assert all(isinstance(e, amalgam.Edge) for e in b.edges())
    assert all(isinstance(v, amalgam.Vertex) for v in b.vertices())
    assert isinstance(b.faces()[0], amalgam.Entity)
    assert repr(b.faces()) == "<amalgam.Selection of 6 face>"
    with pytest.raises(amalgam.FieldError):
        b.face_groups()


def test_top_face_by_normal(box_doc):
    top = body(box_doc).faces().normal("+z").largest()
    assert isinstance(top, amalgam.Face)
    assert top.kind == "face"
    assert top.geom_class == "plane"
    assert close(top.centroid, (15.0, 10.0, 10.0))
    assert close(top.normal, (0.0, 0.0, 1.0))
    assert math.isclose(top.area, 600.0, rel_tol=1e-9)
    assert top.length is None
    assert top.radius is None
    assert close(top.bbox[0], (0.0, 0.0, 10.0)) and close(top.bbox[1], (30.0, 20.0, 10.0))
    assert body(box_doc).faces().normal((0, 0, 1)).largest() == top
    assert body(box_doc).faces().normal("z", tol_deg=0.5)[0] == top
    assert len(body(box_doc).faces().normal("-z")) == 1


def test_kinds_orders_and_walks(box_doc):
    faces = body(box_doc).faces()
    assert len(faces.kind("plane")) == 6
    assert len(faces.kind("cylinder")) == 0
    with pytest.raises(amalgam.FieldError):
        faces.kind("blob")
    with pytest.raises(amalgam.FieldError):
        faces.normal("+w")
    top = faces.normal("+z").largest()
    rim = top.edges()
    assert len(rim) == 4
    assert len(rim.kind("line")) == 4
    assert len(rim.parallel("x")) == 2
    assert len(rim.perpendicular("x")) == 2
    assert all(math.isclose(e.length, 30.0) or math.isclose(e.length, 20.0) for e in rim)
    assert len(top.vertices()) == 4
    assert len(rim.faces()) == 5
    assert len(top.adjacent()) == 4
    assert faces.sort("z")[-1] == top
    assert faces.sort("z", reverse=True)[0] == top
    assert faces.sort("area").largest() == faces.largest()
    assert faces.nearest((15.0, 10.0, 50.0)) == top
    assert faces.at((15.0, 10.0, 10.0))[0] == top
    assert faces.sort("distance", point=(15.0, 10.0, 50.0))[0] == top
    assert math.isclose(top.distance((15.0, 10.0, 50.0)), 40.0)
    # Ties are broken by index: the two largest faces have equal area.
    big = faces.sort("area", reverse=True)[:2]
    assert big[0].index != big[1].index
    assert faces.largest().index == min(f.index for f in big)
    # Slices, membership, hashing.
    assert len(faces[1:4]) == 3
    assert top in faces
    assert len({f for f in faces} | {top}) == 6
    with pytest.raises(IndexError):
        faces[6]
    with pytest.raises(amalgam.NotFoundError):
        faces.kind("sphere").largest()


def test_handles_go_stale_after_an_edit(box_doc):
    faces = body(box_doc).faces()
    top = faces.normal("+z").largest()
    assert top.valid
    box_doc.params["w"].expression = "40 mm"
    assert not top.valid
    with pytest.raises(amalgam.StaleEntityError) as e:
        top.area
    assert e.value.hint
    with pytest.raises(amalgam.StaleEntityError):
        faces.normal("+z")
    with pytest.raises(amalgam.StaleEntityError):
        top.to_ref()
    again = body(box_doc).faces().normal("+z").largest()
    assert math.isclose(again.area, 800.0, rel_tol=1e-9)
    # Undo is an edit too.
    box_doc.undo()
    with pytest.raises(amalgam.StaleEntityError):
        again.centroid


def test_measure(box_doc):
    faces = body(box_doc).faces()
    top = faces.normal("+z").largest()
    bottom = faces.normal("-z").largest()
    m = amalgam.measure(top, bottom)
    assert isinstance(m["first"]["kind"], str)
    assert math.isclose(m["first"]["area"], 600.0, rel_tol=1e-9)
    assert m["first"]["length"] is None
    assert math.isclose(m["pair"]["distance"], 10.0, rel_tol=1e-9)
    assert math.isclose(m["pair"]["center_distance"], 10.0, rel_tol=1e-9)
    assert m["pair"]["a"][2] == pytest.approx(10.0) and m["pair"]["b"][2] == pytest.approx(0.0)
    edge = top.edges().parallel("x")[0]
    one = amalgam.measure(edge)
    assert math.isclose(one["first"]["length"], 30.0, rel_tol=1e-9)
    assert one["second"] is None and one["pair"] is None
    box_doc.params["w"].expression = "35 mm"
    with pytest.raises(amalgam.StaleEntityError):
        amalgam.measure(edge)


def fillet_command(doc, edges, radius="2 mm"):
    return add_feature(
        doc,
        "solid.fillet",
        {
            "sets": [
                {
                    "edges": [e.to_ref()["Topo"] for e in edges],
                    "radius": {"Constant": inline(radius)},
                }
            ]
        },
        name="Fillet",
    )


def test_refs_feed_features_and_survive_edits(box_doc):
    top = body(box_doc).faces().normal("+z").largest()
    ref = top.to_ref()
    assert set(ref) == {"Topo"}
    assert ref["Topo"]["kind"] == "Face"
    box_doc.apply(fillet_command(box_doc, top.edges()))
    fil = box_doc.timeline["Fillet"]
    assert fil.health == "ok"
    faces = body(box_doc).faces()
    blends = faces.kind("cylinder").radius(2.0)
    assert len(blends) == 4
    assert set(fil.faces()) == set(blends)
    assert len(fil.faces(role="Blend")) == 4
    assert len(faces.created_by(fil)) == 4
    # Edges created by the fillet (between two blends) count its faces.
    assert len(body(box_doc).edges().created_by(fil)) == len(fil.faces())
    recs = fil.resolutions
    assert len(recs) == 4
    for r in recs:
        assert r["ok"] and r["error"] is None
        assert [x["quality"] for x in r["resolved"]] == ["exact"]
        assert r["resolved"][0]["kind"] == "edge"
        assert r["resolved"][0]["warning"] is None
    # Nothing to accept.
    assert box_doc.accept_matches(fil) == 0
    # The feature, holding refs, survives an edit of the box; the old handles do not.
    box_doc.params["w"].expression = "50 mm"
    assert fil.health == "ok"
    assert all(r["resolved"][0]["quality"] == "exact" for r in fil.resolutions)
    assert math.isclose(
        body(box_doc).faces().normal("+z").largest().area, (50 - 4) * (20 - 4), rel_tol=1e-6
    )
    with pytest.raises(amalgam.StaleEntityError):
        blends[0].radius


def test_accept_matches_reanchors_a_warned_reference(box_doc):
    top = body(box_doc).faces().normal("+z").largest()
    edges = top.edges()
    cmd = fillet_command(box_doc, edges[:1])
    # A reference whose name is lost (hand-written data): it resolves by fingerprint only.
    edge = cmd["AddFeature"]["feature"]["data"]["sets"][0]["edges"][0]
    edge["name"] = [{"Gen": {"feature": 999, "role": {"tag": "Gone", "index": 0}, "from": None}}]
    edge["key"] = 1
    box_doc.apply(cmd)
    fil = box_doc.timeline["Fillet"]
    rec = fil.resolutions[0]
    assert rec["ok"]
    assert rec["resolved"][0]["quality"] == "fingerprint_only"
    assert rec["resolved"][0]["warning"]
    assert fil.health == "warning"
    n_undo = len(box_doc.history())
    assert box_doc.accept_matches(fil) == 1
    assert len(box_doc.history()) == n_undo + 1
    rec = fil.resolutions[0]
    assert rec["resolved"][0]["quality"] == "exact"
    assert rec["resolved"][0]["warning"] is None
    assert rec["ref"]["Topo"]["key"] == 1
    assert fil.health == "ok"
    assert box_doc.accept_matches(fil.id) == 0
