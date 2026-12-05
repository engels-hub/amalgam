"""The generated feature API (S18 SCR-02): ``doc.features.add``, the generated creators
(``doc.features.solid.extrude``), ``add_raw``, ``Feature.edit`` / ``values`` / ``edit_raw``.

The Rust suite (``tests/features.rs``) checks every registered kind and every field; these
tests check the same contract through Python.
"""

import json
import keyword
import math
import pathlib
import tomllib

import pytest

import amalgam
from conftest import needs_solids, needs_test_features

ROOT = pathlib.Path(__file__).resolve().parents[4]
GOLDEN = ROOT / "tests" / "golden" / "solid"
RAW_FIXTURES = ROOT / "crates" / "amg-script" / "tests" / "fixtures" / "raw_features.json"


def rect_sketch(doc, *rects, lines=()):
    """A sketch on XY with rectangles ``(x0, y0, x1, y1)`` and extra lines."""
    s = doc.sketches.add("xy")
    with s.edit() as e:
        for x0, y0, x1, y1 in rects:
            e.rectangle((x0, y0), (x1, y1))
        for x0, y0, x1, y1 in lines:
            e.line((x0, y0), (x1, y1))
    return s


def body(doc, feature, slot=0):
    return next(b for b in doc.bodies if b.id == (feature.id, slot))


# ---- Done-when 1: every registered kind is creatable ----------------------------------------


def test_dw1_every_registered_kind_has_a_dialog_or_a_raw_fixture(doc):
    raw = set(json.loads(RAW_FIXTURES.read_text(encoding="utf-8"))["raw"])
    dialogs = set(doc.features.kinds())
    missing = set(amalgam.registered_kinds()) - dialogs - raw
    assert not missing, f"kinds neither add() nor add_raw() covers: {sorted(missing)}"
    assert not dialogs & raw, "a dialog kind has a raw fixture"


@needs_test_features
def test_add_raw_and_edit_raw_for_a_kind_without_a_dialog(doc):
    f = doc.features.add_raw("test.counter", {"deps": [], "value": 3, "fail": False}, name="C")
    assert (f.kind, f.name) == ("test.counter", "C")
    assert f.data["data"]["value"] == 3
    undo = len(doc.history())
    f.edit_raw({"deps": [], "value": 3, "fail": False})
    assert len(doc.history()) == undo, "an unchanged edit_raw is not an undo entry"
    f.edit_raw({"deps": [], "value": 4, "fail": False})
    assert f.data["data"]["value"] == 4
    assert len(doc.history()) == undo + 1
    with pytest.raises(amalgam.FieldError) as e:
        f.edit(value=5)
    assert e.value.field == "kind" and "add_raw" in str(e.value)
    with pytest.raises(amalgam.FieldError) as e:
        doc.features.add("test.counter", value=5)
    assert e.value.field == "kind"
    with pytest.raises(amalgam.FieldError) as e:
        doc.features.add_raw("test.counter", {"value": "x"})
    assert e.value.field == "data"
    with pytest.raises(amalgam.NotFoundError):
        doc.features.add_raw("no.such_kind", {})
    with pytest.raises(amalgam.NotFoundError):
        doc.features.add("no.such_kind")


# ---- Done-when 3: field names are Python identifiers ----------------------------------------


def test_dw3_every_field_name_is_a_non_keyword_identifier(doc):
    n = 0
    keyword_keys = []
    for kind in doc.features.kinds():
        names = set()
        for f in doc.features.schema(kind):
            name = f["name"]
            assert name.isidentifier() and not keyword.iskeyword(name), f"{kind}.{name}"
            assert name not in ("name", "at"), f"{kind}.{name} hides add()'s own argument"
            assert name not in names, f"{kind}: two fields called {name}"
            names.add(name)
            if keyword.iskeyword(f["key"]):
                assert name == f["key"] + "_"
                keyword_keys.append(f"{kind}.{f['key']}")
            else:
                assert name == f["key"]
            n += 1
    assert n > 100
    # Amended Done-when 3 (2026-12-05): keyword keys are reached as `<key>_` (PEP 8).
    assert sorted(keyword_keys) == [
        "solid.align.from",
        "solid.hole.class",
        "solid.replace_face.with",
        "solid.thread.class",
    ]


def test_every_dialog_kind_is_a_generated_creator(doc):
    for kind in doc.features.kinds():
        obj = doc.features
        for seg in kind.replace("-", "_").split("."):
            assert seg in dir(obj), f"{kind}: {seg} not in dir()"
            obj = getattr(obj, seg)
        assert isinstance(obj, amalgam.FeatureCreator), kind
        assert obj.kind == kind
        assert [f["name"] for f in obj.schema()] == [
            f["name"] for f in doc.features.schema(kind)
        ]
    with pytest.raises(AttributeError):
        doc.features.solid.no_such_feature
    assert "solid" in dir(doc.features) and "add" in dir(doc.features)


# ---- Done-when 4: bad values raise FieldError naming the field and the valid values ---------


@needs_solids
def test_dw4_bad_values_raise_field_errors(doc):
    s = rect_sketch(doc, (0, 0, 10, 20))
    extrude = doc.features.solid.extrude
    names = [f["name"] for f in extrude.schema()]
    undo = len(doc.history())

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=s, zz_not_a_field=1)
    assert e.value.field == "zz_not_a_field"
    assert all(n in str(e.value) for n in names), str(e.value)

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=s, operation="zz")
    assert e.value.field == "operation"
    assert "join" in str(e.value) and "cut" in str(e.value)

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=s, distance=True)
    assert e.value.field == "distance" and "bool" in str(e.value)

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=s, operation=3)
    assert e.value.field == "operation" and "new_body" in str(e.value)

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=42)
    assert e.value.field == "profiles"

    with pytest.raises(amalgam.FieldError) as e:
        extrude(profiles=s, distance=float("nan"))
    assert e.value.field == "distance"

    # A keyword key is named by its Python form.
    with pytest.raises(amalgam.FieldError) as e:
        doc.features.solid.thread(class_="zz")
    assert e.value.field == "class_"
    with pytest.raises(amalgam.FieldError) as e:
        doc.features.solid.thread(**{"class": "zz"})
    assert e.value.field == "class" and "class_" in str(e.value)

    assert len(doc.history()) == undo, "a refused call changes nothing"


@needs_solids
def test_selection_kinds_are_checked(box_doc):
    with pytest.raises(amalgam.FieldError) as e:
        box_doc.features.solid.fillet(edges="xy", radius=1)
    assert e.value.field == "edges" and "edge" in str(e.value)
    faces = box_doc.bodies[0].faces()
    with pytest.raises(amalgam.FieldError) as e:
        box_doc.features.solid.fillet(edges=faces, radius=1)
    assert e.value.field == "edges"


# ---- Done-when 5: numbers are internal units -----------------------------------------------


@needs_solids
def test_dw5_distance_30_and_30_mm_give_identical_features():
    datas = []
    for distance in (30, 30.0, "30 mm"):
        d = amalgam.new("dw5")
        s = rect_sketch(d, (0, 0, 10, 20))
        f = d.features.solid.extrude(profiles=s, distance=distance)
        datas.append((f.data, [(p.name, p.expression) for p in d.params]))
        assert body(d, f).volume == pytest.approx(6000.0, rel=1e-9)
    assert datas[0] == datas[1] == datas[2]


@needs_solids
def test_a_param_drives_a_field(doc):
    h = doc.params.add("height", "12 mm")
    s = rect_sketch(doc, (0, 0, 10, 10))
    f = doc.features.add("solid.extrude", profiles=s, distance=h)
    assert f.values["distance"] == "height"
    assert body(doc, f).volume == pytest.approx(1200.0, rel=1e-9)
    h.expression = "20 mm"
    assert body(doc, f).volume == pytest.approx(2000.0, rel=1e-9)


# ---- Done-when 2 through Python: defaults and no-op edits -----------------------------------


@needs_solids
def test_creator_equals_add_and_edit_round_trips(doc):
    s = rect_sketch(doc, (0, 0, 10, 20))
    a = doc.features.solid.extrude(profiles=s, distance=30, name="A")
    b = doc.features.add("solid.extrude", profiles=s.profiles, distance=30, name="B", at=a.index + 1)
    assert a.data["data"].keys() == b.data["data"].keys()
    assert (a.name, b.name, b.index) == ("A", "B", a.index + 1)

    data = a.data
    undo = len(doc.history())
    a.edit()
    a.edit(**a.values)
    assert a.data == data and len(doc.history()) == undo, "a no-op edit changes nothing"

    v = a.values
    assert v["distance"] == "30 mm" and v["operation"] == "new_body"
    assert isinstance(v["profiles"], list) and len(v["profiles"]) == 1
    assert body(doc, a).volume == pytest.approx(6000.0, rel=1e-9)

    a.edit(distance="45 mm")
    assert len(doc.history()) == undo + 1
    assert doc.undo_label == "Edit Extrude"
    assert body(doc, a).volume == pytest.approx(9000.0, rel=1e-9)
    doc.undo()
    assert a.data == data
    assert body(doc, a).volume == pytest.approx(6000.0, rel=1e-9)


@needs_solids
def test_fillet_takes_a_selection(box_doc):
    b = box_doc.bodies[0]
    f = box_doc.features.solid.fillet(edges=b.edges().parallel("z"), radius=2)
    assert f.health == "ok", f.messages
    removed = 4 * 10 * 2.0**2 * (1 - math.pi / 4)
    assert box_doc.bodies[0].volume == pytest.approx(6000.0 - removed, rel=1e-6)
    assert len(f.values["edges"]) == 4


# ---- Done-when 6: the sol01 goldens rebuilt from Python -------------------------------------


def golden(case):
    g = tomllib.loads((GOLDEN / f"sol01_{case}.toml").read_text(encoding="utf-8"))
    return g["metrics"]["volume"], g["tolerances"]["rel"]


def check(case, got):
    want, rel = golden(case)
    assert abs(got - want) <= rel * max(abs(want), 1.0), f"{case}: {got} vs golden {want}"


PLATE = (0, 0, 40, 40)
INNER = (5, 5, 15, 25)


@needs_solids
@pytest.mark.parametrize(
    "case,op", [("join_box", "join"), ("cut_box", "cut"), ("intersect_box", "intersect")]
)
def test_dw6_sol01_booleans(case, op):
    d = amalgam.new(case)
    plate = d.features.solid.extrude(profiles=rect_sketch(d, PLATE), distance=10)
    plate_body = body(d, plate)
    d.features.solid.extrude(
        profiles=rect_sketch(d, INNER), distance=30, operation=op, bodies=[plate_body]
    )
    check(case, body(d, plate).volume)


@needs_solids
def test_dw6_sol01_new_body_split_and_regions():
    d = amalgam.new("sol01")
    f = d.features.solid.extrude(profiles=rect_sketch(d, (0, 0, 10, 20)), distance=30)
    check("new_body", body(d, f).volume)

    d = amalgam.new("split")
    bar = d.features.solid.extrude(profiles=rect_sketch(d, (0, 0, 100, 10)), distance=10)
    cut = d.features.solid.extrude(
        profiles=rect_sketch(d, (60, -5, 70, 15)),
        distance=20,
        operation="cut",
        bodies=body(d, bar),
    )
    check("cut_split_piece0", body(d, bar).volume)
    check("cut_split_piece1", body(d, cut, 1).volume)

    d = amalgam.new("regions")
    s = rect_sketch(d, (0, 0, 10, 20), lines=[(5, 0, 5, 20)])
    assert len(s.profiles) == 2
    f = d.features.solid.extrude(profiles=s, distance=30)
    check("two_regions", body(d, f).volume)
