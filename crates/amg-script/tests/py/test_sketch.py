"""Sketch scripting from Python (S18 SCR-10): ``doc.sketches``, ``with sketch.edit() as e:``,
``sketch.profiles``, ``sketch.dimensions``, ``SketchError``.

Needs no kernel: sketches are solved by the native sketch solver.
"""

import math
import time

import pytest

import amalgam


def plate(doc, d="8 mm"):
    """The Done-when 1 script: a fully constrained 40 x 20 rectangle (centre fixed at the
    origin, two length dimensions) with a centred circle whose diameter is the parameter ``d``.
    Drawn off size so that the solve has to move it."""
    dp = doc.params.add("d", d)
    s = doc.sketches.add("xy")
    with s.edit("Plate") as e:
        r = e.center_rectangle((1, -1), 37, 23)
        e.constraint("fix", r.center)
        bottom, right = r.lines[0], r.lines[1]
        e.dimension(bottom, "40 mm")
        e.dimension(right, 20)  # a number: mm
        c = e.circle(r.center, 3)
        e.dimension(c, dp)  # a Param
    return s, dp, r, c


def test_dw1_fully_constrained_plate_and_profiles(doc):
    s, dp, r, c = plate(doc)
    assert s.status == "converged"
    assert s.dof == 0
    assert s.fully_constrained
    areas = sorted(p.area for p in s.profiles)
    assert len(areas) == 2
    assert math.isclose(areas[0], 16 * math.pi, rel_tol=1e-9)
    assert math.isclose(areas[1], 800 - 16 * math.pi, rel_tol=1e-9)
    assert math.isclose(c.radius, 4.0, rel_tol=1e-12)
    assert r.lines[0].length == pytest.approx(40.0, abs=1e-9)
    # The plate profile has one hole; the hole profile none.
    holes = sorted(p.holes for p in s.profiles)
    assert holes == [0, 1]
    big = max(s.profiles, key=lambda p: p.area)
    assert big.contains((15, 5)) and not big.contains((0, 0))
    # The centre stays where it was drawn and fixed: (1, -1).
    (x0, y0), (x1, y1) = big.bbox
    assert (x0, y0, x1, y1) == pytest.approx((-19, -11, 21, 9), abs=1e-9)
    assert c.center.position == pytest.approx((1, -1), abs=1e-12)
    assert "Profile" in big.to_ref()

    # Changing d re-solves.
    dp.expression = "10 mm"
    areas = sorted(p.area for p in s.profiles)
    assert math.isclose(areas[0], 25 * math.pi, rel_tol=1e-9)
    assert math.isclose(areas[1], 800 - 25 * math.pi, rel_tol=1e-9)
    assert math.isclose(c.radius, 5.0, rel_tol=1e-12)
    assert s.fully_constrained


def test_dimensions_list_expressions_params_and_values(doc):
    s, dp, r, c = plate(doc)
    dims = s.dimensions
    assert [d.kind for d in dims] == ["length", "length", "diameter"]
    assert all(d.driving for d in dims)
    assert [d.value for d in dims] == pytest.approx([40, 20, 8], abs=1e-9)
    dia = dims[2]
    # The command layer turned the inline values into model parameters; the diameter's
    # parameter is the user parameter d itself.
    assert dia.param == dp
    assert dia.expression == "d"
    assert dims[0].param is not None and dims[0].param.kind == "model"
    assert dims[0].param.expression == "40 mm"
    # Setting a dimension's expression is one undo entry and re-solves.
    n = len(doc.history())
    dims[0].expression = "50 mm"
    assert len(doc.history()) == n + 1
    assert s.dimensions[0].value == pytest.approx(50, abs=1e-9)
    big = max(p.area for p in s.profiles)
    assert big == pytest.approx(1000 - 16 * math.pi, rel=1e-9)
    doc.undo()
    assert s.dimensions[0].value == pytest.approx(40, abs=1e-9)


def test_dw2_conflicting_constraint_raises_and_changes_nothing(doc):
    s, dp, r, c = plate(doc)
    history = doc.history()
    revision = doc.revision
    before = s.feature.data
    bottom = r.lines[0]
    with pytest.raises(amalgam.SketchError) as info:
        with s.edit() as e:
            e.point((5, 5))
            v = e.constraint("vertical", bottom)
    err = info.value
    assert isinstance(err, amalgam.AmalgamError)
    assert err.status == "inconsistent"
    assert any(g["kind"] == "conflicting" and v.id in g["constraints"] for g in err.groups)
    assert f"c{v.id} (vertical)" in str(err)
    assert "unchanged" in str(err)
    assert err.hint
    # The sketch and the undo stack are unchanged.
    assert s.feature.data == before
    assert doc.history() == history
    assert doc.revision == revision
    assert not doc.can_redo
    assert s.status == "converged"

    # A redundant constraint (a second horizontal) is refused as over-constraining.
    with pytest.raises(amalgam.SketchError) as info:
        with s.edit() as e:
            e.constraint("horizontal", bottom)
    assert info.value.status == "redundant"
    assert doc.history() == history


def test_refused_calls_raise_at_once_and_keep_the_block_usable(doc):
    s = doc.sketches.add("xy")
    with s.edit() as e:
        line = e.line((0, 0), (10, 0))
        with pytest.raises(amalgam.SketchError) as info:
            e.rectangle((0, 0), (0, 5))  # zero width
        assert info.value.status is None
        with pytest.raises(amalgam.FieldError):
            e.constraint("glue", line)
        with pytest.raises(amalgam.FieldError):
            e.constraint("parallel", line)
        with pytest.raises(amalgam.FieldError):
            e.point("nowhere")
        e.constraint("horizontal", line)
    assert [x.kind for x in s.entities] == ["point", "point", "line"]
    assert len(s.constraints) == 1


def test_dw3_one_edit_block_is_one_undo_entry(doc):
    s = doc.sketches.add("xy")
    n = len(doc.history())
    with s.edit("Shapes") as e:
        e.rectangle((0, 0), (40, 20))
        e.circle((20, 10), 4)
        e.polygon((60, 0), 5, 6)
        e.arc_3pt((100, 0), (90, 10), (80, 0))
    assert len(doc.history()) == n + 1
    assert doc.undo_label == "Shapes"
    assert e.report["committed"] and e.report["edits"] == 4
    assert len(s.entities) > 0
    doc.undo()
    assert s.entities == []
    doc.redo()
    assert len(s.profiles) == 3  # rectangle with a hole, the disc, the hexagon

    # A raising block applies nothing.
    with pytest.raises(RuntimeError):
        with s.edit() as e:
            e.point((1, 2))
            raise RuntimeError("stop")
    assert len(doc.history()) == n + 1

    # An empty block leaves no entry; a block can be used once.
    blk = s.edit()
    with blk:
        pass
    assert blk.report["committed"] is False
    assert len(doc.history()) == n + 1
    with pytest.raises(amalgam.AmalgamError):
        with blk:
            pass
    # Calls outside the block raise.
    with pytest.raises(amalgam.AmalgamError):
        blk.point((0, 0))

    # Two blocks in a transaction are one entry.
    with doc.transaction("Two"):
        with s.edit() as e:
            e.point((0, 50))
        with s.edit() as e:
            e.point((0, 60))
    assert len(doc.history()) == n + 2


def test_dw4_thousand_lines_in_one_block(doc):
    s = doc.sketches.add("xy")
    best = math.inf
    for _ in range(3):
        doc.undo() if len(s.entities) else None
        t0 = time.perf_counter()
        with s.edit() as e:
            for i in range(1000):
                y = 2.0 * i
                e.line((0.0, y), (30.0, y + 1.0))
        total = (time.perf_counter() - t0) * 1e3
        best = min(best, total - e.report["solve_ms"])
    print(f"SCR-10 DW4 (Python): 1000 lines in one block, best {best:.1f} ms excluding solve")
    assert e.report["entities"] == 3000
    assert len(s.curves) == 1000
    assert best < 200.0


def test_handles_and_construction(doc):
    s = doc.sketches.add("xz", name="Side")
    assert doc.sketches["Side"] == s
    assert doc.sketches[0] == s and len(doc.sketches) == 1
    assert s.plane == "xz" and s.name == "Side"
    with s.edit() as e:
        a = e.point((1, 2))
        line = e.line(a, (11, 2))
        diag = e.line((0, 0), (5, 5), construction=True)
        circle = e.circle(line.end, 2)
        e.construction(circle)
        e.construction(circle, False)
        assert line.start == a and circle.center == line.end
        assert line.kind == "line" and a.kind == "point"
    assert diag.construction and not line.construction
    assert a.position == pytest.approx((1, 2))
    # A sketch on XZ: sketch x = world X, sketch y = world Z (the origin plane frame).
    assert a.world[1] == pytest.approx(0.0)
    assert line.to_ref() == {"SketchCurve": {"sketch": s.id, "curve": line.id}}
    assert a.to_ref() == {"SketchPoint": {"sketch": s.id, "point": a.id}}
    assert repr(line).startswith("<amalgam.SketchEntity line")
    with pytest.raises(amalgam.FieldError):
        doc.sketches.add("ab")


def test_sketch_on_a_face(box_doc):
    top = box_doc.bodies[0].faces().normal("+z").largest()
    s = box_doc.sketches.add(top)
    assert "Topo" in s.plane
    with s.edit() as e:
        c = e.circle((15, 10), 3)
    # The face frame keeps world x, y on a +Z face (S03 planar-face frame).
    assert c.center.world == pytest.approx((15, 10, 10))
    assert len(s.profiles) == 1
