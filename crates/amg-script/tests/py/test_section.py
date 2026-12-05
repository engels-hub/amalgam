"""``Body.section_stats(plane, offset=0.0)`` (S18 SCR-17): area, perimeter and loop count of
a body's section on a plane given by a planar face, a world plane name or (point, normal).

Needs a module built with the solid features (OCCT).
"""

import math

import pytest

import amalgam
from conftest import box_command, needs_solids

pytestmark = needs_solids


@pytest.fixture
def box40():
    """A 40 x 30 x 10 mm solid box with its corner at the origin."""
    d = amalgam.new("section")
    d.apply(box_command(d, length="40 mm", width="30 mm", height="10 mm"))
    return d


def holed_box():
    """A 40 x 30 x 10 mm box extruded from XY with a 5 mm through-hole at (20, 15)."""
    d = amalgam.new("holed")
    s = d.sketches.add("xy")
    with s.edit() as e:
        e.rectangle((0, 0), (40, 30))
        e.circle((20, 15), 2.5)
    plate = max(s.profiles, key=lambda p: p.area)
    assert plate.holes == 1
    f = d.features.solid.extrude(profiles=[plate], distance=10)
    return d, next(b for b in d.bodies if b.id == (f.id, 0))


def check_mid(r):
    assert math.isclose(r["area"], 1200.0, rel_tol=1e-6), r
    assert math.isclose(r["perimeter"], 140.0, rel_tol=1e-6), r
    assert r["loops"] == 1
    assert r["open_loops"] == 0


def test_dw1_mid_plane_of_a_box(box40):
    b = box40.bodies[0]
    top = b.faces().normal("+z").largest()
    r = b.section_stats(top, offset=-5)
    check_mid(r)
    assert r["origin"] == pytest.approx((20.0, 15.0, 5.0), abs=1e-9)
    assert r["normal"] == pytest.approx((0.0, 0.0, 1.0), abs=1e-12)
    # The same plane as a point and a normal, a world plane name, or from the bottom face.
    check_mid(b.section_stats(((0, 0, 5), "+z")))
    check_mid(b.section_stats(((3, 4, 5), (0, 0, -2))))
    check_mid(b.section_stats("xy", offset=5))
    check_mid(b.section_stats(b.faces().normal("-z").largest(), offset=-5))
    # A plane outside the body: an empty section.
    out = b.section_stats(top, offset=1)
    assert (out["area"], out["perimeter"], out["loops"]) == (0.0, 0.0, 0)
    # Across the box: 40 x 10.
    side = b.section_stats(((20, 15, 5), "y"))
    assert math.isclose(side["area"], 400.0, rel_tol=1e-6)
    assert math.isclose(side["perimeter"], 100.0, rel_tol=1e-6)


def test_a_box_with_a_hole_has_two_loops():
    d, b = holed_box()
    top = b.faces().normal("+z").largest()
    r = b.section_stats(top, offset=-5)
    assert r["loops"] == 2
    hole = math.pi * 2.5**2
    # The tessellated circle is within 0.01 mm of the hole.
    assert r["area"] == pytest.approx(1200 - hole, abs=0.2)
    assert r["perimeter"] == pytest.approx(140 + 2 * math.pi * 2.5, abs=0.05)
    # Many planes reuse the revision's tessellation.
    for z in (1, 3, 7, 9):
        assert b.section_stats("xy", offset=z)["loops"] == 2


def test_dw2_a_non_planar_face_is_a_field_error():
    d, b = holed_box()
    cyl = b.faces().kind("cylinder")[0]
    with pytest.raises(amalgam.FieldError) as e:
        b.section_stats(cyl)
    assert "not planar" in str(e.value)
    with pytest.raises(amalgam.FieldError):
        b.section_stats(b.edges()[0])
    with pytest.raises(amalgam.FieldError):
        b.section_stats(b.vertices()[0])
    with pytest.raises(amalgam.FieldError):
        b.section_stats("ab")
    with pytest.raises(amalgam.FieldError):
        b.section_stats(((0, 0, 0), (0, 0, 0)))
    with pytest.raises(amalgam.FieldError):
        b.section_stats(42)


def test_a_face_of_another_document_is_a_field_error(box40):
    d, other = holed_box()
    top = box40.bodies[0].faces().normal("+z").largest()
    with pytest.raises(amalgam.FieldError):
        other.section_stats(top)


def test_dw3_a_stale_face_raises_stale_entity_error(box40):
    b = box40.bodies[0]
    top = b.faces().normal("+z").largest()
    check_mid(b.section_stats(top, offset=-5))
    box40.apply(box_command(box40, length="5 mm", name="Other"))
    with pytest.raises(amalgam.StaleEntityError):
        b.section_stats(top, offset=-5)
    top = b.faces().normal("+z").largest()
    check_mid(b.section_stats(top, offset=-5))
