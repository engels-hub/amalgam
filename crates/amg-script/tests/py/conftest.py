"""Fixtures of the amalgam pytest suite (S18 SCR-01).

Run against an installed module (the wheel, or ``maturin develop``):

    python -m pytest crates/amg-script/tests/py

Tests that need OCCT solids skip when ``solid.box`` is not registered; tests that need the
amg-doc test features (``test.slow``, ``test.counter``) skip unless the module was built with
the ``test-features`` cargo feature (never in a released wheel).
"""

import pytest

import amalgam


def has_kind(kind: str) -> bool:
    return kind in amalgam.registered_kinds()


needs_solids = pytest.mark.skipif(
    not has_kind("solid.box"), reason="module built without the solid features"
)
needs_test_features = pytest.mark.skipif(
    not has_kind("test.slow"), reason="module built without the test-features cargo feature"
)


def inline(src: str) -> dict:
    """An inline expression field (``Expr::Inline``)."""
    return {"Inline": src}


def add_feature(doc, kind: str, data: dict, name=None, at=None) -> dict:
    """A raw ``AddFeature`` command in the root component."""
    return {
        "AddFeature": {
            "at": at,
            "feature": {"kind": kind, "v": 1, "data": data},
            "context": doc.root_component,
            "name": name,
        }
    }


def box_command(doc, length="w", width="20 mm", height="10 mm", name="Box") -> dict:
    """``solid.box`` on the XY origin plane with a corner at the origin."""
    return add_feature(
        doc,
        "solid.box",
        {
            "frame": {
                "plane": {"Origin": "XYPlane"},
                "u": inline("0 mm"),
                "v": inline("0 mm"),
                "angle": inline("0 deg"),
            },
            "size": [inline(length), inline(width), inline(height)],
            "centered": False,
            "target": {"op": "NewBody", "participants": []},
        },
        name=name,
    )


def slow_command(doc, ms="delay", tag=0, name="Slow") -> dict:
    """``test.slow``: sleeps ``ms`` (an expression, default the parameter ``delay``)
    milliseconds in 1 ms cancellable slices."""
    return add_feature(
        doc, "test.slow", {"ms": inline(ms), "tag": tag, "panic": False}, name=name
    )


def counter_command(doc, fail=False, value=1, name="Counter") -> dict:
    """``test.counter`` without inputs; with ``fail`` it errors."""
    return add_feature(
        doc, "test.counter", {"deps": [], "value": value, "fail": fail}, name=name
    )


@pytest.fixture
def doc():
    return amalgam.new("test")


@pytest.fixture
def box_doc():
    """A design with ``w = 30 mm`` and one 30 x 20 x 10 mm solid box called "Box"."""
    if not has_kind("solid.box"):
        pytest.skip("module built without the solid features")
    d = amalgam.new("box")
    d.params.add("w", "30 mm")
    d.apply(box_command(d))
    return d
