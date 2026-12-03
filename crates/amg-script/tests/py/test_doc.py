"""SCR-01: the amalgam Python API (Document, params, timeline, raw commands, bodies,
export/properties, errors, GIL release and Ctrl+C)."""

import _thread
import json
import os
import signal
import subprocess
import sys
import textwrap
import threading
import time

import pytest

import amalgam
from conftest import (
    box_command,
    counter_command,
    needs_solids,
    needs_test_features,
    slow_command,
)

# ---- module ------------------------------------------------------------------------------


def test_version_and_api_level():
    assert isinstance(amalgam.__version__, str) and amalgam.__version__.count(".") == 2
    assert amalgam.api_level == 1


def test_registered_kinds_and_units():
    kinds = amalgam.registered_kinds()
    assert kinds == sorted(kinds)
    assert "sketch.sketch" in kinds and "io.import_mesh" in kinds
    assert {"mm", "deg", "in"} <= set(amalgam.units())


def test_exception_hierarchy():
    for name in [
        "CommandError",
        "FieldError",
        "FeatureFailed",
        "RecomputeError",
        "IoError",
        "InspectError",
        "NotFoundError",
        "StaleEntityError",
        "Cancelled",
    ]:
        cls = getattr(amalgam, name)
        assert issubclass(cls, amalgam.AmalgamError), name
        assert cls.__module__ == "amalgam"
    assert issubclass(amalgam.AmalgamError, Exception)


# ---- Document ----------------------------------------------------------------------------


def test_new_document(doc):
    assert doc.name == "test"
    assert doc.path is None
    assert not doc.can_undo and not doc.can_redo
    assert doc.undo_label is None
    assert len(doc.timeline) == 0 and len(doc.params) == 0
    assert isinstance(doc.root_component, int)
    assert "test" in repr(doc)
    assert amalgam.Document().name == "Untitled"


def test_rename_document_is_undoable(doc):
    doc.name = "bracket"
    assert doc.name == "bracket"
    assert doc.undo_label == "Design settings"
    assert doc.undo()
    assert doc.name == "test"


def test_revision_moves_on_edit_undo_and_redo(doc):
    r0 = doc.revision
    doc.params.add("a", "1 mm")
    r1 = doc.revision
    assert doc.undo()
    r2 = doc.revision
    assert doc.redo()
    assert r0 < r1 < r2 < doc.revision


def test_undo_redo(doc):
    doc.params.add("a", "1 mm")
    doc.params.add("b", "2 mm")
    assert doc.undo_label == "Add parameter"
    assert doc.undo() and "b" not in doc.params and "a" in doc.params
    assert doc.can_redo and doc.redo_label == "Add parameter"
    assert doc.redo() and "b" in doc.params
    assert doc.undo() and doc.undo() and not doc.undo()
    assert len(doc.params) == 0


def test_save_and_open_round_trip(doc, tmp_path):
    doc.params.add("w", "12.5 mm", comment="width")
    assert doc.modified
    path = doc.save(tmp_path / "a.amg")
    assert os.fspath(path) == os.fspath(tmp_path / "a.amg")
    assert doc.path == path and not doc.modified
    again = amalgam.open(path)
    assert again.name == "test"
    assert again.params["w"].value == pytest.approx(12.5)
    assert again.params["w"].comment == "width"
    assert again.path == path and not again.modified and again.warnings == []


def test_save_to_current_path(doc, tmp_path):
    doc.save(tmp_path / "b.amg")
    doc.params.add("x", "3 mm")
    assert doc.modified
    doc.save()
    assert not doc.modified
    assert "x" in amalgam.open(str(tmp_path / "b.amg")).params


def test_save_without_path_raises_field_error(doc):
    with pytest.raises(amalgam.FieldError) as e:
        doc.save()
    assert e.value.field == "path"


def test_open_missing_and_corrupt_files_raise_io_error(tmp_path):
    with pytest.raises(amalgam.IoError):
        amalgam.open(tmp_path / "missing.amg")
    bad = tmp_path / "bad.amg"
    bad.write_bytes(b"not a zip file")
    with pytest.raises(amalgam.IoError) as e:
        amalgam.Document.open(bad)
    assert str(e.value)


# ---- transactions ------------------------------------------------------------------------


def test_transaction_is_one_undo_entry(doc):
    before = doc.history()
    with doc.transaction("Setup") as d:
        assert d is doc
        doc.params.add("a", "1 mm")
        doc.params.add("b", "a * 2")
        # Edits are visible inside the block.
        assert doc.params["b"].value == pytest.approx(2.0)
        doc.params["a"].expression = "5 mm"
    history = doc.history()
    assert len(history) == len(before) + 1
    assert history[-1]["label"] == "Setup"
    assert [next(iter(c)) for c in history[-1]["commands"]] == [
        "AddParam",
        "AddParam",
        "SetParamExpr",
    ]
    assert doc.undo_label == "Setup"
    assert doc.undo()
    assert len(doc.params) == 0
    assert doc.redo() and doc.params["b"].value == pytest.approx(10.0)


def test_transaction_rolls_back_when_the_block_raises(doc):
    doc.params.add("keep", "1 mm")
    with pytest.raises(ZeroDivisionError):
        with doc.transaction():
            doc.params.add("a", "1 mm")
            doc.params.add("b", "2 mm")
            1 / 0
    assert doc.params.names() == ["keep"]
    assert not doc.can_redo
    assert doc.undo_label == "Add parameter"


def test_nested_transactions_flatten(doc):
    with doc.transaction("Outer"):
        doc.params.add("a", "1 mm")
        with doc.transaction("Inner") as inner:
            doc.params.add("b", "2 mm")
        doc.params.add("c", "3 mm")
    assert doc.undo_label == "Outer"
    assert len(doc.history()) == 1
    assert len(doc.history()[0]["commands"]) == 3


def test_undo_inside_a_transaction_is_refused(doc):
    doc.params.add("a", "1 mm")
    with doc.transaction():
        with pytest.raises(amalgam.AmalgamError, match="transaction"):
            doc.undo()
        with pytest.raises(amalgam.AmalgamError):
            doc.redo()


def test_transaction_label_and_empty_transaction(doc):
    t = doc.transaction("Nothing")
    assert t.label == "Nothing"
    with t:
        pass
    assert not doc.can_undo


# ---- raw commands ------------------------------------------------------------------------


def test_apply_add_param_round_trips_through_command_json(doc):
    cmd = {"AddParam": {"name": "w", "expr": "10 mm", "unit": "Millimetre", "comment": "c"}}
    created = doc.apply(cmd)
    assert created == [("param", doc.params["w"].id)]
    entry = doc.history()[-1]
    assert entry["label"] == "Add parameter"
    # The same JSON comes back out of the Command serde.
    assert entry["commands"] == [cmd]
    # ... and applying the returned JSON again gives the same parameter on a new document.
    other = amalgam.new("other")
    other.apply(json.dumps(entry["commands"][0]))
    assert other.params["w"].unit == "mm"
    assert other.history()[-1]["commands"] == [cmd]


def test_apply_list_is_atomic_and_one_entry(doc):
    cmds = [
        {"AddParam": {"name": "a", "expr": "1 mm", "unit": None, "comment": ""}},
        {"AddParam": {"name": "b", "expr": "a + 1 mm", "unit": None, "comment": ""}},
    ]
    created = doc.apply(cmds, label="Two")
    assert [k for k, _ in created] == ["param", "param"]
    assert doc.undo_label == "Two" and len(doc.history()) == 1
    bad = cmds[:1] + [{"AddParam": {"name": "a", "expr": "2 mm", "unit": None, "comment": ""}}]
    other = amalgam.new()
    with pytest.raises(amalgam.CommandError, match="already in use"):
        other.apply(bad)
    assert len(other.params) == 0 and not other.can_undo


def test_apply_unit_variant_and_empty_list(doc):
    assert doc.apply([]) == []
    # `RevertPositions` is a unit variant (a bare string); with nothing pending it is refused.
    with pytest.raises(amalgam.CommandError):
        doc.apply("RevertPositions")


def test_apply_rejects_malformed_commands(doc):
    with pytest.raises(amalgam.FieldError) as e:
        doc.apply({"NoSuchCommand": {}})
    assert e.value.field == "command"
    with pytest.raises(amalgam.FieldError):
        doc.apply({"AddParam": {"name": "x"}})
    with pytest.raises(TypeError):
        doc.apply(({"AddParam": {}},))
    with pytest.raises(ValueError):
        doc.apply({"AddParam": {"name": "x", "expr": float("nan")}})


def test_apply_refused_command_raises_command_error(doc):
    with pytest.raises(amalgam.CommandError, match="no such feature"):
        doc.apply({"DeleteFeatures": {"ids": [12345]}})
    assert not doc.can_undo


# ---- parameters --------------------------------------------------------------------------


def test_params_add_get_and_values_with_units(doc):
    w = doc.params.add("w", "1 in", unit="mm", comment="width")
    assert isinstance(w, amalgam.Param)
    assert w.name == "w" and w.kind == "user" and w.owner is None
    assert w.value == pytest.approx(25.4)
    assert w.unit == "mm"
    assert w.text == "25.4 mm"
    assert w.value_in("in") == pytest.approx(1.0)
    assert w.expression == "1 in"
    assert doc.params.get("w") == w and doc.params["w"] == w
    assert doc.params.get("nope") is None and doc.params.get("nope", 3) == 3
    a = doc.params.add("a", "30 deg")
    assert a.value == pytest.approx(0.5235987755982988)
    assert a.unit is None and a.text.endswith("rad")
    n = doc.params.add("n", 4)
    assert n.value == 4.0 and n.text == "4"


def test_params_number_expression_gets_the_unit(doc):
    p = doc.params.add("d", 12, unit="mm")
    assert p.expression == "12 mm"
    p.expression = 2.5
    assert p.expression == "2.5 mm" and p.value == pytest.approx(2.5)
    with pytest.raises(TypeError):
        p.expression = [1]


def test_params_set_rename_delete(doc):
    doc.params.add("w", "10 mm")
    doc.params.add("height", "w * 2")
    doc.params.set("w", "20 mm")
    assert doc.params["height"].value == pytest.approx(40.0)
    doc.params.rename("w", "width")
    assert "w" not in doc.params and doc.params["height"].expression == "width * 2"
    with pytest.raises(amalgam.CommandError):
        doc.params.delete("width")  # still used by height
    doc.params.delete("height")
    doc.params["width"].delete()
    assert len(doc.params) == 0


def test_params_container_protocol(doc):
    for i, name in enumerate(["a", "b", "c"]):
        doc.params.add(name, f"{i + 1} mm")
    assert len(doc.params) == 3
    assert [p.name for p in doc.params] == ["a", "b", "c"]
    assert doc.params.names() == ["a", "b", "c"]
    assert [p.name for p in doc.params.user()] == ["a", "b", "c"]
    assert "b" in doc.params and "z" not in doc.params
    with pytest.raises(KeyError):
        doc.params["z"]
    with pytest.raises(amalgam.NotFoundError):
        doc.params.set("z", "1 mm")
    assert "Params" in repr(doc.params) and "a" in repr(doc.params["a"])


def test_param_meta_and_rename_through_name(doc):
    p = doc.params.add("w", "10 mm")
    p.comment = "outer width"
    p.favorite = True
    p.name = "outer"
    assert (p.name, p.comment, p.favorite) == ("outer", "outer width", True)
    assert doc.undo_label == "Rename parameter"
    assert hash(p) == hash(doc.params["outer"])


def test_invalid_expression_raises_command_error_with_param_error_text(doc):
    p = doc.params.add("w", "10 mm")
    with pytest.raises(amalgam.CommandError) as e:
        p.expression = "10 mm +"
    text = str(e.value)
    assert text and "10 mm +" not in repr(p.expression)
    # The same text as the expression error of the command layer (ParamError::Expr).
    with pytest.raises(amalgam.CommandError) as e2:
        doc.apply({"SetParamExpr": {"id": p.id, "expr": "10 mm +"}})
    assert str(e2.value) == text
    assert p.expression == "10 mm" and p.value == pytest.approx(10.0)
    with pytest.raises(amalgam.CommandError, match="(?i)unknown|undefined|not defined"):
        doc.params.add("q", "nosuchname * 2")
    with pytest.raises(amalgam.CommandError, match="(?i)circular|cycle"):
        doc.params.add("u", "w")
        doc.params["w"].expression = "u"
    with pytest.raises(amalgam.FieldError) as e3:
        doc.params.add("v", "1", unit="furlong")
    assert e3.value.field == "unit"


def test_deleted_param_handle_raises_not_found(doc):
    p = doc.params.add("w", "10 mm")
    p.delete()
    with pytest.raises(amalgam.NotFoundError):
        p.value
    assert "deleted" in repr(p)


# ---- timeline ----------------------------------------------------------------------------


@needs_solids
def test_timeline_features_and_lookup(box_doc):
    tl = box_doc.timeline
    assert len(tl) == 1
    f = tl[0]
    assert isinstance(f, amalgam.Feature)
    assert (f.kind, f.name, f.index) == ("solid.box", "Box", 0)
    assert tl["Box"] == f and tl[-1] == f and tl.by_id(f.id) == f
    assert list(tl) == [f] and tl.features() == [f]
    with pytest.raises(IndexError):
        tl[5]
    with pytest.raises(KeyError):
        tl["nope"]
    with pytest.raises(amalgam.NotFoundError):
        tl.by_id(999999)
    assert f.data["kind"] == "solid.box"
    assert "Box" in repr(f) and "1 features" in repr(tl)


@needs_solids
def test_feature_model_params(box_doc):
    f = box_doc.timeline[0]
    model = f.params
    # The inline expressions of the box became model parameters owned by the feature.
    assert model and all(p.kind == "model" and p.owner == f for p in model)
    assert len(box_doc.params.user()) == 1


@needs_solids
def test_feature_rename_suppress_and_health(box_doc):
    f = box_doc.timeline[0]
    assert f.health == "ok" and f.messages == []
    f.name = "Base"
    assert f.name == "Base" and box_doc.timeline["Base"] == f
    f.name = None
    assert f.name == "solid.box"
    f.suppressed = True
    assert f.suppressed and f.health == "suppressed"
    assert len(box_doc.bodies) == 0
    box_doc.timeline.suppress(f, suppressed=False)
    assert not f.suppressed and len(box_doc.bodies) == 1


@needs_solids
def test_timeline_marker_move_and_delete(box_doc):
    box_doc.apply(box_command(box_doc, "5 mm", name="Second"))
    tl = box_doc.timeline
    first, second = tl[0], tl[1]
    assert tl.marker == 2
    tl.marker = 1
    assert second.rolled_back and not first.rolled_back
    assert second.health == "rolled_back" and len(box_doc.bodies) == 1
    tl.marker = 2
    tl.move(second, 0)
    assert [f.name for f in tl] == ["Second", "Box"]
    second.move(1)
    assert tl[1] == second
    tl.delete([second])
    assert len(tl) == 1
    with pytest.raises(amalgam.NotFoundError):
        second.name
    first.delete()
    assert len(tl) == 0
    # Its model parameters became user parameters; `w` is still there.
    assert "w" in box_doc.params


# ---- bodies ------------------------------------------------------------------------------


@needs_solids
def test_parameter_change_changes_body_volume(box_doc):
    body = box_doc.bodies[0]
    assert body.volume == pytest.approx(30 * 20 * 10, rel=1e-9)
    box_doc.params["w"].expression = "45 mm"
    report = box_doc.recompute()
    assert report["computed"] == 1 and not any(
        f["health"] == "error" for f in report["features"]
    )
    assert body.volume == pytest.approx(45 * 20 * 10, rel=1e-9)
    assert box_doc.undo()
    assert body.volume == pytest.approx(30 * 20 * 10, rel=1e-9)


@needs_solids
def test_body_properties(box_doc):
    body = box_doc.bodies[0]
    assert body.kind == "solid" and body.exists
    assert body.id == (box_doc.timeline[0].id, 0)
    assert body.feature == box_doc.timeline[0]
    assert body.area == pytest.approx(2 * (30 * 20 + 30 * 10 + 20 * 10), rel=1e-9)
    (lo, hi) = body.bbox
    assert lo == pytest.approx((0, 0, 0), abs=1e-6)
    assert hi == pytest.approx((30, 20, 10), abs=1e-6)
    assert body.centroid == pytest.approx((15, 10, 5), rel=1e-9)
    assert body.watertight is True and body.mass is None
    props = body.properties()
    assert props["kind"] == "solid" and props["volume_mm3"] == pytest.approx(6000)
    assert body == box_doc.bodies[0] and hash(body) == hash(box_doc.bodies[0])


@needs_solids
def test_body_name_and_visibility(box_doc):
    body = box_doc.bodies[0]
    assert body.name.startswith("Body ")
    body.name = "Plate"
    assert body.name == "Plate" and box_doc.bodies["Plate"] == body
    assert "Plate" in box_doc.bodies and box_doc.bodies.names() == ["Plate"]
    assert body.visible
    body.visible = False
    assert not body.visible
    # Hidden bodies are left out of a default export/properties call.
    with pytest.raises(amalgam.IoError):
        box_doc.export("unused.stl")
    assert box_doc.properties()["bodies"] == []
    assert box_doc.undo() and body.visible
    with pytest.raises(KeyError):
        box_doc.bodies["nope"]
    assert "Plate" in repr(body) and "Plate" in repr(box_doc.bodies)


@needs_solids
def test_bodies_container_and_removed_body(box_doc):
    box_doc.apply(box_command(box_doc, "5 mm", name="Second"))
    bodies = box_doc.bodies
    assert len(bodies) == 2 and len(list(bodies)) == 2 and len(bodies.all()) == 2
    second = bodies[-1]
    box_doc.timeline["Second"].delete()
    assert not second.exists
    with pytest.raises(amalgam.NotFoundError):
        second.kind
    with pytest.raises(amalgam.NotFoundError):
        second.volume


@needs_solids
def test_export_stl_and_3mf(box_doc, tmp_path):
    stl = box_doc.export(tmp_path / "box.stl")
    assert stl["format"] == "stl" and stl["bodies"] == 1
    assert stl["triangles"] == 12 and stl["bytes"] == 84 + 50 * 12
    assert (tmp_path / "box.stl").stat().st_size == stl["bytes"]
    three = box_doc.export(
        tmp_path / "box.out", format="3mf", bodies=[box_doc.bodies[0]], refinement="high"
    )
    assert three["format"] == "3mf" and three["triangles"] == 12
    with pytest.raises(amalgam.FieldError):
        box_doc.export(tmp_path / "x.stl", refinement="extreme")
    with pytest.raises(amalgam.FieldError):
        box_doc.export(tmp_path / "x.dat", format="dat")
    with pytest.raises(amalgam.NotFoundError):
        box_doc.export(tmp_path / "x.stl", bodies=["nope"])
    with pytest.raises(amalgam.IoError):
        box_doc.export(tmp_path / "x.unknownext")


@needs_solids
def test_document_properties(box_doc):
    box_doc.apply(box_command(box_doc, "5 mm", "5 mm", "5 mm", name="Cube"))
    rep = box_doc.properties()
    assert rep["schema"] == 1 and len(rep["bodies"]) == 2
    assert rep["total"]["volume_mm3"] == pytest.approx(6000 + 125)
    names = [b.name for b in box_doc.bodies]
    one = box_doc.properties(names[1])
    assert len(one["bodies"]) == 1 and one["bodies"][0]["volume_mm3"] == pytest.approx(125)
    with pytest.raises(amalgam.FieldError):
        box_doc.properties([names[0], box_doc.bodies[0]])


@needs_solids
def test_saved_cache_reopens_without_recompute(box_doc, tmp_path):
    box_doc.recompute()
    path = box_doc.save(tmp_path / "box.amg")
    again = amalgam.open(path)
    rep = again.recompute()
    assert rep["computed"] == 0 and rep["cached"] == 1
    assert again.bodies[0].volume == pytest.approx(6000)


# ---- recompute reports and failures --------------------------------------------------------


def test_recompute_report_of_empty_document(doc):
    rep = doc.recompute()
    assert rep["schema"] == 1 and rep["features"] == []
    assert rep["revision"] == doc.revision


@needs_test_features
def test_failing_feature_health_and_strict_recompute(doc):
    doc.apply(counter_command(doc, fail=True, name="Broken"))
    f = doc.timeline["Broken"]
    assert f.health == "error" and f.messages
    rep = doc.recompute()
    assert rep["features"][0]["health"] == "error"
    with pytest.raises(amalgam.FeatureFailed) as e:
        doc.recompute(strict=True)
    assert e.value.features[0]["name"] == "Broken"
    assert "Broken" in str(e.value)


# ---- GIL release and Ctrl+C --------------------------------------------------------------


@needs_test_features
def test_recompute_releases_the_gil(doc):
    doc.params.add("delay", "400")
    doc.apply(slow_command(doc))
    ticks = 0
    stop = threading.Event()

    def spin():
        nonlocal ticks
        while not stop.is_set():
            ticks += 1
            time.sleep(0.001)

    t = threading.Thread(target=spin)
    t.start()
    try:
        doc.recompute()
    finally:
        stop.set()
        t.join()
    # The other thread kept running while Rust worked for 400 ms.
    assert ticks > 50


@needs_test_features
def test_ctrl_c_interrupts_a_slow_recompute_within_200_ms(doc):
    doc.params.add("delay", "60000")
    doc.apply(slow_command(doc))
    fired = []

    def interrupt():
        fired.append(time.perf_counter())
        _thread.interrupt_main()  # what Ctrl+C's SIGINT handler does

    timer = threading.Timer(0.3, interrupt)
    timer.start()
    started = time.perf_counter()
    with pytest.raises(KeyboardInterrupt):
        doc.recompute()
    latency = time.perf_counter() - fired[0]
    assert time.perf_counter() - started < 5
    assert latency < 0.2, f"{latency * 1000:.0f} ms"
    # The document stays usable.
    doc.params["delay"].expression = "1"
    assert doc.recompute()["features"][0]["health"] == "ok"
    assert doc.timeline[0].health == "ok"


@needs_test_features
@pytest.mark.skipif(sys.platform != "win32", reason="CTRL_BREAK_EVENT is Windows only")
def test_console_ctrl_break_interrupts_a_child_process():
    """A real console control event to a child running a slow recompute. CTRL_BREAK is mapped
    to KeyboardInterrupt in the child (a new process group ignores CTRL_C)."""
    script = textwrap.dedent(
        """
        import signal, sys, time, amalgam
        sys.path.insert(0, sys.argv[1])
        from conftest import slow_command
        signal.signal(signal.SIGBREAK, signal.default_int_handler)
        doc = amalgam.new()
        doc.params.add("delay", "60000")
        doc.apply(slow_command(doc))
        print("ready", flush=True)
        try:
            doc.recompute()
            print("finished", flush=True)
        except KeyboardInterrupt:
            print("interrupted", flush=True)
        doc.params["delay"].expression = "1"
        print(doc.recompute()["features"][0]["health"], flush=True)
        """
    )
    child = subprocess.Popen(
        [sys.executable, "-c", script, os.path.dirname(__file__)],
        stdout=subprocess.PIPE,
        text=True,
        creationflags=subprocess.CREATE_NEW_PROCESS_GROUP,
    )
    try:
        assert child.stdout.readline().strip() == "ready"
        time.sleep(0.5)
        sent = time.perf_counter()
        os.kill(child.pid, signal.CTRL_BREAK_EVENT)
        line = child.stdout.readline().strip()
        latency = time.perf_counter() - sent
        assert line == "interrupted"
        assert latency < 0.2, f"{latency * 1000:.0f} ms"
        assert child.stdout.readline().strip() == "ok"
        assert child.wait(timeout=30) == 0
    finally:
        if child.poll() is None:
            child.kill()
