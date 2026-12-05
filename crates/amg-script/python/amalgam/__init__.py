"""Amalgam's Python API (S18).

Open or create a design, edit its parameters and timeline, apply raw commands, read the
evaluated bodies and export them::

    import amalgam

    doc = amalgam.new("plate")
    w = doc.params.add("w", "40 mm")
    with doc.transaction("Resize"):
        w.expression = "50 mm"
    doc.save("plate.amg")

Selectors pick faces, edges and vertices of the evaluated bodies::

    top = doc.bodies[0].faces().normal("+z").largest()
    holes = doc.bodies[0].faces().kind("cylinder").radius(2.5)
    ref = top.to_ref()          # persistent reference for a feature field

Sketches are edited in blocks; each block is one undo entry::

    d = doc.params.add("d", "8 mm")
    s = doc.sketches.add("xy")
    with s.edit() as e:
        r = e.center_rectangle((0, 0), 40, 20)
        e.constraint("fix", r.center)
        e.dimension(r.lines[0], "40 mm")
        e.dimension(r.lines[1], "20 mm")
        c = e.circle(r.center, 4)
        e.dimension(c, d)       # a diameter driven by the parameter d
    [p.area for p in s.profiles]

Features are added with the fields of their dialogs; omitted fields keep the defaults::

    ext = doc.features.solid.extrude(profiles=s, distance=30)   # == add("solid.extrude", ...)
    ext.edit(distance="d * 2", operation="join")
    ext.values                  # {"profiles": [...], "distance": "d * 2", ...}
    doc.features.schema("solid.extrude")

Conventions:

- Floats are internal units: mm, mm², mm³, radians, grams, seconds. Strings are expressions
  with explicit units (``"30 mm"``, ``"w / 2"``).
- Every edit is a command and one undo entry; ``with doc.transaction(label):`` makes one
  entry of a block (and undoes the block if it raises).
- Reads of evaluated state (bodies, feature health) recompute first, so they never see stale
  geometry. Long operations release the GIL and stop on Ctrl+C with ``KeyboardInterrupt``;
  the document stays usable.
- Errors derive from :class:`AmalgamError`.
- Raw commands use the externally tagged JSON of the app's ``Command`` type
  (``{"AddParam": {...}}``), the same form ``Document.history()`` returns.
"""

from amalgam._native import (
    API_LEVEL,
    AmalgamError,
    Bodies,
    Body,
    Cancelled,
    CommandError,
    Dimension,
    Document,
    Edge,
    Entity,
    Face,
    FaceGroup,
    Feature,
    FeatureCreator,
    FeatureFailed,
    Features,
    FieldError,
    InspectError,
    IoError,
    NotFoundError,
    Param,
    Params,
    Profile,
    RecomputeError,
    Selection,
    Sketch,
    SketchConstraint,
    SketchEdit,
    SketchEntity,
    SketchError,
    Sketches,
    SketchShape,
    StaleEntityError,
    Timeline,
    Transaction,
    Vertex,
    __version__,
    measure,
    registered_kinds,
    units,
)

#: Bumped on any breaking change of the Python API; scripts may check it.
api_level: int = API_LEVEL


def new(name: str = "Untitled") -> Document:
    """A new, empty design called ``name``."""
    return Document(name)


def open(path) -> Document:  # noqa: A001 - mirrors the app's File > Open
    """Opens a ``.amg`` file (``str`` or ``os.PathLike``)."""
    return Document.open(path)


__all__ = [
    "AmalgamError",
    "Bodies",
    "Body",
    "Cancelled",
    "CommandError",
    "Dimension",
    "Document",
    "Edge",
    "Entity",
    "Face",
    "FaceGroup",
    "Feature",
    "FeatureCreator",
    "FeatureFailed",
    "Features",
    "FieldError",
    "InspectError",
    "IoError",
    "NotFoundError",
    "Param",
    "Params",
    "Profile",
    "RecomputeError",
    "Selection",
    "Sketch",
    "SketchConstraint",
    "SketchEdit",
    "SketchEntity",
    "SketchError",
    "Sketches",
    "SketchShape",
    "StaleEntityError",
    "Timeline",
    "Transaction",
    "Vertex",
    "__version__",
    "api_level",
    "measure",
    "new",
    "open",
    "registered_kinds",
    "units",
]
