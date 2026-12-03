"""Amalgam's Python API (S18).

Open or create a design, edit its parameters and timeline, apply raw commands, read the
evaluated bodies and export them::

    import amalgam

    doc = amalgam.new("plate")
    w = doc.params.add("w", "40 mm")
    with doc.transaction("Resize"):
        w.expression = "50 mm"
    doc.save("plate.amg")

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
    Document,
    Feature,
    FeatureFailed,
    FieldError,
    InspectError,
    IoError,
    NotFoundError,
    Param,
    Params,
    RecomputeError,
    StaleEntityError,
    Timeline,
    Transaction,
    __version__,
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
    "Document",
    "Feature",
    "FeatureFailed",
    "FieldError",
    "InspectError",
    "IoError",
    "NotFoundError",
    "Param",
    "Params",
    "RecomputeError",
    "StaleEntityError",
    "Timeline",
    "Transaction",
    "__version__",
    "api_level",
    "new",
    "open",
    "registered_kinds",
    "units",
]
