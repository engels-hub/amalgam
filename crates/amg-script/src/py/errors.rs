//! The Python exception hierarchy (S18 Design 10, note §8), mapped from [`ScriptError`].
//!
//! ```text
//! AmalgamError
//! ├── CommandError       a command was refused (the document is unchanged)
//! ├── FieldError         a value is not acceptable (`.field` names it)
//! ├── FeatureFailed      `recompute(strict=True)` found failing features (`.features`)
//! ├── RecomputeError     a recompute produced no result
//! ├── IoError            opening, saving, importing or exporting a file failed
//! ├── InspectError       a measurement or property computation failed
//! ├── NotFoundError      no body, parameter or feature with that name or id
//! ├── StaleEntityError   an entity handle outlived the document revision (SCR-09)
//! └── Cancelled          the operation was cancelled (not by Ctrl+C: that is KeyboardInterrupt)
//! ```
//!
//! Every instance has a `hint` attribute (a string or `None`).

use amg_core::Diagnostic;
use pyo3::create_exception;
use pyo3::exceptions::PyException;
use pyo3::prelude::*;

use crate::ScriptError;

create_exception!(
    amalgam,
    AmalgamError,
    PyException,
    "Base class of every error amalgam raises. `hint` says what to try, or is None."
);
create_exception!(
    amalgam,
    CommandError,
    AmalgamError,
    "A command was refused: unknown id, invalid expression, name in use, ... The document is unchanged."
);
create_exception!(
    amalgam,
    FieldError,
    AmalgamError,
    "A value is not acceptable. `field` names the argument or field."
);
create_exception!(
    amalgam,
    FeatureFailed,
    AmalgamError,
    "Features failed to compute. `features` lists {id, name, kind, messages} per failing feature."
);
create_exception!(
    amalgam,
    RecomputeError,
    AmalgamError,
    "A recompute produced no result (an internal error such as a panic in a feature)."
);
create_exception!(
    amalgam,
    IoError,
    AmalgamError,
    "Opening, saving, importing or exporting a file failed."
);
create_exception!(
    amalgam,
    InspectError,
    AmalgamError,
    "A measurement or physical-property computation failed."
);
create_exception!(
    amalgam,
    NotFoundError,
    AmalgamError,
    "No body, parameter or feature with that name or id."
);
create_exception!(
    amalgam,
    StaleEntityError,
    AmalgamError,
    "An entity handle is from an older document revision; select again."
);
create_exception!(
    amalgam,
    Cancelled,
    AmalgamError,
    "The operation was cancelled (Ctrl+C raises KeyboardInterrupt instead)."
);

/// Adds the exception types to the module.
pub(super) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();
    m.add("AmalgamError", py.get_type::<AmalgamError>())?;
    m.add("CommandError", py.get_type::<CommandError>())?;
    m.add("FieldError", py.get_type::<FieldError>())?;
    m.add("FeatureFailed", py.get_type::<FeatureFailed>())?;
    m.add("RecomputeError", py.get_type::<RecomputeError>())?;
    m.add("IoError", py.get_type::<IoError>())?;
    m.add("InspectError", py.get_type::<InspectError>())?;
    m.add("NotFoundError", py.get_type::<NotFoundError>())?;
    m.add("StaleEntityError", py.get_type::<StaleEntityError>())?;
    m.add("Cancelled", py.get_type::<Cancelled>())?;
    Ok(())
}

/// The Python exception for `e`, with its `hint` (and `field` for a [`ScriptError::Field`]).
pub(crate) fn to_pyerr(py: Python<'_>, e: &ScriptError) -> PyErr {
    let msg = e.user_message();
    let err = match e {
        ScriptError::Command(_) => CommandError::new_err(msg),
        ScriptError::Field { .. } => FieldError::new_err(msg),
        ScriptError::Recompute(_) => RecomputeError::new_err(msg),
        ScriptError::Format(_) | ScriptError::Io(_) | ScriptError::Export(_) => {
            IoError::new_err(msg)
        }
        ScriptError::Inspect(_) => InspectError::new_err(msg),
        ScriptError::NotFound { .. } => NotFoundError::new_err(msg),
        ScriptError::StaleEntity { .. } => StaleEntityError::new_err(msg),
        ScriptError::Cancelled => Cancelled::new_err(msg),
        _ => AmalgamError::new_err(msg),
    };
    let value = err.value(py);
    // Attribute assignment on a fresh exception instance cannot fail in practice; a failure
    // would only lose the extra attribute.
    let _ = value.setattr("hint", e.hint());
    if let ScriptError::Field { field, .. } = e {
        let _ = value.setattr("field", field.as_str());
    }
    err
}

/// [`to_pyerr`] for a plain message of one class, with `hint = None`.
pub(crate) fn not_found(py: Python<'_>, what: &'static str, name: impl Into<String>) -> PyErr {
    to_pyerr(
        py,
        &ScriptError::NotFound {
            what,
            name: name.into(),
        },
    )
}

/// A [`FieldError`] for `field`.
pub(crate) fn field(py: Python<'_>, field: &str, msg: impl Into<String>) -> PyErr {
    to_pyerr(
        py,
        &ScriptError::Field {
            field: field.to_owned(),
            msg: msg.into(),
        },
    )
}

/// Extension: `result.py_err(py)?` maps a [`ScriptError`] into its Python exception.
pub(crate) trait ScriptResultExt<T> {
    /// Maps the error.
    fn py_err(self, py: Python<'_>) -> PyResult<T>;
}

impl<T, E: Into<ScriptError>> ScriptResultExt<T> for Result<T, E> {
    fn py_err(self, py: Python<'_>) -> PyResult<T> {
        self.map_err(|e| to_pyerr(py, &e.into()))
    }
}
