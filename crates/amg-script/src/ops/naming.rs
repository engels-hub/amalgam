//! A feature's resolutions and the scripted Accept match (naming note §7, S18 SCR-09).

use std::sync::Arc;

use amg_doc::{Command, EntityRef, FeatureBox, FeatureId, MatchQuality, ResolutionRecord, TopoRef};
use amg_jobs::CancelToken;
use serde_json::Value;

use crate::ScriptError;
use crate::host::ScriptDoc;

fn feature_not_found(feature: FeatureId) -> ScriptError {
    ScriptError::NotFound {
        what: "feature",
        name: format!("#{}", feature.0),
    }
}

/// The references `feature` resolved in the last recompute, in call order (the records of
/// `NodeEval::resolutions`), recomputing first if the design changed. Empty for a feature
/// that resolves nothing, is suppressed or rolled back.
///
/// # Errors
/// [`ScriptError::NotFound`] if there is no such feature; [`ScriptError::Cancelled`].
pub fn resolutions(
    doc: &mut ScriptDoc,
    feature: FeatureId,
    cancel: &CancelToken,
) -> Result<Arc<[ResolutionRecord]>, ScriptError> {
    if !doc.document().design().timeline().contains(feature) {
        return Err(feature_not_found(feature));
    }
    let eval = doc.evaluated(cancel)?;
    Ok(eval
        .node(feature)
        .map_or_else(|| Arc::from(Vec::new()), |n| Arc::clone(&n.resolutions)))
}

/// True if Accept match re-anchors this record: it resolved (to one entity) with a warning or
/// a quality other than `Exact`, and its current reference differs from the stored one.
fn acceptable(rec: &ResolutionRecord) -> Option<&EntityRef> {
    let Ok(resolved) = &rec.result else {
        return None;
    };
    let [x] = resolved.as_slice() else {
        return None;
    };
    let [current] = rec.current.as_slice() else {
        return None;
    };
    let warned = x.warning.is_some() || x.quality != MatchQuality::Exact;
    (warned && *current != rec.r).then_some(current)
}

/// Replaces, in feature data `v`, every stored reference equal to a record's `r` by its
/// current reference. Returns the number of replacements.
fn replace(v: &mut Value, accepted: &[(&EntityRef, &EntityRef)]) -> usize {
    if let Value::Object(m) = v
        && (m.contains_key("name") || m.len() == 1)
    {
        if let Ok(t) = serde_json::from_value::<TopoRef>(v.clone()) {
            for (old, new) in accepted {
                if let (EntityRef::Topo(o), EntityRef::Topo(n)) = (old, new)
                    && *o == t
                    && let Ok(nv) = serde_json::to_value(n)
                {
                    *v = nv;
                    return 1;
                }
            }
            return 0;
        }
        if let Ok(e) = serde_json::from_value::<EntityRef>(v.clone())
            && !matches!(e, EntityRef::Topo(_))
        {
            for (old, new) in accepted {
                if **old == e
                    && let Ok(nv) = serde_json::to_value(new)
                {
                    *v = nv;
                    return 1;
                }
            }
            return 0;
        }
    }
    match v {
        Value::Object(m) => m.values_mut().map(|x| replace(x, accepted)).sum(),
        Value::Array(a) => a.iter_mut().map(|x| replace(x, accepted)).sum(),
        _ => 0,
    }
}

/// Accept match for every warned reference of `feature` (naming note §7): one undoable
/// `EditFeature` replaces each stored reference whose resolution carried a warning (or was
/// not `Exact`) by the reference to the entity it resolved to, at the feature's input state,
/// keeping its selection key. Returns the number of references re-anchored; 0 (and no edit)
/// if none needs it. Errors and ambiguities are not touched (they need a re-pick).
///
/// # Errors
/// [`ScriptError::NotFound`] if there is no such feature; [`ScriptError::Command`] if the
/// edit is refused; [`ScriptError::Field`] if the feature data does not round-trip.
pub fn accept_matches(
    doc: &mut ScriptDoc,
    feature: FeatureId,
    cancel: &CancelToken,
) -> Result<usize, ScriptError> {
    let records = resolutions(doc, feature, cancel)?;
    let accepted: Vec<(&EntityRef, &EntityRef)> = records
        .iter()
        .filter_map(|r| acceptable(r).map(|c| (&r.r, c)))
        .collect();
    if accepted.is_empty() {
        return Ok(0);
    }
    let (_, node) = doc
        .document()
        .design()
        .timeline()
        .node(feature)
        .ok_or_else(|| feature_not_found(feature))?;
    let bad = |e: serde_json::Error| ScriptError::Field {
        field: "feature".to_owned(),
        msg: format!("the feature data does not round-trip: {e}"),
    };
    let mut data = serde_json::to_value(&node.feature).map_err(bad)?;
    let n = replace(&mut data, &accepted);
    if n == 0 {
        return Ok(0);
    }
    let new: FeatureBox = serde_json::from_value(data).map_err(bad)?;
    doc.apply(
        "Accept match",
        vec![Command::EditFeature {
            id: feature,
            feature: new,
        }],
    )?;
    Ok(n)
}
