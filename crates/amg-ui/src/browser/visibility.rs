//! `ui.visibility`: browser visibility of things S01 has no visibility field for (sketches,
//! construction geometry, the origin).
//!
//! One `ExtRecord` per design, kind [`VISIBILITY_KIND`], `data = {"hidden": [node keys]}`
//! (sorted, unique). Written through `AddExt` (first hidden item) / `SetExt` (later; `None`
//! once nothing is hidden), so it is undoable and saved with the document. The overlay
//! renderers (RND-07, UI-09) skip hidden sketches and construction geometry through
//! [`is_hidden`].
//!
//! The origin (CON-05) has a folder eye ([`ORIGIN_KEY`]) and one eye per item
//! ([`origin_item_key`]). As in Fusion the point and the axes are shown by default and the
//! planes are not, so a shown plane is recorded in `data.shown` (additive field, absent in
//! older records and not written while empty) and a hidden point or axis in `data.hidden`;
//! see [`origin_item_visible`].

use std::collections::BTreeSet;

use amg_doc::{Command, ConstructionId, Design, ExtKey, ExtRecord, OriginItem, SketchId};
use serde::{Deserialize, Serialize};

/// Extension kind of the record.
pub const VISIBILITY_KIND: &str = "ui.visibility";
/// Schema version of the record's `data`.
pub const VISIBILITY_VERSION: u32 = 1;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Data {
    hidden: BTreeSet<String>,
    /// Items hidden by default that are shown (the origin planes; CON-05).
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    shown: BTreeSet<String>,
}

/// Key of the design's visibility record, if it has one.
pub fn visibility_key(design: &Design) -> Option<ExtKey> {
    design
        .exts()
        .find(|(k, _)| k.kind == VISIBILITY_KIND)
        .map(|(k, _)| k.clone())
}

fn data(design: &Design) -> Data {
    visibility_key(design)
        .and_then(|key| design.ext(&key))
        .and_then(|r| serde_json::from_value::<Data>(r.data.clone()).ok())
        .unwrap_or_default()
}

/// The command that writes `new` (`None` if it equals `before`).
fn write_command(design: &Design, before: &Data, new: Data) -> Option<Command> {
    if new == *before {
        return None;
    }
    let key = visibility_key(design);
    if new.hidden.is_empty() && new.shown.is_empty() {
        return key.map(|key| Command::SetExt { key, record: None });
    }
    let record = ExtRecord {
        kind: VISIBILITY_KIND.to_owned(),
        version: VISIBILITY_VERSION,
        data: serde_json::to_value(new).ok()?,
        blobs: Vec::new(),
    };
    Some(match key {
        Some(key) => Command::SetExt {
            key,
            record: Some(record),
        },
        None => Command::AddExt { record },
    })
}

/// The hidden item keys (`"sketch/<feature>"`, `"construction/<feature>"`, `"origin"`).
pub fn hidden(design: &Design) -> BTreeSet<String> {
    data(design).hidden
}

/// The shown item keys of things hidden by default (the origin planes, `"origin/xy"`; CON-05).
pub fn shown(design: &Design) -> BTreeSet<String> {
    data(design).shown
}

/// The visibility key of a sketch.
pub fn sketch_key(s: SketchId) -> String {
    format!("sketch/{}", s.0.0)
}

/// The visibility key of construction geometry.
pub fn construction_key(c: ConstructionId) -> String {
    format!("construction/{}", c.0.0)
}

/// The visibility key of the origin.
pub const ORIGIN_KEY: &str = "origin";

/// The visibility key (and browser row key) of an origin item: `"origin/o"`, `"origin/x"`,
/// `"origin/xy"`, … (CON-05).
pub fn origin_item_key(o: OriginItem) -> &'static str {
    match o {
        OriginItem::Point => "origin/o",
        OriginItem::XAxis => "origin/x",
        OriginItem::YAxis => "origin/y",
        OriginItem::ZAxis => "origin/z",
        OriginItem::XYPlane => "origin/xy",
        OriginItem::XZPlane => "origin/xz",
        OriginItem::YZPlane => "origin/yz",
    }
}

/// The origin item of a key from [`origin_item_key`].
pub fn origin_item_of_key(key: &str) -> Option<OriginItem> {
    OriginItem::ALL
        .into_iter()
        .find(|o| origin_item_key(*o) == key)
}

/// Whether the item's own eye is on: the point and the axes unless hidden, the planes only
/// when shown (Fusion's default). The Origin folder eye is not included.
pub fn origin_item_eye(hidden: &BTreeSet<String>, shown: &BTreeSet<String>, o: OriginItem) -> bool {
    let key = origin_item_key(o);
    if o.is_plane() {
        shown.contains(key)
    } else {
        !hidden.contains(key)
    }
}

/// Whether origin item `o` is drawn and pickable: the Origin folder eye and the item's own eye
/// are both on.
pub fn origin_item_visible(
    hidden: &BTreeSet<String>,
    shown: &BTreeSet<String>,
    o: OriginItem,
) -> bool {
    !hidden.contains(ORIGIN_KEY) && origin_item_eye(hidden, shown, o)
}

/// The command that turns the eye of origin item `o` on or off (`None` if nothing changes).
pub fn set_origin_item_command(design: &Design, o: OriginItem, visible: bool) -> Option<Command> {
    let before = data(design);
    let mut new = before.clone();
    let key = origin_item_key(o).to_owned();
    if o.is_plane() {
        if visible {
            new.shown.insert(key);
        } else {
            new.shown.remove(&key);
        }
    } else if visible {
        new.hidden.remove(&key);
    } else {
        new.hidden.insert(key);
    }
    write_command(design, &before, new)
}

/// Whether the item with visibility key `item` is hidden.
pub fn is_hidden(design: &Design, item: &str) -> bool {
    hidden(design).contains(item)
}

/// The command that shows or hides `items` (`None` if nothing changes).
pub fn set_hidden_command(design: &Design, items: &[String], hide: bool) -> Option<Command> {
    let before = data(design);
    let mut new = before.clone();
    for i in items {
        if hide {
            new.hidden.insert(i.clone());
        } else {
            new.hidden.remove(i);
        }
    }
    write_command(design, &before, new)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "test code")]
    use super::*;
    use amg_doc::{Document, FeatureId};

    #[test]
    fn hide_show_round_trip_adds_sets_and_removes_the_record() {
        let mut doc = Document::new("v");
        let s = sketch_key(SketchId(FeatureId(7)));
        let c = construction_key(ConstructionId(FeatureId(9)));
        let cmd = set_hidden_command(doc.design(), std::slice::from_ref(&s), true).unwrap();
        assert!(matches!(cmd, Command::AddExt { .. }));
        doc.apply(cmd).unwrap();
        assert!(is_hidden(doc.design(), &s));
        assert!(set_hidden_command(doc.design(), std::slice::from_ref(&s), true).is_none());
        let cmd = set_hidden_command(doc.design(), std::slice::from_ref(&c), true).unwrap();
        assert!(matches!(
            cmd,
            Command::SetExt {
                record: Some(_),
                ..
            }
        ));
        doc.apply(cmd).unwrap();
        assert_eq!(hidden(doc.design()).len(), 2);
        let cmd = set_hidden_command(doc.design(), &[s.clone(), c.clone()], false).unwrap();
        assert!(matches!(cmd, Command::SetExt { record: None, .. }));
        doc.apply(cmd).unwrap();
        assert!(visibility_key(doc.design()).is_none());
        assert!(!is_hidden(doc.design(), &s));
    }

    fn visible(doc: &Document, o: OriginItem) -> bool {
        origin_item_visible(&hidden(doc.design()), &shown(doc.design()), o)
    }

    #[test]
    fn origin_defaults_are_fusions_and_the_folder_eye_hides_everything() {
        let mut doc = Document::new("v");
        for o in OriginItem::ALL {
            assert_eq!(visible(&doc, o), !o.is_plane(), "{o:?} by default");
            assert_eq!(origin_item_of_key(origin_item_key(o)), Some(o));
        }
        // A plane's eye on is recorded as shown, an axis's eye off as hidden.
        let cmd = set_origin_item_command(doc.design(), OriginItem::XYPlane, true).unwrap();
        doc.apply(cmd).unwrap();
        assert!(visible(&doc, OriginItem::XYPlane));
        assert!(set_origin_item_command(doc.design(), OriginItem::XYPlane, true).is_none());
        let cmd = set_origin_item_command(doc.design(), OriginItem::YAxis, false).unwrap();
        doc.apply(cmd).unwrap();
        assert!(!visible(&doc, OriginItem::YAxis));
        // The folder eye hides all of it and keeps the items' own eyes.
        let cmd = set_hidden_command(doc.design(), &[ORIGIN_KEY.to_owned()], true).unwrap();
        doc.apply(cmd).unwrap();
        assert!(OriginItem::ALL.iter().all(|o| !visible(&doc, *o)));
        let cmd = set_hidden_command(doc.design(), &[ORIGIN_KEY.to_owned()], false).unwrap();
        doc.apply(cmd).unwrap();
        assert!(visible(&doc, OriginItem::XYPlane) && !visible(&doc, OriginItem::YAxis));
        // Back to the defaults: the record goes away.
        for (o, v) in [(OriginItem::XYPlane, false), (OriginItem::YAxis, true)] {
            let cmd = set_origin_item_command(doc.design(), o, v).unwrap();
            doc.apply(cmd).unwrap();
        }
        assert!(visibility_key(doc.design()).is_none());
    }

    #[test]
    fn records_without_shown_read_and_write_as_before() {
        let old: Data = serde_json::from_str(r#"{"hidden":["origin","sketch/3"]}"#).unwrap();
        assert!(old.shown.is_empty() && old.hidden.len() == 2);
        // Nothing shown: the field is not written, so the record is the same as before.
        let json = serde_json::to_string(&old).unwrap();
        assert_eq!(json, r#"{"hidden":["origin","sketch/3"]}"#);
    }
}
