//! Additive-manufacturing features (S16, lane AM): the print-setup extension record.
//!
//! A design holds any number of print setups as extension records `am.print_setup`
//! (`ExtKey { kind, id }`). The record is one JSON document, [`PrintSetup`]; its only mutation
//! path is whole-record replace through `Command::SetExt` ([`PrintSetup::command`]), so
//! undo/redo restores equal records. Setup creation uses `Command::AddExt`
//! ([`PrintSetup::add_command`]).
//!
//! `amg-doc` has no extension-registration table yet, so the version check and the migration
//! hook ([`migrate_print_setup`]) are applied by [`PrintSetup::from_record`] itself.
//!
//! Record v2 (AM-04) adds the cosmetic face groups of each item ([`PlateItem::cosmetic`]):
//! faces whose finish matters, kept free of support by the orientation search. A v1 record
//! migrates to v2 on load with no cosmetic groups ([`migrate_print_setup`]). Resolving
//! items to meshes and the hand-off glue (`resolve_plate`, `handoff_plate`) belong to AM-06.
//!
//! Call [`link`] from a binary or test so the module is linked in (registry convention).

use amg_am::AmError;
use amg_am::machine::Machine;
use amg_am::overhang::AnalysisSettings;
use amg_am::place::Placement;
use amg_doc::{BodyId, Command, Design, ExtKey, ExtRecord};
use amg_mesh::{FaceId, IndexedMesh};

use crate::mesh::{MeshEntityRef, resolve_group};
use serde::{Deserialize, Serialize};

/// Extension kind of a print setup.
pub const PRINT_SETUP_KIND: &str = "am.print_setup";
/// Current record version (2 since AM-04: cosmetic face groups per item).
pub const PRINT_SETUP_VERSION: u32 = 2;

/// Forces this module to be linked (registry `link()` convention).
pub fn link() {}

/// Id of a plate within a setup, allocated from `next_plate_id`, never reused.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct PlateId(pub u32);

/// Id of an item within a setup, allocated from `next_item_id`, never reused.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ItemId(pub u32);

/// A body placed on a plate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlateItem {
    /// Item id.
    pub id: ItemId,
    /// The body.
    pub body: BodyId,
    /// Where it sits.
    pub placement: Placement,
    /// Filament slot (multi-material), if assigned.
    pub filament: Option<u8>,
    /// Cosmetic face groups of the body (record v2, AM-04): the orientation search keeps
    /// support off them. Resolved by group id, else by fingerprint ([`resolve_cosmetic`]).
    #[serde(default)]
    pub cosmetic: Vec<MeshEntityRef>,
}

/// One build plate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Plate {
    /// Plate id.
    pub id: PlateId,
    /// Display name.
    pub name: String,
    /// Items in insertion order.
    pub items: Vec<PlateItem>,
}

/// A print setup: machine snapshot, analysis settings and plates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PrintSetup {
    /// Display name.
    pub name: String,
    /// Snapshot of the machine at setup creation (the library may change later).
    pub machine: Machine,
    /// Overhang-analysis settings.
    pub settings: AnalysisSettings,
    /// Plates (at least one).
    pub plates: Vec<Plate>,
    /// The plate shown.
    pub active_plate: PlateId,
    /// Next plate id.
    pub next_plate_id: u32,
    /// Next item id.
    pub next_item_id: u32,
}

/// Errors of the print-setup record.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum AmFeatureError {
    /// The record does not decode.
    #[error("print setup record is invalid: {0}")]
    Decode(String),
    /// The record is newer than this build supports.
    #[error("print setup v{0} is newer than supported")]
    TooNew(u32),
    /// A machine or other AM error.
    #[error(transparent)]
    Am(#[from] AmError),
}

impl PrintSetup {
    /// A setup on `machine` with one empty plate named "Plate 1".
    pub fn new(name: &str, machine: Machine) -> Self {
        let settings = AnalysisSettings::for_machine(&machine);
        PrintSetup {
            name: name.to_owned(),
            machine,
            settings,
            plates: vec![Plate {
                id: PlateId(1),
                name: "Plate 1".to_owned(),
                items: Vec::new(),
            }],
            active_plate: PlateId(1),
            next_plate_id: 2,
            next_item_id: 1,
        }
    }

    /// Adds `body` to `plate` (the active plate if `plate` does not exist) and returns the new
    /// item's id.
    pub fn add_body(&mut self, plate: PlateId, body: BodyId, placement: Placement) -> ItemId {
        let id = ItemId(self.next_item_id);
        self.next_item_id += 1;
        let idx = self
            .plates
            .iter()
            .position(|p| p.id == plate)
            .or_else(|| self.plates.iter().position(|p| p.id == self.active_plate))
            .unwrap_or(0);
        if let Some(p) = self.plates.get_mut(idx) {
            p.items.push(PlateItem {
                id,
                body,
                placement,
                filament: None,
                cosmetic: Vec::new(),
            });
        }
        id
    }

    /// Removes an item; returns whether it existed. Ids are not reused.
    pub fn remove_item(&mut self, id: ItemId) -> bool {
        for p in &mut self.plates {
            if let Some(i) = p.items.iter().position(|it| it.id == id) {
                p.items.remove(i);
                return true;
            }
        }
        false
    }

    /// Mutable access to an item.
    pub fn item_mut(&mut self, id: ItemId) -> Option<&mut PlateItem> {
        self.plates
            .iter_mut()
            .flat_map(|p| p.items.iter_mut())
            .find(|it| it.id == id)
    }

    /// Moves item `id` to the end of plate `to`, keeping its id and data (AM-05: arrange
    /// overflow). False if the item or the plate does not exist; true (and no change) if the
    /// item is already on `to`.
    pub fn move_item(&mut self, id: ItemId, to: PlateId) -> bool {
        let Some(dst) = self.plates.iter().position(|p| p.id == to) else {
            return false;
        };
        let Some((src, i)) = self
            .plates
            .iter()
            .enumerate()
            .find_map(|(pi, p)| p.items.iter().position(|it| it.id == id).map(|i| (pi, i)))
        else {
            return false;
        };
        if src != dst {
            let it = self.plates[src].items.remove(i);
            self.plates[dst].items.push(it);
        }
        true
    }

    /// Adds an empty plate and returns its id.
    pub fn add_plate(&mut self, name: &str) -> PlateId {
        let id = PlateId(self.next_plate_id);
        self.next_plate_id += 1;
        self.plates.push(Plate {
            id,
            name: name.to_owned(),
            items: Vec::new(),
        });
        id
    }

    /// The record (deterministic JSON: struct order, sorted maps).
    pub fn to_record(&self) -> ExtRecord {
        ExtRecord {
            kind: PRINT_SETUP_KIND.to_owned(),
            version: PRINT_SETUP_VERSION,
            // Plain data with finite numbers; the fallback only guards a broken Machine.
            data: serde_json::to_value(self).unwrap_or(serde_json::Value::Null),
            blobs: Vec::new(),
        }
    }

    /// Decodes a record. Version 0 and other malformed records give `Decode`, versions above
    /// [`PRINT_SETUP_VERSION`] give `TooNew`; older supported versions are migrated first.
    pub fn from_record(r: &ExtRecord) -> Result<Self, AmFeatureError> {
        if r.kind != PRINT_SETUP_KIND {
            return Err(AmFeatureError::Decode(format!(
                "record kind `{}` is not `{PRINT_SETUP_KIND}`",
                r.kind
            )));
        }
        if r.version > PRINT_SETUP_VERSION {
            return Err(AmFeatureError::TooNew(r.version));
        }
        if r.version == 0 {
            return Err(AmFeatureError::Decode("version 0 never existed".to_owned()));
        }
        let data = if r.version < PRINT_SETUP_VERSION {
            migrate_print_setup(r.version, r.data.clone())
                .map_err(|e| AmFeatureError::Decode(e.to_string()))?
        } else {
            r.data.clone()
        };
        let s: PrintSetup =
            serde_json::from_value(data).map_err(|e| AmFeatureError::Decode(e.to_string()))?;
        s.check()?;
        Ok(s)
    }

    fn check(&self) -> Result<(), AmFeatureError> {
        let bad = |m: &str| Err(AmFeatureError::Decode(m.to_owned()));
        if self.plates.is_empty() {
            return bad("a setup needs at least one plate");
        }
        if !self.plates.iter().any(|p| p.id == self.active_plate) {
            return bad("active_plate is not a plate of the setup");
        }
        let mut seen = std::collections::BTreeSet::new();
        for p in &self.plates {
            if p.id.0 >= self.next_plate_id {
                return bad("plate id is not below next_plate_id");
            }
            for it in &p.items {
                if it.id.0 >= self.next_item_id || !seen.insert(it.id) {
                    return bad("item id is duplicated or not below next_item_id");
                }
            }
        }
        let mut ids: Vec<_> = self.plates.iter().map(|p| p.id).collect();
        ids.sort();
        ids.dedup();
        if ids.len() != self.plates.len() {
            return bad("duplicate plate id");
        }
        self.machine.validate()?;
        Ok(())
    }

    /// The one mutation path: replace the whole record under `key`.
    pub fn command(&self, key: ExtKey) -> Command {
        Command::SetExt {
            key,
            record: Some(self.to_record()),
        }
    }

    /// Creates this setup as a new record; the key is the design's [`next_setup_key`].
    pub fn add_command(&self) -> Command {
        Command::AddExt {
            record: self.to_record(),
        }
    }
}

/// Deletes the setup under `key`.
pub fn delete_setup_command(key: ExtKey) -> Command {
    Command::SetExt { key, record: None }
}

/// The key the next `Command::AddExt` of a print setup will get. Ids come from the design's
/// monotonic counter, so a deleted setup's key is never handed out again.
pub fn next_setup_key(d: &Design) -> ExtKey {
    let mut scratch = d.clone();
    match scratch.new_ext_key(PRINT_SETUP_KIND) {
        Ok(k) => k,
        // Id space exhausted (2^53 ids): no valid key exists; hand out an invalid one that
        // `SetExt` rejects instead of panicking.
        Err(_) => ExtKey {
            kind: PRINT_SETUP_KIND.to_owned(),
            id: 0,
        },
    }
}

/// Every print setup of `d` in key order, each decoded or with its error.
pub fn setups(d: &Design) -> Vec<(ExtKey, Result<PrintSetup, AmFeatureError>)> {
    d.exts()
        .filter(|(k, _)| k.kind == PRINT_SETUP_KIND)
        .map(|(k, r)| (k.clone(), PrintSetup::from_record(r)))
        .collect()
}

/// Migrates a record's data from `from` to [`PRINT_SETUP_VERSION`], one step at a time.
/// v1 → v2 (AM-04): every plate item gains `cosmetic: []`.
pub fn migrate_print_setup(
    from: u32,
    mut v: serde_json::Value,
) -> Result<serde_json::Value, amg_doc::MigrationError> {
    let bad = |m: &str| amg_doc::MigrationError(format!("print setup v{from}: {m}"));
    let mut at = from;
    while at < PRINT_SETUP_VERSION {
        match at {
            1 => {
                let plates = v
                    .get_mut("plates")
                    .and_then(serde_json::Value::as_array_mut)
                    .ok_or_else(|| bad("`plates` is not a list"))?;
                for p in plates {
                    let items = p
                        .get_mut("items")
                        .and_then(serde_json::Value::as_array_mut)
                        .ok_or_else(|| bad("a plate's `items` is not a list"))?;
                    for it in items {
                        let obj = it
                            .as_object_mut()
                            .ok_or_else(|| bad("a plate item is not an object"))?;
                        obj.entry("cosmetic")
                            .or_insert_with(|| serde_json::Value::Array(Vec::new()));
                    }
                }
            }
            _ => {
                return Err(amg_doc::MigrationError(format!(
                    "no migration from print setup v{at}"
                )));
            }
        }
        at += 1;
    }
    Ok(v)
}

/// The faces of `item`'s cosmetic groups in `mesh` (ascending, deduplicated), and how many
/// references resolved only by fingerprint or not at all (callers warn).
pub fn resolve_cosmetic(item: &PlateItem, mesh: &IndexedMesh) -> CosmeticFaces {
    let mut out = CosmeticFaces::default();
    for r in &item.cosmetic {
        match resolve_group(mesh, r) {
            Ok(g) => {
                if g.quality != amg_doc::MatchQuality::Exact {
                    out.by_fingerprint += 1;
                }
                out.faces.extend(mesh.groups.faces_of(g.group));
            }
            Err(_) => out.unresolved += 1,
        }
    }
    out.faces.sort_unstable();
    out.faces.dedup();
    out
}

/// Result of [`resolve_cosmetic`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CosmeticFaces {
    /// The faces, ascending.
    pub faces: Vec<FaceId>,
    /// References found by geometry only (the group id is gone).
    pub by_fingerprint: usize,
    /// References that no longer resolve.
    pub unresolved: usize,
}

// ---- hand-off glue (AM-06) -----------------------------------------------------------------

/// What a plate item resolved to.
#[derive(Clone, Debug)]
pub enum ItemGeom {
    /// The body's mesh, body-local.
    Mesh(std::sync::Arc<IndexedMesh>),
    /// The item cannot be handed off.
    Unresolved(UnresolvedReason),
}

/// Why an item is not handed off.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UnresolvedReason {
    /// The body does not exist (deleted, or the feature failed).
    BodyMissing,
    /// A solid without a tessellation (until IO-09) or an implicit / form body.
    NotAMesh,
    /// The body is hidden.
    Hidden,
}

/// A plate item with its geometry, name and colour.
#[derive(Clone, Debug)]
pub struct ResolvedItem<'s> {
    /// The item.
    pub item: &'s PlateItem,
    /// Its geometry.
    pub geom: ItemGeom,
    /// Object name: the body's name, else `Body <feature>.<slot>`.
    pub name: String,
    /// The body's appearance colour.
    pub color: Option<amg_mesh::Rgba8>,
}

/// Resolves the items of `plate` against the evaluated design. An unknown plate gives no items.
pub fn resolve_plate<'s>(
    s: &'s PrintSetup,
    plate: PlateId,
    d: &Design,
    e: &amg_doc::Evaluated,
) -> Vec<ResolvedItem<'s>> {
    let Some(plate) = s.plates.iter().find(|p| p.id == plate) else {
        return Vec::new();
    };
    plate
        .items
        .iter()
        .map(|item| {
            let props = d.body_props(item.body);
            let name = props
                .name
                .clone()
                .unwrap_or_else(|| format!("Body {}.{}", item.body.origin.0, item.body.slot));
            let geom = match e.body(item.body) {
                None => ItemGeom::Unresolved(UnresolvedReason::BodyMissing),
                Some(_) if !props.visible => ItemGeom::Unresolved(UnresolvedReason::Hidden),
                Some(b) => match &b.geom {
                    amg_doc::BodyGeom::Mesh(m) => ItemGeom::Mesh(std::sync::Arc::clone(m)),
                    _ => ItemGeom::Unresolved(UnresolvedReason::NotAMesh),
                },
            };
            let color = d
                .body_appearance(item.body)
                .map(|a| amg_mesh::Rgba8(a.base_color.0));
            ResolvedItem {
                item,
                geom,
                name,
                color,
            }
        })
        .collect()
}

/// Effective transforms and meshes of `plate` as hand-off input. Items that cannot be handed
/// off are skipped and reported with the reason.
pub fn handoff_plate<'s>(
    s: &'s PrintSetup,
    plate: PlateId,
    d: &Design,
    e: &amg_doc::Evaluated,
) -> (
    amg_am::handoff::HandoffPlate<'s>,
    Vec<(ItemId, UnresolvedReason)>,
) {
    let plate_name = s
        .plates
        .iter()
        .find(|p| p.id == plate)
        .map(|p| p.name.clone())
        .unwrap_or_default();
    let mut items = Vec::new();
    let mut skipped = Vec::new();
    for r in resolve_plate(s, plate, d, e) {
        match r.geom {
            ItemGeom::Mesh(mesh) => items.push(amg_am::handoff::HandoffItem {
                transform: amg_am::place::effective_transform(&mesh, &r.item.placement),
                name: r.name,
                mesh,
                filament: r.item.filament,
                color: r.color,
            }),
            ItemGeom::Unresolved(why) => skipped.push((r.item.id, why)),
        }
    }
    (
        amg_am::handoff::HandoffPlate {
            design_name: d.meta().name.clone(),
            plate_name,
            machine: &s.machine,
            items,
            thumbnail_png: None,
        },
        skipped,
    )
}
