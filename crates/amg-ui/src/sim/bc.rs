//! The constraint and load dialogs (QUESTIONS #3 first set): Fixed, Pin, Frictionless,
//! Symmetry, Force, Pressure, Bearing Load and Gravity.
//!
//! One [`BcTool`] serves every kind. It picks targets itself (a click toggles the face under
//! the cursor in the selection field, Fusion-style) under the kind's [`TargetRule`]:
//!
//! | kind | targets |
//! |---|---|
//! | Fixed, Force | faces, edges and vertices of solids; faces (face groups) of meshes |
//! | Frictionless, Pressure | faces |
//! | Symmetry | planar faces |
//! | Pin, Bearing | cylindrical faces |
//! | Gravity | none (a body load) |
//!
//! The router's pick filter keeps edges and vertices out where the rule takes faces only;
//! [`admit`] then checks the surface type (B-rep surface class of a solid face, fitted
//! primitive of a mesh face group) and the study bodies, and says why a pick is refused. A
//! picked mesh triangle stands for its face group ([`SimRef::MeshGroup`]); B-rep picks keep their
//! persistent reference ([`SimRef::Solid`]).
//!
//! Every value is a unit expression ([`ExprInput`]: `10 N`, `0.5 kN + 20 N`, `2 MPa`,
//! `9.81 m/s^2`, parameters). The form ([`BcForm`]) works on a [`LoadCaseDef`] and a body
//! list ([`BcForm::apply`]), so S14's generative dialogs can reuse it with their own bodies.
//! OK commits one `SetExt` of the study (one undo entry).

use std::borrow::Cow;

use amg_core::{Dimension, Vec3};
use amg_doc::param::ParamTable;
use amg_doc::{BodyGeom, BodyId, EntityRef, Evaluated, ExtKey, TopoKind, UnitPrefs};
use amg_features::mesh::MeshEntityRef;
use amg_features::sim::{BcDef, LoadCaseDef, SimRef, Study};
use amg_fem::model::{Axes, Constraint, Direction, Frame, Load, Target};
use amg_mesh::{FaceGroupId, FaceId, IndexedMesh, Primitive};

use super::{ItemRef, SimLayer, case_index, item_targets, next_item_name, study_by_key};
use crate::app::CommitBatch;
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::module::IconId;
use crate::pick::{PickMode, PickTarget, PickTicket};
use crate::scene::HighlightLayer;
use crate::select::{EntityFilter, SelItem};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{
    ChoiceField, DialogAction, DialogFrame, ExprInput, SelectionField, check_expr,
};

/// Acceleration (gravity) dimension: mm/s².
pub const ACCELERATION: Dimension = Dimension::new(1, 0, -2, 0, 0);

/// At most this many triangles of picked mesh face groups are highlighted.
const HIGHLIGHT_CAP: usize = 20_000;

/// A constraint or load kind with a FEM-05 dialog.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum BcKind {
    /// Fixed (per axis).
    Fixed,
    /// Pin on a cylindrical face (radial / axial / tangential).
    Pin,
    /// Frictionless support (no normal motion).
    Frictionless,
    /// Symmetry plane.
    Symmetry,
    /// Force (total over the targets).
    Force,
    /// Pressure.
    Pressure,
    /// Bearing load on a cylindrical face.
    Bearing,
    /// Gravity (body load).
    Gravity,
}

impl BcKind {
    /// Every kind, in toolbar order.
    pub const ALL: [BcKind; 8] = [
        BcKind::Fixed,
        BcKind::Pin,
        BcKind::Frictionless,
        BcKind::Symmetry,
        BcKind::Force,
        BcKind::Pressure,
        BcKind::Bearing,
        BcKind::Gravity,
    ];

    /// The command that starts the dialog.
    pub fn command(self) -> CmdId {
        match self {
            BcKind::Fixed => super::FIXED,
            BcKind::Pin => super::PIN,
            BcKind::Frictionless => super::FRICTIONLESS,
            BcKind::Symmetry => super::SYMMETRY,
            BcKind::Force => super::FORCE,
            BcKind::Pressure => super::PRESSURE,
            BcKind::Bearing => super::BEARING,
            BcKind::Gravity => super::GRAVITY,
        }
    }

    /// Display name and the base of item names ("Fixed 1").
    pub fn label(self) -> &'static str {
        match self {
            BcKind::Fixed => "Fixed",
            BcKind::Pin => "Pin",
            BcKind::Frictionless => "Frictionless",
            BcKind::Symmetry => "Symmetry",
            BcKind::Force => "Force",
            BcKind::Pressure => "Pressure",
            BcKind::Bearing => "Bearing Load",
            BcKind::Gravity => "Gravity",
        }
    }

    /// Command label (toolbar, search).
    pub fn menu_label(self) -> &'static str {
        self.label()
    }

    /// Command tooltip.
    pub fn tooltip(self) -> &'static str {
        match self {
            BcKind::Fixed => "Hold faces, edges or vertices in place (per axis)",
            BcKind::Pin => {
                "Hold a cylindrical face radially, axially and/or tangentially (a pin or bolt hole)"
            }
            BcKind::Frictionless => "Let faces slide in their plane but not move off it",
            BcKind::Symmetry => "A planar symmetry cut: no motion normal to the plane",
            BcKind::Force => {
                "A total force on faces, edges or vertices (normal or along a direction)"
            }
            BcKind::Pressure => "A pressure on faces (positive pushes in)",
            BcKind::Bearing => "A bearing load on a cylindrical face (a shaft pushing on a hole)",
            BcKind::Gravity => "Gravity on every body of the study (default −Z, 9.81 m/s²)",
        }
    }

    /// Search keywords.
    pub fn keywords(self) -> &'static [&'static str] {
        match self {
            BcKind::Fixed => &[
                "constraint",
                "fix",
                "clamp",
                "support",
                "boundary condition",
            ],
            BcKind::Pin => &["constraint", "pin", "hole", "bolt", "cylindrical", "hinge"],
            BcKind::Frictionless => &["constraint", "slide", "roller", "frictionless", "support"],
            BcKind::Symmetry => &["constraint", "symmetry", "mirror", "half model"],
            BcKind::Force => &["load", "force", "newton", "push", "pull"],
            BcKind::Pressure => &["load", "pressure", "mpa", "distributed"],
            BcKind::Bearing => &["load", "bearing", "shaft", "hole", "pin load"],
            BcKind::Gravity => &["load", "gravity", "weight", "self weight", "acceleration"],
        }
    }

    /// The command pictogram.
    pub fn icon(self) -> IconId {
        use crate::icons::cmd;
        match self {
            BcKind::Fixed => cmd::SIM_FIXED,
            BcKind::Pin => cmd::SIM_PIN,
            BcKind::Frictionless => cmd::SIM_FRICTIONLESS,
            BcKind::Symmetry => cmd::SIM_SYMMETRY,
            BcKind::Force => cmd::SIM_FORCE,
            BcKind::Pressure => cmd::SIM_PRESSURE,
            BcKind::Bearing => cmd::SIM_BEARING,
            BcKind::Gravity => cmd::SIM_GRAVITY,
        }
    }

    /// True for loads, false for constraints.
    pub fn is_load(self) -> bool {
        matches!(
            self,
            BcKind::Force | BcKind::Pressure | BcKind::Bearing | BcKind::Gravity
        )
    }

    /// What the kind may be applied to.
    pub fn rule(self) -> TargetRule {
        match self {
            BcKind::Fixed | BcKind::Force => TargetRule::FacesEdgesVertices,
            BcKind::Frictionless | BcKind::Pressure => TargetRule::Faces,
            BcKind::Symmetry => TargetRule::PlanarFaces,
            BcKind::Pin | BcKind::Bearing => TargetRule::CylindricalFaces,
            BcKind::Gravity => TargetRule::None,
        }
    }

    /// The direction choices of the kind's dialog (empty: no direction).
    pub fn directions(self) -> &'static [(DirChoice, &'static str)] {
        const WITH_NORMAL: &[(DirChoice, &str)] = &[
            (DirChoice::Normal, "Normal (into the face)"),
            (DirChoice::PlusX, "+X"),
            (DirChoice::MinusX, "−X"),
            (DirChoice::PlusY, "+Y"),
            (DirChoice::MinusY, "−Y"),
            (DirChoice::PlusZ, "+Z"),
            (DirChoice::MinusZ, "−Z"),
            (DirChoice::Custom, "Vector"),
        ];
        const AXES: &[(DirChoice, &str)] = &[
            (DirChoice::PlusX, "+X"),
            (DirChoice::MinusX, "−X"),
            (DirChoice::PlusY, "+Y"),
            (DirChoice::MinusY, "−Y"),
            (DirChoice::PlusZ, "+Z"),
            (DirChoice::MinusZ, "−Z"),
            (DirChoice::Custom, "Vector"),
        ];
        match self {
            BcKind::Force => WITH_NORMAL,
            BcKind::Bearing | BcKind::Gravity => AXES,
            _ => &[],
        }
    }

    /// The kind of an `amg-fem` constraint (`None`: prescribed displacement, no FEM-05 dialog).
    pub fn of_constraint(c: &Constraint) -> Option<BcKind> {
        match c {
            Constraint::Fixed { .. } => Some(BcKind::Fixed),
            Constraint::Pin { .. } => Some(BcKind::Pin),
            Constraint::Frictionless { .. } => Some(BcKind::Frictionless),
            Constraint::Symmetry { .. } => Some(BcKind::Symmetry),
            Constraint::Prescribed { .. } => None,
        }
    }

    /// The kind of an `amg-fem` load (`None` for the loads of later work packages).
    pub fn of_load(l: &Load) -> Option<BcKind> {
        match l {
            Load::Force { .. } => Some(BcKind::Force),
            Load::Pressure { .. } => Some(BcKind::Pressure),
            Load::Bearing { .. } => Some(BcKind::Bearing),
            Load::Gravity { .. } => Some(BcKind::Gravity),
            _ => None,
        }
    }
}

/// What a constraint or load may be applied to.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum TargetRule {
    /// No targets (body loads).
    None,
    /// Faces, edges and vertices (faces only on mesh bodies).
    FacesEdgesVertices,
    /// Faces of any shape.
    Faces,
    /// Planar faces.
    PlanarFaces,
    /// Cylindrical faces.
    CylindricalFaces,
}

impl TargetRule {
    /// The pick filter of the rule (the router intersects it with the filter bar).
    pub fn filter(self) -> EntityFilter {
        let faces = EntityFilter::FACE | EntityFilter::MESH_FACE_GROUP;
        match self {
            TargetRule::None => EntityFilter::NONE,
            TargetRule::FacesEdgesVertices => faces | EntityFilter::EDGE | EntityFilter::VERTEX,
            TargetRule::Faces | TargetRule::PlanarFaces | TargetRule::CylindricalFaces => faces,
        }
    }

    /// The selection field's label.
    pub fn field_label(self) -> &'static str {
        match self {
            TargetRule::None => "Targets",
            TargetRule::FacesEdgesVertices => "Targets",
            TargetRule::Faces => "Faces",
            TargetRule::PlanarFaces => "Planar faces",
            TargetRule::CylindricalFaces => "Cylindrical faces",
        }
    }

    /// What to pick (status bar).
    pub fn hint(self) -> &'static str {
        match self {
            TargetRule::None => "no targets",
            TargetRule::FacesEdgesVertices => "faces, edges or vertices",
            TargetRule::Faces => "faces",
            TargetRule::PlanarFaces => "planar faces",
            TargetRule::CylindricalFaces => "cylindrical faces",
        }
    }
}

/// The surface type of a picked face.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FaceKind {
    /// Planar.
    Plane,
    /// Cylindrical.
    Cylinder,
    /// Anything else (or unknown).
    Other,
}

/// The surface type of face group `g` of `m`: its fitted primitive, else planar when all its
/// triangles have one normal.
pub fn mesh_group_kind(m: &IndexedMesh, g: FaceGroupId) -> FaceKind {
    match m.groups.info(g).and_then(|i| i.primitive.as_ref()) {
        Some(Primitive::Plane { .. }) => FaceKind::Plane,
        Some(Primitive::Cylinder { .. }) => FaceKind::Cylinder,
        Some(_) => FaceKind::Other,
        None => {
            let mut first: Option<Vec3> = None;
            for f in m.groups.faces_of(g) {
                let n = m.face_normal(f);
                match first {
                    None => first = Some(n),
                    Some(a) if a.dot(n) < 1.0 - 1e-9 => return FaceKind::Other,
                    Some(_) => {}
                }
            }
            if first.is_some() {
                FaceKind::Plane
            } else {
                FaceKind::Other
            }
        }
    }
}

fn solid_face_kind(ev: &Evaluated, body: BodyId, face: u32) -> FaceKind {
    let Some(BodyGeom::Solid(shape)) = ev.body(body).map(|b| &b.geom) else {
        return FaceKind::Other;
    };
    let Some(brep) = shape.brep() else {
        return FaceKind::Other;
    };
    if face >= brep.count(amg_brep::SubKind::Face) {
        return FaceKind::Other;
    }
    match brep.surface(amg_brep::FaceId(face)) {
        amg_brep::geom::Surface::Plane(_) => FaceKind::Plane,
        amg_brep::geom::Surface::Cylinder { .. } => FaceKind::Cylinder,
        _ => FaceKind::Other,
    }
}

/// A picked item as a study target: the reference and, for faces, the surface type. `Err` says
/// why the item cannot carry a constraint or load.
///
/// # Errors
/// Whole bodies, non-body picks, mesh vertices, sub-entities without a persistent name.
pub fn sim_ref_of(ev: &Evaluated, item: &SelItem) -> Result<(SimRef, Option<FaceKind>), String> {
    let PickTarget::Body { body, sub, .. } = item.target else {
        return Err("Pick a face of a body".to_owned());
    };
    let Some((kind, index)) = sub else {
        return Err("Pick faces, not whole bodies".to_owned());
    };
    let Some(eb) = ev.body(body) else {
        return Err("The body no longer exists".to_owned());
    };
    match &eb.geom {
        BodyGeom::Mesh(m) => {
            let group = match kind {
                TopoKind::Face => m.groups.group_of(FaceId(index)),
                TopoKind::Edge => m.groups.group_of(FaceId(index / 3)),
                TopoKind::FaceGroup => FaceGroupId(index),
                // Mesh tessellation vertices are everywhere: a vertex pick stands for the
                // face group of a triangle around it.
                TopoKind::Vertex => {
                    let t = m
                        .tris
                        .iter()
                        .position(|t| t.contains(&index))
                        .ok_or_else(|| "That vertex has no face".to_owned())?;
                    m.groups
                        .group_of(FaceId(u32::try_from(t).unwrap_or(u32::MAX)))
                }
            };
            let r = MeshEntityRef::new(m, group)
                .ok_or_else(|| "That face group is empty".to_owned())?;
            Ok((
                SimRef::MeshGroup { body, group: r },
                Some(mesh_group_kind(m, group)),
            ))
        }
        BodyGeom::Solid(_) => {
            let EntityRef::Topo(t) = &item.entity else {
                return Err("That face has no persistent name".to_owned());
            };
            let face = (kind == TopoKind::Face).then(|| solid_face_kind(ev, body, index));
            Ok((SimRef::Solid(EntityRef::Topo(t.clone())), face))
        }
        BodyGeom::Implicit(_) | BodyGeom::Form(_) => {
            Err("Only solid and mesh bodies can be analysed".to_owned())
        }
    }
}

/// Checks a picked item against `rule` and the study bodies; the target it stands for, or
/// why it is refused.
///
/// # Errors
/// The item is not a face (for face rules), not planar / cylindrical, not on a study body, or
/// [`sim_ref_of`] refuses it.
pub fn admit(
    rule: TargetRule,
    ev: &Evaluated,
    item: &SelItem,
    bodies: &[BodyId],
) -> Result<SimRef, String> {
    if rule == TargetRule::None {
        return Err("This item takes no targets".to_owned());
    }
    let sub = match item.target {
        PickTarget::Body { sub, .. } => sub,
        _ => None,
    };
    if let Some(b) = item.target.body()
        && !bodies.contains(&b)
    {
        return Err("That body is not in the study".to_owned());
    }
    let is_face = matches!(sub, Some((TopoKind::Face | TopoKind::FaceGroup, _)));
    if rule != TargetRule::FacesEdgesVertices && !is_face {
        return Err(format!("Pick {}", rule.hint()));
    }
    let (r, kind) = sim_ref_of(ev, item)?;
    match (rule, kind) {
        (TargetRule::PlanarFaces, k) if k != Some(FaceKind::Plane) => {
            Err("Symmetry needs a planar face".to_owned())
        }
        (TargetRule::CylindricalFaces, k) if k != Some(FaceKind::Cylinder) => {
            Err("Pick a cylindrical face (a hole or a shaft)".to_owned())
        }
        _ => Ok(r),
    }
}

/// The direction of a force, bearing load or gravity.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum DirChoice {
    /// Along the face normal, into the face (force only).
    Normal,
    /// +X.
    PlusX,
    /// −X.
    MinusX,
    /// +Y.
    PlusY,
    /// −Y.
    MinusY,
    /// +Z.
    PlusZ,
    /// −Z.
    MinusZ,
    /// The vector in [`BcForm::vector`].
    Custom,
}

impl DirChoice {
    /// The axis direction (`None` for `Normal` and `Custom`).
    pub fn axis(self) -> Option<Vec3> {
        match self {
            DirChoice::PlusX => Some(Vec3::X),
            DirChoice::MinusX => Some(Vec3::NEG_X),
            DirChoice::PlusY => Some(Vec3::Y),
            DirChoice::MinusY => Some(Vec3::NEG_Y),
            DirChoice::PlusZ => Some(Vec3::Z),
            DirChoice::MinusZ => Some(Vec3::NEG_Z),
            DirChoice::Normal | DirChoice::Custom => None,
        }
    }

    /// The choice for a unit vector (`Custom` unless it is an axis).
    pub fn of(v: Vec3) -> DirChoice {
        [
            DirChoice::PlusX,
            DirChoice::MinusX,
            DirChoice::PlusY,
            DirChoice::MinusY,
            DirChoice::PlusZ,
            DirChoice::MinusZ,
        ]
        .into_iter()
        .find(|c| c.axis().is_some_and(|a| (a - v).length() < 1e-12))
        .unwrap_or(DirChoice::Custom)
    }
}

/// The values of a constraint or load dialog, as the user typed them.
#[derive(Clone, Debug, PartialEq)]
pub struct BcForm {
    /// The kind.
    pub kind: BcKind,
    /// Fixed: hold X / Y / Z.
    pub axes: [bool; 3],
    /// Pin: hold radial, axial, tangential motion.
    pub pin: [bool; 3],
    /// Force, bearing, gravity: magnitude; pressure: the pressure (expressions with units).
    pub magnitude: String,
    /// Force, bearing, gravity: direction.
    pub direction: DirChoice,
    /// The custom direction (dimensionless expressions).
    pub vector: [String; 3],
    /// Reverse the direction (force, pressure, bearing, gravity).
    pub flip: bool,
}

/// Text of a canonical value in `unit` (shortest round-trip form, so editing keeps the value).
fn value_text(v: f64, unit: &str) -> String {
    format!("{v} {unit}")
}

impl BcForm {
    /// Fusion's defaults for `kind`: fixed in all axes; pin radial + axial (free to turn);
    /// 100 N normal force; 1 MPa; 100 N bearing along −Z; standard gravity along −Z.
    pub fn defaults(kind: BcKind) -> BcForm {
        let (magnitude, direction) = match kind {
            BcKind::Force => ("100 N", DirChoice::Normal),
            BcKind::Pressure => ("1 MPa", DirChoice::Normal),
            BcKind::Bearing => ("100 N", DirChoice::MinusZ),
            BcKind::Gravity => ("9.80665 m/s^2", DirChoice::MinusZ),
            _ => ("", DirChoice::Normal),
        };
        BcForm {
            kind,
            axes: [true; 3],
            pin: [true, true, false],
            magnitude: magnitude.to_owned(),
            direction,
            vector: ["0".to_owned(), "0".to_owned(), "-1".to_owned()],
            flip: false,
        }
    }

    /// The form showing an existing constraint (`None` for kinds without a dialog).
    pub fn of_constraint(c: &Constraint) -> Option<BcForm> {
        let kind = BcKind::of_constraint(c)?;
        let mut f = BcForm::defaults(kind);
        match c {
            Constraint::Fixed { axes, .. } => {
                f.axes = [axes.0 & 1 != 0, axes.0 & 2 != 0, axes.0 & 4 != 0];
            }
            Constraint::Pin {
                radial,
                tangential,
                axial,
                ..
            } => f.pin = [*radial, *axial, *tangential],
            _ => {}
        }
        Some(f)
    }

    /// The form showing an existing load (`None` for kinds without a dialog).
    pub fn of_load(l: &Load) -> Option<BcForm> {
        let kind = BcKind::of_load(l)?;
        let mut f = BcForm::defaults(kind);
        let set_dir = |f: &mut BcForm, v: Vec3| {
            let len = v.length();
            if len > 0.0 {
                let u = v / len;
                f.direction = DirChoice::of(u);
                if f.direction == DirChoice::Custom {
                    f.vector = [u.x, u.y, u.z].map(|c| format!("{c}"));
                }
            }
        };
        match l {
            Load::Force { total, dir, .. } => {
                f.magnitude = value_text(total.abs(), "N");
                match dir {
                    // Stored outward: a push (into the face) is a negative total.
                    Direction::Normal => {
                        f.direction = DirChoice::Normal;
                        f.flip = *total > 0.0;
                    }
                    Direction::Vector(v) => {
                        set_dir(&mut f, *v * total.signum());
                    }
                }
            }
            Load::Pressure { p, .. } => {
                f.magnitude = value_text(p.abs(), "MPa");
                f.flip = *p < 0.0;
            }
            Load::Bearing { total, dir, .. } => {
                f.magnitude = value_text(total.abs(), "N");
                set_dir(&mut f, *dir * total.signum());
            }
            Load::Gravity { accel } => {
                f.magnitude = value_text(accel.length() / 1000.0, "m/s^2");
                set_dir(&mut f, *accel);
            }
            _ => {}
        }
        Some(f)
    }

    /// The dimension of [`Self::magnitude`].
    pub fn magnitude_dim(&self) -> Dimension {
        match self.kind {
            BcKind::Pressure => Dimension::PRESSURE,
            BcKind::Gravity => ACCELERATION,
            _ => Dimension::FORCE,
        }
    }

    /// The label of the magnitude field.
    pub fn magnitude_label(&self) -> &'static str {
        match self.kind {
            BcKind::Gravity => "Acceleration",
            _ => "Magnitude",
        }
    }

    fn has_magnitude(&self) -> bool {
        self.kind.is_load()
    }

    /// The magnitude in canonical units (N, MPa, mm/s²).
    ///
    /// # Errors
    /// The expression's message.
    pub fn magnitude_value(&self, params: &ParamTable, prefs: &UnitPrefs) -> Result<f64, String> {
        let c = check_expr(&self.magnitude, self.magnitude_dim(), params, prefs);
        match c.value {
            Ok(q) if q.value.is_finite() && q.value != 0.0 => Ok(q.value),
            Ok(_) => Err(format!(
                "{}: enter a non-zero value",
                self.magnitude_label()
            )),
            Err(_) => Err(format!(
                "{}: {}",
                self.magnitude_label(),
                c.message.unwrap_or_else(|| "invalid".to_owned())
            )),
        }
    }

    /// The unit direction of a force (not `Normal`), bearing or gravity, before `flip`.
    ///
    /// # Errors
    /// A component that does not evaluate, or a zero vector.
    pub fn direction_value(&self, params: &ParamTable, prefs: &UnitPrefs) -> Result<Vec3, String> {
        if let Some(a) = self.direction.axis() {
            return Ok(a);
        }
        let mut v = [0.0; 3];
        for (i, (src, out)) in self.vector.iter().zip(&mut v).enumerate() {
            let c = check_expr(src, Dimension::NONE, params, prefs);
            *out = c
                .value
                .map_err(|_| {
                    format!(
                        "Direction {}: {}",
                        ["X", "Y", "Z"][i],
                        c.message.unwrap_or_default()
                    )
                })?
                .value;
        }
        let v = Vec3::from_array(v);
        let len = v.length();
        if !(len.is_finite() && len > 1e-12) {
            return Err("The direction vector is zero".to_owned());
        }
        Ok(v / len)
    }

    /// Why OK is disabled (`None`: the form is complete). `targets` is the number of picked
    /// targets.
    pub fn problem(
        &self,
        targets: usize,
        params: &ParamTable,
        prefs: &UnitPrefs,
    ) -> Option<String> {
        if self.kind.rule() != TargetRule::None && targets == 0 {
            return Some(format!("Select {}", self.kind.rule().hint()));
        }
        match self.kind {
            BcKind::Fixed if !self.axes.iter().any(|a| *a) => {
                return Some("Hold at least one axis".to_owned());
            }
            BcKind::Pin if !self.pin.iter().any(|a| *a) => {
                return Some("Hold at least one direction".to_owned());
            }
            _ => {}
        }
        if self.has_magnitude()
            && let Err(e) = self.magnitude_value(params, prefs)
        {
            return Some(e);
        }
        if !self.kind.directions().is_empty()
            && self.direction != DirChoice::Normal
            && let Err(e) = self.direction_value(params, prefs)
        {
            return Some(e);
        }
        None
    }

    /// The constraint the form describes (target unresolved, as stored).
    pub fn constraint(&self) -> Option<Constraint> {
        let target = Target::unresolved();
        Some(match self.kind {
            BcKind::Fixed => Constraint::Fixed {
                target,
                axes: Axes(
                    u8::from(self.axes[0])
                        | (u8::from(self.axes[1]) << 1)
                        | (u8::from(self.axes[2]) << 2),
                ),
                frame: Frame::Global,
            },
            BcKind::Pin => Constraint::Pin {
                target,
                radial: self.pin[0],
                tangential: self.pin[2],
                axial: self.pin[1],
            },
            BcKind::Frictionless => Constraint::Frictionless { target },
            BcKind::Symmetry => Constraint::Symmetry { target },
            _ => return None,
        })
    }

    /// The load the form describes (target unresolved, as stored).
    ///
    /// # Errors
    /// As [`Self::problem`] for the values.
    pub fn load(&self, params: &ParamTable, prefs: &UnitPrefs) -> Result<Option<Load>, String> {
        if !self.kind.is_load() {
            return Ok(None);
        }
        let m = self.magnitude_value(params, prefs)?;
        let sign = if self.flip { -1.0 } else { 1.0 };
        let target = Target::unresolved();
        Ok(Some(match self.kind {
            BcKind::Force => match self.direction {
                // Stored along the outward normal: pushing into the face is negative.
                DirChoice::Normal => Load::Force {
                    target,
                    total: -sign * m,
                    dir: Direction::Normal,
                },
                _ => Load::Force {
                    target,
                    total: m,
                    dir: Direction::Vector(self.direction_value(params, prefs)? * sign),
                },
            },
            BcKind::Pressure => Load::Pressure {
                target,
                p: sign * m,
            },
            BcKind::Bearing => Load::Bearing {
                target,
                total: m,
                dir: self.direction_value(params, prefs)? * sign,
            },
            BcKind::Gravity => Load::Gravity {
                accel: self.direction_value(params, prefs)? * (sign * m),
            },
            _ => return Ok(None),
        }))
    }

    /// Writes the item into `case`: replaces `edit` (keeping its name and suppression) or
    /// appends a new item named `name`. Returns where the item is.
    ///
    /// # Errors
    /// As [`Self::problem`].
    pub fn apply(
        &self,
        case: &mut LoadCaseDef,
        edit: Option<ItemRef>,
        name: &str,
        targets: Vec<SimRef>,
        params: &ParamTable,
        prefs: &UnitPrefs,
    ) -> Result<ItemRef, String> {
        if let Some(p) = self.problem(targets.len(), params, prefs) {
            return Err(p);
        }
        if let Some(c) = self.constraint() {
            return Ok(match edit {
                Some(ItemRef::Constraint(i)) if i < case.constraints.len() => {
                    let old = &mut case.constraints[i];
                    old.item = c;
                    old.targets = targets;
                    ItemRef::Constraint(i)
                }
                _ => {
                    case.constraints.push(BcDef::new(name, targets, c));
                    ItemRef::Constraint(case.constraints.len() - 1)
                }
            });
        }
        let Some(l) = self.load(params, prefs)? else {
            return Err("Nothing to apply".to_owned());
        };
        Ok(match edit {
            Some(ItemRef::Load(i)) if i < case.loads.len() => {
                let old = &mut case.loads[i];
                old.item = l;
                old.targets = targets;
                ItemRef::Load(i)
            }
            _ => {
                case.loads.push(BcDef::new(name, targets, l));
                ItemRef::Load(case.loads.len() - 1)
            }
        })
    }

    /// Draws the kind's fields (not the selection).
    pub fn ui(&mut self, ui: &mut egui::Ui, params: &ParamTable, prefs: &UnitPrefs) {
        match self.kind {
            BcKind::Fixed => {
                ui.horizontal(|ui| {
                    for (i, l) in ["Ux", "Uy", "Uz"].into_iter().enumerate() {
                        crate::widgets::toggle(ui, l, &mut self.axes[i]);
                    }
                });
            }
            BcKind::Pin => {
                for (i, l) in ["Radial", "Axial", "Tangential"].into_iter().enumerate() {
                    crate::widgets::toggle(ui, l, &mut self.pin[i]);
                }
                ui.weak("Tangential off: the part may turn about the pin.");
            }
            BcKind::Frictionless => {
                ui.weak("The faces may slide in their plane but not move off it.");
            }
            BcKind::Symmetry => {
                ui.weak("No motion normal to the plane; model half the part.");
            }
            BcKind::Force | BcKind::Pressure | BcKind::Bearing | BcKind::Gravity => {
                let label = self.magnitude_label();
                let dim = self.magnitude_dim();
                let r = ExprInput::new(&mut self.magnitude, dim, params, prefs)
                    .label(label)
                    .id_salt(("sim_bc_magnitude", label))
                    .show_value(dim != ACCELERATION)
                    .show(ui);
                if dim == ACCELERATION
                    && let Ok(q) = &r.value
                {
                    ui.weak(format!("= {:.4} m/s²", q.value / 1000.0));
                }
                let dirs = self.kind.directions();
                if !dirs.is_empty() {
                    ChoiceField::new("Direction", &mut self.direction, dirs).show(ui);
                    if self.direction == DirChoice::Custom {
                        ui.horizontal(|ui| {
                            for (i, l) in ["X", "Y", "Z"].into_iter().enumerate() {
                                ExprInput::new(&mut self.vector[i], Dimension::NONE, params, prefs)
                                    .label(l)
                                    .id_salt(("sim_bc_vector", l))
                                    .desired_width(50.0)
                                    .show_value(false)
                                    .show(ui);
                            }
                        });
                    }
                }
                crate::widgets::flip(ui, "Flip direction", &mut self.flip);
            }
        }
    }
}

/// The constraint and load dialog (one per kind; see the module docs).
#[derive(Debug)]
pub struct BcTool {
    kind: BcKind,
    key: Option<ExtKey>,
    case: usize,
    case_name: String,
    edit: Option<ItemRef>,
    /// The item's name (new items: the next free "Kind n").
    pub name: String,
    /// The picks shown in the selection field (parallel to [`Self::refs`]).
    pub items: Vec<SelItem>,
    /// The targets.
    pub refs: Vec<SimRef>,
    field_active: bool,
    /// The values.
    pub form: BcForm,
    params: ParamTable,
    prefs: UnitPrefs,
    bodies: Vec<BodyId>,
    click: Option<PickTicket>,
    /// Why the last pick was refused.
    pub hint: Option<String>,
    highlighted: bool,
    sel_dirty: bool,
}

impl BcTool {
    /// The dialog for `kind` on the active study's active load case. Gravity edits the case's
    /// gravity if it has one (Fusion: one gravity per load case). Faces in the preselection
    /// that the rule admits become the first targets.
    pub fn new(init: &ToolInit<'_>, kind: BcKind) -> BcTool {
        let env = &init.env;
        let chosen = env.doc_layer::<SimLayer>().and_then(|l| l.active.clone());
        let study = super::active_study(env.design, chosen.as_ref());
        let mut tool = BcTool {
            kind,
            key: None,
            case: 0,
            case_name: String::new(),
            edit: None,
            name: kind.label().to_owned(),
            items: Vec::new(),
            refs: Vec::new(),
            field_active: kind.rule() != TargetRule::None,
            form: BcForm::defaults(kind),
            params: env.design.params().clone(),
            prefs: env.design.meta().default_units.clone(),
            bodies: Vec::new(),
            click: None,
            hint: None,
            highlighted: false,
            sel_dirty: true,
        };
        let Some((key, s)) = study else {
            return tool;
        };
        tool.case = case_index(env.doc_layer::<SimLayer>(), &key, &s);
        tool.bodies = s.study_bodies(env.design, env.evaluated);
        if let Some(case) = s.cases.get(tool.case) {
            tool.case_name.clone_from(&case.name);
            tool.name = next_item_name(case, kind.label());
            if kind == BcKind::Gravity
                && let Some(i) = case
                    .loads
                    .iter()
                    .position(|l| matches!(l.item, Load::Gravity { .. }))
            {
                tool.load_item(case, ItemRef::Load(i), env.evaluated);
            }
        }
        tool.key = Some(key);
        if tool.edit.is_none() {
            for item in init.preselection {
                if let Ok(r) = admit(kind.rule(), env.evaluated, item, &tool.bodies)
                    && !tool.refs.contains(&r)
                {
                    tool.refs.push(r);
                    tool.items.push(item.clone());
                }
            }
        }
        tool
    }

    /// The dialog editing item `item` of load case `case` of study `key`.
    pub fn editing(
        env: &crate::app::CmdEnv<'_>,
        key: ExtKey,
        s: &Study,
        case: usize,
        item: ItemRef,
    ) -> Option<BcTool> {
        let c = s.cases.get(case)?;
        let kind = item.kind(c)?;
        let mut tool = BcTool {
            kind,
            key: Some(key),
            case,
            case_name: c.name.clone(),
            edit: None,
            name: String::new(),
            items: Vec::new(),
            refs: Vec::new(),
            field_active: kind.rule() != TargetRule::None,
            form: BcForm::defaults(kind),
            params: env.design.params().clone(),
            prefs: env.design.meta().default_units.clone(),
            bodies: s.study_bodies(env.design, env.evaluated),
            click: None,
            hint: None,
            highlighted: false,
            sel_dirty: true,
        };
        tool.load_item(c, item, env.evaluated);
        Some(tool)
    }

    fn load_item(&mut self, case: &LoadCaseDef, item: ItemRef, ev: &Evaluated) {
        let form = match item {
            ItemRef::Constraint(i) => case
                .constraints
                .get(i)
                .and_then(|c| BcForm::of_constraint(&c.item)),
            ItemRef::Load(i) => case.loads.get(i).and_then(|l| BcForm::of_load(&l.item)),
        };
        let Some(form) = form else { return };
        self.form = form;
        self.edit = Some(item);
        self.name = item.name(case).unwrap_or_default().to_owned();
        self.refs = item_targets(case, item)
            .map(<[SimRef]>::to_vec)
            .unwrap_or_default();
        self.items = self.refs.iter().map(|r| item_of_ref(ev, r)).collect();
    }

    /// The kind.
    pub fn kind(&self) -> BcKind {
        self.kind
    }

    /// The item being edited (`None`: a new item).
    pub fn edited(&self) -> Option<ItemRef> {
        self.edit
    }

    /// Toggles a target: adds it if `admit` takes it, removes it if it is already there.
    /// Returns false (and sets [`Self::hint`]) if it was refused.
    pub fn toggle_target(&mut self, ev: &Evaluated, item: SelItem) -> bool {
        match admit(self.kind.rule(), ev, &item, &self.bodies) {
            Ok(r) => {
                if let Some(i) = self.refs.iter().position(|x| *x == r) {
                    self.refs.remove(i);
                    self.items.remove(i);
                } else {
                    self.refs.push(r);
                    self.items.push(item);
                }
                self.hint = None;
                self.sel_dirty = true;
                true
            }
            Err(why) => {
                self.hint = Some(why);
                false
            }
        }
    }

    fn ok(&self) -> Enablement {
        if self.key.is_none() {
            return Enablement::disabled("Create a study first (New Study)");
        }
        match self
            .form
            .problem(self.refs.len(), &self.params, &self.prefs)
        {
            Some(p) => Enablement::Disabled(p.into()),
            None => Enablement::Enabled,
        }
    }

    /// Mirrors the targets into the document selection and the preview highlight (every
    /// triangle of a picked mesh face group).
    fn show_targets(&mut self, cx: &mut ToolCx<'_>) {
        if !self.sel_dirty {
            return;
        }
        self.sel_dirty = false;
        cx.selection_mut().set(self.items.clone());
        let mut faces = Vec::new();
        {
            let env = cx.env();
            for r in &self.refs {
                if let SimRef::MeshGroup { body, group } = r
                    && let Some(BodyGeom::Mesh(m)) = env.evaluated.body(*body).map(|b| &b.geom)
                {
                    for f in m.groups.faces_of(group.group) {
                        if faces.len() >= HIGHLIGHT_CAP {
                            break;
                        }
                        faces.push(PickTarget::Body {
                            body: *body,
                            instance: 0,
                            sub: Some((TopoKind::Face, f.0)),
                        });
                    }
                }
            }
        }
        if !faces.is_empty() || self.highlighted {
            self.highlighted = !faces.is_empty();
            cx.app().set_highlight(HighlightLayer::Preview, faces);
        }
    }

    fn clear_targets_view(&mut self, cx: &mut ToolCx<'_>) {
        cx.selection_mut().clear();
        if self.highlighted {
            cx.app().set_highlight(HighlightLayer::Preview, Vec::new());
            self.highlighted = false;
        }
    }
}

/// A selection item standing for a stored target (for the field count and the highlight): a
/// triangle of a mesh face group, or the resolved B-rep entity; the whole body if neither
/// resolves.
fn item_of_ref(ev: &Evaluated, r: &SimRef) -> SelItem {
    let whole = |body: BodyId| SelItem {
        target: PickTarget::Body {
            body,
            instance: 0,
            sub: None,
        },
        entity: EntityRef::Body(body),
    };
    match r {
        SimRef::MeshGroup { body, group } => {
            let first = match ev.body(*body).map(|b| &b.geom) {
                Some(BodyGeom::Mesh(m)) => m.groups.faces_of(group.group).next(),
                _ => None,
            };
            match first {
                Some(f) => SelItem {
                    target: PickTarget::Body {
                        body: *body,
                        instance: 0,
                        sub: Some((TopoKind::Face, f.0)),
                    },
                    entity: EntityRef::Body(*body),
                },
                None => whole(*body),
            }
        }
        SimRef::Solid(EntityRef::Topo(t)) => match ev.resolve(t) {
            Ok(found) => SelItem {
                target: PickTarget::Body {
                    body: found.body,
                    instance: 0,
                    sub: Some((found.kind, found.index)),
                },
                entity: EntityRef::Topo(t.clone()),
            },
            Err(_) => whole(t.body),
        },
        SimRef::Solid(EntityRef::Body(b)) | SimRef::Body(b) => whole(*b),
        SimRef::Solid(_) | SimRef::Point(_) => SelItem {
            target: PickTarget::Body {
                body: BodyId {
                    origin: amg_doc::FeatureId(0),
                    slot: 0,
                },
                instance: 0,
                sub: None,
            },
            entity: EntityRef::Body(BodyId {
                origin: amg_doc::FeatureId(0),
                slot: 0,
            }),
        },
    }
}

impl Tool for BcTool {
    fn id(&self) -> CmdId {
        self.kind.command()
    }

    fn label(&self) -> Cow<'static, str> {
        match self.edit {
            Some(_) => format!("Edit {}", self.name).into(),
            None => Cow::Borrowed(self.kind.label()),
        }
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        if self.key.is_none() {
            cx.app().notify(crate::notify::Notification::info(
                self.kind.label(),
                "Create a study first (New Study).",
            ));
            cx.request_finish(FinishReason::Cancel);
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        if self.kind.rule() == TargetRule::None {
            return InputResult::Ignored;
        }
        match ev {
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                pos,
                ..
            } => {
                self.field_active = true;
                self.click = Some(cx.pick_point(*pos, PickMode::Nearest));
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(t) = self.click
            && let Some(hits) = cx.poll_pick(t)
        {
            self.click = None;
            let item = hits.into_iter().find_map(|h| cx.item_for(h.target));
            match item {
                Some(item) => {
                    let ev = std::sync::Arc::clone(cx.env().evaluated);
                    self.toggle_target(&ev, item);
                }
                None => {
                    self.hint = Some(format!("Nothing there: pick {}", self.kind.rule().hint()))
                }
            }
            cx.app().request_repaint();
        }
        self.show_targets(cx);
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let ok = self.ok();
        let title = self.label();
        let rule = self.kind.rule();
        let before = self.items.len();
        let action = DialogFrame::new(title.as_ref())
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                if !self.case_name.is_empty() {
                    ui.weak(format!("Load case: {}", self.case_name));
                }
                if rule != TargetRule::None {
                    SelectionField::new(
                        rule.field_label(),
                        &mut self.items,
                        rule.filter(),
                        &mut self.field_active,
                    )
                    .show(ui);
                    if let Some(h) = &self.hint {
                        ui.colored_label(ui.visuals().warn_fg_color, h);
                    } else {
                        ui.weak(format!(
                            "Click {} in the view (again to remove).",
                            rule.hint()
                        ));
                    }
                } else {
                    ui.weak("Acts on every body of the study.");
                }
                self.form.ui(ui, &self.params, &self.prefs);
            });
        if self.items.len() != before {
            // The field's clear button.
            self.refs.truncate(self.items.len());
            self.sel_dirty = true;
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        self.kind.rule().filter()
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        if let Some(h) = &self.hint {
            return Some(Cow::Owned(format!("{}: {h}", self.kind.label())));
        }
        Some(match self.kind.rule() {
            TargetRule::None => format!(
                "{}: set the values, then OK (Enter) or Esc",
                self.kind.label()
            )
            .into(),
            r => format!(
                "{}: pick {}, then OK (Enter) or Esc",
                self.kind.label(),
                r.hint()
            )
            .into(),
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        self.clear_targets_view(cx);
        if reason != FinishReason::Commit {
            return None;
        }
        let key = self.key.clone()?;
        // Apply to the study as it is now.
        let (k, mut s) = study_by_key(cx.env().design, &key)?;
        let case = s.cases.get_mut(self.case)?;
        let name = if self.edit.is_some() {
            self.name.clone()
        } else {
            next_item_name(case, self.kind.label())
        };
        match self.form.apply(
            case,
            self.edit,
            &name,
            self.refs.clone(),
            &self.params,
            &self.prefs,
        ) {
            Ok(_) => {}
            Err(why) => {
                cx.app()
                    .notify(crate::notify::Notification::info(self.kind.label(), why));
                return None;
            }
        }
        let label = match self.edit {
            Some(_) => format!("Edit {}", self.name),
            None => name,
        };
        Some(CommitBatch {
            label,
            commands: vec![s.command(k)],
        })
    }
}
