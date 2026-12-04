//! Support preview (S16 AM-08): tree supports from the AM-02 support points, in the style of
//! Vaněk et al. 2014 ("Clever Support") and Schmidt–Umetani 2014, shaped like the tree / organic
//! supports of Lychee, Chitubox and PrusaSlicer. Method: design note §3.4.
//!
//! 1. **Support points** (AM-02): every face that needs support (`Overhang`, plus the bottom
//!    faces steeper than α of an elevated item) is sampled on a plate-aligned grid of pitch
//!    [`TreeOpts::spacing`] (exact point-in-triangle of the grid centres, so stacked overhangs
//!    each get their points), small regions and thin strips get extra points from the face
//!    centroids (a deterministic Poisson-disk fill at 0.75 × spacing), and every island
//!    (local minimum, note §1.2) gets a point at its vertex. Points lower than
//!    [`TreeOpts::min_height`] above the plate (or raft) need no support: they print on the
//!    first layers.
//! 2. **Tips:** each point gets a contact tip along its face normal (within α of vertical by the
//!    overhang rule; islands straight down) that stops [`TreeOpts::contact_gap`] short of the
//!    part, so the preview never touches it. Next to a wall a shorter tip, a vertical tip, a
//!    thin (tip-radius) branch or, close to the ground, a short tip on a vertical foot is
//!    tried. A point without room for any of them is reported, not drawn.
//! 3. **Tree:** the tip ends are swept downwards, highest first. A node merges with a lower node
//!    when both can reach a common point inside their downward cones of half-angle α (the apex
//!    of the cone intersection, equal slopes, saving material); otherwise it steps straight
//!    down, lands on the plate (or the raft), lands on an upward face of the part with a tip,
//!    or steps sideways at α around an obstacle. Every branch is checked against the part as a
//!    capsule of its radius plus [`TreeOpts::clearance`]; tips are checked triangle by triangle.
//!    Radii grow with the number of tips carried (`r = r₀·√n`, capped).
//! 4. **Raft** (resin): a slab under the plate feet (convex hull + margin) when the item is
//!    lifted high enough; branches then stand on its top.
//! 5. **Preview mesh** (plate frame): one closed frustum per tip and branch, a base cone per
//!    plate foot, a sphere at each joint and the raft prism. [`SupportTree::export_mesh`] gives
//!    the same geometry with the tips pushed [`TreeOpts::contact_depth`] into the part, which
//!    is what a resin slicer needs ("export with supports").
//!
//! Everything is deterministic: the points are sorted, the tree sweep is sequential with ties
//! broken by node id, and the mesh is emitted in node order.

mod geom;
mod mesh;
mod points;
mod tree;

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::glam::{DVec2, DVec3};
use amg_core::{Point3, Transform, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{BvhOpts, FaceId, IndexedMesh, MeshSpatial};
use rayon::prelude::*;

use crate::AmError;
use crate::machine::{Machine, ProcessParams};
use crate::overhang::{AnalysisSettings, OverhangOpts, classify_faces, min_max};

/// Largest branch angle from vertical, rad (50°), whatever α is: steeper branches are not
/// printable trees.
pub const MAX_BRANCH_ANGLE: f64 = 50.0 * std::f64::consts::PI / 180.0;
/// Default cap on the number of support points (the spacing grows past it).
pub const DEFAULT_MAX_POINTS: u32 = 20_000;
/// Sideways steps a branch may take around obstacles.
pub const MAX_DODGES: u32 = 12;
/// Directions tried for a sideways step.
pub const DODGE_DIRECTIONS: usize = 16;
/// Lower nodes tried (best first) for each merge.
pub const MERGE_TRIES: usize = 4;

/// Which kind of supports to draw.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SupportStyle {
    /// Resin (MSLA/SLA): thin pointed tips, a raft, the item usually lifted.
    Resin,
    /// FFF: thicker tips with a z gap, wider bases, no raft.
    Fff,
}

/// Raft under the support feet (resin).
#[derive(Clone, Debug, PartialEq)]
pub struct RaftOpts {
    /// Slab thickness, mm.
    pub thickness: f64,
    /// Distance the slab reaches past the outermost foot, mm.
    pub margin: f64,
}

/// Options of [`generate_supports`]. Lengths in mm, angles in rad.
#[derive(Clone, Debug, PartialEq)]
pub struct TreeOpts {
    /// Resin or FFF geometry.
    pub style: SupportStyle,
    /// Critical overhang angle α (AM-02): faces steeper than this need support, and no branch
    /// leans more than `min(α, MAX_BRANCH_ANGLE)` from vertical.
    pub critical_angle: f64,
    /// AM-02 contact slab above the item's lowest point.
    pub contact_tolerance: f64,
    /// Support-point pitch on the overhangs.
    pub spacing: f64,
    /// Radius of a contact tip where it meets the part.
    pub tip_radius: f64,
    /// Length of a contact tip (along its axis).
    pub tip_length: f64,
    /// Gap left between a tip and the part in the preview (> 0, so the preview never touches
    /// the part; FFF: the top z distance).
    pub contact_gap: f64,
    /// How far tips reach into the part in the exported mesh (resin).
    pub contact_depth: f64,
    /// Radius of a branch carrying one tip.
    pub branch_radius: f64,
    /// Largest branch radius.
    pub max_radius: f64,
    /// Radius of a base cone where a branch stands on the plate or raft.
    pub base_radius: f64,
    /// Height of the base cone.
    pub base_height: f64,
    /// Smallest gap between a branch and the part.
    pub clearance: f64,
    /// Overhangs lower than this above the plate (or raft) need no support: they print on
    /// the first layers (counted in [`SupportStats::near_plate`]).
    pub min_height: f64,
    /// Largest horizontal distance of two nodes that may merge.
    pub max_merge_distance: f64,
    /// Raft under the plate feet (`None`: branches stand on the plate).
    pub raft: Option<RaftOpts>,
    /// Sides of the branch polygons.
    pub sides: u32,
    /// Cap on the number of support points; the spacing grows past it.
    pub max_points: u32,
}

impl TreeOpts {
    /// Resin defaults (Chitubox / Lychee "medium"): 0.4 mm tips 2 mm long, 1 mm branches, a
    /// 1 mm raft, points every 2.5 mm.
    pub fn resin(critical_angle: f64, contact_tolerance: f64) -> Self {
        TreeOpts {
            style: SupportStyle::Resin,
            critical_angle,
            contact_tolerance,
            spacing: 2.5,
            tip_radius: 0.2,
            tip_length: 2.0,
            contact_gap: 0.02,
            contact_depth: 0.2,
            branch_radius: 0.5,
            max_radius: 1.5,
            base_radius: 1.5,
            base_height: 1.0,
            clearance: 0.5,
            min_height: 1.0,
            max_merge_distance: 10.0,
            raft: Some(RaftOpts {
                thickness: 1.0,
                margin: 1.5,
            }),
            sides: 8,
            max_points: DEFAULT_MAX_POINTS,
        }
    }

    /// FFF defaults (OrcaSlicer / PrusaSlicer organic trees): 0.8 mm tips widening to 2 mm
    /// branches over 1.5 mm, the layer height as top z distance, 0.4 mm xy clearance (Orca
    /// `support_object_xy_distance` 0.35), points every 3 mm, no raft, nothing under 1 mm.
    pub fn fff(critical_angle: f64, contact_tolerance: f64, layer_height: f64) -> Self {
        TreeOpts {
            style: SupportStyle::Fff,
            critical_angle,
            contact_tolerance,
            spacing: 3.0,
            tip_radius: 0.4,
            tip_length: 1.5,
            contact_gap: if layer_height > 0.0 && layer_height.is_finite() {
                layer_height
            } else {
                0.2
            },
            contact_depth: 0.0,
            branch_radius: 1.0,
            max_radius: 4.0,
            base_radius: 2.5,
            base_height: 0.6,
            clearance: 0.4,
            min_height: 1.0,
            max_merge_distance: 15.0,
            raft: None,
            sides: 8,
            max_points: DEFAULT_MAX_POINTS,
        }
    }

    /// Defaults for `m` with the setup's analysis settings (α, contact tolerance): resin
    /// machines get [`TreeOpts::resin`], the others [`TreeOpts::fff`].
    pub fn for_machine(m: &Machine, s: &AnalysisSettings) -> Self {
        let tol = s
            .contact_tolerance
            .unwrap_or_else(|| m.default_contact_tolerance());
        match &m.process {
            ProcessParams::Resin(_) => TreeOpts::resin(s.critical_angle, tol),
            ProcessParams::Fff(f) => TreeOpts::fff(s.critical_angle, tol, f.layer_height),
            ProcessParams::Powder { .. } => TreeOpts::fff(s.critical_angle, tol, 0.2),
        }
    }

    /// Branch angle from vertical actually used: `min(α, MAX_BRANCH_ANGLE)`.
    pub fn branch_angle(&self) -> f64 {
        self.critical_angle.min(MAX_BRANCH_ANGLE)
    }

    /// Radius of a branch carrying `tips` tips.
    pub fn radius_for(&self, tips: u32) -> f64 {
        (self.branch_radius * f64::from(tips.max(1)).sqrt())
            .min(self.max_radius.max(self.branch_radius))
    }

    fn validate(&self) -> Result<(), AmError> {
        let bad = |s: &str| Err(AmError::InvalidOption(s.to_owned()));
        let pos = |v: f64| v > 0.0 && v.is_finite();
        if !(self.critical_angle > 0.0 && self.critical_angle <= std::f64::consts::FRAC_PI_2) {
            return bad("critical_angle must be in (0, π/2]");
        }
        if !(self.contact_tolerance >= 0.0 && self.contact_tolerance.is_finite()) {
            return bad("contact_tolerance must be finite and ≥ 0");
        }
        for (v, name) in [
            (self.spacing, "spacing"),
            (self.tip_radius, "tip_radius"),
            (self.tip_length, "tip_length"),
            (self.contact_gap, "contact_gap"),
            (self.branch_radius, "branch_radius"),
            (self.max_radius, "max_radius"),
            (self.base_radius, "base_radius"),
            (self.base_height, "base_height"),
            (self.clearance, "clearance"),
            (self.min_height, "min_height"),
            (self.max_merge_distance, "max_merge_distance"),
        ] {
            if !pos(v) {
                return Err(AmError::InvalidOption(format!(
                    "{name} must be finite and > 0"
                )));
            }
        }
        if !(self.contact_depth >= 0.0 && self.contact_depth.is_finite()) {
            return bad("contact_depth must be finite and ≥ 0");
        }
        if self.tip_radius > self.branch_radius {
            return bad("tip_radius must be ≤ branch_radius");
        }
        if let Some(r) = &self.raft
            && !(pos(r.thickness) && r.margin >= 0.0 && r.margin.is_finite())
        {
            return bad("raft thickness must be > 0 and margin ≥ 0");
        }
        if !(3..=64).contains(&self.sides) {
            return bad("sides must be in 3..=64");
        }
        if self.max_points == 0 {
            return bad("max_points must be ≥ 1");
        }
        Ok(())
    }
}

/// Where a support point came from.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum PointKind {
    /// A grid point on an overhang face.
    Overhang,
    /// A face centroid filling a small region or strip the grid missed.
    Region,
    /// An island vertex (local minimum, note §1.2).
    Island,
}

/// One support point and its contact tip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportPoint {
    /// Point on the part, plate frame.
    pub contact: Point3,
    /// Unit tip axis, from the contact into the support (within the branch angle of −Z).
    pub axis: Vec3,
    /// Face the point lies on (`None` for islands).
    pub face: Option<FaceId>,
    /// How it was found.
    pub kind: PointKind,
    /// The tree node at the lower end of its tip.
    pub node: u32,
}

/// Why a support point has no support.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum Unsupported {
    /// No room for a contact tip (a narrow gap, an inner corner, too close to the plate).
    NoRoomForTip,
    /// The branch could not reach the plate or the part (enclosed below).
    Blocked,
}

/// A support point left without support.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnsupportedPoint {
    /// Point on the part, plate frame.
    pub contact: Point3,
    /// Face it lies on (`None` for islands).
    pub face: Option<FaceId>,
    /// How it was found.
    pub kind: PointKind,
    /// Why it has no support.
    pub reason: Unsupported,
}

/// Where a branch ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Foot {
    /// On the plate or the raft: a base cone from the node down to the ground, unless the
    /// node is on it.
    Plate {
        /// Radius of the base cone on the ground, mm.
        base_radius: f64,
    },
    /// On an upward face of the part, through a tip.
    Part {
        /// The face.
        face: FaceId,
        /// The landing point on it.
        point: Point3,
        /// Its unit normal (the foot tip's axis points against it).
        normal: Vec3,
    },
}

/// A node of the support tree (plate frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TreeNode {
    /// Position.
    pub position: Point3,
    /// Branch radius here.
    pub radius: f64,
    /// Contact tips carried.
    pub tips: u32,
    /// The next node towards the ground.
    pub down: Option<u32>,
    /// Set on the last node of a branch.
    pub foot: Option<Foot>,
}

/// Kind of a branch segment.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SegmentKind {
    /// Contact tip (part → first node).
    Tip,
    /// Branch between two nodes.
    Branch,
    /// Base cone on the plate or raft.
    Base,
    /// Tip from a node onto the part.
    FootTip,
}

/// One frustum of the support: axis from `a` (radius `ra`) to `b` (radius `rb`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    /// Upper end.
    pub a: Point3,
    /// Lower end.
    pub b: Point3,
    /// Radius at `a`.
    pub ra: f64,
    /// Radius at `b`.
    pub rb: f64,
    /// What it is.
    pub kind: SegmentKind,
}

impl Segment {
    /// Angle of the axis from vertical, rad.
    pub fn angle_from_vertical(&self) -> f64 {
        let d = self.a - self.b;
        d.truncate().length().atan2(d.z.abs())
    }
}

/// Counts and sizes of a support tree.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct SupportStats {
    /// Support points with a support.
    pub points: usize,
    /// Support points without one (`no_room + blocked`).
    pub unsupported: usize,
    /// … of which had no room for a contact tip.
    pub no_room: usize,
    /// … of which could not reach the plate or the part.
    pub blocked: usize,
    /// Overhang points lower than [`TreeOpts::min_height`] above the ground: no support needed.
    pub near_plate: usize,
    /// Contacts with the part: tips under the support points plus feet on the part.
    pub contacts: usize,
    /// Branches ending on the part.
    pub part_feet: usize,
    /// Branches ending on the plate or raft.
    pub plate_feet: usize,
    /// Merges of two branches.
    pub merges: usize,
    /// Support volume (tips, branches, bases, raft), mm³. Joint spheres are not counted (they
    /// lie mostly inside the branches they join).
    pub volume: f64,
    /// Raft volume (part of `volume`), mm³.
    pub raft_volume: f64,
    /// Total axis length of tips and branches, mm.
    pub length: f64,
    /// Steepest segment, rad from vertical.
    pub max_angle: f64,
    /// Preview triangles.
    pub triangles: usize,
    /// Point pitch actually used (≥ the requested one, see `max_points`), mm.
    pub spacing: f64,
    /// Run time: points, tree, mesh.
    pub timings: [Duration; 3],
}

/// The support preview of one item.
#[derive(Clone, Debug)]
pub struct SupportTree {
    /// Body-local → plate transform of the item.
    pub transform: Transform,
    /// The options used.
    pub opts: TreeOpts,
    /// Height the branches stand on: 0, or the raft top.
    pub ground: f64,
    /// Supported points, in sampling order.
    pub points: Vec<SupportPoint>,
    /// Points left without support.
    pub unsupported: Vec<UnsupportedPoint>,
    /// Tree nodes (only those of supported branches).
    pub nodes: Vec<TreeNode>,
    /// Raft outline (CCW, plate frame) when there is a raft.
    pub raft: Option<Vec<DVec2>>,
    /// A raft was asked for but the item is too low for it (or has no plate feet).
    pub raft_skipped: bool,
    /// The item was lifted off the plate (its bottom needs support too).
    pub elevated: bool,
    /// Preview mesh, plate frame (tips stop `contact_gap` short of the part).
    pub mesh: IndexedMesh,
    /// Counts and sizes.
    pub stats: SupportStats,
}

impl SupportTree {
    /// Every frustum of the support (tips, branches, bases, foot tips) as in the preview.
    pub fn segments(&self) -> Vec<Segment> {
        mesh::segments(self, self.opts.contact_gap)
    }

    /// The node a point's path ends at, and how it ends (`None`: not connected, never the
    /// case for a point in [`SupportTree::points`]).
    pub fn foot_of(&self, point: &SupportPoint) -> Option<(u32, Foot)> {
        let mut n = point.node;
        for _ in 0..=self.nodes.len() {
            let node = self.nodes.get(n as usize)?;
            if let Some(f) = node.foot {
                return Some((n, f));
            }
            n = node.down?;
        }
        None
    }

    /// The support as a slicer needs it: the preview geometry with the tips reaching
    /// [`TreeOpts::contact_depth`] into the part (resin "export with supports").
    pub fn export_mesh(&self) -> IndexedMesh {
        mesh::build(self, -self.opts.contact_depth).0
    }
}

/// The part in the plate frame with its index, for the collision tests.
pub(crate) struct Part {
    pub(crate) spatial: MeshSpatial,
}

/// Support preview of `m` placed with `t` (body-local → plate).
///
/// # Errors
/// [`AmError::InvalidOption`] for out-of-range options, [`AmError::NotRigid`] for a non-rigid
/// transform, [`AmError::Cancelled`].
pub fn generate_supports(
    m: &IndexedMesh,
    t: &Transform,
    opts: &TreeOpts,
    ctx: &JobCtx,
) -> Result<SupportTree, AmError> {
    opts.validate()?;
    let det = t.matrix3.determinant();
    if det.is_nan() || (det - 1.0).abs() >= 1e-6 {
        return Err(AmError::NotRigid);
    }
    let t0 = Instant::now();
    ctx.progress_msg(0.0, "Finding support points");
    let ov = OverhangOpts {
        critical_angle: opts.critical_angle,
        contact_tolerance: opts.contact_tolerance,
        support: None,
    };
    let (class, _) = classify_faces(m, t, &ov, ctx)?;
    // The part in the plate frame (one parallel pass) and its index for the collision tests.
    let positions: Vec<DVec3> = m
        .positions
        .par_iter()
        .map(|&p| t.transform_point3(p))
        .collect();
    let pm = IndexedMesh::new(positions, m.tris.clone())?;
    let z: Vec<f64> = pm.positions.iter().map(|p| p.z).collect();
    let (z_min, _) = min_max(&z);
    let elevated = z_min > opts.contact_tolerance + crate::overhang::LINEAR_GUARD;
    ctx.checkpoint()?;
    let spatial = MeshSpatial::build(Arc::new(pm), &BvhOpts::default(), &ctx.sub(0.05, 0.15))?;
    let part = Part { spatial };
    let pm: &IndexedMesh = part.spatial.mesh();

    let raft_fits = opts
        .raft
        .as_ref()
        .is_some_and(|r| z_min >= r.thickness + opts.clearance);
    let ground = match (&opts.raft, raft_fits) {
        (Some(r), true) => r.thickness,
        _ => 0.0,
    };

    let (mut samples, spacing) =
        points::sample(pm, &class, z_min, elevated, opts, &ctx.sub(0.15, 0.3))?;
    let before = samples.len();
    samples.retain(|s| s.contact.z - ground >= opts.min_height);
    let near_plate = before - samples.len();
    let t_points = t0.elapsed();
    ctx.progress_msg(0.3, "Growing the support tree");
    let t1 = Instant::now();
    let built = tree::grow(&part, &samples, opts, ground, &ctx.sub(0.3, 0.9))?;
    let t_tree = t1.elapsed();
    ctx.progress_msg(0.9, "Building the preview mesh");
    let t2 = Instant::now();

    let plate_feet: Vec<&TreeNode> = built
        .nodes
        .iter()
        .filter(|n| matches!(n.foot, Some(Foot::Plate { .. })))
        .collect();
    let raft = if raft_fits && !plate_feet.is_empty() {
        opts.raft.as_ref().map(|r| {
            mesh::raft_outline(
                plate_feet.iter().map(|n| n.position.truncate()),
                opts.base_radius + r.margin,
            )
        })
    } else {
        None
    };
    let raft_skipped = opts.raft.is_some() && raft.is_none();
    let mut tree = SupportTree {
        transform: *t,
        opts: opts.clone(),
        ground,
        points: built.points,
        unsupported: built.unsupported,
        nodes: built.nodes,
        raft,
        raft_skipped,
        elevated,
        mesh: IndexedMesh::default(),
        stats: SupportStats::default(),
    };
    let (mesh, volume, raft_volume) = mesh::build(&tree, opts.contact_gap);
    let segs = tree.segments();
    let part_feet = tree
        .nodes
        .iter()
        .filter(|n| matches!(n.foot, Some(Foot::Part { .. })))
        .count();
    let plate_feet = tree
        .nodes
        .iter()
        .filter(|n| matches!(n.foot, Some(Foot::Plate { .. })))
        .count();
    tree.stats = SupportStats {
        points: tree.points.len(),
        unsupported: tree.unsupported.len(),
        no_room: tree
            .unsupported
            .iter()
            .filter(|u| u.reason == Unsupported::NoRoomForTip)
            .count(),
        blocked: tree
            .unsupported
            .iter()
            .filter(|u| u.reason == Unsupported::Blocked)
            .count(),
        near_plate,
        contacts: tree.points.len() + part_feet,
        part_feet,
        plate_feet,
        merges: built.merges,
        volume,
        raft_volume,
        length: segs
            .iter()
            .filter(|s| s.kind != SegmentKind::Base)
            .map(|s| (s.a - s.b).length())
            .sum(),
        max_angle: segs
            .iter()
            .map(Segment::angle_from_vertical)
            .fold(0.0, f64::max),
        triangles: mesh.tris.len(),
        spacing,
        timings: [t_points, t_tree, t2.elapsed()],
    };
    tree.mesh = mesh;
    ctx.progress(1.0);
    Ok(tree)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::{MachineKey, MachineLibrary};

    fn machine(key: &str) -> Machine {
        MachineLibrary::builtin()
            .get(&MachineKey(key.to_owned()))
            .cloned()
            .unwrap()
    }

    #[test]
    fn options_follow_the_machine() {
        let mars = machine("builtin:elegoo/mars-3-pro");
        let ke = machine("builtin:creality/ender-3-v3-ke");
        let r = TreeOpts::for_machine(&mars, &AnalysisSettings::for_machine(&mars));
        assert_eq!(r.style, SupportStyle::Resin);
        assert!(r.raft.is_some());
        r.validate().unwrap();
        let f = TreeOpts::for_machine(&ke, &AnalysisSettings::for_machine(&ke));
        assert_eq!(f.style, SupportStyle::Fff);
        assert!(f.raft.is_none());
        assert!((f.contact_gap - 0.2).abs() < 1e-12);
        f.validate().unwrap();
        assert!((f.branch_angle() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!((f.radius_for(4) - 2.0).abs() < 1e-12);
        assert!((f.radius_for(100) - 4.0).abs() < 1e-12);
    }

    #[test]
    fn invalid_options_are_refused() {
        let base = TreeOpts::resin(0.7, 0.025);
        type Edit = Box<dyn Fn(&mut TreeOpts)>;
        let cases: Vec<Edit> = vec![
            Box::new(|o| o.spacing = 0.0),
            Box::new(|o| o.critical_angle = 0.0),
            Box::new(|o| o.tip_radius = 2.0),
            Box::new(|o| o.contact_gap = f64::NAN),
            Box::new(|o| o.sides = 2),
            Box::new(|o| o.contact_depth = -1.0),
            Box::new(|o| {
                o.raft = Some(RaftOpts {
                    thickness: 0.0,
                    margin: 1.0,
                });
            }),
        ];
        for f in cases {
            let mut o = base.clone();
            f(&mut o);
            assert!(matches!(o.validate(), Err(AmError::InvalidOption(_))));
        }
    }
}
