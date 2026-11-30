//! Resolution of loft inputs into S20 loft sections and guides, with the name source of every
//! section curve (S04 SOL-11).
//!
//! A section is one of:
//! - a sketch **profile** (its region's outer loop; holes are ignored with a warning);
//! - a **face** of a body (its outer wire; planar or not);
//! - a **chain of sketch curves** (the picked curve grown over connected curves where exactly two
//!   meet, plus [`LoftSection::more`](super::LoftSection::more));
//! - a **chain of body edges** (the picked edge grown through vertices where exactly two of the
//!   body's edges meet, plus `more`);
//! - a **point**: a sketch point or a body vertex (first or last section only).
//!
//! Rails and the centerline are sketch curves or body edges (chain selection as above), one
//! connected curve each.

use amg_brep::geom::Tag;
use amg_brep::robust::loft::SectionInput;
use amg_brep::{BrepKernel, EdgeId, FaceId, Shape};
use amg_core::{Plane, Point3, Vec3};
use amg_doc::naming::NameSource;
use amg_doc::stub::SketchEntityKey;
use amg_doc::{BodyId, EntityRef, FeatureError, RecomputeCtx, TopoKind};
use amg_sketch::EntityId;

use crate::solid::common::{input_solid, warning};
use crate::solid::error::kerr;
use crate::solid::profile::{
    ProfileSource, cap_source, face_edge_source, profile_faces, tag_source,
};
use crate::solid::sweep::path::{Anchor, Chain, Pick, Seg, invalid, resolve_curves};

/// Field name of section errors.
pub(super) const SECTIONS: &str = "sections";

/// One section curve as given, with the name source of the faces lofted from it.
#[derive(Clone, Debug)]
pub(super) struct Original {
    pub(super) seg: Seg,
    pub(super) source: Option<NameSource>,
}

/// A resolved section.
#[derive(Clone, Debug)]
pub(super) struct Resolved {
    /// What S20's builder gets.
    pub(super) input: SectionInput,
    /// The section's curves (empty for a point; for a face every edge, holes included).
    pub(super) originals: Vec<Original>,
    /// The cap name source (`Region(p)`, `Sel(r)`, or the chain's curves).
    pub(super) cap: Option<NameSource>,
    /// The body faces bordering the section (for `Tangent` / `Smooth` end conditions).
    pub(super) adjacent: Option<Adjacent>,
    /// A representative point (the centre of the section's box, or the point).
    pub(super) centre: Point3,
}

/// The section's place on a body.
#[derive(Clone, Debug)]
pub(super) struct Adjacent {
    /// The body's shape.
    pub(super) shape: Shape,
    /// The faces bordering every section edge, the section's own face excluded.
    pub(super) faces: Vec<FaceId>,
    /// The section's own face (a face section).
    pub(super) own: Option<FaceId>,
}

/// The curves of `edges` of `shape`, each with its body edge name.
fn edge_originals(
    ctx: &RecomputeCtx<'_>,
    body: BodyId,
    shape: &Shape,
    edges: &[EdgeId],
) -> Result<Vec<Original>, FeatureError> {
    let mut out = Vec::with_capacity(edges.len());
    for &e in edges {
        let Some((curve, t0, t1)) = shape.curve(e) else {
            continue;
        };
        // Degenerate edges (a cone's apex) have no length: they can't carry a lateral face.
        let Ok(seg) = Seg::new(curve, t0, t1, Tag(u64::from(e.0)), SECTIONS) else {
            continue;
        };
        out.push(Original {
            seg,
            source: face_edge_source(ctx, body, Tag(u64::from(e.0))),
        });
    }
    Ok(out)
}

/// The faces bordering every one of `edges` (`own` excluded).
fn adjacent_faces(shape: &Shape, edges: &[EdgeId], own: Option<FaceId>) -> Vec<FaceId> {
    let mut faces: Vec<FaceId> = Vec::new();
    for &e in edges {
        for &f in shape.edge_faces(e) {
            if Some(f) != own && !faces.contains(&f) {
                faces.push(f);
            }
        }
    }
    faces
}

fn centre_of(segs: &[Seg]) -> Point3 {
    let mut lo = Vec3::splat(f64::INFINITY);
    let mut hi = Vec3::splat(f64::NEG_INFINITY);
    for s in segs {
        for k in 0..=8 {
            let p = s.point(s.length() * f64::from(k) / 8.0);
            lo = lo.min(p);
            hi = hi.max(p);
        }
    }
    (lo + hi) * 0.5
}

/// Some plane through `centre` for chain ordering (only the start of a loop depends on it).
fn plane_at(centre: Point3, segs: &[Seg]) -> Result<Plane, FeatureError> {
    // The normal of the polygon through a few points of the curves (Newell); any axis if flat.
    let pts: Vec<Point3> = segs
        .iter()
        .flat_map(|s| (0..4).map(move |k| s.point(s.length() * f64::from(k) / 4.0)))
        .collect();
    let mut n = Vec3::ZERO;
    for (i, p) in pts.iter().enumerate() {
        let q = pts[(i + 1) % pts.len()];
        n += (*p - centre).cross(q - centre);
    }
    let normal = amg_core::Dir3::new(n, &amg_core::Tolerance::DEFAULT).unwrap_or(amg_core::Dir3::Z);
    Ok(Plane::from_normal(centre, normal))
}

/// The picks as one connected chain (any pick order) and its wire.
fn chain_wire(
    k: &dyn BrepKernel,
    ctx: &RecomputeCtx<'_>,
    segs: &[Seg],
    plane: Option<Plane>,
    field: &'static str,
) -> Result<(Chain, Shape), FeatureError> {
    let centre = centre_of(segs);
    let plane = match plane {
        Some(p) => p,
        None => plane_at(centre, segs)?,
    };
    let chain = Chain::order(segs, &Anchor { plane, centre }, field)?;
    let wire = k
        .make_wire(&chain.kernel_segs(), ctx.tolerance())
        .map_err(kerr)?;
    Ok((chain, wire.shape))
}

/// The edges of `shape` connected to `seeds` through vertices where exactly two of the shape's
/// edges meet (a wire body: the whole wire; a solid: the seeds alone).
fn edge_chain(shape: &Shape, seeds: &[EdgeId]) -> Vec<EdgeId> {
    let mut out = seeds.to_vec();
    let mut i = 0;
    while i < out.len() {
        for v in shape.edge_vertices(out[i]) {
            let at = shape.vertex_edges(v);
            if at.len() == 2 {
                for &e in at {
                    if !out.contains(&e) {
                        out.push(e);
                    }
                }
            }
        }
        i += 1;
    }
    out
}

/// Body edges of `refs` (all of one body) grown into a chain.
fn body_edges(
    ctx: &RecomputeCtx<'_>,
    refs: &[&EntityRef],
    field: &'static str,
) -> Result<(BodyId, Vec<EdgeId>), FeatureError> {
    let mut body = None;
    let mut seeds = Vec::new();
    for r in refs {
        let EntityRef::Topo(t) = r else {
            ctx.highlight([(*r).clone()]);
            return Err(invalid(
                field,
                "mix no sketch curves with body edges in one curve",
            ));
        };
        let found = ctx
            .resolve(t)
            .inspect_err(|_| ctx.highlight([(*r).clone()]))?;
        if body.is_some_and(|b| b != found.body) {
            return Err(invalid(field, "the edges of one curve must be of one body"));
        }
        body = Some(found.body);
        seeds.push(EdgeId(found.index));
    }
    let body = body.ok_or_else(|| invalid(field, "select a curve"))?;
    let (shape, _) = input_solid(ctx, body)?;
    Ok((body, edge_chain(shape, &seeds)))
}

/// A connected curve (rail or centerline) of sketch curves or body edges, as a wire.
pub(super) fn guide_wire(
    k: &dyn BrepKernel,
    ctx: &RecomputeCtx<'_>,
    refs: &[EntityRef],
    field: &'static str,
) -> Result<Shape, FeatureError> {
    let Some(first) = refs.first() else {
        return Err(invalid(field, "select the curve"));
    };
    let segs: Vec<Seg> = match first {
        EntityRef::Topo(t) if t.kind == TopoKind::Edge => {
            let all: Vec<&EntityRef> = refs.iter().collect();
            let (body, edges) = body_edges(ctx, &all, field)?;
            let (shape, _) = input_solid(ctx, body)?;
            edge_originals(ctx, body, shape, &edges)?
                .into_iter()
                .map(|o| o.seg)
                .collect()
        }
        _ => resolve_curves(ctx, refs, true, field)?
            .into_iter()
            .map(|p| p.seg)
            .collect(),
    };
    let (_, wire) = chain_wire(k, ctx, &segs, None, field)?;
    Ok(wire)
}

/// The sketch curve picks of a section and their name sources.
fn sketch_section(
    k: &dyn BrepKernel,
    ctx: &RecomputeCtx<'_>,
    refs: &[EntityRef],
) -> Result<Resolved, FeatureError> {
    let picks: Vec<Pick> = resolve_curves(ctx, refs, true, SECTIONS)?;
    let mut plane = None;
    let mut keys: Vec<(amg_doc::SketchId, SketchEntityKey)> = Vec::new();
    let mut originals = Vec::with_capacity(picks.len());
    for p in &picks {
        let source = p.sketch.map(|(s, e): (amg_doc::SketchId, EntityId)| {
            keys.push((s, SketchEntityKey(u64::from(e.0))));
            if plane.is_none() {
                plane = ctx.sketch(s).ok().map(|g| g.plane);
            }
            tag_source(s, Tag(u64::from(e.0)))
        });
        originals.push(Original {
            seg: p.seg.clone(),
            source,
        });
    }
    let segs: Vec<Seg> = originals.iter().map(|o| o.seg.clone()).collect();
    let (_, wire) = chain_wire(k, ctx, &segs, plane, SECTIONS)?;
    let cap = keys.first().map(|(sketch, _)| {
        let mut outer: Vec<SketchEntityKey> = keys.iter().map(|(_, c)| *c).collect();
        outer.sort_unstable();
        outer.dedup();
        NameSource::Profile {
            sketch: *sketch,
            outer,
        }
    });
    Ok(Resolved {
        input: SectionInput::Wire(wire),
        originals,
        cap,
        adjacent: None,
        centre: centre_of(&segs),
    })
}

/// A chain of body edges as a section.
fn edge_section(
    k: &dyn BrepKernel,
    ctx: &RecomputeCtx<'_>,
    refs: &[EntityRef],
    key: u32,
) -> Result<Resolved, FeatureError> {
    let all: Vec<&EntityRef> = refs.iter().collect();
    let (body, edges) = body_edges(ctx, &all, SECTIONS)?;
    let (shape, _) = input_solid(ctx, body)?;
    let originals = edge_originals(ctx, body, shape, &edges)?;
    let segs: Vec<Seg> = originals.iter().map(|o| o.seg.clone()).collect();
    let (_, wire) = chain_wire(k, ctx, &segs, None, SECTIONS)?;
    Ok(Resolved {
        input: SectionInput::Wire(wire),
        cap: Some(NameSource::Selection { key }),
        adjacent: Some(Adjacent {
            shape: shape.clone(),
            faces: adjacent_faces(shape, &edges, None),
            own: None,
        }),
        centre: centre_of(&segs),
        originals,
    })
}

/// A face of a body as a section (its outer wire).
fn face_section(
    ctx: &RecomputeCtx<'_>,
    body: BodyId,
    face: FaceId,
    key: u32,
) -> Result<Resolved, FeatureError> {
    let (shape, _) = input_solid(ctx, body)?;
    let edges = shape.face_edges(face).to_vec();
    let originals = edge_originals(ctx, body, shape, &edges)?;
    if shape.face_wires(face).len() > 1 {
        ctx.warn(warning(
            "A loft section's holes are ignored: only its outer boundary is lofted.".into(),
        ));
    }
    let segs: Vec<Seg> = originals.iter().map(|o| o.seg.clone()).collect();
    Ok(Resolved {
        input: SectionInput::Face {
            shape: shape.clone(),
            face,
        },
        cap: Some(NameSource::Selection { key }),
        adjacent: Some(Adjacent {
            shape: shape.clone(),
            faces: adjacent_faces(shape, &edges, Some(face)),
            own: Some(face),
        }),
        centre: centre_of(&segs),
        originals,
    })
}

/// A sketch profile as a section (its region face; holes ignored).
fn profile_section(ctx: &RecomputeCtx<'_>, r: &EntityRef) -> Result<Resolved, FeatureError> {
    let mut faces = profile_faces(ctx, std::slice::from_ref(r))?;
    let f = faces
        .pop()
        .ok_or_else(|| invalid(SECTIONS, "the profile has no face"))?;
    let cap = cap_source(ctx, &f)?;
    let face = FaceId(0);
    if f.face.face_wires(face).len() > 1 {
        ctx.warn(warning(
            "A loft section's holes are ignored: only its outer boundary is lofted.".into(),
        ));
    }
    let mut originals = Vec::new();
    for &e in f.face.face_edges(face) {
        let Some((curve, t0, t1)) = f.face.curve(e) else {
            continue;
        };
        let seg = Seg::new(curve, t0, t1, Tag(u64::from(e.0)), SECTIONS)?;
        let source = f
            .edge_tags
            .iter()
            .find(|(x, _)| *x == e)
            .and_then(|(_, tag)| match &f.source {
                ProfileSource::Region { sketch, .. } => Some(tag_source(*sketch, *tag)),
                ProfileSource::Face { body, .. } => face_edge_source(ctx, *body, *tag),
                ProfileSource::Wall(_) => None,
            });
        originals.push(Original { seg, source });
    }
    let segs: Vec<Seg> = originals.iter().map(|o| o.seg.clone()).collect();
    Ok(Resolved {
        centre: centre_of(&segs),
        input: SectionInput::Face {
            shape: f.face.clone(),
            face,
        },
        originals,
        cap: Some(cap),
        adjacent: None,
    })
}

/// Resolves one section: `entity` plus `more` (further curves of a chain).
///
/// # Errors
/// `Invalid { field: "sections" }` for an unsupported entity or curve; resolution and kernel
/// errors.
pub(super) fn resolve(
    k: &dyn BrepKernel,
    ctx: &RecomputeCtx<'_>,
    entity: &EntityRef,
    more: &[EntityRef],
    index: usize,
) -> Result<Resolved, FeatureError> {
    let key = u32::try_from(index + 1).unwrap_or(u32::MAX);
    let all: Vec<EntityRef> = std::iter::once(entity.clone())
        .chain(more.iter().cloned())
        .collect();
    let r = match entity {
        EntityRef::Profile { .. } => profile_section(ctx, entity),
        EntityRef::Topo(t) if t.kind == TopoKind::Face => {
            let found = ctx.resolve(t)?;
            face_section(ctx, found.body, FaceId(found.index), t.key.max(key))
        }
        EntityRef::Topo(t) if t.kind == TopoKind::Edge => edge_section(k, ctx, &all, key),
        EntityRef::Topo(t) if t.kind == TopoKind::Vertex => {
            let found = ctx.resolve(t)?;
            let (shape, _) = input_solid(ctx, found.body)?;
            let p = shape.vertex_point(amg_brep::VertexId(found.index));
            Ok(point_section(p))
        }
        EntityRef::SketchCurve { .. } => sketch_section(k, ctx, &all),
        EntityRef::SketchPoint { sketch, point } => {
            let g = ctx.sketch(*sketch)?;
            let id = u32::try_from(point.0)
                .map(EntityId)
                .map_err(|_| invalid(SECTIONS, "unknown sketch point"))?;
            let p = g
                .sketch
                .point(id)
                .ok_or_else(|| invalid(SECTIONS, "a selected sketch point no longer exists"))?;
            Ok(point_section(g.plane.to_world(p)))
        }
        _ => Err(invalid(
            SECTIONS,
            "a section is a profile, a face, a chain of sketch curves or edges, or a point",
        )),
    };
    r.inspect_err(|_| ctx.highlight([entity.clone()]))
}

fn point_section(p: Point3) -> Resolved {
    Resolved {
        input: SectionInput::Point(p),
        originals: Vec::new(),
        cap: None,
        adjacent: None,
        centre: p,
    }
}

impl Resolved {
    /// The one body face a `Tangent` / `Smooth` end condition continues: the faces bordering
    /// the section, without planar faces holding the whole section, must leave exactly one.
    pub(super) fn tangent_face(&self) -> Result<(Shape, FaceId), String> {
        let Some(adj) = &self.adjacent else {
            return Err(
                "a tangent or smooth end needs a section on a body (a face or its edges)".into(),
            );
        };
        let holds_section = |f: FaceId| -> bool {
            match adj.shape.surface(f) {
                amg_brep::geom::Surface::Plane(pl) => self.originals.iter().all(|o| {
                    (0..=4).all(|k| {
                        let p = o.seg.point(o.seg.length() * f64::from(k) / 4.0);
                        pl.signed_distance(p).abs() <= 1e-6 * (1.0 + o.seg.length())
                    })
                }),
                _ => false,
            }
        };
        let faces: Vec<FaceId> = adj
            .faces
            .iter()
            .copied()
            .filter(|f| Some(*f) == adj.own || !holds_section(*f))
            .filter(|f| Some(*f) != adj.own)
            .collect();
        match faces.as_slice() {
            [f] => Ok((adj.shape.clone(), *f)),
            [] => Err("no face borders the section to be tangent to".into()),
            _ => Err(format!(
                "{} faces border the section; a tangent or smooth end continues exactly one \
                 (e.g. pick a cylinder's end face)",
                faces.len()
            )),
        }
    }

    /// Whether the section is a point.
    pub(super) fn is_point(&self) -> bool {
        matches!(self.input, SectionInput::Point(_))
    }
}
