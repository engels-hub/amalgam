//! IO-18: `<b:beamlattice>` inside a `<mesh>` (Beam Lattice extension 1.2.0 and its balls
//! namespace) → [`RawLattice`], with every MUST of the extension checked in strict mode
//! (the suite 7 negative cases) and index ranges checked always.

use quick_xml::events::BytesStart;

use super::{A, Ev, Object, Parse, PropGroup};
use crate::error::IoError;
use crate::lattice::{BallMode, BeamCap};
use crate::scene::ObjectKind;
use crate::threemf::xml::{NS_BALLS, NS_BEAM, parse_id, parse_index, parse_number, trim};

/// Clipping of a lattice by another mesh object.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Clipping {
    /// Keep what is inside the clipping mesh.
    Inside,
    /// Keep what is outside.
    Outside,
}

/// A beam as read (radii and caps resolved against the lattice defaults).
#[derive(Copy, Clone, Debug)]
pub(crate) struct RawBeam {
    pub v: [u32; 2],
    pub r: [f64; 2],
    pub cap: [BeamCap; 2],
}

/// A ball as read (radius resolved against `ballradius`).
#[derive(Copy, Clone, Debug)]
pub(crate) struct RawBall {
    pub vindex: u32,
    pub r: f64,
}

/// A `<b:beamlattice>` as read: indices refer to the mesh's vertices.
#[derive(Clone, Debug)]
pub(crate) struct RawLattice {
    pub min_length: f64,
    pub ball_mode: BallMode,
    pub ball_radius: Option<f64>,
    pub clipping: Option<(Clipping, u32)>,
    pub beams: Vec<RawBeam>,
    pub balls: Vec<RawBall>,
    /// Beams dropped in normal mode (invalid radius, one vertex twice).
    pub dropped: u64,
}

/// Lattice-level attributes needed while reading the children.
struct Defaults {
    /// `None` when the lattice radius is missing or not positive (normal mode).
    radius: Option<f64>,
    cap: BeamCap,
    /// Effective property group: lattice `pid`, else the object's.
    pid: Option<u32>,
    ball_radius: Option<f64>,
}

fn cap_of(s: &str) -> Option<BeamCap> {
    BeamCap::parse(trim(s))
}

impl Parse<'_, '_> {
    /// Number of entries of property group `pid`, if it is an indexable group defined before.
    fn group_len(&self, pid: u32) -> Option<usize> {
        match self.out.groups.get(&pid) {
            Some(PropGroup::Texture2d { .. }) | None => None,
            Some(g) => Some(g.len()),
        }
    }

    /// Strict: `pid` (if any) is a property group defined before, and the indices are in it.
    fn check_props(
        &self,
        what: &str,
        pid: Option<u32>,
        indices: &[Option<u32>],
        off: usize,
    ) -> Result<(), IoError> {
        if !self.strict {
            return Ok(());
        }
        let used = indices.iter().any(Option::is_some);
        let Some(pid) = pid else {
            if used {
                return Err(self.err(off, format!("{what} has property indices but no pid")));
            }
            return Ok(());
        };
        let len = self.group_len(pid).ok_or_else(|| {
            self.err(
                off,
                format!("{what} refers to pid {pid}, which is not a property group defined before"),
            )
        })?;
        if let Some(i) = indices.iter().flatten().find(|&&i| i as usize >= len) {
            return Err(self.err(
                off,
                format!("{what} has property index {i}, beyond the {len} entries of group {pid}"),
            ));
        }
        Ok(())
    }

    /// A positive number (strict: > 0; normal mode: `None` for ≤ 0).
    fn positive(&self, raw: &str, what: &str, off: usize) -> Result<Option<f64>, IoError> {
        let v = parse_number(raw, self.strict).map_err(|m| self.err(off, m))?;
        if v > 0.0 {
            return Ok(Some(v));
        }
        if self.strict {
            return Err(self.err(off, format!("{what} {v} is not positive")));
        }
        Ok(None)
    }

    /// A mesh object referenced by `clippingmesh` / `representationmesh`: defined before (in
    /// this part), not this object, a mesh without a beam lattice.
    fn mesh_reference(
        &self,
        raw: &str,
        what: &str,
        obj: &Object,
        off: usize,
    ) -> Result<u32, IoError> {
        let id = parse_id(raw).map_err(|m| self.err(off, m))?;
        if !self.strict {
            return Ok(id);
        }
        if id == obj.id {
            return Err(self.err(off, format!("the {what} {id} is the object itself")));
        }
        match self.out.objects.get(&id).map(|o| &o.content) {
            None => Err(self.err(
                off,
                format!("the {what} {id} is not an object defined before"),
            )),
            Some(super::Content::Mesh(m)) if m.lattice.is_some() => {
                Err(self.err(off, format!("the {what} {id} has a beam lattice itself")))
            }
            Some(super::Content::Mesh(_)) => Ok(id),
            Some(_) => Err(self.err(off, format!("the {what} {id} is not a mesh object"))),
        }
    }

    /// Reads a `<b:beamlattice>` whose start (or empty element) was just read. `vertices` is
    /// the mesh's vertex count.
    pub(super) fn beamlattice(
        &mut self,
        e: &BytesStart<'_>,
        off: usize,
        empty: bool,
        obj: &Object,
        vertices: usize,
    ) -> Result<RawLattice, IoError> {
        let attrs = self.x.attrs(e, off, self.strict)?;
        self.only(
            &attrs,
            &[
                "minlength",
                "radius",
                "clippingmode",
                "clippingmesh",
                "representationmesh",
                "pid",
                "pindex",
                "cap",
            ],
            off,
            "beamlattice",
        )?;
        if self.strict && !matches!(obj.kind, ObjectKind::Model | ObjectKind::SolidSupport) {
            return Err(self.err(
                off,
                format!(
                    "object {} has a beam lattice but is not of type model or solidsupport",
                    obj.id
                ),
            ));
        }
        let min_length = match Self::get(&attrs, "minlength") {
            Some(v) => {
                let v = parse_number(v, self.strict).map_err(|m| self.err(off, m))?;
                if self.strict && v < 0.0 {
                    return Err(self.err(off, format!("minlength {v} is negative")));
                }
                v
            }
            None if self.strict => {
                return Err(self.err(off, "<beamlattice> needs attribute minlength"));
            }
            None => 0.0,
        };
        let radius = match Self::get(&attrs, "radius") {
            Some(v) => self.positive(v, "radius", off)?,
            None if self.strict => {
                return Err(self.err(off, "<beamlattice> needs attribute radius"));
            }
            None => None,
        };
        let cap = match Self::get(&attrs, "cap") {
            Some(c) => match cap_of(c) {
                Some(c) => c,
                None if self.strict => {
                    return Err(self.err(off, format!("unknown cap mode {c:?}")));
                }
                None => BeamCap::Sphere,
            },
            None => BeamCap::Sphere,
        };
        let clipping_mode = match Self::get(&attrs, "clippingmode").map(trim) {
            None | Some("none") => None,
            Some("inside") => Some(Clipping::Inside),
            Some("outside") => Some(Clipping::Outside),
            Some(c) if self.strict => {
                return Err(self.err(off, format!("unknown clipping mode {c:?}")));
            }
            Some(_) => None,
        };
        let clipping_mesh = Self::get(&attrs, "clippingmesh")
            .map(|v| self.mesh_reference(v, "clipping mesh", obj, off))
            .transpose()?;
        if self.strict && clipping_mode.is_some() && clipping_mesh.is_none() {
            return Err(self.err(off, "a clipping mode needs a clippingmesh"));
        }
        if let Some(v) = Self::get(&attrs, "representationmesh") {
            self.mesh_reference(v, "representation mesh", obj, off)?;
        }
        let pid = Self::get(&attrs, "pid")
            .map(parse_id)
            .transpose()
            .map_err(|m| self.err(off, m))?;
        let pindex = Self::get(&attrs, "pindex")
            .map(parse_index)
            .transpose()
            .map_err(|m| self.err(off, m))?;
        if self.strict && pid.is_some() && obj.pid.is_none() {
            return Err(self.err(
                off,
                format!("the beam lattice has a pid but object {} has none", obj.id),
            ));
        }
        let eff_pid = pid.or(obj.pid);
        self.check_props("the beam lattice", eff_pid, &[pindex], off)?;
        let ball_mode = match Self::get_ns(&attrs, NS_BALLS, "ballmode").map(trim) {
            None => BallMode::None,
            Some(m) => match BallMode::parse(m) {
                Some(m) => m,
                None if self.strict => {
                    return Err(self.err(off, format!("unknown ball mode {m:?}")));
                }
                None => BallMode::None,
            },
        };
        let ball_radius = match Self::get_ns(&attrs, NS_BALLS, "ballradius") {
            Some(v) => self.positive(v, "ballradius", off)?,
            None => None,
        };
        if self.strict && ball_mode != BallMode::None && ball_radius.is_none() {
            return Err(self.err(off, "a ball mode other than none needs a ballradius"));
        }
        let mut out = RawLattice {
            min_length,
            ball_mode,
            ball_radius,
            clipping: clipping_mode.zip(clipping_mesh),
            beams: Vec::new(),
            balls: Vec::new(),
            dropped: 0,
        };
        let defaults = Defaults {
            radius,
            cap,
            pid: eff_pid,
            ball_radius,
        };
        // (beamset refs, ballrefs) for the range checks once the lists are complete.
        let mut refs: Vec<(u32, usize)> = Vec::new();
        let mut ballrefs: Vec<(u32, usize)> = Vec::new();
        let mut seen_beams = false;
        if !empty {
            loop {
                self.ctx.checkpoint()?;
                match self.x.next()? {
                    Ev::Start(c, coff) if self.child_is(&c, NS_BEAM, "beams") => {
                        if self.strict && seen_beams {
                            return Err(self.err(coff, "more than one <beams>"));
                        }
                        seen_beams = true;
                        self.beams(&defaults, obj, vertices, &mut out)?;
                    }
                    Ev::Empty(c, coff) if self.child_is(&c, NS_BEAM, "beams") => {
                        if self.strict && seen_beams {
                            return Err(self.err(coff, "more than one <beams>"));
                        }
                        seen_beams = true;
                    }
                    Ev::Start(c, coff) if self.child_is(&c, NS_BEAM, "beamsets") => {
                        self.beamsets(&mut refs, &mut ballrefs, coff)?;
                    }
                    Ev::Start(c, _) if self.child_is(&c, NS_BALLS, "balls") => {
                        self.balls(&defaults, obj, vertices, &mut out)?;
                    }
                    Ev::Empty(c, coff) if self.child_is(&c, NS_BALLS, "balls") => {
                        if self.strict {
                            return Err(self.err(coff, "<balls> needs at least one <ball>"));
                        }
                    }
                    Ev::Empty(c, _) if self.child_is(&c, NS_BEAM, "beamsets") => {}
                    Ev::Start(c, coff) => {
                        let (ns, local) = self.x.element_ns(&c);
                        self.lattice_unknown(&ns, &local, coff, false)?;
                    }
                    Ev::Empty(c, coff) => {
                        let (ns, local) = self.x.element_ns(&c);
                        self.lattice_unknown(&ns, &local, coff, true)?;
                    }
                    Ev::Text(t) => {
                        if self.strict && !trim(&t).is_empty() {
                            return Err(self.err(self.x.pos(), "unexpected text in <beamlattice>"));
                        }
                    }
                    Ev::End(_) => break,
                    Ev::Eof => return Err(self.err(off, "<beamlattice> is not closed")),
                }
            }
        }
        if self.strict && !seen_beams {
            return Err(self.err(off, "<beamlattice> needs <beams>"));
        }
        let n_beams = out.beams.len() + out.dropped as usize;
        if let Some((i, at)) = refs.iter().find(|(i, _)| *i as usize >= n_beams) {
            return Err(self.err(
                *at,
                format!("beamset ref {i} is beyond the {n_beams} beams"),
            ));
        }
        if let Some((i, at)) = ballrefs
            .iter()
            .find(|(i, _)| *i as usize >= out.balls.len())
        {
            return Err(self.err(
                *at,
                format!(
                    "beamset ballref {i} is beyond the {} balls",
                    out.balls.len()
                ),
            ));
        }
        if self.strict && !out.balls.is_empty() {
            let mut end = vec![false; vertices];
            for b in &out.beams {
                end[b.v[0] as usize] = true;
                end[b.v[1] as usize] = true;
            }
            if let Some(b) = out.balls.iter().find(|b| !end[b.vindex as usize]) {
                return Err(self.err(
                    off,
                    format!("ball at vertex {} is not the end of a beam", b.vindex),
                ));
            }
        }
        Ok(out)
    }

    /// Unknown element inside the lattice: an error in strict mode if it is in one of the
    /// lattice namespaces, else skipped like any foreign element.
    fn lattice_unknown(
        &mut self,
        ns: &Option<String>,
        local: &str,
        off: usize,
        empty: bool,
    ) -> Result<(), IoError> {
        let ours = matches!(ns.as_deref(), Some(NS_BEAM | NS_BALLS));
        if ours && self.strict {
            return Err(self.err(
                off,
                format!("unexpected element <{local}> in <beamlattice>"),
            ));
        }
        if ours {
            if !empty {
                self.x.skip()?;
            }
            return Ok(());
        }
        self.unknown(ns, local, off, empty)
    }

    fn beams(
        &mut self,
        d: &Defaults,
        obj: &Object,
        vertices: usize,
        out: &mut RawLattice,
    ) -> Result<(), IoError> {
        let strict = self.strict;
        self.children(|p, e, off, attrs| {
            if !p.child_is(e, NS_BEAM, "beam") {
                return Ok(false);
            }
            beam(p, d, obj, vertices, off, attrs, strict, out)?;
            Ok(true)
        })?;
        Ok(())
    }

    fn balls(
        &mut self,
        d: &Defaults,
        obj: &Object,
        vertices: usize,
        out: &mut RawLattice,
    ) -> Result<(), IoError> {
        let strict = self.strict;
        let start = self.x.pos();
        let mut any = false;
        self.children(|p, e, off, attrs| {
            if !p.child_is(e, NS_BALLS, "ball") {
                return Ok(false);
            }
            any = true;
            p.only(attrs, &["vindex", "r", "p", "pid"], off, "ball")?;
            let vindex =
                parse_index(p.req(attrs, "vindex", off, "ball")?).map_err(|m| p.err(off, m))?;
            if vindex as usize >= vertices {
                return Err(p.err(
                    off,
                    format!("ball vindex {vindex} is beyond the {vertices} vertices"),
                ));
            }
            let r = match Self::get(attrs, "r") {
                Some(v) => p.positive(v, "ball radius", off)?,
                None => d.ball_radius,
            };
            let pid = Self::get(attrs, "pid")
                .map(parse_id)
                .transpose()
                .map_err(|m| p.err(off, m))?;
            let pi = Self::get(attrs, "p")
                .map(parse_index)
                .transpose()
                .map_err(|m| p.err(off, m))?;
            if strict && pid.is_some() && obj.pid.is_none() {
                return Err(p.err(
                    off,
                    format!("a ball has a pid but object {} has none", obj.id),
                ));
            }
            p.check_props("a ball", pid.or(d.pid), &[pi], off)?;
            // A ball without any radius cannot be drawn; normal mode drops it.
            if let Some(r) = r {
                out.balls.push(RawBall { vindex, r });
            }
            Ok(true)
        })?;
        if strict && !any {
            return Err(self.err(start, "<balls> needs at least one <ball>"));
        }
        Ok(())
    }

    fn beamsets(
        &mut self,
        refs: &mut Vec<(u32, usize)>,
        ballrefs: &mut Vec<(u32, usize)>,
        set_off: usize,
    ) -> Result<(), IoError> {
        let mut identifiers: std::collections::BTreeSet<String> = Default::default();
        let strict = self.strict;
        loop {
            self.ctx.checkpoint()?;
            match self.x.next()? {
                Ev::Start(e, off) if self.child_is(&e, NS_BEAM, "beamset") => {
                    self.beamset(&e, off, false, &mut identifiers, refs, ballrefs)?;
                }
                Ev::Empty(e, off) if self.child_is(&e, NS_BEAM, "beamset") => {
                    self.beamset(&e, off, true, &mut identifiers, refs, ballrefs)?;
                }
                Ev::Start(e, off) => {
                    let (ns, local) = self.x.element_ns(&e);
                    self.lattice_unknown(&ns, &local, off, false)?;
                }
                Ev::Empty(e, off) => {
                    let (ns, local) = self.x.element_ns(&e);
                    self.lattice_unknown(&ns, &local, off, true)?;
                }
                Ev::Text(t) => {
                    if strict && !trim(&t).is_empty() {
                        return Err(self.err(self.x.pos(), "unexpected text in <beamsets>"));
                    }
                }
                Ev::End(_) => return Ok(()),
                Ev::Eof => return Err(self.err(set_off, "<beamsets> is not closed")),
            }
        }
    }

    /// One `<b:beamset>` (its start was just read).
    fn beamset(
        &mut self,
        e: &BytesStart<'_>,
        off: usize,
        empty: bool,
        identifiers: &mut std::collections::BTreeSet<String>,
        refs: &mut Vec<(u32, usize)>,
        ballrefs: &mut Vec<(u32, usize)>,
    ) -> Result<(), IoError> {
        let strict = self.strict;
        let attrs = self.x.attrs(e, off, strict)?;
        self.only(&attrs, &["name", "identifier"], off, "beamset")?;
        if strict
            && let Some(id) = Self::get(&attrs, "identifier")
            && !identifiers.insert(id.to_owned())
        {
            return Err(self.err(off, format!("duplicate beamset identifier {id:?}")));
        }
        if !empty {
            self.children(|p, e, off, attrs| {
                let list = if p.child_is(e, NS_BEAM, "ref") {
                    &mut *refs
                } else if p.child_is(e, NS_BALLS, "ballref") {
                    &mut *ballrefs
                } else {
                    return Ok(false);
                };
                p.only(attrs, &["index"], off, "ref")?;
                let i =
                    parse_index(p.req(attrs, "index", off, "ref")?).map_err(|m| p.err(off, m))?;
                list.push((i, off));
                Ok(true)
            })?;
        }
        Ok(())
    }
}

/// One `<b:beam>`.
#[allow(clippy::too_many_arguments, reason = "the parse state of one element")]
fn beam(
    p: &Parse<'_, '_>,
    d: &Defaults,
    obj: &Object,
    vertices: usize,
    off: usize,
    attrs: &[A],
    strict: bool,
    out: &mut RawLattice,
) -> Result<(), IoError> {
    p.only(
        attrs,
        &["v1", "v2", "r1", "r2", "p1", "p2", "pid", "cap1", "cap2"],
        off,
        "beam",
    )?;
    let v1 = parse_index(p.req(attrs, "v1", off, "beam")?).map_err(|m| p.err(off, m))?;
    let v2 = parse_index(p.req(attrs, "v2", off, "beam")?).map_err(|m| p.err(off, m))?;
    let limit = p.x.limits.max_triangles;
    if out.beams.len() as u64 >= limit {
        return Err(IoError::LimitExceeded {
            what: "beams",
            limit,
            actual: out.beams.len() as u64 + 1,
        });
    }
    if let Some(v) = [v1, v2].into_iter().find(|&v| v as usize >= vertices) {
        return Err(p.err(
            off,
            format!("beam vertex {v} is beyond the {vertices} vertices"),
        ));
    }
    let r1 = Parse::get(attrs, "r1")
        .map(|v| p.positive(v, "r1", off))
        .transpose()?;
    let r2 = Parse::get(attrs, "r2")
        .map(|v| p.positive(v, "r2", off))
        .transpose()?;
    if strict && r2.is_some() && r1.is_none() {
        return Err(p.err(off, "a beam has r2 but no r1"));
    }
    let cap = |name: &str| -> Result<BeamCap, IoError> {
        match Parse::get(attrs, name) {
            None => Ok(d.cap),
            Some(c) => match cap_of(c) {
                Some(c) => Ok(c),
                None if strict => Err(p.err(off, format!("unknown cap mode {c:?}"))),
                None => Ok(d.cap),
            },
        }
    };
    let caps = [cap("cap1")?, cap("cap2")?];
    let pid = Parse::get(attrs, "pid")
        .map(parse_id)
        .transpose()
        .map_err(|m| p.err(off, m))?;
    let p1 = Parse::get(attrs, "p1")
        .map(parse_index)
        .transpose()
        .map_err(|m| p.err(off, m))?;
    let p2 = Parse::get(attrs, "p2")
        .map(parse_index)
        .transpose()
        .map_err(|m| p.err(off, m))?;
    if strict && pid.is_some() && obj.pid.is_none() {
        return Err(p.err(
            off,
            format!("a beam has a pid but object {} has none", obj.id),
        ));
    }
    p.check_props("a beam", pid.or(d.pid), &[p1, p2], off)?;
    if v1 == v2 {
        if strict {
            return Err(p.err(off, format!("a beam joins vertex {v1} to itself")));
        }
        out.dropped += 1;
        return Ok(());
    }
    // r1 defaults to the lattice radius, r2 to r1 (a cylinder). A radius that is not positive
    // (normal mode) drops the beam.
    let ra = match r1 {
        Some(r) => r,
        None => d.radius,
    };
    let rb = match r2 {
        Some(r) => r,
        None => ra,
    };
    match (ra, rb) {
        (Some(ra), Some(rb)) => out.beams.push(RawBeam {
            v: [v1, v2],
            r: [ra, rb],
            cap: caps,
        }),
        _ => out.dropped += 1,
    }
    Ok(())
}
