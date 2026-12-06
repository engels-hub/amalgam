//! One level of a uniform Catmull–Clark refinement, OpenSubdiv `Vtr` style (S09 FRM-01).
//!
//! A [`Level`] is a dense, flat topology (CSR arrays) plus sharpness and vertex rules. The
//! child of a level is built directly from the parent (no hashing): child vertices are face
//! points, then edge points, then vertex points; child face `face_off[f] + j` is the quad at
//! corner `j` of parent face `f`, `[vp(v_j), ep(e_j), fp(f), ep(e_{j-1})]`.
//!
//! Vertex fans keep OpenSubdiv's order at every level (CCW; an interior cage vertex starts
//! at its lowest face, a boundary one at its leading boundary edge; children inherit the
//! order as in `Vtr::QuadRefinement`), so even the `f32` Chaikin sums and the limit tangents
//! follow the oracle's operation order.

use amg_core::{Point3, Vec3};
use rayon::prelude::*;

use crate::SHARPNESS_INFINITE;
use crate::cage::{NONE, SubdCage};
use crate::options::{BoundaryInterp, CreaseMethod, SubdOptions, TriangleRule};
use crate::rules::{
    self, Rule, child_edge_sharpness, crease_ends, decrement, fractional_weight, is_sharp,
};

#[derive(Clone, Debug)]
pub(crate) struct Level {
    pub nv: usize,
    /// Face CSR: corners `face_off[f]..face_off[f + 1]`.
    pub face_off: Vec<u32>,
    pub face_verts: Vec<u32>,
    /// Edge of corner `j`: from `face_verts[j]` to the next corner's vertex.
    pub face_edges: Vec<u32>,
    /// Root cage face (`FaceId.0`) of each face.
    pub face_root: Vec<u32>,
    pub edge_verts: Vec<[u32; 2]>,
    /// Faces of each edge in OpenSubdiv's order (second `NONE` on the boundary) ...
    pub edge_faces: Vec<[u32; 2]>,
    /// ... and the edge's corner index in each of them.
    pub edge_fk: Vec<[u32; 2]>,
    pub edge_sharp: Vec<f32>,
    /// Vertex fan CSR: edges `ring_off[v]..ring_off[v + 1]`; the faces use the same slots
    /// (one fewer on the boundary), `ring_local` = the vertex's corner index in each face.
    pub ring_off: Vec<u32>,
    pub ring_edges: Vec<u32>,
    pub ring_faces: Vec<u32>,
    pub ring_local: Vec<u32>,
    pub vert_boundary: Vec<bool>,
    pub vert_sharp: Vec<f32>,
    pub vert_rule: Vec<Rule>,
}

impl Level {
    pub fn num_faces(&self) -> usize {
        self.face_root.len()
    }

    pub fn num_edges(&self) -> usize {
        self.edge_verts.len()
    }

    pub(crate) fn face(&self, f: usize) -> std::ops::Range<usize> {
        self.face_off[f] as usize..self.face_off[f + 1] as usize
    }

    /// Fan of `v`: (edge slots, face count).
    pub(crate) fn ring(&self, v: usize) -> (std::ops::Range<usize>, usize) {
        let r = self.ring_off[v] as usize..self.ring_off[v + 1] as usize;
        let nf = r.len() - usize::from(self.vert_boundary[v]);
        (r, nf)
    }

    pub(crate) fn other(&self, e: u32, v: usize) -> usize {
        let [a, b] = self.edge_verts[e as usize];
        if a as usize == v {
            b as usize
        } else {
            a as usize
        }
    }

    pub(crate) fn compute_rules(&mut self) {
        self.vert_rule = (0..self.nv)
            .map(|v| {
                let (r, _) = self.ring(v);
                rules::rule_of(
                    self.vert_sharp[v],
                    self.ring_edges[r]
                        .iter()
                        .map(|&e| self.edge_sharp[e as usize]),
                )
            })
            .collect();
    }

    /// Level 0 from a cage, with the cage positions in dense order (ascending `VertId`).
    pub fn from_cage(cage: &SubdCage) -> (Level, Vec<Point3>) {
        let opts = cage.opts;
        let mut vmap = vec![NONE; cage.verts.len()];
        let mut pts = Vec::with_capacity(cage.vertex_count());
        for (i, v) in cage.verts.iter().enumerate() {
            if let Some(v) = v {
                vmap[i] = pts.len() as u32;
                pts.push(v.pos);
            }
        }
        let mut emap = vec![NONE; cage.edges.len()];
        let mut edge_verts = Vec::with_capacity(cage.edge_count());
        let mut edge_sharp = Vec::with_capacity(cage.edge_count());
        for (i, e) in cage.edges.iter().enumerate() {
            if let Some(e) = e {
                emap[i] = edge_verts.len() as u32;
                edge_verts.push([vmap[e.v[0].0 as usize], vmap[e.v[1].0 as usize]]);
                let boundary = cage.hes[2 * i].face == NONE || cage.hes[2 * i + 1].face == NONE;
                // OpenSubdiv always sharpens boundary edges.
                edge_sharp.push(if boundary {
                    SHARPNESS_INFINITE
                } else {
                    e.sharpness
                });
            }
        }
        let mut fmap = vec![NONE; cage.faces.len()];
        let mut face_off = vec![0u32];
        let mut face_verts = Vec::new();
        let mut face_edges = Vec::new();
        let mut face_root = Vec::with_capacity(cage.face_count());
        let ne = edge_verts.len();
        let mut edge_faces = vec![[NONE; 2]; ne];
        let mut edge_fk = vec![[NONE; 2]; ne];
        for (i, f) in cage.faces.iter().enumerate() {
            let Some(f) = f else { continue };
            let fi = face_root.len() as u32;
            fmap[i] = fi;
            face_root.push(i as u32);
            let mut h = f.he;
            for k in 0..f.verts.len() {
                face_verts.push(vmap[f.verts[k].0 as usize]);
                let e = emap[(h >> 1) as usize];
                face_edges.push(e);
                let slot = usize::from(edge_faces[e as usize][0] != NONE);
                edge_faces[e as usize][slot] = fi;
                edge_fk[e as usize][slot] = k as u32;
                h = cage.hes[h as usize].next;
            }
            face_off.push(face_verts.len() as u32);
        }
        let nv = pts.len();
        let mut ring_off = Vec::with_capacity(nv + 1);
        ring_off.push(0u32);
        let mut ring_edges = Vec::new();
        let mut ring_faces = Vec::new();
        let mut ring_local = Vec::new();
        let mut vert_boundary = Vec::with_capacity(nv);
        let mut vert_sharp = Vec::with_capacity(nv);
        for (i, v) in cage.verts.iter().enumerate() {
            let Some(v) = v else { continue };
            let vid = crate::cage::VertId(i as u32);
            cage.walk_fan(vid, |h, f| {
                ring_edges.push(emap[(h >> 1) as usize]);
                if f == NONE {
                    ring_faces.push(NONE);
                    ring_local.push(NONE);
                } else {
                    let fr = cage.faces[f as usize].as_ref();
                    let local = fr.map_or(0, |fr| {
                        fr.verts.iter().position(|w| w.0 == i as u32).unwrap_or(0)
                    });
                    ring_faces.push(fmap[f as usize]);
                    ring_local.push(local as u32);
                }
            });
            ring_off.push(ring_edges.len() as u32);
            vert_boundary.push(v.boundary);
            let corner = v.boundary && v.valence == 2;
            vert_sharp.push(
                if corner && opts.boundary == BoundaryInterp::EdgeAndCorner {
                    SHARPNESS_INFINITE
                } else {
                    v.sharpness
                },
            );
        }
        let mut lv = Level {
            nv,
            face_off,
            face_verts,
            face_edges,
            face_root,
            edge_verts,
            edge_faces,
            edge_fk,
            edge_sharp,
            ring_off,
            ring_edges,
            ring_faces,
            ring_local,
            vert_boundary,
            vert_sharp,
            vert_rule: Vec::new(),
        };
        lv.compute_rules();
        (lv, pts)
    }

    /// The child topology, sharpness and rules (OpenSubdiv `Vtr::QuadRefinement` plus
    /// `Refinement::subdivideSharpnessValues`).
    pub fn subdivide(&self, opts: &SubdOptions) -> Level {
        let chaikin = opts.crease == CreaseMethod::Chaikin;
        let nf = self.num_faces();
        let ne = self.num_edges();
        let ncorner = self.face_verts.len();
        let nv_child = nf + ne + self.nv;
        let ep = |e: u32| (nf + e as usize) as u32;
        let vp = |v: u32| (nf + ne + v as usize) as u32;
        let ie = |f: usize, j: usize| (2 * ne + self.face_off[f] as usize + j) as u32;
        let cf = |f: usize, j: usize| self.face_off[f] + j as u32;
        let side = |e: u32, v: u32| u32::from(self.edge_verts[e as usize][0] != v);

        // Faces.
        let mut face_verts = Vec::with_capacity(4 * ncorner);
        let mut face_edges = Vec::with_capacity(4 * ncorner);
        let mut face_root = Vec::with_capacity(ncorner);
        for f in 0..nf {
            let r = self.face(f);
            let n = r.len();
            for j in 0..n {
                let vj = self.face_verts[r.start + j];
                let ej = self.face_edges[r.start + j];
                let jm = (j + n - 1) % n;
                let ejm = self.face_edges[r.start + jm];
                face_verts.extend_from_slice(&[vp(vj), ep(ej), f as u32, ep(ejm)]);
                face_edges.extend_from_slice(&[
                    2 * ej + side(ej, vj),
                    ie(f, j),
                    ie(f, jm),
                    2 * ejm + side(ejm, vj),
                ]);
                face_root.push(self.face_root[f]);
            }
        }
        let face_off: Vec<u32> = (0..=ncorner as u32).map(|c| 4 * c).collect();

        // Edges: two children per parent edge, then one per parent corner.
        let ne_child = 2 * ne + ncorner;
        let mut edge_verts = Vec::with_capacity(ne_child);
        let mut edge_faces = Vec::with_capacity(ne_child);
        let mut edge_fk = Vec::with_capacity(ne_child);
        let mut edge_sharp = Vec::with_capacity(ne_child);
        let mut scratch: Vec<f32> = Vec::new();
        for e in 0..ne {
            let ev = self.edge_verts[e];
            let s = self.edge_sharp[e];
            for &vs in &ev {
                edge_verts.push([vp(vs), ep(e as u32)]);
                let mut faces = [NONE; 2];
                let mut fk = [NONE; 2];
                for slot in 0..2 {
                    let f = self.edge_faces[e][slot];
                    if f == NONE {
                        continue;
                    }
                    let k = self.edge_fk[e][slot] as usize;
                    let r = self.face(f as usize);
                    if self.face_verts[r.start + k] == vs {
                        faces[slot] = cf(f as usize, k);
                        fk[slot] = 0;
                    } else {
                        faces[slot] = cf(f as usize, (k + 1) % r.len());
                        fk[slot] = 3;
                    }
                }
                edge_faces.push(faces);
                edge_fk.push(fk);
                let cs = if rules::is_semi_sharp(s) {
                    if chaikin {
                        let (rr, _) = self.ring(vs as usize);
                        scratch.clear();
                        scratch.extend(
                            self.ring_edges[rr]
                                .iter()
                                .map(|&x| self.edge_sharp[x as usize]),
                        );
                        child_edge_sharpness(true, s, &scratch)
                    } else {
                        decrement(s)
                    }
                } else if s <= 0.0 {
                    0.0
                } else {
                    SHARPNESS_INFINITE
                };
                edge_sharp.push(cs);
            }
        }
        for f in 0..nf {
            let r = self.face(f);
            let n = r.len();
            for j in 0..n {
                edge_verts.push([ep(self.face_edges[r.start + j]), f as u32]);
                edge_faces.push([cf(f, j), cf(f, (j + 1) % n)]);
                edge_fk.push([1, 2]);
                edge_sharp.push(0.0);
            }
        }

        // Vertex fans: face points, edge points, vertex points.
        let ring_total =
            ncorner + (0..ne).map(|e| self.edge_ring_len(e)).sum::<usize>() + self.ring_edges.len();
        let mut ring_off = Vec::with_capacity(nv_child + 1);
        ring_off.push(0u32);
        let mut ring_edges = Vec::with_capacity(ring_total);
        let mut ring_faces = Vec::with_capacity(ring_total);
        let mut ring_local = Vec::with_capacity(ring_total);
        let mut vert_boundary = Vec::with_capacity(nv_child);
        for f in 0..nf {
            let r = self.face(f);
            let n = r.len();
            for k in 0..n {
                ring_edges.push(ie(f, (k + n - 1) % n));
                ring_faces.push(cf(f, k));
                ring_local.push(2);
            }
            ring_off.push(ring_edges.len() as u32);
            vert_boundary.push(false);
        }
        for e in 0..ne {
            let [fa, fb] = self.edge_faces[e];
            let [ka, kb] = self.edge_fk[e];
            let ra = self.face(fa as usize);
            let na = ra.len();
            let fwd_a = self.face_verts[ra.start + ka as usize] == self.edge_verts[e][0];
            let (c_lead, c_trail) = if fwd_a {
                (2 * e as u32 + 1, 2 * e as u32)
            } else {
                (2 * e as u32, 2 * e as u32 + 1)
            };
            ring_edges.extend_from_slice(&[c_lead, ie(fa as usize, ka as usize), c_trail]);
            ring_faces.extend_from_slice(&[
                cf(fa as usize, (ka as usize + 1) % na),
                cf(fa as usize, ka as usize),
            ]);
            ring_local.extend_from_slice(&[3, 1]);
            if fb == NONE {
                ring_faces.push(NONE);
                ring_local.push(NONE);
                vert_boundary.push(true);
            } else {
                let nb = self.face(fb as usize).len();
                ring_edges.push(ie(fb as usize, kb as usize));
                ring_faces.extend_from_slice(&[
                    cf(fb as usize, (kb as usize + 1) % nb),
                    cf(fb as usize, kb as usize),
                ]);
                ring_local.extend_from_slice(&[3, 1]);
                vert_boundary.push(false);
            }
            ring_off.push(ring_edges.len() as u32);
        }
        for v in 0..self.nv {
            let (r, nfr) = self.ring(v);
            for i in r.clone() {
                let e = self.ring_edges[i];
                ring_edges.push(2 * e + side(e, v as u32));
                if i - r.start < nfr {
                    ring_faces.push(cf(self.ring_faces[i] as usize, self.ring_local[i] as usize));
                    ring_local.push(0);
                } else {
                    ring_faces.push(NONE);
                    ring_local.push(NONE);
                }
            }
            ring_off.push(ring_edges.len() as u32);
            vert_boundary.push(self.vert_boundary[v]);
        }

        let mut vert_sharp = vec![0.0f32; nf + ne];
        vert_sharp.extend(self.vert_sharp.iter().map(|&s| decrement(s)));
        let mut child = Level {
            nv: nv_child,
            face_off,
            face_verts,
            face_edges,
            face_root,
            edge_verts,
            edge_faces,
            edge_fk,
            edge_sharp,
            ring_off,
            ring_edges,
            ring_faces,
            ring_local,
            vert_boundary,
            vert_sharp,
            vert_rule: Vec::new(),
        };
        child.compute_rules();
        child
    }

    fn edge_ring_len(&self, e: usize) -> usize {
        if self.edge_faces[e][1] == NONE { 3 } else { 4 }
    }

    /// Child positions (OpenSubdiv `PrimvarRefiner::Interpolate` for one level). Every
    /// child point is computed independently, so the parallel loops give the same bits on any
    /// thread count.
    pub fn interpolate(&self, child: &Level, opts: &SubdOptions, p: &[Point3]) -> Vec<Point3> {
        let nf = self.num_faces();
        let ne = self.num_edges();
        let mut out = vec![Point3::ZERO; child.nv];
        let (fpts, rest) = out.split_at_mut(nf);
        let (epts, vpts) = rest.split_at_mut(ne);

        // Face points.
        fpts.par_iter_mut()
            .with_min_len(PAR_CHUNK)
            .enumerate()
            .for_each(|(f, o)| {
                let r = self.face(f);
                let w = 1.0 / r.len() as f64;
                let mut acc = Vec3::ZERO;
                for &v in &self.face_verts[r] {
                    acc += p[v as usize] * w;
                }
                *o = acc;
            });
        let fpts: &[Point3] = fpts;

        // Edge points.
        let smooth_tri = opts.triangles == TriangleRule::Smooth;
        epts.par_iter_mut()
            .with_min_len(PAR_CHUNK)
            .enumerate()
            .for_each(|(e, o)| {
                let mut s = PtSink::new(p, fpts);
                self.edge_point(child, e, smooth_tri, &mut s);
                *o = s.acc;
            });

        // Vertex points.
        let uniform = opts.crease == CreaseMethod::Uniform;
        vpts.par_iter_mut()
            .with_min_len(PAR_CHUNK)
            .enumerate()
            .for_each_init(Scratch::default, |sc, (v, o)| {
                let mut s = PtSink::new(p, fpts);
                self.vertex_point(child, v, uniform, sc, &mut s);
                *o = s.acc;
            });
        out
    }

    /// Weights of child vertex `c` of `child` (= `self.subdivide(opts)`) over this level:
    /// `sink.vert(v, w)` for parent vertices, `sink.face(f, w)` for parent face points. The
    /// same rule code as [`Level::interpolate`] (FRM-15 stencils, adaptive refinement).
    pub fn child_weights(
        &self,
        child: &Level,
        opts: &SubdOptions,
        c: usize,
        sc: &mut Scratch,
        sink: &mut impl Sink,
    ) {
        let nf = self.num_faces();
        let ne = self.num_edges();
        if c < nf {
            let r = self.face(c);
            let w = 1.0 / r.len() as f64;
            for &v in &self.face_verts[r] {
                sink.vert(v, w);
            }
        } else if c < nf + ne {
            self.edge_point(child, c - nf, opts.triangles == TriangleRule::Smooth, sink);
        } else {
            let uniform = opts.crease == CreaseMethod::Uniform;
            self.vertex_point(child, c - nf - ne, uniform, sc, sink);
        }
    }

    fn edge_point(&self, child: &Level, e: usize, smooth_tri: bool, sink: &mut impl Sink) {
        let nf = self.num_faces();
        let [a, b] = self.edge_verts[e];
        let s = self.edge_sharp[e];
        if is_sharp(s) && child.vert_rule[nf + e] == Rule::Crease {
            sink.vert(a, 0.5);
            sink.vert(b, 0.5);
            return;
        }
        // Smooth mask (only interior edges are smooth: boundary edges are infinitely sharp).
        let [f0, f1] = self.edge_faces[e];
        let (mut vw, mut fw0, mut fw1) = (0.25f64, 0.25f64, 0.25f64);
        if smooth_tri && f1 != NONE {
            let t0 = self.face(f0 as usize).len() == 3;
            let t1 = self.face(f1 as usize).len() == 3;
            if t0 || t1 {
                const TRI: f64 = 0.470;
                let w0 = if t0 { TRI } else { 0.25 };
                let w1 = if t1 { TRI } else { 0.25 };
                let fwt = 0.5 * (w0 + w1);
                vw = 0.5 * (1.0 - 2.0 * fwt);
                fw0 = fwt;
                fw1 = fwt;
            }
        }
        let (mut va, mut vb) = (vw, vw);
        if is_sharp(s) {
            // Crease → smooth transition.
            let pw = f64::from(s);
            let cw = 1.0 - pw;
            va = pw * 0.5 + cw * va;
            vb = pw * 0.5 + cw * vb;
            fw0 *= cw;
            fw1 *= cw;
        }
        sink.vert(a, va);
        sink.vert(b, vb);
        sink.face(f0, fw0);
        if f1 != NONE {
            sink.face(f1, fw1);
        }
    }

    fn vertex_point(
        &self,
        child: &Level,
        v: usize,
        uniform: bool,
        sc: &mut Scratch,
        sink: &mut impl Sink,
    ) {
        let ci = self.num_faces() + self.num_edges() + v;
        let (r, nfr) = self.ring(v);
        let m = r.len();
        let prule = self.vert_rule[v];
        if matches!(prule, Rule::Smooth | Rule::Dart) {
            let k = nfr as f64;
            let vw = (k - 2.0) / k;
            let w = 1.0 / (k * k);
            for i in r.clone() {
                sink.face(self.ring_faces[i], w);
            }
            for i in r {
                sink.vert(self.other(self.ring_edges[i], v) as u32, w);
            }
            sink.vert(v as u32, vw);
            return;
        }
        let Scratch {
            pe,
            ce,
            ew,
            fw,
            cew,
            cfw,
        } = sc;
        ew.clear();
        ew.resize(m, 0.0);
        fw.clear();
        fw.resize(nfr, 0.0);
        pe.clear();
        pe.extend(
            self.ring_edges[r.clone()]
                .iter()
                .map(|&e| self.edge_sharp[e as usize]),
        );
        let mut vw = 1.0;
        if prule == Rule::Crease {
            let [c0, c1] = crease_ends(pe);
            vw = 0.75;
            ew[c0] = 0.125;
            ew[c1] = 0.125;
        }
        let crule = child.vert_rule[ci];
        if crule != prule {
            let (cr, _) = child.ring(ci);
            ce.clear();
            ce.extend(
                child.ring_edges[cr]
                    .iter()
                    .map(|&e| child.edge_sharp[e as usize]),
            );
            cew.clear();
            cew.resize(m, 0.0);
            cfw.clear();
            cfw.resize(nfr, 0.0);
            let cvw = match crule {
                Rule::Smooth | Rule::Dart => {
                    let k = nfr as f64;
                    let w = 1.0 / (k * k);
                    cew.fill(w);
                    cfw.fill(w);
                    (k - 2.0) / k
                }
                Rule::Crease => {
                    let [c0, c1] = crease_ends(ce);
                    cew[c0] = 0.125;
                    cew[c1] = 0.125;
                    0.75
                }
                Rule::Corner => 1.0,
            };
            let pw = f64::from(fractional_weight(
                uniform,
                self.vert_sharp[v],
                child.vert_sharp[ci],
                pe,
                ce,
            ));
            let cw = 1.0 - pw;
            vw = pw * vw + cw * cvw;
            for (w, c) in ew.iter_mut().zip(cew.iter()) {
                *w = pw * *w + cw * c;
            }
            for (w, c) in fw.iter_mut().zip(cfw.iter()) {
                *w = pw * *w + cw * c;
            }
        }
        for (i, &w) in fw.iter().enumerate() {
            if w != 0.0 {
                sink.face(self.ring_faces[r.start + i], w);
            }
        }
        for (i, &w) in ew.iter().enumerate() {
            if w != 0.0 {
                sink.vert(self.other(self.ring_edges[r.start + i], v) as u32, w);
            }
        }
        sink.vert(v as u32, vw);
    }

    /// Vertex opposite `v` in face slot `s` of its fan (OpenSubdiv's limit-mask "face point").
    fn opposite(&self, s: usize, p: &[Point3]) -> Point3 {
        p[self.opposite_index(s) as usize]
    }

    /// Index of the vertex opposite the fan vertex in face slot `s` (two corners on).
    pub(crate) fn opposite_index(&self, s: usize) -> u32 {
        let f = self.ring_faces[s] as usize;
        let fr = self.face(f);
        let n = fr.len();
        self.face_verts[fr.start + (self.ring_local[s] as usize + 2) % n]
    }

    /// Limit position and tangents of one vertex (see [`Level::limit`]).
    pub fn limit_one(&self, v: usize, p: &[Point3]) -> [Vec3; 3] {
        self.limit_at(v, p, &mut LimitScratch::default())
    }

    /// The limit masks of `v` as weights: `emit(k, src, w)` with `k` = 0 (position), 1, 2
    /// (tangents), the same masks as [`Level::limit`] (FRM-15 stencils).
    pub fn limit_weights(
        &self,
        v: usize,
        sc: &mut LimitScratch,
        mut emit: impl FnMut(usize, u32, f64),
    ) {
        let (r, nfr) = self.ring(v);
        let rule = self.vert_rule[v];
        let smooth = matches!(rule, Rule::Smooth | Rule::Dart) && nfr != 2;
        if smooth && nfr == 4 {
            let s = r.start;
            for i in 0..4 {
                let f = self.opposite_index(s + i);
                let e = self.other(self.ring_edges[s + i], v) as u32;
                emit(0, f, 1.0 / 36.0);
                emit(0, e, 1.0 / 9.0);
                // t1 = f0 - f1 - f2 + f3 + 4 (e0 - e2); t2 = f0 + f1 - f2 - f3 + 4 (e1 - e3).
                emit(1, f, [1.0, -1.0, -1.0, 1.0][i]);
                emit(2, f, [1.0, 1.0, -1.0, -1.0][i]);
                emit(1, e, [4.0, 0.0, -4.0, 0.0][i]);
                emit(2, e, [0.0, 4.0, 0.0, -4.0][i]);
            }
            emit(0, v as u32, 4.0 / 9.0);
            return;
        }
        let vw = self.limit_mask(v, sc);
        for (k, &vk) in vw.iter().enumerate() {
            for (i, &w) in sc.fw[k].iter().enumerate() {
                if w != 0.0 {
                    emit(k, self.opposite_index(r.start + i), w);
                }
            }
            for (i, &w) in sc.ew[k].iter().enumerate() {
                if w != 0.0 {
                    emit(k, self.other(self.ring_edges[r.start + i], v) as u32, w);
                }
            }
            if vk != 0.0 {
                emit(k, v as u32, vk);
            }
        }
    }

    /// Limit position and tangents of every vertex (OpenSubdiv `PrimvarRefiner::Limit`).
    pub fn limit(&self, p: &[Point3]) -> Vec<[Vec3; 3]> {
        let mut out = vec![[Vec3::ZERO; 3]; self.nv];
        out.par_iter_mut()
            .with_min_len(PAR_CHUNK)
            .enumerate()
            .for_each_init(LimitScratch::default, |sc, (v, o)| {
                *o = self.limit_at(v, p, sc)
            });
        out
    }

    fn limit_at(&self, v: usize, p: &[Point3], sc: &mut LimitScratch) -> [Vec3; 3] {
        let (r, nfr) = self.ring(v);
        let rule = self.vert_rule[v];
        let smooth = matches!(rule, Rule::Smooth | Rule::Dart) && nfr != 2;
        if smooth && nfr == 4 {
            // Regular vertex: the bicubic B-spline limit.
            let s = r.start;
            let e = |i: usize| p[self.other(self.ring_edges[s + i], v)];
            let f = |i: usize| self.opposite(s + i, p);
            let (e0, e1, e2, e3) = (e(0), e(1), e(2), e(3));
            let (f0, f1, f2, f3) = (f(0), f(1), f(2), f(3));
            let pos = (f0 + f1 + f2 + f3) * (1.0 / 36.0)
                + (e0 + e1 + e2 + e3) * (1.0 / 9.0)
                + p[v] * (4.0 / 9.0);
            let t1 = f0 - f1 - f2 + f3 + (e0 - e2) * 4.0;
            let t2 = f0 + f1 - f2 - f3 + (e1 - e3) * 4.0;
            return [pos, t1, t2];
        }
        let vw = self.limit_mask(v, sc);
        let LimitScratch { ew, fw, .. } = sc;
        let mut acc = [Vec3::ZERO; 3];
        for (k, a) in acc.iter_mut().enumerate() {
            for (i, &w) in fw[k].iter().enumerate() {
                if w != 0.0 {
                    *a += self.opposite(r.start + i, p) * w;
                }
            }
            for (i, &w) in ew[k].iter().enumerate() {
                if w != 0.0 {
                    *a += p[self.other(self.ring_edges[r.start + i], v)] * w;
                }
            }
            *a += p[v] * vw[k];
        }
        acc
    }

    /// The general (non-regular) limit masks of `v` into `sc.ew` / `sc.fw`; returns the vertex
    /// weights.
    fn limit_mask(&self, v: usize, sc: &mut LimitScratch) -> [f64; 3] {
        let (r, nfr) = self.ring(v);
        let m = r.len();
        let rule = self.vert_rule[v];
        let smooth = matches!(rule, Rule::Smooth | Rule::Dart) && nfr != 2;
        let LimitScratch { sharp, ew, fw } = sc;
        for k in 0..3 {
            ew[k].clear();
            ew[k].resize(m, 0.0f64);
            fw[k].clear();
            fw[k].resize(nfr, 0.0f64);
        }
        let mut vw = [0.0f64; 3];
        if smooth {
            let k = nfr;
            let kf = k as f64;
            let f = 1.0 / (kf * (kf + 5.0));
            let e = 4.0 * f;
            vw[0] = 1.0 - kf * (e + f);
            ew[0].fill(e);
            fw[0].fill(f);
            let theta = 2.0 * std::f64::consts::PI / kf;
            let cos_t = theta.cos();
            let cos_h = (theta * 0.5).cos();
            let lambda =
                (5.0 / 16.0) + (1.0 / 16.0) * (cos_t + cos_h * (2.0 * (9.0 + cos_t)).sqrt());
            let fs = 1.0 / (4.0 * lambda - 1.0);
            for i in 0..k {
                let ci = (i as f64 * theta).cos();
                let cn = ((i + 1) as f64 * theta).cos();
                ew[1][i] = 4.0 * ci;
                fw[1][i] = fs * (ci + cn);
            }
            for i in 0..k {
                let j = (i + k - 1) % k;
                ew[2][i] = ew[1][j];
                fw[2][i] = fw[1][j];
            }
        } else if rule == Rule::Crease {
            sharp.clear();
            sharp.extend(
                self.ring_edges[r.clone()]
                    .iter()
                    .map(|&e| self.edge_sharp[e as usize]),
            );
            let [c0, c1] = crease_ends(sharp);
            vw[0] = 2.0 / 3.0;
            ew[0][c0] = 1.0 / 6.0;
            ew[0][c1] = 1.0 / 6.0;
            ew[1][c0] = 0.5;
            ew[1][c1] = -0.5;
            let interior = c1 as isize - c0 as isize - 1;
            if interior == 1 {
                vw[2] = -4.0 / 6.0;
                ew[2][c0] = -1.0 / 6.0;
                ew[2][c0 + 1] = 4.0 / 6.0;
                ew[2][c1] = -1.0 / 6.0;
                fw[2][c0] = 1.0 / 6.0;
                fw[2][c0 + 1] = 1.0 / 6.0;
            } else if interior > 1 {
                let k = (interior + 1) as f64;
                let theta = std::f64::consts::PI / k;
                let cos_t = theta.cos();
                let sin_t = theta.sin();
                let denom = 1.0 / (k * (3.0 + cos_t));
                let rr = (cos_t + 1.0) / sin_t;
                vw[2] = 4.0 * rr * (cos_t - 1.0) * denom;
                let cwt = -rr * (1.0 + 2.0 * cos_t);
                ew[2][c0] = cwt * denom;
                ew[2][c1] = cwt * denom;
                fw[2][c0] = sin_t * denom;
                let mut s_next = sin_t;
                let mut i = 1usize;
                while (i as f64) < k {
                    let s_i = s_next;
                    s_next = ((i + 1) as f64 * theta).sin();
                    ew[2][c0 + i] = (4.0 * s_i) * denom;
                    fw[2][c0 + i] = (s_i + s_next) * denom;
                    i += 1;
                }
            } else {
                vw[2] = -6.0;
                ew[2][c0] = 3.0;
                ew[2][c1] = 3.0;
            }
        } else {
            // Corner (or a smooth/dart vertex with two faces).
            vw = [1.0, -1.0, -1.0];
            ew[1][0] = 1.0;
            ew[2][1] = 1.0;
        }
        vw
    }
}

/// Parallel loops split into chunks of at least this many elements.
const PAR_CHUNK: usize = 4096;

/// Receives the weights of one refinement or limit rule (see [`Level::child_weights`]).
pub(crate) trait Sink {
    /// Weight `w` on the face point (centroid) of parent face `f`.
    fn face(&mut self, f: u32, w: f64);
    /// Weight `w` on parent vertex `v`.
    fn vert(&mut self, v: u32, w: f64);
}

/// Accumulates points in the rule's own operation order (bit-identical to the FRM-01 code).
struct PtSink<'a> {
    p: &'a [Point3],
    fpts: &'a [Point3],
    acc: Vec3,
}

impl<'a> PtSink<'a> {
    fn new(p: &'a [Point3], fpts: &'a [Point3]) -> Self {
        PtSink {
            p,
            fpts,
            acc: Vec3::ZERO,
        }
    }
}

impl Sink for PtSink<'_> {
    fn face(&mut self, f: u32, w: f64) {
        self.acc += self.fpts[f as usize] * w;
    }
    fn vert(&mut self, v: u32, w: f64) {
        self.acc += self.p[v as usize] * w;
    }
}

/// Scratch buffers of the vertex rules.
#[derive(Default)]
pub(crate) struct Scratch {
    pe: Vec<f32>,
    ce: Vec<f32>,
    ew: Vec<f64>,
    fw: Vec<f64>,
    cew: Vec<f64>,
    cfw: Vec<f64>,
}

/// Scratch buffers of the limit masks.
#[derive(Default)]
pub(crate) struct LimitScratch {
    sharp: Vec<f32>,
    ew: [Vec<f64>; 3],
    fw: [Vec<f64>; 3],
}
