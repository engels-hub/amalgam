//! Truncated local refinement for feature-adaptive evaluation (S09 FRM-15).
//!
//! A [`Local`] is a [`Level`] that holds only a neighbourhood of the full mesh at some
//! refinement level, plus flags that say which of its data equal the full mesh's:
//!
//! - `complete[v]`: every face of the full mesh around `v` is present (its fan is whole);
//! - `valid[v]`: the position of `v` is the full mesh's;
//! - `edge_cut[e]`: the edge lost a face when the neighbourhood was cut out (it looks like a
//!   boundary edge here; cut edges are stored infinitely sharp so the rules stay well defined);
//! - `edge_ok[e]`: the sharpness of `e` is the full mesh's.
//!
//! Refining a `Local` refines all of it ([`Level::subdivide`] and [`Level::interpolate`]) and
//! derives the flags of the children from the support of each rule, so data near the cut
//! become invalid while data near the middle stay exact. [`Local::extract`] cuts out the
//! `rings`-ring neighbourhood of one face; with two rings, the 2-ring of every child of that
//! face is valid after one refinement, so the walk can go on to any depth (see
//! `docs/notes/subd-modeling.md` §4.2).

use std::collections::HashMap;

use amg_core::Point3;

use super::level::Level;
use crate::SHARPNESS_INFINITE;
use crate::cage::NONE;
use crate::options::{CreaseMethod, SubdOptions};
use crate::rules::is_semi_sharp;

/// Rings of faces kept around a face when the walk goes one level deeper.
pub(crate) const RINGS: usize = 2;

/// A neighbourhood of the full mesh at one level (see the module docs).
#[derive(Clone, Debug)]
pub(crate) struct Local {
    pub lv: Level,
    pub pts: Vec<Point3>,
    pub complete: Vec<bool>,
    pub valid: Vec<bool>,
    pub edge_cut: Vec<bool>,
    pub edge_ok: Vec<bool>,
}

impl Local {
    /// The whole mesh: every flag set.
    pub fn full(lv: Level, pts: Vec<Point3>) -> Local {
        let nv = lv.nv;
        let ne = lv.num_edges();
        Local {
            lv,
            pts,
            complete: vec![true; nv],
            valid: vec![true; nv],
            edge_cut: vec![false; ne],
            edge_ok: vec![true; ne],
        }
    }

    /// The fan of `v` is whole and every edge of it has its true sharpness, so the vertex
    /// rule of `v` is the full mesh's.
    fn ring_ok(&self, v: usize) -> bool {
        if !self.complete[v] {
            return false;
        }
        let (r, _) = self.lv.ring(v);
        self.lv.ring_edges[r]
            .iter()
            .all(|&e| self.edge_ok[e as usize])
    }

    /// Position, fan and rule of `v` are the full mesh's.
    pub fn good(&self, v: usize) -> bool {
        self.valid[v] && self.ring_ok(v)
    }

    /// One uniform refinement step of the whole neighbourhood, with the flags of the
    /// children.
    pub fn refine(&self, opts: &SubdOptions) -> Local {
        let lv = &self.lv;
        let child = lv.subdivide(opts);
        let pts = lv.interpolate(&child, opts, &self.pts);
        let nf = lv.num_faces();
        let ne = lv.num_edges();
        let nv = lv.nv;
        let chaikin = opts.crease == CreaseMethod::Chaikin;
        let ring_ok: Vec<bool> = (0..nv).map(|v| self.ring_ok(v)).collect();

        // Child edges: two per parent edge (one per end vertex, in `edge_verts` order), then
        // one per parent corner (never cut, sharpness 0).
        let nec = child.num_edges();
        let mut edge_cut = Vec::with_capacity(nec);
        let mut edge_ok = Vec::with_capacity(nec);
        for e in 0..ne {
            let s = lv.edge_sharp[e];
            for &vs in &lv.edge_verts[e] {
                edge_cut.push(self.edge_cut[e]);
                // Chaikin decay of a semi-sharp edge reads the fan of its end vertex.
                edge_ok.push(
                    self.edge_ok[e]
                        && !self.edge_cut[e]
                        && (!chaikin || !is_semi_sharp(s) || ring_ok[vs as usize]),
                );
            }
        }
        edge_cut.resize(nec, false);
        edge_ok.resize(nec, true);

        let mut complete = vec![true; nf];
        complete.extend(self.edge_cut.iter().map(|&c| !c));
        complete.extend_from_slice(&self.complete);

        let fvalid: Vec<bool> = (0..nf)
            .map(|f| {
                lv.face_verts[lv.face(f)]
                    .iter()
                    .all(|&v| self.valid[v as usize])
            })
            .collect();
        let mut valid = Vec::with_capacity(child.nv);
        valid.extend_from_slice(&fvalid);
        for e in 0..ne {
            let [a, b] = lv.edge_verts[e];
            let [f0, f1] = lv.edge_faces[e];
            valid.push(
                !self.edge_cut[e]
                    && self.edge_ok[e]
                    && edge_ok[2 * e]
                    && edge_ok[2 * e + 1]
                    && self.valid[a as usize]
                    && self.valid[b as usize]
                    && fvalid[f0 as usize]
                    && (f1 == NONE || fvalid[f1 as usize]),
            );
        }
        for (v, &ok) in ring_ok.iter().enumerate() {
            let (r, nfr) = lv.ring(v);
            valid.push(
                self.valid[v]
                    && ok
                    && lv.ring_edges[r.clone()]
                        .iter()
                        .all(|&e| self.valid[lv.other(e, v)])
                    && lv.ring_faces[r.start..r.start + nfr]
                        .iter()
                        .all(|&f| fvalid[f as usize]),
            );
        }
        Local {
            lv: child,
            pts,
            complete,
            valid,
            edge_cut,
            edge_ok,
        }
    }

    /// The `rings`-ring neighbourhood of face `q` (ring 1: the faces around the corners of
    /// `q`; ring `k + 1`: the faces around the vertices of ring `k`). Returns it and the index
    /// of `q` in it. A vertex whose fan falls apart into several runs of kept faces becomes one
    /// (incomplete) vertex per run, so every fan stays a single run.
    pub fn extract(&self, q: usize, rings: usize) -> (Local, usize) {
        let lv = &self.lv;
        let mut mark: HashMap<u32, u32> = HashMap::new();
        let mut faces: Vec<u32> = vec![q as u32];
        mark.insert(q as u32, 0);
        let mut frontier = 0;
        for _ in 0..rings {
            let end = faces.len();
            for i in frontier..end {
                let f = faces[i] as usize;
                for c in lv.face(f) {
                    let v = lv.face_verts[c] as usize;
                    let (r, nfr) = lv.ring(v);
                    for &g in &lv.ring_faces[r.start..r.start + nfr] {
                        if let std::collections::hash_map::Entry::Vacant(slot) = mark.entry(g) {
                            slot.insert(0);
                            faces.push(g);
                        }
                    }
                }
            }
            frontier = end;
        }
        faces.sort_unstable();
        for (i, &f) in faces.iter().enumerate() {
            mark.insert(f, i as u32);
        }
        let fmap = |f: u32| mark.get(&f).copied();

        // Vertices: one per run of kept faces in the parent fan.
        let mut verts: Vec<u32> = faces
            .iter()
            .flat_map(|&f| lv.face_verts[lv.face(f as usize)].iter().copied())
            .collect();
        verts.sort_unstable();
        verts.dedup();
        let mut corner_map: HashMap<u32, u32> = HashMap::new();
        let mut pts = Vec::with_capacity(verts.len());
        let mut complete = Vec::with_capacity(verts.len());
        let mut valid = Vec::with_capacity(verts.len());
        let mut vert_sharp = Vec::with_capacity(verts.len());
        let mut vert_boundary = Vec::with_capacity(verts.len());
        // Parent fan slots of each new vertex: (first edge slot, face count, cyclic).
        let mut runs: Vec<(u32, usize, usize, bool)> = Vec::with_capacity(verts.len());
        for &v in &verts {
            let v = v as usize;
            let (r, nfr) = lv.ring(v);
            let m = r.len();
            let kept = |i: usize| fmap(lv.ring_faces[r.start + i]).is_some();
            let cyclic = !lv.vert_boundary[v];
            let mut push_run = |start: usize, len: usize, whole: bool| {
                let id = pts.len() as u32;
                pts.push(self.pts[v]);
                // A whole fan stays complete only if it was; a part never is.
                complete.push(self.complete[v] && whole);
                valid.push(self.valid[v]);
                vert_sharp.push(lv.vert_sharp[v]);
                vert_boundary.push(!(cyclic && whole));
                runs.push((v as u32, start, len, cyclic && whole));
                for i in 0..len {
                    let slot = r.start + (start + i) % m;
                    let f = lv.ring_faces[slot] as usize;
                    corner_map.insert(lv.face_off[f] + lv.ring_local[slot], id);
                }
            };
            if cyclic {
                if (0..m).all(kept) {
                    push_run(0, m, true);
                    continue;
                }
                // Start each run after a dropped face.
                for i in 0..m {
                    if kept(i) && !kept((i + m - 1) % m) {
                        let mut len = 0;
                        while kept((i + len) % m) {
                            len += 1;
                        }
                        push_run(i, len, false);
                    }
                }
            } else {
                let mut i = 0;
                while i < nfr {
                    if kept(i) {
                        let mut len = 0;
                        while i + len < nfr && kept(i + len) {
                            len += 1;
                        }
                        push_run(i, len, len == nfr);
                        i += len;
                    } else {
                        i += 1;
                    }
                }
            }
        }

        // Edges, in first-use order over the kept faces.
        let mut emap: HashMap<u32, u32> = HashMap::new();
        let mut edge_verts = Vec::new();
        let mut edge_faces = Vec::new();
        let mut edge_fk = Vec::new();
        let mut edge_sharp = Vec::new();
        let mut edge_cut = Vec::new();
        let mut edge_ok = Vec::new();
        let mut face_off = Vec::with_capacity(faces.len() + 1);
        face_off.push(0u32);
        let mut face_verts = Vec::new();
        let mut face_edges = Vec::new();
        let mut face_root = Vec::with_capacity(faces.len());
        for &f in &faces {
            let fr = lv.face(f as usize);
            let n = fr.len();
            for k in 0..n {
                let c = fr.start + k;
                face_verts.push(corner_map[&(c as u32)]);
                let e = lv.face_edges[c];
                let ne = match emap.get(&e) {
                    Some(&x) => x,
                    None => {
                        let id = edge_verts.len() as u32;
                        emap.insert(e, id);
                        let eu = e as usize;
                        let [pa, _] = lv.edge_verts[eu];
                        let mut nf = [NONE; 2];
                        let mut nk = [NONE; 2];
                        let mut slot = 0;
                        let mut ends = [NONE; 2];
                        for s in 0..2 {
                            let g = lv.edge_faces[eu][s];
                            if g == NONE {
                                continue;
                            }
                            let Some(gi) = fmap(g) else { continue };
                            let gk = lv.edge_fk[eu][s] as usize;
                            nf[slot] = gi;
                            nk[slot] = gk as u32;
                            slot += 1;
                            if ends[0] == NONE {
                                let gr = lv.face(g as usize);
                                let gn = gr.len();
                                let a = corner_map[&((gr.start + gk) as u32)];
                                let b = corner_map[&((gr.start + (gk + 1) % gn) as u32)];
                                ends = if lv.face_verts[gr.start + gk] == pa {
                                    [a, b]
                                } else {
                                    [b, a]
                                };
                            }
                        }
                        let had_two = lv.edge_faces[eu][1] != NONE;
                        let cut = self.edge_cut[eu] || (had_two && slot < 2);
                        edge_verts.push(ends);
                        edge_faces.push(nf);
                        edge_fk.push(nk);
                        edge_sharp.push(if cut {
                            SHARPNESS_INFINITE
                        } else {
                            lv.edge_sharp[eu]
                        });
                        edge_cut.push(cut);
                        edge_ok.push(self.edge_ok[eu] && !cut);
                        id
                    }
                };
                face_edges.push(ne);
            }
            face_off.push(face_verts.len() as u32);
            face_root.push(lv.face_root[f as usize]);
        }

        // Fans of the new vertices.
        let mut ring_off = Vec::with_capacity(pts.len() + 1);
        ring_off.push(0u32);
        let mut ring_edges = Vec::new();
        let mut ring_faces = Vec::new();
        let mut ring_local = Vec::new();
        for &(v, start, len, whole_cycle) in &runs {
            let (r, _) = lv.ring(v as usize);
            let m = r.len();
            let edges = if whole_cycle { len } else { len + 1 };
            for i in 0..edges {
                let slot = r.start + (start + i) % m;
                ring_edges.push(emap[&lv.ring_edges[slot]]);
                if i < len {
                    ring_faces.push(fmap(lv.ring_faces[slot]).unwrap_or(NONE));
                    ring_local.push(lv.ring_local[slot]);
                } else {
                    ring_faces.push(NONE);
                    ring_local.push(NONE);
                }
            }
            ring_off.push(ring_edges.len() as u32);
        }

        let mut sub = Level {
            nv: pts.len(),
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
        sub.compute_rules();
        let nq = mark[&(q as u32)] as usize;
        (
            Local {
                lv: sub,
                pts,
                complete,
                valid,
                edge_cut,
                edge_ok,
            },
            nq,
        )
    }
}
