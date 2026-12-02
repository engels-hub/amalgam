//! A kernel wrapper for the SOL-20 tests: forwards every `BrepKernel` method to OCCT (the
//! shape of `solid_common/failing.rs` and `amg-brep/tests/api_contract.rs`'s `Forward`) except
//! `fillet`, which per [`Mode`] either runs `solid.fillet` itself on the case (S20's corpus
//! harness then judges the feature as if it were the op) or is an injected slow strategy.

#![allow(dead_code, reason = "shared test module")]

use std::time::{Duration, Instant};

use amg_doc::ComputeMode;
use amg_features::solid::fillet::harness::{FilletCase, run_fillet};

use amg_brep::geom::{CurveSeg, FaceBounds, PlanarProfile, Surface};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, ChamferSpec, CheckOpts, CheckReport, Classification,
    DistanceResult, EdgeEnds, EdgeId, FaceBuild, FaceId, FilletOpts, FilletSpec, HealOpts, JobCtx,
    KResult, KernelError, LoftSection, MassProps, OcctKernel, OffsetJoin, OpResult, PipeOpts,
    PrismExtent, PrismOpts, RayHit, SewOpts, Shape, ShellOpts, SubShape, SubShapeGeom,
    SurfacePoint, TessMesh, TessQuality, ThruSectionsOpts, Tolerance, UnifyOpts,
};
use amg_core::{Line3, Plane, Point2, Point3, Ray3, Vec3};

impl BrepKernel for Wrap {
    fn check(&self, s: &Shape, opts: &CheckOpts) -> CheckReport {
        self.inner.check(s, opts)
    }

    fn make_planar_faces(
        &self,
        profiles: &[PlanarProfile],
        tol: &Tolerance,
    ) -> KResult<Vec<FaceBuild>> {
        self.inner.make_planar_faces(profiles, tol)
    }

    fn make_planar_polygon(
        &self,
        outer: &[Point3],
        holes: &[Vec<Point3>],
        tol: &Tolerance,
    ) -> KResult<Shape> {
        self.inner.make_planar_polygon(outer, holes, tol)
    }

    fn make_face(&self, surface: &Surface, bounds: &FaceBounds, tol: f64) -> KResult<FaceBuild> {
        self.inner.make_face(surface, bounds, tol)
    }

    fn make_thin_face(
        &self,
        p: &amg_brep::geom::ThinProfile,
        tol: &Tolerance,
    ) -> KResult<amg_brep::ThinFace> {
        self.inner.make_thin_face(p, tol)
    }
    fn make_wire(&self, segs: &[CurveSeg], tol: &Tolerance) -> KResult<OpResult> {
        self.inner.make_wire(segs, tol)
    }

    fn make_box(&self, frame: &Plane, size: Vec3) -> KResult<OpResult> {
        self.inner.make_box(frame, size)
    }

    fn make_cylinder(
        &self,
        frame: &Plane,
        radius: f64,
        height: f64,
        angle: f64,
    ) -> KResult<OpResult> {
        self.inner.make_cylinder(frame, radius, height, angle)
    }

    fn make_cone(
        &self,
        frame: &Plane,
        r1: f64,
        r2: f64,
        height: f64,
        angle: f64,
    ) -> KResult<OpResult> {
        self.inner.make_cone(frame, r1, r2, height, angle)
    }

    fn make_sphere(&self, frame: &Plane, radius: f64) -> KResult<OpResult> {
        self.inner.make_sphere(frame, radius)
    }

    fn make_torus(&self, frame: &Plane, major: f64, minor: f64, angle: f64) -> KResult<OpResult> {
        self.inner.make_torus(frame, major, minor, angle)
    }

    fn prism(
        &self,
        profile: &Shape,
        extent: &PrismExtent,
        opts: &PrismOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.prism(profile, extent, opts, ctx)
    }

    fn revol(&self, profile: &Shape, axis: &Line3, angle: f64, ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.revol(profile, axis, angle, ctx)
    }

    fn pipe(
        &self,
        operands: &[Shape],
        profiles: usize,
        opts: &PipeOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.pipe(operands, profiles, opts, ctx)
    }

    fn thru_sections(
        &self,
        wires: &[Shape],
        sections: &[LoftSection],
        opts: &ThruSectionsOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.thru_sections(wires, sections, opts, ctx)
    }

    fn mirrored(&self, s: &Shape, plane: &Plane) -> KResult<OpResult> {
        self.inner.mirrored(s, plane)
    }

    fn boolean(
        &self,
        op: BoolOp,
        objects: &[Shape],
        tools: &[Shape],
        opts: &BoolOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        // S20 KH-04: the analytic fast path builds fillets from booleans, so an injected slow
        // strategy slows them too (otherwise the fast path would bypass it).
        if let Mode::Slow { delay, forward } = self.mode {
            self.wait(delay, ctx)?;
            if !forward {
                return Err(KernelError::OpFailed {
                    op: "boolean",
                    message: "injected slow failure".into(),
                    offending: Vec::new(),
                });
            }
        }
        self.inner.boolean(op, objects, tools, opts, ctx)
    }

    fn split(
        &self,
        objects: &[Shape],
        tools: &[Shape],
        opts: &BoolOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.split(objects, tools, opts, ctx)
    }

    fn section(&self, a: &Shape, b: &Shape, ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.section(a, b, ctx)
    }

    fn fillet(
        &self,
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
        opts: &FilletOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.wrapped_fillet(s, edges, opts, ctx)
    }

    fn chamfer(
        &self,
        s: &Shape,
        edges: &[(EdgeId, ChamferSpec)],
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.chamfer(s, edges, ctx)
    }

    fn fillet_max_radius(
        &self,
        s: &Shape,
        edges: &[EdgeId],
        hi: f64,
        iterations: u32,
        ctx: &JobCtx,
    ) -> KResult<f64> {
        self.inner.fillet_max_radius(s, edges, hi, iterations, ctx)
    }

    fn shell(
        &self,
        s: &Shape,
        remove: &[FaceId],
        opts: &ShellOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.shell(s, remove, opts, ctx)
    }

    fn offset(
        &self,
        s: &Shape,
        distance: f64,
        join: OffsetJoin,
        tol: f64,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.offset(s, distance, join, tol, ctx)
    }

    fn thicken(
        &self,
        s: &Shape,
        thickness: f64,
        join: OffsetJoin,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.thicken(s, thickness, join, ctx)
    }

    fn heal(&self, s: &Shape, opts: &HealOpts, ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.heal(s, opts, ctx)
    }

    fn unify_same_domain(&self, s: &Shape, opts: &UnifyOpts) -> KResult<OpResult> {
        self.inner.unify_same_domain(s, opts)
    }

    fn sew(&self, faces: &[Shape], opts: &SewOpts, ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.sew(faces, opts, ctx)
    }

    fn make_solid(&self, shell: &Shape) -> KResult<OpResult> {
        self.inner.make_solid(shell)
    }

    fn make_compound(&self, parts: &[Shape]) -> KResult<Shape> {
        self.inner.make_compound(parts)
    }

    fn plane_section(&self, s: &Shape, plane: &Plane) -> KResult<Vec<CurveSeg>> {
        self.inner.plane_section(s, plane)
    }

    fn project_edges(&self, s: &Shape, edges: &[EdgeId], plane: &Plane) -> KResult<Vec<CurveSeg>> {
        self.inner.project_edges(s, edges, plane)
    }

    fn silhouette_curves(
        &self,
        s: &Shape,
        faces: &[FaceId],
        dir: amg_core::Dir3,
    ) -> KResult<Vec<CurveSeg>> {
        self.inner.silhouette_curves(s, faces, dir)
    }

    fn silhouette_split(
        &self,
        s: &Shape,
        faces: &[FaceId],
        dir: amg_core::Dir3,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.silhouette_split(s, faces, dir, ctx)
    }

    fn tessellate(&self, s: &Shape, q: &TessQuality, ctx: &JobCtx) -> KResult<TessMesh> {
        self.inner.tessellate(s, q, ctx)
    }

    fn tessellate_many(
        &self,
        shapes: &[Shape],
        q: &TessQuality,
        ctx: &JobCtx,
    ) -> Vec<KResult<TessMesh>> {
        self.inner.tessellate_many(shapes, q, ctx)
    }

    fn tessellate_edge(&self, s: &Shape, e: EdgeId, q: &TessQuality) -> KResult<Vec<Point3>> {
        self.inner.tessellate_edge(s, e, q)
    }

    fn mass_props(&self, s: &Shape) -> KResult<MassProps> {
        self.inner.mass_props(s)
    }

    fn classify(&self, s: &Shape, p: Point3, tol: f64) -> KResult<Classification> {
        self.inner.classify(s, p, tol)
    }

    fn distance(&self, a: &Shape, b: &Shape) -> KResult<DistanceResult> {
        self.inner.distance(a, b)
    }

    fn closest_point(&self, s: &Shape, p: Point3) -> KResult<DistanceResult> {
        self.inner.closest_point(s, p)
    }

    fn ray_cast(&self, s: &Shape, ray: &Ray3, max_t: f64) -> KResult<Option<RayHit>> {
        self.inner.ray_cast(s, ray, max_t)
    }

    fn interference(&self, a: &Shape, b: &Shape, ctx: &JobCtx) -> KResult<Option<OpResult>> {
        self.inner.interference(a, b, ctx)
    }

    fn eval_surface(&self, s: &Shape, f: FaceId, uv: Point2) -> KResult<SurfacePoint> {
        self.inner.eval_surface(s, f, uv)
    }

    fn project_point_on_face(&self, s: &Shape, f: FaceId, p: Point3) -> KResult<(Point2, Point3)> {
        self.inner.project_point_on_face(s, f, p)
    }

    fn edge_ends(&self, s: &Shape, e: EdgeId) -> KResult<EdgeEnds> {
        self.inner.edge_ends(s, e)
    }

    fn sub_geom(&self, s: &Shape, sub: SubShape) -> KResult<SubShapeGeom> {
        self.inner.sub_geom(s, sub)
    }

    fn sub_geom_all(&self, s: &Shape) -> KResult<[Vec<SubShapeGeom>; 3]> {
        self.inner.sub_geom_all(s)
    }

    fn draft(
        &self,
        s: &Shape,
        faces: &[FaceId],
        opts: &amg_brep::DraftOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.draft(s, faces, opts, ctx)
    }

    fn defeature(&self, s: &Shape, faces: &[FaceId], ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.defeature(s, faces, ctx)
    }

    fn replace_face(
        &self,
        s: &Shape,
        face: FaceId,
        with: &Surface,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.replace_face(s, face, with, ctx)
    }

    fn split_faces(
        &self,
        s: &Shape,
        faces: &[FaceId],
        tool: &Shape,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        self.inner.split_faces(s, faces, tool, ctx)
    }

    fn offset_faces(&self, s: &Shape, faces: &[(FaceId, f64)], ctx: &JobCtx) -> KResult<OpResult> {
        self.inner.offset_faces(s, faces, ctx)
    }
}

/// What `fillet` does.
#[derive(Clone, Copy, Debug)]
pub enum Mode {
    /// `solid.fillet` (full compute, the robust chain on `inner`) on the case: the shape and
    /// edges as the op got them; the op's `FilletOpts` are not a feature field and are dropped.
    Feature {
        /// The feature's `tangent_chain` flag.
        tangent_chain: bool,
    },
    /// An injected slow strategy: every `fillet` call takes `delay` (returning `Cancelled` as
    /// soon as its job is cancelled), then forwards to `inner` (`forward`) or fails.
    Slow {
        /// How long each call takes.
        delay: Duration,
        /// Forward to OCCT after the delay; else fail with `LocalOpFailed`.
        forward: bool,
    },
}

/// OCCT with a replaced `fillet`.
pub struct Wrap {
    pub inner: OcctKernel,
    pub mode: Mode,
}

impl Wrap {
    /// Sleeps `delay`, returning `Cancelled` as soon as the job is cancelled.
    fn wait(&self, delay: Duration, ctx: &JobCtx) -> KResult<()> {
        let start = Instant::now();
        while start.elapsed() < delay {
            if ctx.is_cancelled() {
                return Err(KernelError::Cancelled);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }

    fn wrapped_fillet(
        &self,
        s: &Shape,
        edges: &[(EdgeId, FilletSpec)],
        opts: &FilletOpts,
        ctx: &JobCtx,
    ) -> KResult<OpResult> {
        match self.mode {
            Mode::Feature { tangent_chain } => {
                let case = FilletCase {
                    shape: s,
                    edges,
                    tangent_chain,
                    mode: ComputeMode::Full,
                };
                match run_fillet(&self.inner, &case) {
                    Ok(run) => Ok(OpResult {
                        history: amg_brep::robust::identity_history(&run.shape),
                        shape: run.shape,
                        warnings: Vec::new(),
                    }),
                    Err(e) => Err(e.to_kernel_error()),
                }
            }
            Mode::Slow { delay, forward } => {
                self.wait(delay, ctx)?;
                if forward {
                    self.inner.fillet(s, edges, opts, ctx)
                } else {
                    Err(KernelError::LocalOpFailed {
                        op: "fillet",
                        message: "injected slow failure".into(),
                        offending: Vec::new(),
                        partial: None,
                    })
                }
            }
        }
    }
}
