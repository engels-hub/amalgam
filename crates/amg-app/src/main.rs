//! The Amalgam desktop application.
//!
//! Spec: S11 §2 (start-up and frame loop). Lane: D.
//!
//! Start-up: diagnostics and the panic hook (FND-07), native crash capture (FND-12), the
//! UI-thread mark, the shared `Gpu`
//! (FND-09) handed to eframe as `WgpuSetup::Existing`, the `JobSystem` whose notifier repaints
//! egui, the feature and UI registries, the recovery check (UI-19), then the first frame. The
//! whole start-up is the tracing span `startup`; its event `first interactive frame` carries
//! `elapsed_ms`.
//!
//! ```text
//! amg-app [--demo] [--tris N] [--theme light|dark|system] [--exit-after-first-frame]
//!         [--recovery-dir DIR | --no-recovery] [--busy-job MS | --stuck-job MS] [FILE.amg]
//! ```
//!
//! Quit (UI-30): the window's close cancels every job and waits for them behind a
//! "Finishing…" spinner (`amg_ui::file::QUIT_GRACE`); after the window closed, `main` waits
//! `QUIT_HOST_WAIT` more. A job still running then (an uncancellable OCCT call) would crash the
//! process when the C runtime destroys OCCT's statics under it, so `main` flushes the logs and
//! ends the process without static teardown. `--busy-job MS` / `--stuck-job MS` start a job of
//! that length that honours / ignores cancel, for the quit tests.
//!
//! Preferences (S11 UI-11) come from `%APPDATA%\Amalgam\prefs.toml`: theme (`--theme` wins for
//! the session), navigation, shortcuts, display quality, the recovery snapshot interval, and the
//! graphics backend and MSAA, which are read here before the GPU opens (`AMG_WGPU_BACKEND` wins).
//!
//! The RND-01 demo icosphere is shown only with `--demo` (S11 UI-28, owner 2026-11-29); `--tris`
//! sets its size. `--no-demo` is still accepted and does nothing.

mod demo;

use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use amg_core::{Aabb3, Dir3, Transform, Vec3};
use amg_doc::RecoveryConfig;
use amg_jobs::diag::{self, DiagConfig};
use amg_jobs::gpu::{BackendSelection, Gpu, GpuConfig, WGPU_BACKEND_ENV};
use amg_jobs::{JobHandle, JobSystem, JobSystemConfig, SpawnOptions};
use amg_render::egui_glue;
use amg_render::{Camera, GpuMesh, Instance, Projection, RenderError, RendererConfig};
use amg_ui::app::{default_layout_path, repaint_notifier};
use amg_ui::file::{RfdDialogs, default_recent_path};
use amg_ui::scene::GpuSceneBackend;
use amg_ui::theme::Theme;
use amg_ui::viewport::RenderViewport;
use amg_ui::{AmalgamApp, AppConfig, UiRegistry};
use anyhow::{Context as _, anyhow, bail};
use egui_wgpu::RenderState;

/// Triangles of the demo mesh (the RND-01 spike size).
const DEFAULT_DEMO_TRIS: usize = 1_000_000;

#[derive(Clone, Debug)]
struct Args {
    tris: usize,
    demo: bool,
    /// `--theme`: overrides the preference for this session.
    theme: Option<Theme>,
    exit_after_first_frame: bool,
    /// `None`: crash recovery off.
    recovery_dir: Option<std::path::PathBuf>,
    open: Option<std::path::PathBuf>,
    /// `--busy-job MS` / `--stuck-job MS` (UI-30 quit tests): a job of that length that
    /// honours cancel (`false`) or ignores it (`true`).
    test_job: Option<(Duration, bool)>,
}

fn parse_args() -> anyhow::Result<Args> {
    parse_args_from(std::env::args().skip(1))
}

/// [`parse_args`] over explicit arguments (without the program name).
fn parse_args_from(args: impl IntoIterator<Item = String>) -> anyhow::Result<Args> {
    let mut out = Args {
        tris: DEFAULT_DEMO_TRIS,
        demo: false,
        theme: None,
        exit_after_first_frame: false,
        recovery_dir: amg_ui::file::default_recovery_dir(),
        open: None,
        test_job: None,
    };
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--tris" => {
                out.tris = it
                    .next()
                    .context("--tris needs a number")?
                    .parse()
                    .context("--tris needs a number")?;
            }
            "--demo" => out.demo = true,
            // Kept so old command lines still start (the demo is off by default since UI-28).
            "--no-demo" => out.demo = false,
            "--theme" => {
                out.theme = match it.next().as_deref() {
                    Some("light") => Some(Theme::Light),
                    Some("dark") => Some(Theme::Dark),
                    Some("system") => Some(Theme::System),
                    other => bail!("--theme light|dark|system, got {other:?}"),
                };
            }
            "--exit-after-first-frame" => out.exit_after_first_frame = true,
            "--recovery-dir" => {
                out.recovery_dir = Some(it.next().context("--recovery-dir needs a folder")?.into());
            }
            "--no-recovery" => out.recovery_dir = None,
            flag @ ("--busy-job" | "--stuck-job") => {
                let ms: u64 = it
                    .next()
                    .with_context(|| format!("{flag} needs milliseconds"))?
                    .parse()
                    .with_context(|| format!("{flag} needs milliseconds"))?;
                out.test_job = Some((Duration::from_millis(ms), flag == "--stuck-job"));
            }
            other if !other.starts_with("--") && out.open.is_none() => {
                out.open = Some(other.into());
            }
            other => bail!(
                "unknown argument `{other}`; usage: amg-app [--demo] [--tris N] \
                 [--theme light|dark|system] [--exit-after-first-frame] \
                 [--recovery-dir DIR | --no-recovery] [--busy-job MS | --stuck-job MS]                  [FILE.amg]"
            ),
        }
    }
    Ok(out)
}

fn main() -> anyhow::Result<std::process::ExitCode> {
    // FND-12: this process may be the minidump writer of another `amg-app`. Before all else.
    if let Some(code) = diag::run_crash_server_if_requested() {
        return Ok(code);
    }
    let start = Instant::now();
    let args = parse_args()?;
    let diag_guard = diag::init(&DiagConfig {
        app_name: "amalgam",
        version: env!("CARGO_PKG_VERSION"),
        git_sha: env!("AMG_GIT_SHA"),
        ..DiagConfig::default()
    })?;
    diag::install_panic_hook();
    // FND-12: minidumps of native crashes (OCCT, Manifold, drivers); never fatal.
    let native_crashes = diag::install_native_crash_capture()
        .inspect_err(|e| {
            tracing::warn!(
                "no native crash capture: {}",
                amg_core::report_diagnostic(e)
            );
        })
        .ok();
    amg_jobs::mark_ui_thread();
    let log_dir = diag_guard.log_dir().to_path_buf();

    let startup = tracing::info_span!("startup");
    // UI-11: read before the GPU opens (backend and MSAA apply at start-up only).
    let prefs_path = amg_ui::prefs::default_prefs_path();
    let prefs = startup.in_scope(|| {
        prefs_path
            .as_deref()
            .map(amg_ui::prefs::Prefs::load_or_default)
            .unwrap_or_default()
    });
    let (gpu, jobs, slot, registry) = startup.in_scope(|| -> anyhow::Result<_> {
        let mut cfg = GpuConfig::from_env();
        if std::env::var_os(WGPU_BACKEND_ENV).is_none()
            && let Some(v) = prefs.graphics.backend.env_value()
        {
            cfg = cfg.with_backend(BackendSelection::parse(Some(v))?);
        }
        cfg.optional_features |= amg_render::OPTIONAL_FEATURES;
        // Allowed before the event loop (spec §2 step 2).
        let gpu = Gpu::new_blocking(&cfg).context("open the GPU device")?;
        let info = gpu.info();
        tracing::info!(adapter = %info.name, backend = ?info.backend, "GPU device open");

        let slot: Arc<OnceLock<egui::Context>> = Arc::new(OnceLock::new());
        let jobs = Arc::new(JobSystem::new(JobSystemConfig {
            notifier: Some(repaint_notifier(&slot)),
            ..JobSystemConfig::default()
        })?);
        amg_features::implicit::link();
        amg_features::mesh::link();
        amg_features::sketch::link();
        let registry = UiRegistry::build();
        tracing::info!(modules = ?registry.modules(), "UI registry built");
        Ok((gpu, jobs, slot, registry))
    })?;

    let native = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        wgpu_options: egui_wgpu::WgpuConfiguration {
            surface: egui_wgpu::SurfaceConfig::HIGH_THROUGHPUT,
            wgpu_setup: egui_wgpu::WgpuSetup::Existing(egui_wgpu::WgpuSetupExisting {
                instance: gpu.instance().clone(),
                adapter: gpu.adapter().clone(),
                device: gpu.device().clone(),
                queue: gpu.queue().clone(),
            }),
            ..Default::default()
        },
        multisampling: 0,
        depth_buffer: 0,
        stencil_buffer: 0,
        viewport: egui::ViewportBuilder::default()
            .with_title("Amalgam")
            .with_inner_size([1600.0, 960.0])
            .with_min_inner_size([800.0, 500.0]),
        ..Default::default()
    };

    if let Some((length, stuck)) = args.test_job {
        spawn_test_job(&jobs, length, stuck);
    }
    let app_jobs = Arc::clone(&jobs);
    let run = eframe::run_native(
        "Amalgam",
        native,
        Box::new(move |cc| {
            let _ = slot.set(cc.egui_ctx.clone());
            let rs = cc
                .wgpu_render_state
                .clone()
                .context("eframe must run on the wgpu renderer")?;
            if !egui_glue::shares_device(&rs, &gpu) {
                return Err(anyhow!("egui does not draw with the shared Gpu device").into());
            }
            let renderer = RendererConfig {
                msaa_samples: prefs.graphics.msaa_samples(),
                ..RendererConfig::default()
            };
            egui_glue::install(&rs, Arc::clone(&gpu), &renderer, 1)?;
            let view = egui_glue::with_renderer(&rs, |r| r.create_view([1, 1]))
                .context("renderer installed")?;
            let mut app = AmalgamApp::with_prefs(
                AppConfig {
                    jobs: Arc::clone(&app_jobs),
                    repaint: slot,
                    // RND-17: view settings (the ground grid) are remembered per user.
                    viewport: Box::new(
                        RenderViewport::new(rs.clone(), view)
                            .with_prefs_path(amg_ui::view_prefs::default_view_prefs_path()),
                    ),
                    registry,
                    theme: args.theme.unwrap_or(prefs.general.theme),
                    layout_path: default_layout_path(),
                },
                prefs.clone(),
            );
            app.set_prefs_path(prefs_path.clone());
            if let Some(t) = args.theme {
                app.set_theme(t);
            }
            app.set_log_dir(log_dir);
            // UI-19: native dialogs modal to this window, Open Recent, crash recovery. The
            // recovery check runs before the first frame; recovering happens on jobs.
            app.set_file_dialog_backend(Arc::new(RfdDialogs::with_parent(cc)));
            app.set_recent_path(default_recent_path());
            if let Some(dir) = &args.recovery_dir {
                app.set_recovery(Some(RecoveryConfig {
                    snapshot_interval: prefs.general.autosave_interval(),
                    ..RecoveryConfig::new(dir)
                }));
                let n = app.check_recovery();
                tracing::info!(candidates = n, dir = %dir.display(), "recovery check");
            }
            if let Some(path) = &args.open {
                app.open_path(path.clone());
            }
            // UI-20: document bodies go through the scene adapter into S10's RenderScene.
            match GpuSceneBackend::egui(rs.clone()) {
                Some(backend) => app.set_scene_backend(Box::new(backend)),
                None => tracing::warn!("no renderer installed: bodies are not displayed"),
            }
            if let Some(path) = amg_ui::shortcut::default_shortcuts_path()
                && let Err(e) = app.load_shortcuts_file(&path)
            {
                tracing::warn!("ignoring {}: {e}", path.display());
            }
            let demo = args
                .demo
                .then(|| spawn_demo(&app_jobs, Arc::clone(&gpu), args.tris));
            Ok(Box::new(Shell {
                app,
                rs,
                demo,
                startup: Some((startup, start)),
                exit_after_first_frame: args.exit_after_first_frame,
            }))
        }),
    );
    // UI-30: the quit path cancelled the jobs and waited `QUIT_GRACE` for them; wait a little
    // more now that the window is gone.
    let t0 = Instant::now();
    let report = jobs.shutdown(amg_ui::file::QUIT_HOST_WAIT);
    let stuck = !report.still_running.is_empty();
    if stuck {
        let labels: Vec<&str> = report
            .still_running
            .iter()
            .map(|j| j.label.as_ref())
            .collect();
        tracing::warn!(
            ?labels,
            "jobs still running at exit; ending the process without static teardown"
        );
    } else {
        tracing::info!(
            waited_ms = t0.elapsed().as_secs_f64() * 1e3,
            "exit: every job stopped"
        );
    }
    drop(native_crashes);
    drop(diag_guard);
    if stuck {
        // A job still inside native code (an uncancellable OCCT call) crashes with 0xC0000005
        // when the C runtime destroys OCCT's statics under it: end the process without
        // running them. Logs are flushed (guards dropped above); there is nothing else to save.
        let code = match &run {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("the window failed: {e}");
                1
            }
        };
        diag::exit_without_teardown(code);
    }
    run.map_err(|e| anyhow!("the window failed: {e}"))?;
    Ok(std::process::ExitCode::SUCCESS)
}

/// `--busy-job` / `--stuck-job` (UI-30 quit tests): a job that runs `length`, checking for
/// cancel every 5 ms unless `stuck` (like an uncancellable kernel call).
fn spawn_test_job(jobs: &JobSystem, length: Duration, stuck: bool) {
    let label = if stuck {
        "Stuck test job"
    } else {
        "Busy test job"
    };
    let handle = jobs.spawn_fn(label, SpawnOptions::default(), move |ctx| {
        let t0 = Instant::now();
        while t0.elapsed() < length {
            if !stuck {
                ctx.checkpoint()?;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok::<_, amg_jobs::Cancelled>(())
    });
    drop(handle); // detached: the job panel shows it until it ends
}

/// Generates and uploads the demo mesh on a job (never on the UI thread).
fn spawn_demo(
    jobs: &JobSystem,
    gpu: Arc<Gpu>,
    tris: usize,
) -> JobHandle<(GpuMesh, Aabb3), RenderError> {
    jobs.spawn_fn("demo mesh", SpawnOptions::default(), move |ctx| {
        let data = demo::displaced_icosphere(tris);
        ctx.checkpoint()?;
        let bounds =
            Aabb3::from_points(data.positions.iter().map(|p| {
                data.origin + Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
            }));
        let mesh = amg_render::upload_mesh(&gpu, &data, ctx)?;
        Ok((mesh, bounds))
    })
}

/// eframe glue around [`AmalgamApp`]: start-up timing and the demo mesh.
struct Shell {
    app: AmalgamApp,
    rs: RenderState,
    demo: Option<JobHandle<(GpuMesh, Aabb3), RenderError>>,
    startup: Option<(tracing::Span, Instant)>,
    exit_after_first_frame: bool,
}

impl Shell {
    fn take_demo(&mut self, ctx: &egui::Context) {
        let Some(handle) = &mut self.demo else {
            return;
        };
        let Some(result) = handle.try_take() else {
            return;
        };
        self.demo = None;
        match result {
            Ok((mesh, bounds)) => {
                let triangles = mesh.triangle_count();
                egui_glue::with_renderer(&self.rs, |r| {
                    let key = r.scene_mut().insert_mesh(mesh);
                    r.scene_mut()
                        .add_instance(Instance::new(key, Transform::IDENTITY));
                });
                // The viewport draws the document's camera (UI-03 navigation moves it).
                self.app.active_document_mut().camera = home_camera(&bounds);
                tracing::info!(triangles, "demo mesh in the scene");
                ctx.request_repaint();
            }
            Err(e) => tracing::warn!("demo mesh failed: {e}"),
        }
    }
}

/// Fusion-like home view: from front-right-top, Z up.
fn home_camera(bounds: &Aabb3) -> Camera {
    let target = bounds.center();
    let distance = bounds.diagonal() * 1.3;
    let dir = Vec3::new(1.0, -1.0, 0.8).normalize();
    Camera {
        eye: target + dir * distance,
        target,
        up: Dir3::Z,
        projection: Projection::Perspective {
            fov_y: 30f64.to_radians(),
        },
    }
}

impl eframe::App for Shell {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.app.logic(ctx);
        self.take_demo(ctx);
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.app.ui(ui);
        if let Some((span, t0)) = self.startup.take() {
            let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
            span.in_scope(|| tracing::info!(elapsed_ms, "first interactive frame"));
            if self.exit_after_first_frame {
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    fn on_exit(&mut self) {
        // Clean close: the recovery folders go, so nothing is offered at the next start.
        self.app.shutdown();
        if let Err(e) = self.app.save_layout() {
            tracing::warn!("could not save the dock layout: {e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Args {
        parse_args_from(args.iter().map(|s| (*s).to_owned())).unwrap()
    }

    #[test]
    fn the_demo_mesh_is_off_unless_asked_for() {
        assert!(!parse(&[]).demo);
        assert!(parse(&["--demo"]).demo);
        assert!(!parse(&["--no-demo"]).demo);
        assert!(!parse(&["--demo", "--no-demo"]).demo);
        let a = parse(&["--demo", "--tris", "5000", "part.amg"]);
        assert!(a.demo);
        assert_eq!(a.tris, 5000);
        assert_eq!(a.open.as_deref(), Some(std::path::Path::new("part.amg")));
    }

    /// UI-11: without `--theme` the preference decides; with it, the flag wins.
    #[test]
    fn the_theme_flag_is_optional() {
        assert_eq!(parse(&[]).theme, None);
        assert_eq!(parse(&["--theme", "light"]).theme, Some(Theme::Light));
        assert!(parse_args_from(["--theme".to_owned(), "pink".to_owned()]).is_err());
    }

    /// UI-30: the quit-test jobs.
    #[test]
    fn the_test_job_flags_take_milliseconds() {
        assert_eq!(parse(&[]).test_job, None);
        assert_eq!(
            parse(&["--busy-job", "250"]).test_job,
            Some((Duration::from_millis(250), false))
        );
        assert_eq!(
            parse(&["--stuck-job", "3000"]).test_job,
            Some((Duration::from_secs(3), true))
        );
        assert!(parse_args_from(["--busy-job".to_owned()]).is_err());
        assert!(parse_args_from(["--stuck-job".to_owned(), "x".to_owned()]).is_err());
    }

    #[test]
    fn unknown_flags_are_rejected() {
        assert!(parse_args_from(["--bogus".to_owned()]).is_err());
    }
}
