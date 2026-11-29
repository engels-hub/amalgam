//! `recompute`, `export`, `convert` and `props` (S18 SCR-05): thin wrappers over
//! [`amg_script::ops`].
//!
//! Standard output carries the result only (text, or with `--json` one JSON report with
//! `"schema": 1`); progress, warnings and errors go to standard error. Exit codes: 0 success,
//! 1 error, 2 usage (clap), 3 done but a feature of the design failed, 130 cancelled.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::SystemTime;

use amg_core::Diagnostic as _;
use amg_core::units::LengthUnit;
use amg_doc::{FormatError, SaveOptions};
use amg_features::io::ExportRefinement;
use amg_io::Format;
use amg_jobs::diag::DiagGuard;
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig};
use amg_script::ScriptError;
use amg_script::host::ScriptDoc;
use amg_script::ops::{
    self, BodyFilter, ConvertRequest, ExportRequest, ExportSummary, PropsReport, RecomputeReport,
};
use clap::{Args, Subcommand, ValueEnum};
use serde::Serialize;

use crate::runner::{self, Outcome};

pub(crate) const EXIT_ERROR: u8 = 1;
const EXIT_FEATURE_ERRORS: u8 = 3;
pub(crate) const EXIT_CANCELLED: u8 = 130;

#[derive(Debug, Subcommand)]
pub(crate) enum DocCommand {
    /// Recompute a design and report the health of every feature.
    Recompute(RecomputeArgs),
    /// Export the bodies of a design to a mesh file.
    Export(ExportArgs),
    /// Convert a mesh file (STL, 3MF, OBJ, PLY) to another format.
    Convert(ConvertArgs),
    /// Volume, area, mass, centroid and bounding box of the mesh bodies of a design.
    Props(PropsArgs),
}

#[derive(Debug, Args)]
pub(crate) struct RecomputeArgs {
    /// The design (`.amg`).
    file: PathBuf,
    /// Save the file with the geometry cache, so that it opens without recomputing.
    #[arg(long)]
    save: bool,
    /// Print the report as JSON.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Args)]
pub(crate) struct ExportArgs {
    /// The design (`.amg`).
    file: PathBuf,
    /// The mesh file to write.
    #[arg(short, long)]
    output: PathBuf,
    /// Output format; by default from the extension of the output.
    #[arg(long, value_enum)]
    format: Option<FormatArg>,
    /// Only the bodies with these names, visible or not (default: every visible body).
    #[arg(long, value_delimiter = ',', value_name = "NAME")]
    bodies: Vec<String>,
    /// Tessellation of solid bodies (default: medium).
    #[arg(long, value_enum)]
    refinement: Option<RefinementArg>,
    /// Print the summary as JSON.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Args)]
pub(crate) struct ConvertArgs {
    /// The mesh file to read; its format is recognised from the content.
    input: PathBuf,
    /// The mesh file to write; its format is taken from the extension.
    output: PathBuf,
    /// Unit of the numbers in the input, overriding what the file says.
    #[arg(long, value_enum)]
    unit: Option<UnitArg>,
    /// Print the summary as JSON.
    #[arg(long)]
    json: bool,
}

#[derive(Debug, Args)]
pub(crate) struct PropsArgs {
    /// The design (`.amg`).
    file: PathBuf,
    /// Only the bodies with these names, visible or not (default: every visible body).
    #[arg(long, value_delimiter = ',', value_name = "NAME")]
    bodies: Vec<String>,
    /// Print the report as JSON.
    #[arg(long)]
    json: bool,
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum FormatArg {
    Stl,
    #[value(name = "3mf")]
    ThreeMf,
    Obj,
    Ply,
}

impl From<FormatArg> for Format {
    fn from(f: FormatArg) -> Format {
        match f {
            FormatArg::Stl => Format::Stl,
            FormatArg::ThreeMf => Format::ThreeMf,
            FormatArg::Obj => Format::Obj,
            FormatArg::Ply => Format::Ply,
        }
    }
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum RefinementArg {
    Low,
    Medium,
    High,
}

impl From<RefinementArg> for ExportRefinement {
    fn from(r: RefinementArg) -> ExportRefinement {
        match r {
            RefinementArg::Low => ExportRefinement::Low,
            RefinementArg::Medium => ExportRefinement::Medium,
            RefinementArg::High => ExportRefinement::High,
        }
    }
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum UnitArg {
    Mm,
    Cm,
    M,
    In,
    Ft,
}

impl From<UnitArg> for LengthUnit {
    fn from(u: UnitArg) -> LengthUnit {
        match u {
            UnitArg::Mm => LengthUnit::Millimetre,
            UnitArg::Cm => LengthUnit::Centimetre,
            UnitArg::M => LengthUnit::Metre,
            UnitArg::In => LengthUnit::Inch,
            UnitArg::Ft => LengthUnit::Foot,
        }
    }
}

/// Why a command failed.
#[derive(Debug, thiserror::Error)]
pub(crate) enum Failure {
    /// Ctrl+C.
    #[error("cancelled")]
    Cancelled,
    /// An operation of `amg-script` failed.
    #[error("{context}: {}", describe(source))]
    Script {
        /// What was being done, with the file.
        context: String,
        /// The error.
        source: ScriptError,
    },
    /// A `kernel` command failed.
    #[error("{0}")]
    Kernel(String),
    /// A report could not be serialized.
    #[error("cannot write the report: {0}")]
    Report(#[from] serde_json::Error),
    /// A bug.
    #[error("internal error: {0}")]
    Panicked(String),
}

impl From<amg_jobs::Cancelled> for Failure {
    fn from(_: amg_jobs::Cancelled) -> Self {
        Failure::Cancelled
    }
}

/// The message of an error; a [`FormatError`] is named (`FormatError::Corrupt: ...`).
fn describe(e: &ScriptError) -> String {
    match e {
        ScriptError::Format(f) => format!("FormatError::{}: {f}", variant(f)),
        e => e.user_message(),
    }
}

fn variant(e: &FormatError) -> String {
    format!("{e:?}")
        .chars()
        .take_while(char::is_ascii_alphanumeric)
        .collect()
}

/// Turns an operation's error into a [`Failure`] that says what was being done.
fn context<T>(result: Result<T, ScriptError>, what: impl FnOnce() -> String) -> Result<T, Failure> {
    result.map_err(|source| match source {
        ScriptError::Cancelled => Failure::Cancelled,
        source => Failure::Script {
            context: what(),
            source,
        },
    })
}

/// What a successful command has to say.
#[derive(Debug, Default)]
struct Output {
    /// Standard output: the text or the JSON report.
    stdout: String,
    /// Standard error: warnings and failed features.
    notes: Vec<String>,
    /// A feature of the design failed (exit code 3).
    feature_errors: bool,
}

impl DocCommand {
    fn label(&self) -> &'static str {
        match self {
            DocCommand::Recompute(_) => "recompute",
            DocCommand::Export(_) => "export",
            DocCommand::Convert(_) => "convert",
            DocCommand::Props(_) => "props",
        }
    }

    /// Files this command writes through a temporary file.
    fn outputs(&self) -> Vec<PathBuf> {
        match self {
            DocCommand::Recompute(a) if a.save => vec![a.file.clone()],
            DocCommand::Recompute(_) | DocCommand::Props(_) => Vec::new(),
            // An OBJ export also writes the material file.
            DocCommand::Export(a) => vec![a.output.clone(), a.output.with_extension("mtl")],
            DocCommand::Convert(a) => vec![a.output.clone(), a.output.with_extension("mtl")],
        }
    }

    fn execute(self, jobs: &Arc<JobSystem>, ctx: &JobCtx) -> Result<Output, Failure> {
        match self {
            DocCommand::Recompute(a) => recompute(&a, jobs, ctx),
            DocCommand::Export(a) => export(a, jobs, ctx),
            DocCommand::Convert(a) => convert(&a, jobs, ctx),
            DocCommand::Props(a) => props(a, jobs, ctx),
        }
    }
}

/// Opens the design and brings it up to date. Load warnings and failed features become notes.
fn open_and_recompute(
    file: &Path,
    jobs: &Arc<JobSystem>,
    ctx: &JobCtx,
    out: &mut Output,
) -> Result<(ScriptDoc, RecomputeReport), Failure> {
    ctx.progress_msg(0.0, "Opening");
    let mut doc = context(ScriptDoc::open(file, Arc::clone(jobs)), || {
        format!("cannot open {}", file.display())
    })?;
    out.notes
        .extend(doc.warnings().iter().map(|w| format!("warning: {w}")));
    ctx.checkpoint()?;
    ctx.progress_msg(0.1, "Recomputing");
    let report = context(ops::recompute(&mut doc, &ctx.cancel_token()), || {
        format!("cannot recompute {}", file.display())
    })?;
    for f in report.features.iter().filter(|f| f.health == "error") {
        out.notes.push(format!(
            "error: feature {} `{}` ({}) failed: {}",
            f.id.0,
            f.name,
            f.kind,
            f.messages.join("; ")
        ));
    }
    out.feature_errors = report.has_errors();
    Ok((doc, report))
}

fn render<T: Serialize>(
    json: bool,
    report: &T,
    text: impl FnOnce(&T) -> String,
) -> Result<String, Failure> {
    Ok(if json {
        let mut s = serde_json::to_string_pretty(report)?;
        s.push('\n');
        s
    } else {
        text(report)
    })
}

fn recompute(a: &RecomputeArgs, jobs: &Arc<JobSystem>, ctx: &JobCtx) -> Result<Output, Failure> {
    let mut out = Output::default();
    let (mut doc, report) = open_and_recompute(&a.file, jobs, ctx, &mut out)?;
    if a.save {
        let opts = SaveOptions {
            cache: Some(doc.document().cache_export()),
            ..SaveOptions::default()
        };
        context(doc.save_in(None, &opts, &ctx.sub(0.5, 1.0)), || {
            format!("cannot save {}", a.file.display())
        })?;
    }
    out.stdout = render(a.json, &report, |r| {
        let mut s = recompute_text(r);
        if a.save {
            let _ = writeln!(s, "saved {}", a.file.display());
        }
        s
    })?;
    Ok(out)
}

fn export(a: ExportArgs, jobs: &Arc<JobSystem>, ctx: &JobCtx) -> Result<Output, Failure> {
    let mut out = Output::default();
    let (mut doc, _) = open_and_recompute(&a.file, jobs, ctx, &mut out)?;
    let request = ExportRequest {
        format: a.format.map(Format::from),
        bodies: filter(a.bodies),
        refinement: a.refinement.map(ExportRefinement::from),
        ..ExportRequest::new(&a.output)
    };
    let summary = context(
        ops::export_in(&mut doc, &request, &ctx.sub(0.2, 1.0)),
        || {
            format!(
                "cannot export {} to {}",
                a.file.display(),
                a.output.display()
            )
        },
    )?;
    finish_export(&mut out, a.json, &summary)?;
    Ok(out)
}

fn convert(a: &ConvertArgs, jobs: &Arc<JobSystem>, ctx: &JobCtx) -> Result<Output, Failure> {
    let mut out = Output::default();
    let request = ConvertRequest {
        unit: a.unit.map(LengthUnit::from),
        ..ConvertRequest::new(&a.input, &a.output)
    };
    let summary = context(ops::convert_in(&request, jobs, ctx), || {
        format!(
            "cannot convert {} to {}",
            a.input.display(),
            a.output.display()
        )
    })?;
    finish_export(&mut out, a.json, &summary)?;
    Ok(out)
}

fn props(a: PropsArgs, jobs: &Arc<JobSystem>, ctx: &JobCtx) -> Result<Output, Failure> {
    let mut out = Output::default();
    let (mut doc, _) = open_and_recompute(&a.file, jobs, ctx, &mut out)?;
    ctx.progress_msg(0.5, "Measuring");
    let report = context(
        ops::properties(&mut doc, &filter(a.bodies), &ctx.cancel_token()),
        || format!("cannot measure {}", a.file.display()),
    )?;
    out.stdout = render(a.json, &report, props_text)?;
    Ok(out)
}

fn filter(names: Vec<String>) -> BodyFilter {
    if names.is_empty() {
        BodyFilter::AllVisible
    } else {
        BodyFilter::Names(names)
    }
}

/// The summary of `export` and `convert`. In text mode the warnings go to standard error; the
/// JSON report carries them itself.
fn finish_export(out: &mut Output, json: bool, summary: &ExportSummary) -> Result<(), Failure> {
    if !json {
        out.notes
            .extend(summary.warnings.iter().map(|w| format!("warning: {w}")));
    }
    out.stdout = render(json, summary, |s| {
        format!(
            "wrote {}: {}, {} bodies, {} triangles, {} bytes in {:.0} ms\n",
            s.path.display(),
            s.format,
            s.bodies,
            s.triangles,
            s.bytes,
            s.millis
        )
    })?;
    Ok(())
}

fn recompute_text(r: &RecomputeReport) -> String {
    let mut s = String::new();
    for f in &r.features {
        let _ = writeln!(
            s,
            "{:<11} {} ({}) {:.1} ms",
            f.health, f.name, f.kind, f.millis
        );
        for m in &f.messages {
            let _ = writeln!(s, "            {m}");
        }
    }
    let _ = writeln!(
        s,
        "{} features: {} computed, {} cached, {:.1} ms",
        r.features.len(),
        r.computed,
        r.cached,
        r.millis
    );
    s
}

fn props_text(r: &PropsReport) -> String {
    let value = |v: Option<f64>| v.map_or_else(|| "-".to_owned(), |v| format!("{v:.6}"));
    let point = |p: Option<[f64; 3]>| {
        p.map_or_else(
            || "-".to_owned(),
            |[x, y, z]| format!("{x:.6} {y:.6} {z:.6}"),
        )
    };
    if r.bodies.is_empty() {
        return "no bodies\n".to_owned();
    }
    let mut s = String::new();
    // The total only says something new with more than one row.
    let total = r.total.as_ref().filter(|_| r.bodies.len() > 1);
    for b in r.bodies.iter().chain(total) {
        let _ = writeln!(s, "{} ({})", b.name, b.kind);
        let _ = writeln!(s, "  volume mm3:  {}", value(b.volume_mm3));
        let _ = writeln!(s, "  area mm2:    {:.6}", b.area_mm2);
        let _ = writeln!(s, "  mass g:      {}", value(b.mass_g));
        let _ = writeln!(s, "  centroid:    {}", point(b.centroid));
        let _ = writeln!(s, "  bbox min:    {}", point(b.bbox_min));
        let _ = writeln!(s, "  bbox max:    {}", point(b.bbox_max));
        let watertight = match b.watertight {
            Some(true) => "yes",
            Some(false) => "no",
            None => "-",
        };
        let _ = writeln!(s, "  watertight:  {watertight}");
    }
    s
}

/// A token that Ctrl+C (on Windows also Ctrl+Break and closing the console) cancels.
pub(crate) fn cancel_on_ctrl_c() -> CancelToken {
    let token = CancelToken::new();
    let remote = token.clone();
    if let Err(e) = ctrlc::set_handler(move || remote.cancel()) {
        eprintln!("warning: Ctrl+C will not stop cleanly: {e}");
    }
    token
}

/// Runs the command and returns the process exit code. `diag` is dropped here so that an
/// abandoned run can flush the log before it ends the process.
pub(crate) fn run(command: DocCommand, cancel: &CancelToken, diag: Option<DiagGuard>) -> ExitCode {
    let started = SystemTime::now();
    let jobs = match JobSystem::new(JobSystemConfig::default()) {
        Ok(jobs) => Arc::new(jobs),
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::from(EXIT_ERROR);
        }
    };
    let label = command.label();
    let outputs = command.outputs();
    tracing::info!(command = ?command, "amg-cli {label}");
    let worker_jobs = Arc::clone(&jobs);
    let outcome = runner::run(&jobs, label, cancel, move |ctx| {
        command.execute(&worker_jobs, ctx)
    });
    match outcome {
        Outcome::Done(Ok(output)) => report(&output),
        Outcome::Done(Err(Failure::Cancelled)) => {
            eprintln!("cancelled");
            ExitCode::from(EXIT_CANCELLED)
        }
        Outcome::Done(Err(e)) => {
            tracing::error!(error = %e, "amg-cli {label} failed");
            eprintln!("error: {e}");
            if let Failure::Script { source, .. } = &e
                && let Some(hint) = source.hint()
            {
                eprintln!("hint: {hint}");
            }
            ExitCode::from(EXIT_ERROR)
        }
        Outcome::Abandoned => {
            tracing::warn!("amg-cli {label} did not stop in time; abandoning it");
            eprintln!("cancelled");
            drop(diag);
            // Last, so that the abandoned writer has no time to start another file.
            runner::remove_temporaries(&outputs, started);
            std::process::exit(i32::from(EXIT_CANCELLED))
        }
    }
}

fn report(output: &Output) -> ExitCode {
    for note in &output.notes {
        eprintln!("{note}");
    }
    let mut stdout = std::io::stdout().lock();
    if let Err(e) = stdout
        .write_all(output.stdout.as_bytes())
        .and_then(|()| stdout.flush())
    {
        eprintln!("error: cannot write to standard output: {e}");
        return ExitCode::from(EXIT_ERROR);
    }
    if output.feature_errors {
        ExitCode::from(EXIT_FEATURE_ERRORS)
    } else {
        ExitCode::SUCCESS
    }
}
