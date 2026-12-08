//! `fs-export` — geometry and diagnostic exporters (`STEP AP242`, `STL`, `report.json`).
//!
//! Per ADR-003, STEP AP242 bypasses the broken `usd-brep` USD->OCCT bridge and
//! routes `.smb` through an out-of-process `smlib2step` helper (M0–M1), with an
//! M2.7 decision gate for an optional LGPL-free pure-Rust AP242 writer.
//!
//! Exporters include binary STL ([`stl`]), deterministic glTF 2.0 GLB
//! ([`gltf`]), `report.json` ([`report`]), and the `smlib2step` driver
//! ([`step`]), all behind the [`BrepExporter`] seam.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

pub mod gltf;
pub mod report;
pub mod step;
pub mod stl;

use std::path::{Path, PathBuf};

use smlib::SmBrep;

pub use gltf::GltfExporter;
pub use report::{BBoxReport, FeatureReport, PartReport, Report};
pub use step::{verify_step_roundtrip, StepExporter, StepVerification};
pub use stl::StlExporter;

/// Widens a `u32` count or index to `usize` (the documented fallback pattern of
/// AGENTS.md §6/ADR-018: a u32 always fits on the targets SMLib builds for).
pub(crate) fn widen(v: u32) -> usize {
    usize::try_from(v).unwrap_or(usize::MAX)
}

/// An output file an exporter produced.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Artifact {
    Step(PathBuf),
    Stl(PathBuf),
    Gltf(PathBuf),
    Smb(PathBuf),
    Report(PathBuf),
}

/// Options shared by the exporters.
#[derive(Debug, Clone, Default)]
pub struct ExportOptions {
    /// `--reproducible`: the STEP header timestamp is pinned to the epoch and
    /// every output is byte-identical across runs (AGENTS.md §4.5, PLAN §5).
    pub reproducible: bool,
    /// Keep the intermediate `.smb` file the STEP exporter writes.
    pub keep_smb: bool,
}

/// An exporter of one body into a directory of artifacts.
pub trait BrepExporter {
    /// Exports `brep` named `name` into `out_dir`, returning the artifacts.
    ///
    /// `brep` is `&mut` because tessellation and inspection mutate SMLib caches.
    fn export(
        &self,
        brep: &mut SmBrep,
        name: &str,
        out_dir: &Path,
        opts: &ExportOptions,
    ) -> Result<Vec<Artifact>, ExportError>;
}

/// Errors from the export pipeline. Never panics (workspace "no panic" lints).
#[derive(Debug)]
pub enum ExportError {
    Sm(smlib::SmError),
    Io(std::io::Error),
    Json(serde_json::Error),
    /// The out-of-process `smlib2step` tool failed or its output was invalid.
    Tool(String),
}

impl std::fmt::Display for ExportError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ExportError::Sm(e) => write!(f, "SMLib: {e}"),
            ExportError::Io(e) => write!(f, "I/O: {e}"),
            ExportError::Json(e) => write!(f, "JSON: {e}"),
            ExportError::Tool(msg) => write!(f, "smlib2step: {msg}"),
        }
    }
}

impl std::error::Error for ExportError {}

impl From<smlib::SmError> for ExportError {
    fn from(e: smlib::SmError) -> Self {
        ExportError::Sm(e)
    }
}

impl From<std::io::Error> for ExportError {
    fn from(e: std::io::Error) -> Self {
        ExportError::Io(e)
    }
}

impl From<serde_json::Error> for ExportError {
    fn from(e: serde_json::Error) -> Self {
        ExportError::Json(e)
    }
}

/// The `smlib2step` CLI contract this crate negotiates: the tool reports it
/// via `smlib2step --version`, and a mismatch is a loud error, never a silent
/// misparse. OCCT appears nowhere else in this crate's code path.
const SMLIB2STEP_CONTRACT: &str = "smlib2step/1";

/// Runs `tool --version` and checks it speaks the pinned contract.
fn contract_matches(tool: &Path) -> Result<(), ExportError> {
    let out = std::process::Command::new(tool)
        .arg("--version")
        .output()
        .map_err(|e| ExportError::Tool(format!("cannot run {}: {e}", tool.display())))?;
    let stdout = String::from_utf8_lossy(&out.stdout);
    if out.status.success() && stdout.trim_start().starts_with(SMLIB2STEP_CONTRACT) {
        return Ok(());
    }
    Err(ExportError::Tool(format!(
        "{} does not speak contract {SMLIB2STEP_CONTRACT} (--version said `{}`)",
        tool.display(),
        stdout.trim()
    )))
}

/// Locates the `smlib2step` binary: `$SMLIB2STEP_BIN`, else the cache under
/// `$CARGO_TARGET_DIR/smlib2step/`, building it on first use via
/// `scripts/build_smlib2step.sh` (the script prints the root-free OCCT
/// provisioning recipe when the host lacks the headers). The located binary
/// must speak the pinned [`SMLIB2STEP_CONTRACT`].
pub fn smlib2step_binary() -> Result<PathBuf, ExportError> {
    if let Some(p) = std::env::var_os("SMLIB2STEP_BIN") {
        let p = PathBuf::from(p);
        if !p.is_file() {
            return Err(ExportError::Tool(format!(
                "$SMLIB2STEP_BIN does not name a file: {}",
                p.display()
            )));
        }
        contract_matches(&p)?;
        return Ok(p);
    }
    let target_dir = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/opt/cargo/target-fs2cad"));
    let cached = target_dir.join("smlib2step").join("smlib2step");
    if cached.is_file() {
        contract_matches(&cached)?;
        return Ok(cached);
    }
    // Build it: <repo root>/scripts/build_smlib2step.sh, where this crate sits
    // at <repo root>/crates/fs-export.
    let script = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("scripts")
        .join("build_smlib2step.sh");
    let out = std::process::Command::new(&script)
        .output()
        .map_err(|e| ExportError::Tool(format!("cannot run {}: {e}", script.display())))?;
    if !out.status.success() {
        let stderr = String::from_utf8_lossy(&out.stderr);
        return Err(ExportError::Tool(format!(
            "building smlib2step failed ({}): {stderr}",
            script.display()
        )));
    }
    if cached.is_file() {
        contract_matches(&cached)?;
        Ok(cached)
    } else {
        Err(ExportError::Tool(format!(
            "smlib2step was not produced at {}",
            cached.display()
        )))
    }
}
