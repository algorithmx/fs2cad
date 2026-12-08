//! STEP AP242 export through the out-of-process `smlib2step` helper (ADR-003).
//!
//! The body is serialized to SMLib's native `.smb` (zero information loss,
//! ADR-007) and the helper walks `SmBrep -> TopoDS -> STEP AP242`, keeping
//! OCCT's LGPL dependency out of process. `--reproducible` pins the STEP
//! header timestamp to the epoch so repeated runs are byte-identical.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::{smlib2step_binary, Artifact, BrepExporter, ExportError, ExportOptions};

/// STEP exporter: `.smb` -> `smlib2step` -> `.step` (plus the `.smb` itself
/// when `keep_smb` is set).
#[derive(Debug, Clone, Default)]
pub struct StepExporter {
    pub tool: Option<PathBuf>,
}

impl BrepExporter for StepExporter {
    fn export(
        &self,
        brep: &mut smlib::SmBrep,
        name: &str,
        out_dir: &Path,
        opts: &ExportOptions,
    ) -> Result<Vec<Artifact>, ExportError> {
        let smb_path = out_dir.join(format!("{name}.smb"));
        let step_path = out_dir.join(format!("{name}.step"));
        brep.save_smb(&smb_path, false)?;

        let tool = match &self.tool {
            Some(p) => p.clone(),
            None => smlib2step_binary()?,
        };
        let mut cmd = std::process::Command::new(&tool);
        cmd.arg(&smb_path).arg(&step_path).arg("--name").arg(name);
        if opts.reproducible {
            cmd.arg("--reproducible");
        }
        let out = cmd
            .output()
            .map_err(|e| ExportError::Tool(format!("cannot run {}: {e}", tool.display())))?;
        if !out.status.success() {
            return Err(ExportError::Tool(format!(
                "{} exited with {}: {}",
                tool.display(),
                out.status,
                String::from_utf8_lossy(&out.stderr)
            )));
        }
        let mut artifacts = vec![Artifact::Step(step_path)];
        if opts.keep_smb {
            artifacts.push(Artifact::Smb(smb_path));
        } else if let Err(e) = std::fs::remove_file(&smb_path) {
            return Err(ExportError::Io(e));
        }
        Ok(artifacts)
    }
}

/// What `smlib2step --verify-roundtrip` reports about a STEP file.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct StepVerification {
    pub volume: f64,
    pub area: f64,
    pub bbox: StepBBox,
    pub faces: u32,
    pub edges: u32,
    pub vertices: u32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct StepBBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// Reads a STEP file back through OCCT (`smlib2step --verify-roundtrip`) and
/// returns its volume, area, bbox and topology counts.
pub fn verify_step_roundtrip(step_path: &Path) -> Result<StepVerification, ExportError> {
    let tool = smlib2step_binary()?;
    let out = std::process::Command::new(&tool)
        .arg("--verify-roundtrip")
        .arg(step_path)
        .output()
        .map_err(|e| ExportError::Tool(format!("cannot run {}: {e}", tool.display())))?;
    if !out.status.success() {
        return Err(ExportError::Tool(format!(
            "{} --verify-roundtrip exited with {}: {}",
            tool.display(),
            out.status,
            String::from_utf8_lossy(&out.stderr)
        )));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    // The tool prints the JSON on stdout (OCCT's own statistics go to stdout
    // too in write mode, but verify mode prints only the JSON).
    let start = text
        .find('{')
        .ok_or_else(|| ExportError::Tool(format!("no JSON in smlib2step output: {text}")))?;
    let end = text
        .rfind('}')
        .ok_or_else(|| ExportError::Tool(format!("no JSON in smlib2step output: {text}")))?;
    let json = text
        .get(start..=end)
        .ok_or_else(|| ExportError::Tool("invalid JSON slice in smlib2step output".to_string()))?;
    Ok(serde_json::from_str(json)?)
}
