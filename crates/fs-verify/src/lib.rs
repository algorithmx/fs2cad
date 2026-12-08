//! Differential verification for geometry, diagnostics, meshes, and determinism.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod mesh;
mod output;

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use fs_export::{verify_step_roundtrip, ExportError, FeatureReport, PartReport, Report};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub use mesh::{compare_meshes, read_binary_stl};
pub use output::{write_html_report, write_json_report, DiffReport};

#[derive(Debug)]
pub enum VerifyError {
    Io(std::io::Error),
    Json(serde_json::Error),
    Export(ExportError),
    Invalid(String),
}

impl std::fmt::Display for VerifyError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(error) => write!(f, "I/O: {error}"),
            Self::Json(error) => write!(f, "JSON: {error}"),
            Self::Export(error) => write!(f, "export: {error}"),
            Self::Invalid(message) => f.write_str(message),
        }
    }
}

impl std::error::Error for VerifyError {}

impl From<std::io::Error> for VerifyError {
    fn from(error: std::io::Error) -> Self {
        Self::Io(error)
    }
}

impl From<serde_json::Error> for VerifyError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

impl From<ExportError> for VerifyError {
    fn from(error: ExportError) -> Self {
        Self::Export(error)
    }
}

pub type Result<T> = std::result::Result<T, VerifyError>;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Tolerances {
    pub volume_rel: f64,
    pub area_rel: f64,
    pub centroid_abs: f64,
    pub inertia_rel: f64,
    pub bbox_abs: f64,
    pub zero_floor: f64,
    pub value_rel: f64,
    pub hausdorff_analytic: f64,
    pub hausdorff_freeform: f64,
    pub bspline_topology: u32,
}

impl Default for Tolerances {
    fn default() -> Self {
        Self {
            volume_rel: 1.0e-6,
            area_rel: 1.0e-6,
            centroid_abs: 1.0e-7,
            inertia_rel: 1.0e-5,
            bbox_abs: 1.0e-6,
            zero_floor: 1.0e-30,
            value_rel: 1.0e-9,
            hausdorff_analytic: 1.0e-7,
            hausdorff_freeform: 1.0e-5,
            bspline_topology: 1,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Finding {
    pub metric: String,
    pub ok: bool,
    pub ours: f64,
    pub reference: f64,
    pub tolerance: f64,
    pub detail: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ours_value: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_value: Option<Value>,
}

impl Finding {
    fn rel(metric: &str, ours: f64, reference: f64, tol: f64, floor: f64) -> Self {
        let denom = reference.abs().max(floor);
        let err = (ours - reference).abs() / denom;
        Self::numeric(
            metric,
            err <= tol,
            ours,
            reference,
            tol,
            format!("relative error {err:.3e}"),
        )
    }

    fn abs(metric: &str, ours: f64, reference: f64, tol: f64) -> Self {
        let err = (ours - reference).abs();
        Self::numeric(
            metric,
            err <= tol,
            ours,
            reference,
            tol,
            format!("absolute error {err:.3e}"),
        )
    }

    fn exact(metric: &str, ours: f64, reference: f64) -> Self {
        Self::numeric(
            metric,
            ours == reference,
            ours,
            reference,
            0.0,
            String::new(),
        )
    }

    fn numeric(
        metric: &str,
        ok: bool,
        ours: f64,
        reference: f64,
        tolerance: f64,
        detail: String,
    ) -> Self {
        Self {
            metric: metric.to_string(),
            ok,
            ours,
            reference,
            tolerance,
            detail,
            ours_value: Some(serde_json::json!(ours)),
            reference_value: Some(serde_json::json!(reference)),
        }
    }

    pub(crate) fn value(metric: String, ours: Value, reference: Value, ok: bool) -> Self {
        let detail = format!("ours={ours}, reference={reference}");
        Self {
            metric,
            ok,
            ours: if ok { 0.0 } else { 1.0 },
            reference: 0.0,
            tolerance: 0.0,
            detail,
            ours_value: Some(ours),
            reference_value: Some(reference),
        }
    }
}

pub fn compare_parts(ours: &PartReport, reference: &PartReport, tol: &Tolerances) -> Vec<Finding> {
    let mut out = Vec::new();
    out.push(Finding::rel(
        "volume",
        ours.volume,
        reference.volume,
        tol.volume_rel,
        tol.zero_floor,
    ));
    out.push(Finding::rel(
        "area",
        ours.area,
        reference.area,
        tol.area_rel,
        tol.zero_floor,
    ));
    compare_vectors(
        &mut out,
        "centroid",
        &ours.centroid,
        &reference.centroid,
        tol.centroid_abs,
        false,
    );
    compare_vectors(
        &mut out,
        "inertia",
        &ours.moments_of_inertia,
        &reference.moments_of_inertia,
        tol.inertia_rel,
        true,
    );
    for (label, ours_value, reference_value) in [
        (
            "xy",
            ours.products_of_inertia[0],
            reference.products_of_inertia[0],
        ),
        (
            "xz",
            ours.products_of_inertia[1],
            reference.products_of_inertia[1],
        ),
        (
            "yz",
            ours.products_of_inertia[2],
            reference.products_of_inertia[2],
        ),
    ] {
        out.push(Finding::rel(
            &format!("inertia.{label}"),
            ours_value,
            reference_value,
            tol.inertia_rel,
            tol.zero_floor,
        ));
    }
    compare_vectors(
        &mut out,
        "bbox.min",
        &ours.bbox.min,
        &reference.bbox.min,
        tol.bbox_abs,
        false,
    );
    compare_vectors(
        &mut out,
        "bbox.max",
        &ours.bbox.max,
        &reference.bbox.max,
        tol.bbox_abs,
        false,
    );
    let topology_tolerance = if reference.bspline_faces > 0 {
        f64::from(tol.bspline_topology)
    } else {
        0.0
    };
    for (metric, ours_count, reference_count) in [
        (
            "faces",
            ours.logical_face_count(),
            reference.logical_face_count(),
        ),
        (
            "edges",
            ours.logical_edge_count(),
            reference.logical_edge_count(),
        ),
        (
            "vertices",
            ours.logical_vertex_count(),
            reference.logical_vertex_count(),
        ),
    ] {
        out.push(Finding::abs(
            metric,
            f64::from(ours_count),
            f64::from(reference_count),
            topology_tolerance,
        ));
    }
    out.push(Finding::exact(
        "bspline_faces",
        f64::from(ours.bspline_faces),
        f64::from(reference.bspline_faces),
    ));
    let kinds: BTreeSet<&String> = ours
        .face_kinds
        .keys()
        .chain(reference.face_kinds.keys())
        .collect();
    for kind in kinds {
        let a = ours.face_kinds.get(kind).copied().unwrap_or(0);
        let b = reference.face_kinds.get(kind).copied().unwrap_or(0);
        out.push(Finding::exact(
            &format!("face_kinds.{kind}"),
            f64::from(a),
            f64::from(b),
        ));
    }
    out
}

fn compare_vectors(
    out: &mut Vec<Finding>,
    prefix: &str,
    ours: &[f64; 3],
    reference: &[f64; 3],
    tolerance: f64,
    relative: bool,
) {
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(ours.iter().zip(reference.iter()))
    {
        let metric = format!("{prefix}.{axis}");
        out.push(if relative {
            Finding::rel(&metric, *a, *b, tolerance, 1.0e-30)
        } else {
            Finding::abs(&metric, *a, *b, tolerance)
        });
    }
}

pub fn compare_reports(ours: &Report, reference: &Report, tol: &Tolerances) -> Vec<Finding> {
    let mut out = vec![Finding::exact(
        "part_count",
        count_f64(ours.parts.len()),
        count_f64(reference.parts.len()),
    )];
    let our_parts: BTreeMap<&str, &PartReport> = ours
        .parts
        .iter()
        .map(|part| (part.name.as_str(), part))
        .collect();
    let reference_parts: BTreeMap<&str, &PartReport> = reference
        .parts
        .iter()
        .map(|part| (part.name.as_str(), part))
        .collect();
    let names: BTreeSet<&str> = our_parts
        .keys()
        .chain(reference_parts.keys())
        .copied()
        .collect();
    for name in names {
        match (our_parts.get(name), reference_parts.get(name)) {
            (Some(ours), Some(reference)) => {
                out.extend(compare_parts(ours, reference, tol));
            }
            (ours, reference) => out.push(Finding::value(
                format!("part.{name}.presence"),
                presence(ours.is_some()),
                presence(reference.is_some()),
                false,
            )),
        }
    }
    compare_features(&mut out, &ours.features, &reference.features, tol);
    compare_value_maps(
        &mut out,
        "variables",
        &ours.variables,
        &reference.variables,
        tol,
    );
    out
}

fn presence(present: bool) -> Value {
    Value::String(if present { "present" } else { "missing" }.to_string())
}

fn compare_features(
    out: &mut Vec<Finding>,
    ours: &[FeatureReport],
    reference: &[FeatureReport],
    tol: &Tolerances,
) {
    let ours: BTreeMap<&str, &FeatureReport> = ours
        .iter()
        .map(|feature| (feature.feature_id.as_str(), feature))
        .collect();
    let reference: BTreeMap<&str, &FeatureReport> = reference
        .iter()
        .map(|feature| (feature.feature_id.as_str(), feature))
        .collect();
    let ids: BTreeSet<&str> = ours.keys().chain(reference.keys()).copied().collect();
    for id in ids {
        match (ours.get(id), reference.get(id)) {
            (Some(our_feature), Some(reference_feature)) => {
                for (suffix, our_value, reference_value) in [
                    ("status", &our_feature.status, &reference_feature.status),
                    (
                        "error_enum",
                        &our_feature.error_enum,
                        &reference_feature.error_enum,
                    ),
                ] {
                    let equal = our_value == reference_value;
                    out.push(Finding::value(
                        format!("feature.{id}.{suffix}"),
                        option_json(our_value),
                        option_json(reference_value),
                        equal,
                    ));
                }
                compare_value_maps(
                    out,
                    &format!("feature.{id}.computed"),
                    &our_feature.computed_parameters,
                    &reference_feature.computed_parameters,
                    tol,
                );
            }
            (our_feature, reference_feature) => out.push(Finding::value(
                format!("feature.{id}.presence"),
                presence(our_feature.is_some()),
                presence(reference_feature.is_some()),
                false,
            )),
        }
    }
}

fn option_json(value: &Option<String>) -> Value {
    value
        .as_ref()
        .map_or(Value::Null, |value| Value::String(value.clone()))
}

fn compare_value_maps(
    out: &mut Vec<Finding>,
    prefix: &str,
    ours: &BTreeMap<String, Value>,
    reference: &BTreeMap<String, Value>,
    tol: &Tolerances,
) {
    let keys: BTreeSet<&String> = ours.keys().chain(reference.keys()).collect();
    for key in keys {
        let metric = format!("{prefix}.{key}");
        match (ours.get(key), reference.get(key)) {
            (Some(ours), Some(reference)) => compare_values(out, &metric, ours, reference, tol),
            (ours, reference) => out.push(Finding::value(
                metric,
                presence(ours.is_some()),
                presence(reference.is_some()),
                false,
            )),
        }
    }
}

fn compare_values(
    out: &mut Vec<Finding>,
    metric: &str,
    ours: &Value,
    reference: &Value,
    tol: &Tolerances,
) {
    match (ours, reference) {
        (Value::Number(ours), Value::Number(reference)) => {
            if let (Some(ours), Some(reference)) = (ours.as_f64(), reference.as_f64()) {
                out.push(Finding::rel(
                    metric,
                    ours,
                    reference,
                    tol.value_rel,
                    tol.zero_floor,
                ));
                return;
            }
        }
        (Value::Array(ours), Value::Array(reference)) => {
            out.push(Finding::exact(
                &format!("{metric}.length"),
                count_f64(ours.len()),
                count_f64(reference.len()),
            ));
            for (index, (ours, reference)) in ours.iter().zip(reference.iter()).enumerate() {
                compare_values(out, &format!("{metric}.{index}"), ours, reference, tol);
            }
            return;
        }
        (Value::Object(ours), Value::Object(reference)) => {
            let keys: BTreeSet<&String> = ours.keys().chain(reference.keys()).collect();
            for key in keys {
                match (ours.get(key), reference.get(key)) {
                    (Some(ours), Some(reference)) => {
                        compare_values(out, &format!("{metric}.{key}"), ours, reference, tol)
                    }
                    (ours, reference) => out.push(Finding::value(
                        format!("{metric}.{key}"),
                        presence(ours.is_some()),
                        presence(reference.is_some()),
                        false,
                    )),
                }
            }
            return;
        }
        _ => {}
    }
    out.push(Finding::value(
        metric.to_string(),
        ours.clone(),
        reference.clone(),
        ours == reference,
    ));
}

fn count_f64(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

pub fn verify_step_against(
    step_path: &Path,
    reference: &PartReport,
    tol: &Tolerances,
) -> Result<Vec<Finding>> {
    let verification = verify_step_roundtrip(step_path)?;
    let mut out = Vec::new();
    out.push(Finding::rel(
        "step.volume",
        verification.volume,
        reference.volume,
        tol.volume_rel,
        tol.zero_floor,
    ));
    out.push(Finding::rel(
        "step.area",
        verification.area,
        reference.area,
        tol.area_rel,
        tol.zero_floor,
    ));
    compare_vectors(
        &mut out,
        "step.bbox.min",
        &verification.bbox.min,
        &reference.bbox.min,
        tol.bbox_abs,
        false,
    );
    compare_vectors(
        &mut out,
        "step.bbox.max",
        &verification.bbox.max,
        &reference.bbox.max,
        tol.bbox_abs,
        false,
    );
    if reference.logical_faces.is_some() {
        let tolerance = if reference.bspline_faces > 0 {
            f64::from(tol.bspline_topology)
        } else {
            0.0
        };
        for (metric, ours, reference) in [
            (
                "step.faces",
                verification.faces,
                reference.logical_face_count(),
            ),
            (
                "step.edges",
                verification.edges,
                reference.logical_edge_count(),
            ),
            (
                "step.vertices",
                verification.vertices,
                reference.logical_vertex_count(),
            ),
        ] {
            out.push(Finding::abs(
                metric,
                f64::from(ours),
                f64::from(reference),
                tolerance,
            ));
        }
    }
    Ok(out)
}

pub fn compare_deterministic_runs(runs: &[BTreeMap<String, Vec<u8>>]) -> Vec<Finding> {
    if runs.len() != 3 {
        return vec![Finding::value(
            "determinism.run_count".to_string(),
            serde_json::json!(runs.len()),
            serde_json::json!(3),
            false,
        )];
    }
    let artifacts: BTreeSet<&String> = runs.iter().flat_map(|run| run.keys()).collect();
    let mut out = Vec::new();
    for artifact in artifacts {
        let first = runs.first().and_then(|run| run.get(artifact));
        for (index, run) in runs.iter().enumerate().skip(1) {
            let other = run.get(artifact);
            out.push(Finding::value(
                format!("determinism.{artifact}.run{index}"),
                serde_json::json!(other.map(Vec::len)),
                serde_json::json!(first.map(Vec::len)),
                other == first,
            ));
        }
    }
    out
}

pub fn all_ok(findings: &[Finding]) -> bool {
    findings.iter().all(|finding| finding.ok)
}

pub fn failures(findings: &[Finding]) -> Vec<&Finding> {
    findings.iter().filter(|finding| !finding.ok).collect()
}
