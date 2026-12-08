//! `fs-verify` — differential verification harness (`fscript diff`).
//!
//! Enforces the acceptance tolerances of PLAN.md §5: volume, area, centroid,
//! inertia, tight bbox, part count, seam-normalized F/E/V, analytic face
//! histogram, and the OCCT STEP round-trip. M0.5 delivers the tolerance
//! engine and the round-trip check against `report.json` references.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use std::path::Path;

use fs_export::{verify_step_roundtrip, ExportError, PartReport};

/// The acceptance tolerances of PLAN.md §5.
#[derive(Debug, Clone, Copy)]
pub struct Tolerances {
    /// Volume & surface area: relative error <= 1e-6.
    pub volume_rel: f64,
    pub area_rel: f64,
    /// Centroid: <= 1e-7 m per axis.
    pub centroid_abs: f64,
    /// Inertia tensor: relative error <= 1e-5.
    pub inertia_rel: f64,
    /// Tight bounding box: <= 1e-6 m per axis.
    pub bbox_abs: f64,
    /// Relative floor for comparing values near zero.
    pub zero_floor: f64,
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
        }
    }
}

/// One comparison result. `ok == false` is a gate failure.
#[derive(Debug, Clone)]
pub struct Finding {
    pub metric: String,
    pub ok: bool,
    pub ours: f64,
    pub reference: f64,
    pub tolerance: f64,
    pub detail: String,
}

impl Finding {
    fn rel(metric: &str, ours: f64, reference: f64, tol: f64, floor: f64) -> Self {
        let denom = reference.abs().max(floor);
        let err = (ours - reference).abs() / denom;
        Self {
            metric: metric.to_string(),
            ok: err <= tol,
            ours,
            reference,
            tolerance: tol,
            detail: format!("relative error {err:.3e}"),
        }
    }

    fn abs(metric: &str, ours: f64, reference: f64, tol: f64) -> Self {
        let err = (ours - reference).abs();
        Self {
            metric: metric.to_string(),
            ok: err <= tol,
            ours,
            reference,
            tolerance: tol,
            detail: format!("absolute error {err:.3e}"),
        }
    }

    fn exact(metric: &str, ours: f64, reference: f64) -> Self {
        Self {
            metric: metric.to_string(),
            ok: ours == reference,
            ours,
            reference,
            tolerance: 0.0,
            detail: String::new(),
        }
    }
}

/// Compares two part reports within the tolerances. Topology counts and the
/// face histogram are compared exactly (PLAN §5); the counts here are the raw
/// SMLib topology — the seam/pole-normalized comparison joins with M0.G's
/// driver, which owns the kernel's `LogicalTopologyView` (ADR-004).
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
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(ours.centroid.iter().zip(reference.centroid.iter()))
    {
        out.push(Finding::abs(
            &format!("centroid.{axis}"),
            *a,
            *b,
            tol.centroid_abs,
        ));
    }
    for (axis, (a, b)) in ["x", "y", "z"].into_iter().zip(
        ours.moments_of_inertia
            .iter()
            .zip(reference.moments_of_inertia.iter()),
    ) {
        out.push(Finding::rel(
            &format!("inertia.{axis}"),
            *a,
            *b,
            tol.inertia_rel,
            tol.zero_floor,
        ));
    }
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(ours.bbox.min.iter().zip(reference.bbox.min.iter()))
    {
        out.push(Finding::abs(
            &format!("bbox.min.{axis}"),
            *a,
            *b,
            tol.bbox_abs,
        ));
    }
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(ours.bbox.max.iter().zip(reference.bbox.max.iter()))
    {
        out.push(Finding::abs(
            &format!("bbox.max.{axis}"),
            *a,
            *b,
            tol.bbox_abs,
        ));
    }
    out.push(Finding::exact(
        "faces",
        f64::from(ours.faces),
        f64::from(reference.faces),
    ));
    out.push(Finding::exact(
        "edges",
        f64::from(ours.edges),
        f64::from(reference.edges),
    ));
    out.push(Finding::exact(
        "vertices",
        f64::from(ours.vertices),
        f64::from(reference.vertices),
    ));
    out.push(Finding::exact(
        "bspline_faces",
        f64::from(ours.bspline_faces),
        f64::from(reference.bspline_faces),
    ));
    let mut kinds: Vec<_> = ours
        .face_kinds
        .keys()
        .chain(reference.face_kinds.keys())
        .collect();
    kinds.sort();
    kinds.dedup();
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

/// Reads a STEP file back through OCCT and compares it with the reference part
/// report. The M0.5 gate (dossier `M0.5`) is the volume and area within 1e-6
/// relative; the bbox within 1e-6 m is checked as well. Topology counts are
/// reported but not part of the M0.5 gate: the OCCT read-back builds its own
/// seam/vertex representation, and the seam-normalized comparison belongs to
/// the M0.G driver.
pub fn verify_step_against(
    step_path: &Path,
    reference: &PartReport,
    tol: &Tolerances,
) -> Result<Vec<Finding>, ExportError> {
    let v = verify_step_roundtrip(step_path)?;
    let mut out = Vec::new();
    out.push(Finding::rel(
        "step.volume",
        v.volume,
        reference.volume,
        tol.volume_rel,
        tol.zero_floor,
    ));
    out.push(Finding::rel(
        "step.area",
        v.area,
        reference.area,
        tol.area_rel,
        tol.zero_floor,
    ));
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(v.bbox.min.iter().zip(reference.bbox.min.iter()))
    {
        out.push(Finding::abs(
            &format!("step.bbox.min.{axis}"),
            *a,
            *b,
            tol.bbox_abs,
        ));
    }
    for (axis, (a, b)) in ["x", "y", "z"]
        .into_iter()
        .zip(v.bbox.max.iter().zip(reference.bbox.max.iter()))
    {
        out.push(Finding::abs(
            &format!("step.bbox.max.{axis}"),
            *a,
            *b,
            tol.bbox_abs,
        ));
    }
    Ok(out)
}

/// Whether every finding passed.
pub fn all_ok(findings: &[Finding]) -> bool {
    findings.iter().all(|f| f.ok)
}

/// The findings that failed.
pub fn failures(findings: &[Finding]) -> Vec<&Finding> {
    findings.iter().filter(|f| !f.ok).collect()
}
