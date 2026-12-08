//! `report.json` schema (PLAN §3.5): per-part exact volume, area, centroid,
//! inertia tensor, tight bounding box, F/E/V counts, analytic face-type
//! histogram, and B-spline face count. M1.7 adds logical/raw topology,
//! variables, computed parameters, feature diagnostics, and the stub ledger.

use std::collections::BTreeMap;
use std::path::Path;

use serde::{Deserialize, Serialize};
use smlib::{SmBrep, SurfaceKind, TopoSnapshot};

use crate::{Artifact, BrepExporter, ExportError, ExportOptions};

/// The schema version marker, first field of every report.
pub const REPORT_SCHEMA: &str = "fs2cad-report/1";

/// A build report: per-part geometry, per-feature diagnostics, stub ledger.
///
/// Field order is the serialization order; every map is a `BTreeMap` so
/// `--reproducible` runs are byte-identical (AGENTS.md §4.5).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Report {
    pub schema: String,
    pub parts: Vec<PartReport>,
    pub features: Vec<FeatureReport>,
    pub stubs_used: BTreeMap<String, u64>,
    #[serde(default)]
    pub variables: BTreeMap<String, serde_json::Value>,
}

impl Report {
    pub fn empty() -> Self {
        Self {
            schema: REPORT_SCHEMA.to_string(),
            parts: Vec::new(),
            features: Vec::new(),
            stubs_used: BTreeMap::new(),
            variables: BTreeMap::new(),
        }
    }

    /// Serializes to `path` as pretty JSON.
    pub fn write(&self, path: &Path) -> Result<(), ExportError> {
        let file = std::fs::File::create(path)?;
        serde_json::to_writer_pretty(file, self)?;
        Ok(())
    }

    /// Reads a report back (the `fscript diff` reference side).
    pub fn read(path: &Path) -> Result<Self, ExportError> {
        let text = std::fs::read_to_string(path)?;
        Ok(serde_json::from_str(&text)?)
    }
}

/// Geometry and topology of one body, as the kernel reports it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartReport {
    pub name: String,
    pub volume: f64,
    pub area: f64,
    pub centroid: [f64; 3],
    pub moments_of_inertia: [f64; 3],
    pub products_of_inertia: [f64; 3],
    pub bbox: BBoxReport,
    /// Legacy raw SMLib topology counts, preserved for M0 report compatibility.
    /// M1.7 drivers also populate the optional logical and explicitly raw fields.
    pub faces: u32,
    pub edges: u32,
    pub vertices: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub logical_faces: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub logical_edges: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub logical_vertices: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_faces: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_edges: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_vertices: Option<u32>,
    /// Analytic face-type histogram: exact for analytic faces (PLAN §5).
    pub face_kinds: BTreeMap<String, u32>,
    pub bspline_faces: u32,
    pub is_manifold_solid: bool,
}

impl PartReport {
    /// Measures one body: SMLib mass properties, tight bbox, and the topology
    /// snapshot. Deterministic: single-threaded SMLib, no map iteration order.
    pub fn from_brep(
        brep: &mut SmBrep,
        name: &str,
        relative_accuracy: f64,
    ) -> Result<Self, ExportError> {
        let props = brep.mass_properties(relative_accuracy)?;
        let bbox = brep.bbox(true)?;
        let snap: TopoSnapshot = brep.inspect(true)?;

        let mut face_kinds: BTreeMap<String, u32> = BTreeMap::new();
        let mut bspline_faces = 0_u32;
        for f in &snap.faces {
            let key = match f.surface_kind {
                SurfaceKind::Plane => "plane",
                SurfaceKind::Cylinder => "cylinder",
                SurfaceKind::Cone => "cone",
                SurfaceKind::Sphere => "sphere",
                SurfaceKind::Torus => "torus",
                SurfaceKind::BSpline => "bspline",
                SurfaceKind::Extruded => "extruded",
                SurfaceKind::Revolved => "revolved",
                SurfaceKind::Other => "other",
                SurfaceKind::Unknown => "unknown",
            };
            if matches!(f.surface_kind, SurfaceKind::BSpline) {
                bspline_faces = bspline_faces.saturating_add(1);
            }
            let counter = face_kinds.entry(key.to_string()).or_default();
            *counter = counter.saturating_add(1);
        }

        Ok(Self {
            name: name.to_string(),
            volume: props.volume,
            area: props.area,
            centroid: props.centroid,
            moments_of_inertia: props.moments_of_inertia,
            products_of_inertia: props.products_of_inertia,
            bbox: BBoxReport {
                min: bbox.min,
                max: bbox.max,
            },
            faces: to_u32(snap.faces.len(), "face count")?,
            edges: to_u32(snap.edges.len(), "edge count")?,
            vertices: to_u32(snap.vertices.len(), "vertex count")?,
            logical_faces: None,
            logical_edges: None,
            logical_vertices: None,
            raw_faces: None,
            raw_edges: None,
            raw_vertices: None,
            face_kinds,
            bspline_faces,
            is_manifold_solid: snap.is_manifold_solid,
        })
    }
}

impl PartReport {
    pub fn logical_face_count(&self) -> u32 {
        self.logical_faces.unwrap_or(self.faces)
    }

    pub fn logical_edge_count(&self) -> u32 {
        self.logical_edges.unwrap_or(self.edges)
    }

    pub fn logical_vertex_count(&self) -> u32 {
        self.logical_vertices.unwrap_or(self.vertices)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct BBoxReport {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// Per-feature status, error, computed-parameter, and stack diagnostics.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FeatureReport {
    pub feature_id: String,
    pub feature_type: String,
    pub status: Option<String>,
    pub error_enum: Option<String>,
    pub message: Option<String>,
    pub fs_stack: Vec<String>,
    pub error_entities: Vec<String>,
    #[serde(default)]
    pub computed_parameters: BTreeMap<String, serde_json::Value>,
}

/// `report.json` exporter: measures the body and writes one report file.
#[derive(Debug, Clone)]
pub struct ReportExporter {
    pub relative_accuracy: f64,
    pub features: Vec<FeatureReport>,
    pub stubs_used: BTreeMap<String, u64>,
    pub variables: BTreeMap<String, serde_json::Value>,
}

impl Default for ReportExporter {
    fn default() -> Self {
        Self {
            relative_accuracy: 1.0e-6,
            features: Vec::new(),
            stubs_used: BTreeMap::new(),
            variables: BTreeMap::new(),
        }
    }
}

impl BrepExporter for ReportExporter {
    fn export(
        &self,
        brep: &mut SmBrep,
        name: &str,
        out_dir: &Path,
        _opts: &ExportOptions,
    ) -> Result<Vec<Artifact>, ExportError> {
        let part = PartReport::from_brep(brep, name, self.relative_accuracy)?;
        let report = Report {
            schema: REPORT_SCHEMA.to_string(),
            parts: vec![part],
            features: self.features.clone(),
            stubs_used: self.stubs_used.clone(),
            variables: self.variables.clone(),
        };
        let path = out_dir.join(format!("{name}.report.json"));
        report.write(&path)?;
        Ok(vec![Artifact::Report(path)])
    }
}

fn to_u32(n: usize, what: &str) -> Result<u32, ExportError> {
    u32::try_from(n).map_err(|_| ExportError::Tool(format!("{what} {n} does not fit in a u32")))
}
