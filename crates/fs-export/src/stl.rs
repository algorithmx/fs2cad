//! Binary STL writer, pure Rust, straight from the `smlib` tessellation.
//!
//! Output order follows the `TriMesh` as SMLib produced it (single-threaded,
//! deterministic — AGENTS.md §4.5). The 80-byte header is a fixed string, so
//! `--reproducible` runs are byte-identical.

use std::io::Write;
use std::path::Path;

use smlib::tess::TriMesh;

use crate::{Artifact, BrepExporter, ExportError, ExportOptions};

/// Binary STL exporter: tessellates the body and writes one binary STL file.
#[derive(Debug, Clone, Copy, Default)]
pub struct StlExporter;

impl BrepExporter for StlExporter {
    fn export(
        &self,
        brep: &mut smlib::SmBrep,
        name: &str,
        out_dir: &Path,
        _opts: &ExportOptions,
    ) -> Result<Vec<Artifact>, ExportError> {
        let mesh = brep.tessellate(&smlib::TessParams::default())?;
        let path = out_dir.join(format!("{name}.stl"));
        write_binary(&mesh, &path)?;
        Ok(vec![Artifact::Stl(path)])
    }
}

/// Writes a binary STL file from a triangle mesh.
///
/// The header is the fixed string `fs2cad binary STL` (padded), the triangle
/// count is the mesh's, and every triangle stores its normal, three vertices,
/// and a zero attribute word — little-endian, per the STL convention.
pub fn write_binary(mesh: &TriMesh, path: &Path) -> Result<(), ExportError> {
    let file = std::fs::File::create(path)?;
    let mut w = std::io::BufWriter::new(file);

    let mut header = [0_u8; 80];
    let tag = b"fs2cad binary STL";
    // The tag fits the header; the rest stays zero.
    let n = tag.len().min(header.len());
    header
        .get_mut(..n)
        .ok_or_else(|| ExportError::Tool("STL header tag longer than 80 bytes".to_string()))?
        .copy_from_slice(tag);

    w.write_all(&header)?;
    let count = u32::try_from(mesh.triangles.len())
        .map_err(|_| ExportError::Tool("triangle count does not fit in a u32".to_string()))?;
    w.write_all(&count.to_le_bytes())?;

    for t in &mesh.triangles {
        let (Some(nrm), Some(a), Some(b), Some(c)) = (
            mesh.normals.get(crate::widen(t[0])),
            mesh.positions.get(crate::widen(t[0])),
            mesh.positions.get(crate::widen(t[1])),
            mesh.positions.get(crate::widen(t[2])),
        ) else {
            return Err(ExportError::Tool(
                "mesh triangle refers to a vertex outside the mesh".to_string(),
            ));
        };
        // f64 -> f32: the one scoped cast allowance of this stage (the M0.4
        // precedent is `trunc_i64`), STL being a single-precision format.
        #[allow(
            clippy::as_conversions,
            reason = "STL stores f32; round-to-nearest cast"
        )]
        {
            let nrm32 = to_f32_xyz(nrm);
            let a32 = to_f32_xyz(a);
            let b32 = to_f32_xyz(b);
            let c32 = to_f32_xyz(c);
            // Normal, three vertices, and a zero attribute word — little-endian.
            for v in [&nrm32, &a32, &b32, &c32] {
                for x in v {
                    w.write_all(&x.to_le_bytes())?;
                }
            }
            w.write_all(&0_u16.to_le_bytes())?;
        }
    }
    w.flush()?;
    Ok(())
}

// f64 -> f32: the one scoped cast allowance of this stage (the M0.4 precedent
// is `trunc_i64`), STL being a single-precision format.
#[allow(
    clippy::as_conversions,
    reason = "STL stores f32; round-to-nearest cast"
)]
fn to_f32_xyz(v: &[f64; 3]) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}
