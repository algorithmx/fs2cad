use crate::error::{Result, SmError, SmStatus};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TessParams {
    pub chord_height_tol: f64,
    pub curve_angle_tol_deg: f64,
    pub surface_angle_tol_deg: f64,
    pub max_edge_length: f64,
    pub max_aspect_ratio: f64,
}

impl Default for TessParams {
    fn default() -> Self {
        let d = smlib_sys::SmShimTessParams::default();
        Self {
            chord_height_tol: d.chord_height_tol,
            curve_angle_tol_deg: d.curve_angle_tol_deg,
            surface_angle_tol_deg: d.surface_angle_tol_deg,
            max_edge_length: d.max_edge_length,
            max_aspect_ratio: d.max_aspect_ratio,
        }
    }
}

impl TessParams {
    pub(crate) fn to_ffi(self) -> smlib_sys::SmShimTessParams {
        smlib_sys::SmShimTessParams {
            chord_height_tol: self.chord_height_tol,
            curve_angle_tol_deg: self.curve_angle_tol_deg,
            surface_angle_tol_deg: self.surface_angle_tol_deg,
            max_edge_length: self.max_edge_length,
            max_aspect_ratio: self.max_aspect_ratio,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct TriMesh {
    pub positions: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
    /// Index into `SmBrep` face list (`0..face_count`), or `u32::MAX` if unknown.
    pub face_ids: Vec<u32>,
}

impl TriMesh {
    /// Signed enclosed volume computed via the divergence theorem on triangles.
    ///
    /// `Err` when a triangle refers to a vertex that is not in `positions`.
    pub fn signed_volume(&self) -> Result<f64> {
        let mut sum = 0.0_f64;
        for (t, &[i0, i1, i2]) in self.triangles.iter().enumerate() {
            let (Some(a), Some(b), Some(c)) = (
                self.positions.get(crate::widen(i0)),
                self.positions.get(crate::widen(i1)),
                self.positions.get(crate::widen(i2)),
            ) else {
                return Err(SmError::new(
                    SmStatus::InvalidInput,
                    format!("triangle {t} refers to a vertex outside the mesh"),
                ));
            };
            let cross = [
                b[1] * c[2] - b[2] * c[1],
                b[2] * c[0] - b[0] * c[2],
                b[0] * c[1] - b[1] * c[0],
            ];
            sum += a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2];
        }
        Ok(sum / 6.0)
    }
}

pub(crate) struct RawTriMeshGuard(pub(crate) smlib_sys::SmShimTriMesh);

impl Drop for RawTriMeshGuard {
    fn drop(&mut self) {
        unsafe { smlib_sys::sm_tri_mesh_free(&mut self.0) };
    }
}

impl TriMesh {
    pub(crate) unsafe fn from_raw(raw: &smlib_sys::SmShimTriMesh) -> Self {
        let vcount = crate::widen(raw.vertex_count);
        let tcount = crate::widen(raw.triangle_count);

        // Three coordinates per vertex, three indices per triangle. A count that does
        // not fit in `usize` reads as an empty mesh.
        let coords = |n: usize| n.checked_mul(3).unwrap_or(0);
        let pos_slice = if raw.positions.is_null() || vcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.positions, coords(vcount))
        };
        let nrm_slice = if raw.normals.is_null() || vcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.normals, coords(vcount))
        };
        let idx_slice = if raw.indices.is_null() || tcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.indices, coords(tcount))
        };
        let fid_slice = if raw.face_ids.is_null() || tcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.face_ids, tcount)
        };

        let positions = pos_slice.as_chunks::<3>().0.to_vec();
        let normals = nrm_slice.as_chunks::<3>().0.to_vec();
        let triangles = idx_slice.as_chunks::<3>().0.to_vec();
        let face_ids = fid_slice.to_vec();

        Self {
            positions,
            normals,
            triangles,
            face_ids,
        }
    }
}
