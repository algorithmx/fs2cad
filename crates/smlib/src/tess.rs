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
    pub fn signed_volume(&self) -> f64 {
        let mut sum = 0.0_f64;
        for &[i0, i1, i2] in &self.triangles {
            let a = self.positions[i0 as usize];
            let b = self.positions[i1 as usize];
            let c = self.positions[i2 as usize];
            let cross = [
                b[1] * c[2] - b[2] * c[1],
                b[2] * c[0] - b[0] * c[2],
                b[0] * c[1] - b[1] * c[0],
            ];
            sum += a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2];
        }
        sum / 6.0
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
        let vcount = raw.vertex_count as usize;
        let tcount = raw.triangle_count as usize;

        let pos_slice = if raw.positions.is_null() || vcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.positions, vcount * 3)
        };
        let nrm_slice = if raw.normals.is_null() || vcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.normals, vcount * 3)
        };
        let idx_slice = if raw.indices.is_null() || tcount == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.indices, tcount * 3)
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
