use std::ffi::CString;
use std::marker::PhantomData;
use std::mem::ManuallyDrop;
use std::path::Path;
use std::ptr::NonNull;

use crate::error::{check_status, Result, SmError, SmStatus};
use crate::init_context;
use crate::tess::{RawTriMeshGuard, TessParams, TriMesh};
use crate::topology::{RawSnapshotGuard, TopoSnapshot};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    pub area: f64,
    pub volume: f64,
    pub mass: f64,
    pub centroid: [f64; 3],
    pub moments_of_inertia: [f64; 3],
    pub products_of_inertia: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BBox3 {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// Curve specification passed into `SmBrep::planar_face_from_loops` and `SmBrep::linear_sweep`.
#[derive(Debug, Clone, PartialEq)]
pub enum CurveInput {
    Line {
        start: [f64; 3],
        end: [f64; 3],
    },
    CircleArc {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        radius: f64,
        start_deg: f64,
        end_deg: f64,
    },
    EllipseArc {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        major_radius: f64,
        minor_radius: f64,
        start_deg: f64,
        end_deg: f64,
    },
    FitSpline {
        points: Vec<[f64; 3]>,
        parameters: Option<Vec<f64>>,
        start_derivative: Option<[f64; 3]>,
        end_derivative: Option<[f64; 3]>,
    },
}

impl CurveInput {
    pub fn full_circle(center: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3], radius: f64) -> Self {
        Self::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            start_deg: 0.0,
            end_deg: 360.0,
        }
    }

    pub(crate) fn to_ffi(&self) -> FfiCurveInput {
        let mut raw = smlib_sys::SmShimCurveInput::default();
        let mut points = Vec::new();
        let mut parameters = Vec::new();
        let mut start_derivative = Vec::new();
        let mut end_derivative = Vec::new();
        match self {
            Self::Line { start, end } => {
                raw.kind = smlib_sys::SM_CURVE_INPUT_LINE;
                raw.p0 = *start;
                raw.p1 = *end;
            }
            Self::CircleArc {
                center,
                x_axis,
                y_axis,
                radius,
                start_deg,
                end_deg,
            } => {
                raw.kind = smlib_sys::SM_CURVE_INPUT_CIRCLE_ARC;
                raw.p0 = *center;
                raw.p1 = *x_axis;
                raw.y_axis = *y_axis;
                raw.radius = *radius;
                raw.start_deg = *start_deg;
                raw.end_deg = *end_deg;
            }
            Self::EllipseArc {
                center,
                x_axis,
                y_axis,
                major_radius,
                minor_radius,
                start_deg,
                end_deg,
            } => {
                raw.kind = smlib_sys::SM_CURVE_INPUT_ELLIPSE_ARC;
                raw.p0 = *center;
                raw.p1 = *x_axis;
                raw.y_axis = *y_axis;
                raw.radius = *major_radius;
                raw.radius2 = *minor_radius;
                raw.start_deg = *start_deg;
                raw.end_deg = *end_deg;
            }
            Self::FitSpline {
                points: input_points,
                parameters: input_parameters,
                start_derivative: input_start,
                end_derivative: input_end,
            } => {
                raw.kind = smlib_sys::SM_CURVE_INPUT_FIT_SPLINE;
                raw.point_count = u32::try_from(input_points.len()).unwrap_or(0);
                points = input_points
                    .iter()
                    .flat_map(|point| point.iter().copied())
                    .collect();
                raw.points = points.as_ptr();
                if let Some(input_parameters) = input_parameters {
                    parameters = input_parameters.clone();
                    raw.parameters = parameters.as_ptr();
                }
                if let Some(input_start) = input_start {
                    start_derivative = input_start.to_vec();
                    raw.start_derivative = start_derivative.as_ptr();
                }
                if let Some(input_end) = input_end {
                    end_derivative = input_end.to_vec();
                    raw.end_derivative = end_derivative.as_ptr();
                }
            }
        }
        FfiCurveInput {
            raw,
            _points: points,
            _parameters: parameters,
            _start_derivative: start_derivative,
            _end_derivative: end_derivative,
        }
    }
}

pub(crate) struct FfiCurveInput {
    pub raw: smlib_sys::SmShimCurveInput,
    _points: Vec<f64>,
    _parameters: Vec<f64>,
    _start_derivative: Vec<f64>,
    _end_derivative: Vec<f64>,
}

/// Owned, single-threaded RAII wrapper around an SMLib `SmBrep`.
///
/// Intentionally `!Send` and `!Sync` because `SM_API` uses an unsynchronized
/// process-global `SmContext` (see `AGENTS.md` §4).
pub struct SmBrep {
    ptr: NonNull<smlib_sys::SmShimBrep>,
    _not_send_sync: PhantomData<*mut ()>,
}

impl Drop for SmBrep {
    fn drop(&mut self) {
        unsafe { smlib_sys::sm_brep_free(self.ptr.as_ptr()) };
    }
}

impl SmBrep {
    pub(crate) unsafe fn from_raw(raw: *mut smlib_sys::SmShimBrep) -> Result<Self> {
        NonNull::new(raw)
            .map(|ptr| Self {
                ptr,
                _not_send_sync: PhantomData,
            })
            .ok_or_else(|| SmError::new(SmStatus::NullPointer, "SMLib returned null SmBrep"))
    }

    /// The raw handle, for the FFI wrappers in [`crate::ops`].
    pub(crate) fn as_ptr(&self) -> *mut smlib_sys::SmShimBrep {
        self.ptr.as_ptr()
    }

    pub fn try_clone(&self) -> Result<Self> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let st = unsafe { smlib_sys::sm_brep_copy(self.ptr.as_ptr(), &mut out) };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn box_solid(origin: [f64; 3], dx: f64, dy: f64, dz: f64) -> Result<Self> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let st = unsafe { smlib_sys::sm_create_box(origin.as_ptr(), dx, dy, dz, &mut out) };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn cylinder(origin: [f64; 3], radius: f64, height: f64) -> Result<Self> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let st =
            unsafe { smlib_sys::sm_create_cylinder(origin.as_ptr(), radius, height, &mut out) };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn sphere(center: [f64; 3], radius: f64) -> Result<Self> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let st = unsafe { smlib_sys::sm_create_sphere(center.as_ptr(), radius, &mut out) };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn plane_sheet(
        origin: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        width: f64,
        height: f64,
    ) -> Result<Self> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let st = unsafe {
            smlib_sys::sm_create_plane_sheet(
                origin.as_ptr(),
                x_axis.as_ptr(),
                y_axis.as_ptr(),
                width,
                height,
                &mut out,
            )
        };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn planar_face_from_loops(loops: &[Vec<CurveInput>]) -> Result<Self> {
        init_context()?;
        if loops.is_empty() {
            return Err(SmError::new(
                SmStatus::InvalidInput,
                "planar_face_from_loops requires at least one loop",
            ));
        }
        let mut counts = Vec::with_capacity(loops.len());
        let mut owned = Vec::new();
        for lp in loops {
            if lp.is_empty() {
                return Err(SmError::new(
                    SmStatus::InvalidInput,
                    "planar_face_from_loops loop cannot be empty",
                ));
            }
            counts.push(len_u32(lp.len(), "planar_face_from_loops loop")?);
            for curve in lp {
                owned.push(curve.to_ffi());
            }
        }
        let flat: Vec<_> = owned.iter().map(|curve| curve.raw).collect();
        let mut out = std::ptr::null_mut();
        let st = unsafe {
            smlib_sys::sm_create_planar_face_from_loops(
                counts.as_ptr(),
                len_u32(counts.len(), "planar_face_from_loops")?,
                flat.as_ptr(),
                &mut out,
            )
        };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    pub fn linear_sweep(
        curves: &[CurveInput],
        dir: [f64; 3],
        distance: f64,
        cap_ends: bool,
    ) -> Result<Self> {
        init_context()?;
        if curves.is_empty() {
            return Err(SmError::new(
                SmStatus::InvalidInput,
                "linear_sweep requires at least one curve",
            ));
        }
        let owned: Vec<_> = curves.iter().map(CurveInput::to_ffi).collect();
        let ffi_curves: Vec<_> = owned.iter().map(|curve| curve.raw).collect();
        let mut out = std::ptr::null_mut();
        let st = unsafe {
            smlib_sys::sm_linear_sweep(
                ffi_curves.as_ptr(),
                len_u32(ffi_curves.len(), "linear_sweep curves")?,
                dir.as_ptr(),
                distance,
                i32::from(cap_ends),
                &mut out,
            )
        };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }

    fn run_boolean(
        &mut self,
        tool: SmBrep,
        op: unsafe extern "C" fn(
            *mut smlib_sys::SmShimBrep,
            *mut smlib_sys::SmShimBrep,
            *mut i32,
            *mut *mut smlib_sys::SmShimBrep,
        ) -> i32,
    ) -> Result<()> {
        init_context()?;
        let tool = ManuallyDrop::new(tool);
        let mut consumed = 0_i32;
        let mut result = std::ptr::null_mut();
        let st = unsafe {
            op(
                self.ptr.as_ptr(),
                tool.ptr.as_ptr(),
                &mut consumed,
                &mut result,
            )
        };
        if consumed == 0 {
            // SMLib did not delete `tool`; drop it normally.
            drop(ManuallyDrop::into_inner(tool));
        }
        check_status(st)?;
        self.ptr = NonNull::new(result)
            .ok_or_else(|| SmError::new(SmStatus::NullPointer, "boolean returned null result"))?;
        Ok(())
    }

    /// Mutates `self` in place (`self = self ∪ tool`) and consumes `tool`.
    /// Note: on failure, `self` may be partially modified by SMLib; clone first if rollback is required.
    pub fn boolean_union(&mut self, tool: SmBrep) -> Result<()> {
        self.run_boolean(tool, smlib_sys::sm_boolean_union)
    }

    /// Mutates `self` in place (`self = self \ tool`) and consumes `tool`.
    /// Note: on failure, `self` may be partially modified by SMLib; clone first if rollback is required.
    pub fn boolean_difference(&mut self, tool: SmBrep) -> Result<()> {
        self.run_boolean(tool, smlib_sys::sm_boolean_difference)
    }

    /// Mutates `self` in place (`self = self ∩ tool`) and consumes `tool`.
    /// Note: on failure, `self` may be partially modified by SMLib; clone first if rollback is required.
    pub fn boolean_intersection(&mut self, tool: SmBrep) -> Result<()> {
        self.run_boolean(tool, smlib_sys::sm_boolean_intersection)
    }

    /// Fillets the edges at `edge_indices` (positions in the edge list that
    /// [`SmBrep::inspect`] reports for the current topology) with a constant
    /// radius circular fillet. Mutates `self` in place; on failure it may be
    /// partially modified — clone first if rollback is required.
    pub fn fillet_edges(&mut self, edge_indices: &[u32], radius: f64) -> Result<()> {
        init_context()?;
        if edge_indices.is_empty() {
            return Err(SmError::new(
                SmStatus::InvalidInput,
                "fillet_edges requires at least one edge",
            ));
        }
        let st = unsafe {
            smlib_sys::sm_fillet_edges(
                self.ptr.as_ptr(),
                edge_indices.as_ptr(),
                len_u32(edge_indices.len(), "fillet_edges edges")?,
                radius,
            )
        };
        check_status(st)
    }

    /// Applies a row-major 4x4 column-vector affine matrix (`p' = M * p`).
    pub fn transform_4x4(&mut self, matrix_row_major: &[f64; 16]) -> Result<()> {
        init_context()?;
        let st =
            unsafe { smlib_sys::sm_brep_transform(self.ptr.as_ptr(), matrix_row_major.as_ptr()) };
        check_status(st)
    }

    pub fn mass_properties(&self, relative_accuracy: f64) -> Result<MassProperties> {
        init_context()?;
        let mut raw = smlib_sys::SmShimMassProperties::default();
        let st = unsafe {
            smlib_sys::sm_brep_mass_properties(self.ptr.as_ptr(), relative_accuracy, &mut raw)
        };
        check_status(st)?;
        Ok(MassProperties {
            area: raw.area,
            volume: raw.volume,
            mass: raw.mass,
            centroid: raw.centroid,
            moments_of_inertia: raw.moments_of_inertia,
            products_of_inertia: raw.products_of_inertia,
        })
    }

    pub fn volume(&self, relative_accuracy: f64) -> Result<f64> {
        init_context()?;
        let mut vol = 0.0_f64;
        let st =
            unsafe { smlib_sys::sm_brep_volume(self.ptr.as_ptr(), relative_accuracy, &mut vol) };
        check_status(st)?;
        Ok(vol)
    }

    pub fn area(&mut self, relative_accuracy: f64) -> Result<f64> {
        init_context()?;
        let mut area = 0.0_f64;
        let st =
            unsafe { smlib_sys::sm_brep_area(self.ptr.as_ptr(), relative_accuracy, &mut area) };
        check_status(st)?;
        Ok(area)
    }

    pub fn bbox(&self, tight: bool) -> Result<BBox3> {
        init_context()?;
        let mut raw = smlib_sys::SmShimBBox::default();
        let st = unsafe { smlib_sys::sm_brep_bbox(self.ptr.as_ptr(), i32::from(tight), &mut raw) };
        check_status(st)?;
        Ok(BBox3 {
            min: raw.min,
            max: raw.max,
        })
    }

    pub fn is_manifold_solid(&self) -> Result<bool> {
        init_context()?;
        let mut flag = 0_i32;
        let st = unsafe { smlib_sys::sm_brep_is_manifold(self.ptr.as_ptr(), &mut flag) };
        check_status(st)?;
        Ok(flag != 0)
    }

    pub fn inspect(&mut self, include_face_areas: bool) -> Result<TopoSnapshot> {
        init_context()?;
        let mut guard = RawSnapshotGuard(smlib_sys::SmShimTopoSnapshot::default());
        let st = unsafe {
            smlib_sys::sm_brep_inspect(
                self.ptr.as_ptr(),
                i32::from(include_face_areas),
                &mut guard.0,
            )
        };
        check_status(st)?;
        Ok(unsafe { TopoSnapshot::from_raw(&guard.0) })
    }

    pub fn set_face_tag(&mut self, face_idx: u32, tag: i64) -> Result<()> {
        init_context()?;
        let st = unsafe { smlib_sys::sm_face_set_tag(self.ptr.as_ptr(), face_idx, tag) };
        check_status(st)
    }

    pub fn face_tag(&self, face_idx: u32) -> Result<Option<i64>> {
        init_context()?;
        let mut has_tag = 0_i32;
        let mut tag = 0_i64;
        let st = unsafe {
            smlib_sys::sm_face_get_tag(self.ptr.as_ptr(), face_idx, &mut has_tag, &mut tag)
        };
        check_status(st)?;
        Ok((has_tag != 0).then_some(tag))
    }

    pub fn set_edge_tag(&mut self, edge_idx: u32, tag: i64) -> Result<()> {
        init_context()?;
        let st = unsafe { smlib_sys::sm_edge_set_tag(self.ptr.as_ptr(), edge_idx, tag) };
        check_status(st)
    }

    pub fn edge_tag(&self, edge_idx: u32) -> Result<Option<i64>> {
        init_context()?;
        let mut has_tag = 0_i32;
        let mut tag = 0_i64;
        let st = unsafe {
            smlib_sys::sm_edge_get_tag(self.ptr.as_ptr(), edge_idx, &mut has_tag, &mut tag)
        };
        check_status(st)?;
        Ok((has_tag != 0).then_some(tag))
    }

    pub fn set_vertex_tag(&mut self, vertex_idx: u32, tag: i64) -> Result<()> {
        init_context()?;
        let st = unsafe { smlib_sys::sm_vertex_set_tag(self.ptr.as_ptr(), vertex_idx, tag) };
        check_status(st)
    }

    pub fn vertex_tag(&self, vertex_idx: u32) -> Result<Option<i64>> {
        init_context()?;
        let mut has_tag = 0_i32;
        let mut tag = 0_i64;
        let st = unsafe {
            smlib_sys::sm_vertex_get_tag(self.ptr.as_ptr(), vertex_idx, &mut has_tag, &mut tag)
        };
        check_status(st)?;
        Ok((has_tag != 0).then_some(tag))
    }

    pub fn tessellate(&mut self, params: &TessParams) -> Result<TriMesh> {
        init_context()?;
        let ffi_params = params.to_ffi();
        let mut guard = RawTriMeshGuard(smlib_sys::SmShimTriMesh::default());
        let st =
            unsafe { smlib_sys::sm_brep_tessellate(self.ptr.as_ptr(), &ffi_params, &mut guard.0) };
        check_status(st)?;
        Ok(unsafe { TriMesh::from_raw(&guard.0) })
    }

    pub fn save_smb(&self, path: &Path, ascii: bool) -> Result<()> {
        init_context()?;
        let cpath = path_to_cstring(path)?;
        let st = unsafe {
            smlib_sys::sm_brep_save_smb(self.ptr.as_ptr(), cpath.as_ptr(), i32::from(ascii))
        };
        check_status(st)
    }

    pub fn load_smb(path: &Path, ascii: bool, rebuild_uv_trims: bool) -> Result<Self> {
        init_context()?;
        let cpath = path_to_cstring(path)?;
        let mut out = std::ptr::null_mut();
        let st = unsafe {
            smlib_sys::sm_brep_load_smb(
                cpath.as_ptr(),
                i32::from(ascii),
                i32::from(rebuild_uv_trims),
                &mut out,
            )
        };
        check_status(st)?;
        unsafe { Self::from_raw(out) }
    }
}

/// A slice length as the `u32` the shim takes; more items than fit is invalid input.
fn len_u32(len: usize, what: &str) -> Result<u32> {
    u32::try_from(len).map_err(|e| {
        SmError::new(
            SmStatus::InvalidInput,
            format!("{what} does not fit in a u32 count: {e}"),
        )
    })
}

fn path_to_cstring(path: &Path) -> Result<CString> {
    let s = path.to_str().ok_or_else(|| {
        SmError::new(
            SmStatus::InvalidInput,
            format!("non-UTF8 path: {}", path.display()),
        )
    })?;
    CString::new(s).map_err(|_| {
        SmError::new(
            SmStatus::InvalidInput,
            format!("path contains interior NUL: {}", path.display()),
        )
    })
}
