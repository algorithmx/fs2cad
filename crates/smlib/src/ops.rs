//! Safe wrappers over the M1.4 geometry-ops shim (`smlib_sys::ops`):
//! face sweeps, tapered extrusions, wire bodies and connected-lump splits.

use smlib_sys::{ops as sys, SmShimBrep, SM_SHIM_SUCCESS};

use crate::brep::{CurveInput, SmBrep};
use crate::error::{check_status, Result, SmError, SmStatus};
use crate::{init_context, widen};

fn invalid(message: impl Into<String>) -> SmError {
    SmError::new(SmStatus::InvalidInput, message)
}

/// Wrap the breps a multi-result shim call wrote into `out`.
fn wrap_all(out: Vec<*mut SmShimBrep>) -> Result<Vec<SmBrep>> {
    let mut breps = Vec::with_capacity(out.len());
    for raw in out {
        if raw.is_null() {
            return Err(SmError::new(
                SmStatus::NullPointer,
                "the shim returned a null brep in a multi-body result",
            ));
        }
        // SAFETY: a non-null handle the shim just handed out; owned here.
        breps.push(unsafe { SmBrep::from_raw(raw) }?);
    }
    Ok(breps)
}

/// Run a multi-brep shim call, sizing the output array from the count the
/// shim reports when the array is too small.
fn collect_breps(call: impl Fn(*mut *mut SmShimBrep, u32, *mut u32) -> i32) -> Result<Vec<SmBrep>> {
    let mut count = 0_u32;
    let mut dummy: *mut SmShimBrep = std::ptr::null_mut();
    let status = call(&mut dummy, 0, &mut count);
    if status == SM_SHIM_SUCCESS {
        return Ok(Vec::new());
    }
    if count == 0 {
        return check_status(status).map(|()| Vec::new());
    }
    let mut out: Vec<*mut SmShimBrep> = vec![std::ptr::null_mut(); widen(count)];
    let status = call(out.as_mut_ptr(), count, &mut count);
    check_status(status)?;
    out.truncate(widen(count));
    wrap_all(out)
}

impl SmBrep {
    /// Sweep the boundary loops of the face at `face_idx` (a position in the
    /// face list [`SmBrep::inspect`] reports) along `dir` by `distance`
    /// (signed). `cap_ends` closes the swept loops into a solid.
    pub fn face_linear_sweep(
        &self,
        face_idx: u32,
        dir: [f64; 3],
        distance: f64,
        cap_ends: bool,
    ) -> Result<SmBrep> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let status = unsafe {
            sys::sm_face_linear_sweep(
                self.as_ptr(),
                face_idx,
                dir.as_ptr(),
                distance,
                i32::from(cap_ends),
                &mut out,
            )
        };
        check_status(status)?;
        // SAFETY: the shim handed out a fresh owned brep on success.
        unsafe { SmBrep::from_raw(out) }
    }

    /// Sweep the curves of the edges at `edge_indices` (positions in the edge
    /// list [`SmBrep::inspect`] reports) along `dir` by `distance` (signed).
    /// `cap_ends` closes swept loops into solids; open curves sweep into
    /// sheets either way.
    pub fn sweep_edges(
        &self,
        edge_indices: &[u32],
        dir: [f64; 3],
        distance: f64,
        cap_ends: bool,
    ) -> Result<SmBrep> {
        init_context()?;
        if edge_indices.is_empty() {
            return Err(invalid("sweep_edges requires at least one edge"));
        }
        let count = u32::try_from(edge_indices.len())
            .map_err(|e| invalid(format!("sweep_edges edge count does not fit a u32: {e}")))?;
        let mut out = std::ptr::null_mut();
        let status = unsafe {
            sys::sm_sweep_edges(
                self.as_ptr(),
                edge_indices.as_ptr(),
                count,
                dir.as_ptr(),
                distance,
                i32::from(cap_ends),
                &mut out,
            )
        };
        check_status(status)?;
        // SAFETY: the shim handed out a fresh owned brep on success.
        unsafe { SmBrep::from_raw(out) }
    }

    /// Taper (draft) extrude coplanar `curves` along +Z by `height` (negative
    /// sweeps -Z). A positive `draft_deg` narrows the section along the sweep
    /// direction, a negative one widens it; the profile plane stays neutral.
    pub fn taper_extrude(
        curves: &[CurveInput],
        height: f64,
        draft_deg: f64,
        cap_ends: bool,
    ) -> Result<SmBrep> {
        init_context()?;
        if curves.is_empty() {
            return Err(invalid("taper_extrude requires at least one curve"));
        }
        let owned: Vec<_> = curves.iter().map(CurveInput::to_ffi).collect();
        let flat: Vec<_> = owned.iter().map(|curve| curve.raw).collect();
        let count = u32::try_from(flat.len())
            .map_err(|e| invalid(format!("taper_extrude curve count does not fit a u32: {e}")))?;
        let mut out = std::ptr::null_mut();
        let status = unsafe {
            sys::sm_taper_extrude(
                flat.as_ptr(),
                count,
                height,
                draft_deg,
                i32::from(cap_ends),
                &mut out,
            )
        };
        check_status(status)?;
        // SAFETY: the shim handed out a fresh owned brep on success.
        unsafe { SmBrep::from_raw(out) }
    }

    /// A wire body holding the cubic spline that interpolates `points`.
    /// `parameters` must be strictly increasing with one entry per point; a
    /// spline whose first and last points coincide is closed.
    pub fn wire_spline(
        points: &[[f64; 3]],
        parameters: Option<&[f64]>,
        start_derivative: Option<[f64; 3]>,
        end_derivative: Option<[f64; 3]>,
    ) -> Result<SmBrep> {
        init_context()?;
        let count = u32::try_from(points.len())
            .map_err(|e| invalid(format!("wire_spline point count does not fit a u32: {e}")))?;
        if points.len() < 2 {
            return Err(invalid("wire_spline requires at least two points"));
        }
        if let Some(parameters) = parameters {
            if parameters.len() != points.len() {
                return Err(invalid("wire_spline parameters must match the points"));
            }
        }
        let flat: Vec<f64> = points
            .iter()
            .flat_map(|point| point.iter().copied())
            .collect();
        let mut out = std::ptr::null_mut();
        let status = unsafe {
            sys::sm_create_wire_spline(
                flat.as_ptr(),
                count,
                parameters.map_or(std::ptr::null(), <[f64]>::as_ptr),
                start_derivative
                    .as_ref()
                    .map_or(std::ptr::null(), |d| d.as_ptr()),
                end_derivative
                    .as_ref()
                    .map_or(std::ptr::null(), |d| d.as_ptr()),
                &mut out,
            )
        };
        check_status(status)?;
        // SAFETY: the shim handed out a fresh owned brep on success.
        unsafe { SmBrep::from_raw(out) }
    }

    /// A helical wire body along +Z from `origin`: it starts at
    /// `origin + radius_start * X`, winds `num_turns` revolutions over
    /// `height` and ends at `radius_end` (a conical helix when the radii
    /// differ). `right_handed` winds it like a right-hand screw advancing
    /// along +Z.
    #[allow(clippy::too_many_arguments)]
    pub fn helix_wire(
        origin: [f64; 3],
        height: f64,
        radius_start: f64,
        radius_end: f64,
        num_turns: f64,
        right_handed: bool,
        tolerance: f64,
    ) -> Result<SmBrep> {
        init_context()?;
        let mut out = std::ptr::null_mut();
        let status = unsafe {
            sys::sm_create_helix(
                origin.as_ptr(),
                height,
                radius_start,
                radius_end,
                num_turns,
                i32::from(right_handed),
                tolerance,
                &mut out,
            )
        };
        check_status(status)?;
        // SAFETY: the shim handed out a fresh owned brep on success.
        unsafe { SmBrep::from_raw(out) }
    }

    /// Copy the edges at `edge_indices` (positions in the edge list
    /// [`SmBrep::inspect`] reports) into new wire bodies, one per group of
    /// edges joined through shared vertices.
    pub fn extract_wires(&self, edge_indices: &[u32]) -> Result<Vec<SmBrep>> {
        init_context()?;
        if edge_indices.is_empty() {
            return Err(invalid("extract_wires requires at least one edge"));
        }
        let count = u32::try_from(edge_indices.len())
            .map_err(|e| invalid(format!("extract_wires edge count does not fit a u32: {e}")))?;
        collect_breps(|out, max_out, out_count| unsafe {
            sys::sm_extract_wires(
                self.as_ptr(),
                edge_indices.as_ptr(),
                count,
                out,
                max_out,
                out_count,
            )
        })
    }

    /// Split the body into one new brep per connected group of its geometry
    /// (faces joined through shared edges; in a wire body, edges joined
    /// through shared vertices). The body itself is not modified; the copies
    /// keep its entities' attributes, so tags carry over.
    pub fn split_lumps(&self) -> Result<Vec<SmBrep>> {
        init_context()?;
        collect_breps(|out, max_out, out_count| unsafe {
            sys::sm_brep_split_lumps(self.as_ptr(), out, max_out, out_count)
        })
    }
}
