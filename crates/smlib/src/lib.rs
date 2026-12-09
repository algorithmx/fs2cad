//! `smlib` — safe Rust RAII wrappers over [`smlib_sys`].
//!
//! Stage `M0.1` implements `SmBrep` (`Drop`, `try_clone`), `SmError`,
//! `MassProperties`, `BBox3`, `TopoSnapshot`, `SmLongAttribute` tag accessors,
//! `TriMesh` tessellation, and native `.smb` read/write.

pub mod brep;
pub mod error;
pub mod eval;
pub mod ops;
pub mod tess;
pub mod topology;

use std::sync::OnceLock;

/// Widens a `u32` count or index from the shim to `usize`. A `u32` always fits in
/// the `usize` of the targets SMLib builds for, so the fallback is never taken.
pub(crate) fn widen(v: u32) -> usize {
    usize::try_from(v).unwrap_or(usize::MAX)
}

pub use brep::{BBox3, MassProperties, SmBrep};
pub use error::{Result, SmError, SmStatus};
pub use eval::{
    ClosestOnEdge, ClosestOnFace, CurveDef, EdgeFrame, EdgeSample, EntityDistance, EvalEntity,
    FaceRegion, FaceSample, Moments, SurfaceDef,
};
pub use tess::{TessParams, TriMesh};
pub use topology::{
    CurveInput, CurveKind, EdgeInfo, FaceInfo, SurfaceKind, SurfaceParams, TopoSnapshot, VertexInfo,
};

static INIT_RESULT: OnceLock<std::result::Result<(), String>> = OnceLock::new();

/// Initializes the process-global SMLib `SmContext` once.
///
/// Must be called from a single-threaded worker context (or serialized by caller).
pub fn init_context() -> Result<()> {
    let res = INIT_RESULT.get_or_init(|| {
        let st = unsafe { smlib_sys::sm_init_context() };
        error::check_status(st).map_err(|e| e.message)
    });
    match res {
        Ok(()) => Ok(()),
        Err(msg) => Err(SmError::new(SmStatus::NotInitialized, msg.clone())),
    }
}
