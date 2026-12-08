//! Translation from SMLib failures to the standard library's
//! `ErrorStringEnum` regeneration errors.
//!
//! Std does not define a generic `SM_ERR_*` conversion table. Modeling
//! failures therefore use the operation's documented fallback, while failures
//! of the kernel infrastructure itself remain `REGEN_ERROR`. The original
//! status and message stay in the human-readable diagnostic.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};
use smlib::{SmError, SmStatus};

/// The operation whose failure is being reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpKind {
    Extrude,
    Boolean,
    OffsetFace,
    Transform,
    DeleteBodies,
    Sketch,
    Sphere,
    Plane,
    Point,
    Generic,
}

/// A catchable regeneration error with both its std enum and its SMLib cause.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KernelError {
    pub op: OpKind,
    pub status: SmStatus,
    pub error_enum: &'static str,
    pub message: String,
}

impl KernelError {
    /// A value compatible with `throw regenError(...)`: std's `processError`
    /// reads `message` as the enum and preserves `customMessage` in the
    /// feature's diagnostic record.
    pub fn regen_error_value(&self, message: Value) -> Value {
        let mut error = Map::new();
        map_insert(&mut error, Value::from("message"), message);
        map_insert(
            &mut error,
            Value::from("customMessage"),
            Value::from(self.message.clone()),
        );
        Value::map(error)
    }
}

/// Map an SMLib failure to an operation-specific `ErrorStringEnum` fallback.
pub fn map_sm_error(op: OpKind, err: &SmError) -> KernelError {
    let error_enum = if is_modeling_failure(err.status) {
        modeling_fallback(op)
    } else {
        "REGEN_ERROR"
    };
    let summary = failure_summary(op);
    let detail = if err.message.is_empty() {
        summary.to_string()
    } else {
        format!("{summary}: {}", err.message)
    };
    KernelError {
        op,
        status: err.status,
        error_enum,
        message: format!(
            "{detail} (SMLib {:?}, status {})",
            err.status,
            err.status.raw_code()
        ),
    }
}

/// Throw a mapped error through the same value shape as std `regenError`.
/// If the std enum is not loaded, retain a catchable runtime error instead.
pub fn throw_regen_error(error: &KernelError, host: &mut dyn Host) -> BuiltinResult {
    match host.enum_member("ErrorStringEnum", error.error_enum) {
        Ok(member) => BuiltinResult::Throw(error.regen_error_value(member)),
        Err(_) => BuiltinResult::Error(error.message.clone()),
    }
}

fn modeling_fallback(op: OpKind) -> &'static str {
    match op {
        OpKind::Extrude => "EXTRUDE_FAILED",
        OpKind::Boolean => "BOOLEAN_INVALID",
        OpKind::OffsetFace => "DIRECT_EDIT_OFFSET_FACE_FAILED",
        OpKind::Transform => "TRANSFORM_FAILED",
        OpKind::DeleteBodies => "DELETE_PARTS_FAILED",
        OpKind::Sketch => "SKETCH_EVALUATION_FAILED",
        OpKind::Sphere => "SPHERE_FAILED",
        OpKind::Plane => "CPLANE_FAILED",
        OpKind::Point => "INVALID_RESULT",
        OpKind::Generic => "REGEN_ERROR",
    }
}

fn is_modeling_failure(status: SmStatus) -> bool {
    matches!(
        status,
        SmStatus::GenericError
            | SmStatus::InvalidInput
            | SmStatus::OutsideOfDomain
            | SmStatus::NotWithinTolerance
            | SmStatus::NotConverging
            | SmStatus::AxisInsideFace
            | SmStatus::BadIntersections
            | SmStatus::BadCoincidentVertices
            | SmStatus::BadSurfacePoint
            | SmStatus::BadTangentDrop
            | SmStatus::DegenerateSurface
            | SmStatus::BadFindDegenParam
            | SmStatus::MethodFailureQuitting
            | SmStatus::NotYetHealFace
            | SmStatus::TessFailFace
    )
}

fn failure_summary(op: OpKind) -> &'static str {
    match op {
        OpKind::Extrude => "Failed to extrude selections",
        OpKind::Boolean => "Boolean operation failed to return a valid part",
        OpKind::OffsetFace => "Could not offset selected faces",
        OpKind::Transform => "Could not transform part",
        OpKind::DeleteBodies => "Could not delete selected parts",
        OpKind::Sketch => "Sketch evaluation failed",
        OpKind::Sphere => "Could not create sphere",
        OpKind::Plane => "Could not create construction plane",
        OpKind::Point => "Could not create construction point",
        OpKind::Generic => "Error regenerating feature",
    }
}
