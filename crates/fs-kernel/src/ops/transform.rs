//! `@opTransform`: apply an affine `Transform` to bodies in place.

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;

use crate::CadKernel;

use super::{sm_failed, transform_matrix, Operation};

/// `@opTransform(context, id, { "bodies" : Query, "transform" : Transform })`:
/// move or reshape every body of the entities. Any affine transform goes:
/// translation, rotation, uniform or non-uniform scaling, shear, and
/// reflection. Solids, sheets, wires and point bodies move; a construction
/// plane's frame, a sketch region's boundary and a mate connector's frame
/// move with their bodies (`CadContext::transform_body`).
pub fn transform(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let Some(matrix) = operation
        .member("transform")
        .and_then(|value| transform_matrix(&value))
    else {
        return BuiltinResult::Error("`transform` must be a Transform".into());
    };
    let bodies = match operation.bodies(kernel, "bodies") {
        Ok(bodies) => bodies,
        Err(result) => return result,
    };
    for body in bodies {
        if let Err(error) = operation
            .context
            .transform_body(body, &operation.id, &matrix)
        {
            return sm_failed("move the body", error);
        }
    }
    BuiltinResult::Value(Value::Undefined)
}
