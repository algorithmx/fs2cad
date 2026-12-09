//! `@opMateConnector` and `@opCreateCompositePart`: the construction
//! entities a context holds besides its geometry.
//!
//! A mate connector is a construction point body carrying a coordinate
//! system (`PlaneFrame`: origin, x axis, and z axis as the normal), read
//! back through [`CadContext::mate_connector`] — which is what an
//! `evMateConnector` evaluation plugs into. A composite part is grouping
//! metadata, read back through [`CadContext::composite_constituents`] and
//! [`CadContext::is_in_composite`]; both roll back with their feature like
//! everything else in the metadata.

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;

use crate::context::{BodyOptions, MateConnector, NewBody, PlaneFrame};
use crate::{direction, length_vector_m, CadKernel};

use super::{cross, dot, sub, unit, Operation};

/// `@opMateConnector(context, id, { "coordSystem" : CoordSystem, "owner" :
/// Query? })`: a mate connector, which `geomOperations.fs` describes as "a
/// special type of point body".
pub fn mate_connector(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let Some(coord_system) = operation.member("coordSystem") else {
        return BuiltinResult::Error("`coordSystem` must be a CoordSystem".into());
    };
    let member = |name: &str| coord_system.get(&Value::from(name));
    let (Some(origin), Some(x_axis), Some(z_axis)) = (
        member("origin").and_then(|v| length_vector_m(&v)),
        member("xAxis").and_then(|v| direction(&v)).and_then(unit),
        member("zAxis").and_then(|v| direction(&v)).and_then(unit),
    ) else {
        return BuiltinResult::Error(
            "`coordSystem` needs an `origin`, an `xAxis` and a `zAxis`".into(),
        );
    };
    // Square the x axis up against the z axis, as `coordSystem` does.
    let square = sub(x_axis, z_axis.map(|z| z * dot(x_axis, z_axis)));
    let Some(x_axis) = unit(square).or_else(|| unit(cross(z_axis, [1.0, 0.0, 0.0]))) else {
        return BuiltinResult::Error("the `xAxis` and `zAxis` do not span a frame".into());
    };
    let owner = match operation.member("owner") {
        None => None,
        Some(query) => {
            let resolved = match kernel
                .with_resolver(operation.context, |resolver| resolver.resolve(&query))
            {
                Ok(resolved) => resolved,
                Err(error) => return BuiltinResult::Fail(error),
            };
            match resolved.first() {
                Some(entity) => Some(entity.body()),
                None => {
                    return BuiltinResult::Error("`owner` resolves to nothing".into());
                }
            }
        }
    };
    let frame = PlaneFrame {
        origin,
        normal: z_axis,
        x_axis,
    };
    let options = BodyOptions {
        mate_connector: Some(MateConnector { frame, owner }),
        construction: true,
        ..BodyOptions::default()
    };
    match operation.context.add_body_with(
        operation.id.clone(),
        options,
        NewBody::Point { position: origin },
    ) {
        Ok(_) => BuiltinResult::Value(Value::Undefined),
        Err(error) => super::sm_failed("keep the mate connector", error),
    }
}

/// `@opCreateCompositePart(context, id, { "bodies" : Query, "closed" :
/// boolean? })`: group the bodies into a composite part. The constituents
/// stay in the context; `closed` only records that they are consumed.
pub fn create_composite_part(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let bodies = match operation.bodies(kernel, "bodies") {
        Ok(bodies) => bodies,
        Err(result) => return result,
    };
    if bodies.is_empty() {
        return BuiltinResult::Error("`bodies` resolves to nothing to group".into());
    }
    if bodies
        .iter()
        .any(|body| operation.context.is_in_composite(*body))
    {
        return BuiltinResult::Error(
            "a body is already in a composite part: modifying composites is not built".into(),
        );
    }
    let closed = operation.flag("closed", false);
    operation
        .context
        .add_composite(operation.id.clone(), bodies, closed);
    BuiltinResult::Value(Value::Undefined)
}
