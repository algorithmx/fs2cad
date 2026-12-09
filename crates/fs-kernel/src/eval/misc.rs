//! `@evOwnerSketchPlane` and `@evMateConnector`.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::Value;

use crate::context::{CadContext, EntityRef, PlaneFrame};
use crate::CadKernel;

use super::geom::{self, dot, sub};
use super::{arguments, entities, thrown};

/// The frame of a mate connector entity, where one is stored.
///
/// `M1.4`'s `@opMateConnector` runs in parallel with this stage and owns the
/// storage. The one-line integration hook: once `CadContext` exposes the
/// stored frame (a `BodyKind::MateConnector` body with its `CoordSystem`),
/// return it here and `@evMateConnector`, `@evPlane` and `@evAxis` light up
/// for mate connectors with no further changes.
pub(super) fn mate_connector_frame(
    _context: &CadContext,
    _entity: EntityRef,
) -> Option<PlaneFrame> {
    None
}

/// `@evMateConnector(context, { "mateConnector" : Query })`: the
/// `CoordSystem` of the first mate connector of the query.
pub(super) fn mate_connector(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let found = match entities(kernel, context, arg, "mateConnector") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(entity) = found.first() else {
        return thrown("evMateConnector: the query resolves to nothing");
    };
    match mate_connector_frame(context, *entity) {
        Some(frame) => BuiltinResult::Value(geom::coord_system_value(
            host,
            frame.origin,
            frame.x_axis,
            frame.normal,
        )),
        None => thrown("evMateConnector: the first resolved entity is not a mate connector"),
    }
}

/// `@evOwnerSketchPlane(context, { "entity" : Query })`: the plane of the
/// sketch that made the entities.
pub(super) fn owner_sketch_plane(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let found = match entities(kernel, context, arg, "entity") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(first) = found.first() else {
        return thrown("evOwnerSketchPlane: the query resolves to nothing");
    };
    let Some(frame) = context.body_sketch(first.body()).map(|sketch| sketch.plane) else {
        return thrown("evOwnerSketchPlane: the entities were not created by a sketch");
    };
    if geom::boolean_field(arg, "checkAllEntities", false) {
        for entity in found.iter().skip(1) {
            let Some(other) = context
                .body_sketch(entity.body())
                .map(|sketch| sketch.plane)
            else {
                return thrown("evOwnerSketchPlane: not all entities were created by a sketch");
            };
            let parallel = dot(frame.normal, other.normal).abs() >= 1.0 - 1e-9;
            let coplanar = dot(sub(other.origin, frame.origin), frame.normal).abs() <= 1e-9;
            if !parallel || !coplanar {
                return thrown(
                    "evOwnerSketchPlane: the entities do not share the same sketch plane",
                );
            }
        }
    }
    BuiltinResult::Value(super::plane_value(host, frame))
}
