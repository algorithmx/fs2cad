//! The evaluators of the `M0` slice, and the three builtins that run a query.
//!
//! What a query resolves to comes from the query engine ([`Resolver`]), and
//! from there from [`CadContext::topology`]: every entity is one
//! FeatureScript can see, never a seam or a pole SMLib holds.
//!
//! * `evaluateQuery` answers in transient queries, which is what the
//!   standard library passes on to other builtins.
//! * `evBox`, `evVolume`, `evArea` and `evVertexPoint` measure the entities
//!   of a query.
//! * `evPlane` answers for a construction plane and for the region of a
//!   sketch. The planar face of a solid is an `Unimplemented` error: the shim
//!   reports a face's orientation the wrong way round, so which way such a
//!   face points is not known here.
//!
//! An evaluator that finds nothing to evaluate throws an error `try` can
//! catch, as Onshape's do: the standard library's own `try silent` around
//! them depends on it. A case that is not built is never thrown: it is an
//! `Unimplemented` error, which `try` cannot swallow.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};
use smlib::BBox3;

use crate::context::{enclosing, BodyId, BodyKind, CadContext, EntityRef, PlaneFrame};
use crate::naming::{EntityKind, TransientId};
use crate::num::{to_f64, widen};
use crate::query::{transient_query, volume};
use crate::{context_arg, CadKernel};

mod curves;
mod distance;
mod geom;
mod mass;
mod misc;
mod surfaces;

/// The evaluator and query builtins this module answers. `None` for any other
/// name.
pub(crate) fn builtin(
    kernel: &CadKernel,
    name: &str,
    args: &[Value],
    host: &mut dyn Host,
) -> Option<BuiltinResult> {
    match name {
        "@evaluateQuery" => Some(evaluate_query(kernel, args, host)),
        "@evaluateQueryCount" => Some(evaluate_query_count(kernel, args)),
        "@isQueryEmpty" => Some(is_query_empty(kernel, args)),
        "@lastOperationId" => Some(last_operation_id(args, host, false)),
        "@getLastActiveId" => Some(last_operation_id(args, host, true)),
        "@lastModifyingOperationId" => Some(last_modifying_operation_id(kernel, args, host)),
        "@evBox" => Some(box_3d(kernel, args, host)),
        "@evVolume" => Some(volume_of(kernel, args, host)),
        "@evArea" => Some(area_of(kernel, args, host)),
        "@evVertexPoint" => Some(vertex_point(kernel, args, host)),
        "@evPlane" => Some(plane_of(kernel, args, host)),
        "@evLength" => Some(curves::length_of(kernel, args, host)),
        "@evLine" => Some(curves::line_of(kernel, args, host)),
        "@evAxis" => Some(curves::axis_of(kernel, args, host)),
        "@evEdgeTangentLines" => Some(curves::edge_tangent_lines(kernel, args, host)),
        "@evCurveDefinition" => Some(curves::curve_definition(kernel, args, host)),
        "@evEdgeCurvatures" => Some(curves::edge_curvatures(kernel, args, host)),
        "@evPlanarEdge" => Some(curves::planar_edge(kernel, args, host)),
        "@evEdgeConvexity" => Some(curves::edge_convexity(kernel, args, host)),
        "@evSurfaceDefinition" => Some(surfaces::surface_definition(kernel, args, host)),
        "@evFaceTangentPlanes" => Some(surfaces::face_tangent_planes(kernel, args, host)),
        "@evFaceTangentPlanesAtEdge" => {
            Some(surfaces::face_tangent_planes_at_edge(kernel, args, host))
        }
        "@evFilletRadius" => Some(surfaces::fillet_radius(kernel, args, host)),
        "@evOffsetDetection" => Some(surfaces::offset_detection(kernel, args, host)),
        "@evDistance" => Some(distance::distance(kernel, args, host)),
        "@evApproximateCentroid" => Some(mass::approximate_centroid(kernel, args, host)),
        "@evApproximateMassProperties" => {
            Some(mass::approximate_mass_properties(kernel, args, host))
        }
        "@evOwnerSketchPlane" => Some(misc::owner_sketch_plane(kernel, args, host)),
        "@evMateConnector" => Some(misc::mate_connector(kernel, args, host)),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Reading the arguments
// ---------------------------------------------------------------------------

/// What an evaluator takes: the context, and its one argument, a map.
fn arguments(args: &[Value]) -> Result<(&CadContext, &Value), BuiltinResult> {
    let Some(context) = context_arg(args) else {
        return Err(BuiltinResult::Error("expects a Context".into()));
    };
    let Some(arg) = args.get(1).filter(|value| value.as_map().is_some()) else {
        return Err(BuiltinResult::Error("expects an argument, a map".into()));
    };
    Ok((context, arg))
}

/// The entities the `Query` under `key` of `arg` resolves to.
fn entities(
    kernel: &CadKernel,
    context: &CadContext,
    arg: &Value,
    key: &str,
) -> Result<Vec<EntityRef>, BuiltinResult> {
    let Some(query) = arg.get(&Value::from(key)) else {
        return Err(BuiltinResult::Error(format!("`{key}` must be a Query")));
    };
    kernel
        .with_resolver(context, |resolver| resolver.resolve(&query))
        .map_err(BuiltinResult::Fail)
}

/// A catchable error, shaped as the standard library's `regenError` is:
/// `{ "message" : … }`.
fn thrown(message: impl Into<String>) -> BuiltinResult {
    let mut error = Map::new();
    map_insert(
        &mut error,
        Value::from("message"),
        Value::from(message.into()),
    );
    BuiltinResult::Throw(Value::map(error))
}

/// A value with the type the standard library gives it, where it has that
/// type: `2 * meter` is a `ValueWithUnits`. Without the standard library
/// the value goes as it is.
fn typed(host: &mut dyn Host, value: Value, type_name: &str) -> Value {
    host.cast(value.clone(), type_name).unwrap_or(value)
}

/// A unitless vector, typed a `Vector`.
fn vector(host: &mut dyn Host, components: [f64; 3]) -> Value {
    typed(
        host,
        Value::array(components.into_iter().map(Value::from).collect()),
        "Vector",
    )
}

/// A vector of lengths, typed a `Vector`.
fn length_vector_of(host: &mut dyn Host, points: [f64; 3]) -> Value {
    let points: Vec<Value> = points
        .into_iter()
        .map(|point| quantity(host, point, 1))
        .collect();
    typed(host, Value::array(points), "Vector")
}

/// A quantity of metres to a `power`: 1 a length, 2 an area, 3 a volume.
/// Typed as the standard library types one, a `ValueWithUnits` of a
/// `UnitSpec`, which is what `2 * meter` comes to and what its functions
/// ask for.
fn quantity(host: &mut dyn Host, value: f64, power: u32) -> Value {
    quantity_i(host, value, i32::try_from(power).unwrap_or(i32::MAX))
}

/// A quantity of metres to an integer `power`; negative powers are inverse
/// lengths, as curvatures are.
fn quantity_i(host: &mut dyn Host, value: f64, power: i32) -> Value {
    let mut unit = Map::new();
    map_insert(
        &mut unit,
        Value::from("meter"),
        Value::from(f64::from(power)),
    );
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("unit"),
        typed(host, Value::map(unit), "UnitSpec"),
    );
    map_insert(&mut map, Value::from("value"), Value::from(value));
    typed(host, Value::map(map), "ValueWithUnits")
}

/// An angle quantity in degrees, as the standard library keeps angles.
fn angle(host: &mut dyn Host, degrees: f64) -> Value {
    let mut unit = Map::new();
    map_insert(&mut unit, Value::from("degree"), Value::from(1.0));
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("unit"),
        typed(host, Value::map(unit), "UnitSpec"),
    );
    map_insert(&mut map, Value::from("value"), Value::from(degrees));
    typed(host, Value::map(map), "ValueWithUnits")
}

// ---------------------------------------------------------------------------
// Geometry access shared by the evaluators
// ---------------------------------------------------------------------------

/// The first raw SMLib index behind an entity: its first piece.
fn first_raw(context: &CadContext, entity: EntityRef) -> Option<u32> {
    let (kind, tag) = entity.tag()?;
    let view = context.topology(entity.body())?;
    view.entity(kind, tag)?.raw.first().map(|raw| raw.index)
}

/// The snapshot's info for the entity's first face.
fn face_info_of(context: &CadContext, entity: EntityRef) -> Option<smlib::FaceInfo> {
    let raw = first_raw(context, entity)?;
    context
        .topology(entity.body())?
        .snapshot()
        .faces
        .get(widen(raw))
        .cloned()
}

/// The snapshot's info for the entity's first edge.
fn edge_info_of(context: &CadContext, entity: EntityRef) -> Option<smlib::EdgeInfo> {
    let raw = first_raw(context, entity)?;
    context
        .topology(entity.body())?
        .snapshot()
        .edges
        .get(widen(raw))
        .cloned()
}

/// Run a read-only evaluation against a body's brep. A failure of the
/// geometry is a catchable error, as Onshape's evaluators throw.
fn eval_brep<T>(
    context: &CadContext,
    body: BodyId,
    read: impl FnOnce(&smlib::SmBrep) -> smlib::Result<T>,
) -> Result<T, BuiltinResult> {
    match context.with_brep(body, read) {
        Some(Ok(value)) => Ok(value),
        Some(Err(error)) => Err(thrown(error.message)),
        None => Err(thrown("the entity's body has no geometry")),
    }
}

/// What an evaluator found for the entity it was asked about.
enum Found<T> {
    There(T),
    /// Nothing there to evaluate.
    Nothing,
}

// ---------------------------------------------------------------------------
// Running a query
// ---------------------------------------------------------------------------

/// The transient id of an entity: the one its creation record was given.
fn transient_id(context: &CadContext, entity: EntityRef) -> String {
    match entity.tag() {
        None => TransientId::of_body(entity.body()).as_str().to_string(),
        Some((kind, tag)) => context
            .creation(tag)
            .map(|record| record.transient.as_str().to_string())
            .unwrap_or_else(|| TransientId::of_entity(kind, tag).as_str().to_string()),
    }
}

/// `@evaluateQuery(context, { "query" : Query })`: the entities, each as the
/// transient query that names it, typed a `Query` as Onshape's are: the
/// standard library passes them on to functions that ask for one.
fn evaluate_query(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "query") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let transient = host
        .enum_member("QueryType", "TRANSIENT")
        .unwrap_or_else(|_| Value::from("TRANSIENT"));
    BuiltinResult::Value(Value::array(
        entities
            .iter()
            .map(|entity| {
                typed(
                    host,
                    transient_query(&transient_id(context, *entity), transient.clone()),
                    "Query",
                )
            })
            .collect(),
    ))
}

/// `@evaluateQueryCount(context, { "query" : Query })`.
fn evaluate_query_count(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    match arguments(args) {
        Ok((context, arg)) => {
            let Some(query) = arg.get(&Value::from("query")) else {
                return BuiltinResult::Error("`query` must be a Query".into());
            };
            match kernel.with_resolver(context, |resolver| resolver.resolve_count(&query)) {
                Ok(count) => BuiltinResult::Value(Value::from(to_f64(count))),
                Err(error) => BuiltinResult::Fail(error),
            }
        }
        Err(result) => result,
    }
}

/// `@isQueryEmpty(context, { "query" : Query })`.
fn is_query_empty(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    match arguments(args) {
        Ok((context, arg)) => {
            let Some(query) = arg.get(&Value::from("query")) else {
                return BuiltinResult::Error("`query` must be a Query".into());
            };
            match kernel.with_resolver(context, |resolver| resolver.resolve_any(&query)) {
                Ok(any) => BuiltinResult::Value(Value::Bool(!any)),
                Err(error) => BuiltinResult::Fail(error),
            }
        }
        Err(result) => result,
    }
}

fn id_value(host: &mut dyn Host, id: Vec<String>) -> Value {
    typed(
        host,
        Value::array(id.into_iter().map(Value::from).collect()),
        "Id",
    )
}

fn last_operation_id(args: &[Value], host: &mut dyn Host, active: bool) -> BuiltinResult {
    let Some(context) = context_arg(args) else {
        return BuiltinResult::Error("expects a Context".into());
    };
    let id = if active {
        context.last_active_id()
    } else {
        context.last_operation_id()
    };
    BuiltinResult::Value(id_value(host, id.unwrap_or_default()))
}

fn last_modifying_operation_id(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "entity") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let Some(entity) = entities.first() else {
        return thrown("lastModifyingOperationId: the query resolves to nothing");
    };
    let Some(id) = context.last_modifying_operation_id(*entity) else {
        return thrown("lastModifyingOperationId: the entity is no longer present");
    };
    BuiltinResult::Value(id_value(host, id))
}

// ---------------------------------------------------------------------------
// Measuring
// ---------------------------------------------------------------------------

/// Where a vertex is. `None` for anything that is no vertex: a point body
/// asked for as a body is its one vertex.
fn vertex_position(context: &CadContext, entity: EntityRef) -> Option<[f64; 3]> {
    let body = entity.body();
    // A point body is its one vertex, whichever of the two is asked for. It
    // has no raw entity to look the point up by.
    if let Some(point) = context.point_position(body) {
        return matches!(entity.tag(), None | Some((EntityKind::Vertex, _))).then_some(point);
    }
    match entity.tag() {
        Some((EntityKind::Vertex, tag)) => {
            let view = context.topology(body)?;
            let vertex = view.entity(EntityKind::Vertex, tag)?;
            let raw = vertex.raw.first()?;
            view.snapshot()
                .vertices
                .get(widen(raw.index))
                .map(|info| info.point)
        }
        None | Some(_) => None,
    }
}

/// The eight corners of a box.
fn box_corners(bbox: BBox3) -> [[f64; 3]; 8] {
    let [x0, y0, z0] = bbox.min;
    let [x1, y1, z1] = bbox.max;
    [
        [x0, y0, z0],
        [x1, y0, z0],
        [x0, y1, z0],
        [x0, y0, z1],
        [x1, y1, z0],
        [x1, y0, z1],
        [x0, y1, z1],
        [x1, y1, z1],
    ]
}

/// The box around an entity. A face's is the loose one SMLib gives for it,
/// whether a tight one was asked for or not.
fn bounds_of(
    context: &CadContext,
    entity: EntityRef,
    tight: bool,
) -> Result<Found<BBox3>, BuiltinResult> {
    let body = entity.body();
    match entity.tag() {
        None => Ok(context
            .bounding_box_with(body, tight)
            .map_or(Found::Nothing, Found::There)),
        Some((EntityKind::Vertex, _)) => Ok(vertex_position(context, entity)
            .map(|point| {
                Found::There(BBox3 {
                    min: point,
                    max: point,
                })
            })
            .unwrap_or(Found::Nothing)),
        Some((EntityKind::Face, tag)) => Ok(context
            .face_measures(body)
            .and_then(|measures| measures.faces.get(&tag).copied())
            .map(|(_, bbox)| Found::There(bbox))
            .unwrap_or(Found::Nothing)),
        Some((EntityKind::Edge, tag)) => {
            let Some(view) = context.topology(body) else {
                return Ok(Found::Nothing);
            };
            let Some(logical) = view.entity(EntityKind::Edge, tag) else {
                return Ok(Found::Nothing);
            };
            let raws: Vec<u32> = logical.raw.iter().map(|raw| raw.index).collect();
            let mut bounds: Option<BBox3> = None;
            for raw in raws {
                match context.with_brep(body, |brep| brep.edge_bbox(raw, tight)) {
                    Some(Ok(found)) => {
                        bounds = Some(match bounds {
                            None => found,
                            Some(so_far) => enclosing(so_far, found),
                        });
                    }
                    Some(Err(error)) => return Err(thrown(error.message)),
                    None => return Ok(Found::Nothing),
                }
            }
            Ok(bounds.map_or(Found::Nothing, Found::There))
        }
    }
}

/// `@evBox(context, { "topology" : Query, "tight" : boolean })`: the box
/// around the entities, as `{ "minCorner", "maxCorner" }` of lengths. The box
/// of nothing is the empty one: corners at infinity.
fn box_3d(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    // With a `cSys` the box is measured in that coordinate system: every
    // corner of every entity's box is carried into its frame.
    let frame = match arg
        .get(&Value::from("cSys"))
        .filter(|value| !value.is_undefined())
    {
        None => None,
        Some(value) => match geom::coord_system(&value) {
            Some((origin, x_axis, z_axis)) => {
                Some((origin, x_axis, geom::frame_y(z_axis, x_axis), z_axis))
            }
            None => return thrown("evBox: `cSys` must be a CoordSystem"),
        },
    };
    let tight = arg
        .get(&Value::from("tight"))
        .and_then(|value| value.as_bool())
        .unwrap_or(true);
    let entities = match entities(kernel, context, arg, "topology") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let mut bounds: Option<BBox3> = None;
    for entity in entities {
        match bounds_of(context, entity, tight) {
            Ok(Found::There(found)) => {
                let found = match &frame {
                    None => found,
                    Some((origin, x_axis, y_axis, z_axis)) => {
                        let mut out = BBox3 {
                            min: [f64::INFINITY; 3],
                            max: [f64::NEG_INFINITY; 3],
                        };
                        for corner in box_corners(found) {
                            let d = geom::sub(corner, *origin);
                            let local = [
                                geom::dot(d, *x_axis),
                                geom::dot(d, *y_axis),
                                geom::dot(d, *z_axis),
                            ];
                            for (slot, value) in out.min.iter_mut().zip(local) {
                                *slot = slot.min(value);
                            }
                            for (slot, value) in out.max.iter_mut().zip(local) {
                                *slot = slot.max(value);
                            }
                        }
                        out
                    }
                };
                bounds = Some(match bounds {
                    None => found,
                    Some(so_far) => enclosing(so_far, found),
                });
            }
            Ok(Found::Nothing) => {}
            Err(result) => return result,
        }
    }
    let bounds = bounds.unwrap_or(BBox3 {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    });
    let mut box_ = Map::new();
    map_insert(
        &mut box_,
        Value::from("minCorner"),
        length_vector_of(host, bounds.min),
    );
    map_insert(
        &mut box_,
        Value::from("maxCorner"),
        length_vector_of(host, bounds.max),
    );
    BuiltinResult::Value(typed(host, Value::map(box_), "Box3d"))
}

/// `@evVolume(context, { "bodies" : Query })`: the volume of the solid
/// bodies among the entities, in cubic metres. Anything else counts as
/// nothing.
fn volume_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "bodies") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let mut total = 0.0;
    for entity in entities {
        let body = entity.body();
        // A face of a body is no body: it has no volume of its own.
        if entity.tag().is_some() {
            continue;
        }
        if context.body_kind(body) == Some(BodyKind::Solid) {
            match volume(context, body) {
                Some(found) => total += found,
                None => {
                    return BuiltinResult::Error(format!(
                        "SMLib could not find the volume of {body}"
                    ));
                }
            }
        }
    }
    BuiltinResult::Value(quantity(host, total, 3))
}

/// `@evArea(context, { "faces" : Query })`: the area of the faces among the
/// entities, in square metres.
fn area_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "faces") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let mut total = 0.0;
    for entity in entities {
        if let Some((EntityKind::Face, tag)) = entity.tag() {
            match context
                .face_measures(entity.body())
                .and_then(|measures| measures.faces.get(&tag).copied())
            {
                Some((area, _)) => total += area,
                None => {
                    return BuiltinResult::Error(format!(
                        "SMLib could not find the area of face {tag} of {}",
                        entity.body()
                    ));
                }
            }
        }
    }
    BuiltinResult::Value(quantity(host, total, 2))
}

/// `@evVertexPoint(context, { "vertex" : Query })`: where the first vertex
/// of the query is.
fn vertex_point(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "vertex") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let point = entities
        .first()
        .and_then(|entity| vertex_position(context, *entity));
    match point {
        Some(point) => BuiltinResult::Value(length_vector_of(host, point)),
        None => thrown("evVertexPoint: the query resolves to no vertex"),
    }
}

/// `@evPlane(context, { "face" : Query })`: the plane of the first entity of
/// the query: a construction plane, a sketch's region, a mate connector, or
/// a planar face of a solid (its outward normal, fixed in Wave 0 `4b613b0`).
fn plane_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entities = match entities(kernel, context, arg, "face") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    let Some(entity) = entities.first().copied() else {
        return thrown("evPlane: the query resolves to nothing");
    };
    let body = entity.body();
    // A construction plane, and the region of a sketch: the plane each was
    // made on, which is the one to sketch or extrude on.
    let frame = context
        .plane(body)
        .or_else(|| context.body_sketch(body).map(|sketch| sketch.plane))
        .or_else(|| misc::mate_connector_frame(context, entity))
        .or_else(|| curves::planar_face_frame(context, entity));
    let frame = match frame {
        Some(frame) => frame,
        None => {
            return thrown(format!(
                "evPlane: {} is not a planar face or a construction plane",
                transient_id(context, entity)
            ));
        }
    };
    let plane = plane_value(host, frame);
    BuiltinResult::Value(typed(host, plane, "Plane"))
}

/// A plane as the standard library has it: `{ "origin", "normal", "x" }`, its
/// vectors typed `Vector` as Onshape's are.
fn plane_value(host: &mut dyn Host, frame: PlaneFrame) -> Value {
    let mut plane = Map::new();
    map_insert(
        &mut plane,
        Value::from("origin"),
        length_vector_of(host, frame.origin),
    );
    map_insert(
        &mut plane,
        Value::from("normal"),
        vector(host, frame.normal),
    );
    map_insert(&mut plane, Value::from("x"), vector(host, frame.x_axis));
    Value::map(plane)
}
