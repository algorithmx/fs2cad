//! Surface evaluators: `@evSurfaceDefinition`, `@evFaceTangentPlanes`,
//! `@evFaceTangentPlanesAtEdge`, `@evFilletRadius` and `@evOffsetDetection`.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};
use smlib::{SurfaceKind, SurfaceParams};

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::EntityKind;
use crate::CadKernel;

use super::curves::smooth_across;
use super::geom::{self, add, boolean_field, dot, normalize, scale, sub, vector2};
use super::{
    angle, arguments, entities, eval_brep, face_info_of, first_raw, quantity_i, thrown,
    transient_id, typed,
};

/// The first entity of the query under `key`, or a catchable error.
fn first_entity(
    kernel: &CadKernel,
    context: &CadContext,
    arg: &Value,
    key: &str,
) -> Result<EntityRef, BuiltinResult> {
    let found = entities(kernel, context, arg, key)?;
    found
        .first()
        .copied()
        .ok_or_else(|| thrown(format!("ev{key}: the query resolves to nothing")))
}

/// The first raw SMLib face behind an entity, when it is a face.
fn face_raw(context: &CadContext, entity: EntityRef) -> Option<(BodyId, u32)> {
    match entity.tag() {
        Some((EntityKind::Face, _)) => first_raw(context, entity).map(|raw| (entity.body(), raw)),
        _ => None,
    }
}

/// A `SurfaceType` enum member, where the enum resolves; a plain string
/// otherwise.
fn surface_type(host: &mut dyn Host, member: &str) -> Value {
    host.enum_member("SurfaceType", member)
        .unwrap_or_else(|_| Value::from(member))
}

/// A typed surface map with its `surfaceType` filled in, as Onshape's
/// `evSurfaceDefinition` answers carry it.
fn surface_value(host: &mut dyn Host, mut map: Map, type_name: &str, member: &str) -> Value {
    map_insert(
        &mut map,
        Value::from("surfaceType"),
        surface_type(host, member),
    );
    typed(host, Value::map(map), type_name)
}

/// An untyped answer for a surface none of the geometry types describes.
fn other_surface_value(host: &mut dyn Host, member: &str) -> Value {
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("surfaceType"),
        surface_type(host, member),
    );
    Value::map(map)
}

/// `@evSurfaceDefinition(context, { "face" : Query })`: a `Plane`,
/// `Cylinder`, `Cone`, `Sphere`, `Torus` or `BSplineSurface` for the first
/// face, or an unspecified map with `surfaceType` for any other surface.
pub(super) fn surface_definition(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "face") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = face_raw(context, entity) else {
        return thrown("evSurfaceDefinition: the first resolved entity was not a face");
    };
    let Some(info) = face_info_of(context, entity) else {
        return thrown("evSurfaceDefinition: the face has no geometry");
    };
    let value = match info.surface {
        SurfaceParams::Plane { origin, x_axis, .. } => {
            let mut map = Map::new();
            map_insert(
                &mut map,
                Value::from("origin"),
                super::length_vector_of(host, origin),
            );
            map_insert(
                &mut map,
                Value::from("normal"),
                super::vector(host, info.outward_normal()),
            );
            map_insert(&mut map, Value::from("x"), super::vector(host, x_axis));
            surface_value(host, map, "Plane", "PLANE")
        }
        SurfaceParams::Cylinder {
            origin,
            x_axis,
            axis,
            radius,
            ..
        } => cylinder_value(host, origin, x_axis, axis, radius),
        SurfaceParams::Cone {
            origin,
            x_axis,
            axis,
            base_radius,
            semi_angle_deg,
            ..
        } => {
            // SMLib stores circular fillets as zero-semi-angle cones (ADR-023):
            // those are cylinders to FeatureScript.
            if semi_angle_deg.abs() < 1e-9 {
                cylinder_value(host, origin, x_axis, axis, base_radius)
            } else {
                // The cone's apex, and a z axis along which the radius grows.
                let half = semi_angle_deg.abs();
                let sign = if semi_angle_deg >= 0.0 { 1.0 } else { -1.0 };
                let slope = half.to_radians().tan();
                let apex = sub(origin, scale(axis, sign * base_radius / slope));
                let z_axis = scale(axis, sign);
                let mut map = Map::new();
                map_insert(
                    &mut map,
                    Value::from("coordSystem"),
                    geom::coord_system_value(host, apex, x_axis, z_axis),
                );
                map_insert(&mut map, Value::from("halfAngle"), angle(host, half));
                surface_value(host, map, "Cone", "CONE")
            }
        }
        SurfaceParams::Sphere {
            center,
            x_axis,
            axis,
            radius,
            ..
        } => {
            let mut map = Map::new();
            map_insert(
                &mut map,
                Value::from("coordSystem"),
                geom::coord_system_value(host, center, x_axis, axis),
            );
            map_insert(&mut map, Value::from("radius"), quantity_i(host, radius, 1));
            surface_value(host, map, "Sphere", "SPHERE")
        }
        SurfaceParams::Torus {
            center,
            x_axis,
            axis,
            major_radius,
            minor_radius,
            ..
        } => {
            let mut map = Map::new();
            map_insert(
                &mut map,
                Value::from("coordSystem"),
                geom::coord_system_value(host, center, x_axis, axis),
            );
            map_insert(
                &mut map,
                Value::from("radius"),
                quantity_i(host, major_radius, 1),
            );
            map_insert(
                &mut map,
                Value::from("minorRadius"),
                quantity_i(host, minor_radius, 1),
            );
            surface_value(host, map, "Torus", "TORUS")
        }
        SurfaceParams::Freeform { .. } => {
            // Free-form: the full definition comes from the shim.
            let def = match eval_brep(context, body, |brep| brep.surface_definition(raw)) {
                Ok(def) => def,
                Err(result) => return result,
            };
            match def.kind {
                SurfaceKind::BSpline if !boolean_field(arg, "returnBSplinesAsOther", false) => {
                    bspline_surface_value(host, &def)
                }
                SurfaceKind::BSpline => other_surface_value(host, "SPLINE"),
                SurfaceKind::Extruded => other_surface_value(host, "EXTRUDED"),
                SurfaceKind::Revolved => other_surface_value(host, "REVOLVED"),
                _ => other_surface_value(host, "OTHER"),
            }
        }
    };
    BuiltinResult::Value(value)
}

/// A typed `Cylinder` surface definition.
fn cylinder_value(
    host: &mut dyn Host,
    origin: [f64; 3],
    x_axis: [f64; 3],
    axis: [f64; 3],
    radius: f64,
) -> Value {
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("coordSystem"),
        geom::coord_system_value(host, origin, x_axis, axis),
    );
    map_insert(&mut map, Value::from("radius"), quantity_i(host, radius, 1));
    surface_value(host, map, "Cylinder", "CYLINDER")
}

/// A typed `BSplineSurface` value for a spline surface definition.
fn bspline_surface_value(host: &mut dyn Host, def: &smlib::SurfaceDef) -> Value {
    let v_count = usize::try_from(def.v_count).unwrap_or(usize::MAX).max(1);
    let rows: Vec<Value> = def
        .control_points
        .chunks(v_count)
        .map(|row| {
            Value::array(
                row.iter()
                    .map(|point| super::length_vector_of(host, *point))
                    .collect(),
            )
        })
        .collect();
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("uDegree"),
        Value::from(f64::from(def.u_degree)),
    );
    map_insert(
        &mut map,
        Value::from("vDegree"),
        Value::from(f64::from(def.v_degree)),
    );
    map_insert(
        &mut map,
        Value::from("isRational"),
        Value::Bool(def.is_rational),
    );
    map_insert(
        &mut map,
        Value::from("isUPeriodic"),
        Value::Bool(def.is_u_periodic),
    );
    map_insert(
        &mut map,
        Value::from("isVPeriodic"),
        Value::Bool(def.is_v_periodic),
    );
    map_insert(
        &mut map,
        Value::from("controlPoints"),
        typed(host, Value::array(rows), "ControlPointMatrix"),
    );
    if let Some(weights) = &def.weights {
        let weight_rows: Vec<Value> = weights
            .chunks(v_count)
            .map(|row| Value::array(row.iter().map(|weight| Value::from(*weight)).collect()))
            .collect();
        map_insert(
            &mut map,
            Value::from("weights"),
            typed(host, Value::array(weight_rows), "Matrix"),
        );
    }
    for (key, knots) in [("uKnots", &def.u_knots), ("vKnots", &def.v_knots)] {
        map_insert(
            &mut map,
            Value::from(key),
            typed(
                host,
                Value::array(knots.iter().map(|knot| Value::from(*knot)).collect()),
                "KnotArray",
            ),
        );
    }
    surface_value(host, map, "BSplineSurface", "SPLINE")
}

/// `@evFaceTangentPlanes(context, { "face", "parameters" })`: a tangent
/// `Plane` at each normalized parameter-space position.
pub(super) fn face_tangent_planes(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "face") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = face_raw(context, entity) else {
        return thrown("evFaceTangentPlanes: the first resolved entity was not a face");
    };
    let Some(items) = arg
        .get(&Value::from("parameters"))
        .and_then(|value| value.as_array().cloned())
    else {
        return thrown("`parameters` must be an array of 2d vectors");
    };
    let mut uvs = Vec::with_capacity(items.len());
    for item in items.iter() {
        let Some(uv) = vector2(item) else {
            return thrown("`parameters` must be 2d vectors");
        };
        uvs.push(uv);
    }
    let outside_undefined = boolean_field(arg, "returnUndefinedOutsideFace", false);
    let samples = match eval_brep(context, body, |brep| brep.face_eval(raw, &uvs)) {
        Ok(samples) => samples,
        Err(result) => return result,
    };
    let mut planes = Vec::with_capacity(samples.len());
    for (uv, sample) in uvs.iter().zip(samples.iter()) {
        if outside_undefined {
            let region = match eval_brep(context, body, |brep| brep.face_classify(raw, *uv)) {
                Ok(region) => region,
                Err(result) => return result,
            };
            if region == smlib::FaceRegion::Outside {
                planes.push(Value::Undefined);
                continue;
            }
        }
        planes.push(geom::plane_value(
            host,
            sample.point,
            sample.normal,
            sample.xdir,
        ));
    }
    BuiltinResult::Value(Value::array(planes))
}

/// `@evFaceTangentPlanesAtEdge(context, { "edge", "face", "parameters" })`: a
/// tangent `Plane` on `face` at each position along `edge`, its x direction
/// along the edge's tangent.
pub(super) fn face_tangent_planes_at_edge(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let face_entity = match first_entity(kernel, context, arg, "face") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, face)) = face_raw(context, face_entity) else {
        return thrown("evFaceTangentPlanesAtEdge: the first `face` entity was not a face");
    };
    let edge_entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let edge_raw = match edge_entity.tag() {
        Some((EntityKind::Edge, _)) if edge_entity.body() == body => {
            first_raw(context, edge_entity)
        }
        _ => None,
    };
    let Some(edge) = edge_raw else {
        return thrown("evFaceTangentPlanesAtEdge: the edge is not adjacent to the face");
    };
    let Some(items) = arg
        .get(&Value::from("parameters"))
        .and_then(|value| value.as_array().cloned())
    else {
        return thrown("`parameters` must be an array of numbers");
    };
    let mut params = Vec::with_capacity(items.len());
    for item in items.iter() {
        let Some(value) = item.as_number() else {
            return thrown("`parameters` must be numbers");
        };
        if !(0.0..=1.0).contains(&value) {
            return thrown("`parameters` must be in the range 0..1");
        }
        params.push(value);
    }
    let arc = boolean_field(arg, "arcLengthParameterization", true);
    let orient = boolean_field(arg, "usingFaceOrientation", false).then_some(face);
    let samples = match eval_brep(context, body, |brep| {
        brep.edge_eval(edge, &params, arc, orient)
    }) {
        Ok(samples) => samples,
        Err(result) => return result,
    };
    let mut planes = Vec::with_capacity(samples.len());
    for sample in &samples {
        let closest = match eval_brep(context, body, |brep| {
            brep.face_closest(face, sample.point, false)
        }) {
            Ok(closest) => closest,
            Err(result) => return result,
        };
        let on_face = match eval_brep(context, body, |brep| brep.face_eval(face, &[closest.uv])) {
            Ok(found) => found,
            Err(result) => return result,
        };
        let Some(tangent_plane) = on_face.first() else {
            return thrown("evFaceTangentPlanesAtEdge: the face could not be evaluated");
        };
        let x = sub(
            sample.tangent,
            scale(
                tangent_plane.normal,
                dot(sample.tangent, tangent_plane.normal),
            ),
        );
        let Some(x) = normalize(x) else {
            return thrown("evFaceTangentPlanesAtEdge: the edge is normal to the face");
        };
        planes.push(geom::plane_value(
            host,
            tangent_plane.point,
            tangent_plane.normal,
            x,
        ));
    }
    BuiltinResult::Value(Value::array(planes))
}

/// `@evFilletRadius(context, { "face" : Query })`: the radius of a constant
/// radius fillet face: a cylinder (or SMLib's zero-semi-angle cone, ADR-023)
/// tangent-continuous with at least two adjacent faces.
pub(super) fn fillet_radius(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "face") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = face_raw(context, entity) else {
        return thrown("evFilletRadius: the first resolved entity was not a face");
    };
    let Some(info) = face_info_of(context, entity) else {
        return thrown("evFilletRadius: the face has no geometry");
    };
    let radius = match info.surface {
        SurfaceParams::Cylinder { radius, .. } => radius,
        SurfaceParams::Cone {
            base_radius,
            semi_angle_deg,
            ..
        } if semi_angle_deg.abs() < 1e-6 => base_radius,
        _ => return thrown("evFilletRadius: the first resolved entity was not a filleted face"),
    };
    // A fillet blends tangentially into at least two neighbours.
    let mut smooth_neighbours = 0_usize;
    let mut seen: Vec<u32> = Vec::new();
    for edge_index in &info.loop_edge_indices {
        let Some(view) = context.topology(body) else {
            return thrown("evFilletRadius: the face has no geometry");
        };
        let Some(edge) = view.of_raw(EntityKind::Edge, *edge_index) else {
            continue;
        };
        let Some(raw_edge) = edge.raw.first().map(|raw| raw.index) else {
            continue;
        };
        let Some(edge_info) = view.snapshot().edges.get(crate::num::widen(raw_edge)) else {
            continue;
        };
        let mid = edge_info.mid_point;
        let adjacent = edge_info.adjacent_faces.clone();
        for other in adjacent {
            if other == raw || seen.contains(&other) {
                continue;
            }
            match smooth_across(context, body, raw, other, mid) {
                Ok(true) => {
                    seen.push(other);
                    smooth_neighbours = smooth_neighbours.saturating_add(1);
                }
                Ok(false) => seen.push(other),
                Err(result) => return result,
            }
        }
    }
    if smooth_neighbours < 2 {
        return thrown("evFilletRadius: the first resolved entity was not a filleted face");
    }
    BuiltinResult::Value(quantity_i(host, radius, 1))
}

/// One face of an offset family: its tag, frame and offset coordinate
/// (plane: position along the normal; cylinder/sphere: radius).
#[derive(Debug, Clone, Copy)]
struct OffsetFace {
    tag: crate::naming::EntityTag,
    origin: [f64; 3],
    direction: [f64; 3],
    coordinate: f64,
}

/// A canonical direction: surfaces that face either way are one family.
fn canonical(direction: [f64; 3]) -> [f64; 3] {
    if direction[2] < 0.0
        || (direction[2].abs() <= 1e-12 && direction[1] < 0.0)
        || (direction[2].abs() <= 1e-12 && direction[1].abs() <= 1e-12 && direction[0] < 0.0)
    {
        scale(direction, -1.0)
    } else {
        direction
    }
}

/// `@evOffsetDetection(context, { "bodies" : Query })`: groups of paired
/// faces whose surfaces are parallel planes a constant distance apart, or
/// concentric cylinders or spheres, within `offsetTolerance` (default 1 mm).
pub(super) fn offset_detection(
    kernel: &CadKernel,
    args: &[Value],
    _host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let found = match entities(kernel, context, arg, "bodies") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let tolerance = geom::length_field(arg, "offsetTolerance").unwrap_or(1e-3);
    let mut bodies: Vec<BodyId> = Vec::new();
    for entity in found {
        let body = entity.body();
        if !bodies.contains(&body) {
            bodies.push(body);
        }
    }
    let mut groups: Vec<Value> = Vec::new();
    for body in bodies {
        let Some(view) = context.topology(body) else {
            continue;
        };
        let mut planes: Vec<OffsetFace> = Vec::new();
        let mut rounds: Vec<OffsetFace> = Vec::new();
        for face in view.faces() {
            let Some(raw) = face.raw.first().map(|raw| raw.index) else {
                continue;
            };
            let Some(info) = view.snapshot().faces.get(crate::num::widen(raw)) else {
                continue;
            };
            match info.surface {
                SurfaceParams::Plane { origin, normal, .. } => {
                    let Some(direction) = normalize(normal) else {
                        continue;
                    };
                    let direction = canonical(direction);
                    planes.push(OffsetFace {
                        tag: face.tag,
                        origin,
                        coordinate: dot(origin, direction),
                        direction,
                    });
                }
                SurfaceParams::Cylinder {
                    origin,
                    axis,
                    radius,
                    ..
                } => {
                    let Some(direction) = normalize(axis) else {
                        continue;
                    };
                    rounds.push(OffsetFace {
                        tag: face.tag,
                        origin,
                        coordinate: radius,
                        direction: canonical(direction),
                    });
                }
                SurfaceParams::Sphere { center, radius, .. } => rounds.push(OffsetFace {
                    tag: face.tag,
                    origin: center,
                    coordinate: radius,
                    direction: [0.0, 0.0, 0.0],
                }),
                _ => {}
            }
        }
        let mut plane_pairs: Vec<(OffsetFace, OffsetFace, f64)> = Vec::new();
        for (i, a) in planes.iter().enumerate() {
            for b in planes.iter().skip(i.saturating_add(1)) {
                if dot(a.direction, b.direction) < 1.0 - 1e-9 {
                    continue;
                }
                let gap = (a.coordinate - b.coordinate).abs();
                if gap > 1e-9 && gap <= tolerance {
                    plane_pairs.push((*a, *b, gap));
                }
            }
        }
        let mut round_pairs: Vec<(OffsetFace, OffsetFace, f64)> = Vec::new();
        for (i, a) in rounds.iter().enumerate() {
            for b in rounds.iter().skip(i.saturating_add(1)) {
                let spherical =
                    dot(a.direction, a.direction) == 0.0 || dot(b.direction, b.direction) == 0.0;
                let coaxial = if spherical {
                    geom::distance(a.origin, b.origin) <= 1e-9
                } else {
                    dot(a.direction, b.direction) >= 1.0 - 1e-9
                        && geom::distance(
                            a.origin,
                            add(
                                b.origin,
                                scale(b.direction, dot(sub(a.origin, b.origin), b.direction)),
                            ),
                        ) <= 1e-9
                };
                if !coaxial {
                    continue;
                }
                let gap = (a.coordinate - b.coordinate).abs();
                if gap > 1e-9 && gap <= tolerance {
                    round_pairs.push((*a, *b, gap));
                }
            }
        }
        for pairs in [plane_pairs, round_pairs] {
            if pairs.is_empty() {
                continue;
            }
            let mut low = f64::INFINITY;
            let mut high = f64::NEG_INFINITY;
            let mut side0: Vec<Value> = Vec::new();
            let mut side1: Vec<Value> = Vec::new();
            for (a, b, gap) in pairs {
                low = low.min(gap);
                high = high.max(gap);
                side0.push(Value::from(transient_id(
                    context,
                    EntityRef::Entity {
                        body,
                        kind: EntityKind::Face,
                        tag: a.tag,
                    },
                )));
                side1.push(Value::from(transient_id(
                    context,
                    EntityRef::Entity {
                        body,
                        kind: EntityKind::Face,
                        tag: b.tag,
                    },
                )));
            }
            let mut map = Map::new();
            map_insert(&mut map, Value::from("side0"), Value::array(side0));
            map_insert(&mut map, Value::from("side1"), Value::array(side1));
            map_insert(&mut map, Value::from("offsetLow"), Value::from(low));
            map_insert(&mut map, Value::from("offsetHigh"), Value::from(high));
            groups.push(Value::map(map));
        }
    }
    BuiltinResult::Value(Value::array(groups))
}
