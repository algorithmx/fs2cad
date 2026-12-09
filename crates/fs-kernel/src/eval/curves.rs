//! Curve evaluators: `@evLength`, `@evLine`, `@evAxis`, `@evEdgeTangentLines`,
//! `@evCurveDefinition`, `@evEdgeCurvatures`, `@evPlanarEdge` and
//! `@evEdgeConvexity`.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};
use smlib::{CurveKind, SurfaceParams};

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::EntityKind;
use crate::CadKernel;

use super::geom::{self, add, cross, dot, jacobi_eigen, normalize, perpendicular, scale, sub};
use super::{
    arguments, edge_info_of, entities, eval_brep, face_info_of, first_raw, quantity_i, thrown,
    typed,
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

/// The first raw SMLib edge behind an entity, when it is an edge.
fn edge_raw(context: &CadContext, entity: EntityRef) -> Option<(BodyId, u32)> {
    match entity.tag() {
        Some((EntityKind::Edge, _)) => first_raw(context, entity).map(|raw| (entity.body(), raw)),
        _ => None,
    }
}

/// The `parameters` array of an evaluator's argument: numbers in `[0, 1]`.
fn parameters(arg: &Value) -> Result<Vec<f64>, BuiltinResult> {
    let Some(items) = arg
        .get(&Value::from("parameters"))
        .and_then(|v| v.as_array().cloned())
    else {
        return Err(thrown("`parameters` must be an array of numbers"));
    };
    let mut out = Vec::with_capacity(items.len());
    for item in items.iter() {
        let Some(value) = item.as_number() else {
            return Err(thrown("`parameters` must be numbers"));
        };
        if !(0.0..=1.0).contains(&value) {
            return Err(thrown("`parameters` must be in the range 0..1"));
        }
        out.push(value);
    }
    Ok(out)
}

/// The optional adjacent `face` argument of the edge evaluators: the raw
/// index of its first face, which must live in the edge's body.
fn face_argument(
    kernel: &CadKernel,
    context: &CadContext,
    arg: &Value,
    body: BodyId,
) -> Result<Option<u32>, BuiltinResult> {
    let Some(value) = arg.get(&Value::from("face")) else {
        return Ok(None);
    };
    if value.is_undefined() {
        return Ok(None);
    }
    let found = kernel
        .with_resolver(context, |resolver| resolver.resolve(&value))
        .map_err(BuiltinResult::Fail)?;
    let Some(face) = found.first() else {
        return Err(thrown("`face` resolves to nothing"));
    };
    if face.body() != body || !matches!(face.tag(), Some((EntityKind::Face, _))) {
        return Err(thrown("`face` must be a face of the edge's body"));
    }
    Ok(first_raw(context, *face))
}

/// `@evLength(context, { "edges" : Query })`: the total length of the edges
/// among the entities (and of the edges of any wire body), in metres.
pub(super) fn length_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let found = match entities(kernel, context, arg, "edges") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let mut total = 0.0;
    for entity in found {
        match entity.tag() {
            Some((EntityKind::Edge, _)) => {
                if let Some(info) = edge_info_of(context, entity) {
                    total += info.length;
                }
            }
            None => {
                // A wire body's length is the length of its edges.
                if let Some(view) = context.topology(entity.body()) {
                    for edge in view.edges() {
                        for raw in &edge.raw {
                            if let Some(info) =
                                view.snapshot().edges.get(crate::num::widen(raw.index))
                            {
                                total += info.length;
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }
    BuiltinResult::Value(quantity_i(host, total, 1))
}

/// `@evLine(context, { "edge" : Query })`: the `Line` of a linear edge.
pub(super) fn line_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evLine: the first resolved entity was not an edge");
    };
    let def = match eval_brep(context, body, |brep| brep.curve_definition(raw)) {
        Ok(def) => def,
        Err(result) => return result,
    };
    if def.kind != CurveKind::Line {
        return thrown("evLine: the first resolved entity was not a line");
    }
    BuiltinResult::Value(geom::line_value(host, def.origin, def.x_axis))
}

/// `@evAxis(context, { "axis" : Query })`: the axis `Line` of the first
/// entity: a line, a circle, or a cylindrical, conical, spherical, toroidal
/// or revolved face.
pub(super) fn axis_of(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "axis") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let axis = match entity.tag() {
        Some((EntityKind::Edge, _)) => {
            let Some((body, raw)) = edge_raw(context, entity) else {
                return thrown("evAxis: the edge has no geometry");
            };
            match eval_brep(context, body, |brep| brep.curve_definition(raw)) {
                Ok(def) if def.kind == CurveKind::Line => Some((def.origin, def.x_axis)),
                Ok(def) if matches!(def.kind, CurveKind::Circle | CurveKind::Ellipse) => {
                    Some((def.origin, def.normal))
                }
                Ok(_) => None,
                Err(result) => return result,
            }
        }
        Some((EntityKind::Face, _)) => match face_info_of(context, entity).map(|info| info.surface)
        {
            Some(SurfaceParams::Cylinder {
                origin,
                axis: direction,
                ..
            })
            | Some(SurfaceParams::Cone {
                origin,
                axis: direction,
                ..
            }) => Some((origin, direction)),
            Some(SurfaceParams::Sphere {
                center,
                axis: direction,
                ..
            })
            | Some(SurfaceParams::Torus {
                center,
                axis: direction,
                ..
            }) => Some((center, direction)),
            Some(_) => {
                // A revolved face: its axis comes from the surface definition.
                let Some((body, raw)) = first_raw(context, entity).map(|raw| (entity.body(), raw))
                else {
                    return thrown("evAxis: the face has no geometry");
                };
                match eval_brep(context, body, |brep| brep.surface_definition(raw)) {
                    Ok(def) if def.kind == smlib::SurfaceKind::Revolved => {
                        Some((def.axis_origin, def.axis_direction))
                    }
                    Ok(_) => None,
                    Err(result) => return result,
                }
            }
            None => None,
        },
        Some((EntityKind::Vertex, _)) | None => None,
    };
    match axis.and_then(|(origin, direction)| normalize(direction).map(|d| (origin, d))) {
        Some((origin, direction)) => {
            BuiltinResult::Value(geom::line_value(host, origin, direction))
        }
        None => thrown("evAxis: the first resolved entity has no axis"),
    }
}

/// `@evEdgeTangentLines(context, { "edge", "parameters", ... })`: a tangent
/// `Line` at each normalized parameter.
pub(super) fn edge_tangent_lines(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evEdgeTangentLines: the first resolved entity was not an edge");
    };
    let params = match parameters(arg) {
        Ok(params) => params,
        Err(result) => return result,
    };
    let arc = geom::boolean_field(arg, "arcLengthParameterization", true);
    let face = match face_argument(kernel, context, arg, body) {
        Ok(face) => face,
        Err(result) => return result,
    };
    let samples = match eval_brep(context, body, |brep| {
        brep.edge_eval(raw, &params, arc, face)
    }) {
        Ok(samples) => samples,
        Err(result) => return result,
    };
    BuiltinResult::Value(Value::array(
        samples
            .iter()
            .map(|sample| geom::line_value(host, sample.point, sample.tangent))
            .collect(),
    ))
}

/// A `KnotArray`-typed value: the array of knots.
fn knot_array(host: &mut dyn Host, knots: &[f64]) -> Value {
    typed(
        host,
        Value::array(knots.iter().map(|knot| Value::from(*knot)).collect()),
        "KnotArray",
    )
}

/// A `BSplineCurve` value for a spline curve definition.
fn bspline_curve_value(host: &mut dyn Host, def: &smlib::CurveDef) -> Value {
    let control_points: Vec<Value> = def
        .control_points
        .iter()
        .map(|point| super::length_vector_of(host, *point))
        .collect();
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("degree"),
        Value::from(f64::from(def.degree)),
    );
    map_insert(&mut map, Value::from("dimension"), Value::from(3.0));
    map_insert(
        &mut map,
        Value::from("isRational"),
        Value::Bool(def.is_rational),
    );
    map_insert(
        &mut map,
        Value::from("isPeriodic"),
        Value::Bool(def.is_periodic),
    );
    map_insert(
        &mut map,
        Value::from("controlPoints"),
        Value::array(control_points),
    );
    if let Some(weights) = &def.weights {
        map_insert(
            &mut map,
            Value::from("weights"),
            Value::array(weights.iter().map(|weight| Value::from(*weight)).collect()),
        );
    }
    map_insert(&mut map, Value::from("knots"), knot_array(host, &def.knots));
    typed(host, Value::map(map), "BSplineCurve")
}

/// `@evCurveDefinition(context, { "edge" : Query })`: a `Line`, `Circle`,
/// `Ellipse` or `BSplineCurve` for the first edge, or an unspecified map for
/// any other curve.
pub(super) fn curve_definition(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evCurveDefinition: the first resolved entity was not an edge");
    };
    let def = match eval_brep(context, body, |brep| brep.curve_definition(raw)) {
        Ok(def) => def,
        Err(result) => return result,
    };
    let value = match def.kind {
        CurveKind::Line => geom::line_value(host, def.origin, def.x_axis),
        CurveKind::Circle => {
            let csys = geom::coord_system_value(host, def.origin, def.x_axis, def.normal);
            let mut map = Map::new();
            map_insert(&mut map, Value::from("coordSystem"), csys);
            map_insert(
                &mut map,
                Value::from("radius"),
                quantity_i(host, def.radius, 1),
            );
            typed(host, Value::map(map), "Circle")
        }
        CurveKind::Ellipse => {
            // The major radius lies along the x axis of the coordinate system.
            let (x_axis, major, minor) = if def.radius >= def.radius2 {
                (def.x_axis, def.radius, def.radius2)
            } else {
                (def.y_axis, def.radius2, def.radius)
            };
            let csys = geom::coord_system_value(host, def.origin, x_axis, def.normal);
            let mut map = Map::new();
            map_insert(&mut map, Value::from("coordSystem"), csys);
            map_insert(
                &mut map,
                Value::from("majorRadius"),
                quantity_i(host, major, 1),
            );
            map_insert(
                &mut map,
                Value::from("minorRadius"),
                quantity_i(host, minor, 1),
            );
            typed(host, Value::map(map), "Ellipse")
        }
        CurveKind::BSpline if !geom::boolean_field(arg, "returnBSplinesAsOther", false) => {
            bspline_curve_value(host, &def)
        }
        _ => Value::map(Map::new()),
    };
    BuiltinResult::Value(value)
}

/// `@evEdgeCurvatures(context, { "edge", "parameters", ... })`: a Frenet
/// frame and curvature at each normalized parameter.
pub(super) fn edge_curvatures(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evEdgeCurvatures: the first resolved entity was not an edge");
    };
    let params = match parameters(arg) {
        Ok(params) => params,
        Err(result) => return result,
    };
    let arc = geom::boolean_field(arg, "arcLengthParameterization", true);
    let face = match face_argument(kernel, context, arg, body) {
        Ok(face) => face,
        Err(result) => return result,
    };
    let frames = match eval_brep(context, body, |brep| {
        brep.edge_frames(raw, &params, arc, face)
    }) {
        Ok(frames) => frames,
        Err(result) => return result,
    };
    BuiltinResult::Value(Value::array(
        frames
            .iter()
            .map(|frame| {
                let mut map = Map::new();
                map_insert(
                    &mut map,
                    Value::from("frame"),
                    geom::coord_system_value(host, frame.point, frame.normal, frame.tangent),
                );
                map_insert(
                    &mut map,
                    Value::from("curvature"),
                    quantity_i(host, frame.curvature, -1),
                );
                Value::map(map)
            })
            .collect(),
    ))
}

/// `@evPlanarEdge(context, { "edge" : Query })`: a plane containing the first
/// edge, when it lies in one.
pub(super) fn planar_edge(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evPlanarEdge: the first resolved entity was not an edge");
    };
    let def = match eval_brep(context, body, |brep| brep.curve_definition(raw)) {
        Ok(def) => def,
        Err(result) => return result,
    };
    match def.kind {
        CurveKind::Circle | CurveKind::Ellipse => {
            BuiltinResult::Value(geom::plane_value(host, def.origin, def.normal, def.x_axis))
        }
        CurveKind::Line => {
            thrown("evPlanarEdge: a line lies in infinitely many planes; none is singled out")
        }
        _ => {
            // A free-form edge: fit a plane through samples and measure the
            // worst deviation from it.
            let params: Vec<f64> = (0..=32u32).map(|i| f64::from(i) / 32.0).collect();
            let samples = match eval_brep(context, body, |brep| {
                brep.edge_eval(raw, &params, false, None)
            }) {
                Ok(samples) => samples,
                Err(result) => return result,
            };
            if samples.is_empty() {
                return thrown("evPlanarEdge: the edge could not be evaluated");
            }
            let n = crate::num::to_f64(samples.len());
            let mut centroid = [0.0; 3];
            for sample in &samples {
                centroid = geom::add(centroid, sample.point);
            }
            centroid = scale(centroid, 1.0 / n);
            let mut covariance = [0.0; 6];
            for sample in &samples {
                let d = sub(sample.point, centroid);
                covariance[0] += d[0] * d[0];
                covariance[1] += d[1] * d[1];
                covariance[2] += d[2] * d[2];
                covariance[3] += d[1] * d[2];
                covariance[4] += d[2] * d[0];
                covariance[5] += d[0] * d[1];
            }
            let (values, vectors) = jacobi_eigen(covariance);
            let normal = vectors[2];
            let spread = values[0].max(1e-30).sqrt();
            let worst = samples
                .iter()
                .map(|sample| dot(sub(sample.point, centroid), normal).abs())
                .fold(0.0_f64, f64::max);
            if worst > 1e-7_f64.max(1e-7 * spread) {
                return thrown("evPlanarEdge: the first resolved entity was not a planar edge");
            }
            BuiltinResult::Value(geom::plane_value(
                host,
                centroid,
                normal,
                perpendicular(normal),
            ))
        }
    }
}

/// `@evEdgeConvexity(context, { "edge" : Query })`: `CONVEX`, `CONCAVE`,
/// `SMOOTH` or `VARIABLE` for the first edge, from the dihedral angle its two
/// adjacent faces make, sampled along the edge.
pub(super) fn edge_convexity(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let entity = match first_entity(kernel, context, arg, "edge") {
        Ok(entity) => entity,
        Err(result) => return result,
    };
    let Some((body, raw)) = edge_raw(context, entity) else {
        return thrown("evEdgeConvexity: the first resolved entity was not an edge");
    };
    let Some(info) = edge_info_of(context, entity) else {
        return thrown("evEdgeConvexity: the edge has no geometry");
    };
    let mut adjacent = info.adjacent_faces.clone();
    adjacent.sort_unstable();
    adjacent.dedup();
    let Ok([face_a, face_b]) = <[u32; 2]>::try_from(adjacent.as_slice()) else {
        return thrown(format!(
            "evEdgeConvexity: the edge has {} adjacent faces, not two",
            adjacent.len()
        ));
    };
    let params = [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875];
    // The tangent oriented so that walking it with `face_a`'s outward normal
    // up keeps `face_a` on the left: `cross(n_a, t)` must point into the
    // face. Which way that is, is probed on the face itself: a step from the
    // edge that stays on `face_a` points into it. The edge is convex exactly
    // when cross(n_a, n_b) points along that tangent.
    let samples = match eval_brep(context, body, |brep| {
        brep.edge_eval(raw, &params, false, None)
    }) {
        Ok(samples) => samples,
        Err(result) => return result,
    };
    let mut convex = 0_usize;
    let mut concave = 0_usize;
    let mut smooth = 0_usize;
    let mut measured = 0_usize;
    for sample in &samples {
        let n_a = match eval_brep(context, body, |brep| {
            brep.face_normal_at(face_a, sample.point)
        }) {
            Ok(normal) => normal,
            Err(result) => return result,
        };
        let n_b = match eval_brep(context, body, |brep| {
            brep.face_normal_at(face_b, sample.point)
        }) {
            Ok(normal) => normal,
            Err(result) => return result,
        };
        // In-plane directions of `face_a` at the edge point.
        let on_face = match eval_brep(context, body, |brep| {
            brep.face_closest(face_a, sample.point, false)
        }) {
            Ok(closest) => closest,
            Err(result) => return result,
        };
        let frame = match eval_brep(context, body, |brep| brep.face_eval(face_a, &[on_face.uv])) {
            Ok(found) => found,
            Err(result) => return result,
        };
        let Some(frame) = frame.first() else {
            continue;
        };
        let xdir = frame.xdir;
        let ydir = cross(n_a, xdir);
        // Wide enough to clear SMLib's boundary classification zone.
        let step = 1e-4_f64.max(1e-3 * info.length);
        let mut into_face: Option<[f64; 3]> = None;
        for direction in [
            xdir,
            scale(xdir, -1.0),
            ydir,
            scale(ydir, -1.0),
            normalize(add(xdir, ydir)).unwrap_or(xdir),
            normalize(sub(xdir, ydir)).unwrap_or(xdir),
            normalize(sub(ydir, xdir)).unwrap_or(ydir),
            normalize(scale(add(xdir, ydir), -1.0)).unwrap_or(ydir),
        ] {
            let probe = add(sample.point, scale(direction, step));
            let probe_uv = match eval_brep(context, body, |brep| {
                brep.face_closest(face_a, probe, false)
            }) {
                Ok(closest) => closest.uv,
                Err(result) => return result,
            };
            let region = match eval_brep(context, body, |brep| brep.face_classify(face_a, probe_uv))
            {
                Ok(region) => region,
                Err(result) => return result,
            };
            if region == smlib::FaceRegion::Inside {
                into_face = Some(direction);
                break;
            }
        }
        let Some(into_face) = into_face else {
            continue;
        };
        measured = measured.saturating_add(1);
        let mut tangent = sample.tangent;
        if dot(cross(n_a, tangent), into_face) < 0.0 {
            tangent = scale(tangent, -1.0);
        }
        let sign = dot(cross(n_a, n_b), tangent);
        if sign.abs() <= 1e-6 {
            smooth = smooth.saturating_add(1);
        } else if sign > 0.0 {
            convex = convex.saturating_add(1);
        } else {
            concave = concave.saturating_add(1);
        }
    }
    if measured == 0 {
        return thrown("evEdgeConvexity: the edge's faces could not be probed");
    }
    let total = measured;
    let name = if smooth == total {
        "SMOOTH"
    } else if convex == total {
        "CONVEX"
    } else if concave == total {
        "CONCAVE"
    } else {
        "VARIABLE"
    };
    let value = host
        .enum_member("EdgeConvexityType", name)
        .unwrap_or_else(|_| Value::from(name));
    BuiltinResult::Value(value)
}

/// Used by `surfaces.rs`: the frame of the plane of a face of a body, with
/// the outward normal, or `None` for a non-planar face.
pub(super) fn planar_face_frame(
    context: &CadContext,
    entity: EntityRef,
) -> Option<crate::context::PlaneFrame> {
    let info = face_info_of(context, entity)?;
    match info.surface {
        SurfaceParams::Plane { origin, x_axis, .. } => Some(crate::context::PlaneFrame {
            origin,
            normal: info.outward_normal(),
            x_axis,
        }),
        // A planar free-form surface: use its reference frame.
        SurfaceParams::Freeform { point, normal, .. } if info.is_planar => {
            Some(crate::context::PlaneFrame {
                origin: point,
                normal,
                x_axis: perpendicular(normal),
            })
        }
        _ => None,
    }
}

/// The outward unit normal of a face at its surface point nearest `point`.
pub(super) fn face_normal_near(
    context: &CadContext,
    body: BodyId,
    raw_face: u32,
    point: [f64; 3],
) -> Result<[f64; 3], BuiltinResult> {
    eval_brep(context, body, |brep| brep.face_normal_at(raw_face, point))
}

/// `cross(a, b)` re-exported for `surfaces.rs`' convexity of fillets.
pub(super) fn smooth_across(
    context: &CadContext,
    body: BodyId,
    face_a: u32,
    face_b: u32,
    point: [f64; 3],
) -> Result<bool, BuiltinResult> {
    let n_a = face_normal_near(context, body, face_a, point)?;
    let n_b = face_normal_near(context, body, face_b, point)?;
    Ok(dot(n_a, n_b) > 1.0 - 1e-6)
}
