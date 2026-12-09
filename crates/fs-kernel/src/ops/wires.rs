//! The wire-body operations: `@opFitSpline`, `@opHelix` and
//! `@opExtractWires`. Each adds `BodyKind::Wire` bodies whose edges SMLib
//! holds like any other body's, so queries, transforms and deletes treat
//! them like any other geometry.

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use smlib::SmBrep;

use crate::context::{BodyOptions, EntityRef, NewBody};
use crate::naming::EntityKind;
use crate::{direction, length_m, length_vector_m, CadKernel};

use super::{add_scaled, cross, dot, sm_failed, sub, unit, Operation};

/// `@opFitSpline(context, id, { "points" : [Vector; ..], ... })`: a 3D cubic
/// spline through the points, as a wire body. `parameters` and the end
/// derivatives go to the fit; a spline whose first and last points coincide
/// is closed.
pub fn fit_spline(_kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    for key in [
        "start2ndDerivative",
        "end2ndDerivative",
        "derivatives",
        "arcLengthParameterization",
    ] {
        if operation.given(key) {
            return operation.unimplemented(format!("with `{key}`"));
        }
    }
    let Some(points) = operation.member("points").and_then(|value| {
        value
            .as_array()
            .map(|items| items.iter().filter_map(length_vector_m).collect::<Vec<_>>())
    }) else {
        return BuiltinResult::Error("`points` must be an array of 3D vectors of lengths".into());
    };
    if points.len() < 2 {
        return BuiltinResult::Error("`points` must hold at least two 3D points".into());
    }
    let parameters = match operation.member("parameters") {
        None => None,
        Some(value) => {
            let Some(items) = value.as_array() else {
                return BuiltinResult::Error("`parameters` must be an array of numbers".into());
            };
            let parsed: Option<Vec<f64>> = items.iter().map(Value::as_number).collect();
            let Some(parsed) = parsed else {
                return BuiltinResult::Error("`parameters` must be an array of numbers".into());
            };
            if parsed.len() != points.len() {
                return BuiltinResult::Error("`parameters` must have one entry per point".into());
            }
            Some(parsed)
        }
    };
    let derivative = |key: &str| -> Result<Option<[f64; 3]>, BuiltinResult> {
        match operation.member(key) {
            None => Ok(None),
            Some(value) => length_vector_m(&value).map(Some).ok_or_else(|| {
                BuiltinResult::Error(format!("`{key}` must be a 3D vector of lengths"))
            }),
        }
    };
    let (start, end) = match (derivative("startDerivative"), derivative("endDerivative")) {
        (Ok(start), Ok(end)) => (start, end),
        (Err(result), _) | (_, Err(result)) => return result,
    };
    let spline = SmBrep::wire_spline(&points, parameters.as_deref(), start, end);
    let spline = match spline {
        Ok(spline) => spline,
        Err(error) => return sm_failed("fit the spline", error),
    };
    match operation.context.add_body_with(
        operation.id.clone(),
        BodyOptions::default(),
        NewBody::Brep(spline),
    ) {
        Ok(_) => BuiltinResult::Value(Value::Undefined),
        Err(error) => sm_failed("keep the spline", error),
    }
}

/// `@opHelix(context, id, definition)`: a helical — or, with `spiralPitch`,
/// spiral — wire body, as `geomOperations.fs` documents it.
pub fn helix(_kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let axis = operation
        .member("direction")
        .and_then(|value| direction(&value))
        .and_then(unit);
    let Some(axis) = axis else {
        return BuiltinResult::Error("`direction` must be a 3D vector".into());
    };
    let (Some(axis_start), Some(start_point)) = (
        operation
            .member("axisStart")
            .and_then(|v| length_vector_m(&v)),
        operation
            .member("startPoint")
            .and_then(|v| length_vector_m(&v)),
    ) else {
        return BuiltinResult::Error(
            "`axisStart` and `startPoint` must be 3D vectors of lengths".into(),
        );
    };
    let interval = operation.member("interval").and_then(|value| {
        let items = value.as_array()?;
        match items.as_slice() {
            [a, b] => Some([a.as_number()?, b.as_number()?]),
            _ => None,
        }
    });
    let Some([t0, t1]) = interval else {
        return BuiltinResult::Error("`interval` must be two numbers of revolutions".into());
    };
    let turns = t1 - t0;
    if !turns.is_finite() || turns <= 0.0 {
        return BuiltinResult::Error(
            "`interval` must span a positive number of revolutions".into(),
        );
    }
    let pitch = operation.member("helicalPitch").and_then(|v| length_m(&v));
    let Some(pitch) = pitch else {
        return BuiltinResult::Error("`helicalPitch` must be a length".into());
    };
    let spiral = operation
        .member("spiralPitch")
        .and_then(|v| length_m(&v))
        .unwrap_or(0.0);
    let clockwise = operation.flag("clockwise", false);

    // The radius and radial direction of the start point.
    let from_axis = sub(start_point, axis_start);
    let radial = {
        let along = dot(from_axis, axis);
        sub(from_axis, axis.map(|x| x * along))
    };
    let radius0 = dot(radial, radial).sqrt();
    if !radius0.is_finite() || radius0 <= 0.0 {
        return BuiltinResult::Error("`startPoint` must be off the axis".into());
    }
    let radial = radial.map(|x| x / radius0);
    let radius_at = |t: f64| radius0 + spiral * t;
    if radius_at(t0) <= 0.0 || radius_at(t1) <= 0.0 {
        return BuiltinResult::Error("the spiral's radius must stay positive".into());
    }
    let height = pitch * turns;
    let wire = if height == 0.0 {
        // A planar Archimedean spiral: SMLib's helix needs a height, so the
        // spiral is sampled finely (64 points a turn) and interpolated.
        let y_dir = cross(axis, radial);
        let wind = if clockwise { 1.0 } else { -1.0 };
        let point_at = |t: f64| {
            let angle = wind * 2.0 * std::f64::consts::PI * t;
            let r = radius_at(t);
            let around = add_scaled(
                radial.map(|x| x * angle.cos()),
                y_dir.map(|y| y * angle.sin()),
                1.0,
            );
            add_scaled(axis_start, around, r)
        };
        let mut points = Vec::new();
        let mut t = t0;
        while t < t1 {
            points.push(point_at(t));
            t += 1.0 / 64.0;
        }
        points.push(point_at(t1));
        match SmBrep::wire_spline(&points, None, None, None) {
            Ok(wire) => wire,
            Err(error) => return sm_failed("build the spiral", error),
        }
    } else {
        // The helix is built along +Z from its base; a negative pitch runs
        // it against `direction`, which also swaps the handedness seen
        // along it.
        let z_dir = if height > 0.0 { axis } else { axis.map(|x| -x) };
        let right_handed = if height > 0.0 { clockwise } else { !clockwise };
        let base = add_scaled(axis_start, axis, t0 * pitch);
        let built = SmBrep::helix_wire(
            [0.0, 0.0, 0.0],
            height.abs(),
            radius_at(t0),
            radius_at(t1),
            turns,
            right_handed,
            1e-6_f64.max(1e-6 * radius_at(t0).abs()),
        );
        let mut wire = match built {
            Ok(wire) => wire,
            Err(error) => return sm_failed("build the helix", error),
        };
        // Map the local frame (+X to the start radius, +Z to `z_dir`) into
        // the world, with the base on the axis at `t0` revolutions.
        let y_dir = cross(z_dir, radial);
        let matrix: [f64; 16] = [
            radial[0], y_dir[0], z_dir[0], base[0], //
            radial[1], y_dir[1], z_dir[1], base[1], //
            radial[2], y_dir[2], z_dir[2], base[2], //
            0.0, 0.0, 0.0, 1.0,
        ];
        if let Err(error) = wire.transform_4x4(&matrix) {
            return sm_failed("place the helix", error);
        }
        wire
    };
    match operation.context.add_body_with(
        operation.id.clone(),
        BodyOptions::default(),
        NewBody::Brep(wire),
    ) {
        Ok(_) => BuiltinResult::Value(Value::Undefined),
        Err(error) => sm_failed("keep the helix", error),
    }
}

/// `@opExtractWires(context, id, { "edges" : Query })`: copy the edges into
/// independent wire bodies, one per group of edges joined at their ends.
pub fn extract_wires(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let entities = match operation.entities(kernel, "edges") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    if entities.is_empty() {
        return BuiltinResult::Error("`edges` resolves to nothing to extract".into());
    }
    // The raw edges of each body, in body order.
    let mut by_body: std::collections::BTreeMap<crate::context::BodyId, Vec<u32>> =
        std::collections::BTreeMap::new();
    for entity in entities {
        let EntityRef::Entity {
            body,
            kind: EntityKind::Edge,
            tag,
        } = entity
        else {
            return operation.unimplemented("extracting something that is not an edge");
        };
        let Some(view) = operation.context.topology(body) else {
            return BuiltinResult::Error(format!("{body} has no topology"));
        };
        let Some(edge) = view.entity(EntityKind::Edge, tag) else {
            return BuiltinResult::Error("the edge is not in the context".into());
        };
        by_body
            .entry(body)
            .or_default()
            .extend(edge.raw.iter().map(|raw| raw.index));
    }
    for (body, mut raw) in by_body {
        raw.sort_unstable();
        raw.dedup();
        let wires = match operation
            .context
            .with_brep(body, |brep| brep.extract_wires(&raw))
        {
            Some(Ok(wires)) => wires,
            Some(Err(error)) => return sm_failed("extract the wires", error),
            None => {
                return BuiltinResult::Error(format!("{body} is not a body"));
            }
        };
        for wire in wires {
            if let Err(error) = operation.context.add_body_with(
                operation.id.clone(),
                BodyOptions::default(),
                NewBody::Brep(wire),
            ) {
                return sm_failed("keep an extracted wire", error);
            }
        }
    }
    BuiltinResult::Value(Value::Undefined)
}
