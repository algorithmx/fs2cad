//! `@evDistance`: the minimum or maximum distance between the geometry on
//! two sides — entities, points, lines or planes — with the attaining points
//! and their parameters, per `evaluate.fs`' `DistanceResult`.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};
use smlib::EvalEntity;

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::EntityKind;
use crate::CadKernel;

use super::geom::{self, add, boolean_field, cross, dot, norm, scale, sub};
use super::{arguments, eval_brep, first_raw, quantity_i, thrown};

/// One piece of geometry on a side of an `evDistance` call.
#[derive(Debug, Clone, Copy)]
enum SideItem {
    Point([f64; 3]),
    Line {
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Plane {
        origin: [f64; 3],
        normal: [f64; 3],
        x_axis: [f64; 3],
    },
    Entity(EntityRef),
}

/// The attaining geometry of one side: its index in the side, the point in
/// world space, and the parameter in the form `evaluate.fs` documents.
#[derive(Debug, Clone, Copy)]
struct Hit {
    index: usize,
    point: [f64; 3],
    parameter: Parameter,
}

#[derive(Debug, Clone, Copy)]
enum Parameter {
    /// Points, vertices and bodies: 0.
    Zero,
    /// Lines: the length along the direction.
    AlongLine(f64),
    /// Planes: the lengths along the plane's x and y axes.
    InPlane([f64; 2]),
    /// Edges: the normalized parameter (arc-length or curve, as asked).
    OnEdge(f64),
    /// Faces: the normalized UV; zeroes for a planar face.
    OnFace([f64; 2]),
}

/// Parse one side: a query, a point, a `Line`, a `Plane`, or an array of
/// points, lines or planes.
fn parse_side(
    kernel: &CadKernel,
    context: &CadContext,
    value: &Value,
    key: &str,
) -> Result<Vec<SideItem>, BuiltinResult> {
    if let Some(items) = value.as_array() {
        // A 3D length vector is a point; any other array is a list.
        if items.len() == 3 {
            if let Some(point) = geom::vector3(value) {
                return Ok(vec![SideItem::Point(point)]);
            }
        }
        let mut out = Vec::new();
        for item in items.iter() {
            out.push(parse_item(item, key)?);
        }
        return Ok(out);
    }
    if value.as_map().is_some() {
        // A `Line` or `Plane` value; any other map is a query.
        if let Some((origin, direction)) = geom::line(value) {
            return Ok(vec![SideItem::Line { origin, direction }]);
        }
        if let Some((origin, normal, x_axis)) = geom::plane(value) {
            return Ok(vec![SideItem::Plane {
                origin,
                normal,
                x_axis,
            }]);
        }
    }
    // A query.
    let found = kernel
        .with_resolver(context, |resolver| resolver.resolve(value))
        .map_err(BuiltinResult::Fail)?;
    Ok(found.into_iter().map(SideItem::Entity).collect())
}

/// One non-query side element: a point, a `Line` or a `Plane`.
fn parse_item(value: &Value, key: &str) -> Result<SideItem, BuiltinResult> {
    if value.as_map().is_some() {
        if let Some((origin, direction)) = geom::line(value) {
            return Ok(SideItem::Line { origin, direction });
        }
        if let Some((origin, normal, x_axis)) = geom::plane(value) {
            return Ok(SideItem::Plane {
                origin,
                normal,
                x_axis,
            });
        }
        return Err(thrown(format!(
            "evDistance: `{key}` must be a query, a point, a Line or a Plane"
        )));
    }
    if let Some(point) = geom::vector3(value) {
        return Ok(SideItem::Point(point));
    }
    Err(thrown(format!(
        "evDistance: `{key}` must be a query, a point, a Line or a Plane"
    )))
}

/// The raw SMLib entity behind an entity, for the distance shim.
fn eval_entity(context: &CadContext, entity: EntityRef) -> Option<EvalEntity> {
    match entity.tag() {
        None => Some(EvalEntity::Body),
        Some((EntityKind::Vertex, _)) => first_raw(context, entity).map(EvalEntity::Vertex),
        Some((EntityKind::Edge, _)) => first_raw(context, entity).map(EvalEntity::Edge),
        Some((EntityKind::Face, _)) => first_raw(context, entity).map(EvalEntity::Face),
    }
}

/// Distance between two analytic (non-entity) items, when both are analytic:
/// the distance and the attaining points.
fn analytic_pair(a: &SideItem, b: &SideItem) -> Option<(f64, [f64; 3], [f64; 3])> {
    match (*a, *b) {
        (SideItem::Point(p), SideItem::Point(q)) => Some((geom::distance(p, q), p, q)),
        (SideItem::Point(p), SideItem::Line { origin, direction })
        | (SideItem::Line { origin, direction }, SideItem::Point(p)) => {
            let foot = add(origin, scale(direction, dot(sub(p, origin), direction)));
            let (pa, pb) = if matches!(a, SideItem::Point(_)) {
                (p, foot)
            } else {
                (foot, p)
            };
            Some((geom::distance(p, foot), pa, pb))
        }
        (SideItem::Point(p), SideItem::Plane { origin, normal, .. })
        | (SideItem::Plane { origin, normal, .. }, SideItem::Point(p)) => {
            let foot = sub(p, scale(normal, dot(sub(p, origin), normal)));
            let (pa, pb) = if matches!(a, SideItem::Point(_)) {
                (p, foot)
            } else {
                (foot, p)
            };
            Some((geom::distance(p, foot), pa, pb))
        }
        (
            SideItem::Line {
                origin: o1,
                direction: d1,
            },
            SideItem::Line {
                origin: o2,
                direction: d2,
            },
        ) => {
            let w = sub(o1, o2);
            let b12 = dot(d1, d2);
            let d1w = dot(d1, w);
            let d2w = dot(d2, w);
            let denom = 1.0 - b12 * b12;
            let (s, t) = if denom.abs() > 1e-30 {
                ((b12 * d2w - d1w) / denom, (d2w - b12 * d1w) / denom)
            } else {
                (0.0, d2w)
            };
            let p = add(o1, scale(d1, s));
            let q = add(o2, scale(d2, t));
            Some((geom::distance(p, q), p, q))
        }
        (
            SideItem::Line { origin, direction },
            SideItem::Plane {
                origin: p_origin,
                normal,
                ..
            },
        )
        | (
            SideItem::Plane {
                origin: p_origin,
                normal,
                ..
            },
            SideItem::Line { origin, direction },
        ) => {
            let along = dot(direction, normal);
            let (line_point, plane_point) = if along.abs() <= 1e-12 {
                // Parallel: the distance is constant along the line.
                let foot = sub(origin, scale(normal, dot(sub(origin, p_origin), normal)));
                (origin, foot)
            } else {
                // They intersect: distance zero at the intersection.
                let t = dot(sub(p_origin, origin), normal) / along;
                let hit = add(origin, scale(direction, t));
                (hit, hit)
            };
            let (pa, pb) = if matches!(a, SideItem::Line { .. }) {
                (line_point, plane_point)
            } else {
                (plane_point, line_point)
            };
            Some((geom::distance(line_point, plane_point), pa, pb))
        }
        (
            SideItem::Plane {
                origin: o1,
                normal: n1,
                ..
            },
            SideItem::Plane {
                origin: o2,
                normal: n2,
                ..
            },
        ) => {
            if norm(cross(n1, n2)) > 1e-12 {
                // Not parallel: they intersect somewhere.
                Some((0.0, o1, o1))
            } else {
                let gap = dot(sub(o2, o1), n1);
                let foot = sub(o2, scale(n1, gap));
                Some((gap.abs(), o1, foot))
            }
        }
        _ => None,
    }
}

/// The parameter of a point on an analytic item.
fn analytic_parameter(item: &SideItem, point: [f64; 3]) -> Parameter {
    match item {
        SideItem::Point(_) | SideItem::Entity(_) => Parameter::Zero,
        SideItem::Line { origin, direction } => {
            Parameter::AlongLine(dot(sub(point, *origin), *direction))
        }
        SideItem::Plane {
            origin,
            normal,
            x_axis,
        } => {
            let y_axis = cross(*normal, *x_axis);
            let d = sub(point, *origin);
            Parameter::InPlane([dot(d, *x_axis), dot(d, y_axis)])
        }
    }
}

/// The closest point on an entity to a probe point.
fn entity_closest(
    context: &CadContext,
    body: BodyId,
    target: EvalEntity,
    probe: [f64; 3],
) -> Result<[f64; 3], BuiltinResult> {
    match target {
        EvalEntity::Vertex(index) => context
            .topology(body)
            .and_then(|view| {
                view.snapshot()
                    .vertices
                    .get(crate::num::widen(index))
                    .map(|vertex| vertex.point)
            })
            .ok_or_else(|| thrown("evDistance: the entity has no geometry")),
        EvalEntity::Edge(index) => {
            eval_brep(context, body, |brep| brep.edge_closest(index, probe, false))
                .map(|closest| closest.point)
        }
        EvalEntity::Face(index) => {
            eval_brep(context, body, |brep| brep.face_closest(index, probe, false))
                .map(|closest| closest.point)
        }
        EvalEntity::Body => {
            eval_brep(context, body, |brep| brep.brep_closest(probe)).map(|(point, _)| point)
        }
    }
}

/// The normalized parameter of a point on an entity: the edge parameter
/// (arc-length or curve, as asked) or the face UV (zeroes for a plane).
fn entity_parameter(
    context: &CadContext,
    body: BodyId,
    target: EvalEntity,
    point: [f64; 3],
    arc_length: bool,
) -> Result<Parameter, BuiltinResult> {
    match target {
        EvalEntity::Edge(index) => {
            let closest = eval_brep(context, body, |brep| {
                brep.edge_closest(index, point, arc_length)
            })?;
            Ok(Parameter::OnEdge(closest.parameter))
        }
        EvalEntity::Face(index) => {
            let planar = context
                .topology(body)
                .and_then(|view| {
                    view.snapshot()
                        .faces
                        .get(crate::num::widen(index))
                        .map(|face| face.is_planar)
                })
                .unwrap_or(false);
            if planar {
                return Ok(Parameter::OnFace([0.0, 0.0]));
            }
            let closest = eval_brep(context, body, |brep| brep.face_closest(index, point, false))?;
            Ok(Parameter::OnFace(closest.uv))
        }
        _ => Ok(Parameter::Zero),
    }
}

/// Distance between an analytic item and an entity: the analytic side is
/// probed at the point nearest the entity, found by alternating projections.
fn analytic_entity_pair(
    context: &CadContext,
    item: &SideItem,
    entity: EntityRef,
    arc: bool,
) -> Result<(f64, [f64; 3], [f64; 3], Parameter), BuiltinResult> {
    let body = entity.body();
    let Some(target) = eval_entity(context, entity) else {
        return Err(thrown("evDistance: the entity has no geometry"));
    };
    let probe = match item {
        SideItem::Point(point) => *point,
        SideItem::Line { origin, direction } => {
            let mut probe = *origin;
            for _ in 0..16 {
                let closest = entity_closest(context, body, target, probe)?;
                probe = add(
                    *origin,
                    scale(*direction, dot(sub(closest, *origin), *direction)),
                );
            }
            probe
        }
        SideItem::Plane {
            origin,
            normal,
            x_axis,
        } => {
            let y_axis = cross(*normal, *x_axis);
            let mut probe = *origin;
            for _ in 0..16 {
                let closest = entity_closest(context, body, target, probe)?;
                let d = sub(closest, *origin);
                probe = add(
                    *origin,
                    add(
                        scale(*x_axis, dot(d, *x_axis)),
                        scale(y_axis, dot(d, y_axis)),
                    ),
                );
            }
            probe
        }
        SideItem::Entity(_) => return Err(thrown("evDistance: internal: entity pair")),
    };
    let closest = entity_closest(context, body, target, probe)?;
    let parameter = entity_parameter(context, body, target, closest, arc)?;
    Ok((geom::distance(probe, closest), probe, closest, parameter))
}

/// The parameter value of one side, in the form `DistanceResult` documents.
fn parameter_value(host: &mut dyn Host, parameter: Parameter) -> Value {
    match parameter {
        Parameter::Zero => Value::from(0.0),
        Parameter::AlongLine(length) => quantity_i(host, length, 1),
        Parameter::InPlane(uv) => geom::length_vector2(host, uv),
        Parameter::OnEdge(t) => Value::from(t),
        Parameter::OnFace(uv) => geom::uv_vector(host, uv),
    }
}

/// What an entity pair's measurement found: the distance, and each side's
/// attaining point and parameter.
struct PairMeasurement {
    distance: f64,
    point_a: [f64; 3],
    parameter_a: Parameter,
    point_b: [f64; 3],
    parameter_b: Parameter,
}

/// The distance between two entities through the shim.
fn entity_pair(
    context: &CadContext,
    ea: EntityRef,
    eb: EntityRef,
    maximum: bool,
    extend0: bool,
    extend1: bool,
    arc: bool,
) -> Result<PairMeasurement, BuiltinResult> {
    let Some(target_a) = eval_entity(context, ea) else {
        return Err(thrown("evDistance: the entity has no geometry"));
    };
    let Some(target_b) = eval_entity(context, eb) else {
        return Err(thrown("evDistance: the entity has no geometry"));
    };
    let body_a = ea.body();
    let body_b = eb.body();
    let found = if body_a == body_b {
        eval_brep(context, body_a, |brep| {
            brep.entity_distance(target_a, brep, target_b, maximum, extend0, extend1)
        })?
    } else {
        let nested = context.with_brep(body_a, |brep_a| {
            context.with_brep(body_b, |brep_b| {
                brep_a.entity_distance(target_a, brep_b, target_b, maximum, extend0, extend1)
            })
        });
        match nested {
            Some(Some(Ok(found))) => found,
            Some(Some(Err(error))) => return Err(thrown(error.message)),
            _ => return Err(thrown("evDistance: the entity has no geometry")),
        }
    };
    let parameter_a = entity_parameter(context, body_a, target_a, found.point_a, arc)?;
    let parameter_b = entity_parameter(context, body_b, target_b, found.point_b, arc)?;
    Ok(PairMeasurement {
        distance: found.distance,
        point_a: found.point_a,
        parameter_a,
        point_b: found.point_b,
        parameter_b,
    })
}

/// `@evDistance(context, { "side0", "side1", ... })`: the minimum or maximum
/// distance between the geometry of the two sides.
pub(super) fn distance(kernel: &CadKernel, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(side0_value) = arg.get(&Value::from("side0")) else {
        return thrown("evDistance: `side0` is required");
    };
    let Some(side1_value) = arg.get(&Value::from("side1")) else {
        return thrown("evDistance: `side1` is required");
    };
    let mut side0 = match parse_side(kernel, context, &side0_value, "side0") {
        Ok(items) => items,
        Err(result) => return result,
    };
    let mut side1 = match parse_side(kernel, context, &side1_value, "side1") {
        Ok(items) => items,
        Err(result) => return result,
    };
    let maximum = boolean_field(arg, "maximum", false);
    let extend0 = boolean_field(arg, "extendSide0", false);
    let extend1 = boolean_field(arg, "extendSide1", false);
    let arc = boolean_field(arg, "arcLengthParameterization", true);
    let has_line = |items: &[SideItem]| {
        items
            .iter()
            .any(|item| matches!(item, SideItem::Line { .. }))
    };
    if maximum && (extend0 || extend1 || has_line(&side0) || has_line(&side1)) {
        return thrown("evDistance: `maximum` may not be combined with lines or extended sides");
    }
    if extend0 {
        side0.retain(|item| !matches!(item, SideItem::Entity(entity) if entity.tag().is_none()));
    }
    if extend1 {
        side1.retain(|item| !matches!(item, SideItem::Entity(entity) if entity.tag().is_none()));
    }
    if side0.is_empty() || side1.is_empty() {
        return thrown("evDistance: a side resolves to nothing");
    }

    let mut best: Option<(f64, Hit, Hit)> = None;
    for (i, a) in side0.iter().enumerate() {
        for (j, b) in side1.iter().enumerate() {
            let candidate: Result<(f64, Hit, Hit), BuiltinResult> =
                match (*a, *b) {
                    (SideItem::Entity(ea), SideItem::Entity(eb)) => {
                        entity_pair(context, ea, eb, maximum, extend0, extend1, arc).map(|found| {
                            (
                                found.distance,
                                Hit {
                                    index: i,
                                    point: found.point_a,
                                    parameter: found.parameter_a,
                                },
                                Hit {
                                    index: j,
                                    point: found.point_b,
                                    parameter: found.parameter_b,
                                },
                            )
                        })
                    }
                    (SideItem::Entity(entity), _) => analytic_entity_pair(context, b, entity, arc)
                        .map(|(d, pa, pb, parameter)| {
                            (
                                d,
                                Hit {
                                    index: i,
                                    point: pb,
                                    parameter,
                                },
                                Hit {
                                    index: j,
                                    point: pa,
                                    parameter: analytic_parameter(b, pa),
                                },
                            )
                        }),
                    (_, SideItem::Entity(entity)) => analytic_entity_pair(context, a, entity, arc)
                        .map(|(d, pa, pb, parameter)| {
                            (
                                d,
                                Hit {
                                    index: i,
                                    point: pa,
                                    parameter: analytic_parameter(a, pa),
                                },
                                Hit {
                                    index: j,
                                    point: pb,
                                    parameter,
                                },
                            )
                        }),
                    _ => match analytic_pair(a, b) {
                        Some((d, pa, pb)) => Ok((
                            d,
                            Hit {
                                index: i,
                                point: pa,
                                parameter: analytic_parameter(a, pa),
                            },
                            Hit {
                                index: j,
                                point: pb,
                                parameter: analytic_parameter(b, pb),
                            },
                        )),
                        None => Err(thrown("evDistance: unsupported pair")),
                    },
                };
            let (d, hit_a, hit_b) = match candidate {
                Ok(found) => found,
                Err(result) => return result,
            };
            let better = match &best {
                None => true,
                Some((so_far, _, _)) => {
                    if maximum {
                        d > *so_far
                    } else {
                        d < *so_far
                    }
                }
            };
            if better {
                best = Some((d, hit_a, hit_b));
            }
        }
    }
    let Some((d, hit_a, hit_b)) = best else {
        return thrown("evDistance: no geometry to measure");
    };
    let side = |host: &mut dyn Host, hit: &Hit| {
        let mut map = Map::new();
        map_insert(
            &mut map,
            Value::from("index"),
            Value::from(crate::num::to_f64(hit.index)),
        );
        map_insert(
            &mut map,
            Value::from("point"),
            super::length_vector_of(host, hit.point),
        );
        map_insert(
            &mut map,
            Value::from("parameter"),
            parameter_value(host, hit.parameter),
        );
        Value::map(map)
    };
    let mut result = Map::new();
    map_insert(&mut result, Value::from("distance"), quantity_i(host, d, 1));
    let sides = Value::array(vec![side(host, &hit_a), side(host, &hit_b)]);
    map_insert(&mut result, Value::from("sides"), sides);
    BuiltinResult::Value(Value::map(result))
}
