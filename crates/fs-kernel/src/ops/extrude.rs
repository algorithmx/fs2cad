//! `@opExtrude`: extrude sketch regions, planar faces of solid bodies, and
//! edges or wires (into sheets) with blind, through-all and
//! up-to-face/body/vertex/next bounds, a second direction, and draft. The
//! standard library maps a symmetric extrude onto the start and end bounds
//! itself (`extrudeCommon.fs`), so the kernel takes no symmetric key.
//!
//! The work is done on free-standing `SmBrep`s; only finished bodies enter
//! the context, so an extrusion that fails half way leaves nothing behind
//! and never shows a tool body to a query. Bounds that end on a plane (a
//! bound face, a construction plane, or the plane the standard library
//! builds for a vertex) trim the swept body by a half-space, so an oblique
//! bound leaves an oblique cap, as Onshape does. Bounds that end on a body
//! sweep past it, subtract a copy of it, and keep the lump the profile
//! starts in.
//!
//! Distances are signed `t` along the unit direction `u` from the profile's
//! plane: the profile sits at `t = 0`, the end side reaches to `t_end` and
//! the start side back to `t_start < t_end`.

use std::rc::Rc;

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use smlib::{BBox3, CurveInput, SmBrep, SmError, SurfaceParams};

use crate::context::{BodyId, BodyKind, BodyOptions, CadContext, EntityRef, NewBody, Region};
use crate::naming::EntityKind;
use crate::CadKernel;

use super::boolean::{hangs_together, split_lumps_if_needed};
use super::{add_scaled, cross, dot, invalid, sm_failed, sub, transform_matrix, unit, Operation};

/// A margin added past a bound body or a through-all reach, so the sweep
/// certainly crosses what it is bounded by.
const OVERSHOOT: f64 = 1e-4;

/// How one side of the extrusion ends.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Cap {
    /// A flat cap square to the direction.
    Flat,
    /// A cap on a plane: the kept side is `(x - origin) . normal <= 0`.
    Plane { origin: [f64; 3], normal: [f64; 3] },
    /// Up to a body: the extrusion stops where it first meets it.
    Body(BodyId),
}

/// One side of the extrusion: how far it reaches along the direction from
/// the profile (signed), and how it ends there.
#[derive(Debug, Clone, Copy)]
struct Side {
    t: f64,
    cap: Cap,
}

/// What the definition asks for, before it is applied to any profile.
struct Spec {
    direction: Option<[f64; 3]>,
    surface: bool,
    draft: Option<(f64, bool)>,
    end_bound: String,
    end_depth: f64,
    end_offset: f64,
    start_bound: String,
    start_depth: f64,
    start_offset: f64,
    start_opposite: bool,
    end_entity: Option<Value>,
    start_entity: Option<Value>,
}

/// A profile to extrude.
enum Profile {
    /// The region a sketch enclosed, with the plane normal of its sketch.
    Region {
        body: BodyId,
        region: Rc<Region>,
        normal: Option<[f64; 3]>,
    },
    /// A planar face of a body, by its raw index.
    Face {
        body: BodyId,
        raw: u32,
        origin: [f64; 3],
        normal: [f64; 3],
    },
    /// Edges (or whole wire bodies) to sweep into sheets.
    Edges { body: BodyId, raw: Vec<u32> },
}

fn zero_bbox() -> BBox3 {
    BBox3 {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    }
}

fn grow(bbox: &mut BBox3, point: [f64; 3]) {
    for (k, value) in point.iter().enumerate() {
        if let (Some(lo), Some(hi)) = (bbox.min.get_mut(k), bbox.max.get_mut(k)) {
            *lo = lo.min(*value);
            *hi = hi.max(*value);
        }
    }
}

fn corners(bbox: BBox3) -> Vec<[f64; 3]> {
    let mut out = Vec::with_capacity(8);
    for x in [bbox.min[0], bbox.max[0]] {
        for y in [bbox.min[1], bbox.max[1]] {
            for z in [bbox.min[2], bbox.max[2]] {
                out.push([x, y, z]);
            }
        }
    }
    out
}

/// A conservative box around a profile curve.
fn curve_bbox(curve: &CurveInput, bbox: &mut BBox3) {
    match curve {
        CurveInput::Line { start, end } => {
            grow(bbox, *start);
            grow(bbox, *end);
        }
        CurveInput::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            ..
        }
        | CurveInput::EllipseArc {
            center,
            x_axis,
            y_axis,
            major_radius: radius,
            ..
        } => {
            let (r1, r2) = match curve {
                CurveInput::EllipseArc {
                    major_radius,
                    minor_radius,
                    ..
                } => (*major_radius, *minor_radius),
                _ => (*radius, *radius),
            };
            for (k, c) in center.iter().enumerate() {
                let reach = x_axis.get(k).map_or(0.0, |x| r1 * x.abs())
                    + y_axis.get(k).map_or(0.0, |y| r2 * y.abs());
                if let (Some(lo), Some(hi)) = (bbox.min.get_mut(k), bbox.max.get_mut(k)) {
                    *lo = lo.min(*c - reach);
                    *hi = hi.max(*c + reach);
                }
            }
        }
        CurveInput::FitSpline { points, .. } => {
            for point in points {
                grow(bbox, *point);
            }
        }
    }
}

/// A profile curve moved by `t` along `along`.
fn shifted(curve: &CurveInput, along: [f64; 3], t: f64) -> CurveInput {
    let moved = |point: [f64; 3]| add_scaled(point, along, t);
    match curve {
        CurveInput::Line { start, end } => CurveInput::Line {
            start: moved(*start),
            end: moved(*end),
        },
        CurveInput::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            start_deg,
            end_deg,
        } => CurveInput::CircleArc {
            center: moved(*center),
            x_axis: *x_axis,
            y_axis: *y_axis,
            radius: *radius,
            start_deg: *start_deg,
            end_deg: *end_deg,
        },
        CurveInput::EllipseArc {
            center,
            x_axis,
            y_axis,
            major_radius,
            minor_radius,
            start_deg,
            end_deg,
        } => CurveInput::EllipseArc {
            center: moved(*center),
            x_axis: *x_axis,
            y_axis: *y_axis,
            major_radius: *major_radius,
            minor_radius: *minor_radius,
            start_deg: *start_deg,
            end_deg: *end_deg,
        },
        CurveInput::FitSpline {
            points,
            parameters,
            start_derivative,
            end_derivative,
        } => CurveInput::FitSpline {
            points: points.iter().map(|point| moved(*point)).collect(),
            parameters: parameters.clone(),
            start_derivative: *start_derivative,
            end_derivative: *end_derivative,
        },
    }
}

/// An angle in radians: `{ "value" : x, "unit" : { "radian" : 1 } }` (or
/// degrees), or a bare number of radians.
fn angle_rad(value: &Value) -> Option<f64> {
    let number = value.get(&Value::from("value"))?.as_number()?;
    let unit = value.get(&Value::from("unit"))?;
    let mut exponents: Vec<(String, f64)> = Vec::new();
    for (name, power) in unit.as_map()?.iter() {
        exponents.push((name.as_str()?.to_string(), power.as_number()?));
    }
    match exponents.as_slice() {
        [(name, 1.0)] if name == "radian" => Some(number),
        [(name, 1.0)] if name == "degree" => Some(number * std::f64::consts::PI / 180.0),
        _ => None,
    }
}

/// A box covering the half-space `(x - origin) . normal <= 0` over `cover`.
fn half_space(origin: [f64; 3], normal: [f64; 3], cover: BBox3) -> Result<SmBrep, SmError> {
    let n = unit(normal).ok_or_else(|| invalid("a bound plane has no normal"))?;
    let mut diag = 1.0_f64;
    for (lo, hi) in cover.min.iter().zip(cover.max.iter()) {
        diag = diag.max((hi - lo).abs());
    }
    let side = 4.0 * diag + 1.0;
    // Local x and y span the plane, local z runs along the normal, so the
    // box -side..side, -side..side, -side..0 covers the kept half-space.
    let helper = if n[0].abs() <= n[1].abs() && n[0].abs() <= n[2].abs() {
        [1.0, 0.0, 0.0]
    } else if n[1].abs() <= n[2].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let tx = unit(cross(n, helper)).ok_or_else(|| invalid("degenerate plane frame"))?;
    let ty = cross(n, tx);
    let corner = add_scaled(
        add_scaled(add_scaled(origin, tx, -side / 2.0), ty, -side / 2.0),
        n,
        -side,
    );
    let matrix: [f64; 16] = [
        tx[0], ty[0], n[0], corner[0], //
        tx[1], ty[1], n[1], corner[1], //
        tx[2], ty[2], n[2], corner[2], //
        0.0, 0.0, 0.0, 1.0,
    ];
    let mut brep = SmBrep::box_solid([0.0, 0.0, 0.0], side, side, side)?;
    brep.transform_4x4(&matrix)?;
    Ok(brep)
}

/// The plane a bound entity lies in: a planar face, or a construction
/// plane's frame. `None` for what has no plane.
fn bound_plane(context: &CadContext, entity: EntityRef) -> Option<([f64; 3], [f64; 3])> {
    match entity {
        EntityRef::Body(body) => context
            .plane(body)
            .map(|frame| (frame.origin, frame.normal)),
        EntityRef::Entity {
            body,
            kind: EntityKind::Face,
            tag,
        } => {
            let view = context.topology(body)?;
            let face = view.entity(EntityKind::Face, tag)?;
            let raw = face.raw.first()?;
            let info = view
                .snapshot()
                .faces
                .iter()
                .find(|face_info| face_info.index == raw.index)?;
            match info.surface {
                SurfaceParams::Plane { origin, normal, .. } => Some((origin, normal)),
                SurfaceParams::Freeform {
                    point,
                    normal,
                    is_planar: true,
                } => Some((point, normal)),
                _ => None,
            }
        }
        EntityRef::Entity { .. } => None,
    }
}

/// Where a vertex entity is.
fn vertex_point(context: &CadContext, entity: EntityRef) -> Option<[f64; 3]> {
    let EntityRef::Entity {
        body,
        kind: EntityKind::Vertex,
        tag,
    } = entity
    else {
        return None;
    };
    let view = context.topology(body)?;
    let vertex = view.entity(EntityKind::Vertex, tag)?;
    let raw = vertex.raw.first()?;
    view.snapshot()
        .vertices
        .iter()
        .find(|vertex_info| vertex_info.index == raw.index)
        .map(|vertex_info| vertex_info.point)
}

/// The bodies of the context, less `except` and the construction geometry,
/// with their bounding boxes.
fn context_boxes(context: &CadContext, except: &[BodyId]) -> Vec<(BodyId, BBox3)> {
    context
        .body_ids()
        .into_iter()
        .filter(|body| !except.contains(body))
        .filter(|body| context.body_is_construction(*body) == Some(false))
        .filter_map(|body| {
            context
                .bounding_box_with(body, false)
                .map(|bbox| (body, bbox))
        })
        .collect()
}

/// How far along `u`, from `p_ref`, the farthest corner of `bbox` is.
fn reach(bbox: BBox3, p_ref: [f64; 3], u: [f64; 3]) -> f64 {
    corners(bbox)
        .into_iter()
        .map(|corner| dot(sub(corner, p_ref), u))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// How far along `way * u` a corner of `box` crosses the plane
/// `(origin, normal)`. The corner crossing is an affine function of the
/// corner, so its extreme over the box is one of the box's corners.
///
/// `way` is `1` for the end side and `-1` for the start side. A sweep must
/// reach the *farthest* (or *nearest*) corner's crossing, not just the
/// reference point's: the half-space trim can only take material away, so a
/// sweep that stops at the reference point's crossing leaves a flat cap at
/// that one height instead of the oblique cap the bound plane asks for.
/// `at_least` (the reference point's own crossing) always holds, and the
/// margin keeps the boolean intersection clear of tangency.
fn plane_reach(
    origin: [f64; 3],
    normal: [f64; 3],
    u: [f64; 3],
    cover: BBox3,
    way: f64,
    at_least: f64,
) -> f64 {
    let denom = dot(u, normal);
    let mut reach = at_least;
    for corner in corners(cover) {
        let t = way * dot(sub(origin, corner), normal) / denom;
        reach = if way > 0.0 {
            reach.max(t)
        } else {
            reach.min(t)
        };
    }
    reach + way * OVERSHOOT * reach.abs().max(1.0)
}

impl Spec {
    fn parse(operation: &Operation<'_>) -> Result<Spec, BuiltinResult> {
        if let Some(domain) = operation
            .member_name("domain")
            .filter(|domain| domain != "MODEL")
        {
            return Err(operation.unimplemented(format!("in the {domain} domain")));
        }
        let surface = match operation.member_name("bodyType").as_deref() {
            None | Some("SOLID") => false,
            Some("SURFACE") => true,
            Some("THIN") => {
                return Err(operation.unimplemented("into a thin-walled body"));
            }
            Some(other) => {
                return Err(operation.unimplemented(format!("into a {other} body")));
            }
        };
        let direction = match operation.member("direction") {
            None => None,
            Some(value) => match crate::direction(&value).and_then(unit) {
                Some(found) => Some(found),
                None => {
                    return Err(BuiltinResult::Error(
                        "`direction` must be a 3D vector, and not one without length".into(),
                    ));
                }
            },
        };
        // `oppositeDirection` is a feature-level parameter: the standard
        // library has already folded it into `direction` before it calls.
        let draft = if operation.given("hasSecondDirectionDraft")
            || operation.given("secondDirectionDraftAngle")
        {
            return Err(operation.unimplemented("with a draft on the second direction"));
        } else if operation.given("hasDraft") || operation.given("draftAngle") {
            let Some(angle) = operation.member("draftAngle").and_then(|v| angle_rad(&v)) else {
                return Err(BuiltinResult::Error(
                    "`draftAngle` must be an angle when `hasDraft` is set".into(),
                ));
            };
            Some((angle, operation.flag("draftPullDirection", false)))
        } else {
            None
        };
        // The standard library remaps a feature's second direction onto the
        // start bound before it calls; a direct caller may pass it as is.
        let second = operation.given("hasSecondDirection");
        let (start_bound, start_depth, start_entity, start_offset, start_opposite) = if second {
            (
                operation
                    .member_name("secondDirectionBound")
                    .unwrap_or_else(|| "BLIND".to_string()),
                operation.length("secondDirectionDepth").unwrap_or(0.0),
                operation
                    .member("secondDirectionBoundEntity")
                    .or_else(|| operation.member("secondDirectionBoundEntityFace"))
                    .or_else(|| operation.member("secondDirectionBoundEntityBody"))
                    .or_else(|| operation.member("secondDirectionBoundEntityVertex")),
                operation
                    .length("secondDirectionOffsetDistance")
                    .unwrap_or(0.0),
                operation.flag("secondDirectionOppositeDirection", true),
            )
        } else {
            (
                operation
                    .member_name("startBound")
                    .unwrap_or_else(|| "BLIND".to_string()),
                operation.length("startDepth").unwrap_or(0.0),
                operation.member("startBoundEntity"),
                operation.length("startTranslationalOffset").unwrap_or(0.0),
                operation.flag("isStartBoundOpposite", true),
            )
        };
        let mut spec = Spec {
            direction,
            surface,
            draft,
            end_bound: operation
                .member_name("endBound")
                .unwrap_or_else(|| "BLIND".to_string()),
            end_depth: operation.length("endDepth").unwrap_or(0.0),
            end_offset: operation.length("endTranslationalOffset").unwrap_or(0.0),
            start_bound,
            start_depth,
            start_offset,
            start_opposite,
            end_entity: operation.member("endBoundEntity"),
            start_entity,
        };
        // A negative blind depth extrudes the other way.
        if spec.end_bound == "BLIND" && spec.end_depth < 0.0 {
            spec.end_depth = -spec.end_depth;
            spec.direction = spec.direction.map(|u| u.map(|x| -x));
        }
        Ok(spec)
    }
}

/// The single entity a bound-entity query resolves to.
fn bound_entity(
    operation: &Operation<'_>,
    kernel: &CadKernel,
    key: &str,
    query: &Option<Value>,
) -> Result<EntityRef, BuiltinResult> {
    let Some(query) = query else {
        return Err(BuiltinResult::Error(format!("`{key}` must be a Query")));
    };
    let entities = kernel
        .with_resolver(operation.context, |resolver| resolver.resolve(query))
        .map_err(BuiltinResult::Fail)?;
    match entities.as_slice() {
        [entity] => Ok(*entity),
        [] => Err(BuiltinResult::Error(format!("`{key}` resolves to nothing"))),
        _ => Err(BuiltinResult::Error(format!(
            "`{key}` must resolve to exactly one entity"
        ))),
    }
}

/// Resolve one side of the extrusion for a profile at `p_ref`. `end` tells
/// the two sides apart: the end side reaches along `+u`; the start side
/// reaches along `-u` when it is `opposite` (the default).
fn resolve_side(
    operation: &Operation<'_>,
    kernel: &CadKernel,
    spec: &Spec,
    end: bool,
    u: [f64; 3],
    p_ref: [f64; 3],
    own_body: BodyId,
) -> Result<Side, BuiltinResult> {
    let (bound, depth, offset, key, query) = if end {
        (
            spec.end_bound.as_str(),
            spec.end_depth,
            spec.end_offset,
            "endBoundEntity",
            &spec.end_entity,
        )
    } else {
        (
            spec.start_bound.as_str(),
            spec.start_depth,
            spec.start_offset,
            "startBoundEntity",
            &spec.start_entity,
        )
    };
    // The way this side reaches: the end side runs along +u; the start side
    // runs against it when it is `opposite` (the default), along it when not.
    let way = if !end && spec.start_opposite {
        -1.0
    } else {
        1.0
    };
    let way_u = u.map(|x| x * way);
    match bound {
        "BLIND" => Ok(Side {
            t: way * depth,
            cap: Cap::Flat,
        }),
        "THROUGH_ALL" => {
            let mut far: f64 = 0.0;
            for (_, bbox) in context_boxes(operation.context, &[own_body]) {
                far = far.max(reach(bbox, p_ref, way_u));
            }
            Ok(Side {
                t: way * (far + OVERSHOOT * far.abs().max(1.0)),
                cap: Cap::Flat,
            })
        }
        "UP_TO_VERTEX" => {
            let entity = bound_entity(operation, kernel, key, query)?;
            let Some(vertex) = vertex_point(operation.context, entity) else {
                return Err(BuiltinResult::Error(format!(
                    "`{key}` must resolve to a vertex"
                )));
            };
            Ok(Side {
                t: dot(sub(vertex, p_ref), u),
                cap: Cap::Flat,
            })
        }
        "UP_TO_SURFACE" | "UP_TO_FACE" => {
            let entity = bound_entity(operation, kernel, key, query)?;
            let Some((origin, normal)) = bound_plane(operation.context, entity) else {
                return Err(operation.unimplemented(format!(
                    "with `{key}` that is not a plane: only planar bound faces, construction \
                     planes and vertex planes bound an extrusion yet"
                )));
            };
            let n = unit(normal)
                .ok_or_else(|| BuiltinResult::Error("the bound plane has no normal".to_string()))?;
            let denom = dot(u, n);
            if denom.abs() < 1e-12 {
                return Err(BuiltinResult::Error(
                    "the extrusion runs parallel to its bound plane".to_string(),
                ));
            }
            // A planar profile has one distance to the bound plane; the
            // profile reference point stands for it. The offset moves the
            // cap along the way the side reaches.
            let t_plane = dot(sub(origin, p_ref), n) / denom;
            let cap_origin = add_scaled(origin, u, way * offset);
            // Keep the profile's side of the (possibly moved) plane.
            let keep = if dot(sub(p_ref, cap_origin), n) <= 0.0 {
                n
            } else {
                n.map(|x| -x)
            };
            Ok(Side {
                t: t_plane + way * offset,
                cap: Cap::Plane {
                    origin: cap_origin,
                    normal: keep,
                },
            })
        }
        "UP_TO_BODY" | "UP_TO_NEXT" => {
            let bound_body = if bound == "UP_TO_NEXT" {
                // The nearest other body this side reaches.
                let mut best: Option<(f64, BodyId)> = None;
                for (body, bbox) in context_boxes(operation.context, &[own_body]) {
                    let ahead = reach(bbox, p_ref, way_u);
                    let near = corners(bbox)
                        .into_iter()
                        .map(|corner| dot(sub(corner, p_ref), way_u))
                        .fold(f64::INFINITY, f64::min);
                    if ahead > 0.0 && near.is_finite() && best.is_none_or(|(d, _)| near < d) {
                        best = Some((near, body));
                    }
                }
                match best {
                    Some((_, body)) => body,
                    None => {
                        return Err(BuiltinResult::Error(
                            "there is no body to extrude up to".to_string(),
                        ));
                    }
                }
            } else {
                bound_entity(operation, kernel, key, query)?.body()
            };
            let Some(bbox) = operation.context.bounding_box_with(bound_body, false) else {
                return Err(BuiltinResult::Error(format!(
                    "the bound body {bound_body} has no geometry"
                )));
            };
            let far = reach(bbox, p_ref, way_u);
            Ok(Side {
                t: way * (far + OVERSHOOT * far.abs().max(1.0)),
                cap: Cap::Body(bound_body),
            })
        }
        other => Err(operation.unimplemented(format!("with `{other}` as a bound"))),
    }
}

/// Translate a profile curve into the frame `(origin, tx, ty, tz)`.
fn to_local(curve: &CurveInput, origin: [f64; 3], frame: [[f64; 3]; 3]) -> CurveInput {
    let [tx, ty, tz] = frame;
    let point = |p: [f64; 3]| {
        let d = sub(p, origin);
        [dot(d, tx), dot(d, ty), dot(d, tz)]
    };
    let vector = |v: [f64; 3]| [dot(v, tx), dot(v, ty), dot(v, tz)];
    match curve {
        CurveInput::Line { start, end } => CurveInput::Line {
            start: point(*start),
            end: point(*end),
        },
        CurveInput::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            start_deg,
            end_deg,
        } => CurveInput::CircleArc {
            center: point(*center),
            x_axis: vector(*x_axis),
            y_axis: vector(*y_axis),
            radius: *radius,
            start_deg: *start_deg,
            end_deg: *end_deg,
        },
        CurveInput::EllipseArc {
            center,
            x_axis,
            y_axis,
            major_radius,
            minor_radius,
            start_deg,
            end_deg,
        } => CurveInput::EllipseArc {
            center: point(*center),
            x_axis: vector(*x_axis),
            y_axis: vector(*y_axis),
            major_radius: *major_radius,
            minor_radius: *minor_radius,
            start_deg: *start_deg,
            end_deg: *end_deg,
        },
        CurveInput::FitSpline {
            points,
            parameters,
            start_derivative,
            end_derivative,
        } => CurveInput::FitSpline {
            points: points.iter().map(|p| point(*p)).collect(),
            parameters: parameters.clone(),
            start_derivative: start_derivative.map(vector),
            end_derivative: end_derivative.map(vector),
        },
    }
}

/// A drafted sweep of a region's loops in the local frame, along +Z by
/// `height` (signed), leaning by `draft_deg` (positive narrows along the
/// sweep). Holes lean the other way, so every wall leans alike.
fn taper(loops: &[Vec<CurveInput>], height: f64, draft_deg: f64) -> Result<SmBrep, SmError> {
    let Some((outer, holes)) = loops.split_first() else {
        return Err(invalid("a drafted profile has no boundary"));
    };
    let mut solid = SmBrep::taper_extrude(outer, height, draft_deg, true)?;
    for hole in holes {
        let tool = SmBrep::taper_extrude(hole, height, -draft_deg, true)?;
        solid.boolean_difference(tool)?;
    }
    Ok(solid)
}

/// A drafted sweep of a region: the outline leans by `angle`, outward when
/// `outward` is set, from the profile plane, forward to `t_hi` and, when
/// `t_lo` is below zero, backward to it.
fn drafted_sweep(
    region: &Region,
    u: [f64; 3],
    p_ref: [f64; 3],
    t_lo: f64,
    t_hi: f64,
    angle: f64,
    outward: bool,
) -> Result<SmBrep, SmError> {
    if angle.abs() >= std::f64::consts::FRAC_PI_2 {
        return Err(invalid("the draft angle must stay inside 90 degrees"));
    }
    // A local frame with +Z along the extrusion.
    let helper = if u[0].abs() <= u[1].abs() && u[0].abs() <= u[2].abs() {
        [1.0, 0.0, 0.0]
    } else if u[1].abs() <= u[2].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let tx = unit(cross(u, helper)).ok_or_else(|| invalid("degenerate extrusion frame"))?;
    let ty = cross(u, tx);
    let local: Vec<Vec<CurveInput>> = region
        .loops
        .iter()
        .map(|lp| lp.iter().map(|c| to_local(c, p_ref, [tx, ty, u])).collect())
        .collect();
    // Positive draft narrows along the sweep; `outward` widens.
    let degrees = angle.to_degrees() * if outward { -1.0 } else { 1.0 };
    let mut pieces: Vec<SmBrep> = Vec::new();
    if t_hi > 0.0 {
        pieces.push(taper(&local, t_hi, degrees)?);
    }
    if t_lo < 0.0 {
        pieces.push(taper(&local, t_lo, degrees)?);
    }
    if pieces.is_empty() {
        return Err(invalid(
            "the bounds of the extrusion leave nothing to extrude",
        ));
    }
    let mut solid = pieces.remove(0);
    for piece in pieces {
        solid.boolean_union(piece)?;
    }
    // Back to the world.
    let matrix: [f64; 16] = [
        tx[0], ty[0], u[0], p_ref[0], //
        tx[1], ty[1], u[1], p_ref[1], //
        tx[2], ty[2], u[2], p_ref[2], //
        0.0, 0.0, 0.0, 1.0,
    ];
    solid.transform_4x4(&matrix)?;
    Ok(solid)
}

/// Keep, of a swept solid, the material on this side's cap: a planar cap
/// trims by a half-space, a body cap subtracts a copy of the bound body and
/// keeps the lump the profile starts in. A flat cap leaves the sweep as it
/// is — the sweep already ends flat where it was asked to.
fn apply_cap(
    context: &CadContext,
    mut solid: SmBrep,
    cap: Cap,
    p_ref: [f64; 3],
    cover: BBox3,
) -> Result<Vec<SmBrep>, SmError> {
    match cap {
        Cap::Flat => Ok(vec![solid]),
        Cap::Plane { origin, normal } => {
            let tool = half_space(origin, normal, cover)?;
            solid.boolean_intersection(tool)?;
            Ok(vec![solid])
        }
        Cap::Body(bound) => {
            let before = solid.volume(1e-9)?;
            let tool = context
                .with_brep(bound, SmBrep::try_clone)
                .ok_or_else(|| invalid(format!("the bound body {bound} is not in the context")))?
                .map_err(|error| invalid(format!("the bound body could not be copied: {error}")))?;
            solid.boolean_difference(tool)?;
            let after = solid.volume(1e-9)?;
            if (before - after).abs() <= 1e-9 * before.abs().max(1e-12) {
                return Err(invalid("the up-to body does not intersect the extrusion"));
            }
            let snapshot = solid.inspect(false)?;
            if hangs_together(&snapshot).is_ok() {
                return Ok(vec![solid]);
            }
            // Keep the lump the profile starts in; the rest lies past the
            // bound body.
            let mut kept = Vec::new();
            for lump in solid.split_lumps()? {
                let bbox = lump.bbox(false)?;
                let tol = 1e-6;
                let holds = bbox
                    .min
                    .iter()
                    .zip(bbox.max.iter())
                    .zip(p_ref.iter())
                    .all(|((lo, hi), p)| *lo - tol <= *p && *p <= *hi + tol);
                if holds {
                    kept.push(lump);
                }
            }
            if kept.is_empty() {
                return Err(invalid(
                    "the up-to body cuts the extrusion off its own profile",
                ));
            }
            Ok(kept)
        }
    }
}

/// Sweep a face's boundary from `t_lo` to `t_hi` along `u`: forward,
/// backward, or both ways from the face, united. The span actually swept is
/// returned with the solid: it can overshoot the asked interval on the side
/// the face itself lies, which the caller trims.
fn sweep_face_span(
    brep: &SmBrep,
    raw_face: u32,
    u: [f64; 3],
    t_lo: f64,
    t_hi: f64,
) -> Result<(SmBrep, f64, f64), SmError> {
    let mut pieces: Vec<SmBrep> = Vec::new();
    let s_hi = t_hi.max(0.0);
    let s_lo = t_lo.min(0.0);
    if s_hi > 0.0 {
        pieces.push(brep.face_linear_sweep(raw_face, u, s_hi, true)?);
    }
    if s_lo < 0.0 {
        pieces.push(brep.face_linear_sweep(raw_face, u.map(|x| -x), -s_lo, true)?);
    }
    if pieces.is_empty() {
        return Err(invalid(
            "the bounds of the extrusion leave nothing to extrude",
        ));
    }
    let mut solid = pieces.remove(0);
    for piece in pieces {
        solid.boolean_union(piece)?;
    }
    Ok((solid, s_lo, s_hi))
}

/// Sweep edges from `t_lo` to `t_hi` along `u`, as sheets. Like
/// [`sweep_face_span`], the swept span can overshoot on the profile's side.
fn sweep_edge_span(
    brep: &SmBrep,
    raw: &[u32],
    u: [f64; 3],
    t_lo: f64,
    t_hi: f64,
) -> Result<(SmBrep, f64, f64), SmError> {
    let mut pieces: Vec<SmBrep> = Vec::new();
    let s_hi = t_hi.max(0.0);
    let s_lo = t_lo.min(0.0);
    if s_hi > 0.0 {
        pieces.push(brep.sweep_edges(raw, u, s_hi, false)?);
    }
    if s_lo < 0.0 {
        pieces.push(brep.sweep_edges(raw, u.map(|x| -x), -s_lo, false)?);
    }
    if pieces.is_empty() {
        return Err(invalid(
            "the bounds of the extrusion leave nothing to extrude",
        ));
    }
    let mut sheet = pieces.remove(0);
    for piece in pieces {
        sheet.boolean_union(piece)?;
    }
    Ok((sheet, s_lo, s_hi))
}

/// `@opExtrude(context, id, definition)`, as `geomOperations.fs` documents
/// it.
pub fn extrude(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let spec = match Spec::parse(&operation) {
        Ok(spec) => spec,
        Err(result) => return result,
    };
    let entities = match operation.entities(kernel, "entities") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    if entities.is_empty() {
        return BuiltinResult::Error("`entities` resolves to nothing to extrude".into());
    }
    let transform = match operation.member("transform") {
        None => None,
        Some(value) => match transform_matrix(&value) {
            Some(matrix) => Some(matrix),
            None => {
                return BuiltinResult::Error("`transform` must be a Transform".into());
            }
        },
    };
    // Gather the profiles, each once.
    let mut profiles: Vec<Profile> = Vec::new();
    let mut seen_bodies: std::collections::BTreeSet<BodyId> = std::collections::BTreeSet::new();
    let mut seen_entities: std::collections::BTreeSet<(BodyId, crate::naming::EntityTag)> =
        std::collections::BTreeSet::new();
    for entity in &entities {
        let body = entity.body();
        match entity {
            EntityRef::Body(_) => {
                if let Some(region) = operation.context.region(body) {
                    if seen_bodies.insert(body) {
                        let normal = operation
                            .context
                            .body_sketch(body)
                            .map(|sketch| sketch.plane.normal)
                            .and_then(unit);
                        profiles.push(Profile::Region {
                            body,
                            region,
                            normal,
                        });
                    }
                    continue;
                }
                if spec.surface {
                    // A whole wire (or sheet) body: sweep all of its edges.
                    if seen_bodies.insert(body) {
                        let Some(view) = operation.context.topology(body) else {
                            return BuiltinResult::Error(format!("{body} has no topology"));
                        };
                        let raw: Vec<u32> = view
                            .snapshot()
                            .edges
                            .iter()
                            .map(|edge| edge.index)
                            .collect();
                        if raw.is_empty() {
                            return BuiltinResult::Error(format!("{body} has no edges to sweep"));
                        }
                        profiles.push(Profile::Edges { body, raw });
                    }
                    continue;
                }
                return operation.unimplemented(
                    "a body that is neither a sketch region nor swept as a surface",
                );
            }
            EntityRef::Entity {
                kind: EntityKind::Face,
                tag,
                ..
            } => {
                if let Some(region) = operation.context.region(body) {
                    if seen_bodies.insert(body) {
                        let normal = operation
                            .context
                            .body_sketch(body)
                            .map(|sketch| sketch.plane.normal)
                            .and_then(unit);
                        profiles.push(Profile::Region {
                            body,
                            region,
                            normal,
                        });
                    }
                    continue;
                }
                if spec.surface {
                    return operation.unimplemented("a face swept into a sheet: only edges sweep");
                }
                if !seen_entities.insert((body, *tag)) {
                    continue;
                }
                let Some(view) = operation.context.topology(body) else {
                    return BuiltinResult::Error(format!("{body} has no topology"));
                };
                let Some(face) = view.entity(EntityKind::Face, *tag) else {
                    return BuiltinResult::Error("the face is not in the context".into());
                };
                let Some(raw) = face.raw.first().map(|raw| raw.index) else {
                    return BuiltinResult::Error("the face has no geometry".into());
                };
                let Some(info) = view
                    .snapshot()
                    .faces
                    .iter()
                    .find(|face_info| face_info.index == raw)
                else {
                    return BuiltinResult::Error("the face has no geometry".into());
                };
                let (origin, normal) = match info.surface {
                    SurfaceParams::Plane { origin, normal, .. } if info.is_planar => {
                        (origin, normal)
                    }
                    SurfaceParams::Freeform {
                        point,
                        normal,
                        is_planar: true,
                    } => (point, normal),
                    _ => {
                        return operation.unimplemented(
                            "a face that is not planar: only planar faces extrude yet",
                        );
                    }
                };
                let normal = if info.orientation_same {
                    normal
                } else {
                    normal.map(|x| -x)
                };
                profiles.push(Profile::Face {
                    body,
                    raw,
                    origin,
                    normal,
                });
            }
            EntityRef::Entity {
                kind: EntityKind::Edge,
                tag,
                ..
            } => {
                if !spec.surface {
                    return operation
                        .unimplemented("an edge extruded into a solid: edges sweep into sheets");
                }
                if !seen_entities.insert((body, *tag)) {
                    continue;
                }
                let Some(view) = operation.context.topology(body) else {
                    return BuiltinResult::Error(format!("{body} has no topology"));
                };
                let Some(edge) = view.entity(EntityKind::Edge, *tag) else {
                    return BuiltinResult::Error("the edge is not in the context".into());
                };
                let raw: Vec<u32> = edge.raw.iter().map(|raw| raw.index).collect();
                profiles.push(Profile::Edges { body, raw });
            }
            EntityRef::Entity { .. } => {
                return operation.unimplemented("a vertex as the profile");
            }
        }
    }

    let mut made: Vec<BodyId> = Vec::new();
    for profile in &profiles {
        match build_profile(&operation, kernel, &spec, profile, transform.as_ref()) {
            Ok(bodies) => made.extend(bodies),
            Err(result) => {
                // Bodies already made belong to this operation; take them
                // back so a caught error leaves nothing of this call behind.
                for body in made {
                    operation.context.remove_body(body);
                }
                return result;
            }
        }
    }
    BuiltinResult::Value(Value::Undefined)
}

/// Build one profile's bodies and put them into the context.
fn build_profile(
    operation: &Operation<'_>,
    kernel: &CadKernel,
    spec: &Spec,
    profile: &Profile,
    transform: Option<&[f64; 16]>,
) -> Result<Vec<BodyId>, BuiltinResult> {
    let context = operation.context;
    // The profile's reference point, box, and default direction, with any
    // pattern transform the standard library passed applied to the region.
    let region: Option<Region> = match profile {
        Profile::Region { region, .. } => {
            let mut region = (**region).clone();
            if let Some(matrix) = transform {
                region = crate::context::transform_region(&region, matrix).ok_or_else(|| {
                    operation.unimplemented(
                        "with a transform under which a circle of the profile does not stay one",
                    )
                })?;
            }
            Some(region)
        }
        _ => {
            if transform.is_some() {
                return Err(
                    operation.unimplemented("a face or edge extrusion under a pattern transform")
                );
            }
            None
        }
    };
    let (p_ref, profile_box, default_direction) = match (profile, &region) {
        (Profile::Region { .. }, Some(region)) => {
            let mut bbox = zero_bbox();
            let mut first = None;
            for curve in region.loops.iter().flatten() {
                curve_bbox(curve, &mut bbox);
                if first.is_none() {
                    first = Some(match curve {
                        CurveInput::Line { start, .. } => *start,
                        CurveInput::CircleArc { center, .. }
                        | CurveInput::EllipseArc { center, .. } => *center,
                        CurveInput::FitSpline { points, .. } => {
                            points.first().copied().unwrap_or([0.0; 3])
                        }
                    });
                }
            }
            (
                first.unwrap_or([0.0; 3]),
                bbox,
                match profile {
                    Profile::Region { normal, .. } => *normal,
                    _ => None,
                },
            )
        }
        (
            Profile::Face {
                body,
                origin,
                normal,
                ..
            },
            _,
        ) => {
            let bbox = context.bounding_box_with(*body, false).unwrap_or(BBox3 {
                min: *origin,
                max: *origin,
            });
            (*origin, bbox, Some(*normal))
        }
        (Profile::Edges { body, .. }, _) => {
            let bbox = context
                .bounding_box_with(*body, false)
                .ok_or_else(|| BuiltinResult::Error(format!("{body} has no geometry")))?;
            let center = [
                (bbox.min[0] + bbox.max[0]) / 2.0,
                (bbox.min[1] + bbox.max[1]) / 2.0,
                (bbox.min[2] + bbox.max[2]) / 2.0,
            ];
            (center, bbox, None)
        }
        (Profile::Region { .. }, None) => {
            return Err(BuiltinResult::Error("the region went away".into()));
        }
    };
    let u = match spec.direction.or(default_direction).and_then(unit) {
        Some(u) => u,
        None => {
            return Err(BuiltinResult::Error(
                "the profile gives no direction to extrude along: pass `direction`".into(),
            ));
        }
    };
    // A region moved by a pattern transform extrudes along the moved way.
    let u = if let (Some(matrix), Some(_)) = (transform, &region) {
        let linear = |v: [f64; 3]| {
            [
                matrix[0] * v[0] + matrix[1] * v[1] + matrix[2] * v[2],
                matrix[4] * v[0] + matrix[5] * v[1] + matrix[6] * v[2],
                matrix[8] * v[0] + matrix[9] * v[1] + matrix[10] * v[2],
            ]
        };
        unit(linear(u))
            .ok_or_else(|| BuiltinResult::Error("`transform` flattens `direction`".into()))?
    } else {
        u
    };

    let own_body = match profile {
        Profile::Region { body, .. } | Profile::Face { body, .. } | Profile::Edges { body, .. } => {
            *body
        }
    };
    let mut end = resolve_side(operation, kernel, spec, true, u, p_ref, own_body)?;
    let mut start = resolve_side(operation, kernel, spec, false, u, p_ref, own_body)?;
    // A planar cap must be reached by every profile corner, not just the
    // reference point: the half-space trim can only remove material, so a
    // sweep that stops at the reference point's crossing leaves a flat cap
    // at that one height. Sweep past the farthest corner instead; the trim
    // then cuts the oblique cap exactly.
    if let Cap::Plane { origin, normal } = end.cap {
        end.t = plane_reach(origin, normal, u, profile_box, 1.0, end.t);
    }
    if let Cap::Plane { origin, normal } = start.cap {
        start.t = plane_reach(origin, normal, u, profile_box, -1.0, start.t);
    }
    if end.t - start.t <= 0.0 {
        return Err(BuiltinResult::Error(
            "the bounds of the extrusion leave nothing to extrude".to_string(),
        ));
    }
    let mut cover = profile_box;
    for t in [start.t, end.t] {
        for corner in corners(profile_box) {
            grow(&mut cover, add_scaled(corner, u, t));
        }
    }

    // Sweep, then trim each side that ends on something.
    let solids: Vec<SmBrep> = match (profile, &region) {
        (Profile::Region { .. }, Some(region)) => {
            if let Some((angle, outward)) = spec.draft {
                if !matches!(end.cap, Cap::Flat) || !matches!(start.cap, Cap::Flat) {
                    return Err(
                        operation.unimplemented("a drafted extrusion bounded by a face or a body")
                    );
                }
                let swept = drafted_sweep(region, u, p_ref, start.t, end.t, angle, outward)
                    .map_err(|error| sm_failed("extrude the region with draft", error))?;
                vec![swept]
            } else {
                let curves: Vec<CurveInput> = region
                    .loops
                    .iter()
                    .flatten()
                    .map(|curve| shifted(curve, u, start.t))
                    .collect();
                let swept = SmBrep::linear_sweep(&curves, u, end.t - start.t, true)
                    .map_err(|error| sm_failed("extrude the region", error))?;
                let mut pieces = apply_cap(context, swept, end.cap, p_ref, cover)
                    .map_err(|error| sm_failed("bound the extrusion", error))?;
                let mut trimmed = Vec::new();
                for piece in pieces.drain(..) {
                    trimmed.extend(
                        apply_cap(context, piece, start.cap, p_ref, cover)
                            .map_err(|error| sm_failed("bound the extrusion", error))?,
                    );
                }
                trimmed
            }
        }
        (Profile::Face { body, raw, .. }, _) => {
            if spec.draft.is_some() {
                return Err(operation.unimplemented("a drafted face extrusion"));
            }
            let (swept, s_lo, s_hi) = context
                .with_brep(*body, |brep| sweep_face_span(brep, *raw, u, start.t, end.t))
                .ok_or_else(|| BuiltinResult::Error(format!("{body} is not a body")))?
                .map_err(|error| sm_failed("extrude the face", error))?;
            // The sweep can overshoot the asked interval on the profile's
            // side: trim to the exact caps.
            let end_cap = exact_cap(end, s_hi, p_ref, u, true);
            let start_cap = exact_cap(start, s_lo, p_ref, u, false);
            let mut pieces = apply_cap(context, swept, end_cap, p_ref, cover)
                .map_err(|error| sm_failed("bound the extrusion", error))?;
            let mut trimmed = Vec::new();
            for piece in pieces.drain(..) {
                trimmed.extend(
                    apply_cap(context, piece, start_cap, p_ref, cover)
                        .map_err(|error| sm_failed("bound the extrusion", error))?,
                );
            }
            trimmed
        }
        (Profile::Edges { body, raw }, _) => {
            if spec.draft.is_some() {
                return Err(operation.unimplemented("a drafted surface extrusion"));
            }
            let (swept, s_lo, s_hi) = context
                .with_brep(*body, |brep| sweep_edge_span(brep, raw, u, start.t, end.t))
                .ok_or_else(|| BuiltinResult::Error(format!("{body} is not a body")))?
                .map_err(|error| sm_failed("extrude the edges", error))?;
            let end_cap = exact_cap(end, s_hi, p_ref, u, true);
            let start_cap = exact_cap(start, s_lo, p_ref, u, false);
            let mut pieces = apply_cap(context, swept, end_cap, p_ref, cover)
                .map_err(|error| sm_failed("bound the extrusion", error))?;
            let mut trimmed = Vec::new();
            for piece in pieces.drain(..) {
                trimmed.extend(
                    apply_cap(context, piece, start_cap, p_ref, cover)
                        .map_err(|error| sm_failed("bound the extrusion", error))?,
                );
            }
            trimmed
        }
        (Profile::Region { .. }, None) => {
            return Err(BuiltinResult::Error("the region went away".into()));
        }
    };

    // Only finished bodies enter the context.
    let mut made = Vec::new();
    for solid in solids {
        let body = context
            .add_body_with(
                operation.id.clone(),
                BodyOptions::default(),
                NewBody::Brep(solid),
            )
            .map_err(|error| sm_failed("keep the extruded body", error))?;
        if !spec.surface && context.body_kind(body) != Some(BodyKind::Solid) {
            context.remove_body(body);
            return Err(
                operation.unimplemented("when the profile sweeps to a body that is not a solid")
            );
        }
        // A body bound can leave several lumps: one body each, as Onshape
        // keeps them.
        split_lumps_if_needed(context, body, &operation.id)?;
        made.push(body);
    }
    Ok(made)
}

/// The cap to trim a swept span with on one side. The span `[s_lo, s_hi]`
/// already ends flat at its own ends; where the side's `t` falls inside the
/// span, a flat cap becomes a plane square to the direction at `t`.
fn exact_cap(side: Side, span_end: f64, p_ref: [f64; 3], u: [f64; 3], end: bool) -> Cap {
    match side.cap {
        Cap::Flat => {
            let overshoots = if end {
                side.t < span_end - 1e-12
            } else {
                side.t > span_end + 1e-12
            };
            if overshoots {
                let origin = add_scaled(p_ref, u, side.t);
                let normal = if end { u } else { u.map(|x| -x) };
                Cap::Plane { origin, normal }
            } else {
                Cap::Flat
            }
        }
        cap => cap,
    }
}
