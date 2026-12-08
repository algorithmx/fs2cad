//! The operations of the `M0` slice: what changes the bodies of a context.
//!
//! Each is called by the standard library inside a feature, as
//! `@op…(context, id, definition)`. Every change goes through the context
//! ([`CadContext::add_body_with`], [`CadContext::boolean_with`],
//! [`CadContext::transform_body`], [`CadContext::remove_body`]), so that the
//! feature's frame holds a copy of each body it may have to put back.
//!
//! What is built is what the `M0` gate needs, as a real answer:
//!
//! * `opExtrude`: a blind extrusion of the faces of sketch regions, making
//!   new bodies. Another bound, a draft, or another face to extrude is an
//!   `Unimplemented` error.
//! * `opBoolean`: union, subtraction and intersection of solids. A union
//!   leaves apart the bodies that do not touch, as Onshape does: SMLib is
//!   content to make one body of two lumps. A subtraction or intersection
//!   that leaves nothing of a body is an error here, where Onshape removes
//!   the body.
//! * `opTransform` and `opDeleteBodies`.
//!
//! Where SMLib fails, the operation is a runtime error. The standard
//! library's `defineFeature` catches it, records it as the feature's error,
//! and the feature is rolled back.

use std::collections::BTreeSet;
use std::fmt;

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use fs_interp::Error;
use smlib::{CurveInput, SmBrep, SmError, SmStatus, TopoSnapshot};

use crate::context::{
    transform_region, AcceptOutcome, BodyId, BodyKind, BodyOptions, Boolean, BooleanError,
    CadContext, EntityRef, NewBody,
};
use crate::naming::{id_path, Id};
use crate::{context_arg, direction, id_arg, length_m, length_vector_m, member_name, CadKernel};

/// The operation builtins this module answers. `None` for any other name.
pub(crate) fn builtin(kernel: &CadKernel, name: &str, args: &[Value]) -> Option<BuiltinResult> {
    match name {
        "@opExtrude" => Some(extrude(kernel, args)),
        "@opBoolean" => Some(boolean(kernel, args)),
        "@opTransform" => Some(transform(kernel, args)),
        "@opDeleteBodies" => Some(delete_bodies(kernel, args)),
        _ => None,
    }
}

/// What every operation takes: the context, its own id, and its definition.
struct Operation<'a> {
    context: &'a CadContext,
    id: Id,
    definition: &'a Value,
}

impl<'a> Operation<'a> {
    fn new(args: &'a [Value]) -> Result<Self, BuiltinResult> {
        let Some(context) = context_arg(args) else {
            return Err(BuiltinResult::Error("expects a Context".into()));
        };
        let Some(id) = id_arg(args, 1) else {
            return Err(BuiltinResult::Error(
                "expects an Id, an array of strings".into(),
            ));
        };
        let Some(definition) = args.get(2).filter(|value| value.as_map().is_some()) else {
            return Err(BuiltinResult::Error("expects a definition, a map".into()));
        };
        Ok(Operation {
            context,
            id,
            definition,
        })
    }

    fn member(&self, key: &str) -> Option<Value> {
        self.definition.get(&Value::from(key))
    }

    /// The enum member `key` is given as, by name.
    fn member_name(&self, key: &str) -> Option<String> {
        self.member(key).and_then(|value| member_name(&value))
    }

    /// Whether `key` is given with something that is not left out. The
    /// standard library forwards a feature's whole definition to an
    /// operation, with what was not set in it still there as `false` or a
    /// zero (`"startDepth" : 0`): those count as not given.
    fn given(&self, key: &str) -> bool {
        let Some(value) = self.member(key) else {
            return false;
        };
        if value.is_undefined() || value.as_bool() == Some(false) {
            return false;
        }
        value.as_number().or_else(|| length_m(&value)) != Some(0.0)
    }

    /// The entities the query under `key` resolves to.
    fn entities(&self, kernel: &CadKernel, key: &str) -> Result<Vec<EntityRef>, BuiltinResult> {
        let Some(query) = self.member(key) else {
            return Err(BuiltinResult::Error(format!("`{key}` must be a Query")));
        };
        kernel
            .with_resolver(self.context, |resolver| resolver.resolve(&query))
            .map_err(BuiltinResult::Fail)
    }

    /// The bodies of the entities the query under `key` resolves to, each
    /// once. None where `key` is not given.
    fn bodies(&self, kernel: &CadKernel, key: &str) -> Result<Vec<BodyId>, BuiltinResult> {
        if self.member(key).is_none() {
            return Ok(Vec::new());
        }
        Ok(self
            .entities(kernel, key)?
            .into_iter()
            .map(EntityRef::body)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect())
    }

    /// An `Unimplemented` error: the case `what` of this operation is not
    /// built.
    fn unimplemented(&self, what: impl fmt::Display) -> BuiltinResult {
        BuiltinResult::Fail(Error::unimplemented(format!(
            "{} {what}",
            id_path(&self.id)
        )))
    }
}

/// A runtime error for when SMLib failed at `doing`.
fn sm_failed(doing: &str, error: SmError) -> BuiltinResult {
    BuiltinResult::Error(format!("SMLib could not {doing}: {error}"))
}

fn invalid(message: impl Into<String>) -> SmError {
    SmError::new(SmStatus::InvalidInput, message)
}

/// A direction made unit length. `None` when it has no length.
fn unit(vector: [f64; 3]) -> Option<[f64; 3]> {
    let length = vector.iter().map(|x| x * x).sum::<f64>().sqrt();
    (length.is_finite() && length > 0.0).then_some(vector.map(|x| x / length))
}

// ---------------------------------------------------------------------------
// opExtrude
// ---------------------------------------------------------------------------

/// A direction under the linear part of the 4×4 `matrix`.
fn turned(vector: [f64; 3], matrix: &[f64; 16]) -> [f64; 3] {
    [
        matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
        matrix[4] * vector[0] + matrix[5] * vector[1] + matrix[6] * vector[2],
        matrix[8] * vector[0] + matrix[9] * vector[1] + matrix[10] * vector[2],
    ]
}

/// The curve of a profile, set back by `back` along the extrusion.
fn backed(curve: &CurveInput, along: [f64; 3], back: f64) -> CurveInput {
    let set_back = |point: [f64; 3]| {
        [
            point[0] - back * along[0],
            point[1] - back * along[1],
            point[2] - back * along[2],
        ]
    };
    match curve {
        CurveInput::Line { start, end } => CurveInput::Line {
            start: set_back(*start),
            end: set_back(*end),
        },
        CurveInput::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            start_deg,
            end_deg,
        } => CurveInput::CircleArc {
            center: set_back(*center),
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
            center: set_back(*center),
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
            points: points.iter().map(|point| set_back(*point)).collect(),
            parameters: parameters.clone(),
            start_derivative: *start_derivative,
            end_derivative: *end_derivative,
        },
    }
}

/// `@opExtrude(context, id, definition)`: a blind extrusion of the faces of
/// sketch regions, each into a solid body of its own. The region goes from
/// `startDepth` behind its face to `endDepth` before it, along `direction`,
/// after the `transform` of the definition put it where it is asked for: the
/// standard library moves a profile by a start offset, or by a pattern
/// instance, that way.
fn extrude(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    for key in ["endBound", "startBound"] {
        if let Some(bound) = operation.member_name(key).filter(|bound| bound != "BLIND") {
            return operation.unimplemented(format!("with `{key}` {bound}"));
        }
    }
    // What a blind extrusion of a region has no use for: a bound entity or
    // an offset of its end, a draft, a second direction, symmetry, or a thin
    // wall. A start offset is not among them: the standard library carries it
    // in the transform.
    for key in [
        "endBoundEntity",
        "startBoundEntity",
        "endTranslationalOffset",
        "startTranslationalOffset",
        "isStartBoundOpposite",
        "hasDraft",
        "hasSecondDirection",
        "hasSecondDirectionDraft",
        "hasSecondDirectionOffset",
        "symmetric",
        "midplane",
    ] {
        if operation.given(key) {
            return operation.unimplemented(format!("with `{key}`"));
        }
    }
    if let Some(domain) = operation
        .member_name("domain")
        .filter(|domain| domain != "MODEL")
    {
        return operation.unimplemented(format!("in the {domain} domain"));
    }
    if let Some(kind) = operation
        .member_name("bodyType")
        .filter(|kind| kind != "SOLID")
    {
        return operation.unimplemented(format!("into a {kind} body"));
    }
    if let Some(kind) = operation
        .member_name("operationType")
        .filter(|kind| kind != "NEW")
    {
        return operation.unimplemented(format!("with `operationType` {kind}"));
    }
    // A depth is a length; a bare zero is one too, as the standard library
    // writes it for one that was not set.
    let depth = |key: &str| {
        operation
            .member(key)
            .and_then(|value| value.as_number().or_else(|| length_m(&value)))
    };
    let (Some(end), start) = (depth("endDepth"), depth("startDepth").unwrap_or(0.0)) else {
        return BuiltinResult::Error("`endDepth` must be a length".into());
    };
    if !end.is_finite() || !start.is_finite() || start < 0.0 {
        return BuiltinResult::Error(
            "`endDepth` must be a length and `startDepth` not a negative one".into(),
        );
    }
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
    // A negative depth extrudes the other way.
    let (end, sign) = if end < 0.0 { (-end, -1.0) } else { (end, 1.0) };
    if start + end <= 0.0 {
        return BuiltinResult::Error(
            "`endDepth` and `startDepth` sum to nothing to extrude".into(),
        );
    }
    // The same region is extruded once, however the query hands it over.
    let mut swept = BTreeSet::new();
    for entity in entities {
        let body = entity.body();
        if !swept.insert(body) {
            continue;
        }
        let Some(region) = operation.context.region(body) else {
            return operation.unimplemented(
                "a face that is not the face of a sketch region: only regions a sketch \
                enclosed are extruded yet",
            );
        };
        let mut region = (*region).clone();
        // Without a direction, the way the face points: the normal of the
        // plane its sketch was drawn on. A direction that is there but is
        // no 3D vector is an error, never the plane normal.
        let normal = operation
            .context
            .body_sketch(body)
            .map(|sketch| sketch.plane.normal)
            .and_then(unit);
        let along = match operation.member("direction") {
            Some(value) => match direction(&value).and_then(unit) {
                Some(found) => Some(found),
                None => {
                    return BuiltinResult::Error(
                        "`direction` must be a 3D vector, and not one without length".into(),
                    );
                }
            },
            None => normal,
        };
        let Some(along) = along else {
            return BuiltinResult::Error(
                "the plane of the sketch gives no direction to extrude along".into(),
            );
        };
        let mut along = along.map(|x| x * sign);
        if let Some(matrix) = &transform {
            // The profile as the transform puts it, and the way it runs
            // after it: a translation only moves the profile.
            region = match transform_region(&region, matrix) {
                Some(moved) => moved,
                None => {
                    return operation.unimplemented(
                        "with a transform under which a circle of the profile does not stay one",
                    );
                }
            };
            let Some(moved) = unit(turned(along, matrix)) else {
                return BuiltinResult::Error("`transform` flattens `direction`".into());
            };
            along = moved;
        }
        let profile: Vec<CurveInput> = region
            .loops
            .iter()
            .flatten()
            .map(|curve| backed(curve, along, start))
            .collect();
        // From `startDepth` behind the face to `endDepth` before it.
        let swept = match SmBrep::linear_sweep(&profile, along, start + end, true) {
            Ok(swept) => swept,
            Err(error) => return sm_failed("extrude the region", error),
        };
        let made = match operation.context.add_body_with(
            operation.id.clone(),
            BodyOptions::default(),
            NewBody::Brep(swept),
        ) {
            Ok(made) => made,
            Err(error) => return sm_failed("extrude the region", error),
        };
        // A sweep that did not close into a solid is no extrusion, and must
        // not stay in the context whatever the feature does next.
        if operation.context.body_kind(made) != Some(BodyKind::Solid) {
            operation.context.remove_body(made);
            return operation.unimplemented("when the region sweeps to a body that is not a solid");
        }
    }
    BuiltinResult::Value(Value::Undefined)
}

// ---------------------------------------------------------------------------
// opBoolean
// ---------------------------------------------------------------------------

/// Whether the faces of a body hang together: every two of them joined by a
/// chain of edges they share. SMLib makes one body of two lumps where Onshape
/// keeps two bodies.
fn hangs_together(snapshot: &TopoSnapshot) -> Result<(), AcceptOutcome> {
    if snapshot.faces.is_empty() {
        return Err(AcceptOutcome::Refuse);
    }
    let mut reached = vec![false; snapshot.faces.len()];
    let mut frontier: Vec<u32> = snapshot
        .faces
        .first()
        .map(|face| face.index)
        .into_iter()
        .collect();
    while let Some(face) = frontier.pop() {
        let Some(at) = snapshot.faces.iter().position(|known| known.index == face) else {
            continue;
        };
        if reached.get(at).copied().unwrap_or(true) {
            continue;
        }
        if let Some(seen) = reached.get_mut(at) {
            *seen = true;
        }
        for edge in &snapshot.edges {
            if edge.adjacent_faces.contains(&face) {
                frontier.extend(edge.adjacent_faces.iter().copied());
            }
        }
    }
    reached
        .iter()
        .all(|seen| *seen)
        .then_some(())
        .ok_or(AcceptOutcome::Refuse)
}

/// Join the bodies of a union: every body is merged into the first before it
/// that it touches, and so loses its identity to it. Targets keep their
/// identities and are not merged with each other; a tool joins the first
/// target it touches, or, with no targets, the other tools. Bodies that do
/// not touch stay apart, as in Onshape: SMLib is content to make one body of
/// two lumps, so a merge whose result does not hang together is refused and
/// both bodies are left as they were. A refusal is the two bodies not
/// touching; a failure of SMLib is a failure of the union.
fn unite(
    context: &CadContext,
    by: &Id,
    targets: &[BodyId],
    tools: &[BodyId],
) -> Result<(), SmError> {
    // No targets: the tools are also the targets, and merge with each other
    // as they touch. A body can bring two others into reach of each other,
    // so the merges go on until nothing left touches.
    if targets.is_empty() {
        let mut kept: Vec<BodyId> = tools.to_vec();
        loop {
            let mut merged = false;
            'pairs: for first in 0..kept.len() {
                for second in first.saturating_add(1)..kept.len() {
                    let (Some(a), Some(b)) = (kept.get(first).copied(), kept.get(second).copied())
                    else {
                        continue;
                    };
                    match context.boolean_with(a, b, Boolean::Union, by, false, hangs_together) {
                        Ok(()) => {
                            kept.remove(second);
                            merged = true;
                            break 'pairs;
                        }
                        Err(BooleanError::Refused) => {}
                        Err(BooleanError::Sm(error)) => return Err(error),
                    }
                }
            }
            if !merged {
                break;
            }
        }
        return Ok(());
    }
    // Targets stay their own bodies; each tool joins the first target it
    // touches, and one that touches none stays a body of its own. A tool is
    // never a target for the tools after it: two tools that touch each
    // other, but no target, stay apart as Onshape leaves them.
    for tool in tools {
        if targets.contains(tool) {
            continue;
        }
        for group in targets.iter().copied() {
            match context.boolean_with(group, *tool, Boolean::Union, by, false, hangs_together) {
                Ok(()) => break,
                Err(BooleanError::Refused) => {}
                Err(BooleanError::Sm(error)) => return Err(error),
            }
        }
    }
    Ok(())
}

/// Apply `op` between `base` and each of the `tools`. Each tool is worked on
/// as a copy, so that it is there for the next base. A result that does not
/// hang together is refused: SMLib is content to leave a base in two lumps,
/// where Onshape keeps two bodies.
fn with_each(
    context: &CadContext,
    base: BodyId,
    tools: &[BodyId],
    op: Boolean,
    by: &Id,
) -> Result<(), BooleanError> {
    tools.iter().try_for_each(|tool| {
        // A body is not worked on itself.
        if *tool == base {
            Ok(())
        } else {
            context.boolean_with(base, *tool, op, by, true, hangs_together)
        }
    })
}

fn remove_each(context: &CadContext, bodies: &[BodyId]) -> Result<(), SmError> {
    bodies.iter().try_for_each(|body| {
        context
            .remove_body(*body)
            .then_some(())
            .ok_or_else(|| invalid(format!("{body} could not be removed")))
    })
}

/// `@opBoolean(context, id, definition)`: union, subtraction and
/// intersection of solid bodies, as `geomOperations.fs` documents them.
///
/// A union merges the bodies that touch, and leaves the rest apart. A
/// subtraction removes every tool from every target. An intersection keeps,
/// of each target, what it shares with the tools; with no targets, of the
/// first tool what it shares with the others.
fn boolean(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let Some(kind) = operation.member_name("operationType") else {
        return BuiltinResult::Error("`operationType` must be a BooleanOperationType".into());
    };
    // Joining sheets into a solid, and grouping targets with their tools, are
    // not built. `eraseImprintedEdges` asks that the edges a join of sheets
    // left be cleaned up: no sheets are joined here, so there are none.
    for key in [
        "makeSolid",
        "detectAdjacencyForSheets",
        "recomputeMatches",
        "targetsAndToolsNeedGrouping",
        "allowSheets",
    ] {
        if operation.given(key) {
            return operation.unimplemented(format!("with `{key}`"));
        }
    }
    let keep_tools = operation
        .member("keepTools")
        .and_then(|value| value.as_bool())
        .unwrap_or(false);
    let (tools, targets) = match (
        operation.bodies(kernel, "tools"),
        operation.bodies(kernel, "targets"),
    ) {
        (Ok(tools), Ok(targets)) => (tools, targets),
        (Err(result), _) | (_, Err(result)) => return result,
    };
    if tools.is_empty() {
        return BuiltinResult::Error("`tools` must resolve to at least one body".into());
    }
    if tools
        .iter()
        .chain(&targets)
        .any(|body| operation.context.body_kind(*body) != Some(BodyKind::Solid))
    {
        return operation.unimplemented("on a body that is not a solid");
    }
    let context = operation.context;
    let by = &operation.id;
    let doing = match kind.as_str() {
        "UNION" => "join the bodies",
        "SUBTRACTION" => "cut the bodies",
        _ => "intersect the bodies",
    };
    // What a refusal of the acceptance check means for each operation: a
    // union's two bodies simply did not touch; a subtraction or an
    // intersection that would leave a body in separate lumps is not built.
    let refused = |what: &str| {
        operation.unimplemented(format!(
            "with {what} that would leave the body in separate lumps"
        ))
    };
    let done = match kind.as_str() {
        "UNION" => unite(context, by, &targets, &tools).map_err(|error| sm_failed(doing, error)),
        "SUBTRACTION" => {
            if targets.is_empty() {
                return BuiltinResult::Error("a subtraction needs `targets`".into());
            }
            let mut cut = Ok(());
            for target in &targets {
                cut = match with_each(context, *target, &tools, Boolean::Difference, by) {
                    Ok(()) => Ok(()),
                    Err(BooleanError::Refused) => Err(refused("a subtraction")),
                    Err(BooleanError::Sm(error)) => Err(sm_failed(doing, error)),
                };
                if cut.is_err() {
                    break;
                }
            }
            // The tools served every target: they go, unless they are to be
            // kept or are a target themselves.
            cut.and_then(|()| {
                let spent: Vec<BodyId> = tools
                    .iter()
                    .copied()
                    .filter(|tool| !targets.contains(tool))
                    .collect();
                if keep_tools {
                    Ok(())
                } else {
                    remove_each(context, &spent).map_err(|error| sm_failed(doing, error))
                }
            })
        }
        "INTERSECTION" => {
            let (bases, others): (Vec<BodyId>, Vec<BodyId>) = if targets.is_empty() {
                match tools.split_first() {
                    Some((first, rest)) => (vec![*first], rest.to_vec()),
                    None => return BuiltinResult::Error("`tools` must resolve to a body".into()),
                }
            } else {
                (targets.clone(), tools.clone())
            };
            let mut met = Ok(());
            for base in &bases {
                met = match with_each(context, *base, &others, Boolean::Intersection, by) {
                    Ok(()) => Ok(()),
                    Err(BooleanError::Refused) => Err(refused("an intersection")),
                    Err(BooleanError::Sm(error)) => Err(sm_failed(doing, error)),
                };
                if met.is_err() {
                    break;
                }
            }
            // The others served every base: they go, unless they are to be
            // kept or are a base themselves.
            met.and_then(|()| {
                let spent: Vec<BodyId> = others
                    .iter()
                    .copied()
                    .filter(|other| !bases.contains(other))
                    .collect();
                if keep_tools {
                    Ok(())
                } else {
                    remove_each(context, &spent).map_err(|error| sm_failed(doing, error))
                }
            })
        }
        other => return operation.unimplemented(format!("with `operationType` {other}")),
    };
    match done {
        Ok(()) => BuiltinResult::Value(Value::Undefined),
        Err(result) => result,
    }
}

// ---------------------------------------------------------------------------
// opTransform, opDeleteBodies
// ---------------------------------------------------------------------------

/// A `Transform` as the 4×4 matrix SMLib takes it (row-major, `p' = M p`):
/// the `linear` 3×3, then the `translation`.
fn transform_matrix(value: &Value) -> Option<[f64; 16]> {
    let rows = value.get(&Value::from("linear"))?.as_array()?.clone();
    let [x, y, z] = rows.as_slice() else {
        return None;
    };
    let (x, y, z) = (direction(x)?, direction(y)?, direction(z)?);
    let translation = value
        .get(&Value::from("translation"))
        .and_then(|value| length_vector_m(&value))?;
    Some([
        x[0],
        x[1],
        x[2],
        translation[0], //
        y[0],
        y[1],
        y[2],
        translation[1], //
        z[0],
        z[1],
        z[2],
        translation[2], //
        0.0,
        0.0,
        0.0,
        1.0,
    ])
}

/// `@opTransform(context, id, { "bodies" : Query, "transform" : Transform })`.
fn transform(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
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

/// `@opDeleteBodies(context, id, { "entities" : Query })`: the bodies of the
/// entities, as `geomOperations.fs` documents it.
fn delete_bodies(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let bodies = match operation.bodies(kernel, "entities") {
        Ok(bodies) => bodies,
        Err(result) => return result,
    };
    for body in bodies {
        if !operation.context.remove_body(body) {
            return BuiltinResult::Error(format!("SMLib could not delete {body}"));
        }
    }
    BuiltinResult::Value(Value::Undefined)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fs_interp::value::{map_insert, Map};

    fn a_map(entries: &[(&str, Value)]) -> Value {
        let mut map = Map::new();
        for (key, value) in entries {
            map_insert(&mut map, Value::from(*key), value.clone());
        }
        Value::map(map)
    }

    fn length(metres: f64) -> Value {
        let mut unit = Map::new();
        map_insert(&mut unit, Value::from("meter"), Value::from(1.0));
        let mut value = Map::new();
        map_insert(&mut value, Value::from("value"), Value::from(metres));
        map_insert(&mut value, Value::from("unit"), Value::map(unit));
        Value::map(value)
    }

    fn transform(linear: [[f64; 3]; 3], translation: [f64; 3]) -> Value {
        let rows: Vec<Value> = linear
            .iter()
            .map(|row| Value::array(row.iter().copied().map(Value::from).collect()))
            .collect();
        a_map(&[
            ("linear", Value::array(rows)),
            (
                "translation",
                Value::array(translation.into_iter().map(length).collect()),
            ),
        ])
    }

    #[test]
    fn a_transform_is_read_as_the_matrix_smlib_takes() {
        // A quarter turn about z, then half a metre along x.
        let value = transform(
            [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            [0.5, 0.0, -2.0],
        );
        assert_eq!(
            transform_matrix(&value),
            Some([
                0.0, -1.0, 0.0, 0.5, //
                1.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, -2.0, //
                0.0, 0.0, 0.0, 1.0,
            ])
        );
    }

    #[test]
    fn a_transform_needs_a_square_linear_part_and_a_translation() {
        let identity = transform(
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [0.0; 3],
        );
        assert!(transform_matrix(&identity).is_some());
        // No translation, two rows, a translation that is not lengths.
        assert!(transform_matrix(&Value::Undefined).is_none());
        assert!(transform_matrix(&a_map(&[(
            "linear",
            identity.get(&Value::from("linear")).unwrap(),
        )]))
        .is_none());
        let two_rows = a_map(&[
            (
                "linear",
                Value::array(vec![Value::array(vec![1.0.into(); 3]); 2]),
            ),
            (
                "translation",
                identity.get(&Value::from("translation")).unwrap(),
            ),
        ]);
        assert!(transform_matrix(&two_rows).is_none());
        let direction = a_map(&[
            ("linear", identity.get(&Value::from("linear")).unwrap()),
            ("translation", Value::array(vec![1.0.into(); 3])),
        ]);
        assert!(transform_matrix(&direction).is_none());
    }

    #[test]
    fn a_direction_is_made_unit_length_unless_it_has_none() {
        assert_eq!(unit([0.0, 3.0, 4.0]), Some([0.0, 0.6, 0.8]));
        assert_eq!(unit([0.0; 3]), None);
        assert_eq!(unit([f64::NAN, 1.0, 0.0]), None);
    }
}
