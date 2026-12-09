//! `@opBoolean`: union, subtraction, intersection and subtract-complement of
//! solid, sheet and wire bodies.
//!
//! A union merges the bodies that touch and leaves the rest apart, as
//! Onshape does: SMLib is content to make one body of two lumps, so a merge
//! whose result does not hang together is refused and both bodies stay as
//! they were. A subtraction or an intersection may legitimately cut a body
//! into disjoint lumps; SMLib leaves them in one `SmBrep`, and
//! [`split_lumps_if_needed`] separates them into one body per lump, the way
//! Onshape keeps two parts. The first lump (in SMLib's face order) keeps the
//! target's `BodyId` and tags; the others are new bodies whose entities are
//! `CopyOf` the originals, so attribute lineage follows them (ADR-029).

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use smlib::{SmBrep, SmError, TopoSnapshot};

use crate::context::{
    AcceptOutcome, BodyId, BodyKind, BodyOptions, Boolean, BooleanError, CadContext, NewBody,
};
use crate::naming::Id;
use crate::CadKernel;

use super::{invalid, sm_failed, Operation};

/// Whether the faces of a body hang together: every two of them joined by a
/// chain of edges they share. SMLib makes one body of two lumps where Onshape
/// keeps two bodies.
pub(super) fn hangs_together(snapshot: &TopoSnapshot) -> Result<(), AcceptOutcome> {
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

/// Separate a body SMLib left in several disjoint lumps into one body per
/// lump. The lump first in SMLib's face order keeps the body's identity; the
/// rest are added as new bodies created by `by`. A body that hangs together,
/// a wire body, and a point body are left alone.
pub(crate) fn split_lumps_if_needed(
    context: &CadContext,
    body: BodyId,
    by: &Id,
) -> Result<(), BuiltinResult> {
    let Some(view) = context.topology(body) else {
        return Ok(());
    };
    if view.snapshot().faces.is_empty() || hangs_together(view.snapshot()).is_ok() {
        return Ok(());
    }
    drop(view);
    let lumps = context
        .with_brep(body, SmBrep::split_lumps)
        .ok_or_else(|| BuiltinResult::Error(format!("{body} is not a body SMLib can split")))?
        .map_err(|error| sm_failed("split the body into its lumps", error))?;
    let mut lumps = lumps.into_iter();
    let Some(first) = lumps.next() else {
        return Ok(());
    };
    if context
        .edit_body(body, by, |brep| {
            *brep = first;
            Ok(())
        })
        .is_err()
    {
        return Err(BuiltinResult::Error(format!(
            "SMLib could not keep the first lump of {body}"
        )));
    }
    for lump in lumps {
        if let Err(error) =
            context.add_body_with(by.clone(), BodyOptions::default(), NewBody::Brep(lump))
        {
            return Err(sm_failed("keep a lump of the split body", error));
        }
    }
    Ok(())
}

/// Join the bodies of a union: every body is merged into the first before it
/// that it touches, and so loses its identity to it. Targets keep their
/// identities and are not merged with each other — unless `grouping` asks
/// for it — a tool joins the first target it touches, or, with no targets,
/// the other tools. Bodies that do not touch stay apart, as in Onshape: a
/// merge whose result does not hang together is refused and both bodies are
/// left as they were. A refusal is the two bodies not touching; a failure of
/// SMLib is a failure of the union.
fn unite(
    context: &CadContext,
    by: &Id,
    targets: &[BodyId],
    tools: &[BodyId],
    grouping: bool,
) -> Result<(), SmError> {
    // Grouping: targets that touch each other become one body first, so the
    // union treats them as one part, as a body-creating feature expects.
    if grouping {
        let mut kept: Vec<BodyId> = targets.to_vec();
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
    }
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
/// as a copy, so that it is there for the next base. A result in several
/// lumps is separated into one body per lump.
fn with_each(
    context: &CadContext,
    base: BodyId,
    tools: &[BodyId],
    op: Boolean,
    by: &Id,
) -> Result<(), BuiltinResult> {
    for tool in tools {
        // A body is not worked on itself.
        if *tool == base {
            continue;
        }
        match context.boolean_with(base, *tool, op, by, true, |_| Ok(())) {
            Ok(()) => split_lumps_if_needed(context, base, by)?,
            Err(BooleanError::Refused) => {}
            Err(BooleanError::Sm(error)) => {
                return Err(sm_failed("apply the boolean", error));
            }
        }
    }
    Ok(())
}

fn remove_each(context: &CadContext, bodies: &[BodyId]) -> Result<(), SmError> {
    bodies.iter().try_for_each(|body| {
        context
            .remove_body(*body)
            .then_some(())
            .ok_or_else(|| invalid(format!("{body} could not be removed")))
    })
}

/// The union of `tools` as one internal body, for `SUBTRACT_COMPLEMENT`.
/// The tools themselves are not touched: every merge works on copies. The
/// caller removes the result.
fn tool_union(context: &CadContext, tools: &[BodyId], by: &Id) -> Result<BodyId, BuiltinResult> {
    let Some((first, rest)) = tools.split_first() else {
        return Err(BuiltinResult::Error(
            "`tools` must resolve to a body".into(),
        ));
    };
    let union = context
        .copy_body(*first, by.clone(), None)
        .map_err(|error| sm_failed("copy a tool body", error))?;
    for tool in rest {
        if *tool == *first {
            continue;
        }
        match context.boolean_with(union, *tool, Boolean::Union, by, true, |_| Ok(())) {
            Ok(()) => {}
            Err(BooleanError::Refused) => {}
            Err(BooleanError::Sm(error)) => {
                context.remove_body(union);
                return Err(sm_failed("join the tool bodies", error));
            }
        }
    }
    Ok(union)
}

/// `@opBoolean(context, id, definition)`, as `geomOperations.fs` documents
/// it: union, subtraction, intersection and subtract-complement, `keepTools`,
/// `targetsAndToolsNeedGrouping`, and — with `allowSheets` — sheet and wire
/// bodies, which SMLib's non-manifold boolean trims like solids.
pub fn boolean(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let Some(kind) = operation.member_name("operationType") else {
        return BuiltinResult::Error("`operationType` must be a BooleanOperationType".into());
    };
    // Joining sheets into a solid is not built. `eraseImprintedEdges` asks
    // that the edges a join of sheets left be cleaned up: no sheets are
    // joined here, so there are none.
    for key in ["makeSolid", "detectAdjacencyForSheets", "recomputeMatches"] {
        if operation.given(key) {
            return operation.unimplemented(format!("with `{key}`"));
        }
    }
    let keep_tools = operation.flag("keepTools", false);
    let grouping = operation.flag("targetsAndToolsNeedGrouping", false);
    let allow_sheets = operation.flag("allowSheets", false);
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
    let kind_of = |body: BodyId| operation.context.body_kind(body);
    if tools
        .iter()
        .chain(&targets)
        .any(|body| kind_of(*body).is_none())
    {
        return BuiltinResult::Error("a boolean operand is not in the context".into());
    }
    if !allow_sheets
        && tools
            .iter()
            .chain(&targets)
            .any(|body| kind_of(*body) != Some(BodyKind::Solid))
    {
        return operation.unimplemented("on a body that is not a solid, without `allowSheets`");
    }
    // Subtraction and intersection are defined on solid tools; a sheet or
    // wire tool has no inside to take away or keep.
    if matches!(
        kind.as_str(),
        "SUBTRACTION" | "SUBTRACT_COMPLEMENT" | "INTERSECTION"
    ) && tools
        .iter()
        .any(|body| kind_of(*body) != Some(BodyKind::Solid))
    {
        return operation.unimplemented("with a tool that is not a solid");
    }
    let context = operation.context;
    let by = &operation.id;
    let done = match kind.as_str() {
        "UNION" => unite(context, by, &targets, &tools, grouping)
            .map_err(|error| sm_failed("join the bodies", error)),
        "SUBTRACTION" => {
            if targets.is_empty() {
                return BuiltinResult::Error("a subtraction needs `targets`".into());
            }
            let mut cut = Ok(());
            for target in &targets {
                cut = with_each(context, *target, &tools, Boolean::Difference, by);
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
                    remove_each(context, &spent).map_err(|error| sm_failed("cut the bodies", error))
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
                met = with_each(context, *base, &others, Boolean::Intersection, by);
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
                    remove_each(context, &spent)
                        .map_err(|error| sm_failed("intersect the bodies", error))
                }
            })
        }
        // Remove the complement of the union of the tools from every target:
        // what is left of a target is what it shares with the tools.
        "SUBTRACT_COMPLEMENT" => {
            if targets.is_empty() {
                return BuiltinResult::Error("a subtract-complement needs `targets`".into());
            }
            match tool_union(context, &tools, by) {
                Err(result) => return result,
                Ok(union) => {
                    let mut kept = Ok(());
                    for target in &targets {
                        if *target == union {
                            continue;
                        }
                        kept = match context.boolean_with(
                            *target,
                            union,
                            Boolean::Intersection,
                            by,
                            true,
                            |_| Ok(()),
                        ) {
                            Ok(()) => split_lumps_if_needed(context, *target, by),
                            Err(BooleanError::Refused) => Ok(()),
                            Err(BooleanError::Sm(error)) => {
                                Err(sm_failed("intersect the bodies", error))
                            }
                        };
                        if kept.is_err() {
                            break;
                        }
                    }
                    context.remove_body(union);
                    kept.and_then(|()| {
                        let spent: Vec<BodyId> = tools
                            .iter()
                            .copied()
                            .filter(|tool| !targets.contains(tool))
                            .collect();
                        if keep_tools {
                            Ok(())
                        } else {
                            remove_each(context, &spent)
                                .map_err(|error| sm_failed("trim the bodies", error))
                        }
                    })
                }
            }
        }
        other => return operation.unimplemented(format!("with `operationType` {other}")),
    };
    match done {
        Ok(()) => BuiltinResult::Value(Value::Undefined),
        Err(result) => result,
    }
}
