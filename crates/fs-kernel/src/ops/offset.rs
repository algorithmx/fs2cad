//! `@opOffsetFace`: a direct-edit face offset with neighbor re-intersection.
//!
//! The offset of a face by `d` moves its surface by `d` along the material
//! normal and re-intersects the neighboring faces. That is computed with
//! exact boolean tools built from the face itself:
//!
//! * a planar face: the face's own boundary swept by `|d|` along its normal,
//!   united with the body (offset outward) or subtracted from it (inward);
//! * a cylinder, sphere or cone face: the shell between the surface and its
//!   offset surface (radius `r ± d`, or `r ± d / cos(semi-angle)`), bounded
//!   to the face's extent along the axis, united or subtracted.
//!
//! Which side of the surface holds the material is decided geometrically:
//! the candidate whose boolean moves the volume the right way (up for a
//! positive offset, down for a negative one) is the offset; the other
//! candidate leaves the volume untouched. This needs no orientation
//! metadata, which ADR-023 found unreliable.

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use smlib::{CurveInput, SmBrep, SmError, SurfaceParams, TopoSnapshot};

use crate::context::{BodyId, BodyKind, CadContext, EntityRef};
use crate::naming::{EntityKind, EntityTag};
use crate::CadKernel;

use super::{add_scaled, cross, dot, invalid, sm_failed, sub, unit, Operation};

/// Which boolean applies a candidate tool, and the tool itself.
enum Candidate {
    Union(SmBrep),
    Difference(SmBrep),
}

/// A local frame with +Z along `z` at `origin`, as the 4×4 SMLib takes.
fn frame_matrix(origin: [f64; 3], z: [f64; 3]) -> Result<[f64; 16], SmError> {
    let helper = if z[0].abs() <= z[1].abs() && z[0].abs() <= z[2].abs() {
        [1.0, 0.0, 0.0]
    } else if z[1].abs() <= z[2].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let x = unit(cross(z, helper)).ok_or_else(|| invalid("degenerate frame"))?;
    let y = cross(z, x);
    Ok([
        x[0], y[0], z[0], origin[0], //
        x[1], y[1], z[1], origin[1], //
        x[2], y[2], z[2], origin[2], //
        0.0, 0.0, 0.0, 1.0,
    ])
}

/// A cylinder of `radius` on the axis (`origin`, `axis`), from `t0` to `t1`
/// along it.
fn cylinder_span(
    origin: [f64; 3],
    axis: [f64; 3],
    radius: f64,
    t0: f64,
    t1: f64,
) -> Result<SmBrep, SmError> {
    let mut cylinder = SmBrep::cylinder([0.0, 0.0, 0.0], radius, t1 - t0)?;
    cylinder.transform_4x4(&frame_matrix(add_scaled(origin, axis, t0), axis)?)?;
    Ok(cylinder)
}

/// A cone frustum on the axis, from `t0` to `t1` along it, of radius
/// `r0 + t * slope` at `t`.
fn cone_span(
    origin: [f64; 3],
    axis: [f64; 3],
    r0: f64,
    slope: f64,
    t0: f64,
    t1: f64,
) -> Result<SmBrep, SmError> {
    let base = r0 + t0 * slope;
    if base <= 0.0 {
        return Err(invalid("the offset cone would turn inside out"));
    }
    // A taper extrude of the base circle: a positive draft angle narrows
    // along the sweep, so the cone's own slope is a negative draft.
    let circle = CurveInput::full_circle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], base);
    let draft = -slope.atan().to_degrees();
    let mut cone = SmBrep::taper_extrude(&[circle], t1 - t0, draft, true)?;
    cone.transform_4x4(&frame_matrix(add_scaled(origin, axis, t0), axis)?)?;
    Ok(cone)
}

/// A box around the axis covering `radius` around it, from `t0` to `t1`.
fn axial_slab(
    origin: [f64; 3],
    axis: [f64; 3],
    radius: f64,
    t0: f64,
    t1: f64,
) -> Result<SmBrep, SmError> {
    let side = 4.0 * radius + 1.0;
    let mut slab = SmBrep::box_solid([-side / 2.0, -side / 2.0, 0.0], side, side, t1 - t0)?;
    slab.transform_4x4(&frame_matrix(add_scaled(origin, axis, t0), axis)?)?;
    Ok(slab)
}

/// The extent of a face along an axis, from the sample points of its edges.
/// `None` when the face has no edges (a closed periodic face).
fn face_extent(
    snapshot: &TopoSnapshot,
    face: usize,
    origin: [f64; 3],
    axis: [f64; 3],
) -> Option<(f64, f64)> {
    let info = snapshot.faces.iter().find(|f| f.index == u32_at(face))?;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for edge in &info.loop_edge_indices {
        let Some(edge_info) = snapshot.edges.iter().find(|e| e.index == *edge) else {
            continue;
        };
        for point in [
            edge_info.start_point,
            edge_info.mid_point,
            edge_info.end_point,
        ] {
            let t = dot(sub(point, origin), axis);
            lo = lo.min(t);
            hi = hi.max(t);
        }
    }
    (lo.is_finite() && hi.is_finite() && hi > lo).then_some((lo, hi))
}

fn u32_at(index: usize) -> u32 {
    u32::try_from(index).unwrap_or(u32::MAX)
}

/// The candidate tools of an offset of the face `raw` (index in the body's
/// snapshot) by `distance`. The first candidate that moves the body's
/// volume the right way is the offset.
fn candidates(
    brep: &SmBrep,
    snapshot: &TopoSnapshot,
    raw: u32,
    distance: f64,
) -> Result<Vec<Candidate>, SmError> {
    let Some(info) = snapshot.faces.iter().find(|f| f.index == raw) else {
        return Err(invalid("the face is not in the body"));
    };
    let magnitude = distance.abs();
    let add = distance > 0.0;
    match info.surface {
        SurfaceParams::Plane { .. } | SurfaceParams::Freeform { .. } => {
            if !info.is_planar {
                return Err(invalid("only a planar face offsets this way"));
            }
            let normal = info.outward_normal();
            let outward = brep.face_linear_sweep(raw, normal, magnitude, true)?;
            let inward = brep.face_linear_sweep(raw, normal.map(|x| -x), magnitude, true)?;
            Ok(if add {
                vec![Candidate::Union(outward), Candidate::Union(inward)]
            } else {
                vec![
                    Candidate::Difference(outward),
                    Candidate::Difference(inward),
                ]
            })
        }
        SurfaceParams::Cylinder {
            origin,
            axis,
            radius,
            ..
        } => {
            let axis = unit(axis).ok_or_else(|| invalid("the cylinder has no axis"))?;
            let (t0, t1) = face_extent(snapshot, usize_of(raw), origin, axis)
                .ok_or_else(|| invalid("the cylindrical face has no extent along its axis"))?;
            let shell = |r_in: f64, r_out: f64| -> Result<SmBrep, SmError> {
                let mut outer = cylinder_span(origin, axis, r_out, t0, t1)?;
                outer.boolean_difference(cylinder_span(origin, axis, r_in, t0, t1)?)?;
                Ok(outer)
            };
            Ok(if add {
                vec![
                    Candidate::Union(shell(radius, radius + magnitude)?),
                    Candidate::Union(shell(radius - magnitude, radius)?),
                ]
            } else {
                vec![
                    Candidate::Difference(shell(radius - magnitude, radius)?),
                    Candidate::Difference(shell(radius, radius + magnitude)?),
                ]
            })
        }
        SurfaceParams::Sphere { center, radius, .. } => {
            let shell = |r_in: f64, r_out: f64| -> Result<SmBrep, SmError> {
                let mut outer = SmBrep::sphere(center, r_out)?;
                outer.boolean_difference(SmBrep::sphere(center, r_in)?)?;
                Ok(outer)
            };
            // A face bounded by edges covers only part of the sphere: bound
            // the shell to the face's extent along the polar axis.
            let trim = match info.surface {
                SurfaceParams::Sphere { axis, .. } => unit(axis)
                    .and_then(|axis| face_extent(snapshot, usize_of(raw), center, axis))
                    .map(|(t0, t1)| (unit(axis).unwrap_or([0.0, 0.0, 1.0]), t0, t1)),
                _ => None,
            };
            let bounded = |r_in: f64, r_out: f64| -> Result<SmBrep, SmError> {
                let mut shell = shell(r_in, r_out)?;
                if let Some((axis, t0, t1)) = trim {
                    shell.boolean_intersection(axial_slab(center, axis, r_out, t0, t1)?)?;
                }
                Ok(shell)
            };
            Ok(if add {
                vec![
                    Candidate::Union(bounded(radius, radius + magnitude)?),
                    Candidate::Union(bounded(radius - magnitude, radius)?),
                ]
            } else {
                vec![
                    Candidate::Difference(bounded(radius - magnitude, radius)?),
                    Candidate::Difference(bounded(radius, radius + magnitude)?),
                ]
            })
        }
        SurfaceParams::Cone {
            origin,
            axis,
            base_radius,
            semi_angle_deg,
            ..
        } => {
            let axis = unit(axis).ok_or_else(|| invalid("the cone has no axis"))?;
            let semi = semi_angle_deg.to_radians();
            let slope = semi.tan();
            // Offsetting the surface by d moves its radius by d / cos(semi).
            let shift = magnitude / semi.cos().max(1e-9);
            let (t0, t1) = face_extent(snapshot, usize_of(raw), origin, axis)
                .ok_or_else(|| invalid("the conical face has no extent along its axis"))?;
            let shell = |shift_in: f64, shift_out: f64| -> Result<SmBrep, SmError> {
                let mut outer = cone_span(origin, axis, base_radius + shift_out, slope, t0, t1)?;
                outer.boolean_difference(cone_span(
                    origin,
                    axis,
                    base_radius + shift_in,
                    slope,
                    t0,
                    t1,
                )?)?;
                Ok(outer)
            };
            Ok(if add {
                vec![
                    Candidate::Union(shell(0.0, shift)?),
                    Candidate::Union(shell(-shift, 0.0)?),
                ]
            } else {
                vec![
                    Candidate::Difference(shell(-shift, 0.0)?),
                    Candidate::Difference(shell(0.0, shift)?),
                ]
            })
        }
        _ => Err(invalid(
            "only planar, cylindrical, spherical and conical faces offset",
        )),
    }
}

fn usize_of(index: u32) -> usize {
    usize::try_from(index).unwrap_or(usize::MAX)
}

/// Apply the offset of one face to a copy of its body. The candidate whose
/// boolean moves the volume the right way wins; the body itself is only
/// replaced once a candidate has been chosen.
fn offset_body(
    context: &CadContext,
    body: BodyId,
    tag: EntityTag,
    distance: f64,
) -> Result<SmBrep, BuiltinResult> {
    let (raw, snapshot) = context
        .topology(body)
        .and_then(|view| {
            let face = view.entity(EntityKind::Face, tag)?;
            let raw = face.raw.first()?.index;
            Some((raw, view.snapshot().clone()))
        })
        .ok_or_else(|| BuiltinResult::Error(format!("the face is not on {body}")))?;
    let mut work = context
        .with_brep(body, SmBrep::try_clone)
        .ok_or_else(|| BuiltinResult::Error(format!("{body} is not a body SMLib can edit")))?
        .map_err(|error| sm_failed("copy the body", error))?;
    let tools = candidates(&work, &snapshot, raw, distance)
        .map_err(|error| sm_failed("build the offset tools", error))?;
    let before = work
        .volume(1e-9)
        .map_err(|error| sm_failed("measure the body", error))?;
    let tolerance = 1e-9 * before.abs().max(1e-12);
    for candidate in tools {
        let (union, tool) = match candidate {
            Candidate::Union(tool) => (true, tool),
            Candidate::Difference(tool) => (false, tool),
        };
        let mut trial = work
            .try_clone()
            .map_err(|error| sm_failed("copy the body", error))?;
        let applied = if union {
            trial.boolean_union(tool)
        } else {
            trial.boolean_difference(tool)
        };
        if applied.is_err() {
            continue;
        }
        let Ok(after) = trial.volume(1e-9) else {
            continue;
        };
        let right = if union {
            after > before + tolerance
        } else {
            after < before - tolerance
        };
        if right {
            work = trial;
            return Ok(work);
        }
    }
    Err(BuiltinResult::Error(format!(
        "SMLib could not offset the face by {distance}: no candidate offset changed the body"
    )))
}

/// `@opOffsetFace(context, id, definition)`, as `geomOperations.fs`
/// documents it: offset each face of `moveFaces` by `offsetDistance` along
/// its material normal, re-intersecting the neighboring faces.
pub fn offset_face(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    for key in ["reFillet", "mergeFaces"] {
        if operation.given(key) {
            return operation.unimplemented(format!("with `{key}`"));
        }
    }
    let Some(distance) = operation.length("offsetDistance") else {
        return BuiltinResult::Error("`offsetDistance` must be a length".into());
    };
    if !distance.is_finite() || distance == 0.0 {
        return BuiltinResult::Error("`offsetDistance` must be a nonzero length".into());
    }
    let faces = match operation.entities(kernel, "moveFaces") {
        Ok(faces) => faces,
        Err(result) => return result,
    };
    if faces.is_empty() {
        return BuiltinResult::Error("`moveFaces` resolves to nothing to offset".into());
    }
    for face in faces {
        let EntityRef::Entity {
            body,
            kind: EntityKind::Face,
            tag,
        } = face
        else {
            return operation.unimplemented("offsetting something that is not a face");
        };
        if operation.context.body_kind(body) != Some(BodyKind::Solid) {
            return operation.unimplemented("offsetting a face of a body that is not a solid");
        }
        let moved = match offset_body(operation.context, body, tag, distance) {
            Ok(moved) => moved,
            Err(result) => return result,
        };
        // The body is replaced only now, whole, through the feature's
        // copy-on-write: a failed offset above left it untouched.
        let mut slot = Some(moved);
        let swapped = operation.context.edit_body(body, &operation.id, |brep| {
            let replacement = slot
                .take()
                .ok_or_else(|| invalid("the offset body was already used"))?;
            *brep = replacement;
            Ok(())
        });
        if let Err(error) = swapped {
            return sm_failed("offset the face", error);
        }
    }
    BuiltinResult::Value(Value::Undefined)
}
