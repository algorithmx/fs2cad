//! `@evApproximateCentroid` and `@evApproximateMassProperties`: centroids,
//! measures and inertia tensors of the entities of a query, per
//! `evaluate.fs`. Volumes come from SMLib's exact integration; faces and
//! edges from the shim's deterministic numeric integration; vertices are
//! exact.

use fs_interp::kernel::{BuiltinResult, Host};
use fs_interp::value::{map_insert, Map, Value};

use crate::context::{BodyKind, CadContext};
use crate::naming::EntityKind;
use crate::CadKernel;

use super::geom::{self, add, coord_system, jacobi_eigen, scale, sub};
use super::{arguments, entities, eval_brep, first_raw, thrown};

/// One entity's contribution: its dimension, measure, centroid and second
/// moments about the world origin (`[Ixx, Iyy, Izz, Iyz, Izx, Ixy]`, tensor
/// off-diagonals the negatives).
#[derive(Debug, Clone, Copy)]
struct Contribution {
    measure: f64,
    centroid: [f64; 3],
    inertia: [f64; 6],
}

/// Collect the contributions of the entities of the highest dimension.
fn contributions(
    kernel: &CadKernel,
    context: &CadContext,
    arg: &Value,
) -> Result<(u8, Vec<Contribution>), BuiltinResult> {
    let found = entities(kernel, context, arg, "entities")?;
    let highest = found
        .iter()
        .map(|entity| entity.dimension(context.body_kind(entity.body())))
        .max()
        .unwrap_or(0);
    let mut out: Vec<Contribution> = Vec::new();
    for entity in found {
        if entity.dimension(context.body_kind(entity.body())) != highest {
            continue;
        }
        match (highest, entity.tag()) {
            (3, None) => {
                if context.body_kind(entity.body()) != Some(BodyKind::Solid) {
                    continue;
                }
                let Some(props) = context.mass_properties(entity.body(), 1e-7) else {
                    return Err(thrown(
                        "evApproximateMassProperties: SMLib could not integrate a body",
                    ));
                };
                // SMLib reports the inertia about the centroid; the totals
                // below want it about the world origin.
                let centroidal = [
                    props.moments_of_inertia[0],
                    props.moments_of_inertia[1],
                    props.moments_of_inertia[2],
                    props.products_of_inertia[0],
                    props.products_of_inertia[1],
                    props.products_of_inertia[2],
                ];
                out.push(Contribution {
                    measure: props.volume,
                    centroid: props.centroid,
                    inertia: shift_to(centroidal, -props.volume, props.centroid),
                });
            }
            (2, Some((EntityKind::Face, _))) => {
                let Some(raw) = first_raw(context, entity) else {
                    continue;
                };
                let moments =
                    eval_brep(context, entity.body(), |brep| brep.face_moments(raw, 1e-6))?;
                out.push(Contribution {
                    measure: moments.measure,
                    centroid: moments.centroid,
                    inertia: moments.inertia,
                });
            }
            (2, None) => {
                // A sheet body: all of its faces.
                if context.body_kind(entity.body()) != Some(BodyKind::Sheet) {
                    continue;
                }
                let Some(view) = context.topology(entity.body()) else {
                    continue;
                };
                let raws: Vec<u32> = view
                    .faces()
                    .iter()
                    .filter_map(|face| face.raw.first().map(|raw| raw.index))
                    .collect();
                for raw in raws {
                    let moments =
                        eval_brep(context, entity.body(), |brep| brep.face_moments(raw, 1e-6))?;
                    out.push(Contribution {
                        measure: moments.measure,
                        centroid: moments.centroid,
                        inertia: moments.inertia,
                    });
                }
            }
            (1, Some((EntityKind::Edge, _))) => {
                let Some(raw) = first_raw(context, entity) else {
                    continue;
                };
                let moments =
                    eval_brep(context, entity.body(), |brep| brep.edge_moments(raw, 1e-9))?;
                out.push(Contribution {
                    measure: moments.measure,
                    centroid: moments.centroid,
                    inertia: moments.inertia,
                });
            }
            (1, None) => {
                // A wire body: all of its edges.
                if context.body_kind(entity.body()) != Some(BodyKind::Wire) {
                    continue;
                }
                let Some(view) = context.topology(entity.body()) else {
                    continue;
                };
                let raws: Vec<u32> = view
                    .edges()
                    .iter()
                    .filter_map(|edge| edge.raw.first().map(|raw| raw.index))
                    .collect();
                for raw in raws {
                    let moments =
                        eval_brep(context, entity.body(), |brep| brep.edge_moments(raw, 1e-9))?;
                    out.push(Contribution {
                        measure: moments.measure,
                        centroid: moments.centroid,
                        inertia: moments.inertia,
                    });
                }
            }
            (0, Some((EntityKind::Vertex, _))) | (0, None) => {
                let point = super::vertex_position(context, entity);
                if let Some(point) = point {
                    out.push(Contribution {
                        measure: 1.0,
                        centroid: point,
                        inertia: vertex_inertia(point),
                    });
                }
            }
            _ => {}
        }
    }
    Ok((highest, out))
}

/// The second moments of one unit point at `point`.
fn vertex_inertia(point: [f64; 3]) -> [f64; 6] {
    let [x, y, z] = point;
    [
        y * y + z * z,
        x * x + z * z,
        x * x + y * y,
        y * z,
        z * x,
        x * y,
    ]
}

/// The sums over the contributions: total measure, first moments and second
/// moments about the world origin.
fn totals(found: &[Contribution]) -> (f64, [f64; 3], [f64; 6]) {
    let mut measure = 0.0;
    let mut first = [0.0; 3];
    let mut second = [0.0; 6];
    for contribution in found {
        measure += contribution.measure;
        first = add(first, scale(contribution.centroid, contribution.measure));
        for (slot, value) in second.iter_mut().zip(contribution.inertia) {
            *slot += value;
        }
    }
    (measure, first, second)
}

/// `@evApproximateCentroid(context, { "entities" : Query })`: the centre of
/// mass of the entities of the highest dimension, for a constant density.
pub(super) fn approximate_centroid(
    kernel: &CadKernel,
    args: &[Value],
    host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (_, found) = match contributions(kernel, context, arg) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (measure, first, _) = totals(&found);
    if measure <= 0.0 {
        return thrown("evApproximateCentroid: the query resolves to nothing to measure");
    }
    BuiltinResult::Value(super::length_vector_of(host, scale(first, 1.0 / measure)))
}

/// The inertia tensor (rows) from second moments `[Ixx, Iyy, Izz, Iyz, Izx,
/// Ixy]`: off-diagonals are the negatives of the products.
fn tensor(second: [f64; 6]) -> [[f64; 3]; 3] {
    [
        [second[0], -second[5], -second[4]],
        [-second[5], second[1], -second[3]],
        [-second[4], -second[3], second[2]],
    ]
}

/// Shift a second-moments integral from the world origin to `center`
/// (parallel axis), for total measure `measure`.
fn shift_to(second: [f64; 6], measure: f64, center: [f64; 3]) -> [f64; 6] {
    let [cx, cy, cz] = center;
    [
        second[0] - measure * (cy * cy + cz * cz),
        second[1] - measure * (cx * cx + cz * cz),
        second[2] - measure * (cx * cx + cy * cy),
        second[3] - measure * cy * cz,
        second[4] - measure * cz * cx,
        second[5] - measure * cx * cy,
    ]
}

/// Rotate a tensor into the frame with columns `x, y, z`: `R^T I R`.
fn rotate_tensor(tensor: [[f64; 3]; 3], x: [f64; 3], y: [f64; 3], z: [f64; 3]) -> [[f64; 3]; 3] {
    let [row0, row1, row2] = tensor;
    let apply =
        |v: [f64; 3]| -> [f64; 3] { [geom::dot(row0, v), geom::dot(row1, v), geom::dot(row2, v)] };
    let images = [apply(x), apply(y), apply(z)];
    let mut out = [[0.0; 3]; 3];
    for (slot, axis_r) in out.iter_mut().zip([x, y, z].iter()) {
        *slot = [
            geom::dot(*axis_r, images[0]),
            geom::dot(*axis_r, images[1]),
            geom::dot(*axis_r, images[2]),
        ];
    }
    out
}

/// `@evApproximateMassProperties(context, { "entities", "referenceFrame" })`:
/// the raw map the standard library's `evApproximateMassProperties` scales by
/// density: `highestDimension`, the measure (`volume`, `area`, `length` or
/// `count`), `centroid`, `inertia`, and the principal moments and axes.
pub(super) fn approximate_mass_properties(
    kernel: &CadKernel,
    args: &[Value],
    _host: &mut dyn Host,
) -> BuiltinResult {
    let (context, arg) = match arguments(args) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (highest, found) = match contributions(kernel, context, arg) {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (measure, first, second) = totals(&found);
    if measure <= 0.0 {
        return thrown("evApproximateMassProperties: the query resolves to nothing to measure");
    }
    let centroid = scale(first, 1.0 / measure);
    // Without a reference frame: the inertia about the centroid in world
    // axes, and the centroid in world coordinates. With one: both in the
    // frame, the inertia about the frame's origin.
    let frame = arg
        .get(&Value::from("referenceFrame"))
        .filter(|value| !value.is_undefined())
        .and_then(|value| coord_system(&value));
    let (frame_origin, x_axis, z_axis, centroid_frame) = match frame {
        Some((origin, x_axis, z_axis)) => {
            let y_axis = geom::frame_y(z_axis, x_axis);
            let offset = sub(centroid, origin);
            (
                origin,
                x_axis,
                z_axis,
                [
                    geom::dot(offset, x_axis),
                    geom::dot(offset, y_axis),
                    geom::dot(offset, z_axis),
                ],
            )
        }
        None => (centroid, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], centroid),
    };
    let y_axis = geom::frame_y(z_axis, x_axis);
    // Inertia about the frame's origin, in the frame's axes.
    let shifted = shift_to(second, measure, frame_origin);
    let inertia = rotate_tensor(tensor(shifted), x_axis, y_axis, z_axis);
    // Principal moments and axes about the same origin (world axes when no
    // frame is given: the frame axes are then the world axes).
    let (principal, axes) = jacobi_eigen([
        inertia[0][0],
        inertia[1][1],
        inertia[2][2],
        inertia[1][2],
        inertia[2][0],
        inertia[0][1],
    ]);

    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("highestDimension"),
        Value::from(f64::from(highest)),
    );
    map_insert(&mut map, Value::from("mass"), Value::from(measure));
    match highest {
        3 => map_insert(&mut map, Value::from("volume"), Value::from(measure)),
        2 => map_insert(&mut map, Value::from("area"), Value::from(measure)),
        1 => map_insert(&mut map, Value::from("length"), Value::from(measure)),
        _ => map_insert(&mut map, Value::from("count"), Value::from(measure)),
    };
    map_insert(
        &mut map,
        Value::from("centroid"),
        Value::array(centroid_frame.iter().map(|c| Value::from(*c)).collect()),
    );
    map_insert(
        &mut map,
        Value::from("inertia"),
        Value::array(
            inertia
                .iter()
                .map(|row| Value::array(row.iter().map(|c| Value::from(*c)).collect()))
                .collect(),
        ),
    );
    map_insert(
        &mut map,
        Value::from("principalInertia"),
        Value::array(principal.iter().map(|c| Value::from(*c)).collect()),
    );
    map_insert(
        &mut map,
        Value::from("principalAxes"),
        Value::array(
            axes.iter()
                .map(|row| Value::array(row.iter().map(|c| Value::from(*c)).collect()))
                .collect(),
        ),
    );
    BuiltinResult::Value(Value::map(map))
}
