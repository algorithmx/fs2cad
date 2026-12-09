//! Vector math and FeatureScript value input/output shared by the
//! evaluators: reading points, directions, coordinate systems and booleans
//! out of builtin arguments, and writing `Line`, `Plane` and `CoordSystem`
//! values through the host.

use fs_interp::kernel::Host;
use fs_interp::value::{map_insert, Map, Value};

use super::{length_vector_of, typed, vector};

// ---------------------------------------------------------------------------
// Vector math
// ---------------------------------------------------------------------------

pub(super) fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(super) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(super) fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(super) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(super) fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub(super) fn normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    let length = norm(a);
    (length > 0.0 && length.is_finite()).then(|| scale(a, 1.0 / length))
}

pub(super) fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm(sub(a, b))
}

/// The y axis of the right-handed frame (x, y, z): `cross(z, x)`.
pub(super) fn frame_y(z: [f64; 3], x: [f64; 3]) -> [f64; 3] {
    cross(z, x)
}

/// A deterministic unit vector perpendicular to `direction`.
pub(super) fn perpendicular(direction: [f64; 3]) -> [f64; 3] {
    let reference =
        if direction[0].abs() <= direction[1].abs() && direction[0].abs() <= direction[2].abs() {
            [1.0, 0.0, 0.0]
        } else if direction[1].abs() <= direction[2].abs() {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
    let in_plane = sub(reference, scale(direction, dot(reference, direction)));
    normalize(in_plane).unwrap_or([1.0, 0.0, 0.0])
}

/// A symmetric 3x3 matrix by its six independent components.
#[derive(Debug, Clone, Copy)]
struct Sym3 {
    xx: f64,
    yy: f64,
    zz: f64,
    yz: f64,
    zx: f64,
    xy: f64,
}

/// One Jacobi rotation zeroing the `(p, q)` off-diagonal element, applied to
/// the matrix and to the eigenvector rows (columns `p` and `q` of each).
fn jacobi_rotate(a: &mut Sym3, v: &mut [[f64; 3]; 3], pair: (usize, usize)) {
    let (app, aqq, apq) = match pair {
        (0, 1) => (a.xx, a.yy, a.xy),
        (0, 2) => (a.xx, a.zz, a.zx),
        _ => (a.yy, a.zz, a.yz),
    };
    if apq == 0.0 {
        return;
    }
    let theta = 0.5 * (aqq - app) / apq;
    let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
    let c = 1.0 / (t * t + 1.0).sqrt();
    let s = t * c;
    let (new_pp, new_qq) = (
        c * c * app - 2.0 * s * c * apq + s * s * aqq,
        s * s * app + 2.0 * s * c * apq + c * c * aqq,
    );
    match pair {
        (0, 1) => {
            a.xx = new_pp;
            a.yy = new_qq;
            a.xy = 0.0;
            let (zx, yz) = (a.zx, a.yz);
            a.zx = c * zx - s * yz;
            a.yz = s * zx + c * yz;
        }
        (0, 2) => {
            a.xx = new_pp;
            a.zz = new_qq;
            a.zx = 0.0;
            let (xy, yz) = (a.xy, a.yz);
            a.xy = c * xy - s * yz;
            a.yz = s * xy + c * yz;
        }
        _ => {
            a.yy = new_pp;
            a.zz = new_qq;
            a.yz = 0.0;
            let (xy, zx) = (a.xy, a.zx);
            a.xy = c * xy - s * zx;
            a.zx = s * xy + c * zx;
        }
    }
    for row in v.iter_mut() {
        let [x, y, z] = *row;
        *row = match pair {
            (0, 1) => [c * x - s * y, s * x + c * y, z],
            (0, 2) => [c * x - s * z, y, s * x + c * z],
            _ => [x, c * y - s * z, s * y + c * z],
        };
    }
}

/// The eigenvalues (descending) and eigenvectors (as rows, same order) of a
/// symmetric 3x3 matrix given as `[xx, yy, zz, yz, zx, xy]`, by cyclic
/// Jacobi sweeps with deterministic signs: the largest-magnitude component
/// of each eigenvector is made positive.
pub(super) fn jacobi_eigen(sym: [f64; 6]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = Sym3 {
        xx: sym[0],
        yy: sym[1],
        zz: sym[2],
        yz: sym[3],
        zx: sym[4],
        xy: sym[5],
    };
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..64 {
        let largest = a.xy.abs().max(a.zx.abs()).max(a.yz.abs());
        if largest <= 1e-300 {
            break;
        }
        // Rotate the largest off-diagonal element away, cyclically.
        if a.xy.abs() >= a.zx.abs() && a.xy.abs() >= a.yz.abs() {
            jacobi_rotate(&mut a, &mut v, (0, 1));
        } else if a.zx.abs() >= a.yz.abs() {
            jacobi_rotate(&mut a, &mut v, (0, 2));
        } else {
            jacobi_rotate(&mut a, &mut v, (1, 2));
        }
    }
    let [r0, r1, r2] = v;
    let columns = [
        [r0[0], r1[0], r2[0]],
        [r0[1], r1[1], r2[1]],
        [r0[2], r1[2], r2[2]],
    ];
    let eigenvalues = [a.xx, a.yy, a.zz];
    let mut pairs: Vec<(f64, [f64; 3])> = Vec::with_capacity(3);
    for (value, mut axis) in eigenvalues.into_iter().zip(columns) {
        let [x, y, z] = axis;
        let biggest = if x.abs() >= y.abs() && x.abs() >= z.abs() {
            x
        } else if y.abs() >= z.abs() {
            y
        } else {
            z
        };
        if biggest < 0.0 {
            axis = scale(axis, -1.0);
        }
        pairs.push((value, axis));
    }
    pairs.sort_by(|x, y| y.0.partial_cmp(&x.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut values = [0.0; 3];
    let mut vectors = [[0.0; 3]; 3];
    for ((value_slot, axis_slot), (value, axis)) in
        values.iter_mut().zip(vectors.iter_mut()).zip(pairs)
    {
        *value_slot = value;
        *axis_slot = axis;
    }
    (values, vectors)
}

// ---------------------------------------------------------------------------
// Reading arguments
// ---------------------------------------------------------------------------

/// A plain number, or the `value` of a quantity (which the standard library
/// keeps in SI base units: metres, degrees).
pub(super) fn number(value: &Value) -> Option<f64> {
    if let Some(n) = value.as_number() {
        return Some(n);
    }
    value
        .get(&Value::from("value"))
        .and_then(|inner| inner.as_number())
}

/// A 3D point or vector: an array of three numbers or quantities.
pub(super) fn vector3(value: &Value) -> Option<[f64; 3]> {
    let items = value.as_array()?;
    if items.len() != 3 {
        return None;
    }
    let mut out = [0.0; 3];
    for (slot, item) in out.iter_mut().zip(items.iter()) {
        *slot = number(item)?;
    }
    Some(out)
}

/// A unitless 2D parameter-space vector.
pub(super) fn vector2(value: &Value) -> Option<[f64; 2]> {
    let items = value.as_array()?;
    if items.len() != 2 {
        return None;
    }
    Some([number(items.first()?)?, number(items.get(1)?)?])
}

/// A `CoordSystem` map: origin, x axis, z axis.
pub(super) fn coord_system(value: &Value) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    let origin = vector3(&value.get(&Value::from("origin"))?)?;
    let x = vector3(&value.get(&Value::from("xAxis"))?)?;
    let z = vector3(&value.get(&Value::from("zAxis"))?)?;
    Some((origin, x, z))
}

/// A `Line` map: origin and direction.
pub(super) fn line(value: &Value) -> Option<([f64; 3], [f64; 3])> {
    let origin = vector3(&value.get(&Value::from("origin"))?)?;
    let direction = vector3(&value.get(&Value::from("direction"))?)?;
    Some((origin, normalize(direction)?))
}

/// A `Plane` map: origin, normal and x axis.
pub(super) fn plane(value: &Value) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    let origin = vector3(&value.get(&Value::from("origin"))?)?;
    let normal = vector3(&value.get(&Value::from("normal"))?)?;
    let x = vector3(&value.get(&Value::from("x"))?)?;
    Some((origin, normalize(normal)?, normalize(x)?))
}

/// A boolean field of a map, with a default where it is absent or undefined.
pub(super) fn boolean_field(arg: &Value, key: &str, default: bool) -> bool {
    arg.get(&Value::from(key))
        .and_then(|value| value.as_bool())
        .unwrap_or(default)
}

/// A length field of a map (a quantity in metres), where present.
pub(super) fn length_field(arg: &Value, key: &str) -> Option<f64> {
    let value = arg.get(&Value::from(key))?;
    if value.is_undefined() {
        return None;
    }
    number(&value)
}

// ---------------------------------------------------------------------------
// Writing values
// ---------------------------------------------------------------------------

/// A `CoordSystem` value, typed as the standard library types one.
pub(super) fn coord_system_value(
    host: &mut dyn Host,
    origin: [f64; 3],
    x_axis: [f64; 3],
    z_axis: [f64; 3],
) -> Value {
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("origin"),
        length_vector_of(host, origin),
    );
    map_insert(&mut map, Value::from("xAxis"), vector(host, x_axis));
    map_insert(&mut map, Value::from("zAxis"), vector(host, z_axis));
    typed(host, Value::map(map), "CoordSystem")
}

/// A `Line` value: an origin of lengths and a unit direction.
pub(super) fn line_value(host: &mut dyn Host, origin: [f64; 3], direction: [f64; 3]) -> Value {
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("origin"),
        length_vector_of(host, origin),
    );
    map_insert(&mut map, Value::from("direction"), vector(host, direction));
    typed(host, Value::map(map), "Line")
}

/// A `Plane` value: `{ "origin", "normal", "x" }`.
pub(super) fn plane_value(
    host: &mut dyn Host,
    origin: [f64; 3],
    normal: [f64; 3],
    x_axis: [f64; 3],
) -> Value {
    let mut map = Map::new();
    map_insert(
        &mut map,
        Value::from("origin"),
        length_vector_of(host, origin),
    );
    map_insert(&mut map, Value::from("normal"), vector(host, normal));
    map_insert(&mut map, Value::from("x"), vector(host, x_axis));
    typed(host, Value::map(map), "Plane")
}

/// A unitless 2D vector, typed a `Vector`.
pub(super) fn uv_vector(host: &mut dyn Host, uv: [f64; 2]) -> Value {
    typed(
        host,
        Value::array(vec![Value::from(uv[0]), Value::from(uv[1])]),
        "Vector",
    )
}

/// A 2D vector of lengths, typed a `Vector`.
pub(super) fn length_vector2(host: &mut dyn Host, uv: [f64; 2]) -> Value {
    let u = super::quantity(host, uv[0], 1);
    let v = super::quantity(host, uv[1], 1);
    typed(host, Value::array(vec![u, v]), "Vector")
}
