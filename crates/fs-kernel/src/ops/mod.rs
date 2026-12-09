//! The operations that change the bodies of a context: the T1 `op*`
//! builtins of `geomOperations.fs`.
//!
//! Each is called by the standard library inside a feature, as
//! `@op…(context, id, definition)`. Every change goes through the context
//! ([`CadContext::add_body_with`], [`CadContext::boolean_with`],
//! [`CadContext::edit_body`], [`CadContext::transform_body`],
//! [`CadContext::copy_body`], [`CadContext::remove_body`]), so that the
//! feature's frame holds a copy of each body it may have to put back, and a
//! failed operation leaves no half-changed body behind (ADR-014).
//!
//! The submodules hold one operation each (or a small family):
//! [`extrude`], [`boolean`], [`transform`], [`offset`], [`wires`],
//! [`pattern`] and [`mate`]. What an operation does not support is an
//! `Unimplemented` error, which no FeatureScript `try` swallows (ADR-020).
//!
//! Where SMLib fails, the operation is a runtime error. The standard
//! library's `defineFeature` catches it, records it as the feature's error,
//! and the feature is rolled back.

use std::fmt;

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::Value;
use fs_interp::Error;
use smlib::SmError;

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::{id_path, Id};
use crate::{context_arg, id_arg, length_m, member_name, CadKernel};

mod boolean;
mod extrude;
mod mate;
mod offset;
mod pattern;
mod transform;
mod wires;

/// The operation builtins this module answers. `None` for any other name.
pub(crate) fn builtin(kernel: &CadKernel, name: &str, args: &[Value]) -> Option<BuiltinResult> {
    match name {
        "@opExtrude" => Some(extrude::extrude(kernel, args)),
        "@opBoolean" => Some(boolean::boolean(kernel, args)),
        "@opTransform" => Some(transform::transform(kernel, args)),
        "@opDeleteBodies" => Some(delete_bodies(kernel, args)),
        "@opOffsetFace" => Some(offset::offset_face(kernel, args)),
        "@opPattern" => Some(pattern::pattern(kernel, args)),
        "@opFitSpline" => Some(wires::fit_spline(kernel, args)),
        "@opHelix" => Some(wires::helix(kernel, args)),
        "@opExtractWires" => Some(wires::extract_wires(kernel, args)),
        "@opMateConnector" => Some(mate::mate_connector(kernel, args)),
        "@opCreateCompositePart" => Some(mate::create_composite_part(kernel, args)),
        _ => None,
    }
}

/// What every operation takes: the context, its own id, and its definition.
pub(super) struct Operation<'a> {
    pub context: &'a CadContext,
    pub id: Id,
    pub definition: &'a Value,
}

impl<'a> Operation<'a> {
    pub fn new(args: &'a [Value]) -> Result<Self, BuiltinResult> {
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

    pub fn member(&self, key: &str) -> Option<Value> {
        self.definition.get(&Value::from(key))
    }

    /// The enum member `key` is given as, by name.
    pub fn member_name(&self, key: &str) -> Option<String> {
        self.member(key).and_then(|value| member_name(&value))
    }

    /// A boolean member, with a default where it is not given.
    pub fn flag(&self, key: &str, default: bool) -> bool {
        self.member(key)
            .and_then(|value| value.as_bool())
            .unwrap_or(default)
    }

    /// A length member in metres. A bare number is taken as metres too: the
    /// standard library writes an unset length as a plain `0`.
    pub fn length(&self, key: &str) -> Option<f64> {
        self.member(key)
            .and_then(|value| value.as_number().or_else(|| length_m(&value)))
    }

    /// Whether `key` is given with something that is not left out. The
    /// standard library forwards a feature's whole definition to an
    /// operation, with what was not set in it still there as `false` or a
    /// zero (`"startDepth" : 0`): those count as not given.
    pub fn given(&self, key: &str) -> bool {
        let Some(value) = self.member(key) else {
            return false;
        };
        if value.is_undefined() || value.as_bool() == Some(false) {
            return false;
        }
        value.as_number().or_else(|| length_m(&value)) != Some(0.0)
    }

    /// The entities the query under `key` resolves to.
    pub fn entities(&self, kernel: &CadKernel, key: &str) -> Result<Vec<EntityRef>, BuiltinResult> {
        let Some(query) = self.member(key) else {
            return Err(BuiltinResult::Error(format!("`{key}` must be a Query")));
        };
        kernel
            .with_resolver(self.context, |resolver| resolver.resolve(&query))
            .map_err(BuiltinResult::Fail)
    }

    /// The bodies of the entities the query under `key` resolves to, each
    /// once, in `BodyId` order. None where `key` is not given.
    pub fn bodies(&self, kernel: &CadKernel, key: &str) -> Result<Vec<BodyId>, BuiltinResult> {
        if self.member(key).is_none() {
            return Ok(Vec::new());
        }
        Ok(self
            .entities(kernel, key)?
            .into_iter()
            .map(EntityRef::body)
            .collect::<std::collections::BTreeSet<_>>()
            .into_iter()
            .collect())
    }

    /// An `Unimplemented` error: the case `what` of this operation is not
    /// built.
    pub fn unimplemented(&self, what: impl fmt::Display) -> BuiltinResult {
        BuiltinResult::Fail(Error::unimplemented(format!(
            "{} {what}",
            id_path(&self.id)
        )))
    }
}

/// A runtime error for when SMLib failed at `doing`.
pub(super) fn sm_failed(doing: &str, error: SmError) -> BuiltinResult {
    BuiltinResult::Error(format!("SMLib could not {doing}: {error}"))
}

pub(super) fn invalid(message: impl Into<String>) -> SmError {
    SmError::new(smlib::SmStatus::InvalidInput, message)
}

/// A direction made unit length. `None` when it has no length.
pub(super) fn unit(vector: [f64; 3]) -> Option<[f64; 3]> {
    let length = vector.iter().map(|x| x * x).sum::<f64>().sqrt();
    (length.is_finite() && length > 0.0).then_some(vector.map(|x| x / length))
}

/// A vector crossed with another.
pub(super) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The dot product.
pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `a - b`.
pub(super) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a + s * b`.
pub(super) fn add_scaled(a: [f64; 3], b: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]]
}

/// A `Transform` as the 4×4 matrix SMLib takes it (row-major, `p' = M p`):
/// the `linear` 3×3, then the `translation`.
pub(super) fn transform_matrix(value: &Value) -> Option<[f64; 16]> {
    let rows = value.get(&Value::from("linear"))?.as_array()?.clone();
    let [x, y, z] = rows.as_slice() else {
        return None;
    };
    let (x, y, z) = (
        crate::direction(x)?,
        crate::direction(y)?,
        crate::direction(z)?,
    );
    let translation = value
        .get(&Value::from("translation"))
        .and_then(|v| crate::length_vector_m(&v))?;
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
