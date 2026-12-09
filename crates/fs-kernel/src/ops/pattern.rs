//! `@opPattern`: copy the target entities' bodies once per instance
//! transform, under `id + instanceName`, keeping the originals.
//!
//! Each copy's entities carry their source's tags into the context, so their
//! creation records come out `CopyOf` the source's (ADR-015) and attribute
//! reads follow the lineage (ADR-029). Body-level attributes, which are
//! keyed by the body rather than by a tag, are copied explicitly when
//! `copyPropertiesAndAttributes` is not `false`.

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::{map_insert, Map, Value};

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::{Id, TransientId};
use crate::CadKernel;

use super::{sm_failed, transform_matrix, Operation};

/// The error the standard library's `transform` feature catches when a mate
/// connector is patterned (`transformCopy.fs`): it compares the message with
/// `ErrorStringEnum.CANNOT_USE_MATECONNECTORS_IN_PATTERN as string`.
const MATE_CONNECTOR_PATTERN_ERROR: &str = "CANNOT_USE_MATECONNECTORS_IN_PATTERN";

/// Copy the body-level attribute values of `source` onto `copy`, through
/// the same builtin path a feature would take. Attributes set on the
/// source's entities follow the copies by lineage and are not touched here.
fn copy_body_attributes(kernel: &CadKernel, context: &CadContext, source: BodyId, copy: BodyId) {
    let values = crate::attrs::unique_attributes(context, &[EntityRef::Body(source)], None, None);
    if values.is_empty() {
        return;
    }
    let Some(context_rc) = context.share() else {
        return;
    };
    let context_value: std::rc::Rc<dyn fs_interp::value::NativeValue> = context_rc;
    let context_value = Value::Native(context_value);
    let transient = TransientId::of_body(copy);
    for value in values {
        let mut query = Map::new();
        map_insert(
            &mut query,
            Value::from("queryType"),
            Value::from("TRANSIENT"),
        );
        map_insert(
            &mut query,
            Value::from("transientId"),
            Value::from(transient.as_str()),
        );
        let mut definition = Map::new();
        map_insert(&mut definition, Value::from("entities"), Value::map(query));
        map_insert(&mut definition, Value::from("attribute"), value);
        crate::attrs::builtin(
            kernel,
            "@setAttribute",
            &[context_value.clone(), Value::map(definition)],
        );
    }
}

/// `@opPattern(context, id, definition)`, as `geomOperations.fs` documents
/// it: `entities` patterned by each of `transforms`, named by
/// `instanceNames`.
pub fn pattern(kernel: &CadKernel, args: &[Value]) -> BuiltinResult {
    let operation = match Operation::new(args) {
        Ok(operation) => operation,
        Err(result) => return result,
    };
    let entities = match operation.entities(kernel, "entities") {
        Ok(entities) => entities,
        Err(result) => return result,
    };
    if entities.is_empty() {
        return BuiltinResult::Error("`entities` resolves to nothing to pattern".into());
    }
    let mut bodies: std::collections::BTreeSet<BodyId> = std::collections::BTreeSet::new();
    for entity in &entities {
        let body = entity.body();
        if operation.context.mate_connector(body).is_some() {
            return BuiltinResult::Error(MATE_CONNECTOR_PATTERN_ERROR.to_string());
        }
        bodies.insert(body);
    }
    let transforms: Vec<[f64; 16]> = match operation.member("transforms").and_then(|value| {
        value.as_array().map(|items| {
            items
                .iter()
                .filter_map(transform_matrix)
                .collect::<Vec<_>>()
        })
    }) {
        Some(transforms) if !transforms.is_empty() => transforms,
        _ => {
            return BuiltinResult::Error(
                "`transforms` must be a non-empty array of Transforms".into(),
            );
        }
    };
    let names: Vec<String> = match operation.member("instanceNames").and_then(|value| {
        value.as_array().map(|items| {
            items
                .iter()
                .filter_map(|v| v.as_str().map(str::to_string))
                .collect::<Vec<_>>()
        })
    }) {
        Some(names) if !names.is_empty() && names.iter().all(|name| !name.is_empty()) => names,
        _ => {
            return BuiltinResult::Error(
                "`instanceNames` must be a non-empty array of non-empty strings".into(),
            );
        }
    };
    if names.len() != transforms.len() {
        return BuiltinResult::Error("`instanceNames` must have one entry per transform".into());
    }
    let copy_attributes = operation.flag("copyPropertiesAndAttributes", true);
    for (matrix, name) in transforms.iter().zip(&names) {
        let instance: Id = operation.id.iter().cloned().chain([name.clone()]).collect();
        for body in &bodies {
            let copy = match operation
                .context
                .copy_body(*body, instance.clone(), Some(matrix))
            {
                Ok(copy) => copy,
                Err(error) => return sm_failed("copy a patterned body", error),
            };
            if copy_attributes {
                copy_body_attributes(kernel, operation.context, *body, copy);
            }
        }
    }
    BuiltinResult::Value(Value::Undefined)
}
