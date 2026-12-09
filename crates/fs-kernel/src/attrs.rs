//! Entity attributes, part properties, context variables, and timers.

use std::collections::{BTreeMap, BTreeSet};

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::{map_insert, Map, Value};

use crate::context::{BodyId, CadContext, EntityRef};
use crate::naming::{CreationOrigin, EntityKind, EntityTag};
use crate::{context_arg, member_name, CadKernel};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum AttributeEntity {
    Body(BodyId),
    Entity(EntityKind, EntityTag),
}

impl AttributeEntity {
    fn of(entity: EntityRef) -> Self {
        match entity {
            EntityRef::Body(body) => AttributeEntity::Body(body),
            EntityRef::Entity { kind, tag, .. } => AttributeEntity::Entity(kind, tag),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum AttributeKey {
    Named(String),
    Unnamed(String),
}

#[derive(Debug, Clone, Default)]
pub(crate) struct AttributeStore {
    values: BTreeMap<AttributeEntity, BTreeMap<AttributeKey, Value>>,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct PropertyKey {
    property_type: String,
    custom_id: Option<String>,
}

impl PropertyKey {
    pub(crate) fn new(property_type: String, custom_id: Option<String>) -> Self {
        PropertyKey {
            property_type,
            custom_id,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub(crate) struct PropertyStore {
    values: BTreeMap<AttributeEntity, BTreeMap<PropertyKey, Value>>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct VariableStore {
    pub values: BTreeMap<String, Value>,
    pub descriptions: BTreeMap<String, String>,
}

fn type_key(value: &Value) -> String {
    value
        .tags()
        .first()
        .map(|tag| format!("{}:{}", tag.module, tag.name))
        .unwrap_or_else(|| value.type_name())
}

fn map_subset(pattern: &Value, value: &Value) -> bool {
    let Some(pattern) = pattern.as_map() else {
        return false;
    };
    pattern
        .iter()
        .all(|(key, expected)| value.get(key).is_some_and(|actual| actual == *expected))
}

fn unnamed_matches(pattern: &Value, value: &Value) -> bool {
    type_key(pattern) == type_key(value)
        && (!matches!(pattern.untagged(), Value::Map(_)) || map_subset(pattern, value))
}

fn named_matches(pattern: Option<&Value>, value: &Value) -> bool {
    pattern.is_none_or(|pattern| {
        if matches!(pattern.untagged(), Value::Map(_)) {
            map_subset(pattern, value)
        } else {
            pattern == value
        }
    })
}

fn ancestor(context: &CadContext, entity: AttributeEntity) -> Option<AttributeEntity> {
    let AttributeEntity::Entity(_, tag) = entity else {
        return None;
    };
    match context.creation(tag)?.origin {
        CreationOrigin::Created => None,
        CreationOrigin::CopyOf(parent) | CreationOrigin::SplitFrom(parent) => {
            let record = context.creation(parent)?;
            Some(AttributeEntity::Entity(record.kind, parent))
        }
    }
}

fn lineage(context: &CadContext, entity: EntityRef) -> Vec<AttributeEntity> {
    let mut lineage = Vec::new();
    let mut seen = BTreeSet::new();
    let mut current = Some(AttributeEntity::of(entity));
    while let Some(entity) = current {
        if !seen.insert(entity) {
            break;
        }
        lineage.push(entity);
        current = ancestor(context, entity);
    }
    lineage.reverse();
    lineage
}

fn attributes_on(context: &CadContext, entity: EntityRef) -> BTreeMap<AttributeKey, Value> {
    let lineage = lineage(context, entity);
    context.with_metadata(|metadata| {
        let mut merged = BTreeMap::new();
        for entity in lineage {
            if let Some(values) = metadata.attributes.values.get(&entity) {
                merged.extend(values.clone());
            }
        }
        merged
    })
}

pub(crate) fn properties_on(
    context: &CadContext,
    entity: EntityRef,
) -> BTreeMap<PropertyKey, Value> {
    let lineage = lineage(context, entity);
    context.with_metadata(|metadata| {
        let mut merged = BTreeMap::new();
        for entity in lineage {
            if let Some(values) = metadata.properties.values.get(&entity) {
                merged.extend(values.clone());
            }
        }
        merged
    })
}

fn all_entities(context: &CadContext) -> Vec<EntityRef> {
    let mut entities = BTreeSet::new();
    for body in context.body_ids() {
        if let Some(view) = context.topology(body) {
            for kind in EntityKind::ALL {
                for entity in view.entities(kind) {
                    entities.insert(EntityRef::Entity {
                        body,
                        kind,
                        tag: entity.tag,
                    });
                }
            }
        }
        entities.insert(EntityRef::Body(body));
    }
    entities.into_iter().collect()
}

fn entity_matches(
    context: &CadContext,
    entity: EntityRef,
    name: Option<&str>,
    pattern: Option<&Value>,
    exact: bool,
) -> bool {
    attributes_on(context, entity).iter().any(|(key, value)| {
        if value.is_undefined() {
            return false;
        }
        match (key, name, pattern) {
            (AttributeKey::Named(actual), Some(expected), Some(pat)) if exact => {
                actual == expected && value == pat
            }
            (AttributeKey::Named(actual), Some(expected), pattern) => {
                actual == expected && named_matches(pattern, value)
            }
            (AttributeKey::Unnamed(_), None, Some(pattern)) => unnamed_matches(pattern, value),
            (_, None, None) => true,
            _ => false,
        }
    })
}

fn resolve(
    kernel: &CadKernel,
    context: &CadContext,
    query: &Value,
) -> Result<Vec<EntityRef>, BuiltinResult> {
    kernel
        .with_resolver(context, |resolver| resolver.resolve(query))
        .map_err(BuiltinResult::Fail)
}

fn definition(args: &[Value]) -> Option<Value> {
    args.get(1)
        .filter(|value| value.as_map().is_some())
        .cloned()
}

fn set_attribute(
    context: &CadContext,
    definition: &Value,
    entities: Vec<EntityRef>,
) -> BuiltinResult {
    let name = definition
        .get(&Value::from("name"))
        .and_then(|value| value.as_str().map(str::to_string));
    let Some(value) = definition.get(&Value::from("attribute")) else {
        return BuiltinResult::Error("@setAttribute expects `attribute`".into());
    };
    if name.is_none() && value.is_undefined() {
        return BuiltinResult::Error("an unnamed attribute cannot be undefined".into());
    }
    let key = name.map_or_else(
        || AttributeKey::Unnamed(type_key(&value)),
        AttributeKey::Named,
    );
    if entities.is_empty() {
        return BuiltinResult::Error("cannot set an attribute on an empty query".into());
    }
    if matches!(key, AttributeKey::Unnamed(_)) {
        for entity in &entities {
            let existing = attributes_on(context, *entity);
            if existing
                .get(&key)
                .is_some_and(|existing| !existing.is_undefined())
            {
                return BuiltinResult::Error(format!(
                    "an unnamed attribute of type `{}` is already set",
                    type_key(&value)
                ));
            }
        }
    }
    for entity in entities {
        context.with_metadata_mut(|metadata| {
            metadata
                .attributes
                .values
                .entry(AttributeEntity::of(entity))
                .or_default()
                .insert(key.clone(), value.clone());
        });
    }
    BuiltinResult::Value(Value::Undefined)
}

fn get_attribute(
    context: &CadContext,
    definition: &Value,
    entities: Vec<EntityRef>,
) -> BuiltinResult {
    let Some(name) = definition
        .get(&Value::from("name"))
        .and_then(|value| value.as_str().map(str::to_string))
    else {
        return BuiltinResult::Error("@getAttribute expects a string `name`".into());
    };
    let value = entities.first().and_then(|entity| {
        attributes_on(context, *entity)
            .get(&AttributeKey::Named(name.clone()))
            .filter(|value| !value.is_undefined())
            .cloned()
    });
    BuiltinResult::Value(value.unwrap_or(Value::Undefined))
}

fn get_attributes(
    context: &CadContext,
    definition: &Value,
    entities: Vec<EntityRef>,
) -> BuiltinResult {
    let name = definition
        .get(&Value::from("name"))
        .and_then(|value| value.as_str().map(str::to_string));
    let pattern = definition.get(&Value::from("attributePattern"));
    BuiltinResult::Value(Value::array(unique_attributes(
        context,
        &entities,
        name.as_deref(),
        pattern.as_ref(),
    )))
}

fn remove_attributes(
    context: &CadContext,
    definition: &Value,
    selected: Vec<EntityRef>,
) -> BuiltinResult {
    let query = definition.get(&Value::from("entities"));
    let pattern = definition.get(&Value::from("attributePattern"));
    let entities = if query.is_some() {
        selected
    } else {
        all_entities(context)
    };
    for entity in entities {
        let removals: Vec<AttributeKey> = attributes_on(context, entity)
            .iter()
            .filter(|(key, value)| {
                matches!(key, AttributeKey::Unnamed(_))
                    && !value.is_undefined()
                    && pattern
                        .as_ref()
                        .is_none_or(|pattern| unnamed_matches(pattern, value))
            })
            .map(|(key, _)| key.clone())
            .collect();
        context.with_metadata_mut(|metadata| {
            let values = metadata
                .attributes
                .values
                .entry(AttributeEntity::of(entity))
                .or_default();
            for key in removals {
                values.insert(key, Value::Undefined);
            }
        });
    }
    BuiltinResult::Value(Value::Undefined)
}

fn property_key(definition: &Value) -> Result<PropertyKey, BuiltinResult> {
    let Some(property_type) = definition
        .get(&Value::from("propertyType"))
        .and_then(|value| member_name(&value))
    else {
        return Err(BuiltinResult::Error(
            "expects `propertyType`, a PropertyType".into(),
        ));
    };
    let custom_id = definition
        .get(&Value::from("customPropertyId"))
        .and_then(|value| value.as_str().map(str::to_string));
    if property_type == "CUSTOM" && custom_id.is_none() {
        return Err(BuiltinResult::Error(
            "a CUSTOM property needs `customPropertyId`".into(),
        ));
    }
    Ok(PropertyKey::new(property_type, custom_id))
}

fn set_property(
    context: &CadContext,
    definition: &Value,
    entities: Vec<EntityRef>,
) -> BuiltinResult {
    let key = match property_key(definition) {
        Ok(key) => key,
        Err(result) => return result,
    };
    let Some(value) = definition.get(&Value::from("value")) else {
        return BuiltinResult::Error("@setProperty expects `value`".into());
    };
    let face_only = matches!(key.property_type.as_str(), "NAME" | "APPEARANCE");
    for entity in &entities {
        match entity {
            EntityRef::Entity {
                kind: EntityKind::Face,
                ..
            } if !face_only => {
                return BuiltinResult::Error(format!(
                    "property {} cannot be set on a face",
                    key.property_type
                ));
            }
            EntityRef::Entity {
                kind: EntityKind::Edge | EntityKind::Vertex,
                ..
            } => {
                return BuiltinResult::Error(
                    "properties can be set only on bodies and faces".into(),
                );
            }
            _ => {}
        }
    }
    for entity in entities {
        context.with_metadata_mut(|metadata| {
            metadata
                .properties
                .values
                .entry(AttributeEntity::of(entity))
                .or_default()
                .insert(key.clone(), value.clone());
        });
    }
    BuiltinResult::Value(Value::Undefined)
}

fn material_for_read(value: Value) -> Value {
    let Some(material) = value.as_map().cloned() else {
        return value;
    };
    let mut result = Map::new();
    for (key, value) in material.iter() {
        map_insert(&mut result, key.clone(), value.clone());
    }
    if let Some(density) = value
        .get(&Value::from("density"))
        .and_then(|density| density.get(&Value::from("value")))
        .and_then(|density| density.as_number())
    {
        map_insert(&mut result, Value::from("density"), Value::from(density));
    }
    Value::map(result)
}

fn get_property(
    context: &CadContext,
    definition: &Value,
    entities: Vec<EntityRef>,
) -> BuiltinResult {
    let key = match property_key(definition) {
        Ok(key) => key,
        Err(result) => return result,
    };
    let Some(entity) = entities.first() else {
        return BuiltinResult::Value(Value::Undefined);
    };
    if !matches!(entity, EntityRef::Body(_)) {
        return BuiltinResult::Error("@getProperty expects one body".into());
    }
    let value = properties_on(context, *entity).get(&key).cloned();
    BuiltinResult::Value(match value {
        Some(value) if key.property_type == "MATERIAL" => material_for_read(value),
        Some(value) => value,
        None => Value::Undefined,
    })
}

fn set_variable(context: &CadContext, definition: &Value) -> BuiltinResult {
    let Some(name) = definition
        .get(&Value::from("name"))
        .and_then(|value| value.as_str().map(str::to_string))
    else {
        return BuiltinResult::Error("@setVariable expects a string `name`".into());
    };
    let value = definition
        .get(&Value::from("value"))
        .unwrap_or(Value::Undefined);
    let description = definition
        .get(&Value::from("description"))
        .and_then(|value| value.as_str().map(str::to_string))
        .unwrap_or_default();
    context.with_metadata_mut(|metadata| {
        metadata.variables.values.insert(name.clone(), value);
        metadata.variables.descriptions.insert(name, description);
    });
    BuiltinResult::Value(Value::Undefined)
}

fn get_variable(context: &CadContext, definition: &Value) -> BuiltinResult {
    let Some(name) = definition
        .get(&Value::from("name"))
        .and_then(|value| value.as_str().map(str::to_string))
    else {
        return BuiltinResult::Error("@getVariable expects a string `name`".into());
    };
    if let Some(value) = context.variable(&name) {
        return BuiltinResult::Value(value);
    }
    if let Some(default) = definition.get(&Value::from("defaultValue")) {
        return BuiltinResult::Value(default);
    }
    BuiltinResult::Error(format!("variable `{name}` is not defined"))
}

fn get_all_variables(context: &CadContext) -> BuiltinResult {
    let mut variables = Map::new();
    for (name, value) in context.variables() {
        map_insert(&mut variables, Value::from(name), value);
    }
    BuiltinResult::Value(Value::map(variables))
}

/// The M1.6 attribute/property/variable builtins, or `None` for another name.
pub(crate) fn builtin(kernel: &CadKernel, name: &str, args: &[Value]) -> Option<BuiltinResult> {
    let context = context_arg(args);
    match name {
        "@setAttribute" | "@getAttribute" | "@getAttributes" | "@removeAttributes"
        | "@setProperty" | "@getProperty" | "@setVariable" | "@getVariable" => {
            let Some(context) = context else {
                return Some(BuiltinResult::Error(format!("{name} expects a Context")));
            };
            let Some(definition) = definition(args) else {
                return Some(BuiltinResult::Error(format!(
                    "{name} expects a definition map"
                )));
            };
            let query_key = match name {
                "@setAttribute" | "@getAttributes" | "@setProperty" => "entities",
                "@getAttribute" | "@getProperty" => "entity",
                "@removeAttributes" => "entities",
                _ => "",
            };
            let entities = if query_key.is_empty() {
                Some(Vec::new())
            } else {
                match definition.get(&Value::from(query_key)) {
                    Some(query) => match resolve(kernel, context, &query) {
                        Ok(entities) => Some(entities),
                        Err(result) => return Some(result),
                    },
                    None if name == "@removeAttributes" => Some(Vec::new()),
                    None => {
                        return Some(BuiltinResult::Error(format!(
                            "{name} expects `{query_key}`, a Query"
                        )));
                    }
                }
            };
            let entities = entities.unwrap_or_default();
            Some(match name {
                "@setAttribute" => set_attribute(context, &definition, entities),
                "@getAttribute" => get_attribute(context, &definition, entities),
                "@getAttributes" => get_attributes(context, &definition, entities),
                "@removeAttributes" => remove_attributes(context, &definition, entities),
                "@setProperty" => set_property(context, &definition, entities),
                "@getProperty" => get_property(context, &definition, entities),
                "@setVariable" => set_variable(context, &definition),
                "@getVariable" => get_variable(context, &definition),
                _ => return None,
            })
        }
        "@getAllVariables" => match context {
            Some(context) => Some(get_all_variables(context)),
            None => Some(BuiltinResult::Error(
                "@getAllVariables expects a Context".into(),
            )),
        },
        // `variable.fs` checks for a name collision in `try silent`. No query
        // variable can exist in this context yet, so this is an ordinary
        // catchable lookup miss, not an unimplemented-builtin response.
        "@getQueryVariable" => Some(BuiltinResult::Error(
            "no query variable of that name is defined".into(),
        )),
        _ => None,
    }
}

/// The values of an attribute on `entities`, unique in deterministic order.
pub(crate) fn unique_attributes(
    context: &CadContext,
    entities: &[EntityRef],
    name: Option<&str>,
    pattern: Option<&Value>,
) -> Vec<Value> {
    let mut unique = Vec::new();
    for entity in entities {
        for (key, value) in attributes_on(context, *entity) {
            let matches = match (&key, name, pattern) {
                (AttributeKey::Named(actual), Some(expected), pattern) => {
                    actual == expected && named_matches(pattern, &value)
                }
                (AttributeKey::Unnamed(_), None, Some(pattern)) => unnamed_matches(pattern, &value),
                (_, None, None) => true,
                _ => false,
            };
            if matches && !value.is_undefined() && !unique.contains(&value) {
                unique.push(value);
            }
        }
    }
    unique
}

/// Every live entity carrying the requested named or legacy attribute.
pub(crate) fn matching_entities(
    context: &CadContext,
    name: Option<&str>,
    pattern: Option<&Value>,
    exact: bool,
) -> Vec<EntityRef> {
    all_entities(context)
        .into_iter()
        .filter(|entity| entity_matches(context, *entity, name, pattern, exact))
        .collect()
}
