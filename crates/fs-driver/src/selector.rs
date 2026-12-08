use serde_json::{Map, Value};

use crate::error::{DriverError, Result};

pub fn compile_selector(value: &Value) -> Result<String> {
    let object = value
        .as_object()
        .ok_or_else(|| DriverError::input("selector must be a JSON object"))?;
    if let Some(source) = object.get("fs") {
        return source
            .as_str()
            .map(str::to_string)
            .ok_or_else(|| DriverError::input("selector.fs must be a string"));
    }
    if object.contains_key("nothing") {
        return flag(object, "nothing").map(|_| "qNothing()".to_string());
    }
    if let Some(everything) = object.get("everything") {
        return match everything {
            Value::Bool(true) => Ok("qEverything()".to_string()),
            Value::String(entity) => {
                Ok(format!("qEverything({})", qualified("EntityType", entity)))
            }
            Value::Object(options) => match options.get("entityType") {
                Some(Value::String(entity)) => {
                    Ok(format!("qEverything({})", qualified("EntityType", entity)))
                }
                None => Ok("qEverything()".to_string()),
                _ => Err(DriverError::input("everything.entityType must be a string")),
            },
            _ => Err(DriverError::input("invalid everything selector")),
        };
    }
    if let Some(id) = object.get("createdBy") {
        let id = string(id, "createdBy")?;
        let entity = optional_type(object, "entityType", "EntityType")?;
        return Ok(match entity {
            Some(entity) => format!("qCreatedBy(makeId({}), {entity})", quote(id)?),
            None => format!("qCreatedBy(makeId({}))", quote(id)?),
        });
    }
    if let Some(id) = object.get("sketchRegion") {
        let id = string(id, "sketchRegion")?;
        let filter = object
            .get("filterInnerLoops")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        return Ok(format!("qSketchRegion(makeId({}), {filter})", quote(id)?));
    }

    let query = match object.get("query") {
        Some(query) => compile_selector(query)?,
        None => "qEverything()".to_string(),
    };
    if let Some(kind) = object.get("geometry") {
        return Ok(format!(
            "qGeometry({query}, {})",
            qualified("GeometryType", string(kind, "geometry")?)
        ));
    }
    if object.contains_key("entityType") {
        let entity = object
            .get("entityType")
            .and_then(Value::as_str)
            .ok_or_else(|| DriverError::input("entityType must be a string"))?;
        return Ok(format!(
            "qEntityFilter({query}, {})",
            qualified("EntityType", entity)
        ));
    }
    if let Some(kind) = object.get("bodyType") {
        return Ok(format!(
            "qBodyType({query}, {})",
            qualified("BodyType", string(kind, "bodyType")?)
        ));
    }
    if let Some(point) = object.get("containsPoint") {
        return Ok(format!(
            "qContainsPoint({query}, {})",
            compile_length_vector(point)?
        ));
    }
    if let Some(point) = object.get("closestTo") {
        return Ok(format!(
            "qClosestTo({query}, {})",
            compile_length_vector(point)?
        ));
    }
    if let Some(reference) = object.get("parallelTo") {
        return Ok(format!(
            "qParallelPlanes({query}, {})",
            compile_parallel_reference(reference)?
        ));
    }
    if object.contains_key("largest") {
        flag(object, "largest")?;
        return Ok(format!("qLargest({query})"));
    }
    if object.contains_key("smallest") {
        flag(object, "smallest")?;
        return Ok(format!("qSmallest({query})"));
    }
    if let Some(n) = object.get("nth") {
        if !n.is_i64() && !n.is_u64() {
            return Err(DriverError::input("selector nth must be an integer"));
        }
        return Ok(format!("qNthElement({query}, {})", compile_value(n)?));
    }
    for (key, function) in [("union", "qUnion"), ("intersection", "qIntersection")] {
        if let Some(value) = object.get(key) {
            let queries = value
                .as_array()
                .ok_or_else(|| DriverError::input(format!("selector {key} must be an array")))?
                .iter()
                .map(compile_selector)
                .collect::<Result<Vec<_>>>()?;
            return Ok(format!("{function}([{}])", queries.join(", ")));
        }
    }
    if let Some(value) = object.get("subtraction") {
        let queries = value
            .as_array()
            .ok_or_else(|| DriverError::input("selector subtraction must be an array"))?;
        if queries.len() != 2 {
            return Err(DriverError::input(
                "selector subtraction needs exactly two queries",
            ));
        }
        let first = queries
            .first()
            .ok_or_else(|| DriverError::input("missing subtraction minuend"))?;
        let second = queries
            .get(1)
            .ok_or_else(|| DriverError::input("missing subtraction subtrahend"))?;
        return Ok(format!(
            "qSubtraction({}, {})",
            compile_selector(first)?,
            compile_selector(second)?
        ));
    }
    Err(DriverError::input(format!(
        "unknown selector keys: {}",
        object.keys().cloned().collect::<Vec<_>>().join(", ")
    )))
}

pub fn compile_value(value: &Value) -> Result<String> {
    match value {
        Value::Null => Ok("undefined".to_string()),
        Value::Bool(value) => Ok(value.to_string()),
        Value::Number(value) => Ok(value.to_string()),
        Value::String(value) => compile_string(value),
        Value::Array(values) => Ok(format!(
            "[{}]",
            values
                .iter()
                .map(compile_value)
                .collect::<Result<Vec<_>>>()?
                .join(", ")
        )),
        Value::Object(object) => {
            if object.contains_key("vector") {
                return compile_vector_object(object);
            }
            if object.contains_key("value") && object.contains_key("unit") {
                return compile_quantity_object(object);
            }
            if is_selector(object) {
                return compile_selector(value);
            }
            let entries = object
                .iter()
                .map(|(key, value)| Ok(format!("{}: {}", quote(key)?, compile_value(value)?)))
                .collect::<Result<Vec<_>>>()?;
            Ok(format!("{{ {} }}", entries.join(", ")))
        }
    }
}

pub fn compile_vector(value: &Value, unit: Option<&str>) -> Result<String> {
    let values = value
        .as_array()
        .ok_or_else(|| DriverError::input("vector must be an array"))?;
    if values.len() != 2 && values.len() != 3 {
        return Err(DriverError::input("vector needs two or three components"));
    }
    let components = values
        .iter()
        .map(|value| {
            value
                .as_f64()
                .map(|number| number.to_string())
                .ok_or_else(|| DriverError::input("vector components must be numbers"))
        })
        .collect::<Result<Vec<_>>>()?;
    let suffix = match unit {
        Some(unit) => format!(" * {}", unit_name(unit)?),
        None => String::new(),
    };
    Ok(format!("vector({}){suffix}", components.join(", ")))
}

fn compile_string(value: &str) -> Result<String> {
    if let Some(expression) = value.strip_prefix('=') {
        return Ok(expression.trim().to_string());
    }
    if let Some(variable) = value.strip_prefix('#') {
        if variable.is_empty() {
            return Err(DriverError::input("empty variable reference"));
        }
        return Ok(format!("__variables[{}]", quote(variable)?));
    }
    if looks_like_expression(value) {
        return Ok(value.to_string());
    }
    if let Some((number, unit)) = value.split_once(' ') {
        if number.trim().parse::<f64>().is_ok() && !unit.trim().is_empty() {
            return Ok(format!("{} * {}", number.trim(), unit_name(unit.trim())?));
        }
    }
    quote(value)
}

fn looks_like_expression(value: &str) -> bool {
    !value.is_empty()
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'.')
        && (value.contains('.')
            || value
                .bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_'))
}

fn qualified(family: &str, value: &str) -> String {
    if value.contains('.') {
        value.to_string()
    } else {
        format!("{family}.{value}")
    }
}

fn compile_length_vector(value: &Value) -> Result<String> {
    if value.is_array() {
        return compile_vector(value, Some("m"));
    }
    compile_value(value)
}

fn compile_parallel_reference(value: &Value) -> Result<String> {
    if value.is_array() {
        return compile_vector(value, None);
    }
    compile_value(value)
}

fn compile_vector_object(object: &Map<String, Value>) -> Result<String> {
    let vector = object
        .get("vector")
        .ok_or_else(|| DriverError::input("missing vector"))?;
    let unit = object.get("unit").and_then(Value::as_str);
    compile_vector(vector, unit)
}

fn compile_quantity_object(object: &Map<String, Value>) -> Result<String> {
    let value = object
        .get("value")
        .ok_or_else(|| DriverError::input("missing quantity value"))?;
    let unit = object
        .get("unit")
        .and_then(Value::as_str)
        .ok_or_else(|| DriverError::input("quantity unit must be a string"))?;
    Ok(format!("{} * {}", compile_value(value)?, unit_name(unit)?))
}

fn unit_name(unit: &str) -> Result<&'static str> {
    match unit {
        "m" | "meter" | "metre" => Ok("meter"),
        "cm" | "centimeter" => Ok("centimeter"),
        "mm" | "millimeter" => Ok("millimeter"),
        "um" | "micrometer" => Ok("micrometer"),
        "in" | "inch" => Ok("inch"),
        "deg" | "degree" => Ok("degree"),
        "rad" | "radian" => Ok("radian"),
        _ => Err(DriverError::input(format!("unsupported unit `{unit}`"))),
    }
}

fn optional_type(object: &Map<String, Value>, key: &str, family: &str) -> Result<Option<String>> {
    object
        .get(key)
        .map(|value| string(value, key).map(|value| qualified(family, value)))
        .transpose()
}

fn string<'a>(value: &'a Value, key: &str) -> Result<&'a str> {
    value
        .as_str()
        .ok_or_else(|| DriverError::input(format!("selector {key} must be a string")))
}

fn flag(object: &Map<String, Value>, key: &str) -> Result<()> {
    if object.get(key).and_then(Value::as_bool) == Some(true) {
        Ok(())
    } else {
        Err(DriverError::input(format!("selector {key} must be true")))
    }
}

fn quote(value: &str) -> Result<String> {
    serde_json::to_string(value).map_err(DriverError::from)
}

fn is_selector(object: &Map<String, Value>) -> bool {
    const KEYS: &[&str] = &[
        "createdBy",
        "sketchRegion",
        "geometry",
        "bodyType",
        "containsPoint",
        "closestTo",
        "parallelTo",
        "largest",
        "smallest",
        "nth",
        "union",
        "intersection",
        "subtraction",
        "everything",
        "nothing",
        "fs",
    ];
    object.keys().any(|key| KEYS.contains(&key.as_str()))
        || (object.contains_key("entityType") && object.contains_key("query"))
}
