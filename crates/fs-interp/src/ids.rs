//! Feature `Id`s and orderings defined on them.
//!
//! An `Id` (`context.fs`) is an array of strings naming a feature, subfeature
//! or operation in a context.

use crate::value::{Map, Value};

/// `@valuesSortedById(context, idToValue)` (`featureList.fs`): the values of
/// `idToValue` in the order the feature ids used as its keys were started on
/// the context. `start_order` gives that sequence number for a key; keys that
/// were never started come last, in map key order.
pub fn values_sorted_by_id(
    id_to_value: &Map,
    mut start_order: impl FnMut(&Value) -> Option<u64>,
) -> Value {
    let mut entries: Vec<(Option<u64>, u32, &Value)> = id_to_value
        .iter()
        .enumerate()
        .map(|(i, (key, value))| {
            (
                start_order(key),
                u32::try_from(i).unwrap_or(u32::MAX),
                value,
            )
        })
        .collect();
    // `Option` sorts `None` first, so never-started keys get their own flag
    // to send them last.
    entries.sort_by_key(|&(order, at, _)| (order.is_none(), order.unwrap_or(0), at));
    Value::array(entries.into_iter().map(|(_, _, v)| v.clone()).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(parts: &[&str]) -> Value {
        Value::array(parts.iter().map(|p| Value::from(*p)).collect())
    }

    #[test]
    fn sorts_by_start_order_then_never_started_last() {
        let mut m = Map::new();
        for (key, value) in [
            (id(&["c"]), Value::from("C")),
            (id(&["a"]), Value::from("A")),
            (id(&["a", "x"]), Value::from("AX")),
            (id(&["b"]), Value::from("B")),
        ] {
            crate::value::map_insert(&mut m, key, value);
        }
        // "b" started first, "a" second; "c" and "a" + "x" never, so they keep
        // map key order (an array sorts after every shorter one).
        let order = |key: &Value| {
            let key = key.as_array().unwrap();
            match key[0].as_str() {
                Some("b") => Some(0),
                Some("a") if key.len() == 1 => Some(1),
                _ => None,
            }
        };
        let out = values_sorted_by_id(&m, order);
        let names: Vec<&str> = out
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_str().unwrap())
            .collect();
        assert_eq!(names, ["B", "A", "C", "AX"]);
    }
}
