//! Feature-pattern instance state and transform helpers.

use std::collections::BTreeMap;

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::{map_insert, Map, Value};

use crate::context::{CadContext, EntityRef};
use crate::naming::{id_path, is_within, Id};
use crate::{context_arg, direction, id_arg, length_vector_m, CadKernel};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Transform {
    linear: [[f64; 3]; 3],
    translation: [f64; 3],
}

impl Transform {
    fn identity() -> Self {
        Transform {
            linear: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0; 3],
        }
    }

    fn from_value(value: &Value) -> Option<Self> {
        let rows = value.get(&Value::from("linear"))?.as_array()?.clone();
        let [x, y, z] = rows.as_slice() else {
            return None;
        };
        Some(Transform {
            linear: [direction(x)?, direction(y)?, direction(z)?],
            translation: length_vector_m(&value.get(&Value::from("translation"))?)?,
        })
    }

    fn apply(self, point: [f64; 3]) -> [f64; 3] {
        [
            self.linear[0][0] * point[0]
                + self.linear[0][1] * point[1]
                + self.linear[0][2] * point[2]
                + self.translation[0],
            self.linear[1][0] * point[0]
                + self.linear[1][1] * point[1]
                + self.linear[1][2] * point[2]
                + self.translation[1],
            self.linear[2][0] * point[0]
                + self.linear[2][1] * point[1]
                + self.linear[2][2] * point[2]
                + self.translation[2],
        ]
    }

    /// `self * next`, applying `next` first, as std `transform.fs` defines it.
    fn compose(self, next: Self) -> Self {
        let linear = [
            [
                self.linear[0][0] * next.linear[0][0]
                    + self.linear[0][1] * next.linear[1][0]
                    + self.linear[0][2] * next.linear[2][0],
                self.linear[0][0] * next.linear[0][1]
                    + self.linear[0][1] * next.linear[1][1]
                    + self.linear[0][2] * next.linear[2][1],
                self.linear[0][0] * next.linear[0][2]
                    + self.linear[0][1] * next.linear[1][2]
                    + self.linear[0][2] * next.linear[2][2],
            ],
            [
                self.linear[1][0] * next.linear[0][0]
                    + self.linear[1][1] * next.linear[1][0]
                    + self.linear[1][2] * next.linear[2][0],
                self.linear[1][0] * next.linear[0][1]
                    + self.linear[1][1] * next.linear[1][1]
                    + self.linear[1][2] * next.linear[2][1],
                self.linear[1][0] * next.linear[0][2]
                    + self.linear[1][1] * next.linear[1][2]
                    + self.linear[1][2] * next.linear[2][2],
            ],
            [
                self.linear[2][0] * next.linear[0][0]
                    + self.linear[2][1] * next.linear[1][0]
                    + self.linear[2][2] * next.linear[2][0],
                self.linear[2][0] * next.linear[0][1]
                    + self.linear[2][1] * next.linear[1][1]
                    + self.linear[2][2] * next.linear[2][1],
                self.linear[2][0] * next.linear[0][2]
                    + self.linear[2][1] * next.linear[1][2]
                    + self.linear[2][2] * next.linear[2][2],
            ],
        ];
        Transform {
            linear,
            translation: self.apply(next.translation),
        }
    }

    fn inverse(self) -> Option<Self> {
        let [a, b, c] = self.linear[0];
        let [d, e, f] = self.linear[1];
        let [g, h, i] = self.linear[2];
        let determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        if !determinant.is_finite() || determinant == 0.0 {
            return None;
        }
        let linear = [
            [
                (e * i - f * h) / determinant,
                (c * h - b * i) / determinant,
                (b * f - c * e) / determinant,
            ],
            [
                (f * g - d * i) / determinant,
                (a * i - c * g) / determinant,
                (c * d - a * f) / determinant,
            ],
            [
                (d * h - e * g) / determinant,
                (b * g - a * h) / determinant,
                (a * e - b * d) / determinant,
            ],
        ];
        let inverse_linear = Transform {
            linear,
            translation: [0.0; 3],
        };
        let translation = inverse_linear.apply(self.translation);
        Some(Transform {
            linear,
            translation: [-translation[0], -translation[1], -translation[2]],
        })
    }

    fn into_value(self) -> Value {
        let row = |row: [f64; 3]| Value::array(row.into_iter().map(Value::from).collect());
        let mut transform = Map::new();
        map_insert(
            &mut transform,
            Value::from("linear"),
            Value::array(self.linear.into_iter().map(row).collect()),
        );
        map_insert(
            &mut transform,
            Value::from("translation"),
            Value::array(self.translation.into_iter().map(Value::from).collect()),
        );
        Value::map(transform)
    }
}

#[derive(Debug, Clone)]
pub(crate) struct PatternInstance {
    id: Id,
    transform: Transform,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct PatternStore {
    instances: Vec<PatternInstance>,
    pub(crate) data: BTreeMap<Id, Value>,
}

impl PatternStore {
    pub(crate) fn close_feature(&mut self, feature: &[String]) {
        self.instances
            .retain(|instance| !is_within(feature, &instance.id));
    }
}

fn full_transform(context: &CadContext) -> Transform {
    context.with_metadata(|metadata| {
        metadata
            .patterns
            .instances
            .iter()
            .fold(Transform::identity(), |full, instance| {
                full.compose(instance.transform)
            })
    })
}

fn created_by(context: &CadContext, entity: EntityRef, instance: &Id) -> bool {
    match entity {
        EntityRef::Body(body) => context
            .body_created_by(body)
            .is_some_and(|creator| is_within(instance, &creator)),
        EntityRef::Entity { tag, .. } => context.creation(tag).is_some_and(|record| {
            record
                .created_by
                .iter()
                .any(|creator| is_within(instance, creator))
        }),
    }
}

fn remainder_transform(context: &CadContext, references: &[EntityRef]) -> Option<Transform> {
    let full = full_transform(context);
    let deepest = context.with_metadata(|metadata| {
        metadata
            .patterns
            .instances
            .iter()
            .enumerate()
            .filter(|(_, instance)| {
                references
                    .iter()
                    .any(|entity| created_by(context, *entity, &instance.id))
            })
            .map(|(index, _)| index)
            .last()
    });
    let Some(deepest) = deepest else {
        return Some(full);
    };
    let through_referenced = context.with_metadata(|metadata| {
        metadata
            .patterns
            .instances
            .iter()
            .take(deepest.saturating_add(1))
            .fold(Transform::identity(), |transform, instance| {
                transform.compose(instance.transform)
            })
    });
    Some(full.compose(through_referenced.inverse()?))
}

fn push_instance(context: &CadContext, args: &[Value]) -> BuiltinResult {
    let Some(id) = id_arg(args, 1) else {
        return BuiltinResult::Error("expects an instance Id".into());
    };
    let Some(transform) = args
        .get(2)
        .and_then(|definition| definition.get(&Value::from("transform")))
        .and_then(|transform| Transform::from_value(&transform))
    else {
        return BuiltinResult::Error("expects `transform`, a Transform".into());
    };
    context.with_metadata_mut(|metadata| {
        metadata
            .patterns
            .instances
            .push(PatternInstance { id, transform });
    });
    BuiltinResult::Value(Value::Undefined)
}

fn pop_instance(context: &CadContext, args: &[Value]) -> BuiltinResult {
    let Some(id) = id_arg(args, 1) else {
        return BuiltinResult::Error("expects an instance Id".into());
    };
    context.with_metadata_mut(|metadata| {
        let last = metadata.patterns.instances.last();
        if last.is_some_and(|instance| instance.id == id) {
            metadata.patterns.instances.pop();
            BuiltinResult::Value(Value::Undefined)
        } else {
            BuiltinResult::Error(format!(
                "feature pattern instance `{}` is not the innermost instance",
                id_path(&id)
            ))
        }
    })
}

/// The M1.6 feature-pattern builtins, or `None` for another name.
pub(crate) fn builtin(kernel: &CadKernel, name: &str, args: &[Value]) -> Option<BuiltinResult> {
    let Some(context) = context_arg(args) else {
        if matches!(
            name,
            "@setPatternData"
                | "@getFullPatternTransform"
                | "@getRemainderPatternTransform"
                | "@isInFeaturePattern"
                | "@setFeaturePatternInstanceData"
                | "@unsetFeaturePatternInstanceData"
        ) {
            return Some(BuiltinResult::Error(format!("{name} expects a Context")));
        }
        return None;
    };
    match name {
        "@setPatternData" => {
            let Some(id) = id_arg(args, 1) else {
                return Some(BuiltinResult::Error("expects a pattern feature Id".into()));
            };
            let Some(definition) = args.get(2).filter(|value| value.as_map().is_some()) else {
                return Some(BuiltinResult::Error("expects pattern data, a map".into()));
            };
            context.with_metadata_mut(|metadata| {
                metadata.patterns.data.insert(id, definition.clone());
            });
            Some(BuiltinResult::Value(Value::Undefined))
        }
        "@setFeaturePatternInstanceData" => Some(push_instance(context, args)),
        "@unsetFeaturePatternInstanceData" => Some(pop_instance(context, args)),
        "@isInFeaturePattern" => Some(BuiltinResult::Value(Value::Bool(
            context.with_metadata(|metadata| !metadata.patterns.instances.is_empty()),
        ))),
        "@getFullPatternTransform" => {
            Some(BuiltinResult::Value(full_transform(context).into_value()))
        }
        "@getRemainderPatternTransform" => {
            let Some(references) = args
                .get(1)
                .and_then(|definition| definition.get(&Value::from("references")))
            else {
                return Some(BuiltinResult::Error("expects `references`, a Query".into()));
            };
            let references =
                match kernel.with_resolver(context, |resolver| resolver.resolve(&references)) {
                    Ok(references) => references,
                    Err(error) => return Some(BuiltinResult::Fail(error)),
                };
            match remainder_transform(context, &references) {
                Some(transform) => Some(BuiltinResult::Value(transform.into_value())),
                None => Some(BuiltinResult::Error(
                    "a referenced feature-pattern transform is singular".into(),
                )),
            }
        }
        _ => None,
    }
}
