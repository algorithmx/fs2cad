use smlib::SurfaceParams;

use super::adjacency::{edge_vertices, face_edges};
use super::math::{dot, sub, unit, PARALLEL_COSINE};
use super::*;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Cap {
    Start,
    End,
}

fn face_info(view: &LogicalTopologyView, entity: EntityRef) -> Option<&smlib::FaceInfo> {
    let Some((EntityKind::Face, tag)) = entity.tag() else {
        return None;
    };
    let face = view.entity(EntityKind::Face, tag)?;
    let raw = face.raw.first()?;
    view.snapshot().faces.get(widen(raw.index))
}

fn planar_normal(view: &LogicalTopologyView, entity: EntityRef) -> Option<[f64; 3]> {
    let info = face_info(view, entity)?;
    if !info.is_planar {
        return None;
    }
    unit(info.outward_normal())
}

fn face_center(view: &LogicalTopologyView, entity: EntityRef) -> Option<[f64; 3]> {
    let bounds = face_info(view, entity)?.bbox;
    Some([
        (bounds.min[0] + bounds.max[0]) / 2.0,
        (bounds.min[1] + bounds.max[1]) / 2.0,
        (bounds.min[2] + bounds.max[2]) / 2.0,
    ])
}

fn side_face_parallel(view: &LogicalTopologyView, entity: EntityRef, direction: [f64; 3]) -> bool {
    let Some(info) = face_info(view, entity) else {
        return false;
    };
    match info.surface {
        SurfaceParams::Plane { normal, .. } => {
            unit(normal).is_some_and(|normal| dot(normal, direction).abs() <= PARALLEL_COSINE)
        }
        SurfaceParams::Freeform { normal, .. } if info.is_planar => {
            unit(normal).is_some_and(|normal| dot(normal, direction).abs() <= PARALLEL_COSINE)
        }
        SurfaceParams::Cylinder { axis, .. } | SurfaceParams::Cone { axis, .. } => {
            unit(axis).is_some_and(|axis| dot(axis, direction).abs() >= 1.0 - PARALLEL_COSINE)
        }
        _ if info.surface_kind == SurfaceKind::Extruded => {
            view.edges()
                .iter()
                .filter(|edge| {
                    edge.raw.iter().any(|raw| {
                        view.snapshot()
                            .edges
                            .get(widen(raw.index))
                            .filter(|edge| edge.adjacent_faces.contains(&info.index))
                            .and_then(|edge| unit(sub(edge.end_point, edge.start_point)))
                            .is_some_and(|line| dot(line, direction).abs() >= 1.0 - PARALLEL_COSINE)
                    })
                })
                .take(2)
                .count()
                == 2
        }
        _ => false,
    }
}

fn cap_pair_for_body(
    context: &CadContext,
    body: BodyId,
    faces: &[EntityRef],
) -> Option<(EntityRef, EntityRef)> {
    let view = context.topology(body)?;
    let planar: Vec<(EntityRef, [f64; 3])> = faces
        .iter()
        .filter_map(|face| planar_normal(&view, *face).map(|normal| (*face, normal)))
        .collect();
    let compatible = |start: EntityRef, end: EntityRef, normal: [f64; 3]| {
        faces
            .iter()
            .all(|face| *face == start || *face == end || side_face_parallel(&view, *face, normal))
    };
    let mut pairs = Vec::new();
    for (at, (start, start_normal)) in planar.iter().enumerate() {
        for (end, end_normal) in planar.iter().skip(at.saturating_add(1)) {
            if dot(*start_normal, *end_normal) > -1.0 + PARALLEL_COSINE {
                continue;
            }
            let direction = *end_normal;
            if compatible(*start, *end, direction) {
                pairs.push((*start, *end));
            }
        }
    }
    let preferred = faces
        .iter()
        .rev()
        .nth(1)
        .zip(faces.last())
        .and_then(|(first, last)| pairs.iter().find(|pair| **pair == (*first, *last)).copied());
    let pair = preferred.or_else(|| pairs.into_iter().next())?;
    let (start, end) = pair;
    let start_normal = planar_normal(&view, start)?;
    let between = sub(face_center(&view, end)?, face_center(&view, start)?);
    if dot(start_normal, between) > 0.0 {
        Some((end, start))
    } else {
        Some((start, end))
    }
}

fn cap_related_entities(
    context: &CadContext,
    body: BodyId,
    cap_face: EntityRef,
    of_type: Option<EntityType>,
    out: &mut BTreeSet<EntityRef>,
) {
    let Some(view) = context.topology(body) else {
        return;
    };
    let Some((EntityKind::Face, tag)) = cap_face.tag() else {
        return;
    };
    let Some(face) = view.entity(EntityKind::Face, tag) else {
        return;
    };
    let edges = face_edges(&view, face);
    for edge in &edges {
        if of_type.is_none_or(|kind| kind == EntityType::Edge) {
            out.insert(EntityRef::Entity {
                body,
                kind: EntityKind::Edge,
                tag: *edge,
            });
        }
        if of_type.is_none_or(|kind| kind == EntityType::Vertex) {
            if let Some(edge) = view.entity(EntityKind::Edge, *edge) {
                for vertex in edge_vertices(&view, edge) {
                    out.insert(EntityRef::Entity {
                        body,
                        kind: EntityKind::Vertex,
                        tag: vertex,
                    });
                }
            }
        }
    }
}

fn seed_entities(resolver: &mut Resolver<'_>, query: &Value, key: &str) -> Result<Vec<EntityRef>> {
    let Some(value) = query.get(&Value::from(key)) else {
        return Ok(Vec::new());
    };
    let mut out = Vec::new();
    if let Some(seeds) = value.as_array() {
        for seed in seeds.iter() {
            out.extend(resolver.resolve(seed)?);
        }
    } else {
        out.extend(resolver.resolve(&value)?);
    }
    Ok(out)
}

fn lineage(
    context: &CadContext,
    seeds: &[EntityRef],
    identity_only: bool,
    after: u64,
) -> BTreeSet<EntityRef> {
    let mut tags = BTreeSet::new();
    let mut bodies = BTreeSet::new();
    for seed in seeds {
        if let Some((_, tag)) = seed.tag() {
            tags.insert(tag);
        } else {
            bodies.insert(seed.body());
        }
    }
    let records = context.creation_records();
    loop {
        let before = tags.len();
        for record in &records {
            let parent = match record.origin {
                CreationOrigin::SplitFrom(parent) if !identity_only => Some(parent),
                CreationOrigin::CopyOf(parent) if !identity_only => Some(parent),
                _ => None,
            };
            if record.created_in > after && parent.is_some_and(|parent| tags.contains(&parent)) {
                tags.insert(record.tag);
            }
        }
        if tags.len() == before {
            break;
        }
    }
    tags.into_iter()
        .filter_map(|tag| {
            context.creation(tag).and_then(|record| {
                let entity = EntityRef::Entity {
                    body: record.body,
                    kind: record.kind,
                    tag,
                };
                context.exists(entity).then_some(entity)
            })
        })
        .chain(
            bodies
                .into_iter()
                .map(EntityRef::Body)
                .filter(|body| context.exists(*body)),
        )
        .collect()
}

impl Resolver<'_> {
    pub(super) fn cap_entities(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let id = self.id_member(query, "featureId")?;
        let cap_type = member_name(
            &query
                .get(&Value::from("capType"))
                .ok_or_else(|| Error::type_error("`qCapEntity` needs a `capType`"))?,
        )
        .ok_or_else(|| Error::type_error("`capType` must be a CapType"))?;
        let wanted = match cap_type.as_str() {
            "START" => Some(Cap::Start),
            "END" => Some(Cap::End),
            "EITHER" => None,
            _ => return Err(Error::type_error("`capType` must be START, END, or EITHER")),
        };
        let of_type = self.entity_type(query)?;
        if of_type == Some(EntityType::Body) {
            return Err(Error::type_error("`qCapEntity` cannot resolve bodies"));
        }
        let mut out = BTreeSet::new();
        for body in self.context.bodies_created_by(&id) {
            if self
                .context
                .last_modifying_operation_id(EntityRef::Body(body))
                .is_some_and(|modified| modified != id)
            {
                return Err(Error::unimplemented(
                    "qCapEntity after a later operation modified the body",
                ));
            }
            let faces: Vec<EntityRef> = self
                .context
                .entities_created_by(&id, EntityKind::Face)
                .into_iter()
                .filter(|(candidate, _)| *candidate == body)
                .map(|(body, tag)| EntityRef::Entity {
                    body,
                    kind: EntityKind::Face,
                    tag,
                })
                .collect();
            let Some((start, end)) = cap_pair_for_body(self.context, body, &faces) else {
                continue;
            };
            for (cap, face) in [(Cap::Start, start), (Cap::End, end)] {
                if wanted.is_none_or(|wanted| wanted == cap) {
                    if of_type.is_none_or(|kind| kind == EntityType::Face) {
                        out.insert(face);
                    }
                    cap_related_entities(self.context, body, face, of_type, &mut out);
                }
            }
        }
        Ok(out.into_iter().collect())
    }

    pub(super) fn tracking(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        if query
            .get(&Value::from("trackPartialDependency"))
            .and_then(|value| value.as_bool())
            .unwrap_or(false)
        {
            return Err(Error::unimplemented(
                "qTracking with partial dependencies across merged entities",
            ));
        }
        let after = match query.get(&Value::from("lastOperationId")) {
            Some(value) => {
                let id = id_of(&value)
                    .ok_or_else(|| Error::type_error("`lastOperationId` must be an Id"))?;
                self.context.operation_sequence_for(&id).ok_or_else(|| {
                    Error::type_error("`lastOperationId` is not in the active history")
                })?
            }
            None => 0,
        };
        let identity_only = query
            .get(&Value::from("identityPreservingOnly"))
            .and_then(|value| value.as_bool())
            .unwrap_or(false);
        let seeds = seed_entities(self, query, "subquery1")?;
        let first = lineage(self.context, &seeds, identity_only, after);
        if query.get(&Value::from("subquery2")).is_some() {
            let secondary = seed_entities(self, query, "subquery2")?;
            let second = lineage(self.context, &secondary, identity_only, after);
            return Ok(first
                .into_iter()
                .filter(|entity| second.contains(entity))
                .collect());
        }
        Ok(first.into_iter().collect())
    }

    pub(super) fn attributes(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let name = query
            .get(&Value::from("name"))
            .map(|value| {
                value
                    .as_str()
                    .map(str::to_string)
                    .ok_or_else(|| Error::type_error("an attribute `name` must be a string"))
            })
            .transpose()?;
        let (pattern, exact) = match query.get(&Value::from("valueToMatchExactly")) {
            Some(exact_value) => (Some(exact_value), true),
            None => (query.get(&Value::from("attributePattern")), false),
        };
        let found: BTreeSet<EntityRef> = self
            .context
            .entities_with_attribute(name.as_deref(), pattern.as_ref(), exact)
            .into_iter()
            .collect();
        if query.get(&Value::from("subquery")).is_some() {
            return Ok(self
                .sub(query, "subquery")?
                .into_iter()
                .filter(|entity| found.contains(entity))
                .collect());
        }
        Ok(found.into_iter().collect())
    }

    pub(super) fn split_by(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let id = self.id_member(query, "operationId")?;
        let of_type = self.entity_type(query)?;
        let back = query
            .get(&Value::from("isFromBackBody"))
            .and_then(|value| value.as_bool())
            .ok_or_else(|| Error::type_error("`qSplitBy` needs `isFromBackBody`"))?;
        let mut found = Vec::new();
        for kind in EntityKind::ALL {
            if of_type.is_some_and(|of_type| of_type.kind() != Some(kind)) {
                continue;
            }
            for (body, tag) in self.context.entities_created_by(&id, kind) {
                found.push(EntityRef::Entity { body, kind, tag });
            }
        }
        if !found.is_empty() {
            return Err(Error::unimplemented(format!(
                "qSplitBy front/back provenance ({}) is not recorded by this operation",
                if back { "back" } else { "front" }
            )));
        }
        Ok(found)
    }
}
