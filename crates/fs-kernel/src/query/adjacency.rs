use smlib::SurfaceParams;

use super::math::{bbox_close, distance, dot, norm, sub, unit, PARALLEL_COSINE, ZERO_LENGTH};
use super::*;

fn vertex_position(context: &CadContext, entity: EntityRef) -> Option<[f64; 3]> {
    if let Some(point) = context.point_position(entity.body()) {
        return matches!(entity.tag(), None | Some((EntityKind::Vertex, _))).then_some(point);
    }
    let Some((EntityKind::Vertex, tag)) = entity.tag() else {
        return None;
    };
    let view = context.topology(entity.body())?;
    let vertex = view.entity(EntityKind::Vertex, tag)?;
    let raw = vertex.raw.first()?;
    view.snapshot()
        .vertices
        .get(widen(raw.index))
        .map(|info| info.point)
}

pub(super) fn edge_vertices(
    view: &LogicalTopologyView,
    edge: &LogicalEntity,
) -> BTreeSet<EntityTag> {
    edge.raw
        .iter()
        .filter_map(|raw| view.snapshot().edges.get(widen(raw.index)))
        .flat_map(|info| [info.start_vertex, info.end_vertex])
        .flatten()
        .filter_map(|raw| view.of_raw(EntityKind::Vertex, raw))
        .map(|vertex| vertex.tag)
        .collect()
}

pub(super) fn face_edges(view: &LogicalTopologyView, face: &LogicalEntity) -> BTreeSet<EntityTag> {
    let raw_faces: BTreeSet<u32> = face.raw.iter().map(|raw| raw.index).collect();
    view.edges()
        .iter()
        .filter(|edge| {
            edge.raw.iter().any(|raw| {
                view.snapshot()
                    .edges
                    .get(widen(raw.index))
                    .is_some_and(|info| {
                        info.adjacent_faces
                            .iter()
                            .any(|raw_face| raw_faces.contains(raw_face))
                    })
            })
        })
        .map(|edge| edge.tag)
        .collect()
}

fn entity_vertices(view: &LogicalTopologyView, entity: EntityRef) -> Option<BTreeSet<EntityTag>> {
    let (kind, tag) = entity.tag()?;
    let logical = view.entity(kind, tag)?;
    match kind {
        EntityKind::Vertex => Some(BTreeSet::from([tag])),
        EntityKind::Edge => Some(edge_vertices(view, logical)),
        EntityKind::Face => Some(
            face_edges(view, logical)
                .into_iter()
                .filter_map(|edge| view.entity(EntityKind::Edge, edge))
                .flat_map(|edge| edge_vertices(view, edge))
                .collect(),
        ),
    }
}

fn entity_edges(view: &LogicalTopologyView, entity: EntityRef) -> Option<BTreeSet<EntityTag>> {
    let (kind, tag) = entity.tag()?;
    let logical = view.entity(kind, tag)?;
    match kind {
        EntityKind::Vertex => None,
        EntityKind::Edge => Some(BTreeSet::from([tag])),
        EntityKind::Face => Some(face_edges(view, logical)),
    }
}

fn line_direction(view: &LogicalTopologyView, edge: &LogicalEntity) -> Option<[f64; 3]> {
    let info = edge
        .raw
        .first()
        .and_then(|raw| view.snapshot().edges.get(widen(raw.index)))?;
    if info.curve_kind != CurveKind::Line {
        return None;
    }
    unit(sub(info.end_point, info.start_point)).or_else(|| unit(info.mid_tangent))
}

fn face_info(view: &LogicalTopologyView, entity: EntityRef) -> Option<&smlib::FaceInfo> {
    let Some((EntityKind::Face, tag)) = entity.tag() else {
        return None;
    };
    let face = view.entity(EntityKind::Face, tag)?;
    let raw = face.raw.first()?;
    view.snapshot().faces.get(widen(raw.index))
}

fn close_measure(a: f64, b: f64) -> bool {
    (a - b).abs() <= ZERO_LENGTH.max(1e-7 * a.abs().max(b.abs()))
}

fn cylinder_circle(
    view: &LogicalTopologyView,
    info: &smlib::EdgeInfo,
) -> Option<([f64; 3], [f64; 3], f64)> {
    for raw_face in &info.adjacent_faces {
        let face = view.snapshot().faces.get(widen(*raw_face))?;
        let SurfaceParams::Cylinder {
            origin,
            axis,
            radius,
            ..
        } = face.surface
        else {
            continue;
        };
        let axis = unit(axis)?;
        let center = [
            origin[0] + axis[0] * dot(sub(info.start_point, origin), axis),
            origin[1] + axis[1] * dot(sub(info.start_point, origin), axis),
            origin[2] + axis[2] * dot(sub(info.start_point, origin), axis),
        ];
        return Some((center, axis, radius));
    }
    None
}

fn entities_coincident(resolver: &mut Resolver<'_>, a: EntityRef, b: EntityRef) -> Option<bool> {
    if a == b {
        return Some(true);
    }
    if a.tag().map(|(kind, _)| kind) != b.tag().map(|(kind, _)| kind) {
        return Some(false);
    }
    let body_a = resolver.context.body_kind(a.body())?;
    let body_b = resolver.context.body_kind(b.body())?;
    if body_a != body_b {
        return Some(false);
    }
    match (a.tag(), b.tag()) {
        (None, None) => None,
        (Some((EntityKind::Vertex, _)), Some((EntityKind::Vertex, _))) => Some(
            vertex_position(resolver.context, a)
                .zip(vertex_position(resolver.context, b))
                .is_some_and(|(a, b)| distance(a, b) <= ZERO_LENGTH),
        ),
        (Some((EntityKind::Edge, tag_a)), Some((EntityKind::Edge, tag_b))) => {
            let view_a = resolver.context.topology(a.body())?;
            let view_b = resolver.context.topology(b.body())?;
            let edge_a = view_a.entity(EntityKind::Edge, tag_a)?;
            let edge_b = view_b.entity(EntityKind::Edge, tag_b)?;
            let info_a = edge_a
                .raw
                .first()
                .and_then(|raw| view_a.snapshot().edges.get(widen(raw.index)))?;
            let info_b = edge_b
                .raw
                .first()
                .and_then(|raw| view_b.snapshot().edges.get(widen(raw.index)))?;
            if info_a.curve_kind != info_b.curve_kind
                || !close_measure(info_a.length, info_b.length)
            {
                return Some(false);
            }
            if edge_a.closed && edge_b.closed {
                if info_a.curve_kind == CurveKind::Circle {
                    let circle_a = cylinder_circle(&view_a, info_a)?;
                    let circle_b = cylinder_circle(&view_b, info_b)?;
                    return Some(
                        distance(circle_a.0, circle_b.0) <= ZERO_LENGTH
                            && dot(circle_a.1, circle_b.1).abs() >= 1.0 - PARALLEL_COSINE
                            && close_measure(circle_a.2, circle_b.2),
                    );
                }
                return Some(
                    distance(info_a.start_point, info_b.start_point) <= ZERO_LENGTH
                        && distance(info_a.mid_point, info_b.mid_point) <= ZERO_LENGTH,
                );
            }
            if !matches!(info_a.curve_kind, CurveKind::Line | CurveKind::Circle) {
                return None;
            }
            let forward = distance(info_a.start_point, info_b.start_point) <= ZERO_LENGTH
                && distance(info_a.end_point, info_b.end_point) <= ZERO_LENGTH;
            let reverse = distance(info_a.start_point, info_b.end_point) <= ZERO_LENGTH
                && distance(info_a.end_point, info_b.start_point) <= ZERO_LENGTH;
            Some(
                (forward || reverse) && distance(info_a.mid_point, info_b.mid_point) <= ZERO_LENGTH,
            )
        }
        (Some((EntityKind::Face, _)), Some((EntityKind::Face, _))) => {
            let view_a = resolver.context.topology(a.body())?;
            let view_b = resolver.context.topology(b.body())?;
            let info_a = face_info(&view_a, a)?;
            let info_b = face_info(&view_b, b)?;
            if info_a.surface_kind != info_b.surface_kind
                || !bbox_close(info_a.bbox, info_b.bbox)
                || !close_measure(info_a.area, info_b.area)
            {
                return Some(false);
            }
            let same = match (info_a.surface, info_b.surface) {
                (
                    SurfaceParams::Plane {
                        origin: oa,
                        normal: na,
                        ..
                    },
                    SurfaceParams::Plane {
                        origin: ob,
                        normal: nb,
                        ..
                    },
                ) => {
                    dot(na, nb).abs() >= 1.0 - PARALLEL_COSINE
                        && (dot(sub(oa, ob), na)).abs() <= ZERO_LENGTH
                }
                (
                    SurfaceParams::Cylinder {
                        origin: oa,
                        axis: aa,
                        radius: ra,
                        ..
                    },
                    SurfaceParams::Cylinder {
                        origin: ob,
                        axis: ab,
                        radius: rb,
                        ..
                    },
                ) => {
                    let ua = unit(aa)?;
                    let ub = unit(ab)?;
                    close_measure(ra, rb)
                        && dot(ua, ub).abs() >= 1.0 - PARALLEL_COSINE
                        && norm(sub(sub(oa, ob), scale_axis(ua, dot(sub(oa, ob), ua))))
                            <= ZERO_LENGTH
                }
                (
                    SurfaceParams::Sphere {
                        center: ca,
                        radius: ra,
                        ..
                    },
                    SurfaceParams::Sphere {
                        center: cb,
                        radius: rb,
                        ..
                    },
                ) => distance(ca, cb) <= ZERO_LENGTH && close_measure(ra, rb),
                _ => return None,
            };
            Some(same)
        }
        _ => Some(false),
    }
}

fn scale_axis(axis: [f64; 3], by: f64) -> [f64; 3] {
    [axis[0] * by, axis[1] * by, axis[2] * by]
}

impl Resolver<'_> {
    pub(super) fn adjacent(&mut self, query: &Value, by_edge: bool) -> Result<Vec<EntityRef>> {
        let of_type = self
            .entity_type(query)?
            .filter(|kind| *kind != EntityType::Body && (!by_edge || *kind != EntityType::Vertex));
        let seeds = self.sub(query, "query")?;
        let mut candidates = BTreeSet::new();
        for body in seeds
            .iter()
            .map(|entity| entity.body())
            .collect::<BTreeSet<_>>()
        {
            self.body_entities(body, of_type, &mut candidates);
        }
        let mut out = Vec::new();
        for candidate in candidates {
            let Some(view) = self.context.topology(candidate.body()) else {
                continue;
            };
            let candidate_parts = if by_edge {
                entity_edges(&view, candidate)
            } else {
                entity_vertices(&view, candidate)
            };
            let Some(candidate_parts) = candidate_parts else {
                continue;
            };
            let adjacent = seeds.iter().filter(|seed| **seed != candidate).any(|seed| {
                if seed.body() != candidate.body() {
                    return false;
                }
                let seed_parts = if by_edge {
                    entity_edges(&view, *seed)
                } else {
                    entity_vertices(&view, *seed)
                };
                seed_parts
                    .is_some_and(|parts| parts.iter().any(|part| candidate_parts.contains(part)))
            });
            if adjacent {
                out.push(candidate);
            }
        }
        Ok(out)
    }

    pub(super) fn unique_vertices(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let mut unique: Vec<(EntityRef, [f64; 3])> = Vec::new();
        for entity in self.sub(query, "subquery")? {
            let Some(point) = vertex_position(self.context, entity) else {
                continue;
            };
            if let Some(existing) = unique
                .iter_mut()
                .find(|(_, other)| distance(point, *other) <= ZERO_LENGTH)
            {
                if entity < existing.0 {
                    *existing = (entity, point);
                }
            } else {
                unique.push((entity, point));
            }
        }
        unique.sort_by_key(|(entity, _)| *entity);
        Ok(unique.into_iter().map(|(entity, _)| entity).collect())
    }

    pub(super) fn parallel_edges(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let (candidates, references) = if query.get(&Value::from("queryToFilter")).is_some() {
            let candidates = self.sub(query, "queryToFilter")?;
            let references = if query.get(&Value::from("edges")).is_some() {
                self.sub(query, "edges")?
            } else {
                Vec::new()
            };
            (candidates, references)
        } else {
            let references = self.sub(query, "subquery")?;
            let mut candidates = BTreeSet::new();
            for body in references
                .iter()
                .map(|entity| entity.body())
                .collect::<BTreeSet<_>>()
            {
                self.body_entities(body, Some(EntityType::Edge), &mut candidates);
            }
            (candidates.into_iter().collect(), references)
        };
        let mut directions = Vec::new();
        if let Some(direction) = query.get(&Value::from("direction")) {
            let direction = crate::direction(&direction)
                .and_then(unit)
                .ok_or_else(|| Error::type_error("`direction` must be a nonzero 3D vector"))?;
            directions.push(direction);
        } else {
            for entity in references {
                let Some((EntityKind::Edge, tag)) = entity.tag() else {
                    continue;
                };
                let Some(view) = self.context.topology(entity.body()) else {
                    continue;
                };
                if let Some(direction) = view
                    .entity(EntityKind::Edge, tag)
                    .and_then(|edge| line_direction(&view, edge))
                {
                    directions.push(direction);
                }
            }
        }
        if directions.is_empty() {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        for entity in candidates {
            let Some((EntityKind::Edge, tag)) = entity.tag() else {
                continue;
            };
            let Some(view) = self.context.topology(entity.body()) else {
                continue;
            };
            let parallel = view
                .entity(EntityKind::Edge, tag)
                .and_then(|edge| line_direction(&view, edge))
                .is_some_and(|direction| {
                    directions
                        .iter()
                        .any(|reference| dot(direction, *reference).abs() >= 1.0 - PARALLEL_COSINE)
                });
            if parallel {
                out.push(entity);
            }
        }
        Ok(out)
    }

    pub(super) fn coincident(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let targets = self.sub(query, "target")?;
        let candidates = self.sub(query, "subquery")?;
        let mut out = Vec::new();
        for candidate in candidates {
            for target in &targets {
                let Some(same) = entities_coincident(self, candidate, *target) else {
                    return Err(Error::unimplemented(
                        "comparing these entities for coincidence",
                    ));
                };
                if same {
                    out.push(candidate);
                    break;
                }
            }
        }
        Ok(out)
    }
}
