use smlib::{SurfaceParams, TessParams, TriMesh};

use super::math::{
    add, cross, distance, dot, norm, point_segment_distance, point_triangle_distance, scale, sub,
    unit, PARALLEL_COSINE, ZERO_LENGTH,
};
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

fn face_info(view: &LogicalTopologyView, entity: EntityRef) -> Option<&smlib::FaceInfo> {
    let Some((EntityKind::Face, tag)) = entity.tag() else {
        return None;
    };
    let face = view.entity(EntityKind::Face, tag)?;
    let raw = face.raw.first()?;
    view.snapshot().faces.get(widen(raw.index))
}

fn mesh(context: &CadContext, body: BodyId) -> Option<TriMesh> {
    context.with_brep(body, |brep| {
        let mut copy = brep.try_clone().ok()?;
        let params = TessParams {
            chord_height_tol: ZERO_LENGTH,
            ..TessParams::default()
        };
        copy.tessellate(&params).ok()
    })?
}

fn mesh_distance(mesh: &TriMesh, point: [f64; 3]) -> Option<f64> {
    mesh_distance_filtered(mesh, point, |_, _| true)
}

fn mesh_face_distance(mesh: &TriMesh, face: &LogicalEntity, point: [f64; 3]) -> Option<f64> {
    mesh_distance_filtered(mesh, point, |_, raw_face| {
        face.raw.iter().any(|raw| raw_face == raw.index)
    })
}

fn mesh_face_farthest(mesh: &TriMesh, face: &LogicalEntity, direction: [f64; 3]) -> Option<f64> {
    mesh.triangles
        .iter()
        .enumerate()
        .filter(|(triangle, _)| {
            let raw_face = mesh.face_ids.get(*triangle).copied().unwrap_or(u32::MAX);
            face.raw.iter().any(|raw| raw_face == raw.index)
        })
        .flat_map(|(_, triangle)| triangle)
        .filter_map(|vertex| mesh.positions.get(widen(*vertex)))
        .map(|point| dot(*point, direction))
        .fold(None, |best, value| {
            Some(best.map_or(value, |old: f64| old.max(value)))
        })
}

fn mesh_distance_filtered(
    mesh: &TriMesh,
    point: [f64; 3],
    include: impl Fn(usize, u32) -> bool,
) -> Option<f64> {
    mesh.triangles
        .iter()
        .enumerate()
        .filter(|(triangle, _)| {
            include(
                *triangle,
                mesh.face_ids.get(*triangle).copied().unwrap_or(u32::MAX),
            )
        })
        .filter_map(|(_, triangle)| {
            let a = mesh.positions.get(widen(triangle[0]))?;
            let b = mesh.positions.get(widen(triangle[1]))?;
            let c = mesh.positions.get(widen(triangle[2]))?;
            Some(point_triangle_distance(point, *a, *b, *c))
        })
        .fold(None, |best, value| {
            Some(best.map_or(value, |old: f64| old.min(value)))
        })
}

#[derive(Debug, Clone, Copy)]
struct Circle {
    center: [f64; 3],
    normal: [f64; 3],
    radius: f64,
    sweep: Option<f64>,
    start: [f64; 3],
    end: [f64; 3],
}

fn full_cylinder_circle(view: &LogicalTopologyView, info: &smlib::EdgeInfo) -> Option<Circle> {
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
        let center = add(
            origin,
            scale(axis, dot(sub(info.start_point, origin), axis)),
        );
        return Some(Circle {
            center,
            normal: axis,
            radius,
            sweep: None,
            start: info.start_point,
            end: info.end_point,
        });
    }
    None
}

fn fitted_circle(info: &smlib::EdgeInfo) -> Option<Circle> {
    let a = info.start_point;
    let b = info.mid_point;
    let c = info.end_point;
    let ab = sub(b, a);
    let ac = sub(c, a);
    let normal = unit(cross(ab, ac))?;
    let ab2 = dot(ab, ab);
    let ac2 = dot(ac, ac);
    let d = 2.0 * (ab2 * ac2 - dot(ab, ac) * dot(ab, ac));
    if d.abs() <= f64::MIN_POSITIVE {
        return None;
    }
    let u = (ac2 * (ab2 - dot(ab, ac))) / d;
    let v = (ab2 * (ac2 - dot(ab, ac))) / d;
    let center = add(a, add(scale(ab, u), scale(ac, v)));
    let radius = distance(a, center);
    let x = unit(sub(a, center))?;
    let y = cross(normal, x);
    let angle = |point| {
        let relative = sub(point, center);
        dot(relative, y).atan2(dot(relative, x))
    };
    let start = angle(a);
    let middle = angle(b);
    let end = angle(c);
    let sweep = (end - start).rem_euclid(std::f64::consts::TAU);
    let middle_sweep = (middle - start).rem_euclid(std::f64::consts::TAU);
    if middle_sweep > sweep {
        return None;
    }
    Some(Circle {
        center,
        normal,
        radius,
        sweep: Some(sweep),
        start: a,
        end: c,
    })
}

fn edge_circle(view: &LogicalTopologyView, edge: &LogicalEntity) -> Option<Circle> {
    let info = edge
        .raw
        .first()
        .and_then(|raw| view.snapshot().edges.get(widen(raw.index)))?;
    if info.curve_kind != CurveKind::Circle {
        return None;
    }
    if edge.closed {
        full_cylinder_circle(view, info)
    } else {
        fitted_circle(info)
    }
}

fn circle_distance(circle: &Circle, point: [f64; 3]) -> f64 {
    let relative = sub(point, circle.center);
    let axial = dot(relative, circle.normal);
    let in_plane = sub(relative, scale(circle.normal, axial));
    let radial = norm(in_plane);
    if let Some(sweep) = circle.sweep {
        let x = unit(sub(circle.start, circle.center));
        let angle = x.map(|x| {
            let y = cross(circle.normal, x);
            dot(in_plane, y)
                .atan2(dot(in_plane, x))
                .rem_euclid(std::f64::consts::TAU)
        });
        if angle.is_none_or(|angle| angle > sweep) {
            return distance(point, circle.start).min(distance(point, circle.end));
        }
    }
    ((radial - circle.radius) * (radial - circle.radius) + axial * axial).sqrt()
}

fn circle_farthest(circle: &Circle, direction: [f64; 3]) -> f64 {
    let axial = dot(circle.normal, direction);
    let interior =
        dot(circle.center, direction) + circle.radius * (1.0 - axial * axial).max(0.0).sqrt();
    let Some(sweep) = circle.sweep else {
        return interior;
    };
    let endpoints = dot(circle.start, direction).max(dot(circle.end, direction));
    let Some(x) = unit(sub(circle.start, circle.center)) else {
        return endpoints;
    };
    let y = cross(circle.normal, x);
    let angle = dot(direction, y).atan2(dot(direction, x));
    let angle = angle.rem_euclid(std::f64::consts::TAU);
    if angle <= sweep {
        interior.max(endpoints)
    } else {
        endpoints
    }
}

fn edge_distance(view: &LogicalTopologyView, edge: &LogicalEntity, point: [f64; 3]) -> Option<f64> {
    if let Some(circle) = edge_circle(view, edge) {
        return Some(circle_distance(&circle, point));
    }
    let mut best: Option<f64> = None;
    for raw in &edge.raw {
        let info = view.snapshot().edges.get(widen(raw.index))?;
        let found = match info.curve_kind {
            CurveKind::Line => point_segment_distance(point, info.start_point, info.end_point),
            CurveKind::Circle
            | CurveKind::Ellipse
            | CurveKind::BSpline
            | CurveKind::Other
            | CurveKind::Unknown => return None,
        };
        best = Some(best.map_or(found, |old| old.min(found)));
    }
    best
}

fn ray_triangle(
    point: [f64; 3],
    direction: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> bool {
    let edge1 = sub(b, a);
    let edge2 = sub(c, a);
    let p = cross(direction, edge2);
    let determinant = dot(edge1, p);
    if determinant.abs() <= ZERO_LENGTH {
        return false;
    }
    let inverse = 1.0 / determinant;
    let t = sub(point, a);
    let u = dot(t, p) * inverse;
    if !(-ZERO_LENGTH..=1.0 + ZERO_LENGTH).contains(&u) {
        return false;
    }
    let q = cross(t, edge1);
    let v = dot(direction, q) * inverse;
    if v < -ZERO_LENGTH || u + v > 1.0 + ZERO_LENGTH {
        return false;
    }
    dot(edge2, q) * inverse > ZERO_LENGTH
}

fn solid_contains(mesh: &TriMesh, point: [f64; 3]) -> Option<bool> {
    if mesh_distance(mesh, point)? <= ZERO_LENGTH {
        return Some(true);
    }
    let direction = unit([1.0, 0.371390676, 0.193185167])?;
    let mut inside = false;
    for triangle in &mesh.triangles {
        let a = mesh.positions.get(widen(triangle[0]))?;
        let b = mesh.positions.get(widen(triangle[1]))?;
        let c = mesh.positions.get(widen(triangle[2]))?;
        if ray_triangle(point, direction, *a, *b, *c) {
            inside = !inside;
        }
    }
    Some(inside)
}

fn entity_distance(context: &CadContext, entity: EntityRef, point: [f64; 3]) -> Option<f64> {
    match entity.tag() {
        Some((EntityKind::Vertex, _)) => {
            vertex_position(context, entity).map(|at| distance(at, point))
        }
        Some((EntityKind::Edge, tag)) => {
            let view = context.topology(entity.body())?;
            let edge = view.entity(EntityKind::Edge, tag)?;
            edge_distance(&view, edge, point)
        }
        Some((EntityKind::Face, tag)) => {
            let view = context.topology(entity.body())?;
            let face = view.entity(EntityKind::Face, tag)?;
            mesh_face_distance(&mesh(context, entity.body())?, face, point)
        }
        None => {
            if let Some(at) = context.point_position(entity.body()) {
                return Some(distance(at, point));
            }
            let mesh = mesh(context, entity.body())?;
            if context.body_kind(entity.body()) == Some(BodyKind::Solid)
                && solid_contains(&mesh, point)?
            {
                Some(0.0)
            } else {
                mesh_distance(&mesh, point)
            }
        }
    }
}

fn entity_farthest(context: &CadContext, entity: EntityRef, direction: [f64; 3]) -> Option<f64> {
    if let Some(point) = vertex_position(context, entity) {
        return Some(dot(point, direction));
    }
    match entity.tag() {
        Some((EntityKind::Vertex, _)) => {
            vertex_position(context, entity).map(|point| dot(point, direction))
        }
        Some((EntityKind::Edge, tag)) => {
            let view = context.topology(entity.body())?;
            let edge = view.entity(EntityKind::Edge, tag)?;
            if let Some(circle) = edge_circle(&view, edge) {
                return Some(circle_farthest(&circle, direction));
            }
            let mut best: Option<f64> = None;
            for raw in &edge.raw {
                let info = view.snapshot().edges.get(widen(raw.index))?;
                if info.curve_kind != CurveKind::Line {
                    return None;
                }
                for point in [info.start_point, info.end_point] {
                    let projection = dot(point, direction);
                    best = Some(best.map_or(projection, |old| old.max(projection)));
                }
            }
            best
        }
        Some((EntityKind::Face, tag)) => {
            let view = context.topology(entity.body())?;
            let face = view.entity(EntityKind::Face, tag)?;
            mesh_face_farthest(&mesh(context, entity.body())?, face, direction)
        }
        None => {
            if let Some(mesh) = mesh(context, entity.body()) {
                return mesh
                    .positions
                    .iter()
                    .map(|point| dot(*point, direction))
                    .fold(None, |best, value| {
                        Some(best.map_or(value, |old: f64| old.max(value)))
                    });
            }
            let bounds = context.bounding_box(entity.body())?;
            let mut best: Option<f64> = None;
            for x in [bounds.min[0], bounds.max[0]] {
                for y in [bounds.min[1], bounds.max[1]] {
                    for z in [bounds.min[2], bounds.max[2]] {
                        let value = dot([x, y, z], direction);
                        best = Some(best.map_or(value, |old| old.max(value)));
                    }
                }
            }
            best
        }
    }
}

impl Resolver<'_> {
    pub(super) fn plane_normal(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let normal = query
            .get(&Value::from("normal"))
            .and_then(|value| crate::direction(&value))
            .and_then(unit)
            .ok_or_else(|| Error::type_error("`normal` must be a nonzero 3D vector"))?;
        let allow_antiparallel = query
            .get(&Value::from("allowAntiparallel"))
            .and_then(|value| value.as_bool())
            .unwrap_or(true);
        let mut out = Vec::new();
        for entity in self.sub(query, "subquery")? {
            let Some(view) = self.context.topology(entity.body()) else {
                continue;
            };
            let Some(info) = face_info(&view, entity).filter(|info| info.is_planar) else {
                continue;
            };
            let cosine = unit(info.outward_normal()).map(|face_normal| dot(face_normal, normal));
            if cosine.is_some_and(|cosine| {
                cosine >= 1.0 - PARALLEL_COSINE
                    || allow_antiparallel && cosine <= -1.0 + PARALLEL_COSINE
            }) {
                out.push(entity);
            }
        }
        Ok(out)
    }

    pub(super) fn faces_parallel_direction(
        &mut self,
        query: &Value,
        planes_only: bool,
    ) -> Result<Vec<EntityRef>> {
        let direction = query
            .get(&Value::from("direction"))
            .and_then(|value| crate::direction(&value))
            .and_then(unit)
            .ok_or_else(|| Error::type_error("`direction` must be a nonzero 3D vector"))?;
        let mut out = Vec::new();
        for entity in self.sub(query, "subquery")? {
            let Some(view) = self.context.topology(entity.body()) else {
                continue;
            };
            let Some(info) = face_info(&view, entity) else {
                continue;
            };
            let parallel = match info.surface {
                SurfaceParams::Plane { normal, .. } => unit(normal)
                    .is_some_and(|normal| dot(normal, direction).abs() <= PARALLEL_COSINE),
                SurfaceParams::Freeform { normal, .. } if info.is_planar => unit(normal)
                    .is_some_and(|normal| dot(normal, direction).abs() <= PARALLEL_COSINE),
                _ if planes_only => false,
                SurfaceParams::Cylinder { axis, .. } => unit(axis)
                    .is_some_and(|axis| dot(axis, direction).abs() >= 1.0 - PARALLEL_COSINE),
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
                                    .is_some_and(|line| {
                                        dot(line, direction).abs() >= 1.0 - PARALLEL_COSINE
                                    })
                            })
                        })
                        .take(2)
                        .count()
                        == 2
                }
                _ => false,
            };
            if parallel {
                out.push(entity);
            }
        }
        Ok(out)
    }

    pub(super) fn contains_point(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let point = query
            .get(&Value::from("point"))
            .and_then(|value| crate::direction(&value))
            .ok_or_else(|| Error::type_error("`point` must be a 3D vector"))?;
        let mut out = Vec::new();
        for entity in self.sub(query, "subquery")? {
            let contains = match entity.tag() {
                None if self.context.body_kind(entity.body()) == Some(BodyKind::Solid) => {
                    solid_contains(
                        &mesh(self.context, entity.body()).ok_or_else(|| {
                            Error::unimplemented("tessellating a body for qContainsPoint")
                        })?,
                        point,
                    )
                }
                None if self.context.body_kind(entity.body()) == Some(BodyKind::Sheet) => {
                    mesh_distance(
                        &mesh(self.context, entity.body()).ok_or_else(|| {
                            Error::unimplemented("tessellating a sheet for qContainsPoint")
                        })?,
                        point,
                    )
                    .map(|distance| distance <= ZERO_LENGTH)
                }
                _ => entity_distance(self.context, entity, point)
                    .map(|distance| distance <= ZERO_LENGTH),
            };
            if contains == Some(true) {
                out.push(entity);
            }
        }
        Ok(out)
    }

    pub(super) fn closest_to(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let point = query
            .get(&Value::from("point"))
            .and_then(|value| crate::direction(&value))
            .ok_or_else(|| Error::type_error("`point` must be a 3D vector"))?;
        let entities = self.sub(query, "subquery")?;
        let mut measured = Vec::new();
        for entity in entities {
            let distance = entity_distance(self.context, entity, point).ok_or_else(|| {
                Error::unimplemented("measuring an entity's distance for qClosestTo")
            })?;
            measured.push((entity, distance));
        }
        let Some(best) = measured
            .iter()
            .map(|(_, distance)| *distance)
            .reduce(f64::min)
        else {
            return Ok(Vec::new());
        };
        Ok(measured
            .into_iter()
            .filter_map(|(entity, distance)| (distance - best <= ZERO_LENGTH).then_some(entity))
            .collect())
    }

    pub(super) fn farthest_along(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let direction = query
            .get(&Value::from("direction"))
            .and_then(|value| crate::direction(&value))
            .and_then(unit)
            .ok_or_else(|| Error::type_error("`direction` must be a nonzero 3D vector"))?;
        let entities = self.sub(query, "subquery")?;
        let mut measured = Vec::new();
        for entity in entities {
            let projection = entity_farthest(self.context, entity, direction).ok_or_else(|| {
                Error::unimplemented("measuring an entity's projection for qFarthestAlong")
            })?;
            measured.push((entity, projection));
        }
        let Some(best) = measured
            .iter()
            .map(|(_, projection)| *projection)
            .reduce(f64::max)
        else {
            return Ok(Vec::new());
        };
        Ok(measured
            .into_iter()
            .filter_map(|(entity, projection)| (best - projection <= ZERO_LENGTH).then_some(entity))
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_arc_can_reach_its_extreme_between_its_endpoints() {
        let circle = Circle {
            center: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            radius: 2.0,
            sweep: Some(std::f64::consts::PI),
            start: [0.0, -2.0, 0.0],
            end: [0.0, 2.0, 0.0],
        };
        assert!((circle_farthest(&circle, [1.0, 0.0, 0.0]) - 2.0).abs() < 1e-12);
    }
}
