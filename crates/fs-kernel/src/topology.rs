//! The seam and pole facade: the topology of a body as FeatureScript sees it.
//!
//! SMLib models a periodic surface with a seam edge, and a sphere with two
//! pole vertices, where FeatureScript (like Parasolid) has neither. A cylinder
//! is `3F/3E/2V` to SMLib and `3F/2E/0V` to FeatureScript; a sphere `1F/1E/2V`
//! and `1F/0E/0V`. An operation also splits edges where they cross a seam: the
//! circle where two spheres meet comes back as three pieces.
//!
//! A [`LogicalTopologyView`] is built from a body's raw topology once per
//! change to the body. It lists the entities FeatureScript knows, each with the
//! SMLib entities behind it, so that a query never shows a seam while an
//! operation can still reach it:
//!
//! * An edge SMLib reports as a seam (both of its uses on one face) is hidden.
//! * A vertex is hidden when it is only there for the parametrisation: all its
//!   edges are seams (the pole of a whole sphere), or each of its edges is a
//!   closed edge that starts and ends at it (the seam vertex of a cylinder's
//!   end circle).
//! * Two edges that meet at a vertex nothing else meets at, and are pieces of
//!   one straight line or one circle, are one entity and the vertex is hidden.
//!   In a closed solid such a vertex is always a split. In an open body (a
//!   wire or sheet, say a sketch) two collinear segments are two entities the
//!   user drew, so there the vertex also has to be on a seam or a pole.
//!
//! A hidden entity keeps its tag and is listed by the view, so an operation
//! can still find it.

use std::collections::BTreeMap;
use std::fmt;

use smlib::{CurveKind, EdgeInfo, TopoSnapshot, VertexInfo};

use crate::naming::{EntityKind, EntityTag};

/// One SMLib face, edge or vertex, by its index in the body's topology
/// snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawEntity {
    pub index: u32,
    pub tag: EntityTag,
}

/// An entity as FeatureScript sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogicalEntity {
    pub kind: EntityKind,
    /// Identity: the tag of the first SMLib entity behind it.
    pub tag: EntityTag,
    /// The SMLib entities behind it: one, or several when SMLib split the
    /// entity. None for the vertex of a point body, which SMLib does not hold.
    pub raw: Vec<RawEntity>,
    /// The entity closes on itself, so it has a vertex at neither end.
    pub closed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TopologyCounts {
    pub faces: usize,
    pub edges: usize,
    pub vertices: usize,
}

impl fmt::Display for TopologyCounts {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}F/{}E/{}V", self.faces, self.edges, self.vertices)
    }
}

/// Two curves are the same within this fraction of their size.
const SAME_CURVE: f64 = 1e-7;
/// Two directions are parallel within this sine.
const PARALLEL_SINE: f64 = 1e-7;
/// Below this size (metres) the tolerances stop shrinking.
const MIN_SCALE: f64 = 1e-9;
/// The sine below which three points are taken to be on one line.
const COLLINEAR_SINE: f64 = 1e-4;

pub struct LogicalTopologyView {
    solid: bool,
    counts: TopologyCounts,
    raw_counts: TopologyCounts,
    faces: Vec<LogicalEntity>,
    edges: Vec<LogicalEntity>,
    vertices: Vec<LogicalEntity>,
    hidden_edges: Vec<RawEntity>,
    hidden_vertices: Vec<RawEntity>,
    /// Logical entity by identity.
    by_tag: BTreeMap<EntityTag, (EntityKind, usize)>,
    /// The logical entity behind each raw entity, seams and hidden vertices
    /// excepted.
    by_raw: BTreeMap<(EntityKind, u32), EntityTag>,
    snapshot: TopoSnapshot,
}

impl LogicalTopologyView {
    /// The view of a body's raw topology. Every raw entity must carry a tag.
    pub fn build(snapshot: TopoSnapshot) -> Self {
        let solid = snapshot.is_manifold_solid;
        let is_seam: Vec<bool> = snapshot.edges.iter().map(|edge| edge.is_seam).collect();

        // Which edges are pieces of one entity, and which vertices are hidden.
        let mut pieces = Pieces::new(snapshot.edges.len());
        let mut vertex_hidden = vec![false; snapshot.vertices.len()];
        for (vi, (vertex, hidden)) in snapshot
            .vertices
            .iter()
            .zip(vertex_hidden.iter_mut())
            .enumerate()
        {
            let visible: Vec<u32> = vertex
                .incident_edges
                .iter()
                .copied()
                .filter(|&e| is_seam.get(widen(e)) == Some(&false))
                .collect();
            let here = u32::try_from(vi).unwrap_or(u32::MAX);
            let edge = |e: u32| snapshot.edges.get(widen(e));
            let closes_at = |e: u32| {
                edge(e).is_some_and(|edge| {
                    edge.start_vertex == Some(here) && edge.end_vertex == Some(here)
                })
            };
            // (A) nothing but seams reaches it, or (B) what reaches it all
            // closes there: it is a point on a periodic boundary.
            if visible.is_empty() || visible.iter().all(|&e| closes_at(e)) {
                *hidden = true;
            } else if let [a, b] = visible[..] {
                let on_periodic_boundary = vertex.is_on_seam || vertex.is_on_pole;
                if let (Some(a), Some(b)) = (edge(a), edge(b)) {
                    if (solid || on_periodic_boundary) && continues(a, b, vertex, &snapshot) {
                        *hidden = true;
                        pieces.join(widen(a.index), widen(b.index));
                    }
                }
            }
        }

        let mut hidden_edges = Vec::new();
        let mut groups: BTreeMap<usize, Vec<RawEntity>> = BTreeMap::new();
        for (ei, (edge, seam)) in snapshot.edges.iter().zip(&is_seam).enumerate() {
            let raw = raw_entity(edge.tag, ei);
            if *seam {
                hidden_edges.push(raw);
            } else {
                groups.entry(pieces.root(ei)).or_default().push(raw);
            }
        }
        let mut groups: Vec<Vec<RawEntity>> = groups.into_values().collect();
        groups.sort_by_key(|group| group.first().map_or(0, |piece| piece.index));
        let edges = groups
            .into_iter()
            .map(|raw| {
                // The edge behind a piece, which SMLib's indices always resolve.
                let edge = |piece: &RawEntity| snapshot.edges.get(widen(piece.index));
                let every_piece_closed = raw.iter().filter_map(edge).all(|edge| edge.is_closed);
                let visible_end = raw.iter().filter_map(edge).any(|edge| {
                    [edge.start_vertex, edge.end_vertex]
                        .into_iter()
                        .flatten()
                        .any(|v| vertex_hidden.get(widen(v)) == Some(&false))
                });
                LogicalEntity {
                    kind: EntityKind::Edge,
                    tag: raw.first().map_or(EntityTag::new(0), |piece| piece.tag),
                    raw,
                    closed: every_piece_closed || !visible_end,
                }
            })
            .collect();

        let faces = snapshot
            .faces
            .iter()
            .enumerate()
            .map(|(fi, face)| LogicalEntity {
                kind: EntityKind::Face,
                tag: raw_entity(face.tag, fi).tag,
                raw: vec![raw_entity(face.tag, fi)],
                closed: false,
            })
            .collect();

        let mut vertices = Vec::new();
        let mut hidden_vertices = Vec::new();
        for (vi, (vertex, hidden)) in snapshot.vertices.iter().zip(&vertex_hidden).enumerate() {
            let raw = raw_entity(vertex.tag, vi);
            if *hidden {
                hidden_vertices.push(raw);
            } else {
                vertices.push(LogicalEntity {
                    kind: EntityKind::Vertex,
                    tag: raw.tag,
                    raw: vec![raw],
                    closed: false,
                });
            }
        }

        let mut by_tag = BTreeMap::new();
        let mut by_raw = BTreeMap::new();
        for (kind, list) in [
            (EntityKind::Face, &faces),
            (EntityKind::Edge, &edges),
            (EntityKind::Vertex, &vertices),
        ] {
            for (at, entity) in list.iter().enumerate() {
                let before = by_tag.insert(entity.tag, (kind, at));
                debug_assert!(
                    before.is_none(),
                    "two entities carry tag {}",
                    entity.tag.get()
                );
                for piece in &entity.raw {
                    by_raw.insert((kind, piece.index), entity.tag);
                }
            }
        }
        LogicalTopologyView {
            solid,
            counts: TopologyCounts {
                faces: faces.len(),
                edges: edges.len(),
                vertices: vertices.len(),
            },
            raw_counts: TopologyCounts {
                faces: snapshot.faces.len(),
                edges: snapshot.edges.len(),
                vertices: snapshot.vertices.len(),
            },
            faces,
            edges,
            vertices,
            hidden_edges,
            hidden_vertices,
            by_tag,
            by_raw,
            snapshot,
        }
    }

    /// The view of a point body, which is one vertex and nothing else. SMLib
    /// does not hold the vertex, so it has no raw entity.
    pub fn point(vertex: EntityTag) -> Self {
        let counts = TopologyCounts {
            faces: 0,
            edges: 0,
            vertices: 1,
        };
        LogicalTopologyView {
            solid: false,
            counts,
            raw_counts: counts,
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: vec![LogicalEntity {
                kind: EntityKind::Vertex,
                tag: vertex,
                raw: Vec::new(),
                closed: false,
            }],
            hidden_edges: Vec::new(),
            hidden_vertices: Vec::new(),
            by_tag: BTreeMap::from([(vertex, (EntityKind::Vertex, 0))]),
            by_raw: BTreeMap::new(),
            snapshot: TopoSnapshot {
                is_manifold_solid: false,
                faces: Vec::new(),
                edges: Vec::new(),
                vertices: Vec::new(),
            },
        }
    }

    pub fn is_solid(&self) -> bool {
        self.solid
    }

    /// What FeatureScript sees.
    pub fn counts(&self) -> TopologyCounts {
        self.counts
    }

    /// What SMLib holds, seams and poles included.
    pub fn raw_counts(&self) -> TopologyCounts {
        self.raw_counts
    }

    pub fn faces(&self) -> &[LogicalEntity] {
        &self.faces
    }

    pub fn edges(&self) -> &[LogicalEntity] {
        &self.edges
    }

    pub fn vertices(&self) -> &[LogicalEntity] {
        &self.vertices
    }

    pub fn entities(&self, kind: EntityKind) -> &[LogicalEntity] {
        match kind {
            EntityKind::Face => &self.faces,
            EntityKind::Edge => &self.edges,
            EntityKind::Vertex => &self.vertices,
        }
    }

    /// The entity of `kind` a tag names.
    pub fn entity(&self, kind: EntityKind, tag: EntityTag) -> Option<&LogicalEntity> {
        let (at_kind, at) = *self.by_tag.get(&tag)?;
        self.entities(kind).get(at).filter(|_| at_kind == kind)
    }

    /// The entity behind a raw entity. `None` for a seam edge or a hidden
    /// vertex.
    pub fn of_raw(&self, kind: EntityKind, index: u32) -> Option<&LogicalEntity> {
        self.entity(kind, *self.by_raw.get(&(kind, index))?)
    }

    /// The seam edges, which belong to no logical entity.
    pub fn hidden_edges(&self) -> &[RawEntity] {
        &self.hidden_edges
    }

    /// The vertices that only the parametrisation needs, which belong to no
    /// logical entity.
    pub fn hidden_vertices(&self) -> &[RawEntity] {
        &self.hidden_vertices
    }

    /// The SMLib topology the view was built from: geometry, adjacency, and
    /// the raw entities behind the logical ones.
    pub fn snapshot(&self) -> &TopoSnapshot {
        &self.snapshot
    }
}

/// A `u32` index from SMLib as a `usize`. A `u32` always fits in the `usize`
/// of the targets SMLib builds for, so the fallback is never taken.
fn widen(v: u32) -> usize {
    usize::try_from(v).unwrap_or(usize::MAX)
}

/// The raw entity at `index`. A negative tag, which no tag of ours is, reads
/// as no tag.
fn raw_entity(tag: Option<i64>, index: usize) -> RawEntity {
    RawEntity {
        index: u32::try_from(index).unwrap_or(u32::MAX),
        tag: tag.map_or(EntityTag::new(0), |tag| {
            EntityTag::new(u64::try_from(tag).unwrap_or(0))
        }),
    }
}

/// Which raw edges are pieces of one entity.
struct Pieces {
    parent: Vec<usize>,
}

impl Pieces {
    fn new(n: usize) -> Self {
        Pieces {
            parent: (0..n).collect(),
        }
    }

    /// With path halving. Every entry names an entry, so the walk ends.
    fn root(&mut self, mut at: usize) -> usize {
        while let Some(parent) = self.parent.get(at).copied() {
            if parent == at {
                break;
            }
            let grandparent = self.parent.get(parent).copied().unwrap_or(parent);
            if let Some(slot) = self.parent.get_mut(at) {
                *slot = grandparent;
            }
            at = grandparent;
        }
        at
    }

    fn join(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.root(a), self.root(b));
        if let Some(slot) = self.parent.get_mut(rb) {
            *slot = ra;
        }
    }
}

type Point = [f64; 3];

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: Point) -> f64 {
    dot(a, a).sqrt()
}

fn dist(a: Point, b: Point) -> f64 {
    norm(sub(a, b))
}

/// Where an edge ends. A vertex is preferred over the curve's own interval,
/// which SMLib reports as one point even for an edge that two vertices bound.
fn ends(edge: &EdgeInfo, snapshot: &TopoSnapshot) -> [Point; 2] {
    let vertex = |v: Option<u32>| {
        v.and_then(|v| snapshot.vertices.get(widen(v)))
            .map(|vertex| vertex.point)
    };
    [
        vertex(edge.start_vertex).unwrap_or(edge.start_point),
        vertex(edge.end_vertex).unwrap_or(edge.end_point),
    ]
}

/// The end of `edge` away from `at`.
fn far_end(edge: &EdgeInfo, at: Point, snapshot: &TopoSnapshot) -> Option<Point> {
    let [a, b] = ends(edge, snapshot);
    let (da, db) = (dist(a, at), dist(b, at));
    (da != db).then_some(if da < db { b } else { a })
}

/// Whether two edges are pieces of one curve that passes smoothly through
/// `at`. Only a straight line and a circle can be told from three points
/// each; anything else is left as it is.
fn continues(a: &EdgeInfo, b: &EdgeInfo, at: &VertexInfo, snapshot: &TopoSnapshot) -> bool {
    match (a.curve_kind, b.curve_kind) {
        (CurveKind::Line, CurveKind::Line) => {
            let (Some(u), Some(v)) = (
                far_end(a, at.point, snapshot),
                far_end(b, at.point, snapshot),
            ) else {
                return false;
            };
            let (u, v) = (sub(u, at.point), sub(v, at.point));
            let (lu, lv) = (norm(u), norm(v));
            // On one line, and on opposite sides of `at`: the line passes
            // through, it does not double back.
            lu > 0.0 && lv > 0.0 && norm(cross(u, v)) <= PARALLEL_SINE * lu * lv && dot(u, v) < 0.0
        }
        (CurveKind::Circle, CurveKind::Circle) => circle_continues(a, b, at.point, snapshot),
        _ => false,
    }
}

fn circle_continues(a: &EdgeInfo, b: &EdgeInfo, at: Point, snapshot: &TopoSnapshot) -> bool {
    let circle = |edge: &EdgeInfo| {
        let [start, end] = ends(edge, snapshot);
        fit_circle(start, edge.mid_point, end)
    };
    let (Some((ca, ra)), Some((cb, rb))) = (circle(a), circle(b)) else {
        return false;
    };
    let scale = ra.max(rb).max(MIN_SCALE);
    if dist(ca, cb) > SAME_CURVE * scale || (ra - rb).abs() > SAME_CURVE * scale {
        return false;
    }
    if (dist(at, ca) - ra).abs() > SAME_CURVE * scale {
        return false;
    }
    // The edge that arrives turns toward `n` from its midpoint on to `at`.
    // The curve passes smoothly through when the edge that leaves turns the
    // same way, from `at` on to its midpoint; one that doubles back turns the
    // other way.
    let to_at = sub(at, ca);
    let axis = cross(sub(a.mid_point, ca), to_at);
    let axis_norm = norm(axis);
    if axis_norm <= COLLINEAR_SINE * norm(sub(a.mid_point, ca)) * ra {
        return false;
    }
    let n: Point = axis.map(|x| x / axis_norm);
    dot(cross(to_at, sub(b.mid_point, ca)), n) > 0.0
}

/// The circle through three points, as its centre and radius. `None` when the
/// points are nearly on one line.
fn fit_circle(a: Point, b: Point, c: Point) -> Option<(Point, f64)> {
    let (u, v) = (sub(b, a), sub(c, a));
    let n = cross(u, v);
    let (n2, u2, v2) = (dot(n, n), dot(u, u), dot(v, v));
    if n2 <= COLLINEAR_SINE * COLLINEAR_SINE * u2 * v2 {
        return None;
    }
    let (vn, nu) = (cross(v, n), cross(n, u));
    let center: Point = [
        a[0] + (u2 * vn[0] + v2 * nu[0]) / (2.0 * n2),
        a[1] + (u2 * vn[1] + v2 * nu[1]) / (2.0 * n2),
        a[2] + (u2 * vn[2] + v2 * nu[2]) / (2.0 * n2),
    ];
    Some((center, dist(a, center)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use smlib::{FaceInfo, SurfaceKind, SurfaceParams};

    /// A raw topology in the shape SMLib reports. Entities carry tags the
    /// way a context gives them out: the faces first, then the edges, then
    /// the vertices, numbered from 1. Each vertex is incident to the edges
    /// that end at it.
    #[derive(Default)]
    struct Raw {
        solid: bool,
        faces: Vec<(SurfaceKind, Vec<u32>)>,
        edges: Vec<Edge>,
        vertices: Vec<Vertex>,
    }

    struct Edge {
        kind: CurveKind,
        ends: (Option<u32>, Option<u32>),
        points: (Point, Point, Point),
        closed: bool,
        seam: bool,
    }

    struct Vertex {
        point: Point,
        on_pole: bool,
        on_seam: bool,
    }

    impl Raw {
        fn face(&mut self, kind: SurfaceKind, loop_edges: &[u32]) {
            self.faces.push((kind, loop_edges.to_vec()));
        }

        fn line(&mut self, ends: (u32, u32), start: Point, end: Point) {
            self.push(Edge {
                kind: CurveKind::Line,
                ends: (Some(ends.0), Some(ends.1)),
                points: (start, midpoint(start, end), end),
                closed: false,
                seam: false,
            });
        }

        /// A circular arc, or the whole circle when `start` is `end`.
        fn circle(&mut self, ends: (u32, u32), start: Point, mid: Point, end: Point) {
            self.push(Edge {
                kind: CurveKind::Circle,
                ends: (Some(ends.0), Some(ends.1)),
                points: (start, mid, end),
                closed: start == end,
                seam: false,
            });
        }

        fn seam(&mut self, ends: (u32, u32), start: Point, end: Point, kind: CurveKind) {
            self.push(Edge {
                kind,
                ends: (Some(ends.0), Some(ends.1)),
                points: (start, midpoint(start, end), end),
                closed: false,
                seam: true,
            });
        }

        fn push(&mut self, edge: Edge) {
            self.edges.push(edge);
        }

        fn vertex(&mut self, point: Point, on_seam: bool, on_pole: bool) -> u32 {
            self.vertices.push(Vertex {
                point,
                on_pole,
                on_seam,
            });
            u32::try_from(self.vertices.len().saturating_sub(1)).unwrap()
        }

        /// SMLib's box from the probe: six faces, twelve edges, eight
        /// vertices, starting at vertex 0.
        fn box_(&mut self, corners: &[Point; 8]) {
            self.solid = true;
            for loop_edges in [
                [2, 11, 4, 7],
                [3, 9, 0, 1],
                [6, 3, 10, 2],
                [8, 4, 5, 0],
                [6, 7, 8, 9],
                [10, 1, 5, 11],
            ] {
                self.face(SurfaceKind::Plane, &loop_edges);
            }
            for (sv, ev) in [
                (4, 0),
                (5, 0),
                (2, 6),
                (1, 5),
                (3, 7),
                (7, 0),
                (2, 1),
                (2, 3),
                (3, 4),
                (1, 4),
                (6, 5),
                (6, 7),
            ] {
                self.line(
                    (sv, ev),
                    corners[usize::try_from(sv).unwrap()],
                    corners[usize::try_from(ev).unwrap()],
                );
            }
            for corner in corners {
                self.vertex(*corner, false, false);
            }
        }

        fn view(&self) -> LogicalTopologyView {
            let incident = |vi: u32| -> Vec<u32> {
                self.edges
                    .iter()
                    .enumerate()
                    .filter(|(_, edge)| edge.ends.0 == Some(vi) || edge.ends.1 == Some(vi))
                    .map(|(ei, _)| u32::try_from(ei).unwrap())
                    .collect()
            };
            let faces = self
                .faces
                .iter()
                .enumerate()
                .map(|(i, (kind, loops))| FaceInfo {
                    index: u32::try_from(i).unwrap(),
                    surface_kind: *kind,
                    surface: surface(*kind),
                    orientation_same: true,
                    is_planar: *kind == SurfaceKind::Plane,
                    tag: Some(i64::try_from(i).unwrap().saturating_add(1)),
                    area: 0.0,
                    bbox: smlib::BBox3 {
                        min: [0.0; 3],
                        max: [0.0; 3],
                    },
                    loop_count: 1,
                    loop_edge_indices: loops.clone(),
                })
                .collect();
            let edges = self
                .edges
                .iter()
                .enumerate()
                .map(|(i, e)| EdgeInfo {
                    index: u32::try_from(i).unwrap(),
                    curve_kind: e.kind,
                    is_closed: e.closed,
                    is_seam: e.seam,
                    is_manifold: true,
                    is_wire: false,
                    is_lamina: false,
                    tag: Some(
                        i64::try_from(self.faces.len())
                            .unwrap()
                            .saturating_add(i64::try_from(i).unwrap())
                            .saturating_add(1),
                    ),
                    start_vertex: e.ends.0,
                    end_vertex: e.ends.1,
                    start_point: e.points.0,
                    end_point: e.points.2,
                    mid_point: e.points.1,
                    mid_tangent: [0.0; 3],
                    length: 0.0,
                    param_range: (0.0, 1.0),
                    adjacent_faces: Vec::new(),
                    edgeuse_count: 2,
                })
                .collect();
            let vertices = self
                .vertices
                .iter()
                .enumerate()
                .map(|(i, v)| VertexInfo {
                    index: u32::try_from(i).unwrap(),
                    tag: Some(
                        i64::try_from(self.faces.len())
                            .unwrap()
                            .saturating_add(i64::try_from(self.edges.len()).unwrap())
                            .saturating_add(i64::try_from(i).unwrap())
                            .saturating_add(1),
                    ),
                    is_on_pole: v.on_pole,
                    is_on_seam: v.on_seam,
                    point: v.point,
                    incident_edges: incident(u32::try_from(i).unwrap()),
                })
                .collect();
            LogicalTopologyView::build(TopoSnapshot {
                is_manifold_solid: self.solid,
                faces,
                edges,
                vertices,
            })
        }
    }

    /// Corners of the probe's unit-ish box, in SMLib's order.
    fn corners() -> [Point; 8] {
        [
            [10.0, 10.0, 10.0],
            [0.0, 0.0, 10.0],
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 0.0, 10.0],
            [0.0, 10.0, 10.0],
            [0.0, 10.0, 0.0],
            [10.0, 10.0, 0.0],
        ]
    }

    fn surface(kind: SurfaceKind) -> SurfaceParams {
        match kind {
            SurfaceKind::Cylinder => SurfaceParams::Cylinder {
                origin: [0.0; 3],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                radius: 3.0,
            },
            SurfaceKind::Sphere => SurfaceParams::Sphere {
                center: [0.0; 3],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                radius: 4.0,
            },
            _ => SurfaceParams::Plane {
                origin: [0.0; 3],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                normal: [0.0, 0.0, 1.0],
            },
        }
    }

    fn midpoint(a: Point, b: Point) -> Point {
        std::array::from_fn(|i| (a[i] + b[i]) / 2.0)
    }

    fn tag(entity: &LogicalEntity) -> u64 {
        entity.tag.get()
    }

    fn pieces(view: &LogicalTopologyView, tag: u64) -> Vec<u32> {
        view.entity(EntityKind::Edge, EntityTag::new(tag))
            .unwrap()
            .raw
            .iter()
            .map(|raw| raw.index)
            .collect()
    }

    fn hidden(hidden: &[RawEntity]) -> Vec<(u32, u64)> {
        hidden
            .iter()
            .map(|raw| (raw.index, raw.tag.get()))
            .collect()
    }

    /// SMLib's cylinder of radius 3 and height 7: the lateral face's loop is
    /// the seam, the bottom circle, the seam again, the top circle.
    fn cylinder() -> Raw {
        let r = 3.0;
        let (bottom, top) = (0.0, 7.0);
        let mut raw = Raw::default();
        raw.face(SurfaceKind::Cylinder, &[0, 1, 0, 2]);
        raw.face(SurfaceKind::Plane, &[1]);
        raw.face(SurfaceKind::Plane, &[2]);
        let top_vertex = raw.vertex([r, 0.0, top], true, false);
        let bottom_vertex = raw.vertex([r, 0.0, bottom], true, false);
        raw.seam(
            (bottom_vertex, top_vertex),
            [r, 0.0, bottom],
            [r, 0.0, top],
            CurveKind::Line,
        );
        raw.circle(
            (bottom_vertex, bottom_vertex),
            [r, 0.0, bottom],
            [-r, 0.0, bottom],
            [r, 0.0, bottom],
        );
        raw.circle(
            (top_vertex, top_vertex),
            [r, 0.0, top],
            [-r, 0.0, top],
            [r, 0.0, top],
        );
        raw.solid = true;
        raw
    }

    #[test]
    fn a_cylinder_is_three_faces_two_edges_and_no_vertex() {
        let view = cylinder().view();
        assert_eq!(view.raw_counts().to_string(), "3F/3E/2V");
        assert_eq!(view.counts().to_string(), "3F/2E/0V");
        assert_eq!(view.faces().iter().map(tag).collect::<Vec<_>>(), [1, 2, 3]);
        assert_eq!(view.edges().iter().map(tag).collect::<Vec<_>>(), [5, 6]);
        assert!(view.edges().iter().all(|edge| edge.closed));
        assert_eq!(hidden(view.hidden_edges()), [(0, 4)]);
        assert_eq!(hidden(view.hidden_vertices()), [(0, 7), (1, 8)]);
        // The seam keeps its tag for an operation that needs it.
        assert_eq!(view.snapshot().edges[0].tag, Some(4));
        assert_eq!(view.hidden_edges()[0].tag.get(), 4);
        assert!(view.of_raw(EntityKind::Edge, 0).is_none());
    }

    #[test]
    fn a_sphere_is_one_face_and_nothing_else() {
        let mut raw = Raw::default();
        raw.face(SurfaceKind::Sphere, &[0, 0]);
        let north = raw.vertex([0.0, 0.0, 4.0], true, true);
        let south = raw.vertex([0.0, 0.0, -4.0], true, true);
        raw.seam(
            (south, north),
            [0.0, 0.0, -4.0],
            [0.0, 0.0, 4.0],
            CurveKind::Circle,
        );
        raw.solid = true;
        let view = raw.view();
        assert_eq!(view.raw_counts().to_string(), "1F/1E/2V");
        assert_eq!(view.counts().to_string(), "1F/0E/0V");
        assert!(view.is_solid());
        assert_eq!(hidden(view.hidden_edges()), [(0, 2)]);
        assert_eq!(hidden(view.hidden_vertices()), [(0, 3), (1, 4)]);
    }

    #[test]
    fn a_box_is_untouched() {
        let mut raw = Raw::default();
        raw.box_(&corners());
        let view = raw.view();
        assert_eq!(view.counts().to_string(), "6F/12E/8V");
        assert!(view.hidden_edges().is_empty() && view.hidden_vertices().is_empty());
        assert!(view.edges().iter().all(|edge| !edge.closed));
        // Every kind of entity maps both ways.
        // Six faces, then twelve edges, then eight vertices.
        assert_eq!(view.of_raw(EntityKind::Face, 4).unwrap().tag.get(), 5);
        assert_eq!(view.of_raw(EntityKind::Edge, 9).unwrap().tag.get(), 16);
        assert_eq!(view.of_raw(EntityKind::Vertex, 7).unwrap().tag.get(), 26);
        assert_eq!(
            view.entity(EntityKind::Vertex, EntityTag::new(19))
                .unwrap()
                .raw[0]
                .index,
            0
        );
        // A tag belongs to one kind of entity.
        assert!(view.entity(EntityKind::Face, EntityTag::new(7)).is_none());
        assert!(view.entity(EntityKind::Edge, EntityTag::new(3)).is_none());
        assert!(view.entity(EntityKind::Face, EntityTag::new(27)).is_none());
    }

    /// A box with a cylindrical hole through it, as the probe saw it: the
    /// hole's face has a seam, and each end circle closes on a seam vertex.
    #[test]
    fn a_hole_loses_its_seam_and_keeps_its_two_circles() {
        let (low, high) = ([7.0, 5.0, 0.0], [7.0, 5.0, 10.0]);
        let (far_low, far_high) = ([3.0, 5.0, 0.0], [3.0, 5.0, 10.0]);
        let mut raw = Raw::default();
        raw.box_(&corners());
        raw.face(SurfaceKind::Cylinder, &[13, 14, 12, 14]);
        let low_vertex = raw.vertex(low, true, false);
        let high_vertex = raw.vertex(high, true, false);
        raw.circle((low_vertex, low_vertex), low, far_low, low);
        raw.circle((high_vertex, high_vertex), high, far_high, high);
        raw.seam((low_vertex, high_vertex), low, high, CurveKind::Line);

        let view = raw.view();
        assert_eq!(view.raw_counts().to_string(), "7F/15E/10V");
        assert_eq!(view.counts().to_string(), "7F/14E/8V");
        assert_eq!(hidden(view.hidden_edges()), [(14, 22)]);
        assert_eq!(hidden(view.hidden_vertices()), [(8, 31), (9, 32)]);
        assert_eq!(pieces(&view, 20), [12]);
        assert_eq!(pieces(&view, 21), [13]);
    }

    /// Two overlapping spheres, as the probe saw them. The circle where they
    /// meet is in three pieces. SMLib flags the two vertices where the first
    /// sphere's seam crosses it, but not the one on the second's.
    #[test]
    fn a_circle_split_at_seam_vertices_is_one_edge() {
        let q = 8.0f64.sqrt();
        let (on_second, upper, lower) = ([1.0, q, 0.0], [1.0, 0.0, q], [1.0, 0.0, -q]);
        let (north, south) = ([0.0, 0.0, 3.0], [0.0, 0.0, -3.0]);
        let mut raw = Raw::default();
        raw.face(SurfaceKind::Sphere, &[0, 1, 1, 3, 0, 0, 2]);
        raw.face(SurfaceKind::Sphere, &[5, 5, 4, 2, 3]);
        let north_at = raw.vertex(north, true, true);
        let south_at = raw.vertex(south, true, true);
        let on_second_at = raw.vertex(on_second, false, false);
        let upper_at = raw.vertex(upper, true, false);
        let lower_at = raw.vertex(lower, true, false);
        let second_north = raw.vertex([2.0, 0.0, 3.0], true, true);
        let second_south = raw.vertex([2.0, 0.0, -3.0], true, true);
        raw.seam(
            (upper_at, north_at),
            [1.0, 0.0, q],
            north,
            CurveKind::Circle,
        );
        raw.seam(
            (south_at, lower_at),
            south,
            [1.0, 0.0, -q],
            CurveKind::Circle,
        );
        raw.circle(
            (on_second_at, upper_at),
            [1.0, q, 0.0],
            [1.0, 2.0, 2.0],
            [1.0, 0.0, q],
        );
        raw.circle(
            (upper_at, lower_at),
            [1.0, 0.0, q],
            [1.0, -q, 0.0],
            [1.0, 0.0, -q],
        );
        raw.circle(
            (lower_at, on_second_at),
            [1.0, 0.0, -q],
            [1.0, 2.0, -2.0],
            [1.0, q, 0.0],
        );
        raw.seam(
            (second_south, second_north),
            [2.0, 0.0, -3.0],
            [2.0, 0.0, 3.0],
            CurveKind::Circle,
        );
        raw.solid = true;

        let view = raw.view();
        assert_eq!(view.raw_counts().to_string(), "2F/6E/7V");
        assert_eq!(view.counts().to_string(), "2F/1E/0V");
        assert!(view.edges()[0].closed);
        // The merged entity keeps the tag of its first piece.
        assert_eq!(pieces(&view, 5), [2, 3, 4]);
        // Each piece leads back to the one entity.
        for piece in 2..=4 {
            assert_eq!(view.of_raw(EntityKind::Edge, piece).unwrap().tag.get(), 5);
        }
        // The three seam pieces, and every vertex.
        assert_eq!(hidden(view.hidden_edges()), [(0, 3), (1, 4), (5, 8)]);
        assert_eq!(
            hidden(view.hidden_vertices()),
            [(0, 9), (1, 10), (2, 11), (3, 12), (4, 13), (5, 14), (6, 15)]
        );
    }

    /// A quarter of a sphere cut by two planes through its axis: at each pole
    /// two meridian arcs of the same radius meet at a right angle. The pole
    /// is a real vertex there.
    #[test]
    fn a_pole_where_curves_meet_at_an_angle_stays() {
        let (r, north, south) = (3.0f64, [0.0, 0.0, 3.0], [0.0, 0.0, -3.0]);
        let mut raw = Raw::default();
        raw.face(SurfaceKind::Sphere, &[0, 1]);
        raw.face(SurfaceKind::Plane, &[0]);
        raw.face(SurfaceKind::Plane, &[1]);
        let north_at = raw.vertex(north, true, true);
        let south_at = raw.vertex(south, true, true);
        raw.circle((north_at, south_at), north, [r, 0.0, 0.0], south);
        raw.circle((north_at, south_at), north, [0.0, r, 0.0], south);
        raw.solid = true;
        let view = raw.view();
        assert_eq!(view.counts().to_string(), "3F/2E/2V");
        assert!(view.hidden_edges().is_empty() && view.hidden_vertices().is_empty());
    }

    /// A slot outline: two lines tangent to two arcs. The corners are real
    /// vertices, though each has two edges that continue smoothly.
    #[test]
    fn a_tangent_corner_is_not_a_split() {
        let (r, h) = (1.0f64, 3.0f64);
        let outline = [[h, r, 0.0], [-h, r, 0.0], [-h, -r, 0.0], [h, -r, 0.0]];
        let mut raw = Raw::default();
        raw.face(SurfaceKind::Plane, &[0, 1, 2, 3]);
        for point in outline {
            raw.vertex(point, false, false);
        }
        raw.line((0, 1), outline[0], outline[1]);
        raw.circle((1, 2), outline[1], [-h - r, 0.0, 0.0], outline[2]);
        raw.line((2, 3), outline[2], outline[3]);
        raw.circle((3, 0), outline[3], [h + r, 0.0, 0.0], outline[0]);
        raw.solid = true;
        let view = raw.view();
        assert_eq!(view.counts().to_string(), "1F/4E/4V");
        assert!(view.edges().iter().all(|edge| !edge.closed));
    }

    /// Two collinear segments of an open body are two entities: in a sketch
    /// that is what the user drew.
    #[test]
    fn collinear_pieces_of_an_open_body_stay_apart() {
        let (a, m, b) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
        let mut raw = Raw::default();
        for point in [a, m, b] {
            raw.vertex(point, false, false);
        }
        raw.line((0, 1), a, m);
        raw.line((1, 2), m, b);

        let view = raw.view();
        assert_eq!(view.counts().to_string(), "0F/2E/3V");

        // In a closed body nothing else can meet such a vertex, so it is a
        // split. The same is true of an open body's seam vertex.
        let mut closed = Raw { solid: true, ..raw };
        closed.face(SurfaceKind::Plane, &[0, 1]);
        assert_eq!(closed.view().counts().to_string(), "1F/1E/2V");
    }

    #[test]
    fn a_point_body_is_one_vertex() {
        let view = LogicalTopologyView::point(EntityTag::new(9));
        assert_eq!(view.counts().to_string(), "0F/0E/1V");
        assert!(!view.is_solid());
        assert!(view.vertices()[0].raw.is_empty());
        assert_eq!(
            view.entity(EntityKind::Vertex, EntityTag::new(9))
                .unwrap()
                .tag
                .get(),
            9
        );
    }

    #[test]
    fn a_circle_is_fitted_from_three_points() {
        let (center, radius) =
            fit_circle([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]).unwrap();
        assert!((radius - 1.0).abs() < 1e-12 && norm(center) < 1e-12);
        assert!(fit_circle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]).is_none());
    }
}
