//! The query engine: what a `Query` resolves to in a context.
//!
//! A `Query` is a map whose `queryType` says what it asks for
//! (`query.fs`). Each one is answered here over the context, from the
//! topology as FeatureScript sees it ([`LogicalTopologyView`]) and from the
//! creation index. A query type this kernel does not have is an
//! `Unimplemented` error, which `try` cannot swallow: never an empty result.
//! A few are answered by a registered stub ([`crate::stubs`]), which says so.
//!
//! What comes out is entities in one order: by body, and in a body its
//! vertices, then its edges, then its faces, each in the order they were
//! created, and the body itself last. `qUnion` keeps the order of its
//! subqueries, `qIntersection` and `qSubtraction` that of their first query,
//! as `query.fs` promises. `evaluateQuery` otherwise documents its order as
//! arbitrary; this canonical order is deterministic across identical runs,
//! and geometric queries keep their input order while returning every tie.
//!
//! ```
//! use fs_interp::Value;
//! use fs_kernel::query::Resolver;
//! use fs_kernel::CadContext;
//! # fn show(context: &CadContext, q_everything: Value) -> fs_interp::EvalResult<usize> {
//! let mut on_stub = |stub: &'static str| println!("{stub}");
//! let mut resolver = Resolver::new(context, &mut on_stub);
//! let entities = resolver.resolve(&q_everything)?;
//! # Ok(entities.len())
//! # }
//! ```

mod adjacency;
mod math;
mod provenance;
mod spatial;

use std::collections::BTreeSet;

use fs_interp::value::{map_insert, Map, Value};
use fs_interp::Error;

use crate::context::{BodyId, BodyKind, CadContext, EntityRef};
use crate::member_name;
use crate::naming::{id_of, CreationOrigin, EntityKind, EntityTag, Id};
use crate::num::{trunc_i64, widen};
use crate::stubs::{self, Answer, Stub};
use crate::topology::{LogicalEntity, LogicalTopologyView};
use smlib::{CurveKind, SurfaceKind};

type Result<T> = std::result::Result<T, Error>;

/// Two entities tie in `qLargest` and `qSmallest` when their measures agree
/// this closely, relative to the larger. SMLib finds a face's area to a
/// relative accuracy of `1e-6`, so two equal faces can differ by that much.
const TIE: f64 = 1e-5;

/// The relative accuracies volume is asked of SMLib at, the tightest first.
/// A sphere's answers `SM_ERR` at `1e-8` and tighter (WORKLOG Entry #004),
/// so the first that works is taken.
const VOLUME_ACCURACIES: [f64; 4] = [1e-9, 1e-8, 1e-7, 1e-6];

/// The query types answered here. Everything else is an `Unimplemented`
/// error, or a stub in [`crate::stubs`].
pub const QUERY_TYPES: &[&str] = &[
    "NOTHING",
    "EVERYTHING",
    "ENTITY_FILTER",
    "CREATED_BY",
    "SKETCH_REGION",
    "UNION",
    "INTERSECTION",
    "SUBTRACTION",
    "OWNED_BY_PART",
    "OWNER_PART",
    "NTH_ELEMENT",
    "LARGEST",
    "SMALLEST",
    "TRANSIENT",
    "GEOMETRY",
    "BODY_TYPE",
    "CONSTRUCTION_FILTER",
    "SKETCH_OBJECT_FILTER",
    "EDGE_ADJACENT",
    "VERTEX_ADJACENT",
    "UNIQUE_VERTICES",
    "PARALLEL_EDGES",
    "COINCIDENT",
    "PLANE_NORMAL",
    "PLANE_PARALLEL_DIRECTION",
    "FACE_PARALLEL_DIRECTION",
    "CONTAINS_POINT",
    "CLOSEST_TO",
    "FARTHEST_ALONG",
    "CAP_ENTITY",
    "TRACKING",
    "ATTRIBUTE_FILTER",
];

/// What an `EntityType` member names.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityType {
    Vertex,
    Edge,
    Face,
    Body,
}

impl EntityType {
    fn of(name: &str) -> Option<Self> {
        match name {
            "VERTEX" => Some(EntityType::Vertex),
            "EDGE" => Some(EntityType::Edge),
            "FACE" => Some(EntityType::Face),
            "BODY" => Some(EntityType::Body),
            _ => None,
        }
    }

    fn kind(self) -> Option<EntityKind> {
        match self {
            EntityType::Vertex => Some(EntityKind::Vertex),
            EntityType::Edge => Some(EntityKind::Edge),
            EntityType::Face => Some(EntityKind::Face),
            EntityType::Body => None,
        }
    }
}

/// The name of a query's `queryType`: a `QueryType` member, or for a
/// historical query a string.
fn query_type(query: &Value) -> Result<String> {
    member_name(
        &query
            .get(&Value::from("queryType"))
            .ok_or_else(|| Error::type_error("a query is a map with a `queryType`"))?,
    )
    .ok_or_else(|| Error::type_error("`queryType` must be a QueryType"))
}

/// The `BodyType` members that name a body kind: `SOLID`, `SHEET`, `WIRE`
/// and `POINT`. `MATE_CONNECTOR` and `COMPOSITE` name none, since no body of
/// either kind can be in a context yet.
fn body_type(kind: Option<BodyKind>) -> Option<&'static str> {
    match kind {
        Some(BodyKind::Solid) => Some("SOLID"),
        Some(BodyKind::Sheet) => Some("SHEET"),
        Some(BodyKind::Wire) => Some("WIRE"),
        Some(BodyKind::Point) => Some("POINT"),
        None => None,
    }
}

/// The geometry of an edge as the `GeometryType`s tell them: a straight
/// line, a whole circle, a piece of one, or another curve.
fn edge_geometry(view: &LogicalTopologyView, edge: &LogicalEntity) -> Option<&'static str> {
    let info = edge
        .raw
        .first()
        .and_then(|raw| view.snapshot().edges.get(widen(raw.index)))?;
    match info.curve_kind {
        CurveKind::Line => Some("LINE"),
        CurveKind::Circle => Some(if edge.closed { "CIRCLE" } else { "ARC" }),
        CurveKind::Ellipse | CurveKind::BSpline | CurveKind::Other | CurveKind::Unknown => {
            Some("OTHER_CURVE")
        }
    }
}

/// Whether a face is of the surface geometry asked for.
fn face_is(view: &LogicalTopologyView, face: &LogicalEntity, geometry: &str) -> Result<bool> {
    let Some(info) = face
        .raw
        .first()
        .and_then(|raw| view.snapshot().faces.get(widen(raw.index)))
    else {
        return Ok(false);
    };
    match info.surface_kind {
        SurfaceKind::Plane => Ok(geometry == "PLANE"),
        SurfaceKind::Cylinder => Ok(geometry == "CYLINDER"),
        SurfaceKind::Cone => Ok(geometry == "CONE"),
        SurfaceKind::Sphere => Ok(geometry == "SPHERE"),
        SurfaceKind::Torus => Ok(geometry == "TORUS"),
        SurfaceKind::Extruded => Ok(geometry == "EXTRUDED"),
        SurfaceKind::Revolved => Ok(geometry == "REVOLVED"),
        SurfaceKind::BSpline | SurfaceKind::Unknown => Ok(geometry == "OTHER_SURFACE"),
        // Offset, blended and other non-analytic surfaces still share this fallback.
        SurfaceKind::Other if matches!(geometry, "PLANE" | "CYLINDER" | "CONE" | "SPHERE" | "TORUS") => {
            Ok(false)
        }
        SurfaceKind::Other => Err(Error::unimplemented(
            "geometry type OTHER_SURFACE of a non-analytic, non-extruded, non-revolved surface is not implemented yet",
        )),
    }
}

/// A solid's volume, as exactly as SMLib will answer it.
pub fn volume(context: &CadContext, body: BodyId) -> Option<f64> {
    VOLUME_ACCURACIES
        .iter()
        .find_map(|accuracy| context.volume(body, *accuracy))
}

/// The query `@evaluateQuery` returns for one entity: a transient query.
pub fn transient_query(transient: &str, query_type: Value) -> Value {
    let mut query = Map::new();
    map_insert(&mut query, Value::from("queryType"), query_type);
    map_insert(
        &mut query,
        Value::from("transientId"),
        Value::from(transient),
    );
    Value::map(query)
}

/// Evaluates queries against one context. Each stub an answer rests on is
/// reported through `on_stub` as it is used.
pub struct Resolver<'a> {
    context: &'a CadContext,
    on_stub: &'a mut dyn FnMut(&'static str),
}

impl<'a> Resolver<'a> {
    pub fn new(context: &'a CadContext, on_stub: &'a mut dyn FnMut(&'static str)) -> Self {
        Resolver { context, on_stub }
    }

    pub fn context(&self) -> &CadContext {
        self.context
    }

    /// The entities `query` resolves to now.
    pub fn resolve(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let name = query_type(query)?;
        if let Some(history) = query.get(&Value::from("historyType")) {
            if !history.is_undefined() {
                return self.history(&name, query);
            }
        }
        match name.as_str() {
            "NOTHING" => Ok(Vec::new()),
            "EVERYTHING" => self.everything(query),
            "ENTITY_FILTER" => {
                let of_type = self.entity_type(query)?;
                let entities = self.sub(query, "subquery")?;
                Ok(entities
                    .into_iter()
                    .filter(|entity| self.is_of_type(*entity, of_type))
                    .collect())
            }
            "CREATED_BY" => {
                let id = self.id_member(query, "featureId")?;
                self.created_by(&id, self.entity_type(query)?)
            }
            "SKETCH_REGION" => self.sketch_regions(query),
            "UNION" => {
                // The order of the subqueries is kept, each entity once.
                let (mut entities, mut seen) = (Vec::new(), BTreeSet::new());
                for subquery in self.subqueries(query)? {
                    for entity in self.resolve(&subquery)? {
                        if seen.insert(entity) {
                            entities.push(entity);
                        }
                    }
                }
                Ok(entities)
            }
            "INTERSECTION" => {
                let subqueries = self.subqueries(query)?;
                let Some((first, rest)) = subqueries.split_first() else {
                    return Err(Error::type_error(
                        "`qIntersection` needs an array of `subqueries`",
                    ));
                };
                // The order of the first subquery is kept.
                let mut entities = self.resolve(first)?;
                for other in rest {
                    let other: BTreeSet<EntityRef> = self.resolve(other)?.into_iter().collect();
                    entities.retain(|entity| other.contains(entity));
                }
                Ok(entities)
            }
            "SUBTRACTION" => {
                let mut entities = self.sub(query, "query1")?;
                let away: BTreeSet<EntityRef> = self.sub(query, "query2")?.into_iter().collect();
                entities.retain(|entity| !away.contains(entity));
                Ok(entities)
            }
            "OWNED_BY_PART" => self.owned_by_part(query),
            "OWNER_PART" => Ok(self
                .sub(query, "query")?
                .into_iter()
                .map(|entity| EntityRef::Body(entity.body()))
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect()),
            "NTH_ELEMENT" => {
                let n = query
                    .get(&Value::from("n"))
                    .and_then(|value| value.as_number())
                    .filter(|n| n.is_finite() && n.fract() == 0.0)
                    .ok_or_else(|| Error::type_error("`n` must be an integer"))?;
                let entities = self.sub(query, "subquery")?;
                // A negative `n` counts from the end: -1 is the last entity.
                let len = i64::try_from(entities.len()).unwrap_or(i64::MAX);
                let index = trunc_i64(n);
                let at = if index < 0 {
                    len.saturating_add(index)
                } else {
                    index
                };
                Ok(usize::try_from(at)
                    .ok()
                    .and_then(|at| entities.get(at).copied())
                    .into_iter()
                    .collect())
            }
            "LARGEST" | "SMALLEST" => self.extreme(query, name == "LARGEST"),
            "TRANSIENT" => {
                let transient = query
                    .get(&Value::from("transientId"))
                    .and_then(|value| value.as_str().map(str::to_string))
                    .ok_or_else(|| Error::type_error("`transientId` must be a string"))?;
                // A transient query is good until the context changes: one
                // that no longer names an entity resolves to nothing.
                Ok(self
                    .context
                    .resolve(&transient)
                    .filter(|entity| self.context.exists(*entity))
                    .into_iter()
                    .collect())
            }
            "GEOMETRY" => self.geometry(query),
            "EDGE_ADJACENT" => self.adjacent(query, true),
            "VERTEX_ADJACENT" => self.adjacent(query, false),
            "UNIQUE_VERTICES" => self.unique_vertices(query),
            "PARALLEL_EDGES" => self.parallel_edges(query),
            "COINCIDENT" => self.coincident(query),
            "PLANE_NORMAL" => self.plane_normal(query),
            "PLANE_PARALLEL_DIRECTION" => self.faces_parallel_direction(query, true),
            "FACE_PARALLEL_DIRECTION" => self.faces_parallel_direction(query, false),
            "CONTAINS_POINT" => self.contains_point(query),
            "CLOSEST_TO" => self.closest_to(query),
            "FARTHEST_ALONG" => self.farthest_along(query),
            "CAP_ENTITY" => self.cap_entities(query),
            "TRACKING" => self.tracking(query),
            "ATTRIBUTE_FILTER" => self.attributes(query),
            // The parts contained in the composite parts the subquery names:
            // every constituent of a composite any of them belongs to. A body
            // in no composite contributes nothing.
            "CONTAINED_IN_COMPOSITE" => {
                let entities = self.sub(query, "compositeParts")?;
                let mut out = BTreeSet::new();
                for entity in entities {
                    if let Some(constituents) = self.context.composite_constituents(entity.body()) {
                        out.extend(constituents.into_iter().map(EntityRef::Body));
                    }
                }
                Ok(out.into_iter().collect())
            }
            "BODY_TYPE" => {
                let types = self
                    .body_types(query)?
                    .ok_or_else(|| Error::type_error("`qBodyType` needs a `bodyType`"))?;
                let entities = self.sub(query, "subquery")?;
                Ok(self.with_body_type(entities, &types))
            }
            "CONSTRUCTION_FILTER" => {
                let entities = self.sub(query, "subquery")?;
                let construction = self.yes_no(query, "constructionFilter")?;
                let mut out = Vec::new();
                for entity in entities {
                    if self
                        .context
                        .body_is_construction(entity.body())
                        .is_some_and(|is| is == construction)
                    {
                        out.push(entity);
                    }
                }
                Ok(out)
            }
            "SKETCH_OBJECT_FILTER" => {
                let entities = self.sub(query, "subquery")?;
                let sketch = self.yes_no(query, "sketchObjectFilter")?;
                let mut out = Vec::new();
                for entity in entities {
                    if self.context.body_sketch(entity.body()).is_some() == sketch {
                        out.push(entity);
                    }
                }
                Ok(out)
            }
            other => match stubs::query(other) {
                Some(stub) => {
                    (self.on_stub)(stub.name);
                    self.stubbed(stub, query)
                }
                None => Err(Error::unimplemented(format!("query type {other}"))),
            },
        }
    }

    /// The number of entities, avoiding subqueries that cannot affect it.
    pub fn resolve_count(&mut self, query: &Value) -> Result<usize> {
        match query_type(query)?.as_str() {
            "NOTHING" => Ok(0),
            "INTERSECTION" => {
                for subquery in self.subqueries(query)? {
                    if !self.resolve_any(&subquery)? {
                        return Ok(0);
                    }
                }
                Ok(self.resolve(query)?.len())
            }
            "SUBTRACTION" => {
                let first = query
                    .get(&Value::from("query1"))
                    .ok_or_else(|| Error::type_error("the query needs a `query1`"))?;
                if !self.resolve_any(&first)? {
                    Ok(0)
                } else {
                    Ok(self.resolve(query)?.len())
                }
            }
            _ => Ok(self.resolve(query)?.len()),
        }
    }

    /// Whether anything matches, stopping at the first decisive subquery.
    pub fn resolve_any(&mut self, query: &Value) -> Result<bool> {
        match query_type(query)?.as_str() {
            "NOTHING" => Ok(false),
            "UNION" => {
                for subquery in self.subqueries(query)? {
                    if self.resolve_any(&subquery)? {
                        return Ok(true);
                    }
                }
                Ok(false)
            }
            "INTERSECTION" => {
                for subquery in self.subqueries(query)? {
                    if !self.resolve_any(&subquery)? {
                        return Ok(false);
                    }
                }
                Ok(!self.resolve(query)?.is_empty())
            }
            "SUBTRACTION" => {
                let first = query
                    .get(&Value::from("query1"))
                    .ok_or_else(|| Error::type_error("the query needs a `query1`"))?;
                if !self.resolve_any(&first)? {
                    return Ok(false);
                }
                let second = query
                    .get(&Value::from("query2"))
                    .ok_or_else(|| Error::type_error("the query needs a `query2`"))?;
                if !self.resolve_any(&second)? {
                    return Ok(true);
                }
                Ok(!self.resolve(query)?.is_empty())
            }
            _ => Ok(!self.resolve(query)?.is_empty()),
        }
    }

    /// The bodies that `query` resolves to, each once: an entity counts as
    /// its body. For the builtins that take bodies, or delete the bodies of
    /// the entities they are given (`opDeleteBodies`).
    pub fn bodies(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        Ok(self
            .resolve(query)?
            .into_iter()
            .map(|entity| EntityRef::Body(entity.body()))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect())
    }

    /// The length, area or volume of an entity, by what it is. `None` where
    /// SMLib does not answer.
    pub fn measure(&mut self, entity: EntityRef) -> Option<f64> {
        let body = entity.body();
        match entity.tag() {
            Some((EntityKind::Vertex, _)) => Some(0.0),
            Some((EntityKind::Edge, tag)) => {
                let view = self.context.topology(body)?;
                let edge = view.entity(EntityKind::Edge, tag)?;
                Some(
                    edge.raw
                        .iter()
                        .filter_map(|raw| view.snapshot().edges.get(widen(raw.index)))
                        .map(|edge| edge.length)
                        .sum(),
                )
            }
            Some((EntityKind::Face, tag)) => self
                .context
                .face_measures(body)?
                .faces
                .get(&tag)
                .map(|(area, _)| *area),
            None => match self.context.body_kind(body)? {
                BodyKind::Solid => volume(self.context, body),
                BodyKind::Sheet => Some(
                    self.context
                        .face_measures(body)?
                        .faces
                        .values()
                        .map(|(area, _)| *area)
                        .sum(),
                ),
                BodyKind::Wire => {
                    let view = self.context.topology(body)?;
                    Some(
                        view.edges()
                            .iter()
                            .filter_map(|edge| {
                                self.measure(EntityRef::Entity {
                                    body,
                                    kind: EntityKind::Edge,
                                    tag: edge.tag,
                                })
                            })
                            .sum(),
                    )
                }
                BodyKind::Point => Some(0.0),
            },
        }
    }

    // ------------------------------------------------------------------
    // Query types
    // ------------------------------------------------------------------

    fn everything(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let of_type = self.entity_type(query)?;
        let body_types = self.body_types(query)?;
        let mut entities = BTreeSet::new();
        for body in self.context.body_ids() {
            if let Some(types) = &body_types {
                if !self.has_body_type(body, types) {
                    continue;
                }
            }
            self.body_entities(body, of_type, &mut entities);
        }
        Ok(entities.into_iter().collect())
    }

    /// The entities of one body, of the `EntityType` asked for: as many as
    /// the body has now, with the body itself where that is asked for.
    fn body_entities(
        &self,
        body: BodyId,
        of_type: Option<EntityType>,
        entities: &mut BTreeSet<EntityRef>,
    ) {
        if let Some(view) = self
            .context
            .topology(body)
            .filter(|_| of_type.is_none_or(|of_type| of_type != EntityType::Body))
        {
            for kind in EntityKind::ALL {
                if of_type.is_none_or(|of_type| of_type.kind() == Some(kind)) {
                    for entity in view.entities(kind) {
                        entities.insert(EntityRef::Entity {
                            body,
                            kind,
                            tag: entity.tag,
                        });
                    }
                }
            }
        }
        if of_type.is_none_or(|of_type| of_type == EntityType::Body) {
            entities.insert(EntityRef::Body(body));
        }
    }

    /// What the feature `id` created, or an operation inside it: its bodies,
    /// and the entities the creation index lists for it.
    fn created_by(&mut self, id: &Id, of_type: Option<EntityType>) -> Result<Vec<EntityRef>> {
        let mut entities = BTreeSet::new();
        if of_type.is_none_or(|of_type| of_type == EntityType::Body) {
            entities.extend(
                self.context
                    .bodies_created_by(id)
                    .into_iter()
                    .map(EntityRef::Body),
            );
        }
        for kind in EntityKind::ALL {
            if of_type.is_none_or(|of_type| of_type.kind() == Some(kind)) {
                for (body, tag) in self.context.entities_created_by(id, kind) {
                    entities.insert(EntityRef::Entity { body, kind, tag });
                }
            }
        }
        Ok(entities.into_iter().collect())
    }

    /// The faces of the regions a sketch enclosed. With `filterInnerLoops`,
    /// a region inside another is left out.
    fn sketch_regions(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let id = self.id_member(query, "featureId")?;
        let inner = self.yes_no(query, "filterInnerLoops")?;
        let mut faces = BTreeSet::new();
        for body in self.context.bodies_created_by(&id) {
            let Some(region) = self.context.region(body) else {
                continue;
            };
            if inner && region.depth > 0 {
                continue;
            }
            let Some(view) = self.context.topology(body) else {
                continue;
            };
            for face in view.faces() {
                faces.insert(EntityRef::Entity {
                    body,
                    kind: EntityKind::Face,
                    tag: face.tag,
                });
            }
        }
        Ok(faces.into_iter().collect())
    }

    /// The entities of the bodies `part` names, of the `entityType` asked
    /// for, and of the `subquery` where there is one. Only the bodies of
    /// `part` count: a face or an edge there is no body, as `evArea` and
    /// `evLength` of the standard library rely on ("edges belonging to
    /// entities (if they are bodies)").
    fn owned_by_part(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let parts: BTreeSet<BodyId> = self
            .sub(query, "part")?
            .into_iter()
            .filter_map(|entity| match entity {
                EntityRef::Body(body) => Some(body),
                EntityRef::Entity { .. } => None,
            })
            .collect();
        let of_type = self.entity_type(query)?;
        let mut entities = BTreeSet::new();
        for body in parts {
            self.body_entities(body, of_type, &mut entities);
        }
        if let Some(filtered) = query.get(&Value::from("subquery")) {
            let keep: BTreeSet<EntityRef> = self.resolve(&filtered)?.into_iter().collect();
            entities.retain(|entity| keep.contains(entity));
        }
        Ok(entities.into_iter().collect())
    }

    /// The entities of the highest dimension among the subquery's, with the
    /// largest or the smallest measure; all that tie.
    fn extreme(&mut self, query: &Value, largest: bool) -> Result<Vec<EntityRef>> {
        let entities = self.sub(query, "subquery")?;
        let dimensions: Vec<u8> = entities
            .iter()
            .map(|entity| entity.dimension(self.context.body_kind(entity.body())))
            .collect();
        let Some(top) = dimensions.iter().copied().max() else {
            return Ok(Vec::new());
        };
        let candidates: Vec<EntityRef> = entities
            .iter()
            .zip(&dimensions)
            .filter_map(|(entity, dimension)| (*dimension == top).then_some(*entity))
            .collect();
        let measured: Vec<(EntityRef, f64)> = candidates
            .into_iter()
            .filter_map(|entity| self.measure(entity).map(|measure| (entity, measure)))
            .collect();
        // Nothing could be measured: not an answer to pass off as "none".
        if measured.is_empty() {
            return Err(Error::unimplemented(
                "measuring these entities for qLargest or qSmallest",
            ));
        }
        let best = measured
            .iter()
            .map(|(_, measure)| *measure)
            .fold(f64::NAN, |a, b| {
                if largest {
                    f64::max(a, b)
                } else {
                    f64::min(a, b)
                }
            });
        Ok(measured
            .into_iter()
            .filter_map(|(entity, measure)| {
                ((measure - best).abs() <= TIE * best.abs().max(f64::MIN_POSITIVE))
                    .then_some(entity)
            })
            .collect())
    }

    /// The entities that have the geometry asked for, in the subquery's order.
    fn geometry(&mut self, query: &Value) -> Result<Vec<EntityRef>> {
        let geometry = member_name(
            &query
                .get(&Value::from("geometryType"))
                .ok_or_else(|| Error::type_error("`qGeometry` needs a `geometryType`"))?,
        )
        .ok_or_else(|| Error::type_error("`geometryType` must be a GeometryType"))?;
        let entities = self.sub(query, "subquery")?;
        let mut out = Vec::new();
        for entity in entities {
            if self.has_geometry(entity, geometry.as_str())? {
                out.push(entity);
            }
        }
        Ok(out)
    }

    /// A historical query (`makeQuery` in `query.fs`): of what an operation
    /// created. `"IMPRINT"` is the faces a sketch's solve imprinted on its
    /// plane, which is what `fCuboid` and `fCylinder` extrude.
    fn history(&mut self, name: &str, query: &Value) -> Result<Vec<EntityRef>> {
        let is_creation = query
            .get(&Value::from("historyType"))
            .and_then(|history| member_name(&history))
            .is_some_and(|history| history == "CREATION");
        let tracks = query.get(&Value::from("derivedFrom")).is_some();
        if !is_creation || !matches!(name, "IMPRINT" | "SPLIT") || tracks {
            return Err(Error::unimplemented(format!(
                "historical query type {name}{}",
                if tracks { " with `derivedFrom`" } else { "" }
            )));
        }
        if name == "SPLIT" {
            return self.split_by(query);
        }
        let id = self.id_member(query, "operationId")?;
        self.created_by(&id, self.entity_type(query)?)
    }

    fn stubbed(&mut self, stub: &'static Stub, query: &Value) -> Result<Vec<EntityRef>> {
        match stub.answer {
            Answer::Absent => {
                // Nothing of that kind being there, asking for it comes to
                // nothing and asking without it to everything there is.
                let asked_for = match stub.flag {
                    None => true,
                    Some(flag) => self.yes_no(query, flag)?,
                };
                if asked_for {
                    Ok(Vec::new())
                } else {
                    self.sub(query, "subquery")
                }
            }
            Answer::Pass => self.sub(query, "subquery"),
            // Answers a builtin gives, not a query.
            Answer::Nothing
            | Answer::No
            | Answer::IdentityTransform
            | Answer::EmptyArray
            | Answer::EmptyMap => Err(Error::unimplemented(format!("query type {}", stub.name))),
        }
    }

    // ------------------------------------------------------------------
    // Reading a query
    // ------------------------------------------------------------------

    /// The `EntityType` a query filters by, where it has one. The `EntityType`
    /// enum itself, passed for "any", reads as none.
    fn entity_type(&self, query: &Value) -> Result<Option<EntityType>> {
        let Some(value) = query.get(&Value::from("entityType")) else {
            return Ok(None);
        };
        match value.untagged() {
            Value::Undefined | Value::EnumType(_) => Ok(None),
            _ => member_name(&value)
                .and_then(|name| EntityType::of(&name))
                .map(Some)
                .ok_or_else(|| Error::type_error("`entityType` must be an EntityType")),
        }
    }

    /// Whether an entity is of the `EntityType` a query asks for (any, where
    /// it asks for none).
    fn is_of_type(&self, entity: EntityRef, of_type: Option<EntityType>) -> bool {
        of_type.is_none_or(|of_type| match entity.tag() {
            None => of_type == EntityType::Body,
            Some((kind, _)) => of_type.kind() == Some(kind),
        })
    }

    /// The `BodyType` members a query filters by, where it has one.
    fn body_types(&self, query: &Value) -> Result<Option<Vec<String>>> {
        let Some(value) = query.get(&Value::from("bodyType")) else {
            return Ok(None);
        };
        // One member, or an array of them.
        let members: Vec<&Value> = match value.as_array() {
            Some(items) => items.iter().collect(),
            None => vec![&value],
        };
        members
            .into_iter()
            .map(member_name)
            .collect::<Option<Vec<String>>>()
            .map(Some)
            .ok_or_else(|| Error::type_error("`bodyType` must be a BodyType or an array of them"))
    }

    fn has_body_type(&self, body: BodyId, types: &[String]) -> bool {
        body_type(self.context.body_kind(body)).is_some_and(|kind| types.iter().any(|t| t == kind))
    }

    /// The entities whose body is of one of the `BodyType`s.
    fn with_body_type(&self, entities: Vec<EntityRef>, types: &[String]) -> Vec<EntityRef> {
        entities
            .into_iter()
            .filter(|entity| self.has_body_type(entity.body(), types))
            .collect()
    }

    /// A YES / NO member, or a boolean, as a boolean.
    fn yes_no(&self, query: &Value, key: &str) -> Result<bool> {
        let value = query
            .get(&Value::from(key))
            .ok_or_else(|| Error::type_error(format!("the query needs a `{key}`")))?;
        if let Value::Bool(yes) = value.untagged() {
            return Ok(*yes);
        }
        match member_name(&value).as_deref() {
            Some("YES") => Ok(true),
            Some("NO") => Ok(false),
            _ => Err(Error::type_error(format!("`{key}` must be YES or NO"))),
        }
    }

    /// The `Id` under `key`: an array of strings.
    fn id_member(&self, query: &Value, key: &str) -> Result<Id> {
        query
            .get(&Value::from(key))
            .and_then(|value| id_of(&value))
            .ok_or_else(|| Error::type_error(format!("the query needs a `{key}` that is an Id")))
    }

    /// The subquery under `key`, resolved.
    fn sub(&mut self, query: &Value, key: &str) -> Result<Vec<EntityRef>> {
        let subquery = query
            .get(&Value::from(key))
            .ok_or_else(|| Error::type_error(format!("the query needs a `{key}`")))?;
        self.resolve(&subquery)
    }

    /// The query's `subqueries`, each a query.
    fn subqueries(&mut self, query: &Value) -> Result<Vec<Value>> {
        let items = query
            .get(&Value::from("subqueries"))
            .and_then(|value| value.as_array().cloned())
            .ok_or_else(|| Error::type_error("the query needs an array of `subqueries`"))?;
        Ok(items.iter().cloned().collect())
    }

    /// Whether an entity has the geometry a `GeometryType` names. The
    /// `GeometryType`s of a curve tell an edge's and those of a surface a
    /// face's, a construction plane's face included; a body or a vertex has
    /// none of them. (The mesh kinds, which also tell a body, are not built.)
    fn has_geometry(&mut self, entity: EntityRef, geometry: &str) -> Result<bool> {
        let is_curve = matches!(geometry, "LINE" | "CIRCLE" | "ARC" | "OTHER_CURVE");
        let is_surface = matches!(
            geometry,
            "PLANE"
                | "CYLINDER"
                | "CONE"
                | "SPHERE"
                | "TORUS"
                | "EXTRUDED"
                | "REVOLVED"
                | "OTHER_SURFACE"
        );
        if !is_curve && !is_surface {
            return Err(Error::unimplemented(format!("geometry type {geometry}")));
        }
        let Some((kind, tag)) = entity.tag() else {
            return Ok(false);
        };
        match kind {
            EntityKind::Edge if is_curve => {
                let Some(view) = self.context.topology(entity.body()) else {
                    return Ok(false);
                };
                Ok(view
                    .entity(EntityKind::Edge, tag)
                    .is_some_and(|edge| edge_geometry(&view, edge) == Some(geometry)))
            }
            EntityKind::Face if is_surface => {
                let Some(view) = self.context.topology(entity.body()) else {
                    return Ok(false);
                };
                view.entity(EntityKind::Face, tag)
                    .map_or(Ok(false), |face| face_is(&view, face, geometry))
            }
            _ => Ok(false),
        }
    }
}
