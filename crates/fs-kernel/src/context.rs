//! The context: what a part studio holds, and the feature transactions that
//! keep a failed feature from leaving anything behind.
//!
//! A [`CadContext`] is the `Context` of FeatureScript. It holds the bodies in
//! a [`BTreeMap`] in the order they were made, the creation index that says
//! which operation made which entity, and a record per feature.
//!
//! SMLib does not undo: a boolean changes its first operand in place and
//! deletes its second. So a feature runs in a *frame*. `start_feature` opens
//! one, `end_feature` commits it and `abort_feature` rolls it back, together
//! with every feature opened inside it.
//!
//! A frame is cheap to open: it notes the context clock and nothing else. The
//! first time an operation changes a body that existed before the frame
//! opened, the body is copied ([`smlib::SmBrep::try_clone`]) for the frame.
//! Bodies made since the frame opened need no copy: rolling back removes
//! them. With nested features one copy serves them all: it is kept by the
//! innermost and passed outward when inner features commit. A body changed
//! between an outer and an inner feature needs a second copy, since the two
//! features then start from different states of it.
//!
//! Rolling back puts every copied body back under its own [`BodyId`] with its
//! own tags, drops the bodies made since, and undoes the changes to the
//! creation index. What a feature recorded about itself (its status,
//! computed parameters, recorded queries) stays, as in Onshape: only the
//! geometry is rolled back.

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;

use fs_interp::value::{Map, NativeValue, Value};
use smlib::{BBox3, MassProperties, SmBrep, SmError, SmStatus, TopoSnapshot};

use crate::naming::{
    id_path, is_within, CreationIndex, CreationRecord, CreationUndo, EntityKind, EntityTag, Id,
    TagAllocator,
};
use crate::topology::LogicalTopologyView;

/// A body's identity in a context. Bodies are numbered from 1 in the order
/// they are made, and a number is never used twice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyId(u64);

impl BodyId {
    pub(crate) const fn from_u64(n: u64) -> Self {
        BodyId(n)
    }

    pub const fn get(self) -> u64 {
        self.0
    }
}

impl fmt::Display for BodyId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "B{}", self.0)
    }
}

/// What a body is, as `BodyType` tells them apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BodyKind {
    Solid,
    Sheet,
    Wire,
    Point,
}

/// A plane in space: a point, its normal, and the direction of its x axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneFrame {
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    pub x_axis: [f64; 3],
}

/// A body an operation made, ready to go into the context.
pub enum NewBody {
    Brep(SmBrep),
    /// A construction point: one vertex, which SMLib does not hold.
    Point {
        position: [f64; 3],
    },
}

/// A boolean as SMLib applies it: to the first body in place, deleting the
/// second when it succeeds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boolean {
    Union,
    Difference,
    Intersection,
}

/// What a transient id names.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityRef {
    Body(BodyId),
    Entity {
        body: BodyId,
        kind: EntityKind,
        tag: EntityTag,
    },
}

/// How serious a feature status is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StatusType {
    #[default]
    Ok,
    Error,
    Warning,
    Info,
}

impl StatusType {
    /// From what the standard library passes: the enum member, or its name.
    fn of(value: &Value) -> Option<Self> {
        let name = match value.untagged() {
            Value::Enum(member) => member.name(),
            Value::Str(name) => name,
            _ => return None,
        };
        match name {
            "OK" => Some(StatusType::Ok),
            "ERROR" => Some(StatusType::Error),
            "WARNING" => Some(StatusType::Warning),
            "INFO" => Some(StatusType::Info),
            _ => None,
        }
    }
}

/// A feature status, taken apart for the build report.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeatureStatus {
    pub status_type: StatusType,
    /// The `ErrorStringEnum` member reported with an error, a warning or an
    /// info.
    pub error: Option<Value>,
    /// The text that goes with `ErrorStringEnum.CUSTOM_ERROR`.
    pub message: Option<String>,
    pub faulty_parameters: Vec<String>,
}

impl FeatureStatus {
    fn of(status: &Value) -> Self {
        let member = |name: &str| status.get(&Value::from(name));
        let names = |value: &Value| {
            value
                .as_array()
                .map(|items| {
                    items
                        .iter()
                        .filter_map(|item| item.as_str().map(str::to_string))
                        .collect()
                })
                .unwrap_or_default()
        };
        FeatureStatus {
            status_type: member("statusType")
                .and_then(|v| StatusType::of(&v))
                .unwrap_or(StatusType::Ok),
            error: member("statusEnum").filter(|v| !v.is_undefined()),
            message: member("statusMsg").and_then(|v| v.as_str().map(str::to_string)),
            faulty_parameters: member("faultyParameters")
                .map(|v| names(&v))
                .unwrap_or_default(),
        }
    }
}

/// What is known about a feature beyond its geometry. Unlike the geometry, it
/// stays when the feature is rolled back.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeatureRecord {
    /// The `FeatureStatus` the standard library last reported, as it gave it.
    status: Option<Value>,
    /// The query of `@setErrorEntities`.
    pub error_entities: Option<Value>,
    /// `@setFeatureComputedParameter`, by parameter name.
    pub computed_parameters: BTreeMap<String, Value>,
    /// `@recordQuery`, by parameter name.
    pub recorded_queries: BTreeMap<String, Value>,
}

impl FeatureRecord {
    /// Whether the feature has an error status.
    pub fn has_error(&self) -> bool {
        self.status().status_type == StatusType::Error
    }

    pub fn status(&self) -> FeatureStatus {
        self.status
            .as_ref()
            .map_or_else(FeatureStatus::default, FeatureStatus::of)
    }

    /// The status as `@functionGetFeatureStatus` returns it to the standard
    /// library: what was reported, or `OK`. `status_type` is its type as a
    /// member of `StatusType`, whatever the standard library reported: that
    /// is what it compares the type with.
    pub fn status_value(&self, status_type: Value) -> Value {
        let mut status = match &self.status {
            Some(status) => status
                .as_map()
                .map(|map| (**map).clone())
                .unwrap_or_default(),
            None => Map::new(),
        };
        fs_interp::value::map_insert(&mut status, Value::from("statusType"), status_type);
        Value::map(status)
    }
}

/// A feature that is open: what it has changed so far, and how to undo it.
struct Frame {
    id: Id,
    /// `definition.asVersion`. While the feature is open it holds the
    /// context back, when it is older than the context's own version.
    holdback: Option<f64>,
    /// The context clock when the frame opened. Bodies made since belong to
    /// the feature.
    opened_at: u64,
    /// Each body the feature has changed that existed before it opened, as it
    /// was then.
    snapshots: BTreeMap<BodyId, BodySnapshot>,
    /// Changes to the creation index, oldest first.
    undo: Vec<CreationUndo>,
}

/// What does not change while a body is edited, so a snapshot and the record
/// agree on it.
#[derive(Debug, Clone)]
struct BodyMeta {
    id: BodyId,
    created_by: Id,
    /// The context clock when the body was added.
    created_at: u64,
    kind: BodyKind,
    /// The plane a construction plane was made from.
    plane: Option<PlaneFrame>,
}

enum BodyGeometry {
    Brep(SmBrep),
    Point {
        position: [f64; 3],
        /// The tag of the body's one vertex. SMLib does not hold it, so the
        /// context keeps the tag itself.
        vertex: EntityTag,
    },
}

impl fmt::Debug for BodyGeometry {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BodyGeometry::Brep(_) => f.write_str("Brep(..)"),
            BodyGeometry::Point { position, .. } => f.debug_tuple("Point").field(position).finish(),
        }
    }
}

/// A body as it was at one generation.
struct BodySnapshot {
    meta: BodyMeta,
    /// The generation of the body it was taken from. While that is still the
    /// body's generation, the body is as this copy.
    generation: u64,
    geometry: BodyGeometry,
}

impl BodySnapshot {
    /// A copy of `body` as it is.
    fn of(body: &BodyRecord) -> Result<Self, SmError> {
        Self::copy(&body.meta, body.generation, &body.geometry)
    }

    /// A copy of this copy.
    fn cloned(&self) -> Result<Self, SmError> {
        Self::copy(&self.meta, self.generation, &self.geometry)
    }

    fn copy(meta: &BodyMeta, generation: u64, geometry: &BodyGeometry) -> Result<Self, SmError> {
        let geometry = match geometry {
            BodyGeometry::Brep(brep) => BodyGeometry::Brep(brep.try_clone()?),
            BodyGeometry::Point { position, vertex } => BodyGeometry::Point {
                position: *position,
                vertex: *vertex,
            },
        };
        Ok(BodySnapshot {
            meta: meta.clone(),
            generation,
            geometry,
        })
    }

    /// Put the body back as this copy has it, as one changed just now.
    fn restore(self, state: &mut ContextState, id: BodyId) {
        state.clock = state.clock.saturating_add(1);
        state.bodies.insert(
            id,
            BodyRecord {
                meta: self.meta,
                generation: state.clock,
                geometry: self.geometry,
                topology: None,
            },
        );
    }
}

struct BodyRecord {
    meta: BodyMeta,
    /// The context clock at the body's last change. A topology view cached
    /// for an earlier generation is stale.
    generation: u64,
    geometry: BodyGeometry,
    /// Built on demand, for `generation`.
    topology: Option<Rc<LogicalTopologyView>>,
}

struct ContextState {
    bodies: BTreeMap<BodyId, BodyRecord>,
    /// Counts changes to the context.
    clock: u64,
    next_body: u64,
    tags: TagAllocator,
    creation: CreationIndex,
    /// Open features, outermost first.
    frames: Vec<Frame>,
    /// Feature ids in the order they were first started.
    started: Vec<Id>,
    features: BTreeMap<Id, FeatureRecord>,
}

/// The `Context` of FeatureScript: everything a part studio holds.
///
/// A context is single-threaded, like SMLib itself.
pub struct CadContext {
    id: u64,
    /// The standard library version the context was made at. Its frames can
    /// hold it back further.
    base_version: Cell<f64>,
    state: RefCell<ContextState>,
}

impl NativeValue for CadContext {
    fn type_name(&self) -> &str {
        "Context"
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl fmt::Debug for CadContext {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // A panic inside a method holds the state borrowed, and a panic
        // message would print this: `try_borrow` keeps that from panicking.
        let (bodies, open) = self
            .state
            .try_borrow()
            .map(|state| (state.bodies.len(), state.frames.len()))
            .unwrap_or_default();
        f.debug_struct("Context")
            .field("id", &self.id)
            .field("version", &self.base_version.get())
            .field("bodies", &bodies)
            .field("open_features", &open)
            .finish()
    }
}

fn invalid(message: impl Into<String>) -> SmError {
    SmError::new(SmStatus::InvalidInput, message)
}

fn tag_of(tag: Option<i64>) -> Option<EntityTag> {
    tag.map(|tag| EntityTag::new(u64::try_from(tag).unwrap_or(0)))
}

/// What a body is, from its topology.
fn kind_of(snapshot: &TopoSnapshot) -> Result<BodyKind, SmError> {
    if snapshot.is_manifold_solid {
        Ok(BodyKind::Solid)
    } else if !snapshot.faces.is_empty() {
        Ok(BodyKind::Sheet)
    } else if !snapshot.edges.is_empty() {
        Ok(BodyKind::Wire)
    } else {
        Err(invalid("the body has no geometry"))
    }
}

impl CadContext {
    pub(crate) fn new(id: u64, version: f64) -> Self {
        CadContext {
            id,
            base_version: Cell::new(version),
            state: RefCell::new(ContextState {
                bodies: BTreeMap::new(),
                clock: 0,
                next_body: 0,
                tags: TagAllocator::new(),
                creation: CreationIndex::new(),
                frames: Vec::new(),
                started: Vec::new(),
                features: BTreeMap::new(),
            }),
        }
    }

    pub fn id(&self) -> u64 {
        self.id
    }

    /// The standard library version the context runs at: the one it was made
    /// at, held back by the `asVersion` of every open feature.
    pub fn version(&self) -> f64 {
        let held_back = self
            .state
            .borrow()
            .frames
            .iter()
            .filter_map(|frame| frame.holdback)
            .fold(f64::INFINITY, f64::min);
        self.base_version.get().min(held_back)
    }

    /// From here on, the context runs at no version newer than `to`.
    pub fn lower_version(&self, to: f64) {
        let base = self.base_version.get();
        if to < base {
            self.base_version.set(to);
        }
    }

    /// Counts changes to the context. A transient query is valid as long as
    /// this does not move.
    pub fn generation(&self) -> u64 {
        self.state.borrow().clock
    }

    // ------------------------------------------------------------------
    // Bodies
    // ------------------------------------------------------------------

    /// The bodies, in the order they were made.
    pub fn body_ids(&self) -> Vec<BodyId> {
        self.state.borrow().bodies.keys().copied().collect()
    }

    pub fn body_kind(&self, id: BodyId) -> Option<BodyKind> {
        self.state
            .borrow()
            .bodies
            .get(&id)
            .map(|body| body.meta.kind)
    }

    pub fn body_created_by(&self, id: BodyId) -> Option<Id> {
        self.state
            .borrow()
            .bodies
            .get(&id)
            .map(|body| body.meta.created_by.clone())
    }

    /// The bodies `feature` made, or that an operation inside it made.
    pub fn bodies_created_by(&self, feature: &[String]) -> Vec<BodyId> {
        self.state
            .borrow()
            .bodies
            .values()
            .filter(|body| is_within(feature, &body.meta.created_by))
            .map(|body| body.meta.id)
            .collect()
    }

    /// Where a point body is.
    pub fn point_position(&self, id: BodyId) -> Option<[f64; 3]> {
        match &self.state.borrow().bodies.get(&id)?.geometry {
            BodyGeometry::Point { position, .. } => Some(*position),
            BodyGeometry::Brep(_) => None,
        }
    }

    /// The plane a construction plane body was made from.
    pub fn plane(&self, id: BodyId) -> Option<PlaneFrame> {
        self.state.borrow().bodies.get(&id)?.meta.plane
    }

    /// The body's topology as FeatureScript sees it, built once per change to
    /// the body.
    pub fn topology(&self, id: BodyId) -> Option<Rc<LogicalTopologyView>> {
        topology_of(&mut self.state.borrow_mut(), id)
    }

    /// Look at a body's `SmBrep`. `None` for a point body or an unknown id.
    /// `read` must not change the brep.
    pub fn with_brep<R>(&self, id: BodyId, read: impl FnOnce(&SmBrep) -> R) -> Option<R> {
        match &self.state.borrow().bodies.get(&id)?.geometry {
            BodyGeometry::Brep(brep) => Some(read(brep)),
            BodyGeometry::Point { .. } => None,
        }
    }

    pub fn volume(&self, id: BodyId, relative_accuracy: f64) -> Option<f64> {
        self.with_brep(id, |brep| brep.volume(relative_accuracy))
            .and_then(Result::ok)
    }

    pub fn mass_properties(&self, id: BodyId, relative_accuracy: f64) -> Option<MassProperties> {
        self.with_brep(id, |brep| brep.mass_properties(relative_accuracy))
            .and_then(Result::ok)
    }

    /// The body's tight bounding box. A point's is the point itself.
    pub fn bounding_box(&self, id: BodyId) -> Option<BBox3> {
        if let Some(position) = self.point_position(id) {
            return Some(BBox3 {
                min: position,
                max: position,
            });
        }
        self.with_brep(id, |brep| brep.bbox(true))
            .and_then(Result::ok)
    }

    // ------------------------------------------------------------------
    // Names
    // ------------------------------------------------------------------

    pub fn creation(&self, tag: EntityTag) -> Option<CreationRecord> {
        self.state.borrow().creation.get(tag).cloned()
    }

    /// The entities of `kind` that `feature` created, or that an operation
    /// inside it created, each with its body. In tag order, which is the
    /// order they were created in.
    ///
    /// Only entities that are in the context now are listed. A record
    /// outlives its entity: nothing watches SMLib delete one.
    pub fn entities_created_by(
        &self,
        feature: &[String],
        kind: EntityKind,
    ) -> Vec<(BodyId, EntityTag)> {
        let mut state = self.state.borrow_mut();
        let candidates: Vec<_> = state
            .creation
            .created_by(feature, kind)
            .map(|record| (record.body, record.tag))
            .collect();
        candidates
            .into_iter()
            .filter(|&(body, tag)| {
                topology_of(&mut state, body).is_some_and(|view| view.entity(kind, tag).is_some())
            })
            .collect()
    }

    /// What a transient id names.
    pub fn resolve(&self, transient: &str) -> Option<EntityRef> {
        let state = self.state.borrow();
        if let Some(record) = state.creation.by_transient(transient) {
            return Some(EntityRef::Entity {
                body: record.body,
                kind: record.kind,
                tag: record.tag,
            });
        }
        let body = transient.strip_prefix("JB")?.parse().ok()?;
        let body = BodyId::from_u64(body);
        state
            .bodies
            .contains_key(&body)
            .then_some(EntityRef::Body(body))
    }

    // ------------------------------------------------------------------
    // Features
    // ------------------------------------------------------------------

    /// Open a feature. `as_version` is the `asVersion` of its definition.
    pub fn start_feature(&self, id: Id, as_version: Option<f64>) -> Result<(), SmError> {
        let mut state = self.state.borrow_mut();
        if state.frames.iter().any(|frame| frame.id == id) {
            return Err(invalid(format!(
                "feature `{}` is already being built",
                id_path(&id)
            )));
        }
        state.clock = state.clock.saturating_add(1);
        let opened_at = state.clock;
        state.frames.push(Frame {
            id: id.clone(),
            holdback: as_version,
            opened_at,
            snapshots: BTreeMap::new(),
            undo: Vec::new(),
        });
        if !state.started.contains(&id) {
            state.started.push(id.clone());
        }
        // A feature is built from scratch each time it is regenerated.
        state.features.insert(id, FeatureRecord::default());
        Ok(())
    }

    /// Commit the feature `id` and, innermost first, every feature opened
    /// inside it. `false` when no such feature is open.
    pub fn end_feature(&self, id: &[String]) -> bool {
        let mut state = self.state.borrow_mut();
        let Some(at) = open_frame(&state, id) else {
            return false;
        };
        while state.frames.len() > at {
            commit(&mut state);
        }
        true
    }

    /// Roll back the feature `id` and, innermost first, every feature opened
    /// inside it. `false` when no such feature is open.
    pub fn abort_feature(&self, id: &[String]) -> bool {
        let mut state = self.state.borrow_mut();
        let Some(at) = open_frame(&state, id) else {
            return false;
        };
        while state.frames.len() > at {
            rollback(&mut state);
        }
        true
    }

    /// Roll back every open feature, innermost first. For a build that
    /// stopped on an error the standard library could not catch, and so never
    /// reached `@abortFeature`.
    pub fn abort_all(&self) -> usize {
        let mut state = self.state.borrow_mut();
        let open = state.frames.len();
        while !state.frames.is_empty() {
            rollback(&mut state);
        }
        open
    }

    /// The open features, outermost first.
    pub fn open_features(&self) -> Vec<Id> {
        self.state
            .borrow()
            .frames
            .iter()
            .map(|frame| frame.id.clone())
            .collect()
    }

    /// How many body copies the open features hold.
    pub fn snapshot_count(&self) -> usize {
        self.state
            .borrow()
            .frames
            .iter()
            .map(|frame| frame.snapshots.len())
            .sum()
    }

    /// When `id` was first started on this context: 0 for the first feature.
    pub fn start_order(&self, id: &[String]) -> Option<u64> {
        self.state
            .borrow()
            .started
            .iter()
            .position(|started| started == id)
            .map(|at| u64::try_from(at).unwrap_or(u64::MAX))
    }

    pub fn feature(&self, id: &[String]) -> Option<FeatureRecord> {
        self.state.borrow().features.get(id).cloned()
    }

    /// The ids of every feature that was started or reported on.
    pub fn feature_ids(&self) -> Vec<Id> {
        self.state.borrow().features.keys().cloned().collect()
    }

    pub(crate) fn set_status(&self, id: &Id, status: Value) {
        let status = match status.untagged() {
            Value::Map(map) => Value::Map(map.clone()),
            _ => return,
        };
        self.state
            .borrow_mut()
            .features
            .entry(id.clone())
            .or_default()
            .status = Some(status);
    }

    pub(crate) fn set_error_entities(&self, id: &Id, entities: Value) {
        self.state
            .borrow_mut()
            .features
            .entry(id.clone())
            .or_default()
            .error_entities = Some(entities);
    }

    pub(crate) fn set_computed_parameter(&self, id: &Id, name: String, value: Value) {
        self.state
            .borrow_mut()
            .features
            .entry(id.clone())
            .or_default()
            .computed_parameters
            .insert(name, value);
    }

    pub(crate) fn record_query(&self, id: &Id, name: String, query: Value) {
        self.state
            .borrow_mut()
            .features
            .entry(id.clone())
            .or_default()
            .recorded_queries
            .insert(name, query);
    }

    // ------------------------------------------------------------------
    // Operations
    // ------------------------------------------------------------------

    /// Add a body that the operation `created_by` made. Every entity in it is
    /// given a tag and recorded as created by that operation.
    pub fn add_body(
        &self,
        created_by: Id,
        plane: Option<PlaneFrame>,
        body: NewBody,
    ) -> Result<BodyId, SmError> {
        let mut state = self.state.borrow_mut();
        state.clock = state.clock.saturating_add(1);
        let created_at = state.clock;
        state.next_body = state.next_body.saturating_add(1);
        let id = BodyId::from_u64(state.next_body);
        let (geometry, kind) = match body {
            NewBody::Point { position } => {
                let mut undo = Vec::new();
                let ContextState {
                    creation,
                    tags,
                    frames,
                    ..
                } = &mut *state;
                let named = creation.tag_new_body(
                    EntityKind::Vertex,
                    id,
                    &created_by,
                    &[(0, None)],
                    tags,
                    &mut undo,
                );
                let Some(vertex) = named.into_iter().next() else {
                    // One entity comes in, so one action comes out.
                    for change in undo.into_iter().rev() {
                        creation.undo(change);
                    }
                    return Err(invalid("the point body's vertex went unnamed"));
                };
                if let Some(frame) = frames.last_mut() {
                    frame.undo.extend(undo);
                }
                (
                    BodyGeometry::Point {
                        position,
                        vertex: vertex.tag(),
                    },
                    BodyKind::Point,
                )
            }
            NewBody::Brep(mut brep) => {
                let snapshot = brep.inspect(false)?;
                let kind = kind_of(&snapshot)?;
                let ContextState {
                    creation,
                    tags,
                    frames,
                    ..
                } = &mut *state;
                name_body(
                    creation,
                    tags,
                    frames.last_mut().map(|frame| &mut frame.undo),
                    id,
                    &mut brep,
                    &snapshot,
                    &created_by,
                    true,
                )?;
                (BodyGeometry::Brep(brep), kind)
            }
        };
        state.bodies.insert(
            id,
            BodyRecord {
                meta: BodyMeta {
                    id,
                    created_by,
                    created_at,
                    kind,
                    plane,
                },
                generation: created_at,
                geometry,
                topology: None,
            },
        );
        Ok(id)
    }

    /// Change a body in place. The body is copied into every open feature
    /// that needs it before `edit` runs; entities the change made or split
    /// are named after it. `edit` must not call back into FeatureScript.
    ///
    /// Where `edit` fails, or leaves a body that cannot be named, the body
    /// is put back as it was.
    pub fn edit_body<R>(
        &self,
        id: BodyId,
        by: &Id,
        edit: impl FnOnce(&mut SmBrep) -> Result<R, SmError>,
    ) -> Result<R, SmError> {
        let mut state = self.state.borrow_mut();
        brep_of(&mut state, id)?;
        snapshot_for_change(&mut state, id)?;
        // SMLib does not undo, so the body may have changed even where
        // `edit` failed. It goes back to this copy then.
        let before = rescue_copy(&state, id)?;
        let result = edit(brep_of(&mut state, id)?);
        match result.and_then(|value| after_change(&mut state, id, by).map(|()| value)) {
            Ok(value) => Ok(value),
            Err(error) => {
                before.restore(&mut state, id);
                Err(error)
            }
        }
    }

    /// Apply a boolean as the operation `by`. SMLib changes `target` in
    /// place and, when it succeeds, deletes `tool`.
    ///
    /// Where it fails, or leaves `target` with nothing in it, both bodies
    /// are put back as they were. The copies an open feature holds to undo
    /// its work are kept for that.
    pub fn boolean(
        &self,
        target: BodyId,
        tool: BodyId,
        op: Boolean,
        by: &Id,
    ) -> Result<(), SmError> {
        if target == tool {
            return Err(invalid("a boolean needs two different bodies"));
        }
        let mut state = self.state.borrow_mut();
        for id in [target, tool] {
            brep_of(&mut state, id).map_err(|_| {
                invalid(format!(
                    "{id} is not a body SMLib can work on: a boolean needs two bodies with geometry"
                ))
            })?;
        }
        snapshot_for_change(&mut state, target)?;
        snapshot_for_change(&mut state, tool)?;
        // What each body is now. SMLib does not undo, and the `smlib`
        // wrapper drops the tool whether the call failed or not, so on any
        // failure both bodies go back to these.
        let before = [rescue_copy(&state, target)?, rescue_copy(&state, tool)?];
        // Both bodies leave the store while SMLib works on them.
        let mut worked = TakenBody::take(&mut state, target)?;
        let cutter = TakenBody::take(&mut state, tool)?;
        let result = match op {
            Boolean::Union => worked.brep.boolean_union(cutter.brep),
            Boolean::Difference => worked.brep.boolean_difference(cutter.brep),
            Boolean::Intersection => worked.brep.boolean_intersection(cutter.brep),
        };
        state.clock = state.clock.saturating_add(1);
        let touched = state.clock;
        let named = result.and_then(|()| {
            // SMLib is content to cut a body away entirely, or to find that
            // the bodies share nothing. What is left is no body to keep.
            if worked.brep.inspect(false)?.faces.is_empty() {
                return Err(invalid("the boolean operation left nothing of the body"));
            }
            worked.store(&mut state, target, touched);
            after_change(&mut state, target, by)
        });
        let [before_target, before_tool] = before;
        named.inspect_err(|_| {
            for (id, snapshot) in [(target, before_target), (tool, before_tool)] {
                snapshot.restore(&mut state, id);
            }
        })
    }

    /// Remove a body. `false` when there is none, or when a copy an open
    /// feature needs of it could not be made.
    pub fn remove_body(&self, id: BodyId) -> bool {
        let mut state = self.state.borrow_mut();
        if !state.bodies.contains_key(&id) {
            return false;
        }
        // Losing the body for good would be worse than leaving it.
        snapshot_for_change(&mut state, id).is_ok() && {
            state.clock = state.clock.saturating_add(1);
            state.bodies.remove(&id).is_some()
        }
    }
}

/// The body's brep, for editing it in place.
fn brep_of(state: &mut ContextState, id: BodyId) -> Result<&mut SmBrep, SmError> {
    let not_editable = || invalid(format!("{id} is not a body SMLib can edit"));
    let Some(body) = state.bodies.get_mut(&id) else {
        return Err(not_editable());
    };
    match &mut body.geometry {
        BodyGeometry::Brep(brep) => Ok(brep),
        BodyGeometry::Point { .. } => Err(not_editable()),
    }
}

/// A body out of the store, for SMLib to work on.
struct TakenBody {
    meta: BodyMeta,
    brep: SmBrep,
}

impl TakenBody {
    /// Take a body SMLib can work on out of the store.
    fn take(state: &mut ContextState, id: BodyId) -> Result<Self, SmError> {
        match state.bodies.remove(&id) {
            Some(BodyRecord {
                meta,
                geometry: BodyGeometry::Brep(brep),
                ..
            }) => Ok(TakenBody { meta, brep }),
            Some(record) => {
                // Not one SMLib can work on: straight back.
                state.bodies.insert(id, record);
                Err(invalid(format!("{id} is not a body SMLib can work on")))
            }
            None => Err(invalid(format!("{id} is not in the context"))),
        }
    }

    /// Back into the store, as one changed just now. Nothing cached for the
    /// body is kept: it will have changed.
    fn store(self, state: &mut ContextState, id: BodyId, generation: u64) {
        state.bodies.insert(
            id,
            BodyRecord {
                meta: self.meta,
                generation,
                geometry: BodyGeometry::Brep(self.brep),
                topology: None,
            },
        );
    }
}

/// The feature `id` names among the open ones, as its index in the stack.
fn open_frame(state: &ContextState, id: &[String]) -> Option<usize> {
    state.frames.iter().rposition(|frame| frame.id == id)
}

/// Copy `id` for the open features, as far as they have no copy that will
/// reach them.
///
/// A frame needs a copy of a body that existed when it opened. The frames
/// that need one and have none all need the same thing, the body as it is
/// now, so one copy is taken and given to the innermost of them; it passes
/// outward as inner features commit. A frame with a frame of its own holding
/// a copy needs none: that copy was taken since the outer frame opened, so it
/// is the body as the outer frame needs it. This keeps one copy per body
/// however deep the nesting, and the copy is always of the right state.
fn snapshot_for_change(state: &mut ContextState, id: BodyId) -> Result<(), SmError> {
    let created_at = state.bodies.get(&id).map_or(0, |body| body.meta.created_at);
    // The innermost frame that needs a copy, and the innermost that has one.
    let (mut needing, mut having) = (None, None);
    for (at, frame) in state.frames.iter().enumerate() {
        if created_at < frame.opened_at {
            needing = Some(at);
            if frame.snapshots.contains_key(&id) {
                having = Some(at);
            }
        }
    }
    // Inside the last frame to hold a copy, none would do.
    let uncovered = needing.is_some_and(|at| having.is_none_or(|holder| holder < at));
    if let Some(at) = needing.filter(|_| uncovered) {
        let Some(body) = state.bodies.get(&id) else {
            return Err(invalid(format!("{id} is not in the context")));
        };
        let snapshot = BodySnapshot::of(body)?;
        if let Some(frame) = state.frames.get_mut(at) {
            frame.snapshots.insert(id, snapshot);
        }
    }
    Ok(())
}

/// The body as it is now, to put back if an operation on it goes wrong.
///
/// Where the innermost open feature holding a copy of the body has one taken
/// since the body last changed, that copy is copied. Otherwise the body is
/// copied for this alone. Either way the operation gets to change the body
/// itself, and no copy a feature needs to undo its work is spent.
fn rescue_copy(state: &ContextState, id: BodyId) -> Result<BodySnapshot, SmError> {
    let body = state
        .bodies
        .get(&id)
        .ok_or_else(|| invalid(format!("{id} is not in the context")))?;
    match state
        .frames
        .iter()
        .rev()
        .find_map(|frame| frame.snapshots.get(&id))
    {
        Some(snapshot) if snapshot.generation == body.generation => snapshot.cloned(),
        _ => BodySnapshot::of(body),
    }
}

/// Name what an operation changed in a body, and mark the body changed.
fn after_change(state: &mut ContextState, id: BodyId, by: &Id) -> Result<(), SmError> {
    state.clock = state.clock.saturating_add(1);
    let ContextState {
        bodies,
        creation,
        tags,
        frames,
        clock,
        ..
    } = state;
    *clock = clock.saturating_add(1);
    let generation = *clock;
    let Some(body) = bodies.get_mut(&id) else {
        return Err(invalid(format!("{id} is not in the context")));
    };
    body.generation = generation;
    body.topology = None;
    let BodyGeometry::Brep(brep) = &mut body.geometry else {
        return Ok(());
    };
    let snapshot = brep.inspect(false)?;
    body.meta.kind = kind_of(&snapshot)?;
    name_body(
        creation,
        tags,
        frames.last_mut().map(|frame| &mut frame.undo),
        id,
        brep,
        &snapshot,
        by,
        false,
    )
}

fn commit(state: &mut ContextState) {
    let Some(frame) = state.frames.pop() else {
        return;
    };
    let Some(parent) = state.frames.last_mut() else {
        return;
    };
    // A copy passes up to the parent when the parent still needs one to undo
    // this feature's work; the rest was only ever this feature's to undo.
    for (id, snapshot) in frame.snapshots {
        let existed_before_parent = snapshot.meta.created_at < parent.opened_at;
        if existed_before_parent && !parent.snapshots.contains_key(&id) {
            parent.snapshots.insert(id, snapshot);
        }
    }
    parent.undo.extend(frame.undo);
}

fn rollback(state: &mut ContextState) {
    let Some(frame) = state.frames.pop() else {
        return;
    };
    state.clock = state.clock.saturating_add(1);
    let generation = state.clock;
    for (id, snapshot) in frame.snapshots {
        state.bodies.insert(
            id,
            BodyRecord {
                meta: snapshot.meta,
                generation,
                geometry: snapshot.geometry,
                topology: None,
            },
        );
    }
    state
        .bodies
        .retain(|_, body| body.meta.created_at < frame.opened_at);
    for change in frame.undo.into_iter().rev() {
        state.creation.undo(change);
    }
}

/// The body's topology view, built now if there is none for its generation.
fn topology_of(state: &mut ContextState, id: BodyId) -> Option<Rc<LogicalTopologyView>> {
    let body = state.bodies.get_mut(&id)?;
    if let Some(view) = &body.topology {
        return Some(view.clone());
    }
    let view = match &mut body.geometry {
        BodyGeometry::Brep(brep) => match brep.inspect(false) {
            Ok(snapshot) => Rc::new(LogicalTopologyView::build(snapshot)),
            Err(_) => return None,
        },
        BodyGeometry::Point { vertex, .. } => Rc::new(LogicalTopologyView::point(*vertex)),
    };
    body.topology = Some(view.clone());
    Some(view)
}

/// Give the entities of a body their tags and their creation records.
///
/// A body new to the context gets a tag for each of its entities. For a body
/// an operation changed, the creation index decides which entities keep their
/// tag and which take a fresh one.
///
/// `frame_undo` is the undo log of the innermost open feature, if any.
#[allow(clippy::too_many_arguments)]
fn name_body(
    creation: &mut CreationIndex,
    tags: &mut TagAllocator,
    frame_undo: Option<&mut Vec<CreationUndo>>,
    id: BodyId,
    brep: &mut SmBrep,
    snapshot: &TopoSnapshot,
    by: &Id,
    new_body: bool,
) -> Result<(), SmError> {
    let faces = snapshot
        .faces
        .iter()
        .map(|face| (face.index, tag_of(face.tag)));
    let edges = snapshot
        .edges
        .iter()
        .map(|edge| (edge.index, tag_of(edge.tag)));
    let vertices = snapshot
        .vertices
        .iter()
        .map(|vertex| (vertex.index, tag_of(vertex.tag)));
    let mut undo = Vec::new();
    let mut plan = |kind: EntityKind, raw: Vec<(u32, Option<EntityTag>)>| {
        let actions = if new_body {
            creation.tag_new_body(kind, id, by, &raw, tags, &mut undo)
        } else {
            creation.reconcile(kind, id, by, &raw, tags, &mut undo)
        };
        raw.into_iter()
            .map(|(index, _)| index)
            .zip(actions)
            .map(move |(index, action)| (kind, index, action))
            .collect::<Vec<_>>()
    };
    let writes = [
        plan(EntityKind::Face, faces.collect()),
        plan(EntityKind::Edge, edges.collect()),
        plan(EntityKind::Vertex, vertices.collect()),
    ]
    .concat();
    let written = writes
        .iter()
        .try_for_each(|&(kind, index, action)| -> Result<(), SmError> {
            if action.is_assign() {
                let tag = i64::try_from(action.tag().get()).unwrap_or(i64::MAX);
                match kind {
                    EntityKind::Face => brep.set_face_tag(index, tag),
                    EntityKind::Edge => brep.set_edge_tag(index, tag),
                    EntityKind::Vertex => brep.set_vertex_tag(index, tag),
                }?;
            }
            Ok(())
        });
    if let Err(error) = written {
        // Take the records back, so that none names an entity without a tag.
        for change in undo.into_iter().rev() {
            creation.undo(change);
        }
        return Err(error);
    }
    if let Some(log) = frame_undo {
        log.extend(undo);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::naming::CreationOrigin::SplitFrom;
    use std::f64::consts::PI;
    use std::sync::Mutex;

    /// SMLib has one context for the whole process.
    static KERNEL: Mutex<()> = Mutex::new(());

    fn with_kernel<T>(f: impl FnOnce() -> T) -> T {
        let _guard = KERNEL
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        f()
    }

    fn id(parts: &[&str]) -> Id {
        parts.iter().map(|part| part.to_string()).collect()
    }

    fn context() -> CadContext {
        CadContext::new(1, 2960.0)
    }

    fn box_() -> NewBody {
        NewBody::Brep(SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap())
    }

    fn sphere() -> NewBody {
        NewBody::Brep(SmBrep::sphere([0.0, 0.0, 0.0], 2.0).unwrap())
    }

    /// A cylinder that takes a hole out of [`box_`].
    fn drill() -> NewBody {
        NewBody::Brep(SmBrep::cylinder([5.0, 5.0, -1.0], 2.0, 12.0).unwrap())
    }

    fn translate_x(distance: f64) -> [f64; 16] {
        [
            1.0, 0.0, 0.0, distance, //
            0.0, 1.0, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ]
    }

    fn add(ctx: &CadContext, by: &[&str], body: NewBody) -> BodyId {
        ctx.add_body(id(by), None, body).unwrap()
    }

    /// Move a body: an operation that changes a body and makes no entity.
    fn move_x(ctx: &CadContext, body: BodyId, by: &[&str], distance: f64) {
        ctx.edit_body(body, &id(by), |brep| {
            brep.transform_4x4(&translate_x(distance))
        })
        .unwrap();
    }

    /// A box with a hole in it, the usual way.
    fn drilled_box(ctx: &CadContext, by: &[&str]) -> BodyId {
        let (target, tool) = (add(ctx, by, box_()), add(ctx, by, drill()));
        ctx.boolean(target, tool, Boolean::Difference, &id(by))
            .unwrap();
        target
    }

    /// Everything there is to know about a body's topology, tags included.
    fn topology(ctx: &CadContext, body: BodyId) -> TopoSnapshot {
        ctx.topology(body).unwrap().snapshot().clone()
    }

    fn face_tags(ctx: &CadContext, body: BodyId) -> Vec<Option<i64>> {
        topology(ctx, body)
            .faces
            .iter()
            .map(|face| face.tag)
            .collect()
    }

    const VOLUME: f64 = 1000.0 - 40.0 * PI;

    #[test]
    fn a_new_body_is_named_after_its_operation() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["f", "sphere"], sphere());
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(body.to_string(), "B1");
            assert_eq!(ctx.body_kind(body), Some(BodyKind::Solid));
            assert_eq!(ctx.body_created_by(body), Some(id(&["f", "sphere"])));
            assert_eq!(ctx.bodies_created_by(&id(&["f"])), [body]);
            assert_eq!(ctx.bodies_created_by(&id(&["g"])), []);

            // One face, a seam, two poles: the seam and poles are tagged too.
            assert_eq!(ctx.topology(body).unwrap().counts().to_string(), "1F/0E/0V");
            let tags = topology(&ctx, body);
            assert_eq!(tags.faces[0].tag, Some(1));
            assert_eq!(tags.edges[0].tag, Some(2));
            assert_eq!(
                tags.vertices.iter().map(|v| v.tag).collect::<Vec<_>>(),
                [Some(3), Some(4)]
            );
            assert_eq!(
                ctx.entities_created_by(&id(&["f"]), EntityKind::Face),
                [(body, EntityTag::new(1))]
            );
            // The poles are tagged, but they are hidden, so as far as
            // FeatureScript is concerned the sphere has no vertex.
            assert_eq!(
                ctx.entities_created_by(&id(&["f"]), EntityKind::Vertex),
                Vec::<(BodyId, EntityTag)>::new()
            );
            let record = ctx.creation(EntityTag::new(3)).unwrap();
            assert_eq!(record.created_by, [id(&["f", "sphere"])]);
            assert_eq!(record.transient.as_str(), "JV3");

            // Transient ids resolve back.
            assert_eq!(
                ctx.resolve("JF1"),
                Some(EntityRef::Entity {
                    body,
                    kind: EntityKind::Face,
                    tag: EntityTag::new(1)
                })
            );
            assert_eq!(ctx.resolve("JB1"), Some(EntityRef::Body(body)));
            assert_eq!(ctx.resolve("JF9"), None);
            assert_eq!(ctx.resolve("nonsense"), None);
        });
    }

    #[test]
    fn a_cylinder_through_the_kernel_is_three_faces_two_edges_no_vertex() {
        with_kernel(|| {
            let ctx = context();
            let body = add(
                &ctx,
                &["f", "extrude"],
                NewBody::Brep(SmBrep::cylinder([0.0, 0.0, 0.0], 3.0, 7.0).unwrap()),
            );
            let view = ctx.topology(body).unwrap();
            assert_eq!(view.raw_counts().to_string(), "3F/3E/2V");
            assert_eq!(view.counts().to_string(), "3F/2E/0V");
            // Every raw entity is tagged, the seam and the poles included.
            let snapshot = view.snapshot();
            let tags =
                |tags: Vec<Option<i64>>| tags.into_iter().map(|t| t.unwrap()).collect::<Vec<_>>();
            assert_eq!(
                tags(snapshot.faces.iter().map(|face| face.tag).collect()),
                [1, 2, 3]
            );
            assert_eq!(
                tags(snapshot.edges.iter().map(|edge| edge.tag).collect()),
                [4, 5, 6]
            );
            assert_eq!(
                tags(snapshot.vertices.iter().map(|vertex| vertex.tag).collect()),
                [7, 8]
            );
            // Faces, both circles; the seam and both vertices are hidden.
            let found = |kind: EntityKind| {
                ctx.entities_created_by(&id(&["f", "extrude"]), kind)
                    .iter()
                    .map(|&(_, tag)| tag.get())
                    .collect::<Vec<_>>()
            };
            assert_eq!(found(EntityKind::Face), [1, 2, 3]);
            assert_eq!(found(EntityKind::Edge), [5, 6]);
            assert_eq!(found(EntityKind::Vertex), Vec::<u64>::new());
            assert_eq!(view.hidden_edges().len(), 1);
            assert_eq!(view.hidden_vertices().len(), 2);
        });
    }

    #[test]
    fn a_point_body_is_one_vertex() {
        with_kernel(|| {
            let ctx = context();
            let body = add(
                &ctx,
                &["Origin"],
                NewBody::Point {
                    position: [1.0, 2.0, 3.0],
                },
            );
            assert_eq!(ctx.body_kind(body), Some(BodyKind::Point));
            assert_eq!(ctx.point_position(body), Some([1.0, 2.0, 3.0]));
            assert_eq!(ctx.topology(body).unwrap().counts().to_string(), "0F/0E/1V");
            assert_eq!(
                ctx.entities_created_by(&id(&["Origin"]), EntityKind::Vertex),
                [(body, EntityTag::new(1))]
            );
            assert_eq!(
                ctx.bounding_box(body),
                Some(BBox3 {
                    min: [1.0, 2.0, 3.0],
                    max: [1.0, 2.0, 3.0]
                })
            );
            assert!(ctx.volume(body, 1e-6).is_none());
        });
    }

    #[test]
    fn an_open_feature_copies_nothing_until_a_body_changes() {
        with_kernel(|| {
            let ctx = context();
            let sphere = add(&ctx, &["sphere"], sphere());
            let other = add(&ctx, &["other"], box_());
            ctx.start_feature(id(&["f"]), None).unwrap();
            assert_eq!(ctx.snapshot_count(), 0);
            // A body the feature makes needs no copy.
            add(&ctx, &["f", "x"], box_());
            assert_eq!(ctx.snapshot_count(), 0);
            // A body the feature made and then changes needs none either.
            let made = ctx.body_ids()[2];
            move_x(&ctx, made, &["f", "move"], 1.0);
            assert_eq!(ctx.snapshot_count(), 0);
            // The first change to an older body copies it, the second does
            // not copy it again.
            move_x(&ctx, sphere, &["f", "move"], 1.0);
            move_x(&ctx, sphere, &["f", "move"], 1.0);
            assert_eq!(ctx.snapshot_count(), 1);
            move_x(&ctx, other, &["f", "move"], 1.0);
            assert_eq!(ctx.snapshot_count(), 2);
        });
    }

    #[test]
    fn abort_puts_a_changed_body_back() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["sphere"], sphere());
            let (before, volume, bounds) = (
                topology(&ctx, body),
                ctx.volume(body, 1e-6),
                ctx.bounding_box(body),
            );
            ctx.start_feature(id(&["f"]), None).unwrap();
            move_x(&ctx, body, &["f"], 5.0);
            let moved = ctx.bounding_box(body).unwrap();
            assert!((moved.min[0] - bounds.unwrap().min[0] - 5.0).abs() < 1e-9);
            assert!(ctx.abort_feature(&id(&["f"])));
            // The same body, as it was: id, kind, creator, tags, place.
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(ctx.body_kind(body), Some(BodyKind::Solid));
            assert_eq!(ctx.body_created_by(body), Some(id(&["sphere"])));
            assert_eq!(topology(&ctx, body), before);
            assert_eq!(ctx.volume(body, 1e-6), volume);
            assert_eq!(ctx.bounding_box(body), bounds);
            assert_eq!(ctx.snapshot_count(), 0);
            assert!(ctx.open_features().is_empty());
        });
    }

    #[test]
    fn commit_keeps_the_changes() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["sphere"], sphere());
            let before = ctx.bounding_box(body);
            ctx.start_feature(id(&["f"]), None).unwrap();
            move_x(&ctx, body, &["f"], 5.0);
            assert!(ctx.end_feature(&id(&["f"])));
            assert!(
                (ctx.bounding_box(body).unwrap().min[0] - before.unwrap().min[0] - 5.0).abs()
                    < 1e-9
            );
            assert_eq!(ctx.snapshot_count(), 0);
            // Nothing is left to roll back.
            assert_eq!(ctx.abort_all(), 0);
            assert!(
                (ctx.bounding_box(body).unwrap().min[0] - before.unwrap().min[0] - 5.0).abs()
                    < 1e-9
            );
        });
    }

    #[test]
    fn abort_removes_bodies_the_feature_made() {
        with_kernel(|| {
            let ctx = context();
            let kept = add(&ctx, &["keep"], sphere());
            ctx.start_feature(id(&["f"]), None).unwrap();
            let made = add(&ctx, &["f", "x"], box_());
            let faces = ctx.entities_created_by(&id(&["f"]), EntityKind::Face).len();
            assert_eq!(faces, 6);
            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [kept]);
            assert_eq!(ctx.entities_created_by(&id(&["f"]), EntityKind::Face), []);
            assert!(ctx.creation(EntityTag::new(1)).is_some());
            // The next body does not reuse the id.
            assert_eq!(add(&ctx, &["later"], sphere()).get(), made.get() + 1);
        });
    }

    #[test]
    fn abort_brings_a_removed_body_back() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            let before = topology(&ctx, body);
            ctx.start_feature(id(&["f"]), None).unwrap();
            assert!(ctx.remove_body(body));
            assert_eq!(ctx.body_ids(), []);
            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(topology(&ctx, body), before);
            assert_eq!(ctx.body_created_by(body), Some(id(&["box"])));
            // Outside a feature, removing is for good.
            assert!(ctx.remove_body(body));
            assert_eq!(ctx.body_ids(), []);
        });
    }

    #[test]
    fn nested_features_copy_a_body_once_and_pass_the_copy_up() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            ctx.start_feature(id(&["outer"]), None).unwrap();
            ctx.start_feature(id(&["outer", "inner"]), None).unwrap();
            // Both features are open when the body first changes: one copy,
            // of the state at the outer one's start, serves both.
            move_x(&ctx, body, &["outer", "inner"], 1.0);
            assert_eq!(ctx.snapshot_count(), 1);
            move_x(&ctx, body, &["outer", "inner"], 1.0);
            assert_eq!(ctx.snapshot_count(), 1);
            // The inner feature commits: the copy passes up to the outer one.
            assert!(ctx.end_feature(&id(&["outer", "inner"])));
            assert_eq!(ctx.snapshot_count(), 1);
            move_x(&ctx, body, &["outer"], 1.0);
            assert_eq!(ctx.snapshot_count(), 1);
            assert!(ctx.abort_feature(&id(&["outer"])));
            assert!(ctx.bounding_box(body).unwrap().min[0].abs() < 1e-9);
            assert_eq!(ctx.snapshot_count(), 0);
        });
    }

    #[test]
    fn nested_features_each_copy_a_body_changed_between_them() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            ctx.start_feature(id(&["outer"]), None).unwrap();
            move_x(&ctx, body, &["outer"], 1.0);
            // The inner feature starts from a state of its own, so it needs
            // a copy of its own.
            ctx.start_feature(id(&["outer", "inner"]), None).unwrap();
            move_x(&ctx, body, &["outer", "inner"], 10.0);
            assert_eq!(ctx.snapshot_count(), 2);
            assert!(ctx.abort_feature(&id(&["outer", "inner"])));
            assert!((ctx.bounding_box(body).unwrap().min[0] - 1.0).abs() < 1e-9);
            assert_eq!(ctx.snapshot_count(), 1);
            // The outer feature can still be undone.
            assert!(ctx.abort_feature(&id(&["outer"])));
            assert!(ctx.bounding_box(body).unwrap().min[0].abs() < 1e-9);
        });
    }

    #[test]
    fn a_committed_inner_feature_is_undone_with_its_parent() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            let before = topology(&ctx, body);
            ctx.start_feature(id(&["outer"]), None).unwrap();
            ctx.start_feature(id(&["outer", "inner"]), None).unwrap();
            let made = drilled_box(&ctx, &["outer", "inner", "drill"]);
            assert_eq!(
                ctx.snapshot_count(),
                0,
                "nothing older than the inner feature changed"
            );
            assert!(ctx.end_feature(&id(&["outer", "inner"])));
            assert_eq!(ctx.body_ids(), [body, made]);
            assert!(ctx.abort_feature(&id(&["outer"])));
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(topology(&ctx, body), before);
        });
    }

    #[test]
    fn ending_a_feature_closes_the_ones_opened_inside_it() {
        with_kernel(|| {
            let ctx = context();
            ctx.start_feature(id(&["outer"]), None).unwrap();
            ctx.start_feature(id(&["outer", "a"]), None).unwrap();
            ctx.start_feature(id(&["outer", "a", "b"]), None).unwrap();
            assert_eq!(
                ctx.open_features(),
                [
                    id(&["outer"]),
                    id(&["outer", "a"]),
                    id(&["outer", "a", "b"])
                ]
            );
            assert!(ctx.end_feature(&id(&["outer", "a"])));
            assert_eq!(ctx.open_features(), [id(&["outer"])]);
            // Ending or aborting a feature that is not open changes nothing.
            assert!(!ctx.end_feature(&id(&["outer", "a"])));
            assert!(!ctx.abort_feature(&id(&["nowhere"])));
            assert_eq!(ctx.open_features(), [id(&["outer"])]);
            assert_eq!(ctx.abort_all(), 1);
            assert!(ctx.open_features().is_empty());
        });
    }

    #[test]
    fn a_feature_cannot_be_opened_twice() {
        with_kernel(|| {
            let ctx = context();
            ctx.start_feature(id(&["f"]), None).unwrap();
            let error = ctx.start_feature(id(&["f"]), None).unwrap_err();
            assert!(
                error.message.contains("`f` is already being built"),
                "{error}"
            );
            ctx.start_feature(id(&["f", "sub"]), None).unwrap();
        });
    }

    #[test]
    fn a_boolean_is_undone_with_its_feature() {
        with_kernel(|| {
            let ctx = context();
            let (target, tool) = (add(&ctx, &["box"], box_()), add(&ctx, &["drill"], drill()));
            let (before_target, before_tool) = (topology(&ctx, target), topology(&ctx, tool));
            let drill_faces = ctx.entities_created_by(&id(&["drill"]), EntityKind::Face);
            assert_eq!(drill_faces.len(), 3);

            ctx.start_feature(id(&["f"]), None).unwrap();
            ctx.boolean(target, tool, Boolean::Difference, &id(&["f", "cut"]))
                .unwrap();
            assert_eq!(ctx.body_ids(), [target]);
            assert!((ctx.volume(target, 1e-7).unwrap() - VOLUME).abs() / VOLUME < 1e-7);
            // The hole's face came from the drill: it keeps its tag and its
            // creator, and is now part of the target. The drill's two discs
            // are gone.
            let kept = ctx.entities_created_by(&id(&["drill"]), EntityKind::Face);
            assert_eq!(kept.len(), 1);
            assert_eq!(kept[0].0, target);
            assert_eq!(
                ctx.entities_created_by(&id(&["f", "cut"]), EntityKind::Face),
                []
            );
            assert_eq!(
                ctx.topology(target).unwrap().counts().to_string(),
                "7F/14E/8V"
            );

            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [target, tool]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, tool), before_tool);
            assert!((ctx.volume(target, 1e-7).unwrap() - 1000.0).abs() < 1e-6);
            assert_eq!(
                ctx.entities_created_by(&id(&["drill"]), EntityKind::Face)
                    .len(),
                3
            );
            assert_eq!(
                ctx.entities_created_by(&id(&["f", "cut"]), EntityKind::Face),
                []
            );
        });
    }

    /// A body nowhere near [`box_`], so that the two share no space.
    fn far_box() -> NewBody {
        NewBody::Brep(SmBrep::box_solid([100.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap())
    }

    #[test]
    fn a_failed_boolean_inside_a_feature_leaves_both_bodies_as_they_were() {
        with_kernel(|| {
            let ctx = context();
            let (target, tool) = (add(&ctx, &["box"], box_()), add(&ctx, &["far"], far_box()));
            let (before_target, before_tool) = (topology(&ctx, target), topology(&ctx, tool));
            ctx.start_feature(id(&["f"]), None).unwrap();
            // The bodies do not meet, so SMLib finds nothing they share and
            // leaves no body behind. That is no result to keep.
            let error = ctx
                .boolean(target, tool, Boolean::Intersection, &id(&["f", "cut"]))
                .unwrap_err();
            assert_eq!(
                error.message,
                "the boolean operation left nothing of the body"
            );
            // Both bodies are as they were, and the feature still holds a
            // copy of each to undo its work with.
            assert_eq!(ctx.body_ids(), [target, tool]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, tool), before_tool);
            assert_eq!(ctx.snapshot_count(), 2);
            assert_eq!(
                ctx.entities_created_by(&id(&["f", "cut"]), EntityKind::Face),
                []
            );
            // The feature ends, having changed nothing.
            assert!(ctx.end_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [target, tool]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, tool), before_tool);
            assert_eq!(ctx.snapshot_count(), 0);
        });
    }

    #[test]
    fn a_failed_boolean_keeps_what_its_feature_did_before() {
        with_kernel(|| {
            let ctx = context();
            let (target, drill, far) = (
                add(&ctx, &["box"], box_()),
                add(&ctx, &["drill"], drill()),
                add(&ctx, &["far"], far_box()),
            );
            let (before_target, before_drill, before_far) = (
                topology(&ctx, target),
                topology(&ctx, drill),
                topology(&ctx, far),
            );
            ctx.start_feature(id(&["f"]), None).unwrap();
            ctx.boolean(target, drill, Boolean::Difference, &id(&["f", "hole"]))
                .unwrap();
            assert_eq!(ctx.body_ids(), [target, far]);
            let holed = topology(&ctx, target);
            assert_eq!(holed.faces.len(), 7);

            // FeatureScript can catch the failure and go on building. The
            // hole was cut before, so it stays; only the failed operation
            // comes off.
            ctx.boolean(target, far, Boolean::Intersection, &id(&["f", "cut"]))
                .unwrap_err();
            assert_eq!(ctx.body_ids(), [target, far]);
            assert_eq!(topology(&ctx, target), holed);
            assert!((ctx.volume(target, 1e-7).unwrap() - VOLUME).abs() / VOLUME < 1e-7);
            // The target, the drill and the far box, each as the feature
            // opened. The target's is still the target before the hole, so
            // undoing the feature takes the hole off too, and brings the
            // drill back.
            assert_eq!(ctx.snapshot_count(), 3);

            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [target, drill, far]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, drill), before_drill);
            assert_eq!(topology(&ctx, far), before_far);
            assert_eq!(
                ctx.entities_created_by(&id(&["f", "hole"]), EntityKind::Face),
                []
            );
            assert_eq!(
                ctx.entities_created_by(&id(&["drill"]), EntityKind::Face)
                    .len(),
                3
            );
        });
    }

    #[test]
    fn a_failed_boolean_outside_any_feature_leaves_both_bodies_as_they_were() {
        with_kernel(|| {
            let ctx = context();
            let (target, tool) = (add(&ctx, &["box"], box_()), add(&ctx, &["far"], far_box()));
            let (before_target, before_tool) = (topology(&ctx, target), topology(&ctx, tool));
            ctx.boolean(target, tool, Boolean::Intersection, &id(&["cut"]))
                .unwrap_err();
            assert_eq!(ctx.body_ids(), [target, tool]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, tool), before_tool);
            assert_eq!(ctx.snapshot_count(), 0);
            assert_eq!(ctx.entities_created_by(&id(&["cut"]), EntityKind::Face), []);
            // Both still take part in what comes next.
            let drill = add(&ctx, &["drill"], drill());
            ctx.boolean(target, drill, Boolean::Difference, &id(&["hole"]))
                .unwrap();
            assert!((ctx.volume(target, 1e-7).unwrap() - VOLUME).abs() / VOLUME < 1e-7);
            assert_eq!(topology(&ctx, tool), before_tool);
        });
    }

    #[test]
    fn a_boolean_that_cuts_the_whole_body_away_leaves_it_be() {
        with_kernel(|| {
            let ctx = context();
            let big =
                NewBody::Brep(SmBrep::box_solid([-1.0, -1.0, -1.0], 12.0, 12.0, 12.0).unwrap());
            let (target, tool) = (add(&ctx, &["small"], box_()), add(&ctx, &["big"], big));
            let (before_target, before_tool) = (topology(&ctx, target), topology(&ctx, tool));
            // Taking a box out of the box around it leaves nothing.
            let error = ctx
                .boolean(target, tool, Boolean::Difference, &id(&["cut"]))
                .unwrap_err();
            assert!(!error.message.is_empty());
            assert_eq!(ctx.body_ids(), [target, tool]);
            assert_eq!(topology(&ctx, target), before_target);
            assert_eq!(topology(&ctx, tool), before_tool);
            assert!((ctx.volume(target, 1e-7).unwrap() - 1000.0).abs() < 1e-6);
        });
    }

    #[test]
    fn an_edit_that_fails_leaves_the_body_as_it_was() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            let (before, before_box) = (topology(&ctx, body), ctx.bounding_box(body));
            ctx.start_feature(id(&["f"]), None).unwrap();
            // SMLib has moved the body by the time `edit` fails.
            let error = ctx
                .edit_body(body, &id(&["f", "move"]), |brep| {
                    brep.transform_4x4(&translate_x(5.0))?;
                    Err::<(), _>(invalid("moved, and then failed"))
                })
                .unwrap_err();
            assert_eq!(error.message, "moved, and then failed");
            assert_eq!(topology(&ctx, body), before);
            assert_eq!(ctx.bounding_box(body), before_box);
            assert_eq!(ctx.snapshot_count(), 1);

            // The feature goes on to move it for good, and undoing the
            // feature still puts it back where it started.
            move_x(&ctx, body, &["f", "move"], 5.0);
            assert_ne!(ctx.bounding_box(body), before_box);
            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.bounding_box(body), before_box);
            assert_eq!(topology(&ctx, body), before);
        });
    }

    #[test]
    fn a_boolean_outside_any_feature_just_happens() {
        with_kernel(|| {
            let ctx = context();
            let body = drilled_box(&ctx, &["cut"]);
            assert_eq!(ctx.body_ids(), [body]);
            assert!((ctx.volume(body, 1e-7).unwrap() - VOLUME).abs() / VOLUME < 1e-7);
            assert_eq!(ctx.abort_all(), 0);
            assert!((ctx.volume(body, 1e-7).unwrap() - VOLUME).abs() / VOLUME < 1e-7);
        });
    }

    #[test]
    fn a_split_entity_is_renamed_and_its_split_undone() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            // The box's top face is the second one SMLib lists.
            let top = EntityTag::new(2);
            assert_eq!(ctx.creation(top).unwrap().created_by, [id(&["box"])]);

            // A wall along the middle of the top face splits the face in
            // two. Where the wall rests on the box, its bottom face is cut
            // back to two strips. SMLib puts a split face's tag on every
            // piece.
            ctx.start_feature(id(&["f"]), None).unwrap();
            let wall = add(
                &ctx,
                &["f", "wall"],
                NewBody::Brep(SmBrep::box_solid([4.0, -1.0, 10.0], 2.0, 12.0, 3.0).unwrap()),
            );
            ctx.boolean(body, wall, Boolean::Union, &id(&["f", "union"]))
                .unwrap();
            assert_eq!(
                face_tags(&ctx, body)
                    .iter()
                    .filter(|&&tag| tag == Some(2))
                    .count(),
                1
            );
            assert_eq!(ctx.topology(body).unwrap().counts().faces, 14);

            // Seven faces are the box's, seven the wall's. A face the union
            // only trimmed keeps its creator.
            let (by_box, by_wall) = (
                ctx.entities_created_by(&id(&["box"]), EntityKind::Face),
                ctx.entities_created_by(&id(&["f", "wall"]), EntityKind::Face),
            );
            assert_eq!(by_box.len(), 7);
            assert_eq!(by_wall.len(), 7);
            // The union is a creator of exactly what it split: each piece,
            // and the originals it split them from.
            let union = id(&["f", "union"]);
            let by_union = ctx.entities_created_by(&union, EntityKind::Face);
            assert_eq!(by_union.len(), 4);
            let pieces: Vec<EntityTag> = by_union
                .iter()
                .filter_map(|&(_, tag)| match ctx.creation(tag).unwrap().origin {
                    SplitFrom(original) => Some(original),
                    _ => None,
                })
                .collect();
            assert_eq!(pieces.len(), 2);
            assert!(pieces.contains(&top));
            for (_, tag) in &by_union {
                let record = ctx.creation(*tag).unwrap();
                assert_eq!(record.created_by.last(), Some(&union));
                assert_eq!(record.created_by.len(), 2);
                let original = ctx.creation(*tag).unwrap().origin;
                if let SplitFrom(original) = original {
                    assert_eq!(
                        ctx.creation(original).unwrap().created_by,
                        record.created_by
                    );
                }
            }

            assert!(ctx.abort_feature(&id(&["f"])));
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(ctx.creation(top).unwrap().created_by, [id(&["box"])]);
            assert_eq!(ctx.entities_created_by(&union, EntityKind::Face), []);
            assert_eq!(
                ctx.entities_created_by(&id(&["f", "wall"]), EntityKind::Face),
                []
            );
            assert_eq!(
                face_tags(&ctx, body),
                [Some(1), Some(2), Some(3), Some(4), Some(5), Some(6)]
            );
        });
    }

    #[test]
    fn a_version_holdback_lasts_while_the_feature_is_open() {
        with_kernel(|| {
            let ctx = context();
            assert_eq!(ctx.version(), 2960.0);
            ctx.start_feature(id(&["old"]), Some(1000.0)).unwrap();
            assert_eq!(ctx.version(), 1000.0);
            ctx.start_feature(id(&["old", "older"]), Some(740.0))
                .unwrap();
            assert_eq!(ctx.version(), 740.0);
            ctx.start_feature(id(&["old", "newer"]), Some(2000.0))
                .unwrap();
            assert_eq!(ctx.version(), 740.0);
            ctx.abort_feature(&id(&["old", "older"]));
            assert_eq!(ctx.version(), 1000.0);
            ctx.end_feature(&id(&["old"]));
            assert_eq!(ctx.version(), 2960.0);
            // A clamp is not undone with a feature.
            ctx.start_feature(id(&["f"]), None).unwrap();
            ctx.lower_version(1500.0);
            ctx.end_feature(&id(&["f"]));
            assert_eq!(ctx.version(), 1500.0);
            ctx.lower_version(2960.0);
            assert_eq!(ctx.version(), 1500.0, "a clamp only ever lowers");
        });
    }

    #[test]
    fn what_a_feature_recorded_about_itself_survives_an_abort() {
        with_kernel(|| {
            let ctx = context();
            ctx.start_feature(id(&["second"]), None).unwrap();
            ctx.start_feature(id(&["first"]), None).unwrap();
            assert_eq!(ctx.start_order(&id(&["second"])), Some(0));
            assert_eq!(ctx.start_order(&id(&["first"])), Some(1));
            assert_eq!(ctx.start_order(&id(&["never"])), None);
            let status = ctx
                .feature(&id(&["first"]))
                .unwrap()
                .status_value(Value::from("OK"));
            assert_eq!(
                status.get(&Value::from("statusType")),
                Some(Value::from("OK"))
            );
            assert_eq!(status.as_map().unwrap().len(), 1);

            let error = Value::str("REGEN_ERROR");
            ctx.set_status(&id(&["first"]), {
                let mut status = Map::new();
                fs_interp::value::map_insert(
                    &mut status,
                    Value::from("statusType"),
                    Value::str("ERROR"),
                );
                fs_interp::value::map_insert(&mut status, Value::from("statusEnum"), error.clone());
                fs_interp::value::map_insert(
                    &mut status,
                    Value::from("faultyParameters"),
                    Value::array(vec![Value::str("radius")]),
                );
                Value::map(status)
            });
            ctx.set_computed_parameter(&id(&["first"]), "radius".into(), Value::from(2.0));
            ctx.abort_feature(&id(&["first"]));
            let record = ctx.feature(&id(&["first"])).unwrap();
            let status = record.status();
            assert_eq!(status.status_type, StatusType::Error);
            assert_eq!(status.error, Some(error));
            assert_eq!(status.faulty_parameters, ["radius"]);
            assert_eq!(record.computed_parameters["radius"].as_number(), Some(2.0));
            assert_eq!(ctx.start_order(&id(&["first"])), Some(1));
            assert_eq!(ctx.feature_ids(), [id(&["first"]), id(&["second"])]);
            // Starting the feature again starts it with a clean record.
            ctx.start_feature(id(&["first"]), None).unwrap();
            assert_eq!(
                ctx.feature(&id(&["first"])).unwrap(),
                FeatureRecord::default()
            );
        });
    }

    #[test]
    fn a_status_is_read_from_the_enum_member_or_its_name() {
        use fs_interp::value::{EnumDef, EnumValue};

        let status_type = EnumDef {
            name: "StatusType".into(),
            members: vec!["OK".into(), "ERROR".into(), "WARNING".into(), "INFO".into()],
            module: "onshape/std/error.fs".into(),
        };
        let status_type = Rc::new(status_type);
        let member = |name: &str| {
            let index = status_type.members.iter().position(|m| m == name).unwrap();
            Value::Enum(EnumValue {
                def: status_type.clone(),
                index,
            })
        };
        for name in ["OK", "ERROR", "WARNING", "INFO"] {
            let expected = match name {
                "OK" => StatusType::Ok,
                "ERROR" => StatusType::Error,
                "WARNING" => StatusType::Warning,
                _ => StatusType::Info,
            };
            for value in [member(name), Value::from(name)] {
                let mut map = Map::new();
                fs_interp::value::map_insert(&mut map, Value::from("statusType"), value);
                assert_eq!(
                    FeatureStatus::of(&Value::map(map)).status_type,
                    expected,
                    "{name}"
                );
            }
        }
    }

    #[test]
    fn a_body_that_is_not_there_is_an_error_and_not_a_crash() {
        with_kernel(|| {
            let ctx = context();
            let body = add(&ctx, &["box"], box_());
            let missing = BodyId::from_u64(99);
            let joined = |target, tool| {
                ctx.boolean(target, tool, Boolean::Union, &id(&["join"]))
                    .is_err()
            };
            assert!(joined(body, missing));
            assert!(joined(missing, body));
            assert!(joined(body, body));
            assert!(ctx
                .edit_body(missing, &id(&["move"]), |brep| {
                    brep.transform_4x4(&translate_x(1.0))
                })
                .is_err());
            assert!(!ctx.remove_body(missing));
            assert_eq!(ctx.body_ids(), [body]);
            assert_eq!(ctx.snapshot_count(), 0);
            assert!(!ctx.end_feature(&id(&["nowhere"])));
            assert!(!ctx.abort_feature(&id(&["nowhere"])));

            // A point body is no body for SMLib to work on. It stays.
            let point = add(&ctx, &["point"], NewBody::Point { position: [0.0; 3] });
            assert!(joined(body, point));
            assert!(joined(point, body));
            assert!(ctx
                .edit_body(point, &id(&["move"]), |brep| {
                    brep.transform_4x4(&translate_x(1.0))
                })
                .is_err());
            assert_eq!(ctx.body_ids(), [body, point]);
            assert_eq!(ctx.point_position(point), Some([0.0; 3]));
        });
    }

    #[test]
    fn a_tube_is_four_faces_four_edges_and_no_vertex() {
        with_kernel(|| {
            let ctx = context();
            let (outer, inner) = (
                add(
                    &ctx,
                    &["outer"],
                    NewBody::Brep(SmBrep::cylinder([0.0, 0.0, 0.0], 2.0, 10.0).unwrap()),
                ),
                add(
                    &ctx,
                    &["inner"],
                    NewBody::Brep(SmBrep::cylinder([0.0, 0.0, -1.0], 1.0, 12.0).unwrap()),
                ),
            );
            ctx.boolean(outer, inner, Boolean::Difference, &id(&["tube"]))
                .unwrap();
            // Each cylinder keeps its seam; the four circles lose their seam
            // vertices.
            let view = ctx.topology(outer).unwrap();
            assert_eq!(view.raw_counts().to_string(), "4F/6E/4V");
            assert_eq!(view.counts().to_string(), "4F/4E/0V");
            assert!(view.edges().iter().all(|edge| edge.closed));
            assert_eq!(
                ctx.entities_created_by(&id(&["tube"]), EntityKind::Edge)
                    .len(),
                2
            );
        });
    }

    #[test]
    fn two_united_spheres_are_two_faces_and_one_edge() {
        with_kernel(|| {
            let ctx = context();
            let (first, second) = (
                add(
                    &ctx,
                    &["first"],
                    NewBody::Brep(SmBrep::sphere([0.0, 0.0, 0.0], 2.0).unwrap()),
                ),
                add(
                    &ctx,
                    &["second"],
                    NewBody::Brep(SmBrep::sphere([1.0, 0.0, 0.0], 2.0).unwrap()),
                ),
            );
            ctx.boolean(first, second, Boolean::Union, &id(&["union"]))
                .unwrap();
            // The circle where the spheres meet is one edge to FeatureScript,
            // though SMLib cut it in three.
            let view = ctx.topology(first).unwrap();
            assert_eq!(view.raw_counts().to_string(), "2F/6E/7V");
            assert_eq!(view.counts().to_string(), "2F/1E/0V");
            assert_eq!(view.edges().len(), 1);
            assert!(view.edges()[0].closed);
            assert_eq!(view.edges()[0].raw.len(), 3);
            assert_eq!(ctx.body_kind(first), Some(BodyKind::Solid));
        });
    }
}
