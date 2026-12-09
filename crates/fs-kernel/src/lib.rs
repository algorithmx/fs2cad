//! `fs-kernel` — the headless Part Studio runtime behind the FeatureScript
//! standard library.
//!
//! The standard library bottoms out in `@builtin` calls; [`CadKernel`]
//! answers them on SMLib. A `Context` is a [`CadContext`], which holds the
//! bodies ([`context`]), the names of what is in them ([`naming`]) and, per
//! body, the topology as FeatureScript sees it ([`topology`]).
//!
//! ```no_run
//! use fs_interp::{DirLoader, Interp};
//! use fs_kernel::CadKernel;
//!
//! // The standard library next to the workspace; this path is from this
//! // crate's directory. `tests/m0_3_gate.rs` runs this, and more.
//! let std = DirLoader { root: "../../../onshape-std-library-mirror".into() };
//! let mut interp = Interp::new(Box::new(CadKernel::new()), Box::new(std));
//! let defaults = interp.load_module("onshape/std/defaultFeatures.fs").unwrap();
//! let context = interp.eval_in(&defaults, "newContextWithDefaults()").unwrap();
//! let context = context.as_native::<fs_kernel::CadContext>().unwrap();
//! assert_eq!(context.body_ids().len(), 4);
//! ```
//!
//! A builtin this kernel does not implement is left to the interpreter
//! (`BuiltinResult::NotHandled`), which raises `Unimplemented`: an error
//! `try` cannot swallow. It is counted in [`CadKernel::unhandled`].

pub mod attrs;
pub mod context;
pub mod errors;
mod eval;
pub mod naming;
mod num;
mod ops;
pub mod patterns;
pub mod query;
pub mod sketch;
pub mod stubs;
pub mod topology;

pub use context::{
    BodyId, BodyKind, BodyOptions, Boolean, CadContext, DiagnosticReport, EntityRef, FaceMeasures,
    FeatureDiagnostics, FeatureRecord, FeatureStatus, NewBody, PlaneFrame, Region,
    ResolvedErrorEntity, SketchOrigin, StatusType,
};
pub use naming::{
    CreationIndex, CreationOrigin, CreationRecord, EntityKind, EntityTag, Id, TagAllocator,
    TransientId,
};
pub use topology::{LogicalEntity, LogicalTopologyView, RawEntity, TopologyCounts};

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;

use fs_interp::kernel::{BuiltinResult, Host, Kernel};
use fs_interp::value::{map_insert, EnumValue, Map, Value};
use fs_interp::version::{is_at_version_or_later, member_version, version_number};
use fs_interp::EvalResult;
use smlib::{SmBrep, SmError};

use crate::naming::id_of;
use crate::query::Resolver;
use crate::stubs::Answer;

/// The standard library version a context is made at when `@newContext` is
/// not given one: std 2960.
pub const STD_VERSION: f64 = 2960.0;

/// The side of a construction plane whose `width` or `height` is not given.
/// The standard library is asked for `PLANE_SIZE_BOUNDS`; this is what it
/// says for a metre (`valueBounds.fs`), for when it is not loaded.
const DEFAULT_PLANE_SIZE: f64 = 0.15;

/// Answers the standard library's `@builtin` calls on SMLib.
///
/// Like SMLib, a kernel belongs to one thread: a context's bodies are SMLib
/// objects, which do not cross threads.
pub struct CadKernel {
    /// Numbers the contexts.
    next_context: Cell<u64>,
    /// Version of a context `@newContext` makes without one.
    pub default_version: f64,
    /// Builtins this kernel was asked for and does not implement, with how
    /// often.
    pub unhandled: RefCell<BTreeMap<String, u64>>,
    /// Stubs ([`stubs`]) an answer rested on, with how often each was used.
    stubs_used: RefCell<BTreeMap<String, u64>>,
    /// Messages logged by `@report`, in call order.
    reports: RefCell<Vec<DiagnosticReport>>,
    /// Monotonic clocks started by `@startTimer`, by their std timer name.
    timers: RefCell<BTreeMap<String, std::time::Instant>>,
}

impl Default for CadKernel {
    fn default() -> Self {
        CadKernel {
            next_context: Cell::new(0),
            default_version: STD_VERSION,
            unhandled: RefCell::new(BTreeMap::new()),
            stubs_used: RefCell::new(BTreeMap::new()),
            reports: RefCell::new(Vec::new()),
            timers: RefCell::new(BTreeMap::new()),
        }
    }
}

impl CadKernel {
    pub fn new() -> Self {
        Self::default()
    }

    /// A context, as `@newContext` makes one.
    pub fn new_context(&self, version: f64) -> CadContext {
        self.next_context
            .set(self.next_context.get().saturating_add(1));
        CadContext::new(self.next_context.get(), version)
    }

    /// The builtins this kernel was asked for and does not implement.
    pub fn unhandled(&self) -> Vec<(String, u64)> {
        self.unhandled
            .borrow()
            .iter()
            .map(|(name, n)| (name.clone(), *n))
            .collect()
    }

    /// The stubs an answer rested on, with how often each was used. A build
    /// whose result depends on one is a build to say so of.
    pub fn stubs_used(&self) -> Vec<(String, u64)> {
        self.stubs_used
            .borrow()
            .iter()
            .map(|(name, n)| (name.clone(), *n))
            .collect()
    }

    /// Messages logged by `@report`, in deterministic call order.
    pub fn reports(&self) -> Vec<DiagnosticReport> {
        self.reports.borrow().clone()
    }

    /// Every feature's diagnostics, accounting for stubs used to resolve them.
    pub fn feature_diagnostics(
        &self,
        context: &CadContext,
    ) -> Result<Vec<FeatureDiagnostics>, fs_interp::Error> {
        let diagnostics = context.feature_diagnostics()?;
        for diagnostic in &diagnostics {
            for stub in &diagnostic.error_entity_stubs {
                self.note_stub(stub);
            }
        }
        Ok(diagnostics)
    }

    fn report(&self, args: &[Value]) -> BuiltinResult {
        let Some(message) = args.first().and_then(Value::as_str) else {
            return BuiltinResult::Error("@report expects a message string".into());
        };
        let mut reports = self.reports.borrow_mut();
        let sequence = u64::try_from(reports.len()).unwrap_or(u64::MAX);
        reports.push(DiagnosticReport {
            sequence,
            message: message.to_string(),
        });
        BuiltinResult::Value(Value::Undefined)
    }

    fn start_timer(&self, args: &[Value]) -> BuiltinResult {
        let name = match args.first() {
            Some(name) => match name.as_str() {
                Some(name) => name.to_string(),
                None => return BuiltinResult::Error("@startTimer expects a string".into()),
            },
            None => String::new(),
        };
        self.timers
            .borrow_mut()
            .insert(name, std::time::Instant::now());
        BuiltinResult::Value(Value::Undefined)
    }

    /// Elapsed time on a timer started by `@startTimer`.
    pub fn timer_elapsed(&self, name: &str) -> Option<std::time::Duration> {
        self.timers.borrow().get(name).map(|start| start.elapsed())
    }

    /// Run a query resolver over `context`. Each stub its answer rests on is
    /// counted in [`CadKernel::stubs_used`].
    pub(crate) fn with_resolver<T>(
        &self,
        context: &CadContext,
        run: impl FnOnce(&mut Resolver<'_>) -> T,
    ) -> T {
        let used: RefCell<Vec<&'static str>> = RefCell::new(Vec::new());
        let outcome = run(&mut Resolver::new(context, &mut |stub| {
            used.borrow_mut().push(stub)
        }));
        for stub in used.borrow().iter() {
            self.note_stub(stub);
        }
        outcome
    }

    fn note_stub(&self, name: &str) {
        let mut used = self.stubs_used.borrow_mut();
        let count = used.entry(name.to_string()).or_default();
        *count = count.saturating_add(1);
    }

    /// The answer of a builtin that is registered as a stub
    /// ([`stubs`]), counted as used. `None` where `name` is no stub.
    fn stubbed(&self, name: &str) -> Option<BuiltinResult> {
        let stub = stubs::builtin(name)?;
        self.note_stub(stub.name);
        Some(match stub.answer {
            Answer::Nothing => BuiltinResult::Value(Value::Undefined),
            Answer::No => BuiltinResult::Value(Value::Bool(false)),
            Answer::EmptyArray => BuiltinResult::Value(Value::array(Vec::new())),
            Answer::EmptyMap => BuiltinResult::Value(Value::empty_map()),
            // Those are answers to queries, which the resolver gives: no
            // builtin stub carries one, so this arm is dead until one is
            // registered — it would then answer nothing here, and a builtin
            // stub like that must be given its answer instead.
            Answer::Absent | Answer::Pass | Answer::IdentityTransform => BuiltinResult::NotHandled,
        })
    }

    /// `@transientIdToString(transientId)`: the id as a string to show. The
    /// transient ids this kernel makes are strings by construction (ADR-015).
    fn transient_id_to_string(args: &[Value]) -> BuiltinResult {
        match args.first().and_then(Value::as_str) {
            Some(id) => BuiltinResult::Value(Value::from(id)),
            None => BuiltinResult::Error("expects a transient id, a string".into()),
        }
    }

    /// Roll back every open feature of a context, innermost first. For a
    /// build that stopped on an error the standard library could not catch,
    /// and so never reached `@abortFeature`.
    pub fn abort_open_features(&self, context: &CadContext) -> usize {
        context.abort_all()
    }

    /// The version as the member of `FeatureScriptVersionNumber`: what
    /// `@getCurrentVersion` returns, and what the standard library compares.
    fn version_value(&self, host: &mut dyn Host, version: f64) -> EvalResult<Value> {
        if let Value::EnumType(def) = host.global("FeatureScriptVersionNumber")?.untagged() {
            if let Some(index) = def
                .members
                .iter()
                .position(|member| member_version(member) == Some(version))
            {
                return Ok(Value::Enum(EnumValue {
                    def: def.clone(),
                    index,
                }));
            }
        }
        Ok(Value::Number(version))
    }

    /// `@startFeature`, `@endFeature` and `@abortFeature`.
    fn feature(&self, name: &str, args: &[Value]) -> BuiltinResult {
        let Some(context) = context_arg(args) else {
            return BuiltinResult::Error("expects a Context".into());
        };
        let Some(id) = id_arg(args, 1) else {
            return BuiltinResult::Error("expects an Id, an array of strings".into());
        };
        match name {
            "@startFeature" => {
                // `definition.asVersion` holds the context back to an older
                // standard library version while the feature is open.
                let as_version = args
                    .get(2)
                    .and_then(|definition| definition.get(&Value::from("asVersion")))
                    .and_then(|v| version_number(&v));
                match context.start_feature(id, as_version) {
                    Ok(()) => BuiltinResult::Value(Value::empty_map()),
                    Err(error) => BuiltinResult::Error(error.to_string()),
                }
            }
            // The standard library's `endFeature` sends a feature with an
            // error to `@abortFeature`; a caller of the builtin may not.
            "@endFeature" => {
                if context
                    .feature(&id)
                    .is_some_and(|record| record.has_error())
                {
                    context.abort_feature(&id);
                } else {
                    context.end_feature(&id);
                }
                BuiltinResult::Value(Value::Undefined)
            }
            _ => {
                context.abort_feature(&id);
                BuiltinResult::Value(Value::Undefined)
            }
        }
    }

    /// What the standard library records about a feature: its status, the
    /// entities to show with an error, and its parameters.
    fn feature_record(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        let Some(context) = context_arg(args) else {
            return BuiltinResult::Error("expects a Context".into());
        };
        let Some(id) = id_arg(args, 1) else {
            return BuiltinResult::Error("expects an Id, an array of strings".into());
        };
        let definition = args.get(2);
        let member = |key: &str| definition.and_then(|value| value.get(&Value::from(key)));
        match name {
            "@clearFeatureStatus" => {
                self.note_stub("@clearFeatureStatus");
                let with_display_data = member("withDisplayData")
                    .and_then(|value| value.as_bool())
                    .unwrap_or(true);
                context.clear_feature_status(&id, with_display_data);
                BuiltinResult::Value(Value::Undefined)
            }
            "@functionGetFeatureStatus" => {
                let record = context.feature(&id).unwrap_or_default();
                let name = match record.status().status_type {
                    StatusType::Ok => "OK",
                    StatusType::Error => "ERROR",
                    StatusType::Warning => "WARNING",
                    StatusType::Info => "INFO",
                };
                // A member of the standard library's own `StatusType`, so that
                // `is StatusType` holds for it. Without that enum, its name.
                let status_type = host
                    .enum_member("StatusType", name)
                    .unwrap_or_else(|_| Value::from(name));
                BuiltinResult::Value(record.status_value(status_type))
            }
            "@functionReportFeatureStatus" => match definition.filter(|v| v.as_map().is_some()) {
                Some(status) => {
                    context.set_status(&id, status.clone());
                    BuiltinResult::Value(Value::Undefined)
                }
                None => BuiltinResult::Error("expects a FeatureStatus, a map".into()),
            },
            "@setErrorEntities" => {
                // `processError` passes the error, `setErrorEntities` a
                // definition; the query is under `entities` in both.
                if let Some(entities) = member("entities") {
                    context.set_error_entities(&id, entities);
                }
                BuiltinResult::Value(Value::Undefined)
            }
            "@setFeatureComputedParameter" => {
                let name = member("name").and_then(|v| v.as_str().map(str::to_string));
                match (name, member("value")) {
                    (Some(name), Some(value)) => {
                        context.set_computed_parameter(&id, name, value);
                        BuiltinResult::Value(Value::Undefined)
                    }
                    _ => BuiltinResult::Error("expects a map with a `name` and a `value`".into()),
                }
            }
            // `{ (parameterId) : query }`: the queries a feature's
            // parameters hold, for the build report.
            "@recordQuery" => {
                if let Some(queries) = definition.and_then(Value::as_map) {
                    for (name, query) in queries.iter() {
                        if let Some(name) = name.as_str() {
                            context.record_query(&id, name.to_string(), query.clone());
                        }
                    }
                }
                BuiltinResult::Value(Value::Undefined)
            }
            // Cannot be: `builtin` sends only the names above here.
            _ => BuiltinResult::NotHandled,
        }
    }

    /// `@opPoint`, `@opPlane` and `@opSphere`.
    fn operation(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        let Some(context) = context_arg(args) else {
            return BuiltinResult::Error("expects a Context".into());
        };
        let Some(id) = id_arg(args, 1) else {
            return BuiltinResult::Error("expects an Id, an array of strings".into());
        };
        let Some(definition) = args.get(2).filter(|value| value.as_map().is_some()) else {
            return BuiltinResult::Error("expects a definition, a map".into());
        };
        let member = |key: &str| definition.get(&Value::from(key));
        // An error is catchable by `defineFeature`, which records its enum
        // and rolls the feature back.
        let added = |body: Result<_, SmError>, op, host: &mut dyn Host| match body {
            Ok(_) => BuiltinResult::Value(Value::Undefined),
            Err(error) => {
                let error = errors::map_sm_error(op, &error);
                errors::throw_regen_error(&error, host)
            }
        };
        match name {
            "@opPoint" => {
                let point = member("point").and_then(|v| length_vector_m(&v));
                let Some(point) = point else {
                    return BuiltinResult::Error("`point` must be a 3D vector of lengths".into());
                };
                added(
                    context.add_body(id, None, NewBody::Point { position: point }),
                    errors::OpKind::Point,
                    host,
                )
            }
            "@opSphere" => {
                let (center, radius) = (
                    member("center").and_then(|v| length_vector_m(&v)),
                    member("radius").and_then(|v| length_m(&v)),
                );
                let (Some(center), Some(radius)) = (center, radius) else {
                    return BuiltinResult::Error(
                        "`center` must be a 3D vector of lengths and `radius` a length".into(),
                    );
                };
                if radius.is_nan() || radius <= 0.0 {
                    return BuiltinResult::Error("`radius` must be a positive length".into());
                }
                let body = SmBrep::sphere(center, radius)
                    .and_then(|brep| context.add_body(id, None, NewBody::Brep(brep)));
                added(body, errors::OpKind::Sphere, host)
            }
            "@opPlane" => {
                let plane = member("plane").and_then(|v| plane_frame(&v));
                let Some(plane) = plane else {
                    return BuiltinResult::Error("`plane` must be a Plane".into());
                };
                let size = |key: &str| member(key).and_then(|v| length_m(&v));
                let default = default_plane_size(host);
                let (width, height) = (
                    size("width").unwrap_or(default),
                    size("height").unwrap_or(default),
                );
                if width.is_nan() || height.is_nan() || width <= 0.0 || height <= 0.0 {
                    return BuiltinResult::Error(
                        "`width` and `height` must be positive lengths".into(),
                    );
                }
                // A construction object, as the Origin planes are: there to
                // build on, not part of the model.
                let options = BodyOptions {
                    plane: Some(plane),
                    construction: true,
                    ..BodyOptions::default()
                };
                let body = plane_sheet(plane, width, height)
                    .and_then(|body| context.add_body_with(id, options, NewBody::Brep(body)));
                added(body, errors::OpKind::Plane, host)
            }
            // Cannot be: `builtin` sends only the names above here.
            _ => BuiltinResult::NotHandled,
        }
    }
}

impl Kernel for CadKernel {
    /// With `FS_KERNEL_TRACE` set in the environment, every builtin the
    /// standard library reaches, and what came of it, goes to stderr.
    fn builtin(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        let answer = self.answer(name, args, host);
        if std::env::var_os("FS_KERNEL_TRACE").is_some() {
            // An operation's definition goes with it: what the standard
            // library asked for, beyond its name.
            let definition = args
                .get(2)
                .filter(|_| name.starts_with("@op"))
                .map(|definition| format!(" {definition}"))
                .unwrap_or_default();
            eprintln!("fs-kernel: {name}{definition} -> {}", said(&answer));
        }
        answer
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl CadKernel {
    /// What the standard library is answered for one builtin call.
    fn answer(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        match name {
            "@newContext" => {
                let version = match args.first() {
                    None => self.default_version,
                    Some(arg) => match version_number(arg) {
                        Some(version) => version,
                        None => {
                            return BuiltinResult::Error(format!(
                                "expects a FeatureScriptVersionNumber, got {arg}"
                            ));
                        }
                    },
                };
                BuiltinResult::Value(self.new_context(version).into_value())
            }
            "@isContext" => BuiltinResult::Value(Value::Bool(context_arg(args).is_some())),
            "@getCurrentVersion" => match context_arg(args) {
                Some(context) => match self.version_value(host, context.version()) {
                    Ok(version) => BuiltinResult::Value(version),
                    Err(error) => BuiltinResult::Fail(error),
                },
                None => BuiltinResult::Error("expects a Context".into()),
            },
            // `@isAtVersionOrLater(context, introduced [, asVersion])`: the
            // version the context runs at, lowered by the holdback, against
            // `introduced`.
            "@isAtVersionOrLater" => match (context_arg(args), args.get(1)) {
                (Some(context), Some(introduced)) => {
                    match is_at_version_or_later(context.version(), introduced, args.get(2)) {
                        Some(at_or_later) => BuiltinResult::Value(Value::Bool(at_or_later)),
                        None => BuiltinResult::Error(format!(
                            "expects a FeatureScriptVersionNumber, got {introduced}"
                        )),
                    }
                }
                _ => BuiltinResult::Error(
                    "expects a Context and a FeatureScriptVersionNumber".into(),
                ),
            },
            // `@clampContextVersion(context, { "loadedContext" : other })`
            // (`derive.fs`): from here on the context runs at no version
            // newer than `other`.
            "@clampContextVersion" => {
                let clamp_to = args
                    .get(1)
                    .and_then(|definition| definition.get(&Value::from("loadedContext")))
                    .and_then(|loaded| loaded.as_native::<CadContext>().map(CadContext::version));
                match (context_arg(args), clamp_to) {
                    (Some(context), Some(clamp_to)) => {
                        context.lower_version(clamp_to);
                        BuiltinResult::Value(Value::Undefined)
                    }
                    _ => BuiltinResult::Error(
                        "expects a Context and a map with a `loadedContext`".into(),
                    ),
                }
            }
            "@startFeature" | "@endFeature" | "@abortFeature" => self.feature(name, args),
            // `@valuesSortedById(context, idToValue)`: the values in the
            // order their ids were first started on the context.
            "@valuesSortedById" => match (context_arg(args), args.get(1).and_then(Value::as_map)) {
                (Some(context), Some(map)) => {
                    let order = |key: &Value| id_of(key).and_then(|id| context.start_order(&id));
                    BuiltinResult::Value(fs_interp::ids::values_sorted_by_id(map, order))
                }
                _ => BuiltinResult::Error("expects a Context and a map".into()),
            },
            "@functionGetFeatureStatus"
            | "@functionReportFeatureStatus"
            | "@setErrorEntities"
            | "@setFeatureComputedParameter"
            | "@recordQuery"
            | "@clearFeatureStatus" => self.feature_record(name, args, host),
            "@report" => self.report(args),
            "@startTimer" => self.start_timer(args),
            "@opPoint" | "@opPlane" | "@opSphere" => self.operation(name, args, host),
            "@transientIdToString" => Self::transient_id_to_string(args),
            // A stub's answer; then what is drawn on a sketch, what changes
            // the bodies, what a query comes to.
            other => {
                let found = self.stubbed(other).or_else(|| {
                    attrs::builtin(self, other, args)
                        .or_else(|| patterns::builtin(self, other, args))
                        .or_else(|| sketch::builtin(other, args))
                        .or_else(|| ops::builtin(self, other, args))
                        .or_else(|| eval::builtin(self, other, args, host))
                });
                if let Some(result) = found {
                    return result;
                }
                let mut unhandled = self.unhandled.borrow_mut();
                let count = unhandled.entry(name.to_string()).or_default();
                *count = count.saturating_add(1);
                BuiltinResult::NotHandled
            }
        }
    }
}

/// How a builtin's outcome reads in the trace.
fn said(answer: &BuiltinResult) -> String {
    match answer {
        BuiltinResult::Value(value) => format!("a value ({})", value.type_name()),
        BuiltinResult::NotHandled => "not built".to_string(),
        BuiltinResult::Throw(value) => format!("thrown {value}"),
        BuiltinResult::Error(message) => format!("an error: {message}"),
        BuiltinResult::Fail(error) => format!("{error}"),
    }
}

// ---------------------------------------------------------------------------
// Reading FeatureScript values
// ---------------------------------------------------------------------------

pub(crate) fn context_arg(args: &[Value]) -> Option<&CadContext> {
    args.first().and_then(|arg| arg.as_native::<CadContext>())
}

pub(crate) fn id_arg(args: &[Value], at: usize) -> Option<Id> {
    args.get(at).and_then(id_of)
}

/// A length in metres. FeatureScript writes one as
/// `{ "value" : 2.54, "unit" : { "centimeter" : 1 } }`, in any unit, so
/// anything that is not a multiple of a metre is not a length.
pub(crate) fn length_m(value: &Value) -> Option<f64> {
    let number = value.get(&Value::from("value"))?.as_number()?;
    let unit = value.get(&Value::from("unit"))?;
    let mut exponents: Vec<(String, f64)> = Vec::new();
    for (name, power) in unit.as_map()?.iter() {
        exponents.push((name.as_str()?.to_string(), power.as_number()?));
    }
    let is_metres = exponents.as_slice() == [("meter".to_string(), 1.0)];
    is_metres.then_some(number)
}

/// A 3D vector of lengths, in metres.
pub(crate) fn length_vector_m(value: &Value) -> Option<[f64; 3]> {
    let [x, y, z] = value.as_array()?.as_slice() else {
        return None;
    };
    Some([length_m(x)?, length_m(y)?, length_m(z)?])
}

/// A 3D direction.
pub(crate) fn direction(value: &Value) -> Option<[f64; 3]> {
    let [x, y, z] = value.as_array()?.as_slice() else {
        return None;
    };
    Some([x.as_number()?, y.as_number()?, z.as_number()?])
}

pub(crate) fn plane_frame(value: &Value) -> Option<PlaneFrame> {
    let member = |name: &str| value.get(&Value::from(name));
    Some(PlaneFrame {
        origin: length_vector_m(&member("origin")?)?,
        normal: direction(&member("normal")?)?,
        x_axis: direction(&member("x")?)?,
    })
}

/// The name of an enum member: of a value that is one, or for something
/// written by hand the string in its place.
pub(crate) fn member_name(value: &Value) -> Option<String> {
    match value.untagged() {
        Value::Enum(member) => Some(member.name().to_string()),
        Value::Str(name) => Some(name.to_string()),
        _ => None,
    }
}

/// The side of a construction plane of the usual size, as
/// `addDefaultFeatures` (`defaultFeatures.fs`) takes it from
/// `PLANE_SIZE_BOUNDS`: the upper end of the default range for a metre.
fn default_plane_size(host: &mut dyn Host) -> f64 {
    let mut lookup = || -> EvalResult<Option<f64>> {
        let mut unit = Map::new();
        map_insert(&mut unit, Value::from("meter"), Value::from(1.0));
        let mut meter = Map::new();
        map_insert(&mut meter, Value::from("value"), Value::from(1.0));
        map_insert(&mut meter, Value::from("unit"), Value::map(unit));
        let range = host.global("PLANE_SIZE_BOUNDS")?.get(&Value::map(meter));
        Ok(match range {
            // A number is the default itself; `[min, default, max]` holds it
            // in the middle.
            Some(range) => range
                .as_number()
                .or_else(|| range.get(&Value::from(1.0)).and_then(|v| v.as_number())),
            None => None,
        })
    };
    lookup()
        .ok()
        .flatten()
        .filter(|size| size.is_finite() && *size > 0.0)
        .unwrap_or(DEFAULT_PLANE_SIZE)
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// A construction plane as a sheet body: `width` by `height`, centred on the
/// plane's origin, with the plane's x and y axes for sides.
fn plane_sheet(plane: PlaneFrame, width: f64, height: f64) -> Result<SmBrep, SmError> {
    let y_axis = plane.y_axis();
    let corner = [
        plane.origin[0] - width / 2.0 * plane.x_axis[0] - height / 2.0 * y_axis[0],
        plane.origin[1] - width / 2.0 * plane.x_axis[1] - height / 2.0 * y_axis[1],
        plane.origin[2] - width / 2.0 * plane.x_axis[2] - height / 2.0 * y_axis[2],
    ];
    SmBrep::plane_sheet(corner, plane.x_axis, y_axis, width, height)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn length(value: f64, unit: &str, power: f64) -> Value {
        let mut unit_map = Map::new();
        map_insert(&mut unit_map, Value::from(unit), Value::from(power));
        let mut map = Map::new();
        map_insert(&mut map, Value::from("value"), Value::from(value));
        map_insert(&mut map, Value::from("unit"), Value::map(unit_map));
        Value::map(map)
    }

    #[test]
    fn a_length_is_read_in_metres() {
        // A length is a power of a metre whatever unit it was written in:
        // `2.54 * centimeter` is `0.0254` of `{ "meter" : 1 }`.
        assert_eq!(length_m(&length(0.0254, "meter", 1.0)), Some(0.0254));
        assert_eq!(length_m(&length(-3.0, "meter", 1.0)), Some(-3.0));
        // An angle, an area and a compound unit are not lengths.
        assert_eq!(length_m(&length(30.0, "radian", 1.0)), None);
        assert_eq!(length_m(&length(4.0, "meter", 2.0)), None);
        assert_eq!(length_m(&length(1.0, "meter", -1.0)), None);
        // Nor is a bare number.
        assert_eq!(length_m(&Value::from(3.0)), None);
    }

    #[test]
    fn a_length_vector_needs_three_lengths() {
        let vector = Value::array(vec![
            length(1.0, "meter", 1.0),
            length(2.0, "meter", 1.0),
            length(3.0, "meter", 1.0),
        ]);
        assert_eq!(length_vector_m(&vector), Some([1.0, 2.0, 3.0]));
        assert_eq!(length_vector_m(&Value::array(vec![])), None);
        let angle = Value::array(vec![
            length(1.0, "meter", 1.0),
            length(2.0, "meter", 1.0),
            length(90.0, "degree", 1.0),
        ]);
        assert_eq!(length_vector_m(&angle), None);
        assert_eq!(
            direction(&Value::array(vec![0.0.into(), 0.0.into(), 1.0.into()])),
            Some([0.0, 0.0, 1.0])
        );
    }

    #[test]
    fn a_plane_is_read_from_its_origin_normal_and_x() {
        let mut plane = Map::new();
        map_insert(
            &mut plane,
            Value::from("origin"),
            Value::array(vec![
                length(1.0, "meter", 1.0),
                length(0.0, "meter", 1.0),
                length(0.0, "meter", 1.0),
            ]),
        );
        map_insert(
            &mut plane,
            Value::from("normal"),
            Value::array(vec![0.0.into(), 0.0.into(), 1.0.into()]),
        );
        map_insert(
            &mut plane,
            Value::from("x"),
            Value::array(vec![0.0.into(), 1.0.into(), 0.0.into()]),
        );
        let plane = Value::map(plane);
        assert_eq!(
            plane_frame(&plane),
            Some(PlaneFrame {
                origin: [1.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                x_axis: [0.0, 1.0, 0.0],
            })
        );
        assert!(plane_frame(&Value::Undefined).is_none());
    }

    #[test]
    fn a_plane_frame_is_right_handed() {
        let plane = PlaneFrame {
            origin: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            x_axis: [1.0, 0.0, 0.0],
        };
        let cross = |a: [f64; 3], b: [f64; 3]| {
            [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ]
        };
        // y is along the normal crossed with x...
        assert_eq!(plane.y_axis(), [0.0, 1.0, 0.0]);
        // ...so that x, y, normal is right-handed.
        assert_eq!(cross(plane.x_axis, plane.y_axis()), plane.normal);
    }
}
