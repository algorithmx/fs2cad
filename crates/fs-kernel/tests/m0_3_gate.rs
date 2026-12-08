//! The gate of stage M0.3 (`work/stages/M0-vertical-slice.md`): the real
//! standard library builds a context on the kernel, what it makes has the
//! topology Onshape describes, and a feature that fails leaves nothing behind.

// Test crate: helper functions may panic and index like the `#[test]` functions
// that `clippy.toml` exempts.
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod common;

use common::context as cad;
use common::{call, id, kernel, load, near, unhandled};
use fs_interp::env::ModuleEnv;
use fs_interp::{Interp, Value};
use fs_kernel::{BodyId, BodyKind, EntityKind, EntityRef, NewBody, TransientId};
use smlib::{BBox3, SmBrep, TopoSnapshot};
use std::rc::Rc;

/// Everything about the context's bodies that a rolled-back feature could
/// have changed.
type State = Vec<(BodyId, TopoSnapshot, Option<BBox3>, Option<f64>)>;

fn state(ctx: &fs_kernel::CadContext) -> State {
    ctx.body_ids()
        .into_iter()
        .map(|body| {
            (
                body,
                ctx.topology(body).unwrap().snapshot().clone(),
                ctx.bounding_box(body),
                ctx.volume(body, 1e-7),
            )
        })
        .collect()
}

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/error.fs", version : "");
import(path : "onshape/std/feature.fs", version : "");
import(path : "onshape/std/featureList.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

// A feature that makes a ball, then fails on purpose.
export const brokenBall = defineFeature(function(context is Context, id is Id, definition is map)
    {
        opSphere(context, id + "sphere", { "center" : vector(0, 0, 0) * meter, "radius" : definition.radius });
        throw regenError("forced failure", ["radius"]);
    });

// A feature of two subfeatures, the second of which fails.
export const twinBalls = defineFeature(function(context is Context, id is Id, definition is map)
    {
        fSphere(context, id + "first", { "radius" : 10 * millimeter });
        brokenBall(context, id + "second", { "radius" : 20 * millimeter });
    });

// A feature whose second operation the kernel turns down.
export const noBall = defineFeature(function(context is Context, id is Id, definition is map)
    {
        fSphere(context, id + "good", { "radius" : 10 * millimeter });
        opSphere(context, id + "bad", { "center" : vector(0, 0, 0) * meter, "radius" : -5 * millimeter });
    });

export function buildBall(context is Context)
{
    fSphere(context, makeId("ball"), { "radius" : 10 * millimeter });
}

export function buildBrokenBall(context is Context)
{
    brokenBall(context, makeId("broken"), { "radius" : 10 * millimeter });
}

// The same failure under an id that is not top level, where the standard
// library's feature wrapper rethrows the error.
export function buildBrokenBallNested(context is Context)
{
    brokenBall(context, makeId("outer") + "broken", { "radius" : 10 * millimeter });
}

export function buildTwinBalls(context is Context)
{
    twinBalls(context, makeId("twin"), {});
}

export function buildNoBall(context is Context)
{
    noBall(context, makeId("noball"), {});
}

// What the standard library reads back about a top-level feature, by name.
export function featureError(context is Context, name is string)
{
    return getFeatureError(context, makeId(name));
}

// `StatusType` is error.fs's own, so a module outside it asks whether the
// standard library finds an error. `is FeatureStatus` runs `canBeFeatureStatus`
// on the way, which wants the status's type to be a `StatusType`.
export function statusIsError(context is Context, name is string) returns boolean
{
    const status = getFeatureStatus(context, makeId(name));
    return status is FeatureStatus && getFeatureError(context, makeId(name)) != undefined;
}

export function statusIsOk(context is Context, name is string) returns boolean
{
    const status = getFeatureStatus(context, makeId(name));
    return status is FeatureStatus && getFeatureError(context, makeId(name)) == undefined;
}

export function faultyParameters(context is Context, name is string)
{
    return getFeatureStatus(context, makeId(name)).faultyParameters;
}

// The version a context runs at, as the standard library sees it.
export function versionFacts(context is Context) returns map
{
    return {
        "current" : getCurrentVersion(context),
        "isCurrent" : getCurrentVersion(context) == FeatureScriptVersionNumberCurrent,
        "at2960" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V2960_DELETE_FAILED_FLAT_BY_PART),
        "isContext" : canBeContext(context)
    };
}

export function oldContextFacts() returns map
{
    const context = @newContext(FeatureScriptVersionNumber.V186_PLANE_COORDINATES) as Context;
    return {
        "current" : getCurrentVersion(context),
        "at186" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V186_PLANE_COORDINATES),
        "at736" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V736_SM_74)
    };
}

// A feature defined at an older version holds the context back to it while
// the feature is open.
export function heldBack(context is Context) returns map
{
    const id = makeId("old");
    startFeature(context, id, { "asVersion" : FeatureScriptVersionNumber.V736_SM_74 });
    const inside = {
        "current" : getCurrentVersion(context),
        "at736" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V736_SM_74),
        "at740" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V740_PROPAGATE_PROPERTIES_IN_PATTERNS)
    };
    endFeature(context, id);
    return { "inside" : inside, "after" : getCurrentVersion(context) };
}

// Loading a document made at an older version holds the context back for
// good.
export function clamped(context is Context) returns map
{
    const other = @newContext(FeatureScriptVersionNumber.V186_PLANE_COORDINATES) as Context;
    @clampContextVersion(context, { "loadedContext" : other });
    return {
        "current" : getCurrentVersion(context),
        "at186" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V186_PLANE_COORDINATES),
        "at736" : isAtVersionOrLater(context, FeatureScriptVersionNumber.V736_SM_74)
    };
}

export function sortedByStart(context is Context) returns array
{
    startFeature(context, makeId("later"));
    startFeature(context, makeId("sooner"));
    return valuesSortedById(context, { makeId("sooner") : "second", makeId("later") : "first", makeId("never") : "unstarted" });
}
"#;

fn main_module() -> (Interp, Rc<ModuleEnv>) {
    load(SRC)
}

#[test]
fn a_context_with_default_features_is_built_by_the_standard_library() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    assert_eq!(ctx.version(), 2960.0);

    let ids = ctx.body_ids();
    let named: Vec<String> = ids.iter().map(|body| body.to_string()).collect();
    assert_eq!(named, ["B1", "B2", "B3", "B4"], "Origin, Front, Top, Right");

    // The origin is one point at the origin of the world.
    let origin = ids[0];
    assert_eq!(ctx.body_kind(origin), Some(BodyKind::Point));
    assert_eq!(ctx.point_position(origin), Some([0.0; 3]));
    assert_eq!(ctx.body_created_by(origin), Some(id(&["Origin"])));
    assert_eq!(
        ctx.resolve(TransientId::of_body(origin).as_str()),
        Some(EntityRef::Body(origin))
    );

    // The default planes are sheets 0.15 m square, centred on the origin.
    let quarter = 0.15 / 2.0;
    let planes: [(&str, [f64; 3], [f64; 3]); 3] = [
        ("Front", [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
        ("Top", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        ("Right", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ];
    for (body, (name, normal, x_axis)) in ids[1..].iter().zip(planes) {
        assert_eq!(ctx.body_kind(*body), Some(BodyKind::Sheet), "{name}");
        assert_eq!(ctx.body_created_by(*body), Some(id(&[name])), "{name}");
        let plane = ctx.plane(*body).unwrap();
        assert_eq!(plane.origin, [0.0; 3], "{name}");
        assert_eq!(plane.normal, normal, "{name}");
        assert_eq!(plane.x_axis, x_axis, "{name}");
        let view = ctx.topology(*body).unwrap();
        assert_eq!(view.counts().to_string(), "1F/4E/4V", "{name}");
        assert!(!view.is_solid(), "{name}");
        assert_eq!(
            ctx.entities_created_by(&id(&[name]), EntityKind::Face),
            [(*body, view.faces()[0].tag)],
            "{name}"
        );
        assert_eq!(
            ctx.entities_created_by(&id(&[name]), EntityKind::Edge)
                .len(),
            4,
            "{name}"
        );
        assert_eq!(
            ctx.entities_created_by(&id(&[name]), EntityKind::Vertex)
                .len(),
            4,
            "{name}"
        );
        for axis in [0, 1, 2] {
            let extent = if normal[axis] != 0.0 { 0.0 } else { quarter };
            let bbox = ctx.bounding_box(*body).unwrap();
            assert!(near(bbox.min[axis], -extent, 1e-12), "{name} min {axis}");
            assert!(near(bbox.max[axis], extent, 1e-12), "{name} max {axis}");
        }
    }

    // Every default feature is closed, and left nothing to undo.
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    assert_eq!(
        ctx.feature_ids(),
        [
            id(&["Front"]),
            id(&["Origin"]),
            id(&["Right"]),
            id(&["Top"])
        ]
    );
    // In the order they started.
    assert_eq!(ctx.start_order(&id(&["Origin"])), Some(0));
    assert_eq!(ctx.start_order(&id(&["Front"])), Some(1));
    assert_eq!(ctx.start_order(&id(&["Top"])), Some(2));
    assert_eq!(ctx.start_order(&id(&["Right"])), Some(3));
    for name in ["Origin", "Front", "Top", "Right"] {
        assert!(!ctx.feature(&id(&[name])).unwrap().has_error(), "{name}");
    }
    // As each feature started, the standard library recorded its parameters.
    let origin = ctx.feature(&id(&["Origin"])).unwrap();
    assert!(origin.computed_parameters.is_empty());
    assert!(origin.recorded_queries.is_empty());
    for (name, default_type) in [("Front", "XZ"), ("Top", "XY"), ("Right", "YZ")] {
        let record = ctx.feature(&id(&[name])).unwrap();
        assert!(record.recorded_queries.is_empty(), "{name}");
        let parameters: Vec<(&String, &Value)> = record.computed_parameters.iter().collect();
        let keys: Vec<&str> = parameters.iter().map(|(key, _)| key.as_str()).collect();
        assert_eq!(keys, ["defaultType", "height", "width"], "{name}");
        match parameters[0].1.untagged() {
            Value::Enum(member) => assert_eq!(member.name(), default_type, "{name}"),
            other => panic!("{name}: `defaultType` is not an enum member: {other:?}"),
        }
        // 15 cm: the middle of `PLANE_SIZE_BOUNDS` for a metre.
        for (_, value) in &parameters[1..] {
            assert_eq!(
                value.get(&Value::from("value")),
                Some(Value::from(0.15)),
                "{name}"
            );
        }
    }
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn a_cylinder_is_three_faces_two_edges_and_no_vertices() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let body = ctx
        .add_body(
            id(&["cylinder"]),
            None,
            NewBody::Brep(SmBrep::cylinder([0.0, 0.0, 0.0], 1.0, 10.0).unwrap()),
        )
        .unwrap();

    // SMLib's cylinder has a seam edge and a vertex at each end of it. To
    // FeatureScript it is the three faces between two closed circles.
    let view = ctx.topology(body).unwrap();
    assert_eq!(view.counts().to_string(), "3F/2E/0V");
    assert_eq!(view.raw_counts().to_string(), "3F/3E/2V");
    assert!(view.is_solid());
    assert_eq!(view.hidden_edges().len(), 1);
    assert_eq!(view.hidden_vertices().len(), 2);
    assert!(view.edges().iter().all(|edge| edge.closed));
    assert!(view
        .entities(EntityKind::Edge)
        .iter()
        .all(|edge| edge.closed));

    // Both circles are found back by name.
    let faces = ctx.entities_created_by(&id(&["cylinder"]), EntityKind::Face);
    let edges = ctx.entities_created_by(&id(&["cylinder"]), EntityKind::Edge);
    assert_eq!(faces.len(), 3);
    assert_eq!(edges.len(), 2);
    assert!(ctx
        .entities_created_by(&id(&["cylinder"]), EntityKind::Vertex)
        .is_empty());
    for (_, tag) in &edges {
        assert_eq!(
            ctx.resolve(TransientId::of_entity(EntityKind::Edge, *tag).as_str()),
            Some(EntityRef::Entity {
                body,
                kind: EntityKind::Edge,
                tag: *tag,
            })
        );
    }
    assert!((ctx.volume(body, 1e-9).unwrap() - 10.0 * std::f64::consts::PI).abs() < 1e-7);
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn a_sphere_from_the_standard_library_is_one_face_with_nothing_else() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let before = ctx.body_ids();

    // `fSphere` is the standard library's own feature: its wrapper starts
    // the feature, calls `opSphere`, and ends the feature.
    call(&mut interp, &m, "buildBall", vec![context.clone()]).unwrap();
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);

    let ids = ctx.body_ids();
    assert_eq!(&ids[..before.len()], &before[..]);
    let ball = ids[before.len()];
    assert_eq!(ctx.body_kind(ball), Some(BodyKind::Solid));
    assert_eq!(ctx.body_created_by(ball), Some(id(&["ball"])));

    // SMLib's sphere is one face with a seam edge and two pole vertices.
    let view = ctx.topology(ball).unwrap();
    assert_eq!(view.counts().to_string(), "1F/0E/0V");
    assert_eq!(view.raw_counts().to_string(), "1F/1E/2V");
    assert_eq!(view.hidden_edges().len(), 1);
    assert_eq!(view.hidden_vertices().len(), 2);
    let faces = ctx.entities_created_by(&id(&["ball"]), EntityKind::Face);
    assert_eq!(faces, [(ball, view.faces()[0].tag)]);
    assert!(ctx
        .entities_created_by(&id(&["ball"]), EntityKind::Edge)
        .is_empty());
    assert!(ctx
        .entities_created_by(&id(&["ball"]), EntityKind::Vertex)
        .is_empty());

    let volume = ctx.volume(ball, 1e-7).unwrap();
    assert!(near(volume, 4.0 / 3.0 * std::f64::consts::PI * 1e-6, 1e-6));
    assert!(near(ctx.bounding_box(ball).unwrap().min[0], -0.01, 1e-9));

    // The standard library finds the feature without an error.
    let ball = Value::from("ball");
    assert_eq!(
        call(&mut interp, &m, "statusIsOk", vec![context.clone(), ball]).unwrap(),
        Value::Bool(true)
    );
    assert_eq!(
        call(
            &mut interp,
            &m,
            "featureError",
            vec![context.clone(), Value::from("ball")]
        )
        .unwrap(),
        Value::Undefined
    );
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn a_forced_error_inside_a_feature_rolls_it_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    call(&mut interp, &m, "buildBall", vec![context.clone()]).unwrap();
    let before = state(ctx);

    // A top-level id: the wrapper records the error, rolls the feature back
    // and keeps the error to itself.
    call(&mut interp, &m, "buildBrokenBall", vec![context.clone()]).unwrap();

    // The ball the feature made before failing is gone, and the bodies that
    // were there are exactly as they were: topology, extent and mass.
    assert_eq!(state(ctx), before);
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    assert!(ctx
        .entities_created_by(&id(&["broken"]), EntityKind::Face)
        .is_empty());
    assert!(ctx
        .entities_created_by(&id(&["broken", "sphere"]), EntityKind::Face)
        .is_empty());

    // The error stays on record for the report, as the standard library
    // reported it.
    let record = ctx.feature(&id(&["broken"])).unwrap();
    assert!(record.has_error());
    let status = record.status();
    assert_eq!(status.message.as_deref(), Some("forced failure"));
    assert_eq!(status.faulty_parameters, ["radius"]);

    // ... and the standard library reads it back the same way.
    let broken = Value::from("broken");
    assert_eq!(
        call(
            &mut interp,
            &m,
            "statusIsError",
            vec![context.clone(), broken.clone()]
        )
        .unwrap(),
        Value::Bool(true)
    );
    assert_eq!(
        call(
            &mut interp,
            &m,
            "featureError",
            vec![context.clone(), broken.clone()]
        )
        .unwrap(),
        Value::from("forced failure")
    );
    let faulty = call(
        &mut interp,
        &m,
        "faultyParameters",
        vec![context.clone(), broken],
    )
    .unwrap();
    assert_eq!(faulty, Value::array(vec![Value::from("radius")]));
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn a_forced_error_in_a_nested_feature_is_rethrown_once_it_is_rolled_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let before = state(ctx);

    // Not a top-level id: the wrapper rethrows for the enclosing feature.
    let error = call(
        &mut interp,
        &m,
        "buildBrokenBallNested",
        vec![context.clone()],
    )
    .expect_err("the error is rethrown");
    assert!(error.to_string().contains("forced failure"), "{error}");

    assert_eq!(state(ctx), before);
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    assert!(ctx.feature(&id(&["outer", "broken"])).unwrap().has_error());
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn a_failing_subfeature_rolls_its_whole_feature_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let before = state(ctx);

    // The first subfeature ends well; the second fails, and the error takes
    // the enclosing feature with it.
    call(&mut interp, &m, "buildTwinBalls", vec![context.clone()]).unwrap();

    assert_eq!(state(ctx), before);
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    // Computed data outlives the geometry: both features keep their error.
    assert!(ctx.feature(&id(&["twin"])).unwrap().has_error());
    assert!(ctx.feature(&id(&["twin", "second"])).unwrap().has_error());
    assert_eq!(
        call(
            &mut interp,
            &m,
            "featureError",
            vec![context.clone(), Value::from("twin")]
        )
        .unwrap(),
        Value::from("forced failure")
    );
    assert_eq!(unhandled(&interp), []);
}

#[test]
fn an_operation_the_kernel_turns_down_rolls_its_feature_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let before = state(ctx);

    // `@opSphere` fails on a negative radius. The error is one the standard
    // library catches: it reports `REGEN_ERROR` and rolls the feature back.
    call(&mut interp, &m, "buildNoBall", vec![context.clone()]).unwrap();

    assert_eq!(state(ctx), before);
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    let noball = Value::from("noball");
    assert_eq!(
        call(
            &mut interp,
            &m,
            "statusIsError",
            vec![context.clone(), noball.clone()]
        )
        .unwrap(),
        Value::Bool(true)
    );
    let regen_error = interp.eval_in(&m, "ErrorStringEnum.REGEN_ERROR").unwrap();
    assert_eq!(
        call(
            &mut interp,
            &m,
            "featureError",
            vec![context.clone(), noball]
        )
        .unwrap(),
        regen_error
    );
    assert_eq!(unhandled(&interp), []);
}

fn member(interp: &mut Interp, m: &Rc<ModuleEnv>, name: &str) -> Value {
    interp
        .eval_in(m, &format!("FeatureScriptVersionNumber.{name}"))
        .unwrap()
}

#[test]
fn a_context_runs_at_the_version_the_standard_library_asks_of_it() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let v186 = member(&mut interp, &m, "V186_PLANE_COORDINATES");
    let v736 = member(&mut interp, &m, "V736_SM_74");
    let v2960 = member(&mut interp, &m, "V2960_DELETE_FAILED_FLAT_BY_PART");
    let get = |map: &Value, key: &str| map.get(&Value::from(key)).unwrap();

    // `getCurrentVersion` gives the member of the version enum, which is
    // what the standard library compares.
    let facts = call(&mut interp, &m, "versionFacts", vec![context.clone()]).unwrap();
    assert_eq!(get(&facts, "current"), v2960);
    assert_eq!(get(&facts, "isCurrent"), Value::Bool(true));
    assert_eq!(get(&facts, "at2960"), Value::Bool(true));
    assert_eq!(get(&facts, "isContext"), Value::Bool(true));

    let facts = call(&mut interp, &m, "oldContextFacts", vec![]).unwrap();
    assert_eq!(get(&facts, "current"), v186);
    assert_eq!(get(&facts, "at186"), Value::Bool(true));
    assert_eq!(get(&facts, "at736"), Value::Bool(false));

    // Held back while the feature is open, and released when it ends.
    let facts = call(&mut interp, &m, "heldBack", vec![context.clone()]).unwrap();
    let inside = get(&facts, "inside");
    assert_eq!(get(&inside, "current"), v736);
    assert_eq!(get(&inside, "at736"), Value::Bool(true));
    assert_eq!(get(&inside, "at740"), Value::Bool(false));
    assert_eq!(get(&facts, "after"), v2960);

    let facts = call(&mut interp, &m, "clamped", vec![context.clone()]).unwrap();
    assert_eq!(get(&facts, "current"), v186);
    assert_eq!(get(&facts, "at186"), Value::Bool(true));
    assert_eq!(get(&facts, "at736"), Value::Bool(false));
    assert_eq!(unhandled(&interp), []);
}

/// What everything in a context is called: per body, the kind, tag, transient
/// id and creators of each entity, in order.
fn names(ctx: &fs_kernel::CadContext) -> Vec<(BodyId, Vec<String>)> {
    ctx.body_ids()
        .into_iter()
        .map(|body| {
            let view = ctx.topology(body).unwrap();
            let mut named = Vec::new();
            for kind in EntityKind::ALL {
                for entity in view.entities(kind) {
                    let record = ctx.creation(entity.tag).unwrap();
                    named.push(format!(
                        "{:?} {} {} {:?}",
                        record.kind,
                        record.tag.get(),
                        record.transient,
                        record.created_by
                    ));
                }
            }
            (body, named)
        })
        .collect()
}

#[test]
fn the_same_build_names_everything_the_same_twice() {
    fn build() -> Vec<(BodyId, Vec<String>)> {
        let _guard = kernel();
        let (mut interp, m) = main_module();
        let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
        let ctx = cad(&context);
        call(&mut interp, &m, "buildBall", vec![context.clone()]).unwrap();
        // A box with a hole through it, and a failed feature on top.
        let box_ = ctx
            .add_body(
                id(&["box"]),
                None,
                NewBody::Brep(SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap()),
            )
            .unwrap();
        let drill = ctx
            .add_body(
                id(&["drill"]),
                None,
                NewBody::Brep(SmBrep::cylinder([5.0, 5.0, -1.0], 2.0, 12.0).unwrap()),
            )
            .unwrap();
        ctx.start_feature(id(&["hole"]), None).unwrap();
        ctx.boolean(
            box_,
            drill,
            fs_kernel::Boolean::Difference,
            &id(&["hole", "cut"]),
        )
        .unwrap();
        assert!(ctx.end_feature(&id(&["hole"])));
        call(&mut interp, &m, "buildBrokenBall", vec![context.clone()]).unwrap();
        let named = names(ctx);
        assert_eq!(named.len(), 6);
        named
    }
    // Tags are handed out in order of creation, never from where anything
    // sits in memory, so two builds agree to the name.
    assert_eq!(build(), build());
}

#[test]
fn values_are_sorted_by_the_order_their_ids_started() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();

    let sorted = call(&mut interp, &m, "sortedByStart", vec![context.clone()]).unwrap();
    let strings: Vec<String> = sorted
        .as_array()
        .unwrap()
        .iter()
        .map(|value| value.to_fs_string())
        .collect();
    // `later` started before `sooner`; the id that never started is last.
    assert_eq!(strings, ["first", "second", "unstarted"]);
    assert_eq!(unhandled(&interp), []);
}
