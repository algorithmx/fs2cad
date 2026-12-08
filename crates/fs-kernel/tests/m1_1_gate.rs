//! M1.1 gate: feature diagnostics survive feature rollback, display-only
//! builtins are audited, and SMLib failures retain their ErrorStringEnum.

// Test helpers need the same allowances as the test functions themselves.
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

use common::{call, context as cad, kernel, load};
use fs_interp::env::ModuleEnv;
use fs_interp::{ErrorKind, Interp, Value};
use fs_kernel::errors::{map_sm_error, OpKind};
use fs_kernel::{CadKernel, StatusType};
use smlib::{SmError, SmStatus};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/debug.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/error.fs", version : "");
import(path : "onshape/std/feature.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/manipulator.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/query.fs", version : "");
import(path : "onshape/std/sheetMetalBuiltIns.fs", version : "");
import(path : "onshape/std/toleranceSchemaValidation.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

const failingSubfeature = defineFeature(function(context is Context, id is Id, definition is map)
{
    opSphere(context, id + "sphere", {
        "center" : vector(0, 0, 0) * meter,
        "radius" : definition.radius
    });
    throw regenError(ErrorStringEnum.BOOLEAN_INVALID, ["radius"], definition.target);
});

const failingFeature = defineFeature(function(context is Context, id is Id, definition is map)
{
    setFeatureComputedParameter(context, id, { "name" : "answer", "value" : 42 });
    failingSubfeature(context, id + "inner", {
        "radius" : 10 * millimeter,
        "target" : qCreatedBy(makeId("Origin"), EntityType.BODY)
    });
});

export function buildFailure(context is Context)
{
    failingFeature(context, makeId("failure"), {
        "note" : 7,
        "target" : qCreatedBy(makeId("Origin"), EntityType.BODY)
    });
}

export function clearAndReport(context is Context) returns map
{
    const id = makeId("manual");
    startFeature(context, id, { "target" : qCreatedBy(makeId("Origin"), EntityType.BODY) });
    setErrorEntities(context, id, { "entities" : qCreatedBy(makeId("Origin"), EntityType.BODY) });
    reportFeatureWarning(context, id, ErrorStringEnum.EXTRUDE_FAILED, ["target"]);
    const before = getFeatureStatus(context, id);
    clearFeatureStatus(context, id, { "withDisplayData" : true });
    const after = getFeatureStatus(context, id);
    endFeature(context, id);
    @report("first diagnostic");
    @report("second diagnostic");
    return { "before" : before, "after" : after };
}

export function clearDisplayDataModes(context is Context)
{
    const retained = makeId("clearRetained");
    startFeature(context, retained, {});
    setErrorEntities(context, retained, { "entities" : qCreatedBy(makeId("Origin"), EntityType.BODY) });
    reportFeatureWarning(context, retained, ErrorStringEnum.EXTRUDE_FAILED);
    clearFeatureStatus(context, retained, { "withDisplayData" : false });
    endFeature(context, retained);

    const cleared = makeId("clearDefault");
    startFeature(context, cleared, {});
    setErrorEntities(context, cleared, { "entities" : qCreatedBy(makeId("Origin"), EntityType.BODY) });
    reportFeatureWarning(context, cleared, ErrorStringEnum.EXTRUDE_FAILED);
    clearFeatureStatus(context, cleared, {});
    endFeature(context, cleared);
}

export function abortManual(context is Context)
{
    const id = makeId("abort");
    startFeature(context, id, {});
    opPoint(context, id + "point", { "point" : vector(1, 2, 3) * meter });
    abortFeature(context, id);
}

export function errorEntitiesThroughStub(context is Context)
{
    const id = makeId("stubbedErrorEntities");
    startFeature(context, id, {});
    @setErrorEntities(context, id, {
        "entities" : {
            "queryType" : QueryType.MODIFIABLE_ENTITY_FILTER,
            "subquery" : qCreatedBy(makeId("Origin"), EntityType.BODY)
        }
    });
    endFeature(context, id);
}

export function exerciseBatchStubs(context is Context) returns map
{
    const id = makeId("batch");
    addManipulators(context, id, {});
    addDebugEntities(context, qNothing());
    addAuxiliaryEntities(context, id + "auxiliary", qNothing(), DebugColor.RED);
    addReferenceCSysFrame(context, id + "frame", vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
    setHighlightedEntities(context, { "entities" : qNothing() });
    setDimensionedEntities(context, {
        "parameterId" : "radius",
        "dimensionType" : FeatureDimensionType.RADIUS,
        "queries" : [qNothing()]
    });
    setFeatureHiddenParameters(context, id, ["items[0].radius"]);
    @transferSubfeatureErrorDisplay(context, id, { "subfeatureId" : id + "child" });
    printTimer("batch timer");
    setExternalDisambiguation(context, id, qNothing());
    skipOrderDisambiguation(context, id);
    reportFeatureWarning(context, id, ErrorStringEnum.REGEN_ERROR);
    clearFeatureStatus(context, id, {});
    return {
        "featureName" : getFeatureName(context, id),
        "validationProblems" : validate(context),
        "tolerantIds" : getTolerantParameterIds(context, {}),
        "inSheetMetal" : isInSheetMetalFeature(context),
        "containsFlat" : queryContainsFlattenedSheetMetal(context, qEverything())
    };
}

const invalidSphere = defineFeature(function(context is Context, id is Id, definition is map)
{
    opSphere(context, id + "sphere", {
        "center" : vector(0, 0, 0) * meter,
        "radius" : -1 * millimeter
    });
});

export function buildInvalidSphere(context is Context)
{
    invalidSphere(context, makeId("invalidSphere"), {});
}

const invalidPlane = defineFeature(function(context is Context, id is Id, definition is map)
{
    opPlane(context, id + "plane", {
        "plane" : {
            "normal" : vector(0, 0, 0),
            "x" : vector(1, 0, 0),
            "origin" : vector(0, 0, 0) * meter
        },
        "width" : 1 * meter,
        "height" : 1 * meter
    });
});

export function buildInvalidPlane(context is Context)
{
    invalidPlane(context, makeId("invalidPlane"), {});
}

export function swallowUnimplemented(context is Context) returns string
{
    try silent
    {
        @thisBuiltinDoesNotExist(context);
    }
    return "swallowed";
}
"#;

fn main_module() -> (Interp, Rc<ModuleEnv>) {
    load(SRC)
}

fn cad_kernel(interp: &Interp) -> &CadKernel {
    interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .expect("the CAD kernel")
}

#[test]
fn nested_feature_diagnostics_survive_rollback_with_resolved_error_entities() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let defaults = ctx.body_ids();

    call(&mut interp, &m, "buildFailure", vec![context.clone()]).unwrap();

    assert_eq!(ctx.body_ids(), defaults);
    assert!(ctx.open_features().is_empty());
    let diagnostics = ctx.feature_diagnostics().unwrap();
    let outer = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["failure"])
        .expect("outer diagnostics");
    let inner = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["failure", "inner"])
        .expect("inner diagnostics");

    assert_eq!(outer.status.status_type, StatusType::Error);
    assert_eq!(
        outer.status.error_enum().as_deref(),
        Some("BOOLEAN_INVALID")
    );
    assert_eq!(outer.status.faulty_parameters, ["radius"]);
    assert_eq!(outer.computed_parameters["note"].as_number(), Some(7.0));
    assert_eq!(outer.computed_parameters["answer"].as_number(), Some(42.0));
    assert!(outer.recorded_queries.contains_key("target"));

    assert_eq!(inner.status.status_type, StatusType::Error);
    assert_eq!(
        inner.status.error_enum().as_deref(),
        Some("BOOLEAN_INVALID")
    );
    assert_eq!(inner.resolved_error_entities.len(), 1);
    let entity = &inner.resolved_error_entities[0];
    assert_eq!(entity.transient_id.as_str(), "JB1");
    assert_eq!(entity.body_kind, fs_kernel::BodyKind::Point);
    assert!(inner.error_entity_resolution.is_none());
}

#[test]
fn clear_feature_status_clears_display_data_and_report_is_structured() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);

    let result = call(&mut interp, &m, "clearAndReport", vec![context.clone()]).unwrap();
    let before = result.get(&Value::from("before")).unwrap();
    let after = result.get(&Value::from("after")).unwrap();
    assert_eq!(
        before
            .get(&Value::from("statusEnum"))
            .and_then(|value| match value.untagged() {
                Value::Enum(member) => Some(member.name().to_string()),
                _ => None,
            }),
        Some("EXTRUDE_FAILED".to_string())
    );
    assert_eq!(
        after
            .get(&Value::from("statusType"))
            .and_then(|value| match value.untagged() {
                Value::Enum(member) => Some(member.name().to_string()),
                _ => None,
            }),
        Some("OK".to_string())
    );

    let manual = ctx
        .feature_diagnostics()
        .unwrap()
        .into_iter()
        .find(|feature| feature.feature_id == ["manual"])
        .expect("manual diagnostics");
    assert_eq!(manual.status.status_type, StatusType::Ok);
    assert!(manual.error_entities.is_none());
    assert!(manual.resolved_error_entities.is_empty());
    assert!(manual.recorded_queries.contains_key("target"));

    let reports = cad_kernel(&interp).reports();
    assert_eq!(reports.len(), 2);
    assert_eq!(reports[0].sequence, 0);
    assert_eq!(reports[0].message, "first diagnostic");
    assert_eq!(reports[1].sequence, 1);
    assert_eq!(reports[1].message, "second diagnostic");
}

#[test]
fn clear_feature_status_honors_display_data_flag_and_default() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);

    call(
        &mut interp,
        &m,
        "clearDisplayDataModes",
        vec![context.clone()],
    )
    .unwrap();

    let diagnostics = ctx.feature_diagnostics().unwrap();
    let retained = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["clearRetained"])
        .expect("diagnostics with retained display data");
    assert_eq!(retained.status.status_type, StatusType::Ok);
    assert!(retained.error_entities.is_some());
    assert!(!retained.resolved_error_entities.is_empty());

    let cleared = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["clearDefault"])
        .expect("diagnostics with default display-data clearing");
    assert_eq!(cleared.status.status_type, StatusType::Ok);
    assert!(cleared.error_entities.is_none());
    assert!(cleared.resolved_error_entities.is_empty());
}

#[test]
fn explicit_abort_removes_geometry_but_keeps_the_feature_record() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let defaults = ctx.body_ids();

    call(&mut interp, &m, "abortManual", vec![context.clone()]).unwrap();

    assert_eq!(ctx.body_ids(), defaults);
    assert!(ctx.open_features().is_empty());
    assert!(ctx.feature(&["abort".to_string()]).is_some());
}

#[test]
fn error_entity_diagnostics_expose_and_account_for_query_stubs() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);

    call(
        &mut interp,
        &m,
        "errorEntitiesThroughStub",
        vec![context.clone()],
    )
    .unwrap();

    let diagnostics = ctx.feature_diagnostics().unwrap();
    let feature = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["stubbedErrorEntities"])
        .expect("stubbed error-entity diagnostics");
    assert_eq!(feature.error_entity_stubs, ["MODIFIABLE_ENTITY_FILTER"]);
    assert_eq!(cad_kernel(&interp).stubs_used(), []);

    let diagnostics = cad_kernel(&interp).feature_diagnostics(ctx).unwrap();
    let feature = diagnostics
        .iter()
        .find(|feature| feature.feature_id == ["stubbedErrorEntities"])
        .expect("kernel-accounted error-entity diagnostics");
    assert_eq!(feature.error_entity_stubs, ["MODIFIABLE_ENTITY_FILTER"]);
    assert_eq!(
        cad_kernel(&interp).stubs_used(),
        [("MODIFIABLE_ENTITY_FILTER".to_string(), 1)]
    );
}

#[test]
fn every_audited_batch_stub_is_reached_through_std_and_counted_once() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();

    let result = call(&mut interp, &m, "exerciseBatchStubs", vec![context]).unwrap();
    assert_eq!(
        result.get(&Value::from("featureName")),
        Some(Value::Undefined)
    );
    assert_eq!(
        result
            .get(&Value::from("validationProblems"))
            .and_then(|value| value.as_array().map(|array| array.len())),
        Some(0)
    );
    assert_eq!(
        result
            .get(&Value::from("tolerantIds"))
            .and_then(|value| value.as_map().map(|map| map.len())),
        Some(0)
    );
    assert_eq!(
        result.get(&Value::from("inSheetMetal")),
        Some(Value::Bool(false))
    );
    assert_eq!(
        result.get(&Value::from("containsFlat")),
        Some(Value::Bool(false))
    );

    let mut expected = vec![
        "@addAuxiliaryEntities",
        "@addDebugEntities",
        "@addManipulators",
        "@addReferenceCSysFrame",
        "@clearFeatureStatus",
        "@getFeatureName",
        "@getTolerantParameterIds",
        "@isInSheetMetalFeature",
        "@printTimer",
        "@queryContainsFlattenedSheetMetal",
        "@setDimensionedEntities",
        "@setExternalDisambiguation",
        "@setFeatureHiddenParameters",
        "@setHighlightedEntities",
        "@skipOrderDisambiguation",
        "@transferSubfeatureErrorDisplay",
        "@validateToleranceSchema",
    ];
    expected.sort_unstable();
    let expected: Vec<(String, u64)> = expected
        .into_iter()
        .map(|name| (name.to_string(), 1))
        .collect();
    assert_eq!(cad_kernel(&interp).stubs_used(), expected);

    let registered: Vec<&str> = fs_kernel::stubs::all().map(|stub| stub.name).collect();
    assert_eq!(registered.len(), 25);
    for (name, _) in &expected {
        assert!(registered.contains(&name.as_str()), "unregistered {name}");
    }
    for kept in [
        "@getAttributes",
        "@getFullPatternTransform",
        "@getRemainderPatternTransform",
        "@isInFeaturePattern",
        "CONTAINED_IN_COMPOSITE",
        "MESH_GEOMETRY_FILTER",
        "MODIFIABLE_ENTITY_FILTER",
        "SM_FLAT_FILTER",
    ] {
        assert!(registered.contains(&kept), "lost existing stub {kept}");
    }
}

#[test]
fn invalid_sphere_input_remains_a_catchable_regen_error() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let defaults = ctx.body_ids();

    call(&mut interp, &m, "buildInvalidSphere", vec![context.clone()]).unwrap();

    assert_eq!(ctx.body_ids(), defaults);
    let record = ctx.feature(&["invalidSphere".to_string()]).unwrap();
    assert_eq!(record.status().error_enum().as_deref(), Some("REGEN_ERROR"));
    assert_eq!(cad_kernel(&interp).unhandled(), []);
}

#[test]
fn smlib_plane_failure_is_a_catchable_cplane_error_with_diagnostics() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let ctx = cad(&context);
    let defaults = ctx.body_ids();

    call(&mut interp, &m, "buildInvalidPlane", vec![context.clone()]).unwrap();

    assert_eq!(ctx.body_ids(), defaults);
    assert!(ctx.open_features().is_empty());
    let record = ctx.feature(&["invalidPlane".to_string()]).unwrap();
    let status = record.status();
    assert_eq!(status.status_type, StatusType::Error);
    assert_eq!(status.error_enum().as_deref(), Some("CPLANE_FAILED"));
    let message = status.message.expect("SMLib diagnostic text");
    assert!(
        message.contains("Could not create construction plane"),
        "{message}"
    );
    assert!(message.contains("SMLib"), "{message}");
    assert_eq!(cad_kernel(&interp).unhandled(), []);
}

#[test]
fn try_cannot_swallow_an_unimplemented_builtin() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();

    let error = call(&mut interp, &m, "swallowUnimplemented", vec![context])
        .expect_err("an unknown builtin must escape try silent");
    assert!(matches!(error.kind, ErrorKind::Unimplemented(_)));
}

#[test]
fn sm_modeling_failures_map_to_the_exact_std_operation_fallbacks() {
    let cases = [
        (OpKind::Extrude, "EXTRUDE_FAILED"),
        (OpKind::Boolean, "BOOLEAN_INVALID"),
        (OpKind::OffsetFace, "DIRECT_EDIT_OFFSET_FACE_FAILED"),
        (OpKind::Transform, "TRANSFORM_FAILED"),
        (OpKind::DeleteBodies, "DELETE_PARTS_FAILED"),
        (OpKind::Sketch, "SKETCH_EVALUATION_FAILED"),
        (OpKind::Sphere, "SPHERE_FAILED"),
        (OpKind::Plane, "CPLANE_FAILED"),
        (OpKind::Point, "INVALID_RESULT"),
        (OpKind::Generic, "REGEN_ERROR"),
    ];
    for (op, expected) in cases {
        let error = map_sm_error(op, &SmError::new(SmStatus::GenericError, "kernel gave up"));
        assert_eq!(error.error_enum, expected, "{op:?}");
        assert_eq!(error.status, SmStatus::GenericError);
        assert!(error.message.contains("kernel gave up"), "{op:?}");
        assert!(error.message.contains("1001"), "{op:?}");

        let thrown = error.regen_error_value(Value::from(expected));
        assert_eq!(
            thrown.get(&Value::from("message")),
            Some(Value::from(expected))
        );
        assert_eq!(
            thrown.get(&Value::from("customMessage")),
            Some(Value::from(error.message))
        );
    }
}

#[test]
fn every_smlib_status_is_classified_without_losing_its_diagnostic() {
    let modeling = [
        SmStatus::GenericError,
        SmStatus::InvalidInput,
        SmStatus::OutsideOfDomain,
        SmStatus::NotWithinTolerance,
        SmStatus::NotConverging,
        SmStatus::AxisInsideFace,
        SmStatus::BadIntersections,
        SmStatus::BadCoincidentVertices,
        SmStatus::BadSurfacePoint,
        SmStatus::BadTangentDrop,
        SmStatus::DegenerateSurface,
        SmStatus::BadFindDegenParam,
        SmStatus::MethodFailureQuitting,
        SmStatus::NotYetHealFace,
        SmStatus::TessFailFace,
    ];
    for status in modeling {
        let raw = status.raw_code();
        let error = map_sm_error(OpKind::Boolean, &SmError::new(status, "modeling"));
        assert_eq!(error.error_enum, "BOOLEAN_INVALID", "{status:?}");
        assert!(error.message.contains(&raw.to_string()));
    }

    let infrastructure = [
        SmStatus::Success,
        SmStatus::OutOfMemory,
        SmStatus::Unknown,
        SmStatus::Fatal,
        SmStatus::AssertFailure,
        SmStatus::NullPointer,
        SmStatus::CppException,
        SmStatus::NotInitialized,
        SmStatus::Other(9999),
    ];
    for status in infrastructure {
        let error = map_sm_error(OpKind::Sphere, &SmError::new(status, "infrastructure"));
        assert_eq!(error.error_enum, "REGEN_ERROR", "{status:?}");
        assert_eq!(error.status, status);
    }
}
