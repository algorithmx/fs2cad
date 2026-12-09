//! M1.6 gate: attributes, properties, variables, timers, and feature patterns
//! run through the unmodified standard library and roll back with a feature.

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

use common::{call, context as cad, id, kernel, load, unhandled};
use fs_interp::env::ModuleEnv;
use fs_interp::{Interp, Value};
use fs_kernel::{CadKernel, CreationOrigin, EntityRef};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/attributes.fs", version : "");
import(path : "onshape/std/boolean.fs", version : "");
import(path : "onshape/std/containers.fs", version : "");
import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/debug.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/feature.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/matrix.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/properties.fs", version : "");
import(path : "onshape/std/query.fs", version : "");
import(path : "onshape/std/recordpatterntype.gen.fs", version : "");
import(path : "onshape/std/transform.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/variable.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

function cube(context is Context, id is Id)
{
    fCuboid(context, id, {
        "corner1" : vector(0, 0, 0) * millimeter,
        "corner2" : vector(10, 10, 10) * millimeter
    });
}

export function attributeRoundTrip(context is Context) returns map
{
    const id = makeId("attributes");
    cube(context, id);
    const body = qCreatedBy(id, EntityType.BODY);
    const value = { "odd" : true, "rank" : 7, "nested" : { "keep" : 1 } };
    setAttribute(context, { "entities" : body, "name" : "classification", "attribute" : value });
    const matching = getAttributes(context, {
        "entities" : body,
        "name" : "classification",
        "attributePattern" : { "odd" : true }
    });
    const rejected = getAttributes(context, {
        "entities" : body,
        "name" : "classification",
        "attributePattern" : { "odd" : false }
    });
    setAttribute(context, { "entities" : body, "attribute" : { "legacy" : 3 } });
    const legacy = getAttributes(context, {
        "entities" : body,
        "attributePattern" : { "legacy" : 3 }
    });
    removeAttributes(context, { "entities" : body, "attributePattern" : { "legacy" : 3 } });
    const legacyRemoved = getAttributes(context, {
        "entities" : body,
        "attributePattern" : { "legacy" : 3 }
    });
    const beforeUnset = getAttribute(context, { "entity" : body, "name" : "classification" });
    setAttribute(context, { "entities" : body, "name" : "classification", "attribute" : undefined });
    return {
        "beforeUnset" : beforeUnset,
        "matching" : matching,
        "rejected" : rejected,
        "legacy" : legacy,
        "legacyRemoved" : legacyRemoved,
        "afterUnset" : getAttribute(context, { "entity" : body, "name" : "classification" })
    };
}

export function attributeRollback(context is Context) returns map
{
    const id = makeId("attributeRollback");
    cube(context, id);
    const body = qCreatedBy(id, EntityType.BODY);
    setAttribute(context, { "entities" : body, "name" : "state", "attribute" : "old" });
    const feature = makeId("attributeAbort");
    startFeature(context, feature, {});
    setAttribute(context, { "entities" : body, "name" : "state", "attribute" : "new" });
    setAttribute(context, { "entities" : body, "name" : "temporary", "attribute" : 42 });
    abortFeature(context, feature);
    return {
        "state" : getAttribute(context, { "entity" : body, "name" : "state" }),
        "temporary" : getAttribute(context, { "entity" : body, "name" : "temporary" })
    };
}

export function attributedSlot(context is Context, id is Id, definition is map)
{
    const targetId = id + "target";
    const toolId = id + "tool";
    cube(context, targetId);
    const target = qCreatedBy(targetId, EntityType.BODY);
    setAttribute(context, { "entities" : target, "name" : "bodyMark", "attribute" : "kept" });
    setAttribute(context, {
        "entities" : qOwnedByBody(target, EntityType.FACE),
        "name" : "faceMark",
        "attribute" : { "family" : "original", "odd" : true }
    });
    fCuboid(context, toolId, {
        "corner1" : vector(4, -1, 4) * millimeter,
        "corner2" : vector(6, 11, 6) * millimeter
    });
    booleanBodies(context, id + "cut", {
        "operationType" : BooleanOperationType.SUBTRACTION,
        "targets" : target,
        "tools" : qCreatedBy(toolId, EntityType.BODY)
    });
}

export function markedFaces(context is Context, id is Id) returns map
{
    var marked = [];
    var unmarked = 0;
    const faces = evaluateQuery(context, qOwnedByBody(qCreatedBy(id + "target", EntityType.BODY), EntityType.FACE));
    for (var face in faces)
    {
        const value = getAttribute(context, { "entity" : face, "name" : "faceMark" });
        if (value != undefined)
            marked = append(marked, face);
        else
            unmarked += 1;
    }
    return {
        "bodyMark" : getAttribute(context, {
            "entity" : qCreatedBy(id + "target", EntityType.BODY),
            "name" : "bodyMark"
        }),
        "marked" : marked,
        "unmarked" : unmarked
    };
}

export function propertyRoundTrip(context is Context) returns map
{
    const id = makeId("properties");
    cube(context, id);
    const body = qCreatedBy(id, EntityType.BODY);
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "before" });
    const feature = makeId("propertyAbort");
    startFeature(context, feature, {});
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "after" });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.APPEARANCE, "value" : color(0.1, 0.2, 0.3, 0.4) });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.MATERIAL, "value" : material("steel", 7.85 * gram / centimeter ^ 3) });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.REVISION, "value" : "A" });
    abortFeature(context, feature);
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.APPEARANCE, "value" : color(0.1, 0.2, 0.3, 0.4) });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.MATERIAL, "value" : material("steel", 7.85 * gram / centimeter ^ 3) });
    return {
        "name" : getProperty(context, { "entity" : body, "propertyType" : PropertyType.NAME }),
        "appearance" : getProperty(context, { "entity" : body, "propertyType" : PropertyType.APPEARANCE }),
        "material" : getProperty(context, { "entity" : body, "propertyType" : PropertyType.MATERIAL }),
        "revision" : getProperty(context, { "entity" : body, "propertyType" : PropertyType.REVISION })
    };
}

export function variableRoundTrip(context is Context) returns map
{
    assignVariable(context, makeId("answer"), {
        "mode" : VariableMode.ASSIGNED,
        "variableType" : VariableType.ANY,
        "name" : "answer",
        "anyValue" : 42,
        "description" : "the answer"
    });
    setVariable(context, "answer", { "nested" : [1, 2] }, "replacement");
    const lookup = makeLookupFunction(context, makeId("lookup"));
    const feature = makeId("variableAbort");
    startFeature(context, feature, {});
    setVariable(context, "answer", "temporary");
    setVariable(context, "temporary", true);
    abortFeature(context, feature);
    return {
        "answer" : getVariable(context, "answer"),
        "lookup" : lookup("answer"),
        "all" : getAllVariables(context),
        "default" : getVariable(context, "missing", 99),
        "temporary" : getVariable(context, "temporary", "rolled back")
    };
}

export function missingVariable(context is Context)
{
    return getVariable(context, "missing");
}

function translationValues(value is Transform) returns array
{
    return [value.translation[0].value, value.translation[1].value, value.translation[2].value];
}

export function patternRoundTrip(context is Context) returns map
{
    const outside = getFullPatternTransform(context);
    const patternId = makeId("patternData");
    setPatternData(context, patternId, RecordPatternType.LINEAR, [vector(1, 0, 0)]);
    const outer = makeId("pattern") + "outer";
    const inner = outer + "inner";
    const outerTransform = transform(diagonalMatrix([2, 2, 2]), vector(1, 0, 0) * meter);
    const innerTransform = transform(identityMatrix(3), vector(3, 4, 0) * meter);
    setFeaturePatternInstanceData(context, outer, { "transform" : outerTransform });
    opPoint(context, outer + "point", { "point" : vector(0, 0, 0) * meter });
    setFeaturePatternInstanceData(context, inner, { "transform" : innerTransform });
    opPoint(context, inner + "point", { "point" : vector(0, 0, 0) * meter });
    const full = getFullPatternTransform(context);
    const inside = isInFeaturePattern(context);
    const outerRemainder = getRemainderPatternTransform(context, {
        "references" : qCreatedBy(outer + "point", EntityType.BODY)
    });
    const innerRemainder = getRemainderPatternTransform(context, {
        "references" : qCreatedBy(inner, EntityType.BODY)
    });
    const emptyRemainder = getRemainderPatternTransform(context, { "references" : qNothing() });
    unsetFeaturePatternInstanceData(context, inner);
    const afterInnerPop = getFullPatternTransform(context);
    unsetFeaturePatternInstanceData(context, outer);
    return {
        "outside" : translationValues(outside),
        "inside" : inside,
        "full" : translationValues(full),
        "outerRemainder" : translationValues(outerRemainder),
        "innerRemainder" : translationValues(innerRemainder),
        "emptyRemainder" : translationValues(emptyRemainder),
        "afterInnerPop" : translationValues(afterInnerPop),
        "afterOuterPop" : translationValues(getFullPatternTransform(context)),
        "outsideAfter" : isInFeaturePattern(context)
    };
}

export function patternRollback(context is Context) returns map
{
    const aborted = makeId("patternAbort");
    startFeature(context, aborted, {});
    setPatternData(context, aborted, RecordPatternType.CIRCULAR, [vector(0, 0, 1)]);
    setFeaturePatternInstanceData(context, aborted + "instance", {
        "transform" : transform(identityMatrix(3), vector(8, 9, 10) * meter)
    });
    abortFeature(context, aborted);
    const afterAbort = isInFeaturePattern(context);

    const committed = makeId("patternCommit");
    startFeature(context, committed, {});
    setFeaturePatternInstanceData(context, committed + "instance", {
        "transform" : transform(identityMatrix(3), vector(1, 2, 3) * meter)
    });
    endFeature(context, committed);
    return {
        "afterAbort" : afterAbort,
        "afterCommit" : isInFeaturePattern(context),
        "full" : translationValues(getFullPatternTransform(context))
    };
}

export function mismatchedPatternPop(context is Context)
{
    const outer = makeId("mismatch") + "outer";
    const inner = outer + "inner";
    setFeaturePatternInstanceData(context, outer, { "transform" : identityTransform() });
    setFeaturePatternInstanceData(context, inner, { "transform" : identityTransform() });
    unsetFeaturePatternInstanceData(context, outer);
}

export function timers(context is Context)
{
    startTimer("named");
    printTimer("named");
    startTimer();
    printTimer();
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

fn member(value: &Value, name: &str) -> Value {
    value.get(&Value::from(name)).unwrap_or(Value::Undefined)
}

fn numbers(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .map(|array| {
            array
                .iter()
                .map(|value| value.as_number().unwrap_or(f64::NAN))
                .collect()
        })
        .unwrap_or_default()
}

fn assert_numbers(value: &Value, expected: &[f64]) {
    let actual = numbers(value);
    assert_eq!(actual.len(), expected.len(), "{actual:?} != {expected:?}");
    for (actual, expected) in actual.iter().zip(expected) {
        assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
    }
}

#[test]
fn attributes_match_structurally_and_legacy_attributes_can_be_removed() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "attributeRoundTrip", vec![context]).unwrap();

    let before = member(&result, "beforeUnset");
    assert_eq!(member(&before, "rank").as_number(), Some(7.0));
    assert_eq!(
        member(&result, "matching")
            .as_array()
            .and_then(|array| array.first()),
        Some(&before)
    );
    assert_eq!(
        member(&result, "matching")
            .as_array()
            .map(|array| array.len()),
        Some(1)
    );
    assert_eq!(
        member(&result, "rejected")
            .as_array()
            .map(|array| array.len()),
        Some(0)
    );
    assert_eq!(
        member(&result, "legacy")
            .as_array()
            .map(|array| array.len()),
        Some(1)
    );
    assert_eq!(
        member(&result, "legacyRemoved")
            .as_array()
            .map(|array| array.len()),
        Some(0)
    );
    assert!(member(&result, "afterUnset").is_undefined());
    assert!(unhandled(&interp).is_empty(), "{:?}", unhandled(&interp));
}

#[test]
fn attributes_roll_back_atomically_with_their_feature() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "attributeRollback", vec![context]).unwrap();
    assert_eq!(member(&result, "state").as_str(), Some("old"));
    assert!(member(&result, "temporary").is_undefined());
}

#[test]
fn attributes_survive_a_boolean_and_inherit_to_split_faces() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let slot_id = interp.eval_in(&m, "makeId(\"slot\")").unwrap();
    call(
        &mut interp,
        &m,
        "attributedSlot",
        vec![context.clone(), slot_id.clone(), Value::empty_map()],
    )
    .unwrap();

    let ctx = cad(&context);
    let target = ctx.bodies_created_by(&id(&["slot", "target"]));
    let target = *target.first().expect("the boolean target body");
    ctx.edit_body(target, &id(&["slot", "splitFace"]), |brep| {
        let snapshot = brep.inspect(false)?;
        let original = snapshot.faces.first().expect("an original face");
        let split = snapshot.faces.last().expect("a new face to split");
        let tag = original.tag.expect("the original face is tagged");
        brep.set_face_tag(split.index, tag)
    })
    .unwrap();

    let result = call(
        &mut interp,
        &m,
        "markedFaces",
        vec![context.clone(), slot_id],
    )
    .unwrap();

    assert_eq!(member(&result, "bodyMark").as_str(), Some("kept"));
    let marked = member(&result, "marked");
    let marked = marked.as_array().expect("marked face queries");
    assert!(marked.len() > 6, "only {} marked faces", marked.len());
    assert!(member(&result, "unmarked").as_number().unwrap_or(0.0) >= 1.0);

    let ctx = cad(&context);
    let mut split_inherited = 0;
    for face in marked.iter() {
        let transient = member(face, "transientId");
        let entity = transient
            .as_str()
            .and_then(|id| ctx.resolve(id))
            .expect("marked face still resolves");
        let EntityRef::Entity { tag, .. } = entity else {
            panic!("a face query resolved to a body");
        };
        if matches!(
            ctx.creation(tag).map(|record| record.origin),
            Some(CreationOrigin::SplitFrom(_))
        ) {
            split_inherited += 1;
        }
    }
    assert!(split_inherited > 0, "no split face inherited its attribute");
}

#[test]
fn properties_use_std_types_and_roll_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "propertyRoundTrip", vec![context]).unwrap();

    assert_eq!(member(&result, "name").as_str(), Some("before"));
    assert_eq!(
        member(&member(&result, "appearance"), "red").as_number(),
        Some(0.1)
    );
    let material = member(&result, "material");
    assert_eq!(member(&material, "name").as_str(), Some("steel"));
    let density = member(&material, "density");
    let density_value = member(&density, "value").as_number().unwrap_or(0.0);
    assert!((density_value - 7850.0).abs() < 1e-9, "{density_value}");
    assert!(member(&result, "revision").is_undefined());
}

#[test]
fn variables_run_through_variable_fs_and_roll_back() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "variableRoundTrip", vec![context.clone()]).unwrap();

    assert_eq!(
        member(&member(&result, "answer"), "nested")
            .as_array()
            .map(|array| array.len()),
        Some(2)
    );
    assert_eq!(member(&result, "lookup"), member(&result, "answer"));
    assert_eq!(
        member(&member(&result, "all"), "answer"),
        member(&result, "answer")
    );
    assert_eq!(member(&result, "default").as_number(), Some(99.0));
    assert_eq!(member(&result, "temporary").as_str(), Some("rolled back"));
    assert_eq!(
        cad(&context).variables().get("answer"),
        Some(&member(&result, "answer"))
    );

    let error =
        call(&mut interp, &m, "missingVariable", vec![context]).expect_err("missing variable");
    assert!(error.to_string().contains("missing"), "{error}");
}

#[test]
fn feature_patterns_compose_nested_transforms_and_compute_remainders() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "patternRoundTrip", vec![context.clone()]).unwrap();

    assert_numbers(&member(&result, "outside"), &[0.0, 0.0, 0.0]);
    assert_eq!(member(&result, "inside"), Value::Bool(true));
    assert_numbers(&member(&result, "full"), &[7.0, 8.0, 0.0]);
    assert_numbers(&member(&result, "outerRemainder"), &[6.0, 8.0, 0.0]);
    assert_numbers(&member(&result, "innerRemainder"), &[0.0, 0.0, 0.0]);
    assert_numbers(&member(&result, "emptyRemainder"), &[7.0, 8.0, 0.0]);
    assert_numbers(&member(&result, "afterInnerPop"), &[1.0, 0.0, 0.0]);
    assert_numbers(&member(&result, "afterOuterPop"), &[0.0, 0.0, 0.0]);
    assert_eq!(member(&result, "outsideAfter"), Value::Bool(false));
    let pattern_data = cad(&context).pattern_data(&id(&["patternData"]));
    assert_eq!(
        pattern_data
            .as_ref()
            .map(|data| member(data, "recordPatternType").to_fs_string()),
        Some("LINEAR".to_string())
    );
}

#[test]
fn feature_patterns_and_their_data_roll_back_and_close_with_features() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let result = call(&mut interp, &m, "patternRollback", vec![context.clone()]).unwrap();
    assert_eq!(member(&result, "afterAbort"), Value::Bool(false));
    assert_eq!(member(&result, "afterCommit"), Value::Bool(false));
    assert_numbers(&member(&result, "full"), &[0.0, 0.0, 0.0]);
    assert!(cad(&context).pattern_data(&id(&["patternAbort"])).is_none());
    assert!(cad_kernel(&interp).stubs_used().is_empty());
}

#[test]
fn a_pattern_pop_requires_the_innermost_instance() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    let error =
        call(&mut interp, &m, "mismatchedPatternPop", vec![context]).expect_err("mismatched pop");
    assert!(error.to_string().contains("innermost"), "{error}");
}

#[test]
fn timers_run_through_debug_fs_and_only_print_timer_remains_a_batch_stub() {
    let _guard = kernel();
    let (mut interp, m) = main_module();
    let context = interp.eval_in(&m, "newContextWithDefaults()").unwrap();
    call(&mut interp, &m, "timers", vec![context]).unwrap();
    assert!(cad_kernel(&interp).timer_elapsed("named").is_some());
    assert!(cad_kernel(&interp).timer_elapsed("").is_some());
    assert!(cad_kernel(&interp).timer_elapsed("missing").is_none());
    assert_eq!(
        cad_kernel(&interp).stubs_used(),
        [("@printTimer".to_string(), 2)]
    );
    for real in [
        "@getAttributes",
        "@getFullPatternTransform",
        "@getRemainderPatternTransform",
        "@isInFeaturePattern",
    ] {
        assert!(!fs_kernel::stubs::is_builtin(real), "still stubbed: {real}");
    }
    assert!(fs_kernel::stubs::is_builtin("@printTimer"));
}
