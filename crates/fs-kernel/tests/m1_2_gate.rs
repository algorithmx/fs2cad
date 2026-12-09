//! Stage M1.2 gate: std query engine, operation ids, and deterministic ordering.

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
use fs_interp::{ErrorKind, Interp, Value};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/boolean.fs", version : "");
import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/evaluate.fs", version : "");
import(path : "onshape/std/extrude.fs", version : "");
import(path : "onshape/std/feature.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/query.fs", version : "");
import(path : "onshape/std/sketch.fs", version : "");
import(path : "onshape/std/surfaceGeometry.fs", version : "");
import(path : "onshape/std/transform.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

const GATE = makeId("gate");

export function buildCuboid(context is Context)
{
    fCuboid(context, GATE + "cuboid", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 20, 30) * millimeter
            });
}

export function operationFacts(context is Context) returns map
{
    const bodies = qCreatedBy(GATE + "cuboid", EntityType.BODY);
    const faces = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE);
    const before = @lastOperationId(context) as Id;
    const beforeActive = @getLastActiveId(context) as Id;
    const beforeModifying = lastModifyingOperationId(context, faces);
    const move = GATE + "move";

    startFeature(context, move);
    const opened = @getLastActiveId(context) as Id;
    opTransform(context, move + "shift", {
                "bodies" : bodies,
                "transform" : transform(vector(5, 0, 0) * millimeter)
            });
    const moved = @lastOperationId(context) as Id;
    const movedActive = @getLastActiveId(context) as Id;
    const movedModifying = lastModifyingOperationId(context, faces);
    abortFeature(context, move);

    const restored = @lastOperationId(context) as Id;
    const restoredActive = @getLastActiveId(context) as Id;
    const restoredModifying = lastModifyingOperationId(context, faces);
    startFeature(context, move);
    const reopened = @getLastActiveId(context) as Id;
    abortFeature(context, move);
    return {
        "before" : before,
        "beforeActive" : beforeActive,
        "beforeModifying" : beforeModifying,
        "opened" : opened,
        "moved" : moved,
        "movedActive" : movedActive,
        "movedModifying" : movedModifying,
        "restored" : restored,
        "restoredActive" : restoredActive,
        "restoredModifying" : restoredModifying,
        "reopened" : reopened
    };
}

export function emptyModifierThrows(context is Context) returns boolean
{
    try silent
    {
        lastModifyingOperationId(context, qNothing());
    }
    catch (e)
    {
        return true;
    }
    return false;
}

export function buildCopy(context is Context)
{
    fCuboid(context, GATE + "copy", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 20, 30) * millimeter
            });
}

export function buildCylinder(context is Context)
{
    fCylinder(context, GATE + "cylinder", {
                "bottomCenter" : vector(40, 0, 0) * millimeter,
                "topCenter" : vector(40, 0, 30) * millimeter,
                "radius" : 5 * millimeter
            });
}

function rectangleSketch(context is Context, sketchId is Id, withHole is boolean)
{
    const sketch = newSketchOnPlane(context, sketchId, { "sketchPlane" : XY_PLANE });
    skRectangle(sketch, "rectangle", {
                "firstCorner" : vector(0, 0) * millimeter,
                "secondCorner" : vector(40, 30) * millimeter
            });
    if (withHole)
    {
        skLineSegment(sketch, "holeBottom", {
                    "start" : vector(15, 10) * millimeter,
                    "end" : vector(25, 10) * millimeter
                });
        skArc(sketch, "holeRight", {
                    "start" : vector(25, 10) * millimeter,
                    "mid" : vector(30, 15) * millimeter,
                    "end" : vector(25, 20) * millimeter
                });
        skLineSegment(sketch, "holeTop", {
                    "start" : vector(25, 20) * millimeter,
                    "end" : vector(15, 20) * millimeter
                });
        skArc(sketch, "holeLeft", {
                    "start" : vector(15, 20) * millimeter,
                    "mid" : vector(10, 15) * millimeter,
                    "end" : vector(15, 10) * millimeter
                });
    }
    skSolve(sketch);
}

export function buildPlate(context is Context)
{
    const id = GATE + "plate";
    rectangleSketch(context, id + "sketch", true);
    extrude(context, id + "extrude", {
                "entities" : qSketchRegion(id + "sketch"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}

function count(context is Context, query is Query) returns number
{
    return evaluateQueryCount(context, query);
}

const CUBE_FACES = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE);
const CUBE_EDGES = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.EDGE);
const CUBE_VERTICES = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.VERTEX);
const CUBE_BODY = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.BODY);

export function adjacencyFacts(context is Context) returns map
{
    const seed = qNthElement(CUBE_FACES, 0);
    const copyVertices = qCreatedBy(GATE + "copy" + "extrude", EntityType.VERTEX);
    return {
        "edgeFaces" : count(context, qEdgeAdjacent(seed, EntityType.FACE)),
        "edgeEdges" : count(context, qEdgeAdjacent(seed, EntityType.EDGE)),
        "vertexFaces" : count(context, qVertexAdjacent(seed, EntityType.FACE)),
        "vertexEdges" : count(context, qVertexAdjacent(seed, EntityType.EDGE)),
        "vertexVertices" : count(context, qVertexAdjacent(seed, EntityType.VERTEX)),
        "unique" : count(context, qUniqueVertices(qUnion([CUBE_VERTICES, copyVertices]))),
        "parallelZ" : count(context, qParallelEdges(CUBE_EDGES, vector(0, 0, 1))),
        "parallelToFirst" : count(context, qParallelEdges(qNthElement(CUBE_EDGES, 0))),
        "parallelToQuery" : count(context, qParallelEdges(CUBE_EDGES, qNthElement(CUBE_EDGES, 0))),
        "coincident" : count(context, qCoincidentFilter(CUBE_FACES, qCreatedBy(GATE + "copy" + "extrude", EntityType.FACE))),
        "notCoincident" : count(context, qCoincidentFilter(CUBE_FACES, qCreatedBy(GATE + "cylinder" + "extrude", EntityType.FACE)))
    };
}

export function geometricFacts(context is Context) returns map
{
    const cylinderFaces = qCreatedBy(GATE + "cylinder" + "extrude", EntityType.FACE);
    return {
        "parallelPlanes" : count(context, qParallelPlanes(CUBE_FACES, vector(0, 0, 1))),
        "sameNormal" : count(context, qParallelPlanes(CUBE_FACES, vector(0, 0, 1), false)),
        "planesAlongZ" : count(context, qPlanesParallelToDirection(CUBE_FACES, vector(0, 0, 1))),
        "facesAlongZ" : count(context, qFacesParallelToDirection(cylinderFaces, vector(0, 0, 1))),
        "insideBody" : count(context, qContainsPoint(CUBE_BODY, vector(5, 10, 15) * millimeter)),
        "onFace" : count(context, qContainsPoint(CUBE_FACES, vector(5, 10, 30) * millimeter)),
        "onEdge" : count(context, qContainsPoint(CUBE_EDGES, vector(0, 10, 30) * millimeter)),
        "closestFace" : evaluateQuery(context, qClosestTo(CUBE_FACES, vector(5, 10, 100) * millimeter)),
        "closestVertex" : evaluateQuery(context, qClosestTo(CUBE_VERTICES, vector(0, 0, 31) * millimeter)),
        "farthest" : evaluateQuery(context, qFarthestAlong(CUBE_VERTICES, vector(0, 0, 1))),
        "farthestFace" : evaluateQuery(context, qFarthestAlong(CUBE_FACES, vector(0, 0, 1))),
        "topFace" : evaluateQuery(context, qParallelPlanes(CUBE_FACES, vector(0, 0, 1), false)),
        "sideFace" : evaluateQuery(context, qParallelPlanes(CUBE_FACES, vector(1, 0, 0), false)),
        "bottomFace" : evaluateQuery(context, qParallelPlanes(CUBE_FACES, vector(0, 0, -1), false)),
        "farthestSideVsBottom" : evaluateQuery(context, qFarthestAlong(qUnion([qParallelPlanes(CUBE_FACES, vector(1, 0, 0), false), qParallelPlanes(CUBE_FACES, vector(0, 0, -1), false)]), vector(0, 0, 1)))
    };
}

export function plateFacts(context is Context) returns map
{
    const plateBody = qCreatedBy(GATE + "plate" + "extrude", EntityType.BODY);
    const plateFaces = qCreatedBy(GATE + "plate" + "extrude", EntityType.FACE);
    return {
        "facesAlongZ" : count(context, qFacesParallelToDirection(plateFaces, vector(0, 0, 1))),
        "insidePlate" : count(context, qContainsPoint(plateBody, vector(5, 5, 5) * millimeter)),
        "insideHole" : count(context, qContainsPoint(plateBody, vector(20, 15, 5) * millimeter)),
        "onHole" : count(context, qContainsPoint(plateFaces, vector(20, 15, 10) * millimeter)),
        "extruded" : count(context, qGeometry(plateFaces, GeometryType.EXTRUDED)),
        "revolved" : count(context, qGeometry(plateFaces, GeometryType.REVOLVED)),
        "closestHoledFace" : count(context, qClosestTo(plateFaces, vector(5, 5, 100) * millimeter))
    };
}

export function capFacts(context is Context) returns map
{
    const id = GATE + "cuboid" + "extrude";
    const cylinder = GATE + "cylinder" + "extrude";
    return {
        "startFaces" : count(context, qCapEntity(id, CapType.START, EntityType.FACE)),
        "startAtBottom" : count(context, qContainsPoint(qCapEntity(id, CapType.START, EntityType.FACE), vector(5, 10, 0) * millimeter)),
        "endAtTop" : count(context, qContainsPoint(qCapEntity(id, CapType.END, EntityType.FACE), vector(5, 10, 30) * millimeter)),
        "endFaces" : count(context, qCapEntity(id, CapType.END, EntityType.FACE)),
        "eitherFaces" : count(context, qCapEntity(id, CapType.EITHER, EntityType.FACE)),
        "capZ" : count(context, qParallelPlanes(qCapEntity(id, CapType.EITHER, EntityType.FACE), vector(0, 0, 1))),
        "startIds" : evaluateQuery(context, qCapEntity(id, CapType.START, EntityType.FACE)),
        "endIds" : evaluateQuery(context, qCapEntity(id, CapType.END, EntityType.FACE)),
        "nonCapFaces" : count(context, qNonCapEntity(id, EntityType.FACE)),
        "startEdges" : count(context, qCapEntity(id, CapType.START, EntityType.EDGE)),
        "endEdges" : count(context, qCapEntity(id, CapType.END, EntityType.EDGE)),
        "nonCapEdges" : count(context, qNonCapEntity(id, EntityType.EDGE)),
        "startVertices" : count(context, qCapEntity(id, CapType.START, EntityType.VERTEX)),
        "endVertices" : count(context, qCapEntity(id, CapType.END, EntityType.VERTEX)),
        "cylinderCaps" : count(context, qCapEntity(cylinder, CapType.EITHER, EntityType.FACE)),
        "cylinderNonCaps" : count(context, qNonCapEntity(cylinder, EntityType.FACE)),
        "plateCaps" : count(context, qCapEntity(GATE + "plate" + "extrude", CapType.EITHER, EntityType.FACE)),
        "plateNonCaps" : count(context, qNonCapEntity(GATE + "plate" + "extrude", EntityType.FACE)),
        "plateCapEdges" : count(context, qCapEntity(GATE + "plate" + "extrude", CapType.EITHER, EntityType.EDGE)),
        "plateCapNormals" : count(context, qParallelPlanes(qCapEntity(GATE + "plate" + "extrude", CapType.EITHER, EntityType.FACE), vector(0, 0, 1))),
        "plateStartEdgeIds" : evaluateQuery(context, qCapEntity(GATE + "plate" + "extrude", CapType.START, EntityType.EDGE)),
        "plateEndEdgeIds" : evaluateQuery(context, qCapEntity(GATE + "plate" + "extrude", CapType.END, EntityType.EDGE))
    };
}

export function trackingFacts(context is Context) returns map
{
    const caps = qParallelPlanes(CUBE_FACES, vector(0, 0, 1));
    const move = GATE + "trackingMove";
    const tracked = startTracking(context, caps);
    const identity = startTrackingIdentity(context, caps);
    startFeature(context, move);
    opTransform(context, move + "shift", {
                "bodies" : CUBE_BODY,
                "transform" : transform(vector(1, 0, 0) * millimeter)
            });
    endFeature(context, move);
    const afterMove = evaluateQuery(context, tracked);
    const identityAfterMove = evaluateQuery(context, identity);
    const late = startTracking(context, { "subquery" : identity });
    const lateAfterMove = evaluateQuery(context, late);
    fCylinder(context, GATE + "trackedDrill", {
                "bottomCenter" : vector(5, 10, -1) * millimeter,
                "topCenter" : vector(5, 10, 31) * millimeter,
                "radius" : 2 * millimeter
            });
    booleanBodies(context, GATE + "trackedBoolean", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : CUBE_BODY,
                "tools" : qCreatedBy(GATE + "trackedDrill", EntityType.BODY)
            });
    return {
        "afterMove" : afterMove,
        "identityAfterMove" : identityAfterMove,
        "lateAfterMove" : lateAfterMove,
        "afterCut" : evaluateQuery(context, tracked),
        "booleanModifier" : lastModifyingOperationId(context, caps),
        "emptySplit" : count(context, qSplitBy(GATE + "noSplit", EntityType.FACE, false)),
        "attributes" : count(context, qHasAttribute("marker")),
        "attributeValue" : count(context, qHasAttributeWithValue("marker", { "kind" : "gate" })),
        "attributePattern" : count(context, qHasAttributeWithValueMatching("marker", { "kind" : "gate" })),
        "legacyAttribute" : count(context, qAttributeQuery({ "kind" : "gate" }))
    };
}

export function partialTrackingUnsupported(context is Context) returns array
{
    const tracked = startTracking(context, {
                "subquery" : CUBE_FACES,
                "trackPartialDependency" : true
            });
    return evaluateQuery(context, tracked);
}

export function bodyCoincidenceUnsupported(context is Context) returns array
{
    return evaluateQuery(context, qCoincidentFilter(CUBE_BODY, qCreatedBy(GATE + "copy" + "extrude", EntityType.BODY)));
}

export function splineFarthestUnsupported(context is Context) returns array
{
    const curves = qGeometry(qCreatedBy(GATE + "plate" + "extrude", EntityType.EDGE), GeometryType.OTHER_CURVE);
    return evaluateQuery(context, qFarthestAlong(curves, vector(1, 0, 0)));
}

export function shortCircuitFacts(context is Context) returns map
{
    const unsupported = makeQuery({ "queryType" : QueryType.INTERSECTS_LINE });
    return {
        "unionStops" : isQueryEmpty(context, qUnion([qEverything(), unsupported])),
        "intersectionStops" : count(context, qIntersection([qNothing(), unsupported])),
        "subtractionStops" : isQueryEmpty(context, qSubtraction(qNothing(), unsupported))
    };
}

export function orderedQueries(context is Context) returns map
{
    const plateFaces = qCreatedBy(GATE + "plate" + "extrude", EntityType.FACE);
    return {
        "created" : evaluateQuery(context, CUBE_FACES),
        "union" : evaluateQuery(context, qUnion([CUBE_VERTICES, CUBE_EDGES, CUBE_FACES])),
        "intersection" : evaluateQuery(context, qIntersection([qUnion([CUBE_FACES, plateFaces]), CUBE_FACES])),
        "subtraction" : evaluateQuery(context, qSubtraction(qUnion([CUBE_FACES, plateFaces]), plateFaces)),
        "nth" : evaluateQuery(context, qNthElement(CUBE_FACES, -2)),
        "largest" : evaluateQuery(context, qLargest(CUBE_FACES)),
        "smallest" : evaluateQuery(context, qSmallest(CUBE_FACES)),
        "closest" : evaluateQuery(context, qClosestTo(CUBE_FACES, vector(5, 10, 100) * millimeter)),
        "farthest" : evaluateQuery(context, qFarthestAlong(CUBE_VERTICES, vector(0, 0, 1))),
        "extruded" : evaluateQuery(context, qGeometry(plateFaces, GeometryType.EXTRUDED))
    };
}
"#;

type Loaded = (Interp, Rc<ModuleEnv>);

fn start() -> (Loaded, Value) {
    let mut loaded = load(SRC);
    let context = loaded
        .0
        .eval_in(&loaded.1, "newContextWithDefaults()")
        .unwrap();
    (loaded, context)
}

fn fs(loaded: &mut Loaded, context: &Value, function: &str) -> Value {
    call(&mut loaded.0, &loaded.1, function, vec![context.clone()])
        .unwrap_or_else(|error| panic!("{function}: {error}"))
}

fn member<'a>(value: &'a Value, key: &str) -> &'a Value {
    value
        .as_map()
        .and_then(|map| map.get(&Value::from(key)))
        .unwrap()
}

fn id_parts(value: &Value) -> Vec<String> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|part| part.as_str().unwrap().to_string())
        .collect()
}

fn number(facts: &Value, key: &str) -> f64 {
    member(facts, key).as_number().unwrap()
}

fn transient_ids(value: &Value) -> Vec<String> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|query| member(query, "transientId").as_str().unwrap().to_string())
        .collect()
}

#[test]
fn operation_ids_follow_successful_operations_and_abort_restores_history() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    let facts = fs(&mut loaded, &context, "operationFacts");
    let created = id(&["gate", "cuboid", "extrude"]);
    let opened = id(&["gate", "move"]);
    let moved = id(&["gate", "move", "shift"]);
    for key in ["before", "beforeActive", "restored", "restoredActive"] {
        assert_eq!(id_parts(member(&facts, key)), created, "{key}");
    }
    for key in ["opened", "reopened"] {
        assert_eq!(id_parts(member(&facts, key)), opened, "{key}");
    }
    for key in ["moved", "movedActive"] {
        assert_eq!(id_parts(member(&facts, key)), moved, "{key}");
    }
    assert!(
        unhandled(&loaded.0).is_empty(),
        "{:?}",
        unhandled(&loaded.0)
    );
    assert!(cad(&context).open_features().is_empty());
}

#[test]
fn last_modifying_ids_survive_creator_queries_and_roll_back_with_geometry() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    let facts = fs(&mut loaded, &context, "operationFacts");
    let created = id(&["gate", "cuboid", "extrude"]);
    assert_eq!(id_parts(member(&facts, "beforeModifying")), created);
    assert_eq!(id_parts(member(&facts, "restoredModifying")), created);
    assert_eq!(
        id_parts(member(&facts, "movedModifying")),
        id(&["gate", "move", "shift"])
    );
    assert!(fs(&mut loaded, &context, "emptyModifierThrows").as_bool() == Some(true));
}

#[test]
fn adjacency_parallelism_and_coincidence_come_from_std_queries() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    for build in ["buildCuboid", "buildCopy", "buildCylinder"] {
        fs(&mut loaded, &context, build);
    }
    let facts = fs(&mut loaded, &context, "adjacencyFacts");
    for (key, expected) in [
        ("edgeFaces", 4.0),
        ("edgeEdges", 4.0),
        ("vertexFaces", 4.0),
        ("vertexEdges", 8.0),
        ("vertexVertices", 4.0),
        ("unique", 8.0),
        ("parallelZ", 4.0),
        ("parallelToFirst", 4.0),
        ("parallelToQuery", 4.0),
        ("coincident", 6.0),
        ("notCoincident", 0.0),
    ] {
        assert_eq!(number(&facts, key), expected, "{key}: {facts}");
    }
}

#[test]
fn plane_and_spatial_queries_use_geometry_and_deterministic_ties() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    fs(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "geometricFacts");
    for (key, expected) in [
        ("parallelPlanes", 2.0),
        ("sameNormal", 1.0),
        ("planesAlongZ", 4.0),
        ("facesAlongZ", 1.0),
        ("insideBody", 1.0),
        ("onFace", 1.0),
        ("onEdge", 1.0),
    ] {
        assert_eq!(number(&facts, key), expected, "{key}: {facts}");
    }
    assert_eq!(transient_ids(member(&facts, "closestFace")).len(), 1);
    assert_eq!(transient_ids(member(&facts, "closestVertex")).len(), 1);
    assert_eq!(transient_ids(member(&facts, "farthest")).len(), 4);
    assert_eq!(transient_ids(member(&facts, "farthestFace")).len(), 5);
    assert_eq!(
        transient_ids(member(&facts, "farthestSideVsBottom")),
        transient_ids(member(&facts, "sideFace"))
    );
}

#[test]
fn an_extruded_plate_with_a_hole_handles_containment_and_surface_types() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildPlate");
    let facts = fs(&mut loaded, &context, "plateFacts");
    for (key, expected) in [
        ("facesAlongZ", 8.0),
        ("insidePlate", 1.0),
        ("insideHole", 0.0),
        ("onHole", 0.0),
        ("extruded", 2.0),
        ("revolved", 0.0),
        ("closestHoledFace", 1.0),
    ] {
        assert_eq!(number(&facts, key), expected, "{key}: {facts}");
    }
}

#[test]
fn cap_and_non_cap_queries_cover_faces_edges_and_vertices() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    fs(&mut loaded, &context, "buildCylinder");
    fs(&mut loaded, &context, "buildPlate");
    let facts = fs(&mut loaded, &context, "capFacts");
    for (key, expected) in [
        ("startFaces", 1.0),
        ("startAtBottom", 1.0),
        ("endAtTop", 1.0),
        ("endFaces", 1.0),
        ("eitherFaces", 2.0),
        ("capZ", 2.0),
        ("nonCapFaces", 4.0),
        ("startEdges", 4.0),
        ("endEdges", 4.0),
        ("nonCapEdges", 4.0),
        ("startVertices", 4.0),
        ("endVertices", 4.0),
        ("cylinderCaps", 2.0),
        ("cylinderNonCaps", 1.0),
        ("plateCaps", 2.0),
        ("plateNonCaps", 8.0),
        ("plateCapEdges", 16.0),
        ("plateCapNormals", 2.0),
    ] {
        assert_eq!(number(&facts, key), expected, "{key}: {facts}");
    }
    assert_eq!(transient_ids(member(&facts, "plateStartEdgeIds")).len(), 8);
    assert_eq!(transient_ids(member(&facts, "plateEndEdgeIds")).len(), 8);
}

#[test]
fn tracking_attributes_and_historical_split_queries_follow_std_contracts() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    let facts = fs(&mut loaded, &context, "trackingFacts");
    assert_eq!(
        transient_ids(member(&facts, "afterMove")).len(),
        6,
        "{facts}"
    );
    assert_eq!(
        transient_ids(member(&facts, "identityAfterMove")).len(),
        2,
        "{facts}"
    );
    assert_eq!(transient_ids(member(&facts, "lateAfterMove")).len(), 2);
    assert_eq!(transient_ids(member(&facts, "afterCut")).len(), 6);
    assert_eq!(
        id_parts(member(&facts, "booleanModifier")),
        id(&["gate", "trackedBoolean"])
    );
    for key in [
        "emptySplit",
        "attributes",
        "attributeValue",
        "attributePattern",
        "legacyAttribute",
    ] {
        assert_eq!(number(&facts, key), 0.0, "{key}: {facts}");
    }
}

#[test]
fn count_and_empty_queries_short_circuit_before_unsupported_work() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let facts = fs(&mut loaded, &context, "shortCircuitFacts");
    assert_eq!(member(&facts, "unionStops").as_bool(), Some(false));
    assert_eq!(number(&facts, "intersectionStops"), 0.0);
    assert_eq!(member(&facts, "subtractionStops").as_bool(), Some(true));
    assert!(
        unhandled(&loaded.0).is_empty(),
        "{:?}",
        unhandled(&loaded.0)
    );
}

#[test]
fn two_identical_runs_return_identical_query_ordering() {
    let _guard = kernel();
    let run = || {
        let (mut loaded, context) = start();
        fs(&mut loaded, &context, "buildCuboid");
        fs(&mut loaded, &context, "buildPlate");
        let ordered = fs(&mut loaded, &context, "orderedQueries");
        ordered
            .as_map()
            .unwrap()
            .iter()
            .map(|(key, value)| (key.as_str().unwrap().to_string(), transient_ids(value)))
            .collect::<Vec<_>>()
    };
    assert_eq!(run(), run());
}

#[test]
fn direct_edits_update_modifiers_and_aborted_sequence_numbers_are_not_reused() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    let ctx = cad(&context);
    let body = ctx.bodies_created_by(&id(&["gate", "cuboid", "extrude"]))[0];
    let original = id(&["gate", "cuboid", "extrude"]);
    let original_sequence = ctx.operation_sequence();
    let matrix = [
        1.0, 0.0, 0.0, 0.001, // x translation
        0.0, 1.0, 0.0, 0.0, // y
        0.0, 0.0, 1.0, 0.0, // z
        0.0, 0.0, 0.0, 1.0,
    ];
    let edit = id(&["gate", "directEdit"]);

    ctx.start_feature(edit.clone(), None).unwrap();
    ctx.edit_body(body, &edit, |brep| brep.transform_4x4(&matrix))
        .unwrap();
    let aborted_sequence = ctx.operation_sequence();
    assert!(aborted_sequence > original_sequence);
    assert_eq!(ctx.last_operation_id(), Some(edit.clone()));
    assert!(ctx.abort_feature(&edit));
    assert_eq!(ctx.operation_sequence(), original_sequence);
    assert_eq!(ctx.last_operation_id(), Some(original.clone()));
    assert_eq!(
        ctx.last_modifying_operation_id(fs_kernel::EntityRef::Body(body)),
        Some(original.clone())
    );

    ctx.start_feature(edit.clone(), None).unwrap();
    ctx.edit_body(body, &edit, |brep| brep.transform_4x4(&matrix))
        .unwrap();
    assert!(ctx.operation_sequence() > aborted_sequence);
    assert!(ctx.abort_feature(&edit));
    ctx.edit_body(body, &edit, |brep| brep.transform_4x4(&matrix))
        .unwrap();
    assert_eq!(ctx.last_operation_id(), Some(edit.clone()));
    assert_eq!(
        ctx.last_modifying_operation_id(fs_kernel::EntityRef::Body(body)),
        Some(edit.clone())
    );
    for (body, tag) in ctx.entities_created_by(&original, fs_kernel::EntityKind::Face) {
        assert_eq!(
            ctx.last_modifying_operation_id(fs_kernel::EntityRef::Entity {
                body,
                kind: fs_kernel::EntityKind::Face,
                tag,
            }),
            Some(edit.clone())
        );
    }
}

#[test]
fn unsupported_tracking_and_coincidence_are_explicit_errors() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    fs(&mut loaded, &context, "buildCopy");
    fs(&mut loaded, &context, "buildPlate");
    for function in [
        "partialTrackingUnsupported",
        "bodyCoincidenceUnsupported",
        "splineFarthestUnsupported",
    ] {
        let error =
            call(&mut loaded.0, &loaded.1, function, vec![context.clone()]).expect_err(function);
        assert!(matches!(error.kind, ErrorKind::Unimplemented(_)), "{error}");
    }
}
