//! The gate of stage M1.5 (`work/stages/M1-prismatic-mvp.md`): all 23 Tier 1
//! `ev*` built-ins answer through the real, unmodified standard library's
//! `evaluate.fs` wrappers, on real std-built geometry — `fCuboid`,
//! `fCylinder`, `fSphere`, an extruded plate with a hole, a plate with a
//! tangent (fillet-like) round, and sketch regions — and what they answer is
//! what analysis says.

// Test crate: helper functions may panic and index like the `#[test]`
// functions that `clippy.toml` exempts.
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

use common::{call, kernel, load, near};
use fs_interp::env::ModuleEnv;
use fs_interp::{Interp, Value};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/boolean.fs", version : "");
import(path : "onshape/std/containers.fs", version : "");
import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/coordSystem.fs", version : "");
import(path : "onshape/std/curveGeometry.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/edgeconvexitytype.gen.fs", version : "");
import(path : "onshape/std/error.fs", version : "");
import(path : "onshape/std/evaluate.fs", version : "");
import(path : "onshape/std/extrude.fs", version : "");
import(path : "onshape/std/extrudeCommon.fs", version : "");
import(path : "onshape/std/feature.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/matrix.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/query.fs", version : "");
import(path : "onshape/std/sketch.fs", version : "");
import(path : "onshape/std/surfaceGeometry.fs", version : "");
import(path : "onshape/std/surfacetype.gen.fs", version : "");
import(path : "onshape/std/transform.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

const GATE = makeId("gate");

// ---- The geometry of the gate ----------------------------------------------

export function buildCuboid(context is Context)
{
    fCuboid(context, GATE + "cuboid", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(100, 60, 10) * millimeter
            });
}

export function buildCylinder(context is Context)
{
    fCylinder(context, GATE + "cylinder", {
                "bottomCenter" : vector(200, 0, 0) * millimeter,
                "topCenter" : vector(200, 0, 20) * millimeter,
                "radius" : 10 * millimeter
            });
}

export function buildSphere(context is Context)
{
    fSphere(context, GATE + "sphere", { "radius" : 10 * millimeter });
}

// A plate whose right end is a half-round of radius 5 mm tangent to its long
// sides: the round's cylindrical face blends smoothly into the two flats,
// exactly as a fillet's does.
export function buildRoundedPlate(context is Context)
{
    fCuboid(context, GATE + "round" + "box", {
                "corner1" : vector(300, 0, 0) * millimeter,
                "corner2" : vector(335, 10, 5) * millimeter
            });
    fCylinder(context, GATE + "round" + "cap", {
                "bottomCenter" : vector(335, 5, 0) * millimeter,
                "topCenter" : vector(335, 5, 5) * millimeter,
                "radius" : 5 * millimeter
            });
    booleanBodies(context, GATE + "round" + "join", {
                "operationType" : BooleanOperationType.UNION,
                "tools" : qBodyType(qUnion([qCreatedBy(GATE + "round" + "box", EntityType.BODY),
                                             qCreatedBy(GATE + "round" + "cap", EntityType.BODY)]), BodyType.SOLID)
            });
}

export function buildPlateWithHole(context is Context)
{
    const sk = newSketchOnPlane(context, GATE + "plate" + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sk, "rectangle1", { "firstCorner" : vector(0, 200) * millimeter, "secondCorner" : vector(100, 260) * millimeter });
    skCircle(sk, "circle1", { "center" : vector(50, 230) * millimeter, "radius" : 10 * millimeter });
    skSolve(sk);
    extrude(context, GATE + "plate" + "extrude1", {
                "entities" : qSketchRegion(GATE + "plate" + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}

// A pocket milled into a plate: the floor meets the walls in concave edges.
export function buildPocketPlate(context is Context)
{
    fCuboid(context, GATE + "pocket" + "plate", {
                "corner1" : vector(0, 400, 0) * millimeter,
                "corner2" : vector(100, 460, 10) * millimeter
            });
    fCuboid(context, GATE + "pocket" + "tool", {
                "corner1" : vector(40, 420, 5) * millimeter,
                "corner2" : vector(60, 440, 15) * millimeter
            });
    booleanBodies(context, GATE + "pocket" + "cut", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qBodyType(qCreatedBy(GATE + "pocket" + "plate", EntityType.BODY), BodyType.SOLID),
                "tools" : qBodyType(qCreatedBy(GATE + "pocket" + "tool", EntityType.BODY), BodyType.SOLID)
            });
}

// A sketch that is kept, not extruded: its regions answer evOwnerSketchPlane.
export function buildKeptSketch(context is Context)
{
    const sk = newSketchOnPlane(context, GATE + "kept" + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sk, "rectangle1", { "firstCorner" : vector(0, 300) * millimeter, "secondCorner" : vector(40, 340) * millimeter });
    skSolve(sk);
}

// A plate 0.5 mm thin: two walls closer than the default offset tolerance.
export function buildThinPlate(context is Context)
{
    fCuboid(context, GATE + "thin", {
                "corner1" : vector(300, 300, 0) * millimeter,
                "corner2" : vector(310, 310, 0.5) * millimeter
            });
}

// ---- Queries over it --------------------------------------------------------

function cuboidBody() returns Query
{
    return qEntityFilter(qCreatedBy(GATE + "cuboid", EntityType.BODY), EntityType.BODY);
}

function cuboidFaces() returns Query
{
    return qOwnedByBody(cuboidBody(), EntityType.FACE);
}

function cuboidEdges() returns Query
{
    return qOwnedByBody(cuboidBody(), EntityType.EDGE);
}

function cuboidVertices() returns Query
{
    return qOwnedByBody(cuboidBody(), EntityType.VERTEX);
}

function cylinderBody() returns Query
{
    return qEntityFilter(qCreatedBy(GATE + "cylinder", EntityType.BODY), EntityType.BODY);
}

function cylinderFaces() returns Query
{
    return qOwnedByBody(cylinderBody(), EntityType.FACE);
}

function cylinderEdges() returns Query
{
    return qOwnedByBody(cylinderBody(), EntityType.EDGE);
}

function sideFace() returns Query
{
    return qGeometry(cylinderFaces(), GeometryType.CYLINDER);
}

function circleEdge() returns Query
{
    return qNthElement(qGeometry(cylinderEdges(), GeometryType.CIRCLE), 0);
}

// ---- What the evaluators answer --------------------------------------------

export function lengthFacts(context is Context) returns map
{
    return {
        "allEdges" : evLength(context, { "entities" : cuboidEdges() }),
        "oneEdge" : evLength(context, { "entities" : qNthElement(cuboidEdges(), 0) }),
        "circle" : evLength(context, { "entities" : circleEdge() }),
        "wireBody" : evLength(context, { "entities" : cylinderEdges() }),
        "nothing" : evLength(context, { "entities" : qNothing() })
    };
}

export function lineFact(context is Context) returns map
{
    const edge = qNthElement(qGeometry(cuboidEdges(), GeometryType.LINE), 0);
    const line = evLine(context, { "edge" : edge });
    return {
        "origin" : line.origin,
        "direction" : line.direction,
        "tangentIsLine" : collinearLines(line, evEdgeTangentLine(context, { "edge" : edge, "parameter" : 0.5 }))
    };
}

export function axisFacts(context is Context) returns map
{
    const ofFace = evAxis(context, { "axis" : sideFace() });
    const ofEdge = evAxis(context, { "axis" : circleEdge() });
    return {
        "faceOrigin" : ofFace.origin,
        "faceDirection" : ofFace.direction,
        "edgeOrigin" : ofEdge.origin,
        "edgeDirection" : ofEdge.direction
    };
}

export function boxFacts(context is Context) returns map
{
    const cSys = coordSystem(vector(50, 30, 0) * millimeter, vector(0, 1, 0), vector(0, 0, 1));
    return {
        "tight" : evBox3d(context, { "topology" : cuboidBody() }),
        "loose" : evBox3d(context, { "topology" : cuboidBody(), "tight" : false }),
        "edge" : evBox3d(context, { "topology" : qNthElement(cuboidEdges(), 0) }),
        "circleEdge" : evBox3d(context, { "topology" : circleEdge() }),
        "inCSys" : evBox3d(context, { "topology" : cuboidBody(), "cSys" : cSys })
    };
}

export function planeFacts(context is Context) returns map
{
    var planes = [];
    for (var face in evaluateQuery(context, cuboidFaces()))
    {
        planes = append(planes, evPlane(context, { "face" : face }));
    }
    return {
        "planes" : planes,
        "sketchPlane" : evPlane(context, { "face" : qSketchRegion(GATE + "kept" + "sketch1") })
    };
}

export function mateConnectorFact(context is Context) returns boolean
{
    var caught = false;
    try silent
    {
        evMateConnector(context, { "mateConnector" : qCreatedBy(makeId("Top"), EntityType.FACE) });
    }
    catch (e)
    {
        caught = true;
    }
    return caught;
}

export function ownerSketchPlaneFact(context is Context) returns map
{
    const plane = evOwnerSketchPlane(context, { "entity" : qSketchRegion(GATE + "kept" + "sketch1") });
    var caught = false;
    try silent
    {
        evOwnerSketchPlane(context, { "entity" : cuboidBody() });
    }
    catch (e)
    {
        caught = true;
    }
    return { "plane" : plane, "ofSolidCaught" : caught };
}

export function tangentFacts(context is Context) returns map
{
    const one = evEdgeTangentLine(context, { "edge" : circleEdge(), "parameter" : 0.25 });
    const two = evEdgeTangentLines(context, { "edge" : circleEdge(), "parameters" : [0, 1] });
    const curve = evEdgeTangentLine(context, {
                "edge" : circleEdge(),
                "parameter" : 0.5,
                "arcLengthParameterization" : false
            });
    return {
        "quarter" : { "origin" : one.origin, "direction" : one.direction },
        "array" : [{ "origin" : two[0].origin, "direction" : two[0].direction },
                   { "origin" : two[1].origin, "direction" : two[1].direction }],
        "curve" : { "origin" : curve.origin, "direction" : curve.direction }
    };
}

export function curveDefinitionFacts(context is Context) returns map
{
    const circle = evCurveDefinition(context, { "edge" : circleEdge() });
    const line = evCurveDefinition(context, {
                "edge" : qNthElement(qGeometry(cuboidEdges(), GeometryType.LINE), 0)
            });
    return {
        "circleIsCircle" : circle is Circle,
        "radius" : (circle is Circle) ? circle.radius : 0 * meter,
        "center" : (circle is Circle) ? circle.coordSystem.origin : vector(0, 0, 0) * meter,
        "normal" : (circle is Circle) ? circle.coordSystem.zAxis : vector(0, 0, 0),
        "lineIsLine" : line is Line,
        "lineDirection" : (line is Line) ? line.direction : vector(0, 0, 0)
    };
}

export function surfaceDefinitionFacts(context is Context) returns map
{
    const cylinder = evSurfaceDefinition(context, { "face" : sideFace() });
    const plane = evSurfaceDefinition(context, {
                "face" : qNthElement(qGeometry(cuboidFaces(), GeometryType.PLANE), 0)
            });
    const sphere = evSurfaceDefinition(context, {
                "face" : qOwnedByBody(qEntityFilter(qCreatedBy(GATE + "sphere", EntityType.BODY), EntityType.BODY), EntityType.FACE)
            });
    return {
        "cylinderIsCylinder" : cylinder is Cylinder,
        "radius" : (cylinder is Cylinder) ? cylinder.radius : 0 * meter,
        "axis" : (cylinder is Cylinder) ? cylinder.coordSystem.zAxis : vector(0, 0, 0),
        "cylinderType" : cylinder["surfaceType"] == SurfaceType.CYLINDER,
        "planeIsPlane" : plane is Plane,
        "planeType" : plane["surfaceType"] == SurfaceType.PLANE,
        "sphereIsSphere" : sphere is Sphere,
        "sphereRadius" : (sphere is Sphere) ? sphere.radius : 0 * meter,
        "sphereCenter" : (sphere is Sphere) ? sphere.coordSystem.origin : vector(0, 0, 0) * meter
    };
}

export function faceTangentFacts(context is Context) returns map
{
    const one = evFaceTangentPlane(context, { "face" : sideFace(), "parameter" : vector(0.5, 0.5) });
    const many = evFaceTangentPlanes(context, {
                "face" : sideFace(),
                "parameters" : [vector(0, 0.5), vector(0.5, 0.5)]
            });
    return {
        "origin" : one.origin,
        "normal" : one.normal,
        "x" : one.x,
        "count" : size(many),
        "firstNormal" : many[0].normal
    };
}

export function faceTangentAtEdgeFacts(context is Context) returns map
{
    const plane = evFaceTangentPlaneAtEdge(context, {
                "edge" : circleEdge(),
                "face" : sideFace(),
                "parameter" : 0.25
            });
    return { "origin" : plane.origin, "normal" : plane.normal, "x" : plane.x };
}

export function centroidFacts(context is Context) returns map
{
    return {
        "cuboid" : evApproximateCentroid(context, { "entities" : cuboidBody() }),
        "cylinder" : evApproximateCentroid(context, { "entities" : cylinderBody() }),
        "vertices" : evApproximateCentroid(context, { "entities" : cuboidVertices() })
    };
}

export function massFacts(context is Context) returns map
{
    const cuboid = evApproximateMassProperties(context, {
                "entities" : cuboidBody(),
                "density" : 1000 * kilogram / meter ^ 3
            });
    const cylinder = evApproximateMassProperties(context, {
                "entities" : cylinderBody(),
                "density" : 1000 * kilogram / meter ^ 3
            });
    const framed = evApproximateMassProperties(context, {
                "entities" : cuboidBody(),
                "density" : 1000 * kilogram / meter ^ 3,
                "referenceFrame" : coordSystem(vector(50, 30, 5) * millimeter, vector(1, 0, 0), vector(0, 0, 1))
            });
    return {
        "cuboidMass" : cuboid.mass,
        "cuboidVolume" : cuboid.volume,
        "cuboidCentroid" : cuboid.centroid,
        "cuboidIxx" : cuboid.inertia.value[0][0],
        "cuboidIyy" : cuboid.inertia.value[1][1],
        "cuboidIzz" : cuboid.inertia.value[2][2],
        "cylinderMass" : cylinder.mass,
        "cylinderIxx" : cylinder.inertia.value[0][0],
        "cylinderIzz" : cylinder.inertia.value[2][2],
        "framedCentroid" : framed.centroid,
        "framedIxx" : framed.inertia.value[0][0]
    };
}

export function convexityFacts(context is Context) returns map
{
    const cuboidEdge = evEdgeConvexity(context, { "edge" : qNthElement(cuboidEdges(), 0) });
    const holeEdges = qGeometry(qOwnedByBody(
            qBodyType(qCreatedBy(GATE + "plate", EntityType.BODY), BodyType.SOLID), EntityType.EDGE),
        GeometryType.CIRCLE);
    // A through-hole's rim is a convex edge: the material's angle there is
    // 90 degrees, like any outside corner.
    const hole = evEdgeConvexity(context, { "edge" : qNthElement(holeEdges, 0) });
    // The pocket's floor meets its walls in concave edges.
    var concaveCount = 0;
    var floorCount = 0;
    const pocketEdges = qOwnedByBody(
            qBodyType(qCreatedBy(GATE + "pocket", EntityType.BODY), BodyType.SOLID), EntityType.EDGE);
    for (var pocketEdge in evaluateQuery(context, qGeometry(pocketEdges, GeometryType.LINE)))
    {
        const line = evLine(context, { "edge" : pocketEdge });
        if (abs(line.origin[2] / millimeter - 5) < 0.001)
        {
            floorCount += 1;
            if (evEdgeConvexity(context, { "edge" : pocketEdge }) == EdgeConvexityType.CONCAVE)
            {
                concaveCount += 1;
            }
        }
    }
    // The tangent lines of the rounded plate: its edges that are lines at
    // x = 335 mm, where the round blends into the flats.
    var smoothCount = 0;
    const roundEdges = qOwnedByBody(
            qBodyType(qCreatedBy(GATE + "round", EntityType.BODY), BodyType.SOLID), EntityType.EDGE);
    for (var edge in evaluateQuery(context, qGeometry(roundEdges, GeometryType.LINE)))
    {
        const line = evLine(context, { "edge" : edge });
        const x = line.origin[0] / millimeter;
        if (abs(x - 335) < 0.001)
        {
            if (evEdgeConvexity(context, { "edge" : edge }) == EdgeConvexityType.SMOOTH)
            {
                smoothCount += 1;
            }
        }
    }
    return {
        "cuboidIsConvex" : cuboidEdge == EdgeConvexityType.CONVEX,
        "holeIsConvex" : hole == EdgeConvexityType.CONVEX,
        "concaveCount" : concaveCount,
        "floorCount" : floorCount,
        "smoothCount" : smoothCount
    };
}

export function curvatureFacts(context is Context) returns map
{
    const at = evEdgeCurvature(context, { "edge" : circleEdge(), "parameter" : 0.5 });
    const many = evEdgeCurvatures(context, { "edge" : circleEdge(), "parameters" : [0, 0.25, 0.5] });
    return {
        "curvature" : at.curvature,
        "tangent" : at.frame.zAxis,
        "normal" : at.frame.xAxis,
        "count" : size(many),
        "sameAt0" : many[0].curvature
    };
}

export function planarEdgeFacts(context is Context) returns map
{
    const plane = evPlanarEdge(context, { "edge" : circleEdge() });
    var lineCaught = false;
    try silent
    {
        evPlanarEdge(context, { "edge" : qNthElement(qGeometry(cuboidEdges(), GeometryType.LINE), 0) });
    }
    catch (e)
    {
        lineCaught = true;
    }
    return { "origin" : plane.origin, "normal" : plane.normal, "lineCaught" : lineCaught };
}

export function distanceFacts(context is Context) returns map
{
    const topFace = qNthElement(qGeometry(cuboidFaces(), GeometryType.PLANE), 0);
    const pointToFace = evDistance(context, {
                "side0" : vector(50, 30, 50) * millimeter,
                "side1" : cuboidFaces()
            });
    const pointToEdges = evDistance(context, {
                "side0" : vector(50, 30, 50) * millimeter,
                "side1" : cuboidEdges()
            });
    const farthest = evDistance(context, {
                "side0" : cuboidVertices(),
                "side1" : cuboidVertices(),
                "maximum" : true
            });
    const lineToPoint = evDistance(context, {
                "side0" : line(vector(50, 30, 50) * millimeter, vector(0, 0, 1)),
                "side1" : vector(150, 30, 50) * millimeter
            });
    const bodies = evDistance(context, {
                "side0" : cuboidBody(),
                "side1" : cylinderBody()
            });
    const edgeToPoint = evDistance(context, {
                "side0" : circleEdge(),
                "side1" : vector(200, 0, 100) * millimeter
            });
    return {
        "pointToFace" : pointToFace.distance,
        "facePoint" : pointToFace.sides[1].point,
        "faceParameter" : pointToFace.sides[1].parameter,
        "pointToEdges" : pointToEdges.distance,
        "edgeParameter" : pointToEdges.sides[1].parameter,
        "farthest" : farthest.distance,
        "lineToPoint" : lineToPoint.distance,
        "lineParameter" : lineToPoint.sides[0].parameter,
        "bodies" : bodies.distance,
        "edgeToPoint" : edgeToPoint.distance,
        "edgeToPointParameter" : edgeToPoint.sides[0].parameter
    };
}

export function filletFacts(context is Context) returns map
{
    const roundFace = qGeometry(
            qOwnedByBody(qBodyType(qCreatedBy(GATE + "round", EntityType.BODY), BodyType.SOLID), EntityType.FACE),
            GeometryType.CYLINDER);
    var radius = 0 * meter;
    if (!isQueryEmpty(context, roundFace))
    {
        radius = evFilletRadius(context, { "face" : roundFace });
    }
    var caught = false;
    try silent
    {
        evFilletRadius(context, { "face" : qNthElement(qGeometry(cuboidFaces(), GeometryType.PLANE), 0) });
    }
    catch (e)
    {
        caught = true;
    }
    return { "radius" : radius, "planeCaught" : caught };
}

export function offsetFacts(context is Context) returns map
{
    const thin = evOffsetDetection(context, {
                "bodies" : qEntityFilter(qCreatedBy(GATE + "thin", EntityType.BODY), EntityType.BODY)
            });
    const cuboid = evOffsetDetection(context, {
                "bodies" : cuboidBody(),
                "offsetTolerance" : 200 * millimeter
            });
    return {
        "thinGroups" : size(thin),
        "thinPairs" : (size(thin) > 0) ? size(thin[0].side0) : 0,
        "thinLow" : (size(thin) > 0) ? thin[0].offsetLow : 0 * meter,
        "cuboidGroups" : size(cuboid),
        "cuboidPairs" : (size(cuboid) > 0) ? size(cuboid[0].side0) : 0,
        "cuboidLow" : (size(cuboid) > 0) ? cuboid[0].offsetLow : 0 * meter,
        "cuboidHigh" : (size(cuboid) > 0) ? cuboid[0].offsetHigh : 0 * meter
    };
}
"#;

// ---- in Rust ---------------------------------------------------------------

type Loaded = (Interp, Rc<ModuleEnv>);

fn start() -> (Loaded, Value) {
    let mut loaded = load(SRC);
    let context = loaded
        .0
        .eval_in(&loaded.1, "newContextWithDefaults()")
        .unwrap();
    (loaded, context)
}

fn build(loaded: &mut Loaded, context: &Value, function: &str) {
    call(&mut loaded.0, &loaded.1, function, vec![context.clone()])
        .unwrap_or_else(|error| panic!("{function}: {error}"));
}

fn fs(loaded: &mut Loaded, context: &Value, function: &str) -> Value {
    call(&mut loaded.0, &loaded.1, function, vec![context.clone()])
        .unwrap_or_else(|error| panic!("{function}: {error}"))
}

fn member<'a>(value: &'a Value, key: &str) -> &'a Value {
    value
        .as_map()
        .and_then(|map| map.get(&Value::from(key)))
        .unwrap_or_else(|| panic!("no `{key}` in {value}"))
}

fn flag(value: &Value, key: &str) -> bool {
    member(value, key).as_bool().unwrap()
}

fn number(value: &Value, key: &str) -> f64 {
    member(value, key).as_number().unwrap()
}

/// The number of a quantity the standard library returned, in metres to its
/// power.
fn quantity(value: &Value) -> f64 {
    member(value, "value")
        .as_number()
        .unwrap_or_else(|| panic!("not a quantity: {value}"))
}

fn quantity_of(value: &Value, key: &str) -> f64 {
    quantity(member(value, key))
}

/// A vector of quantities the standard library returned, in metres.
fn lengths(value: &Value) -> Vec<f64> {
    value.as_array().unwrap().iter().map(quantity).collect()
}

/// A unitless vector the standard library returned.
fn numbers(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_number().unwrap())
        .collect()
}

fn lengths_of(value: &Value, key: &str) -> Vec<f64> {
    lengths(member(value, key))
}

fn vector_close(a: &[f64], b: &[f64], tol: f64) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol)
}

const PI: f64 = std::f64::consts::PI;

/// The cuboid of the gate: 100 mm by 60 mm by 10 mm at the origin.
const CUBOID_MAX: [f64; 3] = [0.1, 0.06, 0.01];
/// The cylinder: radius 10 mm, from z = 0 to z = 20 mm, at x = 200 mm.
const CYLINDER_CENTER: [f64; 3] = [0.2, 0.0, 0.0];

#[test]
fn lengths_of_edges_and_wires_are_exact() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "lengthFacts");
    // The cuboid's twelve edges: 4 * (100 + 60 + 10) mm.
    assert!(near(quantity_of(&facts, "allEdges"), 4.0 * 0.17, 1e-9));
    let one = quantity_of(&facts, "oneEdge");
    assert!(
        [0.1, 0.06, 0.01].iter().any(|edge| near(one, *edge, 1e-9)),
        "one edge {one}"
    );
    // The circle: 2 pi r.
    assert!(near(quantity_of(&facts, "circle"), 2.0 * PI * 0.01, 1e-6));
    // The wire query: the cylinder's two circles.
    assert!(near(quantity_of(&facts, "wireBody"), 4.0 * PI * 0.01, 1e-6));
    assert!(quantity_of(&facts, "nothing").abs() <= 1e-12);
}

#[test]
fn a_linear_edge_is_a_line() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    let facts = fs(&mut loaded, &context, "lineFact");
    let origin = lengths_of(&facts, "origin");
    let direction = numbers(member(&facts, "direction"));
    // The origin is on the box, the direction a unit along an axis.
    for (i, o) in origin.iter().enumerate() {
        assert!(*o >= -1e-12 && *o <= CUBOID_MAX[i] + 1e-12, "{origin:?}");
    }
    let norm: f64 = direction.iter().map(|d| d * d).sum::<f64>().sqrt();
    assert!(near(norm, 1.0, 1e-12));
    let axis_aligned = direction.iter().filter(|d| d.abs() > 1e-9).count() == 1;
    assert!(axis_aligned, "{direction:?}");
    // The tangent line at the midpoint of a line is the line.
    assert!(flag(&facts, "tangentIsLine"));
}

#[test]
fn axes_of_cylinders_and_circles() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "axisFacts");
    for key in ["faceDirection", "edgeDirection"] {
        let direction = numbers(member(&facts, key));
        assert!(near(direction[2].abs(), 1.0, 1e-9), "{key}: {direction:?}");
    }
    for key in ["faceOrigin", "edgeOrigin"] {
        let origin = lengths_of(&facts, key);
        assert!(
            near(origin[0], CYLINDER_CENTER[0], 1e-9),
            "{key}: {origin:?}"
        );
        assert!(origin[1].abs() <= 1e-9, "{key}: {origin:?}");
    }
}

#[test]
fn boxes_cover_bodies_edges_and_coordinate_systems() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "boxFacts");
    let tight = member(&facts, "tight");
    assert!(vector_close(
        &lengths_of(tight, "minCorner"),
        &[0.0; 3],
        1e-9
    ));
    assert!(vector_close(
        &lengths_of(tight, "maxCorner"),
        &CUBOID_MAX,
        1e-9
    ));
    let loose = member(&facts, "loose");
    let loose_min = lengths_of(loose, "minCorner");
    let loose_max = lengths_of(loose, "maxCorner");
    for i in 0..3 {
        assert!(loose_min[i] <= 1e-9 && loose_max[i] >= CUBOID_MAX[i] - 1e-9);
    }
    // An edge's box: flat, on the box's boundary.
    let edge = member(&facts, "edge");
    let edge_min = lengths_of(edge, "minCorner");
    let edge_max = lengths_of(edge, "maxCorner");
    for i in 0..3 {
        assert!(edge_min[i] >= -1e-9 && edge_max[i] <= CUBOID_MAX[i] + 1e-9);
    }
    let extent: f64 = (0..3).map(|i| edge_max[i] - edge_min[i]).sum();
    assert!(
        [0.1, 0.06, 0.01]
            .iter()
            .any(|edge| near(extent, *edge, 1e-9)),
        "edge extent {extent}"
    );
    // A circle's box: the whole circle, 2r by 2r by 0.
    let circle = member(&facts, "circleEdge");
    let c_min = lengths_of(circle, "minCorner");
    let c_max = lengths_of(circle, "maxCorner");
    assert!(near(c_max[0] - c_min[0], 0.02, 1e-6));
    assert!(near(c_max[1] - c_min[1], 0.02, 1e-6));
    assert!((c_max[2] - c_min[2]).abs() <= 1e-9);
    // The box in a coordinate system at the cuboid's centre with x along +y:
    // x' spans [-30, 30] mm, y' (along -x) spans [-50, 50] mm, z' [0, 10] mm.
    let csys = member(&facts, "inCSys");
    let s_min = lengths_of(csys, "minCorner");
    let s_max = lengths_of(csys, "maxCorner");
    assert!(
        vector_close(&s_min, &[-0.03, -0.05, 0.0], 1e-9),
        "{s_min:?}"
    );
    assert!(vector_close(&s_max, &[0.03, 0.05, 0.01], 1e-9), "{s_max:?}");
}

#[test]
fn planes_of_solid_faces_point_outward() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildKeptSketch");
    let facts = fs(&mut loaded, &context, "planeFacts");
    let planes = member(&facts, "planes").as_array().unwrap().clone();
    assert_eq!(planes.len(), 6);
    let mut found_top = false;
    let mut found_bottom = false;
    for plane in planes.iter() {
        let normal = numbers(member(plane, "normal"));
        let origin = lengths_of(plane, "origin");
        assert!(near(norm_of(&normal), 1.0, 1e-9));
        match (normal[2] > 0.9, normal[2] < -0.9) {
            (true, _) => {
                assert!(near(origin[2], 0.01, 1e-9), "top at {origin:?}");
                found_top = true;
            }
            (_, true) => {
                assert!(near(origin[2], 0.0, 1e-9), "bottom at {origin:?}");
                found_bottom = true;
            }
            _ => {}
        }
        // The x direction lies in the plane.
        let x = numbers(member(plane, "x"));
        assert!(dot(&normal, &x).abs() <= 1e-9);
    }
    assert!(found_top && found_bottom);
    // A sketch's region answers its sketch plane.
    let sketch = member(&facts, "sketchPlane");
    assert!(vector_close(&lengths_of(sketch, "origin"), &[0.0; 3], 1e-9));
    assert!(vector_close(
        &numbers(member(sketch, "normal")),
        &[0.0, 0.0, 1.0],
        1e-9
    ));
}

fn norm_of(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

#[test]
fn a_mate_connector_query_without_mate_connectors_throws_catchably() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let caught = fs(&mut loaded, &context, "mateConnectorFact");
    assert!(caught.as_bool().unwrap());
}

#[test]
fn the_owner_sketch_plane_of_a_region() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildKeptSketch");
    let facts = fs(&mut loaded, &context, "ownerSketchPlaneFact");
    let plane = member(&facts, "plane");
    assert!(vector_close(&lengths_of(plane, "origin"), &[0.0; 3], 1e-9));
    assert!(vector_close(
        &numbers(member(plane, "normal")),
        &[0.0, 0.0, 1.0],
        1e-9
    ));
    assert!(flag(&facts, "ofSolidCaught"));
}

#[test]
fn tangent_lines_on_a_circle_are_radial_orthogonals() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "tangentFacts");
    let center = [CYLINDER_CENTER[0], CYLINDER_CENTER[1]];
    // The first circle edge may be either cap; its height is consistent.
    let cap_z = lengths_of(member(&facts, "quarter"), "origin")[2];
    assert!(near(cap_z, 0.0, 1e-9) || near(cap_z, 0.02, 1e-9));
    let check = |entry: &Value| {
        let origin = lengths_of(entry, "origin");
        let direction = numbers(member(entry, "direction"));
        // On the circle: radius 10 mm about the axis, at the cap's height.
        let radial = [origin[0] - center[0], origin[1] - center[1]];
        assert!(near(norm_of(&radial), 0.01, 1e-9), "{origin:?}");
        assert!(near(origin[2], cap_z, 1e-9), "{origin:?}");
        // The tangent is a unit vector, orthogonal to the radius, horizontal.
        assert!(near(norm_of(&direction), 1.0, 1e-9));
        assert!((radial[0] * direction[0] + radial[1] * direction[1]).abs() <= 1e-6);
        assert!(direction[2].abs() <= 1e-9);
    };
    check(member(&facts, "quarter"));
    let array = member(&facts, "array").as_array().unwrap().clone();
    assert_eq!(array.len(), 2);
    check(&array[0]);
    check(&array[1]);
    // The two ends of a closed circle are the same point.
    let a = lengths_of(&array[0], "origin");
    let b = lengths_of(&array[1], "origin");
    assert!(vector_close(&a, &b, 1e-6));
    check(member(&facts, "curve"));
}

#[test]
fn curve_definitions_are_typed() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "curveDefinitionFacts");
    assert!(flag(&facts, "circleIsCircle"));
    assert!(near(quantity_of(&facts, "radius"), 0.01, 1e-9));
    let center = lengths_of(&facts, "center");
    assert!(near(center[0], 0.2, 1e-9) && near(center[1], 0.0, 1e-9));
    let normal = numbers(member(&facts, "normal"));
    assert!(near(normal[2].abs(), 1.0, 1e-9));
    assert!(flag(&facts, "lineIsLine"));
    let direction = numbers(member(&facts, "lineDirection"));
    assert!(near(norm_of(&direction), 1.0, 1e-9));
}

#[test]
fn surface_definitions_are_typed() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    build(&mut loaded, &context, "buildSphere");
    let facts = fs(&mut loaded, &context, "surfaceDefinitionFacts");
    assert!(flag(&facts, "cylinderIsCylinder"));
    assert!(near(quantity_of(&facts, "radius"), 0.01, 1e-9));
    assert!(near(numbers(member(&facts, "axis"))[2].abs(), 1.0, 1e-9));
    assert!(flag(&facts, "cylinderType"));
    assert!(flag(&facts, "planeIsPlane"));
    assert!(flag(&facts, "planeType"));
    assert!(flag(&facts, "sphereIsSphere"));
    assert!(near(quantity_of(&facts, "sphereRadius"), 0.01, 1e-9));
    assert!(vector_close(
        &lengths_of(&facts, "sphereCenter"),
        &[0.0; 3],
        1e-9
    ));
}

#[test]
fn face_tangent_planes_stand_on_the_surface() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "faceTangentFacts");
    let origin = lengths_of(&facts, "origin");
    let normal = numbers(member(&facts, "normal"));
    let x = numbers(member(&facts, "x"));
    // On the cylinder: 10 mm from the axis.
    let radial = [origin[0] - 0.2, origin[1]];
    assert!(near(norm_of(&radial), 0.01, 1e-9), "{origin:?}");
    // The outward normal is radial; x lies in the tangent plane.
    assert!(near(norm_of(&normal), 1.0, 1e-9));
    assert!(near(
        normal[0] * radial[0] + normal[1] * radial[1],
        0.01,
        1e-6
    ));
    assert!(dot(&normal, &x).abs() <= 1e-9);
    assert_eq!(number(&facts, "count"), 2.0);
    assert!(near(
        norm_of(&numbers(member(&facts, "firstNormal"))),
        1.0,
        1e-9
    ));
}

#[test]
fn face_tangent_planes_at_an_edge_follow_it() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "faceTangentAtEdgeFacts");
    let origin = lengths_of(&facts, "origin");
    let normal = numbers(member(&facts, "normal"));
    let x = numbers(member(&facts, "x"));
    // The origin is on the top circle; the normal is radial and horizontal.
    let radial = [origin[0] - 0.2, origin[1]];
    assert!(near(norm_of(&radial), 0.01, 1e-9), "{origin:?}");
    assert!(
        near(origin[2], 0.0, 1e-9) || near(origin[2], 0.02, 1e-9),
        "{origin:?}"
    );
    assert!(normal[2].abs() <= 1e-6);
    assert!(near(
        normal[0] * radial[0] + normal[1] * radial[1],
        0.01,
        1e-6
    ));
    // The x direction runs along the edge: tangent to the circle.
    assert!((x[0] * radial[0] + x[1] * radial[1]).abs() <= 1e-6);
    assert!(near(norm_of(&x), 1.0, 1e-9));
}

#[test]
fn centroids_of_solids_and_vertices() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "centroidFacts");
    assert!(vector_close(
        &lengths_of(&facts, "cuboid"),
        &[0.05, 0.03, 0.005],
        1e-9
    ));
    assert!(vector_close(
        &lengths_of(&facts, "cylinder"),
        &[0.2, 0.0, 0.01],
        1e-9
    ));
    // The mean of the cuboid's eight vertices is its centre.
    assert!(vector_close(
        &lengths_of(&facts, "vertices"),
        &[0.05, 0.03, 0.005],
        1e-9
    ));
}

#[test]
fn mass_properties_match_analysis() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "massFacts");
    // The cuboid: 100 x 60 x 10 mm at 1000 kg/m^3.
    let volume = 0.1 * 0.06 * 0.01;
    let mass = 1000.0 * volume;
    assert!(near(quantity_of(&facts, "cuboidVolume"), volume, 1e-9));
    assert!(near(quantity_of(&facts, "cuboidMass"), mass, 1e-9));
    assert!(vector_close(
        &lengths_of(&facts, "cuboidCentroid"),
        &[0.05, 0.03, 0.005],
        1e-9
    ));
    // Inertia about the centroid: m/12 * (b^2 + c^2) and so on.
    assert!(near(
        number(&facts, "cuboidIxx"),
        mass / 12.0 * (0.06_f64.powi(2) + 0.01_f64.powi(2)),
        1e-6
    ));
    assert!(near(
        number(&facts, "cuboidIyy"),
        mass / 12.0 * (0.1_f64.powi(2) + 0.01_f64.powi(2)),
        1e-6
    ));
    assert!(near(
        number(&facts, "cuboidIzz"),
        mass / 12.0 * (0.1_f64.powi(2) + 0.06_f64.powi(2)),
        1e-6
    ));
    // The cylinder: pi r^2 h, Izz = m r^2 / 2, Ixx = m (3 r^2 + h^2) / 12.
    let c_volume = PI * 0.01_f64.powi(2) * 0.02;
    let c_mass = 1000.0 * c_volume;
    assert!(near(quantity_of(&facts, "cylinderMass"), c_mass, 1e-6));
    assert!(near(
        number(&facts, "cylinderIzz"),
        0.5 * c_mass * 0.01_f64.powi(2),
        1e-6
    ));
    assert!(near(
        number(&facts, "cylinderIxx"),
        c_mass * (3.0 * 0.01_f64.powi(2) + 0.02_f64.powi(2)) / 12.0,
        1e-6
    ));
    // In the frame at the cuboid's centre the centroid is the origin and the
    // inertia is the centroidal one.
    assert!(vector_close(
        &lengths_of(&facts, "framedCentroid"),
        &[0.0; 3],
        1e-9
    ));
    assert!(near(
        number(&facts, "framedIxx"),
        mass / 12.0 * (0.06_f64.powi(2) + 0.01_f64.powi(2)),
        1e-6
    ));
}

#[test]
fn edge_convexity_classifies_dihedrals() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildPlateWithHole");
    build(&mut loaded, &context, "buildPocketPlate");
    build(&mut loaded, &context, "buildRoundedPlate");
    let facts = fs(&mut loaded, &context, "convexityFacts");
    assert!(flag(&facts, "cuboidIsConvex"));
    assert!(flag(&facts, "holeIsConvex"));
    // Every floor edge of the pocket is concave (SMLib may split them).
    let floor = number(&facts, "floorCount");
    assert!(floor >= 4.0, "floor edges {floor}");
    assert_eq!(number(&facts, "concaveCount"), floor);
    assert_eq!(number(&facts, "smoothCount"), 2.0);
}

#[test]
fn curvatures_of_a_circle_are_one_over_r() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "curvatureFacts");
    assert!(near(quantity_of(&facts, "curvature"), 1.0 / 0.01, 1e-6));
    assert!(near(quantity_of(&facts, "sameAt0"), 1.0 / 0.01, 1e-6));
    assert_eq!(number(&facts, "count"), 3.0);
    let tangent = numbers(member(&facts, "tangent"));
    let normal = numbers(member(&facts, "normal"));
    assert!(near(norm_of(&tangent), 1.0, 1e-9));
    assert!(near(norm_of(&normal), 1.0, 1e-9));
    assert!(dot(&tangent, &normal).abs() <= 1e-6);
    // The normal points along the radius.
    assert!(normal[2].abs() <= 1e-9);
}

#[test]
fn planar_edges_lie_in_their_conic_plane() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "planarEdgeFacts");
    let origin = lengths_of(&facts, "origin");
    let normal = numbers(member(&facts, "normal"));
    assert!(near(origin[0], 0.2, 1e-9) && near(origin[1], 0.0, 1e-9));
    assert!(
        near(origin[2], 0.0, 1e-9) || near(origin[2], 0.02, 1e-9),
        "{origin:?}"
    );
    assert!(near(normal[2].abs(), 1.0, 1e-9));
    // A line is not a planar edge: the error can be caught.
    assert!(flag(&facts, "lineCaught"));
}

#[test]
fn distances_are_pairwise_extrema() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "distanceFacts");
    // A point 40 mm above the cuboid's top.
    assert!(near(quantity_of(&facts, "pointToFace"), 0.04, 1e-9));
    assert!(vector_close(
        &lengths_of(&facts, "facePoint"),
        &[0.05, 0.03, 0.01],
        1e-9
    ));
    // The parameter of a planar face is the zero 2-vector, as documented.
    assert!(vector_close(
        &numbers(member(&facts, "faceParameter")),
        &[0.0, 0.0],
        1e-12
    ));
    // The nearest edge is 30 mm away (to a top edge along x)...
    let to_edges = quantity_of(&facts, "pointToEdges");
    assert!(
        near(to_edges, (0.03_f64.powi(2) + 0.04_f64.powi(2)).sqrt(), 1e-9)
            || near(to_edges, 0.04, 1e-9)
            || near(to_edges, 0.05, 1e-9),
        "point to edges {to_edges}"
    );
    let parameter = number(&facts, "edgeParameter");
    assert!((0.0..=1.0).contains(&parameter));
    // The farthest pair of vertices: the space diagonal.
    assert!(near(
        quantity_of(&facts, "farthest"),
        (0.1_f64.powi(2) + 0.06_f64.powi(2) + 0.01_f64.powi(2)).sqrt(),
        1e-9
    ));
    // A line and a point beside it.
    assert!(near(quantity_of(&facts, "lineToPoint"), 0.1, 1e-9));
    assert!(quantity_of(&facts, "lineParameter").abs() <= 1e-9);
    // The cuboid and the cylinder: 90 mm between their nearest surfaces.
    assert!(near(quantity_of(&facts, "bodies"), 0.09, 1e-6));
    // A point over the axis, 80 or 100 mm from the circle's plane,
    // whichever cap the first circle edge is.
    let to_circle = quantity_of(&facts, "edgeToPoint");
    assert!(
        near(
            to_circle,
            (0.01_f64.powi(2) + 0.08_f64.powi(2)).sqrt(),
            1e-6
        ) || near(to_circle, (0.01_f64.powi(2) + 0.1_f64.powi(2)).sqrt(), 1e-6),
        "edge to point {to_circle}"
    );
    let edge_parameter = number(&facts, "edgeToPointParameter");
    assert!((0.0..=1.0).contains(&edge_parameter));
}

#[test]
fn fillet_radii_are_recognized_on_tangent_rounds() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildRoundedPlate");
    let facts = fs(&mut loaded, &context, "filletFacts");
    assert!(near(quantity_of(&facts, "radius"), 0.005, 1e-6));
    // A flat face is no fillet: the error can be caught.
    assert!(flag(&facts, "planeCaught"));
}

#[test]
fn offset_detection_pairs_parallel_walls() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    build(&mut loaded, &context, "buildCuboid");
    build(&mut loaded, &context, "buildThinPlate");
    let facts = fs(&mut loaded, &context, "offsetFacts");
    // The thin plate: one group, one pair, 0.5 mm apart.
    assert_eq!(number(&facts, "thinGroups"), 1.0);
    assert_eq!(number(&facts, "thinPairs"), 1.0);
    assert!(near(quantity_of(&facts, "thinLow"), 0.0005, 1e-9));
    // The cuboid with a wide tolerance: one group of three pairs.
    assert_eq!(number(&facts, "cuboidGroups"), 1.0);
    assert_eq!(number(&facts, "cuboidPairs"), 3.0);
    assert!(near(quantity_of(&facts, "cuboidLow"), 0.01, 1e-9));
    assert!(near(quantity_of(&facts, "cuboidHigh"), 0.1, 1e-9));
}

#[test]
fn nothing_asked_for_is_unhandled() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    for function in [
        "buildCuboid",
        "buildCylinder",
        "buildSphere",
        "buildRoundedPlate",
        "buildPlateWithHole",
        "buildPocketPlate",
        "buildKeptSketch",
        "buildThinPlate",
    ] {
        build(&mut loaded, &context, function);
    }
    for function in [
        "lengthFacts",
        "lineFact",
        "axisFacts",
        "boxFacts",
        "planeFacts",
        "ownerSketchPlaneFact",
        "tangentFacts",
        "curveDefinitionFacts",
        "surfaceDefinitionFacts",
        "faceTangentFacts",
        "faceTangentAtEdgeFacts",
        "centroidFacts",
        "massFacts",
        "convexityFacts",
        "curvatureFacts",
        "planarEdgeFacts",
        "distanceFacts",
        "filletFacts",
        "offsetFacts",
    ] {
        fs(&mut loaded, &context, function);
    }
    assert!(
        common::unhandled(&loaded.0).is_empty(),
        "{:?}",
        common::unhandled(&loaded.0)
    );
}
