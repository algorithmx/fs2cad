//! The gate of stage M0.4 (`work/stages/M0-vertical-slice.md`): the real,
//! unmodified standard library builds on the kernel from sketches, and what
//! it measures of what it built is what analysis says.
//!
//! * `fCuboid` is a box of the exact volume, area and box.
//! * A sketch of a rectangle and a circle, solved and extruded blind, is a
//!   plate with a through-hole to the volume, area and box of analysis; so is
//!   a rectangle and a circle each extruded from its own sketch, the circle
//!   cut out by `booleanBodies`; and so is a plate a cylinder is cut from.
//! * `fCylinder` is three faces, two edges and no vertex, as Onshape says.
//! * The queries, the evaluators, `opTransform` and `opDeleteBodies` answer
//!   over what was built, and a feature's undo puts everything back.
//! * A builtin that is not built stops the build, `try` or no `try`, and the
//!   stubs a build rests on are counted.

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

use common::{call, context as cad, id, kernel, load, near, unhandled};
use fs_interp::env::ModuleEnv;
use fs_interp::{ErrorKind, Interp, Value};
use fs_kernel::{BodyKind, CadContext, CadKernel};
use std::collections::BTreeSet;
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/boolean.fs", version : "");
import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/curveGeometry.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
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
import(path : "onshape/std/transform.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

// Every feature of the gate is built under an id that is not top level: the
// standard library then rethrows a failure instead of only recording it.
const GATE = makeId("gate");

// The sketch the gate extrudes: a rectangle with a circle in it.
function sketchWithHole(context is Context, id is Id)
{
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(100, 60) * millimeter });
    skCircle(sketch1, "circle1", { "center" : vector(50, 30) * millimeter, "radius" : 10 * millimeter });
    skSolve(sketch1);
}

function sketchRectangle(context is Context, id is Id)
{
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(100, 60) * millimeter });
    skSolve(sketch1);
}

// A plate with a through-hole, straight from the sketch: the hole is a ring
// inside the rectangle, and the extrude sweeps the region between them.
export const plateWithHole = defineFeature(function(context is Context, id is Id, definition is map)
{
    sketchWithHole(context, id);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
});

// The same plate, its hole cut out by a boolean.
export const cutPlate = defineFeature(function(context is Context, id is Id, definition is map)
{
    sketchRectangle(context, id);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
    // A cylinder reaching through the plate.
    fCylinder(context, id + "hole", {
                "bottomCenter" : vector(50, 30, -1) * millimeter,
                "topCenter" : vector(50, 30, 11) * millimeter,
                "radius" : 10 * millimeter
            });
    booleanBodies(context, id + "cut", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qBodyType(qCreatedBy(id + "extrude1", EntityType.BODY), BodyType.SOLID),
                "tools" : qBodyType(qCreatedBy(id + "hole", EntityType.BODY), BodyType.SOLID)
            });
});

// The gate's own chain, in one feature: `newSketch`, `skRectangle`,
// `skCircle`, `skSolve`, `extrude` and `booleanBodies`. A rectangle and a
// circle, each extruded from its own sketch, and the circle cut out.
export const cutPlateOfTwoSketches = defineFeature(function(context is Context, id is Id, definition is map)
{
    sketchRectangle(context, id);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
    const sketch2 = newSketchOnPlane(context, id + "sketch2", { "sketchPlane" : XY_PLANE });
    skCircle(sketch2, "circle1", { "center" : vector(50, 30) * millimeter, "radius" : 10 * millimeter });
    skSolve(sketch2);
    extrude(context, id + "extrude2", {
                "entities" : qSketchRegion(id + "sketch2"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
    booleanBodies(context, id + "cut", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qBodyType(qCreatedBy(id + "extrude1", EntityType.BODY), BodyType.SOLID),
                "tools" : qBodyType(qCreatedBy(id + "extrude2", EntityType.BODY), BodyType.SOLID)
            });
});

// A union whose tools touch each other but not the target: as in Onshape,
// they stay their own bodies.
export const toolsApart = defineFeature(function(context is Context, id is Id, definition is map)
{
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(10, 10, 10) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(20, 0, 0) * millimeter, "corner2" : vector(30, 10, 10) * millimeter });
    fCuboid(context, id + "c", { "corner1" : vector(30, 0, 0) * millimeter, "corner2" : vector(40, 10, 10) * millimeter });
    booleanBodies(context, id + "join", {
                "operationType" : BooleanOperationType.UNION,
                "targets" : qBodyType(qCreatedBy(id + "a", EntityType.BODY), BodyType.SOLID),
                "tools" : qUnion([qCreatedBy(id + "b", EntityType.BODY), qCreatedBy(id + "c", EntityType.BODY)])
            });
});

// A cut that would leave its target in two lumps: not built.
export const cutIntoTwo = defineFeature(function(context is Context, id is Id, definition is map)
{
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 10, 10) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(10, -1, -1) * millimeter, "corner2" : vector(20, 11, 11) * millimeter });
    booleanBodies(context, id + "cut", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qBodyType(qCreatedBy(id + "a", EntityType.BODY), BodyType.SOLID),
                "tools" : qBodyType(qCreatedBy(id + "b", EntityType.BODY), BodyType.SOLID)
            });
});

// Three cubes: two that touch, and one far from both.
export const joinedBlocks = defineFeature(function(context is Context, id is Id, definition is map)
{
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(10, 10, 10) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(10, 0, 0) * millimeter, "corner2" : vector(20, 10, 10) * millimeter });
    fCuboid(context, id + "apart", { "corner1" : vector(50, 0, 0) * millimeter, "corner2" : vector(60, 10, 10) * millimeter });
    booleanBodies(context, id + "join", {
                "operationType" : BooleanOperationType.UNION,
                "tools" : qBodyType(qUnion([qCreatedBy(id + "a", EntityType.BODY),
                                             qCreatedBy(id + "b", EntityType.BODY),
                                             qCreatedBy(id + "apart", EntityType.BODY)]), BodyType.SOLID)
            });
});

// A square extruded the other way, and again from a start depth: the extrude
// of the standard library has both directions.
export const bothWays = defineFeature(function(context is Context, id is Id, definition is map)
{
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(20, 20) * millimeter });
    skSolve(sketch1);
    extrude(context, id + "back", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 5 * millimeter,
                "oppositeDirection" : true
            });
    // Starting 2 mm along the extrude direction: the standard library moves
    // the profile there by the transform it hands `opExtrude`, the offset
    // not being in the opposite direction.
    extrude(context, id + "both", {
                "entities" : qSketchRegion(id + "sketch1"),
                "hasOffset" : true,
                "startOffset" : true,
                "startOffsetBound" : StartOffsetType.BLIND,
                "startOffsetDistance" : 2 * millimeter,
                "startOffsetOppositeDirection" : false,
                "endBound" : BoundingType.BLIND,
                "depth" : 3 * millimeter
            });
});

// A zero-angle cusp: at (40, 0) the line arrives along +x and the arc,
// tangent to it, doubles back along -x. The `try silent` proves a refusal
// like this one is not to be caught.
export const cusp = defineFeature(function(context is Context, id is Id, definition is map)
{
    const sk = newSketchOnPlane(context, id + "s", { "sketchPlane" : XY_PLANE });
    skLineSegment(sk, "l1", { "start" : vector(0, 0) * millimeter, "end" : vector(40, 0) * millimeter });
    skArc(sk, "a1", { "start" : vector(40, 0) * millimeter, "mid" : vector(40 - 10 * sqrt(2), 20 - 10 * sqrt(2)) * millimeter, "end" : vector(20, 20) * millimeter });
    skLineSegment(sk, "l2", { "start" : vector(20, 20) * millimeter, "end" : vector(0, 0) * millimeter });
    try silent
    {
        skSolve(sk);
    }
    catch (e)
    {
    }
});

// The slot: two lines and two arcs tangent to them, each curve continuing
// into the next along the same tangent.
export const slot = defineFeature(function(context is Context, id is Id, definition is map)
{
    const sk = newSketchOnPlane(context, id + "s", { "sketchPlane" : XY_PLANE });
    skLineSegment(sk, "l1", { "start" : vector(0, 0) * millimeter, "end" : vector(40, 0) * millimeter });
    skArc(sk, "a1", { "start" : vector(40, 0) * millimeter, "mid" : vector(50, 10) * millimeter, "end" : vector(40, 20) * millimeter });
    skLineSegment(sk, "l2", { "start" : vector(40, 20) * millimeter, "end" : vector(0, 20) * millimeter });
    skArc(sk, "a2", { "start" : vector(0, 20) * millimeter, "mid" : vector(-10, 10) * millimeter, "end" : vector(0, 0) * millimeter });
    skSolve(sk);
});

// A sketch on the face of a solid: `newSketch` on a query.
export const onAFace = defineFeature(function(context is Context, id is Id, definition is map)
{
    var caught = false;
    try silent
    {
        newSketch(context, id + "sketch", { "sketchPlane" : qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE) });
    }
    catch (e)
    {
        caught = true;
    }
    return caught;
});

export function buildCuboid(context is Context)
{
    fCuboid(context, GATE + "cuboid", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(10, 20, 30) * millimeter });
}

export function buildCylinder(context is Context)
{
    fCylinder(context, GATE + "cylinder", {
                "bottomCenter" : vector(0, 0, 0) * millimeter,
                "topCenter" : vector(0, 0, 50) * millimeter,
                "radius" : 10 * millimeter
            });
}

export function buildPlateWithHole(context is Context)
{
    plateWithHole(context, GATE + "plate", {});
}

export function buildCutPlate(context is Context)
{
    cutPlate(context, GATE + "cut", {});
}

export function buildCutPlateOfTwoSketches(context is Context)
{
    cutPlateOfTwoSketches(context, GATE + "twoSketches", {});
}

export function buildJoinedBlocks(context is Context)
{
    joinedBlocks(context, GATE + "joined", {});
}

export function buildToolsApart(context is Context)
{
    toolsApart(context, GATE + "apart", {});
}

export function buildCutIntoTwo(context is Context)
{
    cutIntoTwo(context, GATE + "two", {});
}

export function buildBothWays(context is Context)
{
    bothWays(context, GATE + "ways", {});
}

export function buildSketchOnAFace(context is Context) returns boolean
{
    return onAFace(context, GATE + "onFace", {});
}

export function buildCusp(context is Context)
{
    cusp(context, GATE + "cusp", {});
}

export function buildSlot(context is Context)
{
    slot(context, GATE + "slot", {});
}

// ---- What the standard library measures and resolves ----------------------

// The solids an operation made, under the gate's id: `gate` + `a` + `b` + `c`.
export function solids(context is Context, a is string, b is string, c is string) returns Query
{
    return qBodyType(qCreatedBy(makeId(a) + b + c, EntityType.BODY), BodyType.SOLID);
}

// What a query of bodies owns, of one kind.
function owned(query is Query, entityType is EntityType) returns Query
{
    return qOwnedByBody(query, entityType);
}

export function volumeOf(context is Context, query is Query) returns ValueWithUnits
{
    return evVolume(context, { "entities" : query });
}

export function areaOf(context is Context, query is Query) returns ValueWithUnits
{
    return evArea(context, { "entities" : qOwnedByBody(query, EntityType.FACE) });
}

export function boxOf(context is Context, query is Query) returns Box3d
{
    return evBox3d(context, { "topology" : query });
}

export function counts(context is Context, query is Query) returns map
{
    return {
        "bodies" : evaluateQueryCount(context, qEntityFilter(query, EntityType.BODY)),
        "faces" : evaluateQueryCount(context, owned(query, EntityType.FACE)),
        "edges" : evaluateQueryCount(context, owned(query, EntityType.EDGE)),
        "vertices" : evaluateQueryCount(context, owned(query, EntityType.VERTEX))
    };
}

export function resolved(context is Context, query is Query) returns array
{
    return evaluateQuery(context, query);
}

export function everything(context is Context) returns array
{
    return evaluateQuery(context, qEverything());
}

// The cylinder alone, through the queries of the standard library.
export function cylinderFacts(context is Context) returns map
{
    const faces = qCreatedBy(GATE + "cylinder" + "extrude", EntityType.FACE);
    return {
        "faces" : evaluateQuery(context, faces),
        "edges" : evaluateQuery(context, qCreatedBy(GATE + "cylinder" + "extrude", EntityType.EDGE)),
        "vertices" : evaluateQuery(context, qCreatedBy(GATE + "cylinder" + "extrude", EntityType.VERTEX)),
        "curved" : evaluateQuery(context, qGeometry(faces, GeometryType.CYLINDER)),
        "circles" : evaluateQueryCount(context, qGeometry(qEverything(), GeometryType.CIRCLE))
    };
}

function bodiesOfKind(kind is BodyType) returns Query
{
    return qEntityFilter(qBodyType(qEverything(), kind), EntityType.BODY);
}

export function queryFacts(context is Context) returns map
{
    const cuboidFaces = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE);
    const cylinderFaces = qCreatedBy(GATE + "cylinder" + "extrude", EntityType.FACE);
    const solidFaces = qEntityFilter(qBodyType(qEverything(), BodyType.SOLID), EntityType.FACE);
    const bodies = qEntityFilter(qEverything(), EntityType.BODY);
    const all = evaluateQuery;
    return {
        // `qBodyType` answers with every entity a body of the kind owns.
        "solidCount" : evaluateQueryCount(context, qEntityFilter(qBodyType(qEverything(), BodyType.SOLID), EntityType.BODY)),
        "ofSolids" : evaluateQueryCount(context, qBodyType(qEverything(), BodyType.SOLID)),
        "nothingIsEmpty" : isQueryEmpty(context, qNothing()),
        "facesIsEmpty" : isQueryEmpty(context, cuboidFaces),
        "everything" : all(context, qEverything()),
        "cuboidFaces" : all(context, cuboidFaces),
        "cylinderFaces" : all(context, cylinderFaces),
        "cylinderEdges" : all(context, qCreatedBy(GATE + "cylinder" + "extrude", EntityType.EDGE)),
        "cylinderVertices" : all(context, qCreatedBy(GATE + "cylinder" + "extrude", EntityType.VERTEX)),
        "union" : all(context, qUnion([cylinderFaces, cuboidFaces])),
        "intersection" : all(context, qIntersection([qUnion([cylinderFaces, cuboidFaces]), cuboidFaces])),
        "subtraction" : all(context, qSubtraction(qUnion([cylinderFaces, cuboidFaces]), cylinderFaces)),
        "first" : all(context, qNthElement(qUnion([cylinderFaces, cuboidFaces]), 0)),
        "last" : all(context, qNthElement(qUnion([cylinderFaces, cuboidFaces]), -1)),
        "seventh" : all(context, qNthElement(qEverything(), 6)),
        "pastTheEnd" : all(context, qNthElement(cuboidFaces, 9999)),
        "planarFaces" : evaluateQueryCount(context, qGeometry(qEntityFilter(qEverything(), EntityType.FACE), GeometryType.PLANE)),
        "cylindricalFaces" : all(context, qGeometry(cylinderFaces, GeometryType.CYLINDER)),
        "circleEdges" : evaluateQueryCount(context, qGeometry(qEverything(), GeometryType.CIRCLE)),
        "straightEdges" : evaluateQueryCount(context, qGeometry(qEverything(), GeometryType.LINE)),
        "largest" : all(context, qLargest(cuboidFaces)),
        "smallest" : all(context, qSmallest(cuboidFaces)),
        "largestOfAll" : all(context, qLargest(qEverything())),
        "smallestOfAll" : all(context, qSmallest(qCreatedBy(GATE + "cuboid" + "extrude", EntityType.VERTEX))),
        "ofTop" : all(context, qOwnerBody(qCreatedBy(makeId("Top"), EntityType.FACE))),
        "topFaces" : all(context, qOwnedByBody(qCreatedBy(makeId("Top"), EntityType.BODY), EntityType.FACE)),
        // The bodies of a kind, and not all that bodies of the kind own.
        "sheetBodies" : evaluateQueryCount(context, bodiesOfKind(BodyType.SHEET)),
        "pointBodies" : all(context, bodiesOfKind(BodyType.POINT)),
        "construction" : all(context, qConstructionFilter(bodies, ConstructionObject.YES)),
        "modelBodies" : all(context, qConstructionFilter(bodies, ConstructionObject.NO)),
        "sketchObjects" : all(context, qSketchFilter(bodies, SketchObject.YES)),
        "transient" : all(context, all(context, cuboidFaces)[0]),
        "stale" : all(context, qTransient("JF999999")),
        "theCuboid" : all(context, qCreatedBy(GATE + "cuboid", EntityType.BODY)),
        "anEdgeOfTheCuboid" : all(context, qCreatedBy(GATE + "cuboid" + "extrude", EntityType.EDGE))
    };
}

export function sketchFacts(context is Context) returns map
{
    const plate = GATE + "plate";
    const bodies = qEntityFilter(qCreatedBy(plate, EntityType.BODY), EntityType.BODY);
    return {
        "regions" : evaluateQueryCount(context, qSketchRegion(plate + "sketch1")),
        "outerRegions" : evaluateQueryCount(context, qSketchRegion(plate + "sketch1", true)),
        "sketchBodies" : evaluateQuery(context, qSketchFilter(bodies, SketchObject.YES)),
        "imprint" : evaluateQuery(context, makeQuery(plate + "sketch1" + "imprint", "IMPRINT", EntityType.FACE, {}))
    };
}

export function evaluatorFacts(context is Context) returns map
{
    const cuboidFaces = qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE);
    return {
        "origin" : evVertexPoint(context, { "vertex" : qCreatedBy(makeId("Origin"), EntityType.VERTEX) }),
        "originBody" : evVertexPoint(context, { "vertex" : qCreatedBy(makeId("Origin"), EntityType.BODY) }),
        "topPlane" : evPlane(context, { "face" : qCreatedBy(makeId("Top"), EntityType.FACE) }),
        "cuboidBox" : evBox3d(context, { "topology" : qCreatedBy(GATE + "cuboid", EntityType.BODY) }),
        "cylinderBox" : evBox3d(context, { "topology" : solids(context, "gate", "cylinder", "extrude") }),
        "faceBox" : evBox3d(context, { "topology" : qNthElement(cuboidFaces, 0) }),
        "looseBox" : evBox3d(context, { "topology" : solids(context, "gate", "cuboid", "extrude"), "tight" : false }),
        "nothingBox" : evBox3d(context, { "topology" : qNothing() }),
        "volumeOfFaces" : evVolume(context, { "entities" : cuboidFaces }),
        "areaOfEdges" : evArea(context, { "entities" : qCreatedBy(GATE + "cuboid" + "extrude", EntityType.EDGE) })
    };
}

// What an evaluator does with nothing to evaluate: throws, and the throw can
// be caught.
export function nothingToEvaluate(context is Context) returns map
{
    var vertex = false;
    try silent
    {
        evVertexPoint(context, { "vertex" : qNothing() });
    }
    catch (e)
    {
        vertex = true;
    }
    var plane = false;
    try silent
    {
        evPlane(context, { "face" : qCreatedBy(makeId("Origin"), EntityType.BODY) });
    }
    catch (e)
    {
        plane = true;
    }
    return { "vertex" : vertex, "plane" : plane };
}

// The plane of a planar face of a solid: not built, and `try` cannot swallow
// that, so this function never returns.
export function planeOfASolidFace(context is Context) returns map
{
    var caught = false;
    try silent
    {
        evPlane(context, { "face" : qNthElement(qCreatedBy(GATE + "cuboid" + "extrude", EntityType.FACE), 0) });
    }
    catch (e)
    {
        caught = true;
    }
    return { "caught" : caught };
}

// A body moved and turned inside a feature that is then undone, and moved
// again inside one that is kept.
export function movedAndUndone(context is Context) returns map
{
    const bodies = qCreatedBy(GATE + "cuboid", EntityType.BODY);
    const move = GATE + "move";
    const shift = { "bodies" : bodies, "transform" : transform((vector(10, 0, 0) * millimeter) as Vector) };
    // A quarter turn about the world's z axis. (`rotationAround` is the
    // natural way to write it, but the interpreter does not apply a
    // function's `returns` type to what it returns, so a product inside it
    // is a plain array where a `Vector` is asked for.)
    const turn = { "bodies" : bodies, "transform" : transform(rotationMatrix3d(vector(0, 0, 1), 90 * degree) as Matrix, vector(0, 0, 0) * meter) };
    const before = evBox3d(context, { "topology" : bodies });
    startFeature(context, move);
    opTransform(context, move + "shift", shift);
    const shifted = evBox3d(context, { "topology" : bodies });
    opTransform(context, move + "turn", turn);
    const turned = evBox3d(context, { "topology" : bodies });
    const turnedVolume = evVolume(context, { "entities" : bodies });
    const turnedEdges = evaluateQueryCount(context, qGeometry(qOwnedByBody(bodies, EntityType.EDGE), GeometryType.LINE));
    abortFeature(context, move);
    const afterAbort = evBox3d(context, { "topology" : bodies });
    startFeature(context, move);
    opTransform(context, move + "shift", shift);
    endFeature(context, move);
    const afterEnd = evBox3d(context, { "topology" : bodies });
    return {
        "before" : before,
        "shifted" : shifted,
        "turned" : turned,
        "turnedVolume" : turnedVolume,
        "turnedEdges" : turnedEdges,
        "afterAbort" : afterAbort,
        "afterEnd" : afterEnd
    };
}

// A body deleted inside a feature that is then undone, and again inside one
// that is kept. The first deletion asks for a face of the body: that deletes
// the body.
export function deletedAndUndone(context is Context) returns map
{
    const bodies = qCreatedBy(GATE + "cuboid", EntityType.BODY);
    const remove = GATE + "delete";
    const before = evaluateQuery(context, qEverything());
    startFeature(context, remove);
    opDeleteBodies(context, remove + "gone", { "entities" : qOwnedByBody(bodies, EntityType.FACE) });
    const during = evaluateQueryCount(context, bodies);
    abortFeature(context, remove);
    const afterAbort = evaluateQuery(context, qEverything());
    startFeature(context, remove);
    opDeleteBodies(context, remove + "gone", { "entities" : bodies });
    endFeature(context, remove);
    const afterEnd = evaluateQueryCount(context, bodies);
    return {
        "before" : before,
        "during" : during,
        "afterAbort" : afterAbort,
        "afterEnd" : afterEnd
    };
}

// An operation nobody answers: a fillet.
export function filletNothing(context is Context)
{
    opFillet(context, GATE + "fillet", { "entities" : qNothing(), "radius" : 1 * millimeter });
}

export function statusOf(context is Context, name is string)
{
    return getFeatureStatus(context, makeId(name));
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

fn fs(loaded: &mut Loaded, context: &Value, function: &str) -> Value {
    call(&mut loaded.0, &loaded.1, function, vec![context.clone()])
        .unwrap_or_else(|error| panic!("{function}: {error}"))
}

fn fs_with(loaded: &mut Loaded, context: &Value, function: &str, arg: Value) -> Value {
    call(
        &mut loaded.0,
        &loaded.1,
        function,
        vec![context.clone(), arg],
    )
    .unwrap_or_else(|error| panic!("{function}: {error}"))
}

/// The solids an operation made under the gate's id, `gate`/`a`/`b`/`c`.
fn solids(loaded: &mut Loaded, context: &Value, by: &[&str]) -> Value {
    assert_eq!(by.len(), 3, "{:?}", by);
    call(
        &mut loaded.0,
        &loaded.1,
        "solids",
        vec![
            context.clone(),
            Value::from(by[0]),
            Value::from(by[1]),
            Value::from(by[2]),
        ],
    )
    .unwrap_or_else(|error| panic!("solids of {:?}: {error}", by.join("/")))
}

fn member<'a>(value: &'a Value, key: &str) -> &'a Value {
    value
        .as_map()
        .and_then(|map| map.get(&Value::from(key)))
        .unwrap()
}

/// The number of a quantity the standard library returned, in metres to its
/// power.
fn quantity(value: &Value) -> f64 {
    member(value, "value")
        .as_number()
        .unwrap_or_else(|| panic!("not a quantity: {value}"))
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

/// The transient ids of what `evaluateQuery` returned.
fn ids(value: &Value) -> Vec<String> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|query| member(query, "transientId").as_str().unwrap().to_string())
        .collect()
}

/// Two vectors of metres that agree to far below what SMLib resolves.
fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-12)
}

fn count(facts: &Value, key: &str) -> f64 {
    member(facts, key).as_number().unwrap()
}

fn cad_kernel(interp: &Interp) -> &CadKernel {
    interp.kernel.as_any().downcast_ref().unwrap()
}

/// Nothing was asked for that the kernel does not have, and every stub a
/// build rested on is one that is registered.
fn accounted_for(interp: &Interp) -> BTreeSet<String> {
    assert!(unhandled(interp).is_empty(), "{:?}", unhandled(interp));
    let registered: BTreeSet<&str> = fs_kernel::stubs::all().map(|stub| stub.name).collect();
    let used = cad_kernel(interp).stubs_used();
    for (stub, times) in &used {
        assert!(registered.contains(stub.as_str()), "{stub} is no stub");
        assert!(*times > 0, "{stub} counted {times} times");
    }
    used.into_iter().map(|(stub, _)| stub).collect()
}

/// A solid of the context, by the operation that made it.
fn solid(ctx: &CadContext, by: &[&str]) -> fs_kernel::BodyId {
    let bodies: Vec<_> = ctx
        .bodies_created_by(&id(by))
        .into_iter()
        .filter(|body| ctx.body_kind(*body) == Some(BodyKind::Solid))
        .collect();
    assert_eq!(bodies.len(), 1, "one solid by {:?}", by.join("/"));
    bodies[0]
}

const PI: f64 = std::f64::consts::PI;

// The plate of the gate: 100 mm by 60 mm by 10 mm, with a hole of radius
// 10 mm through the middle of it.
const PLATE: (f64, f64) = (
    (100.0 * 60.0 - PI * 10.0 * 10.0) * 10.0 * 1e-9,
    (2.0 * (100.0 * 60.0 - PI * 10.0 * 10.0)
        + 2.0 * (100.0 + 60.0) * 10.0
        + 2.0 * PI * 10.0 * 10.0)
        * 1e-6,
);
const PLATE_BOX: ([f64; 3], [f64; 3]) = ([0.0; 3], [0.1, 0.06, 0.01]);

/// What an extrude of the standard library rests on that is not built: its
/// manipulators, its sheet-metal checks, and the answers it takes for granted
/// outside a feature pattern and without a tolerant parameter
/// (`extrude.fs`).
const EXTRUDE_STUBS: [&str; 7] = [
    "@addManipulators",
    "@getRemainderPatternTransform",
    "@getTolerantParameterIds",
    "@isInFeaturePattern",
    "@queryContainsFlattenedSheetMetal",
    "MESH_GEOMETRY_FILTER",
    "SM_FLAT_FILTER",
];

/// What a boolean of the standard library rests on, beyond an extrude: no
/// attribute being on a context to preserve.
const BOOLEAN_STUB: &str = "@getAttributes";

/// What `evArea` of the standard library rests on that is not built: besides
/// the faces it is given, it asks for the faces of the constituents of
/// composite parts among its entities, and a context has none.
const AREA_STUB: &str = "CONTAINED_IN_COMPOSITE";

/// The stubs of an extrude, and more.
fn extrude_stubs(more: &[&str]) -> BTreeSet<String> {
    EXTRUDE_STUBS
        .iter()
        .chain(more)
        .map(|stub| stub.to_string())
        .collect()
}

fn stubs(interp: &Interp) -> BTreeSet<String> {
    accounted_for(interp)
}

fn stub_set(names: &[&str]) -> BTreeSet<String> {
    names.iter().map(|name| name.to_string()).collect()
}

/// The plate, as the standard library measures it: volume, area and box by
/// analysis, seven faces, fourteen edges, eight vertices.
fn assert_plate(loaded: &mut Loaded, context: &Value, by: &[&str]) {
    let query = solids(loaded, context, by);
    let volume = quantity(&fs_with(loaded, context, "volumeOf", query.clone()));
    assert!(
        near(volume, PLATE.0, 1e-9),
        "volume {volume:.15e} of {:?}",
        by.join("/")
    );
    let area = quantity(&fs_with(loaded, context, "areaOf", query.clone()));
    // SMLib finds a face's area to a relative accuracy of 1e-6.
    assert!(
        near(area, PLATE.1, 1e-6),
        "area {area:.15e} of {:?}",
        by.join("/")
    );
    let the_box = fs_with(loaded, context, "boxOf", query.clone());
    assert_eq!(lengths(member(&the_box, "minCorner")), PLATE_BOX.0);
    assert_eq!(lengths(member(&the_box, "maxCorner")), PLATE_BOX.1);
    let counts = fs_with(loaded, context, "counts", query);
    assert_eq!(
        (
            count(&counts, "bodies"),
            count(&counts, "faces"),
            count(&counts, "edges"),
            count(&counts, "vertices")
        ),
        (1.0, 7.0, 14.0, 8.0)
    );
}

#[test]
fn a_cuboid_of_the_standard_library_is_a_box_of_the_exact_volume() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildCuboid");

    let body = solid(ctx, &["gate", "cuboid", "extrude"]);
    let named: Vec<String> = ctx.body_ids().iter().map(|body| body.to_string()).collect();
    assert_eq!(named, ["B1", "B2", "B3", "B4", "B6"]);
    // The sketch's regions were deleted by `fCuboid` itself.
    assert_eq!(
        ctx.bodies_created_by(&id(&["gate", "cuboid", "sketch"]))
            .len(),
        0
    );

    let query = solids(&mut loaded, &context, &["gate", "cuboid", "extrude"]);
    assert_eq!(
        quantity(&fs_with(&mut loaded, &context, "volumeOf", query.clone())),
        6.000000000000002e-6
    );
    assert_eq!(
        quantity(&fs_with(&mut loaded, &context, "areaOf", query.clone())),
        0.0022
    );
    let the_box = fs_with(&mut loaded, &context, "boxOf", query.clone());
    assert_eq!(lengths(member(&the_box, "minCorner")), [0.0; 3]);
    assert_eq!(lengths(member(&the_box, "maxCorner")), [0.01, 0.02, 0.03]);
    let counts = fs_with(&mut loaded, &context, "counts", query);
    assert_eq!(count(&counts, "faces"), 6.0);
    assert_eq!(count(&counts, "edges"), 12.0);
    assert_eq!(count(&counts, "vertices"), 8.0);
    assert!(near(ctx.volume(body, 1e-9).unwrap(), 6e-6, 1e-12));

    // The feature ended well, and rested on nothing that is not built.
    let status = fs_with(&mut loaded, &context, "statusOf", Value::from("cuboid"));
    assert_eq!(member(&status, "statusType").to_fs_string(), "OK");
    assert_eq!(ctx.open_features(), Vec::<fs_kernel::Id>::new());
    // The build rested on nothing that is not built; only `evArea` above
    // asked after composite parts, and a stub answered.
    assert_eq!(stubs(&loaded.0), stub_set(&[AREA_STUB]));
}

#[test]
fn a_cylinder_of_the_standard_library_is_three_faces_two_edges_and_no_vertex() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildCylinder");

    let body = solid(ctx, &["gate", "cylinder", "extrude"]);
    // SMLib holds a seam and two poles; FeatureScript does not see them.
    let view = ctx.topology(body).unwrap();
    assert_eq!(view.raw_counts().to_string(), "3F/3E/2V");
    assert_eq!(view.counts().to_string(), "3F/2E/0V");

    // Through the standard library's own queries: that is the count Onshape
    // documents for a cylinder.
    let facts = fs(&mut loaded, &context, "cylinderFacts");
    assert_eq!(ids(member(&facts, "faces")).len(), 3);
    assert_eq!(ids(member(&facts, "edges")).len(), 2);
    // Every edge is one whole circle: the seam is no edge to find.
    assert_eq!(member(&facts, "circles").as_number(), Some(2.0));
    assert!(ids(member(&facts, "vertices")).is_empty());
    assert_eq!(ids(member(&facts, "curved")).len(), 1);

    let query = solids(&mut loaded, &context, &["gate", "cylinder", "extrude"]);
    assert!(near(
        quantity(&fs_with(&mut loaded, &context, "volumeOf", query.clone())),
        PI * 0.01 * 0.01 * 0.05,
        1e-12
    ));
    assert!(near(
        quantity(&fs_with(&mut loaded, &context, "areaOf", query.clone())),
        2.0 * PI * 0.01 * 0.01 + 2.0 * PI * 0.01 * 0.05,
        1e-6
    ));
    let the_box = fs_with(&mut loaded, &context, "boxOf", query);
    assert_eq!(lengths(member(&the_box, "minCorner")), [-0.01, -0.01, 0.0]);
    assert_eq!(lengths(member(&the_box, "maxCorner")), [0.01, 0.01, 0.05]);
    // Nothing beyond what `evArea` rests on, as with the cuboid.
    assert_eq!(stubs(&loaded.0), stub_set(&[AREA_STUB]));
}

#[test]
fn a_sketch_whose_boundary_doubles_back_is_refused_uncatchably() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    // Inside `try silent`: the refusal is `Unimplemented`, which no `try`
    // swallows, so the build stops with its feature still open.
    let error = call(&mut loaded.0, &loaded.1, "buildCusp", vec![context.clone()])
        .expect_err("never returns: the error is not caught");
    assert!(matches!(error.kind, ErrorKind::Unimplemented(_)), "{error}");
    assert!(error.to_string().contains("doubles back"), "{error}");
    assert!(unhandled(&loaded.0).is_empty(), "answered, as not built");
    // The solve refused before it made any body: the three planes and the
    // origin are all there is, and the frame stayed open.
    assert_eq!(ctx.body_ids().len(), 4);
    assert_eq!(ctx.open_features().len(), 1);
    assert_eq!(cad_kernel(&loaded.0).abort_open_features(ctx), 1);
    assert!(ctx.open_features().is_empty());
}

#[test]
fn a_slot_of_lines_and_tangent_arcs_is_one_region() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildSlot");

    // Each curve continues into the next along its tangent: one region, as a
    // sheet body the sketch's solve made.
    let regions = ctx.bodies_created_by(&id(&["gate", "slot", "s", "imprint"]));
    assert_eq!(regions.len(), 1);
    assert_eq!(ctx.body_kind(regions[0]), Some(BodyKind::Sheet));
    assert_eq!(ctx.body_ids().len(), 5);
    assert!(
        accounted_for(&loaded.0).is_empty(),
        "the slot rests on no stub"
    );
}

#[test]
fn a_sketch_with_a_hole_extrudes_to_a_plate_as_analysis_says() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildPlateWithHole");

    assert_plate(&mut loaded, &context, &["gate", "plate", "extrude1"]);

    // The sketch's region stays in the context as a sheet, as Onshape keeps
    // it, and is what the queries of a sketch find.
    let regions = ctx.bodies_created_by(&id(&["gate", "plate", "sketch1"]));
    assert_eq!(regions.len(), 1);
    assert_eq!(ctx.body_kind(regions[0]), Some(BodyKind::Sheet));
    assert_eq!(
        ctx.body_created_by(regions[0]),
        Some(id(&["gate", "plate", "sketch1", "imprint"]))
    );
    assert!(ctx.body_sketch(regions[0]).is_some());
    assert!(!ctx.body_is_construction(regions[0]).unwrap());

    let facts = fs(&mut loaded, &context, "sketchFacts");
    assert_eq!(count(&facts, "regions"), 1.0);
    // The hole's ring is a hole, not a region of its own.
    assert_eq!(count(&facts, "outerRegions"), 1.0);
    assert_eq!(ids(member(&facts, "sketchBodies")), ["JB5"]);
    assert_eq!(ids(member(&facts, "imprint")).len(), 1);

    // The extrude rested on its stubs, and `evArea` on one more.
    assert_eq!(stubs(&loaded.0), extrude_stubs(&[AREA_STUB]));
}

#[test]
fn a_boolean_of_the_standard_library_cuts_a_hole_through_a_plate() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildCutPlate");

    assert_plate(&mut loaded, &context, &["gate", "cut", "extrude1"]);
    // The tool is spent: the cylinder was cut into the plate and is gone.
    assert_eq!(
        ctx.bodies_created_by(&id(&["gate", "cut", "hole"])).len(),
        0
    );
    assert_eq!(
        ctx.body_ids().len(),
        6,
        "the three planes, the origin, the sketch's region, the plate"
    );

    assert_eq!(
        stubs(&loaded.0),
        extrude_stubs(&[BOOLEAN_STUB, "MODIFIABLE_ENTITY_FILTER", AREA_STUB])
    );
}

#[test]
fn a_plate_with_a_hole_is_cut_from_two_extruded_sketches_by_a_boolean() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    // The tool is as thick as the plate: its top and bottom lie in the
    // plate's, which the boolean has to see through.
    fs(&mut loaded, &context, "buildCutPlateOfTwoSketches");

    assert_plate(&mut loaded, &context, &["gate", "twoSketches", "extrude1"]);
    // The plate took the cylinder's place: the tool is spent.
    assert!(ctx
        .bodies_created_by(&id(&["gate", "twoSketches", "extrude2"]))
        .is_empty());
    // The three planes, the origin, the two sketches' regions, the plate.
    assert_eq!(ctx.body_ids().len(), 7);
    assert_eq!(
        stubs(&loaded.0),
        extrude_stubs(&[BOOLEAN_STUB, "MODIFIABLE_ENTITY_FILTER", AREA_STUB])
    );
}

#[test]
fn a_union_joins_what_touches_and_leaves_the_rest_apart() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildJoinedBlocks");

    // Two bodies: the first cube took the second into it; the third touched
    // nothing and stays a body of its own.
    let joined = solid(ctx, &["gate", "joined", "a", "extrude"]);
    let apart = solid(ctx, &["gate", "joined", "apart", "extrude"]);
    assert!(ctx
        .bodies_created_by(&id(&["gate", "joined", "b"]))
        .is_empty());
    assert_eq!(ctx.volume(joined, 1e-7), Some(2e-6));
    assert!(near(ctx.volume(apart, 1e-9).unwrap(), 1e-6, 1e-12));
    // The shared face is gone, and the side faces that lined up are merged:
    // two cubes side by side are one box.
    assert_eq!(
        ctx.topology(joined).unwrap().counts().to_string(),
        "6F/12E/8V"
    );
    assert!(accounted_for(&loaded.0).contains("MODIFIABLE_ENTITY_FILTER"));
}

#[test]
fn a_union_leaves_tools_that_touch_no_target_as_their_own_bodies() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildToolsApart");

    // The two tools touch each other, but neither touches the target: as in
    // Onshape they stay their own bodies, and the target its own.
    for by in [
        ["gate", "apart", "a", "extrude"],
        ["gate", "apart", "b", "extrude"],
        ["gate", "apart", "c", "extrude"],
    ] {
        assert_eq!(ctx.bodies_created_by(&id(&by)).len(), 1, "{by:?}");
    }
    assert_eq!(
        ctx.body_ids().len(),
        7,
        "the three planes, the origin, three cubes"
    );
    // The primitives' extrudes rest on nothing of their own; the boolean
    // on no attribute being on a context, and every body passing the
    // modifiable filter.
    assert_eq!(
        stubs(&loaded.0),
        stub_set(&[BOOLEAN_STUB, "MODIFIABLE_ENTITY_FILTER"])
    );
}

#[test]
fn a_cut_that_would_leave_its_target_in_two_lumps_is_not_built() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    // The subtraction is `Unimplemented` (a body in two lumps is no body to
    // keep), which no `try` swallows: the build stops with its feature open,
    // and rolling it back puts everything as it was.
    let error = call(
        &mut loaded.0,
        &loaded.1,
        "buildCutIntoTwo",
        vec![context.clone()],
    )
    .expect_err("never returns: the error is not caught");
    assert!(matches!(error.kind, ErrorKind::Unimplemented(_)), "{error}");
    assert!(error.to_string().contains("separate lumps"), "{error}");
    assert!(unhandled(&loaded.0).is_empty(), "answered, as not built");
    // The two cuboids' features ended, but the cut's own and the one around
    // it stay open: the error passed through both.
    assert_eq!(ctx.open_features().len(), 2);
    assert_eq!(cad_kernel(&loaded.0).abort_open_features(ctx), 2);
    assert_eq!(ctx.body_ids().len(), 4, "the three planes and the origin");
    assert_eq!(ctx.snapshot_count(), 0);
}

#[test]
fn an_extrude_goes_both_ways() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildBothWays");

    // The other way: 5 mm below the sketch plane.
    let back = solid(ctx, &["gate", "ways", "back"]);
    let back_box = ctx.bounding_box(back).unwrap();
    assert_eq!(back_box.min, [-0.0, -0.0, -0.005]);
    assert_eq!(back_box.max, [0.02, 0.02, 0.0]);
    assert!((ctx.volume(back, 1e-8).unwrap() - 0.02 * 0.02 * 0.005).abs() < 1e-15);

    // From 2 mm to 5 mm above the sketch plane: the offset moves the
    // profile, it does not deepen the extrude.
    let both = solid(ctx, &["gate", "ways", "both"]);
    let both_box = ctx.bounding_box(both).unwrap();
    assert_eq!(both_box.min, [0.0, 0.0, 0.002]);
    assert_eq!(both_box.max, [0.02, 0.02, 0.005]);
    assert!((ctx.volume(both, 1e-8).unwrap() - 0.02 * 0.02 * 0.003).abs() < 1e-15);
    assert_eq!(stubs(&loaded.0), stub_set(&EXTRUDE_STUBS));
}

#[test]
fn the_queries_answer_over_what_was_built() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildCuboid");
    fs(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "queryFacts");

    // Two solids: the planes and the origin are none. Between them they own
    // 27 and 6 entities, themselves included.
    assert_eq!(count(&facts, "solidCount"), 2.0);
    assert_eq!(count(&facts, "ofSolids"), 33.0);
    assert_eq!(member(&facts, "nothingIsEmpty").as_bool(), Some(true));
    assert_eq!(member(&facts, "facesIsEmpty").as_bool(), Some(false));
    assert!(ids(member(&facts, "pastTheEnd")).is_empty());
    assert!(ids(member(&facts, "stale")).is_empty());

    // One order: by body, and in a body its vertices, then its edges, then
    // its faces, and the body itself last.
    let everything = ids(member(&facts, "everything"));
    assert_eq!(
        everything.iter().take(11).collect::<Vec<_>>(),
        ["JV1", "JB1", "JV7", "JV8", "JV9", "JV10", "JE3", "JE4", "JE5", "JE6", "JF2"]
    );
    assert_eq!(ids(member(&facts, "seventh")), vec![everything[6].clone()]);
    assert_eq!(everything.last().unwrap(), "JB8");
    // The cuboid, with nothing else of it left: six faces, straight edges.
    let cuboid_faces = ids(member(&facts, "cuboidFaces"));
    assert_eq!(cuboid_faces.len(), 6);
    assert!(cuboid_faces.iter().all(|face| face.starts_with("JF")));
    let cuboid_edges = ids(member(&facts, "anEdgeOfTheCuboid"));
    assert_eq!(cuboid_edges.len(), 12);
    assert_eq!(
        (count(&facts, "planarFaces"), count(&facts, "straightEdges")),
        (11.0, 24.0),
        "three planes, six of the cuboid and two of the cylinder; twelve of the cuboid and four of each plane"
    );
    assert_eq!(ids(member(&facts, "theCuboid")), ["JB6"]);

    // What a union, an intersection and a subtraction come to, and in what
    // order.
    let cylinder_faces = ids(member(&facts, "cylinderFaces"));
    assert_eq!(
        ids(member(&facts, "union")),
        cylinder_faces
            .iter()
            .chain(cuboid_faces.iter())
            .cloned()
            .collect::<Vec<_>>()
    );
    assert_eq!(ids(member(&facts, "intersection")), cuboid_faces);
    assert_eq!(ids(member(&facts, "subtraction")), cuboid_faces);
    assert_eq!(
        ids(member(&facts, "first")),
        vec![cylinder_faces[0].clone()]
    );
    assert_eq!(ids(member(&facts, "last")), vec![cuboid_faces[5].clone()]);

    // Geometry: the cylinder's one curved face, its two circles.
    assert_eq!(ids(member(&facts, "cylindricalFaces")).len(), 1);

    // The largest and the smallest faces of the cuboid: two of each size,
    // and all that tie are answered, by the areas SMLib finds.
    let area_of = |face: &str| match ctx.resolve(face) {
        Some(fs_kernel::EntityRef::Entity { body, tag, .. }) => {
            ctx.face_measures(body).unwrap().faces[&tag].0
        }
        _ => panic!("{face} names no face"),
    };
    let largest = ids(member(&facts, "largest"));
    let smallest = ids(member(&facts, "smallest"));
    let mut areas: Vec<f64> = cuboid_faces.iter().map(|face| area_of(face)).collect();
    areas.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(largest.len(), 2);
    for face in &largest {
        assert!((area_of(face) - areas[5]).abs() < 1e-15);
    }
    assert_eq!(smallest.len(), 2);
    for face in &smallest {
        assert!((area_of(face) - areas[0]).abs() < 1e-15);
    }
    // Of everything, the bodies are the highest dimension there is, and of
    // the two solids the cylinder has the larger volume; of the cuboid's
    // vertices, which all measure zero, all tie for the smallest.
    assert_eq!(ids(member(&facts, "largestOfAll")), ["JB8"]);
    assert_eq!(ids(member(&facts, "smallestOfAll")).len(), 8);

    // A transient query names its entity again.
    assert_eq!(
        ids(member(&facts, "transient")),
        vec![cuboid_faces[0].clone()]
    );

    // Ownership, kinds, construction geometry, sketch objects.
    assert_eq!(ids(member(&facts, "ofTop")), ["JB3"]);
    assert_eq!(ids(member(&facts, "topFaces")), ["JF11"]);
    // The default planes are the sheet bodies.
    assert_eq!(count(&facts, "sheetBodies"), 3.0);
    assert_eq!(ids(member(&facts, "pointBodies")), ["JB1"]);
    assert_eq!(ids(member(&facts, "construction")), ["JB2", "JB3", "JB4"]);
    assert_eq!(ids(member(&facts, "modelBodies")), ["JB1", "JB6", "JB8"]);
    // The sketches' regions were deleted with `fCuboid` and `fCylinder`.
    assert!(ids(member(&facts, "sketchObjects")).is_empty());
    assert!(stubs(&loaded.0).is_empty(), "the queries rest on no stub");
}

#[test]
fn the_evaluators_measure_what_was_built() {
    let _guard = kernel();
    let (mut loaded, context) = start();

    fs(&mut loaded, &context, "buildCuboid");
    fs(&mut loaded, &context, "buildCylinder");
    let facts = fs(&mut loaded, &context, "evaluatorFacts");

    // The origin, as a vertex and as the point body it is.
    assert_eq!(lengths(member(&facts, "origin")), [0.0; 3]);
    assert_eq!(lengths(member(&facts, "originBody")), [0.0; 3]);

    // The Top plane: where it is and which way it points.
    let top = member(&facts, "topPlane");
    assert_eq!(lengths(member(top, "origin")), [0.0; 3]);
    assert_eq!(numbers(member(top, "normal")), [0.0, 0.0, 1.0]);
    assert_eq!(numbers(member(top, "x")), [1.0, 0.0, 0.0]);

    // Boxes: of the solids, of one face alone, and the loose kind.
    let cuboid_box = member(&facts, "cuboidBox");
    assert_eq!(lengths(member(cuboid_box, "minCorner")), [0.0; 3]);
    assert_eq!(lengths(member(cuboid_box, "maxCorner")), [0.01, 0.02, 0.03]);
    let cylinder_box = member(&facts, "cylinderBox");
    assert_eq!(
        lengths(member(cylinder_box, "minCorner")),
        [-0.01, -0.01, 0.0]
    );
    assert_eq!(
        lengths(member(cylinder_box, "maxCorner")),
        [0.01, 0.01, 0.05]
    );
    // A loose box holds what it is of, and is never more than SMLib's margin
    // out. So the loose box of the body holds the tight one, and a face's
    // box lies within the body's, a margin out at most.
    let margin = 2.1e-5;
    let corner = |the_box: &Value, which: &str| lengths(member(the_box, which));
    for axis in 0..3 {
        for (which, sign) in [("minCorner", -1.0), ("maxCorner", 1.0)] {
            let loose = corner(member(&facts, "looseBox"), which)[axis];
            let tight = corner(cuboid_box, which)[axis];
            assert!(
                sign * (loose - tight) <= margin && sign * (loose - tight) >= 0.0,
                "{which} {loose} {tight}"
            );
        }
        let face_low = corner(member(&facts, "faceBox"), "minCorner")[axis];
        let face_high = corner(member(&facts, "faceBox"), "maxCorner")[axis];
        let (min, max) = (
            corner(cuboid_box, "minCorner")[axis],
            corner(cuboid_box, "maxCorner")[axis],
        );
        assert!(
            face_low >= min - margin && face_high <= max + margin,
            "{axis}"
        );
        assert!(face_high > face_low, "{axis}");
    }
    // The box of nothing is the empty one. The evaluator's corners are the
    // least and the greatest there are; `evBox3d` of the standard library
    // puts every coordinate of them in order, so each comes out swapped.
    let nothing = member(&facts, "nothingBox");
    assert_eq!(
        lengths(member(nothing, "minCorner")),
        [f64::NEG_INFINITY; 3]
    );
    assert_eq!(lengths(member(nothing, "maxCorner")), [f64::INFINITY; 3]);

    // A face is no body and an edge no face: nothing to measure.
    assert_eq!(quantity(member(&facts, "volumeOfFaces")), 0.0);
    assert_eq!(quantity(member(&facts, "areaOfEdges")), 0.0);

    // Nothing to evaluate is an error `try` can catch.
    let caught = fs(&mut loaded, &context, "nothingToEvaluate");
    assert_eq!(member(&caught, "vertex").as_bool(), Some(true));
    assert_eq!(member(&caught, "plane").as_bool(), Some(true));
    // `evArea` above is the one evaluator that asked after a stub.
    assert_eq!(stubs(&loaded.0), stub_set(&[AREA_STUB]));
}

#[test]
fn the_plane_of_a_solid_face_is_not_built_and_try_cannot_swallow_it() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");
    let before = cad_kernel(&loaded.0).stubs_used();

    let error = call(
        &mut loaded.0,
        &loaded.1,
        "planeOfASolidFace",
        vec![context.clone()],
    )
    .expect_err("never returns: the error is not caught");
    assert!(matches!(error.kind, ErrorKind::Unimplemented(_)), "{error}");
    assert!(error.to_string().contains("orientation"), "{error}");
    assert!(unhandled(&loaded.0).is_empty(), "answered, as not built");
    // The evaluator rested on nothing beyond what the build did.
    assert_eq!(cad_kernel(&loaded.0).stubs_used(), before);
}

#[test]
fn a_builtin_that_is_not_built_stops_the_build_whatever_try_says() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildCuboid");
    let before: Vec<_> = ctx
        .body_ids()
        .into_iter()
        .map(|body| (body, ctx.bounding_box(body)))
        .collect();

    // `newSketch` on a face: inside the feature's `try silent`, and it
    // makes no difference.
    let error = call(
        &mut loaded.0,
        &loaded.1,
        "buildSketchOnAFace",
        vec![context.clone()],
    )
    .expect_err("never returns: the error is not caught");
    assert!(matches!(error.kind, ErrorKind::Unimplemented(_)), "{error}");
    assert_eq!(unhandled(&loaded.0), [("@evMateConnector".to_string(), 1)]);

    // The build stopped with the features open: nothing reached
    // `@abortFeature`. A build that ends so rolls them back itself.
    assert_eq!(ctx.open_features().len(), 2);
    let rolled_back = cad_kernel(&loaded.0).abort_open_features(ctx);
    assert_eq!(rolled_back, 2);
    assert!(ctx.open_features().is_empty());
    assert_eq!(ctx.snapshot_count(), 0);
    let after: Vec<_> = ctx
        .body_ids()
        .into_iter()
        .map(|body| (body, ctx.bounding_box(body)))
        .collect();
    assert_eq!(before, after);

    // A builtin nobody answers is the same kind of error, and is counted.
    let unknown = call(
        &mut loaded.0,
        &loaded.1,
        "filletNothing",
        vec![context.clone()],
    )
    .expect_err("never returns");
    assert!(
        matches!(unknown.kind, ErrorKind::Unimplemented(_)),
        "{unknown}"
    );
    assert_eq!(
        unhandled(&loaded.0),
        [
            ("@evMateConnector".to_string(), 1),
            ("@opFillet".to_string(), 1)
        ]
    );
    assert_eq!(cad_kernel(&loaded.0).abort_open_features(ctx), 0);
}

#[test]
fn a_body_moved_inside_a_feature_is_put_back_by_its_undo() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");

    let facts = fs(&mut loaded, &context, "movedAndUndone");
    let before = member(&facts, "before");
    assert_eq!(lengths(member(before, "minCorner")), [0.0; 3]);
    assert_eq!(lengths(member(before, "maxCorner")), [0.01, 0.02, 0.03]);

    // Shifted a centimetre along x.
    let shifted = member(&facts, "shifted");
    assert_eq!(lengths(member(shifted, "minCorner")), [0.01, 0.0, 0.0]);
    assert_eq!(lengths(member(shifted, "maxCorner")), [0.02, 0.02, 0.03]);

    // A quarter turn about z, about the world's origin: x and y change
    // places, the volume does not, and the edges stay straight lines.
    // The cosine of a quarter turn is not quite zero, so only nearly.
    let turned = member(&facts, "turned");
    assert!(close(
        &lengths(member(turned, "minCorner")),
        &[-0.02, 0.01, 0.0]
    ));
    assert!(close(
        &lengths(member(turned, "maxCorner")),
        &[0.0, 0.02, 0.03]
    ));
    assert!(near(
        quantity(member(&facts, "turnedVolume")),
        6.000000000000002e-6,
        1e-12
    ));
    assert_eq!(member(&facts, "turnedEdges").as_number(), Some(12.0));

    // Undone: as it was, to the last bit. Kept: where the feature left it.
    let after_abort = member(&facts, "afterAbort");
    assert_eq!(lengths(member(after_abort, "minCorner")), [0.0; 3]);
    assert_eq!(
        lengths(member(after_abort, "maxCorner")),
        [0.01, 0.02, 0.03]
    );
    let after_end = member(&facts, "afterEnd");
    assert_eq!(lengths(member(after_end, "minCorner")), [0.01, 0.0, 0.0]);
    assert_eq!(lengths(member(after_end, "maxCorner")), [0.02, 0.02, 0.03]);
    let ctx = cad(&context);
    assert_eq!(ctx.snapshot_count(), 0);
    assert!(ctx.open_features().is_empty());
    assert!(accounted_for(&loaded.0).is_empty());
}

#[test]
fn a_body_deleted_inside_a_feature_is_brought_back_by_its_undo() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "buildCuboid");

    let facts = fs(&mut loaded, &context, "deletedAndUndone");
    let before = ids(member(&facts, "before"));
    // Deleted, down to the last entity: the origin's 2 and the planes' 30,
    // and the cuboid's 27, are all there is.
    assert_eq!(before.len(), 32 + 27);
    assert_eq!(member(&facts, "during").as_number(), Some(0.0));

    // Undone: the same body, with the same entities and the same names.
    assert_eq!(ids(member(&facts, "afterAbort")), before);
    // Kept: gone.
    assert_eq!(member(&facts, "afterEnd").as_number(), Some(0.0));
    let ctx = cad(&context);
    assert_eq!(ctx.body_ids().len(), 4);
    assert_eq!(ctx.snapshot_count(), 0);
    assert!(accounted_for(&loaded.0).is_empty());
}

#[test]
fn two_builds_alike_name_every_entity_alike() {
    let _guard = kernel();
    let build = || {
        let (mut loaded, context) = start();
        for function in [
            "buildCuboid",
            "buildCylinder",
            "buildPlateWithHole",
            "buildCutPlate",
            "buildCutPlateOfTwoSketches",
            "buildJoinedBlocks",
        ] {
            fs(&mut loaded, &context, function);
        }
        let everything = fs(&mut loaded, &context, "everything");
        let ctx = cad(&context);
        let volumes: Vec<Option<f64>> = ctx
            .body_ids()
            .into_iter()
            .map(|body| ctx.volume(body, 1e-9))
            .collect();
        (
            ids(&everything),
            ctx.body_ids().len(),
            volumes,
            accounted_for(&loaded.0),
        )
    };
    // Transient ids are names of creation order, never of memory: the second
    // build comes out with the first's, bit for bit.
    assert_eq!(build(), build());
}
