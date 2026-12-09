//! The gate of stage M1.4 (`work/stages/M1-prismatic-mvp.md`): all fourteen
//! Tier-1 `op*` builtins, called through the real, unmodified standard
//! library, build what analysis says they build.
//!
//! * `@opExtrude`: blind, through-all, up-to face/body/vertex/next, a
//!   second direction, draft, planar solid faces, and edges swept into
//!   sheets. A symmetric extrude arrives as the standard library's mapped
//!   start/end bounds — the kernel takes no `symmetric` key (see
//!   `a_symmetric_extrude_straddles_the_sketch_plane`).
//! * `@opBoolean`: union, subtraction, intersection, subtract-complement,
//!   `keepTools`, grouping, sheets, and a cut that leaves two lumps becoming
//!   two bodies.
//! * `@opTransform` (translation, rotation, scaling, reflection),
//!   `@opOffsetFace` (planar and cylindrical), `@opPattern` (with rollback),
//!   `@opFitSpline`, `@opHelix`, `@opExtractWires`, `@opMateConnector`,
//!   `@opCreateCompositePart` (with rollback), and the M0.3 primitives
//!   `@opPoint`, `@opPlane`, `@opSphere`, `@opDeleteBodies`.
//!
//! Every scenario runs under a feature id that is not top level, so a
//! failure is rethrown instead of only recorded (`feature.fs`).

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

use common::{call, context as cad, id, kernel, load, near, unhandled};
use fs_interp::env::ModuleEnv;
use fs_interp::{Interp, Value};
use fs_kernel::{BodyId, BodyKind, CadContext, CadKernel, PlaneFrame};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/attributes.fs", version : "");
import(path : "onshape/std/boolean.fs", version : "");
import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/coordSystem.fs", version : "");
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

const GATE = makeId("gate");

// A reflection across the world YZ plane: x is negated, y and z kept.
function reflectionAcrossYZ() returns Transform
{
    return transform(matrix([[-1, 0, 0], [0, 1, 0], [0, 0, 1]]), vector(0, 0, 0) * meter);
}

function squareSketch(context is Context, id is Id, corner1 is Vector, corner2 is Vector, plane is Plane)
{
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : plane });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : corner1, "secondCorner" : corner2 });
    skSolve(sketch1);
}

// ---- opExtrude ------------------------------------------------------------

// A blind extrude through the standard library's own feature.
export function buildBlind(context is Context)
{
    const id = GATE + "blind";
    squareSketch(context, id, vector(0, 0) * millimeter, vector(20, 20) * millimeter, XY_PLANE);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}

// The start/end-bound form the standard library maps a symmetric extrude
// onto (extrudeCommon.fs): `symmetric` is its feature-level flag, already
// consumed there, so opExtrude only ever sees these bounds.
export function buildSymmetricMapped(context is Context)
{
    const id = GATE + "symmetricMapped";
    squareSketch(context, id, vector(0, 0) * millimeter, vector(20, 20) * millimeter, XY_PLANE);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 5 * millimeter,
                "startBound" : BoundingType.BLIND,
                "startDepth" : -5 * millimeter,
                "isStartBoundOpposite" : false
            });
}

// A cuboid, then a sketch beside it extruded through all: the extrusion is
// guaranteed to reach past everything.
export function buildThroughAll(context is Context)
{
    const id = GATE + "throughAll";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    squareSketch(context, id, vector(30, 0) * millimeter, vector(40, 10) * millimeter, XY_PLANE);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.THROUGH_ALL
            });
}

// Up to the top face of a cuboid, from a sketch on the XY plane below it.
export function buildUpToFace(context is Context)
{
    const id = GATE + "upToFace";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 10) * millimeter,
                "corner2" : vector(20, 20, 30) * millimeter
            });
    squareSketch(context, id, vector(5, 5) * millimeter, vector(15, 15) * millimeter, XY_PLANE);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.UP_TO_SURFACE,
                "endBoundEntity" : qContainsPoint(qCreatedBy(id + "box", EntityType.FACE), vector(10, 10, 30) * millimeter)
            });
}

// Up to the hypotenuse of a wedge: the bound face is slanted, so the cap
// must come out oblique, not flat at the reference point's height.
export function buildUpToSlant(context is Context)
{
    const id = GATE + "upToSlant";
    const xzPlane = plane(vector(0, 0, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0));
    const sketchW = newSketchOnPlane(context, id + "sketchW", { "sketchPlane" : xzPlane });
    skLineSegment(sketchW, "l1", { "start" : vector(0, 0) * millimeter, "end" : vector(60, 0) * millimeter });
    skLineSegment(sketchW, "l2", { "start" : vector(60, 0) * millimeter, "end" : vector(60, 30) * millimeter });
    skLineSegment(sketchW, "l3", { "start" : vector(60, 30) * millimeter, "end" : vector(0, 0) * millimeter });
    skSolve(sketchW);
    extrude(context, id + "wedge", {
                "entities" : qSketchRegion(id + "sketchW"),
                "endBound" : BoundingType.BLIND,
                "depth" : 40 * millimeter
            });
    const belowPlane = plane(vector(0, 0, -10) * millimeter, vector(0, 0, 1), vector(1, 0, 0));
    const sketchP = newSketchOnPlane(context, id + "sketchP", { "sketchPlane" : belowPlane });
    skRectangle(sketchP, "rectangle1", { "firstCorner" : vector(10, -20) * millimeter, "secondCorner" : vector(20, -10) * millimeter });
    skSolve(sketchP);
    extrude(context, id + "pillar", {
                "entities" : qSketchRegion(id + "sketchP"),
                "endBound" : BoundingType.UP_TO_SURFACE,
                "endBoundEntityFace" : qContainsPoint(qCreatedBy(id + "wedge", EntityType.FACE), vector(30, -20, 15) * millimeter)
            });
}

// Up to a vertex: the standard library builds a plane through it; here the
// vertex bound is passed to opExtrude directly.
export function buildUpToVertex(context is Context)
{
    const id = GATE + "upToVertex";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 10) * millimeter,
                "corner2" : vector(20, 20, 30) * millimeter
            });
    squareSketch(context, id, vector(5, 5) * millimeter, vector(15, 15) * millimeter, XY_PLANE);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.UP_TO_VERTEX,
                "endBoundEntity" : qNthElement(qFarthestAlong(qCreatedBy(id + "box", EntityType.VERTEX), vector(0, 0, 1)), 0)
            });
}

// Up to a body: the extrusion stops where it first meets the cuboid.
export function buildUpToBody(context is Context)
{
    const id = GATE + "upToBody";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    const plane1 = plane(vector(0, 0, -10) * millimeter, vector(0, 0, 1));
    squareSketch(context, id, vector(5, 5) * millimeter, vector(15, 15) * millimeter, plane1);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.UP_TO_BODY,
                "endBoundEntity" : qCreatedBy(id + "box", EntityType.BODY)
            });
}

// Up to next: the nearest body along the direction is the same cuboid.
export function buildUpToNext(context is Context)
{
    const id = GATE + "upToNext";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    const plane1 = plane(vector(0, 0, -10) * millimeter, vector(0, 0, 1));
    squareSketch(context, id, vector(5, 5) * millimeter, vector(15, 15) * millimeter, plane1);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.UP_TO_NEXT
            });
}

// A second direction, the way a direct caller passes it.
export function buildSecondDirection(context is Context)
{
    const id = GATE + "secondDirection";
    squareSketch(context, id, vector(0, 0) * millimeter, vector(20, 20) * millimeter, XY_PLANE);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter,
                "hasSecondDirection" : true,
                "secondDirectionBound" : BoundingType.BLIND,
                "secondDirectionDepth" : 5 * millimeter,
                "secondDirectionOppositeDirection" : true
            });
}

// Draft, inward (the section narrows along the extrusion) and outward.
export function buildDraft(context is Context)
{
    const id = GATE + "draft";
    squareSketch(context, id, vector(0, 0) * millimeter, vector(10, 10) * millimeter, XY_PLANE);
    opExtrude(context, id + "in", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter,
                "hasDraft" : true,
                "draftAngle" : 10 * degree,
                "draftPullDirection" : false
            });
    squareSketch(context, id + "o", vector(20, 0) * millimeter, vector(30, 10) * millimeter, XY_PLANE);
    opExtrude(context, id + "out", {
                "entities" : qSketchRegion(id + "o" + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter,
                "hasDraft" : true,
                "draftAngle" : 10 * degree,
                "draftPullDirection" : true
            });
}

// The planar top face of a cuboid, extruded into a boss.
export function buildFaceExtrude(context is Context)
{
    const id = GATE + "faceExtrude";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    opExtrude(context, id + "extrude1", {
                "entities" : qContainsPoint(qCreatedBy(id + "box", EntityType.FACE), vector(10, 10, 20) * millimeter),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter
            });
}

// A wire swept into a sheet.
export function buildSheetExtrude(context is Context)
{
    const id = GATE + "sheetExtrude";
    opFitSpline(context, id + "spline", {
                "points" : [
                    vector(0, 0, 0) * millimeter,
                    vector(10, 0, 0) * millimeter,
                    vector(20, 0, 0) * millimeter,
                    vector(30, 0, 0) * millimeter
                ]
            });
    opExtrude(context, id + "extrude1", {
                "entities" : qCreatedBy(id + "spline", EntityType.BODY),
                "bodyType" : ExtendedToolBodyType.SURFACE,
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter
            });
}

// ---- opBoolean ------------------------------------------------------------

function twoBoxes(context is Context, id is Id)
{
    fCuboid(context, id + "a", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    fCuboid(context, id + "b", {
                "corner1" : vector(10, 0, 0) * millimeter,
                "corner2" : vector(30, 20, 20) * millimeter
            });
}

export function buildBooleanUnion(context is Context)
{
    const id = GATE + "union";
    twoBoxes(context, id);
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.UNION,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY)
            });
}

export function buildBooleanSubtract(context is Context)
{
    const id = GATE + "subtract";
    twoBoxes(context, id);
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY)
            });
}

export function buildBooleanIntersect(context is Context)
{
    const id = GATE + "intersect";
    twoBoxes(context, id);
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.INTERSECTION,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY),
                "keepTools" : true
            });
}

// A keeps only what it shares with B; with keepTools B stays too.
export function buildSubtractComplement(context is Context)
{
    const id = GATE + "complement";
    twoBoxes(context, id);
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.SUBTRACT_COMPLEMENT,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY),
                "keepTools" : true
            });
}

// Grouping: two touching targets and a tool become one body.
export function buildGroupedUnion(context is Context)
{
    const id = GATE + "grouped";
    fCuboid(context, id + "a", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    fCuboid(context, id + "b", {
                "corner1" : vector(10, 0, 0) * millimeter,
                "corner2" : vector(20, 10, 10) * millimeter
            });
    fCuboid(context, id + "c", {
                "corner1" : vector(20, 0, 0) * millimeter,
                "corner2" : vector(30, 10, 10) * millimeter
            });
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.UNION,
                "targets" : qUnion([qCreatedBy(id + "a", EntityType.BODY), qCreatedBy(id + "b", EntityType.BODY)]),
                "tools" : qCreatedBy(id + "c", EntityType.BODY),
                "targetsAndToolsNeedGrouping" : true
            });
}

// Two coplanar sheets that share an edge join into one.
export function buildSheetBoolean(context is Context)
{
    const id = GATE + "sheetBool";
    opPlane(context, id + "planeA", {
                "plane" : plane(vector(5, 5, 0) * millimeter, vector(0, 0, 1)),
                "width" : 10 * millimeter,
                "height" : 10 * millimeter
            });
    opPlane(context, id + "planeB", {
                "plane" : plane(vector(15, 5, 0) * millimeter, vector(0, 0, 1)),
                "width" : 10 * millimeter,
                "height" : 10 * millimeter
            });
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.UNION,
                "targets" : qCreatedBy(id + "planeA", EntityType.BODY),
                "tools" : qCreatedBy(id + "planeB", EntityType.BODY),
                "allowSheets" : true
            });
}

// A slab through the middle of a bar cuts it in two: two bodies come out.
export function buildTwoLumps(context is Context)
{
    const id = GATE + "twoLumps";
    fCuboid(context, id + "bar", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(30, 10, 10) * millimeter
            });
    fCuboid(context, id + "slab", {
                "corner1" : vector(10, -5, -5) * millimeter,
                "corner2" : vector(20, 15, 15) * millimeter
            });
    opBoolean(context, id + "bool", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qCreatedBy(id + "bar", EntityType.BODY),
                "tools" : qCreatedBy(id + "slab", EntityType.BODY)
            });
}

// ---- opTransform ----------------------------------------------------------

export function buildTransforms(context is Context)
{
    const id = GATE + "transforms";
    fCuboid(context, id + "moved", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    opTransform(context, id + "translate", {
                "bodies" : qCreatedBy(id + "moved", EntityType.BODY),
                "transform" : transform(vector(100, 0, 0) * millimeter)
            });
    opTransform(context, id + "rotate", {
                "bodies" : qCreatedBy(id + "moved", EntityType.BODY),
                "transform" : rotationAround(line(vector(100, 0, 0) * millimeter, vector(0, 0, 1)), 90 * degree)
            });
    fCuboid(context, id + "scaled", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    opTransform(context, id + "scale", {
                "bodies" : qCreatedBy(id + "scaled", EntityType.BODY),
                "transform" : scaleUniformly(2)
            });
    fCuboid(context, id + "mirrored", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 20, 30) * millimeter
            });
    // A reflection: x negated, y and z kept.
    opTransform(context, id + "mirror", {
                "bodies" : qCreatedBy(id + "mirrored", EntityType.BODY),
                "transform" : reflectionAcrossYZ()
            });
}

// ---- opOffsetFace ---------------------------------------------------------

export function buildOffsetPlanar(context is Context, distance is number)
{
    const id = GATE + "offsetPlanar";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    opOffsetFace(context, id + "offset", {
                "moveFaces" : qContainsPoint(qCreatedBy(id + "box", EntityType.FACE), vector(10, 10, 20) * millimeter),
                "offsetDistance" : distance * millimeter
            });
}

export function buildOffsetCylinder(context is Context)
{
    const id = GATE + "offsetCylinder";
    fCylinder(context, id + "cyl", {
                "bottomCenter" : vector(0, 0, 0) * millimeter,
                "topCenter" : vector(0, 0, 20) * millimeter,
                "radius" : 10 * millimeter
            });
    opOffsetFace(context, id + "offset", {
                "moveFaces" : qGeometry(qCreatedBy(id + "cyl", EntityType.FACE), GeometryType.CYLINDER),
                "offsetDistance" : 2 * millimeter
            });
}

// ---- opPattern ------------------------------------------------------------

export function buildPattern(context is Context)
{
    const id = GATE + "pattern";
    fCuboid(context, id + "seed", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    setAttribute(context, {
                "entities" : qCreatedBy(id + "seed", EntityType.BODY),
                "attribute" : { "note" : 7 } as GateTag
            });
    opPattern(context, id + "pat", {
                "entities" : qCreatedBy(id + "seed", EntityType.BODY),
                "transforms" : [
                    transform(vector(20, 0, 0) * millimeter),
                    transform(vector(40, 0, 0) * millimeter)
                ],
                "instanceNames" : ["one", "two"]
            });
}

export function copyAttributes(context is Context) returns array
{
    return getAttributes(context, {
                "entities" : qCreatedBy(GATE + "pattern" + "pat" + "one", EntityType.BODY)
            });
}

// The pattern is built inside a feature that is then aborted: nothing of it
// may stay.
export function buildPatternRollback(context is Context)
{
    const id = GATE + "patternRollback";
    fCuboid(context, id + "seed", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    startFeature(context, id + "feature", {});
    opPattern(context, id + "feature" + "pat", {
                "entities" : qCreatedBy(id + "seed", EntityType.BODY),
                "transforms" : [transform(vector(20, 0, 0) * millimeter)],
                "instanceNames" : ["one"]
            });
    abortFeature(context, id + "feature");
}

// ---- wire operations ------------------------------------------------------

export function buildFitSpline(context is Context)
{
    const id = GATE + "fitSpline";
    opFitSpline(context, id + "spline", {
                "points" : [
                    vector(0, 0, 0) * millimeter,
                    vector(10, 0, 5) * millimeter,
                    vector(20, 10, 0) * millimeter,
                    vector(30, 0, -5) * millimeter
                ],
                "startDerivative" : vector(1, 0, 0) * millimeter,
                "endDerivative" : vector(1, 0, 0) * millimeter
            });
}

export function buildHelix(context is Context)
{
    const id = GATE + "helix";
    opHelix(context, id + "helix", {
                "direction" : vector(0, 0, 1),
                "axisStart" : vector(0, 0, 0) * millimeter,
                "startPoint" : vector(10, 0, 0) * millimeter,
                "interval" : [0, 2],
                "clockwise" : false,
                "helicalPitch" : 5 * millimeter,
                "spiralPitch" : 0 * millimeter
            });
    // A counterclockwise quarter turn reaches +y; a clockwise one -y.
    opHelix(context, id + "quarterCcw", {
                "direction" : vector(0, 0, 1),
                "axisStart" : vector(50, 0, 0) * millimeter,
                "startPoint" : vector(60, 0, 0) * millimeter,
                "interval" : [0, 0.25],
                "clockwise" : false,
                "helicalPitch" : 20 * millimeter,
                "spiralPitch" : 0 * millimeter
            });
    opHelix(context, id + "quarterCw", {
                "direction" : vector(0, 0, 1),
                "axisStart" : vector(100, 0, 0) * millimeter,
                "startPoint" : vector(110, 0, 0) * millimeter,
                "interval" : [0, 0.25],
                "clockwise" : true,
                "helicalPitch" : 20 * millimeter,
                "spiralPitch" : 0 * millimeter
            });
    // A spiral: the radius grows by 2 mm per revolution.
    opHelix(context, id + "spiral", {
                "direction" : vector(0, 0, 1),
                "axisStart" : vector(0, 50, 0) * millimeter,
                "startPoint" : vector(10, 50, 0) * millimeter,
                "interval" : [0, 2],
                "clockwise" : false,
                "helicalPitch" : 0 * millimeter,
                "spiralPitch" : 2 * millimeter
            });
}

// Two opposite edges of a construction plane become two wires; two adjacent
// ones become one wire of two edges.
export function buildExtractWires(context is Context)
{
    const id = GATE + "extract";
    opPlane(context, id + "plane", {
                "plane" : plane(vector(0, 0, 0) * millimeter, vector(0, 0, 1)),
                "width" : 10 * millimeter,
                "height" : 10 * millimeter
            });
    opExtractWires(context, id + "opposite", {
                "edges" : qUnion([
                        qNthElement(qCreatedBy(id + "plane", EntityType.EDGE), 0),
                        qNthElement(qCreatedBy(id + "plane", EntityType.EDGE), 2)
                    ])
            });
    opExtractWires(context, id + "adjacent", {
                "edges" : qUnion([
                        qNthElement(qCreatedBy(id + "plane", EntityType.EDGE), 0),
                        qNthElement(qCreatedBy(id + "plane", EntityType.EDGE), 1)
                    ])
            });
}

// ---- opMateConnector and opCreateCompositePart -----------------------------

export function buildMateConnector(context is Context)
{
    const id = GATE + "mate";
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    opMateConnector(context, id + "mc", {
                "coordSystem" : coordSystem(vector(5, 5, 10) * millimeter, vector(1, 0, 0), vector(0, 0, 1)),
                "owner" : qCreatedBy(id + "box", EntityType.BODY)
            });
}

export function buildComposite(context is Context)
{
    const id = GATE + "composite";
    fCuboid(context, id + "a", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    fCuboid(context, id + "b", {
                "corner1" : vector(20, 0, 0) * millimeter,
                "corner2" : vector(30, 10, 10) * millimeter
            });
    opCreateCompositePart(context, id + "group", {
                "bodies" : qUnion([qCreatedBy(id + "a", EntityType.BODY), qCreatedBy(id + "b", EntityType.BODY)]),
                "closed" : true
            });
}

export function buildCompositeRollback(context is Context)
{
    const id = GATE + "compositeRollback";
    fCuboid(context, id + "a", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(10, 10, 10) * millimeter
            });
    startFeature(context, id + "feature", {});
    opCreateCompositePart(context, id + "feature" + "group", {
                "bodies" : qCreatedBy(id + "a", EntityType.BODY)
            });
    abortFeature(context, id + "feature");
}

// ---- the M0.3 primitives, kept green ---------------------------------------

export function buildPrimitives(context is Context)
{
    const id = GATE + "primitives";
    opPoint(context, id + "point", { "point" : vector(1, 2, 3) * millimeter });
    opPlane(context, id + "plane", {
                "plane" : plane(vector(0, 0, 50) * millimeter, vector(0, 0, 1)),
                "width" : 10 * millimeter,
                "height" : 10 * millimeter
            });
    opSphere(context, id + "sphere", {
                "center" : vector(0, 0, 100) * millimeter,
                "radius" : 5 * millimeter
            });
    opDeleteBodies(context, id + "delete", {
                "entities" : qCreatedBy(id + "point", EntityType.BODY)
            });
}

type GateTag typecheck canBeGateTag;
predicate canBeGateTag(value is map)
{
    value.note is number;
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

fn cad_kernel(interp: &Interp) -> &CadKernel {
    interp.kernel.as_any().downcast_ref().unwrap()
}

/// Nothing was asked for that the kernel does not have, and every stub a
/// build rested on is a registered one.
fn accounted_for(interp: &Interp) {
    assert!(unhandled(interp).is_empty(), "{:?}", unhandled(interp));
    let registered: std::collections::BTreeSet<&str> =
        fs_kernel::stubs::all().map(|stub| stub.name).collect();
    for (stub, times) in cad_kernel(interp).stubs_used() {
        assert!(registered.contains(stub.as_str()), "{stub} is no stub");
        assert!(times > 0, "{stub} counted {times} times");
    }
}

/// The one body an operation made under `by`.
fn only_body(ctx: &CadContext, by: &[&str]) -> BodyId {
    let bodies = ctx.bodies_created_by(&id(by));
    assert_eq!(bodies.len(), 1, "one body by {:?}", by.join("/"));
    bodies[0]
}

fn solids_by(ctx: &CadContext, by: &[&str]) -> Vec<BodyId> {
    ctx.bodies_created_by(&id(by))
        .into_iter()
        .filter(|body| ctx.body_kind(*body) == Some(BodyKind::Solid))
        .collect()
}

fn volume(ctx: &CadContext, body: BodyId) -> f64 {
    ctx.volume(body, 1e-9).unwrap()
}

fn assert_box(ctx: &CadContext, body: BodyId, min: [f64; 3], max: [f64; 3]) {
    let bbox = ctx.bounding_box(body).unwrap();
    for k in 0..3 {
        assert!(
            (bbox.min[k] - min[k]).abs() < 1e-9 && (bbox.max[k] - max[k]).abs() < 1e-9,
            "{body}: box {:?}..{:?}, wanted {:?}..{:?}",
            bbox.min,
            bbox.max,
            min,
            max
        );
    }
}

const MM3: f64 = 1e-9;

#[test]
fn a_blind_extrude_is_the_features_own() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildBlind");
    let body = only_body(ctx, &["gate", "blind", "extrude1"]);
    assert!((volume(ctx, body) - 20.0 * 20.0 * 10.0 * MM3).abs() < 1e-15);
    assert_box(ctx, body, [0.0, 0.0, 0.0], [0.02, 0.02, 0.01]);
    accounted_for(&loaded.0);
}

#[test]
fn a_symmetric_extrude_straddles_the_sketch_plane() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    // The standard library maps a symmetric extrude onto the start and end
    // bounds before it calls; the kernel must not halve them again.
    fs(&mut loaded, &context, "buildSymmetricMapped");
    let mapped = only_body(ctx, &["gate", "symmetricMapped", "extrude1"]);
    assert!((volume(ctx, mapped) - 20.0 * 20.0 * 10.0 * MM3).abs() < 1e-15);
    assert_box(ctx, mapped, [0.0, 0.0, -0.005], [0.02, 0.02, 0.005]);
    accounted_for(&loaded.0);
}

#[test]
fn a_through_all_extrude_reaches_past_everything() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildThroughAll");
    let body = only_body(ctx, &["gate", "throughAll", "extrude1"]);
    // The farthest reach is the cuboid's top (by its loose box, which
    // through-all measures); the overshoot past it is deterministic.
    let cuboid = only_body(ctx, &["gate", "throughAll", "box"]);
    let top = ctx.bounding_box_with(cuboid, false).unwrap().max[2] + 1e-4;
    assert_box(ctx, body, [0.03, 0.0, 0.0], [0.04, 0.01, top]);
    assert!((volume(ctx, body) - 0.01 * 0.01 * top).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn an_up_to_face_extrude_stops_on_the_face() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildUpToFace");
    let body = only_body(ctx, &["gate", "upToFace", "extrude1"]);
    assert_box(ctx, body, [0.005, 0.005, 0.0], [0.015, 0.015, 0.03]);
    assert!((volume(ctx, body) - 0.01 * 0.01 * 0.03).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn an_up_to_face_extrude_caps_obliquely_on_a_slanted_face() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildUpToSlant");
    let body = only_body(ctx, &["gate", "upToSlant", "pillar"]);
    // The wedge's hypotenuse rises z = 0.5 x, so the pillar's height over
    // (x, y) is 10 mm + 0.5 x: V = int over [10,20]x[-20,-10] of
    // (10 + 0.5 x) = 1750 mm^3. A sweep that stopped at the reference
    // point's crossing would leave a flat cap at z = 5 mm (1500 mm^3).
    assert!((volume(ctx, body) - 1750.0 * MM3).abs() < 1e-9);
    // The cap is oblique: the pillar's top reaches z = 10 mm at x = 20.
    let bbox = ctx.bounding_box(body).unwrap();
    assert!((bbox.max[2] - 0.01).abs() < 1e-5, "{bbox:?}");
    accounted_for(&loaded.0);
}

#[test]
fn an_up_to_vertex_extrude_stops_on_the_vertices_plane() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildUpToVertex");
    let body = only_body(ctx, &["gate", "upToVertex", "extrude1"]);
    assert_box(ctx, body, [0.005, 0.005, 0.0], [0.015, 0.015, 0.03]);
    assert!((volume(ctx, body) - 0.01 * 0.01 * 0.03).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn an_up_to_body_extrude_stops_where_it_meets_the_body() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildUpToBody");
    let body = only_body(ctx, &["gate", "upToBody", "extrude1"]);
    // From the sketch at z = -10 mm to the cuboid's bottom at z = 0.
    assert_box(ctx, body, [0.005, 0.005, -0.01], [0.015, 0.015, 0.0]);
    assert!((volume(ctx, body) - 0.01 * 0.01 * 0.01).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn an_up_to_next_extrude_finds_the_nearest_body() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildUpToNext");
    let body = only_body(ctx, &["gate", "upToNext", "extrude1"]);
    assert_box(ctx, body, [0.005, 0.005, -0.01], [0.015, 0.015, 0.0]);
    assert!((volume(ctx, body) - 0.01 * 0.01 * 0.01).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn a_second_direction_extrudes_both_ways() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildSecondDirection");
    let body = only_body(ctx, &["gate", "secondDirection", "extrude1"]);
    assert_box(ctx, body, [0.0, 0.0, -0.005], [0.02, 0.02, 0.01]);
    assert!((volume(ctx, body) - 20.0 * 20.0 * 15.0 * MM3).abs() < 1e-15);
    accounted_for(&loaded.0);
}

#[test]
fn a_drafted_extrude_is_a_frustum() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildDraft");
    // A 10 mm square, 10 mm tall, walls leaning 10 degrees inward: the
    // frustum of analysis.
    let tan = 10.0_f64.to_radians().tan();
    let frustum =
        |side0: f64, side1: f64| 0.01 / 3.0 * (side0 * side0 + side1 * side1 + side0 * side1);
    let inward = only_body(ctx, &["gate", "draft", "in"]);
    let top_in = 0.01 - 2.0 * 0.01 * tan;
    assert!(
        near(volume(ctx, inward), frustum(0.01, top_in), 1e-6),
        "{}",
        volume(ctx, inward)
    );
    let outward = only_body(ctx, &["gate", "draft", "out"]);
    let top_out = 0.01 + 2.0 * 0.01 * tan;
    assert!(
        near(volume(ctx, outward), frustum(0.01, top_out), 1e-6),
        "{}",
        volume(ctx, outward)
    );
    let widen = 0.01 * tan;
    assert_box(
        ctx,
        outward,
        [0.02 - widen, -widen, 0.0],
        [0.03 + widen, 0.01 + widen, 0.01],
    );
    accounted_for(&loaded.0);
}

#[test]
fn a_planar_face_extrudes_into_a_boss() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildFaceExtrude");
    let body = only_body(ctx, &["gate", "faceExtrude", "extrude1"]);
    assert_box(ctx, body, [0.0, 0.0, 0.02], [0.02, 0.02, 0.03]);
    assert!((volume(ctx, body) - 0.02 * 0.02 * 0.01).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn a_wire_extrudes_into_a_sheet() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildSheetExtrude");
    let body = only_body(ctx, &["gate", "sheetExtrude", "extrude1"]);
    assert_eq!(ctx.body_kind(body), Some(BodyKind::Sheet));
    assert_box(ctx, body, [0.0, 0.0, 0.0], [0.03, 0.0, 0.01]);
    // The sheet is 30 mm by 10 mm.
    let mut brep_area = 0.0;
    ctx.with_brep(body, |brep| {
        let mut copy = brep.try_clone().unwrap();
        brep_area = copy.area(1e-9).unwrap();
    });
    assert!((brep_area - 0.03 * 0.01).abs() < 1e-9, "{brep_area}");
    accounted_for(&loaded.0);
}

#[test]
fn booleans_union_subtract_and_intersect() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    fs(&mut loaded, &context, "buildBooleanUnion");
    let union = only_body(ctx, &["gate", "union", "a"]);
    assert!((volume(ctx, union) - (20.0 * 20.0 * 20.0 + 10.0 * 20.0 * 20.0) * MM3).abs() < 1e-12);
    // The tool merged into the target and is gone.
    assert!(ctx
        .bodies_created_by(&id(&["gate", "union", "b"]))
        .is_empty());

    fs(&mut loaded, &context, "buildBooleanSubtract");
    let cut = only_body(ctx, &["gate", "subtract", "a"]);
    assert!((volume(ctx, cut) - 10.0 * 20.0 * 20.0 * MM3).abs() < 1e-12);
    assert!(ctx
        .bodies_created_by(&id(&["gate", "subtract", "b"]))
        .is_empty());

    fs(&mut loaded, &context, "buildBooleanIntersect");
    let met = only_body(ctx, &["gate", "intersect", "a"]);
    assert!((volume(ctx, met) - 10.0 * 20.0 * 20.0 * MM3).abs() < 1e-12);
    // keepTools: the tool is still there.
    let tool = only_body(ctx, &["gate", "intersect", "b"]);
    assert!((volume(ctx, tool) - 20.0 * 20.0 * 20.0 * MM3).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn a_subtract_complement_keeps_what_the_tools_cover() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildSubtractComplement");
    let kept = only_body(ctx, &["gate", "complement", "a"]);
    // A keeps only what it shares with B.
    assert!((volume(ctx, kept) - 10.0 * 20.0 * 20.0 * MM3).abs() < 1e-12);
    assert_box(ctx, kept, [0.01, 0.0, 0.0], [0.02, 0.02, 0.02]);
    // keepTools: B is untouched.
    let tool = only_body(ctx, &["gate", "complement", "b"]);
    assert!((volume(ctx, tool) - 20.0 * 20.0 * 20.0 * MM3).abs() < 1e-12);
    accounted_for(&loaded.0);
}

#[test]
fn a_grouped_union_joins_touching_targets_too() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildGroupedUnion");
    let joined = only_body(ctx, &["gate", "grouped", "a"]);
    assert!((volume(ctx, joined) - 30.0 * 10.0 * 10.0 * MM3).abs() < 1e-12);
    // b merged into a, and c (the tool) merged as well: no other solid of
    // the group is left.
    assert!(solids_by(ctx, &["gate", "grouped", "b"]).is_empty());
    assert!(solids_by(ctx, &["gate", "grouped", "c"]).is_empty());
    accounted_for(&loaded.0);
}

#[test]
fn two_sheets_that_share_an_edge_join() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildSheetBoolean");
    let joined = only_body(ctx, &["gate", "sheetBool", "planeA"]);
    assert_eq!(ctx.body_kind(joined), Some(BodyKind::Sheet));
    let mut area = 0.0;
    ctx.with_brep(joined, |brep| {
        let mut copy = brep.try_clone().unwrap();
        area = copy.area(1e-9).unwrap();
    });
    assert!((area - 2.0 * 0.01 * 0.01).abs() < 1e-9, "{area}");
    accounted_for(&loaded.0);
}

#[test]
fn a_cut_in_two_lumps_makes_two_bodies() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    let before = ctx.body_ids().len();
    fs(&mut loaded, &context, "buildTwoLumps");
    // The bar (30 mm) loses a 10 mm slab from the middle: two 10 mm pieces.
    let kept = only_body(ctx, &["gate", "twoLumps", "bar"]);
    assert!((volume(ctx, kept) - 10.0 * 10.0 * 10.0 * MM3).abs() < 1e-12);
    // The other lump is a new body, created by the boolean itself.
    let made = solids_by(ctx, &["gate", "twoLumps", "bool"]);
    assert_eq!(made.len(), 1, "{made:?}");
    assert!((volume(ctx, made[0]) - 10.0 * 10.0 * 10.0 * MM3).abs() < 1e-12);
    assert_eq!(
        ctx.body_ids().len(),
        before + 2,
        "the bar became two bodies; the slab is consumed"
    );
    accounted_for(&loaded.0);
}

#[test]
fn transforms_translate_rotate_scale_and_mirror() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildTransforms");

    let moved = only_body(ctx, &["gate", "transforms", "moved"]);
    // Translated by 100 mm, then turned a quarter turn (right-handed, so
    // counterclockwise seen from +z) about the vertical line through its
    // own corner: still a 10 mm cube of the same volume.
    assert!((volume(ctx, moved) - 1000.0 * MM3).abs() < 1e-15);
    assert_box(ctx, moved, [0.09, 0.0, 0.0], [0.1, 0.01, 0.01]);

    let scaled = only_body(ctx, &["gate", "transforms", "scaled"]);
    assert!((volume(ctx, scaled) - 8000.0 * MM3).abs() < 1e-12);
    assert_box(ctx, scaled, [0.0, 0.0, 0.0], [0.02, 0.02, 0.02]);

    let mirrored = only_body(ctx, &["gate", "transforms", "mirrored"]);
    assert!((volume(ctx, mirrored) - 6000.0 * MM3).abs() < 1e-12);
    assert_box(ctx, mirrored, [-0.01, 0.0, 0.0], [0.0, 0.02, 0.03]);
    accounted_for(&loaded.0);
}

#[test]
fn an_offset_face_moves_the_face_and_its_neighbors() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);

    // Outward: the cuboid grows by 5 mm on top, to the exact volume.
    call(
        &mut loaded.0,
        &loaded.1,
        "buildOffsetPlanar",
        vec![context.clone(), Value::from(5.0)],
    )
    .unwrap();
    let grown = only_body(ctx, &["gate", "offsetPlanar", "box"]);
    assert!(
        (volume(ctx, grown) - 0.02 * 0.02 * 0.025).abs() < 1e-12,
        "{}",
        volume(ctx, grown)
    );
    assert_box(ctx, grown, [0.0, 0.0, 0.0], [0.02, 0.02, 0.025]);
    accounted_for(&loaded.0);
}

#[test]
fn an_offset_face_inward_takes_material_away() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    call(
        &mut loaded.0,
        &loaded.1,
        "buildOffsetPlanar",
        vec![context.clone(), Value::from(-5.0)],
    )
    .unwrap();
    let shrunk = only_body(ctx, &["gate", "offsetPlanar", "box"]);
    assert!(
        (volume(ctx, shrunk) - 0.02 * 0.02 * 0.015).abs() < 1e-12,
        "{}",
        volume(ctx, shrunk)
    );
    assert_box(ctx, shrunk, [0.0, 0.0, 0.0], [0.02, 0.02, 0.015]);
    accounted_for(&loaded.0);
}

#[test]
fn an_offset_cylinder_face_changes_the_radius() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildOffsetCylinder");
    let grown = only_body(ctx, &["gate", "offsetCylinder", "cyl"]);
    let wanted = std::f64::consts::PI * 0.012 * 0.012 * 0.02;
    assert!(
        near(volume(ctx, grown), wanted, 1e-6),
        "{}",
        volume(ctx, grown)
    );
    assert_box(ctx, grown, [-0.012, -0.012, 0.0], [0.012, 0.012, 0.02]);
    accounted_for(&loaded.0);
}

#[test]
fn a_pattern_copies_bodies_under_instance_names() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildPattern");
    let seed = only_body(ctx, &["gate", "pattern", "seed"]);
    assert_box(ctx, seed, [0.0, 0.0, 0.0], [0.01, 0.01, 0.01]);
    let one = only_body(ctx, &["gate", "pattern", "pat", "one"]);
    assert_box(ctx, one, [0.02, 0.0, 0.0], [0.03, 0.01, 0.01]);
    let two = only_body(ctx, &["gate", "pattern", "pat", "two"]);
    assert_box(ctx, two, [0.04, 0.0, 0.0], [0.05, 0.01, 0.01]);
    for copy in [one, two] {
        assert!((volume(ctx, copy) - 1000.0 * MM3).abs() < 1e-15);
    }
    // The seed's body-level attribute was copied onto the instances.
    let attributes = fs(&mut loaded, &context, "copyAttributes");
    let values = attributes.as_array().unwrap();
    assert_eq!(values.len(), 1, "{attributes}");
    assert_eq!(
        values[0]
            .get(&Value::from("note"))
            .and_then(|v| v.as_number()),
        Some(7.0)
    );
    accounted_for(&loaded.0);
}

#[test]
fn a_pattern_rolls_back_with_its_feature() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    let before = ctx.body_ids().len();
    fs(&mut loaded, &context, "buildPatternRollback");
    // The seed stays; the copy the aborted feature made is gone.
    assert_eq!(ctx.body_ids().len(), before + 1);
    assert_eq!(
        solids_by(ctx, &["gate", "patternRollback", "feature", "pat"]).len(),
        0
    );
    assert_eq!(ctx.snapshot_count(), 0);
    accounted_for(&loaded.0);
}

#[test]
fn a_fit_spline_is_a_wire_through_its_points() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildFitSpline");
    let body = only_body(ctx, &["gate", "fitSpline", "spline"]);
    assert_eq!(ctx.body_kind(body), Some(BodyKind::Wire));
    let view = ctx.topology(body).unwrap();
    assert_eq!(view.counts().to_string(), "0F/1E/2V");
    let bbox = ctx.bounding_box(body).unwrap();
    assert!(
        bbox.min[0] <= 1e-9 && bbox.max[0] >= 0.03 - 1e-9,
        "{bbox:?}"
    );
    accounted_for(&loaded.0);
}

#[test]
fn a_helix_is_a_wire_on_its_cylinder() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildHelix");

    // Two turns of radius 10 mm, 5 mm of pitch: the whole cylinder's box.
    let helix = only_body(ctx, &["gate", "helix", "helix"]);
    assert_eq!(ctx.body_kind(helix), Some(BodyKind::Wire));
    let bbox = ctx.bounding_box(helix).unwrap();
    for k in 0..2 {
        assert!(
            bbox.min[k] <= -0.01 + 1e-4 && bbox.min[k] >= -0.0105,
            "{bbox:?}"
        );
        assert!(
            bbox.max[k] >= 0.01 - 1e-4 && bbox.max[k] <= 0.0105,
            "{bbox:?}"
        );
    }
    assert!(
        (bbox.min[2]).abs() < 1e-6 && (bbox.max[2] - 0.01).abs() < 1e-6,
        "{bbox:?}"
    );

    // A right-hand helix (clockwise viewed along the direction it climbs)
    // reaches +y at a quarter turn; a counterclockwise one reaches -y.
    let cw = only_body(ctx, &["gate", "helix", "quarterCw"]);
    let cw_box = ctx.bounding_box(cw).unwrap();
    assert!(cw_box.max[1] > 0.009 && cw_box.min[1] > -1e-6, "{cw_box:?}");
    let ccw = only_body(ctx, &["gate", "helix", "quarterCcw"]);
    let ccw_box = ctx.bounding_box(ccw).unwrap();
    assert!(
        ccw_box.min[1] < -0.009 && ccw_box.max[1] < 1e-6,
        "{ccw_box:?}"
    );

    // The spiral's radius grows by 2 mm a turn: 14 mm after two, flat. It
    // ends on +x at the full radius; -x is reached a half turn earlier, at
    // 13 mm, and +y / -y between.
    let spiral = only_body(ctx, &["gate", "helix", "spiral"]);
    assert_eq!(ctx.body_kind(spiral), Some(BodyKind::Wire));
    let bbox = ctx.bounding_box(spiral).unwrap();
    assert!((bbox.max[0] - 0.014).abs() < 5e-4, "{bbox:?}");
    assert!((bbox.min[0] + 0.013).abs() < 5e-4, "{bbox:?}");
    assert!((bbox.max[1] - (0.05 + 0.0135)).abs() < 5e-4, "{bbox:?}");
    assert!((bbox.min[1] - (0.05 - 0.0125)).abs() < 5e-4, "{bbox:?}");
    assert!(
        bbox.min[2].abs() < 1e-9 && bbox.max[2].abs() < 1e-9,
        "{bbox:?}"
    );
    accounted_for(&loaded.0);
}

#[test]
fn extract_wires_copies_edges_into_wire_bodies() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildExtractWires");
    // Two opposite edges: two wires of one edge each.
    let opposite = ctx.bodies_created_by(&id(&["gate", "extract", "opposite"]));
    assert_eq!(opposite.len(), 2, "{opposite:?}");
    for wire in &opposite {
        assert_eq!(ctx.body_kind(*wire), Some(BodyKind::Wire));
        assert_eq!(
            ctx.topology(*wire).unwrap().counts().to_string(),
            "0F/1E/2V"
        );
    }
    // Two adjacent edges: one wire of two edges.
    let adjacent = ctx.bodies_created_by(&id(&["gate", "extract", "adjacent"]));
    assert_eq!(adjacent.len(), 1, "{adjacent:?}");
    assert_eq!(
        ctx.topology(adjacent[0]).unwrap().counts().to_string(),
        "0F/2E/3V"
    );
    accounted_for(&loaded.0);
}

#[test]
fn a_mate_connector_is_a_point_body_with_a_frame() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildMateConnector");
    let connector = only_body(ctx, &["gate", "mate", "mc"]);
    assert_eq!(ctx.body_kind(connector), Some(BodyKind::Point));
    assert_eq!(ctx.point_position(connector), Some([0.005, 0.005, 0.01]));
    assert_eq!(
        ctx.mate_connector(connector),
        Some(PlaneFrame {
            origin: [0.005, 0.005, 0.01],
            normal: [0.0, 0.0, 1.0],
            x_axis: [1.0, 0.0, 0.0],
        })
    );
    let owner = only_body(ctx, &["gate", "mate", "box"]);
    assert_eq!(ctx.mate_connector_owner(connector), Some(owner));
    assert_eq!(ctx.body_is_construction(connector), Some(true));
    accounted_for(&loaded.0);
}

#[test]
fn a_composite_part_groups_its_bodies() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildComposite");
    let a = only_body(ctx, &["gate", "composite", "a"]);
    let b = only_body(ctx, &["gate", "composite", "b"]);
    assert!(ctx.is_in_composite(a) && ctx.is_in_composite(b));
    assert_eq!(ctx.composite_constituents(a), Some(vec![a, b]));
    assert_eq!(ctx.composite_constituents(b), Some(vec![a, b]));
    let composites = ctx.composites();
    assert_eq!(composites.len(), 1);
    assert!(composites[0].1.closed);
    assert_eq!(
        composites[0].1.created_by,
        id(&["gate", "composite", "group"])
    );
    accounted_for(&loaded.0);
}

#[test]
fn a_composite_part_rolls_back_with_its_feature() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    fs(&mut loaded, &context, "buildCompositeRollback");
    let a = only_body(ctx, &["gate", "compositeRollback", "a"]);
    assert!(!ctx.is_in_composite(a));
    assert_eq!(ctx.composite_constituents(a), None);
    assert!(ctx.composites().is_empty());
    accounted_for(&loaded.0);
}

#[test]
fn the_m0_3_primitives_stay_green() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let ctx = cad(&context);
    let before = ctx.body_ids().len();
    fs(&mut loaded, &context, "buildPrimitives");
    // The point was deleted again; the plane and the sphere stay.
    assert_eq!(ctx.body_ids().len(), before + 2);
    let plane_body = only_body(ctx, &["gate", "primitives", "plane"]);
    assert!(ctx.plane(plane_body).is_some());
    let sphere = only_body(ctx, &["gate", "primitives", "sphere"]);
    assert!(
        (volume(ctx, sphere) - 4.0 / 3.0 * std::f64::consts::PI * 0.005_f64.powi(3)).abs() < 1e-12
    );
    assert!(ctx
        .bodies_created_by(&id(&["gate", "primitives", "point"]))
        .is_empty());
    accounted_for(&loaded.0);
}
