//! M1.3: sketch arrangements, analytic/free-form curves and constraint residuals.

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
use fs_kernel::{BodyId, BodyKind, CadContext};
use std::rc::Rc;

const SRC: &str = r#"
FeatureScript 2960.0;

import(path : "onshape/std/context.fs", version : "");
import(path : "onshape/std/defaultFeatures.fs", version : "");
import(path : "onshape/std/extrude.fs", version : "");
import(path : "onshape/std/featureList.fs", version : "");
import(path : "onshape/std/geomOperations.fs", version : "");
import(path : "onshape/std/primitives.fs", version : "");
import(path : "onshape/std/query.fs", version : "");
import(path : "onshape/std/sketch.fs", version : "");
import(path : "onshape/std/surfaceGeometry.fs", version : "");
import(path : "onshape/std/units.fs", version : "");
import(path : "onshape/std/vector.fs", version : "");

function rectangle(sk is Sketch)
{
    skRectangle(sk, "r", {
        "firstCorner" : vector(0, 0) * millimeter,
        "secondCorner" : vector(10, 10) * millimeter
    });
}

function finish(context is Context, sketchId is Id, sk is Sketch, depth is ValueWithUnits)
{
    skSolve(sk);
    extrude(context, sketchId + "extrude", {
        "entities" : qSketchRegion(sketchId),
        "endBound" : BoundingType.BLIND,
        "depth" : depth
    });
}

export function split(context is Context, cross is boolean)
{
    const sid = makeId("split");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    rectangle(sk);
    skLineSegment(sk, "vertical", {
        "start" : vector(5, 0) * millimeter,
        "end" : vector(5, 10) * millimeter
    });
    if (cross)
    {
        skLineSegment(sk, "horizontal", {
            "start" : vector(0, 5) * millimeter,
            "end" : vector(10, 5) * millimeter
        });
    }
    finish(context, sid, sk, 1 * millimeter);
}

export function venn(context is Context)
{
    const sid = makeId("venn");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    skCircle(sk, "a", { "center" : vector(0, 0) * millimeter, "radius" : 1 * millimeter });
    skCircle(sk, "b", { "center" : vector(1, 0) * millimeter, "radius" : 1 * millimeter });
    finish(context, sid, sk, 1 * millimeter);
}

export function island(context is Context)
{
    const sid = makeId("island");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    rectangle(sk);
    skCircle(sk, "hole", { "center" : vector(5, 5) * millimeter, "radius" : 3 * millimeter });
    skCircle(sk, "island", { "center" : vector(5, 5) * millimeter, "radius" : 1 * millimeter });
    finish(context, sid, sk, 1 * millimeter);
}

export function construction(context is Context)
{
    const sid = makeId("construction");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    rectangle(sk);
    skLineSegment(sk, "construction", {
        "start" : vector(-2, -2) * millimeter,
        "end" : vector(12, 12) * millimeter,
        "construction" : true
    });
    skLineSegment(sk, "dangling", {
        "start" : vector(20, 20) * millimeter,
        "end" : vector(30, 30) * millimeter
    });
    skPoint(sk, "point", { "position" : vector(2, 3) * millimeter });
    finish(context, sid, sk, 2 * millimeter);
}

export function openOnly(context is Context)
{
    const sid = makeId("openOnly");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    skLineSegment(sk, "open", {
        "start" : vector(0, 0) * millimeter,
        "end" : vector(1, 0) * millimeter
    });
    skLineSegment(sk, "construction", {
        "start" : vector(0, 1) * millimeter,
        "end" : vector(1, 1) * millimeter,
        "construction" : true
    });
    skPoint(sk, "point", { "position" : vector(2, 3) * millimeter });
    skSolve(sk);
}

export function ellipse(context is Context, arc is boolean)
{
    const sid = makeId(arc ? "ellipticalArc" : "ellipse");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    if (arc)
    {
        skEllipticalArc(sk, "arc", {
            "center" : vector(0, 0) * millimeter,
            "majorAxis" : vector(0, 1),
            "majorRadius" : 20 * millimeter,
            "minorRadius" : 10 * millimeter,
            "startParameter" : 0,
            "endParameter" : 0.5
        });
        skLineSegment(sk, "diameter", {
            "start" : vector(0, 20) * millimeter,
            "end" : vector(0, -20) * millimeter
        });
    }
    else
    {
        skEllipse(sk, "ellipse", {
            "center" : vector(0, 0) * millimeter,
            "majorAxis" : vector(1, 0),
            "majorRadius" : 20 * millimeter,
            "minorRadius" : 10 * millimeter
        });
    }
    finish(context, sid, sk, 5 * millimeter);
}

export function spline(context is Context)
{
    const sid = makeId("spline");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    skFitSpline(sk, "closed", {
        "points" : [
            vector(-10, 0) * millimeter,
            vector(0, -8) * millimeter,
            vector(10, 0) * millimeter,
            vector(0, 8) * millimeter,
            vector(-10, 0) * millimeter
        ]
    });
    skFitSpline(sk, "construction", {
        "points" : [vector(0, 0) * millimeter, vector(2, 2) * millimeter,
                    vector(4, 0) * millimeter, vector(6, 2) * millimeter],
        "startDerivative" : vector(1, 0) * millimeter,
        "endDerivative" : vector(1, 0) * millimeter,
        "construction" : true
    });
    finish(context, sid, sk, 3 * millimeter);
}

export function sketchMembership(context is Context) returns map
{
    const sid = makeId("memberSketch");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    rectangle(sk);
    skSolve(sk);
    return {
        "sketch" : containsSketch(context, { (sid) : true, makeId("other") : true }),
        "notSketch" : containsSketch(context, { makeId("other") : true }),
        "empty" : containsSketch(context, {})
    };
}

export function satisfiedConstraints(context is Context)
{
    const sid = makeId("satisfiedConstraints");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    skLineSegment(sk, "horizontal", {
        "start" : vector(0, 0) * millimeter,
        "end" : vector(10, 0) * millimeter
    });
    skLineSegment(sk, "vertical", {
        "start" : vector(0, 0) * millimeter,
        "end" : vector(0, 10) * millimeter
    });
    skLineSegment(sk, "equal", {
        "start" : vector(20, 0) * millimeter,
        "end" : vector(30, 0) * millimeter
    });
    skCircle(sk, "circle", { "center" : vector(0, 0) * millimeter, "radius" : 5 * millimeter });
    skCircle(sk, "concentric", { "center" : vector(0, 0) * millimeter, "radius" : 5 * millimeter });
    skLineSegment(sk, "tangentLine", {
        "start" : vector(-10, -5) * millimeter,
        "end" : vector(10, -5) * millimeter
    });
    skConstraint(sk, "coincident", { "constraintType" : ConstraintType.COINCIDENT,
        "localFirst" : "horizontal.start", "localSecond" : "vertical.start" });
    skConstraint(sk, "horizontal", { "constraintType" : ConstraintType.HORIZONTAL, "localFirst" : "horizontal" });
    skConstraint(sk, "vertical", { "constraintType" : ConstraintType.VERTICAL, "localFirst" : "vertical" });
    skConstraint(sk, "perpendicular", { "constraintType" : ConstraintType.PERPENDICULAR,
        "localFirst" : "horizontal", "localSecond" : "vertical" });
    skConstraint(sk, "parallel", { "constraintType" : ConstraintType.PARALLEL,
        "localFirst" : "horizontal", "localSecond" : "equal" });
    skConstraint(sk, "equal", { "constraintType" : ConstraintType.EQUAL,
        "localFirst" : "horizontal", "localSecond" : "equal" });
    skConstraint(sk, "concentric", { "constraintType" : ConstraintType.CONCENTRIC,
        "localFirst" : "circle", "localSecond" : "concentric" });
    skConstraint(sk, "length", { "constraintType" : ConstraintType.LENGTH,
        "localFirst" : "horizontal", "length" : 10 * millimeter });
    skConstraint(sk, "distance", { "constraintType" : ConstraintType.DISTANCE,
        "localFirst" : "horizontal.start", "localSecond" : "horizontal.end",
        "direction" : DimensionDirection.HORIZONTAL, "length" : 10 * millimeter });
    skConstraint(sk, "diameter", { "constraintType" : ConstraintType.DIAMETER,
        "localFirst" : "circle", "length" : 10 * millimeter });
    skConstraint(sk, "radius", { "constraintType" : ConstraintType.RADIUS,
        "localFirst" : "circle", "length" : 5 * millimeter });
    skConstraint(sk, "angle", { "constraintType" : ConstraintType.ANGLE,
        "localFirst" : "horizontal", "localSecond" : "vertical", "angle" : 90 * degree });
    skPoint(sk, "middle", { "position" : vector(5, 0) * millimeter });
    skConstraint(sk, "midpoint", { "constraintType" : ConstraintType.MIDPOINT,
        "localFirst" : "middle", "localSecond" : "horizontal" });
    skConstraint(sk, "tangent", { "constraintType" : ConstraintType.TANGENT,
        "localFirst" : "circle", "localSecond" : "tangentLine" });
    skConstraint(sk, "fix", { "constraintType" : ConstraintType.FIX, "localFirst" : "horizontal" });
    skSolve(sk);
}

export function violatedConstraint(context is Context)
{
    const sid = makeId("violatedConstraint");
    const sk = newSketchOnPlane(context, sid, { "sketchPlane" : XY_PLANE });
    skLineSegment(sk, "slanted", {
        "start" : vector(0, 0) * millimeter,
        "end" : vector(10, 1) * millimeter
    });
    skConstraint(sk, "mustBeHorizontal", {
        "constraintType" : ConstraintType.HORIZONTAL,
        "localFirst" : "slanted"
    });
    skSolve(sk);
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

fn fs_bool(loaded: &mut Loaded, context: &Value, function: &str, arg: bool) -> Value {
    call(
        &mut loaded.0,
        &loaded.1,
        function,
        vec![context.clone(), Value::Bool(arg)],
    )
    .unwrap_or_else(|error| panic!("{function}: {error}"))
}

fn bodies(ctx: &CadContext, by: &[&str]) -> Vec<BodyId> {
    ctx.bodies_created_by(&id(by))
}

fn volumes(ctx: &CadContext, by: &[&str]) -> Vec<f64> {
    let mut values: Vec<f64> = bodies(ctx, by)
        .into_iter()
        .filter(|body| ctx.body_kind(*body) == Some(BodyKind::Solid))
        .map(|body| {
            let volume = ctx
                .with_brep(body, |brep| {
                    brep.volume(1e-9).or_else(|_| brep.volume(1e-6))
                })
                .unwrap();
            assert!(volume.is_ok(), "{body:?}: {volume:?}");
            volume.unwrap()
        })
        .collect();
    values.sort_by(|a, b| a.partial_cmp(b).unwrap());
    values
}

fn member<'a>(value: &'a Value, key: &str) -> &'a Value {
    value
        .as_map()
        .and_then(|map| map.get(&Value::from(key)))
        .unwrap()
}

#[test]
fn a_crossing_line_splits_a_rectangle_into_two_regions() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs_bool(&mut loaded, &context, "split", false);
    let ctx = cad(&context);
    assert_eq!(bodies(ctx, &["split", "imprint"]).len(), 2);
    let volumes = volumes(ctx, &["split", "extrude"]);
    assert_eq!(volumes.len(), 2);
    for volume in volumes {
        assert!(near(volume, 50e-9, 1e-8), "{volume}");
    }
    assert!(unhandled(&loaded.0).is_empty());
}

#[test]
fn a_plus_cross_splits_a_rectangle_into_four_regions() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs_bool(&mut loaded, &context, "split", true);
    let volumes = volumes(cad(&context), &["split", "extrude"]);
    assert_eq!(volumes.len(), 4);
    for volume in volumes {
        assert!(near(volume, 25e-9, 1e-8), "{volume}");
    }
}

#[test]
fn overlapping_circles_make_the_three_venn_regions() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "venn");
    let volumes = volumes(cad(&context), &["venn", "extrude"]);
    assert_eq!(volumes.len(), 3);
    let lens = 2.0 * std::f64::consts::PI / 3.0 - 3.0_f64.sqrt() / 2.0;
    let expected = [lens * 1e-9, (std::f64::consts::PI - lens) * 1e-9];
    assert!(near(volumes[0], expected[0], 1e-7), "{volumes:?}");
    assert!(near(volumes[1], expected[1], 1e-7), "{volumes:?}");
    assert!(near(volumes[2], expected[1], 1e-7), "{volumes:?}");
    let union = 2.0 * std::f64::consts::PI - lens;
    assert!(near(volumes.iter().sum::<f64>(), union * 1e-9, 1e-7));
}

#[test]
fn nested_loops_make_a_hole_and_an_island_region() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "island");
    let ctx = cad(&context);
    let regions = bodies(ctx, &["island", "imprint"]);
    assert_eq!(regions.len(), 2);
    let mut depths: Vec<usize> = regions
        .iter()
        .map(|body| ctx.region(*body).unwrap().depth)
        .collect();
    depths.sort();
    assert_eq!(depths, [0, 1]);
    let volumes = volumes(ctx, &["island", "extrude"]);
    assert_eq!(volumes.len(), 2);
    assert!(near(volumes[0], std::f64::consts::PI * 1e-9, 1e-7));
    assert!(
        near(
            volumes[1],
            (100.0 - 9.0 * std::f64::consts::PI) * 1e-9,
            1e-7
        ),
        "{volumes:?}"
    );
}

#[test]
fn construction_and_dangling_curves_do_not_change_the_closed_region() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "construction");
    let ctx = cad(&context);
    assert_eq!(bodies(ctx, &["construction", "imprint"]).len(), 2);
    let volumes = volumes(ctx, &["construction", "extrude"]);
    assert_eq!(volumes.len(), 1);
    assert!(near(volumes[0], 200e-9, 1e-12));
    let point = bodies(ctx, &["construction", "imprint"])
        .into_iter()
        .find(|body| ctx.body_kind(*body) == Some(BodyKind::Point))
        .unwrap();
    assert_eq!(ctx.point_position(point), Some([0.002, 0.003, 0.0]));
}

#[test]
fn an_open_or_point_only_sketch_solves_without_a_region() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "openOnly");
    let ctx = cad(&context);
    let made = bodies(ctx, &["openOnly", "imprint"]);
    assert_eq!(made.len(), 1);
    assert_eq!(ctx.body_kind(made[0]), Some(BodyKind::Point));
    assert!(ctx.region(made[0]).is_none());
}

#[test]
fn an_ellipse_extrudes_to_its_analytical_volume() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs_bool(&mut loaded, &context, "ellipse", false);
    let volumes = volumes(cad(&context), &["ellipse", "extrude"]);
    assert_eq!(volumes.len(), 1);
    let expected = std::f64::consts::PI * 0.02 * 0.01 * 0.005;
    assert!(
        near(volumes[0], expected, 1e-7),
        "{} != {expected}",
        volumes[0]
    );
}

#[test]
fn an_elliptical_arc_and_its_chord_extrude_to_half_an_ellipse() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs_bool(&mut loaded, &context, "ellipse", true);
    let volumes = volumes(cad(&context), &["ellipticalArc", "extrude"]);
    assert_eq!(volumes.len(), 1);
    let expected = 0.5 * std::f64::consts::PI * 0.02 * 0.01 * 0.005;
    assert!(
        near(volumes[0], expected, 1e-7),
        "{} != {expected}",
        volumes[0]
    );
}

#[test]
fn a_closed_interpolating_spline_solves_and_extrudes() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "spline");
    let volumes = volumes(cad(&context), &["spline", "extrude"]);
    assert_eq!(volumes.len(), 1);
    assert!(volumes[0] > 0.0);
    assert!(unhandled(&loaded.0).is_empty());
}

#[test]
fn contains_sketch_recognizes_only_sketch_ids_on_the_context() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let facts = fs(&mut loaded, &context, "sketchMembership");
    assert_eq!(member(&facts, "sketch").as_bool(), Some(true));
    assert_eq!(member(&facts, "notSketch").as_bool(), Some(false));
    assert_eq!(member(&facts, "empty").as_bool(), Some(false));
}

#[test]
fn satisfied_core_constraints_pass_residual_verification() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    fs(&mut loaded, &context, "satisfiedConstraints");
    assert!(unhandled(&loaded.0).is_empty());
}

#[test]
fn a_violated_constraint_is_reported_with_its_id_and_residual() {
    let _guard = kernel();
    let (mut loaded, context) = start();
    let error = call(
        &mut loaded.0,
        &loaded.1,
        "violatedConstraint",
        vec![context.clone()],
    )
    .expect_err("a slanted line is not horizontal");
    assert!(matches!(error.kind, ErrorKind::Runtime(_)), "{error}");
    assert!(error.to_string().contains("mustBeHorizontal"), "{error}");
    assert!(error.to_string().contains("residual"), "{error}");
    assert!(bodies(cad(&context), &["violatedConstraint", "imprint"]).is_empty());
}
