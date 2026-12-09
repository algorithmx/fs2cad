//! The M1.G gate, Suite S (PLAN.md §4 "M1 Exit Gate"): 16 synthetic std cases
//! — `fCuboid`, extrude variants, booleans, patterns, sphere/cylinder seam
//! tests — plus two converter-validation extras (ellipse edges, a real conical
//! face). Every case builds through the real, unmodified standard library's
//! `build(context)` path on `CadKernel` and asserts:
//!
//! * analytical ground truth (volume, surface area, tight bounding box, and
//!   logical F/E/V counts after seam/pole normalization) within
//!   `fs_verify::Tolerances` — the derivations are in the comments;
//! * the STEP round-trip through `smlib2step` + OCCT read-back within 1e-6
//!   relative (`verify_step_against`);
//! * 3-run byte-identity of STEP, STL and `report.json`
//!   (`compare_deterministic_runs`).
//!
//! Suite A (the 12 dcowden corpus models) is out of scope here: the corpus is
//! not in this workspace and its Onshape references need the user's approval
//! (WORKLOG #020).

// Integration-test crate root: ADR-018 (b) — test code may panic and index;
// production code never does.
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::rc::Rc;

use fs_export::report::ReportExporter;
use fs_export::{Artifact, BrepExporter, ExportOptions, PartReport, StepExporter, StlExporter};
use fs_interp::env::ModuleEnv;
use fs_interp::{DirLoader, Interp, MemoryLoader, Value};
use fs_kernel::{BodyId, BodyKind, CadContext, CadKernel};
use fs_verify::{all_ok, compare_deterministic_runs, failures, verify_step_against, Tolerances};

const MM: f64 = 0.001;

fn std_dir() -> PathBuf {
    if let Ok(path) = std::env::var("FS_STD_CORPUS") {
        return PathBuf::from(path);
    }
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../onshape-std-library-mirror");
    assert!(
        dir.is_dir(),
        "standard library not found at {}",
        dir.display()
    );
    dir
}

fn load(src: &str) -> (Interp, Rc<ModuleEnv>) {
    let mut loader = MemoryLoader::default();
    loader
        .modules
        .insert("test/main.fs".into(), src.to_string());
    loader.fallback = Some(Box::new(DirLoader { root: std_dir() }));
    let mut interp = Interp::new(Box::new(CadKernel::new()), Box::new(loader));
    let module = interp
        .load_module("test/main.fs")
        .expect("load test module");
    (interp, module)
}

/// Runs `build(context)` on a fresh kernel and returns the kernel + context.
fn run_build(src: &str) -> (Interp, Value) {
    let (mut interp, module) = load(src);
    let ctx = interp
        .eval_in(&module, "newContextWithDefaults()")
        .expect("newContextWithDefaults");
    let build = interp.eval_in(&module, "build").expect("build function");
    interp.call(&build, vec![ctx.clone()]).expect("build");
    (interp, ctx)
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("fs2cad-m1g-{name}"));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn artifact_path(artifacts: &[Artifact]) -> PathBuf {
    artifacts
        .iter()
        .find_map(|a| match a {
            Artifact::Step(p) | Artifact::Stl(p) | Artifact::Report(p) => Some(p.clone()),
            _ => None,
        })
        .expect("an artifact")
}

/// The solid bodies of a context, sorted by tight bounding-box minimum so the
/// order is geometric and deterministic.
fn solids_by_position(ctx: &CadContext) -> Vec<BodyId> {
    let mut solids: Vec<(BodyId, [f64; 3])> = ctx
        .body_ids()
        .into_iter()
        .filter(|id| ctx.body_kind(*id) == Some(BodyKind::Solid))
        .map(|id| {
            let min = ctx.bounding_box_with(id, true).expect("bbox").min;
            (id, min)
        })
        .collect();
    solids.sort_by(|a, b| a.1.partial_cmp(&b.1).expect("finite boxes"));
    solids.into_iter().map(|(id, _)| id).collect()
}

/// Analytical expectations for one solid body. All values in metres.
struct Expect {
    volume: f64,
    area: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    /// Logical (seam/pole-normalized) face/edge/vertex counts.
    counts: (usize, usize, usize),
}

impl Expect {
    fn new(
        volume: f64,
        area: f64,
        bbox_min: [f64; 3],
        bbox_max: [f64; 3],
        counts: (usize, usize, usize),
    ) -> Self {
        Expect {
            volume,
            area,
            bbox_min,
            bbox_max,
            counts,
        }
    }
}

fn assert_rel(metric: &str, case: &str, ours: f64, reference: f64, tol: f64) {
    let err = (ours - reference).abs() / reference.abs().max(1.0e-30);
    assert!(
        err <= tol,
        "{case}: {metric} {ours:.12e} vs analytical {reference:.12e} (rel {err:.3e})"
    );
}

fn assert_abs(metric: &str, case: &str, ours: f64, reference: f64, tol: f64) {
    let err = (ours - reference).abs();
    assert!(
        err <= tol,
        "{case}: {metric} {ours:.12e} vs analytical {reference:.12e} (abs {err:.3e})"
    );
}

fn check_body(ctx: &CadContext, case: &str, body: BodyId, expect: &Expect, tol: &Tolerances) {
    let mut brep = ctx
        .with_brep(body, |b| b.try_clone())
        .expect("body access")
        .expect("clone");
    let report = PartReport::from_brep(&mut brep, case, 1.0e-6).expect("measure");
    assert_rel("volume", case, report.volume, expect.volume, tol.volume_rel);
    assert_rel("area", case, report.area, expect.area, tol.area_rel);
    for axis in 0..3 {
        assert_abs(
            "bbox.min",
            case,
            report.bbox.min[axis],
            expect.bbox_min[axis],
            tol.bbox_abs,
        );
        assert_abs(
            "bbox.max",
            case,
            report.bbox.max[axis],
            expect.bbox_max[axis],
            tol.bbox_abs,
        );
    }
    let view = ctx.topology(body).expect("logical topology");
    let counts = view.counts();
    assert_eq!(
        (counts.faces, counts.edges, counts.vertices),
        expect.counts,
        "{case}: logical F/E/V (raw {:?})",
        view.raw_counts()
    );
}

/// STEP round-trip of one body: export, read back through OCCT, compare
/// against the SMLib-measured reference within the gate tolerances. The
/// reference and the export use separate clones: measuring mutates SMLib
/// caches on the body it runs on.
fn roundtrip_body(ctx: &CadContext, case: &str, body: BodyId, tol: &Tolerances) {
    let mut measured = ctx
        .with_brep(body, |b| b.try_clone())
        .expect("body access")
        .expect("clone");
    let reference = PartReport::from_brep(&mut measured, case, 1.0e-6).expect("report");
    let mut brep = ctx
        .with_brep(body, |b| b.try_clone())
        .expect("body access")
        .expect("clone");
    let dir = temp_dir(case);
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    let artifacts = StepExporter::default()
        .export(&mut brep, case, &dir, &opts)
        .expect("STEP export");
    let step = artifact_path(&artifacts);
    let findings = verify_step_against(&step, &reference, tol).expect("round-trip");
    for f in &findings {
        if f.metric == "step.volume" || f.metric == "step.area" {
            eprintln!(
                "M1G {case} {}: ours {:.12e} ref {:.12e} ({})",
                f.metric, f.ours, f.reference, f.detail
            );
        }
    }
    assert!(all_ok(&findings), "{case}: {:?}", failures(&findings));
}

/// Three fresh builds of `src`; STEP, STL and report of every solid body must
/// be byte-identical across the runs.
fn determinism_gate(case: &str, src: &str) {
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    let mut runs: Vec<BTreeMap<String, Vec<u8>>> = Vec::new();
    for run in 0..3_usize {
        let (interp, ctxv) = run_build(src);
        let _keep = interp;
        let ctx = ctxv.as_native::<CadContext>().expect("context");
        let dir = temp_dir(&format!("{case}-det{run}"));
        let mut artifacts: BTreeMap<String, Vec<u8>> = BTreeMap::new();
        for (index, body) in solids_by_position(ctx).into_iter().enumerate() {
            let name = format!("part{index}");
            let mut brep = ctx
                .with_brep(body, |b| b.try_clone())
                .expect("body access")
                .expect("clone");
            let step = StepExporter::default()
                .export(&mut brep, &name, &dir, &opts)
                .expect("STEP export");
            artifacts.insert(
                format!("{name}.step"),
                std::fs::read(artifact_path(&step)).expect("read step"),
            );
            let stl = StlExporter
                .export(&mut brep, &name, &dir, &opts)
                .expect("STL export");
            artifacts.insert(
                format!("{name}.stl"),
                std::fs::read(artifact_path(&stl)).expect("read stl"),
            );
            let report = ReportExporter::default()
                .export(&mut brep, &name, &dir, &opts)
                .expect("report export");
            artifacts.insert(
                format!("{name}.report.json"),
                std::fs::read(artifact_path(&report)).expect("read report"),
            );
        }
        runs.push(artifacts);
    }
    let findings = compare_deterministic_runs(&runs);
    assert!(
        all_ok(&findings),
        "{case}: determinism: {:?}",
        failures(&findings)
    );
}

/// The shared gate: analytical checks + per-body STEP round-trip + 3-run
/// byte-identity. `expects` are matched to the solids in bbox-min order.
fn gate(case: &str, src: &str, expects: &[Expect]) {
    let tol = Tolerances::default();
    let (interp, ctxv) = run_build(src);
    let kernel = interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .expect("the CAD kernel");
    {
        let ctx = ctxv.as_native::<CadContext>().expect("context");
        let solids = solids_by_position(ctx);
        assert_eq!(
            solids.len(),
            expects.len(),
            "{case}: solid body count (expects analytical part count)"
        );
        for (body, expect) in solids.iter().zip(expects.iter()) {
            check_body(ctx, case, *body, expect, &tol);
        }
        for body in &solids {
            roundtrip_body(ctx, case, *body, &tol);
        }
    }
    assert!(
        kernel.unhandled().is_empty(),
        "{case}: unhandled builtins: {:?}",
        kernel.unhandled()
    );
    determinism_gate(case, src);
}

// ---------------------------------------------------------------------------
// Case sources. Every case is a `build(context)` module over the unmodified
// std umbrella `geometry.fs`.
// ---------------------------------------------------------------------------

/// Case 1 — `fCuboid` 30x20x20 mm. V = 0.03*0.02*0.02; A = 2(0.03*0.02 + 0.03*0.02 +
/// 0.02*0.02); a box is 6F/12E/8V.
const S01_CUBOID: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    fCuboid(context, makeId("cuboid"), { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
}
"#;

/// Case 2 — `fCylinder` r=10 h=50 mm. V = pi r^2 h; A = 2 pi r h + 2 pi r^2;
/// logical 3F/2E/0V (the seam and its two vertices are hidden).
const S02_CYLINDER: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    fCylinder(context, makeId("cyl"), { "bottomCenter" : vector(0, 0, 0) * millimeter, "topCenter" : vector(0, 0, 50) * millimeter, "radius" : 10 * millimeter });
}
"#;

/// Case 3 — Sphere r=10 mm through `@opSphere` (the std `fSphere` precondition
/// demands a Query center, as in the M0.G gate). V = 4/3 pi r^3;
/// A = 4 pi r^2; logical 1F/0E/0V.
const S03_SPHERE: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    opSphere(context, makeId("sphere") + "sphere", { "center" : vector(0, 0, 0) * millimeter, "radius" : 10 * millimeter });
}
"#;

/// Case 4 — Rectangle sketch -> blind extrude. 40x30 mm profile, 12 mm deep.
/// V = 0.04*0.03*0.012; A = 2*0.04*0.03 + 2*(0.04+0.03)*0.012.
const S04_BLIND: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("blind");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(40, 30) * millimeter });
    skSolve(sketch1);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 12 * millimeter
            });
}
"#;

/// Case 5 — Rectangle + circle sketch -> blind extrude: a 100x60x10 mm plate with a
/// through hole of radius 10 mm. V = (0.1*0.06 - pi*0.01^2)*0.01;
/// A = 2(0.1*0.06 - pi*0.01^2) + 2(0.1+0.06)*0.01 + 2 pi*0.01*0.01; 7F/14E/8V.
const S05_PLATE_HOLE: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("plate");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(100, 60) * millimeter });
    skCircle(sketch1, "circle1", { "center" : vector(50, 30) * millimeter, "radius" : 10 * millimeter });
    skSolve(sketch1);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}
"#;

/// Case 6 — Symmetric (midplane) extrude: a 20x20 mm square, full depth 10 mm, so
/// the solid straddles the sketch plane, z in [-5, 5] mm.
/// V = 0.02^2*0.01; A = 2*0.02^2 + 4*0.02*0.01.
/// NOTE: this is the start/end-bound form std's own `extrudeCommon.fs` maps a
/// symmetric extrude to (startBound BLIND, startDepth -depth/2, endDepth
/// +depth/2). The std `extrude` feature itself cannot be used here: it leaves
/// `symmetric : true` in the map it hands `@opExtrude`, and the kernel's
/// (undocumented, not in geomOperations.fs's opExtrude contract) `symmetric`
/// handling halves the already-halved depth again — an interface request in
/// the M1.G handoff.
const S06_SYMMETRIC: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("sym");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(20, 20) * millimeter });
    skSolve(sketch1);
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
"#;

/// Case 7 — THROUGH_ALL in both directions. The absolute span is kernel-defined
/// (the loose box of the context plus a deterministic overshoot, M1.4), so
/// the analytical content is the exact prism cross-section and full coverage
/// of the reference cuboid on both sides; checked in the test body.
const S07_THROUGH_ALL: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("throughAll");
    fCuboid(context, id + "box", {
                "corner1" : vector(0, 0, 0) * millimeter,
                "corner2" : vector(20, 20, 20) * millimeter
            });
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(30, 0) * millimeter, "secondCorner" : vector(40, 10) * millimeter });
    skSolve(sketch1);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.THROUGH_ALL,
                "hasSecondDirection" : true,
                "secondDirectionBound" : BoundingType.THROUGH_ALL
            });
}
"#;

/// Case 8 — UP_TO_FACE with an oblique cap (the half-space trims of ADR-030). A
/// triangular wedge (legs 60 and 30 mm, 40 mm deep, hypotenuse rising
/// z = 0.5 x) is the bound; a 10x10 mm square at z = -10 mm extrudes up to
/// the hypotenuse face. The pillar's height over (x, y) is 10 + 0.5 x mm, so
/// V = integral over [10,20]x[-20,-10] of (10 + 0.5 x) = 1750 mm^3; its cap
/// is oblique with area 100/cos(atan(0.5)) = 100 sqrt(1.25) mm^2.
const S08_UP_TO_FACE: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("upto");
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
"#;

/// Case 9 — Second-direction extrude: a 20x20 mm square, 10 mm up and 5 mm down.
/// V = 0.02^2*0.015; A = 2*0.02^2 + 4*0.02*0.015.
const S09_SECOND_DIRECTION: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("second");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(20, 20) * millimeter });
    skSolve(sketch1);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter,
                "hasSecondDirection" : true,
                "secondDirectionBound" : BoundingType.BLIND,
                "secondDirectionDepth" : 5 * millimeter,
                "secondDirectionOppositeDirection" : true
            });
}
"#;

/// Case 10 — Drafted extrude (inward): a 10x10 mm square, 10 mm deep, walls leaning
/// 10 degrees inward — the frustum of analysis (as the M1.4 gate derives):
/// V = h/3 (a^2 + b^2 + a b) with b = a - 2 h tan(10 deg);
/// A = a^2 + b^2 + 2(a+b) h / cos(10 deg). The tapered sides are B-spline
/// surfaces in SMLib (probed), so the STEP path exercises the B-spline
/// surface conversion. Built through `@opExtrude` directly (the M1.4 gate's
/// form): the std `extrude` feature's draft path needs the `DEPENDENCY` query
/// type, which the kernel does not implement — an interface request in the
/// M1.G handoff.
const S10_DRAFT: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("draft");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(10, 10) * millimeter });
    skSolve(sketch1);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 10 * millimeter,
                "hasDraft" : true,
                "draftAngle" : 10 * degree,
                "draftPullDirection" : false
            });
}
"#;

/// Case 11 — UNION of two touching blocks: two 10 mm cubes sharing the x = 10 mm
/// face merge into one 20x10x10 box (the shared face dissolves, M0.4).
const S11_UNION: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("union");
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(10, 10, 10) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(10, 0, 0) * millimeter, "corner2" : vector(20, 10, 10) * millimeter });
    booleanBodies(context, id + "bool", {
                "operationType" : BooleanOperationType.UNION,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY)
            });
}
"#;

/// Case 12 — SUBTRACTION of two sketches (the PLAN exit case): a 100x60x10 mm plate
/// minus a blind-extruded circle of radius 10 mm — the same solid as case 5,
/// built by a boolean instead of one sketch.
const S12_SUBTRACTION: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("cut");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(100, 60) * millimeter });
    skSolve(sketch1);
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
    booleanBodies(context, id + "boolean1", {
                "operationType" : BooleanOperationType.SUBTRACTION,
                "targets" : qBodyType(qCreatedBy(id + "extrude1", EntityType.BODY), BodyType.SOLID),
                "tools" : qBodyType(qCreatedBy(id + "extrude2", EntityType.BODY), BodyType.SOLID)
            });
}
"#;

/// Case 13 — INTERSECTION of two overlapping 20 mm cubes offset 10 mm in x: the
/// shared 10x20x20 slab. V = 0.01*0.02*0.02.
const S13_INTERSECTION: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("intersect");
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(20, 20, 20) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(10, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
    booleanBodies(context, id + "bool", {
                "operationType" : BooleanOperationType.INTERSECTION,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY)
            });
}
"#;

/// Case 14 — SUBTRACT_COMPLEMENT: the target keeps only what the tool covers
/// (M1.4's semantics: A keeps A intersect B). Same 10x20x20 slab as case 13
/// by the complementary operation.
const S14_SUBTRACT_COMPLEMENT: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("complement");
    fCuboid(context, id + "a", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(20, 20, 20) * millimeter });
    fCuboid(context, id + "b", { "corner1" : vector(10, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
    booleanBodies(context, id + "bool", {
                "operationType" : BooleanOperationType.SUBTRACT_COMPLEMENT,
                "targets" : qCreatedBy(id + "a", EntityType.BODY),
                "tools" : qCreatedBy(id + "b", EntityType.BODY)
            });
}
"#;

/// Case 15 — `@opPattern` linear, 3 instances: a 10 mm cube patterned by (20, 0, 0)
/// and (40, 0, 0) mm. Three separate 10 mm cubes; `qCreatedBy(id + "pat" +
/// "one")` must find exactly instance one (checked in the test body).
const S15_PATTERN: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("pattern");
    fCuboid(context, id + "seed", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(10, 10, 10) * millimeter });
    opPattern(context, id + "pat", {
                "entities" : qCreatedBy(id + "seed", EntityType.BODY),
                "transforms" : [
                    transform(vector(20, 0, 0) * millimeter),
                    transform(vector(40, 0, 0) * millimeter)
                ],
                "instanceNames" : ["one", "two"]
            });
}

export function instanceCount(context is Context) returns number
{
    const id = makeId("pattern");
    return evaluateQueryCount(context, qCreatedBy(id + "pat" + "one", EntityType.BODY));
}
"#;

/// Case 16 — `@opOffsetFace` +5 mm on the top face of a 20 mm cube: the cube grows
/// to 20x20x25. V = 0.02*0.02*0.025; A = 2(0.02*0.02 + 2*0.02*0.025).
const S16_OFFSET_FACE: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("offset");
    fCuboid(context, id + "box", { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(20, 20, 20) * millimeter });
    opOffsetFace(context, id + "offset", {
                "moveFaces" : qContainsPoint(qCreatedBy(id + "box", EntityType.FACE), vector(10, 10, 20) * millimeter),
                "offsetDistance" : 5 * millimeter
            });
}
"#;

/// 17 (converter validation). An ellipse sketch -> blind extrude: a = 20 mm,
/// b = 10 mm, 10 mm deep. V = pi a b h. The area needs the ellipse
/// circumference, a complete elliptic integral; the test computes it by the
/// trapezoid rule (spectrally accurate for this analytic periodic integrand).
/// Logical 3F/2E/0V like a cylinder. Exercises the converter's ellipse 3D
/// edge curves.
const S17_ELLIPSE: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("ellipse");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skEllipse(sketch1, "ellipse1", { "center" : vector(0, 0) * millimeter, "majorAxis" : vector(1, 0), "majorRadius" : 20 * millimeter, "minorRadius" : 10 * millimeter });
    skSolve(sketch1);
    extrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}
"#;

/// 18 (converter validation). A drafted circular extrude (inward): r = 10 mm,
/// 20 mm deep, 10 degrees — a real conical side face (non-zero semi-angle) in
/// SMLib. Frustum: r_top = R - h tan(10 deg);
/// V = pi h/3 (R^2 + R r + r^2); A = pi (R + r) h/cos(10 deg) + pi (R^2 + r^2).
/// Through `@opExtrude` directly, as case 10 (the std draft path needs the
/// unimplemented DEPENDENCY query type).
const S18_DRAFTED_CYLINDER: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");
export function build(context is Context)
{
    const id = makeId("draftCyl");
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skCircle(sketch1, "circle1", { "center" : vector(0, 0) * millimeter, "radius" : 10 * millimeter });
    skSolve(sketch1);
    opExtrude(context, id + "extrude1", {
                "entities" : qSketchRegion(id + "sketch1"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : 20 * millimeter,
                "hasDraft" : true,
                "draftAngle" : 10 * degree,
                "draftPullDirection" : false
            });
}
"#;

// ---------------------------------------------------------------------------
// The 16 Suite S cases (+2 converter-validation extras)
// ---------------------------------------------------------------------------

#[test]
fn s01_fcuboid() {
    // V = 1.2e-5 m^3; A = 3.2e-3 m^2.
    gate(
        "s01-cuboid",
        S01_CUBOID,
        &[Expect::new(
            1.2e-5,
            3.2e-3,
            [0.0, 0.0, 0.0],
            [30.0 * MM, 20.0 * MM, 20.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s02_fcylinder_seam_normalized() {
    let r = 10.0 * MM;
    let h = 50.0 * MM;
    let volume = std::f64::consts::PI * r * r * h;
    let area = 2.0 * std::f64::consts::PI * r * h + 2.0 * std::f64::consts::PI * r * r;
    gate(
        "s02-cylinder",
        S02_CYLINDER,
        &[Expect::new(
            volume,
            area,
            [-r, -r, 0.0],
            [r, r, h],
            (3, 2, 0),
        )],
    );
}

#[test]
fn s03_sphere_seam_pole_normalized() {
    let r = 10.0 * MM;
    let volume = 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
    let area = 4.0 * std::f64::consts::PI * r * r;
    gate(
        "s03-sphere",
        S03_SPHERE,
        &[Expect::new(
            volume,
            area,
            [-r, -r, -r],
            [r, r, r],
            (1, 0, 0),
        )],
    );
}

#[test]
fn s04_blind_extrude() {
    gate(
        "s04-blind",
        S04_BLIND,
        &[Expect::new(
            0.04 * 0.03 * 0.012,
            2.0 * 0.04 * 0.03 + 2.0 * (0.04 + 0.03) * 0.012,
            [0.0, 0.0, 0.0],
            [40.0 * MM, 30.0 * MM, 12.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s05_extrude_plate_with_hole() {
    let hole = std::f64::consts::PI * 0.01 * 0.01;
    let volume = (0.1 * 0.06 - hole) * 0.01;
    let area = 2.0 * (0.1 * 0.06 - hole)
        + 2.0 * (0.1 + 0.06) * 0.01
        + 2.0 * std::f64::consts::PI * 0.01 * 0.01;
    gate(
        "s05-plate-hole",
        S05_PLATE_HOLE,
        &[Expect::new(
            volume,
            area,
            [0.0, 0.0, 0.0],
            [100.0 * MM, 60.0 * MM, 10.0 * MM],
            (7, 14, 8),
        )],
    );
}

#[test]
fn s06_symmetric_extrude() {
    gate(
        "s06-symmetric",
        S06_SYMMETRIC,
        &[Expect::new(
            0.02 * 0.02 * 0.01,
            2.0 * 0.02 * 0.02 + 4.0 * 0.02 * 0.01,
            [0.0, 0.0, -5.0 * MM],
            [20.0 * MM, 20.0 * MM, 5.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s07_through_all_both_sides() {
    let case = "s07-through-all";
    let tol = Tolerances::default();
    let (interp, ctxv) = run_build(S07_THROUGH_ALL);
    let kernel = interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .expect("the CAD kernel");
    {
        let ctx = ctxv.as_native::<CadContext>().expect("context");
        let solids = solids_by_position(ctx);
        assert_eq!(solids.len(), 2, "{case}: cuboid + through-all prism");
        // The cuboid (sorted first: its bbox min is the origin).
        let cuboid = solids[0];
        let mut cb = ctx
            .with_brep(cuboid, |b| b.try_clone())
            .expect("body access")
            .expect("clone");
        let cuboid_report = PartReport::from_brep(&mut cb, "cuboid", 1.0e-6).expect("report");
        assert_rel(
            "cuboid volume",
            case,
            cuboid_report.volume,
            8.0e-6,
            tol.volume_rel,
        );
        // The prism: exact 10x10 mm cross-section, spanning past the cuboid
        // on both sides; its absolute reach is kernel-defined (M1.4), so the
        // analytical checks pin the cross-section, the coverage and the
        // prism volume against its own measured span.
        let prism = solids[1];
        let mut pb = ctx
            .with_brep(prism, |b| b.try_clone())
            .expect("body access")
            .expect("clone");
        let report = PartReport::from_brep(&mut pb, "prism", 1.0e-6).expect("report");
        assert_abs(
            "prism min x",
            case,
            report.bbox.min[0],
            30.0 * MM,
            tol.bbox_abs,
        );
        assert_abs(
            "prism max x",
            case,
            report.bbox.max[0],
            40.0 * MM,
            tol.bbox_abs,
        );
        assert_abs("prism min y", case, report.bbox.min[1], 0.0, tol.bbox_abs);
        assert_abs(
            "prism max y",
            case,
            report.bbox.max[1],
            10.0 * MM,
            tol.bbox_abs,
        );
        assert!(
            report.bbox.min[2] < cuboid_report.bbox.min[2] - 1.0e-6,
            "{case}: through-all must pass below the cuboid: {} vs {}",
            report.bbox.min[2],
            cuboid_report.bbox.min[2]
        );
        assert!(
            report.bbox.max[2] > cuboid_report.bbox.max[2] + 1.0e-6,
            "{case}: through-all must pass above the cuboid: {} vs {}",
            report.bbox.max[2],
            cuboid_report.bbox.max[2]
        );
        let span = report.bbox.max[2] - report.bbox.min[2];
        assert_rel(
            "prism volume",
            case,
            report.volume,
            0.01 * 0.01 * span,
            tol.volume_rel,
        );
        let view = ctx.topology(prism).expect("topology");
        let counts = view.counts();
        assert_eq!(
            (counts.faces, counts.edges, counts.vertices),
            (6, 12, 8),
            "{case}: prism logical F/E/V"
        );
        roundtrip_body(ctx, case, cuboid, &tol);
        roundtrip_body(ctx, case, prism, &tol);
    }
    assert!(kernel.unhandled().is_empty(), "{case}: unhandled builtins");
    determinism_gate(case, S07_THROUGH_ALL);
}

#[test]
fn s08_up_to_face_oblique_cap() {
    // The wedge: triangle legs 60x30 mm, area 900 mm^2, 40 mm deep.
    let hyp = 0.06_f64.hypot(30.0 * MM);
    let wedge_volume = 0.5 * 0.06 * 0.03 * 0.04;
    let wedge_area = 2.0 * 0.5 * 0.06 * 0.03 + (0.06 + 0.03 + hyp) * 0.04;
    // The pillar: V = integral of (10 + 0.5 x) mm over [10,20]x[-20,-10] mm
    // = 1750 mm^3; the oblique cap is 100/cos(atan(0.5)) = 100 sqrt(1.25).
    let pillar_volume = 1750.0e-9;
    let cap = 100.0 * 1.25_f64.sqrt();
    let pillar_area = (100.0 + cap + 175.0 + 175.0 + 150.0 + 200.0) * 1.0e-6;
    gate(
        "s08-up-to-face",
        S08_UP_TO_FACE,
        &[
            // bbox-min order: the wedge (x from 0) sorts before the pillar.
            Expect::new(
                wedge_volume,
                wedge_area,
                [0.0, -40.0 * MM, 0.0],
                [60.0 * MM, 0.0, 30.0 * MM],
                (5, 9, 6),
            ),
            Expect::new(
                pillar_volume,
                pillar_area,
                [10.0 * MM, -20.0 * MM, -10.0 * MM],
                [20.0 * MM, -10.0 * MM, 10.0 * MM],
                (6, 12, 8),
            ),
        ],
    );
}

#[test]
fn s09_second_direction_extrude() {
    gate(
        "s09-second-direction",
        S09_SECOND_DIRECTION,
        &[Expect::new(
            0.02 * 0.02 * 0.015,
            2.0 * 0.02 * 0.02 + 4.0 * 0.02 * 0.015,
            [0.0, 0.0, -5.0 * MM],
            [20.0 * MM, 20.0 * MM, 10.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s10_drafted_extrude_frustum() {
    let tan = 10.0_f64.to_radians().tan();
    let a = 10.0 * MM;
    let b = a - 2.0 * a * tan;
    let h = 10.0 * MM;
    let volume = h / 3.0 * (a * a + b * b + a * b);
    let area = a * a + b * b + 2.0 * (a + b) * h / 10.0_f64.to_radians().cos();
    gate(
        "s10-draft",
        S10_DRAFT,
        &[Expect::new(
            volume,
            area,
            [0.0, 0.0, 0.0],
            [10.0 * MM, 10.0 * MM, 10.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s11_boolean_union_touching_blocks() {
    gate(
        "s11-union",
        S11_UNION,
        &[Expect::new(
            2.0e-6,
            1.0e-3,
            [0.0, 0.0, 0.0],
            [20.0 * MM, 10.0 * MM, 10.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s12_boolean_subtraction_two_sketches() {
    let hole = std::f64::consts::PI * 0.01 * 0.01;
    let volume = (0.1 * 0.06 - hole) * 0.01;
    let area = 2.0 * (0.1 * 0.06 - hole)
        + 2.0 * (0.1 + 0.06) * 0.01
        + 2.0 * std::f64::consts::PI * 0.01 * 0.01;
    gate(
        "s12-subtraction",
        S12_SUBTRACTION,
        &[Expect::new(
            volume,
            area,
            [0.0, 0.0, 0.0],
            [100.0 * MM, 60.0 * MM, 10.0 * MM],
            (7, 14, 8),
        )],
    );
}

#[test]
fn s13_boolean_intersection() {
    gate(
        "s13-intersection",
        S13_INTERSECTION,
        &[Expect::new(
            0.01 * 0.02 * 0.02,
            2.0 * (0.01 * 0.02 + 0.01 * 0.02 + 0.02 * 0.02),
            [10.0 * MM, 0.0, 0.0],
            [20.0 * MM, 20.0 * MM, 20.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s14_boolean_subtract_complement() {
    gate(
        "s14-subtract-complement",
        S14_SUBTRACT_COMPLEMENT,
        &[Expect::new(
            0.01 * 0.02 * 0.02,
            2.0 * (0.01 * 0.02 + 0.01 * 0.02 + 0.02 * 0.02),
            [10.0 * MM, 0.0, 0.0],
            [20.0 * MM, 20.0 * MM, 20.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s15_pattern_linear_three_instances() {
    let case = "s15-pattern";
    let cube = Expect::new(
        1.0e-6,
        6.0e-4,
        [0.0, 0.0, 0.0],
        [10.0 * MM, 10.0 * MM, 10.0 * MM],
        (6, 12, 8),
    );
    let cube_two = Expect::new(
        1.0e-6,
        6.0e-4,
        [20.0 * MM, 0.0, 0.0],
        [30.0 * MM, 10.0 * MM, 10.0 * MM],
        (6, 12, 8),
    );
    let cube_three = Expect::new(
        1.0e-6,
        6.0e-4,
        [40.0 * MM, 0.0, 0.0],
        [50.0 * MM, 10.0 * MM, 10.0 * MM],
        (6, 12, 8),
    );
    gate(case, S15_PATTERN, &[cube, cube_two, cube_three]);
    // qCreatedBy(id + "pat" + "one") finds exactly instance one.
    let (mut interp, ctxv) = run_build(S15_PATTERN);
    let module = interp.load_module("test/main.fs").expect("reload");
    let facts = interp.eval_in(&module, "instanceCount").expect("fn");
    let count = interp.call(&facts, vec![ctxv]).expect("instanceCount");
    assert_eq!(
        count.as_number().expect("a number"),
        1.0,
        "{case}: qCreatedBy(id + \"pat\" + \"one\") must find instance one"
    );
}

#[test]
fn s16_offset_face_grows_cuboid() {
    gate(
        "s16-offset-face",
        S16_OFFSET_FACE,
        &[Expect::new(
            0.02 * 0.02 * 0.025,
            2.0 * (0.02 * 0.02 + 2.0 * 0.02 * 0.025),
            [0.0, 0.0, 0.0],
            [20.0 * MM, 20.0 * MM, 25.0 * MM],
            (6, 12, 8),
        )],
    );
}

#[test]
fn s17_ellipse_extrude() {
    let a = 20.0 * MM;
    let b = 10.0 * MM;
    let h = 10.0 * MM;
    let volume = std::f64::consts::PI * a * b * h;
    // The circumference is a complete elliptic integral; the trapezoid rule
    // on the analytic periodic integrand converges spectrally.
    let n = 8192_u32;
    let circumference: f64 = (0..n)
        .map(|k| {
            let t = f64::from(k) * 2.0 * std::f64::consts::PI / f64::from(n);
            (a * a * t.sin() * t.sin() + b * b * t.cos() * t.cos()).sqrt()
        })
        .sum::<f64>()
        * 2.0
        * std::f64::consts::PI
        / f64::from(n);
    let area = 2.0 * std::f64::consts::PI * a * b + circumference * h;
    gate(
        "s17-ellipse",
        S17_ELLIPSE,
        &[Expect::new(
            volume,
            area,
            [-a, -b, 0.0],
            [a, b, h],
            (3, 2, 0),
        )],
    );
}

#[test]
fn s18_drafted_cylinder_real_cone() {
    let big = 10.0 * MM;
    let h = 20.0 * MM;
    let angle = 10.0_f64.to_radians();
    let small = big - h * angle.tan();
    let volume = std::f64::consts::PI * h / 3.0 * (big * big + big * small + small * small);
    let slant = h / angle.cos();
    let area = std::f64::consts::PI * (big + small) * slant
        + std::f64::consts::PI * (big * big + small * small);
    gate(
        "s18-draft-cylinder",
        S18_DRAFTED_CYLINDER,
        &[Expect::new(
            volume,
            area,
            [-big, -big, 0.0],
            [big, big, h],
            (3, 2, 0),
        )],
    );
}
