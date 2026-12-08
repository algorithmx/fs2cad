//! The M0.G gate (WORKLOG #012): the end-to-end pipeline — real, unmodified
//! std running `build(context)` on the kernel — exports STEP/STL/report within
//! the M0.5 round-trip tolerance, and the sphere's seam/pole normalization
//! answers 1F/0E/0V through the standard library's queries. The through-hole
//! leaves the pipeline two ways: one sketch extruded, and two extrudes cut
//! by `booleanBodies`.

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

use std::path::PathBuf;
use std::rc::Rc;

use fs_export::{Artifact, BrepExporter, ExportOptions, PartReport, StepExporter};
use fs_interp::env::ModuleEnv;
use fs_interp::{DirLoader, Interp, MemoryLoader, Value};
use fs_kernel::{CadContext, CadKernel};
use fs_verify::{all_ok, failures, verify_step_against, Tolerances};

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

/// Runs `build(context)` and returns the kernel + the context value.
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
    let dir = std::env::temp_dir().join(format!("fs2cad-m0g-{name}"));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn step_path(artifacts: &[Artifact]) -> PathBuf {
    artifacts
        .iter()
        .find_map(|a| match a {
            Artifact::Step(p) => Some(p.clone()),
            _ => None,
        })
        .expect("a STEP artifact")
}

/// The common gate flow: export the built body and verify the OCCT read-back
/// against the SMLib-measured report within the M0.5 tolerance.
fn roundtrip_gate(interp: &Interp, ctx: &Value, name: &str) {
    let ctx = ctx
        .as_native::<CadContext>()
        .expect("a Context made by @newContext");
    let kernel = interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .expect("the CAD kernel");
    let solid = ctx
        .body_ids()
        .into_iter()
        .find(|id| ctx.body_kind(*id) == Some(fs_kernel::BodyKind::Solid))
        .expect("one solid body");
    let mut brep = ctx
        .with_brep(solid, |b| b.try_clone())
        .expect("body access")
        .expect("clone");
    let reference = PartReport::from_brep(&mut brep, name, 1.0e-6).expect("report");
    let dir = temp_dir(name);
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    let artifacts = StepExporter::default()
        .export(&mut brep, name, &dir, &opts)
        .expect("STEP export");
    let findings = verify_step_against(&step_path(&artifacts), &reference, &Tolerances::default())
        .expect("round-trip");
    assert!(all_ok(&findings), "{name}: {:?}", failures(&findings));
    // The driver's report carries the stub ledger: fCuboid and the plate build
    // on the registered stubs M0.4 documented, never on anything unhandled.
    assert!(kernel.unhandled().is_empty(), "unhandled builtins");
}

const FCUBOID_SRC: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

export function build(context is Context)
{
    fCuboid(context, makeId("cuboid"), { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
}
"#;

const PLATE_SRC: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

function sketchWithHole(context is Context, id is Id)
{
    const sketch1 = newSketchOnPlane(context, id + "sketch1", { "sketchPlane" : XY_PLANE });
    skRectangle(sketch1, "rectangle1", { "firstCorner" : vector(0, 0) * millimeter, "secondCorner" : vector(100, 60) * millimeter });
    skCircle(sketch1, "circle1", { "center" : vector(50, 30) * millimeter, "radius" : 10 * millimeter });
    skSolve(sketch1);
}

export function build(context is Context)
{
    sketchWithHole(context, makeId("plate"));
    extrude(context, makeId("plate") + "extrude1", {
                "entities" : qSketchRegion(makeId("plate") + "sketch1"),
                "endBound" : BoundingType.BLIND,
                "depth" : 10 * millimeter
            });
}
"#;

/// The PLAN exit case: two sketches, two blind extrudes, then `booleanBodies`
/// cuts the cylinder out of the plate. Same solid as `PLATE_SRC`.
const BOOLEAN_PLATE_SRC: &str = r#"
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

const SPHERE_SRC: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

export function build(context is Context)
{
    // The std's fSphere precondition demands a Query center (a vertex pick),
    // so the sphere is built through @opSphere directly — what is under test
    // here is the kernel's seam/pole normalization, not fSphere's pick logic.
    opSphere(context, makeId("sphere") + "sphere", { "center" : vector(0, 0, 0) * millimeter, "radius" : 5 * millimeter });
}

function owned(query is Query, entityType is EntityType) returns Query
{
    return qOwnedByBody(query, entityType);
}

export function facts(context is Context) returns map
{
    // The one solid body (the default construction planes are sheets).
    const body = qEntityFilter(qBodyType(qEverything(), BodyType.SOLID), EntityType.BODY);
    return {
        "bodies" : evaluateQueryCount(context, body),
        "faces" : evaluateQueryCount(context, owned(body, EntityType.FACE)),
        "edges" : evaluateQueryCount(context, owned(body, EntityType.EDGE)),
        "vertices" : evaluateQueryCount(context, owned(body, EntityType.VERTEX))
    };
}
"#;

fn map_count(value: &Value, key: &str) -> f64 {
    value
        .as_map()
        .and_then(|m| m.get(&Value::from(key)))
        .and_then(|v| v.as_number())
        .expect("a count")
}

#[test]
fn m0g_fcuboid_builds_and_roundtrips_end_to_end() {
    let (interp, ctx) = run_build(FCUBOID_SRC);
    {
        let ctx = ctx.as_native::<CadContext>().expect("context");
        let solid = ctx
            .body_ids()
            .into_iter()
            .find(|id| ctx.body_kind(*id) == Some(fs_kernel::BodyKind::Solid))
            .expect("solid body");
        let volume = ctx.volume(solid, 1.0e-6).expect("volume");
        assert!(
            (volume - 1.2e-5).abs() < 1.2e-5 * 1.0e-9,
            "cuboid volume {volume}"
        );
    }
    roundtrip_gate(&interp, &ctx, "cuboid");
}

#[test]
fn m0g_sketch_extrude_plate_roundtrips_end_to_end() {
    let (_interp, ctx) = run_build(PLATE_SRC);
    let ctx = ctx.as_native::<CadContext>().expect("context");
    let solid = ctx
        .body_ids()
        .into_iter()
        .find(|id| ctx.body_kind(*id) == Some(fs_kernel::BodyKind::Solid))
        .expect("solid body");
    let volume = ctx.volume(solid, 1.0e-6).expect("volume");
    let expected = 5.68584073464e-5;
    assert!(
        (volume - expected).abs() < expected * 1.0e-9,
        "plate volume {volume}"
    );
    // Round-trip through the pipeline.
    let dir = temp_dir("plate");
    let mut brep = ctx
        .with_brep(solid, |b| b.try_clone())
        .expect("body access")
        .expect("clone");
    let reference = PartReport::from_brep(&mut brep, "plate", 1.0e-6).expect("report");
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    let artifacts = StepExporter::default()
        .export(&mut brep, "plate", &dir, &opts)
        .expect("STEP export");
    let findings = verify_step_against(&step_path(&artifacts), &reference, &Tolerances::default())
        .expect("round-trip");
    assert!(all_ok(&findings), "plate: {:?}", failures(&findings));
}

#[test]
fn m0g_boolean_bodies_cut_roundtrips_end_to_end() {
    let (interp, ctx) = run_build(BOOLEAN_PLATE_SRC);
    {
        let ctx = ctx.as_native::<CadContext>().expect("context");
        let solid = ctx
            .body_ids()
            .into_iter()
            .find(|id| ctx.body_kind(*id) == Some(fs_kernel::BodyKind::Solid))
            .expect("solid body");
        let volume = ctx.volume(solid, 1.0e-6).expect("volume");
        let expected = 5.68584073464e-5;
        assert!(
            (volume - expected).abs() < expected * 1.0e-9,
            "boolean plate volume {volume}"
        );
        let solids = ctx
            .body_ids()
            .into_iter()
            .filter(|id| ctx.body_kind(*id) == Some(fs_kernel::BodyKind::Solid))
            .count();
        assert_eq!(solids, 1, "the tool is spent; one plate remains");
    }
    roundtrip_gate(&interp, &ctx, "boolean-plate");
}

#[test]
fn m0g_sphere_reports_one_face_zero_edges_zero_vertices() {
    let (mut interp, ctx) = run_build(SPHERE_SRC);
    let module = interp
        .load_module("test/main.fs")
        .expect("reload is a no-op");
    let facts = interp.eval_in(&module, "facts").expect("facts function");
    let facts = interp.call(&facts, vec![ctx]).expect("facts");
    assert_eq!(map_count(&facts, "bodies"), 1.0);
    assert_eq!(map_count(&facts, "faces"), 1.0);
    assert_eq!(map_count(&facts, "edges"), 0.0);
    assert_eq!(map_count(&facts, "vertices"), 0.0);
}
