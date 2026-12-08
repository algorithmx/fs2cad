//! M0.G CLI gate: `fscript build --fs` runs a FeatureScript build end-to-end
//! three times with --reproducible and every output is byte-identical; a
//! failed build aborts its open features and exits non-zero; `fscript diff`
//! accepts a round-tripped report. The exit cases are `fCuboid`, a sketch
//! extruded with a hole, and `newSketch` + blind `extrude` + `booleanBodies`.

// Integration-test crate root: ADR-018 (b).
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
use std::process::Command;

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

fn fscript() -> &'static str {
    env!("CARGO_BIN_EXE_fscript")
}

const MAIN_FS: &str = r#"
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

const BOOLEAN_FS: &str = r#"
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

const FCUBOID_FS: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

export function build(context is Context)
{
    fCuboid(context, makeId("cuboid"), { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
}
"#;

const FAILING_FS: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

export function build(context is Context)
{
    fCuboid(context, makeId("cuboid"), { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
    opExtrude(context, makeId("x"), { "entities" : qNothing(), "direction" : XY_PLANE.normal, "endBound" : BoundingType.BLIND, "depth" : 10 * millimeter });
}
"#;

#[test]
fn three_reproducible_runs_are_byte_identical() {
    let dir = std::env::temp_dir().join("fs2cad-m0g-cli");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let main_fs = dir.join("main.fs");
    std::fs::write(&main_fs, MAIN_FS).expect("write main.fs");

    let mut hashes: Vec<Vec<u8>> = Vec::new();
    for run in 0..3 {
        let out = dir.join(format!("run{run}"));
        std::fs::create_dir_all(&out).expect("run dir");
        let status = Command::new(fscript())
            .args([
                "build",
                "--fs",
                main_fs.to_str().expect("utf8 path"),
                "--std",
                std_dir().to_str().expect("utf8 path"),
                "--name",
                "plate",
                "--out",
                out.to_str().expect("utf8 path"),
                "--step",
                "--stl",
                "--report",
                "--reproducible",
            ])
            .status()
            .expect("run fscript build");
        assert!(status.success(), "build run {run} failed");
        for artifact in ["plate.step", "plate.stl", "plate.report.json"] {
            let bytes = std::fs::read(out.join(artifact)).expect("read artifact");
            if run == 0 {
                hashes.push(bytes);
            } else {
                let slot = match artifact {
                    "plate.step" => 0,
                    "plate.stl" => 1,
                    _ => 2,
                };
                assert_eq!(hashes[slot], bytes, "run {run} {artifact} differs");
            }
        }
    }

    // `fscript diff` accepts the round-tripped report.
    let report = dir.join("run0").join("plate.report.json");
    let step = dir.join("run0").join("plate.step");
    let status = Command::new(fscript())
        .args([
            "diff",
            report.to_str().expect("utf8 path"),
            report.to_str().expect("utf8 path"),
            "--step",
            step.to_str().expect("utf8 path"),
        ])
        .status()
        .expect("run fscript diff");
    assert!(status.success(), "diff must pass on a round-tripped report");
}

/// Three `--reproducible` CLI builds of `src`, byte-identical STEP/STL/report,
/// then `fscript diff` of the first run against its own STEP.
fn cli_three_runs(label: &str, name: &str, src: &str) {
    let dir = std::env::temp_dir().join(format!("fs2cad-m0g-cli-{label}"));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let main_fs = dir.join("main.fs");
    std::fs::write(&main_fs, src).expect("write main.fs");

    let mut hashes: Vec<Vec<u8>> = Vec::new();
    for run in 0..3 {
        let out = dir.join(format!("run{run}"));
        std::fs::create_dir_all(&out).expect("run dir");
        let status = Command::new(fscript())
            .args([
                "build",
                "--fs",
                main_fs.to_str().expect("utf8 path"),
                "--std",
                std_dir().to_str().expect("utf8 path"),
                "--name",
                name,
                "--out",
                out.to_str().expect("utf8 path"),
                "--step",
                "--stl",
                "--report",
                "--reproducible",
            ])
            .status()
            .expect("run fscript build");
        assert!(status.success(), "{label} build run {run} failed");
        for artifact in [
            format!("{name}.step"),
            format!("{name}.stl"),
            format!("{name}.report.json"),
        ] {
            let bytes = std::fs::read(out.join(&artifact)).expect("read artifact");
            if run == 0 {
                hashes.push(bytes);
            } else {
                let slot = if artifact.ends_with(".step") {
                    0
                } else if artifact.ends_with(".stl") {
                    1
                } else {
                    2
                };
                assert_eq!(hashes[slot], bytes, "{label} run {run} {artifact} differs");
            }
        }
    }

    let report = dir.join("run0").join(format!("{name}.report.json"));
    let step = dir.join("run0").join(format!("{name}.step"));
    let status = Command::new(fscript())
        .args([
            "diff",
            report.to_str().expect("utf8 path"),
            report.to_str().expect("utf8 path"),
            "--step",
            step.to_str().expect("utf8 path"),
        ])
        .status()
        .expect("run fscript diff");
    assert!(
        status.success(),
        "{label}: diff must pass on a round-tripped report"
    );
}

#[test]
fn fcuboid_cli_is_byte_identical_and_roundtrips() {
    cli_three_runs("cuboid", "cuboid", FCUBOID_FS);
}

#[test]
fn boolean_bodies_cli_is_byte_identical_and_roundtrips() {
    cli_three_runs("boolean", "cut", BOOLEAN_FS);
}

#[test]
fn a_failed_build_rolls_back_and_exits_two() {
    let dir = std::env::temp_dir().join("fs2cad-m0g-fail");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let main_fs = dir.join("main.fs");
    std::fs::write(&main_fs, FAILING_FS).expect("write main.fs");
    let out = dir.join("out");
    std::fs::create_dir_all(&out).expect("out dir");
    let status = Command::new(fscript())
        .args([
            "build",
            "--fs",
            main_fs.to_str().expect("utf8 path"),
            "--std",
            std_dir().to_str().expect("utf8 path"),
            "--name",
            "fail",
            "--out",
            out.to_str().expect("utf8 path"),
            "--step",
            "--report",
        ])
        .status()
        .expect("run fscript build");
    assert!(!status.success(), "a failing build must exit non-zero");
    assert_eq!(status.code(), Some(2), "exit code 2 for a feature error");
    // No artifacts from the failed build.
    assert!(
        !out.join("fail.step").exists(),
        "no STEP from a failed build"
    );
    assert!(
        !out.join("fail.report.json").exists(),
        "no report from a failed build"
    );
}
