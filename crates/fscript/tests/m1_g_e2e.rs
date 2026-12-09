//! M1.G CLI gate: the Suite S shapes driven through the real `fscript build
//! --fs` command line. Each source is built three times with `--reproducible`
//! and its STEP, STL and `report.json` must be byte-identical across the runs;
//! `fscript diff` must accept the first run's report against its own STEP. The
//! failure path (a feature that throws) must exit 2 and write no artifacts.
//!
//! The sources mirror the M1.G Suite S cases that exercise the converter's
//! shared-edge shell closure: a boolean intersection, a drafted (frustum)
//! extrude, and a linear pattern.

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

/// Suite S case 13: INTERSECTION of two overlapping 20 mm cubes offset 10 mm.
const INTERSECTION_FS: &str = r#"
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

/// Suite S case 10: a drafted (inward) extrude whose tapered sides are
/// B-spline surfaces in SMLib.
const DRAFT_FS: &str = r#"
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

/// Suite S case 15: a linear pattern of three 10 mm cubes.
const PATTERN_FS: &str = r#"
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
"#;

/// A build that throws in the second feature (empty extrude entities).
const FAILING_FS: &str = r#"
import(path : "onshape/std/geometry.fs", version : "");

export function build(context is Context)
{
    fCuboid(context, makeId("cuboid"), { "corner1" : vector(0, 0, 0) * millimeter, "corner2" : vector(30, 20, 20) * millimeter });
    opExtrude(context, makeId("x"), { "entities" : qNothing(), "direction" : XY_PLANE.normal, "endBound" : BoundingType.BLIND, "depth" : 10 * millimeter });
}
"#;

/// Three `--reproducible` CLI builds of `src`, byte-identical STEP/STL/report,
/// then (for single-body sources) `fscript diff` of the first run against its
/// own STEP. `do_diff` is false for a multi-body source: `verify_step_against`
/// compares ONE report part against the whole read-back shape, and a pattern's
/// disjoint cubes read back as a single compound, so a per-part diff is not
/// meaningful there (the same reason `m0_g_e2e.rs` diffs single-body cases).
fn cli_three_runs(label: &str, name: &str, src: &str, do_diff: bool) {
    let dir = std::env::temp_dir().join(format!("fs2cad-m1g-cli-{label}"));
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

    if !do_diff {
        return;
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
fn boolean_intersection_cli_is_byte_identical_and_roundtrips() {
    cli_three_runs("intersection", "intersect", INTERSECTION_FS, true);
}

#[test]
fn drafted_extrude_cli_is_byte_identical_and_roundtrips() {
    cli_three_runs("draft", "draft", DRAFT_FS, true);
}

#[test]
fn pattern_cli_is_byte_identical() {
    cli_three_runs("pattern", "pattern", PATTERN_FS, false);
}

#[test]
fn a_failed_build_rolls_back_and_exits_two() {
    let dir = std::env::temp_dir().join("fs2cad-m1g-fail");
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
    assert!(
        !out.join("fail.step").exists(),
        "no STEP from a failed build"
    );
    assert!(
        !out.join("fail.report.json").exists(),
        "no report from a failed build"
    );
}
