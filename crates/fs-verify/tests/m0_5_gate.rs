//! M0.5 gate (WORKLOG #011, dossier `M0.5`): STEP AP242 write + OCCT read-back
//! within 1e-6 relative volume/area on the four verification cases — box, lone
//! cylinder, box minus hole, box minus hole with four fillets — plus 3-run
//! byte-identical `--reproducible` output. Retires risk R01.

// Integration-test crate root: ADR-018 (b) — test code may panic and
// index; production code never does.
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use std::path::{Path, PathBuf};

use fs_export::{
    report::ReportExporter, Artifact, BrepExporter, ExportOptions, PartReport, StepExporter,
    StlExporter,
};
use fs_verify::{all_ok, failures, verify_step_against, Tolerances};
use smlib::{CurveKind, SmBrep, TopoSnapshot};

/// The M0.5 gate tolerance (dossier `M0.5`): 1e-6 relative on volume and area.
fn gate_tol() -> Tolerances {
    Tolerances::default()
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("fs2cad-m0.5-{name}"));
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn step_artifact(artifacts: &[Artifact]) -> PathBuf {
    artifacts
        .iter()
        .find_map(|a| match a {
            Artifact::Step(p) => Some(p.clone()),
            _ => None,
        })
        .expect("a STEP artifact")
}

/// The common gate flow: export `brep` as STEP (reproducible), read it back
/// through OCCT, and compare against the SMLib-measured reference within the
/// M0.5 tolerance.
fn roundtrip_gate(brep: &mut SmBrep, name: &str) {
    let dir = temp_dir(name);
    let reference = PartReport::from_brep(brep, name, 1.0e-6).expect("measure reference");
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    let artifacts = StepExporter::default()
        .export(brep, name, &dir, &opts)
        .expect("STEP export");
    let step = step_artifact(&artifacts);
    let findings =
        verify_step_against(&step, &reference, &gate_tol()).expect("round-trip verification");
    assert!(
        all_ok(&findings),
        "{name}: round-trip failures: {:?}",
        failures(&findings)
    );
}

/// The four vertical corner edges of a box `dx` by `dy` by `dz` (lines, full
/// height, at the box corners — the hole seam at the box centre is excluded).
fn vertical_corner_edges(snap: &TopoSnapshot, dx: f64, dy: f64, dz: f64) -> Vec<u32> {
    let mut out: Vec<u32> = Vec::new();
    for e in &snap.edges {
        if e.curve_kind != CurveKind::Line {
            continue;
        }
        let dz_edge = (e.end_point[2] - e.start_point[2]).abs();
        let dx_edge = (e.end_point[0] - e.start_point[0]).abs();
        let dy_edge = (e.end_point[1] - e.start_point[1]).abs();
        let x = e.start_point[0];
        let y = e.start_point[1];
        let at_corner_x = x.abs() < 1.0e-6 || (x - dx).abs() < 1.0e-6;
        let at_corner_y = y.abs() < 1.0e-6 || (y - dy).abs() < 1.0e-6;
        if dz_edge > dz * 0.9 && dx_edge < 1.0e-6 && dy_edge < 1.0e-6 && at_corner_x && at_corner_y
        {
            out.push(e.index);
        }
    }
    out
}

#[test]
fn case_box_roundtrips_within_1e_6() {
    let mut brep = SmBrep::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 20.0).expect("box");
    let v = brep.volume(1.0e-6).expect("volume");
    // SMLib's volume is accurate to ~1e-6 relative, so sanity-check
    // relatively; the 1e-6 gate itself is the round-trip comparison.
    assert!((v - 12000.0).abs() < 12000.0 * 1.0e-9, "box volume {v}");
    roundtrip_gate(&mut brep, "box");
}

#[test]
fn case_lone_cylinder_roundtrips_within_1e_6() {
    let mut brep = SmBrep::cylinder([0.0, 0.0, 0.0], 5.0, 20.0).expect("cylinder");
    let v = brep.volume(1.0e-6).expect("volume");
    let expected = 500.0 * std::f64::consts::PI;
    assert!(
        (v - expected).abs() < expected * 1.0e-9,
        "cylinder volume {v}"
    );
    roundtrip_gate(&mut brep, "cylinder");
}

#[test]
fn case_box_minus_hole_roundtrips_within_1e_6() {
    let mut plate = SmBrep::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 20.0).expect("box");
    let hole = SmBrep::cylinder([15.0, 10.0, -1.0], 5.0, 22.0).expect("hole");
    plate.boolean_difference(hole).expect("subtract hole");
    let v = plate.volume(1.0e-6).expect("volume");
    let expected = 12000.0 - 500.0 * std::f64::consts::PI;
    assert!((v - expected).abs() < expected * 1.0e-9, "plate volume {v}");
    roundtrip_gate(&mut plate, "box_minus_hole");
}

#[test]
fn case_box_minus_hole_with_four_fillets_roundtrips_within_1e_6() {
    let mut plate = SmBrep::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 20.0).expect("box");
    let hole = SmBrep::cylinder([15.0, 10.0, -1.0], 5.0, 22.0).expect("hole");
    plate.boolean_difference(hole).expect("subtract hole");
    let snap: TopoSnapshot = plate.inspect(false).expect("inspect");
    let corners = vertical_corner_edges(&snap, 30.0, 20.0, 20.0);
    assert_eq!(
        corners.len(),
        4,
        "four vertical corner edges, got {corners:?}"
    );
    plate.fillet_edges(&corners, 2.0).expect("fillet corners");
    let v = plate.volume(1.0e-6).expect("volume");
    // Each corner fillet removes (1 - pi/4) * r^2 * h.
    let removed = 4.0 * (1.0 - std::f64::consts::FRAC_PI_4) * 4.0 * 20.0;
    let expected = 12000.0 - 500.0 * std::f64::consts::PI - removed;
    assert!(
        (v - expected).abs() < expected * 1.0e-9,
        "filleted volume {v} vs {expected}"
    );
    roundtrip_gate(&mut plate, "box_minus_hole_fillet");
}

#[test]
fn reproducible_exports_are_byte_identical_three_runs() {
    let dir = temp_dir("determinism");
    let opts = ExportOptions {
        reproducible: true,
        keep_smb: false,
    };
    // One fresh directory per run, same part name throughout: the exported
    // bytes embed the name, so the runs must not differ in it.
    let mut files: Vec<Vec<PathBuf>> = Vec::new();
    for run in 0_usize..3 {
        let run_dir = dir.join(format!("run{run}"));
        std::fs::create_dir_all(&run_dir).expect("create run dir");
        let name = "box";
        let mut brep = SmBrep::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 20.0).expect("box");
        let step = step_artifact(
            &StepExporter::default()
                .export(&mut brep, name, &run_dir, &opts)
                .expect("step"),
        );
        let stl = StlExporter
            .export(&mut brep, name, &run_dir, &opts)
            .expect("stl")
            .into_iter()
            .find_map(|a| match a {
                Artifact::Stl(p) => Some(p),
                _ => None,
            })
            .expect("stl artifact");
        let report = ReportExporter::default()
            .export(&mut brep, name, &run_dir, &opts)
            .expect("report")
            .into_iter()
            .find_map(|a| match a {
                Artifact::Report(p) => Some(p),
                _ => None,
            })
            .expect("report artifact");
        files.push(vec![step, stl, report]);
    }
    for i in 1_usize..3 {
        for (a, b) in files[0].iter().zip(files[i].iter()) {
            let ba = std::fs::read(a).expect("read run 0");
            let bb = std::fs::read(b).expect("read run i");
            assert_eq!(ba, bb, "{} vs {}", a.display(), b.display());
        }
    }
}

#[test]
fn report_and_diff_engine_flag_a_volume_mismatch() {
    let dir = temp_dir("diff");
    let mut brep = SmBrep::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 20.0).expect("box");
    let reference = PartReport::from_brep(&mut brep, "box", 1.0e-6).expect("reference");
    let mut wrong = reference.clone();
    wrong.volume *= 1.001;
    let findings = fs_verify::compare_parts(&wrong, &reference, &gate_tol());
    let fails = failures(&findings);
    assert_eq!(
        fails.len(),
        1,
        "exactly the volume finding fails: {findings:?}"
    );
    assert_eq!(fails[0].metric, "volume");

    // The report writes and reads back losslessly.
    let path = dir.join("box.report.json");
    let report = fs_export::Report {
        schema: fs_export::report::REPORT_SCHEMA.to_string(),
        parts: vec![reference.clone()],
        features: Vec::new(),
        stubs_used: Default::default(),
        variables: Default::default(),
    };
    report.write(&path).expect("write report");
    let back = fs_export::Report::read(&path).expect("read report");
    assert_eq!(back.parts[0].volume, reference.volume);
    assert!(Path::new(&path).is_file());
}
