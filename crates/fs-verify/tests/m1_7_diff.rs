//! M1.7 complete differential-harness gate.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use std::collections::{BTreeMap, BTreeSet};

use fs_export::{BBoxReport, FeatureReport, PartReport, Report};
use fs_verify::{
    all_ok, compare_deterministic_runs, compare_meshes, compare_reports, read_binary_stl,
    write_html_report, write_json_report, DiffReport, Tolerances,
};
use serde_json::json;
use smlib::tess::TriMesh;

fn part(name: &str) -> PartReport {
    PartReport {
        name: name.to_string(),
        volume: 12.0,
        area: 32.0,
        centroid: [1.0, 2.0, 3.0],
        moments_of_inertia: [4.0, 5.0, 6.0],
        products_of_inertia: [0.1, 0.2, 0.3],
        bbox: BBoxReport {
            min: [0.0; 3],
            max: [2.0, 3.0, 4.0],
        },
        faces: 6,
        edges: 12,
        vertices: 8,
        logical_faces: Some(6),
        logical_edges: Some(12),
        logical_vertices: Some(8),
        raw_faces: Some(6),
        raw_edges: Some(12),
        raw_vertices: Some(8),
        face_kinds: BTreeMap::from([("plane".to_string(), 6)]),
        bspline_faces: 0,
        is_manifold_solid: true,
    }
}

fn report() -> Report {
    Report {
        schema: fs_export::report::REPORT_SCHEMA.to_string(),
        parts: vec![part("box")],
        features: vec![FeatureReport {
            feature_id: "seed".to_string(),
            feature_type: "fCuboid".to_string(),
            status: Some("OK".to_string()),
            error_enum: None,
            message: None,
            fs_stack: Vec::new(),
            error_entities: Vec::new(),
            computed_parameters: BTreeMap::from([("depth".to_string(), json!(10.0))]),
        }],
        stubs_used: BTreeMap::new(),
        variables: BTreeMap::from([
            ("height".to_string(), json!(10.0)),
            ("label".to_string(), json!("box")),
        ]),
    }
}

fn triangle() -> TriMesh {
    TriMesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        normals: vec![[0.0, 0.0, 1.0]; 3],
        triangles: vec![[0, 1, 2]],
        face_ids: vec![0],
    }
}

#[test]
fn complete_report_comparison_covers_topology_features_variables_and_part_count() {
    let ours = report();
    let reference = report();
    let findings = compare_reports(&ours, &reference, &Tolerances::default());
    assert!(all_ok(&findings), "{findings:?}");
    for metric in [
        "part_count",
        "volume",
        "area",
        "centroid.x",
        "inertia.x",
        "inertia.xy",
        "bbox.min.x",
        "faces",
        "face_kinds.plane",
        "feature.seed.status",
        "feature.seed.computed.depth",
        "variables.height",
    ] {
        assert!(
            findings.iter().any(|finding| finding.metric == metric),
            "missing {metric}"
        );
    }

    let mut wrong = report();
    wrong.parts[0].volume = 13.0;
    wrong.features[0].status = Some("ERROR".to_string());
    wrong.variables.insert("height".to_string(), json!(10.1));
    let failures: BTreeSet<String> = compare_reports(&wrong, &reference, &Tolerances::default())
        .into_iter()
        .filter(|finding| !finding.ok)
        .map(|finding| finding.metric)
        .collect();
    assert!(failures.contains("volume"));
    assert!(failures.contains("feature.seed.status"));
    assert!(failures.contains("variables.height"));

    let mut missing = report();
    missing.parts.clear();
    assert!(
        compare_reports(&missing, &reference, &Tolerances::default())
            .iter()
            .any(|finding| finding.metric == "part_count" && !finding.ok)
    );
}

#[test]
fn bspline_topology_has_a_separate_plus_minus_one_allowance() {
    let ours = part("spline");
    let mut reference = part("spline");
    reference.bspline_faces = 1;
    reference.logical_faces = Some(7);
    let mut with_spline = ours.clone();
    with_spline.bspline_faces = 1;
    with_spline.face_kinds.insert("bspline".to_string(), 1);
    with_spline.face_kinds.insert("plane".to_string(), 5);
    reference.face_kinds = with_spline.face_kinds.clone();
    assert!(all_ok(&compare_reports(
        &Report {
            parts: vec![with_spline],
            ..report()
        },
        &Report {
            parts: vec![reference.clone()],
            ..report()
        },
        &Tolerances::default()
    )));

    reference.logical_faces = Some(8);
    assert!(!all_ok(&compare_reports(
        &Report {
            parts: vec![{
                let mut p = part("spline");
                p.bspline_faces = 1;
                p.face_kinds.insert("bspline".to_string(), 1);
                p.face_kinds.insert("plane".to_string(), 5);
                p
            }],
            ..report()
        },
        &Report {
            parts: vec![reference],
            ..report()
        },
        &Tolerances::default()
    )));
}

#[test]
fn hausdorff_is_two_sided_and_binary_stl_is_read_back() {
    let mesh = triangle();
    let same = compare_meshes(&mesh, &mesh, false, &Tolerances::default()).expect("Hausdorff");
    assert_eq!(same.ours, 0.0);
    assert!(same.ok);

    let mut shifted = triangle();
    for position in &mut shifted.positions {
        position[0] += 1.0e-3;
    }
    let finding =
        compare_meshes(&mesh, &shifted, false, &Tolerances::default()).expect("Hausdorff");
    assert!((finding.ours - 1.0e-3).abs() < 1.0e-12);
    assert!(!finding.ok);
    assert!(finding.detail.contains("two-sided"));

    let dir = std::env::temp_dir().join("fs2cad-m17-diff");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let stl = dir.join("triangle.stl");
    fs_export::stl::write_binary(&mesh, &stl).expect("write STL");
    let read = read_binary_stl(&stl).expect("read STL");
    assert_eq!(read.positions.len(), 3);
    assert_eq!(read.triangles, mesh.triangles);
}

#[test]
fn json_html_and_three_run_determinism_reports_are_complete() {
    let findings = compare_reports(&report(), &report(), &Tolerances::default());
    let diff = DiffReport::new(findings);
    let dir = std::env::temp_dir().join("fs2cad-m17-report");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let json_path = dir.join("diff.json");
    let html_path = dir.join("diff.html");
    write_json_report(&json_path, &diff).expect("JSON report");
    write_html_report(&html_path, &diff).expect("HTML report");
    let json: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&json_path).expect("read JSON")).expect("parse JSON");
    assert_eq!(json["schema"], "fs2cad-diff/1");
    assert_eq!(json["ok"], true);
    let html = std::fs::read_to_string(&html_path).expect("read HTML");
    assert!(html.contains("<!doctype html>"));
    assert!(html.contains("part_count"));
    assert!(html.contains("<style>"));

    let run = BTreeMap::from([("part.step".to_string(), b"same".to_vec())]);
    assert!(all_ok(&compare_deterministic_runs(&[
        run.clone(),
        run.clone(),
        run
    ])));
    let changed = BTreeMap::from([("part.step".to_string(), b"different".to_vec())]);
    assert!(!all_ok(&compare_deterministic_runs(&[
        BTreeMap::from([("part.step".to_string(), b"same".to_vec())]),
        changed,
        BTreeMap::from([("part.step".to_string(), b"same".to_vec())]),
    ])));
}
