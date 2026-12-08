//! M1.7 schema, selector, defaults, configuration, worker, and end-to-end gate.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use fs_driver::{defaults, runner, schema, selector, worker};
use serde_json::{json, Value};

fn valid_manifest() -> Value {
    json!({
        "schema": "fs-oneshot/1",
        "studios": {
            "custom": { "source": "FeatureScript 2960;" },
            "disk": "custom.fs"
        },
        "importMap": {
            "0123456789abcdef/1123456789abcdef/2123456789abcdef": "custom",
            "2123456789abcdef": { "studio": "disk", "version": "2960.0" }
        },
        "variables": {
            "height": "10 mm",
            "enabled": true,
            "label": "plate",
            "direction": { "vector": [0, 0, 1] }
        },
        "configurations": {
            "inputs": { "height": "10 mm" },
            "table": [
                { "name": "small", "overrides": { "variables.height": "10 mm", "extrude.depth": "#height" } },
                { "name": "large", "overrides": { "variables.height": "20 mm", "extrude.depth": "#height" } }
            ],
            "select": "all"
        },
        "features": [
            {
                "id": "sketch",
                "sketch": {
                    "plane": "XY_PLANE",
                    "entities": [
                        { "type": "lineSegment", "id": "bottom", "start": [0, 0], "end": [10, 0], "unit": "mm" }
                    ],
                    "constraints": []
                }
            },
            {
                "id": "extrude",
                "featureType": "extrude",
                "parameters": {
                    "entities": { "sketchRegion": "sketch" },
                    "endBound": "BoundingType.BLIND",
                    "depth": "10 mm"
                }
            }
        ],
        "outputs": {
            "formats": ["step", "stl", "gltf", "report"],
            "name": "plate",
            "reproducible": true
        }
    })
}

#[test]
fn schema_accepts_a_full_manifest_and_expands_named_configurations() {
    let manifest = schema::Manifest::from_value(valid_manifest()).expect("valid manifest");
    let jobs = schema::expand_configurations(&manifest, "all").expect("expand configurations");
    assert_eq!(jobs.len(), 2);
    assert_eq!(jobs[0].name, "small");
    assert_eq!(jobs[1].name, "large");
    assert_eq!(jobs[0].manifest.variables["height"], json!("10 mm"));
    assert_eq!(jobs[1].manifest.variables["height"], json!("20 mm"));
    assert_eq!(
        jobs[1].manifest.features[1].parameters()["depth"],
        json!("#height")
    );

    let one = schema::expand_configurations(&manifest, "large").expect("select large");
    assert_eq!(one.len(), 1);
    assert_eq!(one[0].name, "large");
}

#[test]
fn schema_rejects_unknown_versions_fields_configs_and_duplicate_feature_ids() {
    let mut unknown = valid_manifest();
    unknown["schema"] = json!("fs-oneshot/2");
    let error = schema::Manifest::from_value(unknown).expect_err("unknown schema");
    assert!(error.to_string().contains("fs-oneshot/1"));

    let mut unknown_field = valid_manifest();
    unknown_field["surprise"] = json!(true);
    assert!(schema::Manifest::from_value(unknown_field).is_err());

    let duplicate = json!({
        "schema": "fs-oneshot/1",
        "features": [
            { "id": "same", "featureType": "fCuboid" },
            { "id": "same", "featureType": "fCuboid" }
        ]
    });
    assert!(schema::Manifest::from_value(duplicate).is_err());

    let manifest = schema::Manifest::from_value(valid_manifest()).expect("valid manifest");
    assert!(schema::expand_configurations(&manifest, "missing").is_err());
}

#[test]
fn selector_compiler_covers_every_declarative_query_form() {
    let cases = vec![
        (
            json!({"createdBy":"extrude1", "entityType":"FACE"}),
            "qCreatedBy(makeId(\"extrude1\"), EntityType.FACE)",
        ),
        (
            json!({"sketchRegion":"sketch1", "filterInnerLoops":true}),
            "qSketchRegion(makeId(\"sketch1\"), true)",
        ),
        (
            json!({"geometry":"PLANE"}),
            "qGeometry(qEverything(), GeometryType.PLANE)",
        ),
        (
            json!({"entityType":"EDGE", "query":{"nothing":true}}),
            "qEntityFilter(qNothing(), EntityType.EDGE)",
        ),
        (
            json!({"bodyType":"SOLID"}),
            "qBodyType(qEverything(), BodyType.SOLID)",
        ),
        (
            json!({"containsPoint":[1,2,3]}),
            "qContainsPoint(qEverything(), vector(1, 2, 3) * meter)",
        ),
        (
            json!({"closestTo":[0,0,0]}),
            "qClosestTo(qEverything(), vector(0, 0, 0) * meter)",
        ),
        (
            json!({"parallelTo":"XY_PLANE"}),
            "qParallelPlanes(qEverything(), XY_PLANE)",
        ),
        (json!({"largest":true}), "qLargest(qEverything())"),
        (
            json!({"smallest":true, "query":{"nothing":true}}),
            "qSmallest(qNothing())",
        ),
        (json!({"nth":2}), "qNthElement(qEverything(), 2)"),
        (
            json!({"union":[{"nothing":true},{"everything":true}]}),
            "qUnion([qNothing(), qEverything()])",
        ),
        (
            json!({"intersection":[{"everything":true},{"nothing":true}]}),
            "qIntersection([qEverything(), qNothing()])",
        ),
        (
            json!({"subtraction":[{"everything":true},{"nothing":true}]}),
            "qSubtraction(qEverything(), qNothing())",
        ),
        (
            json!({"everything":{"entityType":"FACE"}}),
            "qEverything(EntityType.FACE)",
        ),
        (json!({"nothing":true}), "qNothing()"),
        (
            json!({"fs":"qCreatedBy(makeId(\"raw\"))"}),
            "qCreatedBy(makeId(\"raw\"))",
        ),
    ];
    for (input, expected) in cases {
        assert_eq!(
            selector::compile_selector(&input).expect("compile selector"),
            expected
        );
    }
    assert!(selector::compile_selector(&json!({"unknown": true})).is_err());
    assert_eq!(
        selector::compile_value(&json!("Light")).expect("string value"),
        "\"Light\""
    );
}

#[test]
fn precondition_defaults_are_extracted_from_custom_features() {
    let source = r#"
FeatureScript 2960;
export const custom = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Depth", "Default" : 5 * millimeter }
        isLength(definition.depth, LENGTH_BOUNDS);
        annotation { "Name" : "Enabled", "Default" : true }
        isBoolean(definition.enabled);
        annotation { "Name" : "Bound", "Default" : BoundingType.BLIND }
        definition.endBound is BoundingType;
        annotation { "Name" : "Limit", "valueBounds" : { "default" : 2 } }
        isInteger(definition.limit);
    }
    { }
);
"#;
    let defaults = defaults::extract_defaults(source).expect("extract defaults");
    assert_eq!(
        defaults.get("depth").map(String::as_str),
        Some("5 * millimeter")
    );
    assert_eq!(defaults.get("enabled").map(String::as_str), Some("true"));
    assert_eq!(
        defaults.get("endBound").map(String::as_str),
        Some("BoundingType.BLIND")
    );
    assert_eq!(defaults.get("limit").map(String::as_str), Some("2"));
}

#[test]
fn codegen_compiles_sketches_queries_variables_and_custom_defaults() {
    let mut input = valid_manifest();
    input["studios"]["custom"] = json!({ "source": r#"
FeatureScript 2960;
export const custom = defineFeature(function(context is Context, id is Id, definition is map)
    precondition { annotation { "Default" : 5 * millimeter } isLength(definition.depth, LENGTH_BOUNDS); }
    { }
);
"# });
    input["features"] = json!([
        {
            "id": "sketch",
            "sketch": {
                "plane": "XY_PLANE",
                "entities": [
                    {"type":"lineSegment", "id":"line", "start":[0,0], "end":[10,0], "unit":"mm"},
                    {"type":"circle", "id":"circle", "center":[5,5], "radius":"2 mm"}
                ],
                "constraints": [{"id":"c", "constraintType":"ConstraintType.COINCIDENT", "entities":[]}]
            }
        },
        {"id":"custom1", "featureType":"custom", "studio":"custom", "parameters":{}},
        {"id":"skipped", "featureType":"custom", "studio":"custom", "suppressed":true}
    ]);
    let manifest = schema::Manifest::from_value(input).expect("valid manifest");
    let module = runner::compile_module(&manifest).expect("compile module");
    assert!(module.contains("newSketchOnPlane(context, makeId(\"sketch\")"));
    assert!(module.contains("vector(0, 0) * millimeter"));
    assert!(module.contains("skSolve(sketch_sketch)"));
    assert!(module.contains("custom(context, makeId(\"custom1\"), { \"depth\": 5 * millimeter })"));
    assert!(!module.contains("makeId(\"skipped\")"));
    assert!(module.contains("export function build(context is Context)"));
}

#[cfg(unix)]
#[test]
fn worker_pool_maps_a_child_abort_to_exit_four() {
    use std::os::unix::fs::PermissionsExt;

    let dir = std::env::temp_dir().join("fs2cad-worker-crash");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let script = dir.join("crash-worker.sh");
    std::fs::write(&script, "#!/bin/sh\nkill -ABRT $$\n").expect("write crash worker");
    let mut permissions = std::fs::metadata(&script).expect("metadata").permissions();
    permissions.set_mode(0o755);
    std::fs::set_permissions(&script, permissions).expect("chmod");

    let spec = runner::JobSpec::default();
    let pool = worker::WorkerPool::new(script, 1);
    let results = pool.run(vec![spec]).expect("worker pool result");
    assert_eq!(results.len(), 1);
    assert_eq!(results[0].code, 4);
    assert!(results[0].error.as_deref().unwrap_or("").contains("crash"));
}

fn fscript_binary() -> std::path::PathBuf {
    let current = std::env::current_exe().expect("current test executable");
    let deps = current.parent().expect("deps directory");
    let release = deps.parent().expect("release directory");
    let binary = release.join("fscript");
    assert!(
        binary.is_file(),
        "fscript binary not found at {}",
        binary.display()
    );
    binary
}

fn std_directory() -> std::path::PathBuf {
    std::env::var_os("FS_STD_CORPUS")
        .map(std::path::PathBuf::from)
        .or_else(|| std::env::var_os("FS_STD_DIR").map(std::path::PathBuf::from))
        .expect("FS_STD_CORPUS or FS_STD_DIR")
}

fn executable_manifest() -> Value {
    json!({
        "schema": "fs-oneshot/1",
        "variables": {"height": "10 mm"},
        "configurations": {
            "table": [
                {"name":"small", "overrides":{"variables.height":"10 mm"}},
                {"name":"large", "overrides":{"variables.height":"20 mm"}}
            ],
            "select": "all"
        },
        "features": [
            {"id":"plateSketch", "sketch":{
                "plane":"XY_PLANE",
                "entities":[
                    {"type":"lineSegment","id":"bottom","start":[0,0],"end":[10,0],"unit":"mm"},
                    {"type":"lineSegment","id":"right","start":[10,0],"end":[10,10],"unit":"mm"},
                    {"type":"lineSegment","id":"top","start":[10,10],"end":[0,10],"unit":"mm"},
                    {"type":"lineSegment","id":"left","start":[0,10],"end":[0,0],"unit":"mm"}
                ],
                "constraints":[]
            }},
            {"id":"plateExtrude", "featureType":"extrude", "parameters":{
                "entities":{"sketchRegion":"plateSketch"},
                "endBound":"BoundingType.BLIND",
                "depth":"#height"
            }}
        ],
        "outputs":{"name":"plate", "formats":["step","stl","gltf","report"], "reproducible":true}
    })
}

#[test]
fn json_matrix_builds_in_real_workers_and_is_byte_identical_three_runs() {
    let dir = std::env::temp_dir().join("fs2cad-m17-matrix");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let input = dir.join("build.json");
    std::fs::write(
        &input,
        serde_json::to_vec_pretty(&executable_manifest()).expect("JSON"),
    )
    .expect("manifest");

    let mut baseline = std::collections::BTreeMap::new();
    for run in 0..3 {
        let out = dir.join(format!("run{run}"));
        let output = std::process::Command::new(fscript_binary())
            .arg("build")
            .arg(&input)
            .arg("--out")
            .arg(&out)
            .arg("--std")
            .arg(std_directory())
            .arg("--config")
            .arg("all")
            .arg("--step")
            .arg("--stl")
            .arg("--gltf")
            .arg("--report")
            .arg("--reproducible")
            .arg("--jobs")
            .arg("2")
            .output()
            .expect("run fscript build");
        assert!(
            output.status.success(),
            "build failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        for configuration in ["small", "large"] {
            for artifact in ["plate.step", "plate.stl", "plate.glb", "plate.report.json"] {
                let path = out.join(configuration).join(artifact);
                let bytes = std::fs::read(&path).expect("read artifact");
                let key = format!("{configuration}/{artifact}");
                if run == 0 {
                    baseline.insert(key, bytes);
                } else {
                    assert_eq!(baseline.get(&key), Some(&bytes), "non-deterministic {key}");
                }
            }
        }
    }

    let small =
        fs_export::Report::read(&dir.join("run0/small/plate.report.json")).expect("small report");
    let large =
        fs_export::Report::read(&dir.join("run0/large/plate.report.json")).expect("large report");
    assert_eq!(small.parts.len(), 1);
    assert_eq!(large.parts.len(), 1);
    assert_eq!(small.parts[0].logical_face_count(), 6);
    assert_eq!(small.parts[0].logical_edge_count(), 12);
    assert_eq!(small.parts[0].logical_vertex_count(), 8);
    assert!((large.parts[0].volume - 2.0 * small.parts[0].volume).abs() < 1.0e-12);
    assert!(!small.features.is_empty());
}

#[test]
fn json_cli_returns_two_with_partial_geometry_and_three_for_schema_errors() {
    let dir = std::env::temp_dir().join("fs2cad-m17-exits");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let invalid = dir.join("invalid.json");
    std::fs::write(&invalid, r#"{"schema":"fs-oneshot/2","features":[]}"#)
        .expect("invalid manifest");
    let status = std::process::Command::new(fscript_binary())
        .arg("build")
        .arg(&invalid)
        .arg("--out")
        .arg(dir.join("invalid-out"))
        .arg("--std")
        .arg(std_directory())
        .arg("--report")
        .status()
        .expect("invalid build");
    assert_eq!(status.code(), Some(3));
    let cli_status = std::process::Command::new(fscript_binary())
        .arg("build")
        .status()
        .expect("build with no arguments");
    assert_eq!(cli_status.code(), Some(3));

    let mut failing = executable_manifest();
    failing["configurations"] = json!({"table":[],"select":"all"});
    failing["features"] = json!([
        {"id":"seed", "featureType":"fCuboid", "parameters":{
            "corner1":{"vector":[0,0,0],"unit":"mm"},
            "corner2":{"vector":[30,20,20],"unit":"mm"}
        }},
        {"id":"bad", "featureType":"opExtrude", "parameters":{
            "entities":{"nothing":true},
            "direction":{"vector":[0,0,1]},
            "endBound":"BoundingType.BLIND",
            "depth":"10 mm"
        }}
    ]);
    failing["outputs"]["name"] = json!("partial");
    let input = dir.join("failing.json");
    std::fs::write(&input, serde_json::to_vec_pretty(&failing).expect("JSON"))
        .expect("failing manifest");
    let out = dir.join("partial-out");
    let output = std::process::Command::new(fscript_binary())
        .arg("build")
        .arg(&input)
        .arg("--out")
        .arg(&out)
        .arg("--std")
        .arg(std_directory())
        .arg("--step")
        .arg("--report")
        .output()
        .expect("failing build");
    assert_eq!(
        output.status.code(),
        Some(2),
        "stderr: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(out.join("partial.step").is_file());
    let report = fs_export::Report::read(&out.join("partial.report.json")).expect("partial report");
    assert_eq!(report.parts.len(), 1);
    assert!(report
        .features
        .iter()
        .any(|feature| feature.feature_id == "bad" && feature.status.as_deref() == Some("ERROR")));
    assert!(report
        .features
        .iter()
        .any(|feature| feature.feature_id == "seed" && feature.feature_type == "fCuboid"));
}

#[test]
fn worker_job_file_executes_and_returns_result_json() {
    let dir = std::env::temp_dir().join("fs2cad-m17-worker-file");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let mut manifest = executable_manifest();
    manifest["configurations"] = json!({"table":[],"select":"all"});
    manifest["outputs"]["formats"] = json!(["gltf", "report"]);
    let out = dir.join("out");
    let spec = runner::JobSpec {
        manifest: schema::Manifest::from_value(manifest).expect("manifest"),
        std_dir: std_directory(),
        base_dir: dir.clone(),
        out_dir: out.clone(),
        name: None,
        configuration: "file".to_string(),
        keep_smb: false,
        smlib2step: None,
    };
    let job = dir.join("job.json");
    std::fs::write(&job, serde_json::to_vec_pretty(&spec).expect("job JSON")).expect("write job");
    let output = std::process::Command::new(fscript_binary())
        .arg("worker")
        .arg("--job")
        .arg(&job)
        .output()
        .expect("run worker");
    assert!(
        output.status.success(),
        "worker: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let result: runner::JobResult = serde_json::from_slice(&output.stdout).expect("result JSON");
    assert_eq!(result.code, 0);
    assert_eq!(result.configuration, "file");
    assert!(out.join("plate.glb").is_file());
    assert!(out.join("plate.report.json").is_file());
}

#[test]
fn diff_cli_writes_json_and_html_and_fails_on_shifted_meshes() {
    let dir = std::env::temp_dir().join("fs2cad-m17-diff-cli");
    std::fs::create_dir_all(&dir).expect("temp dir");
    let ours_report = dir.join("ours.json");
    let ref_report = dir.join("ref.json");
    fs_export::Report::empty()
        .write(&ours_report)
        .expect("ours report");
    fs_export::Report::empty()
        .write(&ref_report)
        .expect("reference report");
    let mesh = smlib::tess::TriMesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        normals: vec![[0.0, 0.0, 1.0]; 3],
        triangles: vec![[0, 1, 2]],
        face_ids: vec![0],
    };
    let mut shifted = mesh.clone();
    for point in &mut shifted.positions {
        point[0] += 1.0e-3;
    }
    let ours_stl = dir.join("ours.stl");
    let ref_stl = dir.join("ref.stl");
    fs_export::stl::write_binary(&shifted, &ours_stl).expect("ours STL");
    fs_export::stl::write_binary(&mesh, &ref_stl).expect("reference STL");
    let json_out = dir.join("diff.json");
    let html_out = dir.join("diff.html");
    let output = std::process::Command::new(fscript_binary())
        .arg("diff")
        .arg(&ours_report)
        .arg(&ref_report)
        .arg("--stl-ours")
        .arg(&ours_stl)
        .arg("--stl-ref")
        .arg(&ref_stl)
        .arg("--json")
        .arg(&json_out)
        .arg("--html")
        .arg(&html_out)
        .output()
        .expect("run diff");
    assert_eq!(output.status.code(), Some(1));
    let diff: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&json_out).expect("read diff")).expect("diff JSON");
    assert_eq!(diff["ok"], false);
    assert!(diff["findings"]
        .as_array()
        .expect("findings")
        .iter()
        .any(|finding| finding["metric"] == "hausdorff" && finding["ok"] == false));
    assert!(std::fs::read_to_string(&html_out)
        .expect("HTML")
        .contains("hausdorff"));

    let status = std::process::Command::new(fscript_binary())
        .arg("diff")
        .arg(&ours_report)
        .arg(&ref_report)
        .arg("--stl-ours")
        .arg(&ref_stl)
        .arg("--stl-ref")
        .arg(&ref_stl)
        .status()
        .expect("identical diff");
    assert!(status.success());
}
