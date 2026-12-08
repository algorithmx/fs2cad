use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use fs_export::{Artifact, BrepExporter, ExportOptions, FeatureReport, PartReport, Report};
use fs_interp::{ImportMapLoader, StudioSource as LoaderStudio, Value as FsValue};
use fs_kernel::{CadContext, CadKernel, StatusType};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::defaults::extract_defaults;
use crate::error::{DriverError, Result};
use crate::schema::{Manifest, OutputFormat};
use crate::selector::{compile_value, compile_vector};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JobSpec {
    #[serde(default)]
    pub manifest: Manifest,
    #[serde(default)]
    pub std_dir: PathBuf,
    #[serde(default = "current_dir")]
    pub base_dir: PathBuf,
    #[serde(default = "current_dir")]
    pub out_dir: PathBuf,
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default = "default_config")]
    pub configuration: String,
    #[serde(default)]
    pub keep_smb: bool,
    #[serde(default)]
    pub smlib2step: Option<PathBuf>,
}

impl Default for JobSpec {
    fn default() -> Self {
        Self {
            manifest: Manifest::default(),
            std_dir: PathBuf::new(),
            base_dir: current_dir(),
            out_dir: current_dir(),
            name: None,
            configuration: default_config(),
            keep_smb: false,
            smlib2step: None,
        }
    }
}

fn current_dir() -> PathBuf {
    PathBuf::from(".")
}

fn default_config() -> String {
    "default".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JobResult {
    pub configuration: String,
    pub code: u8,
    pub artifacts: Vec<PathBuf>,
    pub report: Option<Report>,
    pub error: Option<String>,
}

impl JobResult {
    pub fn failed(configuration: &str, code: u8, error: impl Into<String>) -> Self {
        Self {
            configuration: configuration.to_string(),
            code,
            artifacts: Vec::new(),
            report: None,
            error: Some(error.into()),
        }
    }
}

pub fn compile_module(manifest: &Manifest) -> Result<String> {
    compile_module_at(manifest, Path::new("."))
}

pub fn compile_module_at(manifest: &Manifest, base_dir: &Path) -> Result<String> {
    let mut source = String::from("import(path : \"onshape/std/geometry.fs\", version : \"\");\n");
    let mut studios: Vec<&String> = manifest
        .features
        .iter()
        .filter_map(|feature| feature.studio.as_ref())
        .collect();
    studios.sort();
    studios.dedup();
    for studio in studios {
        source.push_str(&format!(
            "import(path : {}, version : \"\");\n",
            quoted(studio)?
        ));
    }
    source.push_str("const __variables = ");
    source.push_str(&compile_map(&manifest.variables, None)?);
    source.push_str(";\n\n");

    let mut calls = Vec::new();
    for (index, feature) in manifest.features.iter().enumerate() {
        if feature.suppressed {
            continue;
        }
        let function = format!("feature_{index}");
        source.push_str(&format!(
            "export function {function}(context is Context)\n{{\n"
        ));
        if let Some(sketch) = &feature.sketch {
            compile_sketch(&mut source, &feature.id, sketch)?;
        } else {
            let feature_type = feature.feature_type.as_deref().ok_or_else(|| {
                DriverError::input(format!("feature `{}` has no featureType", feature.id))
            })?;
            let mut parameters = BTreeMap::new();
            if let Some(studio) = &feature.studio {
                let studio_source = manifest
                    .studios
                    .get(studio)
                    .ok_or_else(|| DriverError::input(format!("unknown studio `{studio}`")))?
                    .text(base_dir)?;
                for (name, expression) in extract_defaults(&studio_source)? {
                    parameters.insert(name, expression);
                }
            }
            for (name, value) in &feature.parameters {
                parameters.insert(name.clone(), compile_value(value)?);
            }
            source.push_str(&format!(
                "    {}(context, makeId({}), {});\n",
                feature_type,
                quoted(&feature.id)?,
                expression_map(&parameters)?
            ));
        }
        source.push_str("}\n\n");
        calls.push(format!("    {function}(context);"));
    }
    source.push_str("export function build(context is Context)\n{\n");
    source.push_str(&calls.join("\n"));
    source.push_str("\n}\n");
    Ok(source)
}

fn compile_sketch(source: &mut String, id: &str, sketch: &crate::schema::Sketch) -> Result<()> {
    let variable = format!("sketch_{id}");
    source.push_str(&format!(
        "    const {variable} = newSketchOnPlane(context, makeId({}), {{ \"sketchPlane\": {} }});\n",
        quoted(id)?,
        compile_value(&sketch.plane)?
    ));
    for entity in &sketch.entities {
        let function = match entity.kind.as_str() {
            "line" | "lineSegment" => "skLineSegment",
            "circle" => "skCircle",
            "arc" => "skArc",
            "ellipse" => "skEllipse",
            "ellipticalArc" => "skEllipticalArc",
            "point" => "skPoint",
            "fitSpline" => "skFitSpline",
            other => {
                return Err(DriverError::input(format!(
                    "unsupported sketch entity type `{other}`"
                )))
            }
        };
        source.push_str(&format!(
            "    {}({}, {}, {});\n",
            function,
            variable,
            quoted(&entity.id)?,
            compile_map(&entity.parameters, entity.unit.as_deref())?
        ));
    }
    for constraint in &sketch.constraints {
        source.push_str(&format!(
            "    skConstraint({}, {}, {});\n",
            variable,
            quoted(&constraint.id)?,
            compile_map(&constraint.parameters, None)?
        ));
    }
    source.push_str(&format!("    skSolve({variable});\n"));
    Ok(())
}

fn compile_map(values: &BTreeMap<String, Value>, vector_unit: Option<&str>) -> Result<String> {
    let expressions = values
        .iter()
        .map(|(key, value)| Ok((key.clone(), compile_parameter(value, key, vector_unit)?)))
        .collect::<Result<BTreeMap<_, _>>>()?;
    expression_map(&expressions)
}

fn compile_parameter(value: &Value, key: &str, vector_unit: Option<&str>) -> Result<String> {
    if matches!(
        key,
        "start" | "end" | "mid" | "center" | "position" | "majorAxis"
    ) && value.is_array()
    {
        return compile_vector(value, vector_unit);
    }
    if key == "points" {
        if let Some(points) = value.as_array() {
            return Ok(format!(
                "[{}]",
                points
                    .iter()
                    .map(|point| compile_vector(point, vector_unit))
                    .collect::<Result<Vec<_>>>()?
                    .join(", ")
            ));
        }
    }
    compile_value(value)
}

fn expression_map(values: &BTreeMap<String, String>) -> Result<String> {
    let entries = values
        .iter()
        .map(|(key, expression)| Ok(format!("{}: {}", quoted(key)?, expression)))
        .collect::<Result<Vec<_>>>()?;
    Ok(format!("{{ {} }}", entries.join(", ")))
}

fn quoted(value: &str) -> Result<String> {
    serde_json::to_string(value).map_err(DriverError::from)
}

pub fn run_job(spec: &JobSpec) -> Result<JobResult> {
    std::fs::create_dir_all(&spec.out_dir)?;
    let source = compile_module_at(&spec.manifest, &spec.base_dir)?;
    let mut loader = ImportMapLoader::with_std_dir(&spec.std_dir);
    loader.local_root(&spec.base_dir);
    for (key, studio) in &spec.manifest.studios {
        loader.studio(key, LoaderStudio::Text(studio.text(&spec.base_dir)?));
    }
    for (target, mapping) in &spec.manifest.import_map {
        if let Some(version) = mapping.version() {
            loader.map_import_at_version(target, mapping.studio(), version);
        } else {
            loader.map_import(target, mapping.studio());
        }
    }
    loader.studio("main.fs", LoaderStudio::Text(source));

    let mut interp = fs_interp::Interp::new(Box::new(CadKernel::new()), Box::new(loader));
    let module = interp.load_module("main.fs").map_err(|error| {
        DriverError::input(format!("FeatureScript module load failed: {error}"))
    })?;
    let context_value = interp
        .eval_in(&module, "newContextWithDefaults()")
        .map_err(|error| DriverError::feature(error.to_string()))?;
    let build = interp
        .eval_in(&module, "build")
        .map_err(|error| DriverError::input(error.to_string()))?;
    let build_result = interp.call(&build, vec![context_value.clone()]);

    let kernel = interp
        .kernel
        .as_any()
        .downcast_ref::<CadKernel>()
        .ok_or_else(|| DriverError::feature("interpreter does not host CadKernel"))?;
    let context = context_value
        .as_native::<CadContext>()
        .ok_or_else(|| DriverError::feature("newContextWithDefaults returned no Context"))?;

    let mut failure = None;
    if let Err(error) = build_result {
        kernel.abort_open_features(context);
        failure = Some(feature_failure(&spec.manifest, &error));
    }
    let mut features = feature_reports(context, &spec.manifest);
    if let Some(failure_report) = failure.clone() {
        if let Some(existing) = features
            .iter_mut()
            .find(|report| report.feature_id == failure_report.feature_id)
        {
            if existing.message.is_none() {
                existing.message = failure_report.message;
            }
            existing.fs_stack = failure_report.fs_stack;
            existing.status = Some("ERROR".to_string());
        } else {
            features.push(failure_report);
        }
    }

    let name = spec
        .name
        .as_deref()
        .unwrap_or(&spec.manifest.outputs.name)
        .to_string();
    let options = ExportOptions {
        reproducible: spec.manifest.outputs.reproducible,
        keep_smb: spec.keep_smb,
    };
    let formats = &spec.manifest.outputs.formats;
    let mut artifacts = Vec::new();
    let mut parts = Vec::new();
    let mut solid_index = 0_usize;
    for body_id in context.body_ids() {
        if context.body_kind(body_id) != Some(fs_kernel::BodyKind::Solid) {
            continue;
        }
        let part_name = if solid_index == 0 {
            name.clone()
        } else {
            format!("{name}_{solid_index}")
        };
        let logical = context.topology(body_id).map(|view| view.counts());
        let mut brep = context
            .with_brep(body_id, |body| body.try_clone())
            .ok_or_else(|| DriverError::feature("a solid body disappeared during export"))?
            .map_err(|error| DriverError::feature(error.to_string()))?;
        if formats.contains(&OutputFormat::Step) {
            let exporter = fs_export::StepExporter {
                tool: spec.smlib2step.clone(),
            };
            collect_artifacts(
                &mut artifacts,
                exporter
                    .export(&mut brep, &part_name, &spec.out_dir, &options)
                    .map_err(|error| DriverError::feature(error.to_string()))?,
            );
        }
        if formats.contains(&OutputFormat::Stl) {
            collect_artifacts(
                &mut artifacts,
                fs_export::StlExporter
                    .export(&mut brep, &part_name, &spec.out_dir, &options)
                    .map_err(|error| DriverError::feature(error.to_string()))?,
            );
        }
        if formats.contains(&OutputFormat::Gltf) {
            collect_artifacts(
                &mut artifacts,
                fs_export::GltfExporter::default()
                    .export(&mut brep, &part_name, &spec.out_dir, &options)
                    .map_err(|error| DriverError::feature(error.to_string()))?,
            );
        }
        if formats.contains(&OutputFormat::Report) {
            let mut part = PartReport::from_brep(&mut brep, &part_name, 1.0e-6)
                .map_err(|error| DriverError::feature(error.to_string()))?;
            part.raw_faces = Some(part.faces);
            part.raw_edges = Some(part.edges);
            part.raw_vertices = Some(part.vertices);
            if let Some(counts) = logical {
                part.logical_faces = Some(count_to_u32(counts.faces)?);
                part.logical_edges = Some(count_to_u32(counts.edges)?);
                part.logical_vertices = Some(count_to_u32(counts.vertices)?);
            }
            parts.push(part);
        }
        solid_index = solid_index.saturating_add(1);
    }

    let mut error_message = failure.map(|report| {
        report
            .message
            .unwrap_or_else(|| "FeatureScript build failed".to_string())
    });
    if features
        .iter()
        .any(|feature| feature.status.as_deref() == Some("ERROR"))
        && error_message.is_none()
    {
        error_message = Some("one or more features reported ERROR".to_string());
    }
    if solid_index == 0 && error_message.is_none() {
        error_message = Some("the build produced no solid body".to_string());
    }

    let report = if formats.contains(&OutputFormat::Report) {
        let report = Report {
            schema: fs_export::report::REPORT_SCHEMA.to_string(),
            parts,
            features,
            stubs_used: kernel.stubs_used().into_iter().collect(),
            variables: spec.manifest.variables.clone(),
        };
        let path = spec.out_dir.join(format!("{name}.report.json"));
        report
            .write(&path)
            .map_err(|error| DriverError::feature(error.to_string()))?;
        artifacts.push(path);
        Some(report)
    } else {
        None
    };
    Ok(JobResult {
        configuration: spec.configuration.clone(),
        code: if error_message.is_some() { 2 } else { 0 },
        artifacts,
        report,
        error: error_message,
    })
}

fn collect_artifacts(output: &mut Vec<PathBuf>, artifacts: Vec<Artifact>) {
    for artifact in artifacts {
        let path = match artifact {
            Artifact::Step(path)
            | Artifact::Stl(path)
            | Artifact::Gltf(path)
            | Artifact::Smb(path)
            | Artifact::Report(path) => path,
        };
        output.push(path);
    }
}

fn count_to_u32(count: usize) -> Result<u32> {
    u32::try_from(count).map_err(|_| DriverError::feature("topology count exceeds u32"))
}

fn feature_failure(manifest: &Manifest, error: &fs_interp::Error) -> FeatureReport {
    let index = error.call_stack.iter().find_map(|frame| {
        frame
            .function
            .strip_prefix("feature_")
            .and_then(|index| index.parse::<usize>().ok())
    });
    let (feature_id, feature_type) = index
        .and_then(|index| manifest.features.get(index))
        .map(|feature| {
            (
                feature.id.clone(),
                feature
                    .feature_type
                    .clone()
                    .unwrap_or_else(|| "sketch".to_string()),
            )
        })
        .unwrap_or_else(|| ("<driver>".to_string(), "build".to_string()));
    FeatureReport {
        feature_id,
        feature_type,
        status: Some("ERROR".to_string()),
        error_enum: None,
        message: Some(error.to_string()),
        fs_stack: stack_strings(error),
        error_entities: Vec::new(),
        computed_parameters: BTreeMap::new(),
    }
}

fn stack_strings(error: &fs_interp::Error) -> Vec<String> {
    error
        .call_stack
        .iter()
        .map(|frame| match &frame.call {
            Some(call) => format!("{}@{} (called at {call})", frame.function, frame.module),
            None => format!("{}@{}", frame.function, frame.module),
        })
        .collect()
}

fn feature_reports(context: &CadContext, manifest: &Manifest) -> Vec<FeatureReport> {
    context
        .feature_ids()
        .iter()
        .filter_map(|id| {
            let record = context.feature(id)?;
            let status = record.status();
            let feature_id = id.join("");
            let feature_type = manifest
                .features
                .iter()
                .find(|feature| feature.id == feature_id)
                .map(|feature| {
                    feature
                        .feature_type
                        .clone()
                        .unwrap_or_else(|| "sketch".to_string())
                })
                .unwrap_or_else(|| "feature".to_string());
            Some(FeatureReport {
                feature_id,
                feature_type,
                status: Some(
                    match status.status_type {
                        StatusType::Ok => "OK",
                        StatusType::Error => "ERROR",
                        StatusType::Warning => "WARNING",
                        StatusType::Info => "INFO",
                    }
                    .to_string(),
                ),
                error_enum: status.error.as_ref().and_then(enum_name),
                message: status.message,
                fs_stack: Vec::new(),
                error_entities: record
                    .error_entities
                    .as_ref()
                    .map(|value| vec![value.to_string()])
                    .unwrap_or_default(),
                computed_parameters: record
                    .computed_parameters
                    .iter()
                    .map(|(name, value)| (name.clone(), value_to_json(value)))
                    .collect(),
            })
        })
        .collect()
}

fn enum_name(value: &FsValue) -> Option<String> {
    match value.untagged() {
        FsValue::Enum(member) => Some(member.name().to_string()),
        FsValue::Str(name) => Some(name.to_string()),
        FsValue::Undefined => None,
        other => Some(other.to_string()),
    }
}

fn value_to_json(value: &FsValue) -> Value {
    match value.untagged() {
        FsValue::Undefined => Value::Null,
        FsValue::Bool(value) => Value::Bool(*value),
        FsValue::Number(value) => serde_json::Number::from_f64(*value)
            .map(Value::Number)
            .unwrap_or(Value::Null),
        FsValue::Str(value) => Value::String(value.to_string()),
        FsValue::Array(values) => Value::Array(values.iter().map(value_to_json).collect()),
        FsValue::Map(values) => Value::Object(
            values
                .iter()
                .map(|(key, value)| (key.to_string(), value_to_json(value)))
                .collect(),
        ),
        FsValue::Enum(member) => Value::String(member.name().to_string()),
        other => Value::String(other.to_string()),
    }
}
