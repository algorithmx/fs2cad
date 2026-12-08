use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::error::{DriverError, Result};

pub const MANIFEST_SCHEMA: &str = "fs-oneshot/1";

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub schema: String,
    #[serde(default)]
    pub studios: BTreeMap<String, StudioSource>,
    #[serde(default, rename = "importMap")]
    pub import_map: BTreeMap<String, ImportMapping>,
    #[serde(default)]
    pub variables: BTreeMap<String, Value>,
    #[serde(default)]
    pub configurations: Configurations,
    #[serde(default)]
    pub features: Vec<Feature>,
    #[serde(default)]
    pub outputs: Outputs,
}

impl Default for Manifest {
    fn default() -> Self {
        Self {
            schema: MANIFEST_SCHEMA.to_string(),
            studios: BTreeMap::new(),
            import_map: BTreeMap::new(),
            variables: BTreeMap::new(),
            configurations: Configurations::default(),
            features: Vec::new(),
            outputs: Outputs::default(),
        }
    }
}

impl Manifest {
    pub fn from_value(value: Value) -> Result<Self> {
        let manifest: Self = serde_json::from_value(value)
            .map_err(|error| DriverError::input(format!("invalid fs-oneshot manifest: {error}")))?;
        manifest.validate()?;
        Ok(manifest)
    }

    pub fn read(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).map_err(|error| {
            DriverError::input(format!("cannot read manifest {}: {error}", path.display()))
        })?;
        let value: Value = serde_json::from_str(&text).map_err(|error| {
            DriverError::input(format!("invalid JSON in {}: {error}", path.display()))
        })?;
        Self::from_value(value)
    }

    fn validate(&self) -> Result<()> {
        if self.schema != MANIFEST_SCHEMA {
            return Err(DriverError::input(format!(
                "unsupported schema `{}`; expected `{MANIFEST_SCHEMA}`",
                self.schema
            )));
        }
        if self.studios.keys().any(String::is_empty) {
            return Err(DriverError::input("studio keys must not be empty"));
        }
        for (target, mapping) in &self.import_map {
            if target.is_empty() || !self.studios.contains_key(mapping.studio()) {
                return Err(DriverError::input(format!(
                    "importMap entry `{target}` names an unregistered studio `{}`",
                    mapping.studio()
                )));
            }
        }
        let mut ids = BTreeSet::new();
        for feature in &self.features {
            if feature.id.is_empty() {
                return Err(DriverError::input("feature ids must not be empty"));
            }
            if !ids.insert(&feature.id) {
                return Err(DriverError::input(format!(
                    "duplicate feature id `{}`",
                    feature.id
                )));
            }
            match (&feature.feature_type, &feature.sketch) {
                (Some(_), None) | (None, Some(_)) => {}
                _ => {
                    return Err(DriverError::input(format!(
                        "feature `{}` needs exactly one of featureType or sketch",
                        feature.id
                    )))
                }
            }
            if let Some(studio) = &feature.studio {
                if !self.studios.contains_key(studio) {
                    return Err(DriverError::input(format!(
                        "feature `{}` names unregistered studio `{studio}`",
                        feature.id
                    )));
                }
            }
        }
        self.configurations.validate()?;
        self.outputs.validate()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum StudioSource {
    Path(String),
    Inline(InlineStudio),
    File(FileStudio),
}

impl StudioSource {
    pub fn text(&self, base: &Path) -> Result<String> {
        match self {
            Self::Inline(studio) => Ok(studio.source.clone()),
            Self::Path(path) => read_studio(&base.join(path)),
            Self::File(studio) => read_studio(&base.join(&studio.path)),
        }
    }
}

fn read_studio(path: &Path) -> Result<String> {
    std::fs::read_to_string(path).map_err(|error| {
        DriverError::input(format!("cannot read studio {}: {error}", path.display()))
    })
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InlineStudio {
    pub source: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FileStudio {
    pub path: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ImportMapping {
    Studio(String),
    Pinned(ImportMappingFields),
}

impl ImportMapping {
    pub fn studio(&self) -> &str {
        match self {
            Self::Studio(studio) => studio,
            Self::Pinned(fields) => &fields.studio,
        }
    }

    pub fn version(&self) -> Option<&str> {
        match self {
            Self::Studio(_) => None,
            Self::Pinned(fields) => fields.version.as_deref(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImportMappingFields {
    pub studio: String,
    pub version: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Configurations {
    #[serde(default)]
    pub inputs: BTreeMap<String, Value>,
    #[serde(default)]
    pub table: Vec<Configuration>,
    #[serde(default)]
    pub select: ConfigSelect,
}

impl Configurations {
    fn validate(&self) -> Result<()> {
        let mut names = BTreeSet::new();
        for configuration in &self.table {
            if configuration.name.is_empty() || !names.insert(&configuration.name) {
                return Err(DriverError::input(format!(
                    "invalid or duplicate configuration name `{}`",
                    configuration.name
                )));
            }
        }
        if let ConfigSelect::Names(selected) = &self.select {
            for name in selected {
                if !names.contains(name) {
                    return Err(DriverError::input(format!(
                        "configurations.select names unknown configuration `{name}`"
                    )));
                }
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ConfigSelect {
    #[default]
    All,
    Name(String),
    Names(Vec<String>),
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Configuration {
    pub name: String,
    #[serde(default)]
    pub overrides: BTreeMap<String, Value>,
    #[serde(default)]
    pub variables: BTreeMap<String, Value>,
    #[serde(default)]
    pub parameters: BTreeMap<String, Value>,
}

#[derive(Debug, Clone)]
pub struct Job {
    pub name: String,
    pub manifest: Manifest,
}

pub fn expand_configurations(manifest: &Manifest, selection: &str) -> Result<Vec<Job>> {
    if manifest.configurations.table.is_empty() {
        if selection != "all" && selection != "default" {
            return Err(DriverError::input(format!(
                "unknown configuration `{selection}`"
            )));
        }
        return Ok(vec![Job {
            name: "default".to_string(),
            manifest: manifest.clone(),
        }]);
    }

    let selected: Vec<&Configuration> = if selection == "all" {
        manifest.configurations.table.iter().collect()
    } else {
        vec![find_configuration(manifest, selection)?]
    };
    selected
        .into_iter()
        .map(|configuration| {
            Ok(Job {
                name: configuration.name.clone(),
                manifest: apply_configuration(manifest.clone(), configuration)?,
            })
        })
        .collect()
}

pub fn default_jobs(manifest: &Manifest) -> Result<Vec<Job>> {
    let names: Vec<String> = match &manifest.configurations.select {
        ConfigSelect::All => vec!["all".to_string()],
        ConfigSelect::Name(name) => vec![name.clone()],
        ConfigSelect::Names(names) => names.clone(),
    };
    if names.len() == 1 {
        let selection = names.first().map(String::as_str).unwrap_or("all");
        return expand_configurations(manifest, selection);
    }
    names
        .iter()
        .map(|name| expand_configurations(manifest, name).map(|mut jobs| jobs.remove(0)))
        .collect()
}

fn find_configuration<'a>(manifest: &'a Manifest, name: &str) -> Result<&'a Configuration> {
    manifest
        .configurations
        .table
        .iter()
        .find(|configuration| configuration.name == name)
        .ok_or_else(|| DriverError::input(format!("unknown configuration `{name}`")))
}

fn apply_configuration(mut manifest: Manifest, configuration: &Configuration) -> Result<Manifest> {
    for (name, value) in &configuration.variables {
        manifest.variables.insert(name.clone(), value.clone());
    }
    for (key, value) in configuration
        .overrides
        .iter()
        .chain(&configuration.parameters)
    {
        apply_override(&mut manifest, key, value)?;
    }
    Ok(manifest)
}

fn apply_override(manifest: &mut Manifest, key: &str, value: &Value) -> Result<()> {
    if let Some(name) = key.strip_prefix("variables.") {
        if name.is_empty() {
            return Err(DriverError::input("empty variable override"));
        }
        manifest.variables.insert(name.to_string(), value.clone());
        return Ok(());
    }
    let (feature_id, parameter) = key.split_once('.').ok_or_else(|| {
        DriverError::input(format!(
            "override `{key}` must be variables.x or feature.parameter"
        ))
    })?;
    let feature = manifest
        .features
        .iter_mut()
        .find(|feature| feature.id == feature_id)
        .ok_or_else(|| DriverError::input(format!("override `{key}` names an unknown feature")))?;
    if parameter == "suppressed" {
        feature.suppressed = value
            .as_bool()
            .ok_or_else(|| DriverError::input(format!("override `{key}` must be a boolean")))?;
    } else if parameter.is_empty() {
        return Err(DriverError::input(format!("invalid override `{key}`")));
    } else {
        feature
            .parameters
            .insert(parameter.to_string(), value.clone());
    }
    Ok(())
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: String,
    #[serde(default, rename = "featureType", alias = "feature")]
    pub feature_type: Option<String>,
    #[serde(default)]
    pub studio: Option<String>,
    #[serde(default)]
    pub parameters: BTreeMap<String, Value>,
    #[serde(default)]
    pub suppressed: bool,
    #[serde(default)]
    pub sketch: Option<Sketch>,
}

impl Feature {
    pub fn parameters(&self) -> &BTreeMap<String, Value> {
        &self.parameters
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch {
    pub plane: Value,
    #[serde(default)]
    pub entities: Vec<SketchEntity>,
    #[serde(default)]
    pub constraints: Vec<SketchConstraint>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchEntity {
    #[serde(rename = "type")]
    pub kind: String,
    pub id: String,
    #[serde(default)]
    pub unit: Option<String>,
    #[serde(flatten)]
    pub parameters: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchConstraint {
    pub id: String,
    #[serde(flatten)]
    pub parameters: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Outputs {
    #[serde(default)]
    pub formats: Vec<OutputFormat>,
    #[serde(default = "default_output_name")]
    pub name: String,
    #[serde(default)]
    pub reproducible: bool,
}

impl Default for Outputs {
    fn default() -> Self {
        Self {
            formats: Vec::new(),
            name: default_output_name(),
            reproducible: false,
        }
    }
}

impl Outputs {
    fn validate(&self) -> Result<()> {
        if self.name.is_empty()
            || self.name == "."
            || self.name == ".."
            || self.name.contains(['/', '\\'])
        {
            return Err(DriverError::input("outputs.name must be a plain file name"));
        }
        let mut formats = BTreeSet::new();
        for format in &self.formats {
            if !formats.insert(format) {
                return Err(DriverError::input("duplicate output format"));
            }
        }
        Ok(())
    }

    pub fn includes(&self, format: OutputFormat) -> bool {
        self.formats.contains(&format)
    }
}

fn default_output_name() -> String {
    "part".to_string()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OutputFormat {
    Step,
    Stl,
    Gltf,
    Report,
}
