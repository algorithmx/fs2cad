//! Deterministic, dependency-free glTF 2.0 binary (GLB) export.

use std::io::Write;
use std::path::Path;

use serde_json::{json, Value};
use smlib::tess::TriMesh;

use crate::{Artifact, BrepExporter, ExportError, ExportOptions};

#[derive(Debug, Clone, Default)]
pub struct GltfExporter {
    pub base_color_factor: Option<[f64; 4]>,
}

impl BrepExporter for GltfExporter {
    fn export(
        &self,
        brep: &mut smlib::SmBrep,
        name: &str,
        out_dir: &Path,
        _opts: &ExportOptions,
    ) -> Result<Vec<Artifact>, ExportError> {
        let mesh = brep.tessellate(&smlib::TessParams::default())?;
        let path = out_dir.join(format!("{name}.glb"));
        write_binary(&mesh, &path, self.base_color_factor)?;
        Ok(vec![Artifact::Gltf(path)])
    }
}

pub fn write_binary(
    mesh: &TriMesh,
    path: &Path,
    base_color_factor: Option<[f64; 4]>,
) -> Result<(), ExportError> {
    if mesh.normals.len() != mesh.positions.len() {
        return Err(invalid("glTF requires one normal per position"));
    }
    if mesh.positions.is_empty() {
        return Err(invalid("glTF POSITION requires a non-empty mesh"));
    }
    if mesh
        .positions
        .iter()
        .chain(mesh.normals.iter())
        .flatten()
        .any(|v| !v.is_finite())
        || base_color_factor.iter().flatten().any(|v| !v.is_finite())
    {
        return Err(invalid("glTF does not support non-finite numbers"));
    }

    let positions: Vec<[f32; 3]> = mesh.positions.iter().map(to_f32_xyz).collect();
    let normals: Vec<[f32; 3]> = mesh.normals.iter().map(to_f32_xyz).collect();
    let (position_min, position_max) = position_bounds(&positions)?;

    let mut bin = Vec::new();
    append_vec3(&mut bin, &positions);
    let position_view = view(0, bin.len(), 34_962);
    append_vec3(&mut bin, &normals);
    let normal_view = view(position_view.byte_length, bin.len(), 34_962);
    let index_offset = bin.len();
    for triangle in &mesh.triangles {
        for index in triangle {
            if crate::widen(*index) >= positions.len() {
                return Err(invalid("mesh triangle refers to a vertex outside the mesh"));
            }
            bin.extend_from_slice(&index.to_le_bytes());
        }
    }
    let index_view = view(index_offset, bin.len(), 34_963);

    let mut material = None;
    if let Some(color) = base_color_factor {
        material = Some(json!([{
            "name": "fs2cad",
            "pbrMetallicRoughness": {
                "baseColorFactor": color,
                "metallicFactor": 0.0,
                "roughnessFactor": 0.8
            }
        }]));
    }
    let mut primitive = json!({
        "attributes": { "POSITION": 0, "NORMAL": 1 },
        "indices": 2,
        "mode": 4
    });
    if material.is_some() {
        set_field(&mut primitive, "material", json!(0))?;
    }
    let mut document = json!({
        "asset": { "version": "2.0", "generator": "fs2cad" },
        "scene": 0,
        "scenes": [{ "name": "fs2cad", "nodes": [0] }],
        "nodes": [{ "name": "fs2cad", "mesh": 0 }],
        "meshes": [{ "name": "fs2cad", "primitives": [primitive] }],
        "accessors": [
            accessor(0, 5126, positions.len(), "VEC3", Some(position_min), Some(position_max)),
            accessor(1, 5126, normals.len(), "VEC3", None, None),
            accessor(2, 5125, mesh.triangles.len().checked_mul(3).ok_or_else(|| invalid("index count overflow"))?, "SCALAR", None, None)
        ],
        "bufferViews": [position_view, normal_view, index_view],
        "buffers": [{ "byteLength": bin.len() }]
    });
    if let Some(materials) = material {
        set_field(&mut document, "materials", materials)?;
    }

    let mut json_bytes = serde_json::to_vec_pretty(&document)?;
    pad_json(&mut json_bytes)?;
    let padded_bin_len = bin
        .len()
        .checked_next_multiple_of(4)
        .ok_or_else(|| invalid("GLB buffer length overflow"))?;
    bin.resize(padded_bin_len, 0);
    let json_chunk_len = json_bytes
        .len()
        .checked_add(8)
        .ok_or_else(|| invalid("GLB JSON chunk length overflow"))?;
    let bin_chunk_len = bin
        .len()
        .checked_add(8)
        .ok_or_else(|| invalid("GLB BIN chunk length overflow"))?;
    let total_len = 12_usize
        .checked_add(json_chunk_len)
        .and_then(|n| n.checked_add(bin_chunk_len))
        .ok_or_else(|| invalid("GLB length overflow"))?;

    let file = std::fs::File::create(path)?;
    let mut out = std::io::BufWriter::new(file);
    out.write_all(b"glTF")?;
    out.write_all(&2_u32.to_le_bytes())?;
    out.write_all(&to_u32(total_len, "GLB length")?.to_le_bytes())?;
    out.write_all(&to_u32(json_bytes.len(), "GLB JSON length")?.to_le_bytes())?;
    out.write_all(&0x4e4f_534a_u32.to_le_bytes())?;
    out.write_all(&json_bytes)?;
    out.write_all(&to_u32(bin.len(), "GLB BIN length")?.to_le_bytes())?;
    out.write_all(&0x004e_4942_u32.to_le_bytes())?;
    out.write_all(&bin)?;
    out.flush()?;
    Ok(())
}

#[derive(serde::Serialize)]
struct BufferView {
    buffer: u32,
    #[serde(rename = "byteOffset")]
    byte_offset: usize,
    #[serde(rename = "byteLength")]
    byte_length: usize,
    target: u32,
}

fn view(byte_offset: usize, end: usize, target: u32) -> BufferView {
    BufferView {
        buffer: 0,
        byte_offset,
        byte_length: end.saturating_sub(byte_offset),
        target,
    }
}

fn accessor(
    buffer_view: u32,
    component_type: u32,
    count: usize,
    kind: &str,
    min: Option<[f32; 3]>,
    max: Option<[f32; 3]>,
) -> Value {
    let mut value = json!({
        "bufferView": buffer_view,
        "byteOffset": 0,
        "componentType": component_type,
        "count": count,
        "type": kind
    });
    if let Some(object) = value.as_object_mut() {
        if let Some(min) = min {
            object.insert("min".to_string(), json!(min));
        }
        if let Some(max) = max {
            object.insert("max".to_string(), json!(max));
        }
    }
    value
}

fn set_field(value: &mut Value, key: &str, field: Value) -> Result<(), ExportError> {
    let object = value
        .as_object_mut()
        .ok_or_else(|| invalid("internal glTF value is not an object"))?;
    object.insert(key.to_string(), field);
    Ok(())
}

fn append_vec3(bin: &mut Vec<u8>, values: &[[f32; 3]]) {
    for value in values {
        for component in value {
            bin.extend_from_slice(&component.to_le_bytes());
        }
    }
}

fn position_bounds(positions: &[[f32; 3]]) -> Result<([f32; 3], [f32; 3]), ExportError> {
    let first = positions
        .first()
        .copied()
        .ok_or_else(|| invalid("glTF POSITION requires a non-empty mesh"))?;
    let mut min = first;
    let mut max = first;
    for position in positions.iter().skip(1) {
        for axis in 0..3 {
            let value = position.get(axis).copied().unwrap_or(0.0);
            let old_min = min.get(axis).copied().unwrap_or(value);
            let old_max = max.get(axis).copied().unwrap_or(value);
            if let Some(slot) = min.get_mut(axis) {
                *slot = old_min.min(value);
            }
            if let Some(slot) = max.get_mut(axis) {
                *slot = old_max.max(value);
            }
        }
    }
    Ok((min, max))
}

fn pad_json(json: &mut Vec<u8>) -> Result<(), ExportError> {
    let padded = json
        .len()
        .checked_next_multiple_of(4)
        .ok_or_else(|| invalid("GLB JSON length overflow"))?;
    json.resize(padded, b' ');
    Ok(())
}

fn to_u32(value: usize, what: &str) -> Result<u32, ExportError> {
    u32::try_from(value).map_err(|_| invalid(&format!("{what} does not fit in a u32")))
}

fn invalid(message: &str) -> ExportError {
    ExportError::Tool(message.to_string())
}

#[allow(clippy::as_conversions, reason = "glTF stores IEEE-754 f32 values")]
fn to_f32_xyz(v: &[f64; 3]) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}
