//! Structural and determinism checks for the pure-Rust glTF 2.0 GLB writer.

#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

use fs_export::gltf::write_binary;
use serde_json::Value;
use smlib::tess::TriMesh;

fn sample_mesh() -> TriMesh {
    TriMesh {
        positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0]],
        normals: vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
        triangles: vec![[0, 1, 2]],
        face_ids: vec![0],
    }
}

fn widen(value: u32) -> usize {
    usize::try_from(value).expect("u32 fits usize")
}

fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(
        bytes[offset..offset.saturating_add(4)]
            .try_into()
            .expect("four bytes"),
    )
}

fn read_glb(bytes: &[u8]) -> (Value, &[u8]) {
    assert_eq!(&bytes[0..4], b"glTF");
    assert_eq!(u32_at(bytes, 4), 2);
    assert_eq!(widen(u32_at(bytes, 8)), bytes.len());

    let json_len = widen(u32_at(bytes, 12));
    assert_eq!(u32_at(bytes, 16), 0x4e4f_534a);
    assert_eq!(json_len % 4, 0);
    let json_end = 20_usize.saturating_add(json_len);
    let json: Value = serde_json::from_slice(&bytes[20..json_end]).expect("valid glTF JSON");
    assert_eq!(
        bytes[20..json_end].iter().rev().find(|b| **b != b' '),
        Some(&b'}')
    );

    assert_eq!(u32_at(bytes, json_end.saturating_add(4)), 0x004e_4942);
    let bin_len = widen(u32_at(bytes, json_end));
    assert_eq!(bin_len % 4, 0);
    let bin = &bytes[json_end.saturating_add(8)..];
    assert_eq!(bin.len(), bin_len);
    assert_eq!(&bin[bin.len().saturating_sub(3)..], &[0, 0, 0]);
    (json, bin)
}

#[test]
fn glb_has_valid_container_accessors_and_deterministic_bytes() {
    let dir = std::env::temp_dir().join("fs2cad-gltf-test");
    std::fs::create_dir_all(&dir).expect("create temp dir");
    let path = dir.join("triangle.glb");
    let color = [0.25, 0.5, 0.75, 1.0];

    let mut runs = Vec::new();
    for _ in 0..3 {
        write_binary(&sample_mesh(), &path, Some(color)).expect("write GLB");
        runs.push(std::fs::read(&path).expect("read GLB"));
    }
    assert_eq!(runs[0], runs[1]);
    assert_eq!(runs[1], runs[2]);

    let (json, bin) = read_glb(&runs[0]);
    assert_eq!(json["asset"]["version"], "2.0");
    assert_eq!(json["scene"], 0);
    assert_eq!(json["scenes"][0]["nodes"][0], 0);
    assert_eq!(json["nodes"][0]["mesh"], 0);
    assert_eq!(json["meshes"][0]["primitives"][0]["mode"], 4);
    assert_eq!(
        json["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"],
        serde_json::json!(color)
    );

    let position = &json["accessors"][0];
    assert_eq!(position["componentType"], 5126);
    assert_eq!(position["type"], "VEC3");
    assert_eq!(position["count"], 3);
    assert_eq!(position["min"], serde_json::json!([0.0, 0.0, 0.0]));
    assert_eq!(position["max"], serde_json::json!([2.0, 3.0, 0.0]));
    assert_eq!(json["accessors"][1]["type"], "VEC3");
    assert_eq!(json["accessors"][2]["componentType"], 5125);
    assert_eq!(json["accessors"][2]["count"], 3);

    assert_eq!(json["buffers"][0]["byteLength"], 84);
    assert_eq!(json["bufferViews"][0]["byteOffset"], 0);
    assert_eq!(json["bufferViews"][0]["byteLength"], 36);
    assert_eq!(json["bufferViews"][1]["byteOffset"], 36);
    assert_eq!(json["bufferViews"][2]["byteOffset"], 72);
    assert_eq!(bin.len(), 84);
    assert_eq!(
        f32::from_le_bytes(bin[12..16].try_into().expect("f32")),
        2.0
    );
    assert_eq!(u32::from_le_bytes(bin[80..84].try_into().expect("u32")), 2);
}
