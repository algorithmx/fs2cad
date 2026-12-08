//! Unit tests for the binary STL writer: byte layout, sizes, and a round-trip
//! of a synthetic mesh.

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

use fs_export::stl::write_binary;
use smlib::tess::TriMesh;

fn sample_mesh() -> TriMesh {
    TriMesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        normals: vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
        triangles: vec![[0, 1, 2]],
        face_ids: vec![0],
    }
}

#[test]
fn binary_stl_layout_and_round_trip() {
    let dir = std::env::temp_dir().join("fs2cad-stl-test");
    std::fs::create_dir_all(&dir).expect("create temp dir");
    let path = dir.join("unit.stl");

    write_binary(&sample_mesh(), &path).expect("write stl");

    let bytes = std::fs::read(&path).expect("read stl");
    // 80-byte header + u32 count + one 50-byte triangle.
    assert_eq!(bytes.len(), 134);
    assert_eq!(&bytes[0..15], b"fs2cad binary S");
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
    assert_eq!(count, 1);
    // Attribute byte count of the first triangle: zero (offsets 132 and 133).
    assert_eq!(bytes[132], 0);
    assert_eq!(bytes[133], 0);

    std::fs::remove_file(&path).expect("cleanup");
}

#[test]
fn binary_stl_matches_analytic_triangle() {
    let dir = std::env::temp_dir().join("fs2cad-stl-test");
    std::fs::create_dir_all(&dir).expect("create temp dir");
    let path = dir.join("tri.stl");
    write_binary(&sample_mesh(), &path).expect("write stl");
    let bytes = std::fs::read(&path).expect("read stl");

    // Normal z at offsets 92..96; triangle [0,1,2] stores position 0 first,
    // so vertex 1 (x = 1.0) sits at offsets 108..112 (f32 little-endian).
    let normal_z = f32::from_le_bytes([bytes[92], bytes[93], bytes[94], bytes[95]]);
    assert_eq!(normal_z, 1.0_f32);
    let v1_x = f32::from_le_bytes([bytes[108], bytes[109], bytes[110], bytes[111]]);
    assert_eq!(v1_x, 1.0_f32);
    std::fs::remove_file(&path).expect("cleanup");
}
