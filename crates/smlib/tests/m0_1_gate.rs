use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::sync::Mutex;

use smlib::{CurveInput, SmBrep, SmStatus, SurfaceKind, TessParams};

static KERNEL_MUTEX: Mutex<()> = Mutex::new(());

fn with_kernel<T>(f: impl FnOnce() -> T) -> T {
    let _guard = KERNEL_MUTEX.lock().unwrap_or_else(|e| e.into_inner());
    f()
}

/// A component of a unit vector, rounded to its sign: -1, 0 or 1.
fn rounded(x: f64) -> i32 {
    let r = x.round();
    if r < 0.0 {
        -1
    } else if r > 0.0 {
        1
    } else {
        0
    }
}

fn rect_curves_xy(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<CurveInput> {
    vec![
        CurveInput::Line {
            start: [x0, y0, z],
            end: [x1, y0, z],
        },
        CurveInput::Line {
            start: [x1, y0, z],
            end: [x1, y1, z],
        },
        CurveInput::Line {
            start: [x1, y1, z],
            end: [x0, y1, z],
        },
        CurveInput::Line {
            start: [x0, y1, z],
            end: [x0, y0, z],
        },
    ]
}

#[test]
fn m0_1_box_minus_cylinder_exact_volume_and_tags() {
    with_kernel(|| {
        let mut plate = SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        for f in 0..6 {
            plate.set_face_tag(f, 101 + i64::from(f)).unwrap();
            assert_eq!(plate.face_tag(f).unwrap(), Some(101 + i64::from(f)));
        }
        // Also verify edge and vertex tags round-trip cleanly.
        plate.set_edge_tag(0, 5001).unwrap();
        assert_eq!(plate.edge_tag(0).unwrap(), Some(5001));
        plate.set_vertex_tag(0, 6001).unwrap();
        assert_eq!(plate.vertex_tag(0).unwrap(), Some(6001));

        let mut cyl = SmBrep::cylinder([5.0, 5.0, -1.0], 2.0, 12.0).unwrap();
        let cyl_snap = cyl.inspect(false).unwrap();
        assert_eq!(cyl_snap.faces.len(), 3);
        for f in &cyl_snap.faces {
            let tag = match f.surface_kind {
                SurfaceKind::Cylinder => 201,
                _ => 202 + i64::from(f.index),
            };
            cyl.set_face_tag(f.index, tag).unwrap();
        }

        plate.boolean_difference(cyl).unwrap();
        assert!(plate.is_manifold_solid().unwrap());

        let expected_vol = 1000.0 - 40.0 * PI;
        let vol = plate.volume(1e-9).unwrap();
        let rel_err = (vol - expected_vol).abs() / expected_vol;
        assert!(
            rel_err < 1e-9,
            "volume={vol}, expected={expected_vol}, rel_err={rel_err}"
        );

        let snap = plate.inspect(true).unwrap();
        assert!(snap.is_manifold_solid);
        assert_eq!(
            snap.faces.len(),
            7,
            "expected 6 planar + 1 cylindrical face"
        );

        let tags: BTreeSet<i64> = snap.faces.iter().filter_map(|f| f.tag).collect();
        assert_eq!(
            tags.len(),
            7,
            "all 7 output faces must remain tagged: {tags:?}"
        );
        for expected in [101, 102, 103, 104, 105, 106, 201] {
            assert!(
                tags.contains(&expected),
                "missing propagated face tag {expected} in {tags:?}"
            );
        }

        let mp = plate.mass_properties(1e-8).unwrap();
        assert!((mp.volume - expected_vol).abs() / expected_vol < 1e-8);
        let expected_area = 600.0 - 2.0 * (4.0 * PI) + 2.0 * PI * 2.0 * 10.0;
        assert!((mp.area - expected_area).abs() / expected_area < 1e-8);
        assert!((mp.centroid[0] - 5.0).abs() < 1e-7);
        assert!((mp.centroid[1] - 5.0).abs() < 1e-7);
        assert!((mp.centroid[2] - 5.0).abs() < 1e-7);
    });
}

#[test]
fn m0_1_raw_cylinder_and_sphere_seams_and_poles() {
    with_kernel(|| {
        let mut cyl = SmBrep::cylinder([0.0, 0.0, 0.0], 3.0, 7.0).unwrap();
        let cyl_snap = cyl.inspect(true).unwrap();
        assert!(cyl_snap.is_manifold_solid);
        assert_eq!(cyl_snap.faces.len(), 3);
        assert_eq!(cyl_snap.edges.len(), 3);
        assert_eq!(cyl_snap.vertices.len(), 2);
        let cyl_seams: Vec<_> = cyl_snap.edges.iter().filter(|e| e.is_seam).collect();
        assert_eq!(cyl_seams.len(), 1, "cylinder must have exactly 1 seam edge");
        assert_eq!(cyl_seams[0].adjacent_faces.len(), 1);
        assert_eq!(cyl_seams[0].edgeuse_count, 4);
        assert!(cyl_snap.vertices.iter().all(|v| v.is_on_seam));

        let mut sph = SmBrep::sphere([1.0, 2.0, 3.0], 4.0).unwrap();
        let sph_snap = sph.inspect(true).unwrap();
        assert!(sph_snap.is_manifold_solid);
        assert_eq!(sph_snap.faces.len(), 1);
        assert_eq!(sph_snap.edges.len(), 1);
        assert_eq!(sph_snap.vertices.len(), 2);
        assert!(sph_snap.edges[0].is_seam);
        assert!(sph_snap.vertices.iter().all(|v| v.is_on_pole));
    });
}

#[test]
fn m0_1_box_outward_normals() {
    with_kernel(|| {
        let mut bx = SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 20.0, 30.0).unwrap();
        let snap = bx.inspect(true).unwrap();
        assert_eq!(snap.faces.len(), 6);
        let box_center = [5.0, 10.0, 15.0];
        let mut normals = BTreeSet::new();
        for f in &snap.faces {
            let n = f.outward_normal();
            let face_center: [f64; 3] =
                std::array::from_fn(|i| 0.5 * (f.bbox.min[i] + f.bbox.max[i]));
            let outward: [f64; 3] = std::array::from_fn(|i| face_center[i] - box_center[i]);
            let dot: f64 = std::array::from_fn::<f64, 3, _>(|i| n[i] * outward[i])
                .into_iter()
                .sum();
            assert!(
                dot > 0.0,
                "face {} normal {n:?} must point away from the box center: dot={dot}",
                f.index
            );
            let key = (rounded(n[0]), rounded(n[1]), rounded(n[2]));
            normals.insert(key);
        }
        let expected: BTreeSet<(i32, i32, i32)> = [
            (-1, 0, 0),
            (1, 0, 0),
            (0, -1, 0),
            (0, 1, 0),
            (0, 0, -1),
            (0, 0, 1),
        ]
        .into_iter()
        .collect();
        assert_eq!(
            normals, expected,
            "box outward normals must cover all 6 signed axes"
        );
    });
}

#[test]
fn m0_4_cylinder_cap_normals_point_outward() {
    with_kernel(|| {
        let mut cyl = SmBrep::cylinder([1.0, 2.0, 3.0], 4.0, 7.0).unwrap();
        let snap = cyl.inspect(false).unwrap();
        let caps: Vec<_> = snap
            .faces
            .iter()
            .filter(|f| f.surface_kind == SurfaceKind::Plane)
            .collect();
        assert_eq!(caps.len(), 2);
        for f in caps {
            let center_z = 0.5 * (f.bbox.min[2] + f.bbox.max[2]);
            let expected_z = if center_z < 6.5 { -1.0 } else { 1.0 };
            let n = f.outward_normal();
            assert!(
                n[2] * expected_z > 0.999_999,
                "cap {} normal {n:?} must point along {expected_z} Z",
                f.index
            );
        }
        let side = snap
            .faces
            .iter()
            .find(|f| f.surface_kind == SurfaceKind::Cylinder)
            .unwrap();
        assert!(
            side.orientation_same,
            "a lone cylinder's natural surface normal points out of the solid"
        );
    });
}

#[test]
fn m0_4_box_minus_hole_normals_follow_material_side() {
    with_kernel(|| {
        let mut plate = SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let hole = SmBrep::cylinder([5.0, 5.0, -1.0], 2.0, 12.0).unwrap();
        plate.boolean_difference(hole).unwrap();
        let snap = plate.inspect(false).unwrap();
        let box_center = [5.0, 5.0, 5.0];
        let planes: Vec<_> = snap
            .faces
            .iter()
            .filter(|f| f.surface_kind == SurfaceKind::Plane)
            .collect();
        assert_eq!(planes.len(), 6);
        for f in planes {
            let n = f.outward_normal();
            let face_center: [f64; 3] =
                std::array::from_fn(|i| 0.5 * (f.bbox.min[i] + f.bbox.max[i]));
            let outward: [f64; 3] = std::array::from_fn(|i| face_center[i] - box_center[i]);
            let dot: f64 = std::array::from_fn::<f64, 3, _>(|i| n[i] * outward[i])
                .into_iter()
                .sum();
            assert!(
                dot > 0.0,
                "outer face {} normal {n:?} must point away from the box center: dot={dot}",
                f.index
            );
        }
        let inner = snap
            .faces
            .iter()
            .find(|f| f.surface_kind == SurfaceKind::Cylinder)
            .unwrap();
        assert!(
            !inner.orientation_same,
            "the hole's natural cylinder normal points into the void, opposite the solid-outward side"
        );
    });
}

#[test]
fn m0_1_planar_face_loops_and_linear_sweep() {
    with_kernel(|| {
        let outer = rect_curves_xy(0.0, 0.0, 10.0, 8.0, 0.0);
        let hole = vec![CurveInput::full_circle(
            [5.0, 4.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            1.5,
        )];
        let mut sheet = SmBrep::planar_face_from_loops(&[outer, hole]).unwrap();
        assert!(!sheet.is_manifold_solid().unwrap());
        let area = sheet.area(1e-7).unwrap();
        let expected_area = 80.0 - PI * 1.5 * 1.5;
        assert!((area - expected_area).abs() / expected_area < 1e-6);

        let rect = rect_curves_xy(0.0, 0.0, 4.0, 5.0, 0.0);
        let swept_box = SmBrep::linear_sweep(&rect, [0.0, 0.0, 1.0], 6.0, true).unwrap();
        assert!(swept_box.is_manifold_solid().unwrap());
        assert!((swept_box.volume(1e-7).unwrap() - 120.0).abs() < 1e-6);
        let bbox = swept_box.bbox(true).unwrap();
        assert!((bbox.min[0] - 0.0).abs() < 1e-5);
        assert!((bbox.max[0] - 4.0).abs() < 1e-5);
        assert!((bbox.max[1] - 5.0).abs() < 1e-5);
        assert!((bbox.max[2] - 6.0).abs() < 1e-5);

        let circ = vec![CurveInput::full_circle(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            3.0,
        )];
        let swept_cyl = SmBrep::linear_sweep(&circ, [0.0, 0.0, 1.0], 5.0, true).unwrap();
        assert!(swept_cyl.is_manifold_solid().unwrap());
        let expected_cyl_vol = 45.0 * PI;
        assert!(
            (swept_cyl.volume(1e-7).unwrap() - expected_cyl_vol).abs() / expected_cyl_vol < 1e-7
        );
    });
}

#[test]
fn m0_4_linear_swept_arc_reports_extruded_surface() {
    with_kernel(|| {
        let profile = vec![
            CurveInput::Line {
                start: [-5.0, 0.0, 0.0],
                end: [5.0, 0.0, 0.0],
            },
            CurveInput::CircleArc {
                center: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                radius: 5.0,
                start_deg: 0.0,
                end_deg: 180.0,
            },
        ];
        let mut swept = SmBrep::linear_sweep(&profile, [0.0, 0.0, 1.0], 4.0, true).unwrap();
        assert!(swept.is_manifold_solid().unwrap());
        let snap = swept.inspect(false).unwrap();
        let extruded: Vec<_> = snap
            .faces
            .iter()
            .filter(|f| f.surface_kind == SurfaceKind::Extruded)
            .collect();
        assert_eq!(
            extruded.len(),
            1,
            "the swept circular arc must produce one SmSurfOfExtrusion face: {:?}",
            snap.faces
                .iter()
                .map(|f| f.surface_kind)
                .collect::<Vec<_>>()
        );
    });
}

#[test]
fn m0_1_copy_transform_union_intersection_tess_and_smb() {
    with_kernel(|| {
        let mut b1 = SmBrep::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        b1.set_face_tag(0, 777).unwrap();

        let mut b1_copy = b1.try_clone().unwrap();
        // Translate copy by (+5, 0, 0): union with original = 15 x 10 x 10 = 1500
        let translate_x5 = [
            1.0, 0.0, 0.0, 5.0, //
            0.0, 1.0, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0, //
        ];
        b1_copy.transform_4x4(&translate_x5).unwrap();
        // Original bbox must be untouched!
        assert!((b1.bbox(true).unwrap().max[0] - 10.0).abs() < 1e-5);
        assert!((b1_copy.bbox(true).unwrap().min[0] - 5.0).abs() < 1e-5);
        // Tag must survive copy + transform
        assert_eq!(b1_copy.face_tag(0).unwrap(), Some(777));

        let mut inter_a = b1.try_clone().unwrap();
        let inter_b = b1_copy.try_clone().unwrap();
        inter_a.boolean_intersection(inter_b).unwrap();
        assert!((inter_a.volume(1e-7).unwrap() - 500.0).abs() < 1e-5);

        b1.boolean_union(b1_copy).unwrap();
        assert!((b1.volume(1e-7).unwrap() - 1500.0).abs() < 1e-5);

        // Plane sheet test
        let mut plane =
            SmBrep::plane_sheet([0.0, 0.0, 2.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 4.0, 6.0)
                .unwrap();
        assert!(!plane.is_manifold_solid().unwrap());
        assert!((plane.area(1e-7).unwrap() - 24.0).abs() < 1e-6);

        // Tessellation check
        let mesh = b1.tessellate(&TessParams::default()).unwrap();
        assert!(mesh.triangle_count() >= 12 || !mesh.triangles.is_empty());
        assert_eq!(mesh.triangles.len(), mesh.face_ids.len());
        assert!((mesh.signed_volume().unwrap() - 1500.0).abs() < 1e-3);
        for n in &mesh.normals {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-6);
        }

        // .smb round-trip check (binary & ASCII) including attribute tag survival!
        let mut snap_before_save = b1.inspect(false).unwrap();
        // Tag every face uniquely on the unioned body and verify all survive .smb!
        for f in 0..u32::try_from(snap_before_save.faces.len()).unwrap() {
            b1.set_face_tag(f, 800 + i64::from(f)).unwrap();
        }
        snap_before_save = b1.inspect(false).unwrap();
        let expected_tags: Vec<Option<i64>> =
            snap_before_save.faces.iter().map(|f| f.tag).collect();
        assert!(expected_tags.iter().all(|t| t.is_some()));

        let tmp_dir = std::env::temp_dir();
        let bin_path = tmp_dir.join("fs2cad_m0_1_test.smb");
        let asc_path = tmp_dir.join("fs2cad_m0_1_test_ascii.smb");
        b1.save_smb(&bin_path, false).unwrap();
        b1.save_smb(&asc_path, true).unwrap();

        let mut loaded_bin = SmBrep::load_smb(&bin_path, false, true).unwrap();
        let mut loaded_asc = SmBrep::load_smb(&asc_path, true, true).unwrap();
        assert!((loaded_bin.volume(1e-7).unwrap() - 1500.0).abs() < 1e-5);
        assert!((loaded_asc.volume(1e-7).unwrap() - 1500.0).abs() < 1e-5);

        let bin_tags: Vec<Option<i64>> = loaded_bin
            .inspect(false)
            .unwrap()
            .faces
            .iter()
            .map(|f| f.tag)
            .collect();
        let asc_tags: Vec<Option<i64>> = loaded_asc
            .inspect(false)
            .unwrap()
            .faces
            .iter()
            .map(|f| f.tag)
            .collect();
        assert_eq!(bin_tags, expected_tags);
        assert_eq!(asc_tags, expected_tags);

        let _ = std::fs::remove_file(&bin_path);
        let _ = std::fs::remove_file(&asc_path);
    });
}

trait TriMeshExt {
    fn triangle_count(&self) -> usize;
}

impl TriMeshExt for smlib::TriMesh {
    fn triangle_count(&self) -> usize {
        self.triangles.len()
    }
}

#[test]
fn m0_1_error_handling_is_safe_and_descriptive() {
    with_kernel(|| {
        let err = SmBrep::box_solid([0.0, 0.0, 0.0], -1.0, 1.0, 1.0)
            .err()
            .expect("negative box width should fail");
        assert_eq!(err.status, SmStatus::InvalidInput);
        assert!(!err.message.is_empty());

        let mut bx = SmBrep::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let err_idx = bx.set_face_tag(999, 1).unwrap_err();
        assert_eq!(err_idx.status, SmStatus::InvalidInput);

        let singular = [0.0; 16];
        let err_mat = bx.transform_4x4(&singular).unwrap_err();
        assert_eq!(err_mat.status, SmStatus::InvalidInput);

        // Failed boolean must not double-free or leak the tool operand.
        let disjoint_tool = SmBrep::box_solid([100.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let _ = bx.boolean_intersection(disjoint_tool);
    });
}
