use std::path::Path;

use smlib::tess::TriMesh;

use crate::{Finding, Result, Tolerances, VerifyError};

pub fn compare_meshes(
    ours: &TriMesh,
    reference: &TriMesh,
    free_form: bool,
    tolerances: &Tolerances,
) -> Result<Finding> {
    validate_mesh(ours)?;
    validate_mesh(reference)?;
    let ours_to_reference = directed_hausdorff(ours, reference)?;
    let reference_to_ours = directed_hausdorff(reference, ours)?;
    let distance = ours_to_reference.max(reference_to_ours);
    let tolerance = if free_form {
        tolerances.hausdorff_freeform
    } else {
        tolerances.hausdorff_analytic
    };
    let mut finding = Finding::abs("hausdorff", distance, 0.0, tolerance);
    finding.detail = format!(
        "two-sided Hausdorff: ours->reference={ours_to_reference:.9e} m, reference->ours={reference_to_ours:.9e} m"
    );
    Ok(finding)
}

pub fn read_binary_stl(path: &Path) -> Result<TriMesh> {
    let bytes = std::fs::read(path)?;
    if bytes.len() < 84 {
        return Err(VerifyError::Invalid(
            "binary STL is shorter than 84 bytes".to_string(),
        ));
    }
    let triangle_count = widen(read_u32(&bytes, 80)?);
    let expected = triangle_count
        .checked_mul(50)
        .and_then(|size| size.checked_add(84))
        .ok_or_else(|| VerifyError::Invalid("binary STL length overflow".to_string()))?;
    if bytes.len() != expected {
        return Err(VerifyError::Invalid(format!(
            "binary STL length {} does not match triangle count {triangle_count} (expected {expected})",
            bytes.len()
        )));
    }
    let mut positions = Vec::with_capacity(triangle_count.checked_mul(3).unwrap_or(0));
    let mut normals = Vec::with_capacity(triangle_count);
    let mut triangles = Vec::with_capacity(triangle_count);
    let mut face_ids = Vec::with_capacity(triangle_count);
    for triangle in 0..triangle_count {
        let base = triangle
            .checked_mul(50)
            .and_then(|offset| offset.checked_add(84))
            .ok_or_else(|| VerifyError::Invalid("binary STL offset overflow".to_string()))?;
        let first = positions.len();
        for vertex in 0..3_usize {
            let vertex_offset = vertex.checked_mul(12).ok_or_else(|| {
                VerifyError::Invalid("binary STL vertex offset overflow".to_string())
            })?;
            let offset = base
                .checked_add(12)
                .and_then(|offset| offset.checked_add(vertex_offset))
                .ok_or_else(|| {
                    VerifyError::Invalid("binary STL vertex offset overflow".to_string())
                })?;
            let point = [
                read_f32(&bytes, offset)?,
                read_f32(&bytes, offset.saturating_add(4))?,
                read_f32(&bytes, offset.saturating_add(8))?,
            ];
            if point.iter().any(|value| !value.is_finite()) {
                return Err(VerifyError::Invalid(
                    "binary STL contains a non-finite vertex".to_string(),
                ));
            }
            positions.push(point);
        }
        let a = positions
            .get(first)
            .copied()
            .ok_or_else(|| VerifyError::Invalid("missing STL vertex".to_string()))?;
        let b = positions
            .get(first.saturating_add(1))
            .copied()
            .ok_or_else(|| VerifyError::Invalid("missing STL vertex".to_string()))?;
        let c = positions
            .get(first.saturating_add(2))
            .copied()
            .ok_or_else(|| VerifyError::Invalid("missing STL vertex".to_string()))?;
        normals.push(normalize(cross(sub(b, a), sub(c, a))));
        triangles.push([
            to_u32(first)?,
            to_u32(first.saturating_add(1))?,
            to_u32(first.saturating_add(2))?,
        ]);
        face_ids.push(to_u32(triangle)?);
    }
    Ok(TriMesh {
        positions,
        normals,
        triangles,
        face_ids,
    })
}

fn validate_mesh(mesh: &TriMesh) -> Result<()> {
    if mesh.positions.is_empty() || mesh.triangles.is_empty() {
        return Err(VerifyError::Invalid(
            "Hausdorff requires a non-empty mesh".to_string(),
        ));
    }
    for triangle in &mesh.triangles {
        for index in triangle {
            let point = mesh.positions.get(widen(*index)).ok_or_else(|| {
                VerifyError::Invalid("mesh triangle refers to an absent position".to_string())
            })?;
            if point.iter().any(|value| !value.is_finite()) {
                return Err(VerifyError::Invalid(
                    "mesh contains a non-finite position".to_string(),
                ));
            }
        }
    }
    Ok(())
}

fn directed_hausdorff(source: &TriMesh, target: &TriMesh) -> Result<f64> {
    let mut maximum = 0.0_f64;
    for point in samples(source)? {
        let mut nearest = f64::INFINITY;
        for triangle in &target.triangles {
            let (a, b, c) = triangle_points(target, triangle)?;
            nearest = nearest.min(point_triangle_distance(point, a, b, c));
        }
        maximum = maximum.max(nearest);
    }
    Ok(maximum)
}

fn samples(mesh: &TriMesh) -> Result<Vec<[f64; 3]>> {
    let mut points = mesh.positions.clone();
    for triangle in &mesh.triangles {
        let (a, b, c) = triangle_points(mesh, triangle)?;
        points.push(scale(add(add(a, b), c), 1.0 / 3.0));
        points.push(scale(add(a, b), 0.5));
        points.push(scale(add(b, c), 0.5));
        points.push(scale(add(c, a), 0.5));
    }
    Ok(points)
}

fn triangle_points(mesh: &TriMesh, triangle: &[u32; 3]) -> Result<([f64; 3], [f64; 3], [f64; 3])> {
    let point = |index: u32| {
        mesh.positions.get(widen(index)).copied().ok_or_else(|| {
            VerifyError::Invalid("mesh triangle refers to an absent position".to_string())
        })
    };
    Ok((
        point(triangle[0])?,
        point(triangle[1])?,
        point(triangle[2])?,
    ))
}

fn point_triangle_distance(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return distance(p, a);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return distance(p, b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denominator = d1 - d3;
        if denominator.abs() > f64::EPSILON {
            return distance(p, add(a, scale(ab, d1 / denominator)));
        }
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return distance(p, c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denominator = d2 - d6;
        if denominator.abs() > f64::EPSILON {
            return distance(p, add(a, scale(ac, d2 / denominator)));
        }
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let denominator = (d4 - d3) + (d5 - d6);
        if denominator.abs() > f64::EPSILON {
            return distance(p, add(b, scale(sub(c, b), (d4 - d3) / denominator)));
        }
    }
    let normal = cross(ab, ac);
    let length = dot(normal, normal).sqrt();
    if length <= f64::EPSILON {
        return distance(p, a).min(distance(p, b)).min(distance(p, c));
    }
    dot(ap, normal).abs() / length
}

fn read_u32(bytes: &[u8], offset: usize) -> Result<u32> {
    let end = offset
        .checked_add(4)
        .ok_or_else(|| VerifyError::Invalid("STL offset overflow".to_string()))?;
    let slice = bytes
        .get(offset..end)
        .ok_or_else(|| VerifyError::Invalid("truncated STL u32".to_string()))?;
    let array: [u8; 4] = slice
        .try_into()
        .map_err(|_| VerifyError::Invalid("truncated STL u32".to_string()))?;
    Ok(u32::from_le_bytes(array))
}

fn read_f32(bytes: &[u8], offset: usize) -> Result<f64> {
    Ok(f64::from(f32::from_bits(read_u32(bytes, offset)?)))
}

fn to_u32(value: usize) -> Result<u32> {
    u32::try_from(value).map_err(|_| VerifyError::Invalid("STL index exceeds u32".to_string()))
}

fn widen(value: u32) -> usize {
    usize::try_from(value).unwrap_or(usize::MAX)
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    [a[0] * factor, a[1] * factor, a[2] * factor]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(a: [f64; 3]) -> [f64; 3] {
    let length = dot(a, a).sqrt();
    if length <= f64::EPSILON {
        [0.0; 3]
    } else {
        scale(a, 1.0 / length)
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    dot(sub(a, b), sub(a, b)).sqrt()
}
