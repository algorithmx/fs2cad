use smlib::BBox3;

pub(super) const ZERO_LENGTH: f64 = 1e-8;
pub(super) const PARALLEL_COSINE: f64 = 1e-8;

pub(super) fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(super) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(super) fn scale(a: [f64; 3], by: f64) -> [f64; 3] {
    [a[0] * by, a[1] * by, a[2] * by]
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(super) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(super) fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub(super) fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let length = norm(a);
    (length.is_finite() && length > f64::MIN_POSITIVE).then(|| scale(a, 1.0 / length))
}

pub(super) fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm(sub(a, b))
}

pub(super) fn bbox_close(a: BBox3, b: BBox3) -> bool {
    a.min
        .iter()
        .zip(&b.min)
        .chain(a.max.iter().zip(&b.max))
        .all(|(a, b)| (a - b).abs() <= ZERO_LENGTH)
}

pub(super) fn point_segment_distance(point: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let along = sub(b, a);
    let length2 = dot(along, along);
    if length2 <= f64::MIN_POSITIVE {
        return distance(point, a);
    }
    let t = (dot(sub(point, a), along) / length2).clamp(0.0, 1.0);
    distance(point, add(a, scale(along, t)))
}

pub(super) fn point_triangle_distance(
    point: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(point, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return norm(ap);
    }
    let bp = sub(point, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return norm(bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denominator = d1 - d3;
        let v = if denominator.abs() <= f64::MIN_POSITIVE {
            0.0
        } else {
            d1 / denominator
        };
        return distance(point, add(a, scale(ab, v)));
    }
    let cp = sub(point, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return norm(cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denominator = d2 - d6;
        let w = if denominator.abs() <= f64::MIN_POSITIVE {
            0.0
        } else {
            d2 / denominator
        };
        return distance(point, add(a, scale(ac, w)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denominator = (d4 - d3) + (d5 - d6);
        let w = if denominator.abs() <= f64::MIN_POSITIVE {
            0.0
        } else {
            (d4 - d3) / denominator
        };
        return distance(point, add(b, scale(sub(c, b), w)));
    }
    let denominator = va + vb + vc;
    if denominator.abs() <= f64::MIN_POSITIVE {
        return point_segment_distance(point, a, b)
            .min(point_segment_distance(point, b, c))
            .min(point_segment_distance(point, c, a));
    }
    let v = vb / denominator;
    let w = vc / denominator;
    distance(point, add(a, add(scale(ab, v), scale(ac, w))))
}
