use fs_interp::value::Value;
use fs_interp::{Error, EvalResult};

use crate::length_m;

use super::geometry::{cross, dist, dot, length, unit, Curve2, Pt2};
use super::{SketchCurve, SketchState};

/// Boundary for a future constraint solver. M0–M3 keeps coordinates as drawn;
/// the default implementation verifies that the recorded constraints hold.
pub trait SketchSolver2D {
    fn solve(&self, sketch: &SketchState) -> EvalResult<()>;
}

#[derive(Debug, Default, Clone, Copy)]
pub struct ResidualSketchSolver;

impl SketchSolver2D for ResidualSketchSolver {
    fn solve(&self, sketch: &SketchState) -> EvalResult<()> {
        for (id, constraint) in &sketch.constraints {
            verify_constraint(sketch, id, constraint)?;
        }
        Ok(())
    }
}

fn member(value: &Value, name: &str) -> Option<Value> {
    value.get(&Value::from(name))
}

fn value_name(value: &Value) -> Option<String> {
    match value.untagged() {
        Value::Enum(member) => Some(member.name().to_string()),
        other => other.as_str().map(str::to_string),
    }
}

fn kind(value: &Value) -> Option<String> {
    value_name(&member(value, "constraintType")?)
}

fn local(value: &Value, name: &str) -> Result<String, Error> {
    member(value, name)
        .and_then(|value| value.as_str().map(str::to_string))
        .ok_or_else(|| Error::runtime(format!("constraint needs `{name}` as a sketch entity id")))
}

fn curve<'a>(sketch: &'a SketchState, id: &str) -> Option<&'a SketchCurve> {
    sketch.curves.iter().find(|curve| curve.id == id)
}

fn point(sketch: &SketchState, id: &str) -> Option<Pt2> {
    if let Some((_, point)) = sketch.points.iter().find(|(known, _)| known == id) {
        return Some(*point);
    }
    for (suffix, which) in [(".start", 0), (".end", 1), (".center", 2)] {
        let Some(base) = id.strip_suffix(suffix) else {
            continue;
        };
        let curve = curve(sketch, base)?;
        return match (&curve.curve, which) {
            (_, 0) => Some(curve.curve.start()),
            (_, 1) => Some(curve.curve.end()),
            (Curve2::Arc(arc), 2) => Some(arc.center),
            (Curve2::Ellipse(ellipse), 2) => Some(ellipse.center),
            _ => None,
        };
    }
    None
}

fn need_point(sketch: &SketchState, id: &str) -> Result<Pt2, Error> {
    point(sketch, id).ok_or_else(|| Error::runtime(format!("unknown sketch point `{id}`")))
}

fn need_curve<'a>(sketch: &'a SketchState, id: &str) -> Result<&'a Curve2, Error> {
    curve(sketch, id)
        .map(|curve| &curve.curve)
        .ok_or_else(|| Error::runtime(format!("unknown sketch curve `{id}`")))
}

fn direction(curve: &Curve2) -> Option<Pt2> {
    match curve {
        Curve2::Line(line) => Some(unit(super::geometry::sub(line.end, line.start))),
        _ => None,
    }
}

fn radius(curve: &Curve2) -> Option<f64> {
    match curve {
        Curve2::Arc(arc) => Some(arc.radius),
        _ => None,
    }
}

fn center(curve: &Curve2) -> Option<Pt2> {
    match curve {
        Curve2::Arc(arc) => Some(arc.center),
        Curve2::Ellipse(ellipse) => Some(ellipse.center),
        _ => None,
    }
}

fn curve_length(curve: &Curve2) -> Option<f64> {
    match curve {
        Curve2::Line(line) => Some(length(*line)),
        Curve2::Arc(arc) => Some(arc.radius * arc.span()),
        Curve2::Ellipse(_) | Curve2::Spline(_) => None,
    }
}

fn angle_value(value: &Value) -> Option<f64> {
    let number = member(value, "value")?.as_number()?;
    let unit = member(value, "unit")?;
    let mut entries = unit.as_map()?.iter();
    let (name, power) = entries.next()?;
    if entries.next().is_none() && name.as_str() == Some("radian") && power.as_number() == Some(1.0)
    {
        Some(number)
    } else {
        None
    }
}

fn distance_to_line(point: Pt2, curve: &Curve2) -> Option<f64> {
    let Curve2::Line(line) = curve else {
        return None;
    };
    let along = super::geometry::sub(line.end, line.start);
    let denominator = dot(along, along);
    if denominator <= 0.0 {
        return None;
    }
    let at = (dot(super::geometry::sub(point, line.start), along) / denominator).clamp(0.0, 1.0);
    Some(dist(point, Curve2::Line(*line).at(at)))
}

fn residual(sketch: &SketchState, value: &Value) -> Result<(f64, f64), Error> {
    let constraint_kind = kind(value).unwrap_or_default();
    let first = || local(value, "localFirst");
    let second = || local(value, "localSecond");
    let direction_pair = || -> Result<(Pt2, Pt2), Error> {
        let a = direction(need_curve(sketch, &first()?)?)
            .ok_or_else(|| Error::runtime("constraint directions need line segments"))?;
        let b = direction(need_curve(sketch, &second()?)?)
            .ok_or_else(|| Error::runtime("constraint directions need line segments"))?;
        Ok((a, b))
    };
    let length_value = || {
        member(value, "length")
            .and_then(|value| length_m(&value))
            .ok_or_else(|| Error::runtime("constraint needs a `length` with length units"))
    };
    match constraint_kind.as_str() {
        "COINCIDENT" => {
            let a = need_point(sketch, &first()?)?;
            let b = need_point(sketch, &second()?)?;
            Ok((dist(a, b), 1e-8))
        }
        "HORIZONTAL" | "VERTICAL" => {
            let d = direction(need_curve(sketch, &first()?)?)
                .ok_or_else(|| Error::runtime("HORIZONTAL/VERTICAL needs a line segment"))?;
            Ok((
                if constraint_kind == "HORIZONTAL" {
                    d[1].abs()
                } else {
                    d[0].abs()
                },
                1e-9,
            ))
        }
        "PARALLEL" | "PERPENDICULAR" => {
            let (a, b) = direction_pair()?;
            Ok((
                if constraint_kind == "PARALLEL" {
                    cross(a, b).abs()
                } else {
                    dot(a, b).abs()
                },
                1e-9,
            ))
        }
        "EQUAL" => {
            let a = need_curve(sketch, &first()?)?;
            let b = need_curve(sketch, &second()?)?;
            let av = curve_length(a).or_else(|| radius(a));
            let bv = curve_length(b).or_else(|| radius(b));
            match av.zip(bv) {
                Some((a, b)) => Ok(((a - b).abs(), 1e-8)),
                None => Err(Error::unimplemented("EQUAL residual for these curve kinds")),
            }
        }
        "CONCENTRIC" => {
            let a = center(need_curve(sketch, &first()?)?)
                .ok_or_else(|| Error::runtime("CONCENTRIC needs circles or ellipses"))?;
            let b = center(need_curve(sketch, &second()?)?)
                .ok_or_else(|| Error::runtime("CONCENTRIC needs circles or ellipses"))?;
            Ok((dist(a, b), 1e-8))
        }
        "LENGTH" => {
            let curve = need_curve(sketch, &first()?)?;
            let actual = curve_length(curve)
                .ok_or_else(|| Error::unimplemented("LENGTH residual for this curve kind"))?;
            Ok(((actual - length_value()?).abs(), 1e-8))
        }
        "DISTANCE" => {
            let a = need_point(sketch, &first()?)?;
            let b = need_point(sketch, &second()?)?;
            let mut actual = dist(a, b);
            let direction = member(value, "direction").and_then(|value| value_name(&value));
            if direction.as_deref() == Some("HORIZONTAL") {
                actual = (a[0] - b[0]).abs();
            } else if direction.as_deref() == Some("VERTICAL") {
                actual = (a[1] - b[1]).abs();
            }
            Ok(((actual - length_value()?).abs(), 1e-8))
        }
        "DIAMETER" | "RADIUS" => {
            let radius = radius(need_curve(sketch, &first()?)?)
                .ok_or_else(|| Error::runtime("RADIUS/DIAMETER needs a circle or circular arc"))?;
            let multiplier = if constraint_kind == "DIAMETER" {
                2.0
            } else {
                1.0
            };
            Ok(((multiplier * radius - length_value()?).abs(), 1e-8))
        }
        "ANGLE" => {
            let (a, b) = direction_pair()?;
            let expected = member(value, "angle")
                .and_then(|value| angle_value(&value))
                .ok_or_else(|| Error::runtime("ANGLE needs an `angle` with angle units"))?;
            let actual = dot(a, b).clamp(-1.0, 1.0).acos();
            Ok(((actual - expected).abs(), 1e-9))
        }
        "MIDPOINT" => {
            let first_id = first()?;
            let second_id = second()?;
            let (point_id, line_id) = if point(sketch, &first_id).is_some() {
                (first_id, second_id)
            } else {
                (second_id, first_id)
            };
            let point = need_point(sketch, &point_id)?;
            let Curve2::Line(line) = need_curve(sketch, &line_id)? else {
                return Err(Error::runtime("MIDPOINT needs a point and a line segment"));
            };
            let middle = [
                (line.start[0] + line.end[0]) / 2.0,
                (line.start[1] + line.end[1]) / 2.0,
            ];
            Ok((dist(point, middle), 1e-8))
        }
        "TANGENT" => {
            let a = need_curve(sketch, &first()?)?;
            let b = need_curve(sketch, &second()?)?;
            let (circle, line) = if radius(a).is_some() { (a, b) } else { (b, a) };
            let center =
                center(circle).ok_or_else(|| Error::runtime("TANGENT needs an arc and a line"))?;
            let radius =
                radius(circle).ok_or_else(|| Error::runtime("TANGENT needs an arc and a line"))?;
            let distance = distance_to_line(center, line)
                .ok_or_else(|| Error::runtime("TANGENT needs an arc and a line"))?;
            Ok(((distance - radius).abs(), 1e-8))
        }
        "FIX" => {
            let _ = first()?;
            Ok((0.0, 1.0))
        }
        other => Err(Error::unimplemented(format!(
            "sketch constraint residual for ConstraintType.{other}"
        ))),
    }
}

fn verify_constraint(sketch: &SketchState, id: &str, value: &Value) -> EvalResult<()> {
    let (residual, tolerance) = residual(sketch, value).map_err(|error| {
        error.prefixed(&format!("sketch constraint `{id}` could not be checked"))
    })?;
    if !residual.is_finite() || residual > tolerance {
        return Err(Error::runtime(format!(
            "sketch constraint `{id}` ({}) is violated: residual {residual:.6e} exceeds tolerance {tolerance:.6e}",
            kind(value).unwrap_or_else(|| "UNKNOWN".to_string())
        )));
    }
    Ok(())
}
