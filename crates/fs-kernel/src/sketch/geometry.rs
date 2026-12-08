use std::cmp::Ordering;
use std::f64::consts::TAU;

use smlib::CurveInput;

use crate::context::PlaneFrame;
use crate::num::{to_f64, trunc_i64};

pub type Pt2 = [f64; 2];
pub const PARALLEL: f64 = 1e-12;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line2 {
    pub start: Pt2,
    pub end: Pt2,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Arc2 {
    pub center: Pt2,
    pub radius: f64,
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ellipse2 {
    pub center: Pt2,
    pub major_axis: Pt2,
    pub major_radius: f64,
    pub minor_radius: f64,
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spline2 {
    pub points: Vec<Pt2>,
    pub parameters: Option<Vec<f64>>,
    pub start_derivative: Option<Pt2>,
    pub end_derivative: Option<Pt2>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Curve2 {
    Line(Line2),
    Arc(Arc2),
    Ellipse(Ellipse2),
    Spline(Spline2),
}

impl Arc2 {
    pub fn through(start: Pt2, mid: Pt2, end: Pt2) -> Option<Self> {
        let center = circle_center(start, mid, end)?;
        let radius = dist(start, center);
        if !radius.is_finite() || radius <= 0.0 {
            return None;
        }
        let (a, m, e) = (
            angle(sub(start, center)),
            angle(sub(mid, center)),
            angle(sub(end, center)),
        );
        let (onward, back) = (wrap(e - a), wrap(a - e));
        let arc = if wrap(m - a) <= onward {
            Self {
                center,
                radius,
                start: a,
                end: a + onward,
            }
        } else {
            Self {
                center,
                radius,
                start: e,
                end: e + back,
            }
        };
        (arc.span() > 0.0).then_some(arc)
    }

    pub fn is_circle(self) -> bool {
        (self.end - self.start).abs() >= TAU - 1e-12
    }

    pub fn span(self) -> f64 {
        (self.end - self.start).abs()
    }

    fn offset(self, point: Pt2) -> f64 {
        let relative = angle(sub(point, self.center)) - self.start;
        if self.end >= self.start {
            wrap(relative)
        } else {
            wrap(-relative)
        }
    }

    fn at_angle(self, at: f64) -> Pt2 {
        [
            self.center[0] + self.radius * at.cos(),
            self.center[1] + self.radius * at.sin(),
        ]
    }

    pub fn parameter(self, point: Pt2) -> f64 {
        self.offset(point) / self.span()
    }

    pub fn carries(self, point: Pt2, tol: f64) -> bool {
        (dist(point, self.center) - self.radius).abs() <= tol
            && self.offset(point) <= self.span() + tol / self.radius
    }

    fn turn(self, point: Pt2) -> f64 {
        let radial = dist(point, self.center);
        if self.is_circle() {
            return if radial < self.radius {
                (self.end - self.start).signum() * TAU
            } else {
                0.0
            };
        }
        if radial <= 0.0 {
            return self.end - self.start;
        }
        let from = angle(sub(self.at_angle(self.start), point));
        let to = angle(sub(self.at_angle(self.end), point));
        if radial < self.radius {
            if self.end >= self.start {
                wrap(to - from)
            } else {
                -wrap(from - to)
            }
        } else {
            wrap_pi(to - from)
        }
    }
}

impl Ellipse2 {
    pub fn is_ellipse(self) -> bool {
        (self.end - self.start).abs() >= TAU - 1e-12
    }

    pub fn span(self) -> f64 {
        (self.end - self.start).abs()
    }

    fn offset(self, point: Pt2) -> f64 {
        let relative = angle(self.local(point)) - self.start;
        if self.end >= self.start {
            wrap(relative)
        } else {
            wrap(-relative)
        }
    }

    fn axes(self) -> (Pt2, Pt2) {
        (self.major_axis, [-self.major_axis[1], self.major_axis[0]])
    }

    fn at_angle(self, at: f64) -> Pt2 {
        let (x, y) = self.axes();
        let (a, b) = (at.cos(), at.sin());
        [
            self.center[0] + self.major_radius * a * x[0] + self.minor_radius * b * y[0],
            self.center[1] + self.major_radius * a * x[1] + self.minor_radius * b * y[1],
        ]
    }

    fn derivative_angle(self, at: f64) -> Pt2 {
        let (x, y) = self.axes();
        let (a, b) = (-self.major_radius * at.sin(), self.minor_radius * at.cos());
        [a * x[0] + b * y[0], a * x[1] + b * y[1]]
    }

    fn local(self, point: Pt2) -> Pt2 {
        let (x, y) = self.axes();
        let d = sub(point, self.center);
        [dot(d, x) / self.major_radius, dot(d, y) / self.minor_radius]
    }

    pub fn parameter(self, point: Pt2) -> f64 {
        self.offset(point) / self.span()
    }

    pub fn carries(self, point: Pt2, tol: f64) -> bool {
        let local = self.local(point);
        let radial = dot(local, local).sqrt();
        let scale = self.major_radius.max(self.minor_radius);
        (radial - 1.0).abs() * scale <= tol && self.offset(point) <= self.span() + tol / scale
    }
}

impl Spline2 {
    fn parameters(&self) -> Vec<f64> {
        if let Some(parameters) = &self.parameters {
            return parameters.clone();
        }
        let mut result = Vec::with_capacity(self.points.len());
        result.push(0.0);
        for pair in self.points.windows(2) {
            let Some([a, b]) = pair.get(..2) else {
                continue;
            };
            let step = dist(*a, *b).sqrt();
            let previous = result.last().copied().unwrap_or(0.0);
            result.push(previous + step);
        }
        let total = result.last().copied().unwrap_or(1.0);
        if total > 0.0 {
            for value in &mut result {
                *value /= total;
            }
        }
        result
    }

    fn closed(&self) -> bool {
        self.points
            .first()
            .zip(self.points.last())
            .is_some_and(|(a, b)| dist(*a, *b) <= 1e-12)
    }

    fn segment(&self, at: f64) -> (usize, f64, Vec<f64>) {
        let parameters = self.parameters();
        let first = parameters.first().copied().unwrap_or(0.0);
        let last = parameters.last().copied().unwrap_or(1.0);
        let target = first + at.clamp(0.0, 1.0) * (last - first);
        let mut index = parameters.len().saturating_sub(2);
        for (i, pair) in parameters.windows(2).enumerate() {
            let Some([a, b]) = pair.get(..2) else {
                continue;
            };
            if target <= *b || i == parameters.len().saturating_sub(2) {
                index = i;
                break;
            }
            let _ = a;
        }
        (index, target, parameters)
    }

    fn point_and_derivative(&self, at: f64) -> (Pt2, Pt2) {
        let (i, target, parameters) = self.segment(at);
        let Some(p1) = self.points.get(i).copied() else {
            return ([0.0; 2], [1.0, 0.0]);
        };
        let Some(p2) = self.points.get(i.saturating_add(1)).copied() else {
            return (p1, [1.0, 0.0]);
        };
        let (t1, t2) = (
            parameters.get(i).copied().unwrap_or(0.0),
            parameters.get(i.saturating_add(1)).copied().unwrap_or(1.0),
        );
        let h = (t2 - t1).max(f64::MIN_POSITIVE);
        let u = ((target - t1) / h).clamp(0.0, 1.0);
        let n = self.points.len();
        let tangent = |index: usize| -> Pt2 {
            if index == 0 && !self.closed() {
                if let Some(derivative) = self.start_derivative {
                    return derivative;
                }
            }
            if index.saturating_add(1) == n && !self.closed() {
                if let Some(derivative) = self.end_derivative {
                    return derivative;
                }
            }
            let previous = if index == 0 {
                if self.closed() {
                    n.saturating_sub(2)
                } else {
                    0
                }
            } else {
                index.saturating_sub(1)
            };
            let next = if index.saturating_add(1) == n {
                if self.closed() {
                    1
                } else {
                    index
                }
            } else {
                index.saturating_add(1)
            };
            let a = self.points.get(previous).copied().unwrap_or(p1);
            let b = self.points.get(next).copied().unwrap_or(p2);
            let ta = parameters.get(previous).copied().unwrap_or(t1 - h);
            let tb = parameters.get(next).copied().unwrap_or(t2 + h);
            scale(sub(b, a), 1.0 / (tb - ta).max(f64::MIN_POSITIVE))
        };
        let (d1, d2) = (tangent(i), tangent(i.saturating_add(1)));
        let (u2, u3) = (u * u, u * u * u);
        let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        let h10 = u3 - 2.0 * u2 + u;
        let h01 = -2.0 * u3 + 3.0 * u2;
        let h11 = u3 - u2;
        let point = [
            h00 * p1[0] + h10 * h * d1[0] + h01 * p2[0] + h11 * h * d2[0],
            h00 * p1[1] + h10 * h * d1[1] + h01 * p2[1] + h11 * h * d2[1],
        ];
        let du = (6.0 * u2 - 6.0 * u, 3.0 * u2 - 4.0 * u + 1.0);
        let dv = (-6.0 * u2 + 6.0 * u, 3.0 * u2 - 2.0 * u);
        let derivative = [
            (du.0 * p1[0] + du.1 * h * d1[0] + dv.0 * p2[0] + dv.1 * h * d2[0]) / h,
            (du.0 * p1[1] + du.1 * h * d1[1] + dv.0 * p2[1] + dv.1 * h * d2[1]) / h,
        ];
        (point, derivative)
    }
}

impl Curve2 {
    pub fn start(&self) -> Pt2 {
        self.at(0.0)
    }

    pub fn end(&self) -> Pt2 {
        self.at(1.0)
    }

    pub fn is_closed(&self) -> bool {
        match self {
            Self::Line(_) => false,
            Self::Arc(arc) => arc.is_circle(),
            Self::Ellipse(ellipse) => ellipse.is_ellipse(),
            Self::Spline(spline) => spline.closed(),
        }
    }

    pub fn reversed(&self) -> Self {
        match self {
            Self::Line(line) => Self::Line(Line2 {
                start: line.end,
                end: line.start,
            }),
            Self::Arc(arc) => Self::Arc(Arc2 {
                center: arc.center,
                radius: arc.radius,
                start: arc.end,
                end: arc.start,
            }),
            Self::Ellipse(ellipse) => Self::Ellipse(Ellipse2 {
                center: ellipse.center,
                major_axis: ellipse.major_axis,
                major_radius: ellipse.major_radius,
                minor_radius: ellipse.minor_radius,
                start: ellipse.end,
                end: ellipse.start,
            }),
            Self::Spline(spline) => {
                let mut points = spline.points.clone();
                points.reverse();
                let parameters = spline.parameters.as_ref().map(|parameters| {
                    let first = parameters.first().copied().unwrap_or(0.0);
                    let last = parameters.last().copied().unwrap_or(1.0);
                    let mut reversed: Vec<f64> = parameters
                        .iter()
                        .rev()
                        .map(|value| first + last - *value)
                        .collect();
                    if let Some(first) = reversed.first().copied() {
                        for value in &mut reversed {
                            *value -= first;
                        }
                    }
                    reversed
                });
                Self::Spline(Spline2 {
                    points,
                    parameters,
                    start_derivative: spline.end_derivative.map(|v| [-v[0], -v[1]]),
                    end_derivative: spline.start_derivative.map(|v| [-v[0], -v[1]]),
                })
            }
        }
    }

    pub fn at(&self, at: f64) -> Pt2 {
        match self {
            Self::Line(line) => [
                line.start[0] + at * (line.end[0] - line.start[0]),
                line.start[1] + at * (line.end[1] - line.start[1]),
            ],
            Self::Arc(arc) => arc.at_angle(arc.start + at * (arc.end - arc.start)),
            Self::Ellipse(ellipse) => {
                ellipse.at_angle(ellipse.start + at * (ellipse.end - ellipse.start))
            }
            Self::Spline(spline) => spline.point_and_derivative(at).0,
        }
    }

    pub fn derivative(&self, at: f64) -> Pt2 {
        match self {
            Self::Line(line) => sub(line.end, line.start),
            Self::Arc(arc) => {
                let angle = arc.start + at * (arc.end - arc.start);
                let span = arc.end - arc.start;
                [
                    -arc.radius * angle.sin() * span,
                    arc.radius * angle.cos() * span,
                ]
            }
            Self::Ellipse(ellipse) => {
                let angle = ellipse.start + at * (ellipse.end - ellipse.start);
                scale(ellipse.derivative_angle(angle), ellipse.end - ellipse.start)
            }
            Self::Spline(spline) => spline.point_and_derivative(at).1,
        }
    }

    pub fn tangent(&self, at: f64) -> Pt2 {
        unit(self.derivative(at))
    }

    pub fn carries(&self, point: Pt2, tol: f64) -> bool {
        match self {
            Self::Line(line) => on_segment(*line, point, tol),
            Self::Arc(arc) => arc.carries(point, tol),
            Self::Ellipse(ellipse) => ellipse.carries(point, tol),
            Self::Spline(_) => (0..=64).any(|i| {
                let at = to_f64(i) / 64.0;
                dist(self.at(at), point) <= tol && distance(point, self.clone()) <= tol
            }),
        }
    }

    pub fn parameter(&self, point: Pt2) -> f64 {
        match self {
            Self::Line(line) => {
                let d = sub(line.end, line.start);
                (dot(sub(point, line.start), d) / dot(d, d).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0)
            }
            Self::Arc(arc) => arc.parameter(point).clamp(0.0, 1.0),
            Self::Ellipse(ellipse) => ellipse.parameter(point).clamp(0.0, 1.0),
            Self::Spline(_) => (0..=64)
                .map(|i| to_f64(i) / 64.0)
                .min_by(|a, b| {
                    dist(self.at(*a), point)
                        .partial_cmp(&dist(self.at(*b), point))
                        .unwrap_or(Ordering::Equal)
                })
                .unwrap_or(0.0),
        }
    }

    pub fn trim(&self, from: f64, to: f64) -> Self {
        match self {
            Self::Line(_) => Self::Line(Line2 {
                start: self.at(from),
                end: self.at(to),
            }),
            Self::Arc(arc) => Self::Arc(Arc2 {
                center: arc.center,
                radius: arc.radius,
                start: arc.start + from * (arc.end - arc.start),
                end: arc.start + to * (arc.end - arc.start),
            }),
            Self::Ellipse(ellipse) => Self::Ellipse(Ellipse2 {
                center: ellipse.center,
                major_axis: ellipse.major_axis,
                major_radius: ellipse.major_radius,
                minor_radius: ellipse.minor_radius,
                start: ellipse.start + from * (ellipse.end - ellipse.start),
                end: ellipse.start + to * (ellipse.end - ellipse.start),
            }),
            Self::Spline(_) => {
                if from <= 0.0 && to >= 1.0 {
                    return self.clone();
                }
                let count = 8;
                let points = (0..count)
                    .map(|i| {
                        let local = to_f64(i) / to_f64(count.saturating_sub(1));
                        self.at(from + local * (to - from))
                    })
                    .collect();
                Self::Spline(Spline2 {
                    points,
                    parameters: None,
                    start_derivative: Some(self.derivative(from)),
                    end_derivative: Some(self.derivative(to)),
                })
            }
        }
    }

    pub fn area_term(&self) -> f64 {
        match self {
            Self::Line(line) => cross(line.start, line.end),
            Self::Arc(arc) => {
                cross(arc.center, sub(self.end(), self.start()))
                    + arc.radius * arc.radius * (arc.end - arc.start)
            }
            Self::Ellipse(ellipse) => {
                cross(ellipse.center, sub(self.end(), self.start()))
                    + ellipse.major_radius * ellipse.minor_radius * (ellipse.end - ellipse.start)
            }
            Self::Spline(_) => (0..64)
                .map(|i| {
                    let a = self.at(to_f64(i) / 64.0);
                    let b = self.at(to_f64(i.saturating_add(1)) / 64.0);
                    cross(a, b)
                })
                .sum(),
        }
    }

    pub fn turn(&self, point: Pt2, tol: f64) -> Option<f64> {
        if self.carries(point, tol) {
            return None;
        }
        match self {
            Self::Line(line) => {
                let (u, v) = (sub(line.start, point), sub(line.end, point));
                Some(cross(u, v).atan2(dot(u, v)))
            }
            Self::Arc(arc) => Some(arc.turn(point)),
            Self::Ellipse(_) | Self::Spline(_) => Some(
                (0..64)
                    .map(|i| {
                        let u = sub(self.at(to_f64(i) / 64.0), point);
                        let v = sub(self.at(to_f64(i.saturating_add(1)) / 64.0), point);
                        cross(u, v).atan2(dot(u, v))
                    })
                    .sum(),
            ),
        }
    }

    pub fn on_plane(&self, plane: &PlaneFrame) -> CurveInput {
        let y_axis = plane.y_axis();
        let place = |p: Pt2| {
            [
                plane.origin[0] + p[0] * plane.x_axis[0] + p[1] * y_axis[0],
                plane.origin[1] + p[0] * plane.x_axis[1] + p[1] * y_axis[1],
                plane.origin[2] + p[0] * plane.x_axis[2] + p[1] * y_axis[2],
            ]
        };
        let direction = |p: Pt2| {
            [
                p[0] * plane.x_axis[0] + p[1] * y_axis[0],
                p[0] * plane.x_axis[1] + p[1] * y_axis[1],
                p[0] * plane.x_axis[2] + p[1] * y_axis[2],
            ]
        };
        match self {
            Self::Line(line) => CurveInput::Line {
                start: place(line.start),
                end: place(line.end),
            },
            Self::Arc(arc) => CurveInput::CircleArc {
                center: place(arc.center),
                x_axis: plane.x_axis,
                y_axis,
                radius: arc.radius,
                start_deg: if arc.is_circle() {
                    0.0
                } else {
                    arc.start.to_degrees()
                },
                end_deg: if arc.is_circle() {
                    360.0
                } else {
                    arc.end.to_degrees()
                },
            },
            Self::Ellipse(ellipse) => CurveInput::EllipseArc {
                center: place(ellipse.center),
                x_axis: direction(ellipse.major_axis),
                y_axis: direction([-ellipse.major_axis[1], ellipse.major_axis[0]]),
                major_radius: ellipse.major_radius,
                minor_radius: ellipse.minor_radius,
                start_deg: if ellipse.is_ellipse() {
                    0.0
                } else {
                    ellipse.start.to_degrees()
                },
                end_deg: if ellipse.is_ellipse() {
                    360.0
                } else {
                    ellipse.end.to_degrees()
                },
            },
            Self::Spline(spline) => CurveInput::FitSpline {
                points: spline.points.iter().map(|point| place(*point)).collect(),
                parameters: spline.parameters.clone(),
                start_derivative: spline.start_derivative.map(direction),
                end_derivative: spline.end_derivative.map(direction),
            },
        }
    }
}

pub fn sub(a: Pt2, b: Pt2) -> Pt2 {
    [a[0] - b[0], a[1] - b[1]]
}

pub fn dot(a: Pt2, b: Pt2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

pub fn cross(a: Pt2, b: Pt2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

pub fn scale(a: Pt2, by: f64) -> Pt2 {
    [a[0] * by, a[1] * by]
}

pub fn dist(a: Pt2, b: Pt2) -> f64 {
    dot(sub(a, b), sub(a, b)).sqrt()
}

pub fn length(line: Line2) -> f64 {
    dist(line.start, line.end)
}

pub fn unit(v: Pt2) -> Pt2 {
    let length = dot(v, v).sqrt();
    if length > 0.0 && length.is_finite() {
        scale(v, 1.0 / length)
    } else {
        [1.0, 0.0]
    }
}

pub fn angle(v: Pt2) -> f64 {
    v[1].atan2(v[0])
}

pub fn wrap(angle: f64) -> f64 {
    angle - TAU * (angle / TAU).floor()
}

pub fn wrap_pi(angle: f64) -> f64 {
    angle - TAU * (angle / TAU).round()
}

fn circle_center(a: Pt2, b: Pt2, c: Pt2) -> Option<Pt2> {
    let (u, v) = (sub(b, a), sub(c, a));
    let d = 2.0 * cross(u, v);
    let scale = dot(u, u).sqrt() * dot(v, v).sqrt();
    (d.abs() > PARALLEL * scale).then(|| {
        let (u2, v2) = (dot(u, u), dot(v, v));
        [
            a[0] + (u2 * v[1] - v2 * u[1]) / d,
            a[1] + (u[0] * v2 - v[0] * u2) / d,
        ]
    })
}

pub fn on_segment(line: Line2, p: Pt2, tol: f64) -> bool {
    let (along, off) = (sub(line.end, line.start), sub(p, line.start));
    let first = length(line);
    first > 0.0
        && dot(off, along) >= -tol * first
        && dot(off, along) <= first * (first + tol)
        && cross(along, off).abs() <= tol * first
}

pub fn distance(point: Pt2, curve: Curve2) -> f64 {
    match curve {
        Curve2::Line(line) => {
            let along = sub(line.end, line.start);
            let length2 = dot(along, along);
            if length2 <= 0.0 {
                return dist(point, line.start);
            }
            let at = (dot(sub(point, line.start), along) / length2).clamp(0.0, 1.0);
            dist(point, Curve2::Line(line).at(at))
        }
        Curve2::Arc(arc) => {
            let within = arc.offset(point) <= arc.span();
            if within {
                (dist(point, arc.center) - arc.radius).abs()
            } else {
                dist(point, Curve2::Arc(arc).start()).min(dist(point, Curve2::Arc(arc).end()))
            }
        }
        Curve2::Ellipse(_) | Curve2::Spline(_) => (0..=32)
            .map(|i| dist(point, curve.at(to_f64(i) / 32.0)))
            .fold(f64::INFINITY, f64::min),
    }
}

pub fn reach(curve: &Curve2) -> f64 {
    dist(curve.start(), curve.end()).max(match curve {
        Curve2::Arc(arc) => arc.radius,
        Curve2::Ellipse(ellipse) => ellipse.major_radius.max(ellipse.minor_radius),
        Curve2::Spline(spline) => spline
            .points
            .iter()
            .map(|point| dot(*point, *point).sqrt())
            .fold(0.0, f64::max),
        Curve2::Line(_) => 0.0,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct Meeting {
    pub a: f64,
    pub b: f64,
    pub point: Pt2,
}

fn line_line(a: Line2, b: Line2, tol: f64) -> Vec<Meeting> {
    let (d1, d2) = (sub(a.end, a.start), sub(b.end, b.start));
    let denominator = cross(d1, d2);
    if denominator.abs() <= PARALLEL * length(a) * length(b) {
        return Vec::new();
    }
    let apart = sub(b.start, a.start);
    let ta = cross(apart, d2) / denominator;
    let tb = cross(apart, d1) / denominator;
    let reach_a = tol / length(a).max(f64::MIN_POSITIVE);
    let reach_b = tol / length(b).max(f64::MIN_POSITIVE);
    if (-reach_a..=1.0 + reach_a).contains(&ta) && (-reach_b..=1.0 + reach_b).contains(&tb) {
        let point = Curve2::Line(a).at(ta);
        vec![Meeting {
            a: ta.clamp(0.0, 1.0),
            b: tb.clamp(0.0, 1.0),
            point,
        }]
    } else {
        Vec::new()
    }
}

fn line_arc(line: Line2, arc: Arc2, tol: f64) -> Vec<Meeting> {
    let along = sub(line.end, line.start);
    let apart = sub(line.start, arc.center);
    let a = dot(along, along);
    let b = 2.0 * dot(apart, along);
    let c = dot(apart, apart) - arc.radius * arc.radius;
    let discriminant = b * b - 4.0 * a * c;
    let roots: Vec<f64> = if discriminant >= 0.0 {
        let root = discriminant.sqrt();
        vec![(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)]
    } else if discriminant >= -tol * a {
        vec![-b / (2.0 * a)]
    } else {
        Vec::new()
    };
    roots
        .into_iter()
        .filter(|t| *t >= -tol && *t <= 1.0 + tol)
        .filter_map(|t| {
            let point = Curve2::Line(line).at(t);
            arc.carries(point, tol).then(|| Meeting {
                a: t.clamp(0.0, 1.0),
                b: arc.parameter(point),
                point,
            })
        })
        .collect()
}

fn arc_arc(a: Arc2, b: Arc2, tol: f64) -> Vec<Meeting> {
    let apart = dist(a.center, b.center);
    if apart <= tol
        || apart > a.radius + b.radius + tol
        || apart < (a.radius - b.radius).abs() - tol
    {
        return Vec::new();
    }
    let along = (apart * apart + a.radius * a.radius - b.radius * b.radius) / (2.0 * apart);
    let height = (a.radius * a.radius - along * along).max(0.0).sqrt();
    let direction = scale(sub(b.center, a.center), 1.0 / apart);
    let foot = [
        a.center[0] + along * direction[0],
        a.center[1] + along * direction[1],
    ];
    [
        [
            foot[0] - height * direction[1],
            foot[1] + height * direction[0],
        ],
        [
            foot[0] + height * direction[1],
            foot[1] - height * direction[0],
        ],
    ]
    .into_iter()
    .filter(|point| a.carries(*point, tol) && b.carries(*point, tol))
    .map(|point| Meeting {
        a: a.parameter(point),
        b: b.parameter(point),
        point,
    })
    .collect()
}

fn sampled_meetings(a: &Curve2, b: &Curve2, tol: f64) -> Vec<Meeting> {
    const SAMPLE: usize = 96;
    let mut meetings = Vec::new();
    for i in 0..SAMPLE {
        let a0 = to_f64(i) / to_f64(SAMPLE);
        let a1 = to_f64(i.saturating_add(1)) / to_f64(SAMPLE);
        let (pa0, pa1) = (a.at(a0), a.at(a1));
        for j in 0..SAMPLE {
            let b0 = to_f64(j) / to_f64(SAMPLE);
            let b1 = to_f64(j.saturating_add(1)) / to_f64(SAMPLE);
            let (pb0, pb1) = (b.at(b0), b.at(b1));
            let line_a = Line2 {
                start: pa0,
                end: pa1,
            };
            let line_b = Line2 {
                start: pb0,
                end: pb1,
            };
            for meeting in line_line(line_a, line_b, tol) {
                let mut ta = a0 + meeting.a * (a1 - a0);
                let mut tb = b0 + meeting.b * (b1 - b0);
                for _ in 0..12 {
                    let f = sub(a.at(ta), b.at(tb));
                    if dot(f, f).sqrt() <= tol * 0.01 {
                        break;
                    }
                    let da = a.derivative(ta);
                    let db = b.derivative(tb);
                    let j00 = dot(da, da);
                    let j01 = -dot(da, db);
                    let j11 = dot(db, db);
                    let r0 = dot(da, f);
                    let r1 = -dot(db, f);
                    let determinant = j00 * j11 - j01 * j01;
                    if determinant.abs() <= PARALLEL * (j00 * j11).max(f64::MIN_POSITIVE) {
                        break;
                    }
                    let step_a = (r0 * j11 - r1 * j01) / determinant;
                    let step_b = (r1 * j00 - r0 * j01) / determinant;
                    ta = (ta - step_a).clamp(a0, a1);
                    tb = (tb - step_b).clamp(b0, b1);
                }
                let point = a.at(ta);
                if dist(point, b.at(tb)) <= tol * 4.0 {
                    meetings.push(Meeting {
                        a: ta,
                        b: tb,
                        point,
                    });
                }
            }
        }
    }
    meetings
}

pub fn meetings(a: &Curve2, b: &Curve2, tol: f64) -> Vec<Meeting> {
    let mut found = match (a, b) {
        (Curve2::Line(a), Curve2::Line(b)) => line_line(*a, *b, tol),
        (Curve2::Line(line), Curve2::Arc(arc)) => line_arc(*line, *arc, tol),
        (Curve2::Arc(arc), Curve2::Line(line)) => line_arc(*line, *arc, tol)
            .into_iter()
            .map(|meeting| Meeting {
                a: meeting.b,
                b: meeting.a,
                point: meeting.point,
            })
            .collect(),
        (Curve2::Arc(a), Curve2::Arc(b)) => arc_arc(*a, *b, tol),
        _ => sampled_meetings(a, b, tol),
    };
    found.sort_by(|a, b| {
        a.a.partial_cmp(&b.a)
            .unwrap_or(Ordering::Equal)
            .then_with(|| a.b.partial_cmp(&b.b).unwrap_or(Ordering::Equal))
    });
    found.dedup_by(|a, b| dist(a.point, b.point) <= tol);
    found
}

pub fn quantized(point: Pt2, tol: f64) -> (i64, i64) {
    let quantum = tol.max(f64::MIN_POSITIVE);
    (
        trunc_i64((point[0] / quantum).round()),
        trunc_i64((point[1] / quantum).round()),
    )
}
