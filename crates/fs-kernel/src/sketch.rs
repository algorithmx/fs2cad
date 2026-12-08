//! Sketches: what is drawn on a plane, and the regions it encloses.
//!
//! A [`Sketch`] is what `@newSketch` hands the standard library and what
//! `skLineSegment`, `skCircle` and `skArc` draw on. It holds its curves the
//! way they were given, in the plane's coordinates. There is no constraint
//! solver: a curve is where it was put (ADR-006). `@skConstraint` keeps each
//! constraint, for the check `M1.3` adds.
//!
//! `@skSolve` finds the regions the curves enclose and puts each into the
//! context as a planar sheet body, which is what `qSketchRegion` finds and
//! `opExtrude` sweeps:
//!
//! * The curves are joined at shared endpoints, end to end, into closed
//!   *rings*. A whole circle is a ring by itself.
//! * How deep each ring sits inside the others is counted by winding number.
//!   A ring at even depth is the outside of a region, and the rings directly
//!   inside it are its holes.
//! * Each region becomes one body, bounded by its rings as [`smlib`] takes
//!   them: the outside counterclockwise seen from the sketch plane's normal,
//!   the holes clockwise. SMLib takes a planar face's normal from the way its
//!   boundary runs.
//!
//! The bodies are made under `sketch id + "imprint"`, the operation the
//! standard library asks for (`qCreatedBy(id + "imprint")`).
//!
//! Curves that cross, or meet away from their endpoints, would have to be
//! split first; that arrangement is `M1.3`. Such a sketch is an
//! `Unimplemented` error here, never a wrong region. So is a sketch with
//! curves that bound no region, or construction curves: in Onshape those
//! become wire bodies, which the shim cannot make yet.
//!
//! [`smlib`]: smlib

use std::any::Any;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::rc::{Rc, Weak};

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::{map_insert, Map, NativeValue, Value};
use fs_interp::{Error, EvalResult};
use smlib::{CurveInput, SmBrep};

use crate::context::{BodyId, BodyOptions, CadContext, NewBody, PlaneFrame, Region, SketchOrigin};
use crate::length_m;
use crate::naming::{id_of, Id};
use crate::num::trunc_i64;
use crate::plane_frame;

type Pt2 = [f64; 2];

/// The operation `@skSolve` makes a sketch's regions under. The standard
/// library asks for them by it: `qCreatedBy(sketchId + "imprint")`.
pub const IMPRINT: &str = "imprint";

/// Below this distance, relative to how far the curves reach from the plane's
/// origin, two endpoints are one point.
const JOIN: f64 = 1e-9;

/// Below this sine of the angle between two directions, they are parallel.
const PARALLEL: f64 = 1e-12;

/// A straight curve of a sketch, in the plane's coordinates (metres).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line2 {
    pub start: Pt2,
    pub end: Pt2,
}

/// A circular curve of a sketch, in the plane's coordinates (metres):
/// counterclockwise about `center`, from `start` to `end` in radians, with
/// `end` the further angle. A whole circle runs from 0 to 2π.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Arc2 {
    pub center: Pt2,
    pub radius: f64,
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Curve2 {
    Line(Line2),
    Arc(Arc2),
}

impl Arc2 {
    /// The circle through three points, as the arc from `start` through `mid`
    /// to `end`. `None` when the points are nearly on one line, or `start`
    /// and `end` are the same point.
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
        // The arc leaves `start` the way that reaches `mid` first.
        let arc = if wrap(m - a) <= onward {
            Arc2 {
                center,
                radius,
                start: a,
                end: a + onward,
            }
        } else {
            Arc2 {
                center,
                radius,
                start: e,
                end: e + back,
            }
        };
        (arc.span() > 0.0).then_some(arc)
    }

    /// Whether the arc is a whole circle.
    pub fn is_circle(self) -> bool {
        self.end - self.start >= TAU - 1e-12
    }

    /// How far the arc reaches, in radians.
    pub fn span(self) -> f64 {
        if self.is_circle() {
            TAU
        } else {
            wrap(self.end - self.start)
        }
    }

    pub fn start(self) -> Pt2 {
        self.at_angle(self.start)
    }

    pub fn end(self) -> Pt2 {
        self.at_angle(self.end)
    }

    fn at_angle(self, at: f64) -> Pt2 {
        [
            self.center[0] + self.radius * at.cos(),
            self.center[1] + self.radius * at.sin(),
        ]
    }

    /// Whether `point` lies on the arc, within `tol`.
    pub fn carries(self, point: Pt2, tol: f64) -> bool {
        if (dist(point, self.center) - self.radius).abs() > tol {
            return false;
        }
        wrap(angle(sub(point, self.center)) - self.start) <= self.span() + tol / self.radius
    }

    /// Whether `point` is within `tol` of one of the arc's endpoints.
    fn ends_at(self, point: Pt2, tol: f64) -> bool {
        dist(self.start(), point) <= tol || dist(self.end(), point) <= tol
    }

    /// How far the arc turns around `point`, which is not on it.
    fn turn(self, point: Pt2) -> f64 {
        let radial = dist(point, self.center);
        if self.is_circle() {
            return if radial < self.radius { TAU } else { 0.0 };
        }
        // At the centre every direction is as good as any other: the arc
        // turns by its own angle.
        if radial <= 0.0 {
            return self.end - self.start;
        }
        let (from, to) = (
            angle(sub(self.start(), point)),
            angle(sub(self.end(), point)),
        );
        // Seen from inside the circle an arc only turns one way, counted from
        // 0; from outside it turns the short way, counted from -π.
        if radial < self.radius {
            wrap(to - from)
        } else {
            wrap_pi(to - from)
        }
    }

    /// Twice the area the arc adds to a ring's signed area, run forwards.
    fn area_term(self) -> f64 {
        cross(self.start(), self.end()) + self.radius * self.radius * (self.end - self.start)
    }
}

impl Curve2 {
    pub fn start(self) -> Pt2 {
        match self {
            Curve2::Line(line) => line.start,
            Curve2::Arc(arc) => arc.start(),
        }
    }

    pub fn end(self) -> Pt2 {
        match self {
            Curve2::Line(line) => line.end,
            Curve2::Arc(arc) => arc.end(),
        }
    }

    pub fn is_circle(self) -> bool {
        match self {
            Curve2::Line(_) => false,
            Curve2::Arc(arc) => arc.is_circle(),
        }
    }

    /// The same curve run the other way.
    pub fn reversed(self) -> Self {
        match self {
            Curve2::Line(line) => Curve2::Line(Line2 {
                start: line.end,
                end: line.start,
            }),
            // Backwards round an arc is forwards from where it ended, on to
            // where it began.
            Curve2::Arc(arc) => Curve2::Arc(if arc.is_circle() {
                arc
            } else {
                Arc2 {
                    center: arc.center,
                    radius: arc.radius,
                    start: arc.end,
                    end: arc.start + TAU,
                }
            }),
        }
    }

    /// The point at `at` along the curve, from 0 to 1.
    pub fn at(self, at: f64) -> Pt2 {
        match self {
            Curve2::Line(line) => [
                line.start[0] + at * (line.end[0] - line.start[0]),
                line.start[1] + at * (line.end[1] - line.start[1]),
            ],
            Curve2::Arc(arc) => arc.at_angle(arc.start + at * (arc.end - arc.start)),
        }
    }

    /// The unit vector the curve runs along at `at`.
    pub fn tangent(self, at: f64) -> Pt2 {
        match self {
            Curve2::Line(line) => unit(sub(line.end, line.start)),
            Curve2::Arc(arc) => {
                let angle = arc.start + at * (arc.end - arc.start);
                [-angle.sin(), angle.cos()]
            }
        }
    }

    /// Whether `point` is within `tol` of one of the curve's endpoints.
    pub fn ends_at(self, point: Pt2, tol: f64) -> bool {
        dist(self.start(), point) <= tol || dist(self.end(), point) <= tol
    }

    /// Whether `point` lies on the curve, within `tol`.
    pub fn carries(self, point: Pt2, tol: f64) -> bool {
        match self {
            Curve2::Line(line) => on_segment(line, point, tol),
            Curve2::Arc(arc) => arc.carries(point, tol),
        }
    }

    /// Twice the area the curve adds to a ring's signed area.
    fn area_term(self) -> f64 {
        match self {
            Curve2::Line(line) => cross(line.start, line.end),
            Curve2::Arc(arc) => arc.area_term(),
        }
    }

    /// The angle the curve winds around `point` from its start to its end,
    /// counted the way the curve runs. `None` when `point` is on the curve,
    /// where a winding number is not defined.
    fn turn(self, point: Pt2, tol: f64) -> Option<f64> {
        if self.carries(point, tol) {
            return None;
        }
        match self {
            Curve2::Line(line) => {
                let (u, v) = (sub(line.start, point), sub(line.end, point));
                Some(cross(u, v).atan2(dot(u, v)))
            }
            Curve2::Arc(arc) => Some(arc.turn(point)),
        }
    }

    /// The curve on a plane of space, as [`smlib`] takes it.
    pub fn on_plane(self, plane: &PlaneFrame) -> CurveInput {
        let (y_axis, origin) = (plane.y_axis(), plane.origin);
        let place = |p: Pt2| {
            [
                origin[0] + p[0] * plane.x_axis[0] + p[1] * y_axis[0],
                origin[1] + p[0] * plane.x_axis[1] + p[1] * y_axis[1],
                origin[2] + p[0] * plane.x_axis[2] + p[1] * y_axis[2],
            ]
        };
        match self {
            Curve2::Line(line) => CurveInput::Line {
                start: place(line.start),
                end: place(line.end),
            },
            Curve2::Arc(arc) => CurveInput::CircleArc {
                center: place(arc.center),
                x_axis: plane.x_axis,
                y_axis,
                radius: arc.radius,
                start_deg: arc.start.to_degrees(),
                end_deg: arc.end.to_degrees(),
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Plane geometry
// ---------------------------------------------------------------------------

fn sub(a: Pt2, b: Pt2) -> Pt2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: Pt2, b: Pt2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross(a: Pt2, b: Pt2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn dist(a: Pt2, b: Pt2) -> f64 {
    dot(sub(a, b), sub(a, b)).sqrt()
}

fn unit(v: Pt2) -> Pt2 {
    let length = dot(v, v).sqrt();
    [v[0] / length, v[1] / length]
}

fn angle(v: Pt2) -> f64 {
    v[1].atan2(v[0])
}

/// An angle in radians, into `[0, 2π)`.
fn wrap(angle: f64) -> f64 {
    angle - TAU * (angle / TAU).floor()
}

/// An angle in radians, into `[-π, π]`.
fn wrap_pi(angle: f64) -> f64 {
    angle - TAU * (angle / TAU).round()
}

/// The centre of the circle through three points. `None` when they are
/// nearly on one line, or two of them are the same point.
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

/// The length of a line, which the sketch makes sure is not zero.
fn length(line: Line2) -> f64 {
    dist(line.start, line.end)
}

/// Whether `p` lies on the segment `line`, within `tol`.
fn on_segment(line: Line2, p: Pt2, tol: f64) -> bool {
    let (along, off) = (sub(line.end, line.start), sub(p, line.start));
    let first = length(line);
    first > 0.0
        && dot(off, along) >= -tol * first
        && dot(off, along) <= first * (first + tol)
        && cross(along, off).abs() <= tol * first
}

/// Where two curves meet, within `tol`.
#[derive(Debug, PartialEq)]
enum Crossing {
    Points(Vec<Pt2>),
    /// They run along each other.
    Overlap,
}

fn line_line(a: Line2, b: Line2, tol: f64) -> Crossing {
    let (d1, d2) = (sub(a.end, a.start), sub(b.end, b.start));
    let (first, second) = (length(a), length(b));
    if first <= 0.0 || second <= 0.0 {
        return Crossing::Points(Vec::new());
    }
    let apart = sub(b.start, a.start);
    let denominator = cross(d1, d2);
    if denominator.abs() > PARALLEL * first * second {
        // How far along each line the crossing is, in metres.
        let (t, u) = (
            cross(apart, d2) / denominator * first,
            cross(apart, d1) / denominator * second,
        );
        return if t < -tol || t > first + tol || u < -tol || u > second + tol {
            Crossing::Points(Vec::new())
        } else {
            Crossing::Points(vec![[
                a.start[0] + t / first * d1[0],
                a.start[1] + t / first * d1[1],
            ]])
        };
    }
    // Parallel. They are on one line only if `b` starts on `a`'s.
    if cross(d1, apart).abs() > tol * first {
        return Crossing::Points(Vec::new());
    }
    // How far along `a` the ends of `b` are, in metres from `a`'s start.
    let along = |point: Pt2| dot(sub(point, a.start), d1) / first;
    let (r, s) = (along(b.start), along(b.end));
    let (low, high) = if r <= s { (r, s) } else { (s, r) };
    if low < first - tol && high > tol {
        // Side by side for more than a point.
        Crossing::Overlap
    } else if high < -tol || low > first + tol {
        Crossing::Points(Vec::new())
    } else if high <= tol {
        Crossing::Points(vec![a.start])
    } else {
        Crossing::Points(vec![a.end])
    }
}

fn line_arc(line: Line2, arc: Arc2, tol: f64) -> Crossing {
    let along = sub(line.end, line.start);
    let apart = sub(line.start, arc.center);
    let a = dot(along, along);
    let (b, c) = (
        2.0 * dot(apart, along),
        dot(apart, apart) - arc.radius * arc.radius,
    );
    let first = length(line);
    if first <= 0.0 {
        return Crossing::Points(Vec::new());
    }
    let reach = tol / first;
    let at = |t: f64| [line.start[0] + t * along[0], line.start[1] + t * along[1]];
    let discriminant = b * b - 4.0 * a * c;
    let roots: Vec<f64> = if discriminant >= 0.0 {
        let root = discriminant.sqrt();
        vec![(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)]
    } else {
        // Near tangent: the closest the line comes to the circle.
        let closest = -b / (2.0 * a);
        if dist(at(closest), arc.center) <= arc.radius + tol {
            vec![closest]
        } else {
            Vec::new()
        }
    };
    Crossing::Points(
        roots
            .into_iter()
            .filter(|t| *t >= -reach && *t <= 1.0 + reach)
            .map(at)
            .filter(|point| arc.carries(*point, tol))
            .collect(),
    )
}

fn arc_arc(a: Arc2, b: Arc2, tol: f64) -> Crossing {
    let apart = dist(a.center, b.center);
    if apart <= tol && (a.radius - b.radius).abs() <= tol {
        return same_circle(a, b, tol);
    }
    if apart <= 0.0
        || apart > a.radius + b.radius + tol
        || apart < (a.radius - b.radius).abs() - tol
    {
        return Crossing::Points(Vec::new());
    }
    // Along the line of the centres, from `a`'s: where the chord between the
    // meeting points cuts it.
    let along = (apart * apart + a.radius * a.radius - b.radius * b.radius) / (2.0 * apart);
    let height = (a.radius * a.radius - along * along).max(0.0).sqrt();
    let direction = [
        (b.center[0] - a.center[0]) / apart,
        (b.center[1] - a.center[1]) / apart,
    ];
    let foot = [
        a.center[0] + along * direction[0],
        a.center[1] + along * direction[1],
    ];
    let meetings = [
        [
            foot[0] - height * direction[1],
            foot[1] + height * direction[0],
        ],
        [
            foot[0] + height * direction[1],
            foot[1] - height * direction[0],
        ],
    ];
    Crossing::Points(
        meetings
            .into_iter()
            .filter(|point| a.carries(*point, tol) && b.carries(*point, tol))
            .collect(),
    )
}

/// Two arcs of one circle: where they run along each other, or the point they
/// share. Two half circles that make a whole one meet at a point only.
fn same_circle(a: Arc2, b: Arc2, tol: f64) -> Crossing {
    let inside = |arc: Arc2, at: f64| wrap(at - arc.start) < arc.span();
    let mut ends = [wrap(a.start), wrap(a.end), wrap(b.start), wrap(b.end)];
    ends.sort_by(|x, y| x.partial_cmp(y).unwrap_or(Ordering::Equal));
    // How much of the circle both cover: summed between their four ends,
    // wherever a stretch lies in both.
    let mut both = 0.0;
    for (from, to) in ends.iter().zip(ends.iter().cycle().skip(1)) {
        let to = if to > from { *to } else { *to + TAU };
        let middle = 0.5 * (from + to);
        if inside(a, middle) && inside(b, middle) {
            both += to - from;
        }
    }
    if both > tol / a.radius {
        return Crossing::Overlap;
    }
    Crossing::Points(
        [a.start(), a.end()]
            .into_iter()
            .filter(|point| b.ends_at(*point, tol))
            .collect(),
    )
}

/// Where two curves meet.
fn meet(a: Curve2, b: Curve2, tol: f64) -> Crossing {
    match (a, b) {
        (Curve2::Line(a), Curve2::Line(b)) => line_line(a, b, tol),
        (Curve2::Line(line), Curve2::Arc(arc)) | (Curve2::Arc(arc), Curve2::Line(line)) => {
            line_arc(line, arc, tol)
        }
        (Curve2::Arc(a), Curve2::Arc(b)) => arc_arc(a, b, tol),
    }
}

// ---------------------------------------------------------------------------
// From curves to regions
// ---------------------------------------------------------------------------

/// Why the curves of a sketch cannot be made into regions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Unsupported {
    /// Two curves run along each other, cross, or meet away from where they
    /// end.
    Crossing,
    /// A chain of curves does not close: it bounds no region.
    Open,
    /// More than two curves end at one point.
    Junction,
    /// A ring too thin to find a point inside it.
    Degenerate,
    /// Two curves end at one point along one tangent and double back along
    /// it: the boundary turns no corner there, so it bounds nothing.
    Cusp,
}

impl Unsupported {
    fn message(self) -> &'static str {
        match self {
            Unsupported::Crossing => {
                "a sketch whose curves cross, run along each other, or meet away from their \
                endpoints: the curves would have to be split before they bound regions, which \
                is not built yet"
            }
            Unsupported::Open => {
                "a sketch with curves that bound no region: when it is solved they become wire \
                bodies, which are not built yet"
            }
            Unsupported::Junction => {
                "a sketch where more than two curves end at one point: which of them form a \
                loop is not told apart yet"
            }
            Unsupported::Degenerate => "a sketch loop too thin to find a point inside it",
            Unsupported::Cusp => {
                "a sketch whose boundary doubles back along itself where two curves meet: \
                the corner there has no angle, which is not built yet"
            }
        }
    }
}

fn run(curve: Curve2, backwards: bool) -> Curve2 {
    if backwards {
        curve.reversed()
    } else {
        curve
    }
}

/// One closed ring of a sketch: its curves in the order they run head to
/// tail, each with whether it runs backwards.
#[derive(Debug, Clone, PartialEq)]
struct Loop {
    curves: Vec<(usize, bool)>,
}

impl Loop {
    /// The area the ring encloses, counted positive counterclockwise.
    fn signed_area(&self, curves: &[Curve2]) -> f64 {
        self.curves
            .iter()
            .map(|&(i, backwards)| {
                curves
                    .get(i)
                    .copied()
                    .map_or(0.0, |curve| run(curve, backwards).area_term())
            })
            .sum::<f64>()
            / 2.0
    }

    /// The same ring run the other way round.
    fn reverse(&mut self) {
        self.curves.reverse();
        for (_, backwards) in &mut self.curves {
            *backwards = !*backwards;
        }
    }
}

/// A region of a sketch: its outside ring, its holes, and how many regions
/// enclose it.
#[derive(Debug, Clone, PartialEq)]
pub struct Region2 {
    pub outside: usize,
    pub holes: Vec<usize>,
    pub depth: usize,
}

/// How far `point` is from a curve.
fn distance(point: Pt2, curve: Curve2) -> f64 {
    match curve {
        Curve2::Line(line) => {
            let along = sub(line.end, line.start);
            let length = dot(along, along);
            if length <= 0.0 {
                return dist(point, line.start);
            }
            // The nearest point of the line, held to the segment.
            let at = (dot(sub(point, line.start), along) / length).clamp(0.0, 1.0);
            dist(point, curve.at(at))
        }
        Curve2::Arc(arc) => {
            let within = wrap(angle(sub(point, arc.center)) - arc.start) <= arc.span();
            if within {
                (dist(point, arc.center) - arc.radius).abs()
            } else {
                dist(point, arc.start()).min(dist(point, arc.end()))
            }
        }
    }
}

/// The scale of a curve: how far it reaches.
fn reach(curve: Curve2) -> f64 {
    dist(curve.start(), curve.end()).max(match curve {
        Curve2::Arc(arc) => arc.radius,
        Curve2::Line(_) => 0.0,
    })
}

/// How close two endpoints are taken to be one point: relative to how far the
/// curves reach from the plane's origin.
fn tolerance(curves: &[Curve2]) -> f64 {
    curves
        .iter()
        .flat_map(|curve| [curve.start(), curve.end()])
        .map(|point| point.iter().map(|c| c.abs()).fold(0.0, f64::max))
        .fold(0.0, f64::max)
        * JOIN
}

/// The point an end of a curve is at. The flag tells the two ends apart.
fn end_point(curves: &[Curve2], end: (usize, bool)) -> Pt2 {
    curves.get(end.0).map_or([f64::NAN; 2], |curve| {
        if end.1 {
            curve.start()
        } else {
            curve.end()
        }
    })
}

fn mark(seen: &mut [bool], at: usize) {
    if let Some(entry) = seen.get_mut(at) {
        *entry = true;
    }
}

/// The curve that carries on from `end`, and whether it runs backwards.
fn continuation(
    groups: &[Vec<(usize, bool)>],
    end: (usize, bool),
) -> Result<(usize, bool), Unsupported> {
    let group = groups
        .iter()
        .find(|group| group.contains(&end))
        .ok_or(Unsupported::Open)?;
    // Where more than two curves end at one point, which two carry each on
    // is not told by where they are.
    if group.len() > 2 {
        return Err(Unsupported::Junction);
    }
    let (next, starts) = group
        .iter()
        .copied()
        .find(|other| *other != end)
        .ok_or(Unsupported::Open)?;
    Ok((next, !starts))
}

/// The rings the curves form: closed chains, each curve in one of them.
fn rings(curves: &[Curve2], tol: f64) -> Result<Vec<Loop>, Unsupported> {
    // Each end of a curve, in the group of the ends that share a point.
    let mut groups: Vec<Vec<(usize, bool)>> = Vec::new();
    for (i, _) in curves.iter().enumerate() {
        for is_start in [true, false] {
            let point = end_point(curves, (i, is_start));
            let group = groups.iter_mut().find(|group| {
                group
                    .iter()
                    .any(|end| dist(end_point(curves, *end), point) <= tol)
            });
            match group {
                Some(group) => group.push((i, is_start)),
                None => groups.push(vec![(i, is_start)]),
            }
        }
    }
    let mut seen = vec![false; curves.len()];
    let mut rings = Vec::new();
    for first in 0..curves.len() {
        if seen.get(first).copied().unwrap_or(true) {
            continue;
        }
        let Some(curve) = curves.get(first).copied() else {
            continue;
        };
        mark(&mut seen, first);
        if curve.is_circle() {
            rings.push(Loop {
                curves: vec![(first, false)],
            });
            continue;
        }
        let mut ring = Loop {
            curves: vec![(first, false)],
        };
        loop {
            let (last, backwards) = ring.curves.last().copied().ok_or(Unsupported::Open)?;
            // Where the curve leaves off: its end as it runs, its start when
            // it runs backwards.
            let (next, backwards) = continuation(&groups, (last, backwards))?;
            if next == first {
                break;
            }
            if seen.get(next).copied().unwrap_or(true) {
                return Err(Unsupported::Junction);
            }
            mark(&mut seen, next);
            ring.curves.push((next, backwards));
        }
        rings.push(ring);
    }
    Ok(rings)
}

/// How many times a ring winds around `point`: 1 for a ring lying around it.
/// `None` when `point` is on the ring, or there is no ring.
fn winding(ring: Option<&Loop>, curves: &[Curve2], point: Pt2, tol: f64) -> Option<i64> {
    let turns = ring?
        .curves
        .iter()
        .map(|&(i, backwards)| {
            curves
                .get(i)
                .copied()
                .and_then(|curve| run(curve, backwards).turn(point, tol))
        })
        .collect::<Option<Vec<_>>>()?;
    Some(trunc_i64((turns.iter().sum::<f64>() / TAU).round()))
}

/// A point inside `ring`, off every curve: the ring's own point, standing
/// for it in what lies around what.
///
/// It is close to the ring's own boundary, halfway from the middle of its
/// longest curve to the nearest other curve, on the left of the way the ring
/// goes there. A ring runs counterclockwise, so that is its inside. Being
/// close to the boundary keeps the point out of any ring nested inside this
/// one, which would otherwise pass for lying around it.
fn interior_point(ring: &Loop, curves: &[Curve2], tol: f64) -> Result<Pt2, Unsupported> {
    let longest = ring.curves.iter().copied().filter_map(|(i, backwards)| {
        curves.get(i).copied().map(|curve| {
            let curve = run(curve, backwards);
            (i, curve, reach(curve))
        })
    });
    let Some((own, curve, reach)) =
        longest.max_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(Ordering::Equal))
    else {
        return Err(Unsupported::Degenerate);
    };
    let (at, tangent) = (curve.at(0.5), curve.tangent(0.5));
    let left = [-tangent[1], tangent[0]];
    let inside = |point: Pt2| {
        curves.iter().all(|other| !other.carries(point, tol))
            && winding(Some(ring), curves, point, tol) == Some(1)
    };
    // Halfway to the nearest other curve, and never further than the curve
    // reaches.
    let clearance = curves
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != own)
        .map(|(_, other)| distance(at, *other))
        .fold(f64::INFINITY, f64::min)
        .min(reach);
    let halfway = [
        at[0] + 0.5 * clearance * left[0],
        at[1] + 0.5 * clearance * left[1],
    ];
    if inside(halfway) {
        return Ok(halfway);
    }
    // Or else ever closer to the curve, until the point is inside the ring
    // and clear of every curve: the last such point is the one.
    let mut step = reach;
    let mut found = None;
    for _ in 0..40 {
        let point = [at[0] + step * left[0], at[1] + step * left[1]];
        if inside(point) {
            found = Some(point);
        }
        step *= 0.1;
    }
    found.ok_or(Unsupported::Degenerate)
}

/// The way a curve runs into its own body from the `point` it ends at: its
/// tangent at its start, the reverse of its tangent at its end. `None` where
/// `point` is no endpoint of the curve.
fn into(curve: Curve2, point: Pt2, tol: f64) -> Option<Pt2> {
    if dist(curve.start(), point) <= tol {
        Some(curve.tangent(0.0))
    } else if dist(curve.end(), point) <= tol {
        let tangent = curve.tangent(1.0);
        Some([-tangent[0], -tangent[1]])
    } else {
        None
    }
}

/// The rings the curves form, and the regions they enclose. Every ring is
/// counterclockwise, so that its inside is on the left of the way it goes.
fn regions(curves: &[Curve2], tol: f64) -> Result<(Vec<Loop>, Vec<Region2>), Unsupported> {
    // Curves may only meet where two of them end: where one leaves off and
    // the next begins. Anywhere else they would have to be split first.
    for (i, a) in curves.iter().enumerate() {
        for b in curves.iter().skip(i.saturating_add(1)) {
            match meet(*a, *b, tol) {
                Crossing::Overlap => return Err(Unsupported::Crossing),
                // Two whole circles may touch at a point: neither has an end
                // to meet at, and neither has to be cut.
                Crossing::Points(_) if a.is_circle() && b.is_circle() => {}
                Crossing::Points(points) => {
                    if points
                        .iter()
                        .any(|point| !a.ends_at(*point, tol) || !b.ends_at(*point, tol))
                    {
                        return Err(Unsupported::Crossing);
                    }
                    // Both curves end where they meet. Leaving the point along
                    // one tangent, they continue into each other, as a slot's
                    // line and arc do. Doubling back along it, the boundary
                    // turns no corner there: the region it bounds is a sliver
                    // through a point, and no region at all.
                    for point in &points {
                        let (Some(u), Some(v)) = (into(*a, *point, tol), into(*b, *point, tol))
                        else {
                            continue;
                        };
                        if dot(u, v) > 0.0 && cross(u, v).abs() <= PARALLEL {
                            return Err(Unsupported::Cusp);
                        }
                    }
                }
            }
        }
    }
    let mut rings = rings(curves, tol)?;
    for ring in &mut rings {
        if ring.signed_area(curves) < 0.0 {
            ring.reverse();
        }
    }
    let inside: Vec<Pt2> = rings
        .iter()
        .map(|ring| interior_point(ring, curves, tol))
        .collect::<Result<_, _>>()?;
    // How many rings lie around each one.
    let mut depth = vec![0usize; rings.len()];
    for (inner, point) in inside.iter().enumerate() {
        for outer in 0..rings.len() {
            if outer != inner && winding(rings.get(outer), curves, *point, tol) == Some(1) {
                if let Some(depth) = depth.get_mut(inner) {
                    *depth = depth.saturating_add(1);
                }
            }
        }
    }
    // A ring at even depth is the outside of a region. The rings right inside
    // it are its holes, and the regions around it count one deeper each.
    let mut regions = Vec::new();
    for (outside, own_depth) in depth.iter().copied().enumerate() {
        let point = inside
            .get(outside)
            .copied()
            .ok_or(Unsupported::Degenerate)?;
        let ring = rings.get(outside);
        let mut holes = Vec::new();
        let mut enclosing = 0usize;
        for (other, other_depth) in depth.iter().copied().enumerate() {
            if other == outside {
                continue;
            }
            let other_point = inside.get(other).copied().ok_or(Unsupported::Degenerate)?;
            let in_this = winding(ring, curves, other_point, tol) == Some(1);
            let around_this = winding(rings.get(other), curves, point, tol) == Some(1);
            if in_this && other_depth == own_depth.saturating_add(1) {
                holes.push(other);
            }
            if around_this && (other_depth & 1) == 0 {
                enclosing = enclosing.saturating_add(1);
            }
        }
        if (own_depth & 1) == 0 {
            regions.push(Region2 {
                outside,
                holes,
                depth: enclosing,
            });
        }
    }
    Ok((rings, regions))
}

/// A ring on a plane of space, as [`smlib`] takes a face's boundary: as it
/// runs, or run backwards, as the holes of a region are.
fn on_plane(
    ring: &Loop,
    curves: &[Curve2],
    plane: &PlaneFrame,
    backwards: bool,
) -> Option<Vec<CurveInput>> {
    let steps: Vec<(Curve2, bool)> = ring
        .curves
        .iter()
        .map(|&(i, backwards)| curves.get(i).copied().map(|curve| (curve, backwards)))
        .collect::<Option<_>>()?;
    // Run backwards, a ring is walked from the other end, each curve turned
    // round.
    let ordered: Vec<Curve2> = if backwards {
        steps
            .into_iter()
            .rev()
            .map(|(curve, backwards)| run(curve, !backwards))
            .collect()
    } else {
        steps
            .into_iter()
            .map(|(curve, backwards)| run(curve, backwards))
            .collect()
    };
    Some(
        ordered
            .into_iter()
            .map(|curve| curve.on_plane(plane))
            .collect(),
    )
}

/// The operation a sketch's solve makes its regions under.
fn imprint(id: &Id) -> Id {
    let mut id = id.clone();
    id.push(IMPRINT.to_string());
    id
}

// ---------------------------------------------------------------------------
// The sketch
// ---------------------------------------------------------------------------

/// A sketch the standard library is drawing on: what `@newSketch` made.
#[derive(Debug)]
pub struct Sketch {
    context: Weak<CadContext>,
    state: RefCell<SketchState>,
}

/// What a sketch holds.
#[derive(Debug, Clone)]
pub struct SketchState {
    /// The sketch's id, as `@newSketch` was given it.
    pub id: Id,
    /// The plane it is drawn on.
    pub plane: PlaneFrame,
    /// Its curves by id, in the order they were drawn.
    pub curves: Vec<(String, Curve2)>,
    /// Its constraints by id, as the standard library gave them.
    pub constraints: Vec<(String, Value)>,
    /// How many of its curves are construction geometry.
    pub construction: usize,
    /// Whether `@skSolve` has put its regions into the context.
    pub solved: bool,
}

impl NativeValue for Sketch {
    fn type_name(&self) -> &str {
        "Sketch"
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl SketchState {
    /// An error if the sketch has been solved, and can no longer be drawn on.
    fn open(&self) -> EvalResult<()> {
        if self.solved {
            Err(Error::runtime(
                "the sketch has been solved: it cannot be drawn on any more",
            ))
        } else {
            Ok(())
        }
    }
}

impl Sketch {
    /// A sketch on `plane`. It reaches `context` through the handle a context
    /// behind an `Rc` keeps of itself ([`CadContext::share`]).
    pub fn new(context: Rc<CadContext>, id: Id, plane: PlaneFrame) -> Self {
        Sketch {
            context: Rc::downgrade(&context),
            state: RefCell::new(SketchState {
                id,
                plane,
                curves: Vec::new(),
                constraints: Vec::new(),
                construction: 0,
                solved: false,
            }),
        }
    }

    /// Whether `value` is a sketch.
    pub fn is(value: &Value) -> bool {
        value.as_native::<Sketch>().is_some()
    }

    /// What the sketch holds.
    pub fn state(&self) -> SketchState {
        self.state.borrow().clone()
    }

    /// Draw `curve` on the sketch, under `id`.
    pub fn add(&self, id: String, curve: Curve2, construction: bool) -> EvalResult<()> {
        let mut state = self.state.borrow_mut();
        state.open()?;
        if state.curves.iter().any(|(known, _)| *known == id) {
            return Err(Error::runtime(format!(
                "the sketch already has a curve `{id}`"
            )));
        }
        if construction {
            state.construction = state.construction.saturating_add(1);
        }
        state.curves.push((id, curve));
        Ok(())
    }

    /// Note a constraint the standard library put on the sketch, under `id`.
    /// It is kept, not solved: the curves are where they were put.
    pub fn add_constraint(&self, id: String, constraint: Value) -> EvalResult<()> {
        let mut state = self.state.borrow_mut();
        state.open()?;
        match state.constraints.iter_mut().find(|(known, _)| *known == id) {
            Some(known) => known.1 = constraint,
            None => state.constraints.push((id, constraint)),
        }
        Ok(())
    }

    /// Put the regions the sketch encloses into the context, as planar sheet
    /// bodies under `id + "imprint"`. All of them or none.
    pub fn solve(&self) -> EvalResult<Vec<BodyId>> {
        let context = self
            .context
            .upgrade()
            .ok_or_else(|| Error::runtime("the sketch's context is gone"))?;
        let state = self.state.borrow();
        if state.solved {
            return Err(Error::runtime("the sketch has been solved already"));
        }
        if state.construction > 0 {
            return Err(Error::unimplemented(
                "sketch construction curves: when a sketch is solved they become wire bodies, \
                which are not built yet",
            ));
        }
        let curves: Vec<Curve2> = state.curves.iter().map(|(_, curve)| *curve).collect();
        let (rings, regions) = regions(&curves, tolerance(&curves))
            .map_err(|why| Error::unimplemented(why.message()))?;
        let (id, plane) = (state.id.clone(), state.plane);
        drop(state);
        let mut bodies = Vec::new();
        for region in &regions {
            // The outside as it runs, counterclockwise; the holes backwards.
            let boundary: Option<Vec<Vec<CurveInput>>> = std::iter::once(region.outside)
                .chain(region.holes.iter().copied())
                .enumerate()
                .map(|(at, ring)| {
                    rings
                        .get(ring)
                        .and_then(|ring| on_plane(ring, &curves, &plane, at > 0))
                })
                .collect();
            let made = boundary
                .ok_or_else(|| Error::runtime("a region of the sketch lost its ring"))
                .and_then(|boundary| {
                    SmBrep::planar_face_from_loops(&boundary)
                        .map_err(|error| {
                            Error::runtime(format!(
                                "SMLib could not make a region of the sketch: {error}"
                            ))
                        })
                        .and_then(|brep| {
                            context
                                .add_body_with(
                                    imprint(&id),
                                    BodyOptions {
                                        sketch: Some(SketchOrigin {
                                            id: id.clone(),
                                            plane,
                                        }),
                                        region: Some(Rc::new(Region {
                                            loops: boundary.clone(),
                                            depth: region.depth,
                                        })),
                                        ..BodyOptions::default()
                                    },
                                    NewBody::Brep(brep),
                                )
                                .map_err(|error| {
                                    Error::runtime(format!(
                                        "SMLib could not take a region of the sketch: {error}"
                                    ))
                                })
                        })
                });
            match made {
                Ok(body) => bodies.push(body),
                Err(error) => {
                    for body in &bodies {
                        if !context.remove_body(*body) {
                            return Err(Error::runtime(
                                "the sketch could not be solved, and a region it had made \
                                could not be taken back",
                            ));
                        }
                    }
                    return Err(error);
                }
            }
        }
        self.state.borrow_mut().solved = true;
        Ok(bodies)
    }
}

// ---------------------------------------------------------------------------
// The builtins
// ---------------------------------------------------------------------------

/// The sketch builtins: `@isSketch`, `@newSketch`, and what is drawn on a
/// sketch. `None` for any other name.
pub(crate) fn builtin(name: &str, args: &[Value]) -> Option<BuiltinResult> {
    match name {
        "@isSketch" => Some(BuiltinResult::Value(Value::Bool(
            args.first().is_some_and(Sketch::is),
        ))),
        "@newSketch" => Some(new_sketch(args)),
        "@skLineSegment" => Some(line_segment(args)),
        "@skCircle" => Some(circle(args)),
        "@skArc" => Some(arc(args)),
        "@skConstraint" => Some(constraint(args)),
        "@skSolve" => Some(solve(args)),
        _ => None,
    }
}

fn sketch_arg(args: &[Value]) -> Result<&Sketch, BuiltinResult> {
    args.first()
        .and_then(|arg| arg.as_native::<Sketch>())
        .ok_or_else(|| BuiltinResult::Error("expects a Sketch".into()))
}

/// What the builtins that draw on a sketch take: the sketch, the curve's id,
/// and its definition.
fn drawing_args<'a>(
    args: &'a [Value],
    what: &str,
) -> Result<(&'a Sketch, String, &'a Value), BuiltinResult> {
    let id = args
        .get(1)
        .and_then(|arg| arg.as_str().map(str::to_string))
        .ok_or_else(|| BuiltinResult::Error(format!("expects {what}, a string")))?;
    let definition = args
        .get(2)
        .filter(|value| value.as_map().is_some())
        .ok_or_else(|| BuiltinResult::Error("expects a definition, a map".into()))?;
    Ok((sketch_arg(args)?, id, definition))
}

/// A coordinate of the sketch plane, in metres: a length, or the number
/// `stripUnits` leaves in its place.
fn coordinate(value: &Value) -> Option<f64> {
    value.as_number().or_else(|| length_m(value))
}

/// A 2D point of the sketch plane.
fn point(value: Option<Value>) -> Option<Pt2> {
    let value = value?;
    let [x, y] = value.as_array()?.as_slice() else {
        return None;
    };
    Some([coordinate(x)?, coordinate(y)?])
}

fn construction(definition: &Value) -> bool {
    definition
        .get(&Value::from("construction"))
        .and_then(|value| value.as_bool())
        .unwrap_or(false)
}

/// `{ "startId" : "line1.start", ... }`: the ids of a curve's points, as the
/// standard library documents what a sketch builtin returns.
fn point_ids(id: &str, points: &[(&str, &str)]) -> Value {
    let mut map = Map::new();
    for (key, suffix) in points {
        map_insert(
            &mut map,
            Value::from(*key),
            Value::from(format!("{id}{suffix}")),
        );
    }
    Value::map(map)
}

/// `@newSketch(context, id, { "sketchPlane" : Plane })`: a sketch on a plane
/// the standard library has, as `newSketchOnPlane` makes one.
fn new_sketch(args: &[Value]) -> BuiltinResult {
    let Some(context) = args.first().and_then(|arg| arg.as_native::<CadContext>()) else {
        return BuiltinResult::Error("expects a Context".into());
    };
    let Some(id) = args.get(1).and_then(id_of) else {
        return BuiltinResult::Error("expects an Id, an array of strings".into());
    };
    let Some(definition) = args.get(2).filter(|value| value.as_map().is_some()) else {
        return BuiltinResult::Error("expects a definition, a map".into());
    };
    let Some(plane) = definition.get(&Value::from("sketchPlane")) else {
        return BuiltinResult::Error("`sketchPlane` must be a Plane".into());
    };
    // A query for a face is `newSketch`'s own: it takes the plane of a face
    // (`evPlane`) and Onshape's convention for a face's axes
    // (`alignCanonically`), neither of which is built.
    if plane.get(&Value::from("queryType")).is_some() {
        return BuiltinResult::Fail(Error::unimplemented(
            "newSketch on a query: the plane of a face and the canonical orientation of its axes",
        ));
    }
    let Some(plane) = plane_frame(&plane) else {
        return BuiltinResult::Error("`sketchPlane` must be a Plane".into());
    };
    let Some(shared) = context.share() else {
        return BuiltinResult::Error("the context is not one a sketch can reach".into());
    };
    BuiltinResult::Value(Value::native(Sketch::new(shared, id, plane)))
}

fn line_segment(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the line's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (start, end) = (
        point(definition.get(&Value::from("start"))),
        point(definition.get(&Value::from("end"))),
    );
    let Some((start, end)) = start.zip(end) else {
        return BuiltinResult::Error("`start` and `end` must be 2D vectors of lengths".into());
    };
    let reach = dist(start, end);
    if !reach.is_finite() || reach <= 0.0 {
        return BuiltinResult::Error(
            "the line's `start` and `end` must be two points apart".into(),
        );
    }
    let drawn = sketch.add(
        id.clone(),
        Curve2::Line(Line2 { start, end }),
        construction(definition),
    );
    match drawn {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

fn circle(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the circle's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let center = point(definition.get(&Value::from("center")));
    let radius = definition
        .get(&Value::from("radius"))
        .and_then(|value| coordinate(&value));
    let Some((center, Some(radius))) = center.map(|center| (center, radius)) else {
        return BuiltinResult::Error(
            "`center` must be a 2D vector of lengths and `radius` a length".into(),
        );
    };
    if !radius.is_finite() || radius <= 0.0 {
        return BuiltinResult::Error("`radius` must be a positive length".into());
    }
    let drawn = sketch.add(
        id.clone(),
        Curve2::Arc(Arc2 {
            center,
            radius,
            start: 0.0,
            end: TAU,
        }),
        construction(definition),
    );
    match drawn {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("centerId", ".center")])),
    }
}

fn arc(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the arc's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (start, mid, end) = (
        point(definition.get(&Value::from("start"))),
        point(definition.get(&Value::from("mid"))),
        point(definition.get(&Value::from("end"))),
    );
    let (Some(start), Some(mid), Some(end)) = (start, mid, end) else {
        return BuiltinResult::Error(
            "`start`, `mid` and `end` must be 2D vectors of lengths".into(),
        );
    };
    let Some(arc) = Arc2::through(start, mid, end) else {
        return BuiltinResult::Error(
            "the three points of an arc must be distinct, and not on one line".into(),
        );
    };
    let drawn = sketch.add(id.clone(), Curve2::Arc(arc), construction(definition));
    match drawn {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

/// `@skConstraint(sketch, constraintId, value)`: noted on the sketch, where
/// `M1.3` will find it for its check. Nothing is solved.
fn constraint(args: &[Value]) -> BuiltinResult {
    match drawing_args(args, "the constraint's id") {
        Ok((sketch, id, definition)) => match sketch.add_constraint(id, definition.clone()) {
            Err(error) => BuiltinResult::Fail(error),
            Ok(()) => BuiltinResult::Value(Value::Undefined),
        },
        Err(result) => result,
    }
}

/// `@skSolve(sketch)`.
fn solve(args: &[Value]) -> BuiltinResult {
    match sketch_arg(args) {
        Ok(sketch) => match sketch.solve() {
            Ok(_) => BuiltinResult::Value(Value::Undefined),
            Err(error) => BuiltinResult::Fail(error),
        },
        Err(result) => result,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOL: f64 = 1e-9;

    fn line(start: Pt2, end: Pt2) -> Curve2 {
        Curve2::Line(Line2 { start, end })
    }

    fn circle(center: Pt2, radius: f64) -> Curve2 {
        Curve2::Arc(Arc2 {
            center,
            radius,
            start: 0.0,
            end: TAU,
        })
    }

    /// A unit square, drawn counterclockwise from the origin.
    fn square() -> Vec<Curve2> {
        [
            line([0.0, 0.0], [1.0, 0.0]),
            line([1.0, 0.0], [1.0, 1.0]),
            line([1.0, 1.0], [0.0, 1.0]),
            line([0.0, 1.0], [0.0, 0.0]),
        ]
        .into_iter()
        .collect()
    }

    fn solved(curves: &[Curve2]) -> Result<(Vec<Loop>, Vec<Region2>), Unsupported> {
        regions(curves, tolerance(curves))
    }

    #[test]
    fn a_square_is_one_region() {
        let (rings, regions) = solved(&square()).unwrap();
        assert_eq!(rings.len(), 1);
        assert_eq!(rings[0].curves.len(), 4);
        assert!((rings[0].signed_area(&square()) - 1.0).abs() < 1e-12);
        assert_eq!(regions.len(), 1);
        assert_eq!((regions[0].outside, regions[0].depth), (0, 0));
        assert!(regions[0].holes.is_empty());
    }

    #[test]
    fn a_region_drawn_clockwise_is_made_counterclockwise() {
        let backwards: Vec<Curve2> = square()
            .into_iter()
            .rev()
            .map(|line| line.reversed())
            .collect();
        let (rings, regions) = solved(&backwards).unwrap();
        assert!((rings[0].signed_area(&backwards) - 1.0).abs() < 1e-12);
        assert_eq!(regions.len(), 1);
    }

    #[test]
    fn a_circle_inside_a_square_is_a_hole() {
        let mut curves = square();
        curves.push(circle([0.5, 0.5], 0.2));
        let (rings, regions) = solved(&curves).unwrap();
        assert_eq!(rings.len(), 2);
        assert_eq!(regions.len(), 1);
        assert_eq!(regions[0].holes, [1]);
        assert_eq!(regions[0].depth, 0);
        // The hole's ring is the circle, run counterclockwise like the rest.
        assert!(rings[1].signed_area(&curves) > 0.0);
    }

    #[test]
    fn a_region_inside_a_hole_is_a_region_one_deep() {
        let mut curves = square();
        curves.push(circle([0.5, 0.5], 0.3));
        curves.push(circle([0.5, 0.5], 0.1));
        let (rings, regions) = solved(&curves).unwrap();
        assert_eq!(rings.len(), 3);
        assert_eq!(regions.len(), 2);
        // Outside the square: the ring around the small circle is a hole.
        assert_eq!((regions[0].outside, regions[0].holes.len()), (0, 1));
        assert_eq!(regions[0].depth, 0);
        // Inside the hole: the small circle, one region deep.
        assert_eq!((regions[1].outside, regions[1].depth), (2, 1));
        assert!(regions[1].holes.is_empty());
    }

    #[test]
    fn two_squares_one_inside_the_other_are_an_annulus() {
        let mut curves = square();
        curves.extend([
            line([0.2, 0.2], [0.8, 0.2]),
            line([0.8, 0.2], [0.8, 0.8]),
            line([0.8, 0.8], [0.2, 0.8]),
            line([0.2, 0.8], [0.2, 0.2]),
        ]);
        let (_, regions) = solved(&curves).unwrap();
        // The ring inside the hole bounds nothing new: the annulus is all.
        assert_eq!(regions.len(), 1);
        assert_eq!((regions[0].outside, regions[0].depth), (0, 0));
        assert_eq!(regions[0].holes, [1]);
    }

    #[test]
    fn two_half_circles_make_one_whole() {
        let half = |start: f64| {
            Curve2::Arc(Arc2 {
                center: [0.0, 0.0],
                radius: 1.0,
                start,
                end: start + std::f64::consts::PI,
            })
        };
        let curves = [half(0.0), half(std::f64::consts::PI)];
        let (rings, regions) = solved(&curves).unwrap();
        assert_eq!(rings.len(), 1);
        assert!((rings[0].signed_area(&curves) - std::f64::consts::PI).abs() < 1e-12);
        assert_eq!(regions.len(), 1);
    }

    #[test]
    fn a_boundary_that_doubles_back_along_a_tangent_bounds_no_region() {
        // At (40, 0) the line arrives along +x and the arc, tangent to it,
        // leaves back along -x: the corner there has no angle.
        let back = 10.0 * std::f64::consts::SQRT_2;
        let curves = [
            line([0.0, 0.0], [40.0, 0.0]),
            Curve2::Arc(
                Arc2::through([40.0, 0.0], [40.0 - back, 20.0 - back], [20.0, 20.0]).unwrap(),
            ),
            line([20.0, 20.0], [0.0, 0.0]),
        ];
        assert_eq!(regions(&curves, tolerance(&curves)), Err(Unsupported::Cusp));
    }

    #[test]
    fn a_slot_of_two_lines_and_two_tangent_arcs_is_one_region() {
        let curves = [
            line([0.0, 0.0], [40.0, 0.0]),
            Curve2::Arc(Arc2::through([40.0, 0.0], [50.0, 10.0], [40.0, 20.0]).unwrap()),
            line([40.0, 20.0], [0.0, 20.0]),
            Curve2::Arc(Arc2::through([0.0, 20.0], [-10.0, 10.0], [0.0, 0.0]).unwrap()),
        ];
        let (rings, regions) = solved(&curves).unwrap();
        assert_eq!(rings.len(), 1);
        assert_eq!(regions.len(), 1);
        assert!(regions[0].holes.is_empty());
    }

    #[test]
    fn an_arc_through_three_points_runs_through_the_middle() {
        let counterclockwise = Arc2::through([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0]).unwrap();
        assert_eq!(
            (counterclockwise.center, counterclockwise.radius),
            ([0.0, 0.0], 1.0)
        );
        assert!((counterclockwise.start).abs() < 1e-12);
        assert!((counterclockwise.end - std::f64::consts::PI).abs() < 1e-12);
        assert!(counterclockwise.carries([0.0, 1.0], TOL));
        assert!(!counterclockwise.carries([0.0, -1.0], TOL));

        // Drawn the other way round, it is the other half of the circle: an
        // arc only runs counterclockwise.
        let clockwise = Arc2::through([1.0, 0.0], [0.0, -1.0], [-1.0, 0.0]).unwrap();
        assert!(clockwise.carries([0.0, -1.0], TOL));
        assert!(!clockwise.carries([0.0, 1.0], TOL));
        // From where the first arc ended, on to where it began.
        assert_eq!(clockwise.start, clockwise.end - std::f64::consts::PI);
        assert!((clockwise.start - std::f64::consts::PI).abs() < 1e-12);

        // Three points on one line, or two the same, are no arc.
        assert!(Arc2::through([0.0, 0.0], [1.0, 1.0], [2.0, 2.0]).is_none());
        assert!(Arc2::through([1.0, 0.0], [0.0, 1.0], [1.0, 0.0]).is_none());
    }

    #[test]
    fn an_arc_winds_like_the_line_it_stands_in_for() {
        // A square with one side bowed out: still one turn round a point inside.
        let bowed = Curve2::Arc(Arc2::through([0.0, 0.0], [0.5, -0.2], [1.0, 0.0]).unwrap());
        let mut curves = square();
        curves[0] = bowed;
        let (rings, regions) = solved(&curves).unwrap();
        assert_eq!(regions.len(), 1);
        let inside = interior_point(&rings[0], &curves, TOL).unwrap();
        assert_eq!(winding(Some(&rings[0]), &curves, inside, TOL), Some(1));
        assert_eq!(winding(Some(&rings[0]), &curves, [5.0, 5.0], TOL), Some(0));
        // On the curve itself, as on the middle of the left side, there is
        // no winding number.
        assert_eq!(winding(Some(&rings[0]), &curves, [0.0, 0.5], TOL), None);
    }

    #[test]
    fn curves_that_cross_are_refused() {
        let cross = [line([0.0, 0.0], [1.0, 1.0]), line([0.0, 1.0], [1.0, 0.0])];
        assert_eq!(solved(&cross), Err(Unsupported::Crossing));
        // A curve ending on the side of another is met away from both ends.
        let tee = [line([0.0, 0.0], [2.0, 0.0]), line([1.0, 0.0], [1.0, 1.0])];
        assert_eq!(solved(&tee), Err(Unsupported::Crossing));
        // Two curves side by side run along each other.
        let along = [line([0.0, 0.0], [1.0, 0.0]), line([0.5, 0.0], [1.5, 0.0])];
        assert_eq!(solved(&along), Err(Unsupported::Crossing));
    }

    #[test]
    fn curves_that_close_nothing_are_refused() {
        let open: Vec<Curve2> = square().into_iter().take(3).collect();
        assert_eq!(solved(&open), Err(Unsupported::Open));
        // A lone line, and a lone arc.
        assert_eq!(
            solved(&[line([0.0, 0.0], [1.0, 0.0])]),
            Err(Unsupported::Open)
        );
    }

    #[test]
    fn three_curves_at_one_point_are_refused() {
        let mut curves = square();
        curves.push(line([0.0, 0.0], [0.5, -0.5]));
        assert_eq!(solved(&curves), Err(Unsupported::Junction));
    }

    #[test]
    fn a_ring_met_backwards_on_a_plane_runs_backwards() {
        let (rings, _) = solved(&square()).unwrap();
        let plane = PlaneFrame {
            origin: [0.0, 0.0, 5.0],
            normal: [0.0, 0.0, 1.0],
            x_axis: [1.0, 0.0, 0.0],
        };
        let curves = square();
        let CurveInput::Line { start, .. } = on_plane(&rings[0], &curves, &plane, false)
            .unwrap()
            .remove(0)
        else {
            panic!("a square's first curve is a line");
        };
        assert_eq!(start, [0.0, 0.0, 5.0]);
        // Run backwards, the ring sets off from where the last curve ended.
        let CurveInput::Line { start, end } = on_plane(&rings[0], &curves, &plane, true)
            .unwrap()
            .remove(0)
        else {
            panic!("a square's first curve is a line");
        };
        assert_eq!(start, [0.0, 0.0, 5.0]);
        assert_eq!(end, [0.0, 1.0, 5.0]);
    }

    #[test]
    fn two_circles_are_told_apart_from_two_arcs_of_one() {
        // The same circle twice runs along itself.
        let twice = [circle([0.0, 0.0], 1.0), circle([0.0, 0.0], 1.0)];
        assert_eq!(solved(&twice), Err(Unsupported::Crossing));
        // Two circles that touch at one point bound nothing between them.
        let apart = [circle([0.0, 0.0], 1.0), circle([2.0, 0.0], 1.0)];
        let (rings, regions) = solved(&apart).unwrap();
        assert_eq!((rings.len(), regions.len()), (2, 2));
    }
}
