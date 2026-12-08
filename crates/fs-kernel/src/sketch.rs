//! Sketch entities, constraint residuals and planar region construction.
//! Coordinates stay as drawn (ADR-006); `@skSolve` builds a deterministic
//! half-edge arrangement and stores each bounded region under `id + "imprint"`.

mod arrangement;
mod constraints;
mod geometry;

use std::any::Any;
use std::cell::RefCell;
use std::f64::consts::TAU;
use std::rc::{Rc, Weak};

use fs_interp::kernel::BuiltinResult;
use fs_interp::value::{map_insert, Map, NativeValue, Value};
use fs_interp::{Error, EvalResult};
use smlib::{CurveInput, SmBrep};

use crate::context::{BodyId, BodyOptions, CadContext, NewBody, PlaneFrame, Region, SketchOrigin};
use crate::length_m;
use crate::naming::{id_of, Id};
use crate::plane_frame;

pub use arrangement::Region2;
pub use constraints::{ResidualSketchSolver, SketchSolver2D};
use geometry::dist;
pub use geometry::{Arc2, Curve2, Ellipse2, Line2, Pt2, Spline2};

pub const IMPRINT: &str = "imprint";
const JOIN: f64 = 1e-9;

#[derive(Debug, Clone)]
pub struct SketchCurve {
    pub id: String,
    pub curve: Curve2,
    pub construction: bool,
}

#[derive(Debug, Clone)]
pub struct SketchState {
    pub id: Id,
    pub plane: PlaneFrame,
    pub curves: Vec<SketchCurve>,
    pub points: Vec<(String, Pt2)>,
    pub constraints: Vec<(String, Value)>,
    pub solved: bool,
}

#[derive(Debug)]
pub struct Sketch {
    context: Weak<CadContext>,
    state: RefCell<SketchState>,
}

thread_local! {
    static CONTEXT_SKETCHES: RefCell<Vec<(Weak<CadContext>, Vec<Id>)>> = const { RefCell::new(Vec::new()) };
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
    pub fn new(context: Rc<CadContext>, id: Id, plane: PlaneFrame) -> Self {
        CONTEXT_SKETCHES.with(|registry| {
            let mut registry = registry.borrow_mut();
            if let Some((_, ids)) = registry.iter_mut().find(|(known, _)| {
                known
                    .upgrade()
                    .is_some_and(|known| Rc::ptr_eq(&known, &context))
            }) {
                if !ids.contains(&id) {
                    ids.push(id.clone());
                }
            } else {
                registry.push((Rc::downgrade(&context), vec![id.clone()]));
            }
        });
        Self {
            context: Rc::downgrade(&context),
            state: RefCell::new(SketchState {
                id,
                plane,
                curves: Vec::new(),
                points: Vec::new(),
                constraints: Vec::new(),
                solved: false,
            }),
        }
    }

    pub fn is(value: &Value) -> bool {
        value.as_native::<Sketch>().is_some()
    }

    pub fn state(&self) -> SketchState {
        self.state.borrow().clone()
    }

    pub fn add(&self, id: String, curve: Curve2, construction: bool) -> EvalResult<()> {
        let mut state = self.state.borrow_mut();
        state.open()?;
        if state.curves.iter().any(|known| known.id == id) {
            return Err(Error::runtime(format!(
                "the sketch already has a curve `{id}`"
            )));
        }
        state.curves.push(SketchCurve {
            id,
            curve,
            construction,
        });
        Ok(())
    }

    pub fn add_point(&self, id: String, position: Pt2) -> EvalResult<()> {
        let mut state = self.state.borrow_mut();
        state.open()?;
        if state.points.iter().any(|(known, _)| *known == id)
            || state.curves.iter().any(|known| known.id == id)
        {
            return Err(Error::runtime(format!(
                "the sketch already has an entity `{id}`"
            )));
        }
        state.points.push((id, position));
        Ok(())
    }

    pub fn add_constraint(&self, id: String, constraint: Value) -> EvalResult<()> {
        let mut state = self.state.borrow_mut();
        state.open()?;
        match state.constraints.iter_mut().find(|(known, _)| *known == id) {
            Some(known) => known.1 = constraint,
            None => state.constraints.push((id, constraint)),
        }
        Ok(())
    }

    pub fn solve(&self) -> EvalResult<Vec<BodyId>> {
        self.solve_with(&ResidualSketchSolver)
    }

    pub fn solve_with(&self, solver: &dyn SketchSolver2D) -> EvalResult<Vec<BodyId>> {
        let context = self
            .context
            .upgrade()
            .ok_or_else(|| Error::runtime("the sketch's context is gone"))?;
        let state = self.state.borrow();
        if state.solved {
            return Err(Error::runtime("the sketch has been solved already"));
        }
        solver.solve(&state)?;
        let curves: Vec<Curve2> = state
            .curves
            .iter()
            .filter(|curve| !curve.construction)
            .map(|curve| curve.curve.clone())
            .collect();
        let tol = tolerance(&curves);
        let (curves, rings, regions) = arrangement::regions(&curves, tol)
            .map_err(|why| Error::unimplemented(why.message()))?;
        let (id, plane, points) = (state.id.clone(), state.plane, state.points.clone());
        drop(state);

        let mut bodies = Vec::new();
        for region in &regions {
            let boundary: Option<Vec<Vec<CurveInput>>> = std::iter::once(region.outside)
                .chain(region.holes.iter().copied())
                .enumerate()
                .map(|(at, ring)| {
                    rings
                        .get(ring)
                        .and_then(|ring| on_plane(ring, &curves, &plane, at > 0))
                })
                .collect();
            let Some(boundary) = boundary else {
                return Err(fail(
                    &context,
                    &bodies,
                    Error::runtime("a region of the sketch lost its ring"),
                ));
            };
            let brep = SmBrep::planar_face_from_loops(&boundary).map_err(|error| {
                Error::runtime(format!(
                    "SMLib could not make a region of the sketch: {error}"
                ))
            });
            let brep = match brep {
                Ok(brep) => brep,
                Err(error) => return Err(fail(&context, &bodies, error)),
            };
            match context.add_body_with(
                imprint(&id),
                BodyOptions {
                    sketch: Some(SketchOrigin {
                        id: id.clone(),
                        plane,
                    }),
                    region: Some(Rc::new(Region {
                        loops: boundary,
                        depth: region.depth,
                    })),
                    ..BodyOptions::default()
                },
                NewBody::Brep(brep),
            ) {
                Ok(body) => bodies.push(body),
                Err(error) => {
                    return Err(fail(
                        &context,
                        &bodies,
                        Error::runtime(format!(
                            "SMLib could not take a region of the sketch: {error}"
                        )),
                    ));
                }
            }
        }
        for (_, position) in points {
            let placed = plane_point(&plane, position);
            match context.add_body_with(
                imprint(&id),
                BodyOptions {
                    sketch: Some(SketchOrigin {
                        id: id.clone(),
                        plane,
                    }),
                    ..BodyOptions::default()
                },
                NewBody::Point { position: placed },
            ) {
                Ok(body) => bodies.push(body),
                Err(error) => {
                    return Err(fail(
                        &context,
                        &bodies,
                        Error::runtime(format!(
                            "the sketch point could not be added to the context: {error}"
                        )),
                    ));
                }
            }
        }
        self.state.borrow_mut().solved = true;
        Ok(bodies)
    }
}

fn fail(context: &CadContext, bodies: &[BodyId], error: Error) -> Error {
    for body in bodies {
        if !context.remove_body(*body) {
            return Error::runtime(
                "the sketch could not be solved, and a body it had made could not be taken back",
            );
        }
    }
    error
}

fn tolerance(curves: &[Curve2]) -> f64 {
    curves
        .iter()
        .flat_map(|curve| [curve.start(), curve.end()])
        .map(|point| point.iter().map(|c| c.abs()).fold(0.0, f64::max))
        .fold(0.0, f64::max)
        * JOIN
}

fn imprint(id: &Id) -> Id {
    let mut id = id.clone();
    id.push(IMPRINT.to_string());
    id
}

fn plane_point(plane: &PlaneFrame, point: Pt2) -> [f64; 3] {
    let y = plane.y_axis();
    [
        plane.origin[0] + point[0] * plane.x_axis[0] + point[1] * y[0],
        plane.origin[1] + point[0] * plane.x_axis[1] + point[1] * y[1],
        plane.origin[2] + point[0] * plane.x_axis[2] + point[1] * y[2],
    ]
}

fn on_plane(
    ring: &arrangement::Loop,
    curves: &[Curve2],
    plane: &PlaneFrame,
    backwards: bool,
) -> Option<Vec<CurveInput>> {
    let steps: Vec<(Curve2, bool)> = ring
        .curves
        .iter()
        .map(|&(index, backwards)| curves.get(index).cloned().map(|curve| (curve, backwards)))
        .collect::<Option<_>>()?;
    let ordered: Vec<Curve2> = if backwards {
        steps
            .into_iter()
            .rev()
            .map(
                |(curve, backwards)| {
                    if backwards {
                        curve
                    } else {
                        curve.reversed()
                    }
                },
            )
            .collect()
    } else {
        steps
            .into_iter()
            .map(
                |(curve, backwards)| {
                    if backwards {
                        curve.reversed()
                    } else {
                        curve
                    }
                },
            )
            .collect()
    };
    Some(
        ordered
            .into_iter()
            .map(|curve| curve.on_plane(plane))
            .collect(),
    )
}

pub(crate) fn builtin(name: &str, args: &[Value]) -> Option<BuiltinResult> {
    match name {
        "@isSketch" => Some(BuiltinResult::Value(Value::Bool(
            args.first().is_some_and(Sketch::is),
        ))),
        "@newSketch" => Some(new_sketch(args)),
        "@skLineSegment" => Some(line_segment(args)),
        "@skCircle" => Some(circle(args)),
        "@skArc" => Some(arc(args)),
        "@skEllipse" => Some(ellipse(args)),
        "@skEllipticalArc" => Some(elliptical_arc(args)),
        "@skPoint" => Some(sketch_point(args)),
        "@skFitSpline" => Some(fit_spline(args)),
        "@skConstraint" => Some(constraint(args)),
        "@skSolve" => Some(solve(args)),
        "@containsSketch" => Some(contains_sketch(args)),
        _ => None,
    }
}

fn sketch_arg(args: &[Value]) -> Result<&Sketch, BuiltinResult> {
    args.first()
        .and_then(|arg| arg.as_native::<Sketch>())
        .ok_or_else(|| BuiltinResult::Error("expects a Sketch".into()))
}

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

fn coordinate(value: &Value) -> Option<f64> {
    value.as_number().or_else(|| length_m(value))
}

fn point(value: Option<Value>) -> Option<Pt2> {
    let value = value?;
    let [x, y] = value.as_array()?.as_slice() else {
        return None;
    };
    Some([coordinate(x)?, coordinate(y)?])
}

fn direction2(value: Option<Value>) -> Option<Pt2> {
    let value = value?;
    let [x, y] = value.as_array()?.as_slice() else {
        return None;
    };
    Some([x.as_number()?, y.as_number()?])
}

fn construction(definition: &Value) -> bool {
    definition
        .get(&Value::from("construction"))
        .and_then(|value| value.as_bool())
        .unwrap_or(false)
}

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
    let Some((start, end)) = point(definition.get(&Value::from("start")))
        .zip(point(definition.get(&Value::from("end"))))
    else {
        return BuiltinResult::Error("`start` and `end` must be 2D vectors of lengths".into());
    };
    if !dist(start, end).is_finite() || dist(start, end) <= 0.0 {
        return BuiltinResult::Error(
            "the line's `start` and `end` must be two points apart".into(),
        );
    }
    match sketch.add(
        id.clone(),
        Curve2::Line(Line2 { start, end }),
        construction(definition),
    ) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

fn circle(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the circle's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(center) = point(definition.get(&Value::from("center"))) else {
        return BuiltinResult::Error("`center` must be a 2D vector of lengths".into());
    };
    let Some(radius) = definition
        .get(&Value::from("radius"))
        .and_then(|value| coordinate(&value))
    else {
        return BuiltinResult::Error("`radius` must be a length".into());
    };
    if !radius.is_finite() || radius <= 0.0 {
        return BuiltinResult::Error("`radius` must be a positive length".into());
    }
    let curve = Curve2::Arc(Arc2 {
        center,
        radius,
        start: 0.0,
        end: TAU,
    });
    match sketch.add(id.clone(), curve, construction(definition)) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("centerId", ".center")])),
    }
}

fn arc(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the arc's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (Some(start), Some(mid), Some(end)) = (
        point(definition.get(&Value::from("start"))),
        point(definition.get(&Value::from("mid"))),
        point(definition.get(&Value::from("end"))),
    ) else {
        return BuiltinResult::Error(
            "`start`, `mid` and `end` must be 2D vectors of lengths".into(),
        );
    };
    let Some(arc) = Arc2::through(start, mid, end) else {
        return BuiltinResult::Error(
            "the three points of an arc must be distinct, and not on one line".into(),
        );
    };
    match sketch.add(id.clone(), Curve2::Arc(arc), construction(definition)) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

fn ellipse_definition(definition: &Value) -> Result<(Pt2, Pt2, f64, f64), BuiltinResult> {
    let center = point(definition.get(&Value::from("center")))
        .ok_or_else(|| BuiltinResult::Error("`center` must be a 2D vector of lengths".into()))?;
    let major_axis = direction2(definition.get(&Value::from("majorAxis"))).unwrap_or([1.0, 0.0]);
    let major_radius = definition
        .get(&Value::from("majorRadius"))
        .and_then(|value| coordinate(&value))
        .ok_or_else(|| BuiltinResult::Error("`majorRadius` must be a length".into()))?;
    let minor_radius = definition
        .get(&Value::from("minorRadius"))
        .and_then(|value| coordinate(&value))
        .ok_or_else(|| BuiltinResult::Error("`minorRadius` must be a length".into()))?;
    let axis_length = geometry::dot(major_axis, major_axis).sqrt();
    if !axis_length.is_finite()
        || axis_length <= 0.0
        || !major_radius.is_finite()
        || !minor_radius.is_finite()
        || major_radius <= 0.0
        || minor_radius <= 0.0
    {
        return Err(BuiltinResult::Error(
            "ellipse radii must be positive lengths and `majorAxis` nonzero".into(),
        ));
    }
    Ok((
        center,
        geometry::scale(major_axis, 1.0 / axis_length),
        major_radius,
        minor_radius,
    ))
}

fn ellipse(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the ellipse's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (center, major_axis, major_radius, minor_radius) = match ellipse_definition(definition) {
        Ok(value) => value,
        Err(result) => return result,
    };
    let curve = Curve2::Ellipse(Ellipse2 {
        center,
        major_axis,
        major_radius,
        minor_radius,
        start: 0.0,
        end: TAU,
    });
    match sketch.add(id.clone(), curve, construction(definition)) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("centerId", ".center")])),
    }
}

fn elliptical_arc(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the elliptical arc's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let (center, major_axis, major_radius, minor_radius) = match ellipse_definition(definition) {
        Ok(value) => value,
        Err(result) => return result,
    };
    let start = definition
        .get(&Value::from("startParameter"))
        .and_then(|value| value.as_number())
        .unwrap_or(0.0)
        * TAU;
    let mut end = definition
        .get(&Value::from("endParameter"))
        .and_then(|value| value.as_number())
        .unwrap_or(1.0)
        * TAU;
    if end < start {
        end += TAU;
    }
    if !start.is_finite() || !end.is_finite() || (end - start).abs() <= 1e-12 {
        return BuiltinResult::Error(
            "elliptical arc parameters must span a nonzero interval".into(),
        );
    }
    let curve = Curve2::Ellipse(Ellipse2 {
        center,
        major_axis,
        major_radius,
        minor_radius,
        start,
        end,
    });
    match sketch.add(id.clone(), curve, construction(definition)) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

fn sketch_point(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the point's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(position) = point(definition.get(&Value::from("position"))) else {
        return BuiltinResult::Error("`position` must be a 2D vector of lengths".into());
    };
    match sketch.add_point(id.clone(), position) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("pointId", "")])),
    }
}

fn fit_spline(args: &[Value]) -> BuiltinResult {
    let (sketch, id, definition) = match drawing_args(args, "the spline's id") {
        Ok(found) => found,
        Err(result) => return result,
    };
    let Some(values) = definition.get(&Value::from("points")) else {
        return BuiltinResult::Error("`points` must be an array of 2D points".into());
    };
    let Some(values) = values.as_array() else {
        return BuiltinResult::Error("`points` must be an array of 2D points".into());
    };
    let points: Option<Vec<Pt2>> = values
        .iter()
        .map(|value| point(Some(value.clone())))
        .collect();
    let Some(points) = points else {
        return BuiltinResult::Error("`points` must be an array of 2D points".into());
    };
    if points.len() < 2 || points.iter().flatten().any(|value| !value.is_finite()) {
        return BuiltinResult::Error("a fit spline needs at least two finite points".into());
    }
    let parameters = definition
        .get(&Value::from("parameters"))
        .and_then(|value| value.as_array().cloned())
        .map(|values| {
            values
                .iter()
                .map(Value::as_number)
                .collect::<Option<Vec<_>>>()
        });
    let parameters = match parameters {
        Some(Some(parameters)) if parameters.len() == points.len() => Some(parameters),
        Some(_) => {
            return BuiltinResult::Error(
                "`parameters` must contain one finite number per spline point".into(),
            );
        }
        None => None,
    };
    if parameters.as_ref().is_some_and(|values| {
        values.iter().any(|value| !value.is_finite())
            || values.windows(2).any(|pair| pair.first() >= pair.last())
    }) {
        return BuiltinResult::Error("spline parameters must be finite and increasing".into());
    }
    let derivative = |name: &str| {
        definition
            .get(&Value::from(name))
            .and_then(|value| point(Some(value)))
    };
    let curve = Curve2::Spline(Spline2 {
        points,
        parameters,
        start_derivative: derivative("startDerivative"),
        end_derivative: derivative("endDerivative"),
    });
    match sketch.add(id.clone(), curve, construction(definition)) {
        Err(error) => BuiltinResult::Fail(error),
        Ok(()) => BuiltinResult::Value(point_ids(&id, &[("startId", ".start"), ("endId", ".end")])),
    }
}

fn constraint(args: &[Value]) -> BuiltinResult {
    match drawing_args(args, "the constraint's id") {
        Ok((sketch, id, definition)) => match sketch.add_constraint(id, definition.clone()) {
            Err(error) => BuiltinResult::Fail(error),
            Ok(()) => BuiltinResult::Value(Value::Undefined),
        },
        Err(result) => result,
    }
}

fn solve(args: &[Value]) -> BuiltinResult {
    match sketch_arg(args) {
        Ok(sketch) => match sketch.solve() {
            Ok(_) => BuiltinResult::Value(Value::Undefined),
            Err(error) => BuiltinResult::Fail(error),
        },
        Err(result) => result,
    }
}

fn contains_sketch(args: &[Value]) -> BuiltinResult {
    let Some(context) = args.first().and_then(|arg| arg.as_native::<CadContext>()) else {
        return BuiltinResult::Error("expects a Context".into());
    };
    let Some(map) = args.get(1).and_then(Value::as_map) else {
        return BuiltinResult::Error("expects `idToValue`, a map".into());
    };
    let Some(shared) = context.share() else {
        return BuiltinResult::Value(Value::Bool(false));
    };
    let found = CONTEXT_SKETCHES.with(|registry| {
        let registry = registry.borrow();
        let ids = registry.iter().find(|(known, _)| {
            known
                .upgrade()
                .is_some_and(|known| Rc::ptr_eq(&known, &shared))
        });
        map.keys()
            .any(|key| id_of(key).is_some_and(|id| ids.is_some_and(|(_, ids)| ids.contains(&id))))
    });
    BuiltinResult::Value(Value::Bool(found))
}
