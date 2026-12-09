//! Safe wrappers over the evaluation shim (`csrc/shim_eval.cpp`): curve and
//! surface definitions, edge/face evaluation, closest points, entity
//! distances, and centroids with second moments.

use crate::brep::{BBox3, SmBrep};
use crate::error::{check_status, Result, SmError, SmStatus};
use crate::topology::{CurveKind, SurfaceKind};
use crate::{init_context, widen};

/// Where a point classifies against a trimmed face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceRegion {
    Outside,
    Inside,
    Boundary,
}

/// The analytic or B-spline definition of an edge's curve.
#[derive(Debug, Clone, PartialEq)]
pub struct CurveDef {
    pub kind: CurveKind,
    pub degree: u32,
    pub is_rational: bool,
    pub is_periodic: bool,
    pub is_closed: bool,
    /// LINE: a point on the line; CIRCLE/ELLIPSE: the center.
    pub origin: [f64; 3],
    /// LINE: the unit direction; CIRCLE/ELLIPSE: the x axis.
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
    /// CIRCLE: the radius; ELLIPSE: the x radius.
    pub radius: f64,
    /// ELLIPSE: the y radius.
    pub radius2: f64,
    pub control_points: Vec<[f64; 3]>,
    pub weights: Option<Vec<f64>>,
    pub knots: Vec<f64>,
}

/// The definition of a face's surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceDef {
    pub kind: SurfaceKind,
    pub is_rational: bool,
    pub is_u_periodic: bool,
    pub is_v_periodic: bool,
    pub u_degree: u32,
    pub v_degree: u32,
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    /// Plane normal, or the axis of a cylinder/cone/sphere/torus/revolution.
    pub normal: [f64; 3],
    /// CYLINDER/SPHERE: radius; CONE: base radius; TORUS: major radius.
    pub param0: f64,
    /// CONE: semi angle in degrees; TORUS: minor radius.
    pub param1: f64,
    pub axis_origin: [f64; 3],
    pub axis_direction: [f64; 3],
    /// BSPLINE: `u_count` rows of `v_count` Euclidean control points.
    pub u_count: u32,
    pub v_count: u32,
    pub control_points: Vec<[f64; 3]>,
    pub weights: Option<Vec<f64>>,
    pub u_knots: Vec<f64>,
    pub v_knots: Vec<f64>,
}

/// A point and unit tangent on an edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeSample {
    pub point: [f64; 3],
    pub tangent: [f64; 3],
}

/// A Frenet frame on an edge: tangent (z), normal (x), binormal (y).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeFrame {
    pub point: [f64; 3],
    pub tangent: [f64; 3],
    pub normal: [f64; 3],
    pub binormal: [f64; 3],
    pub curvature: f64,
}

/// A point, outward unit normal and in-plane unit x-direction on a face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceSample {
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub xdir: [f64; 3],
}

/// The closest point on an edge, with its normalized parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosestOnEdge {
    pub point: [f64; 3],
    pub parameter: f64,
    pub distance: f64,
}

/// The closest point on a face, with its normalized UV.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosestOnFace {
    pub point: [f64; 3],
    pub uv: [f64; 2],
    pub distance: f64,
}

/// A measure (length/area), its centroid, and second moments about the world
/// origin: `[Ixx, Iyy, Izz, Iyz, Izx, Ixy]` of the line/surface integral with
/// unit density.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Moments {
    pub measure: f64,
    pub centroid: [f64; 3],
    pub inertia: [f64; 6],
}

/// One entity of a brep, for [`SmBrep::entity_distance`]: the kind and the
/// raw index `inspect` reports (`Body` takes no index).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EvalEntity {
    Vertex(u32),
    Edge(u32),
    Face(u32),
    Body,
}

impl EvalEntity {
    fn raw(self) -> (u32, u32) {
        match self {
            EvalEntity::Vertex(index) => (smlib_sys::eval::SM_EVAL_VERTEX, index),
            EvalEntity::Edge(index) => (smlib_sys::eval::SM_EVAL_EDGE, index),
            EvalEntity::Face(index) => (smlib_sys::eval::SM_EVAL_FACE, index),
            EvalEntity::Body => (smlib_sys::eval::SM_EVAL_BODY, 0),
        }
    }
}

/// The attaining points, parameters and distance of an entity-entity query.
/// `param` is the normalized edge parameter or the normalized face UV.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EntityDistance {
    pub point_a: [f64; 3],
    pub param_a: [f64; 2],
    pub point_b: [f64; 3],
    pub param_b: [f64; 2],
    pub distance: f64,
}

fn count32(n: usize, what: &str) -> Result<u32> {
    u32::try_from(n)
        .map_err(|_| SmError::new(SmStatus::InvalidInput, format!("{what} count too large")))
}

fn triples(buf: &[f64]) -> Vec<[f64; 3]> {
    let (chunks, _) = buf.as_chunks::<3>();
    chunks.to_vec()
}

/// The triple at `3 * i` of a flat buffer, or NaNs where it is short.
fn triple_at(buf: &[f64], i: usize) -> [f64; 3] {
    let at = i.saturating_mul(3);
    buf.get(at..at.saturating_add(3))
        .and_then(|c| <[f64; 3]>::try_from(c).ok())
        .unwrap_or([f64::NAN; 3])
}

/// A flat xyz buffer for `n` triples.
fn triple_buf(n: usize) -> Vec<f64> {
    vec![0.0; n.saturating_mul(3)]
}

struct CurveDefGuard(smlib_sys::eval::SmShimCurveDef);

impl Drop for CurveDefGuard {
    fn drop(&mut self) {
        unsafe { smlib_sys::eval::sm_eval_curve_definition_free(&mut self.0) };
    }
}

struct SurfaceDefGuard(smlib_sys::eval::SmShimSurfaceDef);

impl Drop for SurfaceDefGuard {
    fn drop(&mut self) {
        unsafe { smlib_sys::eval::sm_eval_surface_definition_free(&mut self.0) };
    }
}

impl SmBrep {
    /// The definition of an edge's curve.
    pub fn curve_definition(&self, edge_idx: u32) -> Result<CurveDef> {
        init_context()?;
        let mut guard = CurveDefGuard(smlib_sys::eval::SmShimCurveDef::default());
        let st = unsafe {
            smlib_sys::eval::sm_eval_curve_definition(self.as_ptr(), edge_idx, &mut guard.0)
        };
        check_status(st)?;
        let raw = &guard.0;
        let control_points = if raw.control_points.is_null() || raw.control_count == 0 {
            Vec::new()
        } else {
            let slice = unsafe {
                std::slice::from_raw_parts(
                    raw.control_points,
                    widen(raw.control_count).saturating_mul(3),
                )
            };
            triples(slice)
        };
        let weights = if raw.weights.is_null() || raw.control_count == 0 {
            None
        } else {
            Some(
                unsafe { std::slice::from_raw_parts(raw.weights, widen(raw.control_count)) }
                    .to_vec(),
            )
        };
        let knots = if raw.knots.is_null() || raw.knot_count == 0 {
            Vec::new()
        } else {
            unsafe { std::slice::from_raw_parts(raw.knots, widen(raw.knot_count)) }.to_vec()
        };
        Ok(CurveDef {
            kind: CurveKind::from_raw(raw.kind),
            degree: raw.degree,
            is_rational: raw.is_rational != 0,
            is_periodic: raw.is_periodic != 0,
            is_closed: raw.is_closed != 0,
            origin: raw.origin,
            x_axis: raw.x_axis,
            y_axis: raw.y_axis,
            normal: raw.normal,
            radius: raw.radius,
            radius2: raw.radius2,
            control_points,
            weights,
            knots,
        })
    }

    /// The definition of a face's surface.
    pub fn surface_definition(&self, face_idx: u32) -> Result<SurfaceDef> {
        init_context()?;
        let mut guard = SurfaceDefGuard(smlib_sys::eval::SmShimSurfaceDef::default());
        let st = unsafe {
            smlib_sys::eval::sm_eval_surface_definition(self.as_ptr(), face_idx, &mut guard.0)
        };
        check_status(st)?;
        let raw = &guard.0;
        let grid = widen(raw.u_count).saturating_mul(widen(raw.v_count));
        let control_points = if raw.control_points.is_null() || grid == 0 {
            Vec::new()
        } else {
            let slice =
                unsafe { std::slice::from_raw_parts(raw.control_points, grid.saturating_mul(3)) };
            triples(slice)
        };
        let weights = if raw.weights.is_null() || grid == 0 {
            None
        } else {
            Some(unsafe { std::slice::from_raw_parts(raw.weights, grid) }.to_vec())
        };
        let u_knots = if raw.u_knots.is_null() || raw.u_knot_count == 0 {
            Vec::new()
        } else {
            unsafe { std::slice::from_raw_parts(raw.u_knots, widen(raw.u_knot_count)) }.to_vec()
        };
        let v_knots = if raw.v_knots.is_null() || raw.v_knot_count == 0 {
            Vec::new()
        } else {
            unsafe { std::slice::from_raw_parts(raw.v_knots, widen(raw.v_knot_count)) }.to_vec()
        };
        Ok(SurfaceDef {
            kind: SurfaceKind::from_raw(raw.kind),
            is_rational: raw.is_rational != 0,
            is_u_periodic: raw.is_u_periodic != 0,
            is_v_periodic: raw.is_v_periodic != 0,
            u_degree: raw.u_degree,
            v_degree: raw.v_degree,
            origin: raw.origin,
            x_axis: raw.x_axis,
            y_axis: raw.y_axis,
            normal: raw.normal,
            param0: raw.param0,
            param1: raw.param1,
            axis_origin: raw.axis_origin,
            axis_direction: raw.axis_direction,
            u_count: raw.u_count,
            v_count: raw.v_count,
            control_points,
            weights,
            u_knots,
            v_knots,
        })
    }

    /// The exact arc length of an edge.
    pub fn edge_length(&self, edge_idx: u32, accuracy: f64) -> Result<f64> {
        init_context()?;
        let mut out = 0.0;
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_length(self.as_ptr(), edge_idx, accuracy, &mut out)
        };
        check_status(st)?;
        Ok(out)
    }

    /// The bounding box of an edge alone.
    pub fn edge_bbox(&self, edge_idx: u32, tight: bool) -> Result<BBox3> {
        init_context()?;
        let mut min = [0.0; 3];
        let mut max = [0.0; 3];
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_bbox(
                self.as_ptr(),
                edge_idx,
                i32::from(tight),
                min.as_mut_ptr(),
                max.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok(BBox3 { min, max })
    }

    /// Points and unit tangents on an edge at normalized parameters. With
    /// `face_idx` every tangent is oriented along that face's edgeuse.
    pub fn edge_eval(
        &self,
        edge_idx: u32,
        params: &[f64],
        arc_length: bool,
        face_idx: Option<u32>,
    ) -> Result<Vec<EdgeSample>> {
        init_context()?;
        let count = count32(params.len(), "parameter")?;
        let mut points = triple_buf(params.len());
        let mut tangents = triple_buf(params.len());
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_eval(
                self.as_ptr(),
                edge_idx,
                params.as_ptr(),
                count,
                i32::from(arc_length),
                face_idx.map_or(-1, |idx| i32::try_from(idx).unwrap_or(i32::MAX)),
                points.as_mut_ptr(),
                tangents.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok((0..params.len())
            .map(|i| EdgeSample {
                point: triple_at(&points, i),
                tangent: triple_at(&tangents, i),
            })
            .collect())
    }

    /// Frenet frames and curvatures on an edge at normalized parameters.
    pub fn edge_frames(
        &self,
        edge_idx: u32,
        params: &[f64],
        arc_length: bool,
        face_idx: Option<u32>,
    ) -> Result<Vec<EdgeFrame>> {
        init_context()?;
        let count = count32(params.len(), "parameter")?;
        let mut points = triple_buf(params.len());
        let mut tangents = triple_buf(params.len());
        let mut normals = triple_buf(params.len());
        let mut binormals = triple_buf(params.len());
        let mut curvatures = vec![0.0; params.len()];
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_frames(
                self.as_ptr(),
                edge_idx,
                params.as_ptr(),
                count,
                i32::from(arc_length),
                face_idx.map_or(-1, |idx| i32::try_from(idx).unwrap_or(i32::MAX)),
                points.as_mut_ptr(),
                tangents.as_mut_ptr(),
                normals.as_mut_ptr(),
                binormals.as_mut_ptr(),
                curvatures.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok((0..params.len())
            .map(|i| EdgeFrame {
                point: triple_at(&points, i),
                tangent: triple_at(&tangents, i),
                normal: triple_at(&normals, i),
                binormal: triple_at(&binormals, i),
                curvature: curvatures.get(i).copied().unwrap_or(f64::NAN),
            })
            .collect())
    }

    /// The closest point on an edge to a point, with its normalized parameter
    /// (arc-length or curve-normalized, as asked).
    pub fn edge_closest(
        &self,
        edge_idx: u32,
        point: [f64; 3],
        arc_length: bool,
    ) -> Result<ClosestOnEdge> {
        init_context()?;
        let mut out_point = [0.0; 3];
        let mut parameter = 0.0;
        let mut distance = 0.0;
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_closest(
                self.as_ptr(),
                edge_idx,
                point.as_ptr(),
                i32::from(arc_length),
                out_point.as_mut_ptr(),
                &mut parameter,
                &mut distance,
            )
        };
        check_status(st)?;
        Ok(ClosestOnEdge {
            point: out_point,
            parameter,
            distance,
        })
    }

    /// Length, length centroid and second moments of an edge.
    pub fn edge_moments(&self, edge_idx: u32, accuracy: f64) -> Result<Moments> {
        init_context()?;
        let mut length = 0.0;
        let mut centroid = [0.0; 3];
        let mut inertia = [0.0; 6];
        let st = unsafe {
            smlib_sys::eval::sm_eval_edge_moments(
                self.as_ptr(),
                edge_idx,
                accuracy,
                &mut length,
                centroid.as_mut_ptr(),
                inertia.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok(Moments {
            measure: length,
            centroid,
            inertia,
        })
    }

    /// The trimmed face's UV domain: `[u_min, u_max, v_min, v_max]`.
    pub fn face_uv_domain(&self, face_idx: u32) -> Result<[f64; 4]> {
        init_context()?;
        let mut out = [0.0; 4];
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_uv_domain(self.as_ptr(), face_idx, out.as_mut_ptr())
        };
        check_status(st)?;
        Ok(out)
    }

    /// Points, outward unit normals and in-plane unit x-directions on a face
    /// at normalized `[0,1]^2` parameters.
    pub fn face_eval(&self, face_idx: u32, uvs: &[[f64; 2]]) -> Result<Vec<FaceSample>> {
        init_context()?;
        let count = count32(uvs.len(), "parameter")?;
        let flat: Vec<f64> = uvs.iter().flat_map(|uv| uv.iter().copied()).collect();
        let mut points = triple_buf(uvs.len());
        let mut normals = triple_buf(uvs.len());
        let mut xdirs = triple_buf(uvs.len());
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_eval(
                self.as_ptr(),
                face_idx,
                flat.as_ptr(),
                count,
                points.as_mut_ptr(),
                normals.as_mut_ptr(),
                xdirs.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok((0..uvs.len())
            .map(|i| FaceSample {
                point: triple_at(&points, i),
                normal: triple_at(&normals, i),
                xdir: triple_at(&xdirs, i),
            })
            .collect())
    }

    /// Classify a normalized UV against the trimmed face.
    pub fn face_classify(&self, face_idx: u32, uv: [f64; 2]) -> Result<FaceRegion> {
        init_context()?;
        let mut out = 0_i32;
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_classify(self.as_ptr(), face_idx, uv.as_ptr(), &mut out)
        };
        check_status(st)?;
        Ok(match out {
            1 => FaceRegion::Inside,
            2 => FaceRegion::Boundary,
            _ => FaceRegion::Outside,
        })
    }

    /// The outward unit normal of a face at the surface point nearest `point`.
    pub fn face_normal_at(&self, face_idx: u32, point: [f64; 3]) -> Result<[f64; 3]> {
        init_context()?;
        let mut out = [0.0; 3];
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_normal_at(
                self.as_ptr(),
                face_idx,
                point.as_ptr(),
                out.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok(out)
    }

    /// The closest point on a face (or, with `extend`, on its underlying
    /// surface), with its normalized UV.
    pub fn face_closest(
        &self,
        face_idx: u32,
        point: [f64; 3],
        extend: bool,
    ) -> Result<ClosestOnFace> {
        init_context()?;
        let mut out_point = [0.0; 3];
        let mut uv = [0.0; 2];
        let mut distance = 0.0;
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_closest(
                self.as_ptr(),
                face_idx,
                point.as_ptr(),
                i32::from(extend),
                out_point.as_mut_ptr(),
                uv.as_mut_ptr(),
                &mut distance,
            )
        };
        check_status(st)?;
        Ok(ClosestOnFace {
            point: out_point,
            uv,
            distance,
        })
    }

    /// The closest point on the whole brep to a point.
    pub fn brep_closest(&self, point: [f64; 3]) -> Result<([f64; 3], f64)> {
        init_context()?;
        let mut out_point = [0.0; 3];
        let mut distance = 0.0;
        let st = unsafe {
            smlib_sys::eval::sm_eval_brep_closest(
                self.as_ptr(),
                point.as_ptr(),
                out_point.as_mut_ptr(),
                &mut distance,
            )
        };
        check_status(st)?;
        Ok((out_point, distance))
    }

    /// Area, area centroid and second moments of a face (numeric integration
    /// over the trimmed domain).
    pub fn face_moments(&self, face_idx: u32, accuracy: f64) -> Result<Moments> {
        init_context()?;
        let mut area = 0.0;
        let mut centroid = [0.0; 3];
        let mut inertia = [0.0; 6];
        let st = unsafe {
            smlib_sys::eval::sm_eval_face_moments(
                self.as_ptr(),
                face_idx,
                accuracy,
                &mut area,
                centroid.as_mut_ptr(),
                inertia.as_mut_ptr(),
            )
        };
        check_status(st)?;
        Ok(Moments {
            measure: area,
            centroid,
            inertia,
        })
    }

    /// The minimum (`maximum: false`) or maximum distance between an entity of
    /// `self` and an entity of `other`, with the attaining points and their
    /// normalized parameters.
    pub fn entity_distance(
        &self,
        a: EvalEntity,
        other: &SmBrep,
        b: EvalEntity,
        maximum: bool,
        extend_a: bool,
        extend_b: bool,
    ) -> Result<EntityDistance> {
        init_context()?;
        let (kind_a, idx_a) = a.raw();
        let (kind_b, idx_b) = b.raw();
        let mut out = EntityDistance {
            point_a: [0.0; 3],
            param_a: [0.0; 2],
            point_b: [0.0; 3],
            param_b: [0.0; 2],
            distance: 0.0,
        };
        let st = unsafe {
            smlib_sys::eval::sm_eval_entity_distance(
                self.as_ptr(),
                kind_a,
                idx_a,
                other.as_ptr(),
                kind_b,
                idx_b,
                i32::from(maximum),
                i32::from(extend_a),
                i32::from(extend_b),
                out.point_a.as_mut_ptr(),
                out.param_a.as_mut_ptr(),
                out.point_b.as_mut_ptr(),
                out.param_b.as_mut_ptr(),
                &mut out.distance,
            )
        };
        check_status(st)?;
        Ok(out)
    }
}
