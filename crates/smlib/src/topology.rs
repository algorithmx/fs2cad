use crate::brep::BBox3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceKind {
    Unknown,
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    Extruded,
    Revolved,
    Other,
}

impl SurfaceKind {
    pub(crate) fn from_raw(raw: u32) -> Self {
        match raw {
            smlib_sys::SM_SURF_PLANE => Self::Plane,
            smlib_sys::SM_SURF_CYLINDER => Self::Cylinder,
            smlib_sys::SM_SURF_CONE => Self::Cone,
            smlib_sys::SM_SURF_SPHERE => Self::Sphere,
            smlib_sys::SM_SURF_TORUS => Self::Torus,
            smlib_sys::SM_SURF_BSPLINE => Self::BSpline,
            smlib_sys::SM_SURF_EXTRUDED => Self::Extruded,
            smlib_sys::SM_SURF_REVOLVED => Self::Revolved,
            smlib_sys::SM_SURF_OTHER => Self::Other,
            _ => Self::Unknown,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CurveKind {
    Unknown,
    Line,
    Circle,
    Ellipse,
    BSpline,
    Other,
}

impl CurveKind {
    pub(crate) fn from_raw(raw: u32) -> Self {
        match raw {
            smlib_sys::SM_CURVE_LINE => Self::Line,
            smlib_sys::SM_CURVE_CIRCLE => Self::Circle,
            smlib_sys::SM_CURVE_ELLIPSE => Self::Ellipse,
            smlib_sys::SM_CURVE_BSPLINE => Self::BSpline,
            smlib_sys::SM_CURVE_OTHER => Self::Other,
            _ => Self::Unknown,
        }
    }
}

/// Curve specification passed into `SmBrep::planar_face_from_loops` and `SmBrep::linear_sweep`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CurveInput {
    Line {
        start: [f64; 3],
        end: [f64; 3],
    },
    CircleArc {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        radius: f64,
        start_deg: f64,
        end_deg: f64,
    },
}

impl CurveInput {
    pub fn full_circle(center: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3], radius: f64) -> Self {
        Self::CircleArc {
            center,
            x_axis,
            y_axis,
            radius,
            start_deg: 0.0,
            end_deg: 360.0,
        }
    }

    pub(crate) fn to_ffi(self) -> smlib_sys::SmShimCurveInput {
        match self {
            Self::Line { start, end } => smlib_sys::SmShimCurveInput {
                kind: smlib_sys::SM_CURVE_INPUT_LINE,
                _pad: 0,
                p0: start,
                p1: end,
                y_axis: [0.0; 3],
                radius: 0.0,
                start_deg: 0.0,
                end_deg: 0.0,
            },
            Self::CircleArc {
                center,
                x_axis,
                y_axis,
                radius,
                start_deg,
                end_deg,
            } => smlib_sys::SmShimCurveInput {
                kind: smlib_sys::SM_CURVE_INPUT_CIRCLE_ARC,
                _pad: 0,
                p0: center,
                p1: x_axis,
                y_axis,
                radius,
                start_deg,
                end_deg,
            },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SurfaceParams {
    Plane {
        origin: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        normal: [f64; 3],
    },
    Cylinder {
        origin: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        axis: [f64; 3],
        radius: f64,
    },
    Cone {
        origin: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        axis: [f64; 3],
        base_radius: f64,
        semi_angle_deg: f64,
    },
    Sphere {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        axis: [f64; 3],
        radius: f64,
    },
    Torus {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        axis: [f64; 3],
        major_radius: f64,
        minor_radius: f64,
    },
    Freeform {
        point: [f64; 3],
        normal: [f64; 3],
        is_planar: bool,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct FaceInfo {
    pub index: u32,
    pub surface_kind: SurfaceKind,
    pub surface: SurfaceParams,
    pub orientation_same: bool,
    pub is_planar: bool,
    pub tag: Option<i64>,
    pub area: f64,
    pub bbox: BBox3,
    pub loop_count: u32,
    pub loop_edge_indices: Vec<u32>,
}

impl FaceInfo {
    /// Returns the outward/solid-consistent normal of the face at its reference frame.
    pub fn outward_normal(&self) -> [f64; 3] {
        let base = match self.surface {
            SurfaceParams::Plane { normal, .. }
            | SurfaceParams::Freeform { normal, .. }
            | SurfaceParams::Cylinder { axis: normal, .. }
            | SurfaceParams::Cone { axis: normal, .. }
            | SurfaceParams::Sphere { axis: normal, .. }
            | SurfaceParams::Torus { axis: normal, .. } => normal,
        };
        if self.orientation_same {
            base
        } else {
            [-base[0], -base[1], -base[2]]
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct EdgeInfo {
    pub index: u32,
    pub curve_kind: CurveKind,
    pub is_closed: bool,
    pub is_seam: bool,
    pub is_manifold: bool,
    pub is_wire: bool,
    pub is_lamina: bool,
    pub tag: Option<i64>,
    pub start_vertex: Option<u32>,
    pub end_vertex: Option<u32>,
    pub start_point: [f64; 3],
    pub end_point: [f64; 3],
    pub mid_point: [f64; 3],
    pub mid_tangent: [f64; 3],
    pub length: f64,
    pub param_range: (f64, f64),
    pub adjacent_faces: Vec<u32>,
    pub edgeuse_count: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VertexInfo {
    pub index: u32,
    pub tag: Option<i64>,
    pub is_on_pole: bool,
    pub is_on_seam: bool,
    pub point: [f64; 3],
    pub incident_edges: Vec<u32>,
}

/// Complete raw SMLib topology & geometry inspection snapshot of an [`SmBrep`](crate::SmBrep).
#[derive(Debug, Clone, PartialEq)]
pub struct TopoSnapshot {
    pub is_manifold_solid: bool,
    pub faces: Vec<FaceInfo>,
    pub edges: Vec<EdgeInfo>,
    pub vertices: Vec<VertexInfo>,
}

pub(crate) struct RawSnapshotGuard(pub(crate) smlib_sys::SmShimTopoSnapshot);

impl Drop for RawSnapshotGuard {
    fn drop(&mut self) {
        unsafe { smlib_sys::sm_topo_snapshot_free(&mut self.0) };
    }
}

impl TopoSnapshot {
    pub(crate) unsafe fn from_raw(raw: &smlib_sys::SmShimTopoSnapshot) -> Self {
        let face_edge_slice = if raw.face_edge_indices.is_null() || raw.face_edge_index_count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(
                raw.face_edge_indices,
                crate::widen(raw.face_edge_index_count),
            )
        };
        let edge_face_slice = if raw.edge_face_indices.is_null() || raw.edge_face_index_count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(
                raw.edge_face_indices,
                crate::widen(raw.edge_face_index_count),
            )
        };
        let vert_edge_slice =
            if raw.vertex_edge_indices.is_null() || raw.vertex_edge_index_count == 0 {
                &[]
            } else {
                std::slice::from_raw_parts(
                    raw.vertex_edge_indices,
                    crate::widen(raw.vertex_edge_index_count),
                )
            };

        let raw_faces = if raw.faces.is_null() || raw.face_count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.faces, crate::widen(raw.face_count))
        };
        let raw_edges = if raw.edges.is_null() || raw.edge_count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.edges, crate::widen(raw.edge_count))
        };
        let raw_verts = if raw.vertices.is_null() || raw.vertex_count == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(raw.vertices, crate::widen(raw.vertex_count))
        };

        let faces = raw_faces
            .iter()
            .map(|f| {
                let kind = SurfaceKind::from_raw(f.surface_kind);
                let surface = match kind {
                    SurfaceKind::Plane => SurfaceParams::Plane {
                        origin: f.origin,
                        x_axis: f.x_axis,
                        y_axis: f.y_axis,
                        normal: f.normal,
                    },
                    SurfaceKind::Cylinder => SurfaceParams::Cylinder {
                        origin: f.origin,
                        x_axis: f.x_axis,
                        y_axis: f.y_axis,
                        axis: f.normal,
                        radius: f.param0,
                    },
                    SurfaceKind::Cone => SurfaceParams::Cone {
                        origin: f.origin,
                        x_axis: f.x_axis,
                        y_axis: f.y_axis,
                        axis: f.normal,
                        base_radius: f.param0,
                        semi_angle_deg: f.param1,
                    },
                    SurfaceKind::Sphere => SurfaceParams::Sphere {
                        center: f.origin,
                        x_axis: f.x_axis,
                        y_axis: f.y_axis,
                        axis: f.normal,
                        radius: f.param0,
                    },
                    SurfaceKind::Torus => SurfaceParams::Torus {
                        center: f.origin,
                        x_axis: f.x_axis,
                        y_axis: f.y_axis,
                        axis: f.normal,
                        major_radius: f.param0,
                        minor_radius: f.param1,
                    },
                    _ => SurfaceParams::Freeform {
                        point: f.origin,
                        normal: f.normal,
                        is_planar: f.is_planar != 0,
                    },
                };
                let start = crate::widen(f.edge_ref_offset);
                let end = start
                    .saturating_add(crate::widen(f.edge_ref_count))
                    .min(face_edge_slice.len());
                FaceInfo {
                    index: f.index,
                    surface_kind: kind,
                    surface,
                    orientation_same: f.orientation_same != 0,
                    is_planar: f.is_planar != 0,
                    tag: if f.has_tag != 0 { Some(f.tag) } else { None },
                    area: f.area,
                    bbox: BBox3 {
                        min: f.bbox_min,
                        max: f.bbox_max,
                    },
                    loop_count: f.loop_count,
                    loop_edge_indices: face_edge_slice
                        .get(start..end)
                        .map_or_else(Vec::new, |refs| refs.to_vec()),
                }
            })
            .collect();

        let edges = raw_edges
            .iter()
            .map(|e| {
                let start = crate::widen(e.adj_face_offset);
                let end = start
                    .saturating_add(crate::widen(e.adj_face_count))
                    .min(edge_face_slice.len());
                EdgeInfo {
                    index: e.index,
                    curve_kind: CurveKind::from_raw(e.curve_kind),
                    is_closed: e.is_closed != 0,
                    is_seam: e.is_seam != 0,
                    is_manifold: e.is_manifold != 0,
                    is_wire: e.is_wire != 0,
                    is_lamina: e.is_lamina != 0,
                    tag: if e.has_tag != 0 { Some(e.tag) } else { None },
                    start_vertex: (e.start_vertex != u32::MAX).then_some(e.start_vertex),
                    end_vertex: (e.end_vertex != u32::MAX).then_some(e.end_vertex),
                    start_point: e.start_point,
                    end_point: e.end_point,
                    mid_point: e.mid_point,
                    mid_tangent: e.mid_tangent,
                    length: e.length,
                    param_range: (e.param_min, e.param_max),
                    adjacent_faces: edge_face_slice
                        .get(start..end)
                        .map_or_else(Vec::new, |faces| faces.to_vec()),
                    edgeuse_count: e.edgeuse_count,
                }
            })
            .collect();

        let vertices = raw_verts
            .iter()
            .map(|v| {
                let start = crate::widen(v.inc_edge_offset);
                let end = start
                    .saturating_add(crate::widen(v.inc_edge_count))
                    .min(vert_edge_slice.len());
                VertexInfo {
                    index: v.index,
                    tag: if v.has_tag != 0 { Some(v.tag) } else { None },
                    is_on_pole: v.is_on_pole != 0,
                    is_on_seam: v.is_on_seam != 0,
                    point: v.point,
                    incident_edges: vert_edge_slice
                        .get(start..end)
                        .map_or_else(Vec::new, |edges| edges.to_vec()),
                }
            })
            .collect();

        Self {
            is_manifold_solid: raw.is_manifold_solid != 0,
            faces,
            edges,
            vertices,
        }
    }
}
