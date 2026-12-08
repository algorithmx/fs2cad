use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use crate::num::trunc_i64;

use super::geometry::{
    angle, cross, dist, distance, dot, meetings, quantized, reach, Curve2, Meeting, Pt2, PARALLEL,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    Degenerate,
    Cusp,
}

impl Unsupported {
    pub fn message(self) -> &'static str {
        match self {
            Self::Degenerate => "a sketch loop too thin to find a point inside it",
            Self::Cusp => {
                "a sketch whose boundary doubles back along itself where two curves meet: \
                the corner there has no angle, which is not built yet"
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Loop {
    pub curves: Vec<(usize, bool)>,
}

impl Loop {
    pub fn signed_area(&self, curves: &[Curve2]) -> f64 {
        self.curves
            .iter()
            .map(|&(index, backwards)| {
                curves.get(index).map_or(0.0, |curve| {
                    if backwards {
                        curve.reversed().area_term()
                    } else {
                        curve.area_term()
                    }
                })
            })
            .sum::<f64>()
            / 2.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Region2 {
    pub outside: usize,
    pub holes: Vec<usize>,
    pub depth: usize,
}

#[derive(Debug, Clone)]
struct Piece {
    curve: Curve2,
    start: usize,
    end: usize,
}

#[derive(Debug, Clone)]
struct HalfEdge {
    piece: usize,
    forward: bool,
    destination: usize,
}

impl HalfEdge {
    fn twin(index: usize) -> usize {
        index ^ 1
    }
}

fn add_split(splits: &mut [Vec<f64>], index: usize, parameter: f64) {
    if !parameter.is_finite() {
        return;
    }
    let parameter = parameter.clamp(0.0, 1.0);
    if let Some(values) = splits.get_mut(index) {
        values.push(parameter);
    }
}

fn sort_splits(splits: &mut [Vec<f64>], curve_count: usize) {
    for values in splits.iter_mut().take(curve_count) {
        values.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
        values.dedup_by(|a, b| (*a - *b).abs() <= 1e-10);
        if values.first().copied() != Some(0.0) {
            values.insert(0, 0.0);
        }
        if values.last().copied() != Some(1.0) {
            values.push(1.0);
        }
    }
}

fn curve_key(curve: &Curve2, tol: f64) -> Vec<Vec<(i64, i64)>> {
    let forward: Vec<_> = [0.0, 0.125, 0.5, 0.875, 1.0]
        .into_iter()
        .map(|at| quantized(curve.at(at), tol))
        .collect();
    let mut backward = forward.clone();
    backward.reverse();
    if forward <= backward {
        vec![forward, backward]
    } else {
        vec![backward, forward]
    }
}

fn split_curves(input: &[Curve2], tol: f64) -> Vec<Curve2> {
    let mut splits = vec![vec![0.0, 1.0]; input.len()];
    for (i, a) in input.iter().enumerate() {
        for (j, b) in input.iter().enumerate().skip(i.saturating_add(1)) {
            for Meeting { a: ta, b: tb, .. } in meetings(a, b, tol) {
                add_split(&mut splits, i, ta);
                add_split(&mut splits, j, tb);
            }
            // Coincident/overlapping curves have no isolated crossing. Their
            // endpoints still cut the shared interval into deduplicable pieces.
            for point in [b.start(), b.end()] {
                if a.carries(point, tol) {
                    add_split(&mut splits, i, a.parameter(point));
                }
            }
            for point in [a.start(), a.end()] {
                if b.carries(point, tol) {
                    add_split(&mut splits, j, b.parameter(point));
                }
            }
        }
    }
    sort_splits(&mut splits, input.len());
    let mut pieces = Vec::new();
    for (curve, values) in input.iter().zip(splits) {
        if curve.is_closed() && values.len() <= 2 {
            pieces.push(curve.clone());
            continue;
        }
        for pair in values.windows(2) {
            let Some([from, to]) = pair.get(..2) else {
                continue;
            };
            if to - from <= 1e-12 {
                continue;
            }
            let piece = curve.trim(*from, *to);
            if dist(piece.start(), piece.end()) <= tol && !piece.is_closed() {
                continue;
            }
            pieces.push(piece);
        }
    }
    let mut unique = BTreeMap::<Vec<(i64, i64)>, Curve2>::new();
    for piece in pieces {
        let keys = curve_key(&piece, tol);
        if let Some(key) = keys.first() {
            unique.entry(key.clone()).or_insert(piece);
        }
    }
    unique.into_values().collect()
}

fn vertex(vertices: &mut Vec<Pt2>, point: Pt2, tol: f64) -> usize {
    if let Some((index, _)) = vertices
        .iter()
        .enumerate()
        .find(|(_, known)| dist(**known, point) <= tol)
    {
        return index;
    }
    vertices.push(point);
    vertices.len().saturating_sub(1)
}

fn pieces(curves: Vec<Curve2>, tol: f64) -> (Vec<Pt2>, Vec<Piece>) {
    let mut vertices = Vec::new();
    let mut pieces = Vec::new();
    for curve in curves {
        let start = vertex(&mut vertices, curve.start(), tol);
        let end = vertex(&mut vertices, curve.end(), tol);
        pieces.push(Piece { curve, start, end });
    }
    (vertices, pieces)
}

fn into(curve: &Curve2, point: Pt2, tol: f64) -> Option<Pt2> {
    if dist(curve.start(), point) <= tol {
        Some(curve.tangent(0.0))
    } else if dist(curve.end(), point) <= tol {
        Some(super::geometry::scale(curve.tangent(1.0), -1.0))
    } else {
        None
    }
}

fn check_cusps(curves: &[Curve2], tol: f64) -> Result<(), Unsupported> {
    for (i, a) in curves.iter().enumerate() {
        for b in curves.iter().skip(i.saturating_add(1)) {
            for point in [a.start(), a.end(), b.start(), b.end()] {
                let (Some(u), Some(v)) = (into(a, point, tol), into(b, point, tol)) else {
                    continue;
                };
                if dist(a.start(), a.end()) > tol
                    && dist(b.start(), b.end()) > tol
                    && dot(u, v) > 0.0
                    && cross(u, v).abs() <= PARALLEL
                {
                    return Err(Unsupported::Cusp);
                }
            }
        }
    }
    Ok(())
}

fn prune(vertices: &[Pt2], pieces: Vec<Piece>) -> Vec<Piece> {
    let mut alive = vec![true; pieces.len()];
    loop {
        let mut degree = vec![0usize; vertices.len()];
        for (index, piece) in pieces.iter().enumerate() {
            if alive.get(index).copied().unwrap_or(false) {
                if piece.start == piece.end {
                    if let Some(value) = degree.get_mut(piece.start) {
                        *value = value.saturating_add(2);
                    }
                } else {
                    for vertex in [piece.start, piece.end] {
                        if let Some(value) = degree.get_mut(vertex) {
                            *value = value.saturating_add(1);
                        }
                    }
                }
            }
        }
        let mut changed = false;
        for (index, piece) in pieces.iter().enumerate() {
            if alive.get(index).copied().unwrap_or(false)
                && (degree.get(piece.start).copied().unwrap_or(0) < 2
                    || degree.get(piece.end).copied().unwrap_or(0) < 2)
            {
                if let Some(value) = alive.get_mut(index) {
                    *value = false;
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
    let mut kept = Vec::new();
    for (index, piece) in pieces.into_iter().enumerate() {
        if alive.get(index).copied().unwrap_or(false) {
            kept.push(piece);
        }
    }
    kept
}

fn half_edges(pieces: &[Piece]) -> (Vec<HalfEdge>, Vec<Vec<usize>>) {
    let mut edges = Vec::new();
    let mut outgoing = vec![Vec::new(); pieces.len().saturating_mul(2)];
    for (index, piece) in pieces.iter().enumerate() {
        let forward = edges.len();
        edges.push(HalfEdge {
            piece: index,
            forward: true,
            destination: piece.end,
        });
        edges.push(HalfEdge {
            piece: index,
            forward: false,
            destination: piece.start,
        });
        for (at, vertex) in [(forward, piece.start), (forward ^ 1, piece.end)] {
            let Some(list) = outgoing.get_mut(vertex) else {
                continue;
            };
            list.push(at);
        }
    }
    (edges, outgoing)
}

fn trace_faces(
    vertices: &[Pt2],
    pieces: &[Piece],
) -> Result<(Vec<Curve2>, Vec<Loop>), Unsupported> {
    let (edges, mut outgoing) = half_edges(pieces);
    if outgoing.len() < vertices.len() {
        outgoing.resize_with(vertices.len(), Vec::new);
    }
    for (vertex, list) in outgoing.iter_mut().enumerate() {
        list.sort_by(|a, b| {
            let tangent = |edge_index: usize| {
                edges.get(edge_index).map_or([1.0, 0.0], |edge| {
                    let Some(piece) = pieces.get(edge.piece) else {
                        return [1.0, 0.0];
                    };
                    if edge.forward {
                        piece.curve.tangent(0.0)
                    } else {
                        super::geometry::scale(piece.curve.tangent(1.0), -1.0)
                    }
                })
            };
            let (ta, tb) = (tangent(*a), tangent(*b));
            angle(ta)
                .partial_cmp(&angle(tb))
                .unwrap_or(Ordering::Equal)
                .then_with(|| a.cmp(b))
        });
        let _ = vertex;
    }
    let next = |edge_index: usize| -> Option<usize> {
        let edge = edges.get(edge_index)?;
        let twin = HalfEdge::twin(edge_index);
        let list = outgoing.get(edge.destination)?;
        let at = list.iter().position(|candidate| *candidate == twin)?;
        if list.is_empty() {
            return None;
        }
        let previous = if at == 0 {
            list.len().saturating_sub(1)
        } else {
            at.saturating_sub(1)
        };
        list.get(previous).copied()
    };
    let curves: Vec<Curve2> = pieces.iter().map(|piece| piece.curve.clone()).collect();
    let mut seen = vec![false; edges.len()];
    let mut loops = Vec::new();
    for first in 0..edges.len() {
        if seen.get(first).copied().unwrap_or(true) {
            continue;
        }
        let mut current = first;
        let mut cycle = Vec::new();
        for _ in 0..edges.len().saturating_add(1) {
            if seen.get(current).copied().unwrap_or(true) {
                break;
            }
            let Some(edge) = edges.get(current) else {
                break;
            };
            if let Some(value) = seen.get_mut(current) {
                *value = true;
            }
            cycle.push((edge.piece, !edge.forward));
            let Some(following) = next(current) else {
                break;
            };
            current = following;
            if current == first {
                break;
            }
        }
        if current != first || cycle.is_empty() {
            continue;
        }
        let cycle_loop = Loop { curves: cycle };
        let area = cycle_loop.signed_area(&curves);
        if area > 0.0 && area.is_finite() {
            loops.push(cycle_loop);
        }
    }
    Ok((curves, loops))
}

fn winding(ring: Option<&Loop>, curves: &[Curve2], point: Pt2, tol: f64) -> Option<i64> {
    let turns = ring?
        .curves
        .iter()
        .map(|&(index, backwards)| {
            curves.get(index).and_then(|curve| {
                if backwards {
                    curve.reversed().turn(point, tol)
                } else {
                    curve.turn(point, tol)
                }
            })
        })
        .collect::<Option<Vec<_>>>()?;
    Some(trunc_i64((turns.iter().sum::<f64>() / TAU).round()))
}

fn interior_point(ring: &Loop, curves: &[Curve2], tol: f64) -> Result<Pt2, Unsupported> {
    let longest = ring
        .curves
        .iter()
        .copied()
        .filter_map(|(index, backwards)| {
            curves.get(index).map(|curve| {
                let curve = if backwards {
                    curve.reversed()
                } else {
                    curve.clone()
                };
                (index, curve.clone(), reach(&curve))
            })
        });
    let Some((own, curve, extent)) = longest.max_by(|a, b| {
        a.2.partial_cmp(&b.2)
            .unwrap_or(Ordering::Equal)
            .then_with(|| a.0.cmp(&b.0))
    }) else {
        return Err(Unsupported::Degenerate);
    };
    let at = curve.at(0.5);
    let tangent = curve.tangent(0.5);
    let left = [-tangent[1], tangent[0]];
    let inside = |point: Pt2| {
        curves.iter().all(|other| !other.carries(point, tol))
            && winding(Some(ring), curves, point, tol) == Some(1)
    };
    let clearance = curves
        .iter()
        .enumerate()
        .filter(|(index, _)| *index != own)
        .map(|(_, other)| distance(at, other.clone()))
        .fold(f64::INFINITY, f64::min)
        .min(extent);
    let halfway = [
        at[0] + 0.5 * clearance * left[0],
        at[1] + 0.5 * clearance * left[1],
    ];
    if inside(halfway) {
        return Ok(halfway);
    }
    let mut step = extent;
    let mut found = None;
    for _ in 0..48 {
        let point = [at[0] + step * left[0], at[1] + step * left[1]];
        if inside(point) {
            found = Some(point);
        }
        step *= 0.1;
    }
    found.ok_or(Unsupported::Degenerate)
}

fn canonicalize_rotations(curves: &[Curve2], loops: &mut [Loop]) {
    for ring in loops {
        let first = ring
            .curves
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let point = |entry: &(usize, bool)| {
                    curves.get(entry.0).map_or([0.0; 2], |curve| {
                        if entry.1 {
                            curve.end()
                        } else {
                            curve.start()
                        }
                    })
                };
                point(a).partial_cmp(&point(b)).unwrap_or(Ordering::Equal)
            })
            .map(|(index, _)| index);
        if let Some(first) = first {
            ring.curves.rotate_left(first);
        }
    }
}

fn nest(curves: &[Curve2], loops: Vec<Loop>, tol: f64) -> Result<Vec<Region2>, Unsupported> {
    let inside: Vec<Pt2> = loops
        .iter()
        .map(|ring| interior_point(ring, curves, tol))
        .collect::<Result<_, _>>()?;
    let mut depth = vec![0usize; loops.len()];
    for (inner, point) in inside.iter().enumerate() {
        for outer in 0..loops.len() {
            if outer != inner && winding(loops.get(outer), curves, *point, tol) == Some(1) {
                if let Some(value) = depth.get_mut(inner) {
                    *value = value.saturating_add(1);
                }
            }
        }
    }
    let mut regions = Vec::new();
    for (outside, own_depth) in depth.iter().copied().enumerate() {
        if own_depth & 1 != 0 {
            continue;
        }
        let point = inside
            .get(outside)
            .copied()
            .ok_or(Unsupported::Degenerate)?;
        let ring = loops.get(outside);
        let mut holes = Vec::new();
        let mut enclosing = 0usize;
        for (other, other_depth) in depth.iter().copied().enumerate() {
            if other == outside {
                continue;
            }
            let other_point = inside.get(other).copied().ok_or(Unsupported::Degenerate)?;
            if winding(ring, curves, other_point, tol) == Some(1)
                && other_depth == own_depth.saturating_add(1)
            {
                holes.push(other);
            }
            if winding(loops.get(other), curves, point, tol) == Some(1) && other_depth & 1 == 0 {
                enclosing = enclosing.saturating_add(1);
            }
        }
        holes.sort_unstable();
        regions.push(Region2 {
            outside,
            holes,
            depth: enclosing,
        });
    }
    Ok(regions)
}

pub type Arrangement = (Vec<Curve2>, Vec<Loop>, Vec<Region2>);

pub fn regions(input: &[Curve2], tol: f64) -> Result<Arrangement, Unsupported> {
    check_cusps(input, tol)?;
    let split = split_curves(input, tol);
    let (vertices, pieces) = pieces(split, tol);
    let pieces = prune(&vertices, pieces);
    if pieces.is_empty() {
        return Ok((Vec::new(), Vec::new(), Vec::new()));
    }
    let (curves, mut loops) = trace_faces(&vertices, &pieces)?;
    canonicalize_rotations(&curves, &mut loops);
    let regions = nest(&curves, loops.clone(), tol)?;
    Ok((curves, loops, regions))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::geometry::{Arc2, Line2, Spline2};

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

    fn square() -> Vec<Curve2> {
        vec![
            line([0.0, 0.0], [1.0, 0.0]),
            line([1.0, 0.0], [1.0, 1.0]),
            line([1.0, 1.0], [0.0, 1.0]),
            line([0.0, 1.0], [0.0, 0.0]),
        ]
    }

    #[test]
    fn nested_closed_curves_have_one_positive_loop_each() {
        let mut curves = square();
        curves.push(circle([0.5, 0.5], 0.3));
        curves.push(circle([0.5, 0.5], 0.1));
        let (_, loops, regions) = regions(&curves, 1e-9).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(regions.len(), 2);
        assert_eq!(regions[0].holes.len(), 1);
        assert_eq!(regions[1].depth, 1);
    }

    #[test]
    fn overlapping_circles_have_three_bounded_faces() {
        let curves = [circle([0.0, 0.0], 1.0), circle([1.0, 0.0], 1.0)];
        let (pieces, loops, regions) = regions(&curves, 1e-9).unwrap();
        let areas: Vec<f64> = loops.iter().map(|ring| ring.signed_area(&pieces)).collect();
        assert_eq!(
            loops.len(),
            3,
            "areas={areas:?}, loops={loops:?}, pieces={pieces:?}"
        );
        assert_eq!(regions.len(), 3);
    }

    #[test]
    fn a_closed_spline_has_an_interior_point() {
        let curves = [Curve2::Spline(Spline2 {
            points: vec![
                [-1.0, 0.0],
                [0.0, -0.8],
                [1.0, 0.0],
                [0.0, 0.8],
                [-1.0, 0.0],
            ],
            parameters: None,
            start_derivative: None,
            end_derivative: None,
        })];
        let (_, loops, regions) = regions(&curves, 1e-9).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(regions.len(), 1);
    }
}
