//! Inflate (deform fork): planar regions blown up into pillows, an organic extrude.
//!
//! [`solidcore_ops::inflate`] works out each side as one B-spline surface over the region; here it
//! takes the place of a cap of the region's own extrusion, so the outline's edges are the sketch's
//! curves and straight walls are the ones Extrude makes. Without a wall the two sides share the
//! outline's edges and close the solid on their own.

use solidcore_ops::inflate::{Field, Frame, Shape};
use solidcore_record::brep::{self as b, Brep};
use solidcore_record::{Plane, Region2, Seg2, Vec3};
use solidcraft_geom::prelude::*;

use crate::body::{Body, v3};
use crate::history::{Change, FaceOrigin, FaceProv};
use crate::surfaces::Parts;
use crate::{KernelError, Result, record};

/// Below this a wall or a rounded edge is none.
const NONE: f64 = 1e-6;

/// How [`inflate`] raises its regions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InflateOptions {
    /// The pillow's greatest height on a side.
    pub height: f64,
    /// Upright at the edge as an ellipse is at 0.5, a soft membrane at 1, flatter on top below 0.5.
    pub roundness: f64,
    /// Both sides raised; otherwise the back is flat.
    pub both_sides: bool,
    /// The thickness of the layer between the sides, half on each side of the plane.
    pub middle: f64,
    /// The share of the layer's edge that is rounded, 0 to 1.
    pub rounding: f64,
    /// Whether a flat back's edge is rounded too.
    pub round_back: bool,
    /// The pillow on the plane's other side.
    pub flip: bool,
    /// How closely the surfaces follow the shape.
    pub tolerance: f64,
}

fn a3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn refused(e: solidcore_ops::inflate::Refusal) -> KernelError {
    KernelError::Failed(e.to_string())
}

/// A side of the solid: the pillow or rounding on `plane` moved by `level` along its normal, going
/// up or down.
struct Side<'a> {
    field: &'a Field,
    shape: Shape,
    max: f64,
    level: f64,
    up: bool,
}

/// The planar face `face` of `r` replaced by `side`, on the same edges.
fn raised(plane: &Plane, face: &b::Face, side: &Side<'_>, tolerance: f64) -> Result<(b::Face, f64)> {
    let (o, u, v) = match (&face.surface, &face.nurbs) {
        (b::Surface::Plane { origin, u_axis, v_axis }, None) => (v3(*origin), v3(*u_axis), v3(*v_axis)),
        (b::Surface::PlaneThrough { origin, u_point, v_point }, None) => (v3(*origin), v3(*u_point) - v3(*origin), v3(*v_point) - v3(*origin)),
        _ => return Err(KernelError::Failed("inflate: a cap is not planar".into())),
    };
    let flat = |d: Vec3| solidcore_record::Vec2::new(d.dot(plane.x), d.dot(plane.y));
    let frame = Frame { origin: plane.to_local(o), u: flat(u), v: flat(v) };
    let patch = side.field.fit(&side.shape, side.max, &frame, tolerance, 80).map_err(refused)?;
    let n = plane.normal();
    let sign = if side.up { 1.0 } else { -1.0 };
    let place = |p: &[f64; 3]| a3(plane.origin + plane.x * p[0] + plane.y * p[1] + n * (side.level + sign * p[2]));
    let domain = [ends(&patch.u_knots), ends(&patch.v_knots)];
    let surface = b::Surface::Spline {
        points: patch.points.iter().map(|row| row.iter().map(place).collect()).collect(),
        u_knots: patch.u_knots,
        v_knots: patch.v_knots,
    };
    Ok((b::Face { surface, nurbs: None, domain, loops: face.loops.clone() }, patch.off_edge))
}

fn ends(k: &[f64]) -> [f64; 2] {
    [k.first().copied().unwrap_or(0.0), k.last().copied().unwrap_or(1.0)]
}

/// The record face of `body`'s cap at `height` above `plane`.
fn cap(r: &Brep, plane: &Plane, height: f64) -> Result<usize> {
    let at = |f: &b::Face| {
        let mut points = f.loops.iter().flat_map(|l| match l {
            b::Loop::Edges { edges } => edges.iter().filter_map(|u| r.edges.get(u.edge as usize)).map(|e| e.vertices[0]).collect::<Vec<_>>(),
            b::Loop::Vertex { .. } => Vec::new(),
        });
        let normal = match &f.surface {
            b::Surface::Plane { u_axis, v_axis, .. } => v3(*u_axis).cross(v3(*v_axis)),
            b::Surface::PlaneThrough { origin, u_point, v_point } => (v3(*u_point) - v3(*origin)).cross(v3(*v_point) - v3(*origin)),
            _ => return false,
        };
        let square = normal.normalized().is_some_and(|n| n.dot(plane.normal()).abs() > 1.0 - 1e-9);
        square && points.all(|v| r.vertices.get(v as usize).is_some_and(|v| (plane.height(v3(v.point)) - height).abs() < NONE / 2.0))
    };
    (0..r.faces.len()).find(|f| at(&r.faces[*f])).ok_or_else(|| KernelError::Failed("inflate: the profile's cap is missing".into()))
}

/// `regions` on `plane` (each apart from the others) blown up as `how` says, one solid each. The
/// largest reaches the whole height, the others less, as one pressure would raise them. `one_curve`
/// as for [`crate::extrude_whole_sides`].
///
/// # Errors
/// A value out of range, a region that is none, or the kernel's refusal.
pub fn inflate(plane: &Plane, regions: &[Region2], how: &InflateOptions, one_curve: &dyn Fn(&Seg2, &Seg2) -> bool) -> Result<Vec<Body>> {
    let fine = how.height > 0.0
        && how.height.is_finite()
        && (0.1..=2.0).contains(&how.roundness)
        && how.middle >= 0.0
        && how.middle.is_finite()
        && (0.0..=1.0).contains(&how.rounding)
        && how.tolerance > 0.0;
    if !fine {
        return Err(KernelError::Invalid("inflate: a value out of range".into()));
    }
    let fields = at_once(regions, solved).into_iter().collect::<std::result::Result<Vec<_>, _>>().map_err(refused)?;
    let max = fields.iter().map(|f| f.max()).fold(0.0, f64::max);
    if crate::watch::cancelled() {
        return Err(crate::watch::cancelled_error("inflate"));
    }
    // The prisms and the bodies one after another, as the kernel's sessions are a thread's own;
    // the fits between, which take the time, at once.
    let plans = regions.iter().zip(&fields).map(|(r, f)| plan(plane, r, f, max, how, one_curve)).collect::<Result<Vec<_>>>()?;
    let jobs: Vec<(&Plan<'_>, bool)> = plans.iter().flat_map(|p| [(p, true), (p, false)]).collect();
    let mut sides = at_once(&jobs, |(p, front)| p.side(plane, *front, how.tolerance)).into_iter();
    if crate::watch::cancelled() {
        return Err(crate::watch::cancelled_error("inflate"));
    }
    plans
        .iter()
        .map(|p| {
            let mut next = || sides.next().unwrap_or_else(|| Err(KernelError::Failed("inflate: a side is missing".into())));
            p.body(next()?, next()?)
        })
        .collect()
}

/// Outlines kept solved.
const KEPT: usize = 512;

type Solved = (Region2, std::sync::Arc<Field>);
static SOLVED: std::sync::Mutex<std::collections::VecDeque<Solved>> = std::sync::Mutex::new(std::collections::VecDeque::new());

/// The membrane over `region`. The latest are kept: it depends on the outline alone, so a height
/// dragged or another roundness needs no new one.
fn solved(region: &Region2) -> std::result::Result<std::sync::Arc<Field>, solidcore_ops::inflate::Refusal> {
    let kept = || SOLVED.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some((_, field)) = kept().iter().find(|(r, _)| r == region) {
        return Ok(field.clone());
    }
    let field = std::sync::Arc::new(Field::solve(region)?);
    let mut kept = kept();
    kept.push_back((region.clone(), field.clone()));
    if kept.len() > KEPT {
        kept.pop_front();
    }
    Ok(field)
}

/// `work` over `items`, as many at once as the machine has processors, the results in order.
fn at_once<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(1, usize::from).min(items.len());
    if threads <= 1 {
        return items.iter().map(work).collect();
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut made: Vec<(usize, R)> = std::thread::scope(|s| {
        let tasks: Vec<_> = (0..threads)
            .map(|_| {
                s.spawn(|| {
                    let mut out = Vec::new();
                    while let Some((i, item)) = Some(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)).and_then(|i| Some((i, items.get(i)?))) {
                        out.push((i, work(item)));
                    }
                    out
                })
            })
            .collect();
        tasks.into_iter().flat_map(|t| t.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
    });
    made.sort_by_key(|(i, _)| *i);
    made.into_iter().map(|(_, r)| r).collect()
}

/// What one region's solid is made of.
struct Plan<'a> {
    prism: Body,
    wall: bool,
    front_face: usize,
    back_face: usize,
    front: Side<'a>,
    back: Option<Side<'a>>,
}

fn plan<'a>(
    plane: &Plane,
    region: &Region2,
    field: &'a Field,
    max: f64,
    how: &InflateOptions,
    one_curve: &dyn Fn(&Seg2, &Seg2) -> bool,
) -> Result<Plan<'a>> {
    let half = how.middle / 2.0;
    let round = half * how.rounding;
    let round = if round > NONE { round } else { 0.0 };
    let pillow = Shape { height: how.height, roundness: how.roundness, round };
    // The wall's ends, from the back to the pillow.
    let sign = if how.flip { -1.0 } else { 1.0 };
    let back_round = how.both_sides || (how.round_back && round > 0.0);
    let (top, bottom) = (sign * (half - round), -sign * (half - if back_round { round } else { 0.0 }));
    let up = !how.flip;
    let front = Side { field, shape: pillow, max, level: top, up };
    let back = if how.both_sides {
        Some(Side { field, shape: pillow, max, level: bottom, up: !up })
    } else if back_round {
        Some(Side { field, shape: Shape { height: 0.0, ..pillow }, max, level: bottom, up: !up })
    } else {
        None
    };
    let wall = (top - bottom).abs() > NONE;
    let (from, to) = if wall { (top.min(bottom), top.max(bottom)) } else { (top - 1.0, top) };
    let prism = crate::build::extrude_whole_sides(plane, std::slice::from_ref(region), from, to, one_curve)?
        .into_iter()
        .next()
        .ok_or_else(|| KernelError::Failed("inflate: nothing was made".into()))?;
    let r = prism.record();
    let front_face = cap(r, plane, top)?;
    let back_face = if wall { cap(r, plane, bottom)? } else { front_face };
    Ok(Plan { wall, front_face, back_face, front, back, prism })
}

impl Plan<'_> {
    /// The face on the pillow's side (`front`) or the back's, and how far it is off its edges.
    fn side(&self, plane: &Plane, front: bool, tolerance: f64) -> Result<(b::Face, f64)> {
        let r = self.prism.record();
        let (face, side) = if front { (self.front_face, Some(&self.front)) } else { (self.back_face, self.back.as_ref()) };
        side.map_or_else(|| Ok((r.faces[face].clone(), 0.0)), |s| raised(plane, &r.faces[face], s, tolerance))
    }

    /// The solid of its two sides.
    fn body(&self, (a, off_a): (b::Face, f64), (z, off_z): (b::Face, f64)) -> Result<Body> {
        let (prism, wall, front_face, back_face) = (&self.prism, self.wall, self.front_face, self.back_face);
        let r = prism.record();
        // The faces with the sides of the two caps in place, on the prism's own edges.
        let end = |front: bool| FaceProv { origins: vec![FaceOrigin::Cap { end: front }], change: Change::Generated };
        let (mut parts, provenance): (Parts, Vec<Option<FaceProv>>) = if wall {
            let all: Vec<(usize, bool)> = (0..r.faces.len()).map(|f| (f, false)).collect();
            let mut parts = Parts::of(r, &all)?;
            parts.faces[front_face].0 = a;
            parts.faces[back_face].0 = z;
            (parts, (0..r.faces.len()).map(|f| prism.history().and_then(|h| h.faces.get(f).cloned())).collect())
        } else {
            // The cap faces the plane's way: a pillow going the other way needs it turned round.
            let turned = !self.front.up;
            let mut parts = Parts::of(r, &[(front_face, turned), (front_face, !turned)])?;
            parts.faces[0].0 = a;
            parts.faces[1].0 = z;
            (parts, vec![Some(end(true)), Some(end(false))])
        };
        // An edge is as wide as the surfaces are off it, with room. The kernel's check holds an edge
        // to half its tolerance and a corner to a quarter of it.
        let mut widen = |face: usize, off: f64| {
            let edges: Vec<u32> = Parts::uses_of(&parts.faces[face].0).collect();
            for e in edges {
                let edge = &mut parts.edges[e as usize];
                edge.tolerance = edge.tolerance.max(2.5 * off + 1e-6);
                for v in edge.vertices {
                    let v = &mut parts.vertices[v as usize];
                    v.tolerance = v.tolerance.max(5.0 * off + 1e-6);
                }
            }
        };
        let (i, j) = if wall { (front_face, back_face) } else { (0, 1) };
        widen(i, off_a);
        widen(j, off_z);
        // It refuses a tolerance a thousand times the body's: the body's own, and every smaller one,
        // follows the widest.
        let widest = parts.edges.iter().map(|e| e.tolerance).chain(parts.vertices.iter().map(|v| v.tolerance)).fold(0.0, f64::max);
        let least = parts.tolerance.max(widest / 900.0);
        parts.tolerance = least;
        for t in parts.edges.iter_mut().map(|e| &mut e.tolerance).chain(parts.vertices.iter_mut().map(|v| &mut v.tolerance)) {
            *t = t.max(least);
        }
        let c = parts.canonical()?;
        let faces: Option<Vec<FaceProv>> = c.faces.iter().map(|p| provenance.get(*p).cloned().flatten()).collect();
        let body = Body::from_record(c.brep)?;
        Ok(record::attach(body, &[], faces, &[]))
    }
}
