//! Bend Body's fast preview (deform fork prototype): the display mesh of the picked bodies bent
//! in the frame the ring is dragged, before (and, where the kernel refuses, instead of) the solid
//! the kernel builds.
//!
//! The bend turns every slice square to the centre line as a rigid slice squeezed along its
//! radius: a straight line within one slice stays straight. So each triangle and edge is cut at
//! evenly spaced slices, a few degrees of bend apart, and only the corners are mapped. Every
//! corner lands where the kernel's map ([`solidcore_deform::bend_map`]) puts it; between the
//! slices the preview is flat where the solid is round.
use std::sync::Arc;

use cad_geom::det::DetMath;
use cad_values::Vec3;
use solidcraft_engine::geom::{Aabb3, Mesh, prelude::*};

use crate::{
    SolveApp,
    dialogs::Kind,
    dialogs_deform_body::{BendFrame, Op, bend_frame, picked_bodies},
    gpu::GpuScene,
    preview::{Built, Colors},
};

/// How long Bend's inputs stand still before the kernel builds the solid: a drag shows only the
/// fast preview, a pause in it or its end the solid.
pub(crate) const SETTLE_MS: f64 = 200.0;

/// The bend between two slices (radians): about 4°.
const STEP: f64 = 0.07;
/// The most slices a body is cut into, whatever its radius.
const MOST_SLICES: f64 = 400.0;

/// A corner while it is cut: along the bend, towards the axis, along the axis, and its normal in
/// the same directions.
#[derive(Clone, Copy)]
struct Corner {
    p: [f64; 3],
    n: [f64; 3],
}

fn between(a: Corner, b: Corner, s: f64) -> Corner {
    let f = (s - a.p[0]) / (b.p[0] - a.p[0]);
    let mix = |x: [f64; 3], y: [f64; 3]| std::array::from_fn(|i| x[i] + (y[i] - x[i]) * f);
    let mut p: [f64; 3] = mix(a.p, b.p);
    p[0] = s;
    Corner { p, n: mix(a.n, b.n) }
}

/// The part of the convex polygon `poly` with `s` at least (`keep_above`) or at most `at`.
fn clip(poly: &[Corner], at: f64, keep_above: bool, out: &mut Vec<Corner>) {
    out.clear();
    let inside = |c: &Corner| if keep_above { c.p[0] >= at } else { c.p[0] <= at };
    for (i, &a) in poly.iter().enumerate() {
        let b = poly[(i + 1) % poly.len()];
        if inside(&a) {
            out.push(a);
        }
        if inside(&a) != inside(&b) && a.p[0] != at && b.p[0] != at {
            out.push(between(a, b, at));
        }
    }
}

impl BendFrame {
    fn local(&self, p: Vec3) -> [f64; 3] {
        let q = p - self.origin;
        [q.dot(self.along), q.dot(self.towards), q.dot(self.axis)]
    }

    fn dir(&self, v: [f64; 3]) -> Vec3 {
        self.along * v[0] + self.towards * v[1] + self.axis * v[2]
    }

    /// Where the bend puts a point. Material on or past the axis, which the kernel refuses, stops
    /// at the axis.
    pub(crate) fn point(&self, [s, d, w]: [f64; 3]) -> Vec3 {
        let (rho, phi) = ((self.radius - d).max(0.0), s / self.radius);
        self.origin + self.dir([rho * phi.det_sin(), self.radius - rho * phi.det_cos(), w])
    }

    /// The normal of the bent surface: the slice is squeezed by `rho / radius` along the bend, so
    /// the normal's share along it grows by the inverse; then it turns with the slice.
    fn normal(&self, c: &Corner) -> Vec3 {
        let k = (self.radius / (self.radius - c.p[1]).max(1e-3 * self.radius)).min(1e3);
        let (t, n) = (c.n[0] * k, c.n[1]);
        let (sin, cos) = (c.p[0] / self.radius).det_sin_cos();
        let v = self.dir([t * cos - n * sin, t * sin + n * cos, c.n[2]]);
        let l = v.length();
        if l > 1e-12 { v * (1.0 / l) } else { v }
    }
}

/// `mesh` bent: hands every triangle's corners with their normals to `tri`, every visible edge's
/// segments to `line`.
pub(crate) fn bend_mesh(frame: &BendFrame, mesh: &Mesh, mut tri: impl FnMut([(Vec3, Vec3); 3]), mut line: impl FnMut(Vec3, Vec3)) {
    let local: Vec<[f64; 3]> = mesh.positions.iter().map(|p| frame.local(*p)).collect();
    let (lo, hi) = local.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[0]), hi.max(p[0])));
    if !(lo.is_finite() && hi.is_finite()) {
        return;
    }
    let step = (frame.radius * STEP).max((hi - lo) / MOST_SLICES).max(1e-9);
    let cell = |s: f64| (s / step).floor();
    let (mut poly, mut part) = (Vec::with_capacity(8), Vec::with_capacity(8));
    for t in &mesh.triangles {
        let corner = |k: u32| {
            let i = k as usize;
            let n = *mesh.normals.get(i)?;
            Some(Corner { p: *local.get(i)?, n: [n.dot(frame.along), n.dot(frame.towards), n.dot(frame.axis)] })
        };
        let (Some(a), Some(b), Some(c)) = (corner(t[0]), corner(t[1]), corner(t[2])) else { continue };
        let (min, max) = (a.p[0].min(b.p[0]).min(c.p[0]), a.p[0].max(b.p[0]).max(c.p[0]));
        let mut k = cell(min);
        loop {
            clip(&[a, b, c], k * step, true, &mut part);
            clip(&part, (k + 1.0) * step, false, &mut poly);
            if poly.len() >= 3 {
                let at = |c: &Corner| (frame.point(c.p), frame.normal(c));
                for i in 1..poly.len() - 1 {
                    tri([at(&poly[0]), at(&poly[i]), at(&poly[i + 1])]);
                }
            }
            k += 1.0;
            if k * step >= max {
                break;
            }
        }
    }
    for (ei, e) in mesh.edges.iter().enumerate() {
        if !mesh.shaded_edge_visible(ei) {
            continue;
        }
        for w in e.windows(2) {
            let (a, b) = (frame.local(w[0]), frame.local(w[1]));
            let n = ((b[0] - a[0]).abs() / step).ceil().max(1.0) as usize;
            let at = |i: usize| {
                let f = i as f64 / n as f64;
                frame.point(std::array::from_fn(|k| a[k] + (b[k] - a[k]) * f))
            };
            for i in 0..n {
                line(at(i), at(i + 1));
            }
        }
    }
}

/// The fast preview of the open Bend dialog, or `None` where it does not apply (another dialog, no
/// bend yet, a component placed away from the origin) and the kernel's preview serves alone.
pub(crate) fn compute(app: &SolveApp, colors: Colors) -> Option<Built> {
    let d = app.dialog.as_ref()?;
    let Kind::DeformBody(k) = &d.kind else { return None };
    if k.op != Op::Bend {
        return None;
    }
    if let Some(path) = app.session.active_occurrence_path.as_ref() {
        // The view draws a placed component's bodies elsewhere than the model holds them.
        if app.session.occurrence_placement(path).ok()?.world != solidcraft_engine::doc::IDENTITY {
            return None;
        }
    }
    let frame = bend_frame(app, k, &d.inputs, &d.extra)?;
    let bodies = picked_bodies(&d.inputs);
    let state = app.session.model.state();
    let mut scene = GpuScene::default();
    let (fill, edge) = (scene.color(colors.body), scene.color(colors.edge));
    let mut bounds = Aabb3::EMPTY;
    for name in &bodies {
        let mesh: Arc<Mesh> = state.body(name)?.mesh();
        let mut lines = Vec::new();
        bend_mesh(
            &frame,
            &mesh,
            |corners| {
                for (p, n) in corners {
                    let (a, b) = (bounds.min, bounds.max);
                    bounds.min = Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z));
                    bounds.max = Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z));
                    scene.tri(p.to_f32(), n.to_f32(), fill);
                }
            },
            |a, b| lines.push((a, b)),
        );
        for (a, b) in lines {
            scene.line(a.to_f32(), b.to_f32(), edge, 1.3, false);
        }
    }
    let mut built = Built::of_scene(scene, bounds);
    built.replaced = bodies;
    Some(built)
}
