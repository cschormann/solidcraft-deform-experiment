//! The view's handles for Twist, Taper and Bend Body (deform fork prototype).
//!
//! Twist and Taper: the axis through the bodies, a dot where the range starts and one where it
//! ends (dragged along the axis), and at the end a ring with a dot for the twist's angle (dragged
//! round) or the taper's end size (dragged out from the axis, the end ring shows it).
//!
//! Bend, Interactive: the ring of [`crate::dialogs_deform_body::Ring`] round the centre line, with
//! the bend axis drawn as its tangent and the neutral plane. The ring's centre dot moves the bend
//! along the centre line (Bend position), the dot a quarter turn on moves the axis (Axis
//! distance), the square dot where the axis touches the ring turns it (Turn), and the dot on the
//! neutral plane's edge moves the plane towards the axis or away (Neutral plane offset). Each drag
//! writes the dialog's field, as typing there does. Explicit: the picked axis and plane, drawn
//! alone.
use crate::SolveApp;
use crate::dialogs::{Dialog, Kind};
use crate::dialogs_deform_body::{BendMode, DeformBody, Op, Range, Ring, explicit_ring, range, ring};
use crate::viewport::Proj;
use cad_values::Vec3;
use egui::{Pos2, Shape, Stroke, vec2};
use solidcraft_engine::geom::prelude::*;
use solidcraft_theme::Tokens;

pub(crate) fn applies(d: &Dialog) -> bool {
    matches!(d.kind, Kind::DeformBody(_))
}

/// Where each handle is in the model, by name.
enum Shown {
    Range(Range, Vec<(&'static str, Vec3)>),
    Ring(Ring, Vec<(&'static str, Vec3)>),
}

/// How far out from the axis the twist's angle dot sits, as a share of the bodies' reach.
const TWIST_RING: f64 = 1.3;

fn shown(app: &SolveApp, d: &Dialog) -> Option<Shown> {
    let Kind::DeformBody(k) = &d.kind else { return None };
    if k.op == Op::Bend {
        if k.mode == BendMode::Explicit {
            return Some(Shown::Ring(explicit_ring(app, &d.inputs, &d.extra)?, Vec::new()));
        }
        let r = ring(app, k, &d.inputs, &d.extra)?;
        let quarter = r.u.cross(r.e);
        let grips = vec![
            ("deform:position", r.centre),
            ("deform:distance", r.centre + quarter * r.distance),
            ("deform:turn", r.touch()),
            ("deform:offset", offset_grip(&r)),
        ];
        return Some(Shown::Ring(r, grips));
    }
    let g = range(app, k, &d.inputs, &d.extra)?;
    let (e1, e2) = across(&g);
    let (s, e) = (g.origin + g.dir * g.start, g.origin + g.dir * (g.start + g.length));
    let mut grips = vec![("deform:start", s), ("deform:end", e)];
    match k.op {
        Op::Twist => {
            let a = value(app, &k.angle, ValueKind::Angle).unwrap_or(0.0);
            grips.push(("deform:angle", e + (e1 * a.cos() + e2 * a.sin()) * (g.reach * TWIST_RING)));
        }
        _ => {
            let sc = value(app, &k.scale, ValueKind::Unitless).unwrap_or(1.0);
            grips.push(("deform:scale", e + e1 * (g.reach * sc)));
        }
    }
    Some(Shown::Range(g, grips))
}

/// The two directions across the axis the handles use: Taper's one way first, where it has one.
fn across(g: &Range) -> (Vec3, Vec3) {
    let square = g.across.map(|w| w - g.dir * w.dot(g.dir)).filter(|w| w.length() > 1e-6);
    match square {
        Some(w) => {
            let e1 = w * (1.0 / w.length());
            (e1, g.dir.cross(e1))
        }
        None => crate::dialogs_deform_body::ring_across(g.dir),
    }
}

/// Where the neutral plane's dot sits: on the plane's edge along the bend axis, clear of the
/// centre line's dot, on the side away from the ring's own quarter dot.
fn offset_grip(r: &Ring) -> Vec3 {
    r.centre + r.e * r.offset - r.t * plane_half_width(r)
}

/// How far the neutral plane is drawn out from the centre line.
fn plane_half_width(r: &Ring) -> f64 {
    r.reach * 1.15
}

use solidcraft_engine::doc::expr::Kind as ValueKind;

fn value(app: &SolveApp, text: &str, kind: ValueKind) -> Option<f64> {
    crate::length_input::eval(&app.session.doc, text, kind).ok().filter(|v| v.is_finite())
}

/// Whether a press at `p` takes one of the handles (so it does not turn the view).
pub(crate) fn owns_pointer(app: &SolveApp, proj: &Proj, d: &Dialog, p: Pos2) -> bool {
    let grips = match shown(app, d) {
        Some(Shown::Range(_, g) | Shown::Ring(_, g)) => g,
        None => return false,
    };
    grips.iter().any(|(_, w)| proj.to_screen(*w).is_some_and(|s| s.distance(p) < 11.0))
}

fn polyline(proj: &Proj, pts: impl Iterator<Item = Vec3>) -> Vec<Pos2> {
    pts.filter_map(|p| proj.to_screen(p)).collect()
}

fn circle(proj: &Proj, c: Vec3, e1: Vec3, e2: Vec3, r: f64) -> Vec<Pos2> {
    polyline(proj, (0..=72).map(|i| {
        let a = i as f64 * std::f64::consts::TAU / 72.0;
        c + (e1 * a.cos() + e2 * a.sin()) * r
    }))
}

fn dashed(painter: &egui::Painter, pts: &[Pos2], stroke: Stroke) {
    painter.extend(crate::ui_kit::dashed_line(pts, painter.clip_rect(), stroke, 6.0, 4.0));
}

/// A dot handle at `at`: drawn, published for scenarios, and its drag's pointer while dragged.
fn grip(ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, name: &'static str, at: Vec3, square: bool) -> Option<Pos2> {
    let t = Tokens::get();
    let s = proj.to_screen(at)?;
    crate::scenario::publish_handle(name, s);
    let r = crate::motion::handle(ui, egui::Rect::from_center_size(s, vec2(18.0, 18.0)), egui::Id::unique(("sc_deform", name)), egui::Sense::DRAG);
    let hot = r.hovered() || r.dragged();
    let col = if hot { t.accent } else { t.manipulator };
    let size = if hot { 6.5 } else { 5.0 };
    if square {
        painter.rect(egui::Rect::from_center_size(s, vec2(size * 2.0, size * 2.0)), 2.0, col, Stroke::new(1.5, egui::Color32::WHITE), egui::StrokeKind::Middle);
    } else {
        painter.circle(s, size, col, Stroke::new(1.5, egui::Color32::WHITE));
    }
    if hot {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    if r.dragged() { r.interact_pointer_pos() } else { None }
}

/// Where the pointer's ray meets the plane through `c` square to `n`.
fn on_plane(proj: &Proj, p: Pos2, c: Vec3, n: Vec3) -> Option<Vec3> {
    let (o, r) = proj.ray(p);
    let den = r.dot(n);
    (den.abs() > 1e-6).then(|| o + r * ((c - o).dot(n) / den))
}

/// The angle (radians) of `q` round `c` from `e1` towards `e2`, the turn nearest `near`.
fn angle_near(q: Vec3, c: Vec3, e1: Vec3, e2: Vec3, near: f64) -> f64 {
    let raw = (q - c).dot(e2).atan2((q - c).dot(e1));
    let turns = ((near - raw) / std::f64::consts::TAU).round();
    raw + turns * std::f64::consts::TAU
}

fn deg_text(rad: f64) -> String {
    let mut deg = rad.to_degrees();
    if !crate::tool_modifiers::manipulator_free() {
        deg = (deg / 5.0).round() * 5.0;
    }
    let text = format!("{deg:.1}");
    format!("{} deg", text.trim_end_matches('0').trim_end_matches('.'))
}

pub(crate) fn show(app: &SolveApp, ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, d: &mut Dialog) {
    let Some(shown) = shown(app, d) else { return };
    let t = Tokens::get();
    let thin = Stroke::new(1.2, t.manipulator);
    let step = crate::canvas::snap_step(app.cam.half_height(), crate::canvas::grid_draw_context(app, proj));
    let len = |v: f64| crate::canvas::format_len_drag(&app.session.doc, v, step, 2);
    let Kind::DeformBody(k) = &mut d.kind else { return };
    match shown {
        Shown::Range(g, grips) => range_handles(app, ui, painter, proj, k, &g, &grips, thin, &len),
        Shown::Ring(r, grips) => ring_handles(ui, painter, proj, k, &r, &grips, thin, &len),
    }
}

#[allow(clippy::too_many_arguments)]
fn range_handles(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    g: &Range,
    grips: &[(&'static str, Vec3)],
    thin: Stroke,
    len: &dyn Fn(f64) -> String,
) {
    let t = Tokens::get();
    let (e1, e2) = across(g);
    let at = |s: f64| g.origin + g.dir * s;
    let pad = 0.15 * (g.bodies.1 - g.bodies.0).abs().max(g.reach);
    let (lo, hi) = (g.bodies.0.min(g.start) - pad, g.bodies.1.max(g.start + g.length) + pad);
    dashed(painter, &polyline(proj, [at(lo), at(hi)].into_iter()), thin);
    // The range itself, solid.
    painter.add(Shape::line(polyline(proj, [at(g.start), at(g.start + g.length)].into_iter()), Stroke::new(2.0, t.manipulator)));
    let end = at(g.start + g.length);
    let span = (g.bodies.1 - g.bodies.0).abs();
    match k.op {
        Op::Twist => {
            let r = g.reach * TWIST_RING;
            let a = value(app, &k.angle, ValueKind::Angle).unwrap_or(0.0);
            painter.add(Shape::line(circle(proj, end, e1, e2, r), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            // The start's direction and the arc the end turns through.
            painter.add(Shape::line(polyline(proj, [end, end + e1 * r].into_iter()), thin));
            let arc = polyline(proj, (0..=48).map(|i| {
                let s = a * f64::from(i) / 48.0;
                end + (e1 * s.cos() + e2 * s.sin()) * r
            }));
            painter.add(Shape::line(arc, Stroke::new(2.0, t.manipulator)));
        }
        _ => {
            let sc = value(app, &k.scale, ValueKind::Unitless).unwrap_or(1.0);
            let start = at(g.start);
            painter.add(Shape::line(circle(proj, start, e1, e2, g.reach), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            painter.add(Shape::line(circle(proj, end, e1 * sc.abs(), if g.across.is_some() { e2 } else { e2 * sc.abs() }, g.reach), Stroke::new(1.5, t.manipulator)));
        }
    }
    for (name, w) in grips {
        let Some(p) = grip(ui, painter, proj, name, *w, false) else { continue };
        match *name {
            "deform:start" => {
                if let Some(s) = crate::canvas::along(proj, p, g.origin, g.dir) {
                    let s = s.min(g.start + g.length - 0.01 * span);
                    k.start = len(settled(s - g.bodies.0, 0.01 * span));
                }
            }
            "deform:end" => {
                if let Some(s) = crate::canvas::along(proj, p, g.origin, g.dir) {
                    let s = s.max(g.start + 0.01 * span);
                    k.end = len(settled(g.bodies.1 - s, 0.01 * span));
                }
            }
            "deform:angle" => {
                if let Some(q) = on_plane(proj, p, end, g.dir) {
                    let now = value(app, &k.angle, ValueKind::Angle).unwrap_or(0.0);
                    k.angle = deg_text(angle_near(q, end, e1, e2, now));
                }
            }
            "deform:scale" => {
                if let Some(s) = crate::canvas::along(proj, p, end, e1) {
                    let mut sc = (s / g.reach).max(0.01);
                    if !crate::tool_modifiers::manipulator_free() {
                        sc = ((sc / 0.05).round() * 0.05).max(0.05);
                    }
                    let text = format!("{sc:.3}");
                    k.scale = text.trim_end_matches('0').trim_end_matches('.').to_string();
                }
            }
            _ => {}
        }
    }
}

/// `v`, or 0 within `near` of it, so a drag comes back to the bodies' middle or end.
fn settled(v: f64, near: f64) -> f64 {
    if v.abs() < near { 0.0 } else { v }
}

#[allow(clippy::too_many_arguments)]
fn ring_handles(
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    r: &Ring,
    grips: &[(&'static str, Vec3)],
    thin: Stroke,
    len: &dyn Fn(f64) -> String,
) {
    let t = Tokens::get();
    let pad = 0.15 * r.span;
    // The neutral plane, along the centre line and the bend axis: the layer that keeps its length.
    // Drawn over the bodies' length and across their reach, faint, so the bend shows
    // through it.
    let c0 = r.base + r.e * r.offset;
    let w = plane_half_width(r);
    let quad = polyline(proj, [(-pad, -w), (r.span + pad, -w), (r.span + pad, w), (-pad, w)].into_iter().map(|(a, b)| c0 + r.u * a + r.t * b));
    if quad.len() == 4 {
        let fill = egui::Color32::from_rgba_unmultiplied(t.accent.r(), t.accent.g(), t.accent.b(), 40);
        painter.add(Shape::convex_polygon(quad.clone(), fill, Stroke::NONE));
        let mut edge = quad;
        edge.push(edge[0]);
        dashed(painter, &edge, Stroke::new(1.0, t.accent));
    }
    dashed(painter, &polyline(proj, [r.base - r.u * pad, r.base + r.u * (r.span + pad)].into_iter()), thin);
    if !grips.is_empty() {
        painter.add(Shape::line(circle(proj, r.centre, r.e1, r.e2, r.distance), Stroke::new(1.5, t.manipulator)));
    }
    // The radius to the touching point, and the bend axis: the ring's tangent there.
    painter.add(Shape::line(polyline(proj, [r.centre, r.touch()].into_iter()), thin));
    let half = r.reach.max(r.distance) * 1.2;
    painter.add(Shape::line(polyline(proj, [r.touch() - r.t * half, r.touch() + r.t * half].into_iter()), Stroke::new(2.5, t.accent)));
    for (name, w) in grips {
        let Some(p) = grip(ui, painter, proj, name, *w, *name == "deform:turn") else { continue };
        match *name {
            "deform:position" => {
                if let Some(s) = crate::canvas::along(proj, p, r.middle, r.u) {
                    k.position = len(settled(s.clamp(-1.5 * r.span, 1.5 * r.span), 0.01 * r.span));
                }
            }
            "deform:distance" => {
                let quarter = r.u.cross(r.e);
                if let Some(s) = crate::canvas::along(proj, p, r.centre, quarter) {
                    k.distance = len(s.max(r.offset + 1e-2 * r.span));
                }
            }
            "deform:offset" => {
                if let Some(s) = crate::canvas::along(proj, p, r.centre - r.t * plane_half_width(r), r.e) {
                    k.offset = len(settled(s, 0.03 * r.reach).min(r.distance - 1e-2 * r.span));
                }
            }
            "deform:turn" => {
                if let Some(q) = on_plane(proj, p, r.centre, r.u) {
                    k.turn = deg_text(angle_near(q, r.centre, r.e1, r.e2, r.turn));
                }
            }
            _ => {}
        }
    }
}
