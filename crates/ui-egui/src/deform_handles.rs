//! The view's handles for Twist, Taper and Bend Body (deform fork prototype).
//!
//! Twist and Taper: the axis through the bodies, a dot where the range starts and one where it
//! ends (dragged along the axis), and at the end a ring with a dot for the twist's angle (dragged
//! round) or the taper's end size (dragged out from the axis, the end ring shows it). Interactive,
//! a click on the axis shows the move gizmo's arrows and rings where it passes the bodies' middle:
//! they move the axis off the middle and tilt it ([`Placed`]).
//!
//! Bend, Interactive: the ring of [`crate::dialogs_deform_body::Ring`] round the centre line, with
//! the bend axis drawn as its tangent and the neutral plane. The ring's centre dot moves the bend
//! along the centre line (Bend position), a dot further round the ring moves the axis (Axis
//! distance), the square dot where the axis touches the ring turns it (Turn), and the dot on the
//! neutral plane's edge moves the plane towards the axis or away (Neutral plane offset). Each drag
//! writes the dialog's field, as typing there does. Explicit: the picked axis and plane, drawn
//! alone.
//!
//! The dots off the axis lie at a slant to it and to each other ([`DOT_TURN`], [`RING_DOT_TURN`]), so
//! that looking straight along X, Y or Z does not put one on top of another. Resting on a handle
//! names its field for a moment ([`brief_tip`]).
use crate::SolveApp;
use crate::dialogs::{Dialog, Kind};
use crate::dialogs_deform_body::{BendMode, DeformBody, Op, Placed, Range, Ring, explicit_ring, range, ring};
use crate::ui_kit::BackingTooltipExt as _;
use crate::viewport::Proj;
use cad_geom::det::{self, DetMath};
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

/// How far round from the first direction across the axis Twist's angle starts and Taper's size dot
/// sits: with the common angles the dot then lies clear of X, Y and Z.
const DOT_TURN: f64 = 25.0 * std::f64::consts::PI / 180.0;

/// How far round Bend's ring its distance dot sits from where the axis touches it.
const RING_DOT_TURN: f64 = 35.0 * std::f64::consts::PI / 180.0;

/// The way out from Bend's centre line to the distance dot.
fn distance_way(r: &Ring) -> Vec3 {
    r.e * RING_DOT_TURN.det_cos() + r.t * RING_DOT_TURN.det_sin()
}

/// Where Taper's size dot is dragged from, and by how much it moves out per unit of scale: along
/// `e1` on the end ring. One-way, only `e1` scales, so the dot keeps its place along `e2`.
fn scale_way(g: &Range, end: Vec3, e2: Vec3) -> (Vec3, f64) {
    if g.across.is_some() { (end + e2 * (g.reach * DOT_TURN.det_sin()), g.reach * DOT_TURN.det_cos()) } else { (end, g.reach) }
}

fn shown(app: &SolveApp, d: &Dialog) -> Option<Shown> {
    let Kind::DeformBody(k) = &d.kind else { return None };
    if k.op == Op::Bend {
        if k.mode == BendMode::Explicit {
            return Some(Shown::Ring(explicit_ring(app, &d.inputs, &d.extra)?, Vec::new()));
        }
        let r = ring(app, k, &d.inputs, &d.extra)?;
        // The last is on top: seen along the bend's radius the ring is edge-on, where the turn
        // cannot be dragged but the position under it can.
        let grips = vec![
            ("deform:distance", r.centre + distance_way(&r) * r.distance),
            ("deform:turn", r.touch()),
            ("deform:offset", offset_grip(&r)),
            ("deform:position", r.centre),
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
            grips.push(("deform:angle", e + (e1 * det::cos(a) + e2 * det::sin(a)) * (g.reach * TWIST_RING)));
        }
        _ => {
            let sc = value(app, &k.scale, ValueKind::Unitless).unwrap_or(1.0);
            let (from, per) = scale_way(&g, e, e2);
            grips.push(("deform:scale", from + e1 * (per * sc)));
        }
    }
    Some(Shown::Range(g, grips))
}

/// The two directions across the axis the handles use: Taper's one way first, where it has one,
/// else turned by [`DOT_TURN`].
fn across(g: &Range) -> (Vec3, Vec3) {
    let square = g.across.map(|w| w - g.dir * w.dot(g.dir)).filter(|w| w.length() > 1e-6);
    match square {
        Some(w) => {
            let e1 = w * (1.0 / w.length());
            (e1, g.dir.cross(e1))
        }
        None => {
            let (a, b) = crate::dialogs_deform_body::ring_across(g.dir);
            let (sin, cos) = DOT_TURN.det_sin_cos();
            (a * cos + b * sin, b * cos - a * sin)
        }
    }
}

/// Where the neutral plane's dot sits: on the plane's edge along the bend axis, on the side away
/// from the ring's distance dot, and up from the centre line's dot (down where the plane ends).
fn offset_grip(r: &Ring) -> Vec3 {
    let up = if (r.centre - r.base).dot(r.u) > 0.75 * r.span { -0.25 } else { 0.25 };
    r.centre + r.u * (up * r.span) + r.e * r.offset - r.t * plane_half_width(r)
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
    let (on_dot, on_gizmo) = under(app, proj, d, p);
    on_dot || on_gizmo
}

/// Whether `p` is on one of the dots, and whether it is on the axis's gizmo.
fn under(app: &SolveApp, proj: &Proj, d: &Dialog, p: Pos2) -> (bool, bool) {
    let (grips, on_gizmo) = match shown(app, d) {
        Some(Shown::Range(g, mut grips)) => {
            let placing = matches!(&d.kind, Kind::DeformBody(k) if k.placing);
            if let Some(at) = g.placed.as_ref().filter(|_| placing) {
                clear_of_gizmo(proj, at, &mut grips);
            }
            let on = g
                .placed
                .as_ref()
                .filter(|_| placing)
                .is_some_and(|at| place_triads(at, at.tilt[0]).iter().any(|t| crate::gizmo::contains_pointer(proj, t, p)));
            (grips, on)
        }
        Some(Shown::Ring(_, grips)) => (grips, false),
        None => return (false, false),
    };
    (grips.iter().any(|(_, w)| proj.to_screen(*w).is_some_and(|s| s.distance(p) < 11.0)), on_gizmo)
}

/// A click at `p` in the view: beside the axis's gizmo it puts that away. True where the click does
/// nothing else, so it does not take the body out of the picks: while the gizmo is shown, and on a
/// handle's dot.
pub(crate) fn dismiss(app: &mut SolveApp, proj: &Proj, p: Pos2) -> bool {
    let Some(d) = app.dialog.as_ref().filter(|d| applies(d)) else { return false };
    let shown = matches!(&d.kind, Kind::DeformBody(k) if k.placing && k.mode == BendMode::Interactive && k.op != Op::Bend);
    let (on_dot, on_gizmo) = under(app, proj, d, p);
    if let Some(Kind::DeformBody(k)) = app.dialog.as_mut().map(|d| &mut d.kind) {
        k.placing = shown && on_gizmo && !on_dot;
    }
    shown || on_dot
}

/// The two gizmos on a placed axis: the arrows that move the point it tilts about, and the rings that tilt it, the second
/// turned with the first's angle `first` so that each ring adds to its own tilt.
fn place_triads(at: &Placed, first: f64) -> [crate::gizmo::Triad; 2] {
    let [a, b, u] = at.across;
    let center = at.middle + a * at.offset[0] + b * at.offset[1] + u * at.offset[2];
    let (sin, cos) = first.det_sin_cos();
    // A turn about the axis itself changes nothing, so it has no ring.
    let rings = [true, true, false];
    let triad = |translate: bool, frame: [Vec3; 3]| crate::gizmo::Triad { center, translate, rotate: !translate, frame, axes: [true; 3], rings };
    [triad(true, [a, b, u]), triad(false, [a, b * cos + u * sin, u * cos - b * sin])]
}

/// Leaves out the dots under the gizmo's centre ball, which would take its drags: with the axis's
/// point at an end of the bodies, the range's dot there lies exactly on it. They are back once the
/// gizmo goes.
fn clear_of_gizmo(proj: &Proj, at: &Placed, grips: &mut Vec<(&'static str, Vec3)>) {
    let Some(ball) = proj.to_screen(place_triads(at, 0.0)[0].center) else { return };
    grips.retain(|(_, w)| proj.to_screen(*w).is_none_or(|s| s.distance(ball) > 14.0));
}

/// The size of the spots a click on the axis is taken by, and how far apart they lie at most (px).
const AXIS_SPOT: f32 = 12.0;

/// Takes a click on the axis's drawn range: whether the pointer is over it, and whether it was
/// clicked. Spots all along the line, there before the click, so a pen or finger that never
/// hovers hits it too. A drag there turns the view as beside it.
fn axis_click(ui: &egui::Ui, proj: &Proj, g: &Range) -> (bool, bool) {
    let at = |s: f64| proj.to_screen(g.origin + g.dir * s);
    let (Some(a), Some(b)) = (at(g.start), at(g.start + g.length)) else { return (false, false) };
    let n = (a.distance(b) / (AXIS_SPOT * 0.75)).ceil().clamp(1.0, 300.0) as usize;
    let (mut over, mut clicked) = (false, false);
    for i in 0..=n {
        let rect = egui::Rect::from_center_size(a + (b - a) * (i as f32 / n as f32), vec2(AXIS_SPOT, AXIS_SPOT));
        if !rect.intersects(proj.rect) {
            continue;
        }
        let r = crate::motion::handle(ui, rect, egui::Id::unique(("sc_deform_axis", i)), egui::Sense::click());
        over |= r.hovered();
        clicked |= r.clicked();
    }
    (over, clicked)
}

/// The gizmo that moves and tilts the axis; its drag writes the offsets and tilts. A press on one
/// of `grips` goes to that dot.
#[allow(clippy::too_many_arguments)]
fn place_handles(
    app: &SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    proj: &Proj,
    k: &mut DeformBody,
    at: &Placed,
    grips: &[(&'static str, Vec3)],
    step: f64,
    len: &dyn Fn(f64) -> String,
) {
    let [move_id, tilt_id, from_id] = ["move", "tilt", "from"].map(|n| egui::Id::unique(("sc_deform_place", n)));
    // The values the drag set out from.
    let from: Option<Placed> = ui.data(|d| d.get_temp(from_id));
    let [arrows, rings] = place_triads(at, from.unwrap_or(*at).tilt[0]);
    let press = ui.input(|i| if i.pointer.primary_down() { i.pointer.press_origin() } else { i.pointer.hover_pos() });
    let on_grip = press.is_some_and(|p| grips.iter().any(|(_, w)| proj.to_screen(*w).is_some_and(|s| s.distance(p) < 9.0)));
    let on_arrows = press.is_some_and(|p| crate::gizmo::contains_pointer(proj, &arrows, p));
    crate::gizmo::give_way(on_grip || on_arrows);
    let tilt = crate::gizmo::show_sticky_rings(ui, painter, proj, tilt_id, &rings, step);
    crate::gizmo::give_way(on_grip);
    let moved = crate::gizmo::show(ui, painter, proj, move_id, &arrows, step);
    // The arrows' and the centre's names go before a ring's under them, as their presses do.
    for (id, triad, key) in [(move_id, &arrows, "move"), (tilt_id, &rings, "tilt")] {
        let r = ui.ctx().read_response(id.with("hit"));
        let on = ui
            .input(|i| i.pointer.hover_pos().filter(|_| !i.pointer.any_down()))
            .filter(|_| r.as_ref().is_some_and(|r| r.hovered()) && !on_grip && (key == "move" || !on_arrows));
        let text = on.and_then(|p| crate::gizmo::handle_at(proj, triad, p)).and_then(|h| gizmo_label(app, at, h));
        brief_tip(ui, r.as_ref(), key, text);
    }
    let Some(drag) = moved.or(tilt) else {
        ui.data_mut(|d| d.remove::<Placed>(from_id));
        return;
    };
    let from = if drag.started { *at } else { from.unwrap_or(*at) };
    ui.data_mut(|d| {
        if drag.done {
            d.remove::<Placed>(from_id);
        } else {
            d.insert_temp(from_id, from);
        }
    });
    let [o1, o2, o3, t1, t2] = &mut k.place;
    match drag.change {
        crate::gizmo::Change::Translate(by) => {
            // Within a few pixels of the middle or a side of the bodies, exactly there.
            let near =
                if crate::tool_modifiers::manipulator_free() { 0.0 } else { crate::gizmo::mm_per_px(proj, arrows.center).unwrap_or(0.0) * 7.0 };
            for (i, text) in [o1, o2, o3].into_iter().enumerate() {
                let along = by.dot(at.across[i]);
                if along.abs() < 1e-9 && from.offset[i] == at.offset[i] {
                    continue;
                }
                let v = from.offset[i] + along;
                let stop = [0.0, at.half[i], -at.half[i]].into_iter().find(|s| (v - s).abs() < near);
                *text = match stop {
                    Some(s) => format!("{} mm", crate::dialogs_deform_body::round(s)),
                    None => len(v),
                };
            }
        }
        crate::gizmo::Change::Rotate { axis, angle } => {
            let (text, start) = if axis == 0 { (t1, from.tilt[0]) } else { (t2, from.tilt[1]) };
            *text = deg_text(start + angle);
        }
    }
}

fn polyline(proj: &Proj, pts: impl Iterator<Item = Vec3>) -> Vec<Pos2> {
    pts.filter_map(|p| proj.to_screen(p)).collect()
}

fn circle(proj: &Proj, c: Vec3, e1: Vec3, e2: Vec3, r: f64) -> Vec<Pos2> {
    polyline(
        proj,
        (0..=72).map(|i| {
            let a = i as f64 * std::f64::consts::TAU / 72.0;
            c + (e1 * det::cos(a) + e2 * det::sin(a)) * r
        }),
    )
}

fn dashed(painter: &egui::Painter, pts: &[Pos2], stroke: Stroke) {
    painter.extend(crate::ui_kit::dashed_line(pts, painter.clip_rect(), stroke, 6.0, 4.0));
}

/// How long a handle's name stays up while the pointer rests on it (s).
const TIP_TIME: f64 = 2.0;

/// Names the handle `r` under a resting pointer for [`TIP_TIME`]; `None` where the pointer is not on
/// one, so the next time starts afresh. `key` keeps the time.
fn brief_tip(ui: &egui::Ui, r: Option<&egui::Response>, key: &'static str, text: Option<String>) {
    let id = egui::Id::unique(("sc_deform_tip", key));
    let (Some(r), Some(text)) = (r, text) else {
        ui.data_mut(|d| d.remove::<(String, f64)>(id));
        return;
    };
    let now = ui.input(|i| i.time);
    let since = ui.data(|d| d.get_temp::<(String, f64)>(id)).filter(|(was, _)| *was == text).map_or(now, |(_, t)| t);
    ui.data_mut(|d| d.insert_temp(id, (text.clone(), since)));
    let left = since + TIP_TIME + f64::from(ui.style().interaction.tooltip_delay) - now;
    if left > 0.0 {
        ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(left));
        let _ = r.clone().backing_on_hover_text(text);
    }
}

/// The dialog's name for what the dot `name` sets.
fn dot_label(app: &SolveApp, name: &str) -> &'static str {
    match name {
        "deform:start" => tr!(app, "ui.deform_body.start"),
        "deform:end" => tr!(app, "ui.deform_body.end"),
        "deform:angle" => tr!(app, "ui.deform_body.angle"),
        "deform:scale" => tr!(app, "ui.deform_body.scale"),
        "deform:position" => tr!(app, "ui.deform_body.position"),
        "deform:distance" => tr!(app, "ui.deform_body.distance"),
        "deform:turn" => tr!(app, "ui.deform_body.turn"),
        _ => tr!(app, "ui.deform_body.offset"),
    }
}

/// The dialog's name for what a handle of the axis's gizmo sets; the squares have none.
fn gizmo_label(app: &SolveApp, at: &Placed, h: crate::gizmo::Handle) -> Option<String> {
    use crate::gizmo::Handle;
    let names = crate::dialogs_deform_body::place_names(at.across[2]);
    match h {
        Handle::Axis(i) => names.get(i).map(|n| tr!(app, "ui.deform_body.axis_offset", axis = *n)),
        Handle::Ring(i) => names.get(i).map(|n| tr!(app, "ui.deform_body.axis_tilt", axis = *n)),
        Handle::Ball => Some(tr!(app, "ui.deform_body.axis_origin").to_string()),
        Handle::Plane(_) => None,
    }
}

/// A dot handle at `at`: drawn, published for scenarios, and while pressed `Some`, with the pointer
/// once that has moved.
fn grip(app: &SolveApp, ui: &mut egui::Ui, painter: &egui::Painter, proj: &Proj, name: &'static str, at: Vec3, square: bool) -> Option<Option<Pos2>> {
    let t = Tokens::get();
    let s = proj.to_screen(at)?;
    crate::scenario::publish_handle(name, s);
    let r = crate::motion::handle(ui, egui::Rect::from_center_size(s, vec2(18.0, 18.0)), egui::Id::unique(("sc_deform", name)), egui::Sense::DRAG);
    let hot = r.hovered() || r.dragged();
    let resting = r.hovered() && !ui.input(|i| i.pointer.any_down());
    brief_tip(ui, Some(&r), name, resting.then(|| dot_label(app, name).to_string()));
    let col = if hot { t.accent } else { t.manipulator };
    let size = if hot { 6.5 } else { 5.0 };
    if square {
        painter.rect(
            egui::Rect::from_center_size(s, vec2(size * 2.0, size * 2.0)),
            2.0,
            col,
            Stroke::new(1.5, egui::Color32::WHITE),
            egui::StrokeKind::Middle,
        );
    } else {
        painter.circle(s, size, col, Stroke::new(1.5, egui::Color32::WHITE));
    }
    if hot {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
    if !r.dragged() {
        return None;
    }
    // A press that has not moved yet leaves the value as it was typed.
    let at = r.interact_pointer_pos().filter(|_| ui.input(|i| i.pointer.is_decidedly_dragging()));
    if at.is_some() {
        // As every other handle: Cmd then frees the drag instead of hiding the preview, and Undo
        // takes the drag back.
        crate::tool_modifiers::set_manipulator_dragging(true);
    }
    Some(at)
}

/// Where the pointer's ray meets the plane through `c` square to `n`.
fn on_plane(proj: &Proj, p: Pos2, c: Vec3, n: Vec3) -> Option<Vec3> {
    let (o, r) = proj.ray(p);
    let den = r.dot(n);
    (den.abs() > 1e-6).then(|| o + r * ((c - o).dot(n) / den))
}

/// The angle (radians) of `q` round `c` from `e1` towards `e2`, the turn nearest `near`.
fn angle_near(q: Vec3, c: Vec3, e1: Vec3, e2: Vec3, near: f64) -> f64 {
    let raw = det::atan2((q - c).dot(e2), (q - c).dot(e1));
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
        Shown::Range(g, mut grips) => {
            if let Some(at) = g.placed.as_ref().filter(|_| k.placing) {
                clear_of_gizmo(proj, at, &mut grips);
            }
            range_handles(app, ui, painter, proj, k, &g, &grips, thin, step, &len);
        }
        Shown::Ring(r, grips) => ring_handles(app, ui, painter, proj, k, &r, &grips, thin, &len),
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
    step: f64,
    len: &dyn Fn(f64) -> String,
) {
    let t = Tokens::get();
    let (e1, e2) = across(g);
    let at = |s: f64| g.origin + g.dir * s;
    let pad = 0.15 * (g.bodies.1 - g.bodies.0).abs().max(g.reach);
    let (lo, hi) = (g.bodies.0.min(g.start) - pad, g.bodies.1.max(g.start + g.length) + pad);
    dashed(painter, &polyline(proj, [at(lo), at(hi)].into_iter()), thin);
    // The range itself, solid; a click on it shows the gizmo that moves the axis.
    let (over, clicked) = if g.placed.is_some() && !k.placing { axis_click(ui, proj, g) } else { (false, false) };
    let line = if over { Stroke::new(3.5, t.accent) } else { Stroke::new(2.0, t.manipulator) };
    painter.add(Shape::line(polyline(proj, [at(g.start), at(g.start + g.length)].into_iter()), line));
    if over {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    k.placing |= clicked;
    if let Some(from) = g.placed.as_ref().filter(|_| k.placing) {
        place_handles(app, ui, painter, proj, k, from, grips, step, len);
    }
    let end = at(g.start + g.length);
    let span = (g.bodies.1 - g.bodies.0).abs();
    match k.op {
        Op::Twist => {
            let r = g.reach * TWIST_RING;
            let a = value(app, &k.angle, ValueKind::Angle).unwrap_or(0.0);
            painter.add(Shape::line(circle(proj, end, e1, e2, r), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            // The start's direction and the arc the end turns through.
            painter.add(Shape::line(polyline(proj, [end, end + e1 * r].into_iter()), thin));
            let arc = polyline(
                proj,
                (0..=48).map(|i| {
                    let s = a * f64::from(i) / 48.0;
                    end + (e1 * det::cos(s) + e2 * det::sin(s)) * r
                }),
            );
            painter.add(Shape::line(arc, Stroke::new(2.0, t.manipulator)));
        }
        _ => {
            let sc = value(app, &k.scale, ValueKind::Unitless).unwrap_or(1.0);
            let start = at(g.start);
            painter.add(Shape::line(circle(proj, start, e1, e2, g.reach), Stroke::new(1.0, t.manipulator.gamma_multiply(0.5))));
            painter.add(Shape::line(
                circle(proj, end, e1 * sc.abs(), if g.across.is_some() { e2 } else { e2 * sc.abs() }, g.reach),
                Stroke::new(1.5, t.manipulator),
            ));
        }
    }
    for (name, w) in grips {
        let Some(p) = grip(app, ui, painter, proj, name, *w, false) else { continue };
        // On to another handle: done with the axis.
        k.placing = false;
        let Some(p) = p else { continue };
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
                let (from, per) = scale_way(g, end, e2);
                if let Some(s) = crate::canvas::along(proj, p, from, e1) {
                    let mut sc = (s / per).max(0.01);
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
    app: &SolveApp,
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
        let Some(Some(p)) = grip(app, ui, painter, proj, name, *w, *name == "deform:turn") else { continue };
        match *name {
            "deform:position" => {
                if let Some(s) = crate::canvas::along(proj, p, r.middle, r.u) {
                    k.position = len(settled(s.clamp(-1.5 * r.span, 1.5 * r.span), 0.01 * r.span));
                }
            }
            "deform:distance" => {
                if let Some(s) = crate::canvas::along(proj, p, r.centre, distance_way(r)) {
                    k.distance = len(s.max(r.offset + 1e-2 * r.span));
                }
            }
            "deform:offset" => {
                if let Some(s) = crate::canvas::along(proj, p, offset_grip(r) - r.e * r.offset, r.e) {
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
