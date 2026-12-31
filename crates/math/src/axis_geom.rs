//! A segment of an axis past what lies along it, and turns about an axis (main's
//! `cad_geom::axis_geom`).

use solidcraft_values::{Plane, Vec2, Vec3};

use crate::plane_geom::PlaneGeom as _;
use crate::vec_geom::{Vec2Geom as _, Vec3Geom, span_along};

/// The ends of a segment of the axis through `on_axis` along `axis` (any length but zero) that
/// runs past the box `min`..`max` at both ends by the box's diagonal (at least 1). The point of
/// the axis nearest any point of the box lies on it, so whatever is in the box is as near the
/// segment as it is to the whole axis. `None` for an `axis` with no direction.
#[must_use]
pub fn segment_past_box(on_axis: Vec3, axis: Vec3, min: Vec3, max: Vec3) -> Option<(Vec3, Vec3)> {
    let unit = axis.normalized()?;
    let [near, far] = span_along(min, max, on_axis, unit);
    let past = (max - min).len().max(1.0);
    Some((on_axis + unit * (near - past), on_axis + unit * (far + past)))
}

/// Signed turn in radians from one direction to another as viewed along the axis.
/// Reversing the target uses its opposite ray. A direction parallel to the axis
/// has no projection and therefore no turn.
#[must_use]
pub fn projected_turn(axis: Vec3, from: Vec3, to: Vec3, reverse_target: bool) -> Option<f64> {
    let plane = Plane::from_normal(Vec3::ZERO, axis)?;
    let project = |v: Vec3| {
        let v = v.normalized()?;
        Vec2::new(v.dot(plane.x), v.dot(plane.y)).normalized().map(|p| plane.dir_to_world(p))
    };
    let start = project(from)?;
    let end = project(if reverse_target { -to } else { to })?;
    crate::vector::signed_unit_angle(plane.normal().into(), start.into(), end.into())
}

/// Whether directions `a` and `b` are square to each other: their dot product is within `slack`
/// of zero. For unit directions the dot product is the cosine of the angle between them, so
/// `slack` is about how far from square, in radians, they may be.
#[must_use]
pub fn is_square_to(a: Vec3, b: Vec3, slack: f64) -> bool {
    a.dot(b).abs() <= slack
}

/// How far the points `points` reach along the axis through `on_axis` along `axis` (any length
/// but zero, taken as its unit direction): the least and the most of `(p - on_axis) · unit`.
/// `None` for no points, or an `axis` with no direction ([`Vec3Geom::normalized`]).
#[must_use]
pub fn span_along_axis(points: &[Vec3], on_axis: Vec3, axis: Vec3) -> Option<[f64; 2]> {
    let unit = axis.normalized()?;
    let mut along = points.iter().map(|p| (*p - on_axis).dot(unit));
    let first = along.next()?;
    Some(along.fold([first, first], |[lo, hi], t| [lo.min(t), hi.max(t)]))
}

/// The angle (radians) of `point` round `centre` from the direction `from` towards `quarter` (unit,
/// square to each other), of its turns the one nearest `near`.
#[must_use]
pub fn turn_near(point: Vec3, centre: Vec3, (from, quarter): (Vec3, Vec3), near: f64) -> f64 {
    use std::f64::consts::TAU;
    let q = point - centre;
    let raw = crate::det::atan2(q.dot(quarter), q.dot(from));
    raw + ((near - raw) / TAU).round() * TAU
}

/// Whether the directions `a` and `b`, square to each other, run much the same way as they are seen
/// along `look`: their shadows square to it make less than a right angle.
#[must_use]
pub fn seen_alike(a: Vec3, b: Vec3, look: Vec3) -> bool {
    // The shadows' product is `a · b`, which is 0, less the product of the parts along `look`.
    a.dot(look) * b.dot(look) < 0.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn projected_turn_ignores_axial_components_and_keeps_the_sign() {
        let from = Vec3::new(2.0, 0.0, 3.0);
        let to = Vec3::new(0.0, 4.0, -5.0);
        let quarter = PI / 2.0;
        for (axis, reverse, expected) in [(Vec3::Z, false, quarter), (Vec3::Z, true, -quarter), (-Vec3::Z, false, -quarter)] {
            assert!(projected_turn(axis, from, to, reverse).is_some_and(|a| (a - expected).abs() < 1e-12));
        }
        assert_eq!(projected_turn(Vec3::Z, Vec3::Z, to, false), None);
        assert_eq!(projected_turn(Vec3::Z, from, -Vec3::Z, true), None);
    }

    /// The box (0, 0, 0)..(2, 3, 6), diagonal 7, spans 10..16 along +z from z = -10, so the
    /// segment runs from 3 to 23 along it: z = -7 to 13.
    #[test]
    fn a_segment_runs_past_a_box_by_its_diagonal() {
        let on_axis = Vec3::new(5.0, 5.0, -10.0);
        let max = Vec3::new(2.0, 3.0, 6.0);
        assert_eq!(
            segment_past_box(on_axis, Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, max),
            Some((Vec3::new(5.0, 5.0, -7.0), Vec3::new(5.0, 5.0, 13.0)))
        );
        assert_eq!(segment_past_box(on_axis, Vec3::ZERO, Vec3::ZERO, max), None);
    }
}
