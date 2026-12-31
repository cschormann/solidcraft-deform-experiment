//! Where a deform's axis or plane lies on bodies (scx-deform `space::place`), in the app's vectors.
//!
//! Boxes are `(min, max)`. Directions named unit are taken as unit, not made so.

use scx_deform::space::place;
use scx_num::vector3d::Vec3 as Scx;
use solidcraft_values::{Vec2, Vec3};

fn scx(v: Vec3) -> Scx {
    Scx::new(v.x, v.y, v.z)
}

fn from(v: Scx) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn both((a, b): (Vec3, Vec3)) -> (Scx, Scx) {
    (scx(a), scx(b))
}

fn pair((a, b): (Scx, Scx)) -> (Vec3, Vec3) {
    (from(a), from(b))
}

/// A plane on a box, as [`turned_plane`] places it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnedPlane {
    /// The point it was moved to and turned about.
    pub origin: Vec3,
    /// Its own direction in the plane, unit.
    pub along: Vec3,
    /// Square to the plane, unit.
    pub normal: Vec3,
    /// The other direction in the plane, `along` x `normal`.
    pub axis: Vec3,
    /// Where the box starts and ends along `along`, from `origin`.
    pub ends: (f64, f64),
}

impl From<place::TurnedPlane> for TurnedPlane {
    fn from(p: place::TurnedPlane) -> Self {
        Self { origin: from(p.origin), along: from(p.along), normal: from(p.normal), axis: from(p.axis), ends: p.ends }
    }
}

/// A neutral plane as it bends round an axis ([`round_axis`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot {
    /// The point of the plane nearest the axis's point: it stays put.
    pub origin: Vec3,
    /// Along the part, unit.
    pub along: Vec3,
    /// Towards the axis, unit.
    pub towards: Vec3,
    /// Along the axis, unit.
    pub axis: Vec3,
    /// The axis's distance from the plane.
    pub radius: f64,
}

impl From<place::Foot> for Foot {
    fn from(p: place::Foot) -> Self {
        Self { origin: from(p.origin), along: from(p.along), towards: from(p.towards), axis: from(p.axis), radius: p.radius }
    }
}

/// The two directions an axis along the unit `u` is moved and tilted by: square to `u` and each
/// other, right-handed in the order first, second, `u`. For an axis along X, Y or Z they are the
/// other two, the positive way.
#[must_use]
pub fn place_across(u: Vec3) -> (Vec3, Vec3) {
    pair(place::place_across(scx(u)))
}

/// The two ways across the axis along the unit `u` a taper scales by: `first` (unit, square to it),
/// else [`place_across`]'s, and the one square to both.
#[must_use]
pub fn ways_across(u: Vec3, first: Option<Vec3>) -> [Vec3; 2] {
    place::ways_across(scx(u), first.map(scx)).map(from)
}

/// The turn (column-major) that brings the units `a` and `b`, square to each other, to X and Y.
#[must_use]
pub fn turn_to_xy(ways: [Vec3; 2]) -> [[f64; 4]; 4] {
    place::turn_to_xy(ways.map(scx))
}

/// The unit `way` as it runs in the plane of the units `x` and `y`: its direction there, and how
/// much of a length along that direction lies along `way`. `None` where it is square to the plane.
#[must_use]
pub fn way_in_plane(way: Vec3, x: Vec3, y: Vec3) -> Option<(Vec2, f64)> {
    place::way_in_plane(scx(way), scx(x), scx(y)).map(|(d, share)| (Vec2::new(d.x, d.y), share))
}

/// Two directions square to the unit direction `u` and to each other, fixed by `u` alone, so a turn
/// measured from the first towards the second keeps its meaning while bodies change.
#[must_use]
pub fn ring_across(u: Vec3) -> (Vec3, Vec3) {
    pair(place::ring_across(scx(u)))
}

/// The direction square to the unit `u` that is turned by `turn` (radians) from the first of
/// [`ring_across`] towards the second, and `u` x that direction.
#[must_use]
pub fn ring_ways(u: Vec3, turn: f64) -> (Vec3, Vec3) {
    pair(place::ring_ways(scx(u), turn))
}

/// The part of `way` square to the unit `dir`, made unit; `None` where it is shorter than a
/// millionth: `way` then runs along `dir`.
#[must_use]
pub fn square_across(way: Vec3, dir: Vec3) -> Option<Vec3> {
    place::square_across(scx(way), scx(dir)).map(from)
}

/// Two directions square to the unit `dir` and each other, right-handed in the order first, second,
/// `dir`: the first along `way` where there is one across `dir` ([`square_across`]), else turned by
/// `turn` (radians) from [`ring_across`]'s.
#[must_use]
pub fn across_from(dir: Vec3, way: Option<Vec3>, turn: f64) -> (Vec3, Vec3) {
    pair(place::across_from(scx(dir), way.map(scx), turn))
}

/// The parts of `v` along each of the unit directions `ways`.
#[must_use]
pub fn components<const N: usize>(v: Vec3, ways: [Vec3; N]) -> [f64; N] {
    place::components(scx(v), ways.map(scx))
}

/// An axis along the unit `u` moved by `offset` along the two directions across it
/// ([`place_across`]) and `u`, and tilted by `tilt` (radians) about the first and then the second:
/// how far the point it tilts about has moved, and its unit direction.
#[must_use]
pub fn tilted_axis(u: Vec3, offset: [f64; 3], tilt: [f64; 2]) -> (Vec3, Vec3) {
    pair(place::tilted_axis(scx(u), offset, tilt))
}

/// The two directions across `u` and `u` itself ([`place_across`]) turned by `tilt` (radians): about
/// `u` first, then the second, then the first, which is [`tilted_axis`]'s order with the turn about
/// the axis itself before it.
#[must_use]
pub fn plane_turned(u: Vec3, tilt: [f64; 3]) -> [Vec3; 3] {
    place::plane_turned(scx(u), tilt).map(from)
}

/// The tilts [`plane_turned`] takes that bring `u` onto the line along the unit `to` by the smallest
/// turn, whichever way round the line is given.
#[must_use]
pub fn tilt_along(u: Vec3, to: Vec3) -> [f64; 3] {
    place::tilt_along(scx(u), scx(to))
}

/// The plane through the middle of the box `(min, max)` along the unit `u`, facing the first of the
/// two directions across `u` ([`place_across`]) or the second (`faces_second`), moved by `offset`
/// along those two and `u`, and turned by `tilt` ([`plane_turned`]).
#[must_use]
pub fn turned_plane(around: (Vec3, Vec3), u: Vec3, faces_second: bool, offset: [f64; 3], tilt: [f64; 3]) -> TurnedPlane {
    place::turned_plane(both(around), scx(u), faces_second, offset, tilt).into()
}

/// The plane through `point` with the unit normal `normal` as a bend runs on it, for the box
/// `(min, max)`: along the unit `u` as seen in it, from the point under the middle of the box. It
/// faces the first of the two directions across `u` ([`place_across`]) or the second
/// (`faces_second`), whichever way round its normal was given.
#[must_use]
pub fn picked_plane(around: (Vec3, Vec3), u: Vec3, faces_second: bool, plane: (Vec3, Vec3)) -> TurnedPlane {
    place::picked_plane(both(around), scx(u), faces_second, both(plane)).into()
}

/// Whether the directions `a` and `b` run more against each other than square to each other.
#[must_use]
pub fn opposed(a: Vec3, b: Vec3) -> bool {
    place::opposed(scx(a), scx(b))
}

/// Whether a plane along the unit `u` that bends round the unit `axis` faces the second of the two
/// directions across `u`: as `set`, else the one a box of `size` is thinnest along
/// ([`thinnest_is_second`]), unless only the other is square to `axis`.
#[must_use]
pub fn faces_round(size: Vec3, u: Vec3, axis: Vec3, set: Option<bool>) -> bool {
    place::faces_round(scx(size), scx(u), scx(axis), set)
}

/// Where the corners of the box `(min, max)` start and end along the line through `origin` in the
/// unit direction `dir`, from `origin`.
#[must_use]
pub fn box_along(around: (Vec3, Vec3), origin: Vec3, dir: Vec3) -> (f64, f64) {
    place::box_along(both(around), scx(origin), scx(dir))
}

/// How far the farthest corner of the box `(min, max)` lies from the line through `origin` along the
/// unit `dir`.
#[must_use]
pub fn box_reach(around: (Vec3, Vec3), origin: Vec3, dir: Vec3) -> f64 {
    place::box_reach(both(around), scx(origin), scx(dir))
}

/// Whether a box of `size` is thinnest along the second of the two directions across `u`
/// ([`place_across`]). As thin both ways, the one nearer Z.
#[must_use]
pub fn thinnest_is_second(size: Vec3, u: Vec3) -> bool {
    place::thinnest_is_second(scx(size), scx(u))
}

/// `p` scaled about `centre`, by its own amount along each of X, Y and Z.
#[must_use]
pub fn scaled_about(p: Vec3, centre: Vec3, by: [f64; 3]) -> Vec3 {
    from(place::scaled_about(scx(p), scx(centre), by))
}

/// The way a bend runs along the part: square to the neutral plane's normal and the bend axis.
#[must_use]
pub fn bend_along(normal: Vec3, axis: Vec3) -> Vec3 {
    from(place::bend_along(scx(normal), scx(axis)))
}

/// The bend round the axis through `o` along the unit `d` that keeps lengths on the plane through
/// `c` with the unit normal `n`. `None` where the axis is not parallel to the plane or lies in it.
/// It takes a slightly slanted axis that [`BendMap::round_axis`](super::bend::BendMap::round_axis)
/// refuses, to have something to show while one is picked.
#[must_use]
pub fn round_axis(axis: (Vec3, Vec3), plane: (Vec3, Vec3)) -> Option<Foot> {
    place::round_axis(both(axis), both(plane)).map(Into::into)
}

/// The angle (radians) of `point` round `centre` from the direction `from` towards `quarter` (unit,
/// square to each other), of its turns the one nearest `near`.
#[must_use]
pub fn turn_near(point: Vec3, centre: Vec3, ways: (Vec3, Vec3), near: f64) -> f64 {
    place::turn_near(scx(point), scx(centre), both(ways), near)
}

/// Whether the directions `a` and `b`, square to each other, run much the same way as they are seen
/// along `look`: their shadows square to it make less than a right angle.
#[must_use]
pub fn seen_alike(a: Vec3, b: Vec3, look: Vec3) -> bool {
    place::seen_alike(scx(a), scx(b), scx(look))
}
