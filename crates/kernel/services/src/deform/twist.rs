//! The options of a body's twist about an axis, and their map ([`twist_map`]).

pub use scx_deform::space::bend::Limit;
pub use scx_deform::space::law::{Continuity, Law};
pub use scx_deform::space::twist::{Aligned, TwistMap, box_cover, widest_across};
use scx_deform::space::twist::{align, station};

use super::{MapFault, Result, refused};

/// Options for [`twist_body`].
///
/// Without `zero` the twist starts at `origin`, turns by nothing there and by `angle` at
/// `length` along the axis, as `profile` says. With `zero` it is steady: it turns by nothing at
/// `zero` and by `angle` more for each `length` along the axis (`profile` must be the even
/// law), over the whole body or between `limits` ([`TwistMap::steady`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TwistOptions {
    /// The point on the axis where the twist starts; with `zero`, any point on the axis.
    pub origin: [f64; 3],
    /// The axis direction; the twist runs from `origin` this way.
    pub axis: [f64; 3],
    /// How far along the axis the twist runs, in millimetres; with `zero`, the length `angle`
    /// is turned over (the rate is `angle / length`).
    pub length: f64,
    /// The angle the end turns by, in radians, right-handed about `axis` (for the even and
    /// eased laws; a formula's angle at `u` is `angle` times its value there).
    pub angle: f64,
    /// Where a steady twist turns by nothing: a plane square to the axis, a line in such a
    /// plane, or a point it goes through. `None` for a twist that starts at `origin`.
    pub zero: Option<Limit>,
    /// Where a steady twist stops, at most two (each given as `zero` is); a side with none runs
    /// on past the body. Only with `zero`.
    pub limits: Vec<Limit>,
    /// How the angle grows along the twist: a smooth law over `u`, from 0 at the start to 1 at
    /// the end ([`Law::even`] for an even twist, [`Law::eased`] to ease either end, or a
    /// formula).
    pub profile: Law,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// The twist `options` say. A steady twist with a side unlimited runs on to `cover` there
/// (the stretch of the axis, from `options.origin`, the deformed material spans), padded so
/// its end planes stay clear of that material.
///
/// # Errors
///
/// The kernel's refusal of them.
pub fn twist_map(options: &TwistOptions, cover: [f64; 2]) -> Result<TwistMap> {
    let Some(zero) = &options.zero else {
        if !options.limits.is_empty() {
            return Err(refused());
        }
        return TwistMap::with_law(
            options.origin,
            options.axis,
            options.length,
            options.angle,
            options.profile.clone(),
        )
        ;
    };
    if options.profile != Law::even() {
        return Err(refused());
    }
    let pad = 1.0 + 1e-3 * (cover[1] - cover[0]).abs();
    TwistMap::steady(
        options.origin,
        options.axis,
        zero,
        options.angle,
        options.length,
        &options.limits,
        [cover[0] - pad, cover[1] + pad],
    )
    
}

/// How far along the axis through `origin` along `axis` the plane square to it that `place` gives
/// lies: where a caller that works out a twist's own range finds a picked zero or end.
///
/// # Errors
///
/// A refusal for a place that is not finite or not square to the axis.
pub fn twist_station(origin: [f64; 3], axis: [f64; 3], place: &Limit) -> Result<f64> {
    station(origin, axis, place).map_err(|_| MapFault::new("twist", "a picked place must be a plane or line square to the twist's axis, or a point"))
}

/// How far a twist about the axis through `origin` along `axis` must turn the direction `side` to
/// line it up with `line` (a point of it and its direction), and where along the axis.
///
/// # Errors
///
/// A refusal when one of them is not finite or runs along the axis.
pub fn twist_align(
    origin: [f64; 3],
    axis: [f64; 3],
    side: [f64; 3],
    line: ([f64; 3], [f64; 3]),
) -> Result<Aligned> {
    align(origin, axis, side, line).map_err(|_| MapFault::new("twist", "the line to align to and the side aligned must not run along the twist's axis"))
}
