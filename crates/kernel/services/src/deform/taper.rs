//! The options of a body's taper along an axis, and their map ([`taper_map`]).

pub use scx_deform::space::law::{Continuity, Law};
pub use scx_deform::space::taper::TaperMap;

use super::{Result, refused};

/// Options for [`taper_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct TaperOptions {
    /// The point on the axis where the taper starts.
    pub origin: [f64; 3],
    /// The axis direction; the taper runs from `origin` this way.
    pub axis: [f64; 3],
    /// The one direction across the axis to scale (square to `axis`), for a wedge; `None` to
    /// scale both ways across it.
    pub direction: Option<[f64; 3]>,
    /// The end slice's size as a ratio of the start slice's the other way across the axis, square
    /// to `direction` (which it needs); `None` leaves that way as it is.
    pub scale_across: Option<f64>,
    /// How far along the axis the taper runs, in millimetres.
    pub length: f64,
    /// The end slice's size as a ratio of the start slice's (above zero; for the even and
    /// eased laws; a formula's scale at `u` is `1 + (scale - 1)` times its value there).
    pub scale: f64,
    /// How the scale changes along the taper: a smooth law over `u`, from 0 at the start to 1
    /// at the end ([`Law::even`] for an even taper, [`Law::eased`] to ease either end, or a
    /// formula).
    pub profile: Law,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// The kernel's map for `options`.
///
/// # Errors
///
/// The kernel's refusal of them.
pub fn taper_map(options: &TaperOptions) -> Result<TaperMap> {
    let map = TaperMap::with_law(
        options.origin,
        options.axis,
        options.direction,
        options.length,
        options.scale,
        options.profile.clone(),
    )
    ?;
    match options.scale_across {
        None => Ok(map),
        Some(_) if options.direction.is_none() => Err(refused()),
        Some(scale) => map.scaled_across(scale),
    }
}
