//! The options of a body's bend round an axis, and their map ([`bend_map`]).

pub use scx_deform::space::bend::{BendMap, Limit, Neutral};

use super::Result;

/// Options for [`bend_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct BendOptions {
    /// A point on the neutral plane; the line through it along the axis stays put.
    pub origin: [f64; 3],
    /// The neutral plane's normal, pointing to the side the bend axis is on.
    pub normal: [f64; 3],
    /// The bend axis direction (projected into the neutral plane).
    pub axis: [f64; 3],
    /// The radius the neutral plane is wrapped to, in millimetres.
    pub radius: f64,
    /// Where the bend starts and ends along the part: none (it bends all the way), one or two
    /// ([`BendMap::limited`]). Past a limit the part runs on straight, tangent to the bend.
    pub limits: Vec<Limit>,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

impl BendOptions {
    /// The options for the bend round the axis line through `axis_origin` along `axis_dir` that
    /// keeps lengths on `neutral`, refitting within `tolerance`: the radius is the axis's
    /// distance from the neutral plane and the bend goes towards the axis
    /// ([`BendMap::round_axis`]).
    ///
    /// # Errors
    ///
    /// The kernel's refusal of the axis and plane (not finite, not parallel to rounding, an axis
    /// in the plane, a neutral line along the axis).
    pub fn round_axis(
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        neutral: Neutral,
        tolerance: f64,
    ) -> Result<Self> {
        let map = BendMap::round_axis(axis_origin, axis_dir, neutral)?;
        Ok(Self {
            origin: map.origin(),
            normal: map.normal(),
            axis: map.axis(),
            radius: map.radius(),
            limits: Vec::new(),
            tolerance,
        })
    }
}

/// The bend `options` say.
///
/// # Errors
///
/// The kernel's refusal of them.
pub fn bend_map(options: &BendOptions) -> Result<BendMap> {
    BendMap::new(options.origin, options.normal, options.axis, options.radius)?.limited(&options.limits)
}
