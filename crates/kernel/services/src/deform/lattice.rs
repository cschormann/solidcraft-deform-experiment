//! The options of a body's deformation by a lattice of control points round it, its guide curves
//! and its map ([`lattice_map`]).

pub use scx_deform::space::guides::{Guide, Guides, Pivot};
pub use scx_deform::space::lattice::LatticeMap;

use super::{Result, refused};

/// The lattice's degree along each axis: cubic, so the result bends smoothly.
pub const DEGREE: usize = 3;

/// The fewest and most points along an axis.
pub const COUNTS: std::ops::RangeInclusive<usize> = DEGREE + 1..=16;

/// How far the lattice reaches past the bodies' box on each side, as a share of its size.
const PADDING: f64 = 0.02;

/// How gradually a point's lead passes from one guide curve to another, as a share of the box's diagonal.
const BLEND: f64 = 0.03;

/// Options for [`lattice_body`].
#[derive(Clone, Debug, PartialEq)]
pub struct LatticeOptions {
    /// The least corner of the box the lattice is fitted round.
    pub min: [f64; 3],
    /// The box's greatest corner.
    pub max: [f64; 3],
    /// Points along X, Y and Z.
    pub counts: [usize; 3],
    /// The points moved from where they rest: their place in the lattice and by how much, in
    /// millimetres.
    pub moves: Vec<([usize; 3], [f64; 3])>,
    /// Curves that carry the points first; the moves then come on top.
    pub guides: Vec<Guide>,
    /// Refitting tolerance in millimetres.
    pub tolerance: f64,
}

/// The guide curves of `options`, made ready.
///
/// # Errors
/// A refusal for a curve that cannot guide.
pub fn lattice_guides(options: &LatticeOptions) -> Result<Guides> {
    Guides::in_box(&options.guides, options.min, options.max, BLEND)
}

/// The lattice `options` describe.
///
/// # Errors
/// A refusal for a count outside [`COUNTS`], a point outside the lattice or a move that
/// is not finite; the map's refusal.
pub fn lattice_map(options: &LatticeOptions) -> Result<LatticeMap> {
    let finite = |v: &[f64; 3]| v.iter().all(|x| x.is_finite());
    if options.counts.iter().any(|n| !COUNTS.contains(n))
        || !finite(&options.min)
        || !finite(&options.max)
    {
        return Err(refused());
    }
    let mut map = LatticeMap::around(
        options.min,
        options.max,
        PADDING,
        [DEGREE; 3],
        options.counts,
    )
    ?;
    if !options.guides.is_empty() {
        let guides = lattice_guides(options)?;
        map.apply(|p| guides.carry(p));
    }
    for ([i, j, k], by) in &options.moves {
        if *i >= options.counts[0]
            || *j >= options.counts[1]
            || *k >= options.counts[2]
            || !finite(by)
        {
            return Err(refused());
        }
        map.move_control_point(*i, *j, *k, *by);
    }
    Ok(map)
}
