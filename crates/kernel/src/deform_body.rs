//! The deform features of a body: bent round an axis, tapered or twisted along one, or deformed by
//! a lattice of points and guide curves ([`crate::services`]'s `bend`, `taper`, `twist` and
//! `lattice` hold their options). scx-warp makes the body: a face the deformation starts or ends in
//! is split there, every other face is the face it was, so names and picks carry over.

use scx_brep::op::Outcome;
use scx_deform::{MapFault, SpaceMap};
use scx_num::units::Length;

use crate::body::Body;
use crate::scx::{point, vector, with_cx};
use crate::services::bend::{BendOptions, bend_map};
use crate::services::lattice::{LatticeOptions, lattice_map};
use crate::services::taper::{TaperOptions, taper_map};
use crate::services::twist::{Limit, TwistOptions, box_cover, twist_map, twist_station};
use crate::surfaces::made_body;
use crate::{KernelError, Result};

/// `target` moved by the map `make` gives for its box, with a fit `tolerance` (mm), as the body
/// `what` names.
fn deformed<M: SpaceMap>(
    target: &Body,
    what: &str,
    tolerance: f64,
    make: impl FnOnce([f64; 3], [f64; 3]) -> std::result::Result<M, MapFault>,
) -> Result<Body> {
    if crate::watch::cancelled() {
        return Err(crate::watch::cancelled_error(&what.to_lowercase()));
    }
    target.require_brep(what)?;
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(KernelError::Invalid(format!("{what}: the tolerance must be above zero")));
    }
    let body = target.scx()?;
    let b = body.bounding_box().ok_or_else(|| KernelError::Failed(format!("{what}: the body has no box")))?;
    let (lo, hi) = (b.min(), b.max());
    let failed = |e: String| KernelError::Failed(format!("{what}: {e}"));
    let map = make([lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]).map_err(|e| failed(e.to_string()))?;
    let done = with_cx(|cx| scx_warp::warp(body, &map, Length::from_mm(tolerance), cx)).map_err(|e| failed(e.to_string()))?;
    // A solid or a sheet, as the body was.
    let changes = done.changes().into_owned();
    Ok(made_body(done.into_body(), &changes, &[target])?.inherit_regularization_protection(target))
}

/// `target` bent round an axis as `options` say.
///
/// # Errors
/// The run was cancelled, or the kernel's refusal (a bend tighter than the part, a part a full
/// turn long).
pub fn bend_body(target: &Body, options: &BendOptions) -> Result<Body> {
    deformed(target, "Bend", options.tolerance, |_, _| bend_map(options))
}

/// `target` tapered along an axis as `options` say.
///
/// # Errors
/// The run was cancelled, or the kernel's refusal.
pub fn taper_body(target: &Body, options: &TaperOptions) -> Result<Body> {
    deformed(target, "Taper", options.tolerance, |_, _| taper_map(options))
}

/// `target` twisted about an axis as `options` say.
///
/// # Errors
/// The run was cancelled, or the kernel's refusal.
pub fn twist_body(target: &Body, options: &TwistOptions) -> Result<Body> {
    deformed(target, "Twist", options.tolerance, |lo, hi| twist_map(options, box_cover(options.origin, options.axis, lo, hi)))
}

/// `target` deformed by the lattice of points round it `options` describe.
///
/// # Errors
/// The run was cancelled, or the kernel's refusal (a lattice that folds).
pub fn lattice_body(target: &Body, options: &LatticeOptions) -> Result<Body> {
    deformed(target, "Lattice", options.tolerance, |_, _| lattice_map(options))
}

/// The rigid motion (a row-vector 4x4 matrix, `out = [x y z 1] · m`) that carries a body through
/// `map` at `anchor` without deforming it, and with `normal` turned to stay seated.
fn carried(what: &str, map: &dyn SpaceMap, anchor: [f64; 3], normal: Option<[f64; 3]>) -> Result<[[f64; 4]; 4]> {
    let a = scx_deform::space::carry::rigid_carry(map, point(anchor), normal).map_err(|e| KernelError::Failed(format!("{what}: {e}")))?;
    let row = |v: [f64; 3]| {
        let v = a.apply_vec(vector(v));
        [v.x, v.y, v.z, 0.0]
    };
    let t = a.apply(point([0.0; 3]));
    Ok([row([1.0, 0.0, 0.0]), row([0.0, 1.0, 0.0]), row([0.0, 0.0, 1.0]), [t.x, t.y, t.z, 1.0]])
}

/// The rigid motion (a row-vector 4x4 matrix, `out = [x y z 1] · m`) that carries a body through
/// the bend `options` at `anchor` without deforming it: moved and turned as the bend moves and
/// turns space there, and with `normal` (a seat face's outward normal) turned to stay seated on
/// the bent surface.
///
/// # Errors
/// The kernel's refusal of the options or the anchor.
pub fn bend_carry(options: &BendOptions, anchor: [f64; 3], normal: Option<[f64; 3]>) -> Result<[[f64; 4]; 4]> {
    let map = bend_map(options).map_err(|e| KernelError::Failed(format!("Bend: {e}")))?;
    carried("Bend", &map, anchor, normal)
}

/// [`bend_carry`] for a taper: the body is moved and turned, never scaled.
///
/// # Errors
/// The kernel's refusal of the options or the anchor.
pub fn taper_carry(options: &TaperOptions, anchor: [f64; 3], normal: Option<[f64; 3]>) -> Result<[[f64; 4]; 4]> {
    let map = taper_map(options).map_err(|e| KernelError::Failed(format!("Taper: {e}")))?;
    carried("Taper", &map, anchor, normal)
}

/// [`bend_carry`] for a twist.
///
/// # Errors
/// The kernel's refusal of the options or the anchor.
pub fn twist_carry(options: &TwistOptions, anchor: [f64; 3], normal: Option<[f64; 3]>) -> Result<[[f64; 4]; 4]> {
    let refused = |e| KernelError::Failed(format!("Twist: {e}"));
    // A steady twist's unlimited sides run past the anchor.
    let at = match options.zero {
        Some(_) => twist_station(options.origin, options.axis, &Limit::Point { at: anchor }).map_err(refused)?,
        None => 0.0,
    };
    let map = twist_map(options, [at, at]).map_err(refused)?;
    carried("Twist", &map, anchor, normal)
}
