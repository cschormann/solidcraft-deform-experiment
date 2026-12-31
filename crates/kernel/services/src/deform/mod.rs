//! The options of the deform features of a body (Bend, Taper, Twist, Curve/Lattice Deform) and the
//! maps of space they stand for (scx-deform). They make no body.

/// A body bent round an axis.
pub mod bend;
/// Display meshes moved by the maps, for a drag's preview.
pub mod draw;
/// A body deformed by a lattice and guide curves.
pub mod lattice;
/// Where on bodies an axis or a plane is placed.
pub mod place;
/// A body tapered along an axis.
pub mod taper;
/// A body twisted about an axis.
pub mod twist;

/// Why a map or its options are refused.
pub use scx_deform::MapFault;

type Result<T> = std::result::Result<T, MapFault>;

fn refused() -> MapFault {
    MapFault::new("deform", "an option is out of range")
}
