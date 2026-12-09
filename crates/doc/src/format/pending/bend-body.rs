//! `FeatureKind::BendBody` (`body.bend`): bends bodies round an axis, keeping lengths on a
//! neutral plane. It saves the bodies, the neutral plane, whether the bend goes to the other side
//! of the plane (`flip`), the axis direction, the radius and the refitting tolerance.
//!
//! Older designs do not contain `BendBody` features and open unchanged. The last release opens a
//! design carrying `BendBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).
