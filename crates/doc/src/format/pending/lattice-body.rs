//! `FeatureKind::LatticeBody` (`body.lattice`; deform fork): deforms bodies by a lattice of control
//! points round them. It saves the bodies, `counts` (the points along X, Y and Z, 4 to 16 each),
//! `moves` (the points moved from where they rest: `at`, a point's place along each direction from
//! 0, and `by`, its displacement in millimetres; left out when there is none), `selections` (groups of
//! points kept under a `name`, their `points` given like `at`; they do not change the shape; left out
//! when there is none) and the refitting tolerance. The lattice's box is not saved: it is fitted round the bodies on every evaluation.
//!
//! Older designs do not contain `LatticeBody` features and open unchanged. The last release opens a
//! design carrying one with a newer-format warning, reads what it knows, and preserves the unknown
//! feature record on save (`crates/doc/src/newer_file.rs`).
