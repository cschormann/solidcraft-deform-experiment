//! `FeatureKind::Inflate` (`solid.inflate`; deform fork): sketch profiles blown up into pillows. It
//! saves the sketch and its profiles, `height` (below 0 on the plane's other side), `roundness`,
//! `both_sides`, `middle` (the thickness of the layer between the sides), `rounding` (0 to 1, the
//! share of that layer's edge that is rounded), `round_back`, the fitting tolerance and, as Revolve
//! does, `operation`, `targets` and `target_features`.
//!
//! Older designs do not contain `Inflate` features and open unchanged. The last release opens a
//! design carrying one with a newer-format warning, reads what it knows, and preserves the unknown
//! feature record on save (`crates/doc/src/newer_file.rs`).
