//! A planar region blown up into a pillow (deform fork), from the maths of a Grasshopper script by
//! the fork's author (`PillowInflate.cs`).
//!
//! The height follows a membrane under pressure: `-Δh = 1` inside the region and `h = 0` on its
//! outline, raised as `H (h / hmax)^p`. With `p = 1/2` a circle gives an exact ellipsoid.
//!
//! ## One smooth surface
//!
//! The result is one cubic B-spline surface `S(u, v)` over the region's box, trimmed by the
//! region's own outline, so it is a face like any other. Below `p = 1` the pillow stands upright on
//! the outline, which no height field over `(x, y)` follows. So `(u, v)` is not `(x, y)`: near the
//! outline a point at distance `t` from it goes to distance `~ t^(1/p)` ([`slid`]), which makes the
//! pillow a smooth function of `t`. On the outline nothing moves, so the outline trims the surface
//! where it lies.
//!
//! At a convex corner both sides' distances slide at once, and what vanishes on the sides does so
//! as a product: smooth up to the corner. At a reflex corner the membrane itself has a crease, which
//! the surface rounds off at the size of its knot spans.
//!
//! ## Steps
//!
//! [`Field::solve`] finds `h` as `ω v`: `ω` vanishes on the outline as the distance does, `v` is a
//! B-spline (the weighted B-spline method of Rvachev and Höllig), so `h` is zero on the outline
//! exactly and its slope there is accurate. [`Field::fit`] then fits `S` by least squares, the
//! outline weighing most, and measures how far it stays off.
#![forbid(unsafe_code)]

mod outline;
mod spline;

pub use outline::Outline;
pub use spline::Patch;

use cad_geom::det;
use cad_geom::vec_geom::Vec2Geom;
use cad_values::profile::Region2;
use cad_values::vec::Vec2;
use outline::Near;
use spline::{Grid, Normal};

/// Why a region cannot be inflated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// A height, exponent or tolerance out of range.
    Argument,
    /// A loop that is empty, open or without an inside.
    Outline,
    /// The surface could not be worked out.
    Singular,
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Refusal::Argument => "inflate: a value out of range",
            Refusal::Outline => "inflate: the profile is not a closed region",
            Refusal::Singular => "inflate: the surface could not be worked out",
        })
    }
}

impl std::error::Error for Refusal {}

/// The shape of one side, above the level its edge lies on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// The pillow's greatest height; 0 for a side that only has its edge rounded.
    pub height: f64,
    /// The exponent `p`: 0.5 upright at the edge as an ellipse is, 1 a soft membrane, less than 0.5
    /// flatter on top.
    pub roundness: f64,
    /// The height and width of the rounded edge under the pillow; 0 for none.
    pub round: f64,
}

impl Shape {
    fn check(&self) -> Result<(), Refusal> {
        let ok = self.height >= 0.0
            && self.height.is_finite()
            && self.round >= 0.0
            && self.round.is_finite()
            && (0.05..=4.0).contains(&self.roundness);
        if ok {
            Ok(())
        } else {
            Err(Refusal::Argument)
        }
    }

    /// The power the distance slides by, so the side is a smooth function of it.
    fn slide(&self) -> f64 {
        let pillow = if self.height > 0.0 {
            1.0 / self.roundness
        } else {
            1.0
        };
        let round = if self.round > 0.0 { 2.0 } else { 1.0 };
        pillow.max(round).clamp(1.0, 4.0)
    }
}

/// Where a share `t` of the band slides to: `~ t^m` at the outline and `t` itself, smoothly, at 1.
fn slid(t: f64, m: f64) -> f64 {
    if t >= 1.0 || m <= 1.0 {
        return t;
    }
    let s = 1.0 - t;
    det::powf(t.max(0.0), m) * (1.0 + (m - 1.0) * s * (1.0 + m * s / 2.0))
}

/// 0 at 0 and 1 at 1, flat at both ends.
fn step(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * t * (t * (6.0 * t - 15.0) + 10.0)
}

/// The membrane over one region.
#[derive(Clone, Debug)]
pub struct Field {
    outline: Outline,
    grid: Grid,
    v: Vec<f64>,
    max: f64,
}

/// Knot spans along the longer side of the membrane's grid.
const FIELD_SPANS: usize = 40;

impl Field {
    /// The membrane over `region`.
    ///
    /// # Errors
    /// [`Refusal::Outline`] for a region without an inside.
    pub fn solve(region: &Region2) -> Result<Field, Refusal> {
        let outline = Outline::new(region)?;
        let grid = Grid::over(outline.bounds(), FIELD_SPANS);
        let mut n = Normal::new(&grid, 1);
        // Points inside, evenly spread: 4 x 4 to a span, 12 x 12 where the outline crosses it.
        for (i, j) in grid.spans() {
            let cell = grid.cell(i, j);
            let mid = cell[0].lerp(cell[1], 0.5);
            let across = (cell[1] - cell[0]).length();
            let near = outline.distance(mid);
            if near > across / 2.0 && !outline.inside(mid) {
                continue;
            }
            let k = if near > across / 2.0 { 4 } else { 12 };
            let share = 1.0 / f64::from(k * k);
            for a in 0..k {
                for b in 0..k {
                    let p = Vec2::new(
                        cell[0].x + (cell[1].x - cell[0].x) * (f64::from(a) + 0.5) / f64::from(k),
                        cell[0].y + (cell[1].y - cell[0].y) * (f64::from(b) + 0.5) / f64::from(k),
                    );
                    // The part of the point's own square that is inside.
                    let share = if near > across / 2.0 {
                        share
                    } else {
                        let d = outline.distance(p) * if outline.inside(p) { 1.0 } else { -1.0 };
                        share * (0.5 + d * f64::from(k) / (cell[1].x - cell[0].x)).clamp(0.0, 1.0)
                    };
                    if share <= 0.0 {
                        continue;
                    }
                    // Gradients of ω N, with ω's own by differences (it is only piecewise a formula).
                    let e = across * 1e-4;
                    let w = outline.weight(p);
                    let d = |q: Vec2| (outline.weight(p + q) - outline.weight(p - q)) / (2.0 * e);
                    let g = Vec2::new(d(Vec2::new(e, 0.0)), d(Vec2::new(0.0, e)));
                    let b = grid.basis(p);
                    n.add_energy(&b, w, g, share);
                }
            }
        }
        n.smooth(&grid, 1e-9, 1e-9);
        let v = n.solve().ok_or(Refusal::Singular)?.remove(0);
        let mut field = Field {
            outline,
            grid,
            v,
            max: 0.0,
        };
        for (i, j) in field.grid.spans() {
            let c = field.grid.cell(i, j);
            for q in [c[0], c[0].lerp(c[1], 0.5)] {
                if field.outline.inside(q) {
                    field.max = field.max.max(field.height(q));
                }
            }
        }
        if field.max > 0.0 && field.max.is_finite() {
            Ok(field)
        } else {
            Err(Refusal::Outline)
        }
    }

    /// The membrane's greatest height, before [`Shape::height`] scales it.
    #[must_use]
    pub fn max(&self) -> f64 {
        self.max
    }

    /// The region's outline.
    #[must_use]
    pub fn outline(&self) -> &Outline {
        &self.outline
    }

    /// The membrane's height at `p` inside the region.
    #[must_use]
    pub fn height(&self, p: Vec2) -> f64 {
        (self.outline.weight(p) * self.grid.value(&self.v, p)).max(0.0)
    }

    /// The point of the side at `(u, v) = p` in or on the region, with `max` the greatest height
    /// over all the regions raised together.
    #[must_use]
    pub fn point(&self, p: Vec2, shape: &Shape, max: f64) -> [f64; 3] {
        let near = self.outline.near(p);
        let q = slide(&self.outline, p, &near, shape.slide());
        let h = self.height(q);
        let mut z = if shape.height > 0.0 {
            shape.height * det::powf((h / max).max(0.0), shape.roundness)
        } else {
            0.0
        };
        if shape.round > 0.0 {
            let up: f64 = self
                .outline
                .near(q)
                .iter()
                .map(|n| {
                    let left = (1.0 - n.d / shape.round.min(n.band)).max(0.0);
                    (1.0 - left * left * left).max(0.0).sqrt()
                })
                .product();
            z += shape.round * up;
        }
        [q.x, q.y, z]
    }

    /// The side as one surface over the parameters `to_plane` takes to the plane, within
    /// `tolerance` where the outline allows.
    ///
    /// # Errors
    /// [`Refusal::Argument`] for values out of range, [`Refusal::Singular`] when nothing fits.
    pub fn fit(
        &self,
        shape: &Shape,
        max: f64,
        frame: &Frame,
        tolerance: f64,
        most: usize,
    ) -> Result<Patch, Refusal> {
        shape.check()?;
        if !(tolerance > 0.0 && max > 0.0) {
            return Err(Refusal::Argument);
        }
        let mut best: Option<Patch> = None;
        let mut stalled = 0;
        let mut want = 0.0;
        for spans in [16, 24, 36, 54, 80, 120] {
            if spans > most && best.is_some() {
                break;
            }
            // Those surely too few are passed over.
            if f64::from(spans as u32) < want && spans * 3 / 2 <= most {
                continue;
            }
            let made = self.fit_with(shape, max, frame, spans)?;
            let worst = made.off_edge.max(made.off);
            if worst <= tolerance && !made.folded {
                return Ok(made);
            }
            want = f64::from(spans as u32) * det::cbrt(worst / tolerance);
            // More spans help no further at a reflex corner's crease.
            stalled = if best
                .as_ref()
                .is_some_and(|b| made.off_edge <= tolerance && made.off > b.off * 0.8)
            {
                stalled + 1
            } else {
                0
            };
            if best.as_ref().is_none_or(|b| {
                (made.folded, made.off_edge + made.off) < (b.folded, b.off_edge + b.off)
            }) {
                best = Some(made);
            }
            if stalled == 2 {
                break;
            }
        }
        best.ok_or(Refusal::Singular)
    }

    fn fit_with(
        &self,
        shape: &Shape,
        max: f64,
        frame: &Frame,
        spans: usize,
    ) -> Result<Patch, Refusal> {
        const K: i32 = 3;
        let corners = self
            .outline
            .polygon()
            .into_iter()
            .map(|p| frame.of_plane(p));
        let grid = Grid::around(corners, spans);
        let mut n = Normal::new(&grid, 3);
        let mut points = Vec::new();
        for (i, j) in grid.spans() {
            let c = grid.cell(i, j);
            for a in 0..K {
                for down in 0..K {
                    let uv = Vec2::new(
                        c[0].x + (c[1].x - c[0].x) * (f64::from(a) + 0.5) / f64::from(K),
                        c[0].y + (c[1].y - c[0].y) * (f64::from(down) + 0.5) / f64::from(K),
                    );
                    let p = frame.to_plane(uv);
                    if self.outline.inside(p) {
                        let s = self.point(p, shape, max);
                        let b = grid.basis(uv);
                        n.add(&b, s, 1.0 / f64::from(K * K));
                        // Every other point gives its slopes.
                        if (a + down) % 2 == 0 {
                            let e = grid.span_length() * 1e-3;
                            let slope = |d: Vec2| {
                                let to = self.point(frame.to_plane(uv + d), shape, max);
                                along(to, s).map(|d| d / e)
                            };
                            n.add_slopes(
                                &b,
                                [slope(Vec2::new(e, 0.0)), slope(Vec2::new(0.0, e))],
                                SLOPES * grid.span_length() * grid.span_length() / 5.0,
                            );
                        }
                        points.push((uv, s));
                    }
                }
            }
        }
        // The outline, held firmly: its points stay where they are.
        let gap = grid.span_length() * frame.scale() / 4.0;
        let mut edge = Vec::new();
        for p in self.outline.walk(gap) {
            let uv = frame.of_plane(p);
            n.add(&grid.basis(uv), [p.x, p.y, 0.0], 1e3);
            edge.push((uv, [p.x, p.y, 0.0]));
        }
        n.smooth(&grid, 1e-7, 1e-3);
        // Past an upright edge the surface curls back, which nobody sees but the kernel refuses where
        // it folds: near sharp tips. There the net is held straight, ever more firmly.
        let mut patch = Patch::new(grid.clone(), &n.clone().solve().ok_or(Refusal::Singular)?);
        let mut folds = patch.folds();
        let mut firm = 1e-2;
        for _ in 0..UNFOLD {
            if folds.is_empty() {
                break;
            }
            n.straighten(&folds, firm);
            firm *= 2.0;
            patch = Patch::new(grid.clone(), &n.clone().solve().ok_or(Refusal::Singular)?);
            folds = patch.folds();
        }
        patch.folded = !folds.is_empty();
        let off = |list: &[(Vec2, [f64; 3])]| {
            list.iter()
                .map(|(uv, s)| gap3(patch.at(*uv), *s))
                .fold(0.0, f64::max)
        };
        let between: Vec<(Vec2, [f64; 3])> = self
            .outline
            .walk(gap / 2.7)
            .into_iter()
            .map(|p| (frame.of_plane(p), [p.x, p.y, 0.0]))
            .collect();
        // Inside, all but the worst hundredth: a crease at a reflex corner is always rounded off.
        let mut inside: Vec<f64> = points
            .iter()
            .map(|(uv, s)| gap3(patch.at(*uv), *s))
            .collect();
        inside.sort_by(f64::total_cmp);
        let on = inside.get(inside.len() * 99 / 100).copied().unwrap_or(0.0);
        let off_edge = off(&edge).max(off(&between));
        patch.off = on;
        patch.off_edge = off_edge;
        Ok(patch)
    }
}

fn gap3(a: [f64; 3], b: [f64; 3]) -> f64 {
    along(a, b).iter().map(|d| d * d).sum::<f64>().sqrt()
}

/// `a - b`.
fn along([a, b, c]: [f64; 3], [x, y, z]: [f64; 3]) -> [f64; 3] {
    [a - x, b - y, c - z]
}

/// How a face's own `(u, v)` lie on the region's plane: `origin + u a + v b`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Where `(0, 0)` lies.
    pub origin: Vec2,
    /// A step along `u`.
    pub u: Vec2,
    /// A step along `v`.
    pub v: Vec2,
}

impl Frame {
    /// The plane's own coordinates.
    pub const PLANE: Frame = Frame {
        origin: Vec2::ZERO,
        u: Vec2::X,
        v: Vec2::Y,
    };

    fn to_plane(self, uv: Vec2) -> Vec2 {
        self.origin + self.u * uv.x + self.v * uv.y
    }

    fn of_plane(self, p: Vec2) -> Vec2 {
        let (d, q) = (self.u.cross(self.v), p - self.origin);
        Vec2::new(q.cross(self.v) / d, self.u.cross(q) / d)
    }

    fn scale(self) -> f64 {
        self.u.length().max(self.v.length())
    }
}

/// How often a folded net is straightened and solved again.
const UNFOLD: usize = 12;

/// How much the fit follows the side's slopes next to its points: ripples show in its shading.
const SLOPES: f64 = 1.0;

/// `p` slid towards the sides it is near ([`slid`]). A point on a side stays where it is.
fn slide(o: &Outline, p: Vec2, near: &[Near], m: f64) -> Vec2 {
    if m <= 1.0 {
        return p;
    }
    let by = |n: &Near| n.d - n.band * slid(n.d / n.band, m);
    match near {
        [] => p,
        [a] => p - a.n * by(a),
        [a, b, ..] => {
            // On the other side nothing moves, near it points move along it, and away from it
            // square to their own. What counts is which side is nearer: so right into the corner
            // every side has its full slide beside it.
            let share = |a: &Near, b: &Near| {
                let (x, y) = (a.d / a.band, b.d / b.band);
                1.0 - x * x / (x * x + y * y).max(1e-300) * (1.0 - step(y))
            };
            let along = |a: &Near, b: &Near| {
                let t = Vec2::new(-b.n.y, b.n.x);
                let c = t.dot(a.n);
                if c.abs() < 0.2 {
                    a.n
                } else {
                    (t * (1.0 / c)).lerp(a.n, step(b.d / b.band))
                }
            };
            let (x, y) = (by(a) * share(a, b), by(b) * share(b, a));
            let mut q = p - along(a, b) * x - along(b, a) * y;
            // Curved sides: back to the distances meant, the nearer the side the more exactly. Both
            // sides at once, so nothing jumps where the nearer one changes.
            for _ in 0..3 {
                let off = |s: &Near, by: f64| {
                    o.side(s.side, q)
                        .map(|now| (now.n, ((s.d - by) - now.d) * (1.0 - step(s.d / s.band))))
                };
                let (Some((na, da)), Some((nb, db))) = (off(a, x), off(b, y)) else {
                    break;
                };
                let (one, g) = (1.0 + 1e-2, na.dot(nb));
                let det = one * one - g * g;
                q = q + na * ((one * da - g * db) / det) + nb * ((one * db - g * da) / det);
            }
            q
        }
    }
}

#[cfg(test)]
mod tests;
