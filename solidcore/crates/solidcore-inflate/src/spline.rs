//! Cubic B-splines on an even grid with ends held, and least squares over them.

use cad_geom::vec_geom::Vec2Geom;
use cad_values::vec::Vec2;

const D: usize = 3;

/// An even grid of knot spans over a box.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    lo: Vec2,
    step: [f64; 2],
    count: [usize; 2],
}

/// The basis functions over a point: the first one's place along each direction, the values and the
/// derivatives.
pub(crate) struct Basis {
    first: [usize; 2],
    n: [[f64; D + 1]; 2],
    d: [[f64; D + 1]; 2],
}

/// The knot at place `i` for `count` even spans from 0 to `count`.
fn knot(i: usize, count: usize) -> f64 {
    (i.saturating_sub(D)).min(count) as f64
}

/// Cubic basis functions over `x` in span `s`, and their derivatives.
#[allow(clippy::indexing_slicing)] // `k` and `r` are at most `D`
fn basis(x: f64, s: usize, count: usize) -> ([f64; D + 1], [f64; D + 1]) {
    let i = s + D;
    let mut n = [0.0; D + 1];
    let mut low = [0.0; D + 1];
    n[0] = 1.0;
    for k in 1..=D {
        if k == D {
            low = n;
        }
        let mut saved = 0.0;
        for (r, v) in n.iter_mut().enumerate().take(k) {
            let (right, left) = (knot(i + r + 1, count), knot(i + r + 1 - k, count));
            let t = *v / (right - left);
            *v = saved + (right - x) * t;
            saved = (x - left) * t;
        }
        n[k] = saved;
    }
    let mut d = [0.0; D + 1];
    for (r, out) in d.iter_mut().enumerate() {
        // N'_j = 3 (N_j^2 / (t_{j+3} - t_j) - N_{j+1}^2 / (t_{j+4} - t_{j+1})), j = i - 3 + r
        let j = i - D + r;
        let a = if r > 0 {
            low[r - 1] / (knot(j + D, count) - knot(j, count))
        } else {
            0.0
        };
        let b = if r < D {
            low[r] / (knot(j + D + 1, count) - knot(j + 1, count))
        } else {
            0.0
        };
        *out = D as f64 * (a - b);
    }
    (n, d)
}

impl Grid {
    /// `spans` along the longer side of the box, square ones, and a little room round it.
    pub fn over([lo, hi]: [Vec2; 2], spans: usize) -> Grid {
        let size = hi - lo;
        let step = size.x.max(size.y) * 1.02 / spans as f64;
        let count = |l: f64| ((l * 1.02 / step).ceil() as usize).max(4);
        let count = [count(size.x), count(size.y)];
        let mid = lo.lerp(hi, 0.5);
        let half = Vec2::new(count[0] as f64, count[1] as f64) * (step / 2.0);
        Grid {
            lo: mid - half,
            step: [step; 2],
            count,
        }
    }

    pub fn around(points: impl Iterator<Item = Vec2>, spans: usize) -> Grid {
        let (mut lo, mut hi) = (Vec2::new(f64::MAX, f64::MAX), Vec2::new(f64::MIN, f64::MIN));
        for p in points {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        Grid::over([lo, hi], spans)
    }

    pub fn span_length(&self) -> f64 {
        let [step, _] = self.step;
        step
    }

    pub fn spans(&self) -> impl Iterator<Item = (usize, usize)> + use<> {
        let [a, b] = self.count;
        (0..a).flat_map(move |i| (0..b).map(move |j| (i, j)))
    }

    pub fn cell(&self, i: usize, j: usize) -> [Vec2; 2] {
        let at = |i: usize, j: usize| {
            self.lo + Vec2::new(i as f64 * self.step[0], j as f64 * self.step[1])
        };
        [at(i, j), at(i + 1, j + 1)]
    }

    #[allow(clippy::indexing_slicing)] // `a` is 0 or 1
    pub fn basis(&self, p: Vec2) -> Basis {
        let mut b = Basis {
            first: [0; 2],
            n: [[0.0; D + 1]; 2],
            d: [[0.0; D + 1]; 2],
        };
        for (a, x) in [p.x - self.lo.x, p.y - self.lo.y].into_iter().enumerate() {
            let x = (x / self.step[a]).clamp(0.0, self.count[a] as f64);
            let s = (x as usize).min(self.count[a] - 1);
            b.first[a] = s;
            (b.n[a], b.d[a]) = basis(x, s, self.count[a]);
            for v in &mut b.d[a] {
                *v /= self.step[a];
            }
        }
        b
    }

    fn across(&self) -> [usize; 2] {
        [self.count[0] + D, self.count[1] + D]
    }

    #[allow(clippy::indexing_slicing)] // places along `u` and `v`, and at most `D` + 1 functions each; `c` has a value for each
    pub fn value(&self, c: &[f64], p: Vec2) -> f64 {
        let (b, w) = (self.basis(p), self.across()[1]);
        let mut sum = 0.0;
        for i in 0..=D {
            for j in 0..=D {
                sum += b.n[0][i] * b.n[1][j] * c[(b.first[0] + i) * w + b.first[1] + j];
            }
        }
        sum
    }

    #[allow(clippy::indexing_slicing)] // `a` is 0 or 1
    fn knots(&self, a: usize) -> Vec<f64> {
        let from = [self.lo.x, self.lo.y][a];
        (0..=self.count[a] + 2 * D)
            .map(|i| from + knot(i, self.count[a]) * self.step[a])
            .collect()
    }
}

/// Normal equations over a grid's functions: symmetric, a band below the diagonal.
#[derive(Clone)]
pub(crate) struct Normal {
    size: usize,
    wide: usize,
    across: usize,
    band: Vec<f64>,
    right: Vec<Vec<f64>>,
}

/// A function with less than this share of the greatest weight is held by its neighbours too.
const HELD: f64 = 0.05;

impl Normal {
    pub fn new(g: &Grid, sides: usize) -> Normal {
        let [a, b] = g.across();
        let wide = D * b + D + 1;
        Normal {
            size: a * b,
            wide,
            across: b,
            band: vec![0.0; a * b * wide],
            right: vec![vec![0.0; a * b]; sides],
        }
    }

    #[allow(clippy::indexing_slicing)] // `i` and `j` are functions of the grid less than `wide` apart
    fn put(&mut self, i: usize, j: usize, v: f64) {
        if i >= j {
            self.band[i * self.wide + (self.wide - 1) - (i - j)] += v;
        }
    }

    #[allow(clippy::indexing_slicing)] // `k` < 16, so both halves are below 4
    fn places(&self, b: &Basis) -> [usize; 16] {
        std::array::from_fn(|k| (b.first[0] + k / 4) * self.across + b.first[1] + k % 4)
    }

    /// `S(p) = to`, weighing `w`.
    #[allow(clippy::indexing_slicing)] // `k` < 16, so both halves are below 4
    pub fn add(&mut self, b: &Basis, to: [f64; 3], w: f64) {
        self.add_row(
            b,
            std::array::from_fn(|k| b.n[0][k / 4] * b.n[1][k % 4]),
            to,
            w,
        );
    }

    /// `S_u(p) = u` and `S_v(p) = v`, weighing `w`.
    #[allow(clippy::indexing_slicing)] // `k` < 16, so both halves are below 4
    pub fn add_slopes(&mut self, b: &Basis, [u, v]: [[f64; 3]; 2], w: f64) {
        self.add_row(
            b,
            std::array::from_fn(|k| b.d[0][k / 4] * b.n[1][k % 4]),
            u,
            w,
        );
        self.add_row(
            b,
            std::array::from_fn(|k| b.n[0][k / 4] * b.d[1][k % 4]),
            v,
            w,
        );
    }

    #[allow(clippy::indexing_slicing)] // the 16 functions over a point are functions of the grid
    fn add_row(&mut self, b: &Basis, n: [f64; 16], to: [f64; 3], w: f64) {
        let at = self.places(b);
        for i in 0..16 {
            for j in 0..=i {
                self.put(at[i], at[j], w * n[i] * n[j]);
            }
            for (r, v) in self.right.iter_mut().zip(to) {
                r[at[i]] += w * n[i] * v;
            }
        }
    }

    /// A share `w` of `∫ |∇(ω f)|² / 2 - ω f` at a point, with ω's value and gradient there.
    #[allow(clippy::indexing_slicing)] // the 16 functions over a point are functions of the grid, and there is a right side
    pub fn add_energy(&mut self, b: &Basis, value: f64, gradient: Vec2, w: f64) {
        let at = self.places(b);
        let g: [Vec2; 16] = std::array::from_fn(|k| {
            let (i, j) = (k / 4, k % 4);
            let n = b.n[0][i] * b.n[1][j];
            Vec2::new(
                gradient.x * n + value * b.d[0][i] * b.n[1][j],
                gradient.y * n + value * b.n[0][i] * b.d[1][j],
            )
        });
        for i in 0..16 {
            for j in 0..=i {
                self.put(at[i], at[j], w * g[i].dot(g[j]));
            }
            self.right[0][at[i]] += w * value * b.n[0][i / 4] * b.n[1][i % 4];
        }
    }

    /// Keeps the functions no point decides even with those beside them: `share` of the points'
    /// weight everywhere, `outside` where few or no points are.
    #[allow(clippy::indexing_slicing)] // the places run over the grid's functions
    pub fn smooth(&mut self, g: &Grid, share: f64, outside: f64) {
        let [a, b] = g.across();
        let most = (0..self.size)
            .map(|i| self.band[i * self.wide + self.wide - 1])
            .fold(0.0, f64::max);
        // The outline's weights are left out of what is shared.
        let w = share * most.min(1.0);
        // How far each function lies outside, from 0 to 1: there only its neighbours hold it.
        let held: Vec<f64> = (0..self.size)
            .map(|i| {
                (1.0 - self.band[i * self.wide + self.wide - 1] / (HELD * most.min(1.0)))
                    .clamp(0.0, 1.0)
            })
            .collect();
        let mut row = |k: [(usize, f64); 3]| {
            let out = k.iter().map(|(i, _)| held[*i]).fold(0.0, f64::max);
            let w = w + (outside * most.min(1.0) - w).max(0.0) * out * out;
            for (i, x) in k {
                for (j, y) in k {
                    self.put(i, j, w * x * y);
                }
            }
        };
        for i in 0..a {
            for j in 0..b {
                let at = |i: usize, j: usize| i * b + j;
                if i + 2 < a {
                    row([(at(i, j), 1.0), (at(i + 1, j), -2.0), (at(i + 2, j), 1.0)]);
                }
                if j + 2 < b {
                    row([(at(i, j), 1.0), (at(i, j + 1), -2.0), (at(i, j + 2), 1.0)]);
                }
            }
        }
        for i in 0..self.size {
            self.band[i * self.wide + self.wide - 1] += w * 1e-6;
        }
    }

    /// Holds the control points `at` and those beside them along the same line straight, weighing `w`
    /// of a point's full weight: where the net would fold ([`Patch::folds`]).
    pub fn straighten(&mut self, at: &[Fold], w: f64) {
        for f in at {
            let step = if f.along_u { self.across } else { 1 };
            let mid = f.i * self.across + f.j;
            let row = [(mid - step, 1.0), (mid, -2.0), (mid + step, 1.0)];
            for (i, x) in row {
                for (j, y) in row {
                    self.put(i, j, w * x * y);
                }
            }
        }
    }

    /// The solution for each right side, by Cholesky's factors.
    #[allow(clippy::indexing_slicing)] // row `i` holds the columns `i + 1 - w ..= i`, and `j`, `from` and `start` stay within
    pub fn solve(mut self) -> Option<Vec<Vec<f64>>> {
        let (n, w) = (self.size, self.wide);
        for i in 0..n {
            let from = i.saturating_sub(w - 1);
            let (done, rest) = self.band.split_at_mut(i * w);
            let row = &mut rest[..w];
            for j in from..=i {
                let start = from.max(j.saturating_sub(w - 1));
                let own = &row[start + w - 1 - i..j + w - 1 - i];
                if j < i {
                    let other = &done[j * w..(j + 1) * w];
                    let sum: f64 = dot(own, &other[start + w - 1 - j..w - 1]);
                    row[j + w - 1 - i] = (row[j + w - 1 - i] - sum) / other[w - 1];
                } else {
                    let left = row[w - 1] - dot(own, own);
                    if !(left > 0.0 && left.is_finite()) {
                        return None;
                    }
                    row[w - 1] = left.sqrt();
                }
            }
        }
        for r in &mut self.right {
            for i in 0..n {
                let from = i.saturating_sub(w - 1);
                let row = &self.band[i * w..(i + 1) * w];
                r[i] = (r[i] - dot(&r[from..i], &row[from + w - 1 - i..w - 1])) / row[w - 1];
            }
            for i in (0..n).rev() {
                let from = i.saturating_sub(w - 1);
                let row = &self.band[i * w..(i + 1) * w];
                r[i] /= row[w - 1];
                let x = r[i];
                for (v, l) in r[from..i].iter_mut().zip(&row[from + w - 1 - i..w - 1]) {
                    *v -= x * l;
                }
            }
        }
        Some(self.right)
    }
}

/// In runs of eight, so the compiler adds them side by side.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut sum = [0.0; 8];
    let (x, y) = (a.chunks_exact(8), b.chunks_exact(8));
    let rest: f64 = x
        .remainder()
        .iter()
        .zip(y.remainder())
        .map(|(p, q)| p * q)
        .sum();
    for (p, q) in x.zip(y) {
        for (s, (p, q)) in sum.iter_mut().zip(p.iter().zip(q)) {
            *s += p * q;
        }
    }
    sum.iter().sum::<f64>() + rest
}

/// A control point where the net turns back on itself, between its neighbours along `u` or `v`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Fold {
    i: usize,
    j: usize,
    along_u: bool,
}

/// The cosine of the sharpest turn between two steps of the net. SMLib refuses a surface whose net
/// turns by more than 170 degrees.
const TURN: f64 = -0.95;

/// Whether the net turns back at `b`, between `a` and `c`.
fn turns(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> bool {
    let (mut dot, mut x, mut y) = (0.0, 0.0, 0.0);
    for ((a, b), c) in a.into_iter().zip(b).zip(c) {
        let (d, e) = (b - a, c - b);
        dot += d * e;
        x += d * d;
        y += e * e;
    }
    dot < TURN * (x * y).sqrt()
}

/// A cubic B-spline surface, in the plane's coordinates and the height above it.
#[derive(Clone, Debug)]
pub struct Patch {
    grid: Grid,
    /// `points[i][j]`, i along u.
    pub points: Vec<Vec<[f64; 3]>>,
    /// The knots along `u`, clamped.
    pub u_knots: Vec<f64>,
    /// The knots along `v`, clamped.
    pub v_knots: Vec<f64>,
    /// How far it is from the shape asked for, inside, at 99 of 100 points measured.
    pub off: f64,
    /// The same along the outline.
    pub off_edge: f64,
    /// Its net still turns back on itself somewhere, so the kernel may refuse it.
    pub folded: bool,
}

impl Patch {
    #[allow(clippy::indexing_slicing)] // three solutions with a value for each of the grid's functions
    pub(crate) fn new(grid: Grid, c: &[Vec<f64>]) -> Patch {
        let [a, b] = grid.across();
        let points = (0..a)
            .map(|i| {
                (0..b)
                    .map(|j| std::array::from_fn(|k| c[k][i * b + j]))
                    .collect()
            })
            .collect();
        Patch {
            u_knots: grid.knots(0),
            v_knots: grid.knots(1),
            grid,
            points,
            off: 0.0,
            off_edge: 0.0,
            folded: false,
        }
    }

    /// Where the net turns back on itself.
    pub(crate) fn folds(&self) -> Vec<Fold> {
        let mut out = Vec::new();
        for (i, row) in self.points.iter().enumerate() {
            for (k, w) in row.windows(3).enumerate() {
                if matches!(w, [a, b, c] if turns(*a, *b, *c)) {
                    out.push(Fold {
                        i,
                        j: k + 1,
                        along_u: false,
                    });
                }
            }
        }
        for (k, w) in self.points.windows(3).enumerate() {
            if let [a, b, c] = w {
                for (j, ((a, b), c)) in a.iter().zip(b).zip(c).enumerate() {
                    if turns(*a, *b, *c) {
                        out.push(Fold {
                            i: k + 1,
                            j,
                            along_u: true,
                        });
                    }
                }
            }
        }
        out
    }

    /// The surface's point at `uv`.
    #[must_use]
    #[allow(clippy::indexing_slicing)] // the 16 functions over a point have control points
    pub fn at(&self, uv: Vec2) -> [f64; 3] {
        let b = self.grid.basis(uv);
        let mut s = [0.0; 3];
        for i in 0..=D {
            for j in 0..=D {
                let (n, p) = (
                    b.n[0][i] * b.n[1][j],
                    self.points[b.first[0] + i][b.first[1] + j],
                );
                for (s, p) in s.iter_mut().zip(p) {
                    *s += n * p;
                }
            }
        }
        s
    }
}
