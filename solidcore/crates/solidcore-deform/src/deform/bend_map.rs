//! The bend of a body round an axis ([`BendMap`]): lengths on a neutral plane are kept, material
//! on the far side of it from the axis stretches and material on the near side shrinks.
//!
//! The frame: a point `o` on the neutral plane, the plane's unit normal `n` (pointing towards the
//! bend axis), the axis direction `a` (in the plane) and `t = n x a` (along the part). A point
//! `p` with local coordinates `s = t.(p - o)`, `d = n.(p - o)`, `w = a.(p - o)` goes to
//!
//! ```text
//! p' = o + (rho sin phi) t + (R - rho cos phi) n + w a,   phi = s / R,   rho = R - d
//! ```
//!
//! so the line through `o` along `a` stays put (with its neighbourhood unturned), the neutral
//! plane (`d = 0`) wraps onto the cylinder of radius `R` about the axis `o + R n + w a`, and
//! the plane at depth `d` onto the cylinder of radius `R - d`. The map is smooth, and
//! orientation-preserving where `rho > 0` (its Jacobian determinant is `rho / R`).

use crate::blend::fillet_section::interval::{sin_cos_certified, Ivl};
use crate::deform::{Box3, Hessian3, JetEnclosure, SecondJetEnclosure, SpaceMap};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Point3;

const OP: &str = "deform::bend";

/// Largest radius or coordinate the bend takes (mm).
const MAX_EXTENT: f64 = 1e7;

/// The bend of space round an axis (module docs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BendMap {
    origin: [f64; 3],
    /// Columns of the frame: `t` (along the part), `n` (towards the axis), `a` (the axis).
    basis: [[f64; 3]; 3],
    radius: f64,
}

fn finite3(v: [f64; 3]) -> bool {
    v.iter().all(|c| c.is_finite() && c.abs() < MAX_EXTENT)
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    (l.is_finite() && l > 1e-12).then(|| [v[0] / l, v[1] / l, v[2] / l])
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn pair(i: Ivl) -> (f64, f64) {
    (i.lo, i.hi)
}

impl BendMap {
    /// The bend whose neutral plane goes through `origin` with unit normal along `normal` (the
    /// side the axis is on), whose axis runs along `axis` (projected into the plane), at neutral
    /// radius `radius`. The line through `origin` along the axis stays put.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a non-finite or out-of-range input, a zero normal, an
    /// axis along the normal, or a radius not above zero.
    pub fn new(origin: [f64; 3], normal: [f64; 3], axis: [f64; 3], radius: f64) -> Result<Self> {
        if !finite3(origin) || !finite3(normal) || !finite3(axis) {
            return Err(SolidError::invalid_input(
                OP,
                "the bend's plane or axis is not finite",
            ));
        }
        if !(radius.is_finite() && radius > 0.0 && radius < MAX_EXTENT) {
            return Err(SolidError::invalid_input(
                OP,
                "the bend radius must be above zero",
            ));
        }
        let n = unit(normal)
            .ok_or_else(|| SolidError::invalid_input(OP, "the neutral plane has no normal"))?;
        let along = dot(axis, n);
        let a = unit([
            axis[0] - along * n[0],
            axis[1] - along * n[1],
            axis[2] - along * n[2],
        ])
        .ok_or_else(|| {
            SolidError::invalid_input(
                OP,
                "the bend axis is square to the neutral plane: it must lie along the plane",
            )
        })?;
        let t = cross(n, a);
        let basis = [[t[0], n[0], a[0]], [t[1], n[1], a[1]], [t[2], n[2], a[2]]];
        Ok(Self {
            origin,
            basis,
            radius,
        })
    }

    /// The neutral radius.
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Column `c` of the frame (0 `t`, 1 `n`, 2 `a`).
    fn col(&self, c: usize) -> [f64; 3] {
        let c = c.min(2);
        [self.basis[0][c], self.basis[1][c], self.basis[2][c]]
    }

    /// The local coordinates `(s, d, w)` of `p`.
    #[must_use]
    pub fn local(&self, p: [f64; 3]) -> [f64; 3] {
        let q = [
            p[0] - self.origin[0],
            p[1] - self.origin[1],
            p[2] - self.origin[2],
        ];
        [
            dot(q, self.col(0)),
            dot(q, self.col(1)),
            dot(q, self.col(2)),
        ]
    }

    /// The local coordinates of a box, enclosed.
    fn local_box(&self, b: Box3) -> Option<[Ivl; 3]> {
        if !b
            .iter()
            .all(|(lo, hi)| lo.is_finite() && hi.is_finite() && lo <= hi)
        {
            return None;
        }
        let q: [Ivl; 3] = [0, 1, 2].map(|i| Ivl::new(b[i].0, b[i].1) - Ivl::from(self.origin[i]));
        Some([0, 1, 2].map(|c| {
            q[0] * Ivl::from(self.basis[0][c])
                + q[1] * Ivl::from(self.basis[1][c])
                + q[2] * Ivl::from(self.basis[2][c])
        }))
    }

    /// `(sin phi, cos phi, rho)` over local coordinates `x`.
    fn parts(&self, x: &[Ivl; 3]) -> (Ivl, Ivl, Ivl) {
        let r = Ivl::from(self.radius);
        let (s, c) = sin_cos_certified(x[0] / r);
        (s, c, r - x[1])
    }

    /// World vector of local components `v` (enclosed).
    fn world(&self, v: [Ivl; 3]) -> [Ivl; 3] {
        [0, 1, 2].map(|i| {
            v[0] * Ivl::from(self.basis[i][0])
                + v[1] * Ivl::from(self.basis[i][1])
                + v[2] * Ivl::from(self.basis[i][2])
        })
    }

    /// The local Jacobian (rows: the image's `t`, `n`, `a` components; columns: `s`, `d`, `w`).
    fn local_jacobian(&self, s: Ivl, c: Ivl, rho: Ivl) -> [[Ivl; 3]; 3] {
        let r = Ivl::from(self.radius);
        let (z, one) = (Ivl::from(0.0), Ivl::from(1.0));
        [[rho * c / r, z - s, z], [rho * s / r, c, z], [z, z, one]]
    }

    /// `B M Bᵀ`: a local matrix in world coordinates.
    fn to_world(&self, m: &[[Ivl; 3]; 3]) -> [[Ivl; 3]; 3] {
        let b = |i: usize, p: usize| Ivl::from(self.basis[i][p]);
        [0, 1, 2].map(|i| {
            [0, 1, 2].map(|j| {
                let mut acc = Ivl::from(0.0);
                for (p, row) in m.iter().enumerate() {
                    for (q, &v) in row.iter().enumerate() {
                        acc = acc + b(i, p) * v * b(j, q);
                    }
                }
                acc
            })
        })
    }
}

impl SpaceMap for BendMap {
    fn map_point(&self, _k: &Kernel, p: Point3) -> Result<Point3> {
        let [s, d, w] = self.local([p.x, p.y, p.z]);
        let rho = self.radius - d;
        if !(rho > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the bend is tighter than the part: some of it lies on or past the bend axis; \
                 use a larger radius, or a neutral plane nearer that side of the part",
            ));
        }
        let phi = s / self.radius;
        let local = [rho * phi.sin(), self.radius - rho * phi.cos(), w];
        let mut out = [0.0; 3];
        for (i, o) in out.iter_mut().enumerate() {
            *o = self.origin[i]
                + local[0] * self.basis[i][0]
                + local[1] * self.basis[i][1]
                + local[2] * self.basis[i][2];
        }
        if !out.iter().all(|c| c.is_finite()) {
            return Err(SolidError::invalid_input(
                OP,
                "a point bends to a non-finite one",
            ));
        }
        Ok(Point3::new(out[0], out[1], out[2]))
    }

    fn enclose_box(&self, _k: &Kernel, p_box: Box3) -> Result<Option<Box3>> {
        let Some(x) = self.local_box(p_box) else {
            return Ok(None);
        };
        let (s, c, rho) = self.parts(&x);
        let v = self.world([rho * s, Ivl::from(self.radius) - rho * c, x[2]]);
        let out = [0, 1, 2].map(|i| pair(Ivl::from(self.origin[i]) + v[i]));
        Ok(out
            .iter()
            .all(|(lo, hi)| lo.is_finite() && hi.is_finite())
            .then_some(out))
    }

    fn enclose_jet(&self, _k: &Kernel, p_box: Box3) -> Result<Option<JetEnclosure>> {
        let Some(x) = self.local_box(p_box) else {
            return Ok(None);
        };
        let (s, c, rho) = self.parts(&x);
        let j = self
            .to_world(&self.local_jacobian(s, c, rho))
            .map(|row| row.map(pair));
        if !j
            .iter()
            .flatten()
            .all(|(lo, hi)| lo.is_finite() && hi.is_finite())
        {
            return Ok(None);
        }
        // The Jacobian is enclosed over the whole box, so the mean value theorem needs no slack.
        Ok(Some((j, [(0.0, 0.0); 3])))
    }

    fn enclose_second_jet(&self, k: &Kernel, p_box: Box3) -> Result<Option<SecondJetEnclosure>> {
        let Some((j, _)) = self.enclose_jet(k, p_box)? else {
            return Ok(None);
        };
        let Some(x) = self.local_box(p_box) else {
            return Ok(None);
        };
        let (s, c, rho) = self.parts(&x);
        let r = Ivl::from(self.radius);
        let r2 = r * r;
        let z = Ivl::from(0.0);
        // Local Hessians of the image's `t` and `n` components over (s, d, w); `a`'s is zero.
        let ht = [
            [z - rho * s / r2, z - c / r, z],
            [z - c / r, z, z],
            [z, z, z],
        ];
        let hn = [[rho * c / r2, z - s / r, z], [z - s / r, z, z], [z, z, z]];
        let hl = [ht, hn, [[z; 3]; 3]];
        let b = |i: usize, p: usize| Ivl::from(self.basis[i][p]);
        let mut h: Hessian3 = [[[(0.0, 0.0); 3]; 3]; 3];
        for (i, hi) in h.iter_mut().enumerate() {
            for (jj, hij) in hi.iter_mut().enumerate() {
                for (kk, hijk) in hij.iter_mut().enumerate() {
                    let mut acc = Ivl::from(0.0);
                    for (p, hp) in hl.iter().enumerate() {
                        for (q, row) in hp.iter().enumerate() {
                            for (rr, &v) in row.iter().enumerate() {
                                acc = acc + b(i, p) * v * b(jj, q) * b(kk, rr);
                            }
                        }
                    }
                    *hijk = pair(acc);
                }
            }
        }
        if !h
            .iter()
            .flatten()
            .flatten()
            .all(|(lo, hi)| lo.is_finite() && hi.is_finite())
        {
            return Ok(None);
        }
        Ok(Some((j, h)))
    }
}

/// Refuses a part that would wrap onto itself: one whose `points` (its vertices) span a full turn
/// or more along the bend.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] when it does.
pub fn check_turn(map: &BendMap, points: impl IntoIterator<Item = [f64; 3]>) -> Result<()> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in points {
        let s = map.local(p)[0];
        lo = lo.min(s);
        hi = hi.max(s);
    }
    let turn = std::f64::consts::TAU * map.radius();
    if hi - lo >= turn {
        return Err(SolidError::invalid_input(
            OP,
            "the part spans a full turn or more along the bend at this radius, so it would \
             wrap onto itself; use a larger radius",
        ));
    }
    Ok(())
}

/// `brep` (a solid or sheet) bent by `map` ([`crate::deform::deform_brep`]), after refusing a
/// part that would wrap onto itself ([`check_turn`] on its vertices).
///
/// # Errors
///
/// Those of [`check_turn`] and [`crate::deform::deform_brep`].
pub fn bend_brep(
    k: &mut Kernel,
    brep: &crate::topology::Brep,
    map: &BendMap,
    options: &crate::deform::DeformOptions,
) -> Result<crate::topology::Brep> {
    let mut points = Vec::new();
    for v in crate::topology::brep::p1::vertices(brep, None)? {
        let p = brep.vertex(v)?.point;
        points.push([p.x, p.y, p.z]);
    }
    check_turn(map, points)?;
    crate::deform::deform_brep(k, brep, map, options)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Point3, b: [f64; 3], tol: f64) -> bool {
        (a.x - b[0]).abs() < tol && (a.y - b[1]).abs() < tol && (a.z - b[2]).abs() < tol
    }

    /// The canonical bend (plane y = 0, normal +y, axis +z, origin 0): a point at length `s`
    /// and depth `d` lands at angle `s / R` on the circle of radius `R - d` about (0, R):
    /// `(rho sin phi, R - rho cos phi)`.
    #[test]
    fn canonical_bend_points() {
        let k = Kernel::default();
        let r = 10.0;
        let m = BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], r).unwrap();
        // the fixed line
        assert!(close(
            m.map_point(&k, Point3::new(0.0, 0.0, 3.0)).unwrap(),
            [0.0, 0.0, 3.0],
            1e-12
        ));
        // a quarter turn along the neutral plane: s = pi R / 2 -> (R, R)
        let q = std::f64::consts::FRAC_PI_2 * r;
        assert!(close(
            m.map_point(&k, Point3::new(q, 0.0, 0.0)).unwrap(),
            [r, r, 0.0],
            1e-12
        ));
        // half a turn at depth -2 (away from the axis): radius 12 -> (0, R + 12)
        let h = std::f64::consts::PI * r;
        assert!(close(
            m.map_point(&k, Point3::new(h, -2.0, 1.0)).unwrap(),
            [0.0, r + 12.0, 1.0],
            1e-12
        ));
    }

    /// Lengths on the neutral plane are kept: two points `L` apart along it land on the radius-R
    /// circle an arc of `L` apart (chord `2 R sin(L / 2R)`).
    #[test]
    fn neutral_lengths_kept() {
        let k = Kernel::default();
        let r = 25.0;
        let m = BendMap::new([1.0, 2.0, 3.0], [0.0, 0.0, 2.0], [1.0, 0.0, 0.0], r).unwrap();
        // t = n x a = z x x = y
        let a = m.map_point(&k, Point3::new(1.0, 2.0, 3.0)).unwrap();
        let b = m.map_point(&k, Point3::new(1.0, 9.0, 3.0)).unwrap();
        let chord = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt();
        assert!((chord - 2.0 * r * (7.0 / (2.0 * r)).sin()).abs() < 1e-12);
    }

    /// The box, Jacobian and Hessian enclosures contain the map, its central differences and its
    /// second differences at sample points of a box.
    #[test]
    fn enclosures_contain_samples() {
        let k = Kernel::default();
        let m = BendMap::new([0.5, -1.0, 2.0], [0.3, 1.0, 0.2], [0.0, -0.2, 1.0], 12.0).unwrap();
        let bx: Box3 = [(2.0, 3.0), (-1.5, -0.5), (1.0, 2.5)];
        let out = m.enclose_box(&k, bx).unwrap().unwrap();
        let (j, h) = m.enclose_second_jet(&k, bx).unwrap().unwrap();
        let e = 1e-4;
        let f = |q: [f64; 3]| {
            let r = m.map_point(&k, Point3::new(q[0], q[1], q[2])).unwrap();
            [r.x, r.y, r.z]
        };
        for a in 0..=4 {
            for b in 0..=4 {
                for c in 0..=4 {
                    let p = [
                        2.0 + f64::from(a) / 4.0,
                        -1.5 + f64::from(b) / 4.0,
                        1.0 + 1.5 * f64::from(c) / 4.0,
                    ];
                    let v = f(p);
                    for i in 0..3 {
                        assert!(out[i].0 - 1e-9 <= v[i] && v[i] <= out[i].1 + 1e-9);
                    }
                    for col in 0..3 {
                        let (mut pp, mut pm) = (p, p);
                        pp[col] += e;
                        pm[col] -= e;
                        let (fp, fm) = (f(pp), f(pm));
                        for row in 0..3 {
                            let d = (fp[row] - fm[row]) / (2.0 * e);
                            assert!(j[row][col].0 - 1e-6 <= d && d <= j[row][col].1 + 1e-6);
                            let d2 = (fp[row] - 2.0 * v[row] + fm[row]) / (e * e);
                            assert!(
                                h[row][col][col].0 - 1e-3 <= d2 && d2 <= h[row][col][col].1 + 1e-3
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn refuses_bad_frames_and_tight_bends() {
        let k = Kernel::default();
        assert!(BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 2.0, 0.0], 5.0).is_err());
        assert!(BendMap::new([0.0; 3], [0.0; 3], [0.0, 0.0, 1.0], 5.0).is_err());
        assert!(BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 0.0).is_err());
        assert!(BendMap::new([f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 1.0).is_err());
        let m = BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 5.0).unwrap();
        assert!(m.map_point(&k, Point3::new(0.0, 6.0, 0.0)).is_err());
        // one turn at radius 5 is 31.4 mm
        assert!(check_turn(&m, [[0.0; 3], [32.0, 0.0, 0.0]]).is_err());
        assert!(check_turn(&m, [[0.0; 3], [30.0, 0.0, 0.0]]).is_ok());
    }
}
