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
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::Surface;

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

/// Component `i` of `v`, NaN past its end (which every comparison refuses).
fn comp(v: [f64; 3], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(f64::NAN)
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
        self.basis.map(|row| row.get(c).copied().unwrap_or(0.0))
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
        let [(x0, x1), (y0, y1), (z0, z1)] = b;
        let [ox, oy, oz] = self.origin;
        let q = [
            Ivl::new(x0, x1) - Ivl::from(ox),
            Ivl::new(y0, y1) - Ivl::from(oy),
            Ivl::new(z0, z1) - Ivl::from(oz),
        ];
        Some([0, 1, 2].map(|c| {
            let [b0, b1, b2] = self.col(c);
            q[0] * Ivl::from(b0) + q[1] * Ivl::from(b1) + q[2] * Ivl::from(b2)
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
        self.basis
            .map(|[b0, b1, b2]| v[0] * Ivl::from(b0) + v[1] * Ivl::from(b1) + v[2] * Ivl::from(b2))
    }

    /// The local Jacobian (rows: the image's `t`, `n`, `a` components; columns: `s`, `d`, `w`).
    fn local_jacobian(&self, s: Ivl, c: Ivl, rho: Ivl) -> [[Ivl; 3]; 3] {
        let r = Ivl::from(self.radius);
        let (z, one) = (Ivl::from(0.0), Ivl::from(1.0));
        [[rho * c / r, z - s, z], [rho * s / r, c, z], [z, z, one]]
    }

    /// `B M Bᵀ`: a local matrix in world coordinates.
    fn in_world(&self, m: &[[Ivl; 3]; 3]) -> [[Ivl; 3]; 3] {
        let b = |i: usize, p: usize| {
            Ivl::from(
                self.basis
                    .get(i)
                    .and_then(|row| row.get(p))
                    .copied()
                    .unwrap_or(0.0),
            )
        };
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
        if rho.is_nan() || rho <= 0.0 {
            return Err(SolidError::invalid_input(
                OP,
                "the bend is tighter than the part: some of it lies on or past the bend axis; \
                 use a larger radius, or a neutral plane nearer that side of the part",
            ));
        }
        let phi = s / self.radius;
        let local = [rho * det::sin(phi), self.radius - rho * det::cos(phi), w];
        let mut out = [0.0; 3];
        for ((o, origin), [b0, b1, b2]) in out.iter_mut().zip(self.origin).zip(self.basis) {
            *o = origin + local[0] * b0 + local[1] * b1 + local[2] * b2;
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
        let [o0, o1, o2] = self.origin;
        let [v0, v1, v2] = v;
        let out = [
            pair(Ivl::from(o0) + v0),
            pair(Ivl::from(o1) + v1),
            pair(Ivl::from(o2) + v2),
        ];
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
            .in_world(&self.local_jacobian(s, c, rho))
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
        let b = |i: usize, p: usize| {
            Ivl::from(
                self.basis
                    .get(i)
                    .and_then(|row| row.get(p))
                    .copied()
                    .unwrap_or(0.0),
            )
        };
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

    /// A flat face that keeps one local coordinate ([`BendMap::exact_image`]): its exact image,
    /// a cylinder about the axis or a plane. Anything this route
    /// cannot do (but a stop the caller asked for) leaves the face to the refit.
    fn exact_surface(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
    ) -> Result<Option<Surface>> {
        match self.exact_image(k, surface, domain) {
            Err(e) if e.is_cancelled() => Err(e),
            Err(_) => Ok(None),
            Ok(image) => Ok(image),
        }
    }

    /// The neutral plane's normal `n` and the axis `a`: for fixed `s` and `w` the image is
    /// affine in the depth `d`, and `w` only moves it along `a`. Its Jacobian, in the orthonormal frames `(t, n, a)` and `(turned t, turned n, a)`,
    /// scales by `rho / R`, `1` and `1`, so `L = max(1, |rho| / R)` over the box's depths.
    fn straight_directions(&self, k: &Kernel, p_box: Box3) -> Result<Option<(Vec<[f64; 3]>, f64)>> {
        k.check_cancelled(OP)?;
        let n = self.col(1);
        let (mut d_lo, mut d_hi) = (0.0_f64, 0.0_f64);
        for (((lo, hi), ni), oi) in p_box.into_iter().zip(n).zip(self.origin) {
            let (a, b) = (ni * (lo - oi), ni * (hi - oi));
            d_lo += a.min(b);
            d_hi += a.max(b);
        }
        let r = self.radius;
        let rho = (r - d_lo).abs().max((r - d_hi).abs());
        let lip = (rho / r).max(1.0) * (1.0 + 1e-9);
        let dirs = vec![n, self.col(2)];
        Ok((lip.is_finite() && d_lo.is_finite() && d_hi.is_finite()).then_some((dirs, lip)))
    }
}

/// Samples per side of the grids the exact route reads a face and checks its image on.
const EXACT_SAMPLES: u32 = 6;

impl BendMap {
    /// The exact image of `surface` over `domain` when the surface keeps one local coordinate
    /// there: at a constant depth `d` (parallel to the neutral plane) it wraps onto the cylinder
    /// of radius `R - d` about the axis; at a constant `w` (square to the axis) it stays in its
    /// plane; at a constant `s` (square to the part) it turns into the plane through the axis
    /// at angle `s / R`. The image is made as that cylinder or plane, sized to the bent face,
    /// and taken only when every sample of it keeps the invariant (the radius, `w`, or the
    /// plane), its normal points where the map takes the face's, and it covers the bent
    /// samples of the face in angle, radius and `w`.
    fn exact_image(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
    ) -> Result<Option<Surface>> {
        let n_s = f64::from(EXACT_SAMPLES);
        let grid = |i: u32, j: u32| (f64::from(i) / n_s, f64::from(j) / n_s);
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        let mut bent = Vec::new();
        for i in 0..=EXACT_SAMPLES {
            for j in 0..=EXACT_SAMPLES {
                let (si, tj) = grid(i, j);
                let p = surface.evaluate_point(k, domain.evaluate(si, tj))?;
                let l = self.local([p.x, p.y, p.z]);
                for ((lc, hc), v) in lo.iter_mut().zip(hi.iter_mut()).zip(l) {
                    *lc = lc.min(v);
                    *hc = hc.max(v);
                }
                bent.push(self.map_point(k, p)?);
            }
        }
        if !lo.iter().chain(hi.iter()).all(|v| v.is_finite()) {
            return Ok(None);
        }
        let r = self.radius;
        let reach = lo.iter().chain(hi.iter()).fold(r, |m, v| m.max(v.abs()));
        let eps = 1e-9 * (1.0 + reach);
        let Some(kept) = (0..3).find(|&c| comp(hi, c) - comp(lo, c) <= eps) else {
            return Ok(None);
        };
        let value = 0.5 * (comp(lo, kept) + comp(hi, kept));
        // The far side of the axis has no image (`rho <= 0`): the map refuses it elsewhere.
        if hi[1] >= r {
            return Ok(None);
        }
        // Where the map takes the face's normal, in local components (t, n, a).
        let normal =
            surface.evaluate_normal(k, domain.evaluate(0.5, 0.5), Side::Left, Side::Left)?;
        let normal = self.local_vector([normal.x, normal.y, normal.z]);
        if comp(normal, kept).abs().is_nan() || comp(normal, kept).abs() < 0.5 * norm(normal) {
            return Ok(None);
        }

        let (o, t, n, a) = (self.origin, self.col(0), self.col(1), self.col(2));
        let centre = [o[0] + r * n[0], o[1] + r * n[1], o[2] + r * n[2]];
        // The radial direction at angle `f` (from `-n` towards `t`) and its turn.
        let radial = |f: f64| combine(&[(-det::cos(f), n), (det::sin(f), t)]);
        let turn = |f: f64| combine(&[(det::sin(f), n), (det::cos(f), t)]);
        let at = |offsets: &[(f64, [f64; 3])]| {
            let d = combine(offsets);
            Point3::new(centre[0] + d[0], centre[1] + d[1], centre[2] + d[2])
        };
        let vec = |v: [f64; 3]| Vec3::new(v[0], v[1], v[2]);
        let (phi0, phi1) = (lo[0] / r, hi[0] / r);
        let (rho0, rho1) = (r - hi[1], r - lo[1]);
        let (w0, w1) = (lo[2], hi[2]);
        let sign = comp(normal, kept).signum();
        let mut frame = Axis2Placement::default();
        let mut extent = Extent2d::default();
        let (mut image, expected): (Surface, [f64; 3]) = match kept {
            1 => {
                if phi1 - phi0 >= std::f64::consts::TAU {
                    return Ok(None);
                }
                frame.set_canonical(at(&[(w0, a)]), vec(radial(phi0)), vec(turn(phi0)))?;
                let mut cylinder = Cone::create_canonical_cylinder(k, &frame, r - value)?;
                extent.set_min_max_coords(0.0, 0.0, (phi1 - phi0).to_degrees(), w1 - w0)?;
                cylinder.adjust_step_uv_domain(k, &extent)?;
                // A face whose normal pointed to the axis (+n) still does: inwards.
                let mid = 0.5 * (phi0 + phi1);
                (cylinder.into(), scale(-sign, radial(mid)))
            }
            2 => {
                // The bent face lies in the annular sector; its box in (radial(0), turn(0)).
                let mut angles = vec![phi0, phi1];
                for q in [-1.0, 0.0, 1.0, 2.0] {
                    let f = q * std::f64::consts::FRAC_PI_2;
                    if f > phi0 && f < phi1 {
                        angles.push(f);
                    }
                }
                let (mut xl, mut xh, mut yl, mut yh) = (
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                );
                for f in angles {
                    let (sf, cf) = (det::sin(f), det::cos(f));
                    for rho in [rho0, rho1] {
                        xl = xl.min(rho * cf);
                        xh = xh.max(rho * cf);
                        yl = yl.min(rho * sf);
                        yh = yh.max(rho * sf);
                    }
                }
                frame.set_canonical(
                    at(&[(value, a), (xl, radial(0.0)), (yl, turn(0.0))]),
                    vec(radial(0.0)),
                    vec(turn(0.0)),
                )?;
                let mut plane = Plane::create_canonical(&frame)?;
                extent.set_min_max_coords(0.0, 0.0, xh - xl, yh - yl)?;
                plane.adjust_step_uv_domain(&extent)?;
                (plane.into(), scale(sign, a))
            }
            _ => {
                let phi = value / r;
                frame.set_canonical(
                    at(&[(rho0, radial(phi)), (w0, a)]),
                    vec(radial(phi)),
                    vec(a),
                )?;
                let mut plane = Plane::create_canonical(&frame)?;
                extent.set_min_max_coords(0.0, 0.0, rho1 - rho0, w1 - w0)?;
                plane.adjust_step_uv_domain(&extent)?;
                (plane.into(), scale(sign, turn(phi)))
            }
        };
        let image_domain = image.natural_uv_domain_with_nurb(k)?;
        let centre_normal =
            image.evaluate_normal(k, image_domain.evaluate(0.5, 0.5), Side::Left, Side::Left)?;
        if dot(
            [centre_normal.x, centre_normal.y, centre_normal.z],
            expected,
        ) < 0.0
        {
            image.reverse(k, SurfParamType::U)?;
        }

        // Check the image: every sample keeps the invariant with its normal where the map takes
        // the face's, and its samples span the bent face's in angle, radius and `w`.
        let image_domain = image.natural_uv_domain_with_nurb(k)?;
        let phi = value / r;
        let (mut span_lo, mut span_hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for i in 0..=EXACT_SAMPLES {
            for j in 0..=EXACT_SAMPLES {
                let (si, tj) = grid(i, j);
                let uv = image_domain.evaluate(si, tj);
                let q = image.evaluate_point(k, uv)?;
                let [s, d, w] = self.local([q.x, q.y, q.z]);
                let rho = r - d;
                let qn = image.evaluate_normal(k, uv, Side::Left, Side::Left)?;
                let qn = self.local_vector([qn.x, qn.y, qn.z]);
                let (off, towards) = match kept {
                    1 => ((det::hypot(s, rho) - (r - value)).abs(), [-s, rho, 0.0]),
                    2 => ((w - value).abs(), [0.0, 0.0, 1.0]),
                    _ => (
                        (s * det::cos(phi) - rho * det::sin(phi)).abs(),
                        [det::cos(phi), det::sin(phi), 0.0],
                    ),
                };
                let along = dot(qn, towards);
                if !(off <= eps
                    && along.abs() >= 0.5 * norm(qn) * norm(towards)
                    && along.signum() == sign)
                {
                    return Ok(None);
                }
                let c = self.bend_coordinates(q);
                for ((lm, hm), v) in span_lo.iter_mut().zip(span_hi.iter_mut()).zip(c) {
                    *lm = lm.min(v);
                    *hm = hm.max(v);
                }
            }
        }
        for p in bent {
            let c = self.bend_coordinates(p);
            // The angle's slack is a length `eps` at the face's largest radius.
            let slack = [eps / rho0.max(eps), eps, eps];
            let outside = c
                .into_iter()
                .zip(slack)
                .zip(span_lo.into_iter().zip(span_hi))
                .any(|((v, e), (l, h))| v < l - e || v > h + e);
            if outside {
                return Ok(None);
            }
        }
        Ok(Some(image))
    }

    /// The angle about the axis (from `-n` towards `t`), the distance from the axis and the
    /// `w` of the bent point `p`.
    fn bend_coordinates(&self, p: Point3) -> [f64; 3] {
        let [s, d, w] = self.local([p.x, p.y, p.z]);
        let rho = self.radius - d;
        [det::atan2(s, rho), det::hypot(s, rho), w]
    }

    /// The local components `(t, n, a)` of the world vector `v`.
    fn local_vector(&self, v: [f64; 3]) -> [f64; 3] {
        [
            dot(v, self.col(0)),
            dot(v, self.col(1)),
            dot(v, self.col(2)),
        ]
    }
}

fn norm(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

fn scale(f: f64, v: [f64; 3]) -> [f64; 3] {
    [f * v[0], f * v[1], f * v[2]]
}

/// The sum of the scaled vectors `terms`.
fn combine(terms: &[(f64, [f64; 3])]) -> [f64; 3] {
    terms.iter().fold([0.0; 3], |acc, (f, v)| {
        [acc[0] + f * v[0], acc[1] + f * v[1], acc[2] + f * v[2]]
    })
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
        let chord =
            ((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z))
                .sqrt();
        assert!((chord - 2.0 * r * det::sin(7.0 / (2.0 * r))).abs() < 1e-12);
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

    /// A plate's flat faces bend exactly, with no refit: its faces parallel to the neutral
    /// plane become cylinders about the axis (radii 30 and 31.2), its sides square to the axis
    /// stay planes and its ends become planes through the axis. The 20 x 1.2 x 8 plate lies
    /// between radii 30 and 31.2, so its volume is `20 * 8 * 1.2 * (1 + 0.6 / 30)` (Pappus) to
    /// the integrator's accuracy, far inside the tolerance a refit would have.
    #[test]
    fn a_plates_flat_faces_bend_exactly() {
        use crate::kernel::KernelOptions;
        use crate::mass::integrator::properties::brep_volume_default;
        use crate::primitive::api_primitives::create_box;
        use crate::surface::surface::p2::SurfaceKind;
        use crate::topology::brep::p1::faces as brep_faces;

        let mut k = Kernel::new(&KernelOptions::default());
        let plate = create_box(&mut k, Point3::new(0.0, -1.2, -4.0), 20.0, 1.2, 8.0).unwrap();
        let m = BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 30.0).unwrap();
        let options = crate::deform::DeformOptions {
            tolerance: 0.005,
            faces: None,
        };
        let mut bent = bend_brep(&mut k, &plate, &m, &options).unwrap();
        // The images are true cylinders and planes, and every point of the top and bottom faces is on the
        // cylinders of radius 30 and 31.2 round the axis (x = 0, y = 30), and every point of the
        // side faces stays at z = -4 or 4, far closer than a 0.005 mm refit would put them.
        let (mut round, mut flat, mut cylinders, mut planes) = (0, 0, 0, 0);
        for f in brep_faces(&bent, None).unwrap() {
            let surface = bent.face(f).unwrap().surface.clone().unwrap();
            match surface.kind() {
                SurfaceKind::Cone(_) => cylinders += 1,
                SurfaceKind::Plane(_) => planes += 1,
                _ => {}
            }
            let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
            let points: Vec<Point3> = (0..=8)
                .flat_map(|i| (0..=8).map(move |j| (f64::from(i) / 8.0, f64::from(j) / 8.0)))
                .map(|(s, t)| surface.evaluate_point(&k, domain.evaluate(s, t)).unwrap())
                .collect();
            let on = |test: &dyn Fn(Point3) -> f64, value: f64| {
                points.iter().all(|p| (test(*p) - value).abs() < 1e-9)
            };
            let rho = |p: Point3| det::hypot(p.x, p.y - 30.0);
            if on(&rho, 30.0) || on(&rho, 31.2) {
                round += 1;
            }
            if on(&|p: Point3| p.z, -4.0) || on(&|p: Point3| p.z, 4.0) {
                flat += 1;
            }
        }
        assert_eq!((cylinders, planes, round, flat), (2, 4, 2, 2));
        let exact = 20.0 * 8.0 * 1.2 * (1.0 + 0.6 / 30.0);
        let volume = brep_volume_default(&k, &mut bent, 1e-9).unwrap();
        assert!((volume - exact).abs() < 1e-6, "volume {volume} vs {exact}");
    }

    /// A rod lying along the bend axis keeps its straight lines along the axis: the bend only
    /// carries a point's axial coordinate along, so its wall bends to the ruled surface between
    /// its two bent end circles. Bent back, every point of it is on the rod within the tolerance.
    #[test]
    fn a_rod_along_the_axis_bends_to_a_ruled_surface() {
        use crate::kernel::KernelOptions;
        use crate::primitive::api_primitives::create_cylinder;
        use crate::surface::surface::p2::SurfaceKind;
        use crate::topology::brep::p1::faces as brep_faces;

        let mut k = Kernel::new(&KernelOptions::default());
        let rod = create_cylinder(&mut k, Point3::new(10.0, -2.0, -5.0), 1.5, 10.0).unwrap();
        let m = BendMap::new([0.0; 3], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 30.0).unwrap();
        let options = crate::deform::DeformOptions {
            tolerance: 0.005,
            faces: None,
        };
        let bent = bend_brep(&mut k, &rod, &m, &options).unwrap();
        // Bent back: the axis is at (0, 30) along z and t = x, so x = R phi, y = R - rho.
        let unbend = |p: Point3| {
            let (qx, qy) = (p.x, p.y - 30.0);
            (30.0 * det::atan2(qx, -qy), 30.0 - det::hypot(qx, qy))
        };
        let mut walls = 0;
        for f in brep_faces(&bent, None).unwrap() {
            let surface = bent.face(f).unwrap().surface.clone().unwrap();
            let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
            let gaps: Vec<f64> = (0..=12)
                .flat_map(|i| (0..=12).map(move |j| (f64::from(i) / 12.0, f64::from(j) / 12.0)))
                .map(|(s, t)| unbend(surface.evaluate_point(&k, domain.evaluate(s, t)).unwrap()))
                .map(|(x, y)| (det::hypot(x - 10.0, y + 2.0) - 1.5).abs())
                .collect();
            if gaps.iter().all(|g| *g < 0.5) {
                walls += 1;
                let SurfaceKind::BSpline(b) = surface.kind() else {
                    panic!("the wall's image is not a B-spline");
                };
                let degrees = (b.degree(SurfParamType::U), b.degree(SurfParamType::V));
                assert!(degrees.0 == 1 || degrees.1 == 1, "not ruled: degrees {degrees:?}");
                let worst = gaps.iter().copied().fold(0.0, f64::max);
                assert!(worst < 0.005, "the wall is {worst} off");
            }
        }
        assert!(walls >= 1, "no wall found");
    }

    /// A disc's round wall runs straight through the thickness, along the neutral plane's
    /// normal, so it bends to the ruled surface between its two bent edges (straight in one
    /// parameter): every point of it, bent back, lies on the wall within the fit tolerance.
    #[test]
    fn a_discs_round_wall_bends_to_a_ruled_surface() {
        use crate::kernel::KernelOptions;
        use crate::mass::integrator::properties::brep_volume_default;
        use crate::primitive::api_primitives::create_cylinder;
        use crate::surface::surface::p2::SurfaceKind;
        use crate::topology::brep::p1::faces as brep_faces;

        let mut k = Kernel::new(&KernelOptions::default());
        let disc = create_cylinder(&mut k, Point3::new(10.0, 0.0, -1.2), 10.0, 1.2).unwrap();
        let m = BendMap::new([0.0; 3], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 30.0).unwrap();
        let options = crate::deform::DeformOptions {
            tolerance: 0.005,
            faces: None,
        };
        let mut bent = bend_brep(&mut k, &disc, &m, &options).unwrap();
        // Bent back: the axis is at (0, 0, 30) along y, t = -x, so a point's `phi` and `rho`
        // give the original x = -R phi, y = w, z = R - rho.
        let unbend = |p: Point3| {
            let (qx, qz) = (p.x, p.z - 30.0);
            let rho = det::hypot(qx, qz);
            let phi = det::atan2(-qx, -qz);
            (-30.0 * phi, p.y, 30.0 - rho)
        };
        let mut walls = 0;
        for f in brep_faces(&bent, None).unwrap() {
            let surface = bent.face(f).unwrap().surface.clone().unwrap();
            let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
            let gaps: Vec<f64> = (0..=12)
                .flat_map(|i| (0..=12).map(move |j| (f64::from(i) / 12.0, f64::from(j) / 12.0)))
                .map(|(s, t)| unbend(surface.evaluate_point(&k, domain.evaluate(s, t)).unwrap()))
                .map(|(x, y, _)| (det::hypot(x - 10.0, y) - 10.0).abs())
                .collect();
            if gaps.iter().all(|g| *g < 0.5) {
                walls += 1;
                let SurfaceKind::BSpline(b) = surface.kind() else {
                    panic!("the wall's image is not a B-spline");
                };
                let degrees = (b.degree(SurfParamType::U), b.degree(SurfParamType::V));
                assert!(
                    degrees.0 == 1 || degrees.1 == 1,
                    "not ruled: degrees {degrees:?}"
                );
                let worst = gaps.iter().copied().fold(0.0, f64::max);
                assert!(worst < 0.005, "the wall is {worst} off");
            }
        }
        assert!(walls >= 1, "no wall found");
        let exact = std::f64::consts::PI * 100.0 * 1.2 * (1.0 + 0.6 / 30.0);
        let volume = brep_volume_default(&k, &mut bent, 1e-9).unwrap();
        assert!((volume - exact).abs() < 0.05, "volume {volume} vs {exact}");
    }
}
