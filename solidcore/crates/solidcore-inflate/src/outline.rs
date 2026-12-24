//! A region's outline as its sides between convex corners, and how near a point is to them.

use cad_geom::det;
use cad_geom::profile::Seg2Geom;
use cad_geom::vec_geom::Vec2Geom;
use cad_values::profile::{Region2, Seg2};
use cad_values::vec::Vec2;

use crate::Refusal;

/// A turn to the left of more than this (radians) is a corner; smaller ones are taken as smooth.
const CORNER: f64 = 0.12;
/// The band's width as a share of the largest circle that touches the outline there.
const BAND: f64 = 0.6;

#[derive(Clone, Debug)]
struct Bit {
    seg: Seg2,
    lo: Vec2,
    hi: Vec2,
    /// Points at even steps along a curve that is neither a line nor an arc, to look for the
    /// nearest from.
    points: Vec<Vec2>,
    /// The longest way between two of them.
    step: f64,
}

impl Bit {
    fn of(seg: &Seg2) -> Bit {
        const STEPS: u32 = 64;
        let b = seg.bounds();
        let points = match seg {
            Seg2::Line { .. } | Seg2::Arc { .. } => Vec::new(),
            s => (0..=STEPS)
                .map(|i| s.point_at(f64::from(i) / f64::from(STEPS)))
                .collect(),
        };
        let step = points
            .iter()
            .zip(points.iter().skip(1))
            .map(|(a, b)| (*b - *a).length())
            .fold(0.0, f64::max);
        Bit {
            seg: *seg,
            lo: b.min,
            hi: b.max,
            points,
            step,
        }
    }

    /// The parameter nearest to `p`, as [`Seg2Geom::closest_param`], which works the points out
    /// afresh each time.
    fn closest(&self, p: Vec2) -> f64 {
        if self.points.is_empty() {
            return match self.seg {
                Seg2::Line { a, b } => ((p - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0),
                s => s.closest_param(p),
            };
        }
        let last = self.points.len() - 1;
        let far: Vec<f64> = self
            .points
            .iter()
            .map(|q| (q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y))
            .collect();
        let least = far.iter().copied().fold(f64::MAX, f64::min).sqrt();
        let mut best = (f64::MAX, 0.0);
        let mut before = f64::MAX;
        for (i, &d) in far.iter().enumerate() {
            let after = far.get(i + 1).copied().unwrap_or(f64::MAX);
            // Every place nearer than those beside it that may turn out the nearest between points.
            if d < before && d <= after && d.sqrt() <= least + self.step {
                let at = |i: usize| i as f64 / last as f64;
                let t = self.refined(p, at(i), at(i.saturating_sub(1)), at((i + 1).min(last)));
                let off = (self.seg.point_at(t) - p).length();
                if off < best.0 {
                    best = (off, t);
                }
            }
            before = d;
        }
        best.1
    }

    /// Newton's steps from `t` between `lo` and `hi` to where the curve is square to the way to `p`.
    fn refined(&self, p: Vec2, mut t: f64, mut lo: f64, mut hi: f64) -> f64 {
        const E: f64 = 1e-5;
        for _ in 0..30 {
            let (d, off) = (self.seg.derivative(t), self.seg.point_at(t) - p);
            let (a, b) = ((t - E).max(0.0), (t + E).min(1.0));
            let bend = (self.seg.derivative(b) - self.seg.derivative(a)) * (1.0 / (b - a));
            let f = off.dot(d);
            if f < 0.0 {
                lo = t;
            } else if f > 0.0 {
                hi = t;
            } else {
                break;
            }
            let next = t - f / (d.dot(d) + off.dot(bend));
            if (next - t).abs() < 1e-13 {
                break;
            }
            t = if next > lo && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
        }
        t
    }
}

/// Curves meeting end to end with no convex corner between them.
#[derive(Clone, Debug)]
struct Side {
    bits: Vec<Bit>,
    /// It carries on straight past a convex corner: the corner and the way on.
    before: Option<(Vec2, Vec2)>,
    after: Option<(Vec2, Vec2)>,
    /// Points along it with the inward normal and the band's width there.
    marks: Vec<Mark>,
    neighbours: [usize; 2],
}

#[derive(Clone, Copy, Debug)]
struct Mark {
    p: Vec2,
    n: Vec2,
    band: f64,
}

/// A side a point is within the band of.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Near {
    pub side: usize,
    pub d: f64,
    /// From the side to the point, a unit vector.
    pub n: Vec2,
    pub band: f64,
}

/// The outline of a region, the material on its left.
#[derive(Clone, Debug)]
pub struct Outline {
    sides: Vec<Side>,
    polygon: Vec<Vec<Vec2>>,
    lo: Vec2,
    hi: Vec2,
    widest: f64,
}

fn left(t: Vec2) -> Vec2 {
    let l = t.length().max(1e-300);
    Vec2::new(-t.y / l, t.x / l)
}

impl Outline {
    #[allow(clippy::indexing_slicing)] // places in rings, taken round; between two corners is at least one segment
    pub(crate) fn new(region: &Region2) -> Result<Outline, Refusal> {
        let mut sides: Vec<Side> = Vec::new();
        let mut polygon = Vec::new();
        for (k, l) in region.loops().enumerate() {
            let mut segs: Vec<Seg2> = l
                .segs
                .iter()
                .filter(|s| s.length() > 1e-9)
                .copied()
                .collect();
            if segs.is_empty() {
                return Err(Refusal::Outline);
            }
            let area: f64 = segs.iter().map(Seg2Geom::area_term).sum();
            if (area > 0.0) != (k == 0) {
                segs = segs.iter().rev().map(Seg2Geom::reversed).collect();
            }
            let n = segs.len();
            let turn = |i: usize| {
                let (a, b) = (segs[(i + n - 1) % n].end_tangent(), segs[i].start_tangent());
                det::atan2(a.cross(b), a.dot(b))
            };
            let corners: Vec<usize> = (0..n).filter(|i| turn(*i) > CORNER).collect();
            let first = sides.len();
            if corners.is_empty() {
                sides.push(Side {
                    bits: segs.iter().map(Bit::of).collect(),
                    before: None,
                    after: None,
                    marks: vec![],
                    neighbours: [first; 2],
                });
            }
            let c = corners.len();
            for (j, &from) in corners.iter().enumerate() {
                let to = corners[(j + 1) % c];
                let count = if to > from { to - from } else { to + n - from };
                let bits: Vec<Bit> = (0..count).map(|i| Bit::of(&segs[(from + i) % n])).collect();
                let (s, e) = (bits[0].seg, bits[count - 1].seg);
                let unit = |t: Vec2| t * (1.0 / t.length().max(1e-300));
                sides.push(Side {
                    before: Some((s.start(), unit(s.start_tangent()) * -1.0)),
                    after: Some((e.end(), unit(e.end_tangent()))),
                    bits,
                    marks: vec![],
                    neighbours: [first + (j + c - 1) % c, first + (j + 1) % c],
                });
            }
            let ring: Vec<Vec2> = segs
                .iter()
                .flat_map(|s| {
                    let s = *s;
                    let turned: f64 = (0..16)
                        .map(|i| {
                            let t = |i: i32| s.derivative(f64::from(i) / 16.0);
                            t(i).angle_between(t(i + 1))
                        })
                        .sum();
                    let k = if matches!(s, Seg2::Line { .. }) {
                        1
                    } else {
                        ((turned / 0.01) as u32).clamp(16, 640)
                    };
                    (0..k).map(move |i| s.point_at(f64::from(i) / f64::from(k)))
                })
                .collect();
            polygon.push(ring);
        }
        let all = polygon.iter().flatten();
        let lo = all.clone().fold(Vec2::new(f64::MAX, f64::MAX), |a, p| {
            Vec2::new(a.x.min(p.x), a.y.min(p.y))
        });
        let hi = all.fold(Vec2::new(f64::MIN, f64::MIN), |a, p| {
            Vec2::new(a.x.max(p.x), a.y.max(p.y))
        });
        let mut o = Outline {
            sides,
            polygon,
            lo,
            hi,
            widest: 0.0,
        };
        o.measure();
        if o.widest > 1e-6 && o.widest.is_finite() {
            Ok(o)
        } else {
            Err(Refusal::Outline)
        }
    }

    /// The band's width along each side: a share of the largest circle inside the region that
    /// touches the side there, narrowing evenly towards tight places.
    fn measure(&mut self) {
        let size = (self.hi - self.lo).length();
        let gap = size / 300.0;
        for s in &mut self.sides {
            for b in &s.bits {
                let k = ((b.seg.length() / gap).ceil() as u32).clamp(4, 400);
                for i in 0..k {
                    let t = (f64::from(i) + 0.5) / f64::from(k);
                    s.marks.push(Mark {
                        p: b.seg.point_at(t),
                        n: left(b.seg.derivative(t)),
                        band: size,
                    });
                }
            }
        }
        // The largest circle at each mark, whole (for the widest place) and with the sides next
        // to it left out (their corner is slid for both at once).
        let mut widest = 0.0f64;
        let mut own = Vec::new();
        for (i, s) in self.sides.iter().enumerate() {
            let mut list = Vec::with_capacity(s.marks.len());
            for m in &s.marks {
                let (mut r, mut whole) = (size, size);
                for (j, o) in self.sides.iter().enumerate() {
                    let next = j != i && s.neighbours.contains(&j);
                    for q in &o.marks {
                        let d = q.p - m.p;
                        let up = d.dot(m.n);
                        if up > 1e-9 * size {
                            let c = d.dot(d) / (2.0 * up);
                            whole = whole.min(c);
                            if !next {
                                r = r.min(c);
                            }
                        }
                    }
                }
                widest = widest.max(whole);
                list.push(r);
            }
            // A short side between two corners.
            if s.before.is_some() {
                let long: f64 = s.bits.iter().map(|b| b.seg.length()).sum();
                for r in &mut list {
                    *r = r.min(long);
                }
            }
            own.push(list);
        }
        for (s, list) in self.sides.iter_mut().zip(own) {
            let at: Vec<Vec2> = s.marks.iter().map(|m| m.p).collect();
            for m in &mut s.marks {
                let r = at
                    .iter()
                    .zip(&list)
                    .map(|(q, r)| r + (*q - m.p).length())
                    .fold(f64::MAX, f64::min);
                m.band = BAND * r.min(widest);
            }
        }
        self.widest = widest;
    }

    pub(crate) fn bounds(&self) -> [Vec2; 2] {
        [self.lo, self.hi]
    }

    pub(crate) fn polygon(&self) -> Vec<Vec2> {
        self.polygon.iter().flatten().copied().collect()
    }

    /// Points along the whole outline, at most `gap` apart, its corners among them.
    pub(crate) fn walk(&self, gap: f64) -> Vec<Vec2> {
        let mut out = Vec::new();
        for b in self.sides.iter().flat_map(|s| &s.bits) {
            let k = ((b.seg.length() / gap).ceil() as u32).max(1);
            out.extend((0..k).map(|i| b.seg.point_at(f64::from(i) / f64::from(k))));
        }
        out
    }

    /// Whether `p` lies in the region.
    #[must_use]
    pub fn inside(&self, p: Vec2) -> bool {
        // Near a curve the polygon's chords are not the curve: its nearest side decides.
        let mut odd = false;
        for ring in &self.polygon {
            for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)
                {
                    odd = !odd;
                }
            }
        }
        odd
    }

    /// How far `p` is from the outline.
    pub(crate) fn distance(&self, p: Vec2) -> f64 {
        self.polygon
            .iter()
            .flat_map(|r| r.iter().zip(r.iter().cycle().skip(1)))
            .map(|(&a, &b)| {
                let d = b - a;
                let t = ((p - a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                (a + d * t - p).length()
            })
            .fold(f64::MAX, f64::min)
    }

    /// How near `p` is to side `i`, whatever the band.
    pub(crate) fn side(&self, i: usize, p: Vec2) -> Option<Near> {
        let s = self.sides.get(i)?;
        // (distance, foot, normal there)
        let mut best: Option<(f64, Vec2, Vec2)> = None;
        for b in &s.bits {
            let out = Vec2::new(
                (b.lo.x - p.x).max(p.x - b.hi.x).max(0.0),
                (b.lo.y - p.y).max(p.y - b.hi.y).max(0.0),
            );
            if best.is_some_and(|(d, ..)| out.length() > d) {
                continue;
            }
            let t = b.closest(p);
            let foot = b.seg.point_at(t);
            let d = (p - foot).length();
            if best.is_none_or(|(x, ..)| d < x) {
                best = Some((d, foot, left(b.seg.derivative(t))));
            }
        }
        for (at, way) in [s.before, s.after].into_iter().flatten() {
            let along = (p - at).dot(way);
            if along > 0.0 {
                let foot = at + way * along;
                let d = (p - foot).length();
                if best.is_none_or(|(x, ..)| d < x) {
                    // `before` runs against the side.
                    let n = if s.before.is_some_and(|(q, w)| q == at && w == way) {
                        left(way * -1.0)
                    } else {
                        left(way)
                    };
                    best = Some((d, foot, n));
                }
            }
        }
        let (d, foot, n) = best?;
        // The normal the point is seen along: the curve's own unless it is seen past a reflex corner.
        let n = if d > 1e-7 { (p - foot) * (1.0 / d) } else { n };
        let mut near = (f64::MAX, 0.0);
        let mut next = (f64::MAX, 0.0);
        for m in &s.marks {
            let l = (m.p - foot).length();
            if l < near.0 {
                next = near;
                near = (l, m.band);
            } else if l < next.0 {
                next = (l, m.band);
            }
        }
        let band = if next.0 < f64::MAX {
            (near.1 * next.0 + next.1 * near.0) / (near.0 + next.0).max(1e-300)
        } else {
            near.1
        };
        Some(Near {
            side: i,
            d,
            n,
            band,
        })
    }

    /// The sides whose band `p` is in, the nearest first.
    pub(crate) fn near(&self, p: Vec2) -> Vec<Near> {
        let mut out: Vec<Near> = self
            .sides
            .iter()
            .enumerate()
            .filter(|(_, s)| {
                let most = BAND * self.widest;
                s.before.is_some()
                    || s.bits.iter().any(|b| {
                        p.x > b.lo.x - most
                            && p.x < b.hi.x + most
                            && p.y > b.lo.y - most
                            && p.y < b.hi.y + most
                    })
            })
            .filter_map(|(i, _)| self.side(i, p))
            .filter(|n| n.d < n.band)
            .collect();
        out.sort_by(|a, b| (a.d / a.band).total_cmp(&(b.d / b.band)));
        out
    }

    /// 0 on the outline, rising as the distance from it does, and even past the band.
    pub(crate) fn weight(&self, p: Vec2) -> f64 {
        self.near(p)
            .iter()
            .map(|n| {
                let s = 1.0 - n.d / n.band;
                1.0 - s * s * s
            })
            .product::<f64>()
            * self.widest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The nearest place found from the kept points is the one the segment itself finds.
    #[test]
    fn the_nearest_place_is_the_segments_own() {
        let v = Vec2::new;
        let curves = [
            Seg2::Cubic {
                p0: v(0.0, 0.0),
                p1: v(100.0, 10.0),
                p2: v(-90.0, 10.0),
                p3: v(10.0, 0.0),
            },
            Seg2::Cubic {
                p0: v(0.0, 0.0),
                p1: v(12.0, 27.0),
                p2: v(26.0, -13.0),
                p3: v(38.0, 4.0),
            },
            Seg2::Conic {
                a: v(0.0, 0.0),
                apex: v(20.0, 30.0),
                b: v(40.0, 0.0),
                w: 1.0,
            },
        ];
        for s in curves {
            let bit = Bit::of(&s);
            for i in 0..60 {
                for j in 0..60 {
                    let p = v(f64::from(i) - 9.7, f64::from(j) - 29.3);
                    let d = |t: f64| (s.point_at(t) - p).length();
                    assert!(
                        d(bit.closest(p)) <= d(s.closest_param(p)) + 1e-9,
                        "{s:?} {p:?}"
                    );
                }
            }
        }
    }
}
