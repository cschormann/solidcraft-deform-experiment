use cad_geom::det;
use cad_values::profile::{Loop2, Region2, Seg2};
use cad_values::vec::Vec2;

use crate::{Field, Frame, Shape};

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn region(outer: Loop2, holes: Vec<Loop2>) -> Region2 {
    Region2 { outer, holes }
}

fn poly(p: &[[f64; 2]]) -> Loop2 {
    Loop2::polygon(&p.iter().map(|q| v(q[0], q[1])).collect::<Vec<_>>())
}

const LENS: Shape = Shape {
    height: 6.0,
    roundness: 0.5,
    round: 0.0,
};

/// Over a circle the membrane is a paraboloid and the pillow an exact ellipsoid.
#[test]
fn a_circle_gives_an_ellipsoid() {
    let f = Field::solve(&region(Loop2::circle(v(3.0, -2.0), 20.0), vec![])).unwrap();
    assert!((f.max() - 100.0).abs() < 0.05, "{}", f.max());
    let s = f.fit(&LENS, f.max(), &Frame::PLANE, 0.01, 120).unwrap();
    assert!(
        s.off < 0.01 && s.off_edge < 0.01,
        "{} {}",
        s.off,
        s.off_edge
    );
    for i in 0..200 {
        let a = f64::from(i) * 2.4;
        let p = v(3.0, -2.0) + v(det::cos(a), det::sin(a)) * (20.0 * (f64::from(i) / 200.0).sqrt());
        let q = s.at(p);
        let e = (det::powi(q[0] - 3.0, 2) + det::powi(q[1] + 2.0, 2)) / 400.0
            + det::powi(q[2] / 6.0, 2);
        assert!((e - 1.0).abs() < 5e-3, "{p:?} {q:?} {e}");
    }
}

/// A square's membrane is known: `0.0736713 L²` in its middle.
#[test]
fn a_square_has_the_known_middle() {
    let f = Field::solve(&region(
        poly(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]),
        vec![],
    ))
    .unwrap();
    assert!(
        (f.height(v(5.0, 5.0)) - 7.36713).abs() < 0.01,
        "{}",
        f.height(v(5.0, 5.0))
    );
}

/// How well one surface follows each kind of outline: printed with `--nocapture`.
#[test]
fn outlines_of_every_kind() {
    let arc = |x: f64, y: f64, r: f64, a: f64| Seg2::Arc {
        center: v(x, y),
        radius: r,
        start: a.to_radians(),
        sweep: 90f64.to_radians(),
    };
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line {
        a: v(a[0], a[1]),
        b: v(b[0], b[1]),
    };
    let plate = |r: f64| Loop2 {
        segs: vec![
            line([r, 0.0], [60.0 - r, 0.0]),
            arc(60.0 - r, r, r, 270.0),
            line([60.0, r], [60.0, 40.0 - r]),
            arc(60.0 - r, 40.0 - r, r, 0.0),
            line([60.0 - r, 40.0], [r, 40.0]),
            arc(r, 40.0 - r, r, 90.0),
            line([0.0, 40.0 - r], [0.0, r]),
            arc(r, r, r, 180.0),
        ],
    };
    let cell = poly(&[
        [0.0, 0.0],
        [22.0, -6.0],
        [38.0, 8.0],
        [30.0, 27.0],
        [9.0, 25.0],
        [-3.0, 12.0],
    ]);
    let l = poly(&[
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 15.0],
        [15.0, 15.0],
        [15.0, 40.0],
        [0.0, 40.0],
    ]);
    let list = [
        (
            "square",
            region(
                poly(&[[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]]),
                vec![],
            ),
        ),
        ("cell", region(cell, vec![])),
        (
            "long",
            region(
                poly(&[[0.0, 0.0], [90.0, 0.0], [90.0, 12.0], [0.0, 12.0]]),
                vec![],
            ),
        ),
        ("round 10", region(plate(10.0), vec![])),
        ("round 2", region(plate(2.0), vec![])),
        (
            "ring",
            region(
                Loop2::circle(v(0.0, 0.0), 25.0),
                vec![Loop2::circle(v(3.0, 0.0), 8.0)],
            ),
        ),
        (
            "triangle",
            region(poly(&[[0.0, 0.0], [40.0, 0.0], [12.0, 25.0]]), vec![]),
        ),
        ("L", region(l, vec![])),
        (
            "square hole",
            region(
                plate(8.0),
                vec![poly(&[
                    [22.0, 14.0],
                    [38.0, 14.0],
                    [38.0, 26.0],
                    [22.0, 26.0],
                ])],
            ),
        ),
    ];
    for (name, r) in list {
        let t = std::time::Instant::now();
        let f = Field::solve(&r).unwrap();
        let solved = t.elapsed();
        for (what, shape) in [
            ("lens", LENS),
            (
                "soft",
                Shape {
                    roundness: 1.0,
                    ..LENS
                },
            ),
            ("rounded", Shape { round: 2.0, ..LENS }),
        ] {
            let t = std::time::Instant::now();
            let s = f.fit(&shape, f.max(), &Frame::PLANE, 0.02, 80).unwrap();
            println!("{name:12} {what:8} spans {:3} x {:3} off {:.4} edge {:.4} solve {solved:.0?} fit {:.0?}", s.points.len() - 3, s.points[0].len() - 3, s.off, s.off_edge, t.elapsed());
        }
    }
}

/// Outside the outline, where nothing holds the surface, it stays about as calm as inside: a mesh
/// is as fine as the surface's tightest part.
#[test]
fn the_surface_is_calm_outside_its_outline() {
    let cell = region(
        poly(&[
            [0.0, 0.0],
            [22.0, -6.0],
            [38.0, 8.0],
            [30.0, 27.0],
            [9.0, 25.0],
            [-3.0, 12.0],
        ]),
        vec![],
    );
    let f = Field::solve(&cell).unwrap();
    let s = f.fit(&LENS, f.max(), &Frame::PLANE, 0.02, 80).unwrap();
    let bend = |p: Vec2, d: Vec2| {
        let (a, b, c) = (s.at(p - d), s.at(p), s.at(p + d));
        (0..3)
            .map(|k| det::powi(a[k] - 2.0 * b[k] + c[k], 2))
            .sum::<f64>()
            .sqrt()
            / (d.x * d.x + d.y * d.y)
    };
    let mut worst = 0f64;
    for i in 1..41 {
        for j in 1..33 {
            let p = v(-3.0 + f64::from(i), -6.0 + f64::from(j));
            worst = worst.max(bend(p, v(0.25, 0.0))).max(bend(p, v(0.0, 0.25)));
        }
    }
    assert!(worst < 20.0, "{worst}");
}

/// The fitted side is smooth to look at: its direction follows the side's own right into the corners.
#[test]
fn the_side_follows_the_slopes_too() {
    let list = [
        (
            "cell",
            poly(&[
                [0.0, 0.0],
                [22.0, -6.0],
                [38.0, 8.0],
                [30.0, 27.0],
                [9.0, 25.0],
                [-3.0, 12.0],
            ]),
        ),
        (
            "five",
            poly(&[
                [42.0, 8.0],
                [60.0, -4.0],
                [74.0, 6.0],
                [70.0, 26.0],
                [34.0, 28.0],
            ]),
        ),
        (
            "square",
            poly(&[[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]]),
        ),
        (
            "turned",
            poly(&[[0.0, 0.0], [26.0, 15.0], [11.0, 41.0], [-15.0, 26.0]]),
        ),
        ("triangle", poly(&[[0.0, 0.0], [40.0, 0.0], [12.0, 25.0]])),
        (
            "L",
            poly(&[
                [0.0, 0.0],
                [40.0, 0.0],
                [40.0, 15.0],
                [15.0, 15.0],
                [15.0, 40.0],
                [0.0, 40.0],
            ]),
        ),
        (
            "star",
            poly(&[
                [20.0, 0.0],
                [7.0, 6.0],
                [4.0, 21.0],
                [-6.0, 8.0],
                [-19.0, 6.0],
                [-9.0, -4.0],
                [-10.0, -19.0],
                [2.0, -9.0],
            ]),
        ),
        ("disc", Loop2::circle(v(0.0, 0.0), 20.0)),
    ];
    for (name, l) in list {
        let f = Field::solve(&region(l, vec![])).unwrap();
        for (what, shape) in [
            ("lens", LENS),
            (
                "soft",
                Shape {
                    roundness: 1.0,
                    ..LENS
                },
            ),
            ("rounded", Shape { round: 1.0, ..LENS }),
        ] {
            let s = f.fit(&shape, f.max(), &Frame::PLANE, 0.02, 80).unwrap();
            let o = f.outline();
            let [lo, hi] = o.bounds();
            let normal = |at: &dyn Fn(Vec2) -> [f64; 3], p: Vec2| {
                let e = 1e-4;
                let d = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
                let (a, b) = (
                    d(at(v(p.x + e, p.y)), at(v(p.x - e, p.y))),
                    d(at(v(p.x, p.y + e)), at(v(p.x, p.y - e))),
                );
                let n = [
                    a[1] * b[2] - a[2] * b[1],
                    a[2] * b[0] - a[0] * b[2],
                    a[0] * b[1] - a[1] * b[0],
                ];
                let l = n.iter().map(|x| x * x).sum::<f64>().sqrt();
                n.map(|x| x / l)
            };
            let mut worst: Vec<(f64, f64, Vec2)> = vec![];
            for i in 0..300 {
                for j in 0..300 {
                    let p = v(
                        lo.x + (hi.x - lo.x) * (f64::from(i) + 0.5) / 300.0,
                        lo.y + (hi.y - lo.y) * (f64::from(j) + 0.5) / 300.0,
                    );
                    if o.inside(p) && o.distance(p) > 0.02 {
                        let (a, b) = (
                            normal(&|q| s.at(q), p),
                            normal(&|q| f.point(q, &shape, f.max()), p),
                        );
                        let c: f64 = (0..3).map(|k| a[k] * b[k]).sum();
                        worst.push((det::acos(c.clamp(-1.0, 1.0)).to_degrees(), o.distance(p), p));
                    }
                }
            }
            worst.sort_by(|a, b| b.0.total_cmp(&a.0));
            let over = |d: f64| {
                100.0 * worst.iter().filter(|w| w.0 > d).count() as f64 / worst.len() as f64
            };
            println!(
                "{name} {what}: over 2 degrees {:.2}%, over 10 degrees {:.2}%, off {:.4}",
                over(2.0),
                over(10.0),
                s.off
            );
            // The star has four inward corners, each with a crease.
            let most = if name == "star" { 4.0 } else { 1.0 };
            assert!(
                over(2.0) < 2.0 * most && over(10.0) < 0.4 * most,
                "{name} {what}"
            );
            let far = worst.iter().find(|w| w.0 > 45.0).map_or(0.0, |w| w.1);
            assert!(
                far < 0.2,
                "{name} {what}: turned {:.0} at {:?}",
                worst[0].0,
                worst[0].2
            );
        }
    }
}

/// Four sides curving inwards to sharp tips.
fn star() -> Region2 {
    let sides = [
        [
            [-20.5386, -13.0139],
            [-3.1519, -10.9653],
            [14.4548, -13.7571],
            [32.2815, -21.3893],
        ],
        [
            [32.2815, -21.3893],
            [26.1937, -4.9971],
            [24.5959, 12.2115],
            [27.4882, 30.2365],
        ],
        [
            [27.4882, 30.2365],
            [12.2038, 24.6104],
            [-3.6958, 22.2649],
            [-20.2104, 23.1999],
        ],
        [
            [-20.2104, 23.1999],
            [-16.8063, 10.2040],
            [-16.9157, -1.8673],
            [-20.5386, -13.0139],
        ],
    ];
    let segs = sides
        .map(|s| s.map(|p| v(p[0], p[1])))
        .map(|[p0, p1, p2, p3]| Seg2::Cubic { p0, p1, p2, p3 });
    region(
        Loop2 {
            segs: segs.to_vec(),
        },
        vec![],
    )
}

/// Upright edges curl back past sharp tips: the net is straightened there and the side stays as close.
#[test]
fn sharp_tips_leave_no_fold() {
    let f = Field::solve(&star()).unwrap();
    for spans in [24, 36, 54, 80] {
        for (height, round) in [(7.0, 0.0), (7.0, 2.5), (0.0, 2.5)] {
            let p = f
                .fit_with(
                    &Shape {
                        height,
                        round,
                        ..LENS
                    },
                    f.max(),
                    &Frame::PLANE,
                    spans,
                )
                .unwrap();
            assert!(
                !p.folded && p.folds().is_empty(),
                "{spans} {height} {round}"
            );
            assert!(
                p.off_edge < 0.02 && p.off < 0.2,
                "{spans} {height} {round}: {} {}",
                p.off_edge,
                p.off
            );
        }
    }
}
