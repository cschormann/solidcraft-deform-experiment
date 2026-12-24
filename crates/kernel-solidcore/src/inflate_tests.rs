use cad_geom::det;
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::inflate::InflateOptions;
use crate::{Body, inflate};

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn poly(p: &[[f64; 2]]) -> Loop2 {
    Loop2::polygon(&p.iter().map(|q| v(q[0], q[1])).collect::<Vec<_>>())
}

fn plain(outer: Loop2) -> Region2 {
    Region2 { outer, holes: vec![] }
}

pub(crate) const LENS: InflateOptions =
    InflateOptions { height: 6.0, roundness: 0.5, both_sides: true, middle: 0.0, rounding: 0.0, round_back: true, flip: false, tolerance: 0.02 };

fn made(plane: &Plane, r: &Region2, how: &InflateOptions) -> Body {
    let b = inflate(plane, std::slice::from_ref(r), how, &|_, _| false).unwrap_or_else(|e| panic!("{how:?}: {e}")).remove(0);
    assert!(!b.is_surface(), "not closed: {how:?}");
    let bad = b.validity();
    assert!(bad.is_empty(), "{how:?}: {bad:?}");
    // What the application checks a feature's body with.
    let strict = crate::failing_check(&b).unwrap();
    assert!(strict.passed(), "{how:?}: {strict:?}");
    b
}

fn volume(b: &Body) -> f64 {
    crate::measure(b).unwrap().volume
}

/// Over a circle, a whole ellipsoid of two faces, then a half one, then with a wall between.
#[test]
fn a_disc_becomes_an_ellipsoid() {
    let disc = plain(Loop2::circle(v(5.0, 3.0), 20.0));
    let ball = std::f64::consts::PI * 400.0 * 6.0 * 4.0 / 3.0;
    let b = made(&Plane::XY, &disc, &LENS);
    assert_eq!(b.face_count(), 2);
    assert!((volume(&b) / ball - 1.0).abs() < 2e-3, "{} {ball}", volume(&b));
    let b = made(&Plane::XY, &disc, &InflateOptions { both_sides: false, ..LENS });
    assert!((volume(&b) / (ball / 2.0) - 1.0).abs() < 2e-3, "{}", volume(&b));
    let layer = std::f64::consts::PI * 400.0 * 4.0;
    let b = made(&Plane::XY, &disc, &InflateOptions { middle: 4.0, ..LENS });
    assert_eq!(b.face_count(), 3);
    assert!((volume(&b) / (ball + layer) - 1.0).abs() < 2e-3, "{}", volume(&b));
    let m = crate::measure(&b).unwrap();
    assert!((m.bbox.max.z - 8.0).abs() < 0.03 && (m.bbox.min.z + 8.0).abs() < 0.03, "{:?}", m.bbox);
}

/// Every option on every kind of outline gives a valid closed solid. Slow ones are printed.
#[test]
fn every_outline_and_option_closes() {
    let arc = |x: f64, y: f64, r: f64, a: f64| Seg2::Arc { center: v(x, y), radius: r, start: a.to_radians(), sweep: 90f64.to_radians() };
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a: v(a[0], a[1]), b: v(b[0], b[1]) };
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
    // Sides curving inwards to sharp tips (from a user's sketch), and tips sharper still.
    let curve = |p: [[f64; 2]; 4]| {
        let [p0, p1, p2, p3] = p.map(|q| v(q[0], q[1]));
        Seg2::Cubic { p0, p1, p2, p3 }
    };
    let star = Loop2 {
        segs: vec![
            curve([[-20.5386, -13.0139], [-3.1519, -10.9653], [14.4548, -13.7571], [32.2815, -21.3893]]),
            curve([[32.2815, -21.3893], [26.1937, -4.9971], [24.5959, 12.2115], [27.4882, 30.2365]]),
            curve([[27.4882, 30.2365], [12.2038, 24.6104], [-3.6958, 22.2649], [-20.2104, 23.1999]]),
            curve([[-20.2104, 23.1999], [-16.8063, 10.2040], [-16.9157, -1.8673], [-20.5386, -13.0139]]),
        ],
    };
    let tips = [[30.0, 0.0], [0.0, 30.0], [-30.0, 0.0], [0.0, -30.0]];
    let sharp = Loop2 {
        segs: (0..4)
            .map(|i| {
                let (a, b): ([f64; 2], [f64; 2]) = (tips[i], tips[(i + 1) % 4]);
                curve([a, [a[0] * 0.5, a[1] * 0.5], [b[0] * 0.5, b[1] * 0.5], b])
            })
            .collect(),
    };
    let list = [
        ("star", plain(star)),
        ("sharp", plain(sharp)),
        ("needle", plain(poly(&[[0.0, 0.0], [60.0, 0.0], [0.0, 12.0]]))),
        ("square", plain(poly(&[[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]]))),
        ("cell", plain(poly(&[[0.0, 0.0], [22.0, -6.0], [38.0, 8.0], [30.0, 27.0], [9.0, 25.0], [-3.0, 12.0]]))),
        ("plate", plain(plate(10.0))),
        ("ring", Region2 { outer: Loop2::circle(v(0.0, 0.0), 25.0), holes: vec![Loop2::circle(v(3.0, 0.0), 8.0)] }),
        ("L", plain(poly(&[[0.0, 0.0], [40.0, 0.0], [40.0, 15.0], [15.0, 15.0], [15.0, 40.0], [0.0, 40.0]]))),
        ("holed", Region2 { outer: plate(8.0), holes: vec![poly(&[[22.0, 14.0], [38.0, 14.0], [38.0, 26.0], [22.0, 26.0]])] }),
    ];
    let tilted = Plane::new(Vec3::new(10.0, -4.0, 7.0), Vec3::new(1.0, 1.0, 0.3), Vec3::new(-1.0, 0.8, 0.5)).unwrap();
    let hows = [
        ("lens", LENS),
        ("flat back", InflateOptions { both_sides: false, ..LENS }),
        ("wall", InflateOptions { middle: 4.0, ..LENS }),
        ("rounded wall", InflateOptions { middle: 4.0, rounding: 0.5, ..LENS }),
        ("round edge", InflateOptions { middle: 4.0, rounding: 1.0, ..LENS }),
        ("flat, round", InflateOptions { middle: 4.0, rounding: 1.0, both_sides: false, ..LENS }),
        ("flat, crisp back", InflateOptions { middle: 4.0, rounding: 0.5, both_sides: false, round_back: false, flip: true, ..LENS }),
        ("soft", InflateOptions { roundness: 1.0, ..LENS }),
        ("flat top", InflateOptions { roundness: 0.3, ..LENS }),
        ("coarse", InflateOptions { height: 7.0, middle: 5.0, rounding: 1.0, tolerance: 0.1, ..LENS }),
        ("reported", InflateOptions { height: 7.0, middle: 5.0, rounding: 1.0, ..LENS }),
    ];
    // Each outline on its own thread.
    let bad: Vec<String> = std::thread::scope(|s| {
        let hows = &hows;
        let tilted = &tilted;
        let tasks: Vec<_> = list
            .iter()
            .map(|(name, r)| s.spawn(move || hows.iter().filter_map(|(what, how)| wrong(name, what, tilted, r, how)).collect::<Vec<_>>()))
            .collect();
        tasks.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    assert!(bad.is_empty(), "{bad:#?}");
}

/// What is wrong with a pillow, if anything.
fn wrong(name: &str, what: &str, plane: &Plane, r: &Region2, how: &InflateOptions) -> Option<String> {
    let t = std::time::Instant::now();
    let b = match inflate(plane, std::slice::from_ref(r), how, &|_, _| false) {
        Ok(mut b) => b.remove(0),
        Err(e) => return Some(format!("{name}, {what}: {e}")),
    };
    let took = t.elapsed();
    let mut bad = b.validity();
    if let Some(strict) = crate::failing_check(&b).unwrap().failure() {
        bad.push(format!("{strict:?}"));
    }
    let vol = crate::measure(&b).map(|m| m.volume);
    println!("{name:7} {what:17} faces {} {took:.0?} volume {vol:?} {bad:?}", b.face_count());
    (b.is_surface() || !bad.is_empty() || !vol.is_ok_and(|v| v > 100.0)).then(|| format!("{name}, {what}: {bad:?}"))
}

/// Later steps work on a pillow: a hole through it, a box joined to it, its wall's edge rounded.
#[test]
fn a_pillow_takes_cuts_joins_and_fillets() {
    let r = plain(poly(&[[0.0, 0.0], [22.0, -6.0], [38.0, 8.0], [30.0, 27.0], [9.0, 25.0], [-3.0, 12.0]]));
    let prism = |x: f64, y: f64, w: f64, z: [f64; 2]| {
        let p = plain(poly(&[[x, y], [x + w, y], [x + w, y + w], [x, y + w]]));
        crate::build::extrude_whole_sides(&Plane::XY, &[p], z[0], z[1], &|_, _| false).unwrap().remove(0)
    };
    let mut bad = Vec::new();
    for (what, how) in
        [("lens", LENS), ("wall", InflateOptions { middle: 4.0, both_sides: false, ..LENS }), ("flat", InflateOptions { both_sides: false, ..LENS })]
    {
        let b = made(&Plane::XY, &r, &how);
        let v0 = volume(&b);
        let mut check = |name: &str, got: crate::Result<Option<Body>>, sign: f64| match got {
            Ok(None) => bad.push(format!("{what} {name}: nothing left")),
            Ok(Some(x)) => {
                let (v, wrong) = (volume(&x), x.validity());
                println!("{what} {name}: {v0:.1} -> {v:.1}, faces {} {wrong:?}", x.face_count());
                if !wrong.is_empty() || sign != 0.0 && (v - v0) * sign <= 0.0 {
                    bad.push(format!("{what} {name}: {v0} {v} {wrong:?}"));
                }
            }
            Err(e) => bad.push(format!("{what} {name}: {e}")),
        };
        check("hole", crate::boolean(&b, &prism(12.0, 8.0, 6.0, [-20.0, 20.0]), crate::BoolOp::Cut), -1.0);
        check("cut across the edge", crate::boolean(&b, &prism(25.0, 5.0, 30.0, [-20.0, 20.0]), crate::BoolOp::Cut), -1.0);
        check("join", crate::boolean(&b, &prism(12.0, 8.0, 6.0, [0.0, 12.0]), crate::BoolOp::Union), 1.0);
        if how.middle > 0.0 {
            // The middle of the side from (0, 0) to (22, -6), at the flat back: at the wall's top the
            // pillow leaves the wall smoothly, with nothing to round.
            check("fillet", crate::fillet(&b, &[Vec3::new(11.0, -3.0, -2.0)], 0.4).map(Some), -1.0);
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// A panel of a hundred cells: each its own pillow, the whole in the time printed.
#[test]
fn a_panel_of_cells() {
    let cells: Vec<Region2> = (0..100)
        .map(|i| {
            let (x, y) = (f64::from(i % 10) * 20.0, f64::from(i / 10) * 20.0);
            let r = 6.0 + f64::from(i * 7 % 4);
            let n = 5 + i % 3;
            plain(poly(
                &(0..n)
                    .map(|k| f64::from(k) / f64::from(n) * std::f64::consts::TAU)
                    .map(|a| [x + r * det::cos(a), y + r * det::sin(a)])
                    .collect::<Vec<_>>(),
            ))
        })
        .collect();
    // The last as the height is dragged: the outlines are solved.
    for tolerance in [0.02, 0.1] {
        let t = std::time::Instant::now();
        let made = inflate(&Plane::XY, &cells, &InflateOptions { tolerance, ..LENS }, &|_, _| false).unwrap();
        println!("100 cells at {tolerance}: {:.1?}", t.elapsed());
        assert_eq!(made.len(), 100);
        let tops: Vec<f64> = made.iter().map(|b| b.exact_bounds().unwrap().max.z).collect();
        let highest = tops.iter().copied().fold(0.0, f64::max);
        assert!((highest - 6.0).abs() < 0.1, "{highest}");
        assert!(tops.iter().any(|t| *t < 5.0), "a small cell rises less");
    }
}

/// The display mesh of a pillow is made in a moment and stays small.
#[test]
fn a_pillow_draws_fast() {
    let cells = [
        ("cell", poly(&[[0.0, 0.0], [22.0, -6.0], [38.0, 8.0], [30.0, 27.0], [9.0, 25.0], [-3.0, 12.0]])),
        ("five", poly(&[[42.0, 8.0], [60.0, -4.0], [74.0, 6.0], [70.0, 26.0], [34.0, 28.0]])),
        ("square", poly(&[[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]])),
        ("disc", Loop2::circle(v(0.0, 0.0), 20.0)),
    ];
    for (name, outer) in cells {
        for (roundness, tolerance) in [(0.5, 0.02), (0.5, 0.1), (1.0, 0.02), (0.3, 0.02)] {
            let b = made(&Plane::XY, &plain(outer.clone()), &InflateOptions { roundness, tolerance, ..LENS });
            let t = std::time::Instant::now();
            let mesh = b.mesh(&crate::display_tolerance(b.size())).unwrap();
            println!("draw {name} p {roundness} at {tolerance}: {:.0?}, {} triangles", t.elapsed(), mesh.triangles.len());
            assert!(mesh.triangles.len() < 200_000, "{name} {roundness}: {}", mesh.triangles.len());
        }
    }
}

/// On the plane's other side a pillow is the same solid, not one inside out, with a wall or none.
#[test]
fn a_flipped_pillow_is_the_right_way_out() {
    let r = plain(poly(&[[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]]));
    let low = InflateOptions { height: 4.0, ..LENS };
    for how in [
        low,
        InflateOptions { both_sides: false, ..low },
        InflateOptions { both_sides: false, middle: 2.0, rounding: 1.0, ..low },
        InflateOptions { both_sides: false, middle: 2.0, rounding: 0.5, ..low },
        InflateOptions { middle: 2.0, ..low },
    ] {
        let up = volume(&made(&Plane::XY, &r, &how));
        let down = volume(&made(&Plane::XY, &r, &InflateOptions { flip: true, ..how }));
        assert!(up > 1000.0 && (down / up - 1.0).abs() < 1e-3, "{how:?}: {up} {down}");
    }
}
