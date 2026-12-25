use ansatz_collision::involute::{Mesh, SpurGear};
use core::f64::consts::{PI, TAU};

fn gear(teeth: u32) -> SpurGear {
    SpurGear {
        teeth,
        module: 1.,
        pressure_angle: PI / 9.,
        thinning: 0.07,
    }
}

fn close(x: f64, y: f64) {
    assert!((x - y).abs() < 1e-9, "{x} != {y}");
}

fn midpoint([lo, hi]: [f64; 2]) -> f64 {
    (lo + hi) * 0.5
}

#[test]
fn centered_gear_reverses_across_full_backlash_before_moving() {
    let a = gear(18);
    let b = gear(36);
    let m = Mesh::new(a, b, [0., 0.], [27., 0.], 0.).unwrap();
    close(m.working_pressure_angle(), a.pressure_angle);
    close(
        m.backlash(),
        (a.thinning + b.thinning) * libm::cos(a.pressure_angle),
    );
    let initial_b = midpoint(m.bounds(0.).unwrap());
    close(initial_b, PI / 36.);
    let tie = Mesh::new(a, gear(26), [0., 0.], [22., 0.], 0.).unwrap();
    close(midpoint(tie.bounds(0.).unwrap()), PI / 26.);
    let [left, right] = m.input_bounds(initial_b).unwrap();
    close(right - left, 0.14 / 9.);
    assert_eq!(m.contacts(0., initial_b).unwrap(), vec![]);
    assert!(!m.contacts(right, initial_b).unwrap().is_empty());
    assert!(!m.contacts(left, initial_b).unwrap().is_empty());
    assert!(m.contacts(right + 0.001, initial_b).is_err());
    let [lo, hi] = m.bounds(12. * TAU).unwrap();
    close(midpoint([lo, hi]), initial_b - 6. * TAU);
    close(hi - lo, 0.14 / 18.);
    close(m.input_bounds(hi).unwrap()[1], 12. * TAU);
    close(m.input_bounds(lo).unwrap()[0], 12. * TAU);
}

// Independent witness check in each gear's own polar coordinates. It uses
// the radius of the reported point instead of a roll along the common normal.
fn on_flank(
    g: SpurGear,
    center: [f64; 2],
    angle: f64,
    tooth: u32,
    side: f64,
    point: [f64; 2],
    outward: [f64; 2],
) {
    assert!(tooth < g.teeth);
    let x = point[0] - center[0];
    let y = point[1] - center[1];
    let r = libm::hypot(x, y);
    let pitch = 0.5 * g.module * f64::from(g.teeth);
    let base = pitch * libm::cos(g.pressure_angle);
    assert!(r >= base.max(pitch - 1.25 * g.module) - 1e-9 && r <= pitch + g.module + 1e-9);
    let alpha = libm::acos((base / r).min(1.));
    let inv = |a: f64| libm::tan(a) - a;
    let half =
        (PI * g.module * 0.5 - g.thinning) / (2. * pitch) + inv(g.pressure_angle) - inv(alpha);
    let azimuth = angle + f64::from(tooth) * TAU / f64::from(g.teeth) + side * half;
    close(libm::cos(azimuth), x / r);
    close(libm::sin(azimuth), y / r);
    let normal = azimuth + side * (PI * 0.5 - alpha);
    close(libm::cos(normal), outward[0]);
    close(libm::sin(normal), outward[1]);
}

#[test]
fn witnesses_are_on_both_actual_teeth_and_normals_oppose() {
    for (na, nb, d, rotation) in [
        (18, 36, 27., 0.),
        (20, 40, 30., 1.19),
        (18, 54, 36.13, -2.85),
        (41, 23, 32., 2.67),
    ] {
        let (a, b) = (gear(na), gear(nb));
        let ca = [1.75, -4.2];
        let cb = [
            ca[0] + d * libm::cos(rotation),
            ca[1] + d * libm::sin(rotation),
        ];
        let m = Mesh::new(a, b, ca, cb, 0.56).unwrap();
        assert!(midpoint(m.bounds(0.56).unwrap()).abs() <= PI / f64::from(nb));
        let mut seen = [false; 2];
        for i in -330..=330 {
            let theta = f64::from(i) * 0.113;
            let [lo, hi] = m.bounds(theta).unwrap();
            for (side, beta) in [(1., hi), (-1., lo)] {
                let contacts = m.contacts(theta, beta).unwrap();
                assert!((1..=2).contains(&contacts.len()));
                seen[contacts.len() - 1] = true;
                for h in contacts {
                    close(h.gap, 0.);
                    on_flank(a, ca, theta, h.tooth_a, side, h.point, h.normal);
                    on_flank(
                        b,
                        cb,
                        beta,
                        h.tooth_b,
                        side,
                        h.point,
                        [-h.normal[0], -h.normal[1]],
                    );
                }
            }
        }
        assert_eq!(seen, [true, true]);
    }
}

#[test]
fn wider_centers_change_pressure_backlash_and_contact_ratio() {
    let pair = |distance| Mesh::new(gear(18), gear(54), [0., 0.], [distance, 0.], 0.).unwrap();
    let nominal = pair(36.);
    let wide = pair(36.2);
    assert!(wide.contact_ratio() < nominal.contact_ratio());
    assert!(wide.backlash() > nominal.backlash());
    assert!(wide.working_pressure_angle() > nominal.working_pressure_angle());
    // Over one tooth period the mean number of engaged tooth pairs is
    // the physical contact ratio.
    let mut count = 0;
    for i in 0..1000 {
        let angle = f64::from(i) * TAU / (18. * 1000.);
        let high = wide.bounds(angle).unwrap()[1];
        count += wide.contacts(angle, high).unwrap().len();
    }
    assert!((count as f64 / 1000. - wide.contact_ratio()).abs() < 0.0011);
}

#[test]
fn unthinned_standard_center_touches_both_sides() {
    let a = SpurGear {
        thinning: 0.,
        ..gear(20)
    };
    let b = SpurGear {
        thinning: 0.,
        ..gear(40)
    };
    let m = Mesh::new(a, b, [0., 0.], [30., 0.], 0.).unwrap();
    assert_eq!(m.backlash(), 0.);
    let [lo, hi] = m.bounds(0.37).unwrap();
    assert_eq!(lo, hi);
    let points = m.contacts(0.37, lo).unwrap();
    for sign in [-1., 1.] {
        assert!(points.iter().any(|h| h.normal[1] * sign > 0.));
    }
}

fn distance_to_outline(outline: &[[f64; 2]], point: [f64; 2]) -> f64 {
    let mut d = f64::INFINITY;
    for (a, b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
        let u = b[0] - a[0];
        let v = b[1] - a[1];
        let x = point[0] - a[0];
        let y = point[1] - a[1];
        let t = ((u * x + v * y) / (u * u + v * v)).clamp(0., 1.);
        let (dx, dy) = (x - t * u, y - t * v);
        d = d.min(dx * dx + dy * dy);
    }
    libm::sqrt(d)
}

#[test]
fn rendered_outline_is_ccw_and_follows_analytic_flanks() {
    for n in [18, 20, 36, 40, 54] {
        let a = gear(n);
        let profile = a.outline().unwrap();
        let pitch = 0.5 * f64::from(n);
        let (mut lo, mut hi) = (f64::INFINITY, 0.0_f64);
        for (p, q) in profile.iter().zip(profile.iter().cycle().skip(1)) {
            assert!(p[0] * q[1] - p[1] * q[0] >= -1e-10);
            assert_ne!(p, q);
            lo = lo.min(libm::hypot(p[0], p[1]));
            hi = hi.max(libm::hypot(p[0], p[1]));
        }
        close(lo, pitch - 1.25);
        close(hi, pitch + 1.);
        let m = Mesh::new(a, gear(18), [0., 0.], [pitch + 9., 0.], 0.).unwrap();
        for i in 0..50 {
            let theta = f64::from(i) * TAU / (50. * f64::from(n));
            let (s, c) = libm::sincos(theta);
            for beta in m.bounds(theta).unwrap() {
                for h in m.contacts(theta, beta).unwrap() {
                    let [x, y] = h.point;
                    let d = distance_to_outline(&profile, [x * c + y * s, y * c - x * s]);
                    assert!(d < 0.001, "profile error {d} on {n} teeth");
                }
            }
        }
    }
}

#[test]
fn impossible_or_unbounded_inputs_are_rejected() {
    let a = gear(18);
    let b = gear(36);
    for bad in [
        gear(12),
        gear(0),
        gear(513),
        SpurGear { module: -1., ..a },
        SpurGear {
            pressure_angle: f64::NAN,
            ..a
        },
        SpurGear {
            thinning: -0.001,
            ..a
        },
        SpurGear { thinning: 1.5, ..a },
    ] {
        assert!(bad.outline().is_err());
    }
    for d in [26.7, 26.76, 28., 29., 40., f64::NAN, f64::INFINITY] {
        assert!(
            Mesh::new(a, b, [0., 0.], [d, 0.], 0.).is_err(),
            "center distance {d}"
        );
    }
    for bad in [
        SpurGear { module: 2., ..a },
        SpurGear {
            pressure_angle: 0.4,
            ..a
        },
    ] {
        assert!(Mesh::new(bad, b, [0., 0.], [27., 0.], 0.).is_err());
    }
    let m = Mesh::new(a, b, [0., 0.], [27., 0.], 0.).unwrap();
    for angle in [f64::NAN, 1e6 + 1., f64::INFINITY] {
        assert!(m.bounds(angle).is_err());
        assert!(m.input_bounds(angle).is_err());
        assert!(m.contacts(0., angle).is_err());
        assert!(Mesh::new(a, b, [0., 0.], [27., 0.], angle).is_err());
    }
    let mut shape = serde_json::to_value(a).unwrap();
    shape["tip_radius"] = 0.1.into();
    assert!(serde_json::from_value::<SpurGear>(shape).is_err());
}

// Check the entire opposed outline against the other solid. This also
// tests the lands, root-to-base connections and non-working flanks.
fn outside_tooth(g: SpurGear, x: f64, y: f64, angle: f64) -> bool {
    let step = TAU / f64::from(g.teeth);
    let pitch = 0.5 * g.module * f64::from(g.teeth);
    let r = libm::hypot(x, y);
    if r >= pitch + g.module - 1e-10 {
        return true;
    }
    if r < pitch - 1.25 * g.module - 1e-10 {
        return false;
    }
    let delta = libm::remainder(libm::atan2(y, x) - angle, step).abs();
    let alpha = libm::acos((pitch * libm::cos(g.pressure_angle) / r).min(1.));
    let half = 0.25 * step - g.thinning / (2. * pitch)
        + (libm::tan(g.pressure_angle) - g.pressure_angle)
        - (libm::tan(alpha) - alpha);
    delta >= half - 1e-10
}

#[test]
fn every_tooth_clears_the_opposing_root_and_nonworking_flanks() {
    for (n, k, m, offset) in [(18, 54, 1., 0.), (20, 40, 1.5, 0.), (41, 23, 1., 0.15)] {
        let a = SpurGear {
            module: m,
            ..gear(n)
        };
        let b = SpurGear {
            module: m,
            ..gear(k)
        };
        let d = 0.5 * m * f64::from(n + k) + offset;
        let pair = Mesh::new(a, b, [0., 0.], [d, 0.], 0.).unwrap();
        let (oa, ob) = (a.outline().unwrap(), b.outline().unwrap());
        for j in 0..24 {
            let theta = TAU * f64::from(j) / (24. * f64::from(n));
            let bounds = pair.bounds(theta).unwrap();
            for beta in [bounds[0], midpoint(bounds), bounds[1]] {
                for (profile, angle, other, other_angle, offset) in
                    [(&oa, theta, b, beta, -d), (&ob, beta, a, theta, d)]
                {
                    let (s, c) = libm::sincos(angle);
                    for &[x, y] in profile {
                        let (u, v) = (offset + c * x - s * y, s * x + c * y);
                        assert!(
                            outside_tooth(other, u, v, other_angle),
                            "{n}:{k} tooth overlap at {theta} {beta} {u} {v}"
                        );
                    }
                }
            }
        }
    }
}
