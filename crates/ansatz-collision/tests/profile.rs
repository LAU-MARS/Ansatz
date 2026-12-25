use ansatz_collision::profile::{Cam, Ratchet};
use core::f64::consts::{PI, TAU};

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 2e-10, "{a} and {b} differ");
}

fn cam(offset: f64) -> Cam {
    Cam {
        radius: 14.,
        eccentricity: 5.,
        roller_radius: 3.,
        offset,
    }
}

fn wheel() -> Ratchet {
    Ratchet {
        teeth: 12,
        root_radius: 14.,
        tip_radius: 18.,
    }
}

fn rotate([x, y]: [f64; 2], a: f64) -> [f64; 2] {
    [
        libm::cos(a) * x - libm::sin(a) * y,
        libm::sin(a) * x + libm::cos(a) * y,
    ]
}

fn area2(poly: &[[f64; 2]]) -> f64 {
    poly.iter()
        .zip(poly.iter().cycle().skip(1))
        .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
        .sum()
}

#[test]
fn eccentric_roller_witness_belongs_to_both_surfaces() {
    for offset in [-11.9, -3., 0., 5., 11.9] {
        let cam = cam(offset);
        let outline = cam.outline().unwrap();
        assert!(area2(&outline) > 0.);
        for [x, y] in outline {
            close(libm::hypot(x, y + cam.eccentricity), cam.radius);
        }
        let max = cam.max_height().unwrap();
        let min = cam.min_height().unwrap();
        let top = cam.peak_angle().unwrap();
        let bottom = -libm::asin(offset / (cam.radius + cam.roller_radius - cam.eccentricity));
        close(cam.sample(top).unwrap().height, max);
        close(cam.sample(bottom).unwrap().height, min);
        for i in -360..=360 {
            let angle = TAU * f64::from(i) / 180.;
            let [cx, cy] = rotate([0., -cam.eccentricity], angle);
            let sample = cam.sample(angle).unwrap();
            let [x, y] = sample.point;
            let [nx, ny] = sample.normal;
            close(libm::hypot(nx, ny), 1.);
            assert!(ny > 0.);
            close(x - cx, nx * cam.radius);
            close(y - cy, ny * cam.radius);
            close(cam.offset - x, nx * cam.roller_radius);
            close(sample.height - y, ny * cam.roller_radius);
            assert!(sample.height >= min - 1e-10 && sample.height <= max + 1e-10);
        }
    }
}

#[test]
fn cam_detects_hidden_limit_crossings_and_releases_in_reverse() {
    for offset in [-10., 0., 10.] {
        let cam = cam(offset);
        let min = cam.min_height().unwrap();
        let max = cam.max_height().unwrap();
        let limit = (min + max) * 0.5;
        let bottom = -libm::asin(offset / (cam.radius + cam.roller_radius - cam.eccentricity));
        for sign in [-1., 1.] {
            for turns in [-10000., -1., 0., 16., 10000.] {
                let a = bottom + turns * TAU;
                let b = a + sign * 8. * TAU;
                let stop = cam.first_limit(a, b, limit).unwrap().unwrap();
                assert!((stop - a) * sign > 0. && (stop - a) * sign < TAU);
                close(cam.sample(stop).unwrap().height, limit);
                assert_eq!(cam.first_limit(a, stop, limit).unwrap(), None);
                assert_eq!(cam.first_limit(stop, b, limit).unwrap(), Some(stop));
                assert_eq!(cam.first_limit(stop, a, limit).unwrap(), None);
                assert_eq!(cam.first_limit(a, b, max).unwrap(), None);
                assert_eq!(cam.first_limit(a, b, min).unwrap(), Some(a));
                close(cam.peak(a, b).unwrap(), max);
                close(cam.peak(a, stop).unwrap(), limit);
                close(cam.peak(stop, a).unwrap(), limit);
            }
        }
    }
}

#[test]
fn first_stop_is_the_earliest_crossing_for_offset_guides() {
    for offset in [-11.99, -5., 0., 7., 11.99] {
        let c = cam(offset);
        let low = c.min_height().unwrap();
        let high = c.max_height().unwrap();
        for i in 0..53 {
            let start = f64::from(i - 24) * 0.413;
            let step = f64::from((i * 17) % 23 - 11) * 0.46;
            let end = start + step;
            let limit = low + (high - low) * f64::from((i * 11) % 31 + 1) / 32.;
            let hit = c.first_limit(start, end, limit).unwrap();
            if let Some(q) = hit {
                assert!((q - start) * (end - q) >= 0.);
                if start == q {
                    assert!(c.sample(q).unwrap().height >= limit - 1e-10);
                    continue;
                }
                close(c.sample(q).unwrap().height, limit);
                assert!(c.sample(q + step.signum() * 1e-6).unwrap().height > limit);
            }
            let last = hit.unwrap_or(end);
            for k in 0..64 {
                let probe = start + (last - start) * f64::from(k) / 64.;
                assert!(c.sample(probe).unwrap().height <= limit + 1e-10);
            }
        }
    }
}

#[test]
fn constant_radius_and_just_touching_stops_are_not_false_obstructions() {
    let fixed = Cam {
        eccentricity: 0.,
        ..cam(0.)
    };
    assert_eq!(fixed.first_limit(0., TAU, 17.).unwrap(), None);
    assert_eq!(fixed.first_limit(0., TAU, 16.).unwrap(), Some(0.));
    close(fixed.peak(-TAU, 1.5 * TAU).unwrap(), 17.);
    let c = cam(0.);
    assert_eq!(c.first_limit(0., 0., 12.).unwrap(), None);
    assert_eq!(c.first_limit(0., PI, 22.).unwrap(), None);
    close(c.peak(-TAU, 0.).unwrap(), 22.);
    close(
        c.peak(-PI / 2., PI / 2.).unwrap(),
        libm::sqrt(17. * 17. - 25.),
    );
    close(
        c.peak(5. * PI / 2., 3. * PI / 2.).unwrap(),
        libm::sqrt(17. * 17. - 25.),
    );
}

// Intersect a vertical ray through the guide with all rendered line segments.
// The highest intersection at x=0 is the tip height except precisely at a
// locking shoulder, where that face coincides with the side of the pawl.
fn top(vertices: &[[f64; 2]], x: f64) -> f64 {
    vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .filter_map(|(a, b)| {
            let t = (x - a[0]) / (b[0] - a[0]);
            (0. ..=1.).contains(&t).then_some(a[1] + (b[1] - a[1]) * t)
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

#[test]
fn ratchet_profiles_agree_with_every_rendered_chord_and_clear_the_pawl() {
    for ratchet in [
        wheel(),
        Ratchet {
            teeth: 7,
            root_radius: 8.,
            tip_radius: 16.,
        },
        Ratchet {
            teeth: 23,
            root_radius: 14.,
            tip_radius: 15.,
        },
    ] {
        let outline = ratchet.outline().unwrap();
        let chisel = ratchet.pawl_outline().unwrap();
        assert_eq!(outline.len(), 2 * ratchet.teeth as usize);
        assert!(area2(&outline) > 0. && area2(&chisel) > 0.);
        let [width, rise] = chisel[1];
        for tooth in 0..ratchet.teeth {
            let mut old = ratchet.root_radius;
            for i in 1..40 {
                let angle = (f64::from(tooth) + f64::from(i) / 40.) * ratchet.pitch();
                let sample = ratchet.sample(angle).unwrap();
                assert!(sample.height > old && sample.height < ratchet.tip_radius);
                old = sample.height;
                assert_eq!(sample.point, [0., sample.height]);
                let vertices: Vec<_> = outline.iter().map(|&v| rotate(v, angle)).collect();
                close(top(&vertices, 0.), sample.height);
                let [nx, ny] = sample.normal;
                close(libm::hypot(nx, ny), 1.);
                assert!(ny > 0. && nx < 0.);
                let delta = width * 1e-6;
                close((top(&vertices, delta) - sample.height) * ny, -nx * delta);
                for k in 1..=16 {
                    let t = f64::from(k) / 16.;
                    assert!(top(&vertices, width * t) < sample.height + rise * t);
                }
            }
        }
    }
}

#[test]
fn ratchet_stations_are_stable_at_positive_and_negative_pitch_boundaries() {
    let ratchet = wheel();
    for i in [-12345, -17, -1, 0, 1, 2, 15, 12345] {
        let q = f64::from(i) * ratchet.pitch();
        let approach = q - 1e-7;
        assert_eq!(ratchet.station(approach).unwrap(), i64::from(i) - 1);
        assert!(ratchet.sample(approach).unwrap().height > ratchet.tip_radius - 1e-4);
        assert_eq!(ratchet.station(q).unwrap(), i64::from(i));
        assert_eq!(ratchet.sample(q).unwrap().height, ratchet.root_radius);
        let shoulder = ratchet.lock(q).unwrap();
        assert_eq!(shoulder.normal, [1., 0.]);
        assert_eq!(shoulder.point, [0., 16.]);
        assert!(ratchet.lock(approach).is_err());
        assert_eq!(ratchet.station(q + 1e-7).unwrap(), i64::from(i));
    }
}

#[test]
fn invalid_or_out_of_range_inputs_fail_closed() {
    for bad in [
        Cam {
            radius: 0.,
            ..cam(0.)
        },
        Cam {
            roller_radius: -2.,
            ..cam(0.)
        },
        Cam {
            eccentricity: 14.,
            ..cam(0.)
        },
        Cam {
            eccentricity: -3.,
            ..cam(0.)
        },
        cam(12.),
        cam(-12.),
        cam(f64::INFINITY),
        cam(f64::NAN),
    ] {
        assert!(bad.outline().is_err());
        assert!(bad.peak(0., 1.).is_err());
        assert!(bad.first_limit(0., 1., 1.).is_err());
    }
    for bad in [
        Ratchet {
            teeth: 0,
            ..wheel()
        },
        Ratchet {
            teeth: 513,
            ..wheel()
        },
        Ratchet {
            root_radius: 0.,
            ..wheel()
        },
        Ratchet {
            tip_radius: 14.1,
            ..wheel()
        },
        Ratchet {
            tip_radius: f64::NAN,
            ..wheel()
        },
    ] {
        assert!(bad.outline().is_err());
        assert!(bad.station(0.).is_err());
        assert!(bad.pawl_outline().is_err());
    }
    for angle in [f64::NAN, f64::INFINITY, 1e50] {
        assert!(cam(0.).sample(angle).is_err());
        assert!(wheel().sample(angle).is_err());
        assert!(wheel().lock(angle).is_err());
    }
    assert!(cam(0.).first_limit(0., 1., f64::NAN).is_err());
}
