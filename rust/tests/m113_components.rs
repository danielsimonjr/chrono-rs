//! M113 hardpoints, prescribed-travel loads and assembled mass properties.
use chrono_rs::{
    composite::{Component, MassProperties},
    driveline::track::{m113_components, AxialLoad, M113Travel},
    math::{Frame, Quat, Vec3},
};

struct Reference {
    row: Vec<f64>,
    next: usize,
}
impl Reference {
    fn check(&mut self, x: f64) {
        self.near(x, 1e-12);
    }
    fn near(&mut self, x: f64, tolerance: f64) {
        let expected = self.row[self.next];
        assert!(
            (x - expected).abs() < tolerance + 1e-13 * expected.abs(),
            "case {} field {}: {x} vs {expected}",
            self.row[0],
            self.next
        );
        self.next += 1;
    }
    fn point(&mut self, p: Vec3) {
        for x in [p.x, p.y, p.z] {
            self.check(x);
        }
    }
    fn frame(&mut self, f: Frame) {
        self.point(f.position);
        let q = f.rotation;
        let values = [q.w, q.x, q.y, q.z];
        let dot: f64 = values
            .iter()
            .zip(&self.row[self.next..])
            .map(|(x, y)| x * y)
            .sum();
        for x in values {
            self.check(x * dot.signum());
        }
    }
    fn part(&mut self, c: Component) {
        self.frame(c.frame);
        self.check(c.mass);
        for (i, row) in c.inertia.iter().enumerate() {
            self.check(row[i]);
        }
    }
    fn load(&mut self, l: Option<AxialLoad>) {
        for x in l.map_or([0.; 3], |s| [s.length, s.velocity, s.force]) {
            self.check(x);
        }
    }
    fn properties(&mut self, p: MassProperties) {
        self.check(p.mass);
        self.point(p.com);
        for (i, j) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)] {
            // Chrono shifts the origin tensor back to the COM.
            self.near(p.inertia[i][j], 4e-9);
        }
    }
}

#[test]
fn transformed_suspensions_and_tensioners() {
    let rows = include_str!("m113-components.csv").lines();
    assert_eq!(rows.clone().count(), 6);
    for (case, line) in rows.enumerate() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 616);
        assert_eq!(r[0], case as f64);
        let travel = |i: usize| M113Travel {
            angles: r[i..i + 5].try_into().unwrap(),
            speeds: r[i + 5..i + 10].try_into().unwrap(),
            idler_position: r[i + 10],
            idler_speed: r[i + 11],
        };
        let reference = Frame::new(
            Vec3::new(r[1], r[2], r[3]),
            Quat::new(r[4], r[5], r[6], r[7]),
        );
        let m = m113_components(reference, travel(8), travel(20)).unwrap();
        let mut t = Reference { row: r, next: 32 };
        t.part(m.chassis);
        t.frame(m.driver);
        for side in [&m.left, &m.right] {
            t.part(side.sprocket);
            let i = side.idler;
            t.part(i.carrier);
            t.part(i.wheel);
            t.point(i.carrier_chassis);
            t.point(i.tsda_chassis);
            t.point(i.tsda_carrier);
            t.load(Some(i.tensioner));
            for (index, s) in side.suspensions.iter().enumerate() {
                t.part(s.arm);
                t.part(s.wheel);
                t.point(s.arm_chassis);
                t.point(s.arm_wheel);
                t.point(s.shock_c);
                t.point(s.shock_a);
                t.check(s.angle);
                t.check(s.speed);
                t.check(s.spring_torque);
                assert_eq!(s.shock.is_some(), matches!(index, 0 | 1 | 4));
                t.load(s.shock);
                if let Some(load) = s.shock {
                    assert!(load.force * load.velocity <= 0.);
                }
            }
            t.check(side.shoes.len() as f64);
            t.part(side.shoes[0]);
            t.part(*side.shoes.last().unwrap());
            t.properties(side.properties);
        }
        t.properties(m.properties);
        assert_eq!(t.next, 616);
    }
}

#[test]
fn preload_and_invalid_travel() {
    let rest = M113Travel::default();
    let rig = m113_components(Frame::IDENTITY, rest, rest).unwrap();
    assert!((rig.properties.mass - 11342.86).abs() < 1e-9);
    assert_eq!(rig.left.idler.tensioner.force, 270_000.);
    assert_eq!(rig.right.suspensions[0].spring_torque, -10_000.);
    for travel in [
        M113Travel {
            angles: [std::f64::consts::PI; 5],
            ..rest
        },
        M113Travel {
            angles: [f64::NAN; 5],
            ..rest
        },
        M113Travel {
            speeds: [f64::MAX; 5],
            ..rest
        },
        M113Travel {
            idler_position: 0.5,
            ..rest
        },
        M113Travel {
            idler_speed: f64::INFINITY,
            ..rest
        },
    ] {
        assert!(m113_components(Frame::IDENTITY, rest, travel).is_none());
    }
    let invalid = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..Frame::IDENTITY
    };
    assert!(m113_components(invalid, rest, rest).is_none());
}
