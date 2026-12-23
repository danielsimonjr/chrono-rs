//! `SystemNsc::force_network` and `SystemSmc::force_network` (UpdateNetwork
//! of ChMulticoreVisualizationVSG) against the contacts of a step: the
//! plugin needs a window, so no compiled reference exists.

use chrono_rs::collision::system::{ModelShape, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::force_network::{
    ForceNetwork, NetworkAnchor, NetworkColoring, NetworkOptions, NetworkRadius, NetworkSegment,
};
use chrono_rs::multicore_contact::smc::Displacement;
use chrono_rs::multicore_contact::system::{ContactReport, RigidBody, SystemNsc, SystemSmc};
use chrono_rs::physics::contact_material::{ContactMaterialNsc, ContactMaterialSmc};

const DT: f64 = 1e-3;

/// A fixed floor 6 m long and three balls of radius 0.1 on it at x = 0, 1 and
/// 2, the mass growing with x, sliding along Y. The shape of the last ball
/// sits 0.05 m off its center of mass.
fn bodies() -> Vec<(RigidBody, ShapeInstance)> {
    (0..4)
        .map(|k| {
            let x = k as f64 - 1.;
            let (shape, position, offset, mass) = match k {
                0 => {
                    let half = Vec3::new(3., 2., 0.1);
                    (
                        ModelShape::Box { half },
                        Vec3::ZERO,
                        Vec3::new(0., 0., -0.1),
                        1.,
                    )
                }
                _ => (
                    ModelShape::Sphere { radius: 0.1 },
                    Vec3::new(x, 0., 0.0999),
                    Vec3::new(if k == 3 { 0.05 } else { 0. }, 0., 0.),
                    k as f64,
                ),
            };
            let j = Vec3::new(1., 1., 1.);
            let mut b = RigidBody::new(mass, j, Vec3::ZERO, position, Quat::IDENTITY).unwrap();
            b.set_fixed(k == 0);
            assert!(b.set_velocity(Vec3::new(0., if k == 0 { 0. } else { 0.5 }, 0.)));
            let instance = ShapeInstance {
                shape,
                position: offset,
                rotation: Quat::IDENTITY,
            };
            (b, instance)
        })
        .collect()
}

fn nsc() -> SystemNsc {
    let mut sys = SystemNsc::new();
    let mut material = ContactMaterialNsc::default();
    material.friction.set_friction(0.25);
    for (b, shape) in bodies() {
        sys.add_body(b, &[(shape, material)]).unwrap();
    }
    assert!(sys.set_gravity(Vec3::new(0., 0., -10.)));
    sys.step(DT).unwrap();
    assert_eq!(sys.contacts().len(), 3);
    sys
}

fn smc() -> SystemSmc {
    let mut sys = SystemSmc::new();
    let mut s = *sys.solver_settings();
    s.smc.displacement = Displacement::MultiStep;
    assert!(sys.set_solver_settings(s));
    let mut material = ContactMaterialSmc::default();
    material.friction.set_friction(0.25);
    for (b, shape) in bodies() {
        sys.add_body(b, &[(shape, material)]).unwrap();
    }
    sys.step(DT).unwrap();
    sys.step(DT).unwrap();
    assert_eq!(sys.contacts().len(), 3);
    sys
}

fn middle(r: &ContactReport) -> Vec3 {
    (r.point_a + r.point_b) * 0.5
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).norm() < 1e-12
}

#[test]
fn a_network_joins_each_ball_to_its_contact() {
    let sys = nsc();
    let options = NetworkOptions::default();
    let net: ForceNetwork = sys.force_network(&options).unwrap();
    let reports = sys.report_contacts().unwrap();
    // The floor (6 m) is larger than ten median sizes (0.2 m): one
    // half-segment per contact, from the contact point to the ball.
    assert!((net.median_body_size - 0.2).abs() < 1e-12);
    assert_eq!((net.contacts, net.segments.len()), (3, 3));
    for ((s, r), k) in net.segments.iter().zip(&reports).zip(1..) {
        let s: &NetworkSegment = s;
        assert!(near(s.from, middle(r)));
        assert!(near(s.to, sys.bodies()[k].position()));
        assert_eq!(s.value, r.force.x);
        assert!((s.radius - 0.02).abs() < 1e-12);
    }
    let largest = reports.iter().map(|r| r.force.x).fold(0., f64::max);
    assert_eq!(net.range, [0., largest]);
    // With a larger size factor and half-length the floor anchors its half
    // too, first in the pair.
    let wide = NetworkOptions {
        size_factor: 35.,
        max_half_length: 5.,
        ..options
    };
    let net = sys.force_network(&wide).unwrap();
    assert_eq!((net.contacts, net.segments.len()), (3, 6));
    assert!(near(net.segments[0].from, Vec3::ZERO));
    // The half-length alone drops the far halves of the floor.
    let short = NetworkOptions {
        max_half_length: 1.5,
        ..wide
    };
    assert_eq!(sys.force_network(&short).unwrap().segments.len(), 5);
    let none = NetworkOptions {
        max_half_length: 0.05,
        ..options
    };
    let net = sys.force_network(&none).unwrap();
    assert_eq!((net.contacts, net.range), (0, [0., 1.]));
}

#[test]
fn thresholds_ranges_and_radii_follow_the_forces() {
    let sys = nsc();
    let forces: Vec<f64> = sys
        .report_contacts()
        .unwrap()
        .iter()
        .map(|r| r.force.x)
        .collect();
    assert!(forces[0] < forces[1] && forces[1] < forces[2]);
    let count = |threshold: f64, relative: bool| {
        let options = NetworkOptions {
            threshold,
            relative,
            ..NetworkOptions::default()
        };
        sys.force_network(&options).unwrap().contacts
    };
    // A contact must pass the threshold.
    assert_eq!(count(forces[1], false), 1);
    assert_eq!(count(forces[1] * (1. - 1e-12), false), 2);
    let mean = forces.iter().sum::<f64>() / 3.;
    assert_eq!(count(forces[0] / mean * 1.001, true), 2);
    assert_eq!(count(forces[2] / mean * 1.001, true), 0);
    let options = NetworkOptions {
        range: Some([1., 5.]),
        radius: NetworkRadius::Scaled {
            radius: [0.01, 0.03],
            force: [forces[0], forces[1]],
        },
        ..NetworkOptions::default()
    };
    let net = sys.force_network(&options).unwrap();
    assert_eq!(net.range, [1., 5.]);
    let radii: Vec<f64> = net.segments.iter().map(|s| s.radius).collect();
    assert_eq!(radii[0], 0.01);
    assert!((radii[1] - 0.03).abs() < 1e-15 && (radii[2] - 0.03).abs() < 1e-15);
    let constant = NetworkOptions {
        radius: NetworkRadius::Constant(0.007),
        ..NetworkOptions::default()
    };
    let net = sys.force_network(&constant).unwrap();
    assert!(net.segments.iter().all(|s| s.radius == 0.007));
}

#[test]
fn colorings_and_anchors_match_the_contacts() {
    // The balls slide: the friction is at its limit.
    let sys = nsc();
    let options = |coloring, anchor| NetworkOptions {
        coloring,
        anchor,
        ..NetworkOptions::default()
    };
    let body = NetworkAnchor::BodyCenter;
    let ratio = sys
        .force_network(&options(NetworkColoring::CoulombRatio, body))
        .unwrap();
    assert_eq!(ratio.range, [0., 1.]);
    for s in &ratio.segments {
        assert!((s.value - 1.).abs() < 1e-6, "{}", s.value);
    }
    // Shape centers are those of the collision run, before the step moved
    // the bodies: ball 3 carries its shape at x + 0.05.
    let shape = options(NetworkColoring::NormalForce, NetworkAnchor::ShapeCenter);
    let net = sys.force_network(&shape).unwrap();
    assert!(near(net.segments[2].to, Vec3::new(2.05, 0., 0.0999)));
    let moved = options(NetworkColoring::TangentialDisplacement, body);
    let net = sys.force_network(&moved).unwrap();
    assert!(net.segments.iter().all(|s| s.value == 0.));

    let sys = smc();
    let net = sys.force_network(&moved).unwrap();
    assert_eq!(net.contacts, 3);
    for (s, k) in net.segments.iter().zip(1i64..) {
        let slot = sys.history().iter().find(|h| h.neighbor == [0, k, 0]);
        let stored = slot.unwrap().displacement.norm();
        assert!(stored > 0. && (s.value - stored).abs() < 1e-15);
    }
    let net = sys
        .force_network(&options(NetworkColoring::NormalForce, body))
        .unwrap();
    let reports = sys.report_contacts().unwrap();
    for (s, r) in net.segments.iter().zip(&reports) {
        assert!((s.value - r.force.x).abs() < 1e-9 * r.force.x);
    }
    let ratio = sys
        .force_network(&options(NetworkColoring::CoulombRatio, body))
        .unwrap();
    for (s, r) in ratio.segments.iter().zip(&reports) {
        let t = (r.force.y * r.force.y + r.force.z * r.force.z).sqrt();
        assert!((s.value - t / (0.25 * r.force.x)).abs() < 1e-6);
    }
}

#[test]
fn regions_keep_the_contact_points_inside() {
    let sys = nsc();
    let count = |slab, region| {
        let options = NetworkOptions {
            slab,
            region,
            ..NetworkOptions::default()
        };
        sys.force_network(&options).map(|n| n.contacts)
    };
    // The normal of the slab is normalized: half-thickness 0.6 around x = 1.5.
    let at = Vec3::new(1.5, 0., 0.);
    let slab = Some((at, Vec3::new(10., 0., 0.), 0.6));
    assert_eq!(count(slab, None), Some(2));
    let lo = Vec3::new(-1., -1., -1.);
    assert_eq!(count(None, Some((lo, Vec3::new(1.5, 1., 1.)))), Some(2));
    assert_eq!(count(slab, Some((lo, Vec3::new(1.5, 1., 1.)))), Some(1));
    for corner in [Vec3::new(3., -1., -0.5), Vec3::new(3., 1., -0.5)] {
        assert_eq!(count(None, Some((lo, corner))), Some(0));
    }
    assert_eq!(count(Some((at, Vec3::ZERO, 1.)), None), None);
    assert_eq!(
        count(Some((at, Vec3::new(1., 0., 0.), f64::NAN)), None),
        None
    );
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert_eq!(count(None, Some((lo, nan))), None);
}

#[test]
fn invalid_options_and_systems_without_a_step() {
    let sys = nsc();
    for bad in [
        NetworkOptions {
            threshold: f64::NAN,
            ..NetworkOptions::default()
        },
        NetworkOptions {
            size_factor: -1.,
            ..NetworkOptions::default()
        },
        NetworkOptions {
            range: Some([0., f64::INFINITY]),
            ..NetworkOptions::default()
        },
        NetworkOptions {
            radius: NetworkRadius::Constant(f64::NAN),
            ..NetworkOptions::default()
        },
    ] {
        assert!(!bad.valid());
        assert!(sys.force_network(&bad).is_none());
    }
    let empty = SystemNsc::new().force_network(&NetworkOptions::default());
    let expected = ForceNetwork {
        range: [0., 1.],
        ..ForceNetwork::default()
    };
    assert_eq!(empty, Some(expected));
    let empty = SystemSmc::new().force_network(&NetworkOptions::default());
    assert_eq!(empty.unwrap().contacts, 0);
    // A body added after the step only adds its size.
    let mut sys = nsc();
    let (b, shape) = bodies().remove(1);
    let material = ContactMaterialNsc::default();
    sys.add_body(b, &[(shape, material)]).unwrap();
    let net = sys.force_network(&NetworkOptions::default()).unwrap();
    assert_eq!(net.contacts, 3);
}

#[test]
fn the_median_size_leaves_out_fixed_bodies() {
    // Sizes 0.2, 0.4 and 1.2 m beside a fixed floor of 6 m: the median is
    // 0.4 m, and a size factor of 2 leaves the largest without a segment.
    let mut sys = SystemNsc::new();
    let material = ContactMaterialNsc::default();
    let (floor, shape) = bodies().remove(0);
    sys.add_body(floor, &[(shape, material)]).unwrap();
    for (x, radius) in [(0., 0.1), (1., 0.2), (-1.5, 0.6)] {
        let at = Vec3::new(x, 0., radius - 1e-4);
        let j = Vec3::new(1., 1., 1.);
        let b = RigidBody::new(1., j, Vec3::ZERO, at, Quat::IDENTITY).unwrap();
        let ball = ShapeInstance {
            shape: ModelShape::Sphere { radius },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        sys.add_body(b, &[(ball, material)]).unwrap();
    }
    assert_eq!(sys.step(DT).unwrap().contacts, 3);
    let options = NetworkOptions {
        size_factor: 2.,
        max_half_length: 1.,
        ..NetworkOptions::default()
    };
    let net = sys.force_network(&options).unwrap();
    assert!((net.median_body_size - 0.4).abs() < 1e-12);
    assert_eq!(net.contacts, 2);
}
