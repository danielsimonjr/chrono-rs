// Replays src/tests/rust/multicore-resistance.sh, including the six
// individual impulse components from ChSystemMulticoreNSC.
use chrono_rs::{
    math::{Quat, Vec3},
    multicore_contact::{
        sliding::{Ball, Resistance, Sliding, Wall},
        spheres::{FixedBox, Partner, Settings, Sphere},
    },
};
const DT: f64 = 1. / 256.;
fn solver() -> Sliding {
    Sliding {
        normal_iterations: 4,
        friction: 0.45,
        settings: Settings {
            gravity: -10. * Vec3::Z,
            iterations: 8,
            ..Settings::default()
        },
        ..Sliding::default()
    }
}
fn scene(i: usize) -> (Vec<Ball>, Wall, Vec3, Resistance) {
    let axis = [Vec3::Y, Vec3::Z, Vec3::ZERO][i];
    let wall = Wall {
        shape: FixedBox {
            center: -0.125 * Vec3::Z,
            half: Vec3::new(2., 2., 0.125),
        },
        orientation: Quat::IDENTITY,
        velocity: if i == 2 {
            Vec3::ZERO
        } else {
            Vec3::new(0.0625, 0.03125, 0.125)
        },
    };
    let balls = (0..if i == 1 { 2 } else { 1 })
        .map(|j| {
            let x = if i == 1 {
                if j == 0 {
                    -0.5
                } else {
                    0.5
                }
            } else {
                -0.375
            };
            Ball {
                sphere: Sphere {
                    position: Vec3::new(x, 0.125, 0.5),
                    velocity: if i == 2 {
                        Vec3::ZERO
                    } else {
                        Vec3::new(if j == 0 { 0.125 } else { -0.125 }, -0.25, -0.125)
                    },
                    radius: 0.5,
                    mass: if j == 0 { 1. } else { 1.5 },
                },
                angular_velocity: if i == 2 {
                    0.75 * Vec3::Z
                } else {
                    Vec3::new(0.5, 1., if j == 0 { 0.75 } else { -1. })
                },
            }
        })
        .collect();
    (
        balls,
        wall,
        axis * 0.75,
        Resistance {
            rolling: 1. / 32.,
            spinning: if i == 2 { 0. } else { 1. / 64. },
            iterations: 12,
        },
    )
}

#[test]
fn chrono_six_rows_per_contact_including_turntable_tilt_and_free_twist() {
    let solver = solver();
    let mut csv = include_str!("multicore-resistance.csv").lines();
    for id in 0..3 {
        let (mut balls, wall, omega, friction) = scene(id);
        let (mut split, mut walls, mut parallel) = (balls.clone(), [wall], [wall]);
        let mut peak = [0_f64; 8];
        let mut count = 0;
        for step in 1..=if id == 2 { 4 } else { 64 } {
            let pre = balls.clone();
            let old_center = walls[0].shape.center;
            let out = solver
                .step_rotating(&mut balls, &mut walls, &[omega], Some(friction), DT, 1)
                .unwrap();
            let more = solver
                .step_rotating(&mut split, &mut parallel, &[omega], Some(friction), DT, 8)
                .unwrap();
            assert_eq!(out, more);
            assert_eq!(balls, split);
            assert_eq!(walls, parallel);
            assert!((1..=12).contains(&out.spinning_iterations));
            assert!(out.residual.is_finite());
            let angle = Quat::from_axis_angle(omega, omega.norm() * DT * (step as f64));
            assert!((angle.vector() - walls[0].orientation.vector()).norm() < 1e-14);
            assert!((angle.w - walls[0].orientation.w).abs() < 1e-14);
            let row = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert!(row.iter().all(|v| v.is_finite()));
            assert_eq!(row[..3], [id as f64, step as f64, out.hits.len() as f64]);
            assert_eq!(row.len(), 27 + 12 * out.hits.len());
            let vector = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            let mut force = Vec3::ZERO;
            let mut torque = Vec3::ZERO;
            let mut dp = [Vec3::ZERO; 2];
            let mut dh = [Vec3::ZERO; 2];
            for (i, h) in out.hits.iter().enumerate() {
                count += 1;
                let hit = h.contact;
                let j = hit.sphere;
                let k = 27 + 12 * i;
                let other = match hit.partner {
                    Partner::Sphere(s) => s as f64,
                    Partner::Box(s) => -1. - s as f64,
                };
                assert_eq!([j as f64, other], row[k..k + 2]);
                peak[0] = peak[0]
                    .max((hit.gap - row[k + 2]).abs())
                    .max((hit.normal - vector(k + 3)).norm_inf());
                peak[1] = peak[1].max((h.impulse - vector(k + 6)).norm_inf());
                peak[2] = peak[2].max((h.angular_impulse - vector(k + 9)).norm_inf());
                let moment = -0.5 * hit.normal.cross(h.impulse);
                dp[j] += h.impulse;
                dh[j] += moment + h.angular_impulse;
                if let Partner::Sphere(s) = hit.partner {
                    dp[s] -= h.impulse;
                    dh[s] += moment - h.angular_impulse;
                } else {
                    let arm = pre[j].sphere.position - old_center - (0.5 + hit.gap) * hit.normal;
                    force -= h.impulse / DT;
                    torque -= (arm.cross(h.impulse) + h.angular_impulse) / DT;
                }
                if id == 2 && step == 1 {
                    // SPINNING with a zero spin coefficient leaves the
                    // twist multiplier unprojected, unlike SLIDING mode.
                    assert!((h.angular_impulse.z + 0.075).abs() < 1e-6);
                }
            }
            peak[3] = peak[3].max((force - vector(3)).norm_inf());
            peak[4] = peak[4].max((torque - vector(6)).norm_inf());
            for (j, b) in balls.iter().enumerate() {
                let v = b.sphere.velocity - pre[j].sphere.velocity - DT * solver.settings.gravity;
                let w = b.angular_velocity - pre[j].angular_velocity;
                assert!((b.sphere.mass * v - dp[j]).norm() < 2e-14);
                assert!((0.1 * b.sphere.mass * w - dh[j]).norm() < 2e-14);
                peak[5] = peak[5].max((b.sphere.position - vector(9 + 9 * j)).norm_inf());
                peak[6] = peak[6].max((b.sphere.velocity - vector(12 + 9 * j)).norm_inf());
                peak[7] = peak[7].max((b.angular_velocity - vector(15 + 9 * j)).norm_inf());
            }
        }
        assert_eq!(count, [64, 183, 4][id]);
        // Tilting changes the body-local Jacobian basis. Floating-point
        // reductions can choose a different near-stationary APGD iterate.
        let bounds = if id == 0 {
            [1e-9, 2e-7, 1e-8, 5e-5, 2e-5, 2e-8, 2e-7, 1e-6]
        } else {
            [1e-9; 8]
        };
        assert!(
            peak.into_iter()
                .zip(bounds)
                .all(|(error, bound)| error < bound),
            "id={id} maxima {peak:?}"
        );
    }
    assert_eq!(csv.next(), None);
}

#[test]
fn prescribed_angular_velocity_drives_friction_without_direct_resistance() {
    let (mut balls, wall, _, _) = scene(2);
    balls[0].angular_velocity = Vec3::ZERO;
    let mut walls = [wall];
    // Rotation about Z changes no plane normal here. Only the velocity
    // at the incoming witness produces negative X and Y traction.
    let result = solver()
        .step_rotating(&mut balls, &mut walls, &[Vec3::Z], None, DT, 2)
        .unwrap();
    let h = result.hits[0];
    assert!(h.impulse.x < 0. && h.impulse.y < 0.);
    assert_eq!(h.angular_impulse, Vec3::ZERO);
    assert_eq!(result.spinning_iterations, 0);
}

#[test]
fn rejected_spins_and_resistance_are_transactional() {
    let (mut balls, wall, omega, r) = scene(0);
    let mut walls = [wall];
    let old = balls.clone();
    for bad in [
        Resistance { rolling: -0.5, ..r },
        Resistance {
            spinning: f64::MAX,
            ..r
        },
        Resistance { iterations: 0, ..r },
    ] {
        assert!(solver()
            .step_rotating(&mut balls, &mut walls, &[omega], Some(bad), DT, 1)
            .is_none());
    }
    for spin in [&[][..], &[Vec3::Z, Vec3::X], &[Vec3::new(0., 0., f64::NAN)]] {
        assert!(solver()
            .step_rotating(&mut balls, &mut walls, spin, Some(r), DT, 1)
            .is_none());
    }
    assert_eq!(walls, [wall]);
    assert_eq!(balls, old);
}
