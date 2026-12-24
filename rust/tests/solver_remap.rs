//! Replay changing contact sets from two ChSystemNSC simulations. The three
//! bilateral rows persist throughout each run. Moved supports rotate the
//! contact frames, change the number of contacts and reorder their rows.
use chrono_rs::math::Vec3;
use chrono_rs::solver::{
    Admm, AdmmContactKey, AdmmOptions, AdmmRowKeys, AdmmWarmStart, Constraint, SolveError,
};

const MASKS: [u32; 11] = [0, 1, 3, 3, 2, 3, 1, 0, 2, 3, 0];

#[test]
fn changing_contacts_and_persistent_joint_match_cpp() {
    let mut cases = include_str!("solver-remap.csv").lines();
    for mode in 0..2 {
        let mut previous: Option<AdmmWarmStart> = None;
        let mut reference: Option<AdmmWarmStart> = None;
        for (tick, mask) in MASKS.into_iter().enumerate() {
            let mut data = cases
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap());
            let mut take = || data.next().unwrap();
            assert_eq!(take(), mode as f64);
            assert_eq!(take(), tick as f64);
            assert_eq!(take(), mask as f64);
            let (n, m) = (take() as usize, take() as usize);
            assert_eq!((n, m), (12, 3 + 3 * mask.count_ones() as usize));
            let friction = vec![take(); mask.count_ones() as usize];
            let rho_bilaterals = take();
            let solver = Admm {
                max_iterations: take() as usize,
                primal_tolerance: 0.,
                dual_tolerance: 0.,
                ..Default::default()
            };
            let inverse: Vec<_> = (0..n).map(|_| take()).collect();
            let free: Vec<_> = (0..n).map(|_| take()).collect();
            let mut rows = Vec::new();
            let mut locks = Vec::new();
            let mut contacts = Vec::new();
            let mut detected = 0;
            for i in 0..m {
                let id = take() as u32;
                let (bias, compliance) = (take(), take());
                let j: Vec<_> = (0..n).map(|k| (k, take())).collect();
                if i < 3 {
                    locks.push(id);
                } else {
                    let axis = i % 3;
                    let key = id / 10;
                    assert_eq!(id % 10, axis as u32);
                    assert!((1..=2).contains(&key));
                    if axis == 0 {
                        detected |= 1 << (key - 1);
                        contacts.push(AdmmContactKey {
                            id: key,
                            basis: [Vec3::ZERO; 3],
                        });
                    }
                    let offset = 6 * (key as usize - 1);
                    let contact = contacts.last_mut().unwrap();
                    assert_eq!(key, contact.id);
                    contact.basis[axis] = Vec3::new(j[offset].1, j[offset + 1].1, j[offset + 2].1);
                }
                let mut row = if i >= 3 && i % 3 == 0 {
                    Constraint::unilateral(j, bias)
                } else {
                    Constraint::bilateral(j, bias)
                };
                row.compliance = compliance;
                rows.push(row);
            }
            assert_eq!(detected, mask);
            assert_eq!(locks, [100, 101, 102]);
            let keys = AdmmRowKeys {
                bilateral: &locks,
                contacts: &contacts,
            };
            let seed: Vec<_> = (0..m).map(|_| take()).collect();
            let expected: Vec<_> = data.collect();
            assert_eq!(expected.len(), 2 + n + m);
            if let Some(old) = &reference {
                for (actual, target) in old.remap(keys).unwrap().iter().zip(&seed) {
                    assert!((actual - target).abs() < 1e-14);
                }
            }
            let warm_velocity = previous
                .as_ref()
                .map(|old| old.apply(keys, &mut rows).unwrap());
            for (row, target) in rows.iter().zip(&seed) {
                assert!(
                    (row.lambda - target).abs() < 1e-11,
                    "mode {mode}, tick {tick}, seed {} vs {target}",
                    row.lambda
                );
            }
            let options = AdmmOptions {
                nesterov: mode == 1,
                precondition: true,
                rho_bilaterals,
                warm_velocity,
            };
            let out = solver
                .solve_with_options(&inverse, &free, &mut rows, &friction, options)
                .unwrap();
            assert_eq!(out.iterations, 6);
            assert!(!out.converged);
            for (i, value) in [out.primal, out.dual]
                .into_iter()
                .chain(out.velocity.iter().copied())
                .chain(rows.iter().map(|row| row.lambda))
                .enumerate()
            {
                assert!(
                    (value - expected[i]).abs() < 1e-11,
                    "mode {mode}, tick {tick}, field {i}: {value} vs {}",
                    expected[i]
                );
            }
            previous = Some(AdmmWarmStart::capture(keys, &rows, &out).unwrap());
            reference = Some(
                AdmmWarmStart::from_impulses(keys, &expected[2 + n..], &expected[2..2 + n])
                    .unwrap(),
            );
        }
    }
    assert!(cases.next().is_none());
}

#[test]
fn rotate_the_world_impulse_and_keep_joint_and_contact_ids_separate() {
    let original = AdmmContactKey {
        id: 4,
        basis: [Vec3::X, Vec3::Y, Vec3::Z],
    };
    let prior = AdmmRowKeys {
        bilateral: &[4, 5],
        contacts: &[original],
    };
    let snapshot = AdmmWarmStart::from_impulses(prior, &[10., 11., 3., 4., 5.], &[1., 2.]).unwrap();
    let rotated = AdmmContactKey {
        id: 4,
        basis: [Vec3::Y, -Vec3::X, Vec3::Z],
    };
    let fresh = AdmmContactKey { id: 5, ..original };
    let keys = AdmmRowKeys {
        bilateral: &[5, 9, 4],
        contacts: &[fresh, rotated],
    };
    let values = snapshot.remap(keys).unwrap();
    assert_eq!(values, [11., 0., 10., 0., 0., 0., 4., -3., 5.]);
    let empty =
        AdmmWarmStart::from_impulses(AdmmRowKeys::default(), &[], snapshot.velocity()).unwrap();
    assert_eq!(empty.remap(prior).unwrap(), [0.; 5]);
}

#[test]
fn malformed_keys_and_basis_overflow_leave_rows_unchanged() {
    let point = AdmmContactKey {
        id: 0,
        basis: [Vec3::X, Vec3::Y, Vec3::Z],
    };
    let valid = AdmmRowKeys {
        bilateral: &[],
        contacts: &[point],
    };
    let snapshot = AdmmWarmStart::from_impulses(valid, &[f64::MAX, f64::MAX, 0.], &[1.]).unwrap();
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![], 0.),
        Constraint::bilateral(vec![], 0.),
    ];
    rows[0].lambda = 9.;
    for basis in [
        [Vec3::X, Vec3::X, Vec3::Z],
        [Vec3::X, Vec3::Y, Vec3::Z * f64::NAN],
        [Vec3::X, Vec3::Y, Vec3::Z * 0.5],
    ] {
        let keys = AdmmRowKeys {
            bilateral: &[],
            contacts: &[AdmmContactKey { basis, ..point }],
        };
        assert_eq!(
            snapshot.apply(keys, &mut rows).unwrap_err(),
            SolveError::InvalidSettings
        );
    }
    assert!(snapshot
        .remap(AdmmRowKeys {
            bilateral: &[1, 1],
            contacts: &[]
        })
        .is_err());
    assert!(snapshot
        .remap(AdmmRowKeys {
            bilateral: &[],
            contacts: &[point, point]
        })
        .is_err());
    let basis = [
        (Vec3::X + Vec3::Y).normalized(),
        (Vec3::X - Vec3::Y).normalized(),
        Vec3::Z,
    ];
    let keys = AdmmRowKeys {
        bilateral: &[],
        contacts: &[AdmmContactKey { basis, ..point }],
    };
    assert_eq!(
        snapshot.apply(keys, &mut rows).unwrap_err(),
        SolveError::NumericalOverflow
    );
    assert_eq!(rows.each_ref().map(|row| row.lambda), [9., 0., 0.]);
    assert_eq!(snapshot.remap(valid).unwrap(), [f64::MAX, f64::MAX, 0.]);
}
