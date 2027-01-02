//! Five rows of ChLinkLockScrew from src/tests/rust/link-lock-screw.sh.
//! Same 1e-11 absolute tolerance as link_lock.rs.
use chrono_rs::{
    joints::{LinkLockScrew, LockBodyState},
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::TAU;

#[test]
fn compiled_screw_rows() {
    let fixed = LockBodyState::at_rest(Frame::IDENTITY);
    let mut link = LinkLockScrew::new();
    assert!(link.link_mut().initialize(&fixed, &fixed, Frame::IDENTITY));
    let table = include_str!("link-lock-screw.csv");
    assert_eq!(table.lines().count(), 108);
    let mut peak = 0_f64;
    for (sample, line) in table.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 163);
        assert_eq!(v[0], sample as f64);
        assert!(link.set_thread(v[1]));
        let tau = v[1] / TAU;
        let moving = LockBodyState {
            position: Vec3::Z * (tau * v[2] + v[5]),
            rotation: Quat::from_axis_angle(Vec3::Z, v[2]),
            velocity: Vec3::Z * (tau * v[3] + v[6]),
            angular_velocity: Vec3::Z * v[3],
            acceleration: Vec3::Z * (tau * v[4] + v[7]),
            angular_acceleration: Vec3::Z * v[4],
        };
        link.update(0., &moving, &fixed).unwrap();
        let s = link.link().lock_state();
        assert_eq!(s.c.len(), 5);
        assert!((s.c_dtdt[2] - v[7]).abs() <= 1e-11);
        for (i, row) in v[8..].as_chunks::<31>().0.iter().enumerate() {
            let actual = [s.c[i], s.c_dt[i], s.c_dtdt[i], s.ct[i], s.qc[i]]
                .into_iter()
                .chain(s.cq1[i])
                .chain(s.cq2[i])
                .chain(s.cqw1[i])
                .chain(s.cqw2[i]);
            for (j, (x, y)) in actual.zip(row).enumerate() {
                let error = (x - y).abs();
                assert!(error <= 1e-11, "{sample} row {i} field {j}: {x} vs {y}");
                peak = peak.max(error);
            }
        }
        // The sixth motion has nonzero position, speed and acceleration offsets.
        if sample % 6 == 5 {
            check_packing(&mut link, &moving, &fixed);
        }
    }
    println!("108 screw samples, peak error {peak:e}");
}

// #817: compare every packed subset against the five rows just checked with
// the compiled fixture. Keep both tilt rows to catch a misplaced Z equation.
fn check_packing(link: &mut LinkLockScrew, moving: &LockBodyState, fixed: &LockBodyState) {
    let full = link.link().lock_state().clone();
    for bits in 0..8 {
        let [x, y, z] = [1, 2, 4].map(|bit| bits & bit != 0);
        link.link_mut()
            .build_link_mask([x, y, z, false, true, true, false]);
        link.link_mut().set_disabled(true);
        link.update(0., moving, fixed).unwrap();
        assert!(link.link().lock_state().c.is_empty());
        link.link_mut().set_disabled(false);
        link.update(0., moving, fixed).unwrap();
        let packed = link.link().lock_state();
        let mut k = 0;
        for (i, active) in [x, y, z, true, true].into_iter().enumerate() {
            if !active {
                continue;
            }
            assert_eq!(packed.c[k], full.c[i]);
            assert_eq!(packed.c_dt[k], full.c_dt[i]);
            assert_eq!(packed.c_dtdt[k], full.c_dtdt[i]);
            assert_eq!(packed.ct[k], full.ct[i]);
            assert_eq!(packed.qc[k], full.qc[i]);
            assert_eq!(packed.cq1[k], full.cq1[i]);
            assert_eq!(packed.cq2[k], full.cq2[i]);
            assert_eq!(packed.cqw1[k], full.cqw1[i]);
            assert_eq!(packed.cqw2[k], full.cqw2[i]);
            k += 1;
        }
        assert_eq!(packed.c.len(), k);
    }
}

#[test]
fn packed_thread_and_tilt_reactions() {
    let fixed = LockBodyState::at_rest(Frame::IDENTITY);
    for tau in [-0.1, 0.1] {
        let mut screw = LinkLockScrew::new();
        assert!(screw.set_transmission_ratio(tau));
        assert!(screw.link_mut().initialize(&fixed, &fixed, Frame::IDENTITY));
        for bits in (0..8).rev() {
            let [x, y, z] = [1, 2, 4].map(|bit| bits & bit != 0);
            screw
                .link_mut()
                .build_link_mask([x, y, z, false, true, true, false]);
            screw.update(0., &fixed, &fixed).unwrap();
            let link = screw.link_mut();
            let axial = if z { 20. } else { 0. };
            // The final two active rows are always the independent tilts.
            for [fz, rx, ry] in [[axial, 0., 0.], [0., 20., 0.], [0., 0., 20.], [0.; 3]] {
                let mut l = vec![0.; usize::from(x) + usize::from(y)];
                if z {
                    l.push(fz);
                }
                l.extend([rx, ry]);
                let f = -fz * Vec3::Z;
                let t = Vec3::new(-0.5 * rx, -0.5 * ry, tau * fz);
                assert!(link.int_state_scatter_reactions(&l));
                assert_eq!(link.reaction2(), (f, t));
                assert_eq!(link.reaction1(), (-f, -t));
                // Half multipliers scaled by two must recover the same wrench.
                l.iter_mut().for_each(|x| *x *= 0.5);
                let load = link.int_load_residual_cql(&l, 2., &fixed, &fixed).unwrap();
                assert_eq!(load[1], [f.x, f.y, f.z, t.x, t.y, t.z]);
            }
        }
    }
}

#[test]
fn signed_thread_and_nearest_turn() {
    let mut link = LinkLockScrew::default();
    assert_eq!(link.transmission_ratio(), 0.05 / TAU);
    assert_eq!(link.thread(), (0.05 / TAU) * TAU);
    assert!(link.set_transmission_ratio(-0.125 / TAU));
    assert_eq!(link.thread(), -0.125);
    for bad in [0., f64::NAN, f64::INFINITY, f64::from_bits(1)] {
        assert!(!link.set_thread(bad));
        assert!(!link.set_transmission_ratio(bad));
    }
    assert!(!link.set_transmission_ratio(f64::MAX));
    assert_eq!(link.transmission_ratio(), -0.125 / TAU);
    let mut link = LinkLockScrew::read_archive(&link.write_archive()).unwrap();
    assert_eq!(link.thread(), -0.125);
    let fixed = LockBodyState::at_rest(Frame::IDENTITY);
    assert!(link.link_mut().initialize(&fixed, &fixed, Frame::IDENTITY));
    let moving = LockBodyState {
        position: Vec3::Z * 0.3125,
        ..fixed
    };
    link.update(0., &moving, &fixed).unwrap();
    assert_eq!(link.link().lock_state().c[2], -0.0625);
    let saved = link.clone();
    assert!(link.update(f64::NAN, &moving, &fixed).is_none());
    assert_eq!(link, saved);
    link.link_mut().set_disabled(true);
    link.update(1., &moving, &fixed).unwrap();
    assert!(link.link().lock_state().c.is_empty());
}

#[test]
fn offset_axis_and_compressed_row() {
    let mut link = LinkLockScrew::new();
    assert!(link.set_transmission_ratio(0.125));
    let fixed = LockBodyState::at_rest(Frame::IDENTITY);
    // The marker's Z points along X. The arm Y contributes Y cross X = -Z.
    let marker = Frame::new(Vec3::Y, Quat::new(0.5, 0.5, 0.5, 0.5));
    assert!(link.link_mut().initialize(&fixed, &fixed, marker));
    link.link_mut()
        .build_link_mask([false, false, true, false, false, false, false]);
    link.update(0., &fixed, &fixed).unwrap();
    let s = link.link().lock_state();
    assert_eq!(s.cqw1, [[1., 0., 0., -0.125, 0., -1.]]);
    assert_eq!(s.cqw2, [[-1., 0., 0., 0.125, 0., 1.]]);
}

#[test]
fn marker_wrenches_match_both_body_loads() {
    let fixed = LockBodyState::at_rest(Frame::IDENTITY);
    let mut screw = LinkLockScrew::new();
    let mut peak = 0_f64;
    let table = include_str!("link-lock-screw-loads.csv");
    assert_eq!(table.lines().count(), 60);
    for (sample, line) in table.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 52);
        assert_eq!(v[0], sample as f64);
        let frame = |i: usize| {
            Frame::new(
                Vec3::new(v[i], v[i + 1], v[i + 2]),
                Quat::new(v[i + 3], v[i + 4], v[i + 5], v[i + 6]),
            )
        };
        if sample % 15 == 0 {
            assert!(screw.set_transmission_ratio(v[1]));
            assert!(screw.link_mut().initialize(&fixed, &fixed, frame(2)));
        }
        let a = LockBodyState::at_rest(frame(9));
        let b = LockBodyState::at_rest(frame(16));
        screw.update(0., &a, &b).unwrap();
        let l = &v[23..28];
        let link = screw.link_mut();
        let residual = link.int_load_residual_cql(l, 1., &a, &b).unwrap();
        for _ in 0..2 {
            assert!(link.int_state_scatter_reactions(l));
            let (f1, t1) = link.reaction1();
            let (f2, t2) = link.reaction2();
            let actual = [f1, t1, f2, t2]
                .into_iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .chain(residual.into_iter().flatten());
            for (j, (x, y)) in actual.zip(&v[28..]).enumerate() {
                let diff = (x - y).abs();
                assert!(diff <= 1e-12, "{sample} field {j}: {x} vs {y}");
                peak = peak.max(diff);
            }
        }
    }
    eprintln!("60 screw reaction samples, peak error {peak:e}");
}
