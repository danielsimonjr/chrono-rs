//! Serial ChShaftsGear links under a load reversal.
use chrono_rs::shaft::{GearChain, GearMesh, GearPair, Shaft};

const GEARS: [GearMesh; 2] = [
    GearMesh {
        ratio: -2.,
        stiffness: 800000.,
        damping: 1500.,
    },
    GearMesh {
        ratio: 0.75,
        stiffness: 1200000.,
        damping: 3100.,
    },
];

fn shafts(free: bool) -> Vec<Shaft> {
    [100., 314., 85.]
        .into_iter()
        .enumerate()
        .map(|(i, inertia)| Shaft {
            inertia,
            fixed: !free && i == 0,
            angle: if free { [0.25, -0.125, 0.0625][i] } else { 0. },
            speed: 0.,
            torque: 0.,
        })
        .collect()
}

#[test]
fn both_meshes_match_chrono_with_and_without_rigid_preload() {
    let mut rows = include_str!("shaft-chain.csv").lines();
    for free in [false, true] {
        let preload = if free { [0.; 2] } else { [525., 800.] };
        let mut chain = GearChain::new(shafts(free), &GEARS, -0.2)
            .unwrap()
            .with_history(&[0.; 3], &preload)
            .unwrap();
        let mut dissipated = [0.; 2];
        let mut reference = [0.; 2];
        for step in 0..=80 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 29);
            assert_eq!(row[..2], [f64::from(u8::from(free)), f64::from(step)]);
            assert_eq!(row[5], if step <= 40 { 800. } else { -800. });
            let before = chain.states().to_vec();
            if step > 0 {
                chain.step(row[2], &row[3..6]).unwrap();
            }
            let mut net = [row[3], row[4], row[5]];
            for i in 0..2 {
                let g = chain.states()[i];
                let [ra, rb] = chain.reactions(i).unwrap();
                let force = g.tangential_force([2., 0.5][i]).unwrap();
                let fields = [-g.slip, g.rate, force, ra, rb, g.energy, g.loss_power];
                for (j, value) in fields.into_iter().enumerate() {
                    let expected = row[15 + i * 7 + j];
                    let tol = [1e-12, 1e-12, 1e-8, 1e-8, 1e-8, 1e-11, 1e-9][j];
                    assert!(
                        (value - expected).abs() < tol,
                        "free={free} step={step} mesh={i} field={j}: {value} vs {expected}"
                    );
                }
                if step > 0 {
                    dissipated[i] += g.loss_power * row[2];
                    reference[i] += row[21 + i * 7] * row[2];
                    for j in 0..2 {
                        net[i + j] += 0.8 * g.torques[j] + 0.2 * before[i].torques[j];
                    }
                }
            }
            for (i, s) in chain.shafts().iter().enumerate() {
                let a = chain.acceleration()[i];
                assert!((row[6 + 3 * i] - s.angle).abs() < 1e-12);
                assert!((row[7 + 3 * i] - s.speed).abs() < 1e-12);
                assert!((row[8 + 3 * i] - a).abs() < 1e-10);
                if step > 0 && !s.fixed {
                    assert!((s.inertia * a - net[i]).abs() < 1e-8);
                }
            }
        }
        for i in 0..2 {
            assert!(dissipated[i] > 0. && (dissipated[i] - reference[i]).abs() < 1e-11);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn fixed_middle_shaft_partitions_the_train() {
    let mut shafts = shafts(true);
    shafts[1].fixed = true;
    let mut chain = GearChain::new(shafts.clone(), &GEARS, -0.2).unwrap();
    let mut pairs = std::array::from_fn::<_, 2, _>(|i| {
        let g = GEARS[i];
        GearPair::new(
            [shafts[i], shafts[i + 1]],
            g.ratio,
            g.stiffness,
            g.damping,
            -0.2,
        )
        .unwrap()
    });
    for torques in [[200., -50., 800.], [-300., 80., -400.]] {
        chain.step(0.01, &torques).unwrap();
        for (i, pair) in pairs.iter_mut().enumerate() {
            pair.step(0.01, [torques[i], torques[i + 1]]).unwrap();
            assert!((pair.state().tooth_torque - chain.states()[i].tooth_torque).abs() < 1e-10);
            assert!((pair.multiplier() - chain.multipliers()[i]).abs() < 1e-10);
        }
    }
}

#[test]
fn malformed_history_and_failed_steps_leave_the_next_solve_intact() {
    let mut chain = GearChain::new(shafts(false), &GEARS, -0.2).unwrap();
    assert!(GearChain::new(shafts(true), &GEARS[..1], 0.).is_none());
    assert!(chain.clone().with_history(&[1.; 3], &[0.; 2]).is_none());
    assert!(chain
        .clone()
        .with_history(&[0.; 3], &[0., f64::NAN])
        .is_none());
    assert!(chain.reactions(2).is_none());
    let mut control = chain.clone();
    for (dt, t) in [
        (0., &[0.; 3][..]),
        (0.1, &[0.; 2]),
        (0.1, &[0., 0., f64::MAX]),
        (f64::MAX, &[0.; 3]),
    ] {
        assert!(chain.step(dt, t).is_none());
    }
    for model in [&mut chain, &mut control] {
        model.step(0.01, &[0., -75., 800.]).unwrap();
    }
    assert_eq!(chain.shafts(), control.shafts());
    assert_eq!(chain.states(), control.states());
    assert_eq!(chain.multipliers(), control.multipliers());
}
