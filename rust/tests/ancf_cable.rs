use chrono_rs::{
    beam::ancf::{Cable, Node, Section},
    math::Vec3,
};

const SECTION: Section = Section {
    diameter: 0.08,
    density: 1000.,
    young: 100000.,
    damping: 0.,
};
fn nodes() -> [Node; 4] {
    std::array::from_fn(|i| Node {
        position: Vec3::X * (0.25 * i as f64),
        slope: Vec3::X,
        fixed: i == 0,
    })
}
const G: Vec3 = Vec3::new(0., 0., -9.81);

#[test]
fn cantilever_matches_chrono() {
    let mut rows = include_str!("ancf-cable.csv").lines();
    for trial in 0..2 {
        let mut cable = Cable::new(
            &nodes(),
            Section {
                damping: if trial == 0 { 0. } else { 0.005 },
                ..SECTION
            },
        )
        .unwrap();
        let mut max = [0_f64; 5];
        for step in 1..=96 {
            let mut loads = [Vec3::ZERO; 4];
            if trial == 1 {
                loads[3] = if step <= 48 {
                    Vec3::new(1., 2., -1.)
                } else {
                    Vec3::new(0., -1., 0.)
                };
            }
            cable.step(1. / 512., G, &loads).unwrap();
            if step != 1 && step % 4 != 0 {
                continue;
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 54);
            assert_eq!(row[..3], [trial as f64, step as f64, cable.time()]);
            let mut vectors = vec![cable.nodes()[0].reaction];
            for state in cable.nodes() {
                vectors.extend([
                    state.position,
                    state.slope,
                    state.velocity,
                    state.slope_rate,
                ]);
            }
            for (i, (actual, &[x, y, z])) in
                vectors.iter().zip(row[3..].as_chunks::<3>().0).enumerate()
            {
                let error = (*actual - Vec3::new(x, y, z)).norm_inf();
                let group = if i == 0 { 0 } else { 1 + (i - 1) % 4 };
                max[group] = max[group].max(error);
            }
        }
        // Root force, position, slope, velocity and slope rate. Chrono's
        // 1e-8 forward differences amplify solver roundoff in the damped case.
        let tolerances = if trial == 0 {
            [1e-6, 1e-10, 1e-9, 1e-8, 1e-7]
        } else {
            [4e-5, 2e-9, 3e-8, 2e-7, 4e-6]
        };
        for (error, limit) in max.into_iter().zip(tolerances) {
            assert!(error < limit, "trial {trial}, peak errors {max:?}");
        }
        assert!(cable.nodes()[3].position.z < -0.15);
        assert!(cable.nodes()[3].position.x < 0.74);
    }
    assert!(rows.next().is_none());
}

#[test]
fn free_fall_and_static_support_resultants() {
    let dt = 1. / 512.;
    let mut n = nodes();
    n[0].fixed = false;
    let mut free = Cable::new(&n, SECTION).unwrap();
    free.step(dt, G, &[]).unwrap();
    for (state, node) in free.nodes().iter().zip(n) {
        assert!((state.velocity - G * dt).norm_inf() < 1e-9);
        assert!((state.position - node.position - G * (dt * dt)).norm_inf() < 1e-11);
        assert!(state.slope_rate.norm_inf() < 1e-8);
        assert_eq!(state.reaction, Vec3::ZERO);
    }
    for node in &mut n {
        node.fixed = true;
    }
    let mut fixed = Cable::new(&n, SECTION).unwrap();
    fixed.step(dt, G, &[Vec3::X; 4]).unwrap();
    let mass = SECTION.density * 0.75 * std::f64::consts::PI * (0.5 * SECTION.diameter).powi(2);
    let resultant = fixed.nodes().iter().fold(Vec3::ZERO, |a, s| a + s.reaction);
    assert!((resultant + G * mass + Vec3::X * 4.).norm_inf() < 1e-12);
    assert!((fixed.nodes()[0].slope_reaction + G * (mass / 3. * 0.25 / 12.)).norm_inf() < 1e-12);
}

#[test]
fn reference_and_invalid_updates() {
    let mut n = nodes();
    n[2].position.y = 0.05;
    n[1].slope.z = 0.125;
    let mut cable = Cable::new(&n, SECTION).unwrap();
    cable.step(0.01, Vec3::ZERO, &[]).unwrap();
    for (state, node) in cable.nodes().iter().zip(n) {
        assert_eq!(state.position, node.position);
        assert_eq!(state.slope, node.slope);
        assert_eq!(state.velocity, Vec3::ZERO);
    }
    assert!(cable.step(f64::MAX, G, &[]).is_none());
    assert!(cable.step(0., G, &[]).is_none());
    assert!(cable.step(0.01, G, &[Vec3::ZERO]).is_none());
    assert!(cable.step(0.01, G, &[Vec3::splat(f64::NAN); 4]).is_none());
    assert_eq!(cable.time(), 0.01);
    assert_eq!(cable.nodes()[2].position, n[2].position);
    assert!(Cable::new(&n[..1], SECTION).is_none());
    assert!(Cable::new(
        &n,
        Section {
            damping: -1.,
            ..SECTION
        }
    )
    .is_none());
    n[1].position = n[0].position;
    assert!(Cable::new(&n, SECTION).is_none());
    let mut n = nodes();
    // Nonzero end slopes, but zero center tangent at a quadrature point.
    n[0].slope = Vec3::X * 3.;
    n[1].slope = Vec3::X * 3.;
    assert!(Cable::new(&n[..2], SECTION).is_none());
}
