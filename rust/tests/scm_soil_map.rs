//! Spatial parameters from MySoilParams in demo_VEH_SCMTerrain_RigidTire.cpp.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::{Grid, SoilMap, Stats},
    soil::Soil,
};

const DX: f64 = 0.04;
const DT: f64 = 0.01;

fn split() -> SoilMap {
    let sand = Soil {
        k_phi: 0.2e6,
        k_c: 0.,
        n: 1.1,
        cohesion: 0.,
        friction_deg: 30.,
        janosi: 0.01,
        elastic: 4e7,
        damping: 3e4,
    };
    let clay = Soil {
        k_phi: 5301e3,
        k_c: 102e3,
        n: 0.793,
        cohesion: 1.3e3,
        friction_deg: 31.1,
        janosi: 1.2e-2,
        elastic: 4e8,
        damping: 3e4,
    };
    // In local coordinates y = -DX, 0, DX. Only the last row has y > 0.
    SoilMap::new(vec![sand, clay], vec![1, 1, 1, 1, 1, 1, 0, 0, 0]).unwrap()
}

fn grid() -> Grid {
    Grid::new(Vec3::new(-DX, -DX, 0.), 3, 3, DX, Soil::default()).unwrap()
}

fn plate(fixed: bool) -> System {
    let mut world = System::default();
    let mut body = Body::cuboid(100., 0.08 * Vec3::Z, Vec3::new(0.12, 0.12, 0.2)).unwrap();
    body.fixed = fixed;
    if !fixed {
        body.velocity = Vec3::X;
    }
    let mut terrain = grid();
    assert!(terrain.set_soil_map(Some(split())));
    terrain.add_body(world.add_body(body), None, None).unwrap();
    assert!(world.set_scm(Some(terrain)));
    world
}

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-11 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

#[test]
fn split_soils_share_one_patch_but_exert_distinct_stresses() {
    let mut world = plate(false);
    world.step(DT).unwrap();
    let terrain = world.scm().unwrap();
    assert_eq!(
        terrain.stats(),
        Stats {
            hits: 9,
            patches: 1,
            active: 9,
            // No active domain: every node is a candidate.
            ray_casts: terrain.dimensions()[0] * terrain.dimensions()[1],
        }
    );

    // Four-connected square hull, side 0.08 m. P/(2A) = 25/m even
    // for the clay nodes adjacent to the change in constitutive law.
    let clay = (5301e3 + 25. * 102e3) * 0.02_f64.powf(0.793);
    let sand = 0.2e6 * 0.02_f64.powf(1.1);
    let clay_shear = (1300. + clay * 31.1_f64.to_radians().tan()) * (1. - (-DT / 0.012).exp());
    let sand_shear = sand * 30_f64.to_radians().tan() * (1. - (-DT / 0.01).exp());
    for row in 0..3 {
        let (pressure, shear) = if row == 2 {
            (sand, sand_shear)
        } else {
            (clay, clay_shear)
        };
        for col in 0..3 {
            let cell = terrain.node(col, row).unwrap();
            near(cell.level, -0.02);
            near(cell.stress.pressure, pressure);
            near(cell.stress.shear, shear);
        }
    }

    let area = 3. * DX * DX;
    let load = world.scm_load(0).unwrap();
    let drag = area * (2. * clay_shear + sand_shear);
    near(load.force.x, -drag);
    near(load.force.y, 0.);
    near(load.force.z, area * (2. * clay + sand));
    near(load.torque.x, area * DX * (sand - clay));
    // The torque arm starts at the old surface, 8 cm below the plate center.
    near(load.torque.y, 0.08 * drag);
    near(load.torque.z, area * DX * (sand_shear - clay_shear));
}

#[test]
fn replay_and_map_changes_keep_the_rut_and_use_the_new_elastic_floor() {
    let mut world = plate(true);
    world.step(DT).unwrap();
    let mut copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for system in [&mut world, &mut copy] {
        // Load past the first yield so replay depends on the spatial parameters.
        system.body_mut(0).unwrap().position.z = 0.07;
        system.step(DT).unwrap();
    }
    assert_eq!(world.checkpoint().unwrap(), copy.checkpoint().unwrap());
    assert_eq!(world.scm_load(0), copy.scm_load(0));

    let cell = |s: &System| s.scm().unwrap().node(0, 0).unwrap();
    let rut = cell(&copy);
    let softer = Soil {
        elastic: 1.,
        k_phi: 1e5,
        ..Soil::default()
    };
    let replacement = SoilMap::new(vec![softer], vec![0; 9]).unwrap();
    assert!(copy.set_scm_soil_map(Some(replacement)));
    assert_eq!(copy.scm().unwrap().soil_at(0, 0).unwrap().elastic, 1.);
    assert_eq!(cell(&copy).history, rut.history);
    copy.step(DT).unwrap();
    let elastic = 0.03 - rut.history.plastic_sinkage;
    near(cell(&copy).stress.pressure, 1e5 * elastic);
    assert_eq!(cell(&copy).history, rut.history);

    assert!(copy.set_scm_soil_map(None));
    let base = Soil::default();
    assert_eq!(
        copy.scm().unwrap().soil_at(0, 0).unwrap().elastic,
        base.elastic
    );
    copy.step(DT).unwrap();
    near(cell(&copy).stress.pressure, base.elastic * elastic);
    assert_eq!(cell(&copy).history, rut.history);
    assert_eq!(cell(&copy).level, rut.level);
}

#[test]
fn invalid_maps_are_rejected_without_replacing_existing_soil() {
    let soil = Soil::default();
    let bad = Soil { janosi: 0., ..soil };
    assert!(SoilMap::new(vec![], vec![0]).is_none());
    assert!(SoilMap::new(vec![soil], vec![]).is_none());
    assert!(SoilMap::new(vec![soil, bad], vec![0]).is_none());
    assert!(SoilMap::new(vec![soil], vec![1]).is_none());
    assert!(SoilMap::new(vec![soil; 262_145], vec![0]).is_none());
    assert!(SoilMap::new(vec![soil], vec![0; 262_145]).is_none());
    let wrong_size = || SoilMap::new(vec![soil], vec![0; 8]).unwrap();
    let mut terrain = grid();
    assert!(!terrain.set_soil_map(Some(wrong_size())));
    assert!(terrain.soil_at(3, 0).is_none());
    assert!(terrain.soil_at(0, usize::MAX).is_none());
    assert!(!System::default().set_scm_soil_map(Some(split())));
    let mut world = plate(true);
    let saved = world.checkpoint().unwrap();
    assert!(!world.set_scm_soil_map(Some(wrong_size())));
    assert_eq!(world.checkpoint().unwrap(), saved);
}
