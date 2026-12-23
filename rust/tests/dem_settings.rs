//! `SetMaxSafeVelocity_SU`, `GetRTF`, `UseMeshNormals` and
//! `EstimateMemUsage` of ChSystemDem. The memory estimate equals the counter
//! of the compiled code for every row of dem-memory.csv; the others are
//! exact by hand.
use chrono_rs::{
    dem::{
        device::Setup,
        json::FrictionMode,
        orient_by_normals,
        units::{MemoryCounts, SimulationUnits, UnitSettings},
        Dem, Error,
    },
    math::Vec3,
    surface::ConnectedAsset,
};

fn system() -> Dem {
    let corner = Vec3::new(5., 5., 5.);
    let mut d = Dem::new(0.5, 2., 1e4, 0., Vec3::ZERO, -corner, corner).unwrap();
    d.add_particle(Vec3::ZERO, Vec3::new(0., -3., 1.)).unwrap();
    d
}

#[test]
fn a_step_stops_at_the_largest_safe_velocity() {
    let mut d = system();
    assert_eq!(d.max_safe_velocity(), f64::INFINITY);
    for bad in [0., -1., f64::NAN, f64::NEG_INFINITY] {
        assert!(!d.set_max_safe_velocity(bad));
        assert_eq!(d.max_safe_velocity(), f64::INFINITY);
    }
    let plain = d.checkpoint().unwrap();
    // The limit is reached at equality.
    assert!(d.set_max_safe_velocity(3.));
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(1e-3), Err(Error::UnsafeVelocity));
    assert_eq!(d.checkpoint().unwrap(), before);
    // The compiled test has no sign: -3 m/s passes, +1 m/s stops at 1.
    d.set_compiled_quirks(true);
    d.step(1e-3).unwrap();
    assert!(d.set_max_safe_velocity(1.));
    assert_eq!(d.step(1e-3), Err(Error::UnsafeVelocity));
    d.set_compiled_quirks(false);
    // A fixed grain is not tested.
    assert!(d.set_fixed(0, true));
    d.step(1e-3).unwrap();
    // The checkpoint keeps the limit, and no limit leaves its bytes alone.
    let mut restored = Dem::from_checkpoint(&before).unwrap();
    assert_eq!(restored.max_safe_velocity(), 3.);
    assert_eq!(restored.checkpoint().unwrap(), before);
    assert!(Setup::new(&restored).is_err());
    assert!(restored.set_max_safe_velocity(f64::INFINITY));
    assert_eq!(restored.checkpoint().unwrap(), plain);
    assert!(Setup::new(&restored).is_ok());
}

#[test]
fn the_real_time_factor_keeps_the_last_advance() {
    let mut d = system();
    assert_eq!(d.rtf(), 0.);
    assert!(d.record_advance_time(0.3, 0.1));
    assert_eq!(d.rtf(), (0.3f64 / 0.1) as f32);
    // An advance of no time keeps the factor, as `if (dt > 0)` does.
    assert!(d.record_advance_time(5., 0.));
    assert_eq!(d.rtf(), (0.3f64 / 0.1) as f32);
    for (elapsed, advanced) in [(-1., 1.), (1., -1.), (f64::NAN, 1.), (1., f64::INFINITY)] {
        assert!(!d.record_advance_time(elapsed, advanced));
    }
    assert_eq!(d.rtf(), (0.3f64 / 0.1) as f32);
    let restored = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.rtf(), 0.);
}

#[test]
fn mesh_normals_correct_the_winding() {
    // The first face agrees with its normal, the second is against it. Only
    // the normal of the first corner decides.
    let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 -1\n\
                f 1//1 2//2 3//2\nf 1//2 2//1 3//1\nf 2//2 1//2 3//2\n";
    let asset = ConnectedAsset::from_obj(text, true, false).unwrap();
    assert_eq!(asset.mesh.faces(), [[0, 1, 2], [0, 1, 2], [1, 0, 2]]);
    let oriented = orient_by_normals(&asset).unwrap();
    assert_eq!(oriented.faces(), [[0, 1, 2], [0, 2, 1], [1, 0, 2]]);
    assert_eq!(oriented.vertices(), asset.mesh.vertices());
    let without = ConnectedAsset::from_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", true, false);
    assert!(orient_by_normals(&without.unwrap()).is_none());
}

#[test]
fn memory_estimates_equal_the_compiled_counter() {
    let mut units = SimulationUnits::new(&UnitSettings {
        radius: 0.1,
        ..UnitSettings::default()
    })
    .unwrap();
    let mut rows = 0;
    for line in include_str!("dem-memory.csv").lines() {
        let v: Vec<i64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        units.subdomains = [v[1] as u32, 1, 1];
        let modes = [
            FrictionMode::Frictionless,
            FrictionMode::SingleStep,
            FrictionMode::MultiStep,
        ];
        let counts = MemoryCounts {
            grains: v[0] as u32,
            friction: modes[v[2] as usize],
            recording: v[3] == 1,
            rolling: v[4] == 1,
            chung: v[5] == 1,
            triangles: u32::try_from(v[6]).ok(),
        };
        assert_eq!(units.memory_estimate(&counts), Some(v[7] as u64), "{line}");
        rows += 1;
    }
    assert_eq!(rows, 228);
}
