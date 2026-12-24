//! ChVehicleCosimTerrainNodeGranularDEM (on chrono_rs::dem) against
//! ChVehicleCosimTerrainNodeGranularOMP (replayed bit for bit against the
//! compiled node in vehicle_cosim_granular_omp.rs): the same bed of
//! 2 m x 0.6 m with one close-packed layer of 4 cm spheres settles in both.
//! The two contact laws differ (the DEM's Hertz coefficient Kn scales the
//! overlap by sqrt(overlap / radius); the multicore Hertz law of the OMP
//! node uses the material's Young modulus), so the static overlaps differ;
//! the floor reaction (the weight of the bed) does not.
use chrono_rs::math::Vec3;
use chrono_rs::vehicle_cosim::replay::{
    rig_replay, Recorder, ReplayTire, RigReplayNode, Trace, Traffic,
};
use chrono_rs::vehicle_cosim::*;

const DEM: &str = include_str!("vehicle-cosim-granular-dem.csv");
const OMP: &str = include_str!("vehicle-cosim-granular-rig.csv");

fn unhex(hex: &str) -> String {
    let bytes: Vec<u8> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn spec(table: &str, case: &str) -> String {
    let row = table
        .lines()
        .find(|l| l.starts_with(&format!("J,{case},")))
        .unwrap();
    unhex(row.rsplit(',').next().unwrap())
}

/// Bounds, declared before any comparison. Settled for 0.3 s (kinetic
/// energy below 1e-9 J), each floor carries the weight of its bed to a
/// residual of the decaying oscillation (measured 2e-6 relative).
const WEIGHT: f64 = 1e-4; // relative
const ENERGY: f64 = 1e-9; // J
/// The overlap of each grain on the floor against its contact law at rest
/// (relative): the DEM's mg = Kn delta^(3/2) / sqrt(r) (measured 3e-4);
/// the multicore Hertz law mg = 4/3 E* sqrt(R) delta^(3/2) with
/// E* = E / (2 (1 - nu^2)) and R = r (measured 1.3e-2: the multicore
/// narrowphase takes a sphere-box effective radius slightly below r).
const DEM_OVERLAP: f64 = 1e-3;
const OMP_OVERLAP: f64 = 3e-2;
/// Rig: the tire meets the bed at the step the OMP node reports to within
/// the 1 mm difference of the settled heights (3 steps at the descent speed
/// of the rig).
const FIRST_CONTACT: usize = 3; // steps

#[test]
fn settled_beds_of_both_nodes() {
    let mut omp = GranularOmpTerrain::from_json(&spec(OMP, "4"), false).unwrap();
    let mut dem = GranularDemTerrain::from_json(&spec(DEM, "4"), false).unwrap();
    // The same density; a damping rate that settles the DEM bed in 0.3 s.
    dem.density = omp.density;
    dem.material.gn = 1e3;
    omp.settling_time = 0.3;
    dem.settling_time = 0.3;
    let so = omp.settle().unwrap();
    let sd = dem.settle().unwrap();
    assert_eq!(omp.num_particles(), dem.num_particles());
    let r = omp.radius;
    let mg = omp.density * 4. / 3. * std::f64::consts::PI * r * r * r * 9.81;
    let weight = omp.num_particles() as f64 * mg;
    // Floor reactions: the container of the OMP node, the lower Z wall of the DEM.
    let fo = -omp.system().unwrap().contact_load(0).0.z;
    let fd = -dem.dem().unwrap().wall_forces()[4].z;
    // GetNumContacts counts grain pairs: the grains of the one close-packed
    // layer, placed 0.1 % farther apart than their diameter, settle onto the
    // floor without touching each other.
    let contacts = dem.dem().unwrap().contact_count();
    assert_eq!(contacts, 0);
    let (eo, ed) = ((fo - weight).abs() / weight, (fd - weight).abs() / weight);
    // Overlaps: radius minus the height of the centers above each floor.
    let delta_o = r - omp.current_height().unwrap();
    let delta_d = r - (dem.current_height().unwrap() + (dem.init_depth + 1.) / 2.);
    let kn = f64::from(dem.material.kn);
    let law_d = (mg * r.sqrt() / kn).powf(2. / 3.);
    let m = omp.material;
    let e_star = f64::from(m.young_modulus) / (2. * (1. - f64::from(m.poisson_ratio).powi(2)));
    let law_o = (mg / (4. / 3. * e_star * r.sqrt())).powf(2. / 3.);
    let (od, oo) = (
        (delta_d - law_d).abs() / law_d,
        (delta_o - law_o).abs() / law_o,
    );
    println!("measured: weight {eo:e} {ed:e}; overlaps {delta_o:e} m (law {oo:e}), {delta_d:e} m (law {od:e})");
    assert!(so.kinetic_energy < ENERGY && sd.kinetic_energy < ENERGY);
    assert!(eo <= WEIGHT && ed <= WEIGHT, "{fo} {fd} vs {weight}");
    assert!(od <= DEM_OVERLAP, "{delta_d} vs {law_d}");
    assert!(oo <= OMP_OVERLAP, "{delta_o} vs {law_o}");
}

/// The force messages (tag >= 0, six doubles) that a terrain rank sends.
/// GetNumContacts of a bed whose grains overlap: grains sampled at 0.98 of
/// their diameter. The first step counts every pair closer than a diameter
/// at the sampled positions, as a brute-force count over all pairs does.
#[test]
fn overlapping_grains_count_as_contacts() {
    let mut dem = GranularDemTerrain::from_json(&spec(DEM, "4"), false).unwrap();
    dem.separation_factor = 0.98;
    dem.settling_time = dem.step_size;
    let points = dem.sample().unwrap();
    // The contact radius is the grain radius in single precision; the
    // sampling radius of construct_lengths includes the separation factor.
    let r = f64::from(dem.radius as f32);
    let mut pairs = 0;
    for (i, p) in points.iter().enumerate() {
        pairs += points[..i]
            .iter()
            .filter(|q| (*p - **q).norm() < 2. * r)
            .count();
    }
    dem.settle().unwrap();
    let contacts = dem.dem().unwrap().contact_count();
    assert!(
        pairs > points.len(),
        "{pairs} pairs of {} grains",
        points.len()
    );
    assert_eq!(contacts, pairs);
}

fn forces(traffic: &[Traffic]) -> Vec<Vec<f64>> {
    traffic
        .iter()
        .filter_map(|t| match t {
            Traffic::Sent(m) if m.count() == 6 && m.tag >= 0 => m.as_doubles(),
            _ => None,
        })
        .collect()
}

/// The DEM node in the closed-loop single-wheel rig of
/// vehicle_cosim_granular_rig.rs (rig, rigid tire, bed of case 4 settled for
/// 0.02 s), with the rig over the middle of the bed (the DEM domain is
/// centered at the origin, the OMP container starts at x = 0).
#[test]
fn dem_terrain_in_the_rig() {
    let body: String = OMP.lines().skip(1).map(|l| format!("{l}\n")).collect();
    let trace = Trace::parse(&body).unwrap();
    let mut rig = DbpRig::new(DbpRigKind::ImposedSlip {
        actuation: ImposedSlipActuation::SetAngVel,
        base_vel: 2.0,
        slip: 0.25,
    })
    .unwrap();
    rig.dbp_filter_window = 0.02;
    rig.slip_filter_window = 0.05;
    assert!(rig.set_ramping_intervals(0.05, 0.1));
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    let mut tire = RigidMeshTire::from_json(json, obj).unwrap();
    tire.compiled_quirks = true;
    let r = rig_replay(
        &trace,
        Some(rig),
        ReplayTire::Rigid(Box::new(tire)),
        0.,
        [2., 0.6],
        straight_path(2.),
        1e-3,
    )
    .unwrap();
    let test_rig = TestRig::new(Vec3::new(0., 0., 0.425), 100.).unwrap();
    let mut nodes = r.into_nodes_with_rig(test_rig).unwrap();
    let mut t = GranularDemTerrain::from_json(&spec(DEM, "4"), false).unwrap();
    t.settling_time = 0.02;
    t.settle().unwrap();
    let mut node = TerrainNode::new(t, 2., 0.6).unwrap();
    node.path = straight_path(2.);
    nodes[1] = RigReplayNode::GranularDemTerrain(Box::new(Recorder::new(node)));
    {
        let [a, b, c] = &mut nodes[..] else {
            unreachable!()
        };
        serial(&mut [a, b, c], 150, 1e-3).unwrap();
    }
    let fd = forces(nodes[1].traffic());
    let fo: Vec<Vec<f64>> = forces(&trace.ranks[1]);
    let first = |f: &[Vec<f64>]| f.iter().position(|v| v[2] != 0.).unwrap();
    let (first_d, first_o) = (first(&fd), first(&fo));
    let peak = fd.iter().map(|v| v[2]).fold(0., f64::max);
    println!("measured: first contact DEM {first_d}, OMP {first_o}; DEM peak {peak} N");
    assert!(first_d.abs_diff(first_o) <= FIRST_CONTACT);
    // The grains push the tire up and carry the rig: no adhesion pulls it down.
    assert!(fd.iter().all(|v| v[2] >= 0.));
    assert!(peak > 1000.);
}
