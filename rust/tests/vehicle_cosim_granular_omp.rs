//! ChVehicleCosimTerrainNodeGranularOMP (`GranularOmpTerrain`, SMC) against
//! src/tests/rust/vehicle-cosim-granular-omp.sh: four small beds (63 to 135
//! particles) built from inline specification files (grid and close packing,
//! in one volume and in layers, the Hertz, Hooke and Flores laws, the three
//! tangential displacement models, with and without material properties and
//! cohesion, and "PlainCoulomb", which the compiled reader never selects),
//! one settling step, then 49 steps of the system. Every step compares the
//! contact count, the kinetic energy, the highest particle and the contact
//! force and torque on the container; steps 1, 2, 10, 25 and 50 compare the
//! state of every body.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::vehicle_cosim::{GranularOmpTerrain, Terrain};

const TABLE: &str = include_str!("vehicle-cosim-granular-omp.csv");

/// Tolerances, declared before any comparison. Positions, rotations and
/// velocities follow the compiled arithmetic operation by operation; the
/// contact forces enter through `sqrt` and `pow` of the Hertz law and the
/// sums of Eigen, which may leave a few units in the last place per step on
/// another platform. On x86-64 Linux the errors over the 50 steps measure 0
/// (printed as `measured` below).
const POSE: f64 = 1e-13; // m and quaternion units
const SPEED: f64 = 1e-10; // m/s and rad/s
const ENERGY: f64 = 1e-12; // relative to max(KE, 1e-9 J)
const FORCE: f64 = 1e-8; // relative to max(|F|, 1 N), torques relative to max(|T|, 1 N m)

fn unhex(h: &str) -> String {
    let bytes: Vec<u8> = (0..h.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn rows(kind: &str, case: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .filter(|l| l.starts_with(kind))
        .map(|l| {
            l.split(',')
                .skip(1)
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .filter(|r| r[0] as usize == case)
        .collect()
}

fn spec(case: usize) -> String {
    let line = TABLE
        .lines()
        .find(|l| l.starts_with(&format!("J,{case},")))
        .unwrap();
    unhex(line.rsplit(',').next().unwrap())
}

#[derive(Default, Debug)]
struct Errors {
    pose: f64,
    speed: f64,
    energy: f64,
    force: f64,
}

fn terrain(case: usize, h: f64) -> GranularOmpTerrain {
    // Case 3 asks for "PlainCoulomb", which the compiled reader skips.
    let mut t = GranularOmpTerrain::from_json(&spec(case), case == 3).unwrap();
    t.step_size = h;
    t.settling_time = h;
    t
}

fn replay(case: usize) -> Errors {
    let c = &rows("C,", case)[0];
    let h = c[1];
    let mut t = terrain(case, h);
    let stats = t.settle().unwrap();
    assert_eq!(stats.steps, 1);
    assert_eq!(
        t.num_particles(),
        c[2] as usize,
        "case {case}: particle count"
    );
    let mut e = Errors::default();
    let (eta, depth) = t.packing_density().unwrap();
    e.pose = e
        .pose
        .max((t.init_height() - c[3]).abs())
        .max((depth - c[5]).abs());
    e.energy = e.energy.max((eta - c[4]).abs() / c[4]);
    let steps = rows("S,", case);
    let bodies = rows("B,", case);
    for s in &steps {
        let step = s[1] as usize;
        if step > 1 {
            t.advance(h).unwrap();
        }
        let sys = t.system().unwrap();
        assert!(
            (sys.time() - s[2]).abs() < 1e-15,
            "case {case} step {step}: time"
        );
        assert_eq!(
            sys.num_contacts(),
            s[3] as usize,
            "case {case} step {step}: contacts"
        );
        let ke = t.kinetic_energy().unwrap();
        e.energy = e.energy.max((ke - s[4]).abs() / s[4].max(1e-9));
        e.pose = e.pose.max((t.current_height().unwrap() - s[5]).abs());
        let (f, tq) = sys.contact_load(0);
        let want_f = Vec3::new(s[6], s[7], s[8]);
        let want_t = Vec3::new(s[9], s[10], s[11]);
        e.force = e.force.max((f - want_f).norm() / want_f.norm().max(1.));
        e.force = e.force.max((tq - want_t).norm() / want_t.norm().max(1.));
        for b in bodies.iter().filter(|b| b[1] as usize == step) {
            let i = b[2] as usize;
            let got = &sys.bodies[i];
            assert_eq!(
                got.tag, b[3] as i32,
                "case {case} step {step} body {i}: tag"
            );
            let p = Vec3::new(b[4], b[5], b[6]);
            let q = Quat::new(b[7], b[8], b[9], b[10]);
            let v = Vec3::new(b[11], b[12], b[13]);
            let w = Vec3::new(b[14], b[15], b[16]);
            let dq = [
                got.rotation.w - q.w,
                got.rotation.x - q.x,
                got.rotation.y - q.y,
                got.rotation.z - q.z,
            ];
            e.pose = e.pose.max((got.position - p).norm());
            e.pose = dq.iter().fold(e.pose, |m, d| m.max(d.abs()));
            e.speed = e.speed.max((got.velocity - v).norm());
            e.speed = e.speed.max((got.angular_velocity_local() - w).norm());
        }
    }
    e
}

#[test]
fn settling_beds_follow_the_compiled_node() {
    for case in 0..4 {
        let e = replay(case);
        println!("measured case {case}: {e:?}");
        assert!(e.pose <= POSE, "case {case}: pose {}", e.pose);
        assert!(e.speed <= SPEED, "case {case}: speed {}", e.speed);
        assert!(e.energy <= ENERGY, "case {case}: energy {}", e.energy);
        assert!(e.force <= FORCE, "case {case}: force {}", e.force);
    }
}
