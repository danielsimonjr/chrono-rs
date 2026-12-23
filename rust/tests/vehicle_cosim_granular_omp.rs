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
use chrono_rs::physics::contact_material::ContactMethod;
use chrono_rs::vehicle_cosim::{GranularOmpTerrain, Terrain};

const TABLE: &str = include_str!("vehicle-cosim-granular-omp.csv");
/// Two of the beds with NSC contact (`ChSystemMulticoreNSC`, sliding APGD).
const NSC: &str = include_str!("vehicle-cosim-granular-nsc.csv");

/// Tolerances, declared before any comparison. Positions, rotations,
/// velocities and forces follow the compiled arithmetic operation by
/// operation, and the errors over the 50 steps measure 0 natively and in
/// Wasm (printed as `measured` below). The bounds leave a few units in the
/// last place per step for `sqrt` and `powf` of the force laws.
const POSE: f64 = 1e-15; // m and quaternion units
const SPEED: f64 = 1e-13; // m/s and rad/s
const ENERGY: f64 = 1e-13; // relative to max(KE, 1e-9 J)
const FORCE: f64 = 1e-12; // relative to max(|F|, 1 N), torques relative to max(|T|, 1 N m)

fn unhex(h: &str) -> String {
    let bytes: Vec<u8> = (0..h.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn rows(table: &str, kind: &str, case: usize) -> Vec<Vec<f64>> {
    table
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

fn spec(table: &str, case: usize) -> String {
    let line = table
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

fn terrain(table: &str, case: usize, h: f64) -> GranularOmpTerrain {
    let method = if table == NSC {
        ContactMethod::Nsc
    } else {
        ContactMethod::Smc
    };
    // Case 3 asks for "PlainCoulomb", which the compiled reader skips.
    let mut t = GranularOmpTerrain::from_json_with(&spec(table, case), method, case == 3).unwrap();
    t.step_size = h;
    t.settling_time = h;
    t
}

/// The largest departures over the 50 steps, and the bed after them.
fn replay(table: &str, case: usize) -> (Errors, GranularOmpTerrain) {
    let c = &rows(table, "C,", case)[0];
    let h = c[1];
    let mut t = terrain(table, case, h);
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
    let steps = rows(table, "S,", case);
    let bodies = rows(table, "B,", case);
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
            sys.contacts().len(),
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
            let got = &sys.bodies()[i];
            assert_eq!(
                t.tag(i),
                Some(b[3] as i32),
                "case {case} step {step} body {i}: tag"
            );
            let p = Vec3::new(b[4], b[5], b[6]);
            let q = Quat::new(b[7], b[8], b[9], b[10]);
            let v = Vec3::new(b[11], b[12], b[13]);
            let w = Vec3::new(b[14], b[15], b[16]);
            let r = got.rotation();
            let dq = [r.w - q.w, r.x - q.x, r.y - q.y, r.z - q.z];
            e.pose = e.pose.max((got.position() - p).norm());
            e.pose = dq.iter().fold(e.pose, |m, d| m.max(d.abs()));
            e.speed = e.speed.max((got.velocity() - v).norm());
            e.speed = e.speed.max((got.angular_velocity_local() - w).norm());
        }
    }
    (e, t)
}

#[test]
fn settling_beds_follow_the_compiled_node() {
    for case in 0..4 {
        let (e, _) = replay(TABLE, case);
        println!("measured case {case}: {e:?}");
        assert!(e.pose <= POSE, "case {case}: pose {}", e.pose);
        assert!(e.speed <= SPEED, "case {case}: speed {}", e.speed);
        assert!(e.energy <= ENERGY, "case {case}: energy {}", e.energy);
        assert!(e.force <= FORCE, "case {case}: force {}", e.force);
    }
}

/// The lines of a file of the compiled node: the fields after the first
/// `skip` of the rows that start with `kind`, each followed by the
/// delimiter of the writer (`ChWriterCSV(" ")`).
fn file(table: &str, kind: &str, skip: usize) -> String {
    table
        .lines()
        .filter(|l| l.starts_with(kind))
        .map(|l| {
            let line: String = l.split(',').skip(skip).map(|t| format!("{t} ")).collect();
            line + "\n"
        })
        .collect()
}

/// The bed of `case` after 50 steps.
fn stepped(table: &str, case: usize) -> GranularOmpTerrain {
    let h = rows(table, "C,", case)[0][1];
    let mut t = terrain(table, case, h);
    t.settle().unwrap();
    for _ in 1..50 {
        t.advance(h).unwrap();
    }
    t
}

#[test]
fn output_files_print_as_the_compiled_node() {
    for case in 0..4 {
        let t = stepped(TABLE, case);
        assert_eq!(
            t.write_checkpoint().unwrap(),
            file(TABLE, &format!("K,{case},"), 2)
        );
        assert_eq!(
            t.particle_file().unwrap(),
            file(TABLE, &format!("O,{case},"), 2)
        );
        // One settling step without EnableSettlingOutput: no files.
        assert!(t.settling_files().is_empty());
    }
}

/// Case 1 settled for 25 steps with EnableSettlingOutput(true, 200): files
/// after steps 1, 11 and 21, and the statistics.
#[test]
fn settling_files_print_as_the_compiled_node() {
    let h = rows(TABLE, "C,", 1)[0][1];
    let mut t = terrain(TABLE, 1, h);
    t.settling_time = 25. * h;
    assert_eq!(t.settling_info(0.), None);
    t.settling_output = true;
    t.settling_fps = 200.;
    t.settle().unwrap();
    let files = t.settling_files();
    assert_eq!(files.len(), 3);
    for (k, text) in files.iter().enumerate() {
        assert_eq!(
            text,
            &file(TABLE, &format!("N,1,{},", k + 1), 3),
            "file {k}"
        );
    }
    // The values of the compiled lines; the last one is a wall-clock time.
    let info = t.settling_info(0.25).unwrap();
    let values: Vec<&str> = info
        .lines()
        .map(|l| l.rsplit(' ').next().unwrap())
        .collect();
    let compiled: Vec<&str> = TABLE
        .lines()
        .filter(|l| l.starts_with("I,1,"))
        .map(|l| match l.rsplit_once(',').unwrap() {
            ("I,1,9", "1") => "YES",
            (_, v) => v,
        })
        .collect();
    assert_eq!(compiled.len(), 11);
    assert_eq!(values[..11], compiled);
    assert_eq!(values[11..], ["0.25"]);
    assert!(info.starts_with("Number particles:           72\nInitial material depth:     0.0"));
    assert_eq!(t.settling_info(f64::NAN), None);
}

#[test]
fn settling_output_is_bounded_and_refused_without_a_change() {
    let h = rows(TABLE, "C,", 1)[0][1];
    let mut t = terrain(TABLE, 1, h);
    t.settling_output = true;
    // Every step written: 72 lines of about 60 bytes, above 8 MiB before
    // step 3000.
    t.settling_fps = 1e9;
    t.settle().unwrap();
    let before = (t.write_checkpoint(), t.settling_files().to_vec());
    assert_eq!(before.1.len(), 1);
    t.settling_time = 3000. * h;
    assert!(t.settle().is_err());
    // A frequency that gives no step count.
    t.settling_time = h;
    for fps in [0., -1., f64::NAN, f64::INFINITY] {
        t.settling_fps = fps;
        assert!(t.settle().is_err(), "{fps}");
    }
    assert_eq!((t.write_checkpoint(), t.settling_files().to_vec()), before);
    // So rare that only the first step is written.
    t.settling_fps = 1e-300;
    t.settling_time = 20. * h;
    assert_eq!(t.settle().unwrap().steps, 20);
    assert_eq!(t.settling_files().len(), 1);
    // Without the output the files of the previous settling are gone.
    t.settling_output = false;
    t.settle().unwrap();
    assert!(t.settling_files().is_empty());
}

/// Tolerances of the NSC beds, declared before the comparison: the solver
/// follows the compiled operations (tests/multicore_nsc.rs bounds its replay
/// by 1e-12); a unit in the last place of a contact frame passes through 200
/// APGD iterations per step.
const NSC_POSE: f64 = 1e-12; // m and quaternion units
const NSC_SPEED: f64 = 1e-10; // m/s and rad/s
const NSC_FORCE: f64 = 1e-9; // relative, as FORCE

#[test]
fn nsc_beds_follow_the_compiled_node() {
    for case in 0..2 {
        let (e, t) = replay(NSC, case);
        println!("measured NSC case {case}: {e:?}");
        assert!(e.pose <= NSC_POSE, "case {case}: pose {}", e.pose);
        assert!(e.speed <= NSC_SPEED, "case {case}: speed {}", e.speed);
        assert!(e.energy <= NSC_FORCE, "case {case}: energy {}", e.energy);
        assert!(e.force <= NSC_FORCE, "case {case}: force {}", e.force);
        let checkpoint = file(NSC, &format!("K,{case},"), 2);
        assert_eq!(t.write_checkpoint().unwrap(), checkpoint);
        let particles = file(NSC, &format!("O,{case},"), 2);
        assert_eq!(t.particle_file().unwrap(), particles);
    }
}
