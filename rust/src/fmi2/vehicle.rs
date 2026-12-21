//! Rolling 4WD rig using the wheel and reference-frame exchange convention
//! of FMU_WheeledVehicle. Dimensions and steering actuator are rig-specific.
use super::Assembly;
use crate::{
    coupled::{Coupling, Couplings},
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    quaternion_rate::QuaternionRate,
    shaft::checkpoint::Train,
    solver::ChronoPsor,
};

/// Rolling rig Real references, indexed from zero. Fixed step size, drive
/// torque, steering and four world-frame loads, followed by drive speed,
/// chassis moving frame and four wheel states. Wheels are FL, FR, RL, RR.
pub fn vehicle_variables() -> Vec<String> {
    let wheels = ["wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"];
    let mut names = vec![
        "step_size".into(),
        "driveshaft_torque".into(),
        "steering".into(),
    ];
    for wheel in wheels {
        for signal in ["point", "force", "moment"] {
            for axis in ["x", "y", "z"] {
                names.push(format!("{wheel}.{signal}.{axis}"));
            }
        }
    }
    names.push("driveshaft_speed".into());
    for part in ["ref_frame"].into_iter().chain(wheels) {
        let rates = if part == "ref_frame" {
            ["pos_dt", "rot_dt"]
        } else {
            ["lin_vel", "ang_vel"]
        };
        for signal in ["pos", "rot"].into_iter().chain(rates) {
            let components: &[&str] = if signal.starts_with("rot") {
                &["e0", "e1", "e2", "e3"]
            } else {
                &["x", "y", "z"]
            };
            for axis in components {
                names.push(format!("{part}.{signal}.{axis}"));
            }
        }
    }
    names
}

const COM: Vec3 = Vec3::new(0., 0., 0.625);
const CENTERS: [Vec3; 4] = [
    Vec3::new(1.5, 0.875, 0.375),
    Vec3::new(1.5, -0.875, 0.375),
    Vec3::new(-1.5, 0.875, 0.375),
    Vec3::new(-1.5, -0.875, 0.375),
];

#[derive(Clone, Debug)]
pub(super) struct Rig {
    housing: usize,
    wheels: [usize; 4],
    knuckles: [usize; 2],
}

impl Rig {
    pub(super) fn chassis() -> Option<Body> {
        let mut body = Body::new(1100., COM).ok()?;
        body.inertia = Vec3::new(550., 1500., 1600.);
        Some(body)
    }

    pub(super) fn install(
        system: &mut System,
        train: &Train,
        links: &mut Couplings,
        housing: usize,
    ) -> Option<Self> {
        system.joint_solver = Solver::ChronoPsor;
        system
            .set_chrono_psor_settings(ChronoPsor {
                max_iterations: 500,
                tolerance: 1e-13,
                ..Default::default()
            })
            .then_some(())?;
        let mut wheels = [0; 4];
        let mut knuckles = [0; 2];
        for (shaft, p) in CENTERS.into_iter().enumerate() {
            let mut wheel = Body::new(20., p).ok()?;
            wheel.inertia = Vec3::new(0.04117 + 0.4634, 0.07352 + 0.6243, 0.04117 + 0.4634);
            let body = system.add_body(wheel);
            wheels[shaft] = body;
            let mount = if let Some(id) = knuckles.get_mut(shaft) {
                let mut knuckle = Body::new(10., p).ok()?;
                knuckle.inertia = Vec3::new(0.25, 0.25, 0.25);
                *id = system.add_body(knuckle);
                system.joints.push(Joint::lock_revolute(
                    *id,
                    housing,
                    Frame::new(p, Quat::IDENTITY),
                    system.bodies(),
                )?);
                *id
            } else {
                housing
            };
            let spindle = Frame::new(
                p,
                Quat::from_axis_angle(Vec3::X, -std::f64::consts::FRAC_PI_2),
            );
            system
                .joints
                .push(Joint::lock_revolute(body, mount, spindle, system.bodies())?);
            links.add(
                Coupling::Rotation {
                    shaft,
                    body,
                    axis: -Vec3::Y,
                },
                system,
                train,
            )?;
        }
        // Reserve one persistent accumulator per body, as ChSpindle does.
        for id in wheels.into_iter().chain(knuckles).chain([housing]) {
            (system.body_mut(id)?.add_accumulator()? == 0).then_some(())?;
        }
        Some(Self {
            housing,
            wheels,
            knuckles,
        })
    }

    pub(super) fn apply(&self, system: &mut System, values: &[f64; 39]) -> Option<()> {
        // Synchronize once per communication point, before any substeps.
        // ChSpindle keeps world force and body-local torque until replaced.
        let chassis = system.body_mut(self.housing)?;
        let torque = chassis.orientation.rotate(Vec3::Z * (40. * values[2]));
        for (id, t) in [
            (self.housing, -torque * 2.),
            (self.knuckles[0], torque),
            (self.knuckles[1], torque),
        ] {
            let body = system.body_mut(id)?;
            body.empty_accumulator(0).then_some(())?;
            body.accumulate_torque(0, t, false).then_some(())?;
        }
        for (id, v) in self.wheels.into_iter().zip(values[3..].as_chunks::<9>().0) {
            let wheel = system.body_mut(id)?;
            wheel.empty_accumulator(0).then_some(())?;
            wheel
                .accumulate_force(
                    0,
                    Vec3::new(v[3], v[4], v[5]),
                    Vec3::new(v[0], v[1], v[2]),
                    false,
                )
                .then_some(())?;
            wheel
                .accumulate_torque(0, Vec3::new(v[6], v[7], v[8]), false)
                .then_some(())?;
        }
        Some(())
    }

    pub(super) fn output(assembly: Option<&Assembly>, index: usize) -> Option<f64> {
        if index == 39 {
            return Some(assembly.map_or(0., |a| a.train.shafts[a.drive].speed));
        }
        let (wheel, k) = match index {
            40..=53 => (None, index - 40),
            54..=105 => (Some((index - 54) / 13), (index - 54) % 13),
            _ => return None,
        };
        let (p, q, v, w) = if let Some(a) = assembly {
            let rig = a.rig.as_ref()?;
            let body = a
                .system
                .body(wheel.map_or(rig.housing, |j| rig.wheels[j]))?;
            (
                body.position,
                body.orientation,
                body.velocity,
                body.angular_velocity,
            )
        } else {
            (
                wheel.map_or(COM, |j| CENTERS[j]),
                Quat::IDENTITY,
                Vec3::ZERO,
                Vec3::ZERO,
            )
        };
        if k < 10 {
            return Some([p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z][k]);
        }
        if wheel.is_some() {
            return Some([w.x, w.y, w.z][k - 10]);
        }
        let dq = QuaternionRate::from_parent(q, w, Vec3::ZERO)?.dt();
        Some([dq.w, dq.x, dq.y, dq.z][k - 10])
    }
}
