//! The multibody wheel test rig ([crate::wheel::WheelRigModel]): one model per instance, built from the settings of
//! `wheel_test_rig_new`. Numbers pass through DATA and the vehicle files through INPUT.
use super::{
    geometry::{Input, INPUT},
    wheel::{set_data, take_test_rig},
    WORLD,
};
use crate::{
    joints::Solver,
    math::Vec3,
    physics::{Smc, System},
    wheel::{
        SteeringActuator, TerrainParamsGranular, TerrainParamsRigid, TerrainParamsScm,
        WheelAssembly, WheelRigMode, WheelRigModel, WheelRigSoil,
    },
};
use std::cell::RefCell;

/// Most bytes of the four texts of [wheel_rig_model_new].
const TEXT_LIMIT: usize = 8 << 20;
/// Most bodies of one [wheel_rig_terrain_force].
const BODY_LIMIT: usize = 1 << 16;

thread_local! {
    static MODEL: RefCell<Option<WheelRigModel>> = const { RefCell::new(None) };
}

fn flag(value: bool) -> f64 {
    f64::from(u8::from(value))
}

/// Build the rig from the settings and the motion functions of `wheel_test_rig_new`. INPUT holds four texts with a NUL
/// between them: the wheel, the tire, the OBJ mesh of a rigid tire and the suspension files (the last two can be
/// empty). DATA holds the mode (0 SUSPEND, 1 DROP, 2 TEST), the drop speed in m/s, 1 for the compiled quirks of
/// the parts or 0, and the terrain parameters: friction,
/// restitution and Young modulus in Pa of a rigid patch, or Kphi, Kc, n, cohesion in Pa, friction angle in degrees,
/// Janosi parameter in m and grid spacing in m of an SCM patch, or radius in m, density in kg/m³,
/// friction, cohesion and Young modulus in Pa of a granular patch. False on failure, keeping the previous model.
#[no_mangle]
pub extern "C" fn wheel_rig_model_new() -> bool {
    let input = Input::take();
    let model = INPUT.with_borrow(|bytes| {
        let text = (bytes.len() <= TEXT_LIMIT).then_some(bytes)?;
        let mut parts = std::str::from_utf8(text).ok()?.split('\0');
        let files = [parts.next()?, parts.next()?, parts.next()?, parts.next()?];
        parts.next().is_none().then_some(())?;
        build(files, &input)
    });
    let built = model.is_some();
    if built {
        MODEL.set(model);
    }
    built
}

fn build([wheel, tire, mesh, suspension]: [&str; 4], numbers: &[f64]) -> Option<WheelRigModel> {
    let (&[mode, drop, quirks], soil) = numbers.split_first_chunk()?;
    let mode = match mode {
        0. => WheelRigMode::Suspend,
        1. => WheelRigMode::Drop,
        2. => WheelRigMode::Test,
        _ => return None,
    };
    let soil = match *soil {
        [mu, cr, young] => WheelRigSoil::Rigid(TerrainParamsRigid {
            mu: mu as f32,
            cr: cr as f32,
            young: young as f32,
        }),
        [radius, density, friction, cohesion, young] => {
            WheelRigSoil::Granular(TerrainParamsGranular {
                radius,
                density,
                friction,
                cohesion,
                young,
            })
        }
        [k_phi, k_c, n, cohesion, friction_deg, janosi, grid_spacing] => {
            WheelRigSoil::Scm(TerrainParamsScm {
                k_phi,
                k_c,
                n,
                cohesion,
                friction_deg,
                janosi,
                grid_spacing,
                ..TerrainParamsScm::default()
            })
        }
        _ => return None,
    };
    let rig = take_test_rig()?;
    let quirks = quirks != 0.;
    let suspension = (!suspension.is_empty()).then_some(suspension);
    let file = |_: &str| (!mesh.is_empty()).then(|| mesh.to_owned());
    let assembly = WheelAssembly::from_json(wheel, tire, suspension, file, quirks)?;
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    world.set_smc(Some(Smc::default())).then_some(())?;
    WheelRigModel::new(world, rig, &assembly, soil, mode, drop)
}

/// `Advance(step)` with the step in s: bit 0 the drop ended, bit 1 measurements started; -1 without a model or for a
/// rejected step, with the model unchanged.
#[no_mangle]
pub extern "C" fn wheel_rig_model_advance(step: f64) -> i32 {
    MODEL
        .with_borrow_mut(|m| m.as_mut()?.advance(step))
        .map_or(-1, |e| {
            i32::from(e.drop_done) | (i32::from(e.output_enabled) << 1)
        })
}

/// The state of the model in DATA. The first 48 numbers are: time in s, total mass, terrain height and offset, output
/// enabled, drop active, time delay, normal load in N, `GetPos`, `GetWheelPos`, chassis position (xyz each), hub
/// rotation wxyz, velocity xyz and local angular velocity xyz, steering coordinate, angle in rad and feedback
/// correction, force of the carrier motor and load of the wheel motor, `ReportForces` of the wheel (force and moment)
/// and `ReportWheelForce` (force and moment). Then the travel of `ComputeLoadedTravel`, its support force and the
/// design force (NaN without the search), whether the steering input is kept, and the values of `GetOutputChannels`.
/// Returns the count, or 0 without a model.
#[no_mangle]
pub extern "C" fn wheel_rig_model_state() -> usize {
    MODEL
        .with_borrow(|m| state(m.as_ref()?))
        .map_or(0, |v| set_data(&v))
}

/// Rear, front, left, right and bottom coordinates of a granular patch followed by
/// particle positions and velocities in body order. Zero without a granular rig.
#[no_mangle]
pub extern "C" fn wheel_rig_model_granular() -> usize {
    MODEL
        .with_borrow(|m| {
            let model = m.as_ref()?;
            let patch = model.granular_patch()?;
            let mut v = vec![
                patch.patch_rear(),
                patch.patch_front(),
                patch.patch_left(),
                patch.patch_right(),
                patch.patch_bottom(),
            ];
            for i in patch.particle_bodies() {
                let b = model.system().body(i)?;
                for p in [b.position, b.velocity] {
                    v.extend([p.x, p.y, p.z]);
                }
            }
            Some(set_data(&v))
        })
        .unwrap_or(0)
}

/// Installed tire and suspension visuals, in the format of vehicle_model_visuals.
#[no_mangle]
pub extern "C" fn wheel_rig_model_assembly_visuals() -> i32 {
    use super::vehicle_models::{output, shapes_json};
    output(MODEL.with_borrow(|m| m.as_ref()?.assembly_visuals().map(shapes_json)))
}

/// Visualization types and mechanism shapes for the installed wheel assembly.
#[no_mangle]
pub extern "C" fn wheel_rig_model_visuals() -> usize {
    MODEL
        .with_borrow(|m| m.as_ref()?.visualization())
        .map_or(0, super::wheel::write_rig_visuals)
}

pub(super) fn state(m: &WheelRigModel) -> Option<Vec<f64>> {
    let (rig, hub, out) = (m.rig(), m.hub()?, m.outputs()?);
    let (height, offset) = rig.terrain_location();
    let q = hub.rot;
    let (force, reported) = (m.tire_force(), m.report_wheel_force());
    let mut v = vec![m.system().time(), rig.mass(), height, offset];
    v.extend([flag(rig.output_enabled()), flag(rig.drop_active())]);
    v.extend([rig.time_delay(), rig.normal_load()]);
    for p in [m.pos()?, m.wheel_pos()?, m.chassis_pos()?] {
        v.extend([p.x, p.y, p.z]);
    }
    v.extend([q.w, q.x, q.y, q.z]);
    for p in [hub.lin_vel, hub.ang_vel_local] {
        v.extend([p.x, p.y, p.z]);
    }
    v.push(out.steering_actuator.unwrap_or(0.));
    v.push(out.hub_yaw.map_or(0., |yaw| rig.steering_angle(yaw)));
    v.push(rig.steering_correction());
    v.push(out.lin_motor_force.unwrap_or(0.));
    v.push(out.rot_motor_load.unwrap_or(0.));
    for p in [force.force, force.moment, reported.force, reported.moment] {
        v.extend([p.x, p.y, p.z]);
    }
    let travel = m.loaded_travel();
    v.push(travel.map_or(f64::NAN, |t| t.travel));
    v.push(travel.map_or(f64::NAN, |t| t.force));
    v.push(travel.map_or(f64::NAN, |t| t.design_force));
    v.push(flag(rig.steering_input().is_some()));
    v.extend(rig.output_channels(&hub, &out).iter().map(|c| c.2));
    Some(v)
}

/// `GetSteeringMap`: pairs of actuator coordinate and steering angle in rad in DATA. Returns the number count, zero
/// without a map.
#[no_mangle]
pub extern "C" fn wheel_rig_model_map() -> usize {
    MODEL.with_borrow(|m| {
        let map = m.as_ref().and_then(|m| m.rig().steering_map());
        let table = map.map_or(&[][..], |map| map.angle.table());
        set_data(&table.iter().flat_map(|&(c, a)| [c, a]).collect::<Vec<_>>())
    })
}

/// The defaults of the terrain parameters in DATA: three of `TerrainParamsRigid`, eight of `TerrainParamsSCM` and
/// five of `TerrainParamsGranular`, in the order of their fields. Returns 16.
#[no_mangle]
pub extern "C" fn wheel_rig_terrain_defaults() -> usize {
    let r = TerrainParamsRigid::default();
    let s = TerrainParamsScm::default();
    let g = TerrainParamsGranular::default();
    set_data(&[
        f64::from(r.mu),
        f64::from(r.cr),
        f64::from(r.young),
        s.k_phi,
        s.k_c,
        s.n,
        s.cohesion,
        s.friction_deg,
        s.janosi,
        s.grid_spacing,
        flag(s.vis_mesh),
        g.radius,
        g.density,
        g.friction,
        g.cohesion,
        g.young,
    ])
}

/// `CalculateTerrainForce` ([crate::wheel::terrain_force_about]): DATA holds the point and, per body (at most 2^16),
/// its position, force and torque; it receives the force and the torque about the point. Returns 6, or 0 for
/// rejected input.
#[no_mangle]
pub extern "C" fn wheel_rig_terrain_force() -> usize {
    let input = Input::take();
    let Some((&[x, y, z], rest)) = input.split_first_chunk() else {
        return 0;
    };
    let (rows, []) = rest.as_chunks::<9>() else {
        return 0;
    };
    if rows.len() > BODY_LIMIT || !input.iter().all(|v| v.is_finite()) {
        return 0;
    }
    let bodies: Vec<_> = rows
        .iter()
        .map(|&[a, b, c, d, e, f, g, h, i]| {
            (Vec3::new(a, b, c), Vec3::new(d, e, f), Vec3::new(g, h, i))
        })
        .collect();
    let (f, m) = crate::wheel::terrain_force_about(&bodies, Vec3::new(x, y, z));
    input.publish_within(vec![f.x, f.y, f.z, m.x, m.y, m.z], 6)
}

/// `SteeringActuatorRotational` between two bodies of the world: a hinge at a point about an axis, with a motor of at
/// most `range` rad. Returns the joint of the motor, or -1 with the world unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn steering_actuator_rotational(
    base: usize,
    body: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    range: f64,
) -> i32 {
    let (at, axis) = (Vec3::new(x, y, z), Vec3::new(u, v, w));
    WORLD.with_borrow_mut(|world| {
        match SteeringActuator::rotational(world, base, body, at, axis, range) {
            Some(SteeringActuator::Rotational { joint }) => i32::try_from(joint).unwrap_or(-1),
            _ => -1,
        }
    })
}

/// `SetFunction` of [steering_actuator_rotational] for the next step: the angle in rad and its rate in rad/s at the
/// time of the world, and the angle of the last update. False, unchanged, for another joint or a non-finite value.
#[no_mangle]
pub extern "C" fn steering_actuator_command(
    joint: usize,
    value: f64,
    rate: f64,
    held: f64,
) -> bool {
    let motor = SteeringActuator::Rotational { joint };
    WORLD.with_borrow_mut(|world| {
        motor.coordinate(world).is_some() && motor.command(world, value, rate, held)
    })
}

/// `GetCoordinate` of [steering_actuator_rotational] in rad, NaN for another joint.
#[no_mangle]
pub extern "C" fn steering_actuator_coordinate(joint: usize) -> f64 {
    let motor = SteeringActuator::Rotational { joint };
    WORLD.with_borrow(|world| motor.coordinate(world).unwrap_or(f64::NAN))
}
