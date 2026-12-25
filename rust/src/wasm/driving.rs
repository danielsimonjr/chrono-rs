use super::geometry::{DATA, INPUT};
use crate::{
    curve::BezierCurve,
    driver::{DataDriver, DriverInputs, PathFollower},
    driving::{Driver, Simulation},
    math::{Frame, Quat, Vec3},
    terrain::Terrain,
    vehicle::Vehicle,
};
use std::cell::RefCell;

thread_local! {
    static SIM:RefCell<Simulation>=RefCell::new(Simulation::default());
}

#[no_mangle]
pub extern "C" fn car_init(x: f64, y: f64, z: f64, yaw: f64, speed: f64, mu: f64) -> bool {
    let Ok(car) = Vehicle::new(Vec3::new(x, y, z), yaw, speed) else {
        return false;
    };
    let Some(terrain) = Terrain::flat(z, mu) else {
        return false;
    };
    let mut sim = Simulation::default();
    sim.vehicle = car;
    sim.terrain = terrain;
    SIM.with(|s| s.replace(sim));
    true
}

#[no_mangle]
pub extern "C" fn road_patch(
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    length: f64,
    width: f64,
    mu: f64,
) -> bool {
    let frame = Frame::new(Vec3::new(x, y, z), Quat::from_axis_angle(Vec3::Z, yaw));
    SIM.with_borrow_mut(|s| s.terrain.add_patch(frame, length, width, mu).is_some())
}

#[no_mangle]
pub extern "C" fn road_sample(x: f64, y: f64) -> usize {
    SIM.with_borrow(|s| sample_terrain(&s.terrain, x, y))
}

pub(super) fn sample_terrain(terrain: &Terrain, x: f64, y: f64) -> usize {
    let Some(p) = terrain.sample(x, y) else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend([p.height, p.friction, p.normal.x, p.normal.y, p.normal.z]);
        v.len()
    })
}

#[no_mangle]
pub extern "C" fn car_driver(
    playback: bool,
    closed: bool,
    speed: f64,
    lookahead: f64,
    kp: f64,
    ki: f64,
    kd: f64,
    vp: f64,
    vi: f64,
    vd: f64,
    hold: f64,
    ramp: f64,
) -> bool {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return false;
        };
        let driver = if playback {
            // The simple car has no clutch: read the four columns of a
            // driver file for an automatic transmission, sorted by time. Its
            // step takes steering in [-1, 1] and pedals in [0, 1], so other
            // values are rejected here rather than at every step.
            let Some(d) = DataDriver::parse(text, true, false) else {
                return false;
            };
            let in_range = |(_, u): &(f64, crate::driver::DriverInputs)| {
                (-1.0..=1.0).contains(&u.steering)
                    && (0.0..=1.0).contains(&u.throttle)
                    && (0.0..=1.0).contains(&u.brake)
            };
            if !d.entries().iter().all(in_range) {
                return false;
            }
            Driver::Playback(d)
        } else {
            let Some(path) = BezierCurve::parse(text, closed) else {
                return false;
            };
            let Some(mut d) = PathFollower::new(path, speed, lookahead, [kp, ki, kd], [vp, vi, vd])
            else {
                return false;
            };
            if !d.set_startup(hold, ramp) {
                return false;
            }
            Driver::Follower(d)
        };
        SIM.with_borrow_mut(|s| s.driver = Some(driver));
        true
    })
}

#[no_mangle]
pub extern "C" fn car_speed(speed: f64) -> bool {
    SIM.with_borrow_mut(|s| match &mut s.driver {
        Some(Driver::Follower(d)) => d.set_target_speed(speed),
        _ => false,
    })
}

#[no_mangle]
pub extern "C" fn car_step(
    dt: f64,
    manual: bool,
    steering: f64,
    throttle: f64,
    brake: f64,
) -> bool {
    SIM.with_borrow_mut(|s| {
        s.step(
            dt,
            manual.then_some(DriverInputs {
                steering,
                throttle,
                brake,
                clutch: 0.,
            }),
        )
        .is_ok()
    })
}

#[no_mangle]
pub extern "C" fn car_state() -> usize {
    SIM.with_borrow(|s| {
        DATA.with_borrow_mut(|v| {
            let car = &s.vehicle;
            let (p, u, a) = (car.position, car.velocity, car.acceleration);
            v.clear();
            v.extend([
                car.time,
                p.x,
                p.y,
                p.z,
                car.yaw,
                car.yaw_rate,
                car.speed(),
                u.x,
                u.y,
                u.z,
                a.x,
                a.y,
                a.z,
            ]);
            v.extend(car.wheel_speeds);
            let Ok(mu) = s.wheel_friction() else { return 0 };
            v.extend(mu);
            if let Some(i) = s.last_inputs() {
                v.extend([i.steering, i.throttle, i.brake]);
            }
            v.len()
        })
    })
}

use crate::soil::{Contact, Node, Soil};
thread_local! {
    static SOIL:RefCell<Node>=RefCell::new(Node::default());
}

#[no_mangle]
pub extern "C" fn soil_step(
    k_phi: f64,
    k_c: f64,
    n: f64,
    cohesion: f64,
    friction_deg: f64,
    janosi: f64,
    elastic: f64,
    damping: f64,
    sinkage: f64,
    normal_speed: f64,
    slip_speed: f64,
    patch_area: f64,
    patch_perimeter: f64,
    dt: f64,
) -> usize {
    let soil = Soil {
        k_phi,
        k_c,
        n,
        cohesion,
        friction_deg,
        janosi,
        elastic,
        damping,
    };
    let contact = Contact {
        sinkage,
        normal_speed,
        slip_speed,
        patch_area,
        patch_perimeter,
    };
    SOIL.with_borrow_mut(|node| {
        let Ok(stress) = node.step(&soil, contact, dt) else {
            return 0;
        };
        DATA.with_borrow_mut(|v| {
            v.clear();
            v.extend([
                stress.pressure,
                stress.shear,
                stress.elastic_sinkage,
                stress.plastic_flow,
                node.plastic_sinkage,
                node.yield_pressure,
                node.shear_displacement,
            ]);
            v.len()
        })
    })
}

pub(super) fn vehicle_sensor(offset: Frame) -> (Frame, Vec3) {
    SIM.with_borrow(|s| {
        let yaw = Quat::from_axis_angle(Vec3::Z, s.vehicle.yaw);
        let rotation = s.vehicle.suspension.as_ref().map_or(yaw, |state| {
            yaw * Quat::from_axis_angle(Vec3::Y, -state.pitch)
                * Quat::from_axis_angle(Vec3::X, state.roll)
        });
        // Vehicle velocities are expressed in the yaw frame. The suspension
        // adds pitch about the yawed -Y axis and roll about the tilted X axis.
        let mut omega = Vec3::Z * s.vehicle.yaw_rate;
        if let Some(state) = &s.vehicle.suspension {
            omega -= yaw.rotate(Vec3::Y) * state.pitch_rate;
            omega += rotation.rotate(Vec3::X) * state.roll_rate;
        }
        let pose = Frame::new(s.vehicle.position, rotation);
        let velocity =
            yaw.rotate(s.vehicle.velocity) + omega.cross(pose.rotation.rotate(offset.position));
        (pose * offset, velocity)
    })
}

#[no_mangle]
pub extern "C" fn road_grid(
    x: f64,
    y: f64,
    z: f64,
    length: f64,
    width: f64,
    cols: usize,
    mu: f64,
) -> bool {
    SIM.with_borrow_mut(|s| add_grid(&mut s.terrain, Vec3::new(x, y, z), length, width, cols, mu))
}

/// Read row-major, little-endian vertex elevations from the shared input.
pub(super) fn add_grid(
    terrain: &mut Terrain,
    center: Vec3,
    length: f64,
    width: f64,
    cols: usize,
    mu: f64,
) -> bool {
    INPUT.with_borrow(|data| {
        let count = data.len() / 8;
        if !data.len().is_multiple_of(8)
            || cols < 2
            || count / cols < 2
            || !count.is_multiple_of(cols)
        {
            return false;
        }
        let mut heights = Vec::new();
        if heights.try_reserve_exact(count).is_err() {
            return false;
        }
        heights.extend(
            data.as_chunks::<8>()
                .0
                .iter()
                .map(|b| f64::from_le_bytes(*b)),
        );
        terrain
            .add_heightfield(center, length, width, cols, heights, mu)
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn suspension_enable(on: bool) -> bool {
    SIM.with_borrow_mut(|s| {
        if on {
            s.enable_suspension().is_ok()
        } else {
            s.vehicle.disable_suspension();
            true
        }
    })
}

#[no_mangle]
pub extern "C" fn suspension_read() -> usize {
    SIM.with_borrow(|sim| {
        let Some(s) = &sim.vehicle.suspension else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                s.heave,
                s.pitch,
                s.roll,
                s.heave_rate,
                s.pitch_rate,
                s.roll_rate,
            ]);
            out.extend(s.wheel_heights);
            out.extend(s.wheel_rates);
            out.extend(s.normal_loads);
            out.len()
        })
    })
}

use crate::vibration::{SeatLogger, SeatPlot};

/// The seat logger, with or without the series of its plot file.
enum Ride {
    Metrics(SeatLogger),
    Plot(SeatPlot),
}

thread_local! {
    static LOG:RefCell<Option<Ride>>=const{RefCell::new(None)};
}

#[no_mangle]
pub extern "C" fn ride_init(dt: f64) -> bool {
    let Some(log) = SeatLogger::new(dt) else {
        return false;
    };
    LOG.with(|s| s.replace(Some(Ride::Metrics(log))));
    true
}
/// As `ride_init`, for a logger that keeps every sample for `ride_plot`.
#[no_mangle]
pub extern "C" fn ride_plot_init(dt: f64) -> bool {
    let Some(plot) = SeatPlot::new(dt) else {
        return false;
    };
    LOG.with(|s| s.replace(Some(Ride::Plot(plot))));
    true
}
/// `GeneratePlotFile`: replace the title in INPUT by the text of the gnuplot
/// script. Returns its length, or 0 for a logger without samples to plot or a
/// title that is refused.
#[no_mangle]
pub extern "C" fn ride_plot() -> usize {
    super::any_geometry::output(LOG.with_borrow(|s| {
        let Some(Ride::Plot(plot)) = s else {
            return None;
        };
        INPUT.with_borrow(|b| plot.generate_plot_file(std::str::from_utf8(b).ok()?))
    }))
}
#[no_mangle]
pub extern "C" fn ride_sample(speed: f64, x: f64, y: f64, z: f64) -> usize {
    LOG.with_borrow_mut(|s| {
        let Some(a) = s.as_mut().and_then(|log| {
            let a = Vec3::new(x, y, z);
            match log {
                Ride::Metrics(log) => log.add(speed, a),
                Ride::Plot(plot) => plot.add(speed, a),
            }
        }) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([a.x, a.y, a.z]);
            out.len()
        })
    })
}
#[no_mangle]
pub extern "C" fn ride_metrics() -> usize {
    LOG.with_borrow(|s| {
        let Some(log) = s else { return 0 };
        let m = match log {
            Ride::Metrics(log) => log.metrics(),
            Ride::Plot(plot) => plot.logger().metrics(),
        };
        let (a, w) = (m.input_rms, m.weighted_rms);
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                m.duration,
                m.mean_speed,
                a.x,
                a.y,
                a.z,
                w.x,
                w.y,
                w.z,
                m.combined_rms,
                m.crest_factor,
                m.vdv,
                m.severity,
                m.absorbed_power,
            ]);
            out.len()
        })
    })
}
