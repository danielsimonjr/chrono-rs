//! One isolated system per WebAssembly instance. Only numbers cross the ABI.
use crate::{
    functions,
    geometry::CollisionMesh,
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, MeshContactMode, System},
};
use std::cell::{Cell, RefCell};

thread_local! {
    static WORLD: RefCell<System> = RefCell::new(System::default());
    // Number of the worlds that `reset` and the importers installed: an importer keeps the number of its world, so
    // that its model acts on that world only.
    static WORLD_SOURCE: Cell<u64> = const { Cell::new(0) };
}

/// Install a new world from `reset` or an importer and return its number. A checkpoint restore keeps the number.
pub(crate) fn install_world(mut world: System) -> u64 {
    WORLD.with_borrow_mut(|previous| {
        world.carry_standalone_train(previous);
        *previous = world;
    });
    WORLD_SOURCE.with(|n| {
        n.set(n.get() + 1);
        n.get()
    })
}

/// Number of the world that `reset` or an importer installed last.
pub(crate) fn world_source() -> u64 {
    WORLD_SOURCE.with(Cell::get)
}

#[no_mangle]
pub extern "C" fn reset(x: f64, y: f64, z: f64) -> bool {
    let gravity = Vec3::new(x, y, z);
    if !gravity.is_finite() {
        return false;
    }
    install_world(System::new(gravity));
    true
}

#[no_mangle]
pub extern "C" fn time() -> f64 {
    WORLD.with_borrow(System::time)
}

/// `ChSystem::SetChTime` in s. False, with the clock unchanged, for a time that is not finite.
#[no_mangle]
pub extern "C" fn system_set_time(time: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_time(time))
}

#[no_mangle]
pub extern "C" fn add_body(mass: f64, x: f64, y: f64, z: f64, fixed: bool, radius: f64) -> i32 {
    let Ok(mut body) = Body::new(mass, Vec3::new(x, y, z)) else {
        return -1;
    };
    if radius < 0.0 || !radius.is_finite() {
        return -1;
    }
    body.fixed = fixed;
    body.radius = radius;
    WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
}

#[no_mangle]
pub extern "C" fn state(id: usize, index: usize) -> f64 {
    WORLD.with_borrow(|w| {
        let Some(b) = w.body(id) else { return f64::NAN };
        let (p, v, q, r) = (b.position, b.velocity, b.orientation, b.angular_velocity);
        [
            p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, r.x, r.y, r.z,
        ]
        .get(index)
        .copied()
        .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn set_vector(id: usize, kind: u32, x: f64, y: f64, z: f64) -> bool {
    let v = Vec3::new(x, y, z);
    if !v.is_finite() {
        return false;
    }
    WORLD.with_borrow_mut(|w| {
        let Some(b) = w.body_mut(id) else {
            return false;
        };
        match kind {
            0 => b.velocity = v,
            1 => b.angular_velocity = v,
            2 => b.apply_force(v),
            3 => b.apply_torque(v),
            5 => b.clear_loads(),
            4 if x > 0.0 && y > 0.0 && z > 0.0 => b.inertia = v,
            6 => b.acceleration = v,
            7 => b.angular_acceleration = v,
            8 => b.position = v,
            _ => return false,
        }
        true
    })
}

#[no_mangle]
pub extern "C" fn body_set_fixed(id: usize, flag: u32) -> bool {
    if flag > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.fixed = flag != 0;
        true
    })
}

/// ChBody::SetMass in kg. False, with the body unchanged, for an unknown body or a mass that is not positive.
#[no_mangle]
pub extern "C" fn body_set_mass(id: usize, mass: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.body_mut(id).is_some_and(|body| body.set_mass(mass)))
}

/// `UpdateFlags` operators on 8-bit sets: op 0 `|`, 1 `&`, 2 `^`, 3 `~a` (b ignored), 4 `has_flag(a, b)` as 0 or 1,
/// 5 `a |= b`, 6 `a &= b`, 7 `a ^= b`. -1 for another op or a set above 255.
#[no_mangle]
pub extern "C" fn update_flags(op: u32, a: u32, b: u32) -> i32 {
    use crate::physics::UpdateFlags;
    let (Ok(a), Ok(b)) = (u8::try_from(a), u8::try_from(b)) else {
        return -1;
    };
    let (mut x, y) = (UpdateFlags(a), UpdateFlags(b));
    let result = match op {
        0 => x | y,
        1 => x & y,
        2 => x ^ y,
        3 => !x,
        4 => return i32::from(x.has_flag(y)),
        5 => {
            x |= y;
            x
        }
        6 => {
            x &= y;
            x
        }
        7 => {
            x ^= y;
            x
        }
        _ => return -1,
    };
    i32::from(result.0)
}

/// ChSystem::Clear: removes every body, link, load and terrain; the time and the settings stay.
#[no_mangle]
pub extern "C" fn system_clear() {
    WORLD.with_borrow_mut(System::clear);
}

/// ChSystem::RemoveBody (kind 0) or RemoveLink for a joint (1), a spring (2) or a torsion link (3) by its index;
/// ChSystem::RemoveAllBodies (4) or RemoveAllLinks (5), which ignore `id`.
#[no_mangle]
pub extern "C" fn system_remove(kind: u32, id: usize) -> bool {
    WORLD.with_borrow_mut(|world| match kind {
        0 => world.remove_body(id),
        1 => world.remove_joint(id),
        2 => world.remove_spring(id),
        3 => world.remove_torsion(id),
        4 => world.remove_all_bodies(),
        5 => world.remove_all_links(),
        _ => false,
    })
}

/// Whether the world has this body, neither unknown nor removed.
#[no_mangle]
pub extern "C" fn body_present(id: usize) -> bool {
    WORLD.with_borrow(|world| world.body(id).is_some())
}

/// Write ChAssembly::GetBodies as the indices of the bodies in the order of the C++ body list: one value for each body
/// that was not removed.
#[no_mangle]
pub extern "C" fn system_body_list() -> usize {
    let list = WORLD.with_borrow(System::body_list);
    geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(list.into_iter().map(|i| i as f64));
        out.len()
    })
}

/// Write ChSystem::GetNumShafts, GetNumShaftsSleeping, GetNumShaftsFixed and GetNumShaftsTotal: 4 values.
#[no_mangle]
pub extern "C" fn system_shaft_counts() -> usize {
    let c = WORLD.with_borrow(System::shaft_counts);
    geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([c.shafts, c.sleeping, c.fixed, c.total].map(|n| n as f64));
        out.len()
    })
}

/// Write ChSystem::GetNumBodies, GetNumBodiesActive, GetNumBodiesSleeping, GetNumBodiesFixed and GetNumLinks.
#[no_mangle]
pub extern "C" fn system_counts() -> usize {
    WORLD.with_borrow(|world| {
        let c = world.body_counts();
        geometry::DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(
                [c.total(), c.active, c.sleeping, c.fixed, world.link_count()].map(|n| n as f64),
            );
            out.len()
        })
    })
}

/// ChSystem::SetGravitationalAcceleration in m/s². False, with the system unchanged, for a vector that is not finite.
#[no_mangle]
pub extern "C" fn system_set_gravity(x: f64, y: f64, z: f64) -> bool {
    let gravity = Vec3::new(x, y, z);
    if !gravity.is_finite() {
        return false;
    }
    WORLD.with_borrow_mut(|world| world.gravity = gravity);
    true
}

/// `ChSystem::SetGravityX`, `SetGravityY` or `SetGravityZ` for axis 0, 1 or 2; another axis is refused.
#[no_mangle]
pub extern "C" fn system_set_gravity_axis(axis: u32) -> bool {
    let set: fn(&mut System) = match axis {
        0 => System::set_gravity_x,
        1 => System::set_gravity_y,
        2 => System::set_gravity_z,
        _ => return false,
    };
    WORLD.with_borrow_mut(set);
    true
}

/// Write `ChSystem::GetGravitationalAcceleration` in m/s²: 3 values.
#[no_mangle]
pub extern "C" fn system_gravity() -> usize {
    let g = WORLD.with_borrow(|world| world.gravity);
    geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([g.x, g.y, g.z]);
        out.len()
    })
}

/// `ChSystem::SetNumThreads` with the Chrono, collision and Eigen counts. Every count is accepted, as in the C++.
#[no_mangle]
pub extern "C" fn system_set_num_threads(chrono: i32, collision: i32, eigen: i32) {
    WORLD.with_borrow_mut(|world| world.set_num_threads(chrono, collision, eigen));
}

/// Write `ChSystem::GetNumThreadsChrono`, `GetNumThreadsCollision` and `GetNumThreadsEigen`: 3 values.
#[no_mangle]
pub extern "C" fn system_num_threads() -> usize {
    let counts = WORLD.with_borrow(|world| {
        [
            world.num_threads_chrono(),
            world.num_threads_collision(),
            world.num_threads_eigen(),
        ]
    });
    geometry::DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(counts.map(f64::from));
        out.len()
    })
}

/// Compiled quirks of the system as bits: 1 is `CompiledQuirks::cached_weight`, 2 `CompiledQuirks::psor_mass_factor`,
/// 4 `CompiledQuirks::raw_thread_counts`, 8 `CompiledQuirks::shaft_sleep_counts_bodies`,
/// 16 `CompiledQuirks::revolute_spherical_jacobian`, 32 `CompiledQuirks::cached_loads`,
/// 64 `CompiledQuirks::marker_updates`, 128 `CompiledQuirks::rotation_rate_along`,
/// 256 `CompiledQuirks::inert_contact_stiffness`, 512 `CompiledQuirks::gathered_multipliers`,
/// 1024 `CompiledQuirks::gear_phase`, 2048 `CompiledQuirks::redundant_constraints`.
/// 4096 selects `CompiledQuirks::apgd_search`, 8192 `CompiledQuirks::imposed_reaction_arm`. Other bits are refused.
#[no_mangle]
pub extern "C" fn system_set_compiled_quirks(bits: u32) -> bool {
    if bits > 16383 {
        return false;
    }
    let quirks = crate::physics::CompiledQuirks {
        cached_weight: bits & 1 != 0,
        psor_mass_factor: bits & 2 != 0,
        raw_thread_counts: bits & 4 != 0,
        shaft_sleep_counts_bodies: bits & 8 != 0,
        revolute_spherical_jacobian: bits & 16 != 0,
        cached_loads: bits & 32 != 0,
        marker_updates: bits & 64 != 0,
        rotation_rate_along: bits & 128 != 0,
        inert_contact_stiffness: bits & 256 != 0,
        gathered_multipliers: bits & 512 != 0,
        gear_phase: bits & 1024 != 0,
        redundant_constraints: bits & 2048 != 0,
        apgd_search: bits & 4096 != 0,
        imposed_reaction_arm: bits & 8192 != 0,
    };
    WORLD.with_borrow_mut(|world| world.set_compiled_quirks(quirks));
    true
}

/// ChSystem::ForceUpdate.
#[no_mangle]
pub extern "C" fn system_force_update() {
    WORLD.with_borrow_mut(System::force_update);
}

#[no_mangle]
pub extern "C" fn set_speed_limits(id: usize, enabled: u32, linear: f64, angular: f64) -> bool {
    // A positive limit rounded to zero would stop that motion entirely.
    let valid = |v: f64| v == 0.0 || ((v as f32).is_finite() && v as f32 > 0.0);
    if enabled > 1 || !valid(linear) || !valid(angular) {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.limit_speed = enabled != 0;
        body.max_linear_speed = linear as f32;
        body.max_angular_speed = angular as f32;
        true
    })
}

#[no_mangle]
pub extern "C" fn speed_limits(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        geometry::DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                f64::from(body.limit_speed),
                f64::from(body.max_linear_speed),
                f64::from(body.max_angular_speed),
            ]);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn clamp_speed(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.body_mut(id).is_some_and(Body::clamp_speed))
}

#[no_mangle]
pub extern "C" fn set_use_gyro_torque(id: usize, enabled: u32) -> bool {
    if enabled > 1 {
        return false;
    }
    WORLD.with_borrow_mut(|world| {
        let Some(body) = world.body_mut(id) else {
            return false;
        };
        body.use_gyro_torque = enabled != 0;
        true
    })
}

#[no_mangle]
pub extern "C" fn uses_gyro_torque(id: usize) -> i32 {
    WORLD.with_borrow(|world| world.body(id).map_or(-1, |b| i32::from(b.use_gyro_torque)))
}

#[no_mangle]
pub extern "C" fn spring(a: usize, b: usize, length: f64, k: f64, d: f64) -> bool {
    WORLD.with_borrow_mut(|w| w.add_spring(a, b, length, k, d).is_ok())
}

#[no_mangle]
pub extern "C" fn distance(a: usize, b: usize, length: f64, kind: u32) -> bool {
    let mode = match kind {
        0 => Mode::Rod,
        1 => Mode::MaxDistance,
        2 => Mode::MinDistance,
        _ => return false,
    };
    WORLD.with_borrow_mut(|w| {
        if a == b
            || w.body(a).is_none()
            || w.body(b).is_none()
            || !length.is_finite()
            || length <= 0.0
        {
            return false;
        }
        w.joints.push(Joint::Distance { a, b, length, mode });
        true
    })
}

#[no_mangle]
pub extern "C" fn guide(body: usize, x: f64, y: f64, z: f64) -> bool {
    let axis = Vec3::new(x, y, z);
    WORLD.with_borrow_mut(|w| {
        let Some(b) = w.body(body) else { return false };
        if b.fixed || !axis.norm().is_finite() || axis.norm() == 0.0 {
            return false;
        }
        let origin = b.position;
        w.joints.push(Joint::Guide { body, origin, axis });
        true
    })
}

#[no_mangle]
pub extern "C" fn step(dt: f64) -> bool {
    WORLD.with_borrow_mut(|w| w.step(dt).is_ok())
}

/// Write the cause of the failed step into the text buffer. Returns its length in bytes, or zero without a named cause.
#[no_mangle]
pub extern "C" fn step_failure_text() -> i32 {
    WORLD.with_borrow(|w| {
        w.step_failure()
            .map_or(0, |cause| mesh_io::text(cause.to_string()))
    })
}

#[no_mangle]
pub extern "C" fn sine(
    x: f64,
    amplitude: f64,
    hz: f64,
    phase: f64,
    shift: f64,
    order: usize,
) -> f64 {
    functions::sine(x, amplitude, hz, phase, shift)
        .get(order)
        .copied()
        .unwrap_or(f64::NAN)
}

mod adams;
mod ancf_hexa3813;
mod ancf_hexa3813_9;
mod ancf_shell;
mod ancf_solid;
mod antiroll;
mod any_geometry;
mod archive_model;
mod assembly;
mod assets;
mod axle;
mod basis;
mod beam;
mod benchmark;
mod body_shapes;
mod bounds;
mod brake;
mod bspline;
mod bullet_queries;
mod cam;
mod camera;
mod chassis;
mod checkpoint;
mod checkpoint_block;
mod chrono_archive;
mod chrono_checkpoint;
mod class_factory;
mod cms;
mod collision;
mod collision_info;
mod collision_model;
mod collision_pair;
mod collision_query;
mod collision_shape;
mod composite;
mod connected;
mod constant_jerk;
mod constrained_hht;
mod constraint_rows;
mod contact_material;
mod contact_objects;
mod contact_solver;
mod contactable;
mod continuum;
mod controller;
mod convex_decomposition;
mod conveyor;
mod copter;
mod coupled;
mod coupling;
mod crg_terrain;
mod crm_terrain;
mod cubic_spline;
mod data_path;
mod delaunay;
mod descriptor;
mod direct_complex;
mod display;
mod distribution;
mod double;
mod eigen3;
mod eigen_solver;
mod element_load;
mod emitter;
mod explicit;
mod external_dynamics;
mod fea_contact;
mod fea_extruder;
mod fea_link;
mod fea_lu;
mod fea_node;
mod fea_sections;
mod fea_step;
mod fea_terrain;
mod feeder;
mod ffrf;
mod field_draw;
mod field_frame_system;
mod field_generic;
mod field_heat;
mod field_nodes;
mod field_stress;
mod filters;
mod fluid_parser;
mod fmi2;
mod fmi_external;
mod fmi_output;
mod fmi_units;
mod fsi_interface;
mod function_analysis;
mod function_archive;
mod function_law;
mod function_operator;
mod gauss_rule;
mod generators;
mod geometry;
mod glyphs;
mod granular_terrain;
mod hdf5;
mod hexa;
mod hmmwv;
mod hull;
mod hydraulic;
mod image;
mod independent;
mod industrial_arm;
mod industrial_robot;
mod integral;
mod item_archive;
mod joint_links;
mod joint_trajectory;
mod kirchhoff;
mod line_path;
mod linear;
mod link_direct;
mod link_joint;
mod link_lock;
mod link_lock_law;
mod link_mate;
mod link_motor;
mod link_rsda;
mod link_tsda;
mod links;
mod load_hooks;
mod load_objects;
mod loaders;
mod loads;
mod matrix;
mod matrix_write;
mod mbd_matrix;
mod mbs_parser;
mod mbs_yaml;
mod mesh;
mod motion_profile;
mod multicore_contact;
mod multicore_hooks;
mod multicore_math;
mod multicore_run;
mod multicore_system;
mod multicore_tools;
mod net;
mod newton;
mod node_load;
mod node_loads;
mod numerical_arm;
mod nurbs;
mod nurbs_surface;
mod opensim;
mod output;
mod particle_cloud;
mod particle_factory;
mod path_view;
mod physical_smc;
mod physics_core;
mod plugins;
mod pose_trajectory;
mod position_law;
mod quadrature;
mod quadric;
mod quaternion_rate;
mod rays;
mod readers;
mod reissner;
mod render;
mod rig_parser;
mod robosimian;
mod robosimian_urdf;
mod robot_actuation;
mod robot_shapes;
mod ros;
mod ros_cdr;
mod ros_handlers;
mod ros_message;
mod rotation;
mod rotation_law;
mod rotation_spline;
mod rotutils;
mod rounded;
mod rover;
mod sampling;
mod scalar;
mod scara;
mod scara_model;
mod scm_gpu;
mod sequence;
mod setpoint;
mod solids;
mod soup;
mod sparse_archive;
mod sparsity;
mod sph;
mod sph_boundary;
mod sph_cfd;
mod sph_check;
mod sph_crm;
mod sph_dynamics;
mod sph_fea;
mod sph_gpu;
mod sph_isph;
mod sph_logging;
mod sph_markers;
mod sph_output;
mod sph_problem;
mod sph_run;
mod sph_run_fea;
mod sph_shifting;
mod sph_view;
mod spherical_arm;
mod spline_function;
mod spring;
mod squad;
mod state;
mod step;
mod step_body;
mod step_timers;
mod synchrono;
mod synchrono_manager;
mod tdpf;
mod tdpf_view;
mod tensor;
mod terrain;
mod tetra10_corot;
mod triangle;
mod turtlebot;
mod user_system;
mod vehicle_core;
mod vehicle_cosim;
mod vehicle_cosim_granular;
mod vehicle_cosim_node;
mod vehicle_cosim_rig;
mod vehicle_cosim_rover;
mod vehicle_cosim_terrain;
mod vehicle_cosim_tracked;
mod vehicle_cosim_wheeled;
mod vehicle_parser;
mod vehicle_record;
mod visual_material;
mod visual_shape;
mod visual_system;
pub(crate) use mesh::projection_limit;
mod admm_warm;
mod asset_archive;
mod asset_shape;
mod color;
mod force_functors;
mod gps_utils;
mod math_utils;
mod mesh_io;
mod modal_eigen;
mod models;
mod nonlinear;
mod peridynamics;
mod planar;
mod plasticity;
mod points;
mod polar;
mod powertrain;
mod precice;
mod projected;
mod semi;
mod shell;
mod shell_bst;
mod thermal;
mod three;
mod torque_functors;
mod vector;

#[no_mangle]
pub extern "C" fn colormap(id: usize, x: f64) -> u32 {
    crate::color::Colormap::ALL
        .get(id)
        .map_or(0, |m| m.sample(x).rgb24())
}

#[no_mangle]
pub extern "C" fn add_box(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    lx: f64,
    ly: f64,
    lz: f64,
) -> i32 {
    let Ok(mut b) = Body::cuboid(mass, Vec3::new(x, y, z), Vec3::new(lx, ly, lz)) else {
        return -1;
    };
    b.fixed = fixed;
    WORLD.with_borrow_mut(|w| w.add_body(b) as i32)
}

#[no_mangle]
pub extern "C" fn add_capsule(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    radius: f64,
    height: f64,
) -> i32 {
    let Ok(mut body) = Body::capsule(mass, Vec3::new(x, y, z), radius, height) else {
        return -1;
    };
    body.fixed = fixed;
    WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
}

/// A flat-ended cylinder, centered at the body origin and aligned with local Z.
#[no_mangle]
pub extern "C" fn add_cylinder(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    radius: f64,
    height: f64,
) -> i32 {
    let Ok(mut body) = Body::cylinder(mass, Vec3::new(x, y, z), radius, height) else {
        return -1;
    };
    body.fixed = fixed;
    WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
}

/// Body-local vertex positions followed by zero-based triangle indices in DATA.
/// Arbitrary open surfaces require independent principal moments of inertia.
#[no_mangle]
pub extern "C" fn add_mesh_body(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    ix: f64,
    iy: f64,
    iz: f64,
    nv: usize,
    nt: usize,
) -> i32 {
    add_mesh_body_with_sweep(mass, x, y, z, fixed, ix, iy, iz, nv, nt, 0.)
}

/// The sweep radius applies to contacts with spheres, boxes, capsules, cylinders and other triangle meshes.
/// Keep the original entry point for clients that supply no radius.
#[no_mangle]
pub extern "C" fn add_mesh_body_with_sweep(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    ix: f64,
    iy: f64,
    iz: f64,
    nv: usize,
    nt: usize,
    sweep_radius: f64,
) -> i32 {
    let Ok(mut body) = Body::new(mass, Vec3::new(x, y, z)) else {
        return -1;
    };
    body.inertia = Vec3::new(ix, iy, iz);
    install_mesh_body(body, fixed, nv, nt, sweep_radius)
}

/// The local mesh axes define the reference frame, centered at the COM.
/// Off-diagonal entries use the ChBody::SetInertiaXY sign convention.
#[no_mangle]
pub extern "C" fn add_mesh_body_tensor(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: u32,
    ix: f64,
    iy: f64,
    iz: f64,
    nv: usize,
    nt: usize,
    sweep_radius: f64,
    xy: f64,
    xz: f64,
    yz: f64,
) -> i32 {
    let reference = crate::math::Frame {
        position: Vec3::new(x, y, z),
        ..crate::math::Frame::IDENTITY
    };
    let Ok(body) = Body::from_local_inertia(
        mass,
        reference,
        Vec3::new(ix, iy, iz),
        Vec3::new(xy, xz, yz),
    ) else {
        return -1;
    };
    if fixed > 1 {
        return -1;
    }
    install_mesh_body(body, fixed != 0, nv, nt, sweep_radius)
}

/// A body with a full tensor and a primitive shape in its reference axes, centred at the COM: 0 none, 1 sphere (radius
/// a), 2 box (sides a, b, c), 3 capsule and 4 cylinder (radius a, height b). Unused sizes are 0.
#[no_mangle]
pub extern "C" fn add_body_tensor(
    mass: f64,
    x: f64,
    y: f64,
    z: f64,
    fixed: u32,
    shape: u32,
    a: f64,
    b: f64,
    c: f64,
    ix: f64,
    iy: f64,
    iz: f64,
    xy: f64,
    xz: f64,
    yz: f64,
) -> i32 {
    let build = || {
        let p = Vec3::new(x, y, z);
        let unused: &[f64] = match shape {
            0 => &[a, b, c],
            1 => &[b, c],
            2 => &[],
            _ => &[c],
        };
        if fixed > 1
            || unused.iter().any(|&v| v != 0.)
            || (shape == 1 && a.partial_cmp(&0.)?.is_le())
        {
            return None;
        }
        let shaped = match shape {
            0 | 1 => Body::new(mass, p),
            2 => Body::cuboid(mass, p, Vec3::new(a, b, c)),
            3 => Body::capsule(mass, p, a, b),
            4 => Body::cylinder(mass, p, a, b),
            _ => return None,
        }
        .ok()?;
        let reference = crate::math::Frame::new(p, crate::math::Quat::IDENTITY);
        let mut body = Body::from_local_inertia(
            mass,
            reference,
            Vec3::new(ix, iy, iz),
            Vec3::new(xy, xz, yz),
        )
        .ok()?;
        body.fixed = fixed != 0;
        body.radius = if shape == 1 { a } else { 0. };
        body.cuboid = shaped.cuboid;
        body.capsule = shaped.capsule;
        body.cylinder = shaped.cylinder;
        body.mesh_box_margin = shaped.mesh_box_margin;
        body.mesh_cylinder_margin = shaped.mesh_cylinder_margin;
        body.validate().ok()?;
        Some(body)
    };
    build().map_or(-1, |body| {
        WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
    })
}

/// Write ChBody::GetInertia and GetInvInertia (3 x 3) and ComputeQInertia (4 x 4), row by row: 34 values, or none for
/// an unknown body.
#[no_mangle]
pub extern "C" fn body_inertia_tensors(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(body) = world.body(id) else { return 0 };
        geometry::DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend(body.inertia_tensor().as_flattened());
            out.extend(body.inverse_inertia_tensor().as_flattened());
            out.extend(body.quaternion_inertia().as_flattened());
            out.len()
        })
    })
}

/// ChBody::ForceToRest.
#[no_mangle]
pub extern "C" fn body_force_to_rest(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.body_mut(id).map(Body::force_to_rest).is_some())
}

fn install_mesh_body(mut body: Body, fixed: bool, nv: usize, nt: usize, sweep_radius: f64) -> i32 {
    let Some(mesh) = read_collision_mesh(nv, nt) else {
        return -1;
    };
    body.mesh = Some(mesh);
    body.mesh_sweep_radius = sweep_radius;
    body.fixed = fixed;
    if body.validate().is_err() {
        return -1;
    }
    WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
}

fn read_collision_mesh(nv: usize, nt: usize) -> Option<CollisionMesh> {
    geometry::DATA.with_borrow(|values| {
        let mut data = values.as_slice();
        let surface = geometry::read_surface(&mut data, nv, nt, CollisionMesh::MAX_ELEMENTS)?;
        if !data.is_empty() {
            return None;
        }
        CollisionMesh::new(surface)
    })
}

/// Query an indexed surface without creating a body. Each DATA output row
/// contains two face IDs, both local witnesses, the normal and signed depth.
#[no_mangle]
pub extern "C" fn mesh_self_contacts(nv: usize, nt: usize, sweep_radius: f64) -> i32 {
    let Some(hits) = read_collision_mesh(nv, nt).and_then(|mesh| mesh.self_contacts(sweep_radius))
    else {
        return -1;
    };
    let Some(size) = hits
        .len()
        .checked_mul(12)
        .and_then(|n| i32::try_from(n).ok())
    else {
        return -1;
    };
    geometry::DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(size as usize).is_err() {
            return -1;
        }
        for ([i, j], hit) in hits {
            data.extend([i as f64, j as f64]);
            for p in [hit.point_a, hit.point_b, hit.normal] {
                data.extend([p.x, p.y, p.z]);
            }
            data.push(hit.depth);
        }
        size
    })
}

mod dem;
mod dem_units;
mod dem_view;
mod driveline;
mod drivers;
mod driving;
mod exchange;
mod model_cars;
mod profiler;
mod scm;
mod sensor_kdtree;
mod sensor_manager;
mod sensors;
mod shaft_couplings;
mod shaft_powertrain;
mod shafts;
mod slew;
mod steering;
mod subsystem;
mod suspension;
mod suspension_rig;
mod timer;
mod tire_fea;
mod track_ancf;
mod track_contact;
mod track_parts;
mod tracked_sync;
mod trucks;
mod urdf;
mod validation;
mod variables;
mod vehicle_models;
mod wheel;
mod wheel_rig;
mod wheeled;
mod wheeled_sync;
mod yaml_parser;

#[no_mangle]
pub extern "C" fn set_mesh_contact_mode(mode: u32) -> bool {
    let mode = match mode {
        0 => MeshContactMode::Auto,
        1 => MeshContactMode::Patch,
        2 => MeshContactMode::PerTriangle,
        3 => MeshContactMode::Scalar,
        _ => return false,
    };
    WORLD.with_borrow_mut(|world| world.mesh_contact_mode = mode);
    true
}

#[no_mangle]
pub extern "C" fn mesh_contact_mode() -> u32 {
    WORLD.with_borrow(|world| match world.mesh_contact_mode {
        MeshContactMode::Auto => 0,
        MeshContactMode::Patch => 1,
        MeshContactMode::PerTriangle => 2,
        MeshContactMode::Scalar => 3,
    })
}

#[no_mangle]
pub extern "C" fn set_apgd_settings(max_iterations: usize, tolerance: f64) -> bool {
    WORLD.with_borrow_mut(|world| {
        world.set_apgd_settings(crate::solver::Apgd {
            max_iterations,
            tolerance,
            warm_start: false,
        })
    })
}

fn sweep_settings<const SEQUENTIAL: bool>(
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> crate::solver::ProjectedSweep<SEQUENTIAL> {
    crate::solver::ProjectedSweep {
        max_iterations,
        omega,
        sharpness,
        tolerance,
        warm_start: false,
    }
}

#[no_mangle]
pub extern "C" fn set_jacobi_settings(
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> bool {
    let settings = sweep_settings(max_iterations, omega, sharpness, tolerance);
    WORLD.with_borrow_mut(|world| world.set_jacobi_settings(settings))
}

#[no_mangle]
pub extern "C" fn set_chrono_psor_settings(
    max_iterations: usize,
    omega: f64,
    sharpness: f64,
    tolerance: f64,
) -> bool {
    let settings = sweep_settings(max_iterations, omega, sharpness, tolerance);
    WORLD.with_borrow_mut(|world| world.set_chrono_psor_settings(settings))
}

#[no_mangle]
pub extern "C" fn set_chrono_psor_solver() {
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::ChronoPsor);
}

#[no_mangle]
pub extern "C" fn set_pjacobi_solver() {
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::PJacobi);
}

#[no_mangle]
pub extern "C" fn set_apgd_solver() {
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::Apgd);
}

#[no_mangle]
pub extern "C" fn set_bb_contact_solver() {
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::BarzilaiBorweinContact);
}

/// ChSolverBB as Chrono Vehicle sets it up (`Solver::ChronoBb`).
#[no_mangle]
pub extern "C" fn set_chrono_bb_solver() {
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::ChronoBb);
}

/// Select a bilateral joint solver by its system_joint_solver code.
#[no_mangle]
pub extern "C" fn set_krylov_solver(code: u32) -> bool {
    use crate::linear::IterativeLsMethod;
    let method = match code {
        7 => IterativeLsMethod::Gmres,
        8 => IterativeLsMethod::Bicgstab,
        9 => IterativeLsMethod::Minres,
        _ => return false,
    };
    WORLD.with_borrow_mut(|s| s.joint_solver = crate::joints::Solver::Krylov(method));
    true
}

/// `ChSystem::GetSolver` as the code of `joints::Solver`: 0 Psor, 1 BarzilaiBorwein, 2 BarzilaiBorweinContact,
/// 3 PJacobi, 4 ChronoPsor (ChSolverPSOR, the default of a ChSystemNSC), 5 Apgd, 6 ChronoBb,
/// 7 GMRES, 8 BiCGSTAB, 9 MINRES.
#[no_mangle]
pub extern "C" fn system_joint_solver() -> u32 {
    WORLD.with_borrow(|world| joint_solver_code(world.joint_solver))
}

// The code of [system_joint_solver].
fn joint_solver_code(solver: crate::joints::Solver) -> u32 {
    use crate::joints::Solver;
    match solver {
        Solver::Psor => 0,
        Solver::BarzilaiBorwein => 1,
        Solver::BarzilaiBorweinContact => 2,
        Solver::PJacobi => 3,
        Solver::ChronoPsor => 4,
        Solver::Apgd => 5,
        Solver::ChronoBb => 6,
        Solver::Krylov(crate::linear::IterativeLsMethod::Gmres) => 7,
        Solver::Krylov(crate::linear::IterativeLsMethod::Bicgstab) => 8,
        Solver::Krylov(crate::linear::IterativeLsMethod::Minres) => 9,
    }
}

#[no_mangle]
pub extern "C" fn set_solver(bb: bool) {
    use crate::joints::Solver;
    WORLD.with_borrow_mut(|s| {
        s.joint_solver = if bb {
            Solver::BarzilaiBorwein
        } else {
            Solver::Psor
        }
    });
}

#[no_mangle]
pub extern "C" fn orientation(id: usize, w: f64, x: f64, y: f64, z: f64) -> bool {
    let q = crate::math::Quat::new(w, x, y, z);
    if !q.norm().is_finite() || q.norm() < f64::MIN_POSITIVE {
        return false;
    }
    WORLD.with_borrow_mut(|s| {
        let Some(b) = s.body_mut(id) else {
            return false;
        };
        b.orientation = q.normalized();
        true
    })
}
