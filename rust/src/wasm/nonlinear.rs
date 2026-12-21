//! One nonlinear spring or spatial network per Wasm instance. DATA is a temporary
//! buffer for construction, initial conditions, applied loads and state reads.
use super::{
    constrained_hht::{append_report, parse_policy, write_convergence},
    geometry::DATA,
    mesh::{bar_values, MESH},
};
use crate::{
    fea::Mesh,
    linear::LinearError,
    math::Vec3,
    nonlinear::{Network, Options, Spring, StepControl, StepPolicy, StepReport},
    plasticity::YieldLaw,
    tetra::Rayleigh,
};
use std::cell::RefCell;

thread_local! {
    static NETWORK: RefCell<Option<Network>> = const { RefCell::new(None) };
}

fn error_code(error: LinearError) -> i32 {
    match error {
        LinearError::InvalidInput | LinearError::InvalidEntry => -1,
        LinearError::NoConvergence => -2,
        _ => -3,
    }
}

fn index(value: f64, n: usize) -> Result<usize, LinearError> {
    if (0.0..n as f64).contains(&value) && value.fract() == 0. {
        Ok(value as usize)
    } else {
        Err(LinearError::InvalidEntry)
    }
}

/// Read n masses followed by ns rows of [a, b, stiffness, cubic, damping].
/// A second endpoint of -1 attaches a spring to the stationary ground.
#[no_mangle]
pub extern "C" fn network_new(
    n: usize,
    ns: usize,
    hht_alpha: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    if !(1..=256).contains(&n) || ns > 4096 || !(1..=100).contains(&max_iterations) {
        return -1;
    }
    let options = Options {
        hht_alpha,
        tolerance,
        max_iterations,
    };
    let result = DATA.with_borrow(|data| {
        if data.len() != n + 5 * ns || !data.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let (masses, rows) = data.split_at(n);
        let mut springs = Vec::with_capacity(ns);
        for row in rows.as_chunks::<5>().0 {
            springs.push(Spring {
                a: index(row[0], n)?,
                b: if row[1] == -1. {
                    None
                } else {
                    Some(index(row[1], n)?)
                },
                stiffness: row[2],
                cubic: row[3],
                damping: row[4],
            });
        }
        Network::new(masses.to_vec(), springs, options)
    });
    install(result)
}

fn install(result: Result<Network, LinearError>) -> i32 {
    match result {
        Ok(model) => {
            NETWORK.with(|slot| slot.replace(Some(model)));
            1
        }
        Err(error) => error_code(error),
    }
}

enum MeshKind {
    Truss,
    Spatial,
    Damped,
    Plastic,
    Materials,
}

/// Use the current mesh as the truss definition. Network vectors contain
/// XYZ components for free nodes in insertion order.
#[no_mangle]
pub extern "C" fn network_truss(hht_alpha: f64, tolerance: f64, max_iterations: usize) -> i32 {
    start_mesh(hht_alpha, tolerance, max_iterations, MeshKind::Truss)
}

/// Accept tetrahedral solids and bars together, using the same free-node order.
#[no_mangle]
pub extern "C" fn network_spatial(hht_alpha: f64, tolerance: f64, max_iterations: usize) -> i32 {
    start_mesh(hht_alpha, tolerance, max_iterations, MeshKind::Spatial)
}

/// Read one Rayleigh [alpha, beta] pair per solid, in mesh insertion order.
#[no_mangle]
pub extern "C" fn network_spatial_damped(
    hht_alpha: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    start_mesh(hht_alpha, tolerance, max_iterations, MeshKind::Damped)
}

/// Read [alpha, beta, elastic_yield] for each solid. A zero yield limit
/// selects a purely elastic solid alongside any plastic solids in the mesh.
#[no_mangle]
pub extern "C" fn network_spatial_plastic(
    hht_alpha: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    start_mesh(hht_alpha, tolerance, max_iterations, MeshKind::Plastic)
}

/// Per-solid rows contain Rayleigh alpha and beta, von Mises yield strain,
/// then Drucker–Prager intercept, slope and dilatancy. Zero yield parameters
/// select an elastic solid independently of its damping.
#[no_mangle]
pub extern "C" fn network_spatial_materials(
    hht_alpha: f64,
    tolerance: f64,
    max_iterations: usize,
) -> i32 {
    start_mesh(hht_alpha, tolerance, max_iterations, MeshKind::Materials)
}

fn material_mesh(mesh: &Mesh, options: Options, width: usize) -> Result<Network, LinearError> {
    DATA.with_borrow(|data| {
        if data.len() != width * mesh.solids.len() || data.iter().any(|v| !v.is_finite() || *v < 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let mut damping = Vec::with_capacity(mesh.solids.len());
        let mut laws = Vec::with_capacity(mesh.solids.len());
        for row in data.chunks_exact(width) {
            damping.push(Rayleigh {
                alpha: row[0],
                beta: row[1],
            });
            laws.push(match &row[2..] {
                [] | [0.] | [0., 0., 0., 0.] => None,
                [limit] | [limit, 0., 0., 0.] => Some(YieldLaw::VonMises(*limit)),
                [0., intercept, alpha, dilatancy] => Some(YieldLaw::DruckerPrager {
                    intercept: *intercept,
                    alpha: *alpha,
                    dilatancy: *dilatancy,
                }),
                _ => return Err(LinearError::InvalidInput),
            });
        }
        Network::from_material_mesh(mesh, options, &damping, &laws)
    })
}

fn start_mesh(hht_alpha: f64, tolerance: f64, max_iterations: usize, kind: MeshKind) -> i32 {
    if !(1..=100).contains(&max_iterations) {
        return -1;
    }
    let options = Options {
        hht_alpha,
        tolerance,
        max_iterations,
    };
    let result = MESH.with_borrow(|mesh| {
        if mesh.nodes.len() > 4096
            || mesh.bars.len() + mesh.solids.len() > 4096
            || (matches!(kind, MeshKind::Truss) && !mesh.solids.is_empty())
            || !(1..=85).contains(&mesh.nodes.iter().filter(|node| !node.fixed).count())
        {
            return Err(LinearError::InvalidInput);
        }
        match kind {
            MeshKind::Truss => Network::from_truss(mesh, options),
            MeshKind::Spatial => Network::from_mesh(mesh, options),
            MeshKind::Damped => material_mesh(mesh, options, 2),
            MeshKind::Plastic => material_mesh(mesh, options, 3),
            MeshKind::Materials => material_mesh(mesh, options, 6),
        }
    });
    install(result)
}

/// Write the same six bar quantities as mesh_read_bar at the accepted state.
#[no_mangle]
pub extern "C" fn network_bar(i: usize) -> i32 {
    NETWORK.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        match model.truss_bar(i) {
            Ok(bar) => DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend(bar_values(bar));
                out.len() as i32
            }),
            Err(error) => error_code(error),
        }
    })
}

#[no_mangle]
pub extern "C" fn mesh_set_tetra_damping(i: usize, alpha: f64, beta: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_tetra_damping(i, Rayleigh { alpha, beta }).is_ok())
}

fn write_forces(forces: [Vec3; 4]) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        append_forces(out, forces);
        out.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn mesh_tetra_damping_forces(i: usize) -> i32 {
    MESH.with_borrow(|m| m.tetra_damping_forces(i).map_or(-1, write_forces))
}

fn write_solid(solid: crate::tetra::Corotated) -> i32 {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(solid.strain);
        out.extend(solid.stress);
        append_forces(out, solid.forces);
        out.len() as i32
    })
}

/// Write the live mesh response in the same layout as network_solid.
#[no_mangle]
pub extern "C" fn mesh_tetra_corotated(i: usize) -> i32 {
    MESH.with_borrow(|m| m.tetra_corotated(i).map_or(-1, write_solid))
}

/// Write corotated strain and stress, then four world-space forces in
/// tetrahedron node order. Each force occupies three consecutive XYZ slots.
#[no_mangle]
pub extern "C" fn network_solid(i: usize) -> i32 {
    NETWORK.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        match model.solid_state(i) {
            Ok(solid) => write_solid(solid),
            Err(error) => error_code(error),
        }
    })
}

/// Read a solid's committed history in the standalone plastic_state layout.
#[no_mangle]
pub extern "C" fn network_plastic_state(i: usize) -> i32 {
    NETWORK.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        model
            .solid_plastic_state(i)
            .map_or_else(error_code, super::plasticity::output)
    })
}

fn append_forces(out: &mut Vec<f64>, forces: [Vec3; 4]) {
    for f in forces {
        out.extend([f.x, f.y, f.z]);
    }
}

/// Write the four world-space damping forces in tetrahedron node order.
#[no_mangle]
pub extern "C" fn network_damping(i: usize) -> i32 {
    NETWORK.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        match model.solid_damping_forces(i) {
            Ok(forces) => write_forces(forces),
            Err(error) => error_code(error),
        }
    })
}

fn update(
    vectors: usize,
    apply: impl FnOnce(&mut Network, &[f64]) -> Result<(), LinearError>,
) -> i32 {
    NETWORK.with_borrow_mut(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        DATA.with_borrow(|data| {
            if data.len() != vectors * model.state().displacement.len()
                || !data.iter().all(|v| v.is_finite())
            {
                return -1;
            }
            apply(model, data).map_or_else(error_code, |()| 1)
        })
    })
}

/// Read three consecutive vectors: displacement, velocity and external load.
#[no_mangle]
pub extern "C" fn network_initialize() -> i32 {
    update(3, |model, data| {
        let n = data.len() / 3;
        let (x, rest) = data.split_at(n);
        let (v, load) = rest.split_at(n);
        model.initialize(x, v, load)
    })
}

#[no_mangle]
pub extern "C" fn network_step(dt: f64) -> i32 {
    update(1, |model, load| model.step(dt, load))
}

/// Write time, iteration count and residual, then the three kinematic vectors.
#[no_mangle]
pub extern "C" fn network_state() -> i32 {
    NETWORK.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let state = model.state();
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([state.time, state.iterations as f64, state.residual]);
            out.extend_from_slice(&state.displacement);
            out.extend_from_slice(&state.velocity);
            out.extend_from_slice(&state.acceleration);
            out.len() as i32
        })
    })
}

/// Return the number of accepted substeps, or a negative error code.
#[no_mangle]
pub extern "C" fn network_ramp(dt: f64, max_halvings: usize) -> i32 {
    let mut count = 0;
    let result = update(1, |model, load| {
        count = model.step_ramp(dt, load, max_halvings)?;
        Ok(())
    });
    if result < 0 {
        result
    } else {
        count as i32
    }
}

/// Read one load vector and return reusable control state and step diagnostics.
#[no_mangle]
pub extern "C" fn network_controlled(
    dt: f64,
    step_size: f64,
    successful_steps: u32,
    min_step: f64,
    relative_tolerance: f64,
    max_attempts: usize,
) -> i32 {
    run_network(
        dt,
        StepControl {
            step_size,
            successful_steps,
            min_step,
            relative_tolerance,
            max_attempts,
        },
        None,
    )
}

#[no_mangle]
pub extern "C" fn network_controlled_policy(
    dt: f64,
    step_size: f64,
    successful_steps: u32,
    min_step: f64,
    relative_tolerance: f64,
    max_attempts: usize,
    enabled: u32,
    accept_terminated: u32,
    max_success_iterations: usize,
    required_successful_steps: u32,
    increase_factor: f64,
    decrease_factor: f64,
) -> i32 {
    let Some(policy) = parse_policy(
        enabled,
        accept_terminated,
        max_success_iterations,
        required_successful_steps,
        increase_factor,
        decrease_factor,
    ) else {
        return -1;
    };
    run_network(
        dt,
        StepControl {
            step_size,
            successful_steps,
            min_step,
            relative_tolerance,
            max_attempts,
        },
        Some(policy),
    )
}

fn run_network(dt: f64, mut control: StepControl, policy: Option<StepPolicy>) -> i32 {
    let mut report = StepReport::default();
    let result = update(1, |network, load| {
        report = match policy {
            Some(p) => network.step_with_policy(dt, load, &mut control, p)?,
            None => network.step_controlled(dt, load, &mut control)?,
        };
        Ok(())
    });
    if result < 0 {
        return result;
    }
    DATA.with_borrow_mut(|data| {
        append_report(data, control, report, policy.is_some());
        data.len() as i32
    })
}

#[no_mangle]
pub extern "C" fn network_convergence(format: u32) -> usize {
    NETWORK.with_borrow(|network| {
        write_convergence(network.as_ref().and_then(|n| n.state().convergence), format)
    })
}
