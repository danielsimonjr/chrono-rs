mod parts;
use super::geometry::DATA;
use crate::{
    beam::{self, Beam, Displacement, Node},
    math::Vec3,
    modal::{self, Mode},
    newmark::Newmark,
    reduction::Reduction,
    solid_modes::{self, Element},
};
use std::cell::RefCell;

#[derive(Default)]
struct Frame {
    nodes: Vec<Node>,
    beams: Vec<Beam>,
    solution: Vec<Displacement>,
    elements: Vec<Element>,
    stiffness: Vec<f64>,
    mass: Vec<f64>,
    modes: Vec<Mode>,
    motion: Option<Motion>,
}

thread_local! {
    static FRAME:RefCell<Frame>=RefCell::new(Frame::default());
}

#[no_mangle]
pub extern "C" fn frame_node(
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    fx: f64,
    fy: f64,
    fz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) {
    FRAME.with_borrow_mut(|f| {
        f.solution.clear();
        f.nodes.push(Node {
            position: Vec3::new(x, y, z),
            fixed,
            force: Vec3::new(fx, fy, fz),
            torque: Vec3::new(tx, ty, tz),
        });
    });
}

#[no_mangle]
pub extern "C" fn frame_beam(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    ea: f64,
    gj: f64,
    eiy: f64,
    eiz: f64,
) {
    FRAME.with_borrow_mut(|f| {
        f.solution.clear();
        f.beams.push(Beam {
            a,
            b,
            up: Vec3::new(x, y, z),
            ea,
            gj,
            eiy,
            eiz,
        });
    });
}

#[no_mangle]
pub extern "C" fn frame_solve() -> bool {
    FRAME.with_borrow_mut(|f| {
        let Ok(solution) = beam::solve(&f.nodes, &f.beams) else {
            return false;
        };
        f.solution = solution;
        true
    })
}

#[no_mangle]
pub extern "C" fn frame_read(id: usize, i: usize) -> f64 {
    FRAME.with_borrow(|f| {
        let Some(d) = f.solution.get(id) else {
            return f64::NAN;
        };
        let (p, r) = (d.translation, d.rotation);
        [p.x, p.y, p.z, r.x, r.y, r.z]
            .get(i)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

struct Motion {
    integrator: Newmark,
    basis: Option<Reduction>,
}

// Reuse the aligned output buffer for the next call's numeric input. At
// most three vectors are needed (initial displacement, velocity and load).
#[no_mangle]
pub extern "C" fn motion_input(len: usize) -> *mut f64 {
    if len > 3 * crate::dense::MAX_DOF
        && len > 2 * FRAME.with_borrow(|f| f.beams.len())
        && len > parts::input_size()
    {
        return std::ptr::null_mut();
    }
    DATA.with_borrow_mut(|values| {
        values.resize(len, 0.);
        values.as_mut_ptr()
    })
}

#[no_mangle]
pub extern "C" fn motion_tetra(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    young: f64,
    poisson: f64,
    density: f64,
) {
    FRAME.with_borrow_mut(|f| {
        f.elements.push(Element {
            nodes: [a, b, c, d],
            young,
            poisson,
            density,
        })
    });
}

#[no_mangle]
pub extern "C" fn motion_assemble(solid: bool, count: usize) -> usize {
    FRAME.with_borrow_mut(|f| {
        let matrices = if solid {
            let positions: Vec<_> = f.nodes.iter().map(|node| node.position).collect();
            let fixed: Vec<_> = f.nodes.iter().map(|node| node.fixed).collect();
            solid_modes::assemble(&positions, &fixed, &f.elements).ok()
        } else {
            DATA.with_borrow(|data| {
                if data.len() != 2 * f.beams.len() {
                    return None;
                }
                let (mass, polar) = data.split_at(f.beams.len());
                beam::assemble(&f.nodes, &f.beams, mass, polar).ok()
            })
        };
        let Some((k, m)) = matrices else { return 0 };
        set_matrices(f, k, m, count)
    })
}

fn set_matrices(f: &mut Frame, k: Vec<f64>, m: Vec<f64>, count: usize) -> usize {
    let n = m.len().isqrt();
    if n == 0 || count > n {
        return 0;
    }
    f.modes = if count == 0 {
        vec![]
    } else {
        let Ok(modes) = modal::modes(&k, &m, count) else {
            return 0;
        };
        modes
    };
    f.motion = None;
    f.stiffness = k;
    f.mass = m;
    DATA.with_borrow_mut(|out| {
        out.clear();
        for mode in &f.modes {
            out.push(mode.frequency);
            out.extend(&mode.shape);
        }
    });
    n
}

#[no_mangle]
pub extern "C" fn motion_harmonic(frequency: f64, alpha: f64, beta: f64) -> usize {
    FRAME.with_borrow(|f| {
        DATA.with_borrow_mut(|out| {
            let Ok(response) =
                crate::harmonic::solve(&f.stiffness, &f.mass, out, frequency, alpha, beta)
            else {
                return 0;
            };
            *out = response.real;
            out.extend(response.imaginary);
            out.len()
        })
    })
}

fn start(f: &Frame, dt: f64, alpha: f64, beta: f64, count: usize) -> Option<Motion> {
    let n = f.mass.len().isqrt();
    if n == 0 {
        return None;
    }
    let basis = if count == 0 {
        None
    } else {
        Some(Reduction::new(f.modes.get(..count)?, &f.mass).ok()?)
    };
    let (k, m) = match &basis {
        None => (f.stiffness.clone(), f.mass.clone()),
        Some(b) => b.matrices(),
    };
    let mut integrator = Newmark::new(k, m, alpha, beta, dt).ok()?;
    DATA.with_borrow(|data| {
        if data.len() != 3 * n {
            return None;
        }
        let (x, rest) = data.split_at(n);
        let (v, load) = rest.split_at(n);
        match &basis {
            None => integrator.initialize(x, v, load).ok()?,
            Some(b) => integrator
                .initialize(
                    &b.project_state(x).ok()?,
                    &b.project_state(v).ok()?,
                    &b.project_load(load).ok()?,
                )
                .ok()?,
        }
        Some(Motion { integrator, basis })
    })
}

#[no_mangle]
pub extern "C" fn motion_start(dt: f64, alpha: f64, beta: f64, count: usize) -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(motion) = start(f, dt, alpha, beta, count) else {
            return false;
        };
        f.motion = Some(motion);
        true
    })
}

#[no_mangle]
pub extern "C" fn motion_step() -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(motion) = &mut f.motion else {
            return false;
        };
        DATA.with_borrow(|load| match &motion.basis {
            None => motion.integrator.step(load).is_ok(),
            Some(b) => b
                .project_load(load)
                .is_ok_and(|p| motion.integrator.step(&p).is_ok()),
        })
    })
}

#[no_mangle]
pub extern "C" fn motion_state() -> usize {
    FRAME.with_borrow(|f| {
        let Some(motion) = &f.motion else { return 0 };
        let sim = &motion.integrator;
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.push(sim.time());
            for v in [sim.displacement(), sim.velocity(), sim.acceleration()] {
                if let Some(b) = &motion.basis {
                    let Ok(full) = b.expand(v) else { return 0 };
                    out.extend(full);
                } else {
                    out.extend(v);
                }
            }
            out.len()
        })
    })
}
