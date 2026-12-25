mod ancf;
mod cosserat;
pub(super) mod euler;
mod iga;
mod parts;
mod timoshenko;
use super::geometry::DATA;
use crate::{
    beam::{self, Beam, Displacement, Node, Reaction, Section},
    cms::Component,
    math::Vec3,
    modal::{self, Mode},
    newmark::Newmark,
    solid_modes::{self, Element},
};
use std::cell::RefCell;

#[derive(Default)]
struct Frame {
    nodes: Vec<Node>,
    beams: Vec<Beam>,
    sections: Vec<Section>,
    solution: Vec<Displacement>,
    reactions: Vec<Reaction>,
    elements: Vec<Element>,
    quadratic: Vec<crate::tetra10::Element>,
    stiffness: Vec<f64>,
    mass: Vec<f64>,
    modes: Vec<Mode>,
    motion: Option<Motion>,
    lumped: bool,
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
        f.reactions.clear();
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
        f.reactions.clear();
        f.sections.push(Section::default());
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

/// Set the section placement of the last added beam for static or lumped-mass analysis.
#[no_mangle]
pub extern "C" fn frame_section(cy: f64, cz: f64, sy: f64, sz: f64, rotation: f64) -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(section) = f.sections.last_mut() else {
            return false;
        };
        if ![cy, cz, sy, sz, rotation].into_iter().all(f64::is_finite) {
            return false;
        }
        *section = Section {
            centroid: [cy, cz],
            shear_center: [sy, sz],
            rotation,
        };
        f.solution.clear();
        f.reactions.clear();
        true
    })
}

#[no_mangle]
pub extern "C" fn frame_solve() -> bool {
    solve(false)
}

#[no_mangle]
pub extern "C" fn frame_solve_sections() -> bool {
    solve(true)
}

fn solve(reactions: bool) -> bool {
    FRAME.with_borrow_mut(|f| {
        if reactions || f.sections.iter().any(|s| *s != Section::default()) {
            let Ok(result) = beam::solve_sections(&f.nodes, &f.beams, &f.sections) else {
                return false;
            };
            f.solution = result.displacements;
            f.reactions = result.reactions;
        } else {
            let Ok(solution) = beam::solve(&f.nodes, &f.beams) else {
                return false;
            };
            f.solution = solution;
            f.reactions.clear();
        }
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

#[no_mangle]
pub extern "C" fn frame_reaction(id: usize, i: usize) -> f64 {
    FRAME.with_borrow(|f| {
        let Some(d) = f.reactions.get(id) else {
            return f64::NAN;
        };
        let (p, r) = (d.force, d.torque);
        [p.x, p.y, p.z, r.x, r.y, r.z]
            .get(i)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

struct Motion {
    integrator: Newmark,
    basis: Option<Component>,
    beta: f64,
}

// Reuse the aligned output buffer for the next call's numeric input. At
// most three vectors are needed (initial displacement, velocity and load).
#[no_mangle]
pub extern "C" fn motion_input(len: usize) -> *mut f64 {
    if len > 3 * crate::dense::MAX_DOF
        && len > 8 * FRAME.with_borrow(|f| f.beams.len())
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
            if f.quadratic.is_empty() {
                solid_modes::assemble(&positions, &fixed, &f.elements).ok()
            } else if f.elements.is_empty() {
                crate::tetra10::assemble(&positions, &fixed, &f.quadratic).ok()
            } else {
                None
            }
        } else {
            DATA.with_borrow(|data| {
                if data.len() != 2 * f.beams.len()
                    || f.sections.iter().any(|s| *s != Section::default())
                {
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

fn section_mass(
    &[mu, polar, my, mz, custom, jyy, jzz, jyz, artificial, quadratic]: &[f64; 10],
) -> Option<beam::SectionMass> {
    Some(beam::SectionMass {
        mass_per_length: mu,
        polar_inertia_per_length: polar,
        mass_center: [my, mz],
        transverse_inertia_per_length: match custom {
            0. => None,
            1. => Some([jyy, jzz, jyz]),
            _ => return None,
        },
        artificial_inertia: artificial,
        quadratic_terms: match quadratic {
            0. => false,
            1. => true,
            _ => return None,
        },
    })
}

fn write_wrench(data: &mut Vec<f64>, r: Reaction) {
    let (f, t) = (r.force, r.torque);
    data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
}

fn write_inertia(data: &mut Vec<f64>, r: beam::SectionInertia) {
    write_wrench(data, r.quadratic);
    write_wrench(data, r.total);
    for matrix in [r.mass, r.damping, r.stiffness] {
        data.extend(matrix.into_iter().flatten());
    }
}

/// Section mass in DATA (10 values: mass per length, polar moment, center (Y, Z), 1 with transverse moments, those
/// three, artificial inertia, 1 with quadratic terms), then `argument`. `op` 0: the polar moment about the nodal line,
/// then the principal moments and their angle of a Rayleigh section. 1 sets the principal moments and the angle, 2 the
/// polar moment about the nodal line: both return the 10 values of the new mass.
#[no_mangle]
pub extern "C" fn beam_section_mass_op(op: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((mut m, argument)) = data
            .split_first_chunk::<10>()
            .and_then(|(p, rest)| Some((section_mass(p)?, rest)))
        else {
            return 0;
        };
        // The evaluation at rest checks the mass.
        if m.inertia(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO).is_err() {
            return 0;
        }
        let done = match (op, argument) {
            (0, []) => {
                let mut out = vec![m.polar_inertia_about_line()];
                out.extend(m.main_inertias().into_iter().flatten());
                *data = out;
                return data.len();
            }
            (1, &[yy, zz, angle]) => m.set_main_inertias([yy, zz, angle]),
            (2, &[jxx]) => m.set_polar_inertia_about_line(jxx),
            _ => None,
        };
        if done.is_none() {
            return 0;
        }
        let transverse = m.transverse_inertia_per_length;
        data.clear();
        data.extend([m.mass_per_length, m.polar_inertia_per_length]);
        data.extend(m.mass_center);
        data.push(f64::from(u8::from(transverse.is_some())));
        data.extend(transverse.unwrap_or_default());
        data.extend([m.artificial_inertia, f64::from(u8::from(m.quadratic_terms))]);
        data.len()
    })
}

/// Bits of `flags`: 1 gyroscopic damping, 2 inertial stiffness, 4 forward differences.
fn inertia_options(flags: u32) -> beam::InertiaOptions {
    beam::InertiaOptions {
        damping: flags & 1 != 0,
        stiffness: flags & 2 != 0,
        numerical: flags & 4 != 0,
    }
}

#[no_mangle]
pub extern "C" fn beam_section_inertia(flags: u32) -> usize {
    if flags > 7 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((properties, state)) = data.split_first_chunk::<10>() else {
            return 0;
        };
        let Some(m) = section_mass(properties) else {
            return 0;
        };
        let &[wx, wy, wz, ax, ay, az, x, y, z] = state else {
            return 0;
        };
        let Ok(r) = m.inertia_with(
            Vec3::new(wx, wy, wz),
            Vec3::new(ax, ay, az),
            Vec3::new(x, y, z),
            inertia_options(flags),
        ) else {
            return 0;
        };
        data.clear();
        write_inertia(data, r);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn beam_lumped_support(length: f64, gx: f64, gy: f64, gz: f64) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((properties, state)) = data.split_first_chunk::<10>() else {
            return 0;
        };
        let Some(m) = section_mass(properties) else {
            return 0;
        };
        let Some(root) = super::assembly::read_moving_frame(state) else {
            return 0;
        };
        let Ok(r) = m.lumped_support(length, root, Vec3::new(gx, gy, gz)) else {
            return 0;
        };
        data.clear();
        write_wrench(data, r.reaction);
        data.extend([r.power, r.kinetic_energy, r.potential_energy]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn motion_assemble_lumped(count: usize) -> usize {
    FRAME.with_borrow_mut(|f| {
        let matrices = DATA.with_borrow(|data| {
            if data.len() != 10 * f.beams.len() {
                return None;
            }
            let masses = data
                .as_chunks::<10>()
                .0
                .iter()
                .map(section_mass)
                .collect::<Option<Vec<_>>>()?;
            beam::assemble_lumped(&f.nodes, &f.beams, &f.sections, &masses).ok()
        });
        let Some((k, m)) = matrices else { return 0 };
        let n = set_matrices(f, k, m, count);
        if n > 0 {
            f.lumped = true;
        }
        n
    })
}

#[no_mangle]
pub extern "C" fn motion_lumped_reactions() -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(motion) = &f.motion else {
            return false;
        };
        if !f.lumped {
            return false;
        }
        let sim = &motion.integrator;
        let reactions = |u: &[f64], v: &[f64]| {
            beam::lumped_reactions(&f.nodes, &f.beams, &f.sections, u, v, motion.beta)
        };
        let result = match &motion.basis {
            None => reactions(sim.displacement(), sim.velocity()),
            Some(b) => {
                let (Ok(u), Ok(v)) = (b.expand(sim.displacement()), b.expand(sim.velocity()))
                else {
                    return false;
                };
                reactions(&u, &v)
            }
        };
        let Ok(values) = result else { return false };
        f.reactions = values;
        true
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
    f.lumped = false;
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

fn start(
    f: &Frame,
    dt: f64,
    alpha: f64,
    beta: f64,
    count: usize,
    hht_alpha: f64,
    newmark: Option<(f64, f64)>,
) -> Option<Motion> {
    let n = f.mass.len().isqrt();
    if n == 0 {
        return None;
    }
    let basis = if count == 0 {
        None
    } else {
        Some(Component::from_modes(f.modes.get(..count)?, &f.mass).ok()?)
    };
    let (k, m) = match &basis {
        None => (f.stiffness.clone(), f.mass.clone()),
        Some(b) => b.matrices(),
    };
    let mut integrator = match newmark {
        Some((gamma, b)) => Newmark::with_coefficients(k, m, alpha, beta, dt, gamma, b),
        None => Newmark::with_hht(k, m, alpha, beta, dt, hht_alpha),
    }
    .ok()?;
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
        Some(Motion {
            integrator,
            basis,
            beta,
        })
    })
}

#[no_mangle]
pub extern "C" fn motion_start(dt: f64, alpha: f64, beta: f64, count: usize) -> bool {
    motion_start_hht(dt, alpha, beta, count, 0.)
}

/// HHT numerical damping is independent of the Rayleigh damping coefficients.
#[no_mangle]
pub extern "C" fn motion_start_hht(
    dt: f64,
    alpha: f64,
    beta: f64,
    count: usize,
    hht_alpha: f64,
) -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(motion) = start(f, dt, alpha, beta, count, hht_alpha, None) else {
            return false;
        };
        f.motion = Some(motion);
        true
    })
}

#[no_mangle]
pub extern "C" fn motion_start_newmark(
    dt: f64,
    alpha: f64,
    beta: f64,
    count: usize,
    gamma: f64,
    newmark_beta: f64,
) -> bool {
    FRAME.with_borrow_mut(|f| {
        let Some(motion) = start(f, dt, alpha, beta, count, 0., Some((gamma, newmark_beta))) else {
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

#[no_mangle]
pub extern "C" fn motion_tetra10(young: f64, poisson: f64, density: f64) -> bool {
    FRAME.with_borrow_mut(|f| {
        DATA.with_borrow(|data| {
            if data.len() != 10
                || data
                    .iter()
                    .any(|&v| v as usize as f64 != v || v as usize >= f.nodes.len())
            {
                return false;
            }
            f.quadratic.push(crate::tetra10::Element {
                nodes: std::array::from_fn(|i| data[i] as usize),
                young,
                poisson,
                density,
            });
            true
        })
    })
}

fn point_stress(frame: &Frame, id: usize, bary: [f64; 4], dofs: &[f64]) -> Option<[f64; 6]> {
    if dofs.len() != frame.mass.len().isqrt()
        || !dofs.iter().all(|v| v.is_finite())
        || bary.iter().any(|v| !v.is_finite() || *v < 0. || *v > 1.)
        || (bary.iter().sum::<f64>() - 1.).abs() > 1e-12
    {
        return None;
    }
    let mut values = dofs.as_chunks::<3>().0.iter();
    let mut u = Vec::with_capacity(frame.nodes.len());
    for node in &frame.nodes {
        if node.fixed {
            u.push(Vec3::ZERO)
        } else {
            let v = values.next()?;
            u.push(Vec3::new(v[0], v[1], v[2]));
        }
    }
    let position = |i: usize| frame.nodes[i].position;
    if let Some(e) = frame.quadratic.get(id) {
        crate::tetra10::stress(
            &e.nodes.map(position),
            &e.nodes.map(|i| u[i]),
            e.young,
            e.poisson,
            bary,
        )
        .ok()
    } else {
        let e = frame.elements.get(id)?;
        let tetra =
            crate::tetra::Tetra::new(e.nodes.map(position), e.density, e.young, e.poisson).ok()?;
        Some(tetra.stress(e.nodes.map(|i| u[i])))
    }
}

#[no_mangle]
pub extern "C" fn motion_stress(id: usize, a: f64, b: f64, c: f64, d: f64) -> usize {
    FRAME.with_borrow(|frame| {
        DATA.with_borrow_mut(|values| {
            let Some(stress) = point_stress(frame, id, [a, b, c, d], values) else {
                return 0;
            };
            if !stress.iter().all(|s| s.is_finite()) {
                return 0;
            }
            values.clear();
            values.extend(stress);
            values.len()
        })
    })
}
