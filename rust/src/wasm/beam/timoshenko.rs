use super::DATA;
use crate::{
    beam::{
        euler::Load,
        timoshenko::{Binding, Damping, Element, Lumping, MassReference, Section},
    },
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix,
};
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Element>> = const {RefCell::new(None)};
}

fn section(values: &[f64; 83]) -> Section {
    let matrix = |offset| {
        Matrix(std::array::from_fn(|i: usize| {
            std::array::from_fn(|j: usize| values[offset + 6 * i + j])
        }))
    };
    Section {
        stiffness: matrix(0),
        mass: matrix(36),
        rotation: values[72],
        centroid: [values[73], values[74]],
        shear_center: [values[75], values[76]],
        damping: Damping {
            coefficients: [values[77], values[78], values[79], values[80]],
            alpha: values[81],
            shear_factor: values[82],
        },
    }
}

fn push_section(data: &mut Vec<f64>, s: &Section) {
    data.extend_from_slice(s.stiffness.0.as_flattened());
    data.extend_from_slice(s.mass.0.as_flattened());
    data.push(s.rotation);
    data.extend(s.centroid);
    data.extend(s.shear_center);
    data.extend(s.damping.coefficients);
    data.extend([s.damping.alpha, s.damping.shear_factor]);
}

/// `GetSectionA` and `GetSectionB` of the installed element: two times
/// the 83 values of the section input; 0 without an element.
#[no_mangle]
pub extern "C" fn tapered_sections() -> usize {
    DATA.with_borrow_mut(|data| {
        ELEMENT.with_borrow(|slot| {
            let Some(element) = slot else {
                return 0;
            };
            data.clear();
            for s in element.sections() {
                push_section(data, s);
            }
            data.len()
        })
    })
}

/// The 83 values of `ChBeamSectionTimoshenkoAdvancedGenericFPM()`.
#[no_mangle]
pub extern "C" fn tapered_section_default() -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        push_section(data, &Section::default());
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn tapered_fpm(length: f64, order: usize) -> usize {
    initialize(length, order, false)
}

#[no_mangle]
pub extern "C" fn tapered_fpm_lumped(length: f64, order: usize) -> usize {
    initialize(length, order, true)
}

fn initialize(length: f64, order: usize, lumped: bool) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some((ends, options)) = data.split_at_checked(166) else {
            return 0;
        };
        let ([a, b], []) = ends.as_chunks::<83>() else {
            return 0;
        };
        let Some(element) = Element::new(length, [section(a), section(b)], order) else {
            return 0;
        };
        let result = match (lumped, options) {
            (false, []) => element.matrices(),
            (true, &[y1, z1, f1, y2, z2, f2]) => element.lumped_matrices([
                Lumping {
                    center: [y1, z1],
                    artificial_inertia: f1,
                },
                Lumping {
                    center: [y2, z2],
                    artificial_inertia: f2,
                },
            ]),
            _ => None,
        };
        let Some(m) = result else {
            return 0;
        };
        data.clear();
        for matrix in [m.stiffness, m.damping, m.mass] {
            data.extend_from_slice(matrix.0.as_flattened());
        }
        ELEMENT.with_borrow_mut(|slot| *slot = Some(element));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn tapered_station(eta: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(element) = slot else { return 0 };
            // Local displacements, then the optional turn of an imposed rotation.
            let Some((&local, turn)) = data.split_first_chunk::<12>() else {
                return 0;
            };
            let turn = match turn {
                [] => None,
                [_, _, _, _] if (rotation(turn).norm() - 1.).abs() <= 1e-10 => Some(rotation(turn)),
                _ => return 0,
            };
            let Some(mut s) = element.station(eta, local) else {
                return 0;
            };
            if let Some(turn) = turn {
                s = s.turned(turn);
            }
            data.clear();
            for matrix in [s.stiffness, s.damping, s.mass] {
                data.extend_from_slice(matrix.0.as_flattened());
            }
            for matrix in [s.shape, s.strain_shape] {
                data.extend_from_slice(matrix.0.as_flattened());
            }
            data.extend(s.displacement);
            data.extend(s.strain);
            data.extend(s.wrench);
            data.len()
        })
    })
}

/// `ComputeNF` at `eta` for the wrench in DATA: the two nodal loads, then the line and the volume Jacobian. `quirks`
/// selects the compiled result.
#[no_mangle]
pub extern "C" fn tapered_point_load(eta: f64, quirks: u32) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(element) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            if data.len() != 6 || quirks > 1 {
                return 0;
            }
            let load = Load {
                force: vector(data),
                torque: vector(&data[3..]),
            };
            let Some(result) = element.point_load(eta, load, quirks == 1) else {
                return 0;
            };
            data.clear();
            for end in result.ends {
                for v in [end.force, end.torque] {
                    data.extend([v.x, v.y, v.z]);
                }
            }
            data.extend([result.jacobian, result.volume_jacobian]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn tapered_mass_reference() -> usize {
    DATA.with_borrow_mut(|data| {
        let &[mu, yy, zz, yz, rotation, qy, qz, y, z] = data.as_slice() else {
            return 0;
        };
        let center = [y, z];
        let properties = MassReference {
            mass_per_length: mu,
            moments: [yy, zz, yz],
            rotation,
            first_moments: [qy, qz],
            center,
        };
        let Some(m) = properties.matrix() else {
            return 0;
        };
        let Some(canonical) = MassReference::recover(m, center) else {
            return 0;
        };
        data.clear();
        data.extend_from_slice(m.0.as_flattened());
        data.extend(canonical.moments);
        data.push(canonical.rotation);
        data.extend(canonical.first_moments);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn tapered_averages() -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(element) = slot else { return 0 };
        let Some(avg) = element.average_stiffness() else {
            return 0;
        };
        let Some(kg) = element.geometric_stiffness() else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(avg.0.as_flattened());
            data.extend_from_slice(kg.0.as_flattened());
            data.len()
        })
    })
}

/// `compiled_average_stiffness` in rows. Bit `i` of `default_ends` marks end `i` as a default section. Returns 36, or 0.
#[no_mangle]
pub extern "C" fn tapered_compiled_average(default_ends: u32) -> usize {
    let average = ELEMENT.with_borrow(|slot| {
        let ends = [default_ends & 1 != 0, default_ends & 2 != 0];
        slot.as_ref()?.compiled_average_stiffness(ends)
    });
    let (Some(average), 0..=3) = (average, default_ends) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend_from_slice(average.0.as_flattened());
        data.len()
    })
}

fn vector(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}
fn rotation(x: &[f64]) -> Quat {
    Quat::new(x[0], x[1], x[2], x[3])
}
fn pose(x: &[f64]) -> Frame {
    Frame {
        position: vector(x),
        rotation: rotation(&x[3..]),
    }
}
fn motion(x: &[f64]) -> MovingFrame {
    MovingFrame {
        frame: pose(x),
        velocity: vector(&x[7..]),
        angular_velocity: vector(&x[10..]),
        acceleration: vector(&x[13..]),
        angular_acceleration: vector(&x[16..]),
    }
}

#[no_mangle]
pub extern "C" fn tapered_response(lumped: usize, corotate: usize) -> usize {
    if lumped > 1 || corotate > 1 {
        return 0;
    }
    ELEMENT.with_borrow(|slot| {
        let Some(element) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            // 66 values, then an imposed rotation and the axes it turns.
            let imposed = match data.get(66..) {
                Some([]) => None,
                Some(q @ [_, _, _, _, _, _, _, _]) => Some((rotation(q), rotation(&q[4..]))),
                _ => return 0,
            };
            let inertia = |i| Lumping {
                center: [data[i], data[i + 1]],
                artificial_inertia: data[i + 2],
            };
            let binding = Binding {
                offsets: [rotation(&data[14..]), rotation(&data[18..])],
                corotate: corotate == 1,
                lumped_mass: lumped == 1,
                inertia: [inertia(60usize), inertia(63)],
            };
            let Some(mut beam) = element.bind([pose(data), pose(&data[7..])], binding) else {
                return 0;
            };
            if !beam.set_imposed_rotation(imposed) {
                return 0;
            }
            let Some(response) = beam.response([motion(&data[22..]), motion(&data[41..])]) else {
                return 0;
            };
            data.clear();
            for q in [beam.reference_rotation(), response.rotation] {
                data.extend([q.w, q.x, q.y, q.z]);
            }
            data.extend(response.displacement);
            data.extend(response.velocity);
            data.extend(response.acceleration);
            for load in response.internal {
                for v in [load.force, load.torque] {
                    data.extend([v.x, v.y, v.z]);
                }
            }
            data.push(response.tension);
            let q = response.imposed_turn;
            data.extend([q.w, q.x, q.y, q.z]);
            data.len()
        })
    })
}
