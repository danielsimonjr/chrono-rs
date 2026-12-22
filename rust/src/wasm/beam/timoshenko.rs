use super::DATA;
use crate::{
    beam::timoshenko::{Damping, Element, Section},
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

#[no_mangle]
pub extern "C" fn tapered_fpm(length: f64, order: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        let ([a, b], []) = data.as_chunks::<83>() else {
            return 0;
        };
        let Some(element) = Element::new(length, [section(a), section(b)], order) else {
            return 0;
        };
        let Some(m) = element.matrices() else {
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
            let Ok(local) = data.as_slice().try_into() else {
                return 0;
            };
            let Some(s) = element.station(eta, local) else {
                return 0;
            };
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
