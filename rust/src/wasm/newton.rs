//! One ChNonlinearSolver iteration per Wasm instance. The host evaluates the functions.
use super::geometry::DATA;
use crate::solver::{NewtonIteration, NewtonRequest, NewtonSettings};
use std::cell::RefCell;

thread_local! {
    static ITERATION: RefCell<Option<NewtonIteration>> = const { RefCell::new(None) };
}

/// Start from the unknowns in the input.
#[no_mangle]
pub extern "C" fn newton_new(
    analytic: bool,
    max_iterations: usize,
    tolerance: f64,
    compiled_quirks: bool,
) -> bool {
    let settings = NewtonSettings {
        max_iterations,
        tolerance,
        compiled_quirks,
    };
    let iteration = DATA.with_borrow(|x| NewtonIteration::new(x, analytic, settings).ok());
    ITERATION.set(iteration);
    ITERATION.with_borrow(Option::is_some)
}

/// Supply the values of the last request in the input. Writes the kind of the next one (0 residuals, 1 Jacobian by rows, 2 done),
/// then its point, or for the end the residual, the iterations, whether it converged, and the unknowns.
#[no_mangle]
pub extern "C" fn newton_advance() -> usize {
    ITERATION.with_borrow_mut(|iteration| {
        DATA.with_borrow_mut(|data| {
            let Some(iteration) = iteration else { return 0 };
            let Ok(request) = iteration.advance(data) else {
                return 0;
            };
            data.clear();
            match request {
                NewtonRequest::Residual(x) => {
                    data.push(0.);
                    data.extend(x);
                }
                NewtonRequest::Jacobian(x) => {
                    data.push(1.);
                    data.extend(x);
                }
                NewtonRequest::Done(r) => {
                    data.extend([2., r.residual, r.iterations as f64, f64::from(r.converged)]);
                    data.extend_from_slice(iteration.unknowns());
                }
            }
            data.len()
        })
    })
}
