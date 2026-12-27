//! `ChSystem::EnableSolverMatrixWrite`, `ChSystem::RemoveRedundantConstraints` and
//! `ChSystem::SetMaterialCompositionStrategy` of the world.
use super::{any_geometry::output, geometry::DATA, multicore_hooks::composition_laws, WORLD};
use crate::physics::MatrixFiles;
use std::sync::Arc;

/// Keep the files of each step: 0 none, 1 those of a system with an iterative solver, 2 those with a direct one. False,
/// with nothing changed, for another number.
#[no_mangle]
pub extern "C" fn system_matrix_write(files: u32) -> bool {
    let files = match files {
        0 => None,
        1 => Some(MatrixFiles::Iterative),
        2 => Some(MatrixFiles::Direct),
        _ => return false,
    };
    WORLD.with_borrow_mut(|w| w.enable_solver_matrix_write(files));
    true
}

/// `ChSystem::IsSolverMatrixWriteEnabled`: the number of [system_matrix_write].
#[no_mangle]
pub extern "C" fn system_matrix_write_enabled() -> u32 {
    WORLD.with_borrow(|w| match w.solver_matrix_write() {
        None => 0,
        Some(MatrixFiles::Iterative) => 1,
        Some(MatrixFiles::Direct) => 2,
    })
}

/// The files of the last step: the text output holds the names and contents one after the other, and DATA the length of
/// each in bytes. Returns the number of lengths, or -1 when the problem of the step is not available.
#[no_mangle]
pub extern "C" fn system_matrix_files() -> i32 {
    WORLD.with_borrow(|w| {
        let Ok(files) = w.solver_matrix_files() else {
            return -1;
        };
        let parts = || files.iter().flat_map(|(name, content)| [name, content]);
        let lengths: Vec<f64> = parts().map(|p| p.len() as f64).collect();
        let count = lengths.len() as i32;
        output(Some(parts().map(String::as_str).collect()));
        DATA.set(lengths);
        count
    })
}

/// `ChSystem::RemoveRedundantConstraints`. The report is the text output. DATA holds the length of the report in bytes, the
/// rank, the rows before and after, and four numbers for each redundant row: its index, the joint, the index in the joint
/// and whether the joint lost it. Returns the count of values, or -1 with nothing changed.
#[no_mangle]
pub extern "C" fn system_remove_redundant(remove_links: bool, tolerance: f64) -> i32 {
    WORLD.with_borrow_mut(|w| {
        let Ok(found) = w.remove_redundant_constraints(remove_links, tolerance) else {
            return -1;
        };
        let counts = [found.report.len(), found.rank, found.before, found.after];
        let mut values: Vec<f64> = counts.iter().map(|&n| n as f64).collect();
        for r in &found.rows {
            values.extend([r.row, r.joint, r.local, usize::from(r.removed)].map(|n| n as f64));
        }
        let count = values.len() as i32;
        output(Some(found.report));
        DATA.set(values);
        count
    })
}

/// `ChSystem::SetMaterialCompositionStrategy` with the codes of `multicore_system_set_composition` in DATA; the default laws
/// for `own` false. False, with the laws unchanged, for another DATA length or code.
#[no_mangle]
pub extern "C" fn system_set_composition(own: bool) -> bool {
    let laws = composition_laws();
    if own && laws.is_none() {
        return false;
    }
    let laws = laws.filter(|_| own).map(|laws| Arc::new(laws) as Arc<_>);
    WORLD.with_borrow_mut(|w| w.set_material_composition_strategy(laws));
    true
}

/// `ChSystem::GetMaterialCompositionStrategy`: what each of the eight laws makes of `a` and `b`, in DATA.
#[no_mangle]
pub extern "C" fn system_combine(a: f32, b: f32) -> usize {
    let values = WORLD.with_borrow(|w| {
        let laws = w.material_composition_strategy();
        [
            laws.combine_friction(a, b),
            laws.combine_cohesion(a, b),
            laws.combine_restitution(a, b),
            laws.combine_damping(a, b),
            laws.combine_compliance(a, b),
            laws.combine_adhesion_multiplier(a, b),
            laws.combine_stiffness_coefficient(a, b),
            laws.combine_damping_coefficient(a, b),
        ]
    });
    DATA.set(values.map(f64::from).to_vec());
    values.len()
}
