//! One descriptor snapshot per Wasm instance.
pub(in crate::wasm) mod direct;
mod distance;
use super::geometry::{index, DATA, INPUT};
use crate::{
    descriptor::{
        ConstraintFlags, ConstraintMode, DescriptorRow, KrmBlock, MatrixPart, ProjectionRule,
        SystemDescriptor,
    },
    sparsity::SparseMatrix,
    variables::Variables,
};
use std::cell::RefCell;

thread_local! {
    static DESCRIPTOR: RefCell<Option<SystemDescriptor>> = const {RefCell::new(None)};
}

struct Reader<'a>(&'a [f64]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [f64]> {
        let (v, tail) = self.0.split_at_checked(n)?;
        self.0 = tail;
        Some(v)
    }
    fn id(&mut self) -> Option<usize> {
        index(self.take(1)?[0])
    }
    fn flag(&mut self) -> Option<bool> {
        match self.id()? {
            0 => Some(false),
            1 => Some(true),
            _ => None,
        }
    }

    fn rules(&mut self) -> Option<Vec<ProjectionRule>> {
        let mut rules = vec![];
        while !self.0.is_empty() {
            if rules.len() >= 4096 {
                return None;
            }
            let row = self.id()?;
            let rule = if self.flag()? {
                let &[friction, rolling, spinning, cohesion] = self.take(4)? else {
                    return None;
                };
                ProjectionRule::Contact {
                    row,
                    friction,
                    rolling,
                    spinning,
                    cohesion,
                }
            } else {
                let &[lower, upper] = self.take(2)? else {
                    return None;
                };
                ProjectionRule::Boxed { row, lower, upper }
            };
            rules.push(rule);
        }
        Some(rules)
    }

    fn parse(&mut self, nv: usize, nb: usize, nc: usize) -> Option<SystemDescriptor> {
        let mut variables = vec![];
        for _ in 0..nv {
            let n = self.id()?;
            let diagonal = self.flag()?;
            let mut v = if diagonal {
                Variables::diagonal(n)
            } else {
                Variables::dense(n)
            }
            .ok()?;
            v.set_offset(self.id()? as u32);
            v.set_disabled(self.flag()?);
            v.set_state(self.take(n)?).ok()?;
            v.set_force(self.take(n)?).ok()?;
            v.set_mass(self.take(v.mass().len())?).ok()?;
            if !diagonal {
                v.set_inverse_mass(self.take(n * n)?).ok()?;
            }
            variables.push(v);
        }
        let mut blocks = vec![];
        for _ in 0..nb {
            let n = self.id()?;
            let has_kr = self.flag()?;
            if n > nv {
                return None;
            }
            let mut ids = vec![];
            let mut size = 0usize;
            for _ in 0..n {
                let id = self.id()?;
                size = size.checked_add(variables.get(id)?.dof())?;
                ids.push(id);
            }
            let matrix = self.take(size.checked_mul(size)?)?.to_vec();
            blocks.push(KrmBlock {
                variables: ids,
                matrix,
                has_kr,
            });
        }
        let mut rows = vec![];
        for _ in 0..nc {
            let ids = [self.id()?, self.id()?];
            let &[bias, compliance, lambda] = self.take(3)? else {
                return None;
            };
            let disabled = self.flag()?;
            let unilateral = self.flag()?;
            let mut jacobian = [vec![], vec![]];
            for (side, id) in jacobian.iter_mut().zip(ids) {
                *side = self.take(variables.get(id)?.dof())?.to_vec();
            }
            let mode = if unilateral {
                ConstraintMode::Unilateral
            } else {
                ConstraintMode::Lock
            };
            let mut flags = ConstraintFlags::valid()
                .with_mode(mode)
                .with_disabled(disabled);
            if !flags.set_compliance(compliance) {
                return None;
            }
            rows.push(DescriptorRow {
                variables: ids,
                jacobian,
                bias,
                lambda,
                flags,
            });
        }
        if !self.0.is_empty() {
            return None;
        }
        SystemDescriptor::new(variables, blocks, rows).ok()
    }
}

#[no_mangle]
pub extern "C" fn descriptor_default() {
    DESCRIPTOR.set(Some(SystemDescriptor::default()));
}

#[no_mangle]
pub extern "C" fn descriptor_new(nv: usize, nb: usize, nc: usize, factor: f64) -> bool {
    if nv > 4096 || nb > 4096 || nc > 4096 {
        return false;
    }
    let Some(mut d) = DATA.with_borrow(|data| Reader(data).parse(nv, nb, nc)) else {
        return false;
    };
    if d.set_mass_factor(factor).is_err() {
        return false;
    }
    DESCRIPTOR.set(Some(d));
    true
}

#[no_mangle]
pub extern "C" fn descriptor_set(kind: u32, scale: f64) -> bool {
    DESCRIPTOR.with_borrow_mut(|desc| {
        let Some(d) = desc else { return false };
        DATA.with_borrow(|data| {
            match kind {
                0 => d.set_mass_factor(scale),
                1 => d.set_state(data),
                2 => d.set_multipliers(data),
                3 => d.set_unknowns(data, scale),
                4 => d.set_mass_inverse(data),
                5 => d.schur_increment(None),
                6 => d.schur_increment(Some(data)),
                7 => d.schur_increment_by(data),
                8 => {
                    if data.len() > d.active_constraints() / 3 {
                        return false;
                    }
                    let Some(starts) = data.iter().copied().map(index).collect::<Option<Vec<_>>>()
                    else {
                        return false;
                    };
                    d.set_friction_averaging(&starts)
                }
                9 if scale == 0. || scale == 1. => {
                    d.set_legacy_schur_mass_factor(scale == 1.);
                    Ok(())
                }
                _ => return false,
            }
            .is_ok()
        })
    })
}

// A leading vector length lets an empty constraint result indicate success.
#[no_mangle]
pub extern "C" fn descriptor_vector(kind: u32, scale: f64, index: usize, split: usize) -> usize {
    let values = DESCRIPTOR.with_borrow_mut(|desc| {
        let d = desc.as_mut()?;
        DATA.with_borrow(|data| {
            Some(match kind {
                0 => {
                    let mut meta = vec![
                        d.active_dofs() as f64,
                        d.active_constraints() as f64,
                        d.mass_factor(),
                        u8::from(d.supports_schur()) as f64,
                    ];
                    meta.extend(d.variables().iter().map(|v| v.offset() as f64));
                    meta
                }
                1 => d.state(),
                2 => d.multipliers(),
                3 => d.unknowns(),
                4 => d.forces(),
                5 => d.biases(),
                6 => d.rhs(scale).ok()?,
                7 => d.diagonal().ok()?,
                8 => d.lower_diagonal(),
                9 => d.product(data).ok()?,
                10 => {
                    let (v, l) = data.split_at_checked(split)?;
                    d.product_parts(v, l, true).ok()?
                }
                11 | 12 => {
                    let (y, x) = data.split_at_checked(split)?;
                    d.block_add(index, y, (kind == 11).then_some(x)).ok()?
                }
                13 | 14 => d.project(data, kind == 14).ok()?,
                22 | 23 => {
                    let (values, rules) = data.split_at_checked(split)?;
                    d.project_mixed(values, kind == 23, &Reader(rules).rules()?)
                        .ok()?
                }
                15 => {
                    let b = d.blocks().get(index)?;
                    let mut out = vec![u8::from(b.has_kr) as f64, b.variables.len() as f64];
                    out.extend(b.variables.iter().map(|&i| i as f64));
                    out.extend_from_slice(&b.matrix);
                    out
                }
                24 => {
                    let v = d.variables().get(index)?;
                    let mut out = vec![
                        v.dof() as f64,
                        u8::from(v.is_diagonal()) as f64,
                        v.offset() as f64,
                        u8::from(v.is_disabled()) as f64,
                    ];
                    out.extend_from_slice(v.state());
                    out.extend_from_slice(v.force());
                    out.extend_from_slice(v.mass());
                    if let Some(inverse) = v.inverse_mass() {
                        out.extend_from_slice(inverse);
                    }
                    out
                }
                25 => {
                    let r = d.constraints().get(index)?;
                    let mut out = vec![
                        r.variables[0] as f64,
                        r.variables[1] as f64,
                        r.bias,
                        r.flags.compliance(),
                        r.lambda,
                        u8::from(r.flags.is_disabled()) as f64,
                        u8::from(r.flags.is_unilateral()) as f64,
                        r.jacobian[0].len() as f64,
                    ];
                    out.extend_from_slice(&r.jacobian[0]);
                    out.extend_from_slice(&r.jacobian[1]);
                    out
                }
                26 => vec![d.constraints().len() as f64],
                16 => vec![u8::from(d.has_mass_inverse()) as f64],
                17 => {
                    let (violation, complementarity) = d.feasibility().ok()?;
                    vec![violation, complementarity]
                }
                18 => d.schur_diagonal().ok()?,
                19 => d.schur_rhs().ok()?,
                20 | 21 => {
                    let (mut values, diag) = d.schur_product(data, kind == 21).ok()?;
                    if let Some(diag) = diag {
                        values.extend(diag);
                    }
                    values
                }
                _ => return None,
            })
        })
    });
    let Some(v) = values else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.push(v.len() as f64);
        out.extend_from_slice(&v);
        out.len()
    })
}

/// ChIterativeSolverLS::Setup and Solve on the stored descriptor: method 0
/// GMRES, 1 BiCGSTAB, 2 MINRES. A zero `max_iterations` and a tolerance of
/// -1 keep the Chrono defaults. Flags: 1 preconditioner, 2 warm start,
/// 4 compiled quirks. Writes [iterations, error, converged, residual]; 0 on
/// rejection.
#[no_mangle]
pub extern "C" fn descriptor_iterative_ls(
    method: u32,
    max_iterations: usize,
    tolerance: f64,
    flags: u32,
    restart: usize,
) -> usize {
    use crate::linear::{IterativeLsMethod, IterativeLsOptions};
    let method = match method {
        0 => IterativeLsMethod::Gmres,
        1 => IterativeLsMethod::Bicgstab,
        2 => IterativeLsMethod::Minres,
        _ => return 0,
    };
    if flags > 7 {
        return 0;
    }
    let options = IterativeLsOptions {
        method,
        max_iterations: (max_iterations > 0).then_some(max_iterations),
        tolerance: (tolerance != -1.).then_some(tolerance),
        precondition: flags & 1 != 0,
        warm_start: flags & 2 != 0,
        compiled_quirks: flags & 4 != 0,
        restart,
    };
    let Some(report) = DESCRIPTOR.with_borrow_mut(|d| options.solve_descriptor(d.as_mut()?).ok())
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            4.,
            report.iterations as f64,
            report.error,
            f64::from(u8::from(report.converged)),
            report.residual,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn descriptor_assemble(scale: f64) -> usize {
    let Some(m) = DESCRIPTOR.with_borrow(|d| d.as_ref()?.matrix(scale).ok()) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(m.entries().len() as f64);
        for (r, c, v, _) in m.entries() {
            data.extend([r as f64, c as f64, v]);
        }
        data.len()
    })
}

// Cross-instance edits use the same checked real sparse record in both
// directions. The target instance is updated only after successful assembly.
#[no_mangle]
pub extern "C" fn descriptor_paste(
    kind: u32,
    index: usize,
    row: usize,
    col: usize,
    scale: f64,
    flag: u32,
) -> usize {
    if flag > 1 {
        return 0;
    }
    let bilateral_only = flag != 0;
    let part = match kind {
        0 => MatrixPart::MassKrm,
        1 => MatrixPart::Block {
            index,
            overwrite: flag != 0,
        },
        2 | 3 => MatrixPart::Jacobian {
            transpose: kind == 3,
            bilateral_only,
        },
        4 => MatrixPart::Compliance { bilateral_only },
        _ => return 0,
    };
    let out = DESCRIPTOR.with_borrow(|desc| {
        INPUT.with_borrow(|input| {
            let mut matrix =
                SparseMatrix::from_json(std::str::from_utf8(input).ok()?, "target", false).ok()?;
            desc.as_ref()?
                .paste_into(&mut matrix, part, [row, col], scale)
                .ok()?;
            matrix.to_json("target").ok()
        })
    });
    let Some(json) = out else { return 0 };
    let len = json.len();
    INPUT.set(json.into_bytes());
    len
}

#[no_mangle]
pub extern "C" fn descriptor_diagnostic(field: u32, one_indexed: bool) -> i32 {
    use crate::descriptor::Diagnostic::*;
    let output = DESCRIPTOR.with_borrow(|desc| {
        let d = desc.as_ref()?;
        let kind = match field {
            0 => Mass,
            1 => Jacobian,
            2 => Compliance,
            3 => Force,
            4 => Bias,
            5 => System,
            6 => Rhs,
            7 if d.active_dofs() + d.active_constraints() <= 2048 => SystemProducts,
            8 => return Some(d.metadata_json().to_owned()),
            _ => return None,
        };
        d.diagnostic(kind, one_indexed).ok()
    });
    let Some(text) = output else {
        return -1;
    };
    let Ok(len) = i32::try_from(text.len()) else {
        return -1;
    };
    INPUT.set(text.into_bytes());
    len
}

#[no_mangle]
pub extern "C" fn descriptor_read_metadata() -> bool {
    DESCRIPTOR.with_borrow(|desc| {
        INPUT.with_borrow(|bytes| {
            let Some(d) = desc else {
                return false;
            };
            std::str::from_utf8(bytes).is_ok_and(|text| d.read_metadata(text).is_ok())
        })
    })
}
