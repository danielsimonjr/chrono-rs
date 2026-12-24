//! Value types of the core physics headers, independent of the live system.
use crate::physics::link_mask::{ConstraintFlags, ConstraintMode, LinkMask};
use std::cell::RefCell;

thread_local! {
    static MASKS: RefCell<[LinkMask; 2]> = RefCell::new([LinkMask::default(), LinkMask::default()]);
}

fn flag(value: f64) -> Option<bool> {
    match value {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn count(value: f64) -> Option<usize> {
    (value >= 0. && value <= crate::physics::link_mask::MAX_ROWS as f64 && value.fract() == 0.)
        .then_some(value as usize)
}

fn mask_op(masks: &mut [LinkMask; 2], slot: usize, op: u32, i: usize, value: f64) -> Option<f64> {
    let other = if matches!(op, 14 | 15) {
        Some(masks.get(i)?.clone())
    } else {
        None
    };
    let m = masks.get_mut(slot)?;
    let done = Some(1.);
    match op {
        0 => *m = LinkMask::new(count(value)?)?,
        1 => *m = LinkMask::lf(),
        2 => {
            let bits = count(value).filter(|&b| b < 128)?;
            let lock = std::array::from_fn(|k| bits >> k & 1 == 1);
            m.set_lock_mask(lock).then_some(())?;
        }
        3..=7 => {
            let on = flag(value)?;
            let r = m.row_mut(i)?;
            match op {
                3 => r.set_valid(on),
                4 => r.set_disabled(on),
                5 => r.set_redundant(on),
                6 => r.set_broken(on),
                _ => r.set_active(on),
            }
        }
        8 => {
            let mode = ConstraintMode::from_code(count(value)? as u32)?;
            m.row_mut(i)?.set_mode(mode);
        }
        9 => m.row_mut(i)?.set_compliance(value).then_some(())?,
        10 => return Some(m.set_all_disabled(flag(value)?) as f64),
        11 => return Some(m.set_all_broken(flag(value)?) as f64),
        12 => m.set_len(count(value)?).then_some(())?,
        13 => {
            // Append a row: `i` is the valid flag, `value` the mode code.
            let mut r = ConstraintFlags::default();
            let mode = ConstraintMode::from_code(count(value)? as u32)?;
            r.set_valid(flag(i as f64)?);
            r.set_mode(mode);
            m.add(r).then_some(())?;
        }
        14 => m.copy_from(&other?),
        15 => return Some(f64::from(u8::from(m.is_equal(&other?)))),
        _ => return None,
    }
    done
}

/// One ChLinkMask operation on mask `slot` (0 or 1); `i` is a row or the
/// other slot. Ops: 0 ChLinkMask(value rows), 1 ChLinkMaskLF, 2
/// SetLockMask(bits x..e3 in value), 3 SetValid, 4 SetDisabled, 5
/// SetRedundant, 6 SetBroken, 7 SetActive (value 0 or 1), 8 SetMode(code),
/// 9 SetComplianceTerm, 10 SetAllDisabled, 11 SetAllBroken (return the
/// count), 12 SetNumConstraints, 13 AddConstraint (valid flag `i`, mode
/// `value`), 14 copy from slot `i`, 15
/// IsEqual with slot `i`. Return 1, a count or the result; NaN rejects
/// without a change.
#[no_mangle]
pub extern "C" fn link_mask_op(slot: usize, op: u32, i: usize, value: f64) -> f64 {
    MASKS.with_borrow_mut(|masks| mask_op(masks, slot, op, i, value).unwrap_or(f64::NAN))
}

/// Write the counts, per-row flags and active rows of mask `slot`, in the
/// order of core-link-mask.csv after its first two columns; return the
/// count or -1.
#[no_mangle]
pub extern "C" fn link_mask_state(slot: usize) -> i32 {
    MASKS.with_borrow(|masks| {
        let Some(m) = masks.get(slot) else { return -1 };
        let n = m.len();
        let mut out = vec![
            n as f64,
            m.active() as f64,
            m.unilateral_active() as f64,
            m.bilateral_active() as f64,
        ];
        for i in 0..n {
            let Some(r) = m.row(i) else { return -1 };
            let b = |x: bool| f64::from(u8::from(x));
            out.extend([
                b(r.is_valid()),
                b(r.is_disabled()),
                b(r.is_redundant()),
                b(r.is_broken()),
                b(r.is_active()),
                f64::from(r.mode().code()),
                r.compliance(),
            ]);
        }
        out.extend((0..=n).map(|k| m.active_row(k).map_or(-1., |i| i as f64)));
        let len = out.len() as i32;
        super::geometry::DATA.with(|data| data.replace(out));
        len
    })
}

/// ChBodyFrame on body `id` of the live system, for a force `f` in N and a
/// point `p` in m: write AppliedForceLocalToWrenchParent and
/// AppliedForceParentToWrenchParent (force and torque each, world axes),
/// then TransformPointLocalToParent(p), TransformPointParentToLocal(p),
/// TransformDirectionLocalToParent(f) and TransformDirectionParentToLocal(f).
/// Return 24, or 0 for an unknown body, non-finite input or an orientation
/// that cannot be normalized.
#[no_mangle]
pub extern "C" fn body_frame_values(
    id: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
) -> usize {
    use crate::math::Vec3;
    let (f, p) = (Vec3::new(fx, fy, fz), Vec3::new(px, py, pz));
    if !f.is_finite() || !p.is_finite() {
        return 0;
    }
    let values = super::WORLD.with_borrow(|world| {
        let b = world.body(id)?;
        let wl = b.applied_force_local_to_wrench_parent(f, p)?;
        let wp = b.applied_force_parent_to_wrench_parent(f, p);
        Some([
            wl.force,
            wl.torque,
            wp.force,
            wp.torque,
            b.point_local_to_parent(p)?,
            b.point_parent_to_local(p)?,
            b.direction_local_to_parent(f)?,
            b.direction_parent_to_local(f)?,
        ])
    });
    let Some(values) = values else { return 0 };
    let out: Vec<f64> = values.iter().flat_map(|v| [v.x, v.y, v.z]).collect();
    let len = out.len();
    super::geometry::DATA.with(|data| data.replace(out));
    len
}
