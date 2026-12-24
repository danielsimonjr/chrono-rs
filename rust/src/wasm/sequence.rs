use super::geometry::DATA;
use crate::sequence::{Segment, Sequence};
use std::cell::RefCell;

thread_local! {
    static SEQUENCE:RefCell<Option<Sequence>>=const { RefCell::new(None) };
}

// Each row is duration, weight, flags, initial sample, final sample.
#[no_mangle]
pub extern "C" fn sequence_new(start: f64, clamped: u32) -> f64 {
    match clamped {
        0 | 1 => prepare(Edit::New(start, clamped != 0)),
        _ => f64::NAN,
    }
}

#[no_mangle]
pub extern "C" fn sequence_setup() -> f64 {
    prepare(Edit::Setup)
}

// Structural edits use the same endpoint rows in post-edit order.
// Check the untouched descriptors before evaluating any new fit.
#[no_mangle]
pub extern "C" fn sequence_insert(index: usize) -> f64 {
    prepare(Edit::Insert(index))
}

#[no_mangle]
pub extern "C" fn sequence_remove(index: usize) -> f64 {
    prepare(Edit::Remove(index))
}

enum Edit {
    New(f64, bool),
    Setup,
    Insert(usize),
    Remove(usize),
}

fn prepare(edit: Edit) -> f64 {
    DATA.with_borrow(|data| {
        let (rows, tail) = data.as_chunks::<11>();
        if !tail.is_empty() || rows.len() > 100_000 || !data.iter().all(|x| x.is_finite()) {
            return None;
        }
        let mut segments = Vec::with_capacity(rows.len());
        for row in rows {
            let flags = row[2] as u8;
            if row[2] != f64::from(flags) || flags > 15 {
                return None;
            }
            segments.push(Segment {
                duration: row[0],
                weight: row[1],
                c0: flags & 1 != 0,
                c1: flags & 2 != 0,
                c2: flags & 4 != 0,
                fillet: flags & 8 != 0,
            });
        }
        let sample = |i: usize, t: f64| {
            let p = if t == 0. { 3 } else { 7 };
            std::array::from_fn(|j| rows[i][p + j])
        };
        SEQUENCE.with_borrow_mut(|slot| {
            match edit {
                Edit::New(start, clamped) => {
                    *slot = Some(Sequence::new(start, clamped, &segments, sample)?);
                }
                Edit::Setup => slot.as_mut()?.configure(&segments, sample)?,
                Edit::Insert(index) => {
                    let seq = slot.as_mut()?;
                    let inserted = *segments.get(index)?;
                    if seq
                        .nodes()
                        .iter()
                        .map(|n| &n.segment)
                        .ne(segments[..index].iter().chain(&segments[index + 1..]))
                    {
                        return None;
                    }
                    seq.insert(index, inserted, sample)?;
                }
                Edit::Remove(index) => {
                    let seq = slot.as_mut()?;
                    let old = seq.nodes();
                    if index >= old.len()
                        || old[..index]
                            .iter()
                            .chain(&old[index + 1..])
                            .map(|n| &n.segment)
                            .ne(&segments)
                    {
                        return None;
                    }
                    seq.remove(index, sample)?;
                }
            }
            Some(slot.as_ref()?.end())
        })
    })
    .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn sequence_set_start(start: f64) -> bool {
    SEQUENCE.with_borrow_mut(|s| s.as_mut().and_then(|s| s.set_start(start)).is_some())
}

#[no_mangle]
pub extern "C" fn sequence_set_clamped(clamped: u32) -> bool {
    SEQUENCE.with_borrow_mut(|s| {
        let Some(s) = s.as_mut() else { return false };
        if clamped > 1 {
            return false;
        }
        s.set_clamped(clamped != 0);
        true
    })
}

#[no_mangle]
pub extern "C" fn sequence_node(index: usize) -> usize {
    SEQUENCE.with_borrow(|s| {
        let Some(n) = s.as_ref().and_then(|s| s.nodes().get(index)) else {
            return 0;
        };
        let seg = n.segment;
        let flags =
            (seg.c0 as u8) | (seg.c1 as u8) << 1 | (seg.c2 as u8) << 2 | (seg.fillet as u8) << 3;
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([n.start, n.end, seg.duration, seg.weight, f64::from(flags)]);
            data.extend(n.offsets());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sequence_weight(x: f64) -> f64 {
    SEQUENCE.with_borrow(|s| s.as_ref().and_then(|s| s.weight(x)).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn sequence_requests(x: f64) -> usize {
    let Some(requests) = SEQUENCE.with_borrow(|s| s.as_ref()?.requests(x)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for request in requests {
            data.extend(request.map_or([-1., 0.], |(i, t)| [i as f64, t]));
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn sequence_sample(x: f64) -> usize {
    DATA.with_borrow_mut(|data| {
        let (rows, tail) = data.as_chunks::<4>();
        if !tail.is_empty() || rows.len() > 3 {
            return 0;
        }
        let mut values = rows.iter();
        let result = SEQUENCE.with_borrow(|s| {
            s.as_ref()?
                .sample(x, |_, _| values.next().copied().unwrap_or([f64::NAN; 4]))
        });
        let Some(result) = result else { return 0 };
        if values.len() != 0 {
            return 0;
        }
        data.clear();
        data.extend(result);
        data.len()
    })
}
