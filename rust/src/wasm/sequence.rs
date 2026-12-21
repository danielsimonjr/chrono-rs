use super::geometry::DATA;
use crate::sequence::{Segment, Sequence};
use std::cell::RefCell;

thread_local! {
    static SEQUENCE:RefCell<Option<Sequence>>=const { RefCell::new(None) };
}

// Each row is duration, weight, flags, initial sample, final sample.
#[no_mangle]
pub extern "C" fn sequence_new(start: f64, clamped: u32) -> f64 {
    let seq = DATA.with_borrow(|data| {
        let (rows, tail) = data.as_chunks::<11>();
        if clamped > 1
            || !tail.is_empty()
            || rows.len() > 100_000
            || !data.iter().all(|x| x.is_finite())
        {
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
        Sequence::new(start, clamped != 0, &segments, |i, t| {
            let p = if t == 0. { 3 } else { 7 };
            std::array::from_fn(|j| rows[i][p + j])
        })
    });
    let Some(seq) = seq else { return f64::NAN };
    let end = seq.end();
    SEQUENCE.with(|slot| slot.replace(Some(seq)));
    end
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
