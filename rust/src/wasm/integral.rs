use super::geometry::DATA;
use crate::integral::Integral;
use std::cell::RefCell;

thread_local! {
    static TABLE: RefCell<Option<Integral>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn integral_init(start: f64, end: f64, samples: usize, offset: f64) -> bool {
    if !(2..=1_000_000).contains(&samples) {
        return false;
    }
    let table = DATA.with_borrow(|data| {
        if data.len() != 2 * (samples - 1) {
            return None;
        }
        let mut input = data.iter().copied();
        Integral::new(start, end, samples, offset, |_| {
            input.next().unwrap_or(f64::NAN)
        })
    });
    let Some(table) = table else { return false };
    TABLE.set(Some(table));
    true
}

#[no_mangle]
pub extern "C" fn integral_sample(x: f64, only_value: bool) -> usize {
    TABLE.with_borrow(|table| {
        let Some(table) = table else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            if only_value {
                data.push(table.value(x));
            } else {
                data.extend(table.sample(x));
            }
            if data.iter().all(|x| x.is_finite()) {
                data.len()
            } else {
                0
            }
        })
    })
}
