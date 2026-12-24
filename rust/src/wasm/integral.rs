use super::geometry::DATA;
use crate::integral::Integral;
use std::cell::RefCell;

thread_local! {
    static TABLE: RefCell<Option<Integral>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn integral_init(start: f64, end: f64, samples: usize, offset: f64) -> bool {
    integral_setup(start, end, samples, offset, 1)
}

#[no_mangle]
pub extern "C" fn integral_setup(
    start: f64,
    end: f64,
    samples: usize,
    offset: f64,
    order: i32,
) -> bool {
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
    let Some(mut table) = table else { return false };
    table.set_order(order);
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

#[no_mangle]
pub extern "C" fn integral_settings() -> usize {
    TABLE.with_borrow(|table| {
        let Some(t) = table else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            out.extend([
                t.start(),
                t.end(),
                t.sample_count() as f64,
                t.offset(),
                f64::from(t.order()),
            ]);
            out.len()
        })
    })
}

fn edit(update: impl FnOnce(&mut Integral) -> Option<()>) -> bool {
    TABLE.with_borrow_mut(|slot| slot.as_mut().and_then(update).is_some())
}

#[no_mangle]
pub extern "C" fn integral_set_interval(start: f64, end: f64) -> bool {
    edit(|table| table.set_interval(start, end))
}

#[no_mangle]
pub extern "C" fn integral_set_offset(offset: f64) -> bool {
    edit(|table| table.set_offset(offset))
}

#[no_mangle]
pub extern "C" fn integral_set_samples(samples: usize) -> bool {
    edit(|table| table.set_sample_count(samples))
}

#[no_mangle]
pub extern "C" fn integral_set_order(order: i32) -> bool {
    edit(|table| {
        table.set_order(order);
        Some(())
    })
}
