//! A private library per instance. Text requests are NUL-separated fields
//! in INPUT. Validate arity before any edit so a malformed packet is atomic.
use super::{DATA, INPUT};
use crate::chrono_archive::FunctionLibrary;
use std::cell::RefCell;

thread_local! {
    static LIBRARY: RefCell<FunctionLibrary> = RefCell::new(FunctionLibrary::default());
}

enum Reply {
    Count(u32),
    Text(String),
    Sample([f64; 4]),
}

fn bindings<'a>(fields: &[&'a str]) -> Option<Vec<(u32, &'a str)>> {
    let (pairs, []) = fields.as_chunks::<2>() else {
        return None;
    };
    if pairs.len() > 4096 {
        return None;
    }
    pairs
        .iter()
        .map(|[number, name]| Some((number.parse().ok()?, *name)))
        .collect()
}

fn request(lib: &mut FunctionLibrary, data: &[u8], x: f64, y: f64) -> Option<Reply> {
    if data.len() > 5 * 1024 * 1024 || !x.is_finite() || !y.is_finite() {
        return None;
    }
    let fields: Vec<_> = std::str::from_utf8(data).ok()?.splitn(8196, '\0').collect();
    let id = match fields.as_slice() {
        ["register", alias, class] => {
            lib.register_class(alias, class)?;
            1
        }
        ["unregister", alias] => lib.unregister_class(alias).into(),
        ["create", name, class] => lib.create(name, class)?,
        ["registered", tag] => return Some(Reply::Text(lib.registered_class(tag)?.into())),
        ["cast", name, tag] => lib.cast(name, tag)?,
        ["identity", name] => lib.identity(name)?,
        ["class", name] => return Some(Reply::Text(lib.class(name)?.into())),
        ["alias", name, source, path] if path.len() <= 32 => {
            let indices = path
                .bytes()
                .map(|b| usize::from(b.wrapping_sub(b'0')))
                .collect::<Vec<_>>();
            lib.alias(name, source, &indices)?
        }
        ["compose", name, kind, first, second] => lib.compose(name, kind, first, second)?,
        ["constant", name] => {
            lib.set_constant(name, x)?;
            1
        }
        ["ramp", name] => {
            lib.set_ramp(name, x, y)?;
            1
        }
        ["sample", name] => return Some(Reply::Sample(lib.sample(name, x)?)),
        ["load", name, text, pairs @ ..] => lib.load(name, text, &bindings(pairs)?)?,
        ["save", name, pairs @ ..] => {
            return Some(Reply::Text(lib.to_json(name, &bindings(pairs)?)?))
        }
        _ => return None,
    };
    Some(Reply::Count(id))
}

#[no_mangle]
pub extern "C" fn function_library(x: f64, y: f64) -> u32 {
    match LIBRARY.with_borrow_mut(|lib| INPUT.with_borrow(|bytes| request(lib, bytes, x, y))) {
        None => 0,
        Some(Reply::Count(id)) => id,
        Some(Reply::Text(text)) => {
            let len = text.len();
            INPUT.with_borrow_mut(|bytes| *bytes = text.into_bytes());
            len as u32
        }
        Some(Reply::Sample(sample)) => {
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend(sample)
            });
            4
        }
    }
}
