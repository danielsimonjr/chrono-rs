//! Reusable typed transfer buffers for standalone image filters.
use crate::{
    image::{self, CameraNoise, Layout},
    lidar::MAX_RAYS,
    sensor::Formulas,
};
use std::cell::RefCell;

thread_local! {
    static BYTES: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    static FLOATS: RefCell<Vec<f32>> = const { RefCell::new(Vec::new()) };
}

fn reserve<T: Copy + Default>(data: &mut Vec<T>, length: usize) -> *mut T {
    data.clear();
    if !(1..=4 * MAX_RAYS).contains(&length) || data.try_reserve_exact(length).is_err() {
        return std::ptr::null_mut();
    }
    data.resize(length, T::default());
    data.as_mut_ptr()
}

#[no_mangle]
pub extern "C" fn image_input(floats: bool, length: usize) -> *mut u8 {
    if floats {
        FLOATS.with_borrow_mut(|data| reserve(data, length).cast())
    } else {
        BYTES.with_borrow_mut(|data| reserve(data, length))
    }
}

#[no_mangle]
pub extern "C" fn image_output(floats: bool) -> *const u8 {
    if floats {
        FLOATS.with_borrow(|data| data.as_ptr().cast())
    } else {
        BYTES.with_borrow(|data| data.as_ptr())
    }
}

// Commands return a count of output samples, or zero on invalid input.
// Store the new image only after the input borrow has ended.
fn replace<T>(
    cell: &'static std::thread::LocalKey<RefCell<Vec<T>>>,
    result: Option<Vec<T>>,
) -> usize {
    let Some(values) = result else { return 0 };
    let len = values.len();
    cell.set(values);
    len
}

fn formulas(cpu: bool) -> Formulas {
    if cpu {
        Formulas::Cpu
    } else {
        Formulas::Cuda
    }
}

#[no_mangle]
pub extern "C" fn image_grayscale(cpu: bool) -> usize {
    replace(&BYTES, BYTES.with_borrow(|v| formulas(cpu).grayscale(v)))
}

#[no_mangle]
pub extern "C" fn image_float(format: u32) -> usize {
    let result = BYTES.with_borrow(|v| match format {
        0 => image::rgb_f32(v),
        1 => image::rgba_tensor(v, Layout::Hwc),
        2 => image::rgba_tensor(v, Layout::Chw),
        _ => None,
    });
    replace(&FLOATS, result)
}

#[no_mangle]
pub extern "C" fn image_bytes(format: u32, min: f32, max: f32) -> usize {
    let result = FLOATS.with_borrow(|v| match format {
        0 => image::rgba8(v),
        1 => image::tensor_rgba(v, Layout::Hwc),
        2 => image::tensor_rgba(v, Layout::Chw),
        3 => image::normal_rgba(v),
        4 => image::depth_rgba(v, None),
        5 => image::depth_rgba(v, Some([min, max])),
        _ => None,
    });
    replace(&BYTES, result)
}

#[no_mangle]
pub extern "C" fn image_normalize(add: f32, mult: f32) -> usize {
    FLOATS.with_borrow_mut(|v| image::normalize(v, add, mult).map_or(0, |_| v.len()))
}

#[no_mangle]
pub extern "C" fn image_noise(model: u32, a: f32, b: f32, seed: u32, cpu: bool) -> usize {
    let noise = match model {
        0 => CameraNoise::Gaussian { mean: a, stdev: b },
        1 => CameraNoise::PixelDependent {
            slope: a,
            intercept: b,
        },
        _ => return 0,
    };
    BYTES.with_borrow_mut(|v| {
        formulas(cpu)
            .camera_noise(noise, v, seed)
            .map_or(0, |_| v.len())
    })
}

#[no_mangle]
pub extern "C" fn image_sample(
    mode: u32,
    w: usize,
    h: usize,
    channels: usize,
    factor: usize,
) -> usize {
    match mode {
        0 if channels == 4 => replace(
            &BYTES,
            BYTES.with_borrow(|v| image::downsample_rgba(v, w, h, factor)),
        ),
        1 if channels == 4 => replace(
            &BYTES,
            BYTES.with_borrow(|v| image::gaussian_rgba(v, w, h, factor)),
        ),
        2 => replace(
            &FLOATS,
            FLOATS.with_borrow(|v| image::downsample_f32(v, w, h, channels, factor)),
        ),
        _ => 0,
    }
}
