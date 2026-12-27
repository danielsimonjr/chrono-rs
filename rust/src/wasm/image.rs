//! Reusable typed transfer buffers for standalone image filters.
use crate::{
    image::{
        self,
        physical::{vignette, Curve, Defocus, Electrons, Exposure, Response},
        CameraNoise, ExposureCorrect, Layout,
    },
    lidar::{Noise, ReturnMode, MAX_RAYS},
    sensor::{
        convert::{self, View},
        scan, BufferKind, CloudKind, CloudWindow, Formulas, FrameMeta, SensorFrame,
    },
};
use std::cell::RefCell;

thread_local! {
    pub(super) static BYTES: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    pub(super) static FLOATS: RefCell<Vec<f32>> = const { RefCell::new(Vec::new()) };
}

// The largest byte input: the buffer of a frame of 2^21 pixels with up to 16
// bytes each, or of 2^20 radar returns. The filters check their own pixel count.
const MAX_BYTES: usize = 16 * MAX_RAYS;
// A staging buffer above this size is freed for an input of the other type.
const KEPT_BYTES: usize = 4 * MAX_RAYS;

fn reserve<T: Copy + Default>(data: &mut Vec<T>, length: usize, most: usize) -> *mut T {
    data.clear();
    if data.capacity() < length {
        // Free the old memory before the new one is allocated.
        *data = Vec::new();
    }
    if !(1..=most).contains(&length) || data.try_reserve_exact(length).is_err() {
        return std::ptr::null_mut();
    }
    data.resize(length, T::default());
    data.as_mut_ptr()
}

#[no_mangle]
pub extern "C" fn image_input(floats: bool, length: usize) -> *mut u8 {
    if floats {
        if BYTES.with_borrow(Vec::capacity) > KEPT_BYTES {
            BYTES.take();
        }
        FLOATS.with_borrow_mut(|data| reserve(data, length, 4 * MAX_RAYS).cast())
    } else {
        if FLOATS.with_borrow(Vec::capacity) > KEPT_BYTES / size_of::<f32>() {
            FLOATS.take();
        }
        BYTES.with_borrow_mut(|data| reserve(data, length, MAX_BYTES))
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
pub(super) fn replace<T>(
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
        2 => CameraNoise::None,
        _ => return 0,
    };
    BYTES.with_borrow_mut(|v| {
        formulas(cpu)
            .camera_noise(noise, v, seed)
            .map_or(0, |_| v.len())
    })
}

/// ChFilterCameraExposureCorrect on the RGBA8 input, or on an R8 input with
/// `gray`, in place. A rejected call leaves the bytes.
#[no_mangle]
pub extern "C" fn image_exposure_correct(
    a0: f32,
    a1: f32,
    a2: f32,
    b0: f32,
    b1: f32,
    b2: f32,
    time: f32,
    compiled_quirks: bool,
    gray: bool,
) -> usize {
    let filter = ExposureCorrect {
        a0,
        a1,
        a2,
        b0,
        b1,
        b2,
        time,
        compiled_quirks,
    };
    BYTES.with_borrow_mut(|v| {
        let done = if gray {
            filter.apply_gray(v)
        } else {
            filter.apply(v)
        };
        done.map_or(0, |_| v.len())
    })
}

/// The two RGBA8 images of a comparison, candidate then reference, at the
/// start of the byte input, and the rest of it.
fn image_pair(data: &[u8], width: usize, height: usize) -> Option<(&[u8], &[u8], &[u8])> {
    let size = width.checked_mul(height)?.checked_mul(4)?;
    if size > 2 * MAX_RAYS {
        return None;
    }
    let (candidate, rest) = data.split_at_checked(size)?;
    let (reference, rest) = rest.split_at_checked(size)?;
    Some((candidate, reference, rest))
}

/// CompareRGBA8 and PrintImageCompareResult. The byte input holds the
/// candidate, the reference and a UTF-8 label of `label_length` bytes, at
/// most 4096. The output holds the 22 statistics of [image::ImageCompare] as
/// little-endian f64 (rmse, mae, max_abs and bias per channel, the five RGB
/// measures and the fraction over the threshold), then the report text.
#[no_mangle]
pub extern "C" fn image_compare(
    width: usize,
    height: usize,
    threshold: u32,
    label_length: usize,
) -> usize {
    let result = BYTES.with_borrow(|data| {
        let (candidate, reference, label) = image_pair(data, width, height)?;
        if label.len() != label_length || label_length > 4096 {
            return None;
        }
        let label = std::str::from_utf8(label).ok()?;
        let r = image::compare_rgba8(candidate, reference, width, height, threshold)?;
        let report = r.report(label);
        let mut out = Vec::new();
        out.try_reserve_exact(22 * 8 + report.len()).ok()?;
        for v in [r.rmse, r.mae, r.max_abs, r.bias].iter().flatten() {
            out.extend(v.to_le_bytes());
        }
        for v in [
            r.rmse_rgb,
            r.mae_rgb,
            r.max_abs_rgb,
            r.bias_rgb,
            r.psnr_rgb,
            r.frac_over_threshold,
        ] {
            out.extend(v.to_le_bytes());
        }
        out.extend(report.bytes());
        Some(out)
    });
    replace(&BYTES, result)
}

/// MakeAbsDiffRGBA8 on the candidate and the reference of the byte input.
#[no_mangle]
pub extern "C" fn image_abs_diff(width: usize, height: usize, gain: f32) -> usize {
    let result = BYTES.with_borrow(|data| {
        let (candidate, reference, rest) = image_pair(data, width, height)?;
        if !rest.is_empty() {
            return None;
        }
        image::abs_diff_rgba8(candidate, reference, width, height, gain)
    });
    replace(&BYTES, result.filter(|v| !v.is_empty()))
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
        0 if channels == 1 => replace(
            &BYTES,
            BYTES.with_borrow(|v| image::downsample_gray(v, w, h, factor)),
        ),
        1 if channels == 4 => replace(
            &BYTES,
            BYTES.with_borrow(|v| image::gaussian_rgba(v, w, h, factor)),
        ),
        2 => replace(
            &FLOATS,
            FLOATS.with_borrow(|v| image::downsample_f32(v, w, h, channels, factor)),
        ),
        // The 16-bit pixels are little-endian bytes. 5 sums as the kernel.
        3 | 5 => {
            let result = BYTES.with_borrow(|v| {
                let (pixels, []) = v.as_chunks::<2>() else {
                    return None;
                };
                let pixels: Vec<u16> = pixels.iter().map(|&b| u16::from_le_bytes(b)).collect();
                let out = image::downsample_u16(&pixels, w, h, channels, factor, mode == 5)?;
                Some(out.into_iter().flat_map(u16::to_le_bytes).collect())
            });
            replace(&BYTES, result)
        }
        4 if channels == 4 => replace(
            &BYTES,
            BYTES.with_borrow(|v| image::gaussian_rgba_in_place(v, w, h, factor)),
        ),
        _ => 0,
    }
}

/// The windows of [crate::sensor::window] for the f32 buffer of a lidar
/// (kind 0), a radar (1) or a radar with `clusters` clusters (2). The window
/// has the zoom `a`, or the fields of view, the near and the far plane
/// `a, b, c, d`. Operation 0 gives six values for each vertex and 1 the matrix,
/// the width and the height (0 for a lidar) in the f32 buffer; 2 draws an RGBA
/// image of `width * height` pixels in the byte buffer. Returns the
/// number of values or -1, with the input in place. At most [MAX_RAYS] / 2
/// points.
#[unsafe(no_mangle)]
pub extern "C" fn image_cloud(
    op: u32,
    kind: u32,
    clusters: u32,
    width: usize,
    height: usize,
    a: f32,
    b: f32,
    c: f32,
    d: f32,
) -> i32 {
    let run = || {
        let kind = match kind {
            0 => CloudKind::Lidar,
            1 => CloudKind::Radar,
            2 => CloudKind::Clusters(clusters),
            _ => return None,
        };
        let window = || match kind {
            CloudKind::Lidar => CloudWindow::lidar(a),
            _ => CloudWindow::radar(a, b, c, d),
        };
        if op == 1 {
            let window = window()?;
            let size = window.size().unwrap_or_default();
            let matrix = window.matrix().iter().flatten().map(|&v| v as f32);
            let values: Vec<f32> = matrix.chain(size.map(|v| v as f32)).collect();
            let count = values.len();
            FLOATS.set(values);
            return Some(count);
        }
        if FLOATS.with_borrow(Vec::len) / kind.stride() > MAX_RAYS / 2 {
            return None;
        }
        match op {
            0 => {
                let values = FLOATS.with_borrow(|v| {
                    let vertices = kind.vertices(v)?;
                    let mut out = Vec::new();
                    out.try_reserve_exact(v.len() / kind.stride() * 6).ok()?;
                    vertices.for_each(|v| out.extend_from_slice(v.as_flattened()));
                    Some(out)
                })?;
                let count = values.len();
                FLOATS.set(values);
                Some(count)
            }
            2 => {
                let window = window()?;
                let image = FLOATS.with_borrow(|v| window.draw(kind, v, [width, height]))?;
                let count = image.len();
                BYTES.set(image);
                Some(count)
            }
            _ => None,
        }
    };
    run().map_or(-1, |count| count as i32)
}

/// The lidar and radar filters of [scan] on the raw buffer in the float input:
/// 0 to 4 reduce `width` by `height` rays with the sample radius `radius` to
/// the mean, first, last, strongest or dual return; 5 clip (`a` threshold, `b`
/// default range); 6 the point cloud of a single and 7 of a dual scan (`a`
/// horizontal field of view, `b` highest, `c` lowest elevation); 8 lidar noise
/// (`a` range, `b` horizontal, `c` vertical, `d` intensity deviation), with the
/// next seed as four little-endian bytes in the byte output; 9 radar points.
/// `keep` keeps only the points of 6, 7 and 9 with a positive intensity or
/// amplitude. The result is the count of output floats, or -1 for an invalid
/// call, which leaves the buffers.
#[no_mangle]
pub extern "C" fn image_scan(
    op: u32,
    width: usize,
    height: usize,
    radius: usize,
    a: f32,
    b: f32,
    c: f32,
    d: f32,
    seed: u32,
    cpu: bool,
    keep: bool,
) -> i32 {
    let formulas = formulas(cpu);
    let size = [width, height];
    let compact = |points: Option<Vec<f32>>, stride| {
        let mut points = points?;
        if keep {
            scan::compact(&mut points, stride)?;
        }
        Some(points)
    };
    let result = FLOATS.with_borrow(|v| match op {
        0..=4 => {
            use ReturnMode::*;
            let mode = [Mean, First, Last, Strongest, Dual][op as usize];
            scan::reduce(formulas, v, size, radius, mode)
        }
        5 => scan::clip(v, a, b),
        6 | 7 => compact(scan::point_cloud(v, size, a, b, c, op == 7), 4),
        8 => {
            let [range, horizontal, vertical, intensity] = [a, b, c, d].map(f64::from);
            let noise = Noise {
                range,
                horizontal,
                vertical,
                intensity,
            };
            let (points, next) = scan::lidar_noise(formulas, v, noise, seed)?;
            BYTES.set(next.to_le_bytes().to_vec());
            Some(points)
        }
        9 => compact(scan::radar_points(v), 8),
        _ => None,
    });
    let Some(values) = result else { return -1 };
    let len = values.len() as i32;
    FLOATS.set(values);
    len
}

/// The conversions of ChFilterImageOps on the floats of the input: 0
/// Half4ToRGBA8, 1 Half4ToRGBA16 (little-endian bytes), 2
/// RGBDHalf4ToImageHalf4 (floats), 3 RGBDHalf4ToR8, 4 DepthToRGBA8 and 5
/// NormalToRGBA8, with the CUDA kernels or, with `cpu`, the code of the other
/// back-ends. `compiled_quirks` belongs to 3, see [Formulas::depth_gray].
#[no_mangle]
pub extern "C" fn image_convert(op: u32, cpu: bool, compiled_quirks: bool) -> usize {
    let formulas = formulas(cpu);
    if op == 2 {
        return replace(&FLOATS, FLOATS.with_borrow(|v| convert::rgbd_image(v)));
    }
    let result = FLOATS.with_borrow(|v| match op {
        0 => formulas.rgba8(v),
        1 => {
            let image = formulas.rgba16(v)?;
            Some(image.into_iter().flat_map(u16::to_le_bytes).collect())
        }
        3 => formulas.depth_gray(v, compiled_quirks),
        4 => formulas.depth_rgba(v),
        5 => formulas.normal_rgba(v),
        _ => None,
    });
    replace(&BYTES, result)
}

/// ChFilterImageResize to `to_width` by `to_height` pixels, or ChFilterImgAlias
/// by the factor `to_width` when `to_height` is 0, of the back-ends without
/// CUDA, on an image of 1 to 4 channels in the byte input.
#[no_mangle]
pub extern "C" fn image_resize(
    width: usize,
    height: usize,
    channels: usize,
    to_width: usize,
    to_height: usize,
) -> usize {
    let size = [width, height];
    let result = BYTES.with_borrow(|v| {
        if to_height == 0 {
            convert::decimate(v, size, channels, to_width)
        } else {
            convert::resize_nearest(v, size, channels, [to_width, to_height])
        }
    });
    replace(&BYTES, result)
}

/// The RGBA8 image that ChFilterVisualize shows for a buffer kind (the order
/// of [BufferKind::ALL]) in the byte output. The byte input holds the elements
/// of a sensor buffer, twice as many with `dual`; or, with `floats`, the float
/// input holds the values of an RGBDHalf4, Depth or Normal buffer.
#[no_mangle]
pub extern "C" fn image_view(
    kind: u32,
    width: u32,
    height: u32,
    dual: bool,
    floats: bool,
) -> usize {
    let Some(&kind) = BufferKind::ALL.get(kind as usize) else {
        return 0;
    };
    let result = if floats {
        FLOATS.with_borrow(|v| {
            let view = match kind {
                BufferKind::RgbdHalf4 => View::Rgbd(v),
                BufferKind::Depth => View::Depth(v),
                BufferKind::Normal => View::Normal(v),
                _ => return None,
            };
            let image = view.rgba8()?;
            let size = u64::from(width) * u64::from(height) * 4;
            (image.len() as u64 == size).then_some(image)
        })
    } else {
        let meta = FrameMeta {
            dual,
            ..FrameMeta::default()
        };
        let size = [width, height];
        let length = BYTES.with_borrow(Vec::len);
        // The view of a frame above MAX_RAYS pixels or of another kind is refused with the
        // bytes in place.
        let shown = View::SHOWN.contains(&kind)
            && u64::from(width) * u64::from(height) <= MAX_RAYS as u64
            && SensorFrame::fits(kind, size, length, 0., &meta).is_some();
        if !shown {
            return 0;
        }
        SensorFrame::new(kind, size, BYTES.take(), 0, 0., meta).and_then(|f| f.view_rgba8())
    };
    replace(&BYTES, result)
}

/// Apply one filter of the physics-based camera to RGBA floats, with the
/// distance in the fourth channel: 0 defocus, 1 vignette, 2 exposure, 3 noise,
/// 4 gamma, 5 sigmoid and 6 linear response, 7 noise with
/// [Electrons::compiled_quirks]. The ten parameters have the order
/// of the kernels in `phys_cam_ops.cu`; a nonzero seventh one of the defocus
/// selects [Defocus::compiled_quirks].
#[no_mangle]
pub extern "C" fn image_physical(
    kind: u32,
    width: usize,
    height: usize,
    a: f32,
    b: f32,
    c: f32,
    d: f32,
    e: f32,
    f: f32,
    g: f32,
    h: f32,
    i: f32,
    j: f32,
    seed: u32,
) -> usize {
    if kind == 0 {
        let blur = Defocus {
            focal_length: a,
            focus_distance: b,
            f_number: c,
            pixel_size: d,
            gain: e,
            bias: f,
            compiled_quirks: g != 0.,
        };
        return replace(
            &FLOATS,
            FLOATS.with_borrow(|v| blur.apply(v, width, height)),
        );
    }
    let response = |curve| Response {
        curve,
        iso: a,
        gains: [b, c, d],
        biases: [e, f, g],
    };
    FLOATS.with_borrow_mut(|v| {
        match kind {
            1 => vignette(v, width, height, a, b, c),
            2 => Exposure {
                f_number: a,
                time: b,
                pixel_size: c,
                light: d,
                efficiencies: [e, f, g],
                gain: h,
            }
            .apply(v),
            3 | 7 => Electrons {
                time: a,
                dark_currents: [b, c, d],
                gains: [e, f, g],
                read_noise: [h, i, j],
                compiled_quirks: kind == 7,
            }
            .apply(v, seed),
            4 => response(Curve::Gamma(h)).apply(v),
            5 => response(Curve::Sigmoid).apply(v),
            6 => response(Curve::Linear).apply(v),
            _ => None,
        }
        .map_or(0, |_| v.len())
    })
}
