//! The image conversions of ChFilterImageOps and ChFilterVisualize, against
//! sensor-image-ops.csv of src/tests/rust/sensor-image-ops.sh.
use chrono_rs::{
    lidar::MAX_RAYS,
    sensor::{
        convert::{decimate, resize_nearest, rgbd_image, View},
        BufferKind, Formulas, FrameMeta, SensorFrame,
    },
};

// The largest distance of two outputs of bytes.
fn compare<T: Copy + Into<f64>>(got: &[T], expected: &[f64], line: &str) {
    assert_eq!(got.len(), expected.len(), "{line}");
    for (g, e) in got.iter().zip(expected) {
        let g: f64 = (*g).into();
        assert!(g == *e || (g.is_nan() && e.is_nan()), "{line}: {g} != {e}");
    }
}

#[test]
fn conversions_match_the_filters() {
    let (mut floats, mut bytes) = (Vec::new(), Vec::new());
    let mut size = [0; 2];
    let mut counts = [[0; 10]; 2];
    let mut views = 0;
    for line in include_str!("sensor-image-ops.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        match r[0] as i32 {
            0 => {
                size = [r[2] as usize, r[3] as usize];
                floats = r[4..].iter().map(|&v| v as f32).collect::<Vec<f32>>();
            }
            1 => bytes = r[4..].iter().map(|&v| v as u8).collect::<Vec<u8>>(),
            2 => {
                let formulas = [Formulas::Cuda, Formulas::Cpu][r[2] as usize];
                let (op, a, b) = (r[3] as usize, r[4] as usize, r[5] as usize);
                let out = &r[6..];
                let count = size[0] * size[1];
                let depth: Vec<f32> = floats.iter().skip(3).step_by(4).copied().collect();
                let normal: Vec<f32> = floats.chunks(4).flat_map(|p| &p[..3]).copied().collect();
                let bytes_of = |v: Option<Vec<u8>>| compare(&v.unwrap(), out, line);
                match op {
                    0 => bytes_of(formulas.rgba8(&floats)),
                    1 => compare(&formulas.rgba16(&floats).unwrap(), out, line),
                    2 => {
                        let out: Vec<f64> = out.iter().map(|&v| f64::from(v as f32)).collect();
                        compare(&rgbd_image(&floats).unwrap(), &out, line);
                    }
                    3 => bytes_of(formulas.depth_gray(&floats, a == 1)),
                    4 => bytes_of(formulas.depth_rgba(&depth)),
                    5 => bytes_of(formulas.normal_rgba(&normal)),
                    6 => bytes_of(resize_nearest(&bytes, size, 4, [a, b])),
                    7 => bytes_of(resize_nearest(&bytes[..count], size, 1, [a, b])),
                    8 if formulas == Formulas::Cuda => {
                        let [w, h] = size;
                        bytes_of(chrono_rs::image::downsample_rgba(&bytes, w, h, a))
                    }
                    8 => bytes_of(decimate(&bytes, size, 4, a)),
                    _ => bytes_of(decimate(&bytes[..count], size, 1, a)),
                }
                counts[r[2] as usize][op] += 1;
            }
            _ => {
                let count = size[0] * size[1];
                let depth: Vec<f32> = floats.iter().skip(3).step_by(4).copied().collect();
                let normal: Vec<f32> = floats.chunks(4).flat_map(|p| &p[..3]).copied().collect();
                let labels: Vec<[u16; 2]> = bytes
                    .chunks(4)
                    .map(|b| {
                        [
                            u16::from_le_bytes([b[0], b[1]]),
                            u16::from_le_bytes([b[2], b[3]]),
                        ]
                    })
                    .collect();
                let pairs = |i: usize| -> Vec<[f32; 2]> {
                    floats.chunks(4).map(|p| [p[0], p[i]]).collect()
                };
                let (di, radar) = (pairs(1), pairs(2));
                let wide: Vec<u16> = bytes
                    .iter()
                    .zip(bytes.iter().rev())
                    .map(|(&a, &b)| 256 * u16::from(a) + u16::from(b))
                    .collect();
                let kind = BufferKind::ALL[r[2] as usize];
                let view = match kind {
                    BufferKind::Rgba8 => View::Rgba8(&bytes),
                    BufferKind::Rgba16 => View::Rgba16(&wide),
                    BufferKind::R8 => View::R8(&bytes[..count]),
                    BufferKind::RgbdHalf4 => View::Rgbd(&floats),
                    BufferKind::Semantic => View::Semantic(&labels),
                    BufferKind::Depth => View::Depth(&depth),
                    BufferKind::Normal => View::Normal(&normal),
                    BufferKind::Di => View::Di(&di),
                    BufferKind::Radar => View::Radar(&radar),
                    other => panic!("{other:?}"),
                };
                let image = view.rgba8().unwrap();
                compare(&image, &r[3..], line);
                views += 1;
                // The same image from the bytes of a sensor buffer.
                let le = |v: &[f32]| v.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
                let elements = match kind {
                    BufferKind::R8 => bytes[..count].to_vec(),
                    BufferKind::Semantic | BufferKind::Rgba8 => bytes.clone(),
                    BufferKind::Rgba16 => wide.iter().flat_map(|v| v.to_le_bytes()).collect(),
                    BufferKind::Depth => le(&depth),
                    BufferKind::Normal => le(&normal),
                    BufferKind::Di => le(di.as_flattened()),
                    BufferKind::Radar => {
                        let v: Vec<f32> = radar
                            .iter()
                            .flat_map(|[range, a]| [*range, 0., 0., 0., 0., 0., *a, 0.])
                            .collect();
                        le(&v)
                    }
                    _ => continue,
                };
                let size = size.map(|v| v as u32);
                let meta = FrameMeta::default();
                let frame = SensorFrame::new(kind, size, elements, 1, 0., meta).unwrap();
                assert_eq!(frame.view_rgba8(), Some(image), "{line}");
            }
        }
    }
    assert_eq!(views, 8 * 9);
    assert_eq!(counts[1], [8, 8, 8, 8, 8, 8, 24, 24, 32, 32]);
    assert_eq!(counts[0], [7, 7, 7, 11, 4, 7, 0, 0, 4, 0]);
}

#[test]
fn views_of_half_floats_and_dual_scans() {
    let frame = |kind, size, bytes: Vec<u8>, meta| SensorFrame::new(kind, size, bytes, 1, 0., meta);
    let halves = |v: &[u16]| v.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>();
    let none = FrameMeta::default;
    // 1, 0.5, -1 and a distance.
    let rgbd = halves(&[0x3c00, 0x3800, 0xbc00, 0x4900]);
    let f = frame(BufferKind::RgbdHalf4, [1, 1], rgbd, none()).unwrap();
    assert_eq!(f.view_rgba8().unwrap(), [255, 128, 0, 255]);
    let wide = halves(&[0, 128, 32768, 65535]);
    let f = frame(BufferKind::Rgba16, [1, 1], wide, none()).unwrap();
    assert_eq!(f.view_rgba8().unwrap(), [0, 0, 128, 255]);
    // Strongest echoes at 2 and 4 m; the first echoes stay out.
    let dual: Vec<u8> = [2f32, 1., 1., 0.5, 4., 0., 8., 1.]
        .iter()
        .flat_map(|v| v.to_le_bytes())
        .collect();
    let meta = FrameMeta {
        dual: true,
        ..none()
    };
    let f = frame(BufferKind::Di, [2, 1], dual, meta).unwrap();
    assert_eq!(f.view_rgba8().unwrap(), [128, 255, 0, 255, 0, 0, 0, 255]);
    let f = frame(BufferKind::Xyzi, [1, 1], vec![0; 16], none()).unwrap();
    assert_eq!(f.view_rgba8(), None);
}

#[test]
fn malformed_images_are_refused() {
    for formulas in [Formulas::Cuda, Formulas::Cpu] {
        for bad in [&[][..], &[1., 2., 3.]] {
            assert!(formulas.rgba8(bad).is_none() && formulas.rgba16(bad).is_none());
            assert!(formulas.depth_gray(bad, false).is_none());
        }
        assert!(formulas.depth_rgba(&[]).is_none() && formulas.normal_rgba(&[1., 2.]).is_none());
    }
    assert!(Formulas::Cuda
        .depth_gray(&[0., 0., 0., f32::NAN], false)
        .is_none());
    assert_eq!(Formulas::Cuda.depth_gray(&[0.; 8], false), Some(vec![0, 0]));
    assert!(rgbd_image(&[0.; 5]).is_none());
    let image = [0; 8];
    assert!(resize_nearest(&image, [2, 1], 4, [0, 1]).is_none());
    assert!(resize_nearest(&image, [2, 1], 4, [MAX_RAYS + 1, 1]).is_none());
    let largest = resize_nearest(&image, [2, 1], 4, [MAX_RAYS, 1]).unwrap();
    assert_eq!(largest.len(), 4 * MAX_RAYS);
    assert!(resize_nearest(&image, [2, 1], 4, [usize::MAX, 2]).is_none());
    assert!(resize_nearest(&image, [3, 1], 4, [1, 1]).is_none());
    assert!(resize_nearest(&image, [8, 1], 0, [1, 1]).is_none());
    assert!(decimate(&image, [usize::MAX, 2], 4, 1).is_none());
    // A factor of 0 is 1, as in the constructor of the filter.
    assert_eq!(decimate(&image, [2, 1], 4, 0).as_deref(), Some(&image[..]));
    assert!(View::R8(&[]).rgba8().is_none() && View::Rgbd(&[0.; 3]).rgba8().is_none());
    assert!(View::Di(&[]).rgba8().is_none() && View::Semantic(&[]).rgba8().is_none());
}
