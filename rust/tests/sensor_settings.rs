//! The state of the ray-traced sensors after their constructors and setters,
//! against sensor-settings.csv of src/tests/rust/sensor-graph.sh.
use chrono_rs::{
    camera::{Lens, PhysCamera, PhysControl, PhysFilters, PhysGains, PhysModel, PhysNoise},
    image::physical::Curve,
    lidar::{Beam, BeamShape, Lidar, ReturnMode, MAX_RAYS},
    math::{Frame, Quat, Vec3},
    physics::Body,
    radar::Radar,
    rays::Integrator,
    sensor::{
        ray::{
            CameraSensor, LensModel, LensSettings, PhysCameraSensor, RaySettings, Rendering,
            Setting, SurfaceSensor,
        },
        BufferKind, Filter, FilterKind, ManagedSensor, RenderedSensor, SensorClass, SensorManager,
    },
};

const K: [f32; 3] = [0.08, -0.02, 0.004];
const INTEGRATORS: [Integrator; 6] = [
    Integrator::Path,
    Integrator::Volumetric,
    Integrator::Transient,
    Integrator::TimeGated,
    Integrator::MiTransient,
    Integrator::Legacy,
];
const MODES: [ReturnMode; 5] = [
    ReturnMode::Strongest,
    ReturnMode::Mean,
    ReturnMode::First,
    ReturnMode::Last,
    ReturnMode::Dual,
];

struct Row {
    class: usize,
    case: usize,
    step: usize,
    // Width, height, rate, lag and window.
    base: Vec<f64>,
    filters: Vec<(String, String)>,
    values: Vec<f64>,
}

fn rows() -> Vec<Row> {
    include_str!("sensor-settings.csv")
        .lines()
        .map(|line| {
            let f: Vec<&str> = line.split(',').collect();
            let numbers = |r: &[&str]| r.iter().map(|v| v.parse().unwrap()).collect::<Vec<f64>>();
            let head = numbers(&f[..3]);
            Row {
                class: head[0] as usize,
                case: head[1] as usize,
                step: head[2] as usize,
                base: numbers(&f[3..8]),
                filters: f[8]
                    .split(';')
                    .filter(|v| !v.is_empty())
                    .map(|v| v.split_once(':').unwrap())
                    .map(|(a, b)| (a.to_owned(), b.to_owned()))
                    .collect(),
                values: numbers(&f[9..]),
            }
        })
        .collect()
}

fn sensor(rate: f32, settings: RaySettings) -> RenderedSensor {
    RenderedSensor::with_settings(0, rate, Frame::IDENTITY, 0., settings).unwrap()
}

fn camera(width: u32, height: u32, h_fov: f32, model: LensModel, r: Rendering) -> RaySettings {
    RaySettings::Camera(CameraSensor {
        width,
        height,
        h_fov,
        lens: LensSettings::new(model),
        rendering: r,
    })
}

fn surface(width: u32, height: u32, h_fov: f32, model: LensModel, max: f32) -> SurfaceSensor {
    SurfaceSensor {
        width,
        height,
        h_fov,
        lens: LensSettings::new(model),
        max_depth: max,
    }
}

fn phys(
    rate: f32,
    size: [u32; 2],
    lens: Lens,
    f: PhysFilters,
    blur: bool,
    r: Rendering,
) -> RenderedSensor {
    let camera = PhysCamera::new(size[0], size[1], lens, f, blur, rate).unwrap();
    sensor(
        rate,
        RaySettings::PhysCamera(PhysCameraSensor::new(camera, r).unwrap()),
    )
}

// The sensor of a case at its step 0.
fn build(class: usize, case: usize) -> RenderedSensor {
    let size = [64, 48];
    let far = SurfaceSensor::FAR;
    match (class, case) {
        (5, 0) => sensor(
            30.,
            camera(64, 48, 1.408, LensModel::Pinhole, Rendering::CAMERA),
        ),
        (5, 1) => {
            let r = Rendering {
                sample_factor: 3,
                use_gi: true,
                use_denoiser: true,
                integrator: Integrator::Path,
                gamma: 1.5,
                use_fog: true,
            };
            sensor(12.5, camera(80, 45, 0.9, LensModel::FovLens, r))
        }
        (5, 9) => sensor(10., camera(4, 3, 1., LensModel::Pinhole, Rendering::CAMERA)),
        (6, 0) => phys(
            20.,
            size,
            Lens::Pinhole,
            PhysFilters::default(),
            false,
            Rendering::PHYS_CAMERA,
        ),
        (6, 1) => {
            let r = Rendering {
                sample_factor: 2,
                use_gi: true,
                use_denoiser: true,
                integrator: Integrator::Path,
                gamma: 1.25,
                use_fog: true,
            };
            let all = PhysFilters {
                defocus: true,
                vignetting: true,
                aggregator: true,
                noise: true,
                response: true,
            };
            phys(4., [80, 45], Lens::Radial([0.; 3]), all, true, r)
        }
        (6, _) => {
            let f = PhysFilters {
                defocus: case == 2,
                vignetting: case == 3,
                aggregator: case == 4,
                noise: case == 5,
                response: case == 6,
            };
            phys(10., [8, 6], Lens::Fov, f, false, Rendering::PHYS_CAMERA)
        }
        (7, 0) => {
            let far = SurfaceSensor::DEFAULT_MAX_DEPTH;
            sensor(
                30.,
                RaySettings::Depth(surface(64, 48, 1.408, LensModel::Pinhole, far)),
            )
        }
        (7, 1) => sensor(
            5.,
            RaySettings::Depth(surface(40, 30, 0.9, LensModel::Radial, 25.)),
        ),
        (8, 0) => sensor(
            30.,
            RaySettings::Normal(surface(64, 48, 1.408, LensModel::Pinhole, far)),
        ),
        (8, 1) => {
            let mut s = sensor(
                5.,
                RaySettings::Normal(surface(40, 30, 0.9, LensModel::FovLens, far)),
            );
            assert!(s.set(Setting::Radial(K)));
            s
        }
        (9, 0) => {
            let s = surface(64, 48, 1.408, LensModel::Pinhole, far);
            sensor(30., RaySettings::Segmentation(s))
        }
        (9, 1) => {
            let s = surface(40, 30, 0.9, LensModel::Radial, far);
            let mut s = sensor(5., RaySettings::Segmentation(s));
            assert!(s.set(Setting::Radial(K)));
            s
        }
        (10, 0) => {
            let [fov, up, near] = [std::f32::consts::TAU, 0.2618_f32, 1e-3].map(f64::from);
            let lidar = Lidar::new(90, 30, fov, -up, up, near, 100.).unwrap();
            // The defaults of the constructor are f32.
            let beam = Beam {
                horizontal: f64::from(0.003_f32),
                vertical: f64::from(0.003_f32),
                ..Beam::default()
            };
            sensor(5., RaySettings::Lidar(lidar, beam))
        }
        (10, _) => {
            let i = case - 1;
            let [up, down, near] = [0.3_f32, -0.1, 0.05].map(f64::from);
            let lidar = Lidar::new(8 + i, 4, 1.5, down, up, near, 40.).unwrap();
            let beam = Beam {
                sample_radius: 1 + i,
                horizontal: f64::from(0.004_f32),
                vertical: f64::from(0.002_f32),
                shape: [BeamShape::Rectangular, BeamShape::Elliptical][i % 2],
                mode: MODES[i],
                compiled_quirks: false,
            };
            sensor(10., RaySettings::Lidar(lidar, beam))
        }
        (11, 0) => {
            let near = f64::from(1e-3_f32);
            sensor(
                5.,
                RaySettings::Radar(Radar::new(100, 50, 2., 0.5, near, 100.).unwrap()),
            )
        }
        (11, 1) => {
            let v = f64::from(0.4_f32);
            sensor(
                7.,
                RaySettings::Radar(Radar::new(16, 9, 1.25, v, 0.25, 60.).unwrap()),
            )
        }
        // ChVulkanCameraSensor is the camera without the other options.
        (12, 0) => build(5, 0),
        (12, 1) => {
            let r = Rendering {
                sample_factor: 3,
                gamma: 1.5,
                ..Rendering::CAMERA
            };
            sensor(12.5, camera(80, 45, 0.9, LensModel::Pinhole, r))
        }
        _ => panic!("no case {class} {case}"),
    }
}

// The setter between two steps of a case.
fn step(s: &mut RenderedSensor, class: usize, step: usize) -> bool {
    s.set(match (class, step) {
        (12, 1) => Setting::HFov(1.2),
        (12, 2) => Setting::Gamma(2.4),
        (12, 3) => Setting::SampleFactor(2),
        (_, 1) => Setting::Radial(K),
        (5, 2) => Setting::LensModel(LensModel::Radial),
        (5, 3) => Setting::Gamma(2.4),
        (5, 4) => Setting::SampleFactor(2),
        (5, 5) => Setting::UseFog(false),
        (5, 6) => Setting::LensModel(LensModel::Pinhole),
        (6, 2) => Setting::Control(PhysControl {
            f_number: 2.8,
            exposure_time: 0.01,
            iso: 400.,
            focal_length: 0.02,
            focus_distance: 5.,
        }),
        (6, 3) => Setting::Model(PhysModel {
            sensor_width: 0.02,
            pixel_size: 4e-6,
            max_scene_light: 300.,
            efficiencies: [0.5, 0.6, 0.7],
            gains: PhysGains {
                defocus_gain: 3.,
                defocus_bias: 0.5,
                vignetting_gain: 1.5,
                aggregator_gain: 2e7,
                curve: Curve::Gamma(0.8),
                response_gains: [1., 1.5, 2.],
                response_biases: [0.1, 0.2, 0.3],
            },
            noise: PhysNoise {
                dark_currents: [1., 2., 3.],
                gains: [0.1, 0.2, 0.3],
                read_noise: [0.5, 0.6, 0.7],
                fpn_seed: 99,
            },
        }),
        (6, 4) => Setting::Control(PhysControl {
            f_number: 1.4,
            exposure_time: 1.,
            iso: 100.,
            focal_length: 0.03,
            focus_distance: 2.,
        }),
        (7, 2) => Setting::MaxDepth(12.5),
        _ => panic!("no step {class} {step}"),
    })
}

fn lens_values(lens: &LensSettings) -> Vec<f32> {
    let mut v = vec![lens.model() as u8 as f32];
    v.extend(lens.parameters());
    v
}

fn rendering_values(r: &Rendering) -> Vec<f32> {
    let flag = |b| f32::from(u8::from(b));
    let integrator = INTEGRATORS.iter().position(|i| *i == r.integrator).unwrap();
    vec![
        flag(r.use_denoiser),
        flag(r.use_gi),
        integrator as f32,
        r.gamma,
        r.sample_factor as f32,
        flag(r.use_fog),
    ]
}

// The values of a row, without the intrinsic matrix of the cameras.
fn values(s: &RenderedSensor, bodies: &[Body]) -> Vec<f64> {
    let wide = |v: Vec<f32>| v.into_iter().map(f64::from).collect::<Vec<f64>>();
    match s.settings().unwrap() {
        RaySettings::Camera(c) => wide(
            [
                vec![c.h_fov],
                lens_values(&c.lens),
                c.lens.distortion().to_vec(),
                rendering_values(&c.rendering),
            ]
            .concat(),
        ),
        RaySettings::PhysCamera(c) => {
            let (p, m) = (c.camera().control(), c.camera().model());
            let (g, n) = (m.gains, m.noise);
            let (gamma, curve) = match g.curve {
                Curve::Gamma(v) => (v, 0.),
                Curve::Sigmoid => (1., 1.),
                Curve::Linear => (1., 2.),
            };
            wide(
                [
                    vec![c.camera().fov()],
                    lens_values(c.lens()),
                    c.lens().distortion().to_vec(),
                    rendering_values(&c.rendering),
                    vec![
                        p.f_number,
                        p.exposure_time,
                        p.iso,
                        p.focal_length,
                        p.focus_distance,
                    ],
                    vec![m.sensor_width, m.pixel_size, m.max_scene_light],
                    vec![
                        g.defocus_gain,
                        g.defocus_bias,
                        g.vignetting_gain,
                        g.aggregator_gain,
                    ],
                    [g.response_gains, g.response_biases].concat(),
                    vec![gamma, curve],
                    [n.dark_currents, n.gains, n.read_noise].concat(),
                    vec![n.fpn_seed as f32],
                ]
                .concat(),
            )
        }
        RaySettings::Depth(c) => {
            wide([vec![c.h_fov], lens_values(&c.lens), vec![c.max_depth]].concat())
        }
        RaySettings::Normal(c) | RaySettings::Segmentation(c) => {
            wide([vec![c.h_fov], lens_values(&c.lens)].concat())
        }
        RaySettings::Lidar(l, b) => vec![
            l.h_fov(),
            l.max_elevation(),
            l.min_elevation(),
            l.far(),
            l.near(),
            f64::from(b.shape as u8),
            b.sample_radius as f64,
            b.horizontal,
            b.vertical,
            MODES.iter().position(|m| *m == b.mode).unwrap() as f64,
            b.mode.returns_per_beam() as f64 - 1.,
        ],
        RaySettings::Radar(r) => {
            let (v, w) = s.parent_velocities(bodies).unwrap();
            vec![
                r.h_fov(),
                r.v_fov(),
                r.far(),
                r.near(),
                v.x,
                v.y,
                v.z,
                w.x,
                w.y,
                w.z,
            ]
        }
    }
}

fn class_name(kind: FilterKind) -> &'static str {
    match kind {
        FilterKind::Access(BufferKind::Depth) => "Depth",
        FilterKind::Access(BufferKind::Normal) => "Normal",
        FilterKind::ImageHalf4ToRgba8 => "ChFilterImageHalf4ToRGBA8",
        FilterKind::ImageHalf4ToRgba16 => "ChFilterImageHalf4ToRGBA16",
        FilterKind::RgbdHalf4ToImageHalf4 => "ChFilterRGBDHalf4ToImageHalf4",
        FilterKind::DepthToRgba8 => "ChFilterDepthToRGBA8",
        FilterKind::NormalToRgba8 => "ChFilterNormalToRGBA8",
        FilterKind::LidarReduce => "ChFilterLidarReduce",
        FilterKind::PhysCameraDefocusBlur => "ChFilterPhysCameraDefocusBlur",
        FilterKind::PhysCameraVignetting => "ChFilterPhysCameraVignetting",
        FilterKind::PhysCameraAggregator => "ChFilterPhysCameraAggregator",
        FilterKind::PhysCameraNoise => "ChFilterPhysCameraNoise",
        FilterKind::PhysCameraExpsrToDv => "ChFilterPhysCameraExpsrToDV",
        other => panic!("{other:?}"),
    }
}

fn compare(s: &RenderedSensor, row: &Row, bodies: &[Body]) {
    let context = format!("{},{},{}", row.class, row.case, row.step);
    let base = s.base();
    let (w, h) = s.settings().unwrap().launch_size();
    let state = [base.update_rate(), base.lag(), base.collection_window()].map(f64::from);
    assert_eq!([w as f64, h as f64], row.base[..2], "{context}");
    assert_eq!(state, row.base[2..], "{context}");
    if row.class == 12 {
        // The Vulkan render filter converts the image itself: its sensor has
        // no filter where the OptiX camera places the RGBA8 conversion.
        let Some(RaySettings::Camera(c)) = s.settings() else {
            panic!("{context}")
        };
        let r = c.rendering;
        let actual = [c.h_fov, r.gamma, r.sample_factor as f32].map(f64::from);
        assert!(row.filters.is_empty());
        assert_eq!(actual[..], row.values, "{context}");
        return;
    }
    let list: Vec<&Filter> = base.filter_list().collect();
    assert_eq!(list.len(), row.filters.len(), "{context}");
    for (f, (class, name)) in list.iter().zip(&row.filters) {
        assert_eq!(class_name(f.kind()), class, "{context}");
        // The OptiX build keeps an empty default name.
        let name = if name.is_empty() {
            f.kind().default_name()
        } else {
            name
        };
        assert_eq!(f.name(), name, "{context}");
    }
    let mut expected = row.values.clone();
    let matrix = match s.settings().unwrap() {
        RaySettings::Camera(c) => c.color_camera().unwrap().intrinsic_matrix(true),
        RaySettings::PhysCamera(c) => c.camera().intrinsic_matrix(true),
        _ => None,
    };
    let mut actual = values(s, bodies);
    if let Some(k) = matrix {
        // The tangent and arc tangent of the C++ math library may differ in
        // the last bit, as in camera_intrinsics.rs.
        for (a, e) in k.as_flattened().iter().zip(expected.drain(20..29)) {
            assert!(
                (f64::from(*a) - e).abs() <= 2. * f64::from(f32::EPSILON) * e.abs(),
                "{context}: {a} {e}"
            );
        }
    }
    if row.class == 6 {
        let (a, e) = (actual.remove(0), expected.remove(0));
        assert!(
            (a - e).abs() <= 2. * f64::from(f32::EPSILON) * e,
            "{context}: {a} {e}"
        );
    }
    assert_eq!(actual, expected, "{context}");
}

#[test]
fn settings_match_the_sensor_classes() {
    let mut body = Body::new(1., Vec3::splat(1.)).unwrap();
    body.velocity = Vec3::new(1.5, -2.25, 0.125);
    body.angular_velocity = Vec3::new(0.5, -0.75, 2.);
    let bodies = [body];
    let rows = rows();
    assert_eq!(rows.len(), 100);
    let mut current: Option<RenderedSensor> = None;
    for row in &rows {
        if row.step == 0 {
            current = Some(build(row.class, row.case));
        }
        let s = current.as_mut().unwrap();
        if (row.class, row.case) == (5, 9) {
            let k = [12, 13, 14].map(|i| row.values[i - 1] as f32);
            assert!(s.set(Setting::Radial(k)), "{k:?}");
        } else if row.step > 0 {
            assert!(step(s, row.class, row.step), "{},{}", row.class, row.step);
        }
        compare(s, row, &bodies);
        // The rays of a physics-based camera take the lens of its settings.
        if let Some(RaySettings::PhysCamera(c)) = s.settings() {
            assert_eq!(c.camera().lens(), c.lens().lens());
        }
    }
    assert!(build(11, 0).parent_velocities(&[]).is_none());
}

#[test]
fn refused_settings_leave_the_sensor_unchanged() {
    let mut s = build(5, 1);
    let old = s.clone();
    let bad = [
        Setting::HFov(0.),
        Setting::HFov(f32::NAN),
        Setting::Gamma(0.),
        Setting::Gamma(f32::NAN),
        Setting::Gamma(f32::INFINITY),
        Setting::SampleFactor(0),
        Setting::SampleFactor(u32::MAX),
        Setting::Radial([f32::NAN, 0., 0.]),
        Setting::Radial([1e30, 0., 0.]),
        Setting::MaxDepth(5.),
        Setting::Control(PhysControl::default()),
        Setting::Model(PhysModel::default()),
    ];
    for setting in bad {
        assert!(!s.set(setting), "{setting:?}");
        assert_eq!(s, old, "{setting:?}");
    }
    // Zero coefficients of a constructor stay unset: 0, not -0.
    let radial = camera(4, 4, 1., LensModel::Radial, Rendering::CAMERA);
    let zero = [radial.lens(), build(6, 1).settings().unwrap().lens()]
        .map(|l| l.unwrap().parameters()[0].to_bits());
    assert_eq!(zero, [0, 0]);
    // A radial lens that folds the corner ray is refused when it becomes active.
    assert!(s.set(Setting::Radial([30., 0., 0.])));
    assert!(!s.set(Setting::LensModel(LensModel::Radial)));
    assert_eq!(
        s.settings().unwrap().lens().unwrap().model(),
        LensModel::FovLens
    );
    // Classes without the setter.
    for class in [7, 8, 9, 10, 11] {
        let mut s = build(class, 0);
        assert!(!s.set(Setting::Gamma(1.)) && !s.set(Setting::LensModel(LensModel::Radial)));
        assert_eq!(s.set(Setting::MaxDepth(5.)), class == 7);
        assert!(!s.set(Setting::MaxDepth(1e-4)) && !s.set(Setting::MaxDepth(f32::NAN)));
        assert_eq!(s.set(Setting::Radial(K)), class < 10);
    }
    let make = |settings| RenderedSensor::with_settings(0, 10., Frame::IDENTITY, 0., settings);
    let pinhole = LensModel::Pinhole;
    assert!(make(camera(0, 4, 1., pinhole, Rendering::CAMERA)).is_none());
    assert!(make(camera(1 << 16, 1 << 16, 1., pinhole, Rendering::CAMERA)).is_none());
    assert!(make(camera(4, 4, 4., pinhole, Rendering::CAMERA)).is_none());
    let lidar = Lidar::new(1 << 10, 1 << 10, 1., 0., 0., 0., 1.).unwrap();
    for sample_radius in [0, 2, usize::MAX] {
        let beam = Beam {
            sample_radius,
            ..Beam::default()
        };
        assert!(make(RaySettings::Lidar(lidar, beam)).is_none());
    }
    // The largest image, the largest lidar, and one row above.
    for (rows, valid) in [(1 << 10, true), ((1 << 10) + 1, false)] {
        let image = camera(1 << 11, rows, 1., pinhole, Rendering::CAMERA);
        assert_eq!(make(image).is_some(), valid);
        let lidar = Lidar::new(1 << 11, rows as usize, 1., 0., 0., 0., 1.);
        assert_eq!(lidar.is_some(), valid);
    }
    let rows = MAX_RAYS / 9;
    for (rows, valid) in [(rows, true), (rows + 1, false)] {
        let lidar = Lidar::new(1, rows, 1., 0., 0., 0., 1.).unwrap();
        let beam = Beam {
            sample_radius: 2,
            ..Beam::default()
        };
        assert_eq!(make(RaySettings::Lidar(lidar, beam)).is_some(), valid);
    }
    let bad_rate =
        RenderedSensor::with_settings(0, 0., Frame::IDENTITY, 0., *s.settings().unwrap());
    assert!(bad_rate.is_none());
    // A sensor of the plain constructor has no settings to set.
    let mut plain = RenderedSensor::new(SensorClass::Camera, s.base().clone()).unwrap();
    assert!(plain.settings().is_none() && !plain.set(Setting::Gamma(1.)));
}

// The body and the offset pose of the constructors.
#[test]
fn constructors_keep_the_body_and_the_offset() {
    let offset = Frame {
        position: Vec3::new(1., -2., 0.5),
        rotation: Quat::from_axis_angle(Vec3::new(0., 0., 1.), 0.3),
    };
    for class in 5..12 {
        let settings = *build(class, usize::from(class != 6)).settings().unwrap();
        let s = RenderedSensor::with_settings(7, 25., offset, 0.5, settings).unwrap();
        assert_eq!(s.base().parent(), 7);
        assert_eq!(s.base().offset_pose(), offset);
        assert_eq!(s.base().update_rate(), 25.);
    }
}

// The filters of the constructors make a valid graph in the manager, and the
// setters still work there.
#[test]
fn constructed_sensors_join_a_manager() {
    let mut m = SensorManager::new().unwrap();
    for class in 5..12 {
        let s = build(class, usize::from(class != 6));
        let i = m.add_sensor(ManagedSensor::Rendered(s)).unwrap();
        let r = m.rendered_sensor_mut(i).unwrap();
        assert_eq!(r.set(Setting::Radial([0.01, 0., 0.])), class < 10);
        let indices: Vec<u32> = r
            .base()
            .filter_list()
            .map(Filter::rng_stream_index)
            .collect();
        assert_eq!(indices, (0..indices.len() as u32).collect::<Vec<_>>());
    }
    assert!(m.rendered_sensor_mut(7).is_none());
}
