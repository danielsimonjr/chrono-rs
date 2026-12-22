// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Camera, lights and shadow cascades of one image, packed as the `View` uniform of
//! `rust/gpu/shaders/render.wgsl`.
use crate::{assets::vsg::Perspective, color::Color, geometry::Aabb, math::Vec3};
use std::f64::consts::{FRAC_PI_2, PI};

/// Number of `f32` values in the packed view.
pub const VIEW_FLOATS: usize = 2 * 16 + 4 * 4 + 4 * LIGHT_ENTRIES;
const LIGHT_ENTRIES: usize = 256;

/// Largest number of shadow cascades of all lights.
pub const MAX_CASCADES: usize = 10;

/// Convert one color channel from sRGB to linear. Chrono colors are sRGB values.
pub fn srgb_to_linear(c: f32) -> f32 {
    if c < 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// Convert one linear color channel to sRGB.
pub fn linear_to_srgb(c: f32) -> f32 {
    if c < 0.0031308 {
        c * 12.92
    } else {
        1.055 * c.powf(1. / 2.4) - 0.055
    }
}

pub(super) fn linear(c: Color) -> [f32; 3] {
    [c.r, c.g, c.b].map(srgb_to_linear)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lens {
    /// Vertical field of view in degrees.
    Perspective { fov_y_deg: f64 },
    /// Height of the image in m.
    Orthographic { height: f64 },
}

/// A camera at `eye` that looks at `target`. The defaults are those of `ChVisualSystemVSG`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub lens: Lens,
    pub near: f64,
    pub far: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            eye: Vec3::X * -10.,
            target: Vec3::ZERO,
            up: Vec3::Z,
            lens: Lens::Perspective { fov_y_deg: 40. },
            near: 0.05,
            far: 500.,
        }
    }
}

type Rows = [[f64; 4]; 4];

impl Camera {
    /// Unit vectors to the right, up and forward.
    pub fn axes(&self) -> Option<[Vec3; 3]> {
        let forward = self.target - self.eye;
        let side = forward.normalized().cross(self.up.normalized());
        if !forward.norm().is_normal()
            || !self.up.norm().is_normal()
            || side.norm() <= 32. * f64::EPSILON
        {
            return None;
        }
        let (side, forward) = (side.normalized(), forward.normalized());
        Some([side, side.cross(forward).normalized(), forward])
    }

    /// Rows of the matrix from world to clip space. Y points up and depth is reversed.
    pub fn rows(&self, aspect: f64) -> Option<Rows> {
        let [side, up, forward] = self.axes()?;
        if !(aspect > 0. && aspect.is_finite()) {
            return None;
        }
        match self.lens {
            Lens::Perspective { fov_y_deg } => {
                let view = Perspective {
                    eye: self.eye,
                    target: self.target,
                    up: self.up,
                    fov_y_deg,
                    near: self.near,
                    far: self.far,
                };
                let mut rows = view.projection(aspect)?;
                // Y of the Vulkan clip space points down.
                rows[1] = rows[1].map(|v| -v);
                Some(rows)
            }
            Lens::Orthographic { height } => {
                let depth = self.far - self.near;
                if !(height > 0. && depth > 0. && height.is_finite() && depth.is_finite()) {
                    return None;
                }
                let row =
                    |axis: Vec3, shift: f64| [axis.x, axis.y, axis.z, shift - axis.dot(self.eye)];
                let rows = [
                    row(side * (2. / (height * aspect)), 0.),
                    row(up * (2. / height), 0.),
                    row(forward * (-1. / depth), self.far / depth),
                    [0., 0., 0., 1.],
                ];
                rows.iter().flatten().all(|v| v.is_finite()).then_some(rows)
            }
        }
    }

    /// Origin of the packed positions. A camera far from the world origin gets an origin near
    /// the eye, so that single precision is sufficient for the GPU.
    pub fn origin(&self) -> Vec3 {
        if self.eye.norm_inf() <= 64. {
            return Vec3::ZERO;
        }
        Vec3::new(self.eye.x.round(), self.eye.y.round(), self.eye.z.round())
    }

    /// Pixel coordinates from the top left corner and the distance along the view direction.
    /// Points on or behind the camera plane have no projection.
    pub fn project(&self, point: Vec3, size: [u32; 2]) -> Option<([f64; 2], f64)> {
        let [w, h] = size.map(f64::from);
        let rows = self.rows(w / h)?;
        let p = [point.x, point.y, point.z, 1.];
        let [x, y, _, clip_w] = rows.map(|r| r.iter().zip(p).map(|(a, b)| a * b).sum::<f64>());
        let depth = (point - self.eye).dot(self.axes()?[2]);
        (clip_w > 0. && depth > 0.).then(|| {
            let pixel = [(x / clip_w + 1.) * 0.5 * w, (1. - y / clip_w) * 0.5 * h];
            (pixel, depth)
        })
    }

    /// Origin and unit direction of the ray through a pixel position.
    pub fn ray(&self, pixel: [f64; 2], size: [u32; 2]) -> Option<(Vec3, Vec3)> {
        let [w, h] = size.map(f64::from);
        let [side, up, forward] = self.axes()?;
        self.rows(w / h)?;
        let (x, y) = (2. * pixel[0] / w - 1., 1. - 2. * pixel[1] / h);
        Some(match self.lens {
            Lens::Perspective { fov_y_deg } => {
                let t = (0.5 * fov_y_deg.to_radians()).tan();
                let d = forward + side * (x * t * w / h) + up * (y * t);
                (self.eye, d.normalized())
            }
            Lens::Orthographic { height } => {
                let offset = side * (0.5 * x * height * w / h) + up * (0.5 * y * height);
                (self.eye + offset, forward)
            }
        })
    }
}

fn column_major(rows: &Rows, origin: Vec3) -> [f32; 16] {
    let o = [origin.x, origin.y, origin.z, 1.];
    std::array::from_fn(|i| {
        let row = &rows[i % 4];
        if i / 4 == 3 {
            row.iter().zip(o).map(|(a, b)| a * b).sum::<f64>() as f32
        } else {
            row[i / 4] as f32
        }
    })
}

/// A light source. Colors are linear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Light {
    Ambient {
        color: [f32; 3],
        intensity: f32,
    },
    /// DIRECTION is the unit vector along the rays.
    Directional {
        color: [f32; 3],
        intensity: f32,
        direction: Vec3,
        shadows: bool,
    },
    Point {
        color: [f32; 3],
        intensity: f32,
        position: Vec3,
    },
    /// The intensity falls to zero between the half angles INNER and OUTER, in rad.
    Spot {
        color: [f32; 3],
        intensity: f32,
        position: Vec3,
        direction: Vec3,
        inner: f64,
        outer: f64,
    },
}

/// The light settings of `ChVisualSystemVSG`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sun {
    /// Between 0 and 1.
    pub intensity: f32,
    /// Counterclockwise from the X axis, in rad.
    pub azimuth: f64,
    /// Above the horizontal plane, in rad.
    pub elevation: f64,
    /// The Y axis is the vertical axis.
    pub y_up: bool,
    pub shadows: bool,
}

impl Default for Sun {
    fn default() -> Self {
        Self {
            intensity: 1.,
            azimuth: 1.5 * FRAC_PI_2,
            elevation: 0.5 * FRAC_PI_2,
            y_up: false,
            shadows: false,
        }
    }
}

impl Sun {
    /// Unit vector along the rays.
    pub fn direction(&self) -> Vec3 {
        let (se, ce) = self.elevation.clamp(-FRAC_PI_2, FRAC_PI_2).sin_cos();
        let (sa, ca) = self.azimuth.clamp(0., 2. * PI).sin_cos();
        if self.y_up {
            Vec3::new(-ce * ca, -se, ce * sa)
        } else {
            Vec3::new(-ce * ca, -ce * sa, -se)
        }
    }

    /// The lights of `ChVisualSystemVSG::Initialize`. With shadows, a second light that moves
    /// with the camera brightens the dark sides.
    pub fn lights(&self, camera: &Camera) -> Vec<Light> {
        let intensity = self.intensity.clamp(0., 1.);
        let white = [1.; 3];
        let mut lights = vec![
            Light::Ambient {
                color: white,
                intensity: 0.1 * intensity,
            },
            Light::Directional {
                color: white,
                intensity: if self.shadows {
                    0.8 * intensity
                } else {
                    linear_to_srgb(intensity)
                },
                direction: self.direction(),
                shadows: self.shadows,
            },
        ];
        if self.shadows {
            if let Some([right, up, forward]) = camera.axes() {
                // The C++ gives this direction in camera axes. It has another sign of the last
                // component for a vertical Y axis.
                let mut d = self.direction();
                if self.y_up {
                    d.z = -d.z;
                }
                lights.push(Light::Directional {
                    color: white,
                    intensity: 0.2 * intensity,
                    direction: right * d.x + up * d.y - forward * d.z,
                    shadows: false,
                });
            }
        }
        lights
    }
}

/// Shadow maps of the directional lights.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shadows {
    /// Maps for each light. Each map covers one part of the view depth.
    pub cascades: usize,
    /// Width and height of a map in texels.
    pub size: u32,
    /// Distance in m that a surface moves along its normal before the comparison.
    pub bias: f64,
    /// Largest distance from the camera with shadows, in m.
    pub distance: f64,
}

impl Default for Shadows {
    fn default() -> Self {
        Self {
            cascades: 4,
            size: 2048,
            bias: 0.002,
            distance: 500.,
        }
    }
}

/// All settings of one image.
#[derive(Clone, Debug, PartialEq)]
pub struct View {
    pub camera: Camera,
    /// Width and height in pixels.
    pub size: [u32; 2],
    pub lights: Vec<Light>,
    pub shadows: Shadows,
    /// sRGB color of the empty image.
    pub background: Color,
    /// Vertex colors are sRGB values. Without this flag the shader uses them unchanged.
    pub decode: bool,
}

impl View {
    /// A view with the lights of `ChVisualSystemVSG`. The background is that of `ChVisualSystem`.
    pub fn new(camera: Camera, size: [u32; 2], sun: Sun) -> Self {
        Self {
            lights: sun.lights(&camera),
            camera,
            size,
            shadows: Shadows::default(),
            background: Color::new(0.1, 0.2, 0.3),
            decode: true,
        }
    }

    pub(super) fn aspect(&self) -> f64 {
        f64::from(self.size[0]) / f64::from(self.size[1])
    }

    fn valid(&self) -> bool {
        let Shadows {
            cascades,
            size,
            bias,
            distance,
        } = self.shadows;
        let finite = |color: [f32; 3], intensity: f32| {
            color.iter().all(|c| c.is_finite() && *c >= 0.) && intensity.is_finite()
        };
        self.size.iter().all(|n| (1..=8192).contains(n))
            && (1..=MAX_CASCADES).contains(&cascades)
            && (16..=8192).contains(&size)
            && bias.is_finite()
            && distance > 0.
            && self.lights.iter().all(|light| match *light {
                Light::Ambient { color, intensity } => finite(color, intensity),
                Light::Directional {
                    color,
                    intensity,
                    direction,
                    ..
                } => finite(color, intensity) && (direction.norm() - 1.).abs() < 1e-6,
                Light::Point {
                    color,
                    intensity,
                    position,
                } => finite(color, intensity) && position.is_finite(),
                Light::Spot {
                    color,
                    intensity,
                    position,
                    direction,
                    inner,
                    outer,
                } => {
                    finite(color, intensity)
                        && position.is_finite()
                        && (direction.norm() - 1.).abs() < 1e-6
                        && (0.0..outer).contains(&inner)
                        && outer <= PI
                }
            })
    }

    /// The view uniform, then one view uniform for each shadow map. CASTERS bounds all objects
    /// that throw shadows.
    pub(super) fn pack(&self, casters: Aabb) -> Option<(Vec<f32>, Vec<Vec<f32>>)> {
        if !self.valid() {
            return None;
        }
        let origin = self.camera.origin();
        let rows = self.camera.rows(self.aspect())?;
        let [right, up, forward] = self.camera.axes()?;
        let single = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
        let mut out = Vec::with_capacity(VIEW_FLOATS);
        out.extend(column_major(&rows, origin));
        // The projection of directions: move the eye to the origin.
        let mut sky = rows;
        for row in &mut sky {
            row[3] += row[0] * self.camera.eye.x
                + row[1] * self.camera.eye.y
                + row[2] * self.camera.eye.z;
        }
        out.extend(column_major(&sky, Vec3::ZERO));
        out.extend(match self.camera.lens {
            Lens::Perspective { .. } => {
                let [x, y, z] = single(self.camera.eye - origin);
                [x, y, z, 1.]
            }
            Lens::Orthographic { .. } => {
                let [x, y, z] = single(-forward);
                [x, y, z, 0.]
            }
        });
        for (axis, n) in [right, up].into_iter().zip(self.size) {
            out.extend(single(axis));
            out.push(n as f32);
        }
        out.extend([f32::from(self.decode), 0., 0., 0.]);

        let kind = |light: &Light| match light {
            Light::Ambient { .. } => 0,
            Light::Directional { .. } => 1,
            Light::Point { .. } => 2,
            Light::Spot { .. } => 3,
        };
        let mut lights = self.lights.clone();
        lights.sort_by_key(kind);
        let mut counts = [0.; 4];
        for light in &lights {
            counts[kind(light)] += 1.;
        }
        let first = out.len();
        out.extend(counts);
        let mut maps = vec![];
        for light in lights {
            let entry = |out: &mut Vec<f32>, v: [f32; 3], w: f32| {
                out.extend(v);
                out.push(w);
            };
            match light {
                Light::Ambient { color, intensity } => entry(&mut out, color, intensity),
                Light::Point {
                    color,
                    intensity,
                    position,
                } => {
                    entry(&mut out, color, intensity);
                    entry(&mut out, single(position - origin), 0.);
                }
                Light::Spot {
                    color,
                    intensity,
                    position,
                    direction,
                    inner,
                    outer,
                } => {
                    entry(&mut out, color, intensity);
                    entry(&mut out, single(position - origin), inner.cos() as f32);
                    entry(&mut out, single(direction), outer.cos() as f32);
                    entry(&mut out, [0.; 3], 0.);
                }
                Light::Directional {
                    color,
                    intensity,
                    direction,
                    shadows,
                } => {
                    entry(&mut out, color, intensity);
                    entry(&mut out, single(direction), 0.);
                    let cascades = if shadows && !casters.is_inverted() {
                        self.cascades(direction, casters)?
                    } else {
                        vec![]
                    };
                    let bias = self.shadows.bias as f32;
                    entry(&mut out, [cascades.len() as f32, bias, 0.], 0.);
                    for (rows, texel) in cascades {
                        let mut map = vec![0.; VIEW_FLOATS];
                        map[..16].copy_from_slice(&column_major(&rows, origin));
                        maps.push(map);
                        // From clip space to the texture, whose first row is the top row.
                        let mut texture = rows;
                        for i in 0..4 {
                            texture[0][i] = 0.5 * (rows[0][i] + rows[3][i]);
                            texture[1][i] = 0.5 * (rows[3][i] - rows[1][i]);
                        }
                        out.extend(column_major(&texture, origin));
                        entry(&mut out, [texel as f32, 0., 0.], 0.);
                        out.extend([0.; 12]);
                    }
                }
            }
        }
        if maps.len() > MAX_CASCADES || out.len() > first + 4 * LIGHT_ENTRIES {
            return None;
        }
        out.resize(VIEW_FLOATS, 0.);
        out.iter().all(|v| v.is_finite()).then_some((out, maps))
    }

    /// Orthographic matrices with a depth of 0 near the light, and the texel size of each map.
    ///
    /// The view depth is divided halfway between equal parts and equal ratios. Each map covers
    /// a sphere around its part, so its scale does not depend on the view direction. The map
    /// moves in steps of one texel, which keeps the edges of the shadows still.
    fn cascades(&self, direction: Vec3, casters: Aabb) -> Option<Vec<(Rows, f64)>> {
        let camera = &self.camera;
        let [side, up, forward] = camera.axes()?;
        let corners: [Vec3; 8] = std::array::from_fn(|i| {
            let pick = |bit: usize, a: f64, b: f64| if i & bit == 0 { a } else { b };
            Vec3::new(
                pick(1, casters.min.x, casters.max.x),
                pick(2, casters.min.y, casters.max.y),
                pick(4, casters.min.z, casters.max.z),
            )
        });
        let range = |axis: Vec3| {
            let at = corners.map(|p| p.dot(axis));
            at.iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &v| {
                    (a.min(v), b.max(v))
                })
        };
        // Shadows fall only on the part of the view that holds objects.
        let last = (range(forward).1 - camera.eye.dot(forward)).min(self.shadows.distance);
        let near = camera.near;
        let far = last.min(camera.far).max(near * 2.);
        let n = self.shadows.cascades;
        let split = |i: usize| {
            let t = i as f64 / n as f64;
            0.5 * (near * (far / near).powf(t) + near + (far - near) * t)
        };
        let mut u = direction.cross(Vec3::Z);
        if u.norm() < 1e-3 {
            u = direction.cross(Vec3::X);
        }
        let u = u.normalized();
        let v = direction.cross(u).normalized();
        let (first, end) = range(direction);
        let margin = 1e-3 * (end - first).max(1e-3);
        let (first, end) = (first - margin, end + margin);
        let half = |d: f64| match camera.lens {
            Lens::Perspective { fov_y_deg } => {
                let t = d * (0.5 * fov_y_deg.to_radians()).tan();
                (t * self.aspect(), t)
            }
            Lens::Orthographic { height } => (0.5 * height * self.aspect(), 0.5 * height),
        };
        Some(
            (0..n)
                .map(|i| {
                    let (d0, d1) = (split(i), split(i + 1));
                    let points: Vec<Vec3> = [d0, d1]
                        .into_iter()
                        .flat_map(|d| {
                            let (x, y) = half(d);
                            [(x, y), (-x, y), (x, -y), (-x, -y)]
                                .map(|(x, y)| camera.eye + forward * d + side * x + up * y)
                        })
                        .collect();
                    let center = camera.eye + forward * (0.5 * (d0 + d1));
                    let radius = points
                        .iter()
                        .map(|&p| (p - center).norm())
                        .fold(0., f64::max);
                    // One texel on each side stays free for the filter.
                    let texels = f64::from(self.shadows.size);
                    let texel = 2. * radius / (texels - 2.);
                    let snap = |axis: Vec3| (center.dot(axis) / texel).floor() * texel;
                    let scale = 2. / (texel * texels);
                    let row = |axis: Vec3, shift: f64| [axis.x, axis.y, axis.z, shift];
                    let depth = 1. / (end - first);
                    let rows = [
                        row(u * scale, -snap(u) * scale),
                        row(v * scale, -snap(v) * scale),
                        row(direction * depth, -first * depth),
                        [0., 0., 0., 1.],
                    ];
                    (rows, texel)
                })
                .collect(),
        )
    }
}
