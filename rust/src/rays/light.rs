//! Light sources, following the `ChOptix*Light.cuh` programs.
use super::{Random, Ray, Scene, Texture};
use crate::math::Vec3;
use std::{
    f64::consts::{PI, TAU},
    sync::Arc,
};

/// A source of light. Colors are intensities and can exceed 1.
///
/// With a positive `range`, the light falls with the square of the distance
/// and has 1 % of `color` at this distance. With another range, `color` is the
/// value at 1 m. `constant` removes the loss with the distance, and for a spot
/// also the loss with the angle.
#[derive(Clone, Debug, PartialEq)]
pub enum Light {
    Point {
        position: Vec3,
        color: Vec3,
        range: f64,
        constant: bool,
    },
    /// The angles are full widths of the cone. The light starts to fall at
    /// `falloff_start` and ends at `width`.
    Spot {
        position: Vec3,
        color: Vec3,
        range: f64,
        constant: bool,
        direction: Vec3,
        falloff_start: f64,
        width: f64,
    },
    /// The angles point from the scene to the light.
    Directional {
        color: Vec3,
        elevation: f64,
        azimuth: f64,
    },
    /// A rectangle that shines along `length` × `width`, both full edges.
    Rectangle {
        position: Vec3,
        color: Vec3,
        range: f64,
        constant: bool,
        length: Vec3,
        width: Vec3,
    },
    Disk {
        position: Vec3,
        color: Vec3,
        range: f64,
        constant: bool,
        direction: Vec3,
        radius: f64,
    },
    /// The sky: columns cover the azimuth from -π to π, rows the elevation
    /// from -π/2 to π/2.
    Environment { map: Arc<Texture>, scale: f64 },
}

// Cumulated luminance of the rows, and of the texels in each row. The entries
// have 16 bits, as on the device.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Tables {
    pub rows: Vec<u16>,
    pub columns: Vec<u16>,
}

impl Tables {
    // `ChOptixScene::ComputeEnvironmentCDF`, in f32 to get the same entries.
    fn new(map: &Texture) -> Self {
        let (w, h) = (map.width(), map.height());
        let scale = |v: f32, total: f32| {
            if total > 0. {
                (v / total * 65535.) as u16
            } else {
                0
            }
        };
        let mut rows = Vec::with_capacity(h);
        let mut columns = Vec::with_capacity(w * h);
        let mut sum = 0_f32;
        for (v, row) in map.texels().chunks_exact(w).enumerate() {
            let elevation = f64::from(v as f32 / (h.max(2) - 1) as f32 - 0.5) * PI;
            let mut total = 0_f32;
            let line: Vec<f32> = (row.iter())
                .map(|texel| {
                    let [r, g, b, _] = texel.map(|c| f32::from(c) / 255.);
                    total += r * 0.2126 + g * 0.7152 + b * 0.0722;
                    total
                })
                .collect();
            columns.extend(line.iter().map(|&v| scale(v, total)));
            sum += (elevation as f32).cos() * total;
            rows.push(sum);
        }
        Self {
            rows: rows.iter().map(|&v| scale(v, sum)).collect(),
            columns,
        }
    }
}

// A light with the values that `ChOptixScene` derives from its arguments.
#[derive(Clone, Debug)]
pub(super) struct Lamp {
    pub light: Light,
    /// Intensity at 1 m relative to `color`.
    pub scale: f64,
    /// Direction to a distant light, of the axis of a spot, or of the face.
    pub normal: Vec3,
    pub area: f64,
    /// Inverse of the angle over which a spot falls, or -1.
    pub rate: f64,
    pub tables: Option<Tables>,
}

/// One direction to a light.
pub(super) struct Sample {
    pub direction: Vec3,
    /// Cosine at the surface.
    pub cosine: f64,
    /// Radiance times `cosine`.
    pub color: Vec3,
    pub density: f64,
    /// Metres to the sampled point of the light, 1e16 for a distant light.
    pub distance: f64,
}

impl Lamp {
    pub fn new(light: &Light) -> Option<Self> {
        let mut lamp = Self {
            light: light.clone(),
            scale: 1.,
            normal: Vec3::ZERO,
            area: 0.,
            rate: -1.,
            tables: None,
        };
        let (color, range) = match light {
            Light::Point { color, range, .. }
            | Light::Spot { color, range, .. }
            | Light::Rectangle { color, range, .. }
            | Light::Disk { color, range, .. } => (*color, *range),
            Light::Directional { color, .. } => (*color, 0.),
            Light::Environment { scale, .. } => (Vec3::new(*scale, 0., 0.), 0.),
        };
        if range > 0. {
            lamp.scale = 0.01 * range * range;
        }
        match light {
            Light::Point { .. } => {}
            Light::Spot {
                direction,
                falloff_start,
                width,
                ..
            } => {
                lamp.normal = direction.normalized();
                if *falloff_start < width - 1e-6 {
                    lamp.rate = 1. / (width - falloff_start);
                }
            }
            Light::Directional {
                elevation, azimuth, ..
            } => lamp.normal = crate::lidar::ray(*azimuth, *elevation),
            Light::Rectangle { length, width, .. } => {
                let face = length.cross(*width);
                lamp.area = face.norm();
                lamp.normal = face / lamp.area;
            }
            Light::Disk {
                direction, radius, ..
            } => {
                lamp.normal = direction.normalized();
                lamp.area = PI * radius * radius;
            }
            Light::Environment { map, .. } => lamp.tables = Some(Tables::new(map)),
        }
        let positive = [color.x, color.y, color.z].iter().all(|&v| v >= 0.);
        let shape = lamp.normal.is_finite() && lamp.area.is_finite() && lamp.rate.is_finite();
        (positive && color.is_finite() && lamp.scale.is_finite() && shape).then_some(lamp)
    }

    fn attenuation(&self, distance: f64, constant: bool) -> f64 {
        if constant {
            1.
        } else {
            self.scale / (distance * distance)
        }
    }

    /// Choose a point of the light and test that nothing hides it.
    /// `CheckVisibleAndSampleLight`. The test takes every surface as opaque.
    pub fn sample(
        &self,
        scene: &Scene,
        ray: &Ray,
        point: Vec3,
        normal: Vec3,
        random: &mut Random,
    ) -> Option<Sample> {
        let aim = |target: Vec3| {
            let to = target - point;
            let distance = to.norm();
            (to / distance, distance)
        };
        let far = 1e16;
        let (direction, distance, color, density) = match &self.light {
            Light::Point {
                position,
                color,
                constant,
                ..
            } => {
                let (direction, distance) = aim(*position);
                let gain = self.attenuation(distance, *constant);
                (direction, distance, *color * gain, 1.)
            }
            Light::Spot {
                position,
                color,
                constant,
                width,
                ..
            } => {
                let (direction, distance) = aim(*position);
                let gain = self.cone(direction, *width, *constant)?;
                let gain = gain * self.attenuation(distance, *constant);
                (direction, distance, *color * gain, 1.)
            }
            Light::Directional { color, .. } => (self.normal, far, *color, 1.),
            Light::Rectangle { .. } | Light::Disk { .. } => {
                let (direction, distance, density) = self.area(point, normal, random)?;
                let (color, constant) = self.face();
                let cosine = -direction.dot(self.normal);
                let gain = cosine * self.attenuation(distance, constant);
                (direction, distance, color * gain, density)
            }
            Light::Environment { map, scale } => {
                let (direction, density, uv) = self.sky(map, random);
                (direction, far, map.color(uv) * *scale, density)
            }
        };
        let cosine = normal.dot(direction);
        let dark = match self.light {
            Light::Environment { .. } => cosine <= 0. || density <= 0.,
            _ => cosine < 0.,
        };
        if dark {
            return None;
        }
        let hidden = scene.occluded(&Ray {
            origin: point,
            direction,
            far: distance,
            ..*ray
        });
        (!hidden).then_some(Sample {
            direction,
            cosine,
            color: color * cosine,
            density,
            distance,
        })
    }

    /// Direction, distance and light of a point, spot or directional light
    /// at a point of a medium; `None` for the other lights.
    pub fn punctual(&self, point: Vec3) -> Option<(Vec3, f64, Vec3)> {
        match &self.light {
            Light::Point {
                position,
                color,
                constant,
                ..
            } => {
                let to = *position - point;
                let distance = to.norm();
                Some((
                    to / distance,
                    distance,
                    *color * self.attenuation(distance, *constant),
                ))
            }
            _ => self.distant(point),
        }
    }

    /// Direction, distance and radiance of a light that is a point or far away.
    pub fn distant(&self, point: Vec3) -> Option<(Vec3, f64, Vec3)> {
        match &self.light {
            Light::Directional { color, .. } => Some((self.normal, 1e16, *color)),
            Light::Spot {
                position,
                color,
                constant,
                width,
                ..
            } => {
                let to = *position - point;
                let direction = to.normalized();
                let gain = self.cone(direction, *width, *constant)?;
                let gain = gain * self.attenuation(to.norm(), *constant);
                Some((direction, to.norm(), *color * gain))
            }
            _ => None,
        }
    }

    // The part of a spot light in a direction from the surface to the light.
    fn cone(&self, direction: Vec3, width: f64, constant: bool) -> Option<f64> {
        let angle = 2. * (-direction.dot(self.normal)).clamp(-1., 1.).acos();
        if angle > width {
            None
        } else if self.rate < 0. || constant {
            Some(1.)
        } else {
            Some((self.rate * (width - angle)).clamp(0., 1.).powi(2))
        }
    }

    fn face(&self) -> (Vec3, bool) {
        match self.light {
            Light::Rectangle {
                color, constant, ..
            }
            | Light::Disk {
                color, constant, ..
            } => (color, constant),
            _ => (Vec3::ZERO, true),
        }
    }

    // A direction to the face of an area light, from the face itself or from
    // the hemisphere of the surface, with the density of the mixture.
    fn area(&self, point: Vec3, normal: Vec3, random: &mut Random) -> Option<(Vec3, f64, f64)> {
        let center = match self.light {
            Light::Rectangle { position, .. } | Light::Disk { position, .. } => position,
            _ => return None,
        };
        let to = center - point;
        let square = to.dot(to);
        let facing = (-self.normal.dot(to / square.sqrt())).max(0.);
        let solid = self.area * facing / square;
        let share = (solid / (solid + 1.)).clamp(0.1, 0.9);
        let choose = random.uniform() < share;
        let (a, b) = (random.uniform(), random.uniform());
        let (direction, distance) = if choose {
            let target = match self.light {
                Light::Rectangle { length, width, .. } => {
                    center + (a - 0.5) * length + (b - 0.5) * width
                }
                Light::Disk { radius, .. } => {
                    let (x, y) = frame(self.normal);
                    let (r, angle) = (a.sqrt() * radius, TAU * b);
                    center + r * angle.cos() * x + r * angle.sin() * y
                }
                _ => return None,
            };
            let to = target - point;
            (to.normalized(), to.norm())
        } else {
            let direction = hemisphere(a, b, normal);
            (direction, self.hit(point, direction)?)
        };
        let cosine = normal.dot(direction);
        let facing = -self.normal.dot(direction);
        if cosine < 0. || facing < 0. {
            return None;
        }
        let from_light = distance * distance / (facing * self.area);
        let density = share * from_light + (1. - share) * cosine / PI;
        Some((direction, distance, density))
    }

    /// Range along a ray to the front or the back of an area light.
    fn hit(&self, origin: Vec3, direction: Vec3) -> Option<f64> {
        let speed = direction.dot(self.normal);
        let center = match self.light {
            Light::Rectangle { position, .. } | Light::Disk { position, .. } => position,
            _ => return None,
        };
        if speed.abs() < 1e-8 {
            return None;
        }
        let range = (center - origin).dot(self.normal) / speed;
        let offset = origin + direction * range - center;
        let inside = match self.light {
            Light::Rectangle { length, width, .. } => [length, width]
                .iter()
                .all(|edge| (offset.dot(*edge) / edge.dot(*edge)).abs() <= 0.5),
            Light::Disk { radius, .. } => offset.dot(offset) <= radius * radius,
            _ => false,
        };
        (range > 0. && inside).then_some(range)
    }

    /// The range and the color of the face of an area light on a camera ray.
    /// `CheckVisualizeNonDeltaLight`.
    pub fn visible(&self, origin: Vec3, direction: Vec3) -> Option<(f64, Vec3)> {
        let range = self.hit(origin, direction)?;
        let (color, constant) = self.face();
        let facing = (-self.normal.dot(direction)).max(0.);
        Some((range, color * (facing * self.attenuation(range, constant))))
    }

    /// Color and normal of the face of an area light.
    pub fn surface(&self) -> Option<(Vec3, Vec3)> {
        matches!(self.light, Light::Rectangle { .. } | Light::Disk { .. })
            .then(|| (self.face().0, self.normal))
    }

    // A direction with a density in proportion to the luminance of the sky.
    // The difference of two entries is negative for the first texel of all
    // rows except the first one, and the caller drops this sample.
    fn sky(&self, map: &Texture, random: &mut Random) -> (Vec3, f64, [f64; 2]) {
        let (w, h) = (map.width(), map.height());
        let Some(tables) = &self.tables else {
            return (Vec3::Z, 0., [0.; 2]);
        };
        let threshold = |random: &mut Random| (random.uniform() as f32 * 65535.) as u16;
        let search =
            |table: &[u16], value: u16| table.partition_point(|&v| v < value).min(table.len() - 1);
        let step = |table: &[u16], i: usize| {
            let previous = if i == 0 { 0 } else { table[i - 1] };
            (f64::from(table[i]) - f64::from(previous)) / 65535.
        };
        let row = search(&tables.rows, threshold(random));
        let line = &tables.columns[row * w..(row + 1) * w];
        let column = search(line, threshold(random));
        let share = step(&tables.rows, row) * step(&tables.columns, row * w + column);
        let (a, b) = (random.uniform(), random.uniform());
        let uv = [(column as f64 + a) / w as f64, (row as f64 + b) / h as f64];
        let direction = crate::lidar::ray(TAU * (uv[0] - 0.5), PI * (uv[1] - 0.5));
        (direction, share * (w * h) as f64, uv)
    }
}

// Two unit vectors that complete a basis with `normal`.
fn frame(normal: Vec3) -> (Vec3, Vec3) {
    let y = if normal.x.abs() > normal.z.abs() {
        Vec3::new(-normal.y, normal.x, 0.)
    } else {
        Vec3::new(0., -normal.z, normal.y)
    };
    let y = y.normalized();
    (normal.cross(y), y)
}

/// A direction about `normal` with a density in proportion to the cosine.
pub(super) fn hemisphere(a: f64, b: f64, normal: Vec3) -> Vec3 {
    let (x, y) = frame(normal);
    let (radius, angle) = (a.sqrt(), TAU * b);
    let (p, q) = (radius * angle.cos(), radius * angle.sin());
    p * x + q * y + (1. - p * p - q * q).max(0.).sqrt() * normal
}
