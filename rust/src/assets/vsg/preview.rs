use super::{
    camera::{clip, mvp, Vertex},
    Perspective, RenderedFrame, Scene,
};

type Point = [f64; 2];

fn edge(a: Point, b: Point, p: Point) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}

fn covers(a: Point, b: Point, w: f64) -> bool {
    // Top-left convention in a positive-height Vulkan viewport.
    w > 0. || (w == 0. && (b[1] < a[1] || (b[1] == a[1] && b[0] > a[0])))
}

#[derive(Clone, Copy)]
struct Sample {
    xy: Point,
    raster: Point,
    depth: f64,
    inv_w: f64,
    color: [f64; 4],
}

impl Sample {
    fn project(v: Vertex, size: [usize; 2], perspective: bool) -> Option<Self> {
        let [x, y, z, w] = v.p;
        if w <= 0. {
            return None;
        }
        let xy = [
            (x / w + 1.) * 0.5 * size[0] as f64,
            (y / w + 1.) * 0.5 * size[1] as f64,
        ];
        // llvmpipe snaps coverage to an 8-bit subpixel grid. Interpolation
        // still uses the original positions and homogeneous weights.
        let raster = if perspective {
            xy.map(|a| (a * 256.).round_ties_even() / 256.)
        } else {
            xy
        };
        Some(Self {
            xy,
            raster,
            depth: z / w,
            inv_w: 1. / w,
            color: v.color,
        })
    }
}

struct Target {
    size: [usize; 2],
    frame: RenderedFrame,
    visits: usize,
}
impl Target {
    fn triangle(&mut self, v: [Vertex; 3]) -> Option<()> {
        let perspective = !self.frame.depth.is_empty();
        let [a, b, c] = v.map(|v| Sample::project(v, self.size, perspective));
        let (a, mut b, mut c) = (a?, b?, c?);
        let coverage = edge(a.raster, b.raster, c.raster);
        if coverage == 0. {
            return Some(());
        }
        if coverage < 0. {
            std::mem::swap(&mut b, &mut c)
        }
        let area = edge(a.xy, b.xy, c.xy);
        if area <= 0. {
            return Some(());
        }
        let bounds = |k: usize| {
            let lo = a.raster[k].min(b.raster[k]).min(c.raster[k]).floor() as usize;
            let hi = a.raster[k].max(b.raster[k]).max(c.raster[k]).ceil() as usize;
            lo.min(self.size[k])..hi.min(self.size[k])
        };
        let xs = bounds(0);
        let ys = bounds(1);
        self.visits = self.visits.checked_sub(xs.len() * ys.len())?;
        if xs.is_empty() {
            return Some(());
        }
        for y in ys {
            for x in xs.clone() {
                let p = [x as f64 + 0.5, y as f64 + 0.5];
                let inside = |a: Point, b: Point| covers(a, b, edge(a, b, p));
                if !inside(b.raster, c.raster)
                    || !inside(c.raster, a.raster)
                    || !inside(a.raster, b.raster)
                {
                    continue;
                }
                let i = y * self.size[0] + x;
                let (u, v, w) = (
                    edge(b.xy, c.xy, p),
                    edge(c.xy, a.xy, p),
                    edge(a.xy, b.xy, p),
                );
                // Window depth is affine after projection, unlike attributes.
                if perspective {
                    let z = ((a.depth * u + b.depth * v + c.depth * w) / area).clamp(0., 1.) as f32;
                    if z <= self.frame.depth[i] {
                        continue;
                    }
                    self.frame.depth[i] = z;
                }
                let (u, v, w) = (u * a.inv_w, v * b.inv_w, w * c.inv_w);
                let sum = if perspective { u + v + w } else { area };
                if sum <= 0. {
                    return None;
                }
                for j in 0..4 {
                    let color = (a.color[j] * u + b.color[j] * v + c.color[j] * w) / sum;
                    self.frame.rgba[4 * i + j] = (255. * color).round_ties_even() as u8;
                }
            }
        }
        Some(())
    }
}

impl Scene {
    /// Unlit RGBA8 preview of the bound frame. World X/Y in
    /// `[-half_extent,half_extent]` maps to the viewport, with negative Y at
    /// the top. Both sides draw, no depth test or blending. Static shapes
    /// draw first, then dynamic, in insertion order within each group.
    /// Returns None above 4M pixels, 4M input triangles or 64M candidate
    /// pixel visits. No window or graphics driver needed.
    pub fn render(&self, width: usize, height: usize, half_extent: f32) -> Option<Vec<u8>> {
        let scale = half_extent.recip();
        if !scale.is_finite() || scale <= 0. {
            return None;
        }
        Some(self.draw([width, height], None, scale)?.rgba)
    }

    /// VSG look-at camera with six-plane homogeneous clipping, perspective
    /// color interpolation and strict greater depth testing. Clear depth is
    /// zero, so fragments with depth zero cannot pass. Unlit,
    /// two-sided and subject to the same work limits as [Scene::render].
    pub fn render_perspective(
        &self,
        width: usize,
        height: usize,
        camera: Perspective,
    ) -> Option<RenderedFrame> {
        let rows = camera.projection(width as f64 / height as f64)?;
        self.draw([width, height], Some(rows), 1.)
    }

    fn draw(
        &self,
        size: [usize; 2],
        camera: Option<[[f64; 4]; 4]>,
        scale: f32,
    ) -> Option<RenderedFrame> {
        let len = size[0].checked_mul(size[1])?;
        if !(1..=4_000_000).contains(&len) {
            return None;
        }
        let mut target = Target {
            size,
            frame: RenderedFrame {
                rgba: vec![0; len * 4],
                depth: if camera.is_some() {
                    vec![0.; len]
                } else {
                    vec![]
                },
            },
            visits: 64_000_000,
        };
        let mut triangles = 4_000_000usize;
        let mut poly = Vec::with_capacity(9);
        let mut tmp = Vec::with_capacity(9);
        for mutable in [false, true] {
            for draw in self.draws.iter().filter(|d| d.visible) {
                let b = &self.buffers[draw.buffer];
                if b.dynamic != mutable {
                    continue;
                }
                let mut matrix = draw.matrix;
                if let Some(rows) = &camera {
                    matrix = mvp(rows, super::matrix64(draw.frame))?;
                } else {
                    for col in matrix.as_chunks_mut::<4>().0 {
                        col[0] *= scale;
                        col[1] *= scale;
                        col[2] = 0.;
                    }
                }
                let data = &b.attributes;
                triangles = triangles.checked_sub(b.indices.len() / 3)?;
                for face in b.indices.as_chunks::<3>().0 {
                    let [a, b, c] = face.map(|k| {
                        Vertex::new(&matrix, data.positions[k as usize], data.colors[k as usize])
                    });
                    let input = [a?, b?, c?];
                    if camera.is_some() {
                        clip(input, &mut poly, &mut tmp);
                        for i in 2..poly.len() {
                            target.triangle([poly[0], poly[i - 1], poly[i]])?;
                        }
                    } else {
                        target.triangle(input)?;
                    }
                }
            }
        }
        Some(target.frame)
    }
}
