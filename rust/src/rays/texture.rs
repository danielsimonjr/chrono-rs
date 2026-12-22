//! Images on surfaces and in the background.
use crate::math::Vec3;

/// An RGBA8 image that repeats in both directions and is filtered linearly,
/// like the textures of `ChOptixPipeline::CreateDeviceTexture`.
///
/// Row 0 lies at `v = 0`, the bottom of a surface. Chrono reverses the rows of
/// an image file, and a caller must do the same. The filter weights keep the
/// full precision. The hardware of CUDA rounds them to 8 bits.
#[derive(Clone, Debug, PartialEq)]
pub struct Texture {
    width: usize,
    height: usize,
    texels: Vec<[u8; 4]>,
}

impl Texture {
    /// Returns `None` when the size and the number of texels do not agree.
    pub fn new(width: usize, height: usize, texels: Vec<[u8; 4]>) -> Option<Self> {
        (width > 0 && height > 0 && width.checked_mul(height)? == texels.len()).then_some(Self {
            width,
            height,
            texels,
        })
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn texels(&self) -> &[[u8; 4]] {
        &self.texels
    }

    /// Filtered channels from 0 to 1.
    pub fn sample(&self, [u, v]: [f64; 2]) -> [f64; 4] {
        let axis = |t: f64, n: usize| {
            let x = (t - t.floor()) * n as f64 - 0.5;
            let i = x.floor();
            let low = (i as i64).rem_euclid(n as i64) as usize;
            (low, (low + 1) % n, x - i)
        };
        let (i, j, a) = axis(u, self.width);
        let (k, l, b) = axis(v, self.height);
        let texel = |i: usize, k: usize| self.texels[k * self.width + i].map(f64::from);
        let [p, q, r, s] = [texel(i, k), texel(j, k), texel(i, l), texel(j, l)];
        std::array::from_fn(|c| {
            let low = p[c] + a * (q[c] - p[c]);
            let high = r[c] + a * (s[c] - r[c]);
            (low + b * (high - low)) / 255.
        })
    }

    /// The first three channels.
    pub(super) fn color(&self, uv: [f64; 2]) -> Vec3 {
        let [r, g, b, _] = self.sample(uv);
        Vec3::new(r, g, b)
    }
}
