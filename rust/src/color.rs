//! ChColor and ChColormap. Palettes are embedded from the original
//! data/colormaps tables and sampled with linear RGB interpolation.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Color {
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

impl Default for Color {
    fn default() -> Self {
        Self::WHITE
    }
}

impl Color {
    pub const WHITE: Self = Self::new(1., 1., 1.);
    pub const BLACK: Self = Self::new(0., 0., 0.);

    /// RGB components range from zero to one.
    pub const fn new(r: f32, g: f32, b: f32) -> Self {
        Self { r, g, b }
    }

    /// Hue in degrees, saturation and value in [0, 1]. Chrono uses hue -1 for black.
    pub fn to_hsv(self) -> [f32; 3] {
        let Self { r, g, b } = self;
        let value = r.max(g).max(b);
        if value <= 0. {
            return [-1., 0., 0.];
        }
        let chroma = value - r.min(g).min(b);
        let hue = if chroma == 0. {
            0.
        } else if value == r {
            (g - b) / chroma
        } else if value == g {
            2. + (b - r) / chroma
        } else {
            4. + (r - g) / chroma
        };
        [(60. * hue).rem_euclid(360.), chroma / value, value]
    }

    pub fn from_hsv([hue, saturation, value]: [f32; 3]) -> Self {
        let c = saturation * value;
        let h = hue.rem_euclid(360.) / 60.;
        let x = c * (1. - (h % 2. - 1.).abs());
        let m = value - c;
        let (r, g, b) = match h as u8 {
            0 => (c, x, 0.),
            1 => (x, c, 0.),
            2 => (0., c, x),
            3 => (0., x, c),
            4 => (x, 0., c),
            _ => (c, 0., x),
        };
        Self::new(r + m, g + m, b + m)
    }

    pub fn interp(self, other: Self, fraction: f32) -> Self {
        let f = fraction.clamp(0., 1.);
        let blend = |a, b| (1. - f) * a + f * b;
        Self::new(
            blend(self.r, other.r),
            blend(self.g, other.g),
            blend(self.b, other.b),
        )
    }

    /// Root-mean-square mix of two colors.
    pub fn mix(self, other: Self) -> Self {
        let rms = |a: f32, b: f32| ((a * a + b * b) * 0.5).sqrt();
        Self::new(
            rms(self.r, other.r),
            rms(self.g, other.g),
            rms(self.b, other.b),
        )
    }

    /// Opaque ToIrrlichtSColor truncates each valid component instead of rounding.
    pub(crate) fn irrlicht_argb(self) -> Option<u32> {
        if ![self.r, self.g, self.b]
            .iter()
            .all(|c| (0.0..=1.0).contains(c))
        {
            return None;
        }
        let byte = |x: f32| (x * 255.) as u32;
        Some(0xff000000 | (byte(self.r) << 16) | (byte(self.g) << 8) | byte(self.b))
    }

    /// Pack as 0xRRGGBB, rounding to the nearest byte per channel.
    pub fn rgb24(self) -> u32 {
        let byte = |x: f32| (x.clamp(0., 1.) * 255.).round() as u32;
        (byte(self.r) << 16) | (byte(self.g) << 8) | byte(self.b)
    }
}

type Table = [[f32; 4]; 512];

macro_rules! palettes {
    ($($variant:ident => $name:literal),+ $(,)?) => {
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[repr(u8)]
        pub enum Colormap { $($variant),+ }

        impl Colormap {
            /// Same order as ChColormap::Type.
            pub const ALL: [Self; 12] = [$(Self::$variant),+];

            fn table(self) -> &'static Table {
                match self {
                    $(Self::$variant => &include!(concat!(env!("OUT_DIR"), "/", $name, ".rs"))),+
                }
            }
        }
    };
}

palettes! {
    BlackBody => "black-body",
    Blue => "blue",
    Brown => "brown",
    Copper => "copper",
    Fast => "fast",
    Inferno => "inferno",
    Jet => "jet",
    Kindlmann => "kindlmann",
    Plasma => "plasma",
    RedBlue => "red-blue",
    Regolith => "regolith",
    Viridis => "viridis",
}

impl Colormap {
    /// Sample in [0, 1]. Out-of-range values saturate and NaN returns black.
    pub fn sample(self, value: f64) -> Color {
        if value.is_nan() {
            return Color::BLACK;
        }
        let table = self.table();
        let color = |[_, r, g, b]: [f32; 4]| Color::new(r, g, b);
        let hi = table.partition_point(|row| f64::from(row[0]) < value);
        if hi == 0 {
            return color(table[0]);
        }
        if hi == table.len() {
            return color(table[hi - 1]);
        }
        let (a, b) = (table[hi - 1], table[hi]);
        let (lo, hi) = (f64::from(a[0]), f64::from(b[0]));
        color(a).interp(color(b), ((value - lo) / (hi - lo)) as f32)
    }

    /// Map the interval endpoints to 0 and 1. Reversed intervals reverse the palette.
    pub fn sample_range(self, value: f64, min: f64, max: f64) -> Color {
        self.sample((value - min) / (max - min))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hsv_round_trip() {
        assert_eq!(Color::BLACK.to_hsv(), [-1., 0., 0.]);
        assert_eq!(Color::from_hsv([240., 1., 1.]).rgb24(), 0x0000ff);
        for hue in (0..360).step_by(15) {
            let c = Color::from_hsv([hue as f32, 0.65, 0.8]);
            assert_eq!(Color::from_hsv(c.to_hsv()).rgb24(), c.rgb24());
        }
    }

    #[test]
    fn linear_and_rms_blends() {
        assert_eq!(Color::BLACK.interp(Color::WHITE, 0.5).rgb24(), 0x808080);
        assert_eq!(Color::BLACK.mix(Color::WHITE).rgb24(), 0xb4b4b4);
    }

    #[test]
    fn palette_endpoints() {
        assert_eq!(Colormap::Viridis.sample(-1.).rgb24(), 0x440154);
        assert_eq!(Colormap::Viridis.sample(2.).rgb24(), 0xfde725);
        assert_eq!(Colormap::RedBlue.sample(0.).rgb24(), 0xff0000);
        assert_eq!(Colormap::Jet.sample_range(0., 10., 0.).rgb24(), 0xff0000);
        assert_eq!(Colormap::Jet.sample(f64::NAN), Color::BLACK);
    }

    #[test]
    fn interpolate_all_palettes() {
        for map in Colormap::ALL {
            let [lo, r, g, b] = map.table()[255];
            let [hi, x, y, z] = map.table()[256];
            let mid = (lo as f64 + hi as f64) / 2.;
            let expected = Color::new((r + x) / 2., (g + y) / 2., (b + z) / 2.);
            assert_eq!(map.sample(mid), expected);
            assert_eq!(map.sample_range(mid * 2., 0., 2.), expected);
        }
    }
}
