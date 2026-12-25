//! The files of ChFilterSave, ChFilterSavePtCloud and ChFilterRadarSavePC,
//! returned as bytes: PNG images exactly as `stbi_write_png` writes them,
//! the binary RGBA16 and depth dumps, and the point cloud CSV text of
//! ChWriterCSV. Writing to disk is left to the caller.

use super::base::MAX_NAME_BYTES;
use crate::archive::crc32;
use crate::chrono_io::csv::CsvWriter;

const ZHASH: usize = 16_384;
const LENGTH_BASE: [u16; 30] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258, 259,
];
const LENGTH_BITS: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 31] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577, 32768,
];
const DIST_BITS: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

struct Bits {
    out: Vec<u8>,
    buffer: u32,
    count: u32,
}

impl Bits {
    fn add(&mut self, code: u32, bits: u32) {
        self.buffer |= code << self.count;
        self.count += bits;
        while self.count >= 8 {
            self.out.push(self.buffer as u8);
            self.buffer >>= 8;
            self.count -= 8;
        }
    }

    fn reversed(&mut self, code: u32, bits: u32) {
        let r = (0..bits).fold(0, |r, k| (r << 1) | ((code >> k) & 1));
        self.add(r, bits);
    }

    // The fixed Huffman code of a literal or length symbol.
    fn symbol(&mut self, n: u32) {
        match n {
            0..=143 => self.reversed(0x30 + n, 8),
            144..=255 => self.reversed(0x190 + n - 144, 9),
            256..=279 => self.reversed(n - 256, 7),
            _ => self.reversed(0xc0 + n - 280, 8),
        }
    }
}

fn hash(d: &[u8]) -> usize {
    let mut h = u32::from(d[0]) + (u32::from(d[1]) << 8) + (u32::from(d[2]) << 16);
    h ^= h << 3;
    h = h.wrapping_add(h >> 5);
    h ^= h << 4;
    h = h.wrapping_add(h >> 17);
    h ^= h << 25;
    h = h.wrapping_add(h >> 6);
    h as usize & (ZHASH - 1)
}

fn matching(data: &[u8], a: usize, b: usize) -> usize {
    let limit = (data.len() - b).min(258);
    (0..limit)
        .take_while(|&k| data[a + k] == data[b + k])
        .count()
}

/// `stbi_zlib_compress`: one fixed Huffman block with stb's hash chains,
/// lazy matching and Adler-32. Quality below 5 acts as 5.
pub fn zlib_compress(data: &[u8], quality: usize) -> Vec<u8> {
    let quality = quality.max(5);
    let mut bits = Bits {
        out: vec![0x78, 0x5e],
        buffer: 0,
        count: 0,
    };
    bits.add(1, 1);
    bits.add(1, 2);
    let mut table: Vec<Vec<usize>> = vec![Vec::new(); ZHASH];
    let n = data.len();
    let mut i = 0;
    while i + 3 < n {
        let h = hash(&data[i..]);
        let mut best = 3;
        let mut location = None;
        for &at in &table[h] {
            if at as isize > i as isize - 32_768 {
                let d = matching(data, at, i);
                if d >= best {
                    best = d;
                    location = Some(at);
                }
            }
        }
        if table[h].len() == 2 * quality {
            table[h].drain(..quality);
        }
        table[h].push(i);
        if location.is_some() {
            let h = hash(&data[i + 1..]);
            if table[h]
                .iter()
                .any(|&at| at as isize > i as isize - 32_767 && matching(data, at, i + 1) > best)
            {
                location = None;
            }
        }
        if let Some(at) = location {
            let d = i - at;
            let j = (0..)
                .find(|&j| best < usize::from(LENGTH_BASE[j + 1]))
                .unwrap_or(28);
            bits.symbol(j as u32 + 257);
            if LENGTH_BITS[j] > 0 {
                bits.add(
                    (best - usize::from(LENGTH_BASE[j])) as u32,
                    u32::from(LENGTH_BITS[j]),
                );
            }
            let k = (0..)
                .find(|&k| d < usize::from(DIST_BASE[k + 1]))
                .unwrap_or(29);
            bits.reversed(k as u32, 5);
            if DIST_BITS[k] > 0 {
                bits.add(
                    (d - usize::from(DIST_BASE[k])) as u32,
                    u32::from(DIST_BITS[k]),
                );
            }
            i += best;
        } else {
            bits.symbol(u32::from(data[i]));
            i += 1;
        }
    }
    for &b in &data[i..] {
        bits.symbol(u32::from(b));
    }
    bits.symbol(256);
    while bits.count > 0 {
        bits.add(0, 1);
    }
    let mut out = bits.out;
    out.extend(crate::hdf5::inflate::adler32(data).to_be_bytes());
    out
}

fn paeth(a: i32, b: i32, c: i32) -> i32 {
    let p = a + b - c;
    let (pa, pb, pc) = ((p - a).abs(), (p - b).abs(), (p - c).abs());
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

// The image a PNG is written from: rows of `width` pixels of `n` bytes.
struct Rows<'a> {
    pixels: &'a [u8],
    width: usize,
    height: usize,
    n: usize,
    flip: bool,
}

// `stbiw__encode_png_line` for row `y` of the file.
fn encode_line(image: &Rows, y: usize, filter: usize, line: &mut [i8]) {
    let Rows {
        pixels,
        width,
        height,
        n,
        flip,
    } = *image;
    let kind = if y == 0 {
        [0, 1, 0, 5, 6][filter]
    } else {
        filter
    };
    let stride = width * n;
    let row = if flip { height - 1 - y } else { y };
    let z = &pixels[row * stride..(row + 1) * stride];
    // The row above in the file, which is below in memory when flipped.
    let up = |i: usize| -> i32 {
        if y == 0 {
            0
        } else {
            let above = if flip { row + 1 } else { row - 1 };
            i32::from(pixels[above * stride + i])
        }
    };
    let at = |i: usize| i32::from(z[i]);
    for (i, out) in line.iter_mut().enumerate().take(stride) {
        let left = if i >= n { at(i - n) } else { 0 };
        let upleft = if i >= n { up(i - n) } else { 0 };
        let v = match kind {
            0 => at(i),
            1 => at(i) - left,
            2 => at(i) - up(i),
            3 => at(i) - ((left + up(i)) >> 1),
            4 => at(i) - paeth(left, up(i), upleft),
            5 => at(i) - (left >> 1),
            _ => at(i) - paeth(left, 0, 0),
        };
        *out = v as i8;
    }
}

/// `stbi_write_png_to_mem` with compression level 8 and the filter chosen
/// per row by the smallest sum of absolute filtered bytes. `channels` is 1
/// (gray), 2 (gray and alpha), 3 (RGB) or 4 (RGBA). `flip` writes the last
/// row first, as after `stbi_flip_vertically_on_write(1)`.
pub fn png(
    pixels: &[u8],
    width: usize,
    height: usize,
    channels: usize,
    flip: bool,
) -> Option<Vec<u8>> {
    let stride = width.checked_mul(channels)?;
    let valid = (1..=4).contains(&channels)
        && width > 0
        && height > 0
        && u32::try_from(width).is_ok_and(|w| w < 1 << 30)
        && u32::try_from(height).is_ok_and(|h| h < 1 << 30)
        && stride.checked_mul(height) == Some(pixels.len());
    if !valid {
        return None;
    }
    let mut filtered = Vec::with_capacity((stride + 1) * height);
    let mut line = vec![0i8; stride];
    let image = Rows {
        pixels,
        width,
        height,
        n: channels,
        flip,
    };
    for y in 0..height {
        let mut best = (0, i64::MAX);
        for filter in 0..5 {
            encode_line(&image, y, filter, &mut line);
            let estimate: i64 = line.iter().map(|&v| i64::from(v).abs()).sum();
            if estimate < best.1 {
                best = (filter, estimate);
            }
        }
        encode_line(&image, y, best.0, &mut line);
        filtered.push(best.0 as u8);
        filtered.extend(line.iter().map(|&v| v as u8));
    }
    let zlib = zlib_compress(&filtered, 8);
    let mut out = vec![137, 80, 78, 71, 13, 10, 26, 10];
    let mut chunk = |tag: &[u8; 4], body: &[u8]| {
        out.extend((body.len() as u32).to_be_bytes());
        let start = out.len();
        out.extend_from_slice(tag);
        out.extend_from_slice(body);
        let crc = crc32(&out[start..]);
        out.extend(crc.to_be_bytes());
    };
    let mut header = [(width as u32).to_be_bytes(), (height as u32).to_be_bytes()].concat();
    header.extend([8, [0, 4, 2, 6][channels - 1], 0, 0, 0]);
    chunk(b"IHDR", &header);
    chunk(b"IDAT", &zlib);
    chunk(b"IEND", &[]);
    Some(out)
}

fn binary(width: u16, height: u16, channels: u16, bits: u16, data: &[u8]) -> Vec<u8> {
    let mut out: Vec<u8> = [width, height, channels, bits]
        .iter()
        .flat_map(|v| v.to_le_bytes())
        .collect();
    out.extend_from_slice(data);
    out
}

/// The `.bin` file of an RGBA16 image: width, height, 4 and 16 as
/// little-endian `u16`, then the channels. The size is truncated to
/// 16 bits, as in Chrono; the data must hold `4 width height` values
/// of the truncated size.
pub fn rgba16_binary(width: usize, height: usize, data: &[u16]) -> Option<Vec<u8>> {
    let (w, h) = (width as u16, height as u16);
    (data.len() == 4 * usize::from(w) * usize::from(h)).then(|| {
        binary(
            w,
            h,
            4,
            16,
            &data
                .iter()
                .flat_map(|v| v.to_le_bytes())
                .collect::<Vec<_>>(),
        )
    })
}

/// The `.bin` file of a depth image: width, height, 1 and 32 as `u16`,
/// then the depths as little-endian `f32`.
pub fn float_binary(width: usize, height: usize, data: &[f32]) -> Option<Vec<u8>> {
    let (w, h) = (width as u16, height as u16);
    (data.len() == usize::from(w) * usize::from(h)).then(|| {
        binary(
            w,
            h,
            1,
            32,
            &data
                .iter()
                .flat_map(|v| v.to_le_bytes())
                .collect::<Vec<_>>(),
        )
    })
}

/// The CSV text of rows of single precision values, one row per line
/// separated by commas: ChFilterSavePtCloud writes x, y, z and intensity,
/// ChFilterRadarSavePC x, y, z, the velocity, amplitude and object id.
pub fn csv_rows<const N: usize>(rows: &[[f32; N]]) -> Option<String> {
    let mut csv = CsvWriter::new(",")?;
    for row in rows {
        for &v in row {
            csv.real32(v)?;
        }
        csv.endl()?;
    }
    Some(csv.as_text().to_string())
}

/// The file name of frame `n`: `path` followed by `frame_<n>.<extension>`.
pub fn frame_name(path: &str, n: u64, extension: &str) -> String {
    format!("{path}frame_{n}.{extension}")
}

/// The file names of a save filter: the data path and the frame number that
/// ChFilterSave, ChFilterSavePtCloud and ChFilterRadarSavePC keep.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FrameFiles {
    path: String,
    directory: bool,
    number: u32,
}

impl FrameFiles {
    /// The files of a ChFilterSave in the directory `path`, or in the working
    /// directory for an empty path. None for a path longer than
    /// [MAX_NAME_BYTES] or with a NUL byte.
    pub fn directory(path: &str) -> Option<Self> {
        Some(Self {
            path: data_path(path, true)?,
            directory: true,
            number: 0,
        })
    }

    /// The files of a ChFilterSavePtCloud or ChFilterRadarSavePC, whose names
    /// start with `path`. None as for [Self::directory].
    pub fn prefix(path: &str) -> Option<Self> {
        Some(Self {
            path: data_path(path, false)?,
            directory: false,
            number: 0,
        })
    }

    /// The text before `frame_`.
    pub fn path(&self) -> &str {
        &self.path
    }

    /// ChangeDataPath: later frames go to `path`, and the number goes on. C++
    /// adds no separator here (ChFilterSave.cpp:115 and 364), so that a
    /// directory `new` gives files `newframe_1.png`; `compiled_quirks` keeps
    /// that. Returns false, with nothing changed, for a path that the
    /// constructor refuses.
    pub fn change_data_path(&mut self, path: &str, compiled_quirks: bool) -> bool {
        match data_path(path, self.directory && !compiled_quirks) {
            Some(path) => {
                self.path = path;
                true
            }
            None => false,
        }
    }

    /// The name of the next frame.
    pub fn next_name(&mut self, extension: &str) -> String {
        let name = frame_name(&self.path, self.number.into(), extension);
        self.number = self.number.wrapping_add(1);
        name
    }
}

/// The path that a save filter puts before `frame_`: with `directory`, a path
/// that is not empty ends with a separator.
pub(crate) fn data_path(path: &str, directory: bool) -> Option<String> {
    let valid = path.len() <= MAX_NAME_BYTES && !path.contains('\0');
    let slash = directory && !path.is_empty() && !path.ends_with(['/', '\\']);
    valid.then(|| format!("{path}{}", if slash { "/" } else { "" }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksums_and_rejections() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
        // Adler-32 of "Wikipedia" is 0x11E60398.
        let z = zlib_compress(b"Wikipedia", 8);
        assert_eq!(&z[z.len() - 4..], &[0x11, 0xe6, 0x03, 0x98]);
        assert!(png(&[0; 5], 2, 2, 1, false).is_none());
        assert!(png(&[], 0, 0, 1, false).is_none());
        assert!(png(&[0; 10], 2, 1, 5, false).is_none());
        assert!(rgba16_binary(2, 1, &[0; 7]).is_none());
        assert_eq!(
            float_binary(1, 1, &[1.]).unwrap(),
            [1, 0, 1, 0, 1, 0, 32, 0, 0, 0, 128, 63]
        );
        assert_eq!(frame_name("out/", 3, "png"), "out/frame_3.png");
        assert_eq!(
            csv_rows(&[[1.5f32, -2., 0.1, 7.]]).unwrap(),
            "1.5,-2,0.1,7,\n"
        );
    }
}
