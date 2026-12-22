//! BEMIO hydrodynamic coefficient files, read as SEA-Stack's
//! `seastack::hydro_io::H5FileInfo::ReadH5Data` reads them for `ChFsiFluidSystemTDPF`,
//! through the library-free reader of [crate::hdf5].
//!
//! The same scaling is applied: added mass by `rho`, excitation magnitude and
//! excitation impulse response by `rho * g`; stiffness and radiation impulse
//! response stay non-dimensional. Wave directions are converted from degrees to
//! radians. Inputs that the C++ reads past its buffers are refused: datasets of rank
//! above 2 for one- and two-dimensional fields, rank above 3 for tensors, a scalar
//! with several elements, and a radiation time vector with fewer than two samples
//! (`h5_reader.cpp` reads `t[1] - t[0]` unchecked).
use super::HeaveModel;
use crate::hdf5::{Datatype, Error, File, Result};

/// Values and dimensions of a row-major array.
#[derive(Clone, Debug, PartialEq)]
pub struct Array<const N: usize> {
    pub dims: [usize; N],
    pub values: Vec<f64>,
}

impl<const N: usize> Array<N> {
    /// Element at a multi-index, or `None` outside the dimensions.
    pub fn get(&self, index: [usize; N]) -> Option<f64> {
        let mut flat = 0;
        for (&i, &d) in index.iter().zip(&self.dims) {
            if i >= d {
                return None;
            }
            flat = flat * d + i;
        }
        self.values.get(flat).copied()
    }
}

/// Hydrodynamic data of one body (`HydroData::BodyInfo` with the wave data of the
/// same body).
#[derive(Clone, Debug, PartialEq)]
pub struct BemioBody {
    /// Displaced volume (m³).
    pub disp_vol: f64,
    /// Radiation impulse response sample times (s).
    pub rirf_time: Vec<f64>,
    /// `rirf_time[1] - rirf_time[0]` (s).
    pub rirf_timestep: f64,
    /// Center of gravity and of buoyancy in the BEM frame (m).
    pub cg: Vec<f64>,
    pub cb: Vec<f64>,
    /// Hydrostatic stiffness, non-dimensional (multiply by `rho * g`).
    pub lin_matrix: Array<2>,
    /// Infinite-frequency added mass, already multiplied by `rho` (kg, kg m, kg m²).
    pub inf_added_mass: Array<2>,
    /// Radiation impulse response (DOF, DOF, time), non-dimensional (multiply by `rho`).
    pub rirf: Array<3>,
    /// Wave frequencies (rad/s).
    pub frequencies: Vec<f64>,
    /// Excitation magnitude (DOF, direction, frequency) times `rho * g` (N/m, N).
    pub excitation_mag: Array<3>,
    /// Excitation phase (DOF, direction, frequency) (rad).
    pub excitation_phase: Array<3>,
    /// Excitation impulse response times (s).
    pub excitation_irf_time: Vec<f64>,
    /// Excitation impulse response (DOF, time), first direction, times `rho * g`.
    pub excitation_irf: Array<2>,
}

/// `seastack::hydro::HydroData` as read from a BEMIO file.
#[derive(Clone, Debug, PartialEq)]
pub struct BemioData {
    /// Water density (kg/m³) and gravitational acceleration (m/s²).
    pub rho: f64,
    pub g: f64,
    /// Water depth (m); infinite for deep water.
    pub water_depth: f64,
    /// Wave headings (rad); empty when the file has none.
    pub wave_directions: Vec<f64>,
    pub bodies: Vec<BemioBody>,
}

/// `InitScalar`: one float or integer element, or a string read as
/// `ParseStringScalarToDouble` reads it (h5_reader.cpp:102-124). A value the C++
/// leaves unchanged is 0, the initial value of every `HydroData` scalar.
///
/// A variable-length string is parsed by default. The compiled C++ reads it into a
/// `char` buffer with the dataset's memory type, which stores a `char*` there, and
/// parses the bytes of the pointer (h5_reader.cpp:285-291), so the value stays 0;
/// `compiled` returns that.
fn scalar(f: &File, name: &str, compiled: bool) -> Result<f64> {
    let set = f.dataset(name)?;
    let value = f.read(&set)?;
    match set.datatype {
        Datatype::Float { .. } | Datatype::Integer { .. } => match value.to_f64()?.as_slice() {
            [v] => Ok(*v),
            _ if matches!(set.datatype, Datatype::Integer { .. }) => Ok(0.),
            _ => Err(Error::Format("BEMIO scalar with several elements")),
        },
        // `std::string(buf.data(), str_size)`: the first element, NUL bytes included.
        Datatype::String { size, .. } => Ok(parse_scalar(value.bytes.get(..size).unwrap_or(&[]))),
        Datatype::VarString { .. } if compiled => Ok(0.),
        Datatype::VarString { .. } => {
            let text = f.strings(&value)?.into_iter().next().unwrap_or_default();
            Ok(parse_scalar(text.as_bytes()))
        }
        Datatype::Compound { .. } => Ok(0.),
    }
}

/// C `isspace` in the "C" locale.
fn c_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// `ParseStringScalarToDouble`: trailing NUL, space and tab and leading space and tab
/// removed, `infinite` in any case, else `std::stod` with only white space after the
/// number. 0 when the C++ leaves the value unchanged.
fn parse_scalar(raw: &[u8]) -> f64 {
    let mut s = raw;
    while let [rest @ .., b'\0' | b' ' | b'\t'] = s {
        s = rest;
    }
    while let [b' ' | b'\t', rest @ ..] = s {
        s = rest;
    }
    if s.eq_ignore_ascii_case(b"infinite") {
        return f64::INFINITY;
    }
    // `std::stod` parses the C string, which ends at the first NUL.
    let c = &s[..s.iter().position(|&b| b == 0).unwrap_or(s.len())];
    match strtod(c) {
        Some((v, used)) if s[used..].iter().all(|&b| c_space(b)) => v,
        _ => 0.,
    }
}

/// glibc `strtod` in the "C" locale, as `std::stod` uses it: the value and the bytes
/// used, or `None` when nothing converts or the result is out of range (`ERANGE`:
/// overflow, or a nonzero number that rounds to a subnormal or to zero). glibc
/// accepts a subnormal that is exact, such as `0x1p-1070`; it is refused here.
fn strtod(c: &[u8]) -> Option<(f64, usize)> {
    let mut i = c.iter().take_while(|&&b| c_space(b)).count();
    let start = i;
    let negative = c.get(i) == Some(&b'-');
    if matches!(c.get(i), Some(b'+' | b'-')) {
        i += 1;
    }
    let rest = &c[i..];
    let starts =
        |word: &[u8]| rest.len() >= word.len() && rest[..word.len()].eq_ignore_ascii_case(word);
    let sign = if negative { -1. } else { 1. };
    if starts(b"inf") {
        let n = if starts(b"infinity") { 8 } else { 3 };
        return Some((sign * f64::INFINITY, i + n));
    }
    if starts(b"nan") {
        let mut n = 3;
        if rest.get(3) == Some(&b'(') {
            let inner = rest[4..]
                .iter()
                .take_while(|b| b.is_ascii_alphanumeric() || **b == b'_')
                .count();
            if rest.get(4 + inner) == Some(&b')') {
                n = 5 + inner;
            }
        }
        return Some((f64::NAN, i + n));
    }
    let digits = |from: usize, hex: bool| {
        c[from..]
            .iter()
            .take_while(|b| {
                if hex {
                    b.is_ascii_hexdigit()
                } else {
                    b.is_ascii_digit()
                }
            })
            .count()
    };
    // Mantissa: digits, optional point, digits; at least one digit.
    let hex = starts(b"0x") && {
        let after = i + 2;
        digits(after, true) > 0 || (c.get(after) == Some(&b'.') && digits(after + 1, true) > 0)
    };
    let mut j = if hex { i + 2 } else { i };
    let int_digits = digits(j, hex);
    j += int_digits;
    let mut frac_digits = 0;
    if c.get(j) == Some(&b'.') {
        frac_digits = digits(j + 1, hex);
        if int_digits + frac_digits > 0 {
            j += 1 + frac_digits;
        }
    }
    if int_digits + frac_digits == 0 {
        return None;
    }
    let mantissa_end = j;
    // Exponent, used only when it has digits.
    let mut exponent = 0i64;
    if matches!(c.get(j), Some(b'e' | b'E') if !hex) || matches!(c.get(j), Some(b'p' | b'P') if hex)
    {
        let mut k = j + 1;
        let exp_negative = c.get(k) == Some(&b'-');
        if matches!(c.get(k), Some(b'+' | b'-')) {
            k += 1;
        }
        let n = digits(k, false);
        if n > 0 {
            exponent = c[k..k + n]
                .iter()
                .fold(0i64, |e, &d| (e * 10 + i64::from(d - b'0')).min(1 << 20));
            if exp_negative {
                exponent = -exponent;
            }
            j = k + n;
        }
    }
    let nonzero = c[i..mantissa_end]
        .iter()
        .any(|&b| b.is_ascii_hexdigit() && b != b'0');
    let value = if hex {
        // Up to 30 hex digits are exact in a u128; later nonzero digits set a sticky bit.
        let (mut m, mut scale, mut sticky, mut used) = (0u128, 0i64, false, 0);
        let body = &c[i + 2..mantissa_end];
        let point = body.iter().position(|&b| b == b'.').unwrap_or(body.len());
        for (k, &b) in body.iter().enumerate().filter(|(_, b)| **b != b'.') {
            let d = (b as char).to_digit(16).unwrap_or(0);
            if used < 30 {
                m = m << 4 | u128::from(d);
                used += 1;
                if k > point {
                    scale -= 4;
                }
            } else {
                sticky |= d != 0;
                if k < point {
                    scale += 4;
                }
            }
        }
        let m = (m << 1 | u128::from(sticky)) as f64;
        let mut e = scale + exponent - 1;
        let mut v = m;
        while e != 0 && v != 0. && v.is_finite() {
            let step = e.clamp(-1000, 1000);
            v *= 2f64.powi(step as i32);
            e -= step;
        }
        sign * v
    } else {
        std::str::from_utf8(&c[start..j])
            .ok()?
            .parse::<f64>()
            .ok()?
    };
    if value.is_infinite() || (nonzero && value.abs() < f64::MIN_POSITIVE) {
        return None;
    }
    Some((value, j))
}

fn numeric(f: &File, name: &str, max_rank: usize) -> Result<(Vec<usize>, Vec<f64>)> {
    let set = f.dataset(name)?;
    if set.shape.len() > max_rank {
        return Err(Error::Unsupported(
            "BEMIO dataset of higher rank than its field",
        ));
    }
    if !matches!(
        set.datatype,
        Datatype::Float { .. } | Datatype::Integer { .. }
    ) {
        return Err(Error::Type("BEMIO dataset is not numeric"));
    }
    let dims = set
        .shape
        .iter()
        .map(|&d| usize::try_from(d).map_err(|_| Error::Limit("dimension")))
        .collect::<Result<_>>()?;
    Ok((dims, f.read(&set)?.to_f64()?))
}

fn vector(f: &File, name: &str) -> Result<Vec<f64>> {
    Ok(numeric(f, name, 2)?.1)
}

fn array<const N: usize>(f: &File, name: &str) -> Result<Array<N>> {
    let (shape, values) = numeric(f, name, N)?;
    let mut dims = [1; N];
    dims[..shape.len()].copy_from_slice(&shape);
    Ok(Array { dims, values })
}

fn scaled<const N: usize>(mut a: Array<N>, factor: f64) -> Array<N> {
    a.values.iter_mut().for_each(|v| *v *= factor);
    a
}

impl BemioData {
    /// Read `bodies` bodies (`body1`, `body2`, ...) from the bytes of a BEMIO file.
    pub fn read(bytes: &[u8], bodies: usize) -> Result<Self> {
        Self::read_with(bytes, bodies, false)
    }

    /// [BemioData::read]; with `compiled_quirks` a variable-length string scalar
    /// keeps the value 0, as the compiled C++ leaves it (see `scalar`).
    pub fn read_with(bytes: &[u8], bodies: usize, compiled_quirks: bool) -> Result<Self> {
        let f = File::parse(bytes)?;
        let q = compiled_quirks;
        let rho = scalar(&f, "simulation_parameters/rho", q)?;
        let g = scalar(&f, "simulation_parameters/g", q)?;
        let water_depth = scalar(&f, "simulation_parameters/water_depth", q)?;
        let wave_directions = match f.get("simulation_parameters/wave_dir") {
            Ok(_) => vector(&f, "simulation_parameters/wave_dir")
                .map(|v| {
                    v.into_iter()
                        .map(|d| d * (std::f64::consts::PI / 180.0))
                        .collect()
                })
                .unwrap_or_default(),
            Err(_) => Vec::new(),
        };
        if !(rho > 0. && rho.is_finite())
            || !(g > 0. && g.is_finite())
            || water_depth.is_nan()
            || water_depth < 0.
        {
            return Err(Error::Format("BEMIO simulation parameters"));
        }
        if bodies > 1024 {
            return Err(Error::Limit("BEMIO body count"));
        }
        let mut out = Vec::new();
        for i in 1..=bodies {
            let b = |path: &str| format!("body{i}/{path}");
            let rirf_time = vector(
                &f,
                &b("hydro_coeffs/radiation_damping/impulse_response_fun/t"),
            )?;
            let [t0, t1, ..] = rirf_time[..] else {
                return Err(Error::Format(
                    "BEMIO radiation time with fewer than 2 samples",
                ));
            };
            let irf: Array<3> = array(&f, &b("hydro_coeffs/excitation/impulse_response_fun/f"))?;
            if irf.dims[1] == 0 {
                return Err(Error::Format(
                    "BEMIO excitation impulse response without directions",
                ));
            }
            let [dof, directions, samples] = irf.dims;
            let mut squeezed = Vec::with_capacity(dof * samples);
            for d in 0..dof {
                let row = d * directions * samples;
                squeezed.extend(irf.values[row..row + samples].iter().map(|v| v * (rho * g)));
            }
            out.push(BemioBody {
                disp_vol: scalar(&f, &b("properties/disp_vol"), q)?,
                rirf_timestep: t1 - t0,
                rirf_time,
                cg: vector(&f, &b("properties/cg"))?,
                cb: vector(&f, &b("properties/cb"))?,
                lin_matrix: array(&f, &b("hydro_coeffs/linear_restoring_stiffness"))?,
                inf_added_mass: scaled(array(&f, &b("hydro_coeffs/added_mass/inf_freq"))?, rho),
                rirf: array(
                    &f,
                    &b("hydro_coeffs/radiation_damping/impulse_response_fun/K"),
                )?,
                frequencies: vector(&f, "simulation_parameters/w")?,
                excitation_mag: scaled(array(&f, &b("hydro_coeffs/excitation/mag"))?, rho * g),
                excitation_phase: array(&f, &b("hydro_coeffs/excitation/phase"))?,
                excitation_irf_time: vector(
                    &f,
                    &b("hydro_coeffs/excitation/impulse_response_fun/t"),
                )?,
                excitation_irf: Array {
                    dims: [dof, samples],
                    values: squeezed,
                },
            });
        }
        Ok(Self {
            rho,
            g,
            water_depth,
            wave_directions,
            bodies: out,
        })
    }
}

impl HeaveModel {
    /// Heave (DOF 3) of one body at the first wave heading, scaled as
    /// [HeaveModel::sphere_5m]. Refuses a body without six DOFs, a missing first
    /// heading or nonfinite values.
    pub fn from_bemio(data: &BemioData, body: usize) -> Option<Self> {
        const Z: usize = 2;
        let b = data.bodies.get(body)?;
        let (rho, g) = (data.rho, data.g);
        let samples = b.excitation_mag.dims[2];
        if b.excitation_phase.dims != b.excitation_mag.dims || b.frequencies.len() != samples {
            return None;
        }
        let excitation = (0..samples)
            .map(|k| {
                Some([
                    b.frequencies[k],
                    b.excitation_mag.get([Z, 0, k])?,
                    b.excitation_phase.get([Z, 0, k])?,
                ])
            })
            .collect::<Option<Vec<_>>>()?;
        if b.rirf.dims[2] != b.rirf_time.len() {
            return None;
        }
        let radiation = (0..b.rirf_time.len())
            .map(|k| Some([b.rirf_time[k], b.rirf.get([Z, Z, k])? * rho]))
            .collect::<Option<Vec<_>>>()?;
        let model = Self {
            reference_z: *b.cg.get(Z)?,
            buoyancy: rho * g * b.disp_vol,
            stiffness: rho * g * b.lin_matrix.get([Z, Z])?,
            added_mass: b.inf_added_mass.get([Z, Z])?,
            excitation,
            radiation,
        };
        let finite = [
            model.reference_z,
            model.buoyancy,
            model.stiffness,
            model.added_mass,
        ]
        .iter()
        .all(|v| v.is_finite())
            && model
                .excitation
                .iter()
                .flatten()
                .chain(model.radiation.iter().flatten())
                .all(|v| v.is_finite());
        finite.then_some(model)
    }
}
