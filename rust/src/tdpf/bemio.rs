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

/// `InitScalar`: one float or integer element, or a string holding a number or
/// `infinite`. An unparsable string leaves the value at zero, as the C++ leaves the
/// variable unchanged.
fn scalar(f: &File, name: &str) -> Result<f64> {
    let set = f.dataset(name)?;
    let value = f.read(&set)?;
    match set.datatype {
        Datatype::Float { .. } | Datatype::Integer { .. } => match value.to_f64()?.as_slice() {
            [v] => Ok(*v),
            _ if matches!(set.datatype, Datatype::Integer { .. }) => Ok(0.),
            _ => Err(Error::Format("BEMIO scalar with several elements")),
        },
        Datatype::String { .. } | Datatype::VarString { .. } => {
            let text = f.strings(&value)?.into_iter().next().unwrap_or_default();
            let text = text.trim_matches(|c| c == ' ' || c == '\t' || c == '\0');
            if text.eq_ignore_ascii_case("infinite") {
                return Ok(f64::INFINITY);
            }
            Ok(text.trim_end().parse().unwrap_or(0.))
        }
        Datatype::Compound { .. } => Ok(0.),
    }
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
        let f = File::parse(bytes)?;
        let rho = scalar(&f, "simulation_parameters/rho")?;
        let g = scalar(&f, "simulation_parameters/g")?;
        let water_depth = scalar(&f, "simulation_parameters/water_depth")?;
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
                disp_vol: scalar(&f, &b("properties/disp_vol"))?,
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
