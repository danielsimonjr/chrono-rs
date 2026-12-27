//! Typed description of a Chrono::FSI-TDPF YAML fluid specification: `ChParserTdpfYAML`
//! (`LoadFile`, `LoadSimData`, `LoadModelData` and `LoadSolverData`) with the
//! `ChTdpfSeaState`, `ChTdpfRadiationKernelProcessing` and `ChTdpfStateSpaceOptions` of
//! `ChFsiTdpfTypes.h` that it fills.
//!
//! The simulation file names a model file (`fsitdpf_model.schema`) and a solver file
//! (`fsitdpf_solver.schema`), both relative to it. Keys that neither the schema nor the
//! C++ reader knows, and values outside the enumerations and ranges of the schema, are
//! errors; with `compiled_quirks` the reader keeps the compiled C++ values (see
//! [`ReadOptions`]). The excitation aliases `IRF` and `FD` that the C++ accepts on
//! purpose are accepted. Lengths are in metres, times in seconds, angular frequencies in
//! rad/s, directions in degrees (the C++ field `direction_deg`), the regular wave phase in
//! radians whatever `angle_degrees` says (the C++ copies it unconverted).
use super::sph::{choice, listed, missing, name_of, sibling, unread_by_cpp, Document, ReadOptions};
use super::syntax::At;
use super::utils::{read_vec3, FileHandler, OutputSettings, Res, Rows, VisualSettings, COLORMAPS};
use crate::math::Vec3;
use std::f64::consts::{PI, TAU};

/// Largest number of frequency times direction bins of an irregular sea state.
pub const MAX_WAVE_COMPONENTS: i64 = 1 << 20;

/// Largest number of `h5_reference_points` (one per body of the HDF5 file). The C++ reads
/// any number; the limit holds the memory of one read (also with `compiled_quirks`).
pub const MAX_REFERENCE_POINTS: usize = 10_000;

/// `ChTdpfRadiationMethod`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadiationMethod {
    RirfConvolution,
    StateSpace,
}

/// `ChTdpfExcitationMethod`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExcitationMethod {
    Auto,
    IrfConvolution,
    FrequencyDomain,
}

/// `ChTdpfExcitationInterpolation`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExcitationInterpolation {
    Cartesian,
    Polar,
}

const RADIATION: [(&str, RadiationMethod); 2] = [
    ("RIRF_CONVOLUTION", RadiationMethod::RirfConvolution),
    ("STATE_SPACE", RadiationMethod::StateSpace),
];
const EXCITATION: [(&str, ExcitationMethod); 5] = [
    ("AUTO", ExcitationMethod::Auto),
    ("IRF_CONVOLUTION", ExcitationMethod::IrfConvolution),
    ("FREQUENCY_DOMAIN", ExcitationMethod::FrequencyDomain),
    ("IRF", ExcitationMethod::IrfConvolution),
    ("FD", ExcitationMethod::FrequencyDomain),
];
const INTERPOLATION: [(&str, ExcitationInterpolation); 2] = [
    ("CARTESIAN", ExcitationInterpolation::Cartesian),
    ("POLAR", ExcitationInterpolation::Polar),
];
const WAVES: [(&str, &str); 3] = [
    ("NONE", "none"),
    ("REGULAR", "regular"),
    ("IRREGULAR", "irregular"),
];

/// `ChTdpfSpectrum` and `ChTdpfSpreading` of one `ChTdpfSeaStatePartition`.
#[derive(Clone, Debug, PartialEq)]
pub struct Partition {
    /// `jonswap` or `pierson_moskowitz`.
    pub spectrum: String,
    /// Significant height (m) and peak period (s).
    pub hs: f64,
    pub tp: f64,
    pub gamma: f64,
    /// `none` or `cos2s`, mean direction (deg) and spreading parameter.
    pub spreading: String,
    pub mean_direction_deg: f64,
    pub s: f64,
}

impl Default for Partition {
    fn default() -> Self {
        Self {
            spectrum: "jonswap".into(),
            hs: 0.,
            tp: 0.,
            gamma: 3.3,
            spreading: "none".into(),
            mean_direction_deg: 0.,
            s: 12.,
        }
    }
}

/// `ChTdpfSeaState`, with the defaults of its declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct SeaState {
    /// `none`, `regular` or `irregular`.
    pub kind: String,
    /// Water depth (m) and gravity (m/s²); 0 takes the value of the hydrodynamic file.
    pub depth: f64,
    pub g: f64,
    pub amplitude: f64,
    pub omega: f64,
    pub direction_deg: f64,
    pub phase_rad: f64,
    pub partitions: Vec<Partition>,
    pub eta_file_path: String,
    pub n_omega: i32,
    pub n_theta: i32,
    pub omega_min: f64,
    pub omega_max: f64,
    pub seed: i32,
}

impl Default for SeaState {
    fn default() -> Self {
        Self {
            kind: "none".into(),
            depth: 0.,
            g: 0.,
            amplitude: 0.,
            omega: 0.,
            direction_deg: 0.,
            phase_rad: 0.,
            partitions: Vec::new(),
            eta_file_path: String::new(),
            n_omega: 512,
            n_theta: 1,
            omega_min: 0.,
            omega_max: 0.,
            seed: 42,
        }
    }
}

/// `ChTdpfRadiationKernelProcessing` and `ChTdpfStateSpaceOptions`.
#[derive(Clone, Debug, PartialEq)]
pub struct Radiation {
    pub method: RadiationMethod,
    /// RIRF truncation (s); 0 for none.
    pub truncation_time: f64,
    /// `none`, `sg` or `moving_average`, and the odd window length (at least 3).
    pub smoothing_type: String,
    pub smoothing_window: i32,
    pub taper_enabled: bool,
    pub taper_start_fraction: f64,
    pub taper_end_fraction: f64,
    pub taper_final_amplitude: f64,
    pub export_csv: bool,
    pub max_order: i32,
    pub r2_threshold: f64,
    pub max_hankel_size: i32,
    pub r2_num_samples: i32,
}

impl Default for Radiation {
    fn default() -> Self {
        Self {
            method: RadiationMethod::RirfConvolution,
            truncation_time: 0.,
            smoothing_type: "none".into(),
            smoothing_window: 5,
            taper_enabled: false,
            taper_start_fraction: 0.8,
            taper_end_fraction: 1.,
            taper_final_amplitude: 0.,
            export_csv: false,
            max_order: 10,
            r2_threshold: 0.95,
            max_hankel_size: 200,
            r2_num_samples: 50,
        }
    }
}

/// The wave mesh settings of the TDPF run-time visualization
/// (`ChTdpfVisualizationVSG::Settings`), which the C++ reads only in a build with VSG.
#[derive(Clone, Debug, PartialEq)]
pub struct TdpfVisual {
    /// Wave mesh update frequency (Hz).
    pub update_fps: f64,
    /// `NONE`, `HEIGHT` or `VELOCITY`, colormap and range.
    pub color_type: &'static str,
    pub color_map: &'static str,
    pub range: [f64; 2],
}

impl Default for TdpfVisual {
    fn default() -> Self {
        Self {
            update_fps: 30.,
            color_type: "NONE",
            color_map: "FAST",
            range: [-1., 1.],
        }
    }
}

/// The description of one TDPF simulation file and the model and solver files it names.
#[derive(Clone, Debug, PartialEq)]
pub struct TdpfDescription {
    pub name: String,
    pub use_degrees: bool,
    pub files: FileHandler,
    pub model_file: String,
    pub solver_file: String,
    /// Hydrodynamic coefficients (HDF5 file, relative to the data path) and their
    /// reference points (m).
    pub h5_file: String,
    pub h5_reference_points: Vec<Vec3>,
    /// Gravity of the fluid system alone (m/s²).
    pub gravity: Vec3,
    pub sea_state: SeaState,
    /// Wave stretching of the schema, which the C++ does not read.
    pub stretching: bool,
    /// Excitation ramp (s); 0 for none.
    pub ramp_duration: f64,
    pub radiation: Radiation,
    pub excitation_method: ExcitationMethod,
    pub excitation_interpolation: ExcitationInterpolation,
    /// Excitation IRF truncation (s); 0 for none.
    pub excitation_truncation_time: f64,
    pub diagnostics_output_dir: String,
    pub output: OutputSettings,
    /// Common visualization settings; `render` is false as in a build without VSG.
    pub visual: VisualSettings,
    pub tdpf_visual: TdpfVisual,
    pub ignored: Vec<String>,
    pub notes: Vec<String>,
}

impl Default for TdpfDescription {
    fn default() -> Self {
        Self {
            name: "model".into(),
            use_degrees: true,
            files: FileHandler::default(),
            model_file: String::new(),
            solver_file: String::new(),
            h5_file: String::new(),
            h5_reference_points: Vec::new(),
            gravity: Vec3::new(0., 0., -9.8),
            sea_state: SeaState::default(),
            stretching: true,
            ramp_duration: 0.,
            radiation: Radiation::default(),
            excitation_method: ExcitationMethod::Auto,
            excitation_interpolation: ExcitationInterpolation::Cartesian,
            excitation_truncation_time: 0.,
            diagnostics_output_dir: String::new(),
            output: OutputSettings::default(),
            visual: VisualSettings::default(),
            tdpf_visual: TdpfVisual::default(),
            ignored: Vec::new(),
            notes: Vec::new(),
        }
    }
}

/// A number of a schema with a `minimum` and a `maximum`. The C++ reader checks no range,
/// so `compiled_quirks` keeps any number.
fn in_range(a: &At, lo: f64, hi: f64, options: ReadOptions) -> Res<f64> {
    let v = a.f64()?;
    if !(lo..=hi).contains(&v) && !options.compiled_quirks {
        return Err(a.error(format!("must be between {lo} and {hi}")));
    }
    Ok(v)
}

/// An integer of a schema with `minimum: 1`; any integer with `compiled_quirks`.
fn positive_int(a: &At, options: ReadOptions) -> Res<i32> {
    let v = a.i32()?;
    if v < 1 && !options.compiled_quirks {
        return Err(a.error("must be at least 1"));
    }
    Ok(v)
}

/// A free-text choice of the C++ (`ChTdpfSpectrum::type`, `ChTdpfSpreading::type`): one of
/// the documented names, or any text with `compiled_quirks`.
fn named(a: &At, options: ReadOptions, names: &[&str]) -> Res<String> {
    let text = a.string()?;
    if options.compiled_quirks || names.contains(&text.as_str()) {
        return Ok(text);
    }
    Err(a.error(format!("unknown value '{text}'")))
}

impl TdpfDescription {
    /// `ChParserTdpfYAML(file)`: read the simulation `text`, then its model and solver files
    /// through `read`, by the names that it gives (relative to its folder).
    pub fn load(
        label: &str,
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        options: ReadOptions,
    ) -> Res<Self> {
        let mut d = Self::default();
        let (mut ignored, mut notes) = (Vec::new(), Vec::new());
        let mut doc = Document {
            options,
            ignored: &mut ignored,
            notes: &mut notes,
        };
        doc.read(label, text, |a, _| {
            if a.must("type")?.upper()? != "TDPF" {
                return Err(a.error("the file is not of type TDPF"));
            }
            d.read_sim_data(a, options)?;
            d.model_file = a.must("model")?.string()?;
            d.solver_file = a.must("solver")?.string()?;
            Ok(())
        })?;
        let model_name = sibling(label, &d.model_file);
        let model = read(&d.model_file).ok_or_else(|| missing(&model_name))?;
        doc.read(&model_name, &model, |a, o| d.read_model(a, o))?;
        let solver_name = sibling(label, &d.solver_file);
        let solver = read(&d.solver_file).ok_or_else(|| missing(&solver_name))?;
        doc.read(&solver_name, &solver, |a, o| d.read_solver(a, o))?;
        d.ignored = ignored;
        d.notes = notes;
        Ok(d)
    }

    /// `ChParserTdpfYAML::LoadSimData`.
    fn read_sim_data(&mut self, a: &At, options: ReadOptions) -> Res<()> {
        if let Some(v) = a.opt("output") {
            self.output = OutputSettings::read(&v)?;
        }
        if let Some(v) = a.opt("visualization") {
            self.visual = VisualSettings::read(&v)?;
            let t = &mut self.tdpf_visual;
            if let Some(x) = v.opt("update_fps") {
                t.update_fps = in_range(&x, 0., f64::MAX, options)?;
            }
            if let Some(c) = v.opt("color_map") {
                t.color_type = listed(
                    &c.must("type")?,
                    options,
                    &["NONE", "HEIGHT", "VELOCITY"],
                    "NONE",
                )?;
                if let Some(x) = c.opt("map") {
                    t.color_map = listed(&x, options, &COLORMAPS, "JET")?;
                }
                if let Some(x) = c.opt("min") {
                    t.range[0] = x.f64()?;
                }
                if let Some(x) = c.opt("max") {
                    t.range[1] = x.f64()?;
                }
            }
        }
        self.visual.render = false;
        if let Some(sim) = a.opt("simulation") {
            if let Some(v) = sim.opt("gravity") {
                self.gravity = read_vec3(&v)?;
            }
        }
        Ok(())
    }

    /// `ChParserTdpfYAML::LoadModelData`.
    fn read_model(&mut self, yaml: &At, options: ReadOptions) -> Res<()> {
        let quirks = options.compiled_quirks;
        let model = yaml.must("model")?;
        if let Some(v) = model.opt("name") {
            self.name = v.string()?;
        }
        if let Some(v) = model.opt("angle_degrees") {
            self.use_degrees = v.bool()?;
        }
        self.files = FileHandler::read(&model)?;
        self.h5_file = model.must("h5_file")?.string()?;
        if let Some(points) = model.opt("h5_reference_points") {
            if !points.is_seq() {
                return Err(points.error("expected a sequence of points"));
            }
            if points.len() > MAX_REFERENCE_POINTS {
                return Err(points.error(format!("more than {MAX_REFERENCE_POINTS} points")));
            }
            for p in points.items()? {
                self.h5_reference_points.push(read_vec3(&p)?);
            }
        }
        let Some(waves) = model.opt("waves") else {
            return Ok(());
        };
        let s = &mut self.sea_state;
        let degrees = self.use_degrees;
        let direction = |v: &At| -> Res<f64> {
            let dir = v.f64()?;
            Ok(if degrees { dir } else { dir * (180. / PI) })
        };
        // A zero period gives an infinite angular frequency in the C++.
        let period = |v: &At| -> Res<f64> {
            let t = in_range(v, 0., f64::MAX, options)?;
            if t == 0. && !quirks {
                return Err(v.error("the period must be positive"));
            }
            Ok(t)
        };
        s.kind = choice(&waves.must("type")?, options, &WAVES, "none")?.into();
        // The schema allows these keys for every wave type.
        let unread: &[&str] = match s.kind.as_str() {
            "regular" => &[],
            "irregular" => &["phase", "stretching"],
            _ => &["height", "period", "phase", "stretching"],
        };
        for key in unread {
            unread_by_cpp(&waves, key, "for this wave type");
        }
        match s.kind.as_str() {
            "regular" => {
                let height = in_range(&waves.must("height")?, 0., f64::MAX, options)?;
                let t = period(&waves.must("period")?)?;
                s.amplitude = 0.5 * height;
                s.omega = TAU / t;
                if let Some(v) = waves.opt("phase") {
                    s.phase_rad = v.f64()?;
                }
                if let Some(v) = waves.opt("direction") {
                    s.direction_deg = direction(&v)?;
                }
                if let Some(v) = waves.opt("stretching") {
                    self.stretching = v.bool()?;
                }
            }
            "irregular" => {
                let mut p = Partition {
                    hs: in_range(&waves.must("height")?, 0., f64::MAX, options)?,
                    tp: period(&waves.must("period")?)?,
                    ..Partition::default()
                };
                if let Some(v) = waves.opt("spectrum") {
                    p.spectrum = named(&v, options, &["jonswap", "pierson_moskowitz"])?;
                }
                if let Some(v) = waves.opt("gamma") {
                    p.gamma = v.f64()?;
                }
                if let Some(v) = waves.opt("direction") {
                    p.mean_direction_deg = direction(&v)?;
                }
                if let Some(sp) = waves.opt("spreading") {
                    if let Some(v) = sp.opt("type") {
                        p.spreading = named(&v, options, &["none", "cos2s"])?;
                    }
                    if let Some(v) = sp.opt("s") {
                        p.s = v.f64()?;
                    }
                }
                s.partitions.push(p);
                if let Some(v) = waves.opt("frequency_min") {
                    s.omega_min = TAU * v.f64()?;
                }
                if let Some(v) = waves.opt("frequency_max") {
                    s.omega_max = TAU * v.f64()?;
                }
                if let Some(v) = waves.opt("nfrequencies") {
                    s.n_omega = positive_int(&v, options)?;
                }
                if let Some(dsc) = waves.opt("discretization") {
                    if let Some(v) = dsc.opt("n_omega") {
                        s.n_omega = positive_int(&v, options)?;
                    }
                    if let Some(v) = dsc.opt("n_theta") {
                        s.n_theta = positive_int(&v, options)?;
                    }
                }
                if i64::from(s.n_omega) * i64::from(s.n_theta) > MAX_WAVE_COMPONENTS {
                    return Err(waves.error(format!(
                        "more than {MAX_WAVE_COMPONENTS} frequency and direction bins"
                    )));
                }
                if let Some(v) = waves.opt("seed") {
                    s.seed = v.i32()?;
                }
                if let Some(v) = waves.opt("eta_file") {
                    s.eta_file_path = v.string()?;
                }
            }
            _ => {}
        }
        if let Some(v) = waves.opt("depth") {
            s.depth = in_range(&v, 0., f64::MAX, options)?;
        }
        if let Some(v) = waves.opt("ramp_duration") {
            self.ramp_duration = v.f64()?;
        }
        Ok(())
    }

    /// `ChParserTdpfYAML::LoadSolverData`.
    fn read_solver(&mut self, yaml: &At, options: ReadOptions) -> Res<()> {
        let r = &mut self.radiation;
        let mut window_at = None;
        if let Some(rad) = yaml.opt("radiation") {
            if let Some(v) = rad.opt("method") {
                r.method = choice(&v, options, &RADIATION, RadiationMethod::RirfConvolution)?;
            }
            if let Some(v) = rad.opt("truncation_time") {
                r.truncation_time = in_range(&v, 0., f64::MAX, options)?;
            }
            if let Some(sm) = rad.opt("smoothing") {
                if let Some(v) = sm.opt("type") {
                    r.smoothing_type = if options.compiled_quirks {
                        v.string()?.to_ascii_lowercase()
                    } else {
                        listed(&v, options, &["NONE", "SG", "MOVING_AVERAGE"], "NONE")?
                            .to_ascii_lowercase()
                    };
                }
                if let Some(v) = sm.opt("window_length") {
                    r.smoothing_window = v.i32()?;
                    window_at = Some(v);
                }
            }
            if let Some(t) = rad.opt("taper") {
                r.taper_enabled = true;
                for (key, slot) in [
                    ("start_fraction", &mut r.taper_start_fraction),
                    ("end_fraction", &mut r.taper_end_fraction),
                    ("final_amplitude", &mut r.taper_final_amplitude),
                ] {
                    if let Some(v) = t.opt(key) {
                        *slot = in_range(&v, 0., 1., options)?;
                    }
                }
                if let Some(v) = t.opt("enabled") {
                    r.taper_enabled = v.bool()?;
                }
            }
            if let Some(ss) = rad.opt("state_space") {
                for (key, slot) in [
                    ("max_order", &mut r.max_order),
                    ("max_hankel_size", &mut r.max_hankel_size),
                    ("r2_num_samples", &mut r.r2_num_samples),
                ] {
                    if let Some(v) = ss.opt(key) {
                        *slot = positive_int(&v, options)?;
                    }
                }
                if let Some(v) = ss.opt("r2_threshold") {
                    r.r2_threshold = in_range(&v, 0., 1., options)?;
                }
            }
            if let Some(dg) = rad.opt("diagnostics") {
                if let Some(v) = dg.opt("export_csv") {
                    r.export_csv = v.bool()?;
                }
            }
        }
        if let Some(exc) = yaml.opt("excitation") {
            if let Some(v) = exc.opt("method") {
                self.excitation_method = choice(&v, options, &EXCITATION, ExcitationMethod::Auto)?;
            }
            if let Some(v) = exc.opt("interpolation") {
                self.excitation_interpolation = choice(
                    &v,
                    options,
                    &INTERPOLATION,
                    ExcitationInterpolation::Cartesian,
                )?;
            }
            if let Some(v) = exc.opt("truncation_time") {
                self.excitation_truncation_time = in_range(&v, 0., f64::MAX, options)?;
            }
        }
        if let Some(dg) = yaml.opt("diagnostics") {
            if let Some(v) = dg.opt("output_dir") {
                self.diagnostics_output_dir = v.string()?;
            }
        }
        let r = &mut self.radiation;
        if r.smoothing_type != "none" {
            // The C++ widens the window to an odd length of at least 3, with a warning.
            if r.smoothing_window < 3 && !options.compiled_quirks {
                if let Some(v) = &window_at {
                    return Err(v.error("the window must be at least 3"));
                }
            }
            let mut window = r.smoothing_window.max(3);
            if window % 2 == 0 {
                window += 1;
            }
            r.smoothing_window = window;
        }
        let processing = r.smoothing_type != "none" || r.taper_enabled;
        if r.method == RadiationMethod::StateSpace && processing {
            return Err(yaml
                .error("radiation smoothing and taper are only supported with RIRF_CONVOLUTION"));
        }
        Ok(())
    }

    /// The values as `path,value` rows, in the layout of the C++ reference table.
    pub fn rows(&self, out: &mut Rows, path: &str) {
        let p = path;
        out.text(&format!("{p}.name"), &self.name);
        out.flag(&format!("{p}.use_degrees"), self.use_degrees);
        self.files.rows(&format!("{p}.files"), out);
        out.text(&format!("{p}.h5_file"), &self.h5_file);
        out.num(
            &format!("{p}.h5_reference_points.n"),
            self.h5_reference_points.len() as f64,
        );
        for (i, v) in self.h5_reference_points.iter().enumerate() {
            out.vec3(&format!("{p}.h5_reference_points.{i}"), *v);
        }
        out.vec3(&format!("{p}.gravity"), self.gravity);
        let s = &self.sea_state;
        let q = format!("{p}.sea_state");
        out.text(&format!("{q}.type"), &s.kind);
        for (key, v) in [
            ("depth", s.depth),
            ("g", s.g),
            ("amplitude", s.amplitude),
            ("omega", s.omega),
            ("direction_deg", s.direction_deg),
            ("phase_rad", s.phase_rad),
        ] {
            out.num(&format!("{q}.{key}"), v);
        }
        out.num(&format!("{q}.partitions.n"), s.partitions.len() as f64);
        for (i, a) in s.partitions.iter().enumerate() {
            let r = format!("{q}.partitions.{i}");
            out.text(&format!("{r}.spectrum.type"), &a.spectrum);
            out.num(&format!("{r}.spectrum.Hs"), a.hs);
            out.num(&format!("{r}.spectrum.Tp"), a.tp);
            out.num(&format!("{r}.spectrum.gamma"), a.gamma);
            out.text(&format!("{r}.spreading.type"), &a.spreading);
            out.num(
                &format!("{r}.spreading.mean_direction_deg"),
                a.mean_direction_deg,
            );
            out.num(&format!("{r}.spreading.s"), a.s);
        }
        out.text(&format!("{q}.eta_file_path"), &s.eta_file_path);
        out.num(&format!("{q}.n_omega"), f64::from(s.n_omega));
        out.num(&format!("{q}.n_theta"), f64::from(s.n_theta));
        out.num(&format!("{q}.omega_min"), s.omega_min);
        out.num(&format!("{q}.omega_max"), s.omega_max);
        out.num(&format!("{q}.seed"), f64::from(s.seed));
        out.num(&format!("{p}.ramp_duration"), self.ramp_duration);
        let r = &self.radiation;
        out.text(
            &format!("{p}.radiation.method"),
            name_of(&RADIATION, r.method),
        );
        out.num(&format!("{p}.radiation.truncation_time"), r.truncation_time);
        out.text(&format!("{p}.radiation.smoothing_type"), &r.smoothing_type);
        out.num(
            &format!("{p}.radiation.smoothing_window"),
            f64::from(r.smoothing_window),
        );
        out.flag(&format!("{p}.radiation.taper_enabled"), r.taper_enabled);
        out.num(
            &format!("{p}.radiation.taper_start_fraction"),
            r.taper_start_fraction,
        );
        out.num(
            &format!("{p}.radiation.taper_end_fraction"),
            r.taper_end_fraction,
        );
        out.num(
            &format!("{p}.radiation.taper_final_amplitude"),
            r.taper_final_amplitude,
        );
        out.flag(&format!("{p}.radiation.export_csv"), r.export_csv);
        out.num(&format!("{p}.radiation.max_order"), f64::from(r.max_order));
        out.num(&format!("{p}.radiation.r2_threshold"), r.r2_threshold);
        out.num(
            &format!("{p}.radiation.max_hankel_size"),
            f64::from(r.max_hankel_size),
        );
        out.num(
            &format!("{p}.radiation.r2_num_samples"),
            f64::from(r.r2_num_samples),
        );
        out.text(
            &format!("{p}.excitation.method"),
            name_of(&EXCITATION, self.excitation_method),
        );
        out.text(
            &format!("{p}.excitation.interpolation"),
            name_of(&INTERPOLATION, self.excitation_interpolation),
        );
        out.num(
            &format!("{p}.excitation.truncation_time"),
            self.excitation_truncation_time,
        );
        out.text(
            &format!("{p}.diagnostics_output_dir"),
            &self.diagnostics_output_dir,
        );
        self.visual.rows(&format!("{p}.visual"), out);
        self.output.rows(&format!("{p}.output"), out);
        let (v, p) = (&self.tdpf_visual, format!("{p}.tdpf_visual"));
        out.num(&format!("{p}.update_fps"), v.update_fps);
        out.text(&format!("{p}.color_type"), v.color_type);
        out.text(&format!("{p}.color_map"), v.color_map);
        out.num(&format!("{p}.range.x"), v.range[0]);
        out.num(&format!("{p}.range.y"), v.range[1]);
    }
}
