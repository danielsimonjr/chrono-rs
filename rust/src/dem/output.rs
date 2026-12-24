//! Output settings and particle files of `ChSystemDem`: `CHDEM_VERBOSITY`,
//! `CHDEM_MESH_VERBOSITY`, `CHDEM_OUTPUT_MODE` and `CHDEM_OUTPUT_FLAGS` of
//! ChDemDefines.h, `GET_OUTPUT_SETTING`, the `*_PRINTF` macros,
//! `SetParticleOutputMode`, `SetParticleOutputFlags`, `SetVerbosity`,
//! `SetMeshVerbosity` and `WriteParticleFile` with its CSV and raw writers.
use super::json::FrictionMode;
use super::{Dem, Vec3};

/// `CHDEM_VERBOSITY`: what the system prints. The default is `Info`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verbosity {
    /// `QUIET = 0`.
    Quiet = 0,
    /// `INFO = 1`.
    Info = 1,
    /// `METRICS = 2`.
    Metrics = 2,
}

/// `CHDEM_MESH_VERBOSITY`: what mesh operations print. The default is
/// `Quiet`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshVerbosity {
    /// `QUIET = 0`.
    Quiet = 0,
    /// `INFO = 1`.
    Info = 1,
}

/// The macros of ChDemDefines.h that guard a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Message {
    /// `INFO_PRINTF`: printed at `Info` and `Metrics`.
    Info,
    /// `METRICS_PRINTF`: printed at `Metrics` only.
    Metrics,
    /// `MESH_INFO_PRINTF`: printed at mesh verbosity `Info`.
    MeshInfo,
    /// `CONDITIONAL_PRINTF`: printed when its flag is true.
    Conditional(bool),
}

/// `CHDEM_OUTPUT_MODE`: the format of [Dem::particle_file]. The default is
/// `Csv`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputMode {
    /// Comma-separated text with a header line.
    Csv = 0,
    /// Native-endian f32 values, as `WriteRawParticles` writes them (the
    /// port writes little-endian).
    Binary = 1,
    /// HDF5, which the compiled library without HDF5 refuses.
    Hdf5 = 2,
    /// No file.
    None = 3,
}

/// `CHDEM_OUTPUT_FLAGS::ABSV`: speed (m/s).
pub const ABSV: u32 = 1;
/// `CHDEM_OUTPUT_FLAGS::VEL_COMPONENTS`: velocity (m/s).
pub const VEL_COMPONENTS: u32 = 2;
/// `CHDEM_OUTPUT_FLAGS::FIXITY`: 1 for a fixed grain.
pub const FIXITY: u32 = 4;
/// `CHDEM_OUTPUT_FLAGS::ANG_VEL_COMPONENTS`: angular velocity (rad/s),
/// written only with friction.
pub const ANG_VEL_COMPONENTS: u32 = 8;
/// `CHDEM_OUTPUT_FLAGS::FORCE_COMPONENTS`: contact force (N), CSV only.
pub const FORCE_COMPONENTS: u32 = 16;
const ALL_FLAGS: u32 = 31;

/// `GET_OUTPUT_SETTING`: whether `flags` hold `setting`.
pub fn output_setting(flags: u32, setting: u32) -> bool {
    flags & setting != 0
}

impl Verbosity {
    /// Whether a message guarded by `message` prints at this level and at
    /// mesh verbosity `mesh`.
    pub fn prints(self, mesh: MeshVerbosity, message: Message) -> bool {
        match message {
            Message::Info => self != Verbosity::Quiet,
            Message::Metrics => self == Verbosity::Metrics,
            Message::MeshInfo => mesh == MeshVerbosity::Info,
            Message::Conditional(flag) => flag,
        }
    }
}

impl Dem {
    /// `SetVerbosity`.
    pub fn set_verbosity(&mut self, level: Verbosity) {
        self.output.verbosity = level;
    }

    /// The verbosity, `Info` by default.
    pub fn verbosity(&self) -> Verbosity {
        self.output.verbosity
    }

    /// `SetMeshVerbosity`.
    pub fn set_mesh_verbosity(&mut self, level: MeshVerbosity) {
        self.output.mesh_verbosity = level;
    }

    /// The mesh verbosity, `Quiet` by default.
    pub fn mesh_verbosity(&self) -> MeshVerbosity {
        self.output.mesh_verbosity
    }

    /// `SetParticleOutputMode`.
    pub fn set_output_mode(&mut self, mode: OutputMode) {
        self.output.mode = mode;
    }

    /// The output mode, `Csv` by default.
    pub fn output_mode(&self) -> OutputMode {
        self.output.mode
    }

    /// `SetParticleOutputFlags`: a sum of the `CHDEM_OUTPUT_FLAGS`. Returns
    /// false, with the flags unchanged, for a bit outside them.
    pub fn set_output_flags(&mut self, flags: u32) -> bool {
        if flags & !ALL_FLAGS != 0 {
            return false;
        }
        self.output.flags = flags;
        true
    }

    /// The output flags, `ABSV` by default.
    pub fn output_flags(&self) -> u32 {
        self.output.flags
    }

    /// `WriteParticleFile`: the bytes of the particle file in the output
    /// mode, or None for `Hdf5`, which the compiled library without HDF5
    /// refuses. `None` mode gives an empty file. Positions, velocities and
    /// speeds are rounded to f32 as the C++ writes them.
    pub fn particle_file(&self) -> Option<Vec<u8>> {
        match self.output.mode {
            OutputMode::Csv => Some(self.particle_csv().into_bytes()),
            OutputMode::Binary => Some(self.particle_raw()),
            OutputMode::Hdf5 => None,
            OutputMode::None => Some(Vec::new()),
        }
    }

    // The values of one grain in the order of the C++ writers; the bool
    // marks values the CSV writer prints as double.
    fn particle_row(&self, id: usize, csv: bool) -> Vec<(f64, bool)> {
        let flags = self.output.flags;
        let has = |s| output_setting(flags, s);
        let p = self.particles[id];
        let single = |v: f64| (f64::from(v as f32), false);
        let mut row: Vec<(f64, bool)> = [p.position.x, p.position.y, p.position.z]
            .map(single)
            .into();
        if has(VEL_COMPONENTS) {
            row.extend([p.velocity.x, p.velocity.y, p.velocity.z].map(single));
        }
        if has(ABSV) {
            row.push(single(p.velocity.norm()));
        }
        if csv && has(FIXITY) {
            row.push((f64::from(u8::from(self.is_fixed(id) == Some(true))), true));
        }
        if self.friction_mode() != FrictionMode::Frictionless && has(ANG_VEL_COMPONENTS) {
            let w = self.angular_velocity(id).unwrap_or_default();
            let wrap = |v: f64| if csv { (v, true) } else { single(v) };
            row.extend([w.x, w.y, w.z].map(wrap));
        }
        if csv && has(FORCE_COMPONENTS) {
            let a = self.particle_acceleration(id).unwrap_or_default() - self.gravity;
            row.extend([a.x, a.y, a.z].map(|v| (v * self.mass, true)));
        }
        row
    }

    // WriteCsvParticles: a header, then one line per grain in the default
    // ostream format (six significant digits).
    fn particle_csv(&self) -> String {
        let has = |s| output_setting(self.output.flags, s);
        let mut text = String::from("x,y,z");
        if has(VEL_COMPONENTS) {
            text.push_str(",vx,vy,vz");
        }
        if has(ABSV) {
            text.push_str(",absv");
        }
        if has(FIXITY) {
            text.push_str(",fixed");
        }
        if self.friction_mode() != FrictionMode::Frictionless && has(ANG_VEL_COMPONENTS) {
            text.push_str(",wx,wy,wz");
        }
        if has(FORCE_COMPONENTS) {
            text.push_str(",fx,fy,fz");
        }
        text.push('\n');
        for id in 0..self.particles.len() {
            let row: Vec<String> = self
                .particle_row(id, true)
                .into_iter()
                .map(|(v, _)| crate::cxx_text::stream(v))
                .collect();
            text.push_str(&row.join(","));
            text.push('\n');
        }
        text
    }

    /// `ReadCsvParticles` with `rows` as `totRow`, and `ReadParticleFile`
    /// with `rows` = `usize::MAX`: grains from the text of a CSV particle
    /// file, as [Dem::particle_file] writes it. The header is the first line
    /// that is not blank and must hold `x,y,z`; `vx,vy,vz`, `absv`, `fixed`
    /// and `wx,wy,wz` in it select the columns that follow (as
    /// `quarryCsvFormat` does), and other columns at the end are ignored.
    /// Blank lines are skipped and reading stops after `rows` grains. Each
    /// position, velocity and angular velocity is read as f32 (m, m/s,
    /// rad/s) and a fixity other than 0 fixes the grain. As `SetParticles`,
    /// the system must hold no grains yet. Returns the number of grains
    /// added, or None, with the system unchanged, for a system with grains,
    /// a header without `x,y,z`, a missing or malformed field, or a value
    /// that is not finite, where the C++ stops or throws.
    pub fn read_particle_csv(&mut self, text: &str, rows: usize) -> Option<usize> {
        if !self.particles.is_empty() {
            return None;
        }
        let blank = |line: &str| line.trim_start_matches(' ').is_empty();
        let mut lines = text.lines().skip_while(|l| blank(l));
        let header = lines.next()?;
        if !header.contains("x,y,z") {
            return None;
        }
        let velocity = header.contains("vx,vy,vz");
        let absv = header.contains("absv");
        let fixity = header.contains("fixed");
        let spin = header.contains("wx,wy,wz");
        // std::stof of one column, as f32.
        fn float(fields: &mut std::str::Split<'_, char>) -> Option<f64> {
            let v: f32 = fields.next()?.trim().parse().ok()?;
            v.is_finite().then_some(f64::from(v))
        }
        fn vector(fields: &mut std::str::Split<'_, char>) -> Option<Vec3> {
            Some(Vec3::new(float(fields)?, float(fields)?, float(fields)?))
        }
        let mut grains = Vec::new();
        for line in lines.filter(|l| !blank(l)) {
            if grains.len() >= rows {
                break;
            }
            let fields = &mut line.split(',');
            let position = vector(fields)?;
            let v = if velocity {
                vector(fields)?
            } else {
                Vec3::ZERO
            };
            if absv {
                fields.next()?;
            }
            let fixed = if fixity {
                fields.next()?.trim().parse::<i32>().ok()? != 0
            } else {
                false
            };
            let w = if spin { vector(fields)? } else { Vec3::ZERO };
            grains.push((position, v, fixed, w));
        }
        let mut next = self.clone();
        for &(position, v, fixed, w) in &grains {
            let id = next.add_particle(position, v)?;
            if fixed && !next.set_fixed(id, true) {
                return None;
            }
            if w != Vec3::ZERO && !next.set_angular_velocity(id, w) {
                return None;
            }
        }
        *self = next;
        Some(grains.len())
    }

    // WriteRawParticles: f32 values without fixity or forces.
    fn particle_raw(&self) -> Vec<u8> {
        let mut bytes = Vec::new();
        for id in 0..self.particles.len() {
            for (v, _) in self.particle_row(id, false) {
                bytes.extend((v as f32).to_le_bytes());
            }
        }
        bytes
    }
}

// Output settings of one system.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct OutputSettings {
    pub verbosity: Verbosity,
    pub mesh_verbosity: MeshVerbosity,
    pub mode: OutputMode,
    pub flags: u32,
}

impl Default for OutputSettings {
    fn default() -> Self {
        OutputSettings {
            verbosity: Verbosity::Info,
            mesh_verbosity: MeshVerbosity::Quiet,
            mode: OutputMode::Csv,
            flags: ABSV,
        }
    }
}
