#![allow(non_snake_case)]
//! Chrono's ChPac02Tire and Pac02Tire (Rainer Gericke, Project Chrono,
//! BSD-3-Clause): the Magic Formula 5.2 force element tire (Pacejka 2002) with
//! the ADAMS/Car TIR parameter reader, combined slip, overturning, rolling and
//! aligning moments and a Dahl bristle at low speed.
//!
//! The historical C++ reference (47d2a9b0d1) differs in seven places. With
//! [Pac02Tire::compiled_quirks] false the documented behaviour applies:
//! 1. `ChPac02Tire::Synchronize` clamps `m_states.gamma` but never assigns the
//!    camber angle to it (the assignment was dropped in commit 744013c891), so
//!    camber never reaches the force law. Here the contact-frame camber is
//!    clamped to the camber limit and used.
//! 2. `LoadSectionConditions` declares its found flags inside the line loop, so
//!    `m_tire_conditions_found` is always false and the pressure terms and
//!    `QSY1` are zeroed even when `[TIRE_CONDITIONS]` exists. Here the flag is
//!    true when both `IP` and `IP_NOM` are given. An inline pressure
//!    comment no longer removes the last digit before the dollar sign.
//! 3. The TIR reader never loads `PDX3`, which the JSON reader loads.
//! 4. `GetNormalStiffnessForce` reads `dpi` of the previous step, which is
//!    uninitialized before the first contact and 1 after a separation. Here the
//!    pressure ratio follows from the parameters.
//! 5. `LoadVerticalTable` and `LoadBottomingTable` (ChPac02Tire.cpp:1451-1478
//!    and the function after it) skip comment lines but pass a blank line to
//!    `std::stod`, which throws: the 70 psi file of `FEDA_Pac02Tire` ends its
//!    `[DEFLECTION_LOAD_CURVE]` with one. Here a blank line carries no data
//!    and is skipped; with `compiled_quirks` the file is refused.
//! 6. The original normalized friction ellipse divided by zero at rest or
//!    on a slip axis. When a denominator vanishes, only the absence of
//!    paired slip preserves the corresponding uncombined force.
//! 7. The rolling resistance used a zero speed scale in a system without
//!    gravity. In that case only the speed correction is now omitted.
//!
//! `compiled_quirks` retains the historical path for archived fixtures.
use super::handling::{
    blend, dahl, interpolate, read_numbers, reported, signum, valid_table, write_numbers, Contact,
    HandlingKinematics, Inputs, Rule,
};
use super::TMeasyState;
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    vehicle_json::Object,
};
use std::f64::consts::{FRAC_PI_2, PI};

macro_rules! coefficients {
    ($($tir:literal, $json:literal { $($name:ident = $default:expr),* $(,)? })*) => {
        /// Magic Formula coefficients and scale factors named as in a TIR file.
        #[derive(Clone, Debug, PartialEq)]
        pub struct Pac02Coefficients { $($(pub $name: f64,)*)* }

        impl Default for Pac02Coefficients {
            fn default() -> Self { Self { $($($name: $default,)*)* } }
        }

        impl Pac02Coefficients {
            // TIR section, JSON section and the coefficient names it carries.
            const SECTIONS: &'static [(&'static str, &'static str, &'static [&'static str])] =
                &[$(($tir, $json, &[$(stringify!($name)),*]),)*];

            fn slot(&mut self, name: &str) -> Option<&mut f64> {
                match name { $($(stringify!($name) => Some(&mut self.$name),)*)* _ => None }
            }

            fn values(&self) -> Vec<f64> { vec![$($(self.$name,)*)*] }

            fn set_values(&mut self, v: &[f64]) -> Option<()> {
                let mut it = v.iter().copied();
                $($(self.$name = it.next()?;)*)*
                it.next().is_none().then_some(())
            }
        }
    };
}

coefficients! {
    "[VERTICAL]", "Vertical" { QFZ1 = 0., QFZ2 = 0., QFZ3 = 0., QPFZ1 = 0., QV2 = 0. }
    "[SCALING_COEFFICIENTS]", "Scaling Factors" {
        LFZO = 1., LCX = 1., LMUX = 1., LEX = 1., LKX = 1., LHX = 1., LVX = 1., LGAX = 1.,
        LCY = 1., LMUY = 1., LEY = 1., LKY = 1., LHY = 1., LVY = 1., LGAY = 1., LTR = 1.,
        LRES = 1., LGAZ = 1., LXAL = 1., LYKA = 1., LVYKA = 1., LS = 1., LSGKP = 1.,
        LSGAL = 1., LGYR = 1., LMX = 1., LVMX = 1., LMY = 1., LIP = 1., LKYG = 1., LCZ = 1.,
    }
    "[LONGITUDINAL_COEFFICIENTS]", "Longitudinal Coefficients" {
        PCX1 = 0., PDX1 = 0., PDX2 = 0., PDX3 = 0., PEX1 = 0., PEX2 = 0., PEX3 = 0.,
        PEX4 = 0., PKX1 = 0., PKX2 = 0., PKX3 = 0., PHX1 = 0., PHX2 = 0., PVX1 = 0.,
        PVX2 = 0., RBX1 = 0., RBX2 = 0., RCX1 = 0., REX1 = 0., REX2 = 0., RHX1 = 0.,
        PTX1 = 0., PTX2 = 0., PTX3 = 0., PPX1 = 0., PPX2 = 0., PPX3 = 0., PPX4 = 0.,
    }
    "[OVERTURNING_COEFFICIENTS]", "Overturning Coefficients" {
        QSX1 = 0., QSX2 = 0., QSX3 = 0., QSX4 = 0., QSX5 = 0., QSX6 = 0., QSX7 = 0.,
        QSX8 = 0., QSX9 = 0., QSX10 = 0., QSX11 = 0., QPX1 = 0.,
    }
    "[LATERAL_COEFFICIENTS]", "Lateral Coefficients" {
        PCY1 = 0., PDY1 = 0., PDY2 = 0., PDY3 = 0., PEY1 = 0., PEY2 = 0., PEY3 = 0.,
        PEY4 = 0., PKY1 = 0., PKY2 = 0., PKY3 = 0., PHY1 = 0., PHY2 = 0., PHY3 = 0.,
        PVY1 = 0., PVY2 = 0., PVY3 = 0., PVY4 = 0., RBY1 = 0., RBY2 = 0., RBY3 = 0.,
        RCY1 = 0., REY1 = 0., REY2 = 0., RHY1 = 0., RHY2 = 0., RVY1 = 0., RVY2 = 0.,
        RVY3 = 0., RVY4 = 0., RVY5 = 0., RVY6 = 0., PTY1 = 0., PTY2 = 0., PPY1 = 0.,
        PPY2 = 0., PPY3 = 0., PPY4 = 0.,
    }
    "[ROLLING_COEFFICIENTS]", "Rolling Coefficients" {
        QSY1 = 0., QSY2 = 0., QSY3 = 0., QSY4 = 0., QSY5 = 0., QSY6 = 0., QSY7 = 0., QSY8 = 0.,
    }
    "[ALIGNING_COEFFICIENTS]", "Aligning Coefficients" {
        QBZ1 = 0., QBZ2 = 0., QBZ3 = 0., QBZ4 = 0., QBZ5 = 0., QBZ9 = 0., QBZ10 = 0.,
        QCZ1 = 0., QDZ1 = 0., QDZ2 = 0., QDZ3 = 0., QDZ4 = 0., QDZ6 = 0., QDZ7 = 0.,
        QDZ8 = 0., QDZ9 = 0., QEZ1 = 0., QEZ2 = 0., QEZ3 = 0., QEZ4 = 0., QEZ5 = 0.,
        QHZ1 = 0., QHZ2 = 0., QHZ3 = 0., QHZ4 = 0., QPZ1 = 0., QPZ2 = 0., SSZ1 = 0.,
        SSZ2 = 0., SSZ3 = 0., SSZ4 = 0., QTZ1 = 0., MBELT = 0.,
    }
}

/// Coefficients that the C++ zeroes when no tire conditions were found.
const PRESSURE: [&str; 12] = [
    "PPX1", "PPX2", "PPX3", "PPX4", "PPY1", "PPY2", "PPY3", "PPY4", "QSY1", "QSY2", "QSY8", "QPFZ1",
];

/// Coefficients whose sign flips when a tire is mounted on the other side.
const MIRROR: [&str; 18] = [
    "RHX1", "QSX1", "PEY3", "PHY1", "PHY2", "PVY1", "PVY2", "RBY3", "RVY1", "RVY2", "QBZ4", "QDZ3",
    "QDZ6", "QDZ7", "QEZ4", "QHZ1", "QHZ2", "SSZ1",
];

/// ChPac02Tire parameters in SI units. Create one from a JSON description or a
/// TIR file, then mount it with [Pac02Tire::mounted]. The bristle history
/// belongs to the mounted wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct Pac02Tire {
    pub mass: f64,
    pub inertia: Vec3,
    /// Friction coefficient of the road used for the coefficients (`mu0`).
    pub friction: f64,
    /// Camber limit in radians. The default is 3 degrees.
    pub gamma_limit: f64,
    /// True when the tire was measured on the right side.
    pub measured_right: bool,
    /// Flip the asymmetric coefficients when the mount side differs.
    pub allow_mirroring: bool,
    /// TIR `USE_MODE`: 1 pure longitudinal, 2 pure lateral, 3 uncombined,
    /// 4 combined slip. Every other value gives the vertical force only.
    pub use_mode: i32,
    /// Combine the forces with the friction ellipse (`FE_METHOD`).
    pub friction_ellipse: bool,
    pub unloaded_radius: f64,
    pub tire_width: f64,
    pub vertical_stiffness: f64,
    pub vertical_damping: f64,
    /// Nominal wheel load in N.
    pub nominal_load: f64,
    /// Inflation pressure and nominal pressure in Pa.
    pub pressure: f64,
    pub nominal_pressure: f64,
    pub coefficients: Pac02Coefficients,
    /// Optional `[depth, force]` bottoming table with at least three points.
    pub bottoming: Vec<[f64; 2]>,
    /// Reproduce the historical C++ behavior described in the module documentation.
    pub compiled_quirks: bool,
    /// Gravity magnitude in m/s² for the rolling resistance speed scale.
    pub gravity: f64,
    /// True after [Pac02Tire::mounted] flipped the asymmetric coefficients.
    pub mirrored: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

// strtod on the longest numeric prefix, after leading white space.
fn stod(s: &str) -> Option<(f64, usize)> {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && matches!(b[i], b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
        i += 1;
    }
    let start = i;
    if i < b.len() && matches!(b[i], b'+' | b'-') {
        i += 1;
    }
    let digits = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    let mut count = i - digits;
    if i < b.len() && b[i] == b'.' {
        i += 1;
        let frac = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        count += i - frac;
    }
    if count == 0 {
        return None;
    }
    if i < b.len() && matches!(b[i], b'e' | b'E') {
        let mut j = i + 1;
        if j < b.len() && matches!(b[j], b'+' | b'-') {
            j += 1;
        }
        let exp = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > exp {
            i = j;
        }
    }
    s[start..i].parse().ok().map(|v| (v, i))
}

// stoi: optional sign and digits after white space.
fn stoi(s: &str) -> Option<i32> {
    let text = s.trim_start();
    let end = text
        .char_indices()
        .find(|&(n, c)| !(c.is_ascii_digit() || (n == 0 && matches!(c, '+' | '-'))))
        .map_or(text.len(), |(n, _)| n);
    text[..end].parse().ok()
}

// The fgets(line, 200, fp) chunks of a file, and whether the last chunk
// ended at the end of the file without a line feed.
fn chunks(text: &str) -> (Vec<String>, bool) {
    let bytes: Vec<u8> = text.bytes().filter(|&c| c != b'\r').collect();
    let mut out = Vec::new();
    let mut at = 0;
    let mut open = false;
    while at < bytes.len() {
        let mut end = at;
        while end < bytes.len() && end - at < 199 {
            end += 1;
            if bytes[end - 1] == b'\n' {
                break;
            }
        }
        open = end == bytes.len() && bytes[end - 1] != b'\n';
        out.push(String::from_utf8_lossy(&bytes[at..end]).into_owned());
        at = end;
    }
    (out, open)
}

enum Row<'a> {
    Skip,
    End,
    Data(&'a str),
}

// Leading white space, comment and section tests, then the trailing comment cut.
fn row(chunk: &str, table: bool) -> Row<'_> {
    let s = chunk.trim_start_matches([' ', '\t']);
    match s.chars().next() {
        Some('!' | '$') => Row::Skip,
        Some('{') if table => Row::Skip,
        Some('[') => Row::End,
        _ => Row::Data(match s.find('$') {
            // substr(0, trpos - 1) drops the character before the dollar sign.
            Some(at) => &s[..at.saturating_sub(1)],
            None => s,
        }),
    }
}

struct Tir {
    lines: Vec<String>,
    open: bool,
}

impl Tir {
    fn new(text: &str) -> Self {
        let (lines, open) = chunks(text);
        Self { lines, open }
    }

    // Index of the line after the first non-comment line that contains `name`.
    fn section(&self, name: &str) -> Option<usize> {
        self.lines
            .iter()
            .position(|l| {
                let s = l.trim_start_matches([' ', '\t']);
                !s.starts_with(['!', '$']) && s.contains(name)
            })
            .map(|n| n + 1)
    }

    // `key = value` pairs, keys cut at the first space, as the loaders do.
    fn pairs(&self, name: &str) -> Option<Vec<(String, String)>> {
        self.read_pairs(name, true)
    }

    fn read_pairs(&self, name: &str, legacy_comments: bool) -> Option<Vec<(String, String)>> {
        let mut out = Vec::new();
        for chunk in &self.lines[self.section(name)?..] {
            // LoadSectionConditions parses the numeric prefix even if '$'
            // immediately follows the last digit. Other loaders cut one byte earlier.
            let line = if legacy_comments {
                chunk.as_str()
            } else {
                chunk.split('$').next()?
            };
            match row(line, false) {
                Row::End => break,
                Row::Skip => {}
                Row::Data(s) => {
                    let Some(eq) = s.find('=') else { continue };
                    let key = s[..eq].split(' ').next().unwrap_or("");
                    out.push((key.to_owned(), s[eq + 1..].to_owned()));
                }
            }
        }
        Some(out)
    }

    // The historical loader lost a last row that lacked a final line feed.
    // The outer None is a malformed row, the inner None an absent section.
    fn table(&self, name: &str, compiled_quirks: bool) -> Option<Option<Vec<[f64; 2]>>> {
        let Some(first) = self.section(name) else {
            return Some(None);
        };
        let mut out = Vec::new();
        for (n, chunk) in self.lines.iter().enumerate().skip(first) {
            if compiled_quirks && self.open && n + 1 == self.lines.len() {
                break;
            }
            let line = if compiled_quirks {
                chunk.as_str()
            } else {
                // Keep the entire last number even without a space before the comment.
                chunk.split(['$', '!']).next()?.trim()
            };
            match row(line, true) {
                Row::End => break,
                Row::Skip => {}
                Row::Data(s) if !compiled_quirks && s.trim().is_empty() => {}
                Row::Data(s) => {
                    let (x, used) = stod(s)?;
                    let (y, length) = stod(&s[used..])?;
                    if !compiled_quirks && !s[used + length..].trim().is_empty() {
                        return None;
                    }
                    out.push([x, y]);
                }
            }
        }
        Some(Some(out))
    }
}

impl Pac02Tire {
    /// Build a tire from the text of an ADAMS/Car TIR file, applying the unit
    /// conversions of its `[UNITS]` section. `compiled_quirks` selects the library
    /// as built, see the module documentation. Returns None for an unknown
    /// file format, a missing numeric value or invalid parameters.
    pub fn from_tir(
        text: &str,
        mass: f64,
        inertia: Vec3,
        friction: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let tir = Tir::new(text);
        let mut units = Units::default();
        if let Some(pairs) = tir.units() {
            units.apply(&pairs);
        }
        let mut t = Self {
            mass,
            inertia,
            friction,
            gamma_limit: 3.0 * (PI / 180.0),
            measured_right: false,
            allow_mirroring: true,
            use_mode: 0,
            friction_ellipse: true,
            unloaded_radius: 0.,
            tire_width: 0.,
            vertical_stiffness: 0.,
            vertical_damping: 0.,
            nominal_load: 0.,
            pressure: 200000.,
            nominal_pressure: 200000.,
            coefficients: Pac02Coefficients::default(),
            bottoming: Vec::new(),
            compiled_quirks,
            gravity: 9.81,
            mirrored: false,
        };
        if let Some(pairs) = tir.pairs("[MODEL]") {
            for (key, value) in pairs {
                let quoted = || {
                    let (a, b) = (value.find('\'')?, value.rfind('\'')?);
                    value.get(a..=b)
                };
                match key.as_str() {
                    "PROPERTY_FILE_FORMAT" => {
                        if !matches!(quoted()?, "'PAC2002'" | "'MF_05'") {
                            return None;
                        }
                    }
                    "TYRESIDE" => t.measured_right = !matches!(quoted()?, "'LEFT'" | "'UNKNOWN'"),
                    "FE_METHOD" => {
                        if matches!(quoted()?, "'NO'" | "'no'") {
                            t.friction_ellipse = false;
                        }
                    }
                    "USE_MODE" => t.use_mode = stoi(&value)?,
                    "FITTYP" => {
                        stoi(&value)?;
                    }
                    "VXLOW" | "LONGVL" => {
                        stod(&value)?;
                    }
                    _ => {}
                }
            }
        }
        let number = |value: &str| stod(value).map(|v| v.0);
        if let Some(pairs) = tir.pairs("[DIMENSION]") {
            for (key, value) in pairs {
                match key.as_str() {
                    "UNLOADED_RADIUS" => t.unloaded_radius = units.length * number(&value)?,
                    "WIDTH" => t.tire_width = units.length * number(&value)?,
                    "ASPECT_RATIO" => {
                        number(&value)?;
                    }
                    "RIM_RADIUS" | "RIM_WIDTH" => {
                        number(&value)?;
                    }
                    _ => {}
                }
            }
        }
        if let Some(pairs) = tir.pairs("[VERTICAL]") {
            for (key, value) in pairs {
                match key.as_str() {
                    "VERTICAL_STIFFNESS" => {
                        t.vertical_stiffness = units.stiffness() * number(&value)?
                    }
                    "VERTICAL_DAMPING" => t.vertical_damping = units.damping() * number(&value)?,
                    "FNOMIN" => t.nominal_load = units.force * number(&value)?,
                    "BREFF" | "DREFF" | "FREFF" => {
                        number(&value)?;
                    }
                    "TIRE_MASS" => {
                        number(&value)?;
                    }
                    "QFZ1" | "QFZ2" | "QFZ3" | "QPFZ1" | "QV2" => {
                        *t.coefficients.slot(&key)? = number(&value)?;
                    }
                    _ => {}
                }
            }
        }
        for &(section, _, names) in &Pac02Coefficients::SECTIONS[1..] {
            let Some(pairs) = tir.pairs(section) else {
                continue;
            };
            for (key, value) in pairs {
                // The historical C++ TIR reader never loaded PDX3.
                let skipped = compiled_quirks && key == "PDX3";
                if names.contains(&key.as_str()) && !skipped {
                    let coefficient = t.coefficients.slot(&key)?;
                    *coefficient = number(&value)?;
                    // The C++ TIR and JSON parsers both replace an explicit
                    // nonpositive rolling coefficient. An omitted field stays zero.
                    if key == "QSY1" && *coefficient <= 0. {
                        *coefficient = 0.01;
                    }
                }
            }
        }
        let mut conditions = (false, false);
        if let Some(pairs) = tir.read_pairs("[TIRE_CONDITIONS]", compiled_quirks) {
            for (key, value) in pairs {
                match key.trim_end() {
                    "IP" => {
                        t.pressure = units.pressure * number(&value)?;
                        conditions.0 = true;
                    }
                    "IP_NOM" => {
                        t.nominal_pressure = units.pressure * number(&value)?;
                        conditions.1 = true;
                    }
                    _ => {}
                }
            }
        }
        let vertical = tir.table("[DEFLECTION_LOAD_CURVE]", compiled_quirks)?;
        let bottom = tir.table("[BOTTOMING_CURVE]", compiled_quirks)?;
        if let Some(rows) = &vertical {
            let rows: Vec<[f64; 2]> = rows
                .iter()
                .map(|&[x, y]| {
                    [
                        units.length * x / t.unloaded_radius,
                        units.force * y / t.nominal_load,
                    ]
                })
                .collect();
            let [q1, q2] = super::handling::fit_quadratic(&rows, false)?;
            t.coefficients.QFZ1 = q1;
            t.coefficients.QFZ2 = q2;
        } else {
            t.coefficients.QFZ1 = t.vertical_stiffness * t.unloaded_radius / t.nominal_load;
            t.coefficients.QFZ2 = 0.;
        }
        if let Some(rows) = bottom {
            let scaled: Vec<[f64; 2]> = rows
                .iter()
                .map(|&[x, y]| [units.length * x, units.force * y])
                .collect();
            if scaled.len() >= 3 {
                t.bottoming = scaled;
            }
        }
        let found = if compiled_quirks {
            false
        } else {
            conditions.0 && conditions.1
        };
        if !found {
            for name in PRESSURE {
                *t.coefficients.slot(name)? = 0.;
            }
        }
        t.valid().then_some(t)
    }

    /// Parse a Pac02Tire description that gives its parameters directly.
    /// A description that names a TIR file needs [Pac02Tire::from_json_with].
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_json_with(text, false, |_| None)
    }

    /// Parse a Pac02Tire description. `tir` maps the `TIR Specification File`
    /// name to the text of that file. `compiled_quirks` selects the library as built.
    pub fn from_json_with(
        text: &str,
        compiled_quirks: bool,
        tir: impl FnOnce(&str) -> Option<String>,
    ) -> Option<Self> {
        let p = Object::parse_tabulated(text)?;
        if p.part()? != ("Tire", "Pac02Tire") {
            return None;
        }
        let &[x, y, z] = p.numbers("Inertia")? else {
            return None;
        };
        let (mass, inertia) = (p.number("Mass")?, Vec3::new(x, y, z));
        let friction = p.number("Coefficient of Friction")?;
        if p.contains("TIR Specification File") {
            let file = tir(p.string("TIR Specification File")?)?;
            return Self::from_tir(&file, mass, inertia, friction, compiled_quirks);
        }
        let dim = p.object("Dimension")?;
        let vertical = p.object("Vertical")?;
        let mut t = Self {
            mass,
            inertia,
            friction,
            gamma_limit: 3.0 * (PI / 180.0),
            measured_right: false,
            allow_mirroring: true,
            use_mode: 0,
            friction_ellipse: p.boolean("Friction Ellipsis Mode").unwrap_or(true),
            unloaded_radius: dim.number_or("Unloaded Radius", 0.)?,
            tire_width: dim.number_or("Width", 0.)?,
            vertical_stiffness: vertical.number_or("Vertical Stiffness", 0.)?,
            vertical_damping: vertical.number_or("Vertical Damping", 0.)?,
            nominal_load: vertical.number_or("Nominal Wheel Load", 0.)?,
            pressure: 200000.,
            nominal_pressure: 200000.,
            coefficients: Pac02Coefficients::default(),
            bottoming: Vec::new(),
            compiled_quirks,
            gravity: 9.81,
            mirrored: false,
        };
        if p.contains("Use Mode") {
            let mode = p.number("Use Mode")?;
            if (0. ..=4.).contains(&mode) && mode.fract() == 0. {
                t.use_mode = mode as i32;
            }
        }
        if p.contains("Tire Side") {
            let side = p.string("Tire Side")?;
            t.measured_right = !(side == "left" || side == "unknown");
        }
        let mut found = false;
        if p.contains("Tire Conditions") {
            let c = p.object("Tire Conditions")?;
            let (ip, nom) = (
                c.contains("Inflation Pressure"),
                c.contains("Nominal Inflation Pressure"),
            );
            t.pressure = c.number_or("Inflation Pressure", t.pressure)?;
            t.nominal_pressure = c.number_or("Nominal Inflation Pressure", t.nominal_pressure)?;
            found = ip && nom;
        }
        let coefficient_sections = [
            ("Scaling Factors", false),
            ("Longitudinal Coefficients", true),
            ("Lateral Coefficients", true),
            ("Aligning Coefficients", true),
            ("Overturning Coefficients", true),
            ("Rolling Coefficients", true),
        ];
        for (name, required) in coefficient_sections {
            let Some(&(_, _, names)) = Pac02Coefficients::SECTIONS
                .iter()
                .find(|(_, json, _)| *json == name)
            else {
                continue;
            };
            if !p.contains(name) {
                if required {
                    return None;
                }
                continue;
            }
            let section = p.object(name)?;
            for &key in names {
                if section.contains(key) {
                    *t.coefficients.slot(key)? = section.number(key)?;
                }
            }
        }
        let c = &mut t.coefficients;
        for key in ["QFZ1", "QFZ2", "QFZ3", "QPFZ1", "QV2"] {
            if vertical.contains(key) {
                *c.slot(key)? = vertical.number(key)?;
            }
        }
        if !vertical.contains("QFZ1") {
            // Older descriptions omit it and give a linear stiffness.
            c.QFZ1 = t.vertical_stiffness * t.unloaded_radius / t.nominal_load;
        }
        if p.contains("Rolling Coefficients")
            && p.object("Rolling Coefficients")?.contains("QSY1")
            && c.QSY1 <= 0.
        {
            c.QSY1 = 0.01;
        }
        if !found {
            // Direct pressure input is unsupported, which removes its terms.
            for name in PRESSURE {
                *c.slot(name)? = 0.;
            }
        }
        t.valid().then_some(t)
    }

    pub fn radius(&self) -> f64 {
        self.unloaded_radius
    }

    pub fn width(&self) -> f64 {
        self.tire_width
    }

    pub fn valid(&self) -> bool {
        let reference = self.nominal_pressure * self.coefficients.LIP;
        [
            self.mass,
            self.inertia.x,
            self.inertia.y,
            self.inertia.z,
            self.friction,
            self.unloaded_radius,
            self.tire_width,
            self.nominal_load,
            self.pressure,
            self.nominal_pressure,
        ]
        .into_iter()
        .all(|x| x.is_finite() && x > 0.)
            && self.gamma_limit.is_finite()
            && self.gamma_limit >= 0.
            && self.gravity.is_finite()
            && self.gravity >= 0.
            && self.vertical_damping.is_finite()
            && self.vertical_stiffness.is_finite()
            && self.coefficients.values().into_iter().all(f64::is_finite)
            && self.coefficients.LFZO > 0.
            && reference > 0.
            && reference.is_finite()
            && ((self.pressure - reference) / reference).is_finite()
            && (self.bottoming.is_empty() || self.bottoming.len() >= 3)
            && valid_table(&self.bottoming)
    }

    /// Return a copy for a wheel on `side`: the asymmetric coefficients flip
    /// when the tire was measured on the other side, and the gravity magnitude
    /// of the system is recorded for the rolling resistance.
    pub fn mounted(&self, side: Side, gravity: f64) -> Self {
        let mut t = self.clone();
        t.gravity = gravity;
        let right = side == Side::Right;
        if t.allow_mirroring && right != t.measured_right && !t.mirrored {
            for name in MIRROR {
                if let Some(slot) = t.coefficients.slot(name) {
                    *slot = -*slot;
                }
            }
            t.mirrored = true;
        }
        t
    }

    // ChPac02Tire::GetNormalStiffnessForce
    fn vertical_force(&self, depth: f64, gamma: f64, dpi: f64) -> f64 {
        let p = &self.coefficients;
        let r0 = self.unloaded_radius;
        let fc = (1.0)
            * (p.QFZ1 * depth / r0
                + p.QFZ2 * (depth / r0).powi(2)
                + p.QFZ3 * gamma.powi(2) * depth / r0)
            * (1.0 + p.QPFZ1 * dpi)
            * p.LCZ
            * self.nominal_load;
        let fb = if self.bottoming.len() >= 3 {
            interpolate(&self.bottoming, depth)
        } else {
            0.
        };
        fc + fb
    }

    // ChPac02Tire::CalcFxyMz. Returns `[Fx, Fy, Mz]` in the SAE axes and the
    // two grip saturations.
    #[allow(clippy::too_many_arguments)]
    fn fxy_mz(
        &self,
        s: &Derived,
        kappa: f64,
        alpha: f64,
        fz: f64,
        gamma: f64,
    ) -> ([f64; 3], [f64; 2]) {
        let p = &self.coefficients;
        let (dfz0, dpi, fz0p) = (s.dfz0, s.dpi, s.fz0p);
        let r0 = self.unloaded_radius;
        let cx = p.PCX1 * p.LCX;
        let shx = (p.PHX1 + p.PHX2 * dfz0) * p.LHX;
        let svx = fz * (p.PVX1 + p.PVX2 * dfz0) * p.LVX * p.LMUX;
        let kappa_x = kappa + shx;
        let gamma_x = gamma * p.LGAX;
        let ex = ((p.PEX1 + p.PEX2 * dfz0 + p.PEX3 * dfz0.powi(2))
            * (1.0 - p.PEX4 * signum(kappa_x))
            * p.LEX)
            .min(1.0);
        let mu_x = (s.mu_scale
            * (p.PDX1 + p.PDX2 * dfz0)
            * (1.0 + p.PPX3 * dpi + p.PPX4 * dpi.powi(2))
            * (1.0 - p.PDX3 * gamma_x.powi(2))
            * p.LMUX)
            .abs();
        let dx = mu_x * fz;
        let kx = fz
            * (p.PKX1 + p.PKX2 * dfz0)
            * (p.PKX3 * dfz0).exp()
            * (1.0 + p.PPX1 * dpi + p.PPX2 * dpi.powi(2))
            * p.LKX;
        let bx = kx / (cx * dx + 0.1);
        let x1 = (bx * kappa_x).clamp(-FRAC_PI_2 + 0.01, FRAC_PI_2 - 0.01);
        let fx0 = dx * (cx * (x1 - ex * (x1 - x1.atan())).atan()).sin() + svx;

        let gamma_y = gamma * p.LGAY;
        let cy = p.PCY1 * p.LCY;
        let ky0 = p.PKY1
            * self.nominal_load
            * (1. + p.PPY1 * dpi)
            * (2.0 * (fz / (p.PKY2 * fz0p * (1.0 + p.PPY2 * dpi))).atan()).sin()
            * p.LFZO
            * p.LMUY;
        let ky = ky0 * (1.0 - p.PKY3 * gamma_y.abs());
        let shy = (p.PHY1 + p.PHY2 * dfz0) * p.LHY + p.PHY3 * gamma_y * p.LKYG;
        let alpha_y = alpha + shy;
        let svy = fz
            * ((p.PVY1 + p.PVY2 * dfz0) * p.LVY + (p.PVY3 + p.PVY4 * dfz0) * gamma_y * p.LKYG)
            * p.LMUY;
        let ey = ((p.PEY1 + p.PEY2 * dfz0)
            * (1.0 - (p.PEY3 + p.PEY4 * gamma_y) * signum(alpha_y))
            * p.LEY)
            .min(1.0);
        let mu_y = (s.mu_scale
            * (p.PDY1 + p.PDY2 * dfz0)
            * (1.0 + p.PPY3 * dpi + p.PPY4 * dpi.powi(2))
            * (1.0 + p.PDY3 * gamma_y.powi(2))
            * p.LMUY)
            .abs();
        let dy = mu_y * fz;
        let by = ky / (cy * dy + 0.1);
        let y1 = (by * alpha_y).clamp(-FRAC_PI_2 + 0.01, FRAC_PI_2 - 0.01);
        let fy0 = dy * (cy * (y1 - ey * (y1 - y1.atan())).atan()).sin() + svy;

        let gamma_z = gamma * p.LGAZ;
        let sht = p.QHZ1 + p.QHZ2 * dfz0 + (p.QHZ3 + p.QHZ4 * dfz0) * gamma_z;
        let shift_y = if self.compiled_quirks || ky != 0. {
            svy / ky
        } else {
            0.
        };
        let shf = shy + shift_y;
        let alpha_r = alpha + shf;
        let alpha_t = alpha + sht;
        let ct = p.QCZ1;
        let bt = ((p.QBZ1 + p.QBZ2 * dfz0 + p.QBZ3 * dfz0.powi(2))
            * (1.0 + p.QBZ4 * gamma_z + p.QBZ5 * gamma_z.abs())
            * p.LKY
            / p.LMUY)
            .abs();
        let et = ((p.QEZ1 + p.QEZ2 * dfz0 + p.QEZ3 * dfz0.powi(2))
            * (1.0 + (p.QEZ4 + p.QEZ5 * gamma_z) * ((2.0 / PI) * (bt * ct * alpha_t).atan())))
        .min(1.0);
        let dt = fz
            * (p.QDZ1 + p.QDZ2 * dfz0)
            * (1.0 - p.QPZ1 * dpi)
            * (1.0 + p.QDZ3 * gamma_z + p.QDZ4 * gamma_z.powi(2))
            * r0
            / fz0p
            * p.LTR;
        let trail = |a: f64| {
            dt * (ct * (bt * a - et * (bt * a - (bt * a).atan())).atan()).cos() * alpha.cos()
        };
        let t = trail(alpha_t);
        let br = p.QBZ9 * p.LKY / p.LMUY + p.QBZ10 * by * cy;
        let dr = fz
            * ((p.QDZ6 + p.QDZ7 * dfz0) * p.LRES
                + (p.QDZ8 + p.QDZ9 * dfz0) * (1.0 + p.QPZ2 * dpi) * gamma_z)
            * r0
            * p.LMUY;
        let cr = 1.0;
        let mzr = dr * (cr * (br * alpha_r).atan()).cos() * alpha.cos();
        let saturation = [(fx0 - svx, dx), (fy0 - svy, dy)].map(|(force, peak)| {
            let ratio = (force / fz).abs() / (peak / fz).abs();
            if ratio.is_finite() {
                ratio.clamp(0., 1.)
            } else {
                0.
            }
        });
        let force = match self.use_mode {
            1 => [fx0, 0., 0.],
            2 => [0., fy0, -t * fy0 + mzr],
            3 => [fx0, fy0, -t * fy0 + mzr],
            4 if self.friction_ellipse && !self.compiled_quirks => {
                // Cancel active friction and load before dividing. With a
                // vanishing denominator the paired slip decides whether
                // the pure-slip force (including a vertical shift) survives.
                let k = (kappa_x + if kx != 0. { svx / kx } else { 0. }).abs();
                let a = (alpha_y + shift_y).sin().abs();
                let (x, y) = (k * dy, a * dx);
                let denom_x = crate::math::hypot(x, a * (fx0 - svx));
                let denom_y = crate::math::hypot(y, k * (fy0 - svy));
                let combine = |raw: f64, numerator: f64, denom: f64, paired: f64| {
                    if denom != 0. {
                        raw * (numerator / denom)
                    } else if paired == 0. {
                        raw
                    } else {
                        0.
                    }
                };
                let fx = combine(fx0, x, denom_x, a);
                let fy = combine(fy0, y, denom_y, k);
                [fx, fy, -t * fy + mzr]
            }
            4 if self.friction_ellipse => {
                let kappa_c = kappa + shx + svx / kx;
                let alpha_c = alpha + shy + svy / ky;
                let alpha_s = alpha_c.sin();
                let beta = (kappa_c.abs() / crate::math::hypot(kappa_c, alpha_s)).acos();
                let mu_x_act = ((fx0 - svx) / fz).abs();
                let mu_y_act = ((fy0 - svy) / fz).abs();
                let mu_x_max = dx / fz;
                let mu_y_max = dy / fz;
                let mu_x_c = 1.0 / crate::math::hypot(1.0 / mu_x_act, beta.tan() / mu_y_max);
                let mu_y_c = beta.tan() / crate::math::hypot(1.0 / mu_x_max, beta.tan() / mu_y_act);
                let (rx, ry) = (mu_x_c / mu_x_act, mu_y_c / mu_y_act);
                let (fx, fy) = (fx0 * rx, fy0 * ry);
                [fx, fy, -t * fy + mzr]
            }
            4 => {
                let shxa = p.RHX1;
                let cxa = p.RCX1;
                let alpha_s = alpha + shxa;
                let exa = (p.REX1 + p.REX2 * dfz0).min(1.0);
                let bxa = (p.RBX1 * (p.RBX2 * kappa).atan().cos() * p.LXAL).abs();
                let g =
                    |a: f64| (cxa * (bxa * a - exa * (bxa * a - (bxa * a).atan())).atan()).cos();
                let gxa = g(alpha_s) / g(shxa);
                let fx = fx0 * gxa;
                let shyk = p.RHY1 + p.RHY2 * dfz0;
                let kappa_s = kappa + shyk;
                let cyk = p.RCY1;
                let eyk = (p.REY1 + p.REY2 * dfz0).min(1.0);
                let byk = p.RBY1 * (p.RBY2 * (alpha - p.RBY3)).atan().cos() * p.LYKA;
                let dvyk = mu_y
                    * fz
                    * (p.RVY1 + p.RVY2 * dfz0 + p.RVY3 * gamma)
                    * (p.RVY4 * alpha).atan().cos();
                let svyk = dvyk * (p.RVY5 * (p.RVY6 * kappa).atan()).sin() * p.LVYKA;
                let gy =
                    |k: f64| (cyk * (byk * k - eyk * (byk * k - (byk * k).atan())).atan()).cos();
                let gyk = gy(kappa_s) / gy(shyk);
                let fy = fy0 * gyk + svyk;
                let ratio = (kx / ky).powi(2);
                let alpha_teq = (alpha_t.tan().powi(2) + ratio * kappa.powi(2))
                    .sqrt()
                    .atan()
                    * signum(kappa);
                let alpha_req = (alpha_r.tan().powi(2) + ratio * kappa.powi(2))
                    .sqrt()
                    .atan()
                    * signum(alpha_r);
                let tc = trail(alpha_teq);
                let sarm =
                    (p.SSZ1 + p.SSZ2 * fy / fz0p + (p.SSZ3 + p.SSZ4 * dfz0) * gamma) * r0 * p.LS;
                let mzrc = dr * (cr * (br * alpha_req).atan()).cos() * alpha.cos();
                let fy_prime = fy - svyk;
                [fx, fy, -tc * fy_prime + mzrc + sarm * fx]
            }
            _ => [0.; 3],
        };
        (force, saturation)
    }

    // ChPac02Tire::CalcMx
    fn mx(&self, s: &Derived, fy: f64, fz: f64, gamma: f64) -> f64 {
        let p = &self.coefficients;
        let (r0, fz0p) = (self.unloaded_radius, s.fz0p);
        r0 * fz
            * (p.QSX3 * fy / fz0p
                + p.QSX4
                    * (p.QSX5 * (fz / fz0p).powi(2).atan()).cos()
                    * (p.QSX7 * gamma + p.QSX8 * (p.QSX9 * fy / fz0p).atan()).sin()
                + (p.QSX10 * (p.QSX11 * fz / fz0p).atan() - p.QSX2 * (1.0 + p.QPX1 * s.dpi))
                    * gamma
                + p.QSX1 * p.LVMX)
            * p.LMX
    }

    // ChPac02Tire::CalcMy
    fn my(&self, s: &Derived, fx: f64, fz: f64, gamma: f64) -> f64 {
        let p = &self.coefficients;
        let r0 = self.unloaded_radius;
        let v0 = (self.gravity * r0).sqrt();
        // Zero gravity removes the speed scale but leaves static resistance.
        let speed = if self.compiled_quirks || v0 > 0. {
            (s.vx / v0).abs()
        } else {
            0.
        };
        let fn0 = self.nominal_load;
        fz * r0
            * (p.QSY1
                + p.QSY2 * fx / fn0
                + p.QSY3 * speed
                + p.QSY4 * speed.powi(4)
                + p.QSY5 * gamma.powi(2)
                + p.QSY6 * gamma.powi(2) * fz / fn0)
            * ((fz / fn0).powf(p.QSY7) * (self.pressure / self.nominal_pressure).powf(p.QSY8))
            * p.LMY
    }

    // ChPac02Tire::Synchronize and Advance for one contact sample.
    pub(super) fn contact(&self, i: &Inputs, old: &TMeasyState) -> Option<Contact> {
        let p = &self.coefficients;
        let r0 = self.unloaded_radius;
        let [vx, vy, vz] = i.velocity;
        let (slip, angle) = reported(i, old.radius)?;
        let fz0p = self.nominal_load * p.LFZO;
        let pi0p = self.nominal_pressure * p.LIP;
        let dpi_now = (self.pressure - pi0p) / pi0p;
        // The historical tire evaluates the vertical force with the pressure
        // ratio and camber that the previous step left behind.
        let (gamma, dpi_used) = if self.compiled_quirks {
            (0., old.dpi)
        } else {
            (i.camber.clamp(-self.gamma_limit, self.gamma_limit), dpi_now)
        };
        let normal_force =
            self.vertical_force(i.depth, gamma, dpi_used) + self.vertical_damping * -vz;
        let r_eff = (2.0 * r0 + (r0 - i.depth)) * (1. / 3.);
        let vsx = vx - i.omega * r_eff;
        let vsy = -vy;
        let kappa = (-vsx / (vx.abs() + 0.1)).clamp(-1., 1.);
        let alpha = vsy
            .atan2(vx.abs() + 0.1)
            .clamp(-FRAC_PI_2 + 0.01, FRAC_PI_2 - 0.01);
        let mut kin = HandlingKinematics {
            in_contact: true,
            loaded: normal_force >= 0.,
            depth: i.depth,
            effective_radius: r_eff,
            omega: i.omega,
            longitudinal_slip: slip,
            slip_angle: angle,
            internal_slip: kappa,
            internal_angle: alpha,
            camber: i.camber,
            grip_saturation: [0.; 2],
        };
        let mut next_state = TMeasyState {
            radius: r_eff,
            dpi: dpi_now,
            ..*old
        };
        // Zero load also gives no force: the combined slip terms divide by it.
        if normal_force.is_nan() || normal_force <= 0. {
            let mut c = Contact::unloaded(i, old, kin);
            c.next = next_state;
            return Some(c);
        }
        let s = Derived {
            mu_scale: i.friction / self.friction,
            dfz0: (normal_force - fz0p) / fz0p,
            dpi: dpi_now,
            fz0p,
            vx: vx.abs(),
        };
        let fz = normal_force;
        let (fx, fy, mx, my, mz) = match self.use_mode {
            1 => {
                let ([fx, _, _], grip) = self.fxy_mz(&s, kappa, 0.0, fz, gamma);
                kin.grip_saturation = grip;
                (fx, 0., 0., self.my(&s, fx, fz, gamma), 0.)
            }
            2 => {
                let ([_, fy, mz], grip) = self.fxy_mz(&s, 0.0, alpha, fz, gamma);
                kin.grip_saturation = grip;
                (0., fy, self.mx(&s, fy, fz, gamma), 0., mz)
            }
            3 | 4 => {
                let (slow, bristles) = dahl(
                    old.bristles,
                    [vsx, vsy],
                    fz * s.mu_scale,
                    i.step,
                    Rule::Trapezoid,
                )?;
                next_state.bristles = bristles;
                let ([fx_ss, fy_ss, mz], grip) = self.fxy_mz(&s, kappa, alpha, fz, gamma);
                kin.grip_saturation = grip;
                let b = blend(vx.abs(), 1., 3.);
                let fx = (1.0 - b) * slow[0] + b * fx_ss;
                let fy = (1.0 - b) * slow[1] + b * fy_ss;
                (
                    fx,
                    fy,
                    self.mx(&s, fy, fz, gamma),
                    self.my(&s, fx, fz, gamma),
                    mz,
                )
            }
            _ => (0., 0., 0., 0., 0.),
        };
        Some(Contact {
            force: [fx, -fy, normal_force],
            moment: [mx, -my, -mz],
            next: next_state,
            kin,
        })
    }

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.vec3(self.inertia)?;
        w.bool(self.measured_right)?;
        w.bool(self.allow_mirroring)?;
        w.bool(self.friction_ellipse)?;
        w.bool(self.compiled_quirks)?;
        w.bool(self.mirrored)?;
        w.u8(u8::try_from(self.use_mode).ok()?)?;
        let mut values = vec![
            self.mass,
            self.friction,
            self.gamma_limit,
            self.unloaded_radius,
            self.tire_width,
            self.vertical_stiffness,
            self.vertical_damping,
            self.nominal_load,
            self.pressure,
            self.nominal_pressure,
            self.gravity,
        ];
        values.extend(self.coefficients.values());
        write_numbers(w, &values)?;
        w.usize(self.bottoming.len())?;
        self.bottoming.iter().flatten().try_for_each(|&v| w.f64(v))
    }

    pub(super) fn read(r: &mut Reader<'_>) -> Option<Self> {
        let inertia = r.vec3()?;
        let (measured_right, allow_mirroring, friction_ellipse, compiled_quirks, mirrored) =
            (r.bool()?, r.bool()?, r.bool()?, r.bool()?, r.bool()?);
        let use_mode = i32::from(r.u8()?);
        let count = Pac02Coefficients::default().values().len();
        let v = read_numbers(r, Some(11 + count))?;
        let mut coefficients = Pac02Coefficients::default();
        coefficients.set_values(&v[11..])?;
        let rows = r.count(16)?;
        let bottoming = (0..rows)
            .map(|_| Some([r.f64()?, r.f64()?]))
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            mass: v[0],
            inertia,
            friction: v[1],
            gamma_limit: v[2],
            measured_right,
            allow_mirroring,
            use_mode,
            friction_ellipse,
            unloaded_radius: v[3],
            tire_width: v[4],
            vertical_stiffness: v[5],
            vertical_damping: v[6],
            nominal_load: v[7],
            pressure: v[8],
            nominal_pressure: v[9],
            coefficients,
            bottoming,
            compiled_quirks,
            gravity: v[10],
            mirrored,
        })
    }
}

// States that the force law reads, as left by ChPac02Tire::Synchronize.
struct Derived {
    mu_scale: f64,
    dfz0: f64,
    dpi: f64,
    fz0p: f64,
    vx: f64,
}

// Unit factors of the `[UNITS]` section.
struct Units {
    length: f64,
    time: f64,
    mass: f64,
    force: f64,
    pressure: f64,
}

impl Default for Units {
    fn default() -> Self {
        Self {
            length: 1.,
            time: 1.,
            mass: 1.,
            force: 1.,
            pressure: 1.,
        }
    }
}

impl Units {
    fn speed(&self) -> f64 {
        self.length / self.time
    }

    fn stiffness(&self) -> f64 {
        self.force / self.length
    }

    fn damping(&self) -> f64 {
        self.force / self.speed()
    }

    fn apply(&mut self, pairs: &[(String, String)]) {
        for (key, value) in pairs {
            let word = value.to_uppercase();
            match key.as_str() {
                "LENGTH" => {
                    self.length = match word.as_str() {
                        "METER" => 1.0,
                        "MM" => 0.001,
                        "CM" => 0.01,
                        "KM" => 1000.0,
                        "MILE" => 1609.35,
                        "FOOT" => 0.3048,
                        "IN" => 0.0254,
                        _ => self.length,
                    }
                }
                "TIME" => {
                    self.time = match word.as_str() {
                        "MILLI" => 0.001,
                        "SEC" | "SECOND" => 1.0,
                        "MIN" => 60.0,
                        "HOUR" => 3600.0,
                        _ => self.time,
                    }
                }
                "MASS" => {
                    self.mass = match word.as_str() {
                        "KG" => 1.0,
                        "GRAM" => 0.001,
                        "POUND_MASS" => 0.45359237,
                        "KPOUND_MASS" => 0.45359237 / 1000.0,
                        "SLUG" => 14.593902937,
                        "OUNCE_MASS" => 0.0283495231,
                        _ => self.mass,
                    }
                }
                "FORCE" => {
                    self.force = match word.as_str() {
                        "N" | "NEWTON" => 1.0,
                        "KN" | "KNEWTON" => 0.001,
                        "POUND_FORCE" => 4.4482216153,
                        "KPOUND_FORCE" => 4.4482216153 / 1000.0,
                        "DYNE" => 0.00001,
                        "OUNCE_FORCE" => 0.278013851,
                        "KG_FORCE" => 9.80665,
                        _ => self.force,
                    }
                }
                "PRESSURE" => {
                    self.pressure = match word.as_str() {
                        "PASCAL" | "PA" => 1.0,
                        "KPASCAL" | "KPA" => 1000.0,
                        "BAR" => 1.0e5,
                        "PSI" => 6894.7572932,
                        "KSI" => 6894757.2932,
                        _ => self.pressure,
                    }
                }
                _ => {}
            }
        }
    }
}

impl Tir {
    // ChPac02Tire::LoadSectionUnits: the key loses the character before '=',
    // the value is the text between the first and last apostrophe.
    fn units(&self) -> Option<Vec<(String, String)>> {
        let mut out = Vec::new();
        for chunk in &self.lines[self.section("[UNITS]")?..] {
            match row(chunk, false) {
                Row::End => break,
                Row::Skip => {}
                Row::Data(s) => {
                    let Some(eq) = s.find('=') else { continue };
                    let key = s[..eq.saturating_sub(1)].split(' ').next().unwrap_or("");
                    let value = &s[eq + 1..];
                    let (Some(a), Some(b)) = (value.find('\''), value.rfind('\'')) else {
                        continue;
                    };
                    out.push((key.to_owned(), value.get(a + 1..b).unwrap_or("").to_owned()));
                }
            }
        }
        Some(out)
    }
}
