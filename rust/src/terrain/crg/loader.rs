//! The OpenCRG reader (crgLoader.c, crgOptionMgmt.c, crgStatistics.c):
//! crgLoaderReadFile with the data preparation of crgLoaderPrepareData, and
//! the checks of crgCheck. Only the paths a single in-memory file reaches are
//! ported: `$ROAD_CRG_FILE` includes and roads defined by reference line x
//! and y channels are refused (see [super::CrgRoad::parse]).
use super::{
    Info, OptionList, Util, VTable, CLOSE_TRACK, GRID_NAN_KEEP, GRID_NAN_KEEP_LAST, MAX_CRG_BYTES,
    MAX_CRG_HEADER, MAX_CRG_NODES, MAX_CRG_VALUES, OPT_BORDER_MODE_U, OPT_BORDER_MODE_V,
    OPT_BORDER_OFFSET_U, OPT_BORDER_OFFSET_V, OPT_CHECK_EPS, OPT_CHECK_INC, OPT_CHECK_TOL,
    OPT_REF_LINE_CLOSE, OPT_REF_LINE_CONTINUE, OPT_REF_LINE_FAR, OPT_REF_LINE_SEARCH_U,
    OPT_REF_LINE_SEARCH_U_FRAC, OPT_SMOOTH_U_BEGIN, OPT_SMOOTH_U_END, OPT_WARN_CURV_GLOBAL,
    OPT_WARN_CURV_LOCAL,
};

// Modifier identifiers (crgBaseLib.h).
const MOD_SCALE_Z: usize = 21;
const MOD_SCALE_SLOPE: usize = 22;
const MOD_SCALE_BANK: usize = 23;
const MOD_SCALE_LENGTH: usize = 24;
const MOD_SCALE_WIDTH: usize = 25;
const MOD_SCALE_CURVATURE: usize = 26;
const MOD_GRID_NAN_MODE: usize = 27;
const MOD_GRID_NAN_OFFSET: usize = 28;
const MOD_REF_POINT_V: usize = 29;
const MOD_REF_POINT_V_FRAC: usize = 30;
const MOD_REF_POINT_V_OFFSET: usize = 31;
const MOD_REF_POINT_U: usize = 32;
const MOD_REF_POINT_U_FRAC: usize = 33;
const MOD_REF_POINT_U_OFFSET: usize = 34;
const MOD_REF_POINT_X: usize = 35;
const MOD_REF_POINT_Y: usize = 36;
const MOD_REF_POINT_Z: usize = 37;
const MOD_REF_POINT_PHI: usize = 38;
const MOD_REF_LINE_OFFSET_X: usize = 39;
const MOD_REF_LINE_OFFSET_Y: usize = 40;
const MOD_REF_LINE_OFFSET_Z: usize = 41;
const MOD_REF_LINE_OFFSET_PHI: usize = 42;
const MOD_REF_LINE_ROT_CENTER_X: usize = 43;
const MOD_REF_LINE_ROT_CENTER_Y: usize = 44;
const OPT_WARN_MSGS: usize = 14;

// Header definition mask (crgBaseLibPrivate.h).
pub(super) const DEF_X_END: u32 = 0x0001;
pub(super) const DEF_Y_END: u32 = 0x0002;
pub(super) const DEF_V_POS: u32 = 0x0004;
pub(super) const DEF_V_INDEX: u32 = 0x0008;
const DEF_SLOPE_END: u32 = 0x0010;
const DEF_BANK_END: u32 = 0x0020;
const DEF_Z_END: u32 = 0x0040;
const DEF_Z_START: u32 = 0x0080;

// Data formats (crgLoader.c:77).
const FORMAT_LONG: u32 = 0x0002;
const FORMAT_SINGLE: u32 = 0x0004;
const FORMAT_DOUBLE: u32 = 0x0008;
const FORMAT_ASCII: u32 = 0x0010;
const FORMAT_BINARY: u32 = 0x0020;

/// dCrgParallelLimit.
const PARALLEL_LIMIT: f64 = 1.0e-6;
/// Size of the line buffer of parseFileHeader (dCrgLoaderBufferLen).
const LINE_BUFFER: usize = 1024;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Section {
    None,
    Road,
    Comment,
    DataDef,
    DataContent,
    Options,
    Modifiers,
    File,
    Mpro,
}

#[derive(Clone, Copy)]
enum Action {
    Section(Section),
    Double(Op),
    OpMod(usize),
    Ignore,
    Independent,
    Defined,
    Format,
}

#[derive(Clone, Copy)]
enum Op {
    StartU,
    StartX,
    StartY,
    StartZ,
    StartPhi,
    StartBank,
    StartSlope,
    EndU,
    EndX,
    EndY,
    EndZ,
    EndPhi,
    EndBank,
    EndSlope,
    Increment,
    VRight,
    VLeft,
    VIncrement,
    OffsetX,
    OffsetY,
    OffsetZ,
    OffsetPhi,
    None,
}

use Action as A;
// sLoaderCallbacksCommon (crgLoader.c:409).
const COMMON: &[(&str, Action)] = &[
    ("$ROAD_CRG_MODS", A::Section(Section::Modifiers)),
    ("$ROAD_CRG_OPTS", A::Section(Section::Options)),
    ("$ROAD_CRG_FILE", A::Section(Section::File)),
    ("$ROAD_CRG_MPRO", A::Section(Section::Mpro)),
    ("$ROAD_CRG", A::Section(Section::Road)),
    ("$CT", A::Section(Section::Comment)),
    ("$KD_DEFINITION", A::Section(Section::DataDef)),
    ("$$$$", A::Section(Section::DataContent)),
    ("$", A::Section(Section::None)),
];
// sLoaderCallbacksRoad (crgLoader.c:423).
const ROAD: &[(&str, Action)] = &[
    ("reference_line_start_u", A::Double(Op::StartU)),
    ("reference_line_start_x", A::Double(Op::StartX)),
    ("reference_line_start_y", A::Double(Op::StartY)),
    ("reference_line_start_z", A::Double(Op::StartZ)),
    ("reference_line_start_phi", A::Double(Op::StartPhi)),
    ("reference_line_start_b", A::Double(Op::StartBank)),
    ("reference_line_start_s", A::Double(Op::StartSlope)),
    ("reference_line_end_u", A::Double(Op::EndU)),
    ("reference_line_end_x", A::Double(Op::EndX)),
    ("reference_line_end_y", A::Double(Op::EndY)),
    ("reference_line_end_z", A::Double(Op::EndZ)),
    ("reference_line_end_phi", A::Double(Op::EndPhi)),
    ("reference_line_end_b", A::Double(Op::EndBank)),
    ("reference_line_end_s", A::Double(Op::EndSlope)),
    ("reference_line_increment", A::Double(Op::Increment)),
    ("long_section_v_right", A::Double(Op::VRight)),
    ("long_section_v_left", A::Double(Op::VLeft)),
    ("long_section_v_increment", A::Double(Op::VIncrement)),
    ("reference_line_offset_x", A::Double(Op::OffsetX)),
    ("reference_line_offset_y", A::Double(Op::OffsetY)),
    ("reference_line_offset_z", A::Double(Op::OffsetZ)),
    ("reference_line_offset_phi", A::Double(Op::OffsetPhi)),
    ("reference_line_start_lon", A::Double(Op::None)),
    ("reference_line_start_lat", A::Double(Op::None)),
    ("reference_line_start_alt", A::Double(Op::None)),
    ("reference_line_end_lon", A::Double(Op::None)),
    ("reference_line_end_lat", A::Double(Op::None)),
    ("reference_line_end_alt", A::Double(Op::None)),
    ("$", A::Section(Section::None)),
];
// sLoaderCallbacksOpts (crgLoader.c:457).
const OPTS: &[(&str, Action)] = &[
    ("border_mode_u", A::OpMod(OPT_BORDER_MODE_U)),
    ("border_offset_u", A::OpMod(OPT_BORDER_OFFSET_U)),
    ("border_mode_v", A::OpMod(OPT_BORDER_MODE_V)),
    ("border_offset_v", A::OpMod(OPT_BORDER_OFFSET_V)),
    ("border_smooth_ubeg", A::OpMod(OPT_SMOOTH_U_BEGIN)),
    ("border_smooth_uend", A::OpMod(OPT_SMOOTH_U_END)),
    ("refline_continuation", A::OpMod(OPT_REF_LINE_CONTINUE)),
    ("refline_search_far", A::OpMod(OPT_REF_LINE_FAR)),
    ("refline_search_close", A::OpMod(OPT_REF_LINE_CLOSE)),
    ("refline_search_u", A::OpMod(OPT_REF_LINE_SEARCH_U)),
    ("refline_search_ufrac", A::OpMod(OPT_REF_LINE_SEARCH_U_FRAC)),
    ("warn_msgs", A::OpMod(OPT_WARN_MSGS)),
    ("warn_curv_local", A::OpMod(OPT_WARN_CURV_LOCAL)),
    ("warn_curv_global", A::OpMod(OPT_WARN_CURV_GLOBAL)),
    ("log_msgs", A::Ignore),
    ("log_eval", A::Ignore),
    ("log_eval_freq", A::Ignore),
    ("log_hist", A::Ignore),
    ("log_hist_freq", A::Ignore),
    ("log_stat", A::Ignore),
    ("log_stat_freq", A::Ignore),
    ("check_eps", A::OpMod(OPT_CHECK_EPS)),
    ("check_inc", A::OpMod(OPT_CHECK_INC)),
    ("check_tol", A::OpMod(OPT_CHECK_TOL)),
    ("$", A::Section(Section::None)),
];
// sLoaderCallbacksMods (crgLoader.c:487).
const MODS: &[(&str, Action)] = &[
    ("scale_z_grid", A::OpMod(MOD_SCALE_Z)),
    ("scale_slope", A::OpMod(MOD_SCALE_SLOPE)),
    ("scale_banking", A::OpMod(MOD_SCALE_BANK)),
    ("scale_length", A::OpMod(MOD_SCALE_LENGTH)),
    ("scale_width", A::OpMod(MOD_SCALE_WIDTH)),
    ("scale_curvature", A::OpMod(MOD_SCALE_CURVATURE)),
    ("grid_nan_mode", A::OpMod(MOD_GRID_NAN_MODE)),
    ("grid_nan_offset", A::OpMod(MOD_GRID_NAN_OFFSET)),
    ("refline_rotcenter_x", A::OpMod(MOD_REF_LINE_ROT_CENTER_X)),
    ("refline_rotcenter_y", A::OpMod(MOD_REF_LINE_ROT_CENTER_Y)),
    ("refline_offset_phi", A::OpMod(MOD_REF_LINE_OFFSET_PHI)),
    ("refline_offset_x", A::OpMod(MOD_REF_LINE_OFFSET_X)),
    ("refline_offset_y", A::OpMod(MOD_REF_LINE_OFFSET_Y)),
    ("refline_offset_z", A::OpMod(MOD_REF_LINE_OFFSET_Z)),
    ("refpoint_u_fraction", A::OpMod(MOD_REF_POINT_U_FRAC)),
    ("refpoint_u_offset", A::OpMod(MOD_REF_POINT_U_OFFSET)),
    ("refpoint_u", A::OpMod(MOD_REF_POINT_U)),
    ("refpoint_v_fraction", A::OpMod(MOD_REF_POINT_V_FRAC)),
    ("refpoint_v_offset", A::OpMod(MOD_REF_POINT_V_OFFSET)),
    ("refpoint_v", A::OpMod(MOD_REF_POINT_V)),
    ("refpoint_x", A::OpMod(MOD_REF_POINT_X)),
    ("refpoint_y", A::OpMod(MOD_REF_POINT_Y)),
    ("refpoint_z", A::OpMod(MOD_REF_POINT_Z)),
    ("refpoint_phi", A::OpMod(MOD_REF_POINT_PHI)),
    ("$", A::Section(Section::None)),
];
// sLoaderCallbacksMpro (crgLoader.c:517).
const MPRO: &[(&str, Action)] = &[("proj_nm", A::Ignore), ("$", A::Section(Section::None))];
// sLoaderCallbacksDataDef (crgLoader.c:524).
const DATA_DEF: &[(&str, Action)] = &[
    ("U:", A::Independent),
    ("D:", A::Defined),
    ("#:", A::Format),
    ("$", A::Section(Section::None)),
];

/// The C string of a buffer: its bytes before the first NUL.
fn cstr(b: &[u8]) -> &[u8] {
    b.iter().position(|&c| c == 0).map_or(b, |n| &b[..n])
}

/// crgStrBeginsWithStrNoCase.
fn begins_no_case(s: &[u8], prefix: &str) -> bool {
    let p = prefix.as_bytes();
    s.len() >= p.len() && s[..p.len()].eq_ignore_ascii_case(p)
}

/// findToken (crgLoader.c:1232): the text after the first occurrence of
/// `token` (any case) before a `!`, after leading spaces.
fn find_token<'a>(haystack: &'a [u8], token: &str) -> Option<&'a [u8]> {
    let start = haystack.iter().position(|&c| c != b' ')?;
    let mut s = &haystack[start..];
    while let Some(&c) = s.first() {
        if c == b'!' {
            return None;
        }
        if begins_no_case(s, token) {
            return Some(&s[token.len()..]);
        }
        s = &s[1..];
    }
    None
}

fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// C `atof` (strtod of the longest valid prefix; 0 without one).
pub(super) fn atof(s: &[u8]) -> f64 {
    let s = cstr(s);
    let start = s.iter().position(|&c| !is_space(c)).unwrap_or(s.len());
    let s = &s[start..];
    let (negative, body) = match s.first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let sign = if negative { -1.0 } else { 1.0 };
    if begins_no_case(body, "inf") {
        return sign * f64::INFINITY;
    }
    if begins_no_case(body, "nan") {
        return f64::NAN;
    }
    if body.len() > 2 && body[0] == b'0' && (body[1] | 0x20) == b'x' {
        if let Some(v) = hex_float(&body[2..]) {
            return sign * v;
        }
    }
    let mut n = 0;
    let digits = |from: usize| {
        body[from..]
            .iter()
            .take_while(|c| c.is_ascii_digit())
            .count()
    };
    let int = digits(0);
    n += int;
    let mut frac = 0;
    if body.get(n) == Some(&b'.') {
        frac = digits(n + 1);
        n += 1 + frac;
    }
    if int + frac == 0 {
        return 0.0;
    }
    if matches!(body.get(n), Some(b'e' | b'E')) {
        let mut m = n + 1;
        if matches!(body.get(m), Some(b'+' | b'-')) {
            m += 1;
        }
        let e = digits(m);
        if e > 0 {
            n = m + e;
        }
    }
    let text = std::str::from_utf8(&body[..n]).unwrap_or("0");
    // Rust needs a digit before an exponent; ".e5" was excluded above.
    let v: f64 = text
        .parse()
        .or_else(|_| format!("0{text}").parse())
        .unwrap_or(0.0);
    sign * v
}

// Hexadecimal significand and optional binary exponent of strtod.
fn hex_float(s: &[u8]) -> Option<f64> {
    let mut mantissa = 0u64;
    let mut exponent = 0i64;
    let mut any = false;
    let mut i = 0;
    let mut dot = false;
    while let Some(&c) = s.get(i) {
        let d = match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            b'A'..=b'F' => c - b'A' + 10,
            b'.' if !dot => {
                dot = true;
                i += 1;
                continue;
            }
            _ => break,
        };
        any = true;
        if mantissa >> 59 == 0 {
            mantissa = mantissa * 16 + u64::from(d);
            if dot {
                exponent -= 4;
            }
        } else if !dot {
            exponent += 4;
        }
        i += 1;
    }
    if !any {
        return None;
    }
    if matches!(s.get(i), Some(b'p' | b'P')) {
        let rest = &s[i + 1..];
        let (neg, digits) = match rest.first() {
            Some(b'-') => (true, &rest[1..]),
            Some(b'+') => (false, &rest[1..]),
            _ => (false, rest),
        };
        let count = digits.iter().take_while(|c| c.is_ascii_digit()).count();
        if count > 0 {
            let e = digits[..count].iter().fold(0i64, |a, &c| {
                a.saturating_mul(10).saturating_add(i64::from(c - b'0'))
            });
            exponent = exponent.saturating_add(if neg { -e } else { e });
        }
    }
    // Rounded twice for more than 15 significant hex digits; strtod rounds once.
    Some(mantissa as f64 * (exponent.clamp(-4000, 4000) as f64).exp2())
}

/// C `atoi` as glibc computes it: `(int) strtol(s, NULL, 10)`.
pub(super) fn atoi(s: &[u8]) -> i32 {
    let s = cstr(s);
    let start = s.iter().position(|&c| !is_space(c)).unwrap_or(s.len());
    let s = &s[start..];
    let (negative, body) = match s.first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let mut value: i64 = 0;
    for &c in body.iter().take_while(|c| c.is_ascii_digit()) {
        let d = i64::from(c - b'0');
        value = if negative {
            value.saturating_mul(10).saturating_sub(d)
        } else {
            value.saturating_mul(10).saturating_add(d)
        };
    }
    value as i32
}

// The text value after '=' of a header line.
fn after_equal(line: &[u8]) -> Option<&[u8]> {
    line.iter().position(|&c| c == b'=').map(|n| &line[n + 1..])
}

/// Header state of crgLoaderAddFile and the channel information of the data
/// set (CrgDataStruct).
pub(super) struct Loader {
    pub u: Info,
    pub v: Info,
    pub x: Info,
    pub y: Info,
    pub phi: Info,
    pub slope: Info,
    pub bank: Info,
    pub ref_z: Info,
    // Long-section positions (channelV.data) and their record indices.
    pub v_data: Vec<f64>,
    z_index: Vec<usize>,
    no_channels: usize,
    data_format: u32,
    pub def_mask: u32,
    record_size: usize,
    pub has_bank: bool,
    section: Section,
    pub options: OptionList,
    modifiers: OptionList,
    record: Vec<f64>,
    // A `$ROAD_CRG_FILE` section was entered.
    include: bool,
    // Slope samples for calcRefLineZ.
    slope_samples: Vec<f64>,
}

/// What the loader produces: the data set before the contact point.
pub(super) struct DataSet {
    pub u: Info,
    pub v: Info,
    pub x: Info,
    pub y: Info,
    pub phi: Info,
    pub bank: Info,
    pub ref_z: Info,
    pub v_data: Vec<f64>,
    pub z: Vec<f32>,
    pub x_data: Vec<f64>,
    pub y_data: Vec<f64>,
    pub phi_data: Vec<f64>,
    pub bank_data: Vec<f64>,
    pub ref_z_data: Vec<f64>,
    pub def_mask: u32,
    pub util: Util,
    pub vtable: VTable,
    pub options: OptionList,
}

impl Loader {
    /// crgDataSetCreate and initData: the default options (crgOptionSetDefaultOptions)
    /// and modifiers (crgOptionSetDefaultModifiers), increments of 0.01.
    fn new() -> Self {
        let mut modifiers = OptionList::default();
        modifiers.set_int(MOD_GRID_NAN_MODE, GRID_NAN_KEEP_LAST);
        for id in [
            MOD_REF_POINT_X,
            MOD_REF_POINT_Y,
            MOD_REF_POINT_Z,
            MOD_REF_POINT_PHI,
        ] {
            modifiers.set_double(id, 0.0);
        }
        let u = Info {
            inc: 0.01,
            ..Info::default()
        };
        let v = u.clone();
        Self {
            u,
            v,
            x: Info::default(),
            y: Info::default(),
            phi: Info::default(),
            slope: Info::default(),
            bank: Info::default(),
            ref_z: Info::default(),
            v_data: Vec::new(),
            z_index: Vec::new(),
            no_channels: 0,
            data_format: 0,
            def_mask: 0,
            record_size: 0,
            has_bank: false,
            section: Section::None,
            options: OptionList::defaults(),
            modifiers,
            record: Vec::new(),
            include: false,
            slope_samples: Vec::new(),
        }
    }

    /// setSection (crgLoader.c:986).
    fn set_section(&mut self, new: Section) {
        if self.section == Section::None || new == Section::None {
            self.section = new;
            match new {
                Section::Options => self.options = OptionList::defaults(),
                Section::Modifiers => self.modifiers = OptionList::default(),
                Section::File => self.include = true,
                _ => {}
            }
        }
    }

    /// decodeHdrDouble (crgLoader.c:695).
    fn decode_double(&mut self, line: &[u8], op: Op) {
        let Some(text) = after_equal(line) else {
            return;
        };
        let value = atof(text);
        match op {
            Op::StartU => self.u.first = value,
            Op::StartX => self.x.first = value,
            Op::StartY => self.y.first = value,
            Op::StartPhi => self.phi.first = value,
            Op::EndU => self.u.last = value,
            Op::EndX => {
                self.x.last = value;
                self.def_mask |= DEF_X_END;
            }
            Op::EndY => {
                self.y.last = value;
                self.def_mask |= DEF_Y_END;
            }
            Op::EndPhi => self.phi.last = value,
            Op::Increment => self.u.inc = value,
            Op::VRight => self.v.first = value,
            Op::VLeft => self.v.last = value,
            Op::VIncrement => self.v.inc = value,
            Op::StartBank => {
                self.bank.first = value;
                self.has_bank = self.has_bank || value != 0.0;
            }
            Op::EndBank => {
                self.bank.last = value;
                self.def_mask |= DEF_BANK_END;
                self.has_bank = self.has_bank || value != 0.0;
            }
            Op::StartSlope => self.slope.first = value,
            Op::EndSlope => {
                self.slope.last = value;
                self.def_mask |= DEF_SLOPE_END;
            }
            Op::StartZ => {
                self.ref_z.first = value;
                self.def_mask |= DEF_Z_START;
            }
            Op::EndZ => {
                self.ref_z.last = value;
                self.def_mask |= DEF_Z_END;
            }
            Op::OffsetX => self.x.offset = value,
            Op::OffsetY => self.y.offset = value,
            Op::OffsetZ => self.ref_z.offset = value,
            Op::OffsetPhi => self.phi.offset = value,
            Op::None => {}
        }
    }

    /// decodeHdrOpMod (crgLoader.c:796) at file level 0, where every option
    /// and modifier is enabled. `warn_msgs` sets a global message limit and
    /// changes no data.
    fn decode_op_mod(&mut self, line: &[u8], id: usize) {
        let Some(text) = after_equal(line) else {
            return;
        };
        match id {
            OPT_BORDER_MODE_U | OPT_BORDER_MODE_V => {
                let value = atoi(text);
                if (0..=4).contains(&value) {
                    self.options.set_int(id, value);
                }
            }
            OPT_REF_LINE_CONTINUE => {
                let value = atoi(text);
                if (0..=1).contains(&value) {
                    self.options.set_int(id, value);
                }
            }
            OPT_WARN_CURV_GLOBAL | OPT_WARN_CURV_LOCAL => {
                if atoi(text) == 1 {
                    self.options.set_int(id, id as i32);
                }
            }
            OPT_BORDER_OFFSET_U
            | OPT_BORDER_OFFSET_V
            | OPT_SMOOTH_U_BEGIN
            | OPT_SMOOTH_U_END
            | OPT_REF_LINE_FAR
            | OPT_REF_LINE_CLOSE
            | OPT_REF_LINE_SEARCH_U
            | OPT_REF_LINE_SEARCH_U_FRAC
            | OPT_CHECK_EPS
            | OPT_CHECK_INC
            | OPT_CHECK_TOL => {
                self.options.set_double(id, atof(text));
            }
            MOD_GRID_NAN_MODE => {
                let value = atoi(text);
                if (0..=2).contains(&value) {
                    self.modifiers.set_int(id, value);
                }
            }
            MOD_SCALE_Z..=MOD_REF_LINE_ROT_CENTER_Y => {
                self.modifiers.set_double(id, atof(text));
            }
            _ => {}
        }
    }

    /// decodeDefined (crgLoader.c:1048).
    fn decode_defined(&mut self, line: &[u8]) {
        let Some(buf) = find_token(line, "D:") else {
            return;
        };
        if let Some(mut rest) = find_token(buf, "long section") {
            if let Some(at) = find_token(rest, "at v ") {
                self.def_mask |= DEF_V_POS;
                let Some(after) = find_token(at, "=") else {
                    return;
                };
                rest = after;
            } else {
                self.def_mask |= DEF_V_INDEX;
            }
            let position = atof(rest);
            let Some(unit) = find_token(rest, ",") else {
                return;
            };
            if unit.first() != Some(&b'm') {
                return;
            }
            // Insertion sort by position (crgLoader.c:1110).
            let at = (0..self.v_data.len())
                .rev()
                .find(|&k| position > self.v_data[k])
                .map_or(0, |k| k + 1);
            self.v_data.insert(at, position);
            self.z_index.insert(at, self.no_channels);
        } else if let Some(rest) = find_token(buf, "reference line") {
            let channels: [(&str, &str); 6] = [
                ("x", "m"),
                ("y", "m"),
                ("u", "m"),
                ("phi", "rad"),
                ("banking", "m/m"),
                ("slope", "m/m"),
            ];
            let Some((k, after)) = channels
                .iter()
                .enumerate()
                .find_map(|(k, (name, _))| find_token(rest, name).map(|t| (k, t)))
            else {
                return;
            };
            let Some(unit) = find_token(after, ",") else {
                return;
            };
            if find_token(unit, channels[k].1).is_none() {
                return;
            }
            let info = match k {
                0 => &mut self.x,
                1 => &mut self.y,
                2 => &mut self.u,
                3 => &mut self.phi,
                4 => &mut self.bank,
                _ => &mut self.slope,
            };
            info.defined = true;
            info.valid = true;
            info.index = self.no_channels;
        }
        self.no_channels += 1;
    }

    /// decodeDataFormat (crgLoader.c:1209).
    fn decode_format(&mut self, line: &[u8]) {
        let Some(after) = find_token(line, "#:") else {
            return;
        };
        let code = cstr(&after[..after.len().min(4)]);
        let has = |c: u8| code.contains(&c);
        self.data_format |= if has(b'L') { FORMAT_LONG } else { 0x0001 };
        self.data_format |= if has(b'D') {
            FORMAT_DOUBLE
        } else {
            FORMAT_SINGLE
        };
        self.data_format |= if has(b'F') {
            FORMAT_ASCII
        } else {
            FORMAT_BINARY
        };
    }

    /// calcRecordSize (crgLoader.c:1355).
    fn calc_record_size(&mut self) -> Option<()> {
        let field = if self.data_format & FORMAT_ASCII != 0 {
            if self.data_format & FORMAT_SINGLE != 0 {
                10
            } else {
                20
            }
        } else if self.data_format & FORMAT_SINGLE != 0 {
            4
        } else {
            8
        };
        let mut size = field * self.no_channels;
        if self.data_format & FORMAT_LONG != 0 && !size.is_multiple_of(80) {
            size = (size / 80 + 1) * 80;
        }
        self.record = Vec::new();
        self.record.try_reserve_exact(self.no_channels).ok()?;
        self.record.resize(self.no_channels, 0.0);
        self.record_size = size;
        Some(())
    }

    /// parseFileHeader (crgLoader.c:1416): the start and length of the data
    /// section, None without one.
    fn parse_header(&mut self, bytes: &[u8]) -> Option<(usize, usize)> {
        let mut pos = 0;
        self.section = Section::None;
        while pos < bytes.len() {
            if pos > MAX_CRG_HEADER {
                return None;
            }
            let (line, read) = line_from_data(&bytes[pos..]);
            pos += read;
            let table = match self.section {
                Section::Road => ROAD,
                Section::DataDef => DATA_DEF,
                Section::Options => OPTS,
                Section::Modifiers => MODS,
                Section::Mpro => MPRO,
                _ => COMMON,
            };
            match self.section {
                Section::Comment => {
                    if line.first() == Some(&b'$') {
                        self.set_section(Section::None);
                    }
                }
                // Includes need other files: refused by the caller.
                Section::File => return None,
                _ => {
                    if is_comment(line) {
                        continue;
                    }
                    let skipped = &line[line.iter().take_while(|&&c| c == b' ').count()..];
                    let Some(&(_, action)) =
                        table.iter().find(|(tag, _)| begins_no_case(skipped, tag))
                    else {
                        continue;
                    };
                    match action {
                        A::Section(s) => self.set_section(s),
                        A::Double(op) => self.decode_double(line, op),
                        A::OpMod(id) => self.decode_op_mod(line, id),
                        A::Defined => self.decode_defined(line),
                        A::Format => self.decode_format(line),
                        A::Ignore | A::Independent => {}
                    }
                    if self.section == Section::DataContent {
                        self.calc_record_size()?;
                        let left = bytes.len() - pos;
                        let size = if self.data_format & FORMAT_BINARY != 0 {
                            let count = (self.u.last - self.u.first) / self.u.inc + 0.5;
                            // (size_t) of a negative or non-finite count is
                            // undefined in C; such a header gets no records.
                            let count = if count.is_finite() && count >= 0.0 {
                                count as usize
                            } else {
                                usize::MAX
                            };
                            self.record_size.checked_mul(count.checked_add(1)?)?
                        } else {
                            left
                        };
                        return Some((pos, size));
                    }
                }
            }
        }
        None
    }
}

/// isComment (crgLoader.c:675).
fn is_comment(line: &[u8]) -> bool {
    match line.iter().find(|&&c| c != b' ') {
        Some(&c) => c == b'*',
        None => line.is_empty(),
    }
}

/// getLineFromData (crgLoader.c:1384): the next header line (C string of at
/// most 1023 bytes, with its line breaks) and the bytes consumed.
fn line_from_data(src: &[u8]) -> (&[u8], usize) {
    let text = cstr(src);
    let nl = text.iter().position(|&c| c == b'\n');
    let cr = text.iter().position(|&c| c == b'\r');
    // A carriage return counts only when a line feed follows somewhere.
    let target = match (nl, cr) {
        (Some(n), Some(c)) => Some(n.min(c)),
        (Some(n), None) => Some(n),
        (None, _) => None,
    };
    let mut size = match target {
        Some(mut t) => {
            while matches!(src.get(t), Some(b'\n' | b'\r')) {
                t += 1;
            }
            t
        }
        None => LINE_BUFFER - 1,
    };
    size = size.min(src.len()).min(LINE_BUFFER - 1);
    (cstr(&src[..size]), size)
}

/// The data section of a file: getNextRecord and decodeRecord.
struct Records<'a> {
    bytes: &'a [u8],
    format: u32,
    size: usize,
}

impl Records<'_> {
    /// getNextRecord (crgLoader.c:1545): the end of the record at `pos`.
    fn next(&self, mut pos: usize, mut left: usize) -> Option<usize> {
        if left == 0 {
            return None;
        }
        if self.format & FORMAT_BINARY != 0 {
            return (left >= self.size).then_some(pos + self.size);
        }
        while left > 0 && matches!(self.bytes.get(pos), Some(b'\n' | b'\r')) {
            pos += 1;
            left -= 1;
        }
        if self.format & FORMAT_LONG != 0 {
            let lines = self.size / 80;
            let mut at = Some(pos);
            for _ in 0..lines {
                let Some(old) = at else {
                    break;
                };
                if left == 0 {
                    break;
                }
                // The search stops at a NUL written 2 records ahead.
                let end = if left > 2 * self.size {
                    old + 2 * self.size
                } else {
                    self.bytes.len()
                };
                let text = cstr(self.bytes.get(old..end.min(self.bytes.len()))?);
                let nl = text.iter().position(|&c| c == b'\n');
                let cr = text.iter().position(|&c| c == b'\r');
                // The later of the two breaks (crgLoader.c:1596).
                let found = match (nl, cr) {
                    (Some(n), Some(c)) => Some(n.max(c)),
                    (n, c) => n.or(c),
                };
                at = found.map(|f| {
                    let next = old + f + 1;
                    left = left.saturating_sub(next - old);
                    next
                });
            }
            return at;
        }
        (left >= self.size).then_some(pos + self.size)
    }

    /// decodeRecord (crgLoader.c:1619) into `out`; None when the record is
    /// too short.
    fn decode(&self, mut pos: usize, mut left: usize, out: &mut [f64]) -> Option<()> {
        let length = if self.format & FORMAT_ASCII != 0 {
            if self.format & FORMAT_DOUBLE != 0 {
                20
            } else {
                10
            }
        } else if self.format & FORMAT_DOUBLE != 0 {
            8
        } else {
            4
        };
        for value in out.iter_mut() {
            if left < length {
                return None;
            }
            if self.format & FORMAT_ASCII != 0 {
                while left > 0 && matches!(self.bytes.get(pos), Some(b'\n' | b'\r')) {
                    left -= 1;
                    pos += 1;
                    if left < length {
                        return None;
                    }
                }
                let field = cstr(self.bytes.get(pos..pos + length)?);
                *value = if field.iter().all(|c| b"0123456789+-.eEdD ".contains(c)) {
                    atof(field)
                } else if field == b"**unused**" {
                    0.0
                } else {
                    f64::NAN
                };
            } else if self.format & FORMAT_DOUBLE != 0 {
                *value = f64::from_be_bytes(self.bytes.get(pos..pos + 8)?.try_into().ok()?);
            } else {
                let f = f32::from_be_bytes(self.bytes.get(pos..pos + 4)?.try_into().ok()?);
                *value = if f.is_nan() { f64::NAN } else { f64::from(f) };
            }
            pos += length;
            left -= length;
        }
        Some(())
    }
}

/// crgLoaderReadFile and crgCheck for the bytes of one file. `quirks`
/// selects the compiled checks where they contradict the documented ones.
pub(super) fn read(bytes: &[u8], quirks: bool) -> Option<DataSet> {
    if bytes.len() > MAX_CRG_BYTES {
        return None;
    }
    let mut l = Loader::new();
    // crgLoaderAddFile: a file without a data section holds no road.
    let (start, size) = l.parse_header(bytes)?;
    if l.include || l.v_data.is_empty() {
        return None;
    }
    // checkHeaderConsistency (crgLoader.c:1257).
    if l.x.defined != l.y.defined
        || l.v_data.len() < 2
        || (l.def_mask & DEF_V_POS != 0 && l.def_mask & DEF_V_INDEX != 0)
    {
        return None;
    }
    // Reference lines given by x and y points are not ported.
    if l.x.defined {
        return None;
    }
    if bytes.len() < start.checked_add(size)? {
        return None;
    }
    if l.def_mask & DEF_V_POS != 0 {
        prepare_from_pos(&mut l)?;
    }
    if l.def_mask & DEF_V_INDEX != 0 {
        prepare_from_index(&mut l)?;
    }
    let records = Records {
        bytes,
        format: l.data_format,
        size: l.record_size,
    };
    let n = parse_center_line(&mut l, &records, start, size, quirks)?;
    // A zero, negative or non-finite increment makes OpenCRG divide by zero
    // in every evaluation (crgEvaluv2xy.c:84, crgEvalz.c:109, :222).
    let positive = |x: f64| x.is_finite() && x > 0.0;
    if !positive(l.u.inc) || (l.def_mask & DEF_V_INDEX != 0 && !positive(l.v.inc)) {
        return None;
    }
    // Fewer than two nodes leave no segment: OpenCRG divides by zero or
    // reads out of bounds there (crgLoader.c:2262, crgEvaluv2xy.c:94).
    if n < 2 {
        return None;
    }
    let mut set = read_data(&mut l, &records, start, size, n)?;
    prepare(&mut l, &mut set);
    set.options = l.options.clone();
    check(&l, &set, quirks)?;
    Some(set)
}

/// prepareFromPosDef (crgLoader.c:1285).
fn prepare_from_pos(l: &mut Loader) -> Option<()> {
    let (mut min, mut max) = (0.0f64, 0.0f64);
    for i in 1..l.v_data.len() {
        let dv = l.v_data[i] - l.v_data[i - 1];
        if i == 1 || dv < min {
            min = dv;
        }
        if i == 1 || dv > max {
            max = dv;
        }
    }
    if min < 1.0e-6 || min.is_nan() {
        return None;
    }
    if (max - min) / min < 1.0e-3 {
        let n = l.v_data.len();
        l.v.first = l.v_data[0];
        l.v.inc = (l.v_data[n - 1] - l.v_data[0]) / (n - 1) as f64;
    }
    Some(())
}

/// prepareFromIndexDef (crgLoader.c:1330).
fn prepare_from_index(l: &mut Loader) -> Option<()> {
    for (i, v) in l.v_data.iter_mut().enumerate() {
        if *v != (i + 1) as f64 {
            return None;
        }
    }
    let (first, inc) = (l.v.first, l.v.inc);
    for (i, v) in l.v_data.iter_mut().enumerate() {
        *v = first + i as f64 * inc;
    }
    Some(())
}

/// parseCenterLine (crgLoader.c:1726) for roads without x and y channels:
/// the number of records, at most [MAX_CRG_NODES] and [MAX_CRG_VALUES]
/// values. A `reference line u` channel gives the u range; OpenCRG divides
/// the range by the largest step instead of the number of steps
/// (crgLoader.c:1844), which `quirks` keeps.
fn parse_center_line(
    l: &mut Loader,
    records: &Records,
    start: usize,
    size: usize,
    quirks: bool,
) -> Option<usize> {
    let (mut pos, mut left) = (start, size);
    let mut n = 0usize;
    let (mut u_last, mut du_min, mut du_max) = (0.0, 0.0, 0.0);
    let mut record = std::mem::take(&mut l.record);
    let limit = MAX_CRG_NODES.min(MAX_CRG_VALUES / l.no_channels.max(1));
    while let Some(end) = records.next(pos, left) {
        if records.decode(pos, end - pos, &mut record).is_none() {
            break;
        }
        left -= end - pos;
        pos = end;
        n += 1;
        if n > limit {
            return None;
        }
        if l.u.defined {
            let value = record.get(l.u.index).copied().unwrap_or(f64::NAN);
            if n == 1 {
                l.u.first = value;
            } else {
                let du = value - u_last;
                if n == 2 || du < du_min {
                    du_min = du;
                }
                if n == 2 || du > du_max {
                    du_max = du;
                }
            }
            u_last = value;
        }
    }
    l.record = record;
    if n < 1 {
        return None;
    }
    l.u.size = n;
    if l.u.defined {
        if du_min.is_nan() || du_min < 1.0e-6 || (du_max - du_min) / du_min > 3.0e-2 {
            return None;
        }
        l.u.last = u_last;
        l.u.inc = if quirks {
            (l.u.last - l.u.first) / du_max
        } else {
            (l.u.last - l.u.first) / (n - 1) as f64
        };
    } else {
        l.u.last = l.u.first + l.u.inc * (n - 1) as f64;
    }
    if l.phi.defined {
        l.phi.size = n;
    }
    l.x.size = n;
    l.y.size = n;
    Some(n)
}

fn zeros(n: usize) -> Option<Vec<f64>> {
    let mut v = Vec::new();
    v.try_reserve_exact(n).ok()?;
    v.resize(n, 0.0);
    Some(v)
}

/// allocateChannels (crgLoader.c:1865) and readData (crgLoader.c:1939).
fn read_data(
    l: &mut Loader,
    records: &Records,
    start: usize,
    size: usize,
    n: usize,
) -> Option<DataSet> {
    let nv = l.v_data.len();
    let mut z: Vec<f32> = Vec::new();
    z.try_reserve_exact(nv.checked_mul(n)?).ok()?;
    z.resize(nv * n, 0.0);
    let x_data = zeros(n)?;
    let y_data = zeros(n)?;
    let mut phi_data = if l.phi.valid { zeros(n)? } else { Vec::new() };
    let mut bank_data = if l.bank.valid {
        l.bank.size = n;
        l.has_bank = true;
        zeros(n)?
    } else {
        Vec::new()
    };
    let mut slope_data = if l.slope.valid {
        l.slope.size = n;
        zeros(n)?
    } else {
        Vec::new()
    };
    let ref_z_data = if l.slope.valid || l.slope.first != 0.0 {
        l.ref_z.size = n;
        zeros(n)?
    } else {
        Vec::new()
    };
    let (mut pos, mut left) = (start, size);
    let mut record = std::mem::take(&mut l.record);
    let mut i = 0;
    while i < n {
        let Some(end) = records.next(pos, left) else {
            break;
        };
        if records.decode(pos, end - pos, &mut record).is_none() {
            break;
        }
        left -= end - pos;
        pos = end;
        let at = |k: usize| record.get(k).copied().unwrap_or(f64::NAN);
        for (j, &k) in l.z_index.iter().enumerate() {
            let value = at(k);
            z[j * n + i] = if value.is_nan() {
                f32::NAN
            } else {
                value as f32
            };
        }
        if l.phi.defined {
            phi_data[i] = if i == 0 { l.phi.first } else { at(l.phi.index) };
        }
        if l.bank.defined {
            bank_data[i] = at(l.bank.index);
        }
        if l.slope.defined {
            slope_data[i] = at(l.slope.index);
        }
        i += 1;
    }
    l.record = record;
    let mut set = DataSet {
        u: l.u.clone(),
        v: l.v.clone(),
        x: l.x.clone(),
        y: l.y.clone(),
        phi: l.phi.clone(),
        bank: l.bank.clone(),
        ref_z: l.ref_z.clone(),
        v_data: l.v_data.clone(),
        z,
        x_data,
        y_data,
        phi_data,
        bank_data,
        ref_z_data,
        def_mask: l.def_mask,
        util: Util::default(),
        vtable: VTable::default(),
        options: OptionList::default(),
    };
    set.util.has_bank = l.has_bank;
    l.slope_samples = slope_data;
    Some(set)
}

/// crgLoaderPrepareData (crgLoader.c:2498): calcRefLine, calcRefLineZ,
/// normalizeZ and crgCalcUtilityData. crgCalcStatistics fills statistics no
/// evaluation reads, normalizeRefLine returns at once and smoothenRefLine
/// works only on x/y-defined roads, which are not read.
fn prepare(l: &mut Loader, set: &mut DataSet) {
    calc_ref_line(set);
    calc_ref_line_z(l, set);
    // normalizeZ: every channel mean is zero, so this adds 0.0f.
    for z in &mut set.z {
        if !z.is_nan() {
            *z += 0.0;
        }
    }
    calc_utility_data(set);
}

/// calcRefLine (crgLoader.c:2109).
fn calc_ref_line(set: &mut DataSet) {
    let n = set.x_data.len();
    let inc = set.u.inc;
    if !set.phi.defined {
        let (c, s) = (set.phi.first.cos(), set.phi.first.sin());
        for i in 0..n {
            set.x_data[i] = set.x.first + i as f64 * inc * c;
            set.y_data[i] = set.y.first + i as f64 * inc * s;
        }
        set.x.valid = true;
        set.y.valid = true;
        if !(set.def_mask & DEF_X_END != 0 && set.def_mask & DEF_Y_END != 0) {
            set.x.last = set.x_data[n - 1];
            set.y.last = set.y_data[n - 1];
        }
        return;
    }
    let phi = &set.phi_data;
    let m = phi.len().min(n);
    if set.def_mask & DEF_X_END != 0 && set.def_mask & DEF_Y_END != 0 {
        set.x_data[m - 1] = set.x.last;
        set.y_data[m - 1] = set.y.last;
        for i in (1..m).rev() {
            set.x_data[i - 1] = set.x_data[i] - inc * phi[i].cos();
            set.y_data[i - 1] = set.y_data[i] - inc * phi[i].sin();
        }
        set.x_data[0] = set.x.first;
        set.y_data[0] = set.y.first;
        for i in 0..m - 1 {
            let fraction = (i + 1) as f64 / (m - 1) as f64;
            set.x_data[i + 1] = (1.0 - fraction) * (set.x_data[i] + inc * phi[i + 1].cos())
                + fraction * set.x_data[i + 1];
            set.y_data[i + 1] = (1.0 - fraction) * (set.y_data[i] + inc * phi[i + 1].sin())
                + fraction * set.y_data[i + 1];
        }
    } else {
        set.x_data[0] = set.x.first;
        set.y_data[0] = set.y.first;
        for i in 0..m - 1 {
            set.x_data[i + 1] = set.x_data[i] + inc * phi[i + 1].cos();
            set.y_data[i + 1] = set.y_data[i] + inc * phi[i + 1].sin();
        }
        set.x.last = set.x_data[n - 1];
        set.y.last = set.y_data[n - 1];
    }
    set.x.valid = true;
    set.y.valid = true;
}

/// calcRefLineZ (crgLoader.c:2226). With an end z the forward pass blends by
/// `i / (n - 1)` and stops one node early, as compiled.
fn calc_ref_line_z(l: &Loader, set: &mut DataSet) {
    if l.slope.first == 0.0 && !l.slope.defined {
        return;
    }
    let n = set.ref_z_data.len();
    let inc = set.u.inc;
    let slope = |i: usize| {
        if l.slope.defined {
            l.slope_samples.get(i).copied().unwrap_or(f64::NAN)
        } else {
            l.slope.first
        }
    };
    let z = &mut set.ref_z_data;
    if set.def_mask & DEF_Z_END != 0 {
        z[n - 1] = set.ref_z.last;
        for i in (1..n).rev() {
            z[i - 1] = z[i] - slope(i) * inc;
        }
        z[0] = set.ref_z.first;
        for i in 0..n.saturating_sub(2) {
            let fraction = i as f64 / (n - 1) as f64;
            z[i + 1] = (1.0 - fraction) * (z[i] + slope(i + 1) * inc) + fraction * z[i + 1];
        }
    } else {
        z[0] = set.ref_z.first;
        for i in 0..n - 1 {
            z[i + 1] = z[i] + slope(i + 1) * inc;
        }
        set.ref_z.last = z[n - 1];
    }
    set.ref_z.valid = true;
}

/// crgCalcUtilityData (crgStatistics.c:238) and crgDataSetBuildVTable
/// (crgMgr.c:752).
fn calc_utility_data(set: &mut DataSet) {
    let u = &mut set.util;
    u.phi_first_sin = set.phi.first.sin();
    u.phi_first_cos = set.phi.first.cos();
    u.phi_last_sin = set.phi.last.sin();
    u.phi_last_cos = set.phi.last.cos();
    u.closed = false;
    let (a1, a2) = (set.x.first, set.y.first);
    let (m1, m2) = (u.phi_first_cos, u.phi_first_sin);
    let (b1, b2) = (set.x.last, set.y.last);
    let (n1, n2) = (u.phi_last_cos, u.phi_last_sin);
    let divisor = m1 * n1 + m2 * n2;
    if divisor > 0.5 {
        let l = ((a2 - b2) * m2 + (a1 - b1) * m1) / divisor;
        let mut valid = l > 0.0;
        let mut k = 0.0;
        if valid {
            k = ((b2 - a2) * n2 + (b1 - a1) * n1) / divisor;
            valid = k < 0.0;
        }
        if valid {
            u.close_min = set.u.first + 0.5 * k * divisor;
            u.close_max = set.u.last + 0.5 * l * divisor;
            u.closed = true;
            let divisor = m1 * n2 - m2 * n1;
            if divisor.abs() > PARALLEL_LIMIT {
                let l = (m1 * (a2 - b2) + m2 * (b1 - a1)) / divisor;
                if l >= 0.0 {
                    let k = (n1 * (a2 - b2) + n2 * (b1 - a1)) / divisor;
                    if k <= 0.0 {
                        u.close_min = set.u.first + k;
                        u.close_max = set.u.last + l;
                    }
                }
            }
        }
    }
    let t = &mut set.vtable;
    t.min = set.v.first;
    t.max = set.v.last;
    t.range = t.max - t.min;
    t.valid = t.range.abs() != 0.0;
    t.refs.clear();
    if !t.valid {
        return;
    }
    let nv = set.v_data.len();
    for i in 0..super::VTABLE_SIZE {
        let v = t.min + i as f64 * t.range / (super::VTABLE_SIZE - 1) as f64;
        let (mut lo, mut hi) = (0, nv - 1);
        loop {
            let mid = (hi + lo) / 2;
            if mid <= lo {
                break;
            }
            if v < set.v_data[mid] {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        t.refs.push(lo);
    }
}

/// crgCheck (crgLoader.c:2649) with crgCheckOpts and crgCheckMods.
///
/// The closed-track test passes `dCrgRefLineCloseTrack` (1) as the option
/// identifier, which is `border_mode_u` (crgLoader.c:2663): compiled, a
/// closed road with `border_mode_u = 1` is refused. The documented test,
/// the default, refuses `refline_continuation = 1` on a road that does not
/// close. crgCheckMods sets the default NaN mode for a lone
/// `grid_nan_offset` but then tests the value read before (0, "keep"), so
/// it refuses every such file (crgLoader.c:2905); the default accepts it,
/// `quirks` refuses it. The local curvature test changes nothing: both of
/// its outcomes return 0 (crgLoader.c:2700), so only the global one is run.
fn check(l: &Loader, set: &DataSet, quirks: bool) -> Option<()> {
    let o = &l.options;
    if quirks {
        if set.util.closed && o.has_int(CLOSE_TRACK as usize, 1) {
            return None;
        }
    } else if !set.util.closed && o.has_int(OPT_REF_LINE_CONTINUE, CLOSE_TRACK) {
        return None;
    }
    // crgCheckOpts (crgLoader.c:2718).
    for id in [OPT_BORDER_MODE_U, OPT_BORDER_MODE_V] {
        if o.is_set(id) && !(0..=4).contains(&o.int(id)) {
            return None;
        }
    }
    for id in [OPT_SMOOTH_U_BEGIN, OPT_SMOOTH_U_END] {
        if o.is_set(id) && o.double(id) < 0.0 {
            return None;
        }
    }
    if o.is_set(OPT_REF_LINE_CONTINUE) && !(0..=1).contains(&o.int(OPT_REF_LINE_CONTINUE)) {
        return None;
    }
    let far = if o.is_set(OPT_REF_LINE_FAR) {
        o.double(OPT_REF_LINE_FAR)
    } else {
        0.0
    };
    if o.is_set(OPT_REF_LINE_FAR) && far < 0.0 {
        return None;
    }
    if o.is_set(OPT_REF_LINE_CLOSE) {
        let close = o.double(OPT_REF_LINE_CLOSE);
        if close < 0.0 || (o.is_set(OPT_REF_LINE_FAR) && close >= far) {
            return None;
        }
    }
    if o.is_set(OPT_WARN_MSGS) && o.int(OPT_WARN_MSGS) < -1 {
        return None;
    }
    if !o.is_set(OPT_CHECK_EPS) || !o.is_set(OPT_CHECK_INC) || !o.is_set(OPT_CHECK_TOL) {
        return None;
    }
    let eps = o.double(OPT_CHECK_EPS);
    if eps < 1.0e-6 || eps > 1.0e-2 {
        return None;
    }
    let mid = 0.001;
    let min = mid * (1.0 - eps);
    let inc = o.double(OPT_CHECK_INC);
    // (int)(inc / mid + 0.5) saturates here; C leaves overflow undefined.
    let rounded = f64::from((inc / mid + 0.5) as i32);
    if inc < min || (rounded * mid - inc).abs() > eps * mid.max(inc) {
        return None;
    }
    let tol = o.double(OPT_CHECK_TOL);
    if tol < eps * inc || tol > 0.5 * inc {
        return None;
    }
    // crgCheckMods (crgLoader.c:2865).
    let m = &l.modifiers;
    for id in [MOD_SCALE_LENGTH, MOD_SCALE_WIDTH] {
        if m.is_set(id) && m.double(id) <= 0.0 {
            return None;
        }
    }
    if m.is_set(MOD_GRID_NAN_MODE) && !(0..=2).contains(&m.int(MOD_GRID_NAN_MODE)) {
        return None;
    }
    if m.is_set(MOD_GRID_NAN_OFFSET) {
        let mode = if m.is_set(MOD_GRID_NAN_MODE) {
            m.int(MOD_GRID_NAN_MODE)
        } else if quirks {
            GRID_NAN_KEEP
        } else {
            GRID_NAN_KEEP_LAST
        };
        if mode == GRID_NAN_KEEP {
            return None;
        }
    }
    let by_offset = [
        MOD_REF_LINE_OFFSET_PHI,
        MOD_REF_LINE_OFFSET_X,
        MOD_REF_LINE_OFFSET_Y,
        MOD_REF_LINE_OFFSET_Z,
    ]
    .iter()
    .any(|&id| m.is_set(id));
    let by_point = [
        MOD_REF_POINT_U_FRAC,
        MOD_REF_POINT_U,
        MOD_REF_POINT_V_FRAC,
        MOD_REF_POINT_V,
        MOD_REF_POINT_X,
        MOD_REF_POINT_Y,
        MOD_REF_POINT_Z,
        MOD_REF_POINT_PHI,
    ]
    .iter()
    .any(|&id| m.is_set(id));
    if by_point && by_offset {
        return None;
    }
    if by_point
        && ((m.is_set(MOD_REF_POINT_U_FRAC) && m.is_set(MOD_REF_POINT_U))
            || (m.is_set(MOD_REF_POINT_V_FRAC) && m.is_set(MOD_REF_POINT_V)))
    {
        return None;
    }
    // The curvature tests (crgLoader.c:2683, 2696).
    let global = o.is_set(OPT_WARN_CURV_GLOBAL);
    let local = o.is_set(OPT_WARN_CURV_LOCAL);
    if (global || local) && !global_curvature(set) {
        return None;
    }
    Some(())
}

/// crgGlobalCurvature (crgLoader.c:2589).
fn global_curvature(set: &DataSet) -> bool {
    let (v_min, v_max) = (set.v.first, set.v.last);
    let val = 1.0 / set.u.inc.powi(3);
    let (mut c_min, mut c_max) = (0.0f64, 0.0f64);
    let (x, y) = (&set.x_data, &set.y_data);
    for i in 1..x.len().saturating_sub(1) {
        let curv =
            ((x[i] - x[i - 1]) * (y[i + 1] - y[i]) - (y[i] - y[i - 1]) * (x[i + 1] - x[i])) * val;
        if curv < c_min {
            c_min = curv;
        }
        if curv > c_max {
            c_max = curv;
        }
    }
    let r_min = if c_min == 0.0 { 0.0 } else { 1.0 / c_min };
    let r_max = if c_max == 0.0 { 0.0 } else { 1.0 / c_max };
    if r_max != 0.0 && v_max >= r_max {
        return false;
    }
    !(r_min != 0.0 && r_min >= v_min)
}
