//! OpenCRG road files and CRGTerrain (CRGTerrain.h). The road follows the
//! OpenCRG C library (OpenCRG 2.0.1 c-api/baselib, Apache-2.0) in the code
//! paths CRGTerrain uses: crgLoaderReadFile, crgCheck, crgContactPointCreate,
//! crgDataSetGetURange, GetVRange, GetIncrements and
//! GetUtilityDataClosedTrack, crgEvaluv2xy, crgEvaluv2z, crgEvalxy2uv and
//! crgEvaluv2pk. File and line references name those sources.
//!
//! A file has a text header of `$`-sections and a data block after the line
//! of `$` characters. CRGTerrain never applies the modifiers of
//! `$ROAD_CRG_MODS` (it does not call crgDataSetModifiersApply): they are
//! only checked, and missing values (`*` fields, NaN) stay in the grid, so
//! heights there are NaN. The options of `$ROAD_CRG_OPTS` become the
//! contact point options (border modes and offsets, smoothing zones,
//! reference line continuation). Heights are stored in single precision,
//! whatever the file format; the reference line, slopes and banking in
//! double precision. The u range is `start + increment (records - 1)`,
//! not `reference_line_end_u`, except that binary files hold the records the
//! end names. The v range of the data and the v range of the header differ
//! when the header leaves the edges out: the header values (default 0) bound
//! the border modes and the banking.
//!
//! Not ported: `$ROAD_CRG_FILE` includes (they read other files), roads
//! given by `reference line x` and `y` channels (smoothenRefLine writes y
//! values into x, crgLoader.c:2471, and reads out of bounds without a phi
//! channel, :2431), roads of fewer than two records (division by zero in
//! crgEvaluv2xy.c:84 and an unbounded loop in crgLoader.c:2262) and the
//! modifiers themselves. Such files are refused.
use crate::{
    curve::BezierCurve,
    math::{Quat, Vec3},
    physics::Body,
    surface::{ConnectedAsset, TriangleMesh},
};
use std::cell::RefCell;

mod loader;

/// Largest number of values (u nodes times channels) a file may hold; the
/// largest road of the data set has 1,780,980.
pub const MAX_CRG_VALUES: usize = 1 << 21;
/// Largest number of u nodes; the longest road of the data set
/// (Nuerburgring.crg) has 211,078.
pub const MAX_CRG_NODES: usize = 1 << 18;
/// Largest file, bytes: a text road (LRFI, 10 bytes a value) at
/// [MAX_CRG_VALUES] fits; the largest file of the data set has 7.1 MB.
pub const MAX_CRG_BYTES: usize = 24 << 20;
/// Largest header, bytes: the data line must start within it; the headers
/// of the data set are under 5 KB.
pub const MAX_CRG_HEADER: usize = 64 << 10;
/// Largest visual mesh, in vertices.
pub const MAX_CRG_MESH_VERTICES: usize = 1 << 18;

// Contact point option identifiers (crgBaseLib.h:47).
const OPT_BORDER_MODE_U: usize = 1;
const OPT_BORDER_MODE_V: usize = 2;
const OPT_CURV_MODE: usize = 3;
const OPT_BORDER_OFFSET_U: usize = 5;
const OPT_BORDER_OFFSET_V: usize = 6;
const OPT_SMOOTH_U_BEGIN: usize = 7;
const OPT_SMOOTH_U_END: usize = 8;
const OPT_REF_LINE_SEARCH_U: usize = 9;
const OPT_REF_LINE_SEARCH_U_FRAC: usize = 10;
const OPT_REF_LINE_CLOSE: usize = 11;
const OPT_REF_LINE_FAR: usize = 12;
const OPT_REF_LINE_CONTINUE: usize = 13;
const OPT_CHECK_EPS: usize = 15;
const OPT_CHECK_INC: usize = 16;
const OPT_CHECK_TOL: usize = 17;
const OPT_WARN_CURV_LOCAL: usize = 18;
const OPT_WARN_CURV_GLOBAL: usize = 19;
/// dCrgSizeOptList + 1 entries.
const OPTION_LIST_SIZE: usize = 51;

// Border modes (crgBaseLib.h:75).
const BORDER_NONE: i32 = 0;
const BORDER_EX_ZERO: i32 = 1;
const BORDER_EX_KEEP: i32 = 2;
const BORDER_REPEAT: i32 = 3;
const BORDER_REFLECT: i32 = 4;
/// dCrgRefLineCloseTrack.
const CLOSE_TRACK: i32 = 1;
/// dCrgCurvLateral.
const CURV_LATERAL: i32 = 0;
/// dCrgGridNaNKeep and dCrgGridNaNKeepLast.
const GRID_NAN_KEEP: i32 = 0;
const GRID_NAN_KEEP_LAST: i32 = 2;
/// dCrgVTableStdSize.
const VTABLE_SIZE: usize = 200;
/// dCrgHistoryStdSize.
const HISTORY_SIZE: usize = 50;
/// dMaxBorderError (crgEvalz.c:30).
const MAX_BORDER_ERROR: f64 = 1.0e-8;
/// Squared close and far search distances of a new contact point: 0.3 m and
/// 2.2 m (crgContactPointSetDefaultOptions). Options read from the file do
/// not reach them (crgContactPoint.c:90 copies the option list only).
const HISTORY_CLOSE: f64 = 0.3 * 0.3;
const HISTORY_FAR: f64 = 2.2 * 2.2;

/// Channel information (CrgChannelInfoStruct).
#[derive(Clone, Debug, Default, PartialEq)]
struct Info {
    valid: bool,
    defined: bool,
    index: usize,
    size: usize,
    first: f64,
    last: f64,
    inc: f64,
    offset: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct OptionEntry {
    valid: bool,
    int: i32,
    double: f64,
}

/// An option or modifier list (CrgOptionsStruct, crgOptionMgmt.c).
#[derive(Clone, Debug, PartialEq)]
struct OptionList([OptionEntry; OPTION_LIST_SIZE]);

impl Default for OptionList {
    fn default() -> Self {
        Self([OptionEntry::default(); OPTION_LIST_SIZE])
    }
}

impl OptionList {
    /// crgOptionSetDefaultOptions.
    fn defaults() -> Self {
        let mut o = Self::default();
        o.set_int(OPT_CURV_MODE, CURV_LATERAL);
        o.set_int(OPT_BORDER_MODE_U, BORDER_EX_KEEP);
        o.set_int(OPT_BORDER_MODE_V, BORDER_EX_KEEP);
        o.set_double(OPT_CHECK_EPS, 1e-6);
        o.set_double(OPT_CHECK_INC, 1e-3);
        o.set_double(OPT_CHECK_TOL, 1e-4);
        o
    }

    /// crgOptionSetInt.
    fn set_int(&mut self, id: usize, value: i32) {
        if let Some(e) = self.0.get_mut(id) {
            e.valid = true;
            e.int = value;
        }
    }

    /// crgOptionSetDouble: smoothing zones must be positive.
    fn set_double(&mut self, id: usize, value: f64) {
        if matches!(id, OPT_SMOOTH_U_BEGIN | OPT_SMOOTH_U_END) && (value.is_nan() || value <= 0.0) {
            return;
        }
        if let Some(e) = self.0.get_mut(id) {
            e.valid = true;
            e.double = value;
        }
    }

    fn entry(&self, id: usize) -> OptionEntry {
        self.0.get(id).copied().unwrap_or_default()
    }

    /// crgOptionIsSet.
    fn is_set(&self, id: usize) -> bool {
        self.entry(id).valid
    }

    fn int(&self, id: usize) -> i32 {
        self.entry(id).int
    }

    fn double(&self, id: usize) -> f64 {
        self.entry(id).double
    }

    /// crgOptionHasValueInt.
    fn has_int(&self, id: usize, value: i32) -> bool {
        let e = self.entry(id);
        e.valid && e.int == value
    }
}

/// Utility data (CrgUtilityStruct) used by the evaluation.
#[derive(Clone, Debug, Default, PartialEq)]
struct Util {
    closed: bool,
    close_min: f64,
    close_max: f64,
    has_bank: bool,
    phi_first_sin: f64,
    phi_first_cos: f64,
    phi_last_sin: f64,
    phi_last_cos: f64,
}

/// Index table of irregular v grids (CrgIndexTable).
#[derive(Clone, Debug, Default, PartialEq)]
struct VTable {
    valid: bool,
    min: f64,
    max: f64,
    range: f64,
    refs: Vec<usize>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct HistoryEntry {
    x: f64,
    y: f64,
    index: usize,
}

/// Search history of a contact point (CrgHistoryStruct).
#[derive(Clone, Debug, PartialEq)]
struct History {
    used: usize,
    entries: [HistoryEntry; HISTORY_SIZE],
}

impl Default for History {
    fn default() -> Self {
        Self {
            used: 0,
            entries: [HistoryEntry::default(); HISTORY_SIZE],
        }
    }
}

/// A decoded OpenCRG road with one contact point: the data set of
/// crgLoaderReadFile, checked by crgCheck, and the options and search
/// history of crgContactPointCreate.
#[derive(Clone, Debug, PartialEq)]
pub struct CrgRoad {
    u: Info,
    v: Info,
    x: Info,
    y: Info,
    phi: Info,
    bank: Info,
    ref_z: Info,
    v_data: Vec<f64>,
    // Long sections of u values, section after section, single precision.
    z: Vec<f32>,
    x_data: Vec<f64>,
    y_data: Vec<f64>,
    phi_data: Vec<f64>,
    bank_data: Vec<f64>,
    ref_z_data: Vec<f64>,
    def_mask: u32,
    util: Util,
    vtable: VTable,
    options: OptionList,
    history: RefCell<History>,
    compiled_quirks: bool,
}

// (size_t) of a non-negative double; C leaves NaN and overflow undefined,
// here they saturate.
fn index_of(f: f64) -> usize {
    f as usize
}

impl CrgRoad {
    /// crgLoaderReadFile, crgCheck and crgContactPointCreate on the bytes of
    /// a file, with the documented checks (see [Self::parse_with]).
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        Self::parse_with(bytes, false)
    }

    /// [Self::parse] with `compiled_quirks` choosing the compiled checks
    /// where OpenCRG contradicts itself (see [Self::set_compiled_quirks]).
    /// None for a file the reader or crgCheck refuses, an include, a road
    /// given by x and y channels, fewer than two records, more than
    /// [MAX_CRG_NODES] records or [MAX_CRG_VALUES] values, a file over
    /// [MAX_CRG_BYTES] or a data line past [MAX_CRG_HEADER].
    pub fn parse_with(bytes: &[u8], compiled_quirks: bool) -> Option<Self> {
        let set = loader::read(bytes, compiled_quirks)?;
        Some(Self {
            u: set.u,
            v: set.v,
            x: set.x,
            y: set.y,
            phi: set.phi,
            bank: set.bank,
            ref_z: set.ref_z,
            v_data: set.v_data,
            z: set.z,
            x_data: set.x_data,
            y_data: set.y_data,
            phi_data: set.phi_data,
            bank_data: set.bank_data,
            ref_z_data: set.ref_z_data,
            def_mask: set.def_mask,
            util: set.util,
            vtable: set.vtable,
            options: set.options,
            history: RefCell::new(History::default()),
            compiled_quirks,
        })
    }

    /// With `on`, [Self::xy_to_uv] takes its closed-track branch as
    /// compiled: crgEvalxy2uv.c:386 passes `dCrgRefLineCloseTrack` (1) as the
    /// option identifier, which is `border_mode_u`, so the branch is taken
    /// for a closed road with `border_mode_u = 1` instead of
    /// `refline_continuation = 1`.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Forget the search history of [Self::xy_to_uv], as a new contact point.
    pub fn reset_history(&self) {
        if let Ok(mut h) = self.history.try_borrow_mut() {
            *h = History::default();
        }
    }

    /// u range (crgDataSetGetURange; CRGTerrain m_ubeg, m_uend), metres.
    pub fn u_range(&self) -> [f64; 2] {
        [self.u.first, self.u.last]
    }

    /// v range of the long sections (crgDataSetGetVRange; m_vbeg, m_vend),
    /// metres.
    pub fn v_range(&self) -> [f64; 2] {
        [self.v_data[0], self.v_data[self.v_data.len() - 1]]
    }

    /// u and v increments (crgDataSetGetIncrements): the v increment is the
    /// header's, or the spacing of evenly spaced positioned sections, else
    /// 0.01.
    pub fn increments(&self) -> [f64; 2] {
        [self.u.inc, self.v.inc]
    }

    /// The closed-track utility data (crgDataSetGetUtilityDataClosedTrack):
    /// the flag and the u range of the closed line. The range is that of a
    /// road that does not close too, (0, 0): the function tests its pointer
    /// argument instead of the flag (crgMgr.c:397).
    pub fn closed_track(&self) -> (bool, f64, f64) {
        (self.util.closed, self.util.close_min, self.util.close_max)
    }

    /// True for a closed track (crgCalcUtilityData).
    pub fn is_closed(&self) -> bool {
        self.util.closed
    }

    /// crgEvalu2uvalid: u wrapped into the closed range of a closed track
    /// with `refline_continuation = 1`.
    fn u_valid(&self, u: f64) -> f64 {
        let ut = &self.util;
        if !ut.closed {
            return u;
        }
        if (u < ut.close_min || u > ut.close_max)
            && self.options.has_int(OPT_REF_LINE_CONTINUE, CLOSE_TRACK)
        {
            let w = (u - ut.close_min) % (ut.close_max - ut.close_min);
            return if w > 0.0 {
                w + ut.close_min
            } else {
                w + ut.close_max
            };
        }
        u
    }

    // Segment index and fraction of u along the nodes, as crgEvaluv2xy.
    fn segment(&self, u: f64) -> (usize, f64) {
        let n = self.x_data.len();
        let frac = (u - self.u.first) / self.u.inc;
        let index = if frac < 0.0 {
            0
        } else {
            index_of(frac).min(n - 2)
        };
        (index, frac - index as f64)
    }

    /// Plane position of (u, v) (crgEvaluv2xy, crgEvaluv2xy.c:55): between
    /// nodes the line between the offsets along the mean normals of the two
    /// nodes; before the start and past the end along the start and end
    /// headings.
    pub fn uv_to_xy(&self, u: f64, v: f64) -> [f64; 2] {
        let u = self.u_valid(u);
        let (index, frac) = self.segment(u);
        let ut = &self.util;
        if frac < 0.0 {
            let du = frac * self.u.inc;
            return [
                self.x.first + du * ut.phi_first_cos - v * ut.phi_first_sin,
                self.y.first + du * ut.phi_first_sin + v * ut.phi_first_cos,
            ];
        }
        if frac > 1.0 {
            let du = (frac - 1.0) * self.u.inc;
            return [
                self.x.last + du * ut.phi_last_cos - v * ut.phi_last_sin,
                self.y.last + du * ut.phi_last_sin + v * ut.phi_last_cos,
            ];
        }
        let (x, y) = (&self.x_data, &self.y_data);
        let n = x.len();
        let p1 = [x[index], y[index]];
        let p2 = [x[index + 1], y[index + 1]];
        let n12 = normalize([-(p2[1] - p1[1]), p2[0] - p1[0]]);
        let mut n1 = n12;
        if index > 0 {
            let p0 = [x[index - 1], y[index - 1]];
            n1 = normalize([-(p2[1] - p0[1]), p2[0] - p0[0]]);
        }
        let dot = n1[0] * n12[0] + n1[1] * n12[1];
        if dot.abs() > 1.0e-10 {
            n1 = [n1[0] / dot, n1[1] / dot];
        }
        let a = [p1[0] + v * n1[0], p1[1] + v * n1[1]];
        let mut n2 = n12;
        if index < n - 2 {
            let p3 = [x[index + 2], y[index + 2]];
            n2 = normalize([-(p3[1] - p1[1]), p3[0] - p1[0]]);
        }
        let dot = n2[0] * n12[0] + n2[1] * n12[1];
        if dot.abs() > 1.0e-10 {
            n2 = [n2[0] / dot, n2[1] / dot];
        }
        let b = [p2[0] + v * n2[0], p2[1] + v * n2[1]];
        [a[0] + frac * (b[0] - a[0]), a[1] + frac * (b[1] - a[1])]
    }

    /// Heading and curvature at (u, v) (crgEvaluv2pk, crgEvalpk.c:66): the
    /// heading of the segment that ends at the next node and the curvature
    /// of the three nodes half a metre apart, seen at v; the start (end)
    /// heading and no curvature within half a metre of the start (end).
    pub fn uv_to_pk(&self, u: f64, v: f64) -> [f64; 2] {
        let u = if self.util.closed { self.u_valid(u) } else { u };
        let n = self.u.size;
        let frac = (u - self.u.first) / self.u.inc;
        let index = if frac < 0.0 {
            0
        } else {
            index_of(frac).min(n - 2)
        };
        let nu = index_of(0.5 / self.u.inc).max(1);
        if nu > index {
            return [self.phi.first, 0.0];
        }
        if index.saturating_add(nu) >= self.phi_data.len() {
            return [self.phi.last, 0.0];
        }
        let hd = 1.0 / (self.u.inc * nu as f64).powi(3);
        let (x, y) = (&self.x_data, &self.y_data);
        let dx0 = x[index] - x[index - nu];
        let dx1 = x[index + nu] - x[index];
        let dy0 = y[index] - y[index - nu];
        let dy1 = y[index + nu] - y[index];
        let mut curv = (dx0 * dy1 - dy0 * dx1) * hd;
        if self.options.has_int(OPT_CURV_MODE, CURV_LATERAL) && curv.abs() > 1.0e-10 {
            let radius = 1.0 / curv - v;
            curv = if radius.abs() < 1.0e-6 {
                1.0e6
            } else {
                1.0 / radius
            };
        }
        [self.phi_data[index + 1], curv]
    }

    /// Heading of the reference line at u (the phi of crgEvaluv2pk at v = 0),
    /// radians.
    pub fn heading(&self, u: f64) -> f64 {
        self.uv_to_pk(u, 0.0)[0]
    }

    fn z_at(&self, section: usize, index: usize) -> f64 {
        let n = self.u.size;
        self.z
            .get(section * n + index)
            .map_or(f64::NAN, |&z| f64::from(z))
    }

    /// Height of (u, v) (crgDataEvaluv2z, crgEvalz.c:64): the grid
    /// interpolated bilinearly plus the reference line elevation and the
    /// banking, with the border modes, offsets and smoothing zones of the
    /// options (by default the border values are kept beyond both ranges).
    /// None where a border mode refuses (`border_mode = 0`).
    pub fn uv_to_z(&self, u: f64, v: f64) -> Option<f64> {
        let o = &self.options;
        let mut u = if self.util.closed { self.u_valid(u) } else { u };
        let mut v = v;
        let nu = self.u.size;
        let nv = self.v_data.len();
        let (mut index_u, mut index_v) = (0usize, 0usize);
        let mut calc_index = true;
        let (mut in_core_u, mut in_core_v) = (true, true);
        let (mut calc_value, mut calc_bank) = (true, true);
        let mut smooth_base_mode = 0;
        let mut calc_smooth = false;
        let mut frac_v;
        let mut offset = 0.0;
        let mut smooth_scale = 1.0;
        let mut smooth_base = 0.0;
        let mut border_u = BORDER_NONE;
        let mut border_v = BORDER_EX_KEEP;
        let mut frac_u = (u - self.u.first) / self.u.inc;
        if u < self.u.first || u > self.u.last {
            in_core_u = false;
            if o.is_set(OPT_BORDER_MODE_U) {
                border_u = o.int(OPT_BORDER_MODE_U);
            }
            match border_u {
                BORDER_NONE => return None,
                BORDER_EX_KEEP => {
                    if frac_u < 0.0 {
                        frac_u = 0.0;
                        calc_index = false;
                        smooth_base_mode = 1;
                    } else {
                        smooth_base_mode = 2;
                    }
                }
                BORDER_EX_ZERO => {
                    calc_value = false;
                    calc_bank = false;
                    smooth_base_mode = if frac_u < 0.0 { 1 } else { 2 };
                }
                BORDER_REPEAT => {
                    let max_frac = (self.u.last - self.u.first) / self.u.inc;
                    frac_u = ((u - self.u.first) / self.u.inc) % max_frac;
                    if frac_u < 0.0 {
                        frac_u += max_frac;
                    }
                    in_core_u = true;
                    u = self.u.first + frac_u * self.u.inc;
                }
                BORDER_REFLECT => {
                    let size = self.u.last - self.u.first;
                    let max_frac = size / self.u.inc;
                    let rep = ((u - self.u.first) / size) as i32;
                    let revert = rep.unsigned_abs() % 2 == 1;
                    frac_u = frac_u.abs();
                    frac_u -= f64::from(rep.unsigned_abs()) * max_frac;
                    if revert {
                        frac_u = max_frac - frac_u;
                    }
                    in_core_u = true;
                    u = self.u.first + frac_u * self.u.inc;
                }
                _ => {}
            }
            offset += if o.is_set(OPT_BORDER_OFFSET_U) {
                o.double(OPT_BORDER_OFFSET_U)
            } else {
                0.0
            };
        }
        if calc_index {
            if frac_u < 0.0 {
                frac_u = 0.0;
            }
            index_u = index_of(frac_u);
            if index_u >= nu - 1 {
                index_u = nu - 2;
                frac_u = 1.0;
            } else {
                frac_u -= index_u as f64;
            }
        }
        calc_index = true;
        if self.def_mask & loader::DEF_V_INDEX != 0 {
            frac_v = (v - self.v.first) / self.v.inc;
            if v < self.v.first || v > self.v.last {
                in_core_v = false;
                if o.is_set(OPT_BORDER_MODE_V) {
                    border_v = o.int(OPT_BORDER_MODE_V);
                }
                match border_v {
                    BORDER_NONE => return None,
                    BORDER_EX_KEEP => {
                        if frac_v < 0.0 {
                            frac_v = 0.0;
                            calc_index = false;
                        }
                    }
                    BORDER_EX_ZERO => calc_value = false,
                    BORDER_REPEAT => {
                        let max_frac = (self.v.last - self.v.first) / self.v.inc;
                        frac_v = ((v - self.v.first) / self.v.inc) % max_frac;
                        if frac_v < 0.0 {
                            frac_v += max_frac;
                        }
                        in_core_v = true;
                        v = self.v.first + frac_v * self.v.inc;
                    }
                    BORDER_REFLECT => {
                        let size = self.v.last - self.v.first;
                        let max_frac = size / self.v.inc;
                        let rep = ((v - self.v.first) / size) as i32;
                        let revert = rep.unsigned_abs() % 2 == 1;
                        frac_v = frac_v.abs();
                        frac_v -= f64::from(rep.unsigned_abs()) * max_frac;
                        if revert {
                            frac_v = max_frac - frac_v;
                        }
                        in_core_v = true;
                        v = self.v.first + frac_v * self.v.inc;
                    }
                    _ => {}
                }
                offset += if o.is_set(OPT_BORDER_OFFSET_V) {
                    o.double(OPT_BORDER_OFFSET_V)
                } else {
                    0.0
                };
            }
            if calc_index {
                if frac_v < 0.0 {
                    frac_v = 0.0;
                }
                index_v = index_of(frac_v);
                if index_v >= nv - 1 {
                    index_v = nv - 2;
                    frac_v = 1.0;
                } else {
                    frac_v -= index_v as f64;
                }
            }
        } else {
            let mut index0 = nv - 1;
            let mut pos = v;
            if pos < self.v.first || pos > self.v.last {
                in_core_v = false;
                border_v = BORDER_EX_KEEP;
                if (pos - self.v.first).abs() < MAX_BORDER_ERROR {
                    pos = self.v.first;
                } else if (pos - self.v.last).abs() < MAX_BORDER_ERROR {
                    pos = self.v.last;
                } else {
                    if o.is_set(OPT_BORDER_MODE_V) {
                        border_v = o.int(OPT_BORDER_MODE_V);
                    }
                    if border_v == BORDER_NONE {
                        return None;
                    }
                    if border_v == BORDER_EX_ZERO {
                        calc_value = false;
                    }
                }
                let range = self.v.last - self.v.first;
                if border_v == BORDER_REPEAT {
                    if pos > self.v.last {
                        pos = self.v.first + (pos - self.v.last) % range;
                    } else if pos < self.v.first {
                        pos = self.v.last + (pos - self.v.first) % range;
                    }
                    in_core_v = true;
                    if (pos - self.v.first).abs() < MAX_BORDER_ERROR {
                        pos = self.v.first;
                    } else if (pos - self.v.last).abs() < MAX_BORDER_ERROR {
                        pos = self.v.last;
                    }
                } else if border_v == BORDER_REFLECT {
                    if pos > self.v.last {
                        let remainder = (pos - self.v.last) % range;
                        let rep = ((pos - self.v.last) / range) as i32;
                        if rep.unsigned_abs().is_multiple_of(2) {
                            pos = self.v.last - remainder;
                        } else {
                            pos = self.v.first + remainder;
                        }
                    } else if pos < self.v.first {
                        let remainder = (pos - self.v.first) % range;
                        let rep = ((pos - self.v.first) / range) as i32;
                        if rep.unsigned_abs() % 2 == 1 {
                            pos = self.v.last + remainder;
                        } else {
                            pos = self.v.first - remainder;
                        }
                    }
                    in_core_v = true;
                }
                offset += if o.is_set(OPT_BORDER_OFFSET_V) {
                    o.double(OPT_BORDER_OFFSET_V)
                } else {
                    0.0
                };
            }
            let t = &self.vtable;
            if t.valid && t.refs.len() == VTABLE_SIZE {
                let size = VTABLE_SIZE;
                let mut look = 0usize;
                if pos > t.min {
                    look = index_of((pos - t.min) / t.range * (size - 1) as f64);
                }
                look = look.min(size - 1);
                let mut ctr = t.refs[look];
                if self.v_data.get(ctr).is_some_and(|&d| d <= pos) {
                    ctr += 1;
                }
                ctr = ctr.min(size - 1);
                if look > 0 {
                    index_v = t.refs[look - 1];
                    if index_v >= ctr && index_v > 0 {
                        index_v -= 1;
                    }
                }
                if look < size - 1 {
                    index0 = t.refs[look + 1];
                    if index0 <= ctr && index0 < nv - 1 {
                        index0 += 1;
                    }
                }
            }
            loop {
                let ctr = (index0 + index_v) / 2;
                if ctr <= index_v {
                    break;
                }
                if pos < self.v_data.get(ctr).copied().unwrap_or(f64::NAN) {
                    index0 = ctr;
                } else {
                    index_v = ctr;
                }
            }
            index_v = index_v.min(nv - 2);
            frac_v =
                (pos - self.v_data[index_v]) / (self.v_data[index_v + 1] - self.v_data[index_v]);
            // NaN stays NaN, as in the C comparisons.
            frac_v = frac_v.clamp(0.0, 1.0);
        }
        let mut z = 0.0;
        if calc_value {
            let z00 = self.z_at(index_v, index_u);
            let z10 = self.z_at(index_v, index_u + 1) - z00;
            let mut z01 = self.z_at(index_v + 1, index_u);
            let z11 = self.z_at(index_v + 1, index_u + 1) - (z10 + z01);
            z01 -= z00;
            z = (z11 * frac_v + z10) * frac_u + z01 * frac_v + z00;
            // The channel mean is zero.
            z += 0.0;
        }
        if o.is_set(OPT_SMOOTH_U_BEGIN) || o.is_set(OPT_SMOOTH_U_END) {
            if in_core_u || smooth_base_mode != 0 {
                if o.is_set(OPT_SMOOTH_U_BEGIN) {
                    let zone = o.double(OPT_SMOOTH_U_BEGIN);
                    if u - self.u.first <= zone {
                        smooth_scale = if u < self.u.first {
                            0.0
                        } else {
                            (u - self.u.first) / zone
                        };
                        smooth_base_mode = 1;
                        calc_smooth = true;
                    }
                }
                if o.is_set(OPT_SMOOTH_U_END) {
                    let zone = o.double(OPT_SMOOTH_U_END);
                    if self.u.last - u <= zone {
                        smooth_scale = if u > self.u.last {
                            0.0
                        } else {
                            (self.u.last - u) / zone
                        };
                        smooth_base_mode = 2;
                        calc_smooth = true;
                    }
                }
            }
            if smooth_base_mode == 1 {
                smooth_base += if self.ref_z.valid {
                    self.ref_z_data[0]
                } else {
                    self.ref_z.first
                };
            } else if smooth_base_mode == 2 {
                smooth_base += if self.ref_z.valid {
                    self.ref_z_data[self.ref_z_data.len() - 1]
                } else {
                    self.ref_z.last
                };
            }
        }
        frac_u = frac_u.clamp(0.0, 1.0);
        let lerp = |d: &[f64]| match (d.get(index_u), d.get(index_u + 1)) {
            (Some(&a), Some(&b)) => a + frac_u * (b - a),
            _ => f64::NAN,
        };
        if self.ref_z.valid {
            z += lerp(&self.ref_z_data);
        } else {
            z += self.ref_z.first;
        }
        if self.util.has_bank && calc_bank {
            let bank = if self.bank.valid {
                lerp(&self.bank_data)
            } else {
                self.bank.first
            };
            if v < self.v.first {
                v = self.v.first;
            } else if v > self.v.last {
                v = self.v.last;
            }
            z += bank * v;
        }
        if !in_core_u {
            if border_u == BORDER_EX_ZERO {
                z = offset;
            } else if border_u == BORDER_EX_KEEP {
                z += offset;
            }
        } else if !in_core_v {
            if border_v == BORDER_EX_ZERO {
                z = offset;
            } else if border_v == BORDER_EX_KEEP {
                z += offset;
            }
        }
        if calc_smooth {
            z = smooth_base + (z - smooth_base) * smooth_scale;
        }
        Some(z)
    }

    /// The (u, v) of a plane position (crgEvalxy2uv, crgEvalxy2uv.c:48): a
    /// local search along the nodes from the node of a close earlier query
    /// (the search history of the contact point), else from the nearest of
    /// every tenth node, then the position between the two nodes around it.
    /// Beyond the ends u continues along the end headings; on a closed track
    /// with `refline_continuation = 1`, beyond the closed range it continues
    /// from the other end (see [Self::set_compiled_quirks]). The search
    /// stops after one wrap around a closed track, where OpenCRG loops
    /// forever (crgEvalxy2uv.c:241-255: every node ahead of the point).
    pub fn xy_to_uv(&self, x: f64, y: f64) -> [f64; 2] {
        let mut fallback = History::default();
        let mut guard = self.history.try_borrow_mut();
        let h: &mut History = match guard.as_deref_mut() {
            Ok(h) => h,
            Err(_) => &mut fallback,
        };
        let (xd, yd) = (&self.x_data, &self.y_data);
        let n = xd.len();
        let closed = self.util.closed;
        let mut index_min = 0usize;
        let mut use_hist = false;
        let mut dist2_min = 0.0;
        for e in &h.entries[..h.used] {
            let (dx, dy) = (x - e.x, y - e.y);
            let d2 = dx * dx + dy * dy;
            if d2 < HISTORY_CLOSE {
                use_hist = true;
                index_min = e.index;
                break;
            } else if d2 < HISTORY_FAR && (!use_hist || d2 < dist2_min) {
                index_min = e.index;
                use_hist = true;
                break;
            }
        }
        if !use_hist {
            let mut i = 0;
            while i < n {
                let (dx, dy) = (x - xd[i], y - yd[i]);
                let d2 = dx * dx + dy * dy;
                if d2 < dist2_min || i == 0 {
                    index_min = i;
                    dist2_min = d2;
                }
                // `i < size - 10` in size_t: always true below 10 nodes, so
                // only node 0 is looked at there (crgEvalxy2uv.c:174).
                if i < n.wrapping_sub(10) {
                    i += 10;
                } else if i < n - 1 {
                    i = n - 1;
                } else {
                    break;
                }
            }
        }
        index_min = index_min.clamp(1, n - 1);
        let mut t_dprod = 0.0;
        let mut wrapped = false;
        loop {
            let p1 = (index_min + 1).min(n - 1);
            let dprod = (x - xd[index_min]) * (xd[p1] - xd[index_min - 1])
                + (y - yd[index_min]) * (yd[p1] - yd[index_min - 1]);
            if dprod > 0.0 {
                if index_min < n - 1 {
                    index_min += 1;
                } else if closed {
                    t_dprod = (x - xd[0]) * (xd[1] - xd[0]) + (y - yd[0]) * (yd[1] - yd[0]);
                    if t_dprod <= 0.0 || wrapped {
                        break;
                    }
                    wrapped = true;
                    index_min = 1;
                } else {
                    break;
                }
            } else {
                break;
            }
        }
        let (mut x0, mut x1, mut x2, mut y0, mut y1, mut y2);
        let (mut xxx1, mut x2x0, mut yyy1, mut y2y0, mut dprod);
        loop {
            let m2 = index_min.saturating_sub(2);
            x0 = xd[m2];
            x1 = xd[index_min - 1];
            x2 = xd[index_min];
            y0 = yd[m2];
            y1 = yd[index_min - 1];
            y2 = yd[index_min];
            xxx1 = x - x1;
            x2x0 = x2 - x0;
            yyy1 = y - y1;
            y2y0 = y2 - y0;
            dprod = xxx1 * x2x0 + yyy1 * y2y0;
            if dprod < 0.0 {
                if index_min > 1 {
                    index_min -= 1;
                } else if closed {
                    if t_dprod != 0.0 {
                        break;
                    }
                    let last = n - 1;
                    t_dprod = (x - xd[last]) * (xd[last] - xd[last - 1])
                        + (y - yd[last]) * (yd[last] - yd[last - 1]);
                    if t_dprod >= 0.0 {
                        break;
                    }
                    index_min = last;
                } else {
                    break;
                }
            } else {
                break;
            }
        }
        let x2x1 = x2 - x1;
        let y2y1 = y2 - y1;
        let mut v = (x2x1 * yyy1 - y2y1 * xxx1) / (x2x1 * x2x1 + y2y1 * y2y1).sqrt();
        let p1 = (index_min + 1).min(n - 1);
        let (x3, y3) = (xd[p1], yd[p1]);
        let (x3x1, y3y1) = (x3 - x1, y3 - y1);
        let (x2xx, y2yy) = (x2 - x, y2 - y);
        let ta = dprod / (x2x0 * x2x1 + y2y0 * y2y1);
        let tb = (x3x1 * x2xx + y3y1 * y2yy) / (x3x1 * x2x1 + y3y1 * y2y1);
        let du = ta / (ta + tb) * self.u.inc;
        let mut u = (index_min - 1) as f64 * self.u.inc + du + self.u.first;
        let ut = &self.util;
        let close_branch = if self.compiled_quirks {
            self.options.has_int(CLOSE_TRACK as usize, 1)
        } else {
            self.options.has_int(OPT_REF_LINE_CONTINUE, CLOSE_TRACK)
        };
        let from_first = |u: &mut f64, v: &mut f64| {
            let (dx, dy) = (x - self.x.first, y - self.y.first);
            *u = self.u.first + dx * ut.phi_first_cos + dy * ut.phi_first_sin;
            *v = dy * ut.phi_first_cos - dx * ut.phi_first_sin;
        };
        let from_last = |u: &mut f64, v: &mut f64| {
            let (dx, dy) = (x - self.x.last, y - self.y.last);
            *u = self.u.last + dx * ut.phi_last_cos + dy * ut.phi_last_sin;
            *v = dy * ut.phi_last_cos - dx * ut.phi_last_sin;
        };
        if close_branch && closed {
            if u > ut.close_max {
                from_first(&mut u, &mut v);
            } else if u < ut.close_min {
                from_last(&mut u, &mut v);
            }
        } else if u < self.u.first {
            from_first(&mut u, &mut v);
        } else if u > self.u.last {
            from_last(&mut u, &mut v);
        }
        // History update (crgEvalxy2uv.c:426).
        if h.entries[0].index != p1 {
            h.entries.copy_within(0..HISTORY_SIZE - 1, 1);
            if h.used < HISTORY_SIZE {
                h.used += 1;
            }
        }
        h.entries[0] = HistoryEntry { x, y, index: p1 };
        [u, v]
    }
}

/// ChWorldFrame::FromISO with the default (ISO) world frame: the product
/// with the identity matrix, through which a NaN or infinite component
/// makes every component NaN.
fn from_iso(p: Vec3) -> Vec3 {
    Vec3::new(
        1. * p.x + 0. * p.y + 0. * p.z,
        0. * p.x + 1. * p.y + 0. * p.z,
        0. * p.x + 0. * p.y + 1. * p.z,
    )
}

/// ChWorldFrame::ToISO with the default world frame: the same product.
fn to_iso(p: Vec3) -> Vec3 {
    from_iso(p)
}

/// ChClampValue: NaN stays NaN, and no panic for crossed limits.
fn clamp_value(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// normalizeVector2 (crgEvaluv2xy.c:193).
fn normalize(v: [f64; 2]) -> [f64; 2] {
    let length = (v[0] * v[0] + v[1] * v[1]).sqrt();
    if length < 1.0e-10 {
        v
    } else {
        [v[0] / length, v[1] / length]
    }
}

/// CRGTerrain: a road from an OpenCRG file, with the height, normal and
/// friction queries of ChTerrain and the visual mesh and curves.
#[derive(Clone)]
pub struct CrgTerrain {
    road: CrgRoad,
    functor: Option<super::FrictionFunctor>,
    name: String,
    friction: f32,
    simplified: bool,
    simplify_requested: bool,
    mesh_visualization: bool,
    compiled_quirks: bool,
    verbose: bool,
    post_distance: f64,
    textures: [Option<String>; 3],
}

impl std::fmt::Debug for CrgTerrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CrgTerrain")
            .field("name", &self.name)
            .field("friction", &self.friction)
            .field("functor", &self.functor.is_some())
            .field("simplified", &self.simplified)
            .field("verbose", &self.verbose)
            .field("post_distance", &self.post_distance)
            .finish_non_exhaustive()
    }
}

/// Distance of the C++ GetNormal finite differences, metres.
pub const CRG_NORMAL_DELTA: f64 = 0.05;
/// Spacing of the curve points, metres.
pub const CRG_CURVE_SPACING: f64 = 3.0;

impl CrgTerrain {
    /// CRGTerrain::Initialize from the bytes of a file and its name (used
    /// for the mesh and curve names, as the file stem). `simplified` and
    /// `mesh_visualization` are SimplifyMesh and UseMeshVisualization; the
    /// simplified mesh keeps five long sections (the edges, ±5 cm and the
    /// line) only when both are set. The compiled class fills those sections
    /// only with mesh visualization (CRGTerrain.cpp:160) but uses them
    /// whenever the mesh is simplified (CRGTerrain.cpp:459), so SimplifyMesh
    /// alone gives it a mesh without vertices; here it gives the full mesh
    /// unless [Self::set_compiled_quirks] is on. None for a file
    /// [CrgRoad::parse] refuses.
    pub fn new(
        bytes: &[u8],
        name: &str,
        simplified: bool,
        mesh_visualization: bool,
    ) -> Option<Self> {
        Some(Self::from_road(
            CrgRoad::parse(bytes)?,
            name,
            simplified,
            mesh_visualization,
        ))
    }

    /// [Self::new] on a road already read, for example by
    /// [CrgRoad::parse_with]; the terrain takes the road's compiled quirks.
    pub fn from_road(
        road: CrgRoad,
        name: &str,
        simplified: bool,
        mesh_visualization: bool,
    ) -> Self {
        let compiled_quirks = road.compiled_quirks;
        Self {
            road,
            functor: None,
            name: name.to_string(),
            friction: 0.8,
            simplified: simplified && mesh_visualization,
            simplify_requested: simplified,
            mesh_visualization,
            compiled_quirks,
            verbose: false,
            post_distance: 0.,
            textures: [None, None, None],
        }
    }

    /// With `on`, SimplifyMesh without mesh visualization gives no mesh, as
    /// the compiled class (CRGTerrain.cpp:160 and 459) does, the left and
    /// right boundary curves are swapped (CRGTerrain.cpp:390, 394) and the
    /// road takes the compiled closed-track branch of
    /// [CrgRoad::set_compiled_quirks].
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
        self.road.set_compiled_quirks(on);
    }

    /// EnableVerbose: OpenCRG messages on or off (off, crgMsgSetLevel(None),
    /// for a new terrain). The port prints no messages; the setting is kept.
    pub fn enable_verbose(&mut self, on: bool) {
        self.verbose = on;
    }

    /// The setting of [Self::enable_verbose].
    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// GetGround: the body CRGTerrain creates, a fixed body named "ground"
    /// at the origin with collision disabled (no shape) and unit mass.
    pub fn ground(&self) -> Option<Body> {
        let mut body = Body::new(1.0, Vec3::ZERO).ok()?;
        body.fixed = true;
        body.set_name("ground");
        Some(body)
    }

    /// The setting of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// The decoded road.
    pub fn road(&self) -> &CrgRoad {
        &self.road
    }

    /// SetContactFrictionCoefficient; false (unchanged) unless finite.
    pub fn set_friction(&mut self, friction: f32) -> bool {
        let ok = friction.is_finite();
        if ok {
            self.friction = friction;
        }
        ok
    }

    /// The friction set by [Self::set_friction] (0.8 by default).
    pub fn friction(&self) -> f32 {
        self.friction
    }

    /// ChTerrain::RegisterFrictionFunctor, or None to remove it.
    pub fn register_friction_functor(&mut self, functor: Option<super::FrictionFunctor>) {
        self.functor = functor;
    }

    /// GetCoefficientFriction: the functor's value, else [Self::friction].
    pub fn coefficient_friction(&self, loc: Vec3) -> f32 {
        self.functor.as_ref().map_or(self.friction, |f| f(loc))
    }

    // (u, v) of a world location, clamped to the road.
    fn uv(&self, loc: Vec3) -> [f64; 2] {
        let iso = to_iso(loc);
        let [u, v] = self.road.xy_to_uv(iso.x, iso.y);
        let [u0, u1] = self.road.u_range();
        let [v0, v1] = self.road.v_range();
        [clamp_value(u, u0, u1), clamp_value(v, v0, v1)]
    }

    /// GetHeight: the road height below a location, its (u, v) clamped to
    /// the road; 0 where crgEvaluv2z refuses. Each call moves the search
    /// history of [CrgRoad::xy_to_uv].
    pub fn height(&self, loc: Vec3) -> f64 {
        let [u, v] = self.uv(loc);
        self.road.uv_to_z(u, v).unwrap_or(0.)
    }

    /// GetPoint: the road point of the clamped (u, v); the origin where
    /// crgEvaluv2z refuses.
    pub fn point(&self, loc: Vec3) -> Vec3 {
        let [u, v] = self.uv(loc);
        let [x, y] = self.road.uv_to_xy(u, v);
        match self.road.uv_to_z(u, v) {
            Some(z) => from_iso(Vec3::new(x, y, z)),
            None => Vec3::ZERO,
        }
    }

    /// GetNormal: the normal of the plane through the heights at the
    /// location and [CRG_NORMAL_DELTA] ahead along X and Y; None where it
    /// points down or sideways (the C++ throws). NaN heights give a NaN
    /// normal, as compiled.
    pub fn normal(&self, loc: Vec3) -> Option<Vec3> {
        let d = CRG_NORMAL_DELTA;
        let iso = to_iso(loc);
        let z0 = self.height(loc);
        let zf = self.height(from_iso(iso + Vec3::new(d, 0., 0.)));
        let zl = self.height(from_iso(iso + Vec3::new(0., d, 0.)));
        // pfront - p0 and pleft - p0 as the C++ forms them.
        let p0 = Vec3::new(iso.x, iso.y, z0);
        let r1 = Vec3::new(iso.x + d, iso.y, zf) - p0;
        let r2 = Vec3::new(iso.x, iso.y + d, zl) - p0;
        let n = r1.cross(r2);
        if n.z <= 0. {
            None
        } else {
            // ChVector3::Normalize scales by the reciprocal length.
            let n = from_iso(n);
            let length = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
            Some(if length < f64::MIN_POSITIVE {
                Vec3::X
            } else {
                n * (1. / length)
            })
        }
    }

    /// GetLength.
    pub fn length(&self) -> f64 {
        let [u0, u1] = self.road.u_range();
        u1 - u0
    }

    /// GetWidth.
    pub fn width(&self) -> f64 {
        let [v0, v1] = self.road.v_range();
        v1 - v0
    }

    /// IsPathClosed.
    pub fn is_closed(&self) -> bool {
        self.road.is_closed()
    }

    /// GetStartHeading: the heading at u = 0, radians.
    pub fn start_heading(&self) -> f64 {
        self.road.heading(0.)
    }

    /// GetStartPosition: the road point at (0, 0) (z 0 where crgEvaluv2z
    /// refuses) and the start heading about Z.
    pub fn start_position(&self) -> (Vec3, Quat) {
        let [x, y] = self.road.uv_to_xy(0., 0.);
        (
            Vec3::new(x, y, self.road.uv_to_z(0., 0.).unwrap_or(0.)),
            Quat::from_axis_angle(Vec3::Z, self.start_heading()),
        )
    }

    // Curve points at u steps of about 3 m along v (GenerateCurves). At
    // least two: for a road end under 6 m the compiled class divides by zero
    // (one point) or loops past the end of size_t (none,
    // CRGTerrain.cpp:345-347). None past [MAX_CRG_MESH_VERTICES] points
    // (a huge increment).
    fn curve_points(&self, v: f64, lift: f64) -> Option<Vec<Vec3>> {
        let [u0, u1] = self.road.u_range();
        let np = ((u1 / CRG_CURVE_SPACING) as usize).max(2);
        if np > MAX_CRG_MESH_VERTICES {
            return None;
        }
        let du = (u1 - u0) / (np - 1) as f64;
        let mut points: Vec<Vec3> = (0..np)
            .map(|i| {
                let u = u0 + i as f64 * du;
                let [x, y] = self.road.uv_to_xy(u, v);
                from_iso(Vec3::new(
                    x,
                    y,
                    self.road.uv_to_z(u, v).unwrap_or(0.) + lift,
                ))
            })
            .collect();
        if self.is_closed() {
            points[np - 1] = points[0];
        }
        Some(points)
    }

    /// GetRoadCenterLine: points every ~3 m along the middle of the road,
    /// 0.2 m above it.
    pub fn center_line(&self) -> Option<BezierCurve> {
        let [v0, v1] = self.road.v_range();
        BezierCurve::new(self.curve_points(0.5 * (v0 + v1), 0.2)?, self.is_closed())
    }

    // v of the left (positive v) or right edge; swapped with the compiled
    // quirk.
    fn edge(&self, left: bool) -> f64 {
        let [right_edge, left_edge] = self.road.v_range();
        if left != self.compiled_quirks {
            left_edge
        } else {
            right_edge
        }
    }

    /// GetRoadBoundaryLeft: the left edge (largest v; OpenCRG counts v to
    /// the left). The compiled class takes the start of the v range, the
    /// right edge (CRGTerrain.cpp:390 with m_vbeg the smallest v, :147), so
    /// its left and right curves are swapped; [Self::set_compiled_quirks]
    /// gives that result.
    pub fn boundary_left(&self) -> Option<BezierCurve> {
        BezierCurve::new(self.curve_points(self.edge(true), 0.)?, false)
    }

    /// GetRoadBoundaryRight: the right edge (smallest v), or the left edge
    /// with the compiled quirk (CRGTerrain.cpp:394).
    pub fn boundary_right(&self) -> Option<BezierCurve> {
        BezierCurve::new(self.curve_points(self.edge(false), 0.)?, false)
    }

    /// The points of the centre line (0), left (1) and right (2) boundary
    /// curves before the Bezier fit, which refuses NaN points (the compiled
    /// curves keep them). None for another kind and past
    /// [MAX_CRG_MESH_VERTICES] points.
    pub fn curve_input(&self, kind: usize) -> Option<Vec<Vec3>> {
        match kind {
            0 => {
                let [v0, v1] = self.road.v_range();
                self.curve_points(0.5 * (v0 + v1), 0.2)
            }
            1 => self.curve_points(self.edge(true), 0.),
            2 => self.curve_points(self.edge(false), 0.),
            _ => None,
        }
    }

    /// The vertices of GenerateMesh, row after row of u, with their UV over
    /// [0, 1]² and the vertices per row: a vertex at every u node and every
    /// v increment of crgDataSetGetIncrements (or at the five offsets of the
    /// simplified mesh); a closed road repeats its first row last. Heights
    /// may be NaN where the grid misses values. None past
    /// [MAX_CRG_MESH_VERTICES] vertices, where crgEvaluv2z refuses a vertex
    /// (the compiled Initialize throws) and for the compiled quirk of
    /// [Self::new] (no vertices).
    pub fn mesh_vertices(&self) -> Option<(Vec<Vec3>, Vec<[f64; 2]>, usize)> {
        if self.compiled_quirks && self.simplify_requested && !self.mesh_visualization {
            return None;
        }
        let [u0, u1] = self.road.u_range();
        let [v0, v1] = self.road.v_range();
        let [du, dv] = self.road.increments();
        let nu = (((u1 - u0) / du) as usize).checked_add(1)?;
        let vs: Vec<f64> = if self.simplified {
            vec![v0, -0.05, 0., 0.05, v1]
        } else {
            let nv = if dv > 0. {
                (((v1 - v0) / dv) as usize).checked_add(1)?
            } else {
                1
            };
            if nv > MAX_CRG_MESH_VERTICES {
                return None;
            }
            (0..nv).map(|j| v0 + dv * j as f64).collect()
        };
        let nv = vs.len();
        if nu < 2 || nv < 2 || nu.checked_mul(nv)? > MAX_CRG_MESH_VERTICES {
            return None;
        }
        let mut vertices = Vec::with_capacity(nu * nv);
        let mut uv = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let row = if i == nu - 1 && self.is_closed() {
                0
            } else {
                i
            };
            let u = u0 + du * row as f64;
            for &v in &vs {
                let [x, y] = self.road.uv_to_xy(u, v);
                vertices.push(from_iso(Vec3::new(x, y, self.road.uv_to_z(u, v)?)));
                uv.push([(u - u0) / (u1 - u0), (v - v0) / (v1 - v0)]);
            }
        }
        Some((vertices, uv, nv))
    }

    /// GetMesh (GenerateMesh): [Self::mesh_vertices] with two triangles per
    /// cell. None where [Self::mesh_vertices] is, and where a vertex is NaN
    /// or a triangle degenerate (the compiled mesh keeps them).
    pub fn mesh(&self) -> Option<ConnectedAsset> {
        let (vertices, uv, nv) = self.mesh_vertices()?;
        let nu = vertices.len() / nv;
        let mut faces = Vec::with_capacity(2 * (nu - 1) * (nv - 1));
        for i in 0..nu - 1 {
            for j in 0..nv - 1 {
                let a = i * nv + j;
                faces.push([a, a + nv, a + 1]);
                faces.push([a + 1, a + nv, a + 1 + nv]);
            }
        }
        let mut asset = ConnectedAsset::new(TriangleMesh::new(vertices, faces).ok()?);
        asset.filename = format!("{}_mesh", self.name);
        asset.uv = uv;
        Some(asset)
    }

    /// SetRoadsidePostDistance, clamped to [0, 100] m as the C++ does.
    pub fn set_post_distance(&mut self, distance: f64) -> bool {
        if distance.is_nan() {
            return false;
        }
        self.post_distance = distance.clamp(0., 100.);
        true
    }

    /// Roadside post positions (SetRoadsidePosts): with a distance of at
    /// least 10 m, a left and right post 0.1 m outside the road every
    /// distance from u = 0, their centres 0.5 m above the road.
    pub fn posts(&self) -> Vec<[Vec3; 2]> {
        if self.post_distance < 10. {
            return Vec::new();
        }
        let n = (self.length() / self.post_distance) as usize;
        // A huge increment: no posts rather than an unbounded list.
        if n > MAX_CRG_MESH_VERTICES {
            return Vec::new();
        }
        let (vl, vr) = (self.width() / 2. + 0.1, -self.width() / 2. - 0.1);
        (0..n)
            .map(|i| {
                let u = self.post_distance * i as f64;
                [vl, vr].map(|v| {
                    let [x, y] = self.road.uv_to_xy(u, v);
                    Vec3::new(x, y, self.road.uv_to_z(u, v).unwrap_or(0.) + 0.5)
                })
            })
            .collect()
    }

    /// SetRoadDiffuseTextureFile, SetRoadNormalTextureFile and
    /// SetRoadRoughnessTextureFile (kind 0, 1, 2); false for an empty name
    /// or another kind.
    pub fn set_texture(&mut self, kind: usize, file: &str) -> bool {
        match self.textures.get_mut(kind) {
            Some(slot) if !file.is_empty() => {
                *slot = Some(file.to_string());
                true
            }
            _ => false,
        }
    }

    /// The three texture files.
    pub fn textures(&self) -> &[Option<String>; 3] {
        &self.textures
    }

    /// UseMeshVisualization and SimplifyMesh as given to [Self::new].
    pub fn visualization(&self) -> [bool; 2] {
        [self.mesh_visualization, self.simplified]
    }

    /// ExportMeshPovray: `<name>_mesh.inc` in white.
    pub fn export_mesh_povray(&self) -> Option<(String, String)> {
        let mesh = self.mesh()?;
        let pov = crate::chrono_io::utils::PovMesh {
            vertices: mesh.mesh.vertices(),
            normals: &[],
            faces: mesh.mesh.faces(),
        };
        let text = crate::chrono_io::utils::write_mesh_povray(
            &pov,
            &mesh.filename,
            crate::color::Color::WHITE,
            Vec3::ZERO,
            Quat::IDENTITY,
            false,
        )?;
        Some((format!("{}.inc", mesh.filename), text))
    }

    /// ExportCurvesPovray: the two boundary curves, radius 0.04 m, as
    /// `<name>_left.inc` and `<name>_right.inc`; nothing with mesh
    /// visualization, as the C++ does.
    pub fn export_curves_povray(&self) -> Option<Vec<(String, String)>> {
        if self.mesh_visualization {
            return Some(Vec::new());
        }
        let color = crate::color::Color::new(0.5, 0.8, 0.);
        let mut files = Vec::new();
        for (curve, side) in [
            (self.boundary_left()?, "left"),
            (self.boundary_right()?, "right"),
        ] {
            let name = format!("{}_{side}", self.name);
            files.push((
                format!("{name}.inc"),
                crate::chrono_io::utils::write_curve_povray(&curve, &name, 0.04, color)?,
            ));
        }
        Some(files)
    }

    /// ExportMeshWavefront: the mesh as `<name>_mesh.obj` text.
    pub fn export_mesh_wavefront(&self) -> Option<(String, String)> {
        let mesh = self.mesh()?;
        let name = format!("{}.obj", mesh.filename);
        Some((name, ConnectedAsset::write_wavefront(&[mesh])?))
    }
}
