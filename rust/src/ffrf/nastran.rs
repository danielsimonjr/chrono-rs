//! Reader of an unconstrained, displacement-only FE model exported by a Nastran-family code: ChFfrfNastranLoader and
//! ChFfrfNastranModel (ChFfrfNastranLoader.h, ChFfrfNastranLoader.cpp; Project Chrono, BSD-3-Clause).
//!
//! The supported profile is that of the C++ reader (tested there with MYSTRAN 16.0.0): a bulk data deck with GRID
//! cards in the basic coordinate system and four-node tetrahedra (CTETRA, PSOLID, MAT1) in small or free field format;
//! an OUTPUT4 file with KGG and MGG in binary, real double precision, non-sparse format; and the F06 file of the same
//! run with the degree-of-freedom table sorted on grid point. The files are passed as bytes with the names that the
//! messages quote: there is no file system in WebAssembly. Units are those of the deck: nothing is converted.
use super::reduction::{ReductionError, Tetrahedron};
use crate::math::Vec3;
use std::collections::BTreeMap;

/// Largest bulk data or F06 file this port reads, in bytes.
pub const MAX_TEXT_BYTES: usize = 8 << 20;
/// Largest OUTPUT4 file this port reads, in bytes.
pub const MAX_OP4_BYTES: usize = 32 << 20;
/// Largest number of nonzero entries this port stores over all matrices of one OUTPUT4 file: the dense translational
/// stiffness and mass of the largest model of the reduction, 2 x 512^2. A sparse map entry takes about 30 bytes, so
/// without this cap a file within [MAX_OP4_BYTES] could hold four million of them and outgrow a WebAssembly instance.
pub const MAX_OP4_ENTRIES: usize = 1 << 19;

fn fail<T>(text: impl Into<String>) -> Result<T, ReductionError> {
    Err(ReductionError(text.into()))
}

/// `ChFfrfNastranModel`: the model of a Nastran-family export, input of
/// [super::reduction::Reduction::build_from_matrices]. Node `i` of the matrices is grid `grid_ids[i]`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NastranModel {
    /// `grid_ids`: external grid IDs in ascending order.
    pub grid_ids: Vec<i32>,
    /// `positions`: grid positions in the basic coordinate system.
    pub positions: Vec<Vec3>,
    /// `M`: the 3N square translational mass as `(row, column, value)` entries in row-major order, row `3 i + k` for
    /// grid `i` and axis `k`.
    pub m: Vec<(usize, usize, f64)>,
    /// `K`: the 3N square translational stiffness, same layout.
    pub k: Vec<(usize, usize, f64)>,
    /// `tetrahedra`: CTETRA in card order, moduli in deck units.
    pub tetrahedra: Vec<Tetrahedron>,
    /// `element_ids`: the external element ID of each tetrahedron.
    pub element_ids: Vec<i32>,
}

impl NastranModel {
    /// `GetNodeIndex`: the node-table index of an external grid ID.
    pub fn get_node_index(&self, grid_id: i32) -> Result<u32, ReductionError> {
        match self.grid_ids.binary_search(&grid_id) {
            Ok(i) => Ok(i as u32),
            Err(_) => fail(format!("Nastran grid {grid_id} is not in the model")),
        }
    }

    /// Rows and columns of `M` and `K` (3N).
    pub fn size(&self) -> usize {
        3 * self.grid_ids.len()
    }
}

/// One named input file.
#[derive(Clone, Copy, Debug)]
pub struct NastranFile<'a> {
    /// The name that messages quote.
    pub name: &'a str,
    /// The contents.
    pub bytes: &'a [u8],
}

fn trim(s: &str) -> &str {
    s.trim_matches([' ', '\r', '\n'])
}

// Free field when the line has commas (std::getline semantics: no empty last field), otherwise eight-character
// small fields; at least ten fields.
fn fields(line: &str) -> Vec<String> {
    let mut fields: Vec<String> = if line.contains(',') {
        let mut parts: Vec<&str> = line.split(',').collect();
        if parts.last() == Some(&"") {
            parts.pop();
        }
        parts.into_iter().map(|f| trim(f).to_owned()).collect()
    } else {
        let bytes = line.as_bytes();
        let mut out = Vec::new();
        let mut i = 0;
        while i < bytes.len() && out.len() < 10 {
            let end = (i + 8).min(bytes.len());
            out.push(trim(&String::from_utf8_lossy(&bytes[i..end])).to_owned());
            i += 8;
        }
        out
    };
    if fields.len() < 10 {
        fields.resize(10, String::new());
    }
    fields
}

// Nastran reals may omit the E of the exponent (1.5-3) or use D.
fn real(text: &str, place: &str) -> Result<f64, ReductionError> {
    let mut s = text.to_ascii_uppercase().replace('D', "E");
    if !s.contains('E') {
        if let Some(sign) = s.get(1..).and_then(|t| t.find(['+', '-'])) {
            s.insert(sign + 1, 'E');
        }
    }
    match s.parse::<f64>() {
        Ok(v) if !s.is_empty() && v.is_finite() && !s.contains(['N', 'I']) => Ok(v),
        _ => fail(format!("Nastran {place} has the unreadable real '{text}'")),
    }
}

// Blank integer fields default to zero, as in Nastran.
fn integer(text: &str, place: &str) -> Result<i32, ReductionError> {
    if text.is_empty() {
        return Ok(0);
    }
    text.parse::<i32>().or_else(|_| {
        fail(format!(
            "Nastran {place} has the unreadable integer '{text}'"
        ))
    })
}

#[derive(Default)]
struct BulkData {
    grids: BTreeMap<i32, Vec3>,
    tetrahedra: Vec<[i32; 6]>,
    properties: BTreeMap<i32, i32>,
    materials: BTreeMap<i32, (f64, f64)>,
}

fn lines(bytes: &[u8]) -> impl Iterator<Item = String> + '_ {
    let mut parts: Vec<&[u8]> = bytes.split(|&b| b == b'\n').collect();
    if parts.last().is_some_and(|l| l.is_empty()) {
        parts.pop();
    }
    parts
        .into_iter()
        .map(|l| String::from_utf8_lossy(l).into_owned())
}

fn read_bulk_data(file: NastranFile) -> Result<BulkData, ReductionError> {
    const SUPPORTED: [&str; 10] = [
        "GRID", "CTETRA", "PSOLID", "MAT1", "PARAM", "EIGRL", "EIGR", "SPC", "SPC1", "SPCADD",
    ];
    let mut data = BulkData::default();
    let mut bulk = false;
    for (index, raw) in lines(file.bytes).enumerate() {
        let number = index + 1;
        let line = &raw[..raw.find('$').unwrap_or(raw.len())];
        if !bulk {
            let text = trim(line).to_ascii_uppercase();
            bulk = text.starts_with("BEGIN") && text.contains("BULK");
            continue;
        }
        if trim(line).is_empty() {
            continue;
        }
        let place = format!("bulk data line {number}");
        if line.contains('\t') {
            return fail(format!("Nastran {place} contains a tab"));
        }
        let head = &line.as_bytes()[..line.len().min(8)];
        if matches!(line.as_bytes()[0], b'+' | b'*' | b',')
            || trim(&String::from_utf8_lossy(head)).is_empty()
        {
            continue;
        }
        let f = fields(line);
        let name = f[0].to_ascii_uppercase();
        if name == "ENDDATA" {
            break;
        }
        if !SUPPORTED.contains(&name.as_str()) {
            return fail(format!(
                "Nastran {place} has the card '{}', outside the supported profile; supported: GRID, CTETRA, PSOLID, MAT1 (rigid elements and MPCs are not part of KGG)",
                f[0]
            ));
        }
        if name == "PARAM" && f[1].eq_ignore_ascii_case("WTMASS") {
            return fail(format!(
                "Nastran {place} sets PARAM WTMASS; give densities in mass units instead"
            ));
        }
        match name.as_str() {
            "CTETRA" => {
                if !f[7].is_empty() || !f[8].is_empty() {
                    return fail(format!("Nastran {place} defines a ten-node CTETRA"));
                }
                let mut t = [0; 6];
                for (k, x) in t.iter_mut().enumerate() {
                    *x = integer(&f[k + 1], &place)?;
                }
                data.tetrahedra.push(t);
            }
            "PSOLID" => {
                let id = integer(&f[1], &place)?;
                data.properties.insert(id, integer(&f[2], &place)?);
            }
            "MAT1" => {
                let (e, g, nu) = (!f[2].is_empty(), !f[3].is_empty(), !f[4].is_empty());
                if u8::from(e) + u8::from(g) + u8::from(nu) < 2 {
                    return fail(format!(
                        "Nastran {place} gives fewer than two of E, G and NU"
                    ));
                }
                let young = if e {
                    real(&f[2], &place)?
                } else {
                    let shear = real(&f[3], &place)?;
                    2. * (1. + real(&f[4], &place)?) * shear
                };
                let poisson = if nu {
                    real(&f[4], &place)?
                } else {
                    young / (2. * real(&f[3], &place)?) - 1.
                };
                let id = integer(&f[1], &place)?;
                data.materials.insert(id, (young, poisson));
            }
            _ => {}
        }
        if name != "GRID" {
            continue;
        }
        let id = integer(&f[1], &place)?;
        if id <= 0
            || integer(&f[2], &place)? != 0
            || integer(&f[6], &place)? != 0
            || integer(&f[8], &place)? != 0
        {
            return fail(format!(
                "Nastran {place} defines a grid with a nonpositive ID, a coordinate system other than basic, or a superelement"
            ));
        }
        // GCC evaluates the constructor arguments from the last to the first.
        let z = real(&f[5], &place)?;
        let y = real(&f[4], &place)?;
        let x = real(&f[3], &place)?;
        if data.grids.insert(id, Vec3::new(x, y, z)).is_some() {
            return fail(format!("Nastran {place} repeats grid {id}"));
        }
    }
    if !bulk || data.grids.is_empty() {
        return fail(format!(
            "Nastran bulk data file {} has no BEGIN BULK section with GRID cards",
            file.name
        ));
    }
    Ok(data)
}

fn i32_at(bytes: &[u8], at: usize) -> i32 {
    i32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

// One Fortran unformatted record, bracketed by 4-byte length markers; None at the end of the file.
fn read_record<'a>(
    bytes: &'a [u8],
    at: &mut usize,
    name: &str,
) -> Result<Option<&'a [u8]>, ReductionError> {
    if *at + 4 > bytes.len() {
        return Ok(None);
    }
    let head = i32_at(bytes, *at);
    *at += 4;
    if !(0..=1 << 30).contains(&head) {
        return fail(format!(
            "OUTPUT4 file {name} has an invalid record marker; export in binary (OUTPUT4 ...//-1/unit), little-endian, 4-byte markers"
        ));
    }
    let size = head as usize;
    if *at + size + 4 > bytes.len() || i32_at(bytes, *at + size) != head {
        return fail(format!(
            "OUTPUT4 file {name} has a truncated or damaged record; export in binary (OUTPUT4 ...//-1/unit), little-endian, 4-byte markers"
        ));
    }
    let body = &bytes[*at..*at + size];
    *at += size + 4;
    Ok(Some(body))
}

struct Matrix {
    rows: usize,
    cols: usize,
    entries: BTreeMap<(usize, usize), f64>,
}

fn read_output4(file: NastranFile) -> Result<BTreeMap<String, Matrix>, ReductionError> {
    let mut matrices = BTreeMap::new();
    let mut at = 0;
    // Nonzero entries stored over all matrices, at most MAX_OP4_ENTRIES.
    let mut stored = 0;
    while let Some(record) = read_record(file.bytes, &mut at, file.name)? {
        if record.len() != 24 {
            return fail(format!(
                "OUTPUT4 file {} has a header record of unexpected size; export in binary, non-sparse format",
                file.name
            ));
        }
        let name = trim(&String::from_utf8_lossy(&record[16..24])).to_owned();
        let (ncol, nrow, kind) = (i32_at(record, 0), i32_at(record, 4), i32_at(record, 12));
        if ncol <= 0 || nrow <= 0 || kind != 2 {
            return fail(format!(
                "OUTPUT4 matrix {name} is sparse-format, empty or not real double precision; export the non-sparse real double format"
            ));
        }
        let mut entries = BTreeMap::new();
        loop {
            let column = match read_record(file.bytes, &mut at, file.name)? {
                Some(r) if r.len() >= 12 => r,
                _ => return fail(format!("OUTPUT4 matrix {name} ends before its last column")),
            };
            let (col, top, words) = (i32_at(column, 0), i32_at(column, 4), i32_at(column, 8));
            if col > ncol {
                break;
            }
            let first = i64::from(top) - 1;
            let count = i64::from(words / 2);
            if col < 1
                || first < 0
                || words < 0
                || words % 2 != 0
                || column.len() as i64 != 12 + 8 * count
                || first + count > i64::from(nrow)
            {
                return fail(format!(
                    "OUTPUT4 matrix {name} column {col} is malformed; export the non-sparse real double format"
                ));
            }
            for i in 0..count as usize {
                let at = 12 + 8 * i;
                let value = f64::from_le_bytes(column[at..at + 8].try_into().unwrap_or_default());
                if !value.is_finite() {
                    return fail(format!(
                        "OUTPUT4 matrix {name} column {col} has a nonfinite entry"
                    ));
                }
                if value != 0. {
                    match entries.entry((first as usize + i, col as usize - 1)) {
                        std::collections::btree_map::Entry::Occupied(mut e) => {
                            *e.get_mut() += value
                        }
                        std::collections::btree_map::Entry::Vacant(e) => {
                            if stored == MAX_OP4_ENTRIES {
                                return fail(format!(
                                    "OUTPUT4 file {} has more than {MAX_OP4_ENTRIES} nonzero entries, above the limit of this port",
                                    file.name
                                ));
                            }
                            stored += 1;
                            e.insert(value);
                        }
                    }
                }
            }
        }
        matrices.insert(
            name,
            Matrix {
                rows: nrow as usize,
                cols: ncol as usize,
                entries,
            },
        );
    }
    Ok(matrices)
}

// `std::istream >> int` on the start of `text`: optional sign and at least one digit, within the int range.
fn stream_int(text: &str) -> Option<i32> {
    let t = text.trim_start();
    let digits = t.strip_prefix(['+', '-']).unwrap_or(t);
    let n = digits.bytes().take_while(u8::is_ascii_digit).count();
    (n > 0).then(|| t[..t.len() - digits.len() + n].parse().ok())?
}

// G-set row (1-based) of components 1 to 6 of each grid, from the F06 table sorted on grid point.
fn read_dof_table(file: NastranFile) -> Result<BTreeMap<i32, [i32; 6]>, ReductionError> {
    let mut lines = lines(file.bytes);
    if !lines.by_ref().any(|l| {
        l.to_ascii_uppercase()
            .contains("DEGREE OF FREEDOM TABLE SORTED ON GRID POINT")
    }) {
        return fail(format!(
            "F06 file {} has no degree-of-freedom table sorted on grid point; add PARAM,PRTDOF,1 to the bulk data",
            file.name
        ));
    }
    let mut table: BTreeMap<i32, [i32; 6]> = BTreeMap::new();
    let mut grid = 0;
    let mut started = false;
    for line in lines {
        let mut tokens = line.split_whitespace();
        let Some(first) = tokens.next() else { continue };
        let dash = first.rfind('-');
        let entry = dash.is_some_and(|d| d + 2 == first.len())
            && first.as_bytes().last().is_some_and(u8::is_ascii_digit)
            && tokens.next().is_some()
            && {
                // The rest of the line after the second token, read as an integer.
                let after_first = &line[line.find(first).unwrap_or(0) + first.len()..];
                let second = after_first.trim_start();
                let rest = &second[second.find(char::is_whitespace).unwrap_or(second.len())..];
                stream_int(rest).is_some()
            };
        if !entry {
            if started {
                break;
            }
            continue;
        }
        started = true;
        let dash = dash.unwrap_or(0);
        let after_first = &line[line.find(first).unwrap_or(0) + first.len()..];
        let second = after_first.trim_start();
        let g = stream_int(&second[second.find(char::is_whitespace).unwrap_or(second.len())..])
            .unwrap_or(0);
        let component = i32::from(first.as_bytes()[first.len() - 1] - b'0');
        if dash > 0 {
            grid = integer(&first[..dash], "F06 degree-of-freedom table")?;
        }
        if grid <= 0 || !(1..=6).contains(&component) {
            return fail(format!(
                "F06 degree-of-freedom table row '{}' is not a grid component; scalar points are not supported",
                trim(&line)
            ));
        }
        let dofs = table.entry(grid).or_insert([0; 6]);
        if dofs[component as usize - 1] != 0 {
            return fail(format!(
                "F06 degree-of-freedom table repeats grid {grid}; print one table (PARAM,PRTDOF,1)"
            ));
        }
        dofs[component as usize - 1] = g;
    }
    Ok(table)
}

/// `ChFfrfNastranLoader`: reader of the supported export profile.
pub struct NastranLoader;

impl NastranLoader {
    /// `Load`: read the bulk data deck, the OUTPUT4 file with KGG and MGG, and the F06 file of the same run. Rotational
    /// grid components must carry no stiffness or mass. A malformed or oversized file is refused with its message.
    pub fn load(
        bdf: NastranFile,
        op4: NastranFile,
        f06: NastranFile,
    ) -> Result<NastranModel, ReductionError> {
        for (file, limit) in [
            (bdf, MAX_TEXT_BYTES),
            (op4, MAX_OP4_BYTES),
            (f06, MAX_TEXT_BYTES),
        ] {
            if file.bytes.len() > limit {
                return fail(format!(
                    "Nastran file {} has {} bytes, above the limit {limit} of this port",
                    file.name,
                    file.bytes.len()
                ));
            }
        }
        let bulk = read_bulk_data(bdf)?;
        let dofs = read_dof_table(f06)?;
        let matrices = read_output4(op4)?;
        let n = bulk.grids.len();
        let ng = 6 * n;
        let (Some(kgg), Some(mgg)) = (matrices.get("KGG"), matrices.get("MGG")) else {
            return fail(format!(
                "OUTPUT4 file {} lacks KGG or MGG; export both (OUTPUT4 KGG,MGG,,,//-1/21)",
                op4.name
            ));
        };
        if dofs.len() != n
            || [kgg.rows, kgg.cols, mgg.rows, mgg.cols]
                .iter()
                .any(|&s| s != ng)
        {
            return fail("Nastran bulk data, F06 table and OUTPUT4 matrices describe different grid sets; export all three from one run of the same deck");
        }
        let mut model = NastranModel::default();
        let mut row = vec![-2_i64; ng];
        let mut source = vec![(0, 0); ng];
        for (i, (&id, &position)) in bulk.grids.iter().enumerate() {
            let found = dofs.get(&id);
            for c in 0..6 {
                let g = found.map_or(0, |d| d[c]);
                if g < 1 || g as usize > ng || row[g as usize - 1] != -2 {
                    return fail(format!(
                        "F06 degree-of-freedom table lacks, repeats or misnumbers grid {id} component {}",
                        c + 1
                    ));
                }
                row[g as usize - 1] = if c < 3 { (3 * i + c) as i64 } else { -1 };
                source[g as usize - 1] = (id, c + 1);
            }
            model.grid_ids.push(id);
            model.positions.push(position);
        }
        let translational = |a: &Matrix,
                             name: &str|
         -> Result<Vec<(usize, usize, f64)>, ReductionError> {
            let scale = a.entries.values().fold(0_f64, |s, v| s.max(v.abs()));
            let mut out = BTreeMap::new();
            for (&(r, c), &v) in &a.entries {
                if row[r] >= 0 && row[c] >= 0 {
                    *out.entry((row[r] as usize, row[c] as usize)).or_insert(0.) += v;
                } else if v.abs() > 1e-12 * scale {
                    let g = source[if row[r] < 0 { r } else { c }];
                    return fail(format!(
                        "{name} has an entry on rotational component {} of grid {}; only displacement-only (solid) elements are supported",
                        g.1, g.0
                    ));
                }
            }
            Ok(out.into_iter().map(|((r, c), v)| (r, c, v)).collect())
        };
        model.k = translational(kgg, "KGG")?;
        model.m = translational(mgg, "MGG")?;
        for t in &bulk.tetrahedra {
            let material = bulk
                .properties
                .get(&t[1])
                .and_then(|m| bulk.materials.get(m));
            let Some(&(young_modulus, poisson_ratio)) = material else {
                return fail(format!("Nastran CTETRA {} has no PSOLID and MAT1", t[0]));
            };
            let mut nodes = [0; 4];
            for (k, node) in nodes.iter_mut().enumerate() {
                *node = model.get_node_index(t[2 + k])?;
            }
            model.tetrahedra.push(Tetrahedron {
                nodes,
                young_modulus,
                poisson_ratio,
            });
            model.element_ids.push(t[0]);
        }
        Ok(model)
    }
}
