//! Typed reader for ChSparseMatrixEigenExtensions. Read each array directly
//! rather than building a generic object tree per complex coefficient.
use super::{Input, Mode};

pub(crate) const MAX_DIM: usize = 250_000;
pub(crate) const MAX_ENTRIES: usize = 100_000;
pub(crate) const MAX_BYTES: usize = 16 * 1024 * 1024;

pub(crate) struct Fields {
    pub rows: usize,
    pub cols: usize,
    pub reserve: Vec<usize>,
    pub row_indices: Vec<usize>,
    pub col_indices: Vec<usize>,
    pub values: Vec<[f64; 2]>,
}

impl Input<'_> {
    fn sparse_key(&mut self) -> Option<String> {
        self.space();
        let key = self.string()?;
        self.space();
        self.take(':')?;
        self.space();
        Some(key)
    }

    fn sparse_index(&mut self) -> Option<usize> {
        // Index fields must be integer tokens as expected by RapidJSON.
        let start = self.rest;
        if self.take('0').is_none() {
            self.digits()?;
        }
        start[..start.len() - self.rest.len()].parse().ok()
    }

    fn sparse_array<T>(
        &mut self,
        limit: usize,
        read: impl Fn(&mut Self) -> Option<T>,
    ) -> Option<Vec<T>> {
        self.take('[')?;
        self.space();
        let mut values = Vec::new();
        if self.take(']').is_some() {
            return Some(values);
        }
        while values.len() < limit {
            values.push(read(self)?);
            self.space();
            if self.take(']').is_some() {
                return Some(values);
            }
            self.take(',')?;
            self.space();
        }
        None
    }

    fn sparse_complex(&mut self) -> Option<[f64; 2]> {
        self.take('{')?;
        let mut re = None;
        let mut im = None;
        for i in 0..2 {
            if i == 1 {
                self.take(',')?;
            }
            match self.sparse_key()?.as_str() {
                "real" => re = Some(self.number()?),
                "imag" => im = Some(self.number()?),
                _ => return None,
            }
            self.space();
        }
        self.take('}')?;
        Some([re?, im?])
    }
}

pub(crate) fn read(text: &str, name: &str, complex: bool) -> Option<Fields> {
    if text.len() > MAX_BYTES || name.is_empty() || name.len() > 256 {
        return None;
    }
    let mut p = Input {
        rest: text,
        mode: Mode::Archive,
    };
    p.space();
    p.take('{')?;
    if p.sparse_key()? != name {
        return None;
    }
    p.take('{')?;
    let (mut rows, mut cols, mut reserve) = (None, None, None);
    let (mut row_indices, mut col_indices, mut values) = (None, None, None);
    // Exactly six fields in any order. A repeated key leaves one absent.
    for i in 0..6 {
        if i > 0 {
            p.take(',')?;
        }
        match p.sparse_key()?.as_str() {
            "rows" => rows = Some(p.sparse_index()?),
            "cols" => cols = Some(p.sparse_index()?),
            "reserve_sizes" => reserve = Some(p.sparse_array(MAX_DIM, Input::sparse_index)?),
            "rowIndex" => row_indices = Some(p.sparse_array(MAX_ENTRIES, Input::sparse_index)?),
            "colIndex" => col_indices = Some(p.sparse_array(MAX_ENTRIES, Input::sparse_index)?),
            "values" if complex => {
                values = Some(p.sparse_array(MAX_ENTRIES, Input::sparse_complex)?)
            }
            "values" => values = Some(p.sparse_array(MAX_ENTRIES, |p| Some([p.number()?, 0.]))?),
            _ => return None,
        }
        p.space();
    }
    p.take('}')?;
    p.space();
    p.take('}')?;
    p.space();
    if !p.rest.is_empty() {
        return None;
    }
    Some(Fields {
        rows: rows?,
        cols: cols?,
        reserve: reserve?,
        row_indices: row_indices?,
        col_indices: col_indices?,
        values: values?,
    })
}
