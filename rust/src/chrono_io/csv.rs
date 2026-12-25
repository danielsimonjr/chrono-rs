// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChWriterCSV: values separated by a delimiter, with C++ stream number formatting.
//!
//! Each value is followed by the delimiter, including the last value of a row, and
//! [CsvWriter::endl] ends a row without a delimiter, as `std::endl` does in C++.
//! Reals print like `ostream << double` with the stream precision (6 by default).
//! Nonfinite reals, delimiters with control characters and output over 64 MiB are
//! rejected.

use crate::color::Color;
use crate::cxx_text;
use crate::math::{Quat, Vec3};

/// Floating-point notation of the C++ stream: default, `std::fixed` or `std::scientific`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FloatFormat {
    General,
    Fixed,
    Scientific,
}

#[derive(Clone, Debug)]
pub struct CsvWriter {
    delimiter: String,
    precision: usize,
    format: FloatFormat,
    text: String,
}

impl CsvWriter {
    /// Largest text the writer holds, in bytes.
    pub const MAX_BYTES: usize = 64 * 1024 * 1024;

    fn valid_delimiter(delimiter: &str) -> bool {
        !delimiter.is_empty()
            && delimiter.len() <= 16
            && delimiter.chars().all(|c| c == '\t' || !c.is_control())
    }

    /// Start a writer. The delimiter must have 1 to 16 printable characters or spaces.
    pub fn new(delimiter: &str) -> Option<Self> {
        Self::valid_delimiter(delimiter).then(|| Self {
            delimiter: delimiter.to_owned(),
            precision: 6,
            format: FloatFormat::General,
            text: String::new(),
        })
    }

    pub fn delimiter(&self) -> &str {
        &self.delimiter
    }

    /// `SetDelimiter`: the values written after this call end with the new delimiter; the
    /// text already written keeps the old one. None, with the delimiter unchanged, for a
    /// delimiter that [CsvWriter::new] refuses.
    pub fn set_delimiter(&mut self, delimiter: &str) -> Option<()> {
        Self::valid_delimiter(delimiter).then(|| self.delimiter = delimiter.to_owned())
    }

    /// `ostream << std::setprecision(digits)` on the stream. At most 100 digits.
    pub fn set_precision(&mut self, digits: usize) -> Option<()> {
        (digits <= 100).then(|| self.precision = digits)
    }

    pub fn set_format(&mut self, format: FloatFormat) {
        self.format = format;
    }

    fn push(&mut self, token: &str) -> Option<&mut Self> {
        if self.text.len() + token.len() + self.delimiter.len() > Self::MAX_BYTES {
            return None;
        }
        self.text.push_str(token);
        self.text.push_str(&self.delimiter);
        Some(self)
    }

    fn real_text(&self, value: f64) -> Option<String> {
        value.is_finite().then(|| match self.format {
            FloatFormat::General => cxx_text::general(value, self.precision),
            FloatFormat::Fixed => cxx_text::fixed_point(value, self.precision),
            FloatFormat::Scientific => cxx_text::scientific_point(value, self.precision),
        })
    }

    pub fn real(&mut self, value: f64) -> Option<&mut Self> {
        let text = self.real_text(value)?;
        self.push(&text)
    }

    /// A `float`, printed from its double value.
    pub fn real32(&mut self, value: f32) -> Option<&mut Self> {
        self.real(f64::from(value))
    }

    pub fn int(&mut self, value: i64) -> Option<&mut Self> {
        self.push(&value.to_string())
    }

    /// A `bool` prints as 1 or 0.
    pub fn boolean(&mut self, value: bool) -> Option<&mut Self> {
        self.push(if value { "1" } else { "0" })
    }

    /// A string or a preformatted token. It is not quoted or escaped, as in C++.
    pub fn text(&mut self, value: &str) -> Option<&mut Self> {
        self.push(value)
    }

    pub fn vec3(&mut self, v: Vec3) -> Option<&mut Self> {
        self.real(v.x)?.real(v.y)?.real(v.z)
    }

    pub fn quat(&mut self, q: Quat) -> Option<&mut Self> {
        self.real(q.w)?.real(q.x)?.real(q.y)?.real(q.z)
    }

    pub fn color(&mut self, c: Color) -> Option<&mut Self> {
        self.real32(c.r)?.real32(c.g)?.real32(c.b)
    }

    pub fn reals(&mut self, values: &[f64]) -> Option<&mut Self> {
        for &v in values {
            self.real(v)?;
        }
        Some(self)
    }

    /// `std::endl`: a line break with no delimiter.
    pub fn endl(&mut self) -> Option<&mut Self> {
        if self.text.len() >= Self::MAX_BYTES {
            return None;
        }
        self.text.push('\n');
        Some(self)
    }

    /// The rows written so far.
    pub fn as_text(&self) -> &str {
        &self.text
    }

    /// The file content of `WriteToFile(filename, header)`: a nonempty header and its
    /// line break, then the rows.
    pub fn file_text(&self, header: &str) -> String {
        if header.is_empty() {
            self.text.clone()
        } else {
            format!("{header}\n{}", self.text)
        }
    }
}

/// Most rows of a program of [file_from_program].
pub const MAX_PROGRAM_ROWS: usize = 1_000_000;

/// Build a file text from a line program, for hosts that cannot hold a [CsvWriter], such as
/// the Wasm module. The first line is `delimiter`, `precision`, `format` (`g`, `f` or `e`) and the
/// header, separated by tabs. Every other line is a row of tab-separated cells, each with a type
/// prefix: `r` real, `i` integer, `b` boolean (`b0` or `b1`), `s` text and `d` a new delimiter
/// ([CsvWriter::set_delimiter]), which writes nothing. A program of more than
/// [MAX_PROGRAM_ROWS] rows is refused.
pub fn file_from_program(program: &str) -> Option<String> {
    let mut lines = program.lines();
    let head: Vec<&str> = lines.next()?.split('\t').collect();
    let [delimiter, precision, format, header] = head.as_slice() else {
        return None;
    };
    let mut csv = CsvWriter::new(delimiter)?;
    csv.set_precision(precision.parse().ok()?)?;
    csv.set_format(match *format {
        "g" => FloatFormat::General,
        "f" => FloatFormat::Fixed,
        "e" => FloatFormat::Scientific,
        _ => return None,
    });
    for (row, line) in lines.enumerate() {
        if row == MAX_PROGRAM_ROWS {
            return None;
        }
        if !line.is_empty() {
            for cell in line.split('\t') {
                let (kind, value) = cell.split_at_checked(1)?;
                match kind {
                    "r" => csv.real(value.parse().ok()?)?,
                    "i" => csv.int(value.parse().ok()?)?,
                    "b" => csv.boolean(match value {
                        "0" => false,
                        "1" => true,
                        _ => return None,
                    })?,
                    "s" => csv.text(value)?,
                    "d" => {
                        csv.set_delimiter(value)?;
                        &mut csv
                    }
                    // GetDelimiter, written as a text.
                    "q" if value.is_empty() => {
                        let delimiter = csv.delimiter().to_owned();
                        csv.text(&delimiter)?
                    }
                    _ => return None,
                };
            }
        }
        csv.endl()?;
    }
    Some(csv.file_text(header))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn program_matches_the_writer() {
        let text = file_from_program(";\t3\tg\tx;y\nr0.5\ti2\tb1\tsa\n\nr1234567\n").unwrap();
        assert_eq!(text, "x;y\n0.5;2;1;a;\n\n1.23e+06;\n");
        assert!(file_from_program(";\t3\tq\t\n").is_none());
        assert!(file_from_program(";\t3\tg\t\nr1\tx\n").is_none());
        // GetDelimiter follows a change of the delimiter and takes no value.
        let text = file_from_program(";\t3\tg\t\nq\td|\tq\n").unwrap();
        assert_eq!(text, ";;||\n");
        assert!(file_from_program(";\t3\tg\t\nq1\n").is_none());
    }

    #[test]
    fn rows_end_with_a_delimiter_before_the_line_break() {
        let mut csv = CsvWriter::new(",").unwrap();
        csv.int(3)
            .unwrap()
            .boolean(true)
            .unwrap()
            .vec3(Vec3::new(0.5, 1e-5, 1234567.))
            .unwrap();
        csv.endl().unwrap();
        csv.text("\"a b\"").unwrap().endl().unwrap();
        assert_eq!(csv.as_text(), "3,1,0.5,1e-05,1.23457e+06,\n\"a b\",\n");
        assert_eq!(csv.file_text(""), csv.as_text());
        assert_eq!(
            csv.file_text("h"),
            "h\n3,1,0.5,1e-05,1.23457e+06,\n\"a b\",\n"
        );
        csv.set_precision(17).unwrap();
        csv.real(0.1).unwrap();
        assert!(csv.as_text().ends_with("0.10000000000000001,"));
        csv.set_format(FloatFormat::Fixed);
        csv.real(2.5).unwrap();
        csv.set_format(FloatFormat::Scientific);
        csv.set_precision(2).unwrap();
        csv.real(12345.).unwrap();
        assert!(csv.as_text().ends_with("2.50000000000000000,1.23e+04,"));
    }

    #[test]
    fn invalid_input_leaves_the_text_unchanged() {
        let mut csv = CsvWriter::new(" ").unwrap();
        csv.real(1.).unwrap();
        let before = csv.as_text().to_owned();
        assert!(csv.real(f64::NAN).is_none());
        assert!(csv.real(f64::INFINITY).is_none());
        assert!(csv.set_precision(101).is_none());
        assert_eq!(csv.as_text(), before);
        assert!(CsvWriter::new("").is_none());
        assert!(CsvWriter::new("\n").is_none());
        assert!(CsvWriter::new(&"x".repeat(17)).is_none());
    }

    #[test]
    fn programs_above_the_row_limit_are_refused() {
        let head = ",\t6\tg\th\n";
        let rows = |n: usize| format!("{head}{}", "r1\n".repeat(n));
        let largest = file_from_program(&rows(MAX_PROGRAM_ROWS)).unwrap();
        assert_eq!(largest.lines().count(), MAX_PROGRAM_ROWS + 1);
        assert!(file_from_program(&rows(MAX_PROGRAM_ROWS + 1)).is_none());
    }
}
