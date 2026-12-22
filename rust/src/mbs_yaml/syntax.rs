//! Restricted block mappings, block object sequences and flow numeric arrays.
//! Reuse the bounded JSON reader for numbers, typed arrays and duplicate keys.
//! This is deliberately not a general YAML loader: no tags, anchors, aliases,
//! implicit dates, multiline strings, escape sequences or multiple documents.
use crate::vehicle_json::Object;
use std::fmt::Write;

struct Line {
    indent: usize,
    value: String,
}

fn lines(text: &str) -> Option<Vec<Line>> {
    // yaml-cpp reads a leading UTF-8 byte order mark as part of the encoding.
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    if text.len() > 1024 * 1024 {
        return None;
    }
    let mut lines = Vec::<Line>::new();
    let mut nesting = 0;
    for raw in text.lines() {
        let body = match raw.split_once('#') {
            Some((left, _)) if left.is_empty() || left.ends_with(' ') => left,
            Some(_) => return None,
            None => raw,
        };
        if !body.bytes().all(|b| b.is_ascii_graphic() || b == b' ') {
            return None;
        }
        let value = body.trim();
        if value.is_empty() {
            continue;
        }
        let indent = body.len() - body.trim_start().len();
        if nesting > 0 {
            let last = lines.last_mut()?;
            if indent < last.indent || (indent == last.indent && value != "]") {
                return None;
            }
            last.value.push(' ');
            last.value.push_str(value);
        } else {
            if lines.len() >= 32768 {
                return None;
            }
            let (indent, value) = if let Some(item) = value.strip_prefix("- ") {
                lines.push(Line {
                    indent,
                    value: "-".into(),
                });
                let item = item.trim_start();
                (indent + value.len() - item.len(), item)
            } else {
                (indent, value)
            };
            lines.push(Line {
                indent,
                value: value.into(),
            });
        }
        for byte in value.bytes() {
            match byte {
                b'[' => nesting += 1,
                b']' => nesting -= 1,
                _ => continue,
            }
            if !(0..=2).contains(&nesting) {
                return None;
            }
        }
    }
    (nesting == 0).then_some(lines)
}

// Reject underflow before numeric parsing can turn nonzero products of
// inertia, offsets or other unsupported inputs into zero.
fn number(token: &str) -> Option<()> {
    let value = token.parse::<f64>().ok()?;
    let mantissa = token.split(['e', 'E']).next()?;
    (value.is_normal() || (value == 0. && !mantissa.bytes().any(|b| matches!(b, b'1'..=b'9'))))
        .then_some(())
}

// yaml-cpp reads +1, .5 and 5. as numbers, but they are not JSON numbers.
// Rewrite only those three forms. Every other token reaches the JSON reader as written.
fn json_number(token: &str) -> std::borrow::Cow<'_, str> {
    let (mantissa, exponent) = token.split_at(token.find(['e', 'E']).unwrap_or(token.len()));
    let (sign, digits) = match mantissa.strip_prefix('-') {
        Some(rest) => ("-", rest),
        None => ("", mantissa.strip_prefix('+').unwrap_or(mantissa)),
    };
    let (whole, fraction) = digits.split_once('.').unzip();
    let whole = whole.unwrap_or(digits);
    let fixed = format!(
        "{sign}{}{}{exponent}",
        if whole.is_empty() { "0" } else { whole },
        match fraction {
            Some("") => ".0".to_owned(),
            Some(f) => format!(".{f}"),
            None => String::new(),
        }
    );
    if fixed == token {
        token.into()
    } else {
        fixed.into()
    }
}

// Apply [json_number] to every token of a flow array, keeping the separators.
fn json_numbers(array: &str) -> String {
    let mut out = String::with_capacity(array.len());
    let mut start = None;
    for (i, c) in array.char_indices() {
        if matches!(c, '[' | ']' | ',' | ' ') {
            if let Some(s) = start.take() {
                out.push_str(&json_number(&array[s..i]));
            }
            out.push(c);
        } else {
            start.get_or_insert(i);
        }
    }
    if let Some(s) = start {
        out.push_str(&json_number(&array[s..]));
    }
    out
}

fn string(value: &str, out: &mut String) -> Option<()> {
    let quote = value.chars().next()?;
    let quoted = matches!(quote, '"' | '\'');
    let token = if quoted {
        value.strip_prefix(quote)?.strip_suffix(quote)?
    } else {
        if value.eq_ignore_ascii_case("null") {
            return None;
        }
        value
    };
    if token.trim().is_empty()
        || !token
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"-_./".contains(&b) || (quoted && b == b' '))
    {
        return None;
    }
    write!(out, "\"{token}\"").ok()
}

fn scalar(key: &str, value: &str, out: &mut String) -> Option<()> {
    // yaml-cpp converts these fields directly to strings. A name such as
    // 01 must not alias 1. Likewise, Chrono checks the version by component.
    if matches!(
        key,
        "name" | "body1" | "body2" | "material" | "chrono-version" | "section" | "mesh" | "body"
    ) {
        return string(value, out);
    }
    // Reject fractional and exponential tokens before conversion to f64.
    if matches!(key, "max_iterations" | "num_elements" | "index")
        && !value.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    if value.starts_with('[') {
        if !value
            .bytes()
            .all(|c| c.is_ascii_digit() || b"[] ,.+-eE".contains(&c))
        {
            return None;
        }
        for token in value.split(['[', ']', ',', ' ']).filter(|s| !s.is_empty()) {
            number(token)?;
        }
        let value = &json_numbers(value);
        if key == "data" {
            // Verify exactly two columns before feeding a flat list to the
            // vehicle reader. No other field accepts nested flow arrays.
            let table = Object::parse_tabulated(&format!("{{\"data\":{value}}}"))?;
            table.pairs("data")?;
            out.push('[');
            out.extend(value.chars().filter(|c| !matches!(c, '[' | ']')));
            out.push(']');
        } else {
            out.push_str(value);
        }
    } else if value.parse::<f64>().is_ok() {
        number(value)?;
        out.push_str(&json_number(value));
    } else if matches!(value, "true" | "false") {
        out.push_str(value);
    } else {
        string(value, out)?;
    }
    Some(())
}

fn block(lines: &mut &[Line], depth: usize, out: &mut String) -> Option<()> {
    let first = lines.first()?;
    let indent = first.indent;
    if depth > 16 || (depth == 0 && indent != 0) {
        return None;
    }
    let array = first.value == "-";
    out.push(if array { '[' } else { '{' });
    let mut comma = false;
    while let Some((line, rest)) = lines.split_first() {
        // A block sequence may share the indent of its owning mapping key.
        // Stop before the next sibling key, e.g. beams after beam_sections.
        if line.indent < indent || (line.indent == indent && array && line.value != "-") {
            break;
        }
        if line.indent != indent || array != (line.value == "-") {
            return None;
        }
        *lines = rest;
        if comma {
            out.push(',');
        }
        comma = true;
        if !array {
            let (key, rest) = line.value.split_once(':')?;
            if key.is_empty()
                || !key
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || b"_-".contains(&c))
            {
                return None;
            }
            write!(out, "\"{key}\":").ok()?;
            if !rest.is_empty() {
                let value = rest.strip_prefix(' ')?.trim_start();
                scalar(key, value, out)?;
                continue;
            }
        }
        let child = lines.first()?;
        if child.indent < indent || (child.indent == indent && (array || child.value != "-")) {
            return None;
        }
        block(lines, depth + 1, out)?;
    }
    out.push(if array { ']' } else { '}' });
    Some(())
}

pub(super) fn parse(text: &str) -> Option<Object> {
    let lines = lines(text)?;
    let mut input = lines.as_slice();
    let mut json = String::new();
    block(&mut input, 0, &mut json)?;
    let root = Object::parse_vehicle(&json)?;
    let mut parts = root.string("chrono-version")?.split('.');
    if parts.next()? != "11" || parts.next()? != "0" {
        return None;
    }
    if let Some(patch) = parts.next() {
        if patch.is_empty() || !patch.bytes().all(|b| b.is_ascii_digit()) || parts.next().is_some()
        {
            return None;
        }
    }
    input.is_empty().then_some(root)
}
