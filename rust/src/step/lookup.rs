//! Shape lookup and hierarchy dump of ChCascadeDoc (GetNamedShape,
//! GetRootShape and Dump) on the pre-order result of [super::parse].
use super::{Frame, Shape};
use crate::cxx_text::stream;

/// Longest pattern ChCascadeDoc copies into its 200-byte search buffer.
pub const MAX_PATTERN: usize = 199;

/// Which instance a level of a pattern selects. `Every` is ChCascadeDoc's
/// internal -2, written either without `#` or as `#-2`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Copy {
    Every,
    Remaining(i32),
}

/// Split at `/` and `#` as GetNamedShapesCallback does. The copy number is
/// read with C atoi rules: leading blanks, a sign, then digits; other text
/// reads as 0. Values outside i32, where atoi is undefined, are rejected.
fn levels(pattern: &str) -> Option<Vec<(&str, Copy)>> {
    if pattern.len() > MAX_PATTERN || pattern.contains('\0') {
        return None;
    }
    let mut out = vec![];
    let mut rest = pattern;
    while !rest.is_empty() {
        let end = rest.find(['/', '#']).unwrap_or(rest.len());
        let name = &rest[..end];
        rest = &rest[end..];
        let mut copy = Copy::Every;
        if let Some(number) = rest.strip_prefix('#') {
            let end = number.find('/').unwrap_or(number.len());
            let n = atoi(&number[..end])?;
            if n != -2 {
                copy = Copy::Remaining(n);
            }
            rest = &number[end..];
        }
        rest = rest.strip_prefix('/').unwrap_or(rest);
        out.push((name, copy));
    }
    Some(out)
}

fn atoi(text: &str) -> Option<i32> {
    let t = text.trim_start_matches([' ', '\t', '\n', '\r', '\x0b', '\x0c']);
    let (negative, t) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let digits = t.bytes().take_while(u8::is_ascii_digit).count();
    let mut value = 0i64;
    for b in t[..digits].bytes() {
        value = value * 10 + i64::from(b - b'0');
        if value > 1 << 31 {
            return None;
        }
    }
    i32::try_from(if negative { -value } else { value }).ok()
}

/// Byte-wise `*` and `?` matching, the WildcardCompare of ChCascadeDoc.
pub fn wildcard_match(pattern: &str, name: &str) -> bool {
    let (w, s) = (pattern.as_bytes(), name.as_bytes());
    let (mut i, mut j) = (0, 0);
    while j < s.len() && w.get(i) != Some(&b'*') {
        if w.get(i) != Some(&s[j]) && w.get(i) != Some(&b'?') {
            return false;
        }
        i += 1;
        j += 1;
    }
    let (mut mp, mut cp) = (0, 0);
    while j < s.len() {
        if w.get(i) == Some(&b'*') {
            i += 1;
            if i == w.len() {
                return true;
            }
            mp = i;
            cp = j + 1;
        } else if w.get(i) == Some(&s[j]) || w.get(i) == Some(&b'?') {
            i += 1;
            j += 1;
        } else {
            i = mp;
            j = cp;
            cp += 1;
        }
    }
    while w.get(i) == Some(&b'*') {
        i += 1;
    }
    i == w.len()
}

fn name(shape: &Shape) -> &str {
    shape.path.rsplit('/').next().unwrap_or(&shape.path)
}

fn level(shapes: &[Shape], mut index: usize) -> Option<usize> {
    let mut depth = 0;
    while let Some(parent) = shapes.get(index)?.parent {
        if parent >= index {
            return None;
        }
        index = parent;
        depth += 1;
    }
    Some(depth)
}

/// Indices and placements matching a GetNamedShape pattern such as
/// `Assem1/body#2` or `*/bo?y*`, in scan order. The first entry is the
/// single result; all of them form the compound returned with
/// `get_multiple`. The placement is the world frame when `to_root` is
/// set, otherwise the frame relative to the parent assembly, as
/// documented. ChCascadeDoc.cpp never passes `set_location_to_root` to
/// its callback, which keeps the default true: `compiled_quirks` returns
/// the world frame in both cases, as the compiled C++ does. Copy counters are
/// shared by the whole scan, as in ChCascadeDoc, and an exhausted counter
/// stays exhausted. A level that matches but is not the selected copy, or
/// does not match, hides its subtree. Returns None for a pattern longer
/// than [MAX_PATTERN] bytes, a NUL byte or an out-of-range copy number.
pub fn find_named(
    shapes: &[Shape],
    pattern: &str,
    to_root: bool,
    compiled_quirks: bool,
) -> Option<Vec<(usize, Frame)>> {
    let mut levels = levels(pattern)?;
    let mut found = vec![];
    // Pre-order scan with skipped subtrees.
    let mut hidden: Option<usize> = None;
    for (i, shape) in shapes.iter().enumerate() {
        let depth = level(shapes, i)?;
        match hidden {
            Some(d) if depth > d => continue,
            _ => hidden = None,
        }
        let Some((wildcard, copy)) = levels.get_mut(depth) else {
            hidden = Some(depth);
            continue;
        };
        if !wildcard_match(wildcard, name(shape)) {
            hidden = Some(depth);
            continue;
        }
        if let Copy::Remaining(n) = copy {
            // ChCascadeDoc subtracts 1 from INT_MIN for `#-2147483648`,
            // which overflows; saturating keeps the counter exhausted.
            *n = n.saturating_sub(1).max(-1);
        }
        if matches!(copy, Copy::Every | Copy::Remaining(0)) {
            if depth + 1 == levels.len() {
                let frame = if to_root || compiled_quirks {
                    shape.frame
                } else {
                    local_frame(shapes, i)?
                };
                found.push((i, frame));
            }
        } else {
            hidden = Some(depth);
        }
    }
    Some(found)
}

/// Placement relative to the parent assembly: the `.Location()` that
/// GetNamedShape keeps when `set_location_to_root` is false.
pub fn local_frame(shapes: &[Shape], index: usize) -> Option<Frame> {
    let shape = shapes.get(index)?;
    Some(match shape.parent {
        Some(p) => shapes.get(p)?.frame.inverse() * shape.frame,
        None => shape.frame,
    })
}

/// The n-th free shape, counted from 1 as in GetRootShape.
pub fn root(shapes: &[Shape], num: usize) -> Option<usize> {
    let mut roots = shapes
        .iter()
        .enumerate()
        .filter(|(_, s)| s.parent.is_none());
    roots.nth(num.checked_sub(1)?).map(|(i, _)| i)
}

/// The text of ChCascadeDoc::Dump with default stream formatting.
pub fn dump(shapes: &[Shape]) -> Option<String> {
    let mut out = String::new();
    for (i, shape) in shapes.iter().enumerate() {
        let depth = level(shapes, i)?;
        let indent = "  ".repeat(depth);
        let root = if depth == 0 { " (root)" } else { "" };
        let at = |p: crate::math::Vec3| format!("{} {} {}", stream(p.x), stream(p.y), stream(p.z));
        let local = local_frame(shapes, i)?.position;
        out += &format!("{indent}- Name: {}{root}\n", name(shape));
        out += &format!(
            "{indent}      pos at: {} (absolute) \n",
            at(shape.frame.position)
        );
        out += &format!("{indent}      pos at: {} (.Location)\n", at(local));
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wildcards() {
        for (w, s, m) in [
            ("a*c", "abbc", true),
            ("a*c", "abcd", false),
            ("*", "", true),
            ("", "", true),
            ("", "a", false),
            ("a?", "a", false),
            ("*b*b", "abab", true),
            ("**", "x", true),
            ("a*b*c", "aXbYbZc", true),
        ] {
            assert_eq!(wildcard_match(w, s), m, "{w} {s}");
        }
    }

    #[test]
    fn pattern_levels() {
        assert_eq!(
            levels("a#2/b/#x").unwrap(),
            [
                ("a", Copy::Remaining(2)),
                ("b", Copy::Every),
                ("", Copy::Remaining(0))
            ]
        );
        assert_eq!(levels("a#-2").unwrap(), [("a", Copy::Every)]);
        assert_eq!(levels(" #  +7z").unwrap(), [(" ", Copy::Remaining(7))]);
        assert!(levels("a#99999999999").is_none());
        assert!(levels(&"a".repeat(200)).is_none());
        assert!(levels("").unwrap().is_empty());
    }
}
