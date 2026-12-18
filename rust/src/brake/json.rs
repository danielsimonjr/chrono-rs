//! Flat string/number objects used by BrakeShafts.cpp and TrackBrakeShafts.cpp.
use super::BrakeSpec;
use std::collections::BTreeSet;

impl BrakeSpec {
    /// Parse a Chrono shaft-brake definition. Extra scalar strings and numbers
    /// are permitted. Keys are case-sensitive and must be unique after decoding.
    pub fn from_json(text: &str) -> Option<Self> {
        let mut input = Input(text);
        let mut seen = BTreeSet::new();
        let (mut kind, mut template, mut inertia, mut torque) = (None, None, None, None);
        input.space();
        input.take('{')?;
        loop {
            input.space();
            let key = input.string()?;
            input.space();
            input.take(':')?;
            input.space();
            match key.as_str() {
                "Type" => kind = Some(input.string()?),
                "Template" => template = Some(input.string()?),
                "Shaft Inertia" => inertia = Some(input.number()?),
                "Maximum Torque" => torque = Some(input.number()?),
                "Name" => {
                    input.string()?;
                }
                _ if input.0.starts_with('"') => {
                    input.string()?;
                }
                _ => {
                    input.number()?;
                }
            }
            if !seen.insert(key) {
                return None;
            }
            input.space();
            if input.take('}').is_some() {
                break;
            }
            input.take(',')?;
        }
        input.space();
        let tracked = match (kind.as_deref()?, template.as_deref()?) {
            ("Brake", "BrakeShafts") => false,
            ("TrackBrake", "TrackBrakeShafts") => true,
            _ => return None,
        };
        let spec = Self {
            inertia: inertia?,
            max_torque: torque?,
            tracked,
        };
        (input.0.is_empty() && spec.valid()).then_some(spec)
    }
}

struct Input<'a>(&'a str);

impl Input<'_> {
    fn space(&mut self) {
        self.0 = self.0.trim_start_matches([' ', '\t', '\n', '\r']);
    }

    fn take(&mut self, ch: char) -> Option<()> {
        self.0 = self.0.strip_prefix(ch)?;
        Some(())
    }

    fn next(&mut self) -> Option<char> {
        let mut chars = self.0.chars();
        let ch = chars.next()?;
        self.0 = chars.as_str();
        Some(ch)
    }

    fn hex4(&mut self) -> Option<u32> {
        let mut code = 0;
        for _ in 0..4 {
            code = code * 16 + self.next()?.to_digit(16)?;
        }
        Some(code)
    }

    fn unicode_escape(&mut self) -> Option<char> {
        let high = self.hex4()?;
        if !(0xd800..=0xdbff).contains(&high) {
            return char::from_u32(high);
        }
        self.take('\\')?;
        self.take('u')?;
        let low = self.hex4()?;
        if !(0xdc00..=0xdfff).contains(&low) {
            return None;
        }
        char::from_u32(0x10000 + ((high - 0xd800) << 10) + low - 0xdc00)
    }

    fn string(&mut self) -> Option<String> {
        self.take('"')?;
        let mut value = String::new();
        loop {
            value.push(match self.next()? {
                '"' => return Some(value),
                '\\' => match self.next()? {
                    ch @ ('"' | '\\' | '/') => ch,
                    'b' => '\u{8}',
                    'f' => '\u{c}',
                    'n' => '\n',
                    'r' => '\r',
                    't' => '\t',
                    'u' => self.unicode_escape()?,
                    _ => return None,
                },
                '\0'..='\u{1f}' => return None,
                ch => ch,
            });
        }
    }

    fn digits(&mut self) -> Option<()> {
        let before = self.0.len();
        self.0 = self.0.trim_start_matches(|ch: char| ch.is_ascii_digit());
        (self.0.len() < before).then_some(())
    }

    fn number(&mut self) -> Option<f64> {
        // Validate JSON grammar first, since f64 also accepts e.g. +1 or 1.
        let start = self.0;
        self.take('-');
        if self.take('0').is_none() {
            self.digits()?;
        }
        if self.take('.').is_some() {
            self.digits()?;
        }
        if self.take('e').is_some() || self.take('E').is_some() {
            if self.take('-').is_none() {
                self.take('+');
            }
            self.digits()?;
        }
        let value = start[..start.len() - self.0.len()].parse::<f64>().ok()?;
        value.is_finite().then_some(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_wheel_and_track_brakes() {
        for (text, max_torque, tracked) in [
            (
                include_str!("../../../data/vehicle/M113/brake/M113_TrackBrakeShafts.json"),
                10000.,
                true,
            ),
            (
                include_str!("../../../data/vehicle/M113_RS/brake/M113_TrackBrakeShafts.json"),
                10000.,
                true,
            ),
            (
                include_str!("../../../data/vehicle/MAN/brake/MAN_5t_BrakeShafts.json"),
                10000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/Polaris/Polaris_BrakeShafts.json"),
                2000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/audi/json/audi_BrakeShafts.json"),
                800.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/citybus/brake/CityBus_BrakeShafts.json"),
                10000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/gator/json/Gator_BrakeShafts.json"),
                800.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/generic/brake/BrakeShafts.json"),
                4000.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/mtv/brake/FMTV_BrakeShafts.json"),
                7500.,
                false,
            ),
            (
                include_str!("../../../data/vehicle/sedan/brake/Sedan_BrakeShafts.json"),
                2000.,
                false,
            ),
        ] {
            assert_eq!(
                BrakeSpec::from_json(text),
                Some(BrakeSpec {
                    inertia: 0.4,
                    max_torque,
                    tracked
                })
            );
        }
    }

    const BASE: &str =
        r#"{"Type":"Brake","Template":"BrakeShafts","Shaft Inertia":0.4,"Maximum Torque":4000}"#;

    #[test]
    fn escaped_keys_exponents_and_scalar_metadata() {
        let text = r#" {
            "Name":"A \"brake\" \uD83D\uDE9C", "Version":-1.2e-3,
            "Type":"Br\u0061ke","Templ\u0061te":"BrakeShafts",
            "Shaft Inertia":4E-1, "Maximum Torque":4.0e+3
        } "#;
        assert_eq!(BrakeSpec::from_json(text), BrakeSpec::from_json(BASE));
        assert!(BrakeSpec::from_json(BASE).is_some());
    }

    #[test]
    fn rejects_bad_fields_numbers_and_syntax() {
        for bad in [
            "0",
            "-1",
            "1e400",
            "01",
            "+1",
            ".1",
            "1.",
            "1.e2",
            "1e",
            "1e-",
            "Infinity",
            "NaN",
            "null",
            "true",
            "[]",
            "{}",
            r#""4000""#,
        ] {
            let text = BASE.replace("4000", bad);
            assert!(BrakeSpec::from_json(&text).is_none(), "{text}");
        }
        for bad in [
            BASE.replace("0.4", "0"),
            BASE.replace("BrakeShafts", "TrackBrakeShafts"),
            BASE.replace("Type", "type"),
            BASE.replace("Shaft Inertia", "Inertia"),
            BASE.replace("Maximum Torque", "Torque"),
            BASE.replace(',', " "),
            BASE.replace(':', " "),
            BASE.replace('}', ",}"),
            BASE.replace('}', r#","\u0054ype":"Brake"}"#),
            BASE.replace('}', r#","x":1,"x":1}"#),
            BASE.replace('}', r#","Name":"\uD800"}"#),
            BASE.replace('}', r#","Name":"\uDC00"}"#),
            BASE.replace('}', r#","Name":"\x41"}"#),
            BASE.replace('}', ",\"Name\":\"unescaped\nline\"}"),
            format!("{BASE} trailing"),
            format!("\u{00A0}{BASE}"),
        ] {
            assert!(BrakeSpec::from_json(&bad).is_none(), "{bad}");
        }
        for end in 0..BASE.len() {
            assert!(BrakeSpec::from_json(&BASE[..end]).is_none());
        }
    }
}
