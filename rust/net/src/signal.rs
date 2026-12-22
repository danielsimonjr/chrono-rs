//! The signalling messages of a pair. They are JSON texts that travel as
//! relay `SIGNAL` messages and have the same fields as the browser link
//! (`createWebRtcLink` in `rust/web/chrono-net.mjs`):
//!
//! * `{"k":"offer","sdp":"..."}` and `{"k":"answer","sdp":"..."}`
//! * `{"k":"ice","c":{"candidate":"candidate:...","sdpMid":null,"sdpMLineIndex":0}}`
//!
//! A message that does not parse is ignored by the caller.

use chrono_rs::json::Value;

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Signal {
    Offer(String),
    Answer(String),
    /// The text of an ICE candidate, for example `candidate:1 1 udp ... typ host`.
    Ice(String),
}

pub(crate) fn parse(bytes: &[u8]) -> Option<Signal> {
    let value = Value::parse(std::str::from_utf8(bytes).ok()?)?;
    let text = |key: &str| value.get(key)?.as_str().map(str::to_owned);
    match value.get("k")?.as_str()? {
        "offer" => Some(Signal::Offer(text("sdp")?)),
        "answer" => Some(Signal::Answer(text("sdp")?)),
        "ice" => Some(Signal::Ice(
            value.get("c")?.get("candidate")?.as_str()?.to_owned(),
        )),
        _ => None,
    }
}

fn session(kind: &str, sdp: &str) -> Vec<u8> {
    Value::object(vec![
        ("k", Value::Str(kind.to_owned())),
        ("sdp", Value::Str(sdp.to_owned())),
    ])
    .to_text()
    .into_bytes()
}

pub(crate) fn offer(sdp: &str) -> Vec<u8> {
    session("offer", sdp)
}

pub(crate) fn answer(sdp: &str) -> Vec<u8> {
    session("answer", sdp)
}

pub(crate) fn ice(candidate: &str) -> Vec<u8> {
    let c = Value::object(vec![
        ("candidate", Value::Str(candidate.to_owned())),
        ("sdpMid", Value::Null),
        ("sdpMLineIndex", Value::Int(0)),
    ]);
    Value::object(vec![("k", Value::Str("ice".to_owned())), ("c", c)])
        .to_text()
        .into_bytes()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_session_description_round_trips_with_line_breaks() {
        let sdp = "v=0\r\na=group:BUNDLE 0\r\n";
        assert_eq!(parse(&offer(sdp)), Some(Signal::Offer(sdp.to_owned())));
        assert_eq!(parse(&answer(sdp)), Some(Signal::Answer(sdp.to_owned())));
    }

    #[test]
    fn a_candidate_of_the_browser_form_is_read() {
        let browser = br#"{"k":"ice","c":{"candidate":"candidate:1 1 udp 2113937151 10.0.0.2 5000 typ host","sdpMid":"0","sdpMLineIndex":0,"usernameFragment":"x"}}"#;
        assert_eq!(
            parse(browser),
            Some(Signal::Ice(
                "candidate:1 1 udp 2113937151 10.0.0.2 5000 typ host".to_owned()
            ))
        );
        let ours = parse(&ice("candidate:1 1 udp 1 127.0.0.1 9 typ host"));
        assert_eq!(
            ours,
            Some(Signal::Ice(
                "candidate:1 1 udp 1 127.0.0.1 9 typ host".to_owned()
            ))
        );
    }

    #[test]
    fn a_malformed_message_gives_none() {
        for bad in [
            &b""[..],
            b"not json",
            b"{}",
            b"{\"k\":\"offer\"}",
            b"{\"k\":\"bye\"}",
            b"{\"k\":\"ice\",\"c\":null}",
            &[0xff, 0xfe],
        ] {
            assert_eq!(parse(bad), None);
        }
    }
}
