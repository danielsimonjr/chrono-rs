//! ChOutputASCII text from src/tests/rust/exchange-output.sh, compared byte for byte.
//! The program holds the 17-digit state that the C++ writer read in each frame.
use chrono_rs::exchange_output::{output_from_program, Mode};

const PROGRAM: &str = include_str!("exchange-output-program.csv");

#[test]
fn frames_text_equals_cpp() {
    let text = output_from_program(PROGRAM, Mode::Frames).unwrap();
    assert_eq!(text, include_str!("exchange-output-frames.txt"));
    // Every kind of item and both unnamed paths appear.
    for item in [
        "Body ",
        "Shaft ",
        "Joint ",
        "Couple ",
        "Body-body load ",
        "TSDA ",
        "RSDA ",
        "Lin motor ",
        "Rot motor ",
        "FEA node ",
        "Channel ",
        "'mesh_",
        "  SLOPE:",
        "  ROT/ANG VEL:",
    ] {
        assert!(text.contains(item), "{item}");
    }
}

#[test]
fn series_text_equals_cpp() {
    let text = output_from_program(PROGRAM, Mode::Series).unwrap();
    assert_eq!(text, include_str!("exchange-output-series.txt"));
    assert!(text.contains("\nJointhinge\n") && text.contains("Num FEA nodes:  4\n"));
}

#[test]
fn changed_series_counts_are_rejected() {
    // A frame with one more body than the first is rejected in series mode only.
    let first = PROGRAM
        .split_inclusive('\n')
        .take_while(|l| !l.starts_with("write"))
        .collect::<String>();
    let body = first.lines().find(|l| l.starts_with("body")).unwrap();
    let program = format!("{first}write,0,0\n{first}{body}\nwrite,1,1\n");
    assert!(output_from_program(&program, Mode::Frames).is_some());
    assert!(output_from_program(&program, Mode::Series).is_none());
}
