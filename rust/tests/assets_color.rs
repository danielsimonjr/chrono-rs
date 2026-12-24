//! ChColor and ChColormap against src/tests/rust/assets-color.sh, to the
//! bit: single precision values and the embedded colormap tables.
use chrono_rs::color::{Color, Colormap};

fn rgb(v: &[f64]) -> Color {
    Color::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

fn same(c: Color, v: &[f64]) -> bool {
    [c.r, c.g, c.b]
        .iter()
        .zip(v)
        .all(|(a, e)| f64::from(*a).to_bits() == e.to_bits())
}

#[test]
fn colors_match_chrono() {
    let mut counts = [0; 7];
    for line in include_str!("assets-color.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let step = v[0] as usize;
        counts[step] += 1;
        match step {
            0 => assert!(same(Color::default(), &v[1..])),
            1 => {
                let h = rgb(&v[1..]).to_hsv();
                assert_eq!(h.map(f64::from), [v[4], v[5], v[6]], "{line}");
            }
            2 => {
                let c = Color::from_hsv([v[1] as f32, v[2] as f32, v[3] as f32]);
                assert!(same(c, &v[4..]), "{line} {c:?}");
            }
            3 => {
                let (a, b, f) = (rgb(&v[1..]), rgb(&v[4..]), v[7]);
                assert!(same(a.interp_compiled(b, f), &v[8..]), "{line}");
                // The documented clamp differs only outside [0, 1].
                let clamped = a.interp(b, f);
                if (0.0..=1.0).contains(&f) {
                    assert_eq!(clamped, a.interp_compiled(b, f));
                } else {
                    assert_eq!(clamped, if f < 0.0 { a } else { b });
                }
            }
            4 => assert!(same(rgb(&v[1..]).mix(rgb(&v[4..])), &v[7..]), "{line}"),
            5 => {
                let map = Colormap::ALL[v[1] as usize];
                assert!(same(map.sample_compiled(v[2]), &v[5..]), "{line}");
                assert!(
                    same(map.sample_range_compiled(v[2], v[3], v[4]), &v[8..]),
                    "{line}"
                );
                // The full tables differ only below the second abscissa of the
                // three tables without a header line.
                let x = (v[2] - v[3]) / (v[4] - v[3]);
                let lost = matches!(map, Colormap::Blue | Colormap::Brown | Colormap::RedBlue)
                    && x < 0.002;
                if !lost {
                    assert_eq!(
                        map.sample_range(v[2], v[3], v[4]),
                        map.sample_range_compiled(v[2], v[3], v[4])
                    );
                }
            }
            _ => {
                let map = Colormap::ALL[v[1] as usize];
                let text =
                    [map.type_name(), map.data_filename(), map.image_filename()][v[2] as usize];
                assert_eq!(
                    text.bytes().map(f64::from).collect::<Vec<_>>(),
                    v[3..],
                    "{line}"
                );
            }
        }
    }
    assert_eq!(counts, [1, 14, 14, 6, 7, 132, 36]);
}

#[test]
fn headerless_tables() {
    // The documented table keeps the entry at 0; the compiled one lost it.
    let blue = Colormap::Blue;
    assert_eq!(blue.sample(0.0), Color::new(0.039216, 0.113725, 0.184314));
    assert_eq!(
        blue.sample_compiled(0.0),
        Color::new(0.039219, 0.113729, 0.184317)
    );
    assert_eq!(
        Colormap::Jet.sample(0.0),
        Colormap::Jet.sample_compiled(0.0)
    );
    assert!(Colormap::ALL
        .iter()
        .all(|m| m.sample(f64::NAN) == Color::BLACK));
}
