//! The state of utils::ChValidation, the validation data path and the plot file of
//! ChISO2631_Vibration_SeatCushionLogger from src/tests/rust/utils-validation-state.sh.
//! Names, headers and values are compared exactly, the plot file byte for byte.
use chrono_rs::{
    data_path::DataPaths,
    math::Vec3,
    utils_validation::{Data, NormType, Validation},
    vibration::SeatPlot,
};

fn rows() -> Vec<Vec<&'static str>> {
    include_str!("utils-validation-state.csv")
        .lines()
        .map(|l| l.split(',').collect())
        .collect()
}

fn file(rows: &[Vec<&str>], table: &str) -> Data {
    let row = rows
        .iter()
        .find(|r| r[0] == "file" && r[1] == table)
        .unwrap();
    Data::parse(&row[2].replace(';', "\n")).unwrap()
}

#[test]
fn validation_state_matches_chrono() {
    let rows = rows();
    let empty = Validation::default();
    let results = [
        Validation::compare(file(&rows, "0"), file(&rows, "1")).unwrap(),
        Validation::of(file(&rows, "0")),
    ];
    let mut paths = DataPaths::default();
    let mut seen = [0; 6];
    for r in &rows {
        let case = r[1].parse::<usize>().unwrap();
        let table = || {
            let v = &results[case];
            let table: &Data = if r[2] == "0" {
                v.sim()
            } else {
                v.reference().unwrap()
            };
            table
        };
        match r[0] {
            "norm" => {
                assert_eq!(NormType::ALL[case].name(), r[2]);
                seen[0] += 1;
            }
            "path" => {
                match case {
                    0 => {}
                    1 => assert!(paths.set_validation_data_path("ref")),
                    _ => assert!(paths.set_validation_data_path("x/y/")),
                }
                assert_eq!(paths.validation_data_path(), r[2]);
                assert_eq!(paths.validation_data_file("a/b.txt").unwrap(), r[3]);
                seen[1] += 1;
            }
            "empty" => {
                assert_eq!(empty.sim().headers().len().to_string(), r[1]);
                assert_eq!(empty.num_columns().to_string(), r[2]);
                assert_eq!(empty.num_rows(), 0);
                assert!(empty.reference().is_none() && r[3] == "0" && r[4] == "0");
                assert_eq!(empty.norms(NormType::L2).len().to_string(), r[5]);
                seen[2] += 1;
            }
            "size" => {
                assert_eq!(results[case].num_columns().to_string(), r[2]);
                assert_eq!(results[case].num_rows().to_string(), r[3]);
                seen[3] += 1;
            }
            "header" => {
                assert_eq!(table().headers()[r[3].parse::<usize>().unwrap()], r[4]);
                seen[4] += 1;
            }
            "data" => {
                let expected: Vec<f64> = r[4..].iter().map(|x| x.parse().unwrap()).collect();
                assert_eq!(table().columns()[r[3].parse::<usize>().unwrap()], expected);
                seen[5] += 1;
            }
            _ => {}
        }
    }
    assert_eq!(seen, [3, 3, 1, 2, 9, 9]);
    // Text past the limits, or with a NUL, leaves the prefix unchanged.
    assert!(!paths.set_validation_data_path("a\0b"));
    assert!(!paths.set_validation_data_path(&"a".repeat(4097)));
    assert_eq!(paths.validation_data_path(), "x/y/");
    assert!(paths.validation_data_file("a\0").is_none());
    assert_eq!(paths.data_path(), "../data/");
}

fn drive(plot: &mut SeatPlot) {
    for i in 0..60 {
        let t = f64::from(i) * 0.02;
        let a = Vec3::new(
            2. * (9. * t).sin() - 0.2,
            1.5 * (21. * t + 0.3).sin(),
            3. * (14. * t).sin() + 0.5 * (37. * t).cos(),
        );
        plot.add(10., a).unwrap();
    }
}

#[test]
fn generate_plot_file_matches_chrono() {
    let mut plot = SeatPlot::new(0.02).unwrap();
    drive(&mut plot);
    let title = "seat rail, 50 Hz";
    let expected = include_str!("utils-seat-plot.txt");
    assert_eq!(plot.generate_plot_file(title).unwrap(), expected);
    // Rejected samples and titles change nothing; Reset starts again.
    assert!(plot.add(f64::NAN, Vec3::ZERO).is_none());
    for bad in ["it's", "a\nb", &"x".repeat(4097)] {
        assert!(plot.generate_plot_file(bad).is_none());
    }
    assert_eq!(plot.generate_plot_file(title).unwrap(), expected);
    let metrics = plot.logger().metrics();
    plot.reset();
    assert!(!plot.generate_plot_file(title).unwrap().contains("0.02\t"));
    drive(&mut plot);
    assert_eq!(plot.generate_plot_file(title).unwrap(), expected);
    assert_eq!(plot.logger().metrics(), metrics);
    assert!(SeatPlot::new(0.).is_none());
}

#[test]
fn a_plot_ends_at_its_limit() {
    let mut plot = SeatPlot::new(0.001).unwrap();
    for _ in 0..SeatPlot::MAX_SAMPLES {
        plot.add(1., Vec3::X).unwrap();
    }
    assert!(plot.add(1., Vec3::X).is_none());
    let lines = plot.generate_plot_file("").unwrap().lines().count();
    assert_eq!(lines, SeatPlot::MAX_SAMPLES + 29);
}
