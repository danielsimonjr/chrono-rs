// Compile Chrono's palettes into f32 tables so WebAssembly needs no filesystem.
use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    for name in [
        "black-body",
        "blue",
        "brown",
        "copper",
        "fast",
        "inferno",
        "jet",
        "kindlmann",
        "plasma",
        "red-blue",
        "regolith",
        "viridis",
    ] {
        let path = format!("../data/colormaps/{name}-table-float-0512.csv");
        println!("cargo:rerun-if-changed={path}");
        let csv = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        let mut table = Vec::<[f32; 4]>::new();
        for line in csv.lines() {
            // Blue, brown and red-blue have no header.
            if line.starts_with("scalar,") {
                continue;
            }
            let values: Vec<f32> = line
                .split(',')
                .map(|v| v.parse().expect("numeric palette entry"))
                .collect();
            assert!(
                values.iter().all(|v| (0.0..=1.0).contains(v)),
                "{path}: {line}"
            );
            table.push(values.try_into().expect("expected scalar,R,G,B"));
        }
        assert_eq!(table.len(), 512, "{path}");
        assert!(
            table.windows(2).all(|pair| pair[0][0] < pair[1][0]),
            "{path}"
        );
        fs::write(out.join(format!("{name}.rs")), format!("{table:?}")).unwrap();
    }
}
