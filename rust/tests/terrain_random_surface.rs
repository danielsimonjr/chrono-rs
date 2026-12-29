//! Replays `terrain-random-surface.csv` from RandomSurfaceTerrain.cpp
//! (src/tests/rust/terrain-random-surface.sh): every preset, the unevenness
//! and IRI overloads across all ISO classes and clamps, and the compiled
//! behaviour of repeated generation: appended spectral lines and correlated
//! calls on the stored unevenness for classes A to E and the IRI overload,
//! and the documented correlated calls on fresh objects.
use chrono_rs::math::Vec3;
use chrono_rs::terrain::{RandomSurface, RandomSurfacePreset};

/// Heights are millimetres to decimetres over lanes up to 300 m. Both sides
/// solve the same bilinear cells, the C++ by full-pivot LU and Rust by local
/// interpolation, so heights differ by a few 1e-13 m on the class H lane (0.13 m RMS).
/// Normals divide those differences by the 5 cm chords: the largest error,
/// 8.1e-12, is a mesh normal of that lane.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("terrain-random-surface.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Rebuild case `c` exactly as the generator does.
fn build(c: usize) -> RandomSurface {
    const LENGTHS: [f64; 7] = [300.0, 120.0, 75.5, 40.0, 8.6, 12.0, 31.25];
    const WIDTHS: [f64; 5] = [5.0, 3.3, 0.3, 7.9, 4.0];
    const HEIGHTS: [f64; 3] = [0.0, 0.25, -1.5];
    const FRICTIONS: [f32; 3] = [0.8, 0.55, 1.1];
    const TRACKS: [f64; 3] = [2.0, 1.6, 2.4];
    const UNEVEN: [f64; 11] = [
        0.5e-6, 1e-6, 2e-6, 3e-6, 1e-5, 5e-5, 2e-4, 1e-3, 4e-3, 9e-3, 2e-2,
    ];
    const WAVY: [f64; 4] = [2.0, 1.5, 2.5, 3.0];
    match c {
        0..=18 => {
            let mut t = RandomSurface::new(
                LENGTHS[c % 7],
                WIDTHS[c % 5],
                HEIGHTS[c % 3],
                FRICTIONS[c % 3],
            )
            .unwrap();
            t.initialize_preset(
                RandomSurfacePreset::from_index(c as u32).unwrap(),
                TRACKS[c % 3],
            )
            .unwrap();
            t
        }
        19..=29 => {
            let i = c - 19;
            let mut t = RandomSurface::new(
                LENGTHS[(i + 2) % 7],
                WIDTHS[(i + 1) % 5],
                HEIGHTS[i % 3],
                0.8,
            )
            .unwrap();
            t.initialize(UNEVEN[i], WAVY[i % 4], TRACKS[i % 3], false)
                .unwrap();
            t
        }
        30 => {
            let mut t = RandomSurface::new(60.0, 4.0, 0.1, 0.8).unwrap();
            t.initialize_iri(3.0, 1.8, false).unwrap();
            t
        }
        31 => {
            let mut t = RandomSurface::new(45.0, 3.0, 0.0, 0.8).unwrap();
            t.initialize(1e-3, 2.0, 2.0, true).unwrap();
            t
        }
        32 => {
            let mut t = RandomSurface::new(50.0, 5.0, 0.2, 0.8).unwrap();
            t.set_compiled_quirks(true);
            t.initialize(7e-6, 2.2, 2.0, false).unwrap();
            t.initialize(3e-6, 1.8, 1.7, true).unwrap();
            t
        }
        33 => {
            let mut t = RandomSurface::new(40.0, 4.0, 0.0, 0.8).unwrap();
            t.set_compiled_quirks(true);
            t.initialize_preset(RandomSurfacePreset::IsoCNoCorr, 2.0)
                .unwrap();
            t.initialize_preset(RandomSurfacePreset::IsoBCorr, 1.5)
                .unwrap();
            t
        }
        34..=38 => {
            // Correlated classes A to E at their upper limits.
            let i = c - 34;
            const LIMITS: [f64; 5] = [2e-6, 8e-6, 32e-6, 128e-6, 512e-6];
            let mut t =
                RandomSurface::new(30.0 + 7.0 * i as f64, 4.0, 0.05 * i as f64, 0.8).unwrap();
            t.set_compiled_quirks(true);
            let waviness = 2.0 + 0.1 * i as f64;
            t.initialize(LIMITS[i], waviness, TRACKS[i % 3], false)
                .unwrap();
            t.initialize(LIMITS[i], waviness, TRACKS[(i + 1) % 3], true)
                .unwrap();
            t
        }
        39 => {
            let mut t = RandomSurface::new(55.0, 4.0, 0.0, 0.8).unwrap();
            t.set_compiled_quirks(true);
            t.initialize(4e-6, 2.3, 1.9, false).unwrap();
            t.initialize_iri(2.5, 1.9, true).unwrap();
            t
        }
        40..=44 => {
            // Fresh correlated calls, classes A (lower clamp) to E: the
            // documented behaviour, without compiled quirks.
            let i = c - 40;
            const FRESH: [f64; 5] = [0.5e-6, 3e-6, 2e-5, 1e-4, 4e-4];
            let mut t = RandomSurface::new(33.2, 2.6, -0.4, 0.6).unwrap();
            t.initialize(FRESH[i], 2.5, TRACKS[(i + 2) % 3], true)
                .unwrap();
            t
        }
        45 | 46 => {
            let mut t = RandomSurface::new(27.9, 0.3, 1.5, 0.9).unwrap();
            t.initialize_iri([6.0, 30.0][c - 45], 2.2, true).unwrap();
            t
        }
        _ => unreachable!(),
    }
}

fn worst(err: &mut f64, actual: f64, expected: f64, what: &str) {
    let e = (actual - expected).abs();
    assert!(e <= TOL, "{what}: {actual} vs {expected}");
    *err = err.max(e);
}

fn vec3(r: &[f64], at: usize) -> Vec3 {
    Vec3::new(r[at], r[at + 1], r[at + 2])
}

#[test]
fn replays_the_compiled_random_surface_terrain() {
    let rows = rows();
    assert_eq!(rows.len(), 13083);
    let (mut err, mut count) = (0.0f64, 0usize);
    for c in 0..47 {
        let mut t = build(c);
        // The table holds the compiled mesh and curves (no height offset).
        t.set_compiled_quirks(true);
        let mesh = t.mesh().unwrap();
        let curves = t.curves().unwrap();
        // Knots 1 and 4 start constant-height strips. Their 5 cm lateral
        // chords are level even where a shoulder meets the track (#364).
        let (rows_of_normals, remainder) = mesh.normals.as_chunks::<7>();
        assert!(remainder.is_empty());
        for row in rows_of_normals {
            for j in [1, 4] {
                assert_eq!(row[j].y, 0.0, "case {c}, knot {j}");
            }
        }
        for r in rows.iter().filter(|r| r[0] == c as f64) {
            let what = format!("case {c} kind {} index {}", r[1], r[2]);
            let actual: Vec<f64> = match r[1] as u8 {
                0 => {
                    assert_eq!(r[2], t.spectral_lines() as f64, "{what}");
                    assert_eq!(
                        [r[5], r[6]],
                        [t.fft_size() as f64, t.nodes() as f64],
                        "{what}"
                    );
                    assert_eq!(r[7], f64::from(t.friction()), "{what}");
                    vec![t.rms(), t.iri().unwrap_or(-1.0)]
                }
                1 => {
                    let n = t.normal(r[3], r[4]).unwrap();
                    vec![t.height(r[3], r[4]).unwrap(), n.x, n.y, n.z]
                }
                2 if r[2] < 0.0 => {
                    let f = &mesh.faces;
                    let last = f[f.len() - 1];
                    let got = [
                        mesh.vertices.len(),
                        f.len(),
                        last[0],
                        last[1],
                        last[2],
                        f[f.len() / 2][0],
                    ];
                    assert_eq!(got.map(|v| v as f64).to_vec(), r[3..9].to_vec(), "{what}");
                    continue;
                }
                2 => {
                    let i = r[2] as usize;
                    let (v, n) = (mesh.vertices[i], mesh.normals[i]);
                    vec![v.x, v.y, v.z, n.x, n.y, n.z]
                }
                _ => {
                    let (l, rt) = curves[r[2] as usize];
                    vec![l.x, l.y, l.z, rt.x, rt.y, rt.z]
                }
            };
            let expected = match r[1] as u8 {
                0 => vec![r[3], r[4]],
                1 => {
                    let n = vec3(r, 6);
                    vec![r[5], n.x, n.y, n.z]
                }
                _ => r[3..9].to_vec(),
            };
            for (a, e) in actual.iter().zip(&expected) {
                worst(&mut err, *a, *e, &what);
                count += 1;
            }
        }
    }
    println!("{count} values, largest error {err:e}");
}
