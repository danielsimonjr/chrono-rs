//! HDF5 reader against files that h5py 3.10 (HDF5 2.0) wrote with libver earliest
//! (superblock 0), v108 (superblock 2) and v110 (superblock 3); see
//! src/tests/rust/hdf5-read.sh. Values are known in closed form, so they compare
//! exactly. Then truncated and mutated copies must fail without a panic.
use chrono_rs::hdf5::{inflate, Datatype, Error, File, Object};

const FILES: [(&[u8], u8); 3] = [
    (include_bytes!("hdf5-h5py-earliest.h5"), 0),
    (include_bytes!("hdf5-h5py-v108.h5"), 2),
    (include_bytes!("hdf5-h5py-v110.h5"), 3),
];

fn grid() -> Vec<f64> {
    (0..60).map(|i| f64::from(i) * 0.5 - 7.).collect()
}

#[test]
fn h5py_files_decode_exactly() {
    for (bytes, version) in FILES {
        let f = File::parse(bytes).unwrap();
        assert_eq!(f.superblock_version(), version);
        for name in [
            "num/f64le",
            "num/f64be",
            "num/f32be",
            "chunk/gz_shuf",
            "chunk/plain",
            "chunk/single",
        ] {
            let d = f.dataset(name).unwrap();
            assert_eq!(d.shape, [3, 4, 5], "{name}");
            assert_eq!(
                f.read(&d).unwrap().to_f64().unwrap(),
                grid(),
                "{name} v{version}"
            );
        }
        assert_eq!(
            f.dataset("chunk/gz_shuf").unwrap().chunks(),
            Some(&[2u64, 3, 2][..])
        );
        assert_eq!(
            f.dataset("/num/f64be").unwrap().datatype,
            Datatype::Float {
                size: 8,
                big_endian: true
            }
        );
        let ints: Vec<f64> = (0..1000).map(f64::from).collect();
        assert_eq!(f.read_f64("chunk/gz_only").unwrap(), ints);
        let i16s = f
            .read(&f.dataset("num/i16be").unwrap())
            .unwrap()
            .to_i64()
            .unwrap();
        assert_eq!(i16s, (-6..6).collect::<Vec<_>>());
        assert_eq!(f.read_f64("num/i8").unwrap(), [-128., 127., 0.]);
        assert_eq!(
            f.read_f64("num/u64le").unwrap(),
            [0., 1., 9223372036854775813u64 as f64]
        );
        let scalar = f.dataset("num/scalar").unwrap();
        assert!(scalar.shape.is_empty());
        assert_eq!(f.read(&scalar).unwrap().to_f64().unwrap(), [3.25]);
        let fixed = f.read(&f.dataset("text/fixstr").unwrap()).unwrap();
        assert_eq!(f.strings(&fixed).unwrap(), ["ab", "cdef", ""]);
        let var = f.read(&f.dataset("text/vstr").unwrap()).unwrap();
        assert_eq!(f.strings(&var).unwrap(), ["hello", "", "wörld"]);
        assert!(var.to_f64().is_err());
        let comp = f.read(&f.dataset("text/comp").unwrap()).unwrap();
        assert_eq!(comp.field("id").unwrap().to_i64().unwrap(), [1, -2]);
        assert_eq!(comp.field("x").unwrap().to_f64().unwrap(), [1.5, -0.25]);
        assert_eq!(comp.field("y").unwrap().to_f64().unwrap(), [2.5, 1e10]);
        assert_eq!(
            f.strings(&comp.field("name").unwrap()).unwrap(),
            ["a", "bc"]
        );
        assert!(matches!(comp.field("z"), Err(Error::NotFound(_))));
        let g = f.group("num").unwrap();
        assert_eq!(f.strings(g.attribute("units").unwrap()).unwrap(), ["m/s"]);
        assert_eq!(f.strings(g.attribute("fixed").unwrap()).unwrap(), ["fix"]);
        assert_eq!(g.attribute("vec").unwrap().to_f64().unwrap(), [1., 2., 3.]);
        let d = f.dataset("num/f64le").unwrap();
        assert_eq!(f.strings(d.attribute("note").unwrap()).unwrap(), ["x"]);
        let many = f.group("many").unwrap();
        let mut names: Vec<_> = many.links.iter().map(|(n, _)| n.clone()).collect();
        names.sort();
        assert_eq!(
            names,
            (0..8).map(|i| format!("g{i:02}")).collect::<Vec<_>>()
        );
        assert!(matches!(f.get("num/missing"), Err(Error::NotFound(_))));
        assert!(matches!(f.get("num/f64le/x"), Err(Error::Type(_))));
        assert!(matches!(f.get("/"), Ok(Object::Group(_))));
        // More than 8 links: symbol tables in superblock 0, dense storage after.
        match f.group("dense") {
            Ok(dense) => {
                assert_eq!(version, 0);
                assert_eq!(dense.links.len(), 20);
                assert_eq!(f.read_f64("dense/d13").unwrap(), [13.]);
            }
            Err(e) => assert_eq!(e, Error::Unsupported("dense link storage")),
        }
    }
}

#[test]
fn newer_superblock_is_named() {
    let mut bytes = FILES[2].0.to_vec();
    bytes[8] = 4;
    assert_eq!(
        File::parse(&bytes).err(),
        Some(Error::Unsupported("superblock version above 3"))
    );
    bytes[8] = 3;
    bytes[20] ^= 1;
    assert_eq!(
        File::parse(&bytes).err(),
        Some(Error::Checksum("superblock"))
    );
    assert_eq!(
        File::parse(b"not hdf5").err(),
        Some(Error::Signature("superblock"))
    );
}

/// Read every object reachable from the root, ignoring errors; must not panic.
fn walk(bytes: &[u8]) -> usize {
    let Ok(f) = File::parse(bytes) else { return 0 };
    let mut read = 0;
    let mut stack = vec![(String::new(), 0)];
    while let Some((path, depth)) = stack.pop() {
        if depth > 8 {
            continue;
        }
        match f.get(&path) {
            Ok(Object::Group(g)) => {
                for a in &g.attributes {
                    let _ = (a.value.to_f64(), f.strings(&a.value));
                }
                for (name, _) in g.links.iter().take(64) {
                    stack.push((format!("{path}/{name}"), depth + 1));
                }
            }
            Ok(Object::Dataset(d)) => {
                for a in &d.attributes {
                    let _ = (a.value.to_f64(), f.strings(&a.value));
                }
                if let Ok(v) = f.read(&d) {
                    read += 1;
                    let _ = (v.to_f64(), f.strings(&v));
                }
            }
            Err(_) => {}
        }
    }
    read
}

#[test]
fn truncated_and_mutated_files_are_refused_without_panic() {
    // h5py files, then files written by libhdf5 through ChOutputHDF5 (compound
    // records, global-heap strings) and the BEMIO sphere (2 MB, so truncated at 200
    // points and mutated fewer times).
    let corpus: [(&[u8], usize); 6] = [
        (FILES[0].0, 14),
        (FILES[1].0, 14),
        (FILES[2].0, 14),
        (include_bytes!("output-hdf5-cpp.FRAMES.h5"), 60),
        (include_bytes!("output-hdf5-cpp.SERIES.h5"), 40),
        (
            include_bytes!("../../data/fsi-tdpf/sphere_5.0/sphere.h5"),
            20,
        ),
    ];
    for (bytes, count) in corpus {
        assert!(walk(bytes) >= count);
        let large = bytes.len() > 1 << 20;
        let step = if large { bytes.len() / 200 } else { 97 };
        for n in (0..bytes.len()).step_by(step).chain([bytes.len() - 1]) {
            walk(&bytes[..n]);
        }
        let mut state = 0x9e3779b97f4a7c15u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };
        for _ in 0..if large { 40 } else { 400 } {
            let mut copy = bytes.to_vec();
            for _ in 0..1 + next() % 4 {
                let at = (next() as usize) % copy.len().min(8192);
                copy[at] = next() as u8;
            }
            walk(&copy);
        }
    }
    let z = inflate::deflate(&[7; 100]);
    assert_eq!(inflate::inflate(&z, 100).unwrap(), [7; 100]);
}
