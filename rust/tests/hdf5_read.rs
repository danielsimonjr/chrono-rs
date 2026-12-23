//! HDF5 reader against files that h5py 3.10 (HDF5 2.0) wrote with libver earliest
//! (superblock 0), v108 (superblock 2) and v110 (superblock 3); see
//! src/tests/rust/hdf5-utils.sh, which writes them. Values are known in closed form,
//! so they compare exactly. Then truncated and mutated copies must fail without a panic.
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
    // Python zlib.compress(bytes([7] * 100)).
    let z = [
        0x78, 0x9c, 0x63, 0x67, 0xa7, 0x3d, 0x00, 0x00, 0x8a, 0x7a, 0x02, 0xbd,
    ];
    assert_eq!(inflate::inflate(&z, 100).unwrap(), [7; 100]);
}

/// Replace the only occurrence of `from` in `bytes`.
fn patch(bytes: &mut [u8], from: &[u8], to: &[u8]) {
    let at: Vec<usize> = (0..=bytes.len() - from.len())
        .filter(|&i| bytes[i..i + from.len()] == *from)
        .collect();
    assert_eq!(at.len(), 1, "pattern occurs {} times", at.len());
    bytes[at[0]..at[0] + to.len()].copy_from_slice(to);
}

const F64_TYPE: [u8; 20] = [
    0x11, 0x20, 0x3f, 0, 8, 0, 0, 0, 0, 0, 64, 0, 52, 11, 0, 52, 0xff, 3, 0, 0,
];
const VLEN_STRING_TYPE: [u8; 20] = [
    0x19, 1, 0, 0, 16, 0, 0, 0, 0x10, 0, 0, 0, 1, 0, 0, 0, 0, 0, 8, 0,
];

/// A writer file whose data set `d` holds `count` variable-length string references,
/// each to object `index` of the first global heap collection (address 96), with
/// `strings` strings of `length` bytes in that collection.
fn string_references(count: usize, strings: usize, length: usize, index: u32) -> Vec<u8> {
    let mut w = chrono_rs::hdf5::write::Writer::new();
    for k in 0..strings {
        w.attribute_str("/", &format!("s{k}"), &"x".repeat(length))
            .unwrap();
    }
    let mut reference = (length as u32).to_le_bytes().to_vec();
    reference.extend(96u64.to_le_bytes());
    reference.extend(index.to_le_bytes());
    let values: Vec<f64> = (0..2 * count)
        .map(|i| f64::from_le_bytes(reference[8 * (i % 2)..8 * (i % 2) + 8].try_into().unwrap()))
        .collect();
    w.create_f64("d", &[2 * count as u64], &values).unwrap();
    let mut bytes = w.finish();
    patch(&mut bytes, &F64_TYPE, &VLEN_STRING_TYPE);
    let mut space = vec![1, 1, 0, 0, 0, 0, 0, 0];
    space.extend((2 * count as u64).to_le_bytes());
    let mut shape = space[..8].to_vec();
    shape.extend((count as u64).to_le_bytes());
    patch(&mut bytes, &space, &shape);
    bytes
}

#[test]
fn shared_string_references_stay_within_the_data_limit() {
    // 2000 references to one 64 KiB string would decode to 125 MiB of text.
    let bytes = string_references(2000, 1, 1 << 16, 1);
    let f = File::parse(&bytes).unwrap();
    let set = f.dataset("d").unwrap();
    assert!(matches!(f.read(&set), Err(Error::Limit(_))));
    // The same references to a short string decode.
    let bytes = string_references(2000, 1, 3, 1);
    let f = File::parse(&bytes).unwrap();
    let value = f.read(&f.dataset("d").unwrap()).unwrap();
    let strings = f.strings(&value).unwrap();
    assert_eq!(strings.len(), 2000);
    assert!(strings.iter().all(|s| s == "xxx"));
}

#[test]
fn unallocated_data_sets_stay_within_the_data_limit() {
    // A 33 KiB file declares 20 MiB of doubles without storage (fill value): one
    // call would allocate them, and 8 bytes per element again for `to_f64`.
    let mut w = chrono_rs::hdf5::write::Writer::new();
    w.attribute_str("/", "padding", &"p".repeat(1 << 15))
        .unwrap();
    w.create_f64("d", &[0], &[]).unwrap();
    let mut bytes = w.finish();
    let n = 20u64 << 17;
    patch(
        &mut bytes,
        &[1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        &[&[1, 1, 0, 0, 0, 0, 0, 0][..], &n.to_le_bytes()].concat(),
    );
    let f = File::parse(&bytes).unwrap();
    let set = f.dataset("d").unwrap();
    assert_eq!(set.shape, [n]);
    assert!(matches!(f.read(&set), Err(Error::Limit(_))));
    patch(&mut bytes, &n.to_le_bytes(), &(1u64 << 20).to_le_bytes());
    let f = File::parse(&bytes).unwrap();
    assert_eq!(f.read_f64("d").unwrap(), vec![0.; 1 << 20]);
}

#[test]
fn string_references_are_resolved_in_linear_time() {
    // 200000 references to the last of 20000 objects of one collection: scanning the
    // collection for each reference takes 4e9 steps.
    // The work is counted: the read and the strings visit all references, and the one collection is indexed
    // once, so each reference is one lookup in its index.
    let bytes = string_references(200_000, 20_000, 1, 20_000);
    let f = File::parse(&bytes).unwrap();
    assert_eq!(f.indexed_heaps(), (0, 0));
    let value = f.read(&f.dataset("d").unwrap()).unwrap();
    let (collections, size) = f.indexed_heaps();
    assert_eq!(collections, 1);
    assert!(size > 0 && size < bytes.len());
    let strings = f.strings(&value).unwrap();
    assert_eq!(strings.len(), 200_000);
    assert!(strings.iter().all(|s| s == "x"));
    assert_eq!(f.indexed_heaps(), (1, size));
}

/// Jenkins lookup3 `hashlittle` with seed 0, the checksum of version 2 structures.
fn lookup3(key: &[u8]) -> u32 {
    let mut a = 0xdeadbeefu32.wrapping_add(key.len() as u32);
    let (mut b, mut c) = (a, a);
    let word = |s: &[u8]| {
        let mut w = [0u8; 4];
        w[..s.len()].copy_from_slice(s);
        u32::from_le_bytes(w)
    };
    let mut rest = key;
    while rest.len() > 12 {
        a = a.wrapping_add(word(&rest[0..4]));
        b = b.wrapping_add(word(&rest[4..8]));
        c = c.wrapping_add(word(&rest[8..12]));
        a = a.wrapping_sub(c) ^ c.rotate_left(4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c) ^ c.rotate_left(16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(4);
        b = b.wrapping_add(a);
        rest = &rest[12..];
    }
    if rest.is_empty() {
        return c;
    }
    a = a.wrapping_add(word(&rest[..rest.len().min(4)]));
    if rest.len() > 4 {
        b = b.wrapping_add(word(&rest[4..rest.len().min(8)]));
    }
    if rest.len() > 8 {
        c = c.wrapping_add(word(&rest[8..]));
    }
    c = (c ^ b).wrapping_sub(b.rotate_left(14));
    a = (a ^ c).wrapping_sub(c.rotate_left(11));
    b = (b ^ a).wrapping_sub(a.rotate_left(25));
    c = (c ^ b).wrapping_sub(b.rotate_left(16));
    a = (a ^ c).wrapping_sub(c.rotate_left(4));
    b = (b ^ a).wrapping_sub(a.rotate_left(14));
    (c ^ b).wrapping_sub(b.rotate_left(24))
}

/// A writer file whose one-element data set `d` uses a fixed-array chunk index with
/// `count` entries of `entry` bytes (version 4 layout, chunks of one element).
fn fixed_array(count: u64, entry: u8, page_bits: u8) -> Vec<u8> {
    let mut w = chrono_rs::hdf5::write::Writer::new();
    w.create_f64("d", &[1], &[0.5]).unwrap();
    let mut bytes = w.finish();
    let header = bytes.len() as u64;
    let mut layout = vec![4, 2, 0, 2, 1, 1, 8, 3, page_bits];
    layout.extend(header.to_le_bytes());
    layout.resize(24, 0);
    // The version 3 contiguous layout: message type 8 of 24 bytes.
    let at = (0..bytes.len() - 10)
        .find(|&i| bytes[i..i + 10] == [8, 0, 24, 0, 0, 0, 0, 0, 3, 1])
        .unwrap();
    bytes[at + 8..at + 32].copy_from_slice(&layout);
    let mut fahd = b"FAHD".to_vec();
    fahd.extend([0, 0, entry, page_bits]);
    fahd.extend(count.to_le_bytes());
    fahd.extend((header + 28).to_le_bytes());
    fahd.extend(lookup3(&fahd).to_le_bytes());
    let mut fadb = b"FADB".to_vec();
    fadb.extend([0, 0]);
    fadb.extend(header.to_le_bytes());
    let data = 96u64; // any address: the entries are refused before they are read
    for _ in 0..count.min(4) {
        fadb.extend(data.to_le_bytes());
        fadb.resize(fadb.len() + usize::from(entry).saturating_sub(8), 0);
    }
    fadb.extend(lookup3(&fadb).to_le_bytes());
    bytes.extend(fahd);
    bytes.extend(fadb);
    bytes
}

#[test]
fn fixed_array_entries_have_the_size_of_an_address() {
    // Entries of 0 bytes passed `count * entry <= file length` for any count, and
    // the index allocated `count` entries before reading them.
    let bytes = fixed_array(1 << 40, 0, 64);
    let f = File::parse(&bytes).unwrap();
    let set = f.dataset("d").unwrap();
    assert_eq!(set.chunks(), Some(&[1u64][..]));
    assert!(matches!(f.read(&set), Err(Error::Format(_))));
    // An unfiltered entry is one address.
    let f2 = fixed_array(1, 9, 10);
    let f2 = File::parse(&f2).unwrap();
    assert!(matches!(
        f2.read(&f2.dataset("d").unwrap()),
        Err(Error::Format(_))
    ));
    // A valid index of one entry reads the double at address 96 of the file.
    let ok = fixed_array(1, 8, 10);
    let f3 = File::parse(&ok).unwrap();
    let expected = f64::from_le_bytes(ok[96..104].try_into().unwrap());
    assert_eq!(f3.read_f64("d").unwrap(), [expected]);
}

#[test]
fn group_link_names_stay_within_their_heap() {
    // 300 links whose names run into each other: each name is copied up to the end
    // of the 1.2 MiB name heap, 180 MiB in all.
    let mut w = chrono_rs::hdf5::write::Writer::new();
    for k in 0..300 {
        w.create_group(&format!("{k:04}{}", "n".repeat(4092)))
            .unwrap();
    }
    let mut bytes = w.finish();
    let f = File::parse(&bytes).unwrap();
    assert_eq!(f.group("/").unwrap().links.len(), 300);
    let heaps: Vec<usize> = (0..bytes.len() - 4)
        .filter(|&i| &bytes[i..i + 4] == b"HEAP")
        .collect();
    let field =
        |b: &[u8], at: usize| u64::from_le_bytes(b[at..at + 8].try_into().unwrap()) as usize;
    let root = *heaps.iter().max_by_key(|&&h| field(&bytes, h + 8)).unwrap();
    let (size, data) = (field(&bytes, root + 8), field(&bytes, root + 24));
    for b in &mut bytes[data + 8..data + size] {
        if *b == 0 {
            *b = b'a';
        }
    }
    let f = File::parse(&bytes).unwrap();
    assert!(matches!(f.group("/"), Err(Error::Limit(_))));
}

/// A writer file whose data set `d` of `shape` doubles is chunked by `chunk` with a
/// version 1 B-tree leaf of one entry per origin, every entry naming the same stored
/// chunk of zeros.
fn chunk_tree(shape: &[u64], chunk: &[u32], origins: &[Vec<u64>]) -> Vec<u8> {
    let mut w = chrono_rs::hdf5::write::Writer::new();
    let n: u64 = shape.iter().product();
    w.create_f64("d", shape, &vec![0.; n as usize]).unwrap();
    let mut bytes = w.finish();
    let chunk_bytes = 8 * chunk.iter().map(|&c| c as usize).product::<usize>();
    let stored = bytes.len() as u64;
    bytes.resize(bytes.len() + chunk_bytes, 0);
    let tree = bytes.len() as u64;
    let mut layout = vec![3, 2, chunk.len() as u8 + 1];
    layout.extend(tree.to_le_bytes());
    for c in chunk.iter().chain([&8]) {
        layout.extend(c.to_le_bytes());
    }
    layout.resize(24, 0);
    let at = (0..bytes.len() - 10)
        .find(|&i| bytes[i..i + 10] == [8, 0, 24, 0, 0, 0, 0, 0, 3, 1])
        .unwrap();
    bytes[at + 8..at + 32].copy_from_slice(&layout);
    bytes.extend(b"TREE");
    bytes.extend([1, 0]);
    bytes.extend((origins.len() as u16).to_le_bytes());
    bytes.extend([0xff; 16]);
    for origin in origins.iter().chain([&vec![0; chunk.len()]]) {
        bytes.extend((chunk_bytes as u32).to_le_bytes());
        bytes.extend(0u32.to_le_bytes());
        for o in origin.iter().chain([&0]) {
            bytes.extend(o.to_le_bytes());
        }
        bytes.extend(stored.to_le_bytes());
    }
    bytes
}

#[test]
fn chunks_are_decoded_once_and_within_the_data_limit() {
    // 2000 entries for the one chunk of a one-element data set: the 1 MiB chunk was
    // copied 2000 times.
    let bytes = chunk_tree(&[1], &[1 << 17], &vec![vec![0]; 2000]);
    let f = File::parse(&bytes).unwrap();
    let r = f.read(&f.dataset("d").unwrap());
    assert!(matches!(r, Err(Error::Format(_))), "{r:?}");
    // 2000 rows chunked by 1 x 2^17: every chunk is 1 MiB for 8 bytes of data, 2 GiB
    // decoded for 16 KiB.
    let origins: Vec<Vec<u64>> = (0..2000).map(|k| vec![k, 0]).collect();
    let bytes = chunk_tree(&[2000, 1], &[1, 1 << 17], &origins);
    let f = File::parse(&bytes).unwrap();
    assert!(matches!(
        f.read(&f.dataset("d").unwrap()),
        Err(Error::Limit(_))
    ));
    // The same index with small chunks decodes.
    let bytes = chunk_tree(&[2000, 1], &[1, 4], &origins);
    let f = File::parse(&bytes).unwrap();
    assert_eq!(f.read_f64("d").unwrap(), vec![0.; 2000]);
}

#[test]
fn object_header_continuations_may_not_overlap() {
    // The root header continues into a block of 4000 continuation messages, the
    // message at byte 24 k naming the rest of the block from there. Each block then
    // lists the later ones again: 8 million pending blocks before the cycle limit.
    let mut w = chrono_rs::hdf5::write::Writer::new();
    w.attribute_f64("/", "a", 1.).unwrap();
    let mut bytes = w.finish();
    let block = bytes.len() as u64;
    let n = 4000u64;
    let message = |at: u64| {
        let mut m = vec![0x10, 0, 16, 0, 0, 0, 0, 0];
        m.extend((block + 24 * at).to_le_bytes());
        m.extend((24 * (n - at)).to_le_bytes());
        m
    };
    let at = (0..bytes.len() - 12)
        .find(|&i| bytes[i..i + 2] == [0x0c, 0] && bytes[i + 8..i + 12] == [1, 0, 2, 0])
        .unwrap();
    // Keep the message size: only the type and the first 16 data bytes change.
    bytes[at] = 0x10;
    bytes[at + 8..at + 24].copy_from_slice(&message(0)[8..]);
    for k in 1..n {
        bytes.extend(message(k));
    }
    bytes.extend([0; 24]);
    // The size bound stops the read: the first two blocks together are longer than the file. Without it the
    // reader would queue millions of pending blocks and end with the cycle error instead.
    assert!(24 * (2 * n - 1) > bytes.len() as u64 && 24 * n < bytes.len() as u64);
    let f = File::parse(&bytes).unwrap();
    assert_eq!(
        f.group("/").err(),
        Some(Error::Format("object header continuations overlap"))
    );
}
