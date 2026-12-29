//! Iteration order of the reference build's libstdc++ unordered maps.

/// Default growth starting with an empty map and a load factor of one.
pub(crate) const BUCKETS: [u32; 15] = [
    13, 29, 59, 127, 257, 541, 1109, 2357, 5087, 10273, 20753, 42043, 85229, 172_933, 351_061,
];

// std::hash<string> on the little-endian, 64-bit C++ reference platform.
// Evaluate in u64 even on wasm32. The bucket index is narrowed only after
// the modulo operation.
fn string_hash(s: &str) -> u64 {
    const M: u64 = 0xc6a4_a793_5bd1_e995;
    let mix = |x: u64| x ^ (x >> 47);
    let mut hash = 0xc70f_6907 ^ (s.len() as u64).wrapping_mul(M);
    let mut words = s.as_bytes().chunks_exact(8);
    for bytes in &mut words {
        let word = u64::from_le_bytes(bytes.try_into().unwrap());
        hash ^= mix(word.wrapping_mul(M)).wrapping_mul(M);
        hash = hash.wrapping_mul(M);
    }
    let tail = words.remainder();
    if !tail.is_empty() {
        let mut word = [0; 8];
        word[..tail.len()].copy_from_slice(tail);
        hash = (hash ^ u64::from_le_bytes(word)).wrapping_mul(M);
    }
    mix(mix(hash).wrapping_mul(M))
}

/// Input names must already be unique in insertion order. Each new key
/// goes to the front of its bucket and each newly occupied bucket goes
/// to the front of the map. A rehash first reinserts the old iteration
/// sequence, then inserts the new arrivals up to the next growth boundary.
pub(crate) fn string_order<'a>(names: impl Iterator<Item = &'a str>) -> Option<Vec<usize>> {
    let hashes: Vec<_> = names.map(string_hash).collect();
    let mut order = Vec::<usize>::new();
    for slots in BUCKETS {
        if order.len() == hashes.len() {
            break;
        }
        let mut buckets = vec![Vec::new(); slots as usize];
        let mut occupied = Vec::new();
        let start = order.len();
        let end = hashes.len().min(slots as usize);
        for id in order.drain(..).chain(start..end) {
            let slot = (hashes[id] % u64::from(slots)) as usize;
            if buckets[slot].is_empty() {
                occupied.push(slot);
            }
            buckets[slot].push(id);
        }
        for slot in occupied.into_iter().rev() {
            order.extend(buckets[slot].iter().rev());
        }
    }
    (order.len() == hashes.len()).then_some(order)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reference_string_hashes() {
        // std::hash<std::string> on x86_64 Linux, including zero, one
        // and two complete words and a multi-byte UTF-8 key.
        for (s, expected) in [
            ("block", 12768600265926348000),
            ("01234567", 17577775539208015928),
            ("0123456789abcdef", 10613591747391057286),
            ("café", 10840295182113356330),
            ("remote_contact_body_99", 2947984819271544817),
        ] {
            assert_eq!(string_hash(s), expected);
        }
    }
    #[test]
    fn colliding_keys_and_rehashes() {
        // Iteration indices from std::unordered_map<string,size_t>::emplace
        // for the same keys as the multi-body C++ contact replay.
        let names: Vec<_> = (0..30)
            .map(|i| match i {
                0 => "block".to_owned(),
                1 => "probe".to_owned(),
                2 => "other".to_owned(),
                _ => format!("fixed_{i}"),
            })
            .collect();
        let order = |n| string_order(names[..n].iter().map(String::as_str)).unwrap();
        assert_eq!(order(2), [1, 0]);
        assert_eq!(order(5), [3, 2, 4, 1, 0]);
        assert_eq!(order(13), [12, 11, 9, 10, 6, 7, 3, 2, 8, 5, 4, 1, 0]);
        assert_eq!(order(14), [13, 1, 4, 5, 2, 8, 3, 7, 6, 10, 9, 0, 11, 12]);
        assert_eq!(
            order(29),
            [
                27, 25, 23, 17, 14, 13, 21, 18, 1, 4, 5, 24, 22, 2, 16, 8, 3, 28, 15, 7, 6, 20, 10,
                26, 9, 19, 0, 11, 12
            ]
        );
        assert_eq!(
            order(30),
            [
                29, 12, 11, 0, 9, 26, 10, 7, 15, 3, 19, 8, 16, 28, 2, 22, 5, 20, 4, 1, 18, 21, 13,
                14, 6, 17, 23, 24, 25, 27
            ]
        );
    }
}
