//! SynLog against the C++ functions (synchrono-log.csv,
//! src/tests/rust/synchrono-log.sh): the prefix before SetLogNodeID and after
//! each id set, compared byte for byte.
use chrono_rs::synchrono::log::SynLog;

#[test]
fn prefix_equals_the_cpp_synlog() {
    let rows: Vec<Vec<i64>> = include_str!("synchrono-log.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 6);
    let mut log = SynLog::new();
    for r in &rows {
        if r[1] != -2 {
            log.set_log_node_id(i32::try_from(r[1]).unwrap());
            assert_eq!(log.node_id(), Some(r[1] as i32));
        } else {
            assert_eq!(log.node_id(), None);
        }
        let expected: Vec<u8> = r[2..].iter().map(|&b| b as u8).collect();
        assert_eq!(log.prefix().as_bytes(), &expected[..], "case {}", r[0]);
        assert_eq!(
            log.line("text").as_bytes(),
            [&expected[..], b"text"].concat()
        );
    }
}
