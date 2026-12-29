//! Replay ChFfrfNastranLoader::Load and ChFfrfNastranModel::GetNodeIndex (ChFfrfNastranLoader.h) from
//! fea-ffrf-nastran.{bdf,f06,op4,csv,txt} (src/tests/rust/fea-ffrf-nastran.sh). The malformed variants are rebuilt
//! here with the edits of the generator.
use chrono_rs::ffrf::{
    nastran::{
        NastranFile, NastranLoader, NastranModel, MAX_OP4_BYTES, MAX_OP4_ENTRIES, MAX_TEXT_BYTES,
    },
    reduction::{Reduction, Triplets},
};

/// The loader copies every number from the files: exact equality.
const BDF: &[u8] = include_bytes!("fea-ffrf-nastran.bdf");
const F06: &[u8] = include_bytes!("fea-ffrf-nastran.f06");
const OP4: &[u8] = include_bytes!("fea-ffrf-nastran.op4");

const IDS: [i32; 5] = [7, 12, 30, 41, 55];
const FIRST_ROW: [usize; 5] = [18, 0, 24, 6, 12];
const NG: usize = 30;
/// The field codes of the generator, in order.
const NAMES: [&str; 7] = [
    "grid_ids",
    "positions",
    "M",
    "K",
    "tetrahedra",
    "element_ids",
    "node_index",
];
const GRID12: &str = "GRID    12              1.0     0.      0.\n";

fn deck(extra: &str, grid12: &str) -> String {
    format!(
        "SOL 103\nCEND\nBEGIN BULK\n$ comment line\nPARAM,PRTDOF,1\nEIGRL   1                       4\n\
         GRID    30              1.-1    0.      .5\n{grid12}GRID,55,,1.0,1.0D0,1.0\n\
         GRID    7               0.      0.      0.      \nGRID    41              0.      1.25+0  0.      \n\
         +       continued card is skipped\nSPC1    1       123     7\nPSOLID  1       11\nPSOLID,2,22\n\
         MAT1    11      2.1+5           .27     7.8-3\nMAT1,22,7.0E4,2.6E4,,2.7-3\n\
         CTETRA  101     1       7       12      30      41\nCTETRA,102,2,12,30,41,55\n{extra}ENDDATA\n"
    )
}

/// Writes the table line of one DOF in place of the default one.
type RowWriter<'a> = &'a dyn Fn(&mut String, usize);

fn table(entry: Option<RowWriter>) -> String {
    let mut s = String::from(
        "header\n DEGREE OF FREEDOM TABLE SORTED ON GRID POINT (TDOF)\n\n EXTERNAL  INTERNAL\n GRD-COMP  GRD-COMP\n NUMBER    NUMBER  G\n\n",
    );
    for i in 0..5 {
        match entry {
            Some(f) => f(&mut s, i),
            None => {
                s += &format!(
                    "    {}-1      {}-1     {}\n",
                    IDS[i],
                    i + 1,
                    FIRST_ROW[i] + 1
                );
                for c in 2..=6 {
                    s += &format!("        -{c}        -{c}     {}\n", FIRST_ROW[i] + c);
                }
            }
        }
        s += "\n";
    }
    s + " DEGREE OF FREEDOM TABLE SORTED ON INTERNAL SEQUENCE\n"
}

type Mat = Vec<Vec<f64>>;

fn nodes(mass: bool) -> Mat {
    (0..15)
        .map(|i| {
            (0..15)
                .map(|j| {
                    if mass {
                        if i == j {
                            1. + 0.25 * i as f64
                        } else {
                            0.
                        }
                    } else {
                        let (_, cos) = chrono_rs::math::turn_sin_cos(0.3 * i as f64 * j as f64);
                        cos + if i == j { 40. } else { 0. }
                    }
                })
                .collect()
        })
        .collect()
}

fn scatter(n: &Mat) -> Mat {
    let mut g = vec![vec![0.; NG]; NG];
    for a in 0..15 {
        for b in 0..15 {
            g[FIRST_ROW[a / 3] + a % 3][FIRST_ROW[b / 3] + b % 3] = n[a][b];
        }
    }
    g
}

#[derive(Clone, Copy)]
struct Op4Options {
    rows: i32,
    kind: i32,
    header_extra: usize,
    marker: i32,
    truncate: bool,
    skip_mgg: bool,
    early_end: bool,
    bad_column: bool,
}

const OPTIONS: Op4Options = Op4Options {
    rows: NG as i32,
    kind: 2,
    header_extra: 0,
    marker: 0,
    truncate: false,
    skip_mgg: false,
    early_end: false,
    bad_column: false,
};

fn op4(k: &Mat, m: &Mat, o: Op4Options) -> Vec<u8> {
    let mut out = Vec::new();
    let mut record = |ints: &[i32], name: &str, values: &[f64], extra: usize| {
        let size = (4 * ints.len() + name.len() + 8 * values.len() + extra) as i32;
        out.extend((if o.marker != 0 { o.marker } else { size }).to_le_bytes());
        ints.iter().for_each(|i| out.extend(i.to_le_bytes()));
        out.extend(name.as_bytes());
        values.iter().for_each(|v| out.extend(v.to_le_bytes()));
        out.extend(std::iter::repeat_n(b' ', extra));
        out.extend(size.to_le_bytes());
    };
    let mut list = vec![("KGG     ", k)];
    if !o.skip_mgg {
        list.push(("MGG     ", m));
    }
    for (name, matrix) in list {
        let (rows, cols) = (matrix.len(), matrix[0].len());
        record(&[cols as i32, o.rows, 1, o.kind], name, &[], o.header_extra);
        for j in 0..cols {
            if o.early_end && j == 3 {
                break;
            }
            let (mut top, mut bottom) = (0, rows - 1);
            while top < bottom && matrix[top][j] == 0. {
                top += 1;
            }
            while bottom > top && matrix[bottom][j] == 0. {
                bottom -= 1;
            }
            let values: Vec<f64> = (top..=bottom).map(|i| matrix[i][j]).collect();
            let shift = if o.bad_column && j == 2 { NG } else { 0 };
            record(
                &[
                    j as i32 + 1,
                    (top + 1 + shift) as i32,
                    2 * values.len() as i32,
                ],
                "",
                &values,
                0,
            );
        }
        if !o.early_end {
            record(&[cols as i32 + 1, 1, 2], "", &[0.], 0);
        }
    }
    if o.truncate {
        out.truncate(out.len() - 7);
    }
    out
}

fn load(bdf: &[u8], op4: &[u8], f06: &[u8]) -> Result<NastranModel, String> {
    NastranLoader::load(
        NastranFile {
            name: "v.bdf",
            bytes: bdf,
        },
        NastranFile {
            name: "v.op4",
            bytes: op4,
        },
        NastranFile {
            name: "v.f06",
            bytes: f06,
        },
    )
    .map_err(|e| e.0)
}

fn csv() -> std::collections::BTreeMap<&'static str, Vec<f64>> {
    include_str!("fea-ffrf-nastran.csv")
        .lines()
        .map(|l| {
            let (code, rest) = l.split_once(',').unwrap();
            let name = NAMES[code.parse::<usize>().unwrap()];
            let v: Vec<f64> = rest.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(v[0] as usize, v.len() - 1);
            (name, v[1..].to_vec())
        })
        .collect()
}

#[test]
fn rebuilds_the_compiled_inputs() {
    assert_eq!(deck("", GRID12).as_bytes(), BDF);
    assert_eq!(table(None).as_bytes(), F06);
    let (k, m) = (scatter(&nodes(false)), scatter(&nodes(true)));
    assert_eq!(op4(&k, &m, OPTIONS), OP4);
}

#[test]
fn replays_the_compiled_model() {
    let model = load(BDF, OP4, F06).unwrap();
    let e = csv();
    assert_eq!(
        model
            .grid_ids
            .iter()
            .map(|&i| f64::from(i))
            .collect::<Vec<_>>(),
        e["grid_ids"]
    );
    let positions: Vec<f64> = model
        .positions
        .iter()
        .flat_map(|p| [p.x, p.y, p.z])
        .collect();
    assert_eq!(positions, e["positions"]);
    let flat = |t: &[(usize, usize, f64)]| {
        t.iter()
            .flat_map(|&(r, c, v)| [r as f64, c as f64, v])
            .collect::<Vec<_>>()
    };
    assert_eq!(flat(&model.m), e["M"]);
    assert_eq!(flat(&model.k), e["K"]);
    let tets: Vec<f64> = model
        .tetrahedra
        .iter()
        .flat_map(|t| {
            t.nodes
                .iter()
                .map(|&n| f64::from(n))
                .chain([t.young_modulus, t.poisson_ratio])
                .collect::<Vec<_>>()
        })
        .collect();
    assert_eq!(tets, e["tetrahedra"]);
    assert_eq!(
        model
            .element_ids
            .iter()
            .map(|&i| f64::from(i))
            .collect::<Vec<_>>(),
        e["element_ids"]
    );
    let index: Vec<f64> = [7, 41, 55]
        .iter()
        .map(|&g| f64::from(model.get_node_index(g).unwrap()))
        .collect();
    assert_eq!(index, e["node_index"]);
    assert_eq!(model.size(), 15);
    // The loaded matrices enter the reduction as they are; these test matrices do not annihilate rigid motions.
    let error = Reduction::build_from_matrices(
        &model.positions,
        Triplets {
            size: model.size(),
            entries: &model.m,
        },
        Triplets {
            size: model.size(),
            entries: &model.k,
        },
        &[0, 1, 2],
        0,
        false,
        &model.tetrahedra,
    )
    .unwrap_err();
    assert!(
        error.0.starts_with("FFRF stiffness does not annihilate"),
        "{error}"
    );
}

#[test]
fn rejects_malformed_files_as_compiled() {
    let expected: Vec<(&str, &str)> = include_str!("fea-ffrf-nastran.txt")
        .lines()
        .map(|l| l.split_once('\t').unwrap())
        .collect();
    let (k, m) = (scatter(&nodes(false)), scatter(&nodes(true)));
    let base = deck("", GRID12);
    let f06 = table(None);
    let op = op4(&k, &m, OPTIONS);
    let with = |edit: fn(&mut Op4Options)| {
        let mut o = OPTIONS;
        edit(&mut o);
        op4(&k, &m, o)
    };
    let mut nan = k.clone();
    nan[FIRST_ROW[2] + 4][FIRST_ROW[2] + 4] = f64::NAN;
    let mut rotational = k.clone();
    rotational[FIRST_ROW[1] + 3][FIRST_ROW[1] + 3] = 1.;
    let corner = |a: &Mat| a[..24].iter().map(|r| r[..24].to_vec()).collect::<Mat>();
    let second_table = format!(
        "{} DEGREE OF FREEDOM TABLE SORTED ON GRID POINT\n    7-1      1-1     19\n",
        &f06[..f06.rfind(" DEGREE").unwrap()]
    );
    let scalar = table(Some(&|s: &mut String, i| {
        *s += &format!(
            "    {}-0      {}-0     {}\n",
            IDS[i],
            i + 1,
            FIRST_ROW[i] + 1
        );
    }));
    let missing = table(Some(&|s: &mut String, i| {
        *s += &format!(
            "    {}-1      {}-1     {}\n",
            IDS[i],
            i + 1,
            FIRST_ROW[i] + 1
        );
        for c in 2..=(if i == 2 { 5 } else { 6 }) {
            *s += &format!("        -{c}        -{c}     {}\n", FIRST_ROW[i] + c);
        }
    }));
    let cases: Vec<(&str, String, Vec<u8>, String)> = vec![
        (
            "card_rbe2",
            deck("RBE2    1       7       123     12\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "grid_cp",
            deck("", "GRID    12      3       1.0     0.      0.\n"),
            op.clone(),
            f06.clone(),
        ),
        (
            "grid_superelement",
            deck(
                "",
                "GRID    12              1.0     0.      0.              0       5\n",
            ),
            op.clone(),
            f06.clone(),
        ),
        (
            "wtmass",
            deck("PARAM,WTMASS,0.00259\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "ctetra10",
            deck("CTETRA,103,1,7,12,30,41,55\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "mat1_one",
            deck("MAT1,33,2.0+5\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "bad_real",
            deck("", "GRID    12              1.2.3   0.      0.\n"),
            op.clone(),
            f06.clone(),
        ),
        (
            "bad_integer",
            deck("", "GRID    12x             1.0     0.      0.\n"),
            op.clone(),
            f06.clone(),
        ),
        (
            "tab",
            deck("", "GRID\t12\t\t1.0\t0.\t0.\n"),
            op.clone(),
            f06.clone(),
        ),
        (
            "repeated_grid",
            deck(GRID12, GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "no_bulk",
            "SOL 103\nCEND\nGRID,1,,0.,0.,0.\n".into(),
            op.clone(),
            f06.clone(),
        ),
        (
            "no_property",
            deck("CTETRA,104,9,7,12,30,41\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "unknown_grid",
            deck("CTETRA,105,1,7,12,30,99\n", GRID12),
            op.clone(),
            f06.clone(),
        ),
        (
            "f06_no_table",
            base.clone(),
            op.clone(),
            "header\nno table here\n".into(),
        ),
        ("f06_second_table", base.clone(), op.clone(), second_table),
        ("f06_scalar", base.clone(), op.clone(), scalar),
        ("f06_missing", base.clone(), op.clone(), missing),
        (
            "op4_truncated",
            base.clone(),
            with(|o| o.truncate = true),
            f06.clone(),
        ),
        (
            "op4_marker",
            base.clone(),
            with(|o| o.marker = -8),
            f06.clone(),
        ),
        (
            "op4_header",
            base.clone(),
            with(|o| o.header_extra = 4),
            f06.clone(),
        ),
        (
            "op4_sparse",
            base.clone(),
            with(|o| o.rows = -(NG as i32)),
            f06.clone(),
        ),
        (
            "op4_single",
            base.clone(),
            with(|o| o.kind = 1),
            f06.clone(),
        ),
        (
            "op4_column",
            base.clone(),
            with(|o| o.bad_column = true),
            f06.clone(),
        ),
        (
            "op4_early_end",
            base.clone(),
            with(|o| o.early_end = true),
            f06.clone(),
        ),
        (
            "op4_no_mgg",
            base.clone(),
            with(|o| o.skip_mgg = true),
            f06.clone(),
        ),
        ("op4_nan", base.clone(), op4(&nan, &m, OPTIONS), f06.clone()),
        (
            "op4_rotational",
            base.clone(),
            op4(&rotational, &m, OPTIONS),
            f06.clone(),
        ),
        (
            "op4_size",
            base.clone(),
            op4(&corner(&k), &corner(&m), OPTIONS),
            f06.clone(),
        ),
    ];
    assert_eq!(cases.len() + 1, expected.len());
    for ((label, b, o, f), (e_label, text)) in cases.iter().zip(&expected) {
        assert_eq!(label, e_label);
        let actual =
            load(b.as_bytes(), o, f.as_bytes()).map_or_else(|e| e, |_| "no exception".to_owned());
        assert_eq!(actual, *text, "{label}");
    }
    let model = load(BDF, OP4, F06).unwrap();
    assert_eq!(expected.last().unwrap().0, "node_index_unknown");
    assert_eq!(
        model.get_node_index(8).unwrap_err().0,
        expected.last().unwrap().1
    );
}

#[test]
fn reads_a_file_at_the_size_limit_and_refuses_one_above() {
    // A deck of exactly the limit: the base deck padded with comment lines.
    let mut bdf = deck("", GRID12).into_bytes();
    let pad = MAX_TEXT_BYTES - bdf.len();
    let mut padded = b"$".repeat(pad - 1);
    padded.push(b'\n');
    padded.extend_from_slice(&bdf);
    assert_eq!(padded.len(), MAX_TEXT_BYTES);
    let model = load(&padded, OP4, F06).unwrap();
    assert_eq!(model, load(BDF, OP4, F06).unwrap());
    padded.insert(0, b'$');
    let error = load(&padded, OP4, F06).unwrap_err();
    assert_eq!(
        error,
        format!(
            "Nastran file v.bdf has {} bytes, above the limit {MAX_TEXT_BYTES} of this port",
            MAX_TEXT_BYTES + 1
        )
    );
    // The OUTPUT4 limit: one byte above it is refused before any record is read.
    let big = vec![0; MAX_OP4_BYTES + 1];
    assert!(load(BDF, &big, F06)
        .unwrap_err()
        .contains("above the limit"));
    bdf.clear();
    assert!(load(&bdf, OP4, F06).unwrap_err().contains("no BEGIN BULK"));
}

/// A dense OUTPUT4 matrix `KGG` of size n: one column record per column, the first `nonzero` values in column order
/// are 1 and the rest 0.
fn dense_kgg(n: usize, nonzero: usize) -> Vec<u8> {
    fn record(out: &mut Vec<u8>, body: &[u8]) {
        let size = (body.len() as i32).to_le_bytes();
        out.extend_from_slice(&size);
        out.extend_from_slice(body);
        out.extend_from_slice(&size);
    }
    let int = |v: usize| (v as i32).to_le_bytes();
    let mut out = Vec::new();
    let mut head = [int(n), int(n), int(1), int(2)].concat();
    head.extend_from_slice(b"KGG     ");
    record(&mut out, &head);
    for col in 0..n {
        let mut body = [int(col + 1), int(1), int(2 * n)].concat();
        for row in 0..n {
            let value: f64 = if col * n + row < nonzero { 1. } else { 0. };
            body.extend_from_slice(&value.to_le_bytes());
        }
        record(&mut out, &body);
    }
    record(&mut out, &[int(n + 1), int(1), int(0)].concat());
    out
}

/// The OUTPUT4 reader stores at most MAX_OP4_ENTRIES nonzero entries over all its matrices, so that a file within the
/// byte limit cannot make the sparse maps outgrow the memory of a WebAssembly instance (about 30 bytes per stored
/// entry; a 32 MiB file of nonzero doubles holds four million). The cap still admits the dense translational K and M
/// of the largest model of the reduction (2 x 512^2 = 2^19).
#[test]
fn bounds_the_stored_output4_entries() {
    assert_eq!(MAX_OP4_ENTRIES, 2 * 512 * 512);
    let n = 1024;
    // At the cap the file is read; it then lacks MGG.
    let at = dense_kgg(n, MAX_OP4_ENTRIES);
    assert!(at.len() <= MAX_OP4_BYTES);
    assert_eq!(
        load(BDF, &at, F06).unwrap_err(),
        "OUTPUT4 file v.op4 lacks KGG or MGG; export both (OUTPUT4 KGG,MGG,,,//-1/21)"
    );
    let above = dense_kgg(n, MAX_OP4_ENTRIES + 1);
    assert_eq!(
        load(BDF, &above, F06).unwrap_err(),
        format!("OUTPUT4 file v.op4 has more than {MAX_OP4_ENTRIES} nonzero entries, above the limit of this port")
    );
}

/// A rotational entry of KGG is roundoff when it is within 1e-12 of the largest entry (ChFfrfNastranLoader.cpp:320):
/// 1e-13 of it is dropped and the model is the base model, 1e-9 of it is refused with the compiled message.
#[test]
fn drops_only_roundoff_on_rotational_components() {
    let expected: std::collections::BTreeMap<&str, &str> = include_str!("fea-ffrf-nastran.txt")
        .lines()
        .map(|l| l.split_once('\t').unwrap())
        .collect();
    let (k, m) = (scatter(&nodes(false)), scatter(&nodes(true)));
    let scale = k.iter().flatten().fold(0_f64, |s, v| s.max(v.abs()));
    let (bdf, f06) = (deck("", GRID12), table(None));
    let base = load(bdf.as_bytes(), &op4(&k, &m, OPTIONS), f06.as_bytes()).unwrap();
    let with = |fraction: f64| {
        let mut edited = k.clone();
        edited[FIRST_ROW[1] + 3][FIRST_ROW[1] + 3] = fraction * scale;
        load(bdf.as_bytes(), &op4(&edited, &m, OPTIONS), f06.as_bytes())
    };
    assert_eq!(with(1e-13).unwrap(), base);
    assert_eq!(with(1e-9).unwrap_err(), expected["op4_rotational"]);
}

/// The F06 file at MAX_TEXT_BYTES is read and one byte more is refused; an OUTPUT4 file of exactly MAX_OP4_BYTES is
/// read (it then fails on its content, not on its size).
#[test]
fn reads_the_f06_and_output4_files_at_their_limits() {
    let mut padded = F06.to_vec();
    padded.resize(MAX_TEXT_BYTES - 1, b' ');
    padded.push(b'\n');
    assert_eq!(padded.len(), MAX_TEXT_BYTES);
    assert_eq!(
        load(BDF, OP4, &padded).unwrap(),
        load(BDF, OP4, F06).unwrap()
    );
    padded.push(b'\n');
    assert_eq!(
        load(BDF, OP4, &padded).unwrap_err(),
        format!(
            "Nastran file v.f06 has {} bytes, above the limit {MAX_TEXT_BYTES} of this port",
            MAX_TEXT_BYTES + 1
        )
    );
    let at = vec![0; MAX_OP4_BYTES];
    let error = load(BDF, &at, F06).unwrap_err();
    assert!(!error.contains("above the limit"), "{error}");
    assert!(error.starts_with("OUTPUT4 file v.op4"), "{error}");
}
