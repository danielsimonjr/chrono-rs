//! Offset transfer, assembly and ChLinkDistance legacy RHS bookkeeping.
#[path = "common/distance_constraints.rs"]
mod distance_constraints;
use distance_constraints::{fixture, near};

#[test]
fn descriptor_matches_chsystem() {
    let mut rows = include_str!("distance-descriptor.csv").lines();
    let mut peak = 0f64;
    let mut distinct = 0;
    for model in 0..3 {
        let mut sys = fixture(model);
        for stage in 0..4 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 162);
            assert_eq!(&row[..2], &[model as f64, stage as f64]);
            let (ov, ol) = (row[2] as usize, row[3] as usize);
            let clamp = (row[5] >= 0.).then_some(row[5]);
            sys.state_scatter(&row[7..21], &[0.; 12], 0.).unwrap();
            let mut d = sys
                .int_to_descriptor(
                    ov,
                    &row[21..38],
                    &row[38..55],
                    ol,
                    &row[55..62],
                    &row[62..69],
                )
                .unwrap();
            assert_eq!((d.active_dofs(), d.active_constraints()), (12, 3));
            assert_eq!((d.variables().len(), d.constraints().len()), (3, 3));
            assert!(d.variables()[1].is_disabled());
            assert_eq!(d.variables()[2].offset(), 6);
            assert!(d.constraints()[0].jacobian[1].iter().any(|&v| v != 0.));
            let input = d.unknowns();
            near(&input, &row[69..84], 1e-14);
            near(&d.rhs(1.).unwrap(), &row[84..99], 1e-14);
            peak = peak.max(near(&d.product(&input).unwrap(), &row[99..114], 2e-14));
            let mut modern = d.biases();
            sys.load_constraint_c(&mut modern, row[4], clamp).unwrap();
            sys.constraints_bi_load_c(&mut d, row[4], clamp).unwrap();
            peak = peak.max(near(&d.biases(), &row[114..117], 2e-14));
            if modern != d.biases() {
                distinct += 1;
                assert_ne!(model, 0);
            }
            sys.constraints_bi_reset(&mut d).unwrap();
            near(&d.biases(), &row[117..120], 1e-14);
            assert_eq!(d.unknowns(), input);
            d.set_unknowns(&row[120..135], 1.).unwrap();
            let mut v = [-9.; 17];
            let mut l = [-8.; 7];
            sys.int_from_descriptor(&d, ov, &mut v, ol, &mut l).unwrap();
            near(&v, &row[135..152], 1e-14);
            near(&l, &row[152..159], 1e-14);
            sys.constraints_fetch_reactions(&d, row[6]).unwrap();
            near(&sys.state_gather_reactions().unwrap(), &row[159..], 1e-14);
        }
    }
    assert!(rows.next().is_none() && distinct > 0);
    println!("12 descriptor transfers, {distinct} legacy clamp differences, peak error {peak:e}");
}

#[test]
fn bad_offsets_and_changed_layout_preserve_outputs() {
    let mut sys = fixture(0);
    let mut d = sys
        .int_to_descriptor(0, &[1.; 12], &[0.; 12], 0, &[1.; 3], &[2.; 3])
        .unwrap();
    assert!(sys
        .int_to_descriptor(usize::MAX, &[0.; 12], &[0.; 12], 0, &[1.; 3], &[2.; 3])
        .is_err());
    let mut v = [9.; 12];
    let mut l = [8.; 3];
    assert!(sys.int_from_descriptor(&d, 0, &mut v, 1, &mut l).is_err());
    assert_eq!(v, [9.; 12]);
    assert_eq!(l, [8.; 3]);
    assert!(sys.constraints_bi_load_c(&mut d, 1., Some(-1.)).is_err());
    assert!(d.set_biases(&[0., 1., f64::NAN]).is_err());
    sys.set_distance_endpoint(0, 0, chrono_rs::math::Vec3::Y, true)
        .unwrap();
    assert!(sys.constraints_bi_reset(&mut d).is_err());
    assert_eq!(d.biases(), [2.; 3]);
    assert!(sys.constraints_fetch_reactions(&d, 1.).is_err());
    assert!(sys.distance_reaction(0).is_none());
}
