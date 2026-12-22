//! Original ChSystemNSC + ChLinkDistance columns and finite differences.
#[path = "common/distance_constraints.rs"]
mod distance_constraints;
use chrono_rs::{joints::Mode, physics::System};
use distance_constraints::{fixture, near};

#[test]
fn jacobian_residuals_and_bias() {
    let mut count = 0;
    let mut worst = 0f64;
    for line in include_str!("distance-constraints.csv").lines() {
        let row: Vec<_> = line.split(',').map(|v| v.parse::<f64>().unwrap()).collect();
        assert_eq!(row.len(), 128);
        let model = row[0] as usize;
        let mut sys = fixture(model);
        let (scale, clamp, h, time) = (row[2], (row[3] >= 0.).then_some(row[3]), row[4], row[5]);
        sys.state_scatter(&row[6..20], &row[20..32], time).unwrap();
        let before = sys.checkpoint().unwrap();
        let rows = sys.load_constraint_jacobians().unwrap();
        assert_eq!(rows.len(), 3);
        let mut columns = [0.; 36];
        for (i, constraint) in rows.into_iter().enumerate() {
            let sign = if constraint.mode == Mode::MaxDistance {
                -1.
            } else {
                1.
            };
            let length = [1.5, 2.125, 2.25][i];
            near(
                &[constraint.gap, constraint.distance],
                &[row[62 + i], length + sign * row[62 + i]],
                2e-14,
            );
            for (j, v) in constraint.jacobian {
                columns[j * 3 + i] = v;
            }
        }
        near(&columns, &row[92..], 2e-14);
        let (w, lambda, qc) = (&row[32..44], &row[44..47], &row[47..50]);
        let mut q = qc.to_vec();
        sys.load_constraint_c(&mut q, scale, clamp).unwrap();
        near(&q, &row[65..68], 2e-14);
        q.copy_from_slice(qc);
        sys.load_constraint_ct(&mut q, scale).unwrap();
        near(&q, &row[68..71], 2e-14);
        sys.load_constraint_cqv(&mut q, w, scale).unwrap();
        near(&q, &row[71..74], 2e-14);
        let mut r = row[50..62].to_vec();
        sys.load_residual_cql(&mut r, lambda, scale).unwrap();
        near(&r, &row[74..86], 2e-14);
        let lhs: f64 = (0..3).map(|i| lambda[i] * (q[i] - qc[i])).sum();
        let rhs: f64 = (0..12).map(|i| w[i] * (r[i] - row[50 + i])).sum();
        near(&[lhs], &[rhs], 2e-14);
        for (ahead, expected) in [(false, &row[86..89]), (true, &row[89..92])] {
            q.copy_from_slice(qc);
            sys.load_constraint_bias(&mut q, scale, h, ahead).unwrap();
            worst = worst.max(near(&q, expected, 5e-9));
        }
        assert_eq!(sys.checkpoint().unwrap(), before);
        count += 1;
    }
    assert_eq!(count, 24);
    eprintln!("Largest bias difference {worst:e}");
}

#[test]
fn malformed_rows_leave_outputs_unchanged() {
    let mut sys = fixture(1);
    let mut q = [1.; 3];
    let mut r = [1.; 12];
    assert!(sys.load_constraint_c(&mut q, 1., Some(-1.)).is_err());
    assert!(sys.load_constraint_ct(&mut q[..2], 1.).is_err());
    assert!(sys.load_constraint_cqv(&mut q, &[0.; 11], 1.).is_err());
    assert!(sys
        .load_constraint_bias(&mut q, 1., f64::NAN, false)
        .is_err());
    assert!(sys
        .load_residual_cql(&mut r, &[1.; 3], f64::INFINITY)
        .is_err());
    sys.body_mut(0).unwrap().fixed = true;
    assert!(sys.load_constraint_jacobians().is_err());
    assert!(sys.load_constraint_c(&mut q, 1., None).is_err());
    assert_eq!(q, [1.; 3]);
    assert_eq!(r, [1.; 12]);
    let sys = System::default();
    assert!(sys.load_constraint_jacobians().unwrap().is_empty());
    sys.load_constraint_bias(&mut [], 1., 0., false).unwrap();
}
