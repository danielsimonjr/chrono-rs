use chrono_rs::{
    linear::LinearError::{InvalidInput, NumericalBreakdown},
    timestepper::{StateDelta, StateLayout, StateVector},
};

fn near(got: &[f64], expected: &[f64]) {
    assert_eq!(got.len(), expected.len());
    for (a, b) in got.iter().zip(expected) {
        assert!((a - b).abs() < 2e-14, "{a} vs {b}");
    }
}

#[test]
fn states_and_operators_from_chsystem() {
    let mut count = 0;
    for line in include_str!("core-state.csv").lines() {
        let row: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        let bodies = row[0] as usize;
        let nv = row[1] as usize;
        let layout = StateLayout::new(nv, &[0, 6][..bodies]).unwrap();
        let nx = layout.position_size();
        assert_eq!(nx, bodies + nv);
        assert_eq!(nv, layout.velocity_size());
        let mut at = 2;
        let mut take = |n| {
            at += n;
            &row[at - n..at]
        };
        let (x, v, dy) = (take(nx), take(nv), take(2 * nv));
        let dx = &dy[..nv];
        let (plus, minus, packed, recovered) = (take(nx), take(nx), take(nx + nv), take(nv));
        let (mut state, mut vel, acc) = layout.setup();
        assert_eq!(state.values().len(), nx);
        assert_eq!(vel.values().len(), nv);
        assert_eq!(acc.values().len(), nv);
        let (ys, dys) = layout.setup_packed();
        assert_eq!(ys.values().len(), nx + nv);
        assert_eq!(dys.values().len(), 2 * nv);
        state.assign(x).unwrap();
        vel.assign(v).unwrap();
        let delta = StateDelta::new(dx, Some(&layout)).unwrap();
        let y = layout.pack(state.values(), vel.values()).unwrap();
        let (px, pv) = layout.split(y.values()).unwrap();
        near(px, x);
        near(pv, v);
        near((&state + &delta).unwrap().values(), plus);
        near((&delta + &state).unwrap().values(), plus);
        near((&state - &delta).unwrap().values(), minus);
        near((&delta - &state).unwrap().values(), minus);
        let mut copy = state.clone();
        copy.increment_assign(&delta).unwrap();
        near(copy.values(), plus);
        copy = state.clone();
        copy.decrement_assign(&delta).unwrap();
        near(copy.values(), minus);
        near(state.values(), x);
        near(&layout.increment(y.values(), dy).unwrap(), packed);
        near(&layout.get_increment(plus, x).unwrap(), recovered);
        near(&layout.get_increment(packed, y.values()).unwrap(), dy);

        macro_rules! raw {
            ($ty:ty,$input:expr) => {{
                let mut value = <$ty>::default();
                assert_eq!(value.values().len(), 1);
                assert!(value.integrable().is_none());
                value.set_zero(nx + 1, Some(&layout)).unwrap();
                assert_eq!(value.values(), vec![0.; nx + 1]);
                value.assign($input).unwrap();
                let rhs = vec![0.375; $input.len()];
                for result in [
                    value.plus_vector(&rhs).unwrap(),
                    value.minus_vector(&rhs).unwrap(),
                    -value.clone(),
                    value.scaled(-1.25).unwrap(),
                ] {
                    near(result.values(), take(rhs.len()));
                    assert!(std::ptr::eq(result.integrable().unwrap(), &layout));
                }
                value
            }};
        }
        raw!(StateVector, x);
        let mut scaled = raw!(StateDelta, dx);
        scaled.scale_assign(-1.25).unwrap();
        near(scaled.values(), &row[row.len() - nv..]);
        assert_eq!(at, row.len());
        count += 1;
    }
    assert_eq!(count, 18);
}

#[test]
fn mixed_offsets_empty_and_invalid_states() {
    let layout = StateLayout::new(15, &[1, 8]).unwrap();
    let mut x = vec![0.; 17];
    x[4] = 1.;
    x[12] = 1.;
    let delta: Vec<_> = (0..15).map(|i| f64::from(i) * 0.03).collect();
    let next = layout.increment(&x, &delta).unwrap();
    near(&layout.get_increment(&next, &x).unwrap(), &delta);
    assert_eq!([next[0], next[8], next[16]], [0., delta[7], delta[14]]);
    let empty = StateLayout::new(0, &[]).unwrap();
    assert!(empty.increment(&[], &[]).unwrap().is_empty());
    for offsets in [&[1, 6][..], &[8, 0], &[10], &[usize::MAX]] {
        assert_eq!(StateLayout::new(15, offsets), Err(InvalidInput));
    }
    assert_eq!(StateLayout::new(usize::MAX, &[]), Err(InvalidInput));
    assert_eq!(layout.pack(&x, &[]), Err(InvalidInput));
    assert_eq!(layout.split(&x), Err(InvalidInput));
    assert_eq!(layout.increment(&x, &delta[..14]), Err(InvalidInput));
    assert_eq!(layout.get_increment(&x, &[]), Err(InvalidInput));
    let mut state = StateVector::new(&x, Some(&layout)).unwrap();
    assert_eq!(state.set_zero(usize::MAX, None), Err(InvalidInput));
    assert_eq!(state.assign(&[f64::NAN]), Err(InvalidInput));
    assert_eq!(
        state.decrement_assign(&StateDelta::default()),
        Err(InvalidInput)
    );
    assert_eq!(state.plus_vector(&[1.]), Err(InvalidInput));
    let mut big = StateDelta::new(&[f64::MAX; 15], None).unwrap();
    assert_eq!(big.scale_assign(2.), Err(NumericalBreakdown));
    assert_eq!(state.increment_assign(&big), Err(NumericalBreakdown));
    assert_eq!(state.values(), x);
    assert_eq!(big.values(), &[f64::MAX; 15]);
    assert!(std::ptr::eq(state.integrable().unwrap(), &layout));
}
