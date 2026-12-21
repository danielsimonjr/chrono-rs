use chrono_rs::multicore_contact::{Contact, ContactBatch, Mode};

#[test]
fn replay_cpp_openmp_kernels() {
    let modes = [Mode::Normal, Mode::Sliding, Mode::Spinning];
    let mut cases = 0;
    for line in include_str!("multicore-contact.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let mode = modes[row[0] as usize];
        let stage = modes[row[1] as usize];
        let n = row[5] as usize;
        let (input, output) = row[6..].split_at(9 * n);
        let contacts = input
            .as_chunks::<9>()
            .0
            .iter()
            .map(|&[depth, cohesion, a, b, c, n, t, r, s]| Contact {
                depth,
                cohesion,
                friction: [a, b, c],
                compliance: [n, t, r, s],
            })
            .collect();
        let batch = ContactBatch::new(mode, contacts, row[2], row[3], row[4]).unwrap();
        let width = n * mode.width();
        assert_eq!(output.len(), 4 * width);
        let (gamma, expected) = output.split_at(width);
        assert_eq!(batch.bias(), &expected[..width]);
        assert_eq!(batch.diagonal(), &expected[width..2 * width]);
        let one = batch.project(stage, gamma, 1).unwrap();
        let eight = batch.project(stage, gamma, 8).unwrap();
        assert_eq!(one, eight);
        for (actual, reference) in one.iter().zip(&expected[2 * width..]) {
            assert_eq!(actual.to_bits(), reference.to_bits());
        }
        cases += 1;
    }
    assert_eq!(cases, 24);
}

#[test]
fn shifted_apex_stage_and_validation() {
    let c = Contact {
        depth: -0.1,
        cohesion: 0.25,
        friction: [0.5, 0., 0.],
        compliance: [0.1, 0.2, 0.3, 0.4],
    };
    let batch = ContactBatch::new(Mode::Spinning, vec![c], 0.5, 0., 0.1).unwrap();
    let gamma = [-2., 0., 0., 1., 2., 3.];
    assert_eq!(
        batch.project(Mode::Normal, &gamma, 1).unwrap(),
        [-0.25, 0., 0., 0., 0., 0.]
    );
    assert_eq!(
        batch.project(Mode::Sliding, &gamma, 1).unwrap(),
        [-0.25, 0., 0., 1., 2., 3.]
    );
    assert_eq!(
        batch.project(Mode::Spinning, &gamma, 1).unwrap(),
        [0., 0., 0., 1., 0., 0.]
    );
    assert_eq!(batch.bias(), [-0.1, 0., 0., 0., 0., 0.]);
    assert_eq!(batch.diagonal(), [0.4, 0., 0., 1.6, 1.2, 1.2]);
    for count in [0, 9] {
        assert!(batch.project(Mode::Sliding, &gamma, count).is_none());
    }
    assert!(batch.project(Mode::Normal, &gamma[..5], 1).is_none());
    assert!(batch.project(Mode::Normal, &[f64::NAN; 6], 1).is_none());
    assert!(ContactBatch::new(Mode::Normal, vec![c], 0., 0., 0.).is_none());
    let empty = ContactBatch::new(Mode::Normal, vec![], 1., 0., 0.).unwrap();
    assert!(empty.project(Mode::Normal, &[], 8).unwrap().is_empty());
    assert!(empty.project(Mode::Sliding, &[], 1).is_none());
}
