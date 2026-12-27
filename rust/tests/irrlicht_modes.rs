//! ChModalVisualSystemIrrlicht with its panel on the null driver, from irrlicht-modes.sh: real modes, complex modes and
//! complex modes with damping ratios.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::render::plugins::{increment_pose, ModalView, Shape};

fn frame(v: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(v[0], v[1], v[2]),
        Quat::new(v[3], v[4], v[5], v[6]),
    )
}

#[test]
fn the_modes_move_as_in_chrono_irrlicht() {
    let rows: Vec<Vec<f64>> = include_str!("irrlicht-modes.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 102);
    let mut shapes: Vec<Shape> = vec![];
    let mut start: Vec<Frame> = vec![];
    let mut view = None;
    let (mut poses, mut texts, mut largest) = (0, 0, 0f64);
    for r in &rows {
        match r[0] {
            1. => {
                if view.take().is_some() {
                    shapes.clear();
                }
                shapes.push(Shape {
                    frequency: r[3],
                    damping: (r[2] == 1.).then_some(r[4]),
                    real: r[5..17].to_vec(),
                    imaginary: r[17..29].to_vec(),
                });
            }
            2. => start = r[3..].as_chunks::<7>().0.iter().map(|v| frame(v)).collect(),
            3. => {
                let view = view.get_or_insert_with(|| ModalView::new(shapes.clone()).unwrap());
                view.select(r[2].max(1.) as usize);
                view.set_amplitude(r[3]);
                view.set_speed(r[4]);
                view.fixed_frequency = r[5] == 1.;
                assert_eq!(view.mode() as f64, r[7]);
                let dx = view.increment(r[6]);
                for ((d, &from), v) in dx
                    .as_chunks::<6>()
                    .0
                    .iter()
                    .zip(&start)
                    .zip(r[8..].as_chunks::<7>().0)
                {
                    let (own, theirs) = (increment_pose(from, d).unwrap(), frame(v));
                    let turn = (own.rotation.conjugate() * theirs.rotation).normalized();
                    let turn = Vec3::new(turn.x, turn.y, turn.z).norm();
                    let scale = 1f64.max(own.position.norm());
                    largest = largest
                        .max((own.position - theirs.position).norm() / scale)
                        .max(turn);
                    poses += 1;
                }
            }
            _ => {
                let text: String = r[1..].iter().map(|&c| c as u8 as char).collect();
                assert_eq!(view.as_ref().unwrap().panel(true).join("\0") + "\0", text);
                texts += 1;
            }
        }
    }
    println!("irrlicht modes: {poses} poses, {texts} panels, {largest:.1e}");
    assert_eq!((poses, texts), (84, 42));
    assert!(largest < 1e-14);
}

#[test]
fn the_panel_gives_the_damping_ratio() {
    let shape = |damping| Shape {
        real: vec![1.; 6],
        frequency: 12.3456,
        damping,
        ..Shape::default()
    };
    let mut view = ModalView::new(vec![shape(None), shape(Some(0.0001234))]).unwrap();
    assert_eq!(view.panel(false), ["n = 1\nf = 12.3", "1", "1"]);
    view.select(2);
    view.set_amplitude(0.25);
    let text = "n = 2\nf = 12.3\nz = 0.00012";
    assert_eq!(view.panel(false), [text, "0.25", "1"]);
    assert_eq!(view.panel(true), ["n = 2\nf = 12.3", "0.25", "1"]);
}

#[test]
fn a_damping_ratio_must_be_finite() {
    let mode = |damping| Shape {
        real: vec![1.; 6],
        frequency: 1.,
        damping,
        ..Shape::default()
    };
    assert!(ModalView::new(vec![mode(Some(0.1)), mode(None)]).is_some());
    assert!(ModalView::new(vec![mode(Some(f64::NAN))]).is_none());
}
