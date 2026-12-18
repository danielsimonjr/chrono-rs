use crate::{
    beam::{self, Beam, Displacement, Node},
    math::Vec3,
};
use std::cell::RefCell;

#[derive(Default)]
struct Frame {
    nodes: Vec<Node>,
    beams: Vec<Beam>,
    solution: Vec<Displacement>,
}

thread_local! {
    static FRAME:RefCell<Frame>=RefCell::new(Frame::default());
}

#[no_mangle]
pub extern "C" fn frame_node(
    x: f64,
    y: f64,
    z: f64,
    fixed: bool,
    fx: f64,
    fy: f64,
    fz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) {
    FRAME.with_borrow_mut(|f| {
        f.solution.clear();
        f.nodes.push(Node {
            position: Vec3::new(x, y, z),
            fixed,
            force: Vec3::new(fx, fy, fz),
            torque: Vec3::new(tx, ty, tz),
        });
    });
}

#[no_mangle]
pub extern "C" fn frame_beam(
    a: usize,
    b: usize,
    x: f64,
    y: f64,
    z: f64,
    ea: f64,
    gj: f64,
    eiy: f64,
    eiz: f64,
) {
    FRAME.with_borrow_mut(|f| {
        f.solution.clear();
        f.beams.push(Beam {
            a,
            b,
            up: Vec3::new(x, y, z),
            ea,
            gj,
            eiy,
            eiz,
        });
    });
}

#[no_mangle]
pub extern "C" fn frame_solve() -> bool {
    FRAME.with_borrow_mut(|f| {
        let Ok(solution) = beam::solve(&f.nodes, &f.beams) else {
            return false;
        };
        f.solution = solution;
        true
    })
}

#[no_mangle]
pub extern "C" fn frame_read(id: usize, i: usize) -> f64 {
    FRAME.with_borrow(|f| {
        let Some(d) = f.solution.get(id) else {
            return f64::NAN;
        };
        let (p, r) = (d.translation, d.rotation);
        [p.x, p.y, p.z, r.x, r.y, r.z]
            .get(i)
            .copied()
            .unwrap_or(f64::NAN)
    })
}
