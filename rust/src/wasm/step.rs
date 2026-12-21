//! STEP text in INPUT. DATA contains instance count, then records of parent
//! index (-1 at a root), XYZ, WXYZ, volume, world center, path length and
//! ASCII path bytes. Zero indicates malformed or unsupported input.
use super::geometry::{DATA, INPUT};

#[no_mangle]
pub extern "C" fn parse_step() -> usize {
    let shapes = INPUT.with_borrow(|bytes| crate::step::parse(std::str::from_utf8(bytes).ok()?));
    let Some(shapes) = shapes else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        let count = 1 + shapes.iter().map(|s| 13 + s.path.len()).sum::<usize>();
        if out.try_reserve_exact(count).is_err() {
            return 0;
        }
        out.push(shapes.len() as f64);
        for s in shapes {
            let p = s.frame.position;
            let q = s.frame.rotation;
            let c = s.center;
            out.extend([
                s.parent.map_or(-1., |i| i as f64),
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                s.volume,
                c.x,
                c.y,
                c.z,
                s.path.len() as f64,
            ]);
            out.extend(s.path.bytes().map(f64::from));
        }
        out.len()
    })
}
