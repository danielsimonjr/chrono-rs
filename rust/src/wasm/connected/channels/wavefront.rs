//! Incremental geometry and Wavefront export use the existing channel layout.
use super::{index, read_parts, write, ConnectedAsset, Vec3, DATA, INPUT};
use crate::surface::{ConnectedMeshBuilder, Triangle};
use std::cell::RefCell;

thread_local! {
    static BUILDER: RefCell<ConnectedMeshBuilder> = RefCell::new(ConnectedMeshBuilder::default());
}

#[no_mangle]
pub extern "C" fn surface_wavefront(size: usize) -> usize {
    let Some(obj) =
        DATA.with_borrow(|data| ConnectedAsset::write_wavefront(&read_parts(data, size)?))
    else {
        return 0;
    };
    let len = obj.len();
    INPUT.set(obj.into_bytes());
    len
}

#[no_mangle]
pub extern "C" fn builder_clear() {
    BUILDER.with_borrow_mut(ConnectedMeshBuilder::clear);
}

#[no_mangle]
pub extern "C" fn builder_counts() -> usize {
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(
            BUILDER
                .with_borrow(ConnectedMeshBuilder::counts)
                .map(|n| n as f64),
        );
        out.len()
    })
}

fn ids(&[a, b, c]: &[f64; 3]) -> Option<[usize; 3]> {
    Some([index(a)?, index(b)?, index(c)?])
}

#[no_mangle]
pub extern "C" fn builder_add(kind: u32) -> i32 {
    BUILDER
        .with_borrow_mut(|builder| {
            DATA.with_borrow(|data| {
                let point = |&[x, y, z]: &[f64; 3]| Vec3::new(x, y, z);
                match (kind, data.as_chunks::<3>()) {
                    (0, ([v], [])) => builder.add_vertex(point(v)),
                    (1, ([n], [])) => builder.add_normal(point(n)),
                    (2, ([v], [])) => builder.add_face(ids(v)?, None),
                    (2, ([v, n], [])) => builder.add_face(ids(v)?, Some(ids(n)?)),
                    (3, ([a, b, c], [])) => {
                        builder.add_triangle(Triangle([point(a), point(b), point(c)]))
                    }
                    _ => None,
                }
            })
        })
        .map_or(-1, |i| i as i32)
}

#[no_mangle]
pub extern "C" fn builder_snapshot() -> usize {
    BUILDER
        .with_borrow(ConnectedMeshBuilder::build)
        .and_then(|a| write(a, true))
        .unwrap_or(0)
}
