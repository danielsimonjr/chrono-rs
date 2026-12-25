//! Transfer a typed ChLinkDistance archive. Text holds the input document
//! or link name. DATA carries numeric fields, never pointer values.
use super::{mode_id, Vec3, DATA, MODES, WORLD};
use crate::{
    chrono_archive::DistanceArchive,
    wasm::{
        chrono_archive::{flag, write_json},
        geometry::{index, INPUT},
    },
};

fn read() -> Option<DistanceArchive> {
    INPUT.with_borrow(|bytes| DistanceArchive::from_json(std::str::from_utf8(bytes).ok()?))
}

#[no_mangle]
pub extern "C" fn distance_archive_read() -> usize {
    read().map_or(0, publish)
}

/// `ChLinkDistance()`: the values of [distance_archive_read] for a link that is not initialized.
#[no_mangle]
pub extern "C" fn distance_archive_blank() -> usize {
    publish(DistanceArchive::default())
}

fn publish(a: DistanceArchive) -> usize {
    let [p, q] = a.local;
    INPUT.set(a.name.into_bytes());
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            f64::from(a.object_id.unwrap_or(0)),
            f64::from(a.body_ids[0]),
            f64::from(a.body_ids[1]),
            f64::from(a.tag),
            a.time,
            f64::from(a.disabled),
            f64::from(a.valid),
            f64::from(a.broken),
            p.x,
            p.y,
            p.z,
            q.x,
            q.y,
            q.z,
            a.length,
            mode_id(a.mode),
            INPUT.with_borrow(Vec::len) as f64,
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn distance_archive_write() -> usize {
    let json = DATA.with_borrow(|data| {
        let v: &[f64; 16] = data.as_slice().try_into().ok()?;
        let id = index(v[0])? as u32;
        let tag = v[3] as i32;
        if f64::from(tag) != v[3] {
            return None;
        }
        DistanceArchive {
            object_id: (id != 0).then_some(id),
            body_ids: [index(v[1])? as u32, index(v[2])? as u32],
            name: INPUT.with_borrow(|bytes| std::str::from_utf8(bytes).ok().map(str::to_owned))?,
            tag,
            time: v[4],
            disabled: flag(v[5])?,
            valid: flag(v[6])?,
            broken: flag(v[7])?,
            local: [Vec3::new(v[8], v[9], v[10]), Vec3::new(v[11], v[12], v[13])],
            length: v[14],
            mode: *MODES.get(index(v[15])?)?,
        }
        .to_json()
    });
    write_json(json)
}

#[no_mangle]
pub extern "C" fn distance_archive_capture(id: usize, first: u32, second: u32) -> usize {
    write_json(
        WORLD.with_borrow(|world| DistanceArchive::capture(world, id, [first, second])?.to_json()),
    )
}

#[no_mangle]
pub extern "C" fn distance_archive_bind(first: u32, a: usize, second: u32, b: usize) -> i32 {
    let Some(archive) = read() else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        if world.joints.len() > i32::MAX as usize {
            return -1;
        }
        archive
            .bind(world, [(first, a), (second, b)])
            .map_or(-1, |id| id as i32)
    })
}
