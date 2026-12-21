//! Render membership is a dense mask in body order for each frame.
//! Header: rank (-1 means disabled), visible only, tags present, masks present.
use super::scene::flag;
use crate::assets::{BlenderExport, BlenderItems};

#[no_mangle]
pub extern "C" fn visual_blender_list(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
    contacts: usize,
    meshes: usize,
    items: usize,
) -> usize {
    if items < 4 || bodies == 0 {
        return 0;
    }
    super::export_blender(
        owners,
        bodies,
        y_up,
        Some(frames),
        true,
        [contacts, meshes, items, 0],
    )
}

#[derive(Default)]
pub(super) struct Items<'a> {
    rank: Option<u32>,
    visible_only: bool,
    tags: Vec<i32>,
    masks: &'a [f64],
}

fn integer(x: f64) -> Option<i32> {
    let i = x as i32;
    (f64::from(i) == x).then_some(i)
}

impl<'a> Items<'a> {
    pub fn read(mut data: &'a [f64], bodies: usize, frames: usize) -> Option<Self> {
        if data.is_empty() {
            return Some(Self::default());
        }
        let [rank, visible, tagged, masked] = *data.split_off(..4)?.first_chunk::<4>()?;
        let rank = if rank == -1. {
            None
        } else {
            Some(u32::try_from(integer(rank)?).ok()?)
        };
        let tags = if flag(tagged)? {
            data.split_off(..bodies)?
                .iter()
                .copied()
                .map(integer)
                .collect::<Option<_>>()?
        } else {
            Vec::new()
        };
        let n = if flag(masked)? {
            frames.checked_mul(bodies)?
        } else {
            0
        };
        if data.len() != n || n > 1_000_000 {
            return None;
        }
        Some(Self {
            rank,
            visible_only: flag(visible)?,
            tags,
            masks: data,
        })
    }

    pub fn options(&self) -> BlenderItems<'_> {
        BlenderItems {
            rank: self.rank,
            tags: &self.tags,
            visible_only: self.visible_only,
        }
    }

    pub fn apply(&self, scene: &mut BlenderExport, i: usize, bodies: usize) -> Option<()> {
        if !self.masks.is_empty() {
            scene.remove_all();
            for (id, &value) in self.masks[i * bodies..(i + 1) * bodies].iter().enumerate() {
                if flag(value)? && !scene.add(id) {
                    return None;
                }
            }
        }
        Some(())
    }
}
