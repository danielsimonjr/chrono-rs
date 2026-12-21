//! Link packet: scale followed by a count and 16 scalars for each link
//! (two owner IDs, two xyz-wxyz anchor poses), repeated per frame.
use super::{super::geometry::index, Frame, Quat, Vec3, VisualModel};
use crate::assets::{BlenderExport, BlenderLink};

#[no_mangle]
pub extern "C" fn visual_blender_links(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
    contacts: usize,
    meshes: usize,
    items: usize,
    links: usize,
) -> usize {
    if bodies == 0 || links < 2 {
        return 0;
    }
    super::export_blender(
        owners,
        bodies,
        y_up,
        Some(frames),
        true,
        [contacts, meshes, items, links],
    )
}

pub(super) struct Links<'a> {
    size: f64,
    data: &'a [f64],
    remaining: usize,
}

impl<'a> Links<'a> {
    pub fn read(mut data: &'a [f64]) -> Option<Self> {
        let size = *data.split_off_first()?;
        Some(Self {
            size,
            data,
            remaining: VisualModel::MAX_ITEMS,
        })
    }

    pub fn apply(&mut self, scene: &mut BlenderExport) -> Option<()> {
        let n = index(*self.data.split_off_first()?)?;
        self.remaining = self.remaining.checked_sub(n)?;
        let data = self.data.split_off(..16 * n)?;
        let mut links = Vec::with_capacity(n);
        let anchor = |[x, y, z, w, i, j, k]: [f64; 7]| Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        };
        for row in data.as_chunks::<16>().0 {
            let anchors = row[2..].as_chunks::<7>().0;
            links.push(BlenderLink {
                bodies: [index(row[0])?, index(row[1])?],
                anchors: [anchor(anchors[0]), anchor(anchors[1])],
            });
        }
        scene.set_link_frames(&links, self.size).then_some(())
    }

    pub fn finished(&self) -> bool {
        self.data.is_empty()
    }
}
