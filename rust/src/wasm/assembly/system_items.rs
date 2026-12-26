//! The items of the instance's system as one list (ChAssembly::GetLinks, Search, Remove, ShowHierarchy) and the calls of a
//! ChSystem that update it without a step. An item is a kind (body, shaft, joint, spring, torsion link, mesh, external
//! item, link of a mesh node, from 0) with its index.
use super::{input_name, DATA, WORLD};
use crate::{
    geometry::Contact,
    math::Vec3,
    physics::{Hit, Item, System},
};

fn item(kind: u32, id: usize) -> Option<Item> {
    Some(match kind {
        0 => Item::Body(id),
        1 => Item::Shaft(id),
        2 => Item::Joint(id),
        3 => Item::Spring(id),
        4 => Item::Torsion(id),
        5 => Item::Mesh(id),
        6 => Item::External(id),
        7 => Item::MeshLink(id),
        _ => return None,
    })
}

/// Write each item as (kind, index) and return their number.
fn write(items: impl IntoIterator<Item = Item>) -> usize {
    let pair = |item: Item| match item {
        Item::Body(i) => [0., i as f64],
        Item::Shaft(i) => [1., i as f64],
        Item::Joint(i) => [2., i as f64],
        Item::Spring(i) => [3., i as f64],
        Item::Torsion(i) => [4., i as f64],
        Item::Mesh(i) => [5., i as f64],
        Item::External(i) => [6., i as f64],
        Item::MeshLink(i) => [7., i as f64],
    };
    let values: Vec<f64> = items.into_iter().flat_map(pair).collect();
    let count = values.len() / 2;
    DATA.with(|data| data.replace(values));
    count
}

/// `ChSystem::GetLinks` (0) or `GetOtherPhysicsItems` (1).
#[no_mangle]
pub extern "C" fn system_item_list(other: bool) -> usize {
    WORLD.with_borrow(|world| {
        write(if other {
            world.other_items()
        } else {
            world.links()
        })
    })
}

/// `ChSystem::GetNumLinksActive`.
#[no_mangle]
pub extern "C" fn system_active_links() -> usize {
    WORLD.with_borrow(|world| world.active_link_count())
}

/// `ChSystem::Search` (0), `SearchLink` (1) or `SearchOtherPhysicsItem` (2) for the UTF-8 name in the input. Returns the
/// number of items written, 0 or 1.
#[no_mangle]
pub extern "C" fn system_item_search(among: u32) -> usize {
    let found = input_name(|name| {
        WORLD.with_borrow(|world| match among {
            0 => world.search(name),
            1 => world.search_link(name),
            2 => world.search_other_item(name),
            _ => None,
        })
    });
    write(found)
}

/// `ChObj::SetName` of an item from the UTF-8 input bytes.
#[no_mangle]
pub extern "C" fn system_item_set_name(kind: u32, id: usize) -> bool {
    let Some(item) = item(kind, id) else {
        return false;
    };
    input_name(|name| WORLD.with_borrow_mut(|world| world.set_item_name(item, name).then_some(())))
        .is_some()
}

/// `ChObj::GetName` of an item into the text buffer: its length in bytes, or -1 for an item without a name.
#[no_mangle]
pub extern "C" fn system_item_name(kind: u32, id: usize) -> i32 {
    let name = item(kind, id).and_then(|item| {
        WORLD.with_borrow(|world| world.item_name(item).map(|name| name.into_owned()))
    });
    name.map_or(-1, super::super::mesh_io::text)
}

/// `ChSystem::Remove`.
#[no_mangle]
pub extern "C" fn system_item_remove(kind: u32, id: usize) -> bool {
    item(kind, id).is_some_and(|item| WORLD.with_borrow_mut(|world| world.remove(item)))
}

/// `ChSystem::RemoveAllOtherPhysicsItems`: the number of items removed.
#[no_mangle]
pub extern "C" fn system_remove_all_external() -> usize {
    WORLD.with_borrow_mut(|world| world.remove_all_external())
}

/// `ChSystem::ShowHierarchy` into the text buffer: its length in bytes.
#[no_mangle]
pub extern "C" fn system_show_hierarchy(level: usize) -> i32 {
    super::super::mesh_io::text(WORLD.with_borrow_mut(|world| world.show_hierarchy(level)))
}

/// `ChSystem::Update` at a time in s.
#[no_mangle]
pub extern "C" fn system_update(time: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.update(time))
}

/// `ChBody::Update` of body `body`, see [crate::physics::System::update_body].
#[no_mangle]
pub extern "C" fn body_update(body: usize, time: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.update_body(body, time))
}

/// `ChSystem::IsUpdated`.
#[no_mangle]
pub extern "C" fn system_is_updated() -> bool {
    WORLD.with_borrow(|world| world.is_updated())
}

/// `ChSystem::ComputeCollisions`: the number of contacts, or -1 for an invalid body.
#[no_mangle]
pub extern "C" fn system_compute_collisions() -> i32 {
    WORLD.with_borrow_mut(|world| world.compute_collisions().map_or(-1, |n| n as i32))
}

thread_local! {
    /// The handle of the callback of [system_custom_contacts].
    static CUSTOM: std::cell::Cell<Option<u32>> = const { std::cell::Cell::new(None) };
}

/// The contacts that the custom collision callbacks add to the next steps, beside those of `contact_add`: 13 values each,
/// as `contact_geometry` writes them. They replace those of the call before; no values remove them.
#[no_mangle]
pub extern "C" fn system_custom_contacts() -> bool {
    DATA.with_borrow(|values| {
        let (rows, rest) = values.as_chunks::<13>();
        let index = |x: f64| ((0. ..4e9).contains(&x) && x.fract() == 0.).then_some(x as usize);
        let hit = |r: &[f64; 13]| {
            let xyz = |k: usize| Vec3::new(r[k], r[k + 1], r[k + 2]);
            Some(Hit {
                a: index(r[0])?,
                b: index(r[1])?,
                contact: Contact {
                    depth: r[2],
                    effective_radius: r[3],
                    normal: xyz(4),
                    point_a: xyz(7),
                    point_b: xyz(10),
                },
            })
        };
        let hits: Option<Vec<Hit>> = rows.iter().map(hit).collect();
        let Some(hits) = hits.filter(|_| rest.is_empty()) else {
            return false;
        };
        WORLD.with_borrow_mut(|world| {
            if !world.accepts_custom_contacts(&hits) {
                return false;
            }
            if let Some(old) = CUSTOM.take() {
                world.unregister_custom_collision_callback(old);
            }
            if hits.is_empty() {
                return true;
            }
            let hits = std::sync::Arc::new(hits);
            CUSTOM.set(
                world.register_custom_collision_callback(std::sync::Arc::new(move |_: &System| {
                    hits.to_vec()
                })),
            );
            CUSTOM.get().is_some()
        })
    })
}
