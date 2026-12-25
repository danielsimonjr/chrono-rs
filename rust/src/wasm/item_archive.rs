//! Archives of the contact materials, contact containers, load container, feeders and indexed items
//! (`physics::item_archive`). Texts and item names pass through the text buffers of `input_buffer` and `surface_bytes`,
//! numbers through the values buffer of `mesh_values` and `output_buffer`. An empty name needs an empty input buffer.
use super::any_geometry::output;
use super::contact_material::{composite_nsc, material_values, nsc, smc};
use super::contact_objects::with_container;
use super::geometry::{DATA, INPUT};
use super::WORLD;
use crate::physics::contact_material::{
    CompositeSmc, CompositionLaws, ContactMaterial, ContactMaterialData,
};
use crate::physics::item_archive::{strategy_accepts_archive, strategy_to_archive, ItemRecord};
use crate::physics::{Feeder, System};

fn data(values: &[f64]) -> Option<ContactMaterialData> {
    let [mu, cr, young, poisson, kn, gn, kt, gt] = super::contact_material::floats(values)?;
    Some(ContactMaterialData {
        mu,
        cr,
        young,
        poisson,
        kn,
        gn,
        kt,
        gt,
    })
}

/// ArchiveOut of the values buffer: the length of the text, or 0 for values that the class refuses. `kind`: 0
/// ChContactMaterialNSC (11 values), 1 ChContactMaterialSMC (14), 2 ChContactMaterialData (8), 3
/// ChContactMaterialCompositeNSC (11), 4 ChContactMaterialCompositeSMC and 5 ChContactMaterialCompositionStrategy (none).
#[no_mangle]
pub extern "C" fn contact_material_archive(kind: u32) -> usize {
    output(DATA.with_borrow(|d| match kind {
        0 => ContactMaterial::Nsc(nsc(d)?).to_archive(),
        1 => ContactMaterial::Smc(smc(d)?).to_archive(),
        2 => data(d)?.to_archive(),
        3 => composite_nsc(d)?.to_archive(),
        4 if d.is_empty() => CompositeSmc::default().to_archive(),
        5 if d.is_empty() => strategy_to_archive(&CompositionLaws::default()),
        _ => None,
    }))
}

/// ArchiveIn of the text input into the values buffer, for the `kind` of [contact_material_archive], where 0 and 1 both
/// read either material class. Returns the number of values (none for the kinds 4 and 5), or -1 with the buffer
/// unchanged for a text that the class refuses.
#[no_mangle]
pub extern "C" fn contact_material_from_archive(kind: u32) -> i32 {
    let read = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        match kind {
            0 | 1 => Some(material_values(&ContactMaterial::from_archive(text)?)),
            2 => {
                let m = ContactMaterialData::from_archive(text)?;
                Some(vec![m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt])
            }
            3 => {
                let c = crate::physics::contact_material::CompositeNsc::from_archive(text)?;
                Some(c.values().to_vec())
            }
            4 => CompositeSmc::default().accepts_archive(text).then(Vec::new),
            5 => strategy_accepts_archive(&CompositionLaws::default(), text).then(Vec::new),
            _ => None,
        }
    });
    read.map_or(-1, |values| {
        let count = values.len() as i32;
        DATA.set(values.into_iter().map(f64::from).collect());
        count
    })
}

/// The item of the name in the text input and the tag and time (s) of the values buffer.
fn item() -> Option<ItemRecord> {
    let [tag, time] = DATA.with_borrow(|d| <[f64; 2]>::try_from(&d[..]).ok())?;
    let whole = tag.fract() == 0. && (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&tag);
    let name = INPUT.with_borrow(|b| {
        // Longer names are refused before the copy.
        (b.len() <= crate::physics::object::MAX_NAME)
            .then(|| std::str::from_utf8(b).ok().map(str::to_owned))
            .flatten()
    })?;
    whole.then_some(ItemRecord {
        name,
        tag: tag as i32,
        time,
    })
}

/// ArchiveOut of an item whose name is the text input and whose tag and time are the values buffer: the length of the
/// text, or 0. `kind`: 0 the contact container `handle`, 1 the feeder `handle`, 2 the load container of the world, 3
/// ChIndexedNodes, 4 ChIndexedParticles. The last three take no handle, and the load container no item.
#[no_mangle]
pub extern "C" fn item_archive(kind: u32, handle: usize) -> usize {
    let write = || match kind {
        0 => {
            let item = item()?;
            with_container(handle, |container, world| {
                container.to_archive(world, &item)
            })
        }
        1 => {
            let item = item()?;
            WORLD.with_borrow(|w| w.feeder(handle)?.to_archive(&item))
        }
        2 => WORLD.with_borrow(System::loads_to_archive),
        3 => item()?.to_indexed_nodes_archive(),
        4 => item()?.to_indexed_particles_archive(),
        _ => None,
    };
    output(write())
}

/// ArchiveIn of the text input for the `kind` and `handle` of [item_archive]. Returns one more than the length of the
/// name of the item, which goes to the text output, with its tag and time in the values buffer; or 0, with the item and
/// the buffers unchanged, for a text that the class refuses. The load container has an empty name, tag -1 and time 0.
#[no_mangle]
pub extern "C" fn item_from_archive(kind: u32, handle: usize) -> usize {
    let read = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        match kind {
            0 => with_container(handle, |container, world| {
                container.restore_archive(world, text)
            }),
            1 => WORLD.with_borrow_mut(|w| w.restore_feeder_archive(handle, text)),
            2 => WORLD
                .with_borrow(|w| w.loads_accept_archive(text))
                .then(ItemRecord::default),
            3 => ItemRecord::from_indexed_nodes_archive(text),
            4 => ItemRecord::from_indexed_particles_archive(text),
            _ => None,
        }
    });
    read.map_or(0, |item| {
        DATA.set(vec![f64::from(item.tag), item.time]);
        1 + output(Some(item.name))
    })
}

/// SupportsCheckpoint of the contact container `handle` (`kind` 0) or the feeder `handle` (`kind` 1): 1 or 0, or -1
/// without such an item.
#[no_mangle]
pub extern "C" fn item_supports_checkpoint(kind: u32, handle: usize) -> i32 {
    let answer = match kind {
        0 => with_container(handle, |container, _| Some(container.supports_checkpoint())),
        1 => WORLD.with_borrow(|w| w.feeder(handle).map(Feeder::supports_checkpoint)),
        _ => None,
    };
    answer.map_or(-1, i32::from)
}
