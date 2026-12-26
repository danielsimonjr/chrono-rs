//! Archives of the contact materials, contact containers, load container, feeders and indexed items
//! (`physics::item_archive`). Texts and item names pass through the text buffers of `input_buffer` and `surface_bytes`,
//! numbers through the values buffer of `mesh_values` and `output_buffer`. An empty name needs an empty input buffer.
use super::any_geometry::output;
use super::contact_material::{composite_nsc, material_values, nsc, smc};
use super::contact_objects::with_container;
use super::conveyor::with_conveyor;
use super::geometry::{DATA, INPUT};
use super::particle_cloud::{restore_cloud, with_cloud};
use super::WORLD;
use crate::physics::contact_material::{
    CompositeSmc, CompositionLaws, ContactMaterial, ContactMaterialData,
};
use crate::physics::item_archive::{strategy_accepts_archive, strategy_to_archive, ItemRecord};
use crate::physics::object::MAX_NAME;
use crate::physics::{CloudRecord, ConveyorRecord, Feeder, System};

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
    let name = INPUT.with_borrow(|b| {
        // Longer names are refused before the copy.
        (b.len() <= MAX_NAME)
            .then(|| std::str::from_utf8(b).ok().map(str::to_owned))
            .flatten()
    })?;
    item_record(&name, tag, time)
}

fn item_record(name: &str, tag: f64, time: f64) -> Option<ItemRecord> {
    let whole = tag.fract() == 0. && (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&tag);
    whole.then_some(ItemRecord {
        name: name.to_owned(),
        tag: tag as i32,
        time,
    })
}

/// The names of the text input, one a line, and the values buffer of a cluster (see [cluster_archive]).
type Cluster = (bool, Vec<ItemRecord>, Option<ContactMaterial>);

fn cluster(count: usize) -> Option<Cluster> {
    let names = INPUT.with_borrow(|b| {
        (b.len() <= count * (MAX_NAME + 1))
            .then(|| std::str::from_utf8(b).ok().map(str::to_owned))
            .flatten()
    })?;
    let names: Vec<&str> = names.split('\n').collect();
    DATA.with_borrow(|d| {
        let (items, material) = d.get(1..)?.split_at_checked(2 * count)?;
        let quirks = match d[0] {
            0. => false,
            1. => true,
            _ => return None,
        };
        let material = match material.len() {
            0 => None,
            11 => Some(ContactMaterial::Nsc(nsc(material)?)),
            _ => Some(ContactMaterial::Smc(smc(material)?)),
        };
        let items = names
            .iter()
            .zip(items.as_chunks::<2>().0)
            .map(|(name, v)| item_record(name, v[0], v[1]))
            .collect::<Option<Vec<_>>>()?;
        (names.len() == count).then_some((quirks, items, material))
    })
}

/// ArchiveOut of the particle cloud `handle` (`kind` 0) or the conveyor `handle` (`kind` 1): the length of the text, or
/// 0. The text input has the names of the items, one a line: that of the cloud; or those of the conveyor, its truss, the
/// marker of the truss, the plate, the marker of the plate and the lock. The values buffer has 1 for the text of the
/// compiled class or 0, the tag and time (s) of each item, and the surface of the collision shape: 11 values of an NSC
/// or 14 of an SMC material, or none (for a conveyor the default NSC material).
#[no_mangle]
pub extern "C" fn cluster_archive(kind: u32, handle: usize) -> usize {
    let write = || match kind {
        0 => {
            let (quirks, mut items, material) = cluster(1)?;
            let item = items.pop()?;
            let record = CloudRecord { item, material };
            with_cloud(handle, |c, w| c.to_archive(w, &record, quirks))
        }
        1 => {
            let (quirks, mut items, material) = cluster(6)?;
            let parts = <[ItemRecord; 5]>::try_from(items.split_off(1)).ok()?;
            let mut record = ConveyorRecord {
                item: items.pop()?,
                parts,
                ..ConveyorRecord::default()
            };
            if let Some(material) = material {
                record.material = material;
            }
            with_conveyor(handle, |c, w| c.to_archive(w, &record, quirks))
        }
        _ => None,
    };
    output(write())
}

/// ArchiveIn of the text input for the `kind` and `handle` of [cluster_archive]. Returns one more than the length of the
/// names, which go to the text output one a line; the values buffer gets the number of values of the material (0 for
/// none), the tag and time of each item and those values. 0, with the item and the buffers unchanged, for a text that
/// the class refuses.
#[no_mangle]
pub extern "C" fn cluster_from_archive(kind: u32, handle: usize) -> usize {
    let read = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        match kind {
            0 => restore_cloud(handle, text).map(|r| (vec![r.item], r.material)),
            1 => {
                let r = with_conveyor(handle, |c, w| c.restore_archive(w, text))?;
                let mut items = vec![r.item];
                items.extend(r.parts);
                Some((items, Some(r.material)))
            }
            _ => None,
        }
    });
    read.map_or(0, |(items, material)| {
        let material = material.map_or(Vec::new(), |m| material_values(&m));
        let mut values = vec![material.len() as f64];
        values.extend(items.iter().flat_map(|i| [f64::from(i.tag), i.time]));
        values.extend(material.into_iter().map(f64::from));
        DATA.set(values);
        let names: Vec<String> = items.into_iter().map(|i| i.name).collect();
        1 + output(Some(names.join("\n")))
    })
}

/// ArchiveOut of an item whose name is the text input and whose tag and time are the values buffer: the length of the
/// text, or 0. `kind`: 0 the contact container `handle`, 1 the feeder `handle`, 2 the load container of the world, 3
/// ChIndexedNodes, 4 ChIndexedParticles, 5 ChPhysicsItem, 6 ChProximityContainer. The kinds from 2 take no handle, and the
/// load container no item.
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
        5 => item()?.to_item_archive(),
        6 => item()?.to_proximity_container_archive(),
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
            5 => ItemRecord::from_item_archive(text),
            6 => ItemRecord::from_proximity_container_archive(text),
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
