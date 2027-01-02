//! The contacts of the shoes of a tracked vehicle with the teeth of the sprockets, for a system that detects them in its
//! steps: the custom collision callback that `ChSprocket::Initialize` registers.
use super::{
    BandContacts, BandFeature, DoublePinBodies, DoublePinFeature, DoublePinShoe, DoublePinSprocket,
    DoublePinTopology, SinglePinContacts, TrackAssembly, TrackAssemblyParts, TrackMaterials,
    TrackShoe,
};
use crate::{
    geometry::Contact,
    math::{Frame, Vec3},
    multicore_contact::contacts::AddContactCallback,
    physics::{contact_material::ContactMaterialData, Hit, System},
};
use std::sync::Arc;

/// The material of the guide pin at the sprocket (`SprocketSinglePinContactCB`): no friction.
fn guide_material() -> ContactMaterialData {
    ContactMaterialData {
        mu: 0.,
        cr: 0.1,
        young: 1e7,
        ..ContactMaterialData::default()
    }
}

/// Let the steps of `world` detect the contacts of the shoes of two tracks with the teeth of their sprockets, as
/// `ChSprocket::Initialize` does for single-pin, double-pin and band-bushing tracks, its lateral contact of the guide pin included. A
/// contact of a tooth takes the materials of the sprocket and of the shoe cylinders, one of a guide pin those without
/// friction of the callback.
///
/// The contacts come from [System::register_custom_collision_callback], so [System::custom_contacts] stays free, and their
/// materials from [System::register_add_contact_callback].
///
/// None, with `world` unchanged, for an ANCF band track, a track without shoes, bodies that are not in the world,
/// a system without a contact law, and a system that already has an add-contact callback.
pub fn connect_sprockets(
    world: &mut System,
    tracks: [(&TrackAssembly, &TrackAssemblyParts, &TrackMaterials); 2],
) -> Option<()> {
    connect_sprockets_with_quirks(world, tracks, false)
}

enum Teeth {
    Single(SinglePinContacts),
    Band(Box<BandContacts>),
    Double(DoublePinSprocket, DoublePinShoe, Vec<[usize; 2]>, bool),
}

pub(crate) fn connect_sprockets_with_quirks(
    world: &mut System,
    tracks: [(&TrackAssembly, &TrackAssemblyParts, &TrackMaterials); 2],
    compiled_quirks: bool,
) -> Option<()> {
    let method = world.contact_method()?;
    if world.add_contact_callback().is_some() {
        return None;
    }
    let mut next = world.clone();
    let mut pairs = Vec::new();
    for (track, parts, materials) in tracks {
        let known = track.shoes.iter().all(|&id| world.body(id).is_some());
        if track.shoes.is_empty() || !known || world.body(track.sprocket).is_none() {
            return None;
        }
        let (gear, shoes) = (track.sprocket, track.shoes.clone());
        let contacts = match &parts.shoe {
            TrackShoe::SinglePin(shoe) => {
                Teeth::Single(SinglePinContacts::new(&parts.sprocket, shoe)?)
            }
            TrackShoe::DoublePin(shoe) => {
                let sprocket = parts.sprocket.double_pin()?;
                if !sprocket.valid() || !shoe.shoe.valid() || track.connectors.len() != shoes.len()
                {
                    return None;
                }
                let connectors = track
                    .connectors
                    .iter()
                    .map(|ids| {
                        let pair = match (shoe.shoe.topology, ids.as_slice()) {
                            (DoublePinTopology::OneConnector, &[id]) => [id, id],
                            (DoublePinTopology::TwoConnectors, &[l, r]) if l != r => [l, r],
                            _ => return None,
                        };
                        pair.iter()
                            .all(|&id| world.body(id).is_some())
                            .then_some(pair)
                    })
                    .collect::<Option<_>>()?;
                Teeth::Double(sprocket, shoe.shoe, connectors, compiled_quirks)
            }
            TrackShoe::Band(shoe) => {
                if shoe.ancf().is_some() {
                    return None;
                }
                let mut contacts = BandContacts::new(&parts.sprocket, shoe)?;
                contacts.compiled_quirks = compiled_quirks;
                Teeth::Band(Box::new(contacts))
            }
        };
        next.register_custom_collision_callback(Arc::new(move |world: &System| {
            sprocket_hits(world, &contacts, gear, &shoes)
        }))?;
        // The composite depends on the two materials only.
        let any = Hit {
            a: gear,
            b: *track.shoes.first()?,
            contact: contact_at(Vec3::ZERO),
        };
        let composite = |a: &ContactMaterialData, b: &ContactMaterialData| {
            let both = [a.create_material(method)?, b.create_material(method)?];
            next.composite(&any, Some(both))
        };
        let guide = guide_material();
        pairs.push((
            gear,
            composite(&materials.sprocket, &materials.shoe_sprocket)?,
            composite(&guide, &guide)?,
        ));
    }
    next.register_add_contact_callback(Some(AddContactCallback::new(
        move |hit: &Hit, composite| {
            for (gear, cylinder, guide) in &pairs {
                if hit.a == *gear {
                    *composite = *cylinder;
                } else if hit.b == *gear {
                    *composite = *guide;
                }
            }
        },
    )));
    *world = next;
    Some(())
}

fn contact_at(point: Vec3) -> Contact {
    Contact {
        point_a: point,
        point_b: point,
        normal: Vec3::Z,
        depth: 0.,
        effective_radius: 0.1,
    }
}

/// The contacts of one sprocket. Those of the guide pins name the shoe first, which marks them for their own material;
/// the gear has no shapes, so that no other contact names it. A pose that [SinglePinContacts::query] refuses gives a contact
/// that is not finite, with which the step fails.
fn sprocket_hits(world: &System, contacts: &Teeth, gear: usize, shoes: &[usize]) -> Vec<Hit> {
    let frame = |id| {
        world
            .body(id)
            .map(|b| Frame::new(b.position, b.orientation))
    };
    let mut hits = Vec::new();
    for (i, &id) in shoes.iter().enumerate() {
        let mut add = |guide: bool, body: usize, c: Contact| {
            hits.push(if guide {
                let contact = Contact {
                    point_a: c.point_b,
                    point_b: c.point_a,
                    normal: -c.normal,
                    ..c
                };
                Hit {
                    a: id,
                    b: gear,
                    contact,
                }
            } else {
                Hit {
                    a: gear,
                    b: body,
                    contact: c,
                }
            });
        };
        let query = |(at, shoe)| {
            match contacts {
                Teeth::Single(single) => {
                    for h in single.query(at, shoe, true)? {
                        add(h.guide, id, h.contact);
                    }
                }
                Teeth::Band(band) => {
                    for h in band.contacts(at, shoe, true)? {
                        add(h.feature == BandFeature::GuidePin, id, h.contact);
                    }
                }
                Teeth::Double(sprocket, spec, connectors, quirks) => {
                    let [left, right] = *connectors.get(i)?;
                    let bodies = DoublePinBodies {
                        shoe,
                        connector_left: frame(left)?,
                        connector_right: frame(right)?,
                    };
                    let (contacts, first_right) =
                        sprocket.connector_contacts(spec, at, &bodies, true)?;
                    for (j, h) in contacts.into_iter().enumerate() {
                        // The archived callback uses its arc centre as the right arc's start point.
                        if !*quirks || h.feature != DoublePinFeature::ArcRight {
                            let connector = if j < first_right { left } else { right };
                            add(h.guide(), connector, h.contact);
                        }
                    }
                }
            }
            Some(())
        };
        if frame(gear).zip(frame(id)).and_then(query).is_none() {
            return vec![Hit {
                a: gear,
                b: id,
                contact: contact_at(Vec3::new(f64::NAN, 0., 0.)),
            }];
        };
    }
    hits
}
