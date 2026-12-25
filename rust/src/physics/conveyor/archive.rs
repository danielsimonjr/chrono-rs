//! `ChConveyor::ArchiveOut`, `ArchiveIn` and the copy of a conveyor (ChConveyor.cpp).
use super::{Conveyor, Error};
use crate::{
    collision::{
        archive::{write_model, Seen},
        CollisionModel, CollisionShape,
    },
    geometry::archive::{class, Reader, Writer, MAX_BYTES},
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::ContactMaterial,
        item_archive::{read_material, ItemRecord, SMC},
        particle_cloud::archive::bound_margin,
        Body, System,
    },
    vehicle_json::Object,
};

const CONVEYOR: &str = "ChConveyor";
const BODY: &str = "ChBody";
const MARKER: &str = "ChMarker";
const LOCK: &str = "ChLinkLockLock";
const CONST: &str = "ChFunctionConst";
const RAMP: &str = "ChFunctionRamp";
const FUNCTION: &str = "N6chrono10ChFunctionE";
const MOVING: &str = "N6chrono13ChFrameMovingIdEE";

/// What the text of a conveyor holds beside the data of a [Conveyor].
#[derive(Clone, Debug, PartialEq)]
pub struct ConveyorRecord {
    pub item: ItemRecord,
    /// The items inside the conveyor: the truss, its marker, the plate, its marker and the internal lock.
    pub parts: [ItemRecord; 5],
    /// The surface of the plate shape. The plate body has its own surface values, which an archive neither reads nor
    /// writes.
    pub material: ContactMaterial,
}

impl Default for ConveyorRecord {
    /// Items without a name and the NSC material of the ChConveyor constructor.
    fn default() -> Self {
        Self {
            item: ItemRecord::default(),
            parts: Default::default(),
            material: ContactMaterial::Nsc(Default::default()),
        }
    }
}

/// The values of a document that a conveyor can have.
struct State<'a> {
    pose: Frame,
    speed: f64,
    belt: Vec3,
    /// The collision envelope of the plate, in m.
    envelope: f32,
    gravity: Vec3,
    truss: &'a Body,
    plate: &'a Body,
}

fn constant(w: &mut Writer, key: &str) -> Option<()> {
    w.object(key, |w| {
        w.identity(CONST);
        w.version(CONST, 0);
        w.version(FUNCTION, 0);
        w.raw("m_constant", 0);
        Some(())
    })
}

fn reference(w: &mut Writer, key: &str, class: &str, id: u32) -> Option<()> {
    w.object(key, |w| {
        w.text("_type", class);
        w.raw("_reference_ID", id);
        Some(())
    })
}

/// `ChFrameMoving::ArchiveOut` with a linear velocity and no other rate.
fn moving(w: &mut Writer, pose: Frame, velocity: Vec3) -> Option<()> {
    w.version(MOVING, 0);
    w.version(class::FRAME, 0);
    w.coordsys("m_csys", pose)?;
    let rotation = Quat::new(0., 0., 0., 0.);
    for (key, position) in [("m_csys_dt", velocity), ("m_csys_dtdt", Vec3::ZERO)] {
        w.coordsys(key, Frame { position, rotation })?;
    }
    Some(())
}

/// `ChBody::ArchiveOut` of the truss or the plate with its marker. Returns the IDs of both.
fn write_body(
    w: &mut Writer,
    key: &str,
    state: &State,
    [item, marker]: [&ItemRecord; 2],
    model: Option<(&CollisionModel, bool)>,
) -> Option<[u32; 2]> {
    let (body, velocity) = match model {
        Some(_) => (state.plate, state.belt),
        None => (state.truss, Vec3::ZERO),
    };
    let mut ids = [0; 2];
    w.object(key, |w| {
        ids[0] = w.identity(BODY);
        w.version(BODY, 0);
        item.write(w)?;
        w.version("N6chrono11ChBodyFrameE", 0);
        moving(w, state.pose, velocity)?;
        // The compiled plate is a free body that each update puts back on the truss.
        for (key, flag) in [
            ("fixed", model.is_none()),
            ("collide", model.is_some()),
            ("limit_speed", false),
            ("disable_gyrotorque", false),
            ("is_sleeping", false),
            ("allow_sleeping", true),
            ("candidate_sleeping", false),
        ] {
            w.raw(key, flag);
        }
        w.objects("markers", [()], |w, ()| {
            ids[1] = w.identity(MARKER);
            w.version(MARKER, 0);
            marker.write_object(w)?;
            moving(w, Frame::IDENTITY, Vec3::ZERO)?;
            w.text("m_motion_type", "FUNCTIONS");
            for key in ["m_motion_X", "m_motion_Y", "m_motion_Z", "m_motion_ang"] {
                constant(w, key)?;
            }
            w.vector("m_motion_axis", Vec3::Z)?;
            reference(w, "m_body", BODY, ids[0])
        })?;
        w.objects("forces", [(); 0], |_, ()| Some(()))?;
        match model {
            Some((model, quirks)) => w.object("collision_model", |w| {
                w.object_id();
                write_model(w, &mut Seen::default(), model, quirks, (BODY, ids[0]))
            })?,
            None => w.null("collision_model"),
        }
        w.vector("gyro", Vec3::ZERO)?;
        w.vector("Xforce", state.gravity * body.mass())?;
        w.vector("Xtorque", Vec3::ZERO)?;
        w.object("variables", |w| {
            w.version("ChVariablesBodyOwnMass", 0);
            w.version("N6chrono11ChVariablesE", 0);
            w.raw("ndof", 6);
            w.raw("disabled", model.is_none());
            w.raw("offset", 0);
            w.number("mass", body.mass())?;
            w.object("inertia", |w| {
                w.version(class::MATRIX, 1);
                w.raw("rows", 3);
                w.raw("columns", 3);
                w.numbers("data", body.inertia_tensor().as_flattened())
            })
        })?;
        for (key, value) in [
            ("max_speed", 0.5),
            ("max_wvel", std::f32::consts::TAU),
            ("sleep_time", 0.6),
            ("sleep_minspeed", 0.1),
            ("sleep_minwvel", 0.04),
            ("sleep_starttime", 0.),
        ] {
            w.raw(key, value);
        }
        Some(())
    })?;
    Some(ids)
}

/// `ChLinkLockLock::ArchiveOut` between the markers of the truss and the plate.
fn write_lock(
    w: &mut Writer,
    state: &State,
    item: &ItemRecord,
    [truss, plate]: [[u32; 2]; 2],
) -> Option<()> {
    w.object("internal_link", |w| {
        w.identity(LOCK);
        w.version(LOCK, 0);
        w.version("N6chrono13ChLinkMarkersE", 0);
        w.version("N6chrono6ChLinkE", 0);
        w.version("N6chrono10ChLinkBaseE", 0);
        item.write(w)?;
        w.raw("disabled", false);
        w.raw("valid", true);
        w.raw("broken", false);
        reference(w, "m_body1", BODY, truss[0])?;
        reference(w, "m_body2", BODY, plate[0])?;
        reference(w, "marker1", MARKER, truss[1])?;
        reference(w, "marker2", MARKER, plate[1])?;
        w.raw("d_restlength", 0);
        w.object("motion_X", |w| {
            w.identity(RAMP);
            w.version(RAMP, 0);
            w.version(FUNCTION, 0);
            w.number("m_y0", state.speed * item.time)?;
            w.number("m_ang_coeff", -state.speed)
        })?;
        for key in [
            "motion_Y",
            "motion_Z",
            "motion_ang",
            "motion_ang2",
            "motion_ang3",
        ] {
            constant(w, key)?;
        }
        w.vector("motion_axis", Vec3::Z)?;
        w.text("angle_set", "ANGLE_AXIS");
        Some(())
    })
}

fn document(state: &State, record: &ConveyorRecord, quirks: bool) -> Option<String> {
    let bare = state.plate.collision_model()?;
    let mut model = CollisionModel::default();
    let same = model.set_envelope(state.envelope)
        && model.set_family_group(bare.family_group())
        && model.set_family_mask(bare.family_mask())
        && model.set_safe_margin(bound_margin(state.plate, bare.safe_margin()))
        && bare.shape_instances().iter().all(|si| {
            CollisionShape::new(si.shape.geometry().clone(), Some(record.material))
                .is_some_and(|shape| model.add_shape(shape, si.frame))
        });
    same.then_some(())?;
    Writer::document("conveyor", |w| {
        w.version(CONVEYOR, 0);
        record.item.write(w)?;
        w.number("conveyor_speed", state.speed)?;
        let [truss, truss_marker, plate, plate_marker, lock] = &record.parts;
        let truss = write_body(w, "conveyor_truss", state, [truss, truss_marker], None)?;
        let plate = write_body(
            w,
            "conveyor_plate",
            state,
            [plate, plate_marker],
            Some((&model, quirks)),
        )?;
        write_lock(w, state, lock, [truss, plate])
    })
}

/// The item of an archive object. Its visual model and cameras are compared with the whole text later.
fn item(o: &Object) -> Option<ItemRecord> {
    Some(ItemRecord {
        name: o.string("m_name")?.to_owned(),
        tag: o.signed("m_tag")?,
        time: o.number("ChTime")?,
    })
}

/// The material of a shape, with the rules of the other archives.
fn material(o: &Object) -> Option<ContactMaterial> {
    Reader::document(&format!("{{\"material\":{}}}", o.to_archive()?), |r, n| {
        let smc = n.text("_type")? == SMC;
        r.identity(n)?;
        read_material(r, n, smc)
    })
}

fn components<const N: usize>(o: &Object, keys: [&str; N]) -> Option<[f64; N]> {
    let mut out = [0.; N];
    for (key, value) in keys.into_iter().zip(&mut out) {
        *value = o.number(key).filter(|v| v.is_finite())?;
    }
    Some(out)
}

/// The document with sorted keys and one form of each number, without negative zeros.
fn sorted(o: &Object) -> Option<String> {
    let mut out = String::new();
    for part in o
        .to_archive()?
        .split_inclusive(['{', '}', '[', ']', ',', ':'])
    {
        let (word, end) = part.split_at(part.len() - 1);
        match word.parse::<f64>() {
            Ok(x) => out += &format!("{}", x + 0.),
            Err(_) => out += word,
        }
        out += end;
    }
    Some(out)
}

/// Copy the values of `text` that the next update of a ChConveyor computes again: the rates of the plate, the applied
/// forces and the start of the ramp.
fn copy_computed(own: &mut Object, text: &Object) -> Option<()> {
    for part in ["conveyor_truss", "conveyor_plate"] {
        let from = text.object(part)?;
        let to = own.object_mut(part)?;
        let vector = |o: &Object, key: &str| components(o.object(key)?, ["x", "y", "z"]);
        let mut copy = |key: &str| {
            to.object(key)?;
            to.insert_object(key, from.object(key)?.clone());
            Some(())
        };
        vector(from, "Xforce")?;
        copy("Xforce")?;
        if part == "conveyor_plate" {
            for key in ["m_csys_dt", "m_csys_dtdt"] {
                let rate = from.object(key)?;
                vector(rate, "pos")?;
                components(rate.object("rot")?, ["e0", "e1", "e2", "e3"])?;
                rate.only_keys(&["pos", "rot"]).then_some(())?;
                copy(key)?;
            }
        }
    }
    let start = text.object("internal_link")?.object("motion_X")?;
    let start = start.number("m_y0").filter(|v| v.is_finite())?;
    own.object_mut("internal_link")?
        .object_mut("motion_X")?
        .set_number("m_y0", start)
}

impl Conveyor {
    fn state<'a>(&self, world: &'a System, pose: Frame, speed: f64) -> Option<State<'a>> {
        Some(State {
            pose,
            speed,
            belt: self.belt(pose, speed),
            envelope: world.body(self.plate)?.collision_envelope as f32,
            gravity: world.gravity,
            truss: world.body(self.truss)?,
            plate: world.body(self.plate)?,
        })
    }

    /// `ChConveyor::ArchiveOut`, as `{"conveyor": {...}}`: the item, the belt speed, the truss and the plate with a marker
    /// each, and the internal ChLinkLockLock, as after an update of the C++ system. The family of the plate is written in a
    /// form that the C++ reader refuses, for C++ loses it; `compiled_quirks` gives the C++ text. None for an invalid record
    /// and for bodies that are no longer those of the conveyor.
    pub fn to_archive(
        &self,
        world: &System,
        record: &ConveyorRecord,
        compiled_quirks: bool,
    ) -> Option<String> {
        let state = self.state(world, self.coordsys(world)?, self.speed)?;
        document(&state, record, compiled_quirks)
    }

    /// `ChConveyor::ArchiveIn`: take the belt speed, the pose and the collision envelope of the plate. The rest must be what [Self::to_archive]
    /// writes for this conveyor in that state, with the size and masses of its bodies and a fixed truss at rest; the rates
    /// of the plate, the applied forces and the ramp start of the lock can have any value, for each update computes them
    /// again. Returns the items and the surface of the text, or None with the system and the conveyor unchanged.
    pub fn restore_archive(&mut self, world: &mut System, text: &str) -> Option<ConveyorRecord> {
        self.check(world).ok()?;
        if text.len() > MAX_BYTES {
            return None;
        }
        let whole = Object::parse_archive(text)?;
        let mut keys = whole.keys();
        let root = whole.object(keys.next()?)?;
        keys.next().is_none().then_some(())?;
        let (truss, plate) = (
            root.object("conveyor_truss")?,
            root.object("conveyor_plate")?,
        );
        let marker = |body: &Object| item(body.objects("markers")?.first()?);
        let model = plate.object("collision_model")?;
        let shape = model.objects("m_shape_instances")?.first()?;
        let surface = shape.object("shape")?.object("m_material")?;
        let record = ConveyorRecord {
            item: item(root)?,
            parts: [
                item(truss)?,
                marker(truss)?,
                item(plate)?,
                marker(plate)?,
                item(root.object("internal_link")?)?,
            ],
            material: material(surface)?,
        };
        let csys = truss.object("m_csys")?;
        let [x, y, z] = components(csys.object("pos")?, ["x", "y", "z"])?;
        let [e0, e1, e2, e3] = components(csys.object("rot")?, ["e0", "e1", "e2", "e3"])?;
        let pose = Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(e0, e1, e2, e3),
        };
        ((pose.rotation.norm() - 1.).abs() < 1e-9).then_some(())?;
        let speed = root.number("conveyor_speed").filter(|v| v.is_finite())?;
        let envelope = model.number("model_envelope")? as f32;
        let state = State {
            envelope,
            ..self.state(world, pose, speed)?
        };
        state.belt.is_finite().then_some(())?;
        let quirks = model.object("family_group").is_some();
        let own = Object::parse_archive(&document(&state, &record, quirks)?)?;
        let mut own = own.object("conveyor")?.clone();
        copy_computed(&mut own, root)?;
        (sorted(&own)? == sorted(root)?).then_some(())?;

        self.speed = speed;
        self.place(world, pose).ok()?;
        world.body_mut(self.plate)?.collision_envelope = f64::from(envelope);
        Some(record)
    }

    /// The copy constructor and `Clone` of ChConveyor: a new conveyor of new bodies with the pose, belt speed, size,
    /// surface and `compiled_quirks` of this one. `Clone` of [Conveyor] gives another handle of the same bodies.
    pub fn duplicate(&self, world: &mut System) -> Result<Self, Error> {
        self.check(world)?;
        let pose = self.coordsys(world).ok_or(Error::InvalidBody)?;
        let plate = world.body(self.plate).ok_or(Error::InvalidBody)?;
        let size = plate.cuboid.ok_or(Error::InvalidBody)?.lengths();
        let (material, smc) = (plate.material, plate.smc_material);
        let envelope = plate.collision_envelope;
        let mut copy = Self::new(world, size.x, size.y, size.z)?;
        copy.speed = self.speed;
        copy.compiled_quirks = self.compiled_quirks;
        copy.set_material_surface(world, material, smc)?;
        copy.place(world, pose)?;
        world
            .body_mut(copy.plate)
            .ok_or(Error::InvalidBody)?
            .collision_envelope = envelope;
        Ok(copy)
    }
}
