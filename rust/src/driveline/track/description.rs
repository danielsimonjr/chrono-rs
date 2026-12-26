//! JSON readers of ChTrackAssemblySinglePin (TrackAssemblySinglePin),
//! ChTrackAssemblyDoublePin (TrackAssemblyDoublePin), ChTrackAssemblyBandBushing
//! (TrackAssemblyBandBushing) and ChTrackAssemblyBandANCF (TrackAssemblyBandANCF).
//!
//! An assembly description names the part files of a track and gives the
//! location of the sprocket, the idler, each suspension and each roller in the
//! assembly frame. [TrackAssemblyDescription::from_json] reads the description
//! alone. [TrackAssemblyDescription::load] reads every part through a caller
//! supplied file reader, as Chrono does through its data path, and
//! [TrackAssemblyParts] turns the parts into the specifications of the chain
//! assembly. The `Output` flags only select what Chrono writes to its output
//! files; the reader checks their type and drops them.
use super::ancf::AncfLayers;
use super::band::{BandShoe, BandSpec, BandWheel};
use super::{
    shoe::{index, positive, ShapeKind},
    DamperSuspension, DoublePinSpec, Idler, SinglePinSpec, SprocketProfile, TrackShoe,
    TrackSprocket, TrackWheel,
};
use crate::{
    brake::{BrakeSpec, SimpleBrakeSpec},
    math::{Frame, Vec3},
    vehicle_json::Object,
};

/// Linear and rotational bushing coefficients (ReadBushingDataJSON). The
/// optional `DOF` block gives the coefficients of the free axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BushingData {
    /// Stiffness in N/m and damping in N·s/m of the constrained translations.
    pub linear: [f64; 2],
    /// Stiffness in N·m/rad and damping in N·m·s/rad of the constrained rotations.
    pub rotational: [f64; 2],
    /// Same four values for the free degree of freedom.
    pub dof: Option<[f64; 4]>,
}

impl BushingData {
    pub(super) fn from_object(data: &Object) -> Option<Self> {
        let four = |o: &Object| {
            Some([
                o.number("Stiffness Linear")?,
                o.number("Damping Linear")?,
                o.number("Stiffness Rotational")?,
                o.number("Damping Rotational")?,
            ])
        };
        let [kl, dl, kr, dr] = four(data)?;
        let dof = if data.contains("DOF") {
            Some(four(data.object("DOF")?)?)
        } else {
            None
        };
        let result = Self {
            linear: [kl, dl],
            rotational: [kr, dr],
            dof,
        };
        result.valid().then_some(result)
    }

    /// Stiffness and damping matrices of the bushing of a revolute joint in the joint frame
    /// (`ChJoint::CreateBushing`): the free rotation about Z has the rotational values of
    /// the `DOF` block, or none.
    pub(super) fn revolute(&self) -> [[[f64; 6]; 6]; 2] {
        let free = self.dof.unwrap_or_default();
        [0, 1].map(|n| {
            let mut m = [[0.; 6]; 6];
            for (i, row) in m.iter_mut().enumerate() {
                row[i] = match i {
                    0..=2 => self.linear[n],
                    3 | 4 => self.rotational[n],
                    _ => free[2 + n],
                };
            }
            m
        })
    }

    pub fn valid(&self) -> bool {
        self.linear
            .into_iter()
            .chain(self.rotational)
            .chain(self.dof.into_iter().flatten())
            .all(|v| v.is_finite() && v >= 0.)
    }
}

/// The pin layout of the chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChainKind {
    SinglePin,
    DoublePin,
    BandBushing,
    BandAncf,
}

impl ChainKind {
    /// `GetTemplateName` of ChTrackAssemblySinglePin, ChTrackAssemblyDoublePin,
    /// ChTrackAssemblyBandBushing and ChTrackAssemblyBandANCF.
    pub fn template_name(self) -> &'static str {
        match self {
            Self::SinglePin => "TrackAssemblySinglePin",
            Self::DoublePin => "TrackAssemblyDoublePin",
            Self::BandBushing => "TrackAssemblyBandBushing",
            Self::BandAncf => "TrackAssemblyBandANCF",
        }
    }
}

/// A part file and its location in the assembly frame in m.
#[derive(Clone, Debug, PartialEq)]
pub struct PartRef {
    pub file: String,
    pub location: Vec3,
}

/// A suspension file, its location and its flags.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionRef {
    pub file: String,
    pub location: Vec3,
    /// A suspension without shock has no damper element.
    pub has_shock: bool,
    /// The arm is locked to the chassis.
    pub lock_arm: bool,
}

/// The shoe file, the shoe count and the optional connection elements.
#[derive(Clone, Debug, PartialEq)]
pub struct ShoeRef {
    pub file: String,
    pub count: usize,
    /// Stiffness in N·m/rad and damping in N·m·s/rad of the bending RSDA between
    /// shoes (`RSDA Data`).
    pub rsda: Option<[f64; 2]>,
    /// Bushings between shoes (`Bushing Data`).
    pub bushing: Option<BushingData>,
}

/// The content of a track assembly description file.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackAssemblyDescription {
    pub chain: ChainKind,
    pub sprocket: PartRef,
    pub brake: String,
    pub idler: PartRef,
    pub suspensions: Vec<SuspensionRef>,
    pub rollers: Vec<PartRef>,
    pub shoes: ShoeRef,
    /// The layers and the contact material of the web mesh (`TrackAssemblyBandANCF`).
    pub web: Option<AncfLayers>,
}

fn flag(object: &Object, key: &str) -> Option<()> {
    if object.contains(key) {
        object.boolean(key)?;
    }
    Some(())
}

fn part(object: &Object, key: &str) -> Option<PartRef> {
    let part = object.object(key)?;
    flag(part, "Output")?;
    Some(PartRef {
        file: nonempty(part.string("Input File")?)?,
        location: part.vector("Location").filter(|v| v.is_finite())?,
    })
}

fn nonempty(file: &str) -> Option<String> {
    (!file.is_empty() && !file.contains('\0')).then(|| file.to_owned())
}

impl TrackAssemblyDescription {
    /// Read a Chrono TrackAssemblySinglePin, TrackAssemblyDoublePin, TrackAssemblyBandBushing
    /// or TrackAssemblyBandANCF file.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        let chain = match fields.part()? {
            ("TrackAssembly", "TrackAssemblySinglePin") => ChainKind::SinglePin,
            ("TrackAssembly", "TrackAssemblyDoublePin") => ChainKind::DoublePin,
            ("TrackAssembly", "TrackAssemblyBandBushing") => ChainKind::BandBushing,
            ("TrackAssembly", "TrackAssemblyBandANCF") => ChainKind::BandAncf,
            _ => return None,
        };
        let brake = fields.object("Brake")?;
        flag(brake, "Output")?;
        let suspensions = fields
            .objects("Suspension Subsystems")?
            .iter()
            .map(|s| {
                flag(s, "Output")?;
                flag(s, "Lock Arm")?;
                Some(SuspensionRef {
                    file: nonempty(s.string("Input File")?)?,
                    location: s.vector("Location").filter(|v| v.is_finite())?,
                    has_shock: s.boolean("Has Shock")?,
                    lock_arm: s.contains("Lock Arm") && s.boolean("Lock Arm")?,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let rollers = if fields.contains("Rollers") {
            fields
                .objects("Rollers")?
                .iter()
                .map(|r| {
                    flag(r, "Output")?;
                    Some(PartRef {
                        file: nonempty(r.string("Input File")?)?,
                        location: r.vector("Location").filter(|v| v.is_finite())?,
                    })
                })
                .collect::<Option<Vec<_>>>()?
        } else {
            Vec::new()
        };
        let shoes = fields.object("Track Shoes")?;
        flag(shoes, "Output")?;
        // A band assembly ignores both blocks, as Chrono does.
        let pins = matches!(chain, ChainKind::SinglePin | ChainKind::DoublePin);
        let rsda = if pins && shoes.contains("RSDA Data") {
            let data = shoes.object("RSDA Data")?;
            let pair = [
                data.number("Stiffness Rotational")?,
                data.number("Damping Rotational")?,
            ];
            if !pair.into_iter().all(|v| v.is_finite() && v >= 0.) {
                return None;
            }
            Some(pair)
        } else {
            None
        };
        let bushing = if pins && shoes.contains("Bushing Data") {
            Some(BushingData::from_object(shoes.object("Bushing Data")?)?)
        } else {
            None
        };
        let result = Self {
            chain,
            sprocket: part(&fields, "Sprocket")?,
            brake: nonempty(brake.string("Input File")?)?,
            idler: part(&fields, "Idler")?,
            suspensions,
            rollers,
            shoes: ShoeRef {
                file: nonempty(shoes.string("Input File")?)?,
                count: index(shoes.number("Number Shoes")?).filter(|&n| n >= 1)?,
                rsda,
                bushing,
            },
            web: match chain {
                ChainKind::BandAncf => Some(AncfLayers::from_object(&fields)?),
                _ => None,
            },
        };
        (!result.suspensions.is_empty()).then_some(result)
    }

    /// Read every part of the track through `read`, which maps a file name of the
    /// description to its text. Each part must agree with the chain kind: the
    /// sprocket and the shoe have the same pin layout as the assembly.
    pub fn load(&self, mut read: impl FnMut(&str) -> Option<String>) -> Option<TrackAssemblyParts> {
        let sprocket = TrackSprocket::from_json(&read(&self.sprocket.file)?)?;
        let shoe_text = read(&self.shoes.file)?;
        let shoe = match self.chain {
            ChainKind::BandBushing | ChainKind::BandAncf => {
                let shoe = BandShoe::from_json(&shoe_text)?;
                if shoe.ancf().is_some() != (self.chain == ChainKind::BandAncf) {
                    return None;
                }
                TrackShoe::Band(Box::new(shoe))
            }
            _ => TrackShoe::from_json(&shoe_text)?,
        };
        let matches = matches!(
            (self.chain, &sprocket.profile, &shoe),
            (
                ChainKind::SinglePin,
                SprocketProfile::SinglePin { .. },
                TrackShoe::SinglePin(_)
            ) | (
                ChainKind::DoublePin,
                SprocketProfile::DoublePin { .. },
                TrackShoe::DoublePin(_)
            ) | (
                ChainKind::BandBushing | ChainKind::BandAncf,
                SprocketProfile::Band { .. },
                TrackShoe::Band(_)
            )
        );
        if !matches {
            return None;
        }
        let brake = TrackBrake::from_json(&read(&self.brake)?)?;
        let idler_text = read(&self.idler.file)?;
        let idler_wheel = wheel(&idler_text, "Idler Wheel Input File", &mut read)?;
        let idler = Idler::from_json(&idler_text)?;
        let mut suspensions = Vec::with_capacity(self.suspensions.len());
        for reference in &self.suspensions {
            let text = read(&reference.file)?;
            suspensions.push(SuspensionParts {
                suspension: DamperSuspension::from_json(&text)?,
                wheel: wheel(&text, "Road Wheel Input File", &mut read)?,
            });
        }
        let rollers = self
            .rollers
            .iter()
            .map(|r| TrackWheel::from_json(&read(&r.file)?))
            .collect::<Option<Vec<_>>>()?;
        Some(TrackAssemblyParts {
            description: self.clone(),
            sprocket,
            brake,
            idler,
            idler_wheel,
            suspensions,
            rollers,
            shoe_primitives: match shoe.contact() {
                Some(contact) => ShapeKind::visual_primitives(&shoe_text, contact)?,
                None => Vec::new(),
            },
            shoe,
        })
    }
}

fn wheel(
    text: &str,
    key: &str,
    read: &mut impl FnMut(&str) -> Option<String>,
) -> Option<TrackWheel> {
    let file = Object::parse_suspension(text)?.string(key)?.to_owned();
    TrackWheel::from_json(&read(&nonempty(&file)?)?)
}

/// A track brake of either model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TrackBrake {
    Simple(SimpleBrakeSpec),
    Shafts(BrakeSpec),
}

impl TrackBrake {
    /// `GetTemplateName` of ChTrackBrakeSimple and ChTrackBrakeShafts.
    pub fn template_name(&self) -> &'static str {
        match self {
            Self::Simple(_) => "TrackBrakeSimple",
            Self::Shafts(_) => "TrackBrakeShafts",
        }
    }

    /// Read a Chrono TrackBrakeSimple or TrackBrakeShafts description.
    pub fn from_json(text: &str) -> Option<Self> {
        match SimpleBrakeSpec::from_json(text) {
            Some(simple) if simple.tracked => Some(Self::Simple(simple)),
            Some(_) => None,
            None => BrakeSpec::from_json(text)
                .filter(|b| b.tracked)
                .map(Self::Shafts),
        }
    }

    /// The brake as numbers: the kind (0 simple, 1 shafts), the maximum torque in
    /// N·m and the shaft inertia in kg·m² (zero for a simple brake).
    pub fn to_numbers(&self) -> [f64; 3] {
        match self {
            Self::Simple(b) => [0., b.max_torque, 0.],
            Self::Shafts(b) => [1., b.max_torque, b.inertia],
        }
    }
}

/// A suspension and its road wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct SuspensionParts {
    pub suspension: DamperSuspension,
    pub wheel: TrackWheel,
}

/// Every part of a track assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackAssemblyParts {
    pub description: TrackAssemblyDescription,
    pub sprocket: TrackSprocket,
    pub brake: TrackBrake,
    pub idler: Idler,
    pub idler_wheel: TrackWheel,
    pub suspensions: Vec<SuspensionParts>,
    pub rollers: Vec<TrackWheel>,
    pub shoe: TrackShoe,
    /// The primitives that draw a pin shoe.
    pub shoe_primitives: Vec<ShapeKind>,
}

impl TrackAssemblyParts {
    /// The assembly as numbers: the kind (0 single pin, 1 double pin, 2 band
    /// bushing, 3 band ANCF), shoe count, suspension count, roller count, sprocket location (3), idler
    /// location (3), the RSDA flag with its stiffness and damping, the bushing
    /// flag with K_lin, D_lin, K_rot, D_rot and the four values of the `DOF`
    /// block, the suspension locations, the roller locations, the sprocket teeth,
    /// the sprocket assembly radius, the idler wheel radius, the road wheel radii
    /// and the roller radii.
    pub fn to_numbers(&self) -> Vec<f64> {
        let d = &self.description;
        let v3 = |v: Vec3| [v.x, v.y, v.z];
        let mut out = vec![
            match d.chain {
                ChainKind::SinglePin => 0.,
                ChainKind::DoublePin => 1.,
                ChainKind::BandBushing => 2.,
                ChainKind::BandAncf => 3.,
            },
            d.shoes.count as f64,
            d.suspensions.len() as f64,
            d.rollers.len() as f64,
        ];
        out.extend(v3(d.sprocket.location));
        out.extend(v3(d.idler.location));
        let [k, c] = d.shoes.rsda.unwrap_or([0.; 2]);
        out.extend([f64::from(d.shoes.rsda.is_some()), k, c]);
        out.push(f64::from(d.shoes.bushing.is_some()));
        if let Some(b) = d.shoes.bushing {
            out.extend(b.linear);
            out.extend(b.rotational);
            out.extend(b.dof.unwrap_or([0.; 4]));
        } else {
            out.extend([0.; 8]);
        }
        for s in &d.suspensions {
            out.extend(v3(s.location));
        }
        for r in &d.rollers {
            out.extend(v3(r.location));
        }
        out.extend([
            self.sprocket.teeth as f64,
            self.sprocket.assembly_radius(),
            self.idler_wheel.radius,
        ]);
        out.extend(self.suspensions.iter().map(|s| s.wheel.radius));
        out.extend(self.rollers.iter().map(|r| r.radius));
        out
    }

    /// Positions of the road wheel bodies for an assembly at `origin` in the
    /// chassis frame, as `ChTrackAssemblySinglePin::Assemble` reads them:
    /// `ChTrackSuspension::Initialize` puts each wheel at the suspension
    /// location, whatever the arm pin.
    fn wheel_centers(&self, origin: Vec3) -> Option<Vec<Vec3>> {
        let chassis = Frame::new(origin, crate::math::Quat::IDENTITY);
        self.description
            .suspensions
            .iter()
            .zip(&self.suspensions)
            .map(|(r, s)| {
                s.suspension.arm_pose(chassis, r.location)?;
                Some(origin + r.location)
            })
            .collect()
    }

    /// The common radius of all road wheels, or `None` if they differ.
    fn wheel_radius(&self) -> Option<f64> {
        let radius = self.suspensions.first()?.wheel.radius;
        self.suspensions
            .iter()
            .all(|s| s.wheel.radius == radius)
            .then_some(radius)
    }

    /// The single-pin chain specification of an assembly at `origin` in the
    /// chassis frame. `None` for a double-pin assembly and for road wheels of
    /// different radii. Rollers do not enter the layout, as in
    /// `ChTrackAssemblySinglePin::Assemble`.
    pub fn single_pin_spec(&self, origin: Vec3) -> Option<SinglePinSpec> {
        let TrackShoe::SinglePin(shoe) = &self.shoe else {
            return None;
        };
        if !origin.is_finite() {
            return None;
        }
        let spec = SinglePinSpec {
            sprocket: origin + self.description.sprocket.location,
            idler: origin + self.description.idler.location,
            road_wheels: self.wheel_centers(origin)?,
            sprocket_radius: self.sprocket.assembly_radius(),
            idler_radius: self.idler_wheel.radius,
            wheel_radius: self.wheel_radius()?,
            pitch: shoe.pitch,
            height: shoe.height,
            count: self.description.shoes.count,
        };
        positive(spec.pitch).then_some(spec)
    }

    /// The belt specification of a band assembly at `origin` in the chassis frame, as
    /// `ChTrackAssemblyBand::FindAssemblyPoints` reads it. `None` for a pin assembly. Rollers do
    /// not enter the layout.
    pub fn band_spec(&self, origin: Vec3) -> Option<BandSpec> {
        let TrackShoe::Band(shoe) = &self.shoe else {
            return None;
        };
        let road_wheels = self
            .wheel_centers(origin)?
            .into_iter()
            .zip(&self.suspensions)
            .map(|(position, s)| BandWheel {
                position,
                radius: s.wheel.radius,
            })
            .collect();
        let spec = BandSpec {
            sprocket: BandWheel {
                position: origin + self.description.sprocket.location,
                radius: self.sprocket.assembly_radius(),
            },
            idler: BandWheel {
                position: origin + self.description.idler.location,
                radius: self.idler_wheel.radius,
            },
            road_wheels,
            tread_length: shoe.tooth_base_length,
            web_length: shoe.web_length,
            web_segments: shoe.web_segments(),
            count: self.description.shoes.count,
        };
        spec.valid().then_some(spec)
    }

    /// The double-pin chain specification of an assembly at `origin`. `None` for a
    /// single-pin assembly and for road wheels of different radii. Rollers do not
    /// enter the layout, as in `ChTrackAssemblyDoublePin::Assemble`.
    pub fn double_pin_spec(&self, origin: Vec3) -> Option<DoublePinSpec> {
        let TrackShoe::DoublePin(shoe) = &self.shoe else {
            return None;
        };
        if !origin.is_finite() {
            return None;
        }
        Some(DoublePinSpec {
            sprocket: origin + self.description.sprocket.location,
            idler: origin + self.description.idler.location,
            road_wheels: self.wheel_centers(origin)?,
            gear: self.sprocket.double_pin()?,
            shoe: shoe.shoe,
            shoe_length: shoe.length,
            shoe_height: shoe.height,
            idler_radius: self.idler_wheel.radius,
            wheel_radius: self.wheel_radius()?,
            count: self.description.shoes.count,
        })
    }
}

/// The driveline of a tracked vehicle file (`ReadDrivelineTVJSON`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TrackDriveline {
    /// `SimpleTrackDriveline`: the maximum differential torque bias.
    Simple { bias: f64 },
    /// `TrackDrivelineBDS`.
    Bds(super::TrackSpec),
}

impl TrackDriveline {
    /// `GetTemplateName` of ChSimpleTrackDriveline and ChTrackDrivelineBDS.
    pub fn template_name(&self) -> &'static str {
        match self {
            Self::Simple { .. } => "SimpleTrackDriveline",
            Self::Bds(_) => "TrackDrivelineBDS",
        }
    }

    /// Read a Chrono SimpleTrackDriveline or TrackDrivelineBDS description.
    pub fn from_json(text: &str) -> Option<Self> {
        super::simple_bias(text)
            .map(|bias| Self::Simple { bias })
            .or_else(|| super::TrackSpec::from_json(text).map(Self::Bds))
    }

    /// The kind (0 simple, 1 BDS) and its parameters: the bias for a simple
    /// driveline; the driveshaft and differential box inertias in kg·m², the
    /// conical gear ratio and the differential locking limit in N·m for a BDS.
    pub fn to_numbers(&self) -> Vec<f64> {
        match self {
            Self::Simple { bias } => vec![0., *bias],
            Self::Bds(s) => vec![1., s.drive_inertia, s.box_inertia, s.ratio, s.lock_limit],
        }
    }
}

/// The content of a Chrono `TrackedVehicle` description file
/// (`TrackedVehicle::Create`): the chassis file, the left and right track
/// assembly files with the lateral offset of each assembly in the chassis frame
/// in m, and the driveline file. The `Output` flags are checked and dropped, as
/// for an assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedVehicleDescription {
    pub name: String,
    pub chassis: String,
    /// Left then right track assembly file.
    pub tracks: [String; 2],
    /// Left then right offset along the chassis Y axis in m.
    pub offsets: [f64; 2],
    pub driveline: String,
}

/// The parts of a tracked vehicle file.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedVehicleParts {
    pub description: TrackedVehicleDescription,
    pub chassis: crate::chassis::ChassisSpec,
    /// Left then right track assembly.
    pub tracks: [TrackAssemblyParts; 2],
    pub driveline: TrackDriveline,
}

impl TrackedVehicleDescription {
    /// Read a Chrono TrackedVehicle file. Chrono asserts the type, the template,
    /// the name and exactly two track assemblies; the reader rejects a file that
    /// breaks one of them.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        if fields.part()? != ("Vehicle", "TrackedVehicle") {
            return None;
        }
        let file = |object: &Object| {
            flag(object, "Output")?;
            nonempty(object.string("Input File")?)
        };
        let [left, right] = fields.objects("Track Assemblies")? else {
            return None;
        };
        let offset = |o: &Object| o.number("Offset").filter(|v| v.is_finite());
        Some(Self {
            name: fields.string("Name")?.to_owned(),
            chassis: file(fields.object("Chassis")?)?,
            tracks: [file(left)?, file(right)?],
            offsets: [offset(left)?, offset(right)?],
            driveline: file(fields.object("Driveline")?)?,
        })
    }

    /// Read the chassis, both track assemblies with their parts and the
    /// driveline through `read`, which maps a file name of the description to
    /// its text.
    pub fn load(
        &self,
        mut read: impl FnMut(&str) -> Option<String>,
    ) -> Option<TrackedVehicleParts> {
        let chassis = crate::chassis::ChassisSpec::from_json(&read(&self.chassis)?)?;
        let mut track =
            |file: &str| TrackAssemblyDescription::from_json(&read(file)?)?.load(&mut read);
        let tracks = [track(&self.tracks[0])?, track(&self.tracks[1])?];
        let driveline = TrackDriveline::from_json(&read(&self.driveline)?)?;
        Some(TrackedVehicleParts {
            description: self.clone(),
            chassis,
            tracks,
            driveline,
        })
    }
}

impl TrackedVehicleParts {
    /// The vehicle `name` of the model table ([crate::vehicle_models]), e.g.
    /// `"M113_Vehicle_SinglePin"`, with every part read from the table.
    pub fn model(name: &str) -> Option<Self> {
        let read = crate::vehicle_models::json;
        TrackedVehicleDescription::from_json(&read(name)?)?.load(read)
    }

    // The chain origin of `side` (0 left, 1 right) in the chassis frame.
    pub(crate) fn origin(&self, side: usize) -> Option<Vec3> {
        Some(Vec3::new(0., *self.description.offsets.get(side)?, 0.))
    }
    /// `TrackedVehicle::Initialize` places each assembly at its offset along the
    /// chassis Y axis: the location in the chassis reference frame of the sprocket
    /// of `side` (0 left, 1 right), in m.
    pub fn sprocket_location(&self, side: usize) -> Option<Vec3> {
        let track = self.tracks.get(side)?;
        Some(
            Vec3::new(0., self.description.offsets[side], 0.) + track.description.sprocket.location,
        )
    }

    /// The location of the idler of `side` in the chassis reference frame, in m.
    pub fn idler_location(&self, side: usize) -> Option<Vec3> {
        let track = self.tracks.get(side)?;
        Some(Vec3::new(0., self.description.offsets[side], 0.) + track.description.idler.location)
    }

    /// The world positions of the sprocket gear and of the idler wheel of each
    /// side, left first, for the chassis reference frame `chassis` in world
    /// coordinates, as `ChSprocket::Initialize` and the idler templates place
    /// them.
    pub fn placed(&self, chassis: Frame) -> Option<[[Vec3; 2]; 2]> {
        let side = |s: usize| -> Option<[Vec3; 2]> {
            let gear = chassis.transform_point(self.sprocket_location(s)?);
            let pose = self.tracks[s]
                .idler
                .carrier_pose(chassis, self.idler_location(s)?)?;
            Some([gear, pose.wheel])
        };
        Some([side(0)?, side(1)?])
    }

    /// Every body of the vehicle after `ChTrackedVehicle::Initialize` at the
    /// chassis reference frame `chassis` in world coordinates, in the order of
    /// the C++ assembly: the chassis, then per side (left first) the sprocket
    /// gear, the idler carrier and wheel, each suspension arm and its road wheel,
    /// the rollers and the shoes, a double-pin shoe followed by its connectors.
    /// The shoes and web segments of a band-bushing track are left out: the port
    /// has no layout of the band. `None` for an invalid chassis frame or a part
    /// that cannot be placed.
    pub fn bodies(&self, chassis: Frame) -> Option<Vec<PlacedBody>> {
        if !chassis.position.is_finite()
            || !chassis.rotation.is_finite()
            || (chassis.rotation.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        let mut out = Vec::new();
        let mut put = |side, kind, index, mass, frame: Frame, com: Vec3| {
            out.push(PlacedBody {
                side,
                kind,
                index,
                mass,
                com: frame.transform_point(com),
                frame,
            });
        };
        let props = &self.chassis.properties;
        put(None, BodyKind::Chassis, 0, props.mass, chassis, props.com);
        let fixed = |p: Vec3| Frame::new(p, chassis.rotation);
        // A pose in the chassis frame, in world coordinates.
        let world = |f: Frame| f.then(chassis);
        for (s, track) in self.tracks.iter().enumerate() {
            let side = Some(s);
            let offset = Vec3::new(0., self.description.offsets[s], 0.);
            let d = &track.description;
            let gear = chassis.transform_point(offset + d.sprocket.location);
            put(
                side,
                BodyKind::Gear,
                0,
                track.sprocket.gear_mass,
                fixed(gear),
                Vec3::ZERO,
            );
            let idler = track
                .idler
                .carrier_pose(chassis, offset + d.idler.location)?;
            let carrier = track.idler.carrier_mass;
            put(
                side,
                BodyKind::IdlerCarrier,
                0,
                carrier,
                idler.carrier,
                Vec3::ZERO,
            );
            let mass = track.idler_wheel.mass;
            put(
                side,
                BodyKind::IdlerWheel,
                0,
                mass,
                fixed(idler.wheel),
                Vec3::ZERO,
            );
            for (i, (r, p)) in d.suspensions.iter().zip(&track.suspensions).enumerate() {
                let arm = p.suspension.arm_pose(chassis, offset + r.location)?;
                put(
                    side,
                    BodyKind::Arm,
                    i,
                    p.suspension.arm_mass,
                    arm.arm,
                    Vec3::ZERO,
                );
                // ChTrackSuspension::Initialize puts the wheel at the suspension
                // location, which need not be the arm pin.
                let wheel = fixed(chassis.transform_point(offset + r.location));
                put(
                    side,
                    BodyKind::RoadWheel,
                    i,
                    p.wheel.mass,
                    wheel,
                    Vec3::ZERO,
                );
            }
            for (i, (r, w)) in d.rollers.iter().zip(&track.rollers).enumerate() {
                let roller = fixed(chassis.transform_point(offset + r.location));
                put(side, BodyKind::Roller, i, w.mass, roller, Vec3::ZERO);
            }
            match &track.shoe {
                TrackShoe::SinglePin(shoe) => {
                    let chain = track.single_pin_spec(offset)?.assemble()?;
                    for (i, f) in chain.shoes.iter().enumerate() {
                        put(side, BodyKind::Shoe, i, shoe.mass, world(*f), Vec3::ZERO);
                    }
                }
                TrackShoe::DoublePin(shoe) => {
                    let chain = track.double_pin_spec(offset)?.assemble()?;
                    // One connector carries both caps and twice the mass.
                    let two = shoe.shoe.topology == super::DoublePinTopology::TwoConnectors;
                    let connector = if two {
                        shoe.connector_mass
                    } else {
                        2. * shoe.connector_mass
                    };
                    for (i, f) in chain.shoes.iter().enumerate() {
                        put(
                            side,
                            BodyKind::Shoe,
                            i,
                            shoe.mass,
                            world(f.shoe),
                            Vec3::ZERO,
                        );
                        let left = world(f.connector_left);
                        put(
                            side,
                            BodyKind::ConnectorLeft,
                            i,
                            connector,
                            left,
                            Vec3::ZERO,
                        );
                        if two {
                            let right = world(f.connector_right);
                            put(
                                side,
                                BodyKind::ConnectorRight,
                                i,
                                connector,
                                right,
                                Vec3::ZERO,
                            );
                        }
                    }
                }
                TrackShoe::Band(shoe) => {
                    let (mass, ..) = shoe.web_segment();
                    if shoe.web_segments() > 1000 {
                        return None;
                    }
                    let rigid = shoe.ancf().is_none();
                    for (i, frames) in track
                        .band_spec(offset)?
                        .assemble()?
                        .shoes
                        .iter()
                        .enumerate()
                    {
                        let (&tread, web) = frames.split_first()?;
                        let kind = BodyKind::Shoe;
                        put(side, kind, i, shoe.tread_mass, world(tread), Vec3::ZERO);
                        for (k, &f) in web.iter().enumerate().filter(|_| rigid) {
                            let kind = BodyKind::WebSegment;
                            put(side, kind, 1000 * i + k, mass, world(f), Vec3::ZERO);
                        }
                    }
                }
            }
        }
        Some(out)
    }
}

/// The kind of a [PlacedBody].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    Chassis,
    Gear,
    IdlerCarrier,
    IdlerWheel,
    Arm,
    RoadWheel,
    Roller,
    Shoe,
    ConnectorLeft,
    ConnectorRight,
    /// A web segment of a band shoe.
    WebSegment,
}

/// A body of a tracked vehicle placed by [TrackedVehicleParts::bodies].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlacedBody {
    /// `None` for the chassis, else 0 left and 1 right.
    pub side: Option<usize>,
    pub kind: BodyKind,
    /// Index of the suspension, roller or shoe; 0 for a single part. Segment `k` of the web of
    /// shoe `i` has the index `1000 i + k`.
    pub index: usize,
    /// Mass in kg.
    pub mass: f64,
    /// World centre of mass in m.
    pub com: Vec3,
    /// World reference frame of the body.
    pub frame: Frame,
}
