//! ChArchiveJSON and ChArchiveBinary archives of one [FunctionLaw], written through a
//! `std::shared_ptr` of its base class, over the generic archive
//! [model](crate::chrono_serialization::model).
//!
//! The text and the stream are those of the compiled classes, with these exceptions,
//! which `compiled_quirks` turns off:
//! - `ArchiveOut` of ChFunctionPositionLine and ChFunctionPositionXYZFunctions writes the
//!   version of the base class twice (ChFunctionPositionLine.cpp:79,
//!   ChFunctionPositionXYZFunctions.cpp:52), and `ArchiveIn` asks for the version of the
//!   class, so that the compiled class cannot read its own archive. Here the version of the
//!   class is written, and the compiled class reads it.
//! - ChFunctionRotationBSpline and ChFunctionRotationSQUAD do not archive their knots. A
//!   curve whose knots are not the uniform ones of the constructor is refused.
//! - The JSON text of a ChFunctionRotationSetpoint in the mode OVERRIDE names it so; the
//!   compiled class writes SOH, since ChFunctionPositionSetpoint.cpp:112 and
//!   ChFunctionRotationSetpoint.cpp:110 define a class of one name. The reader takes both.
//! - Numbers that are not finite have no JSON form
//!   ([ArchiveOutJson]).
//!
//! The reader takes what the compiled classes write in both forms, and rebuilds the
//! uniform knots. The compiled ChFunctionRotationBSpline keeps the knots of its default
//! constructor and reads past their end; ChFunctionRotationSQUAD, whose default constructor
//! throws, ChFunctionBSpline and ChFunctionSineStep, which have none, cannot be read at
//! all. SQUAD archives the order `p`, which no constructor sets: 3 here, as
//! [crate::squad::Squad::order].
use super::class_table::{
    function_class, Family, FunctionClass, Kind, OwnVersion, FUNCTION_CLASSES,
};
use super::law::{Field, Fields, FunctionLaw, PositionLaw, RotationLaw, SharedLaw};
use super::law::{ScalarLaw, SegmentLine};
use crate::{
    chrono_serialization::{
        archive_in::ArchiveIn,
        binary::LongWidth,
        binary_out::ArchiveOutBinary,
        json_out::ArchiveOutJson,
        model::{Archive, ClassObject, EnumMapper, NameValue, Pointer, Value},
    },
    math::{Quat, Vec3},
};
use std::collections::HashMap;

/// Most values in the tables of all integrals of one archive.
pub const MAX_TABLE_VALUES: u64 = 1_000_000;

const MATRIX_TAG: &str = "N6chrono26ChMatrix_dense_version_tagE";
const VECTOR2: &str = "N6chrono9ChVector2IdEE";
const VECTOR3: &str = "N6chrono9ChVector3IdEE";
const QUATERNION: &str = "N6chrono12ChQuaternionIdEE";
const LINE: &str = "N6chrono6ChLineE";
const GEOMETRY_TYPES: [&str; 20] = [
    "NONE",
    "SPHERE",
    "ELLIPSOID",
    "BOX",
    "CYLINDER",
    "TRIANGLE",
    "CAPSULE",
    "CONE",
    "LINE",
    "LINE_ARC",
    "LINE_BEZIER",
    "LINE_CAM",
    "LINE_PATH",
    "LINE_POLY",
    "LINE_SEGMENT",
    "ROUNDED_BOX",
    "ROUNDED_CYLINDER",
    "TRIANGLEMESH",
    "TRIANGLEMESH_CONNECTED",
    "TRIANGLEMESH_SOUP",
];
const LINE_SEGMENT: i32 = 14;

/// The settings of a writer.
#[derive(Clone, Copy, Debug, Default)]
pub struct FunctionArchiveOptions {
    /// Six significant digits, as `ChArchiveOutJSON(stream, false)`.
    pub short_numbers: bool,
    /// The bytes of the compiled classes where the archive cannot be read back.
    pub compiled_quirks: bool,
}

fn version(class: &str) -> NameValue {
    NameValue::new("", Value::Version(class.into(), 0))
}

fn choice(names: impl Iterator<Item = (&'static str, i32)>, value: i32) -> Value {
    let mut mapper = EnumMapper::new(value);
    for (name, id) in names {
        mapper.add_mapping(name, id);
    }
    Value::Enum(mapper)
}

/// The members of an object written by value, such as ChVector3d.
fn value_object(archive: &mut Archive, class: &str, members: &[(&str, f64)]) -> Value {
    let mut all = vec![version(class)];
    all.extend(
        members
            .iter()
            .map(|(name, x)| NameValue::new(name, Value::Double(*x))),
    );
    Value::Object(archive.add(ClassObject::new(class, all)))
}

fn list(type_name: &str, items: Vec<Value>, item: Value) -> Value {
    let mut value = Value::list(type_name, items);
    if let Value::Container(c) = &mut value {
        c.item = Some(Box::new(item));
    }
    value
}

/// The model of laws under construction: each shared law is one object.
#[derive(Default)]
struct Builder {
    // The version tokens that ArchiveOut writes instead of those that ArchiveIn reads, and
    // the enum names of the compiled ArchiveOut.
    compiled: bool,
    archive: Archive,
    shared: HashMap<usize, usize>,
}

impl Builder {
    fn quaternion(&mut self, q: Quat) -> Value {
        let members = [("e0", q.w), ("e1", q.x), ("e2", q.y), ("e3", q.z)];
        value_object(&mut self.archive, QUATERNION, &members)
    }

    fn vector3(&mut self, v: Vec3) -> Value {
        let members = [("x", v.x), ("y", v.y), ("z", v.z)];
        value_object(&mut self.archive, VECTOR3, &members)
    }

    fn vector(&mut self, v: &[f64]) -> Value {
        let data = v.iter().map(|x| Value::Double(*x)).collect();
        Value::Object(self.archive.add(ClassObject::new(
            "N5Eigen6MatrixIdLin1ELi1ELi0ELin1ELi1EEE",
            vec![
                NameValue::new("", Value::Version(MATRIX_TAG.into(), 1)),
                NameValue::new("rows", Value::UnsignedLong(v.len() as u64)),
                NameValue::new("columns", Value::UnsignedLong(1)),
                NameValue::new("data", list("Pd", data, Value::Double(0.))),
            ],
        )))
    }

    fn segment(&mut self, line: &SegmentLine) -> usize {
        let members = vec![
            version("ChLineSegment"),
            version(LINE),
            version("N6chrono10ChGeometryE"),
            NameValue::new(
                "ChGeometry__Type",
                choice(GEOMETRY_TYPES.into_iter().zip(0..), LINE_SEGMENT),
            ),
            NameValue::new("closed", Value::Bool(line.closed)),
            NameValue::new("complexityU", Value::Int(line.complexity)),
            NameValue::new("pA", self.vector3(line.start)),
            NameValue::new("pB", self.vector3(line.end)),
        ];
        let mut object = ClassObject::new("N6chrono13ChLineSegmentE", members);
        object.registered = Some("ChLineSegment".into());
        self.archive.add(object)
    }

    fn table(&mut self, points: &[(f64, f64)]) -> Value {
        let mut pair = |x: f64, y: f64| {
            self.archive
                .pair("12_wrap_pair", Value::Double(x), Value::Double(y))
        };
        let item = pair(0., 0.);
        let items = points.iter().map(|(x, y)| pair(*x, *y)).collect();
        list("St3mapIddSt4lessIdESaISt4pairIKddEEE", items, item)
    }

    fn value(&mut self, field: &Field, kind: Kind) -> Result<Value, String> {
        Ok(match field {
            Field::Real(x) => Value::Double(*x),
            Field::Int(i) => Value::Int(*i),
            Field::Unsigned(u) => Value::Unsigned(*u),
            Field::Bool(b) => Value::Bool(*b),
            Field::Reals(v) if kind == Kind::Vector => self.vector(v),
            Field::Reals(v) => {
                let items = v.iter().map(|x| Value::Double(*x)).collect();
                list("St6vectorIdSaIdEE", items, Value::Double(0.))
            }
            Field::Table(points) => self.table(points),
            Field::Vector2([x, y]) => {
                value_object(&mut self.archive, VECTOR2, &[("x", *x), ("y", *y)])
            }
            Field::Vector3(v) => self.vector3(*v),
            Field::Quaternion(q) => self.quaternion(*q),
            Field::Quaternions(v) => {
                let items = v.iter().map(|q| self.quaternion(*q)).collect();
                let item = self.quaternion(Quat::IDENTITY);
                list("St6vectorIN6chrono12ChQuaternionIdEESaIS2_EE", items, item)
            }
            Field::Choice(k) => match kind {
                // The first name of a value is written: the names of one value are in
                // the order documented, compiled.
                Kind::Choice(names) if self.compiled => {
                    choice(names.iter().rev().copied(), *k as i32)
                }
                Kind::Choice(names) => choice(names.iter().copied(), *k as i32),
                _ => return Err("not an enum member".into()),
            },
            Field::Function(f) => {
                Value::Shared(Pointer::to(self.shared_law(f)?, Family::Scalar.type_name()))
            }
            Field::Line(line) => Value::Shared(Pointer::to(self.segment(line), LINE)),
        })
    }

    fn shared_law(&mut self, law: &SharedLaw) -> Result<usize, String> {
        if let Some(object) = self.shared.get(&law.address()) {
            return Ok(*object);
        }
        let object = self.object(law.law().class(), &law.law().fields()?)?;
        self.shared.insert(law.address(), object);
        Ok(object)
    }

    /// The object of one law.
    fn object(&mut self, class: &FunctionClass, fields: &[Field]) -> Result<usize, String> {
        let own = match class.own_version {
            OwnVersion::Both => true,
            OwnVersion::Neither => false,
            OwnVersion::Read => !self.compiled,
        };
        let mut members = Vec::with_capacity(fields.len() + 2);
        if own {
            members.push(version(class.name));
        }
        members.push(version(class.family.type_name()));
        for (field, (name, kind)) in fields.iter().zip(class.members) {
            members.push(NameValue::new(name, self.value(field, *kind)?));
        }
        let type_name = format!("N6chrono{}{}E", class.name.len(), class.name);
        let mut object = ClassObject::new(&type_name, members);
        object.registered = Some(class.name.into());
        Ok(self.archive.add(object))
    }

    /// The object that `ArchiveIn` reads a class into: any values, and null pointers.
    fn template(&mut self, class: &FunctionClass) -> Result<usize, String> {
        let zero = Vec3::new(0., 0., 0.);
        let field = |kind: Kind| match kind {
            Kind::Real | Kind::Function | Kind::Line => Field::Real(0.),
            Kind::Int => Field::Int(0),
            Kind::Unsigned => Field::Unsigned(0),
            Kind::Bool => Field::Bool(false),
            Kind::Reals | Kind::Vector => Field::Reals(Vec::new()),
            Kind::Table => Field::Table(Vec::new()),
            Kind::Vector2 => Field::Vector2([0.; 2]),
            Kind::Vector3 => Field::Vector3(zero),
            Kind::Quaternion => Field::Quaternion(Quat::IDENTITY),
            Kind::Quaternions => Field::Quaternions(Vec::new()),
            Kind::Choice(_) => Field::Choice(0),
        };
        let fields: Vec<_> = class.members.iter().map(|m| field(m.1)).collect();
        let object = self.object(class, &fields)?;
        for (name, kind) in class.members {
            let null = match kind {
                Kind::Function => Pointer::null(Family::Scalar.type_name()),
                Kind::Line => Pointer::null(LINE),
                _ => continue,
            };
            let members = &mut self.archive.objects[object].members;
            if let Some(m) = members.iter_mut().find(|m| m.name == *name) {
                m.value = Value::Shared(null);
            }
        }
        Ok(object)
    }

    /// An abstract base class: what a pointer creates when its `_type` is not registered.
    fn base(&mut self, type_name: &str, name: &str) -> usize {
        let mut object = ClassObject::new(type_name, Vec::new());
        object.registered = Some(name.into());
        self.archive.add(object)
    }
}

/// The laws of a model that was read.
struct Reader<'a> {
    archive: &'a Archive,
    classes: &'a HashMap<usize, String>,
    // None while the operands of a law are read: a law that holds itself.
    laws: HashMap<usize, Option<SharedLaw>>,
    table_values: u64,
}

impl Reader<'_> {
    fn number(&self, object: &ClassObject, name: &str) -> Result<f64, String> {
        match object.members.iter().find(|m| m.name == name) {
            Some(NameValue {
                value: Value::Double(x),
                ..
            }) => Ok(*x),
            _ => Err(format!("Cannot find '{name}'")),
        }
    }

    fn numbers<const N: usize>(&self, object: usize, names: [&str; N]) -> Result<[f64; N], String> {
        let mut out = [0.; N];
        for (x, name) in out.iter_mut().zip(names) {
            *x = self.number(&self.archive.objects[object], name)?;
        }
        Ok(out)
    }

    fn vector3(&self, value: &Value) -> Result<Vec3, String> {
        match value {
            Value::Object(i) => {
                let [x, y, z] = self.numbers(*i, ["x", "y", "z"])?;
                Ok(Vec3::new(x, y, z))
            }
            _ => Err("not a vector".into()),
        }
    }

    fn quaternion(&self, value: &Value) -> Result<Quat, String> {
        match value {
            Value::Object(i) => {
                let [w, x, y, z] = self.numbers(*i, ["e0", "e1", "e2", "e3"])?;
                Ok(Quat::new(w, x, y, z))
            }
            _ => Err("not a quaternion".into()),
        }
    }

    fn vector(&self, object: usize, name: &str) -> Result<Vec<f64>, String> {
        let members = &self.archive.objects[object].members;
        let [_, rows, columns, data] = members.as_slice() else {
            return Err(format!("Cannot find '{name}'"));
        };
        let size = match (&rows.value, &columns.value) {
            (Value::UnsignedLong(rows), Value::UnsignedLong(columns)) => rows.checked_mul(*columns),
            _ => None,
        };
        let list = self.items(&data.value)?;
        // The compiled reader allocates rows and columns before it counts the data.
        if columns.value != Value::UnsignedLong(1) || size != Some(list.len() as u64) {
            return Err(format!(
                "the rows and columns of '{name}' do not match its data"
            ));
        }
        list.iter().map(real).collect()
    }

    fn items<'v>(&self, value: &'v Value) -> Result<&'v [Value], String> {
        match value {
            Value::Container(c) => Ok(&c.items),
            _ => Err("not an array".into()),
        }
    }

    fn target(&self, pointer: &Value, name: &str) -> Result<usize, String> {
        match pointer {
            // The compiled classes call a null operand.
            Value::Shared(p) => p
                .target
                .ok_or_else(|| format!("'{name}' is a null pointer")),
            _ => Err("not a pointer".into()),
        }
    }

    fn field(&mut self, member: &NameValue, kind: Kind) -> Result<Field, String> {
        let name = &member.name;
        Ok(match (&member.value, kind) {
            (Value::Double(x), Kind::Real) => Field::Real(*x),
            (Value::Int(i), Kind::Int) => Field::Int(*i),
            (Value::Unsigned(u), Kind::Unsigned) => Field::Unsigned(*u),
            (Value::Bool(b), Kind::Bool) => Field::Bool(*b),
            (v, Kind::Reals) => {
                Field::Reals(self.items(v)?.iter().map(real).collect::<Result<_, _>>()?)
            }
            (Value::Object(i), Kind::Vector) => Field::Reals(self.vector(*i, name)?),
            (v, Kind::Table) => {
                let mut points = Vec::new();
                for item in self.items(v)? {
                    let Value::Object(i) = item else {
                        return Err("not a pair".into());
                    };
                    let [x, y] = self.numbers(*i, ["first", "second"])?;
                    points.push((x, y));
                }
                Field::Table(points)
            }
            (Value::Object(i), Kind::Vector2) => Field::Vector2(self.numbers(*i, ["x", "y"])?),
            (v, Kind::Vector3) => Field::Vector3(self.vector3(v)?),
            (v, Kind::Quaternion) => Field::Quaternion(self.quaternion(v)?),
            (v, Kind::Quaternions) => Field::Quaternions(
                self.items(v)?
                    .iter()
                    .map(|q| self.quaternion(q))
                    .collect::<Result<_, _>>()?,
            ),
            (Value::Enum(m), Kind::Choice(names)) => usize::try_from(m.value_as_int())
                .ok()
                .filter(|_| names.iter().any(|n| n.1 == m.value_as_int()))
                .map(Field::Choice)
                .ok_or_else(|| format!("'{name}' has no value {}", m.value_as_int()))?,
            (v, Kind::Function) => Field::Function(self.shared_law(self.target(v, name)?)?),
            (v, Kind::Line) => Field::Line(self.line(self.target(v, name)?)?),
            _ => return Err(format!("'{name}' has another type")),
        })
    }

    fn line(&self, object: usize) -> Result<SegmentLine, String> {
        let source = &self.archive.objects[object];
        if source.registered_name() != "ChLineSegment" {
            return Err(self.unregistered(object));
        }
        let find = |name: &str| {
            let member = source.members.iter().find(|m| m.name == name);
            member
                .map(|m| &m.value)
                .ok_or_else(|| format!("Cannot find '{name}'"))
        };
        let (Value::Bool(closed), Value::Int(complexity)) = (find("closed")?, find("complexityU")?)
        else {
            return Err("not a ChLineSegment".into());
        };
        Ok(SegmentLine {
            start: self.vector3(find("pA")?)?,
            end: self.vector3(find("pB")?)?,
            closed: *closed,
            complexity: *complexity,
        })
    }

    /// The message of the class factory for the `_type` of a pointer.
    fn unregistered(&self, object: usize) -> String {
        let class = self.classes.get(&object).map_or("", String::as_str);
        format!("Cannot call CallConstructorDefault(). Class {class} not registered, and is without default constructor.")
    }

    /// The class of an object that a pointer to `family` holds, and its members.
    fn object(&mut self, object: usize, family: Family) -> Result<Fields, String> {
        let archive = self.archive;
        let source = &archive.objects[object];
        let class =
            function_class(source.registered_name()).ok_or_else(|| self.unregistered(object))?;
        if class.family != family {
            // The compiled reader reinterprets the object.
            return Err(format!("a {} is no {}", class.name, family.name()));
        }
        let members = source
            .members
            .iter()
            .filter(|m| !matches!(m.value, Value::Version(..)));
        let mut fields = Vec::with_capacity(class.members.len());
        for (member, (_, kind)) in members.zip(class.members) {
            fields.push(self.field(member, *kind)?);
        }
        Ok(Fields::new(class, fields))
    }

    fn shared_law(&mut self, object: usize) -> Result<SharedLaw, String> {
        match self.laws.get(&object) {
            Some(Some(law)) => return Ok(law.clone()),
            Some(None) => return Err("a function is its own operand".into()),
            None => {}
        }
        self.laws.insert(object, None);
        let fields = self.object(object, Family::Scalar)?;
        self.table_values += fields.table_values();
        if self.table_values > MAX_TABLE_VALUES {
            return Err(format!(
                "the integrals hold more than {MAX_TABLE_VALUES} values"
            ));
        }
        let law = SharedLaw::new(ScalarLaw::from_fields(fields)?)?;
        self.laws.insert(object, Some(law.clone()));
        Ok(law)
    }
}

fn real(value: &Value) -> Result<f64, String> {
    match value {
        Value::Double(x) => Ok(*x),
        _ => Err("not a number".into()),
    }
}

impl FunctionLaw {
    /// The model of `std::shared_ptr<Base> name`.
    fn model(&self, name: &str, compiled_quirks: bool) -> Result<(Archive, NameValue), String> {
        if let Self::Rotation(law) = self {
            if !compiled_quirks && !law.uniform_knots() {
                return Err(format!(
                    "the archive of a {} does not hold its knots",
                    law.class().name
                ));
            }
        }
        let mut builder = Builder {
            compiled: compiled_quirks,
            ..Builder::default()
        };
        let object = match self {
            Self::Scalar(law) => builder.shared_law(law)?,
            _ => builder.object(self.class(), &self.fields()?)?,
        };
        let pointer = Pointer::to(object, self.family().type_name());
        Ok((
            builder.archive,
            NameValue::new(name, Value::Shared(pointer)),
        ))
    }

    /// `archive_out << CHNVP(pointer, name)` on a ChArchiveOutJSON: the text of the file.
    pub fn write_json(
        &self,
        name: &str,
        options: FunctionArchiveOptions,
    ) -> Result<String, String> {
        let (archive, value) = self.model(name, options.compiled_quirks)?;
        let mut out = ArchiveOutJson::new(!options.short_numbers);
        out.compiled_quirks = options.compiled_quirks;
        out.write(&archive, &value)?;
        Ok(out.finish())
    }

    /// `archive_out << CHNVP(pointer)` on a ChArchiveOutBinary. The numbers are always
    /// exact.
    pub fn write_binary(
        &self,
        long: LongWidth,
        options: FunctionArchiveOptions,
    ) -> Result<Vec<u8>, String> {
        let (archive, value) = self.model("", options.compiled_quirks)?;
        let mut out = ArchiveOutBinary::new(long);
        out.compiled_quirks = options.compiled_quirks;
        out.write(&archive, &value)?;
        Ok(out.bytes().to_vec())
    }

    /// Read a law with `read`, which fills the model value of a null pointer to the base
    /// class. `compiled` leaves out the version that two compiled classes do not write.
    fn read_with(
        family: Family,
        name: &str,
        compiled: bool,
        mut reader: ArchiveIn,
        read: impl FnOnce(&mut ArchiveIn, &mut Archive, &mut NameValue) -> Result<(), String>,
    ) -> Result<Self, String> {
        let mut builder = Builder {
            compiled,
            ..Builder::default()
        };
        let mut templates = Vec::with_capacity(FUNCTION_CLASSES.len() + 5);
        for class in FUNCTION_CLASSES {
            templates.push(builder.template(class)?);
        }
        let zero = Vec3::new(0., 0., 0.);
        templates.push(builder.segment(&SegmentLine::new(zero, zero)));
        for base in Family::ALL {
            templates.push(builder.base(base.type_name(), base.name()));
        }
        templates.push(builder.base(LINE, "ChLine"));
        let mut archive = builder.archive;
        reader.templates = templates;
        let mut value = NameValue::new(name, Value::Shared(Pointer::null(family.type_name())));
        read(&mut reader, &mut archive, &mut value)?;
        for (class, version) in reader.class_versions() {
            let known = i32::from(class == MATRIX_TAG);
            if version.is_some_and(|v| v != known) {
                return Err(format!("the archive has another version of {class}"));
            }
        }
        let mut laws = Reader {
            archive: &archive,
            classes: reader.shared_pointers(),
            laws: HashMap::new(),
            table_values: 0,
        };
        let object = laws.target(&value.value, name)?;
        Ok(match family {
            Family::Scalar => Self::Scalar(laws.shared_law(object)?),
            Family::Position => {
                Self::Position(PositionLaw::from_fields(laws.object(object, family)?)?)
            }
            Family::Rotation => {
                Self::Rotation(RotationLaw::from_fields(laws.object(object, family)?)?)
            }
        })
    }

    /// `archive_in >> CHNVP(pointer, name)` on a ChArchiveInJSON, with the exception texts
    /// of the compiled reader. `text` holds at most
    /// [MAX_DOCUMENT](crate::chrono_serialization::archive_in::MAX_DOCUMENT) bytes.
    pub fn read_json(family: Family, name: &str, text: &str) -> Result<Self, String> {
        // The members of a document have names, so that the version that the compiled
        // writer leaves out need not be asked for.
        Self::read_with(
            family,
            name,
            true,
            ArchiveIn::json(),
            |reader, archive, value| reader.read_json(archive, value, text).map(|_| ()),
        )
    }

    /// A law from its members alone: the JSON text of [FunctionLaw::write_json] without the
    /// version tokens, named `fun`. A pointer has `_type`, and `_object_ID` (a number above
    /// 0 of its own) or the `_reference_ID` of an earlier one.
    pub fn from_members(family: Family, text: &str) -> Result<Self, String> {
        let mut reader = ArchiveIn::json();
        reader.use_versions = false;
        Self::read_with(family, "fun", true, reader, |reader, archive, value| {
            reader.read_json(archive, value, text).map(|_| ())
        })
    }

    /// `archive_in >> CHNVP(pointer)` on a ChArchiveInBinary: the whole of `bytes`.
    pub fn read_binary(family: Family, bytes: &[u8], long: LongWidth) -> Result<Self, String> {
        let read = |compiled| {
            Self::read_with(
                family,
                "fun",
                compiled,
                ArchiveIn::binary(),
                |reader, archive, value| {
                    let used = reader.read_binary(archive, value, bytes, long)?;
                    if used < bytes.len() {
                        return Err(format!("{} bytes follow the function", bytes.len() - used));
                    }
                    Ok(())
                },
            )
        };
        // A stream has no names: try the version that ArchiveIn asks for, then the stream
        // of the compiled ArchiveOut, whose first number is no version there.
        read(false).or_else(|e| match family {
            Family::Position => read(true).map_err(|_| e),
            _ => Err(e),
        })
    }
}
