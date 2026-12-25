//! `ChGlyphs` (chrono/assets/ChGlyphs.h) as a shape that is filled glyph by glyph: points
//! with named properties per glyph, such as the vectors `V` and the colors `color`.
//! [GlyphShape::glyphs] gives the batch that [Glyphs::irrlicht] draws. Positions and the
//! size are in meters. Rejected input returns None and leaves the shape unchanged.
use super::shape::ShapeProperties;
use crate::{
    color::Color,
    glyphs::Glyphs,
    math::{Frame, Quat, Vec3},
    surface::{MeshProperty, PropertyKind},
};

/// `ChGlyphs::eCh_GlyphType`, in its order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GlyphMode {
    #[default]
    Point,
    Vector,
    Coordsys,
    Tensor,
}

impl GlyphMode {
    pub const ALL: [Self; 4] = [Self::Point, Self::Vector, Self::Coordsys, Self::Tensor];

    /// The name of the C++ enumerator, as an archive writes it.
    pub fn as_str(self) -> &'static str {
        [
            "GLYPH_POINT",
            "GLYPH_VECTOR",
            "GLYPH_COORDSYS",
            "GLYPH_TENSOR",
        ][self as usize]
    }
}

const VECTORS: (&str, PropertyKind) = ("V", PropertyKind::Vector);
const ROTATIONS: (&str, PropertyKind) = ("rot", PropertyKind::Quaternion);
const COLORS: (&str, PropertyKind) = ("color", PropertyKind::Color);
const EIGENVALUES: (&str, PropertyKind) = ("eigenvalues", PropertyKind::Vector);

/// `ChGlyphs`.
#[derive(Clone, Debug, PartialEq)]
pub struct GlyphShape {
    pub properties: ShapeProperties,
    /// `SetZbufferHide`: whether other geometry hides the glyphs.
    pub zbuffer_hide: bool,
    pub(super) mode: GlyphMode,
    pub(super) points: Vec<Vec3>,
    pub(super) data: Vec<MeshProperty>,
    size: f64,
}

impl Default for GlyphShape {
    fn default() -> Self {
        Self {
            properties: ShapeProperties::default(),
            zbuffer_hide: true,
            mode: GlyphMode::Point,
            points: Vec::new(),
            data: Vec::new(),
            size: 0.002,
        }
    }
}

impl GlyphShape {
    /// Most numbers of the points and properties of one shape.
    pub const MAX_VALUES: usize = 1 << 21;
    /// Most properties of one shape.
    pub const MAX_PROPERTIES: usize = crate::surface::property_archive::MAX_PROPERTIES;

    /// `GetDrawMode`.
    pub fn draw_mode(&self) -> GlyphMode {
        self.mode
    }

    /// `SetDrawMode`: also adds the property `V` for vectors and `rot` for frames. None
    /// without room for the property.
    pub fn set_draw_mode(&mut self, mode: GlyphMode) -> Option<()> {
        let needed: &[_] = match mode {
            GlyphMode::Vector => &[VECTORS],
            GlyphMode::Coordsys => &[ROTATIONS],
            _ => &[],
        };
        self.room(needed, 0)?;
        for &p in needed {
            self.require(p);
        }
        self.mode = mode;
        Some(())
    }

    /// `Reserve`: resizes the points and every property to `count` glyphs. New points are
    /// zero, new colors white; the first glyphs keep their values.
    pub fn reserve(&mut self, count: usize) -> Option<()> {
        self.check_size(self.width(), count)?;
        self.points.resize(count, Vec3::ZERO);
        for p in &mut self.data {
            p.set_size(count, true);
        }
        Some(())
    }

    /// The glyphs; their number is `GetNumberOfGlyphs`.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// `GetGlyphsSize`: the thickness of the symbols, 0.002 by default.
    pub fn glyphs_size(&self) -> f64 {
        self.size
    }

    /// `SetGlyphsSize`: finite and not negative.
    pub fn set_glyphs_size(&mut self, size: f64) -> Option<()> {
        (size.is_finite() && size >= 0.).then(|| self.size = size)
    }

    /// `getProperties`: the properties per glyph, in the order added.
    pub fn properties_per_glyph(&self) -> &[MeshProperty] {
        &self.data
    }

    /// `AddProperty`: a property with one value for each glyph.
    pub fn add_property(&mut self, property: MeshProperty) -> Option<()> {
        (property.valid(self.points.len()) && self.data.len() < Self::MAX_PROPERTIES)
            .then_some(())?;
        self.check_size(self.width() + property.kind.width(), self.points.len())?;
        self.data.push(property);
        Some(())
    }

    /// `SetGlyphPoint`: glyph `id`, with zero glyphs before it as needed.
    pub fn set_glyph_point(&mut self, id: usize, point: Vec3, color: Color) -> Option<()> {
        self.set(GlyphMode::Point, id, point, &[], &[(COLORS, &rgb(color)?)])
    }

    /// `SetGlyphVector`.
    pub fn set_glyph_vector(
        &mut self,
        id: usize,
        point: Vec3,
        vector: Vec3,
        color: Color,
    ) -> Option<()> {
        let v = [vector.x, vector.y, vector.z];
        let values: [(_, &[f64]); 2] = [(VECTORS, &v), (COLORS, &rgb(color)?)];
        self.set(GlyphMode::Vector, id, point, &[VECTORS], &values)
    }

    /// `SetGlyphVectorLocal`: a vector with its own local basis.
    pub fn set_glyph_vector_local(
        &mut self,
        id: usize,
        point: Vec3,
        vector: Vec3,
        rotation: Quat,
        color: Color,
    ) -> Option<()> {
        let v = [vector.x, vector.y, vector.z];
        let q = wxyz(rotation)?;
        let values: [(_, &[f64]); 3] = [(VECTORS, &v), (ROTATIONS, &q), (COLORS, &rgb(color)?)];
        self.set(GlyphMode::Vector, id, point, &[VECTORS], &values)
    }

    /// `SetGlyphCoordsys`.
    pub fn set_glyph_coordsys(&mut self, id: usize, frame: Frame) -> Option<()> {
        let q = wxyz(frame.rotation)?;
        let mode = GlyphMode::Coordsys;
        self.set(mode, id, frame.position, &[ROTATIONS], &[(ROTATIONS, &q)])
    }

    /// `SetGlyphTensor`: the principal axes and the eigenvalues along them.
    pub fn set_glyph_tensor(
        &mut self,
        id: usize,
        point: Vec3,
        basis: Quat,
        eigenvalues: Vec3,
    ) -> Option<()> {
        let e = [eigenvalues.x, eigenvalues.y, eigenvalues.z];
        let q = wxyz(basis)?;
        let values: [(_, &[f64]); 2] = [(ROTATIONS, &q), (EIGENVALUES, &e)];
        self.set(GlyphMode::Tensor, id, point, &[], &values)
    }

    fn set(
        &mut self,
        mode: GlyphMode,
        id: usize,
        point: Vec3,
        by_mode: &[(&str, PropertyKind)],
        values: &[((&str, PropertyKind), &[f64])],
    ) -> Option<()> {
        let finite = point.is_finite() && values.iter().all(|v| v.1.iter().all(|x| x.is_finite()));
        finite.then_some(())?;
        let needed: Vec<_> = values.iter().map(|v| v.0).collect();
        let count = self.points.len().max(id.checked_add(1)?);
        self.room(&needed, count)?;
        for &p in by_mode {
            self.require(p);
        }
        self.mode = mode;
        let at: Vec<_> = needed.iter().map(|&p| self.require(p)).collect();
        self.points.resize(count, Vec3::ZERO);
        self.points[id] = point;
        for p in &mut self.data {
            if p.len() < count {
                p.set_size(count, true);
            }
        }
        for (i, (_, v)) in at.into_iter().zip(values) {
            self.data[i].data[id * v.len()..][..v.len()].copy_from_slice(v);
        }
        Some(())
    }

    fn find(&self, (name, kind): (&str, PropertyKind)) -> Option<usize> {
        self.data
            .iter()
            .position(|p| p.name == name && p.kind == kind)
    }

    // The index of a property, added with a zero for each glyph when it is missing.
    fn require(&mut self, (name, kind): (&str, PropertyKind)) -> usize {
        self.find((name, kind)).unwrap_or_else(|| {
            let mut p = MeshProperty {
                name: name.to_owned(),
                kind,
                min: 0.,
                max: 1.,
                data: Vec::new(),
            };
            p.set_size(self.points.len(), true);
            self.data.push(p);
            self.data.len() - 1
        })
    }

    // Numbers for each glyph.
    fn width(&self) -> usize {
        3 + self.data.iter().map(|p| p.kind.width()).sum::<usize>()
    }

    fn check_size(&self, width: usize, count: usize) -> Option<()> {
        (count.checked_mul(width)? <= Self::MAX_VALUES).then_some(())
    }

    // Whether `count` glyphs with the properties `needed` fit.
    fn room(&self, needed: &[(&str, PropertyKind)], count: usize) -> Option<()> {
        let new: Vec<_> = needed.iter().filter(|p| self.find(**p).is_none()).collect();
        (self.data.len() + new.len() <= Self::MAX_PROPERTIES).then_some(())?;
        let width = self.width() + new.iter().map(|p| p.1.width()).sum::<usize>();
        self.check_size(width, count.max(self.points.len()))
    }

    pub(super) fn valid(&self) -> bool {
        self.data.len() <= Self::MAX_PROPERTIES
            && self.points.iter().all(|p| p.is_finite())
            && self.data.iter().all(|p| p.valid(self.points.len()))
            && self.check_size(self.width(), self.points.len()).is_some()
    }

    /// The glyphs of the draw mode for [Glyphs::irrlicht]. A frame or tensor with a zero
    /// rotation, as that of a glyph that no call has set, is left out. None when the shape
    /// lacks a property of the mode.
    pub fn glyphs(&self) -> Option<Glyphs> {
        let rows = |p| Some(&self.data[self.find(p)?].data);
        let vectors = |p| -> Option<Vec<Vec3>> {
            let rows = rows(p)?.as_chunks::<3>().0;
            Some(rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect())
        };
        let colors = || -> Option<Vec<Color>> {
            let rows = rows(COLORS)?.as_chunks::<3>().0;
            Some(
                rows.iter()
                    .map(|c| Color::new(c[0] as f32, c[1] as f32, c[2] as f32))
                    .collect(),
            )
        };
        let frames = || -> Option<Vec<Option<Frame>>> {
            let rows = rows(ROTATIONS)?.as_chunks::<4>().0;
            let frame = |(&p, &[w, x, y, z]): (&Vec3, &[f64; 4])| {
                let q = Quat::new(w, x, y, z);
                q.norm().is_normal().then(|| Frame::new(p, q))
            };
            Some(self.points.iter().zip(rows).map(frame).collect())
        };
        let points = self.points.iter().copied();
        Some(match self.mode {
            _ if self.points.is_empty() => Glyphs::Points(Vec::new()),
            GlyphMode::Point => Glyphs::Points(points.zip(colors()?).collect()),
            GlyphMode::Vector => {
                let rows = points.zip(vectors(VECTORS)?).zip(colors()?);
                Glyphs::Vectors(rows.map(|((p, v), c)| (p, v, c)).collect())
            }
            GlyphMode::Coordsys => Glyphs::Frames(frames()?.into_iter().flatten().collect()),
            GlyphMode::Tensor => {
                let rows = frames()?.into_iter().zip(vectors(EIGENVALUES)?);
                Glyphs::Tensors(rows.filter_map(|(f, e)| Some((f?, e))).collect())
            }
        })
    }
}

fn wxyz(q: Quat) -> Option<[f64; 4]> {
    q.is_finite().then_some([q.w, q.x, q.y, q.z])
}

fn rgb(c: Color) -> Option<[f64; 3]> {
    let c = [c.r, c.g, c.b];
    c.iter()
        .all(|x| (0.0..=1.).contains(x))
        .then(|| c.map(f64::from))
}
