//! The archives of the chrono/assets classes, a ChGlyphs that is filled glyph by glyph, the
//! symbols of ChVisualShapeFEA and the geometry of ChVisualShapeSurface.
use super::geometry::{DATA, INPUT};
use crate::{
    assets::{
        glyph_shape::{GlyphMode, GlyphShape},
        record::{Asset, FeaGlyph, FeaShape, GlyphSource, SurfaceShape, VisualShape},
        ASSET_CLASSES,
    },
    color::{Color, Colormap},
    math::{Frame, Quat, Vec3},
    render::fea::DataType,
    surface::{MeshProperty, PropertyKind},
};
use std::cell::RefCell;

thread_local! {
    static GLYPHS: RefCell<GlyphShape> = RefCell::new(GlyphShape::default());
    static SURFACE: RefCell<SurfaceShape> = RefCell::new(SurfaceShape::default());
}

fn emit(text: Option<String>) -> usize {
    text.map_or(0, |text| {
        let n = text.len();
        INPUT.set(text.into_bytes());
        n
    })
}

fn with_input<T>(f: impl FnOnce(&str) -> Option<T>) -> Option<T> {
    INPUT.with_borrow(|bytes| f(std::str::from_utf8(bytes).ok()?))
}

/// Replaces the archive in the input buffer by its complete form. Returns the length, or 0.
#[no_mangle]
pub extern "C" fn asset_archive_read(compiled_quirks: bool) -> usize {
    emit(with_input(|text| {
        Asset::from_archive(text, compiled_quirks)?.to_archive(false)
    }))
}

/// Replaces the plain record in the input buffer by its archive. Returns the length, or 0.
#[no_mangle]
pub extern "C" fn asset_archive_write(compiled_quirks: bool) -> usize {
    emit(with_input(|text| {
        Asset::from_record(text)?.to_archive(compiled_quirks)
    }))
}

/// The archive of the default asset of class `index`. Returns the length, or 0.
#[no_mangle]
pub extern "C" fn asset_archive_default(index: usize) -> usize {
    let class = ASSET_CLASSES.get(index);
    emit(class.and_then(|class| Asset::default_of(class)?.to_archive(false)))
}

fn glyphs(f: impl FnOnce(&mut GlyphShape) -> Option<()>) -> u32 {
    GLYPHS.with_borrow_mut(f).is_some().into()
}

fn v3(row: &[f64]) -> Vec3 {
    Vec3::new(row[0], row[1], row[2])
}

fn quat(row: &[f64]) -> Quat {
    Quat::new(row[0], row[1], row[2], row[3])
}

fn rgb(row: &[f64]) -> Color {
    Color::new(row[0] as f32, row[1] as f32, row[2] as f32)
}

/// Restores the empty ChGlyphs.
#[no_mangle]
pub extern "C" fn glyph_shape_reset() {
    GLYPHS.set(GlyphShape::default());
}

/// ChGlyphs::SetDrawMode in the order of the C++ enum. Returns 1, or 0.
#[no_mangle]
pub extern "C" fn glyph_shape_mode(mode: usize) -> u32 {
    glyphs(|g| g.set_draw_mode(*GlyphMode::ALL.get(mode)?))
}

/// ChGlyphs::Reserve. Returns 1, or 0 above the largest shape.
#[no_mangle]
pub extern "C" fn glyph_shape_reserve(count: usize) -> u32 {
    glyphs(|g| g.reserve(count))
}

/// ChGlyphs::SetGlyphsSize, in m. Returns 1, or 0.
#[no_mangle]
pub extern "C" fn glyph_shape_set_size(size: f64) -> u32 {
    glyphs(|g| g.set_glyphs_size(size))
}

/// ChGlyphs::SetZbufferHide.
#[no_mangle]
pub extern "C" fn glyph_shape_zbuffer(hide: bool) {
    GLYPHS.with_borrow_mut(|g| g.zbuffer_hide = hide);
}

/// Sets glyph `id` from the number buffer: a point and a color (kind 0), a point, vector and
/// color (1), the same and a quaternion (2), a point and quaternion (3) or a point, quaternion
/// and eigenvalues (4). Returns 1, or 0 with the shape unchanged.
#[no_mangle]
pub extern "C" fn glyph_shape_set(kind: u32, id: usize) -> u32 {
    DATA.with_borrow(|d| {
        let expected = *[6, 9, 13, 7, 10].get(kind as usize)?;
        (d.len() == expected).then_some(())?;
        GLYPHS.with_borrow_mut(|g| match kind {
            0 => g.set_glyph_point(id, v3(d), rgb(&d[3..])),
            1 => g.set_glyph_vector(id, v3(d), v3(&d[3..]), rgb(&d[6..])),
            2 => {
                let (v, q, c) = (v3(&d[3..]), quat(&d[9..]), rgb(&d[6..]));
                g.set_glyph_vector_local(id, v3(d), v, q, c)
            }
            3 => g.set_glyph_coordsys(
                id,
                Frame {
                    position: v3(d),
                    rotation: quat(&d[3..]),
                },
            ),
            _ => g.set_glyph_tensor(id, v3(d), quat(&d[3..]), v3(&d[7..])),
        })
    })
    .is_some()
    .into()
}

/// ChGlyphs::AddProperty: the name in the input buffer, the values in the number buffer.
/// Returns 1, or 0.
#[no_mangle]
pub extern "C" fn glyph_shape_add_property(kind: usize, min: f64, max: f64) -> u32 {
    let Some(name) = with_input(|name| (name.len() <= 1024).then(|| name.to_owned())) else {
        return 0;
    };
    let kinds = [
        PropertyKind::Scalar,
        PropertyKind::Vector,
        PropertyKind::Quaternion,
        PropertyKind::Color,
    ];
    let Some(&kind) = kinds.get(kind) else {
        return 0;
    };
    if DATA.with_borrow(Vec::len) > GlyphShape::MAX_VALUES {
        return 0;
    }
    let data = DATA.with_borrow(Vec::clone);
    glyphs(|g| {
        g.add_property(MeshProperty {
            name,
            kind,
            data,
            min,
            max,
        })
    })
}

/// Writes the draw mode, the size, the depth flag, the number of properties and the points to
/// the number buffer. Returns the count.
#[no_mangle]
pub extern "C" fn glyph_shape_points() -> usize {
    GLYPHS.with_borrow(|g| {
        DATA.with_borrow_mut(|d| {
            d.clear();
            d.extend([
                g.draw_mode() as u32 as f64,
                g.glyphs_size(),
                f64::from(g.zbuffer_hide),
                g.properties_per_glyph().len() as f64,
            ]);
            d.extend(g.points().iter().flat_map(|p| [p.x, p.y, p.z]));
            d.len()
        })
    })
}

/// Writes the kind, least and largest value, length of the name and values of property `i` to
/// the number buffer and its name to the input buffer. Returns the count, or 0.
#[no_mangle]
pub extern "C" fn glyph_shape_property(i: usize) -> usize {
    GLYPHS.with_borrow(|g| {
        let Some(p) = g.properties_per_glyph().get(i) else {
            return 0;
        };
        INPUT.set(p.name.clone().into_bytes());
        DATA.with_borrow_mut(|d| {
            d.clear();
            d.extend([p.kind as u32 as f64, p.min, p.max, p.name.len() as f64]);
            d.extend(&p.data);
            d.len()
        })
    })
}

/// The Irrlicht buffer of the glyphs, as `glyphs_irrlicht` writes it. Returns the count, or 0.
#[no_mangle]
pub extern "C" fn glyph_shape_irrlicht(vector_scale: f64) -> usize {
    let view = GLYPHS.with_borrow(|g| {
        // No mode draws more than 65536 vertices, of three at least for each glyph.
        (g.points().len() <= 65536 / 3).then_some(())?;
        g.glyphs()?
            .irrlicht(g.glyphs_size(), vector_scale, g.zbuffer_hide)
    });
    view.map_or(0, super::glyphs::emit)
}

/// ChVisualShapeFEA::Update of the symbols. The number buffer holds the symbol scale and
/// thickness, the color range, the mesh color and the symbol color, then 25 numbers for each
/// node or element: position, whether it has a rotation, the rotation, whether it has a vector,
/// the vector, whether it has principal axes, and value and direction of the three axes.
/// Replaces the glyphs. Returns 1, or 0 with them unchanged.
#[no_mangle]
pub extern "C" fn glyph_shape_fea(glyph: usize, data: usize, map: usize, zbuffer: bool) -> u32 {
    let shape = DATA.with_borrow(|d| {
        let (head, rows) = d.split_at_checked(10)?;
        let color = |row: &[f64]| {
            let valid = row.iter().all(|x| (0.0..=1.).contains(x));
            valid.then(|| rgb(row))
        };
        let (rows, rest) = rows.as_chunks::<25>();
        // Three glyphs of an element take the most room.
        (rest.is_empty() && rows.len() <= GlyphShape::MAX_VALUES / 27).then_some(())?;
        let sources: Vec<_> = rows
            .iter()
            .map(|r| GlyphSource {
                position: v3(r),
                rotation: (r[3] != 0.).then(|| quat(&r[4..])),
                vector: (r[8] != 0.).then(|| v3(&r[9..])),
                principal: (r[12] != 0.).then(|| [13, 17, 21].map(|i| (r[i], v3(&r[i + 1..])))),
            })
            .collect();
        let mut fea = FeaShape {
            glyph: *FeaGlyph::ALL.get(glyph)?,
            data: *DataType::ALL.get(data)?,
            colormap: *Colormap::ALL.get(map)?,
            zbuffer_hide: zbuffer,
            symbols_scale: head[0],
            symbols_thickness: head[1],
            range: [head[2], head[3]],
            mesh_color: color(&head[4..7])?,
            symbols_color: color(&head[7..10])?,
            ..FeaShape::default()
        };
        fea.update_glyphs(&sources).cloned()
    });
    shape.map(|shape| GLYPHS.set(shape)).is_some().into()
}

/// Sets the ChVisualShapeSurface from the record in the input buffer. Returns 1, or 0 with the
/// shape unchanged.
#[no_mangle]
pub extern "C" fn surface_shape_load() -> u32 {
    let shape = with_input(|text| match Asset::from_record(text)? {
        Asset::Shape(shape) => match shape.as_ref() {
            VisualShape::Surface(s) => Some(s.clone()),
            _ => None,
        },
        _ => None,
    });
    shape.map(|shape| SURFACE.set(shape)).is_some().into()
}

/// ChVisualShapeSurface::GetBoundingBox to the number buffer: 6, or 0 without a surface.
#[no_mangle]
pub extern "C" fn surface_shape_box() -> usize {
    SURFACE.with_borrow(|s| {
        s.bounding_box().map_or(0, |b| {
            DATA.set(vec![b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
            6
        })
    })
}
