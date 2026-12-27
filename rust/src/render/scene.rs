// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Meshes, materials and placed objects, packed for the GPU.
//!
//! Vertex data goes to the GPU once. A new pose changes only the instance buffer.
use super::{
    shapes::{Geometry, Segments},
    view::{linear, View},
};
use crate::{
    color::Color,
    geometry::Aabb,
    math::{Frame, Vec3},
};
use std::{collections::HashMap, ops::Range};

/// `f32` values of one vertex: position, normal, texture coordinates and color. A line vertex
/// holds the other end point in place of the normal and its side in the texture coordinates.
pub const VERTEX_FLOATS: usize = 12;
/// `f32` values of one instance: three rows of an affine transform and a color factor.
pub const INSTANCE_FLOATS: usize = 16;
/// `f32` values of one material, which is the alignment of a uniform buffer offset.
pub const MATERIAL_FLOATS: usize = 64;

/// Limits of a scene. A buffer of WebGPU has at most 256 MiB.
pub const MAX_VERTICES: usize = (256 << 20) / (4 * VERTEX_FLOATS);
pub const MAX_INDICES: usize = 32 << 20;
pub const MAX_INSTANCES: usize = (256 << 20) / (4 * INSTANCE_FLOATS);
pub const MAX_ITEMS: usize = 1 << 20;

/// The reflection model of a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum Shading {
    /// Metallic and roughness, `chronoPbrShader.frag`.
    #[default]
    Physical,
    /// The branch `VSG_WORKFLOW_SPECGLOSS` of the same shader.
    SpecularGlossiness,
    /// Diffuse and specular color. `ChVisualSystemVSG` uses this model for particles.
    Phong,
    /// Only the color, for diagrams and images.
    Unlit,
}

/// The textures of a surface, in the order of the shader bindings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Map {
    Base,
    Normal,
    Occlusion,
    Emissive,
    Specular,
    /// Roughness in green and metallic in blue.
    MetalRough,
    /// The red channel multiplies the opacity.
    Opacity,
}

/// Number of [Map] values.
pub const MAPS: usize = 7;

/// `ChVisualMaterial`. Colors are sRGB values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    pub shading: Shading,
    pub diffuse: Color,
    pub specular: Color,
    pub emissive: Color,
    /// Phong model only.
    pub ambient: Color,
    pub opacity: f32,
    /// Phong exponent.
    pub shininess: f32,
    pub metallic: f32,
    pub roughness: f32,
    /// Fragments with a smaller opacity are not drawn. Zero draws all.
    pub cutoff: f32,
    /// Texture IDs of the scene, indexed by [Map].
    pub maps: [Option<usize>; MAPS],
    pub texture_scale: [f32; 2],
    /// Brightness factor of unlit images.
    pub brightness: f32,
    /// Width of lines in pixels.
    pub line_width: f32,
    /// Lines move to the camera by this fraction of their depth, to stay visible on surfaces.
    pub line_offset: f32,
}

impl Default for Material {
    fn default() -> Self {
        let gray = |v| Color::new(v, v, v);
        Self {
            shading: Shading::Physical,
            diffuse: Color::WHITE,
            specular: gray(0.2),
            emissive: Color::BLACK,
            ambient: Color::WHITE,
            opacity: 1.,
            shininess: 88.,
            metallic: 0.,
            roughness: 0.,
            cutoff: 0.,
            maps: [None; MAPS],
            texture_scale: [1.; 2],
            brightness: 1.,
            line_width: 1.,
            line_offset: 0.,
        }
    }
}

impl Material {
    /// A material without light, for lines and symbols.
    pub fn unlit(color: Color) -> Self {
        Self {
            shading: Shading::Unlit,
            diffuse: color,
            ..Self::default()
        }
    }

    pub fn is_transparent(&self) -> bool {
        self.opacity < 1. || self.maps[Map::Opacity as usize].is_some()
    }

    fn valid(&self, textures: usize) -> bool {
        let unit = |v: f32| (0.0..=1.0).contains(&v);
        let colors = [self.diffuse, self.specular, self.emissive, self.ambient];
        colors.iter().all(|c| unit(c.r) && unit(c.g) && unit(c.b))
            && [self.opacity, self.metallic, self.roughness, self.cutoff]
                .into_iter()
                .all(unit)
            && self.shininess >= 0.
            && self.shininess.is_finite()
            && self.texture_scale.iter().all(|s| s.is_finite())
            && self.brightness >= 0.
            && self.brightness.is_finite()
            && (0.0..=64.).contains(&self.line_width)
            && (0.0..=0.1).contains(&self.line_offset)
            && self.maps.iter().flatten().all(|&id| id < textures)
    }

    fn pack(&self) -> [f32; MATERIAL_FLOATS] {
        let mut out = [0.; MATERIAL_FLOATS];
        let mut put = |k: usize, c: Color, w: f32| {
            out[4 * k..4 * k + 3].copy_from_slice(&linear(c));
            out[4 * k + 3] = w;
        };
        put(0, self.diffuse, self.opacity);
        put(1, self.emissive, 1.);
        put(2, self.diffuse, 1.);
        put(3, self.specular, self.shininess);
        put(4, self.ambient, 1.);
        out[20..24].copy_from_slice(&[self.metallic, self.roughness, self.cutoff, self.line_width]);
        out[24..26].copy_from_slice(&self.texture_scale);
        out[26..28].copy_from_slice(&[self.brightness, self.line_offset]);
        let maps = (0..MAPS).filter(|&i| self.maps[i].is_some());
        // The C++ lights both sides of all opaque surfaces.
        let flags = [
            maps.map(|i| 1 << i).sum::<u32>(),
            self.shading as u32,
            u32::from(!self.is_transparent()),
        ];
        for (value, bits) in out[28..].iter_mut().zip(flags) {
            *value = f32::from_bits(bits);
        }
        out
    }
}

/// An image with its smaller versions, each half as large as the one before.
#[derive(Clone, Debug, PartialEq)]
pub struct Texture {
    /// The color channels are sRGB values.
    pub srgb: bool,
    pub levels: Vec<Level>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Level {
    pub width: u32,
    pub height: u32,
    /// RGBA, the top row first.
    pub rgba: Vec<u8>,
}

impl Texture {
    /// Take RGBA8 pixels and average them for the smaller levels. sRGB channels are averaged as
    /// light. All back-ends upload the same levels.
    pub fn new(width: u32, height: u32, rgba: Vec<u8>, srgb: bool) -> Option<Self> {
        let size = (width as usize)
            .checked_mul(height as usize)?
            .checked_mul(4)?;
        if !(1..=8192).contains(&width) || !(1..=8192).contains(&height) || rgba.len() != size {
            return None;
        }
        let decode: Vec<f32> = (0..256)
            .map(|v| {
                let v = v as f32 / 255.;
                if srgb {
                    super::view::srgb_to_linear(v)
                } else {
                    v
                }
            })
            .collect();
        let mut levels = vec![Level {
            width,
            height,
            rgba,
        }];
        while let Some(last) = levels.last().filter(|l| l.width > 1 || l.height > 1) {
            let (w, h) = ((last.width / 2).max(1), (last.height / 2).max(1));
            let mut rgba = Vec::with_capacity(4 * w as usize * h as usize);
            for y in 0..h {
                for x in 0..w {
                    // An odd size drops its last row or column, as in a 2 by 2 box filter.
                    let xs = [2 * x, (2 * x + 1).min(last.width - 1)];
                    let ys = [2 * y, (2 * y + 1).min(last.height - 1)];
                    for c in 0..4 {
                        let sum: f32 = ys
                            .iter()
                            .flat_map(|y| xs.iter().map(move |x| (y * last.width + x) as usize))
                            .map(|k| {
                                let v = last.rgba[4 * k + c];
                                if c < 3 {
                                    decode[v as usize]
                                } else {
                                    f32::from(v) / 255.
                                }
                            })
                            .sum();
                        let mean = sum / 4.;
                        let v = if srgb && c < 3 {
                            super::view::linear_to_srgb(mean)
                        } else {
                            mean
                        };
                        rgba.push((v * 255.).round() as u8);
                    }
                }
            }
            levels.push(Level {
                width: w,
                height: h,
                rgba,
            });
        }
        Some(Self { srgb, levels })
    }
}

/// How the vertex buffer of a mesh is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Triangles,
    Lines,
    /// A square with corners at (±1/2, ±1/2) that faces the camera.
    Billboard,
    /// The inside of a sky dome or box.
    Sky,
}

#[derive(Clone, Debug)]
struct Mesh {
    kind: Kind,
    vertices: Range<usize>,
    indices: Range<usize>,
    bounds: Aabb,
}

/// A placed mesh. The scale applies in the local axes before the frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Object {
    pub mesh: usize,
    pub material: usize,
    pub frame: Frame,
    pub scale: Vec3,
    /// sRGB factor of the color.
    pub tint: Color,
    pub visible: bool,
    /// Draw both sides of the triangles. Transparent objects always show both sides.
    pub double_sided: bool,
    /// Draw on top of all other objects, in the order of the IDs.
    pub overlay: bool,
    pub casts_shadow: bool,
}

impl Object {
    pub fn new(mesh: usize, material: usize) -> Self {
        Self {
            mesh,
            material,
            frame: Frame::IDENTITY,
            scale: Vec3::new(1., 1., 1.),
            tint: Color::WHITE,
            visible: true,
            double_sided: false,
            overlay: false,
            casts_shadow: true,
        }
    }

    pub fn at(self, frame: Frame, scale: Vec3) -> Self {
        Self {
            frame,
            scale,
            ..self
        }
    }
}

/// One member of a cloud of equal objects.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub frame: Frame,
    /// sRGB color.
    pub color: Color,
    /// Factor of the object scale along the axes of the mesh.
    pub scale: Vec3,
    pub visible: bool,
}

/// Fixed state of a render pipeline. The drivers create one pipeline for each value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u32)]
pub enum Pipeline {
    Sky,
    Solid,
    DoubleSided,
    Lines,
    Transparent,
    /// The next pipelines draw without a depth test.
    OverlaySolid,
    OverlayLines,
    Billboard,
    Shadow,
}

/// State of a [Pipeline] in terms of the WebGPU API.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    pub vertex: &'static str,
    /// None for a pass that writes only depth.
    pub fragment: Option<&'static str>,
    pub cull_back: bool,
    pub blend: bool,
    /// Name of the depth comparison. The image has reversed depth, a shadow map has not.
    pub compare: &'static str,
    pub depth_write: bool,
}

impl Pipeline {
    pub const ALL: [Self; 9] = [
        Self::Sky,
        Self::Solid,
        Self::DoubleSided,
        Self::Lines,
        Self::Transparent,
        Self::OverlaySolid,
        Self::OverlayLines,
        Self::Billboard,
        Self::Shadow,
    ];

    pub fn state(self) -> State {
        let solid = State {
            vertex: "vs_mesh",
            fragment: Some("fs_mesh"),
            cull_back: false,
            blend: false,
            compare: "greater",
            depth_write: true,
        };
        let line = State {
            vertex: "vs_line",
            fragment: Some("fs_line"),
            ..solid
        };
        let overlay = |state: State| State {
            blend: true,
            compare: "always",
            depth_write: false,
            ..state
        };
        match self {
            Self::Sky => State {
                vertex: "vs_sky",
                fragment: Some("fs_image"),
                compare: "greater-equal",
                depth_write: false,
                ..solid
            },
            Self::Solid => State {
                cull_back: true,
                ..solid
            },
            Self::DoubleSided => solid,
            Self::Lines => line,
            Self::Transparent => State {
                blend: true,
                ..solid
            },
            Self::OverlaySolid => overlay(solid),
            Self::OverlayLines => overlay(line),
            Self::Billboard => overlay(State {
                vertex: "vs_billboard",
                fragment: Some("fs_image"),
                ..solid
            }),
            Self::Shadow => State {
                vertex: "vs_shadow",
                fragment: None,
                compare: "less",
                ..solid
            },
        }
    }
}

/// One indexed and instanced draw call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Draw {
    pub pipeline: Pipeline,
    pub material: u32,
    pub first_index: u32,
    pub indices: u32,
    pub first_instance: u32,
    pub instances: u32,
}

/// The buffers of one image.
#[derive(Clone, Debug, PartialEq)]
pub struct Packed {
    /// The view uniform.
    pub view: Vec<f32>,
    /// One view uniform for each shadow map.
    pub shadow_views: Vec<Vec<f32>>,
    pub instances: Vec<f32>,
    pub draws: Vec<Draw>,
    /// Draw these into each shadow map.
    pub shadow_draws: Vec<Draw>,
    /// Linear clear color.
    pub clear: [f32; 4],
}

/// Meshes, textures, materials and objects of a display. All IDs are indices and stay valid.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    vertices: Vec<f32>,
    indices: Vec<u32>,
    meshes: Vec<Mesh>,
    textures: Vec<Texture>,
    materials: Vec<Material>,
    objects: Vec<Object>,
    clouds: Vec<(usize, Vec<Particle>)>,
    /// Changed vertices since the last upload.
    changed: Option<Range<usize>>,
    /// Meshes of the primitive shapes, which all their objects share.
    pub(super) shared: HashMap<[u64; 6], usize>,
    /// Divisions of the primitive shapes, None for the default.
    pub(super) divisions: Option<usize>,
}

fn point([x, y, z]: [f32; 3]) -> Vec3 {
    Vec3::new(x.into(), y.into(), z.into())
}

impl Scene {
    pub fn vertices(&self) -> &[f32] {
        &self.vertices
    }

    pub fn indices(&self) -> &[u32] {
        &self.indices
    }

    pub fn textures(&self) -> &[Texture] {
        &self.textures
    }

    pub fn materials(&self) -> &[Material] {
        &self.materials
    }

    pub fn objects(&self) -> &[Object] {
        &self.objects
    }

    /// Return and clear the range of `f32` vertex values that changed since the last call.
    pub fn take_changes(&mut self) -> Option<Range<usize>> {
        self.changed.take()
    }

    fn add_mesh(
        &mut self,
        kind: Kind,
        vertices: impl ExactSizeIterator<Item = [f32; VERTEX_FLOATS]>,
        indices: impl ExactSizeIterator<Item = u32>,
    ) -> Option<usize> {
        let first = self.vertices.len() / VERTEX_FLOATS;
        let start = self.indices.len();
        if first + vertices.len() > MAX_VERTICES
            || start + indices.len() > MAX_INDICES
            || self.meshes.len() >= MAX_ITEMS
        {
            return None;
        }
        let mut bounds = Aabb::default();
        let floats = self.vertices.len();
        for v in vertices {
            bounds.include(point([v[0], v[1], v[2]]));
            self.vertices.extend(v);
        }
        self.indices.extend(indices.map(|i| i + first as u32));
        self.meshes.push(Mesh {
            kind,
            vertices: first..self.vertices.len() / VERTEX_FLOATS,
            indices: start..self.indices.len(),
            bounds,
        });
        self.touch(floats..self.vertices.len());
        Some(self.meshes.len() - 1)
    }

    fn touch(&mut self, range: Range<usize>) {
        self.changed = Some(match self.changed.take() {
            None => range,
            Some(old) => old.start.min(range.start)..old.end.max(range.end),
        });
    }

    /// Add triangles. Supply one sRGB color with opacity for each vertex, or none for white.
    pub fn add_geometry(&mut self, g: &Geometry, colors: &[[f32; 4]]) -> Option<usize> {
        self.add_triangles(Kind::Triangles, g, colors)
    }

    /// Add the inside of a sky.
    pub fn add_sky(&mut self, g: &Geometry) -> Option<usize> {
        self.add_triangles(Kind::Sky, g, &[])
    }

    fn add_triangles(&mut self, kind: Kind, g: &Geometry, colors: &[[f32; 4]]) -> Option<usize> {
        let n = g.positions.len();
        if !g.valid()
            || !(colors.is_empty() || colors.len() == n)
            || !colors.iter().flatten().all(|c| c.is_finite())
        {
            return None;
        }
        let vertex = |i: usize| {
            let ([x, y, z], [a, b, c], [u, v]) = (g.positions[i], g.normals[i], g.uv[i]);
            let [r, gr, bl, al] = colors.get(i).copied().unwrap_or([1.; 4]);
            [x, y, z, a, b, c, u, v, r, gr, bl, al]
        };
        self.add_mesh(kind, (0..n).map(vertex), g.indices.iter().copied())
    }

    /// Add line segments with one sRGB color for each end, or none for white.
    pub fn add_lines(&mut self, segments: &Segments, colors: &[[Color; 2]]) -> Option<usize> {
        let n = segments.len();
        if !(colors.is_empty() || colors.len() == n) || 4 * n > MAX_VERTICES {
            return None;
        }
        let vertices = line_vertices(segments, colors)?;
        let quads = (0..n as u32).flat_map(|i| [0, 1, 2, 2, 1, 3].map(|k| 4 * i + k));
        let quads: Vec<u32> = quads.collect();
        self.add_mesh(Kind::Lines, vertices.into_iter(), quads.into_iter())
    }

    /// Add the square that shows a symbol.
    pub fn add_billboard(&mut self) -> Option<usize> {
        let corners = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
        let vertices = corners
            .map(|[u, v]: [f32; 2]| [u - 0.5, 0.5 - v, 0., 0., 0., 1., u, v, 1., 1., 1., 1.]);
        self.add_mesh(
            Kind::Billboard,
            vertices.into_iter(),
            [0, 3, 2, 0, 2, 1].into_iter(),
        )
    }

    /// The corners of each triangle of a mesh.
    pub(super) fn triangles(&self, mesh: usize) -> Option<Vec<[Vec3; 3]>> {
        let m = self
            .meshes
            .get(mesh)
            .filter(|m| m.kind == Kind::Triangles)?;
        let corner = |k: u32| {
            let v = &self.vertices[k as usize * VERTEX_FLOATS..];
            point([v[0], v[1], v[2]])
        };
        let triangles = self.indices[m.indices.clone()].as_chunks::<3>().0;
        Some(triangles.iter().map(|t| t.map(corner)).collect())
    }

    /// The vertices and the indices of a mesh in [Scene::vertices] and [Scene::indices].
    pub fn mesh_ranges(&self, mesh: usize) -> Option<[Range<usize>; 2]> {
        let m = self.meshes.get(mesh)?;
        Some([m.vertices.clone(), m.indices.clone()])
    }

    /// Number of vertices of a mesh.
    pub fn mesh_vertices(&self, mesh: usize) -> Option<usize> {
        Some(self.meshes.get(mesh)?.vertices.len())
    }

    /// Bounds of a mesh in its local axes. The bounds of an empty mesh are inverted.
    pub fn mesh_bounds(&self, mesh: usize) -> Option<Aabb> {
        Some(self.meshes.get(mesh)?.bounds)
    }

    /// Replace the vertices of a triangle mesh. The number of vertices and the triangles stay.
    /// Empty colors keep the old ones.
    pub fn update_geometry(
        &mut self,
        mesh: usize,
        positions: &[[f32; 3]],
        normals: &[[f32; 3]],
        colors: &[[f32; 4]],
    ) -> bool {
        let Some(m) = self.meshes.get_mut(mesh) else {
            return false;
        };
        let n = m.vertices.len();
        if m.kind != Kind::Triangles
            || positions.len() != n
            || normals.len() != n
            || !(colors.is_empty() || colors.len() == n)
            || !positions
                .iter()
                .chain(normals)
                .flatten()
                .all(|v| v.is_finite())
            || !colors.iter().flatten().all(|v| v.is_finite())
        {
            return false;
        }
        m.bounds = Aabb::default();
        let range = m.vertices.start * VERTEX_FLOATS..m.vertices.end * VERTEX_FLOATS;
        let vertices = self.vertices[range.clone()]
            .as_chunks_mut::<VERTEX_FLOATS>()
            .0;
        for (i, v) in vertices.iter_mut().enumerate() {
            m.bounds.include(point(positions[i]));
            v[..3].copy_from_slice(&positions[i]);
            v[3..6].copy_from_slice(&normals[i]);
            if let Some(c) = colors.get(i) {
                v[8..].copy_from_slice(c);
            }
        }
        self.touch(range);
        true
    }

    /// Replace the end points of a line mesh with the same number of segments.
    pub fn update_lines(
        &mut self,
        mesh: usize,
        segments: &Segments,
        colors: &[[Color; 2]],
    ) -> bool {
        let Some(m) = self.meshes.get_mut(mesh) else {
            return false;
        };
        if m.kind != Kind::Lines
            || m.vertices.len() != 4 * segments.len()
            || !(colors.is_empty() || colors.len() == segments.len())
        {
            return false;
        }
        let Some(vertices) = line_vertices(segments, colors) else {
            return false;
        };
        m.bounds = Aabb::default();
        let range = m.vertices.start * VERTEX_FLOATS..m.vertices.end * VERTEX_FLOATS;
        let old = self.vertices[range.clone()]
            .as_chunks_mut::<VERTEX_FLOATS>()
            .0;
        for (old, new) in old.iter_mut().zip(vertices) {
            m.bounds.include(point([new[0], new[1], new[2]]));
            // Without new colors the old ones stay.
            let n = if colors.is_empty() { 8 } else { VERTEX_FLOATS };
            old[..n].copy_from_slice(&new[..n]);
        }
        self.touch(range);
        true
    }

    pub fn add_texture(&mut self, texture: Texture) -> Option<usize> {
        if self.textures.len() >= 4096 {
            return None;
        }
        self.textures.push(texture);
        Some(self.textures.len() - 1)
    }

    pub fn add_material(&mut self, material: Material) -> Option<usize> {
        // One uniform buffer of WebGPU holds at most 1,048,576 materials.
        if self.materials.len() >= MAX_ITEMS || !material.valid(self.textures.len()) {
            return None;
        }
        self.materials.push(material);
        Some(self.materials.len() - 1)
    }

    /// Run `add`, which only adds to the scene, and take back what it added when it returns None.
    pub(crate) fn all_or_none<T>(&mut self, add: impl FnOnce(&mut Self) -> Option<T>) -> Option<T> {
        let sizes = [
            self.vertices.len(),
            self.indices.len(),
            self.meshes.len(),
            self.textures.len(),
            self.materials.len(),
            self.objects.len(),
        ];
        let (changed, clouds) = (self.changed.clone(), self.clouds.len());
        let added = add(self);
        if added.is_none() {
            let [vertices, indices, meshes, textures, materials, objects] = sizes;
            self.vertices.truncate(vertices);
            self.indices.truncate(indices);
            self.meshes.truncate(meshes);
            self.textures.truncate(textures);
            self.materials.truncate(materials);
            self.objects.truncate(objects);
            self.clouds.truncate(clouds);
            self.shared.retain(|_, mesh| *mesh < meshes);
            self.changed = changed;
        }
        added
    }

    pub fn set_material(&mut self, id: usize, material: Material) -> bool {
        if id >= self.materials.len() || !material.valid(self.textures.len()) {
            return false;
        }
        self.materials[id] = material;
        true
    }

    /// The uniform data of all materials.
    pub fn pack_materials(&self) -> Vec<f32> {
        self.materials.iter().flat_map(Material::pack).collect()
    }

    fn valid_object(&self, object: &Object) -> bool {
        object.mesh < self.meshes.len()
            && object.material < self.materials.len()
            && object.frame.position.is_finite()
            && object.frame.rotation.is_finite()
            && object.scale.is_finite()
    }

    pub fn add_object(&mut self, object: Object) -> Option<usize> {
        if self.objects.len() >= MAX_ITEMS || !self.valid_object(&object) {
            return None;
        }
        self.objects.push(object);
        Some(self.objects.len() - 1)
    }

    pub fn set_object(&mut self, id: usize, object: Object) -> bool {
        if id >= self.objects.len() || !self.valid_object(&object) {
            return false;
        }
        self.objects[id] = object;
        true
    }

    pub fn set_pose(&mut self, id: usize, frame: Frame) -> bool {
        let Some(&object) = self.objects.get(id) else {
            return false;
        };
        self.set_object(id, Object { frame, ..object })
    }

    pub fn set_visible(&mut self, id: usize, visible: bool) -> bool {
        let Some(object) = self.objects.get_mut(id) else {
            return false;
        };
        object.visible = visible;
        true
    }

    /// Draw an object once for each particle. The particle frame comes before the scale and
    /// after the frame of the object.
    pub fn set_particles(&mut self, id: usize, particles: Vec<Particle>) -> bool {
        if id >= self.objects.len()
            || particles.len() > MAX_INSTANCES
            || particles.iter().any(|p| {
                !p.frame.position.is_finite()
                    || !p.frame.rotation.is_finite()
                    || !p.scale.is_finite()
            })
        {
            return false;
        }
        match self.clouds.iter_mut().find(|(object, _)| *object == id) {
            Some((_, old)) => *old = particles,
            None => self.clouds.push((id, particles)),
        }
        true
    }

    fn particles(&self, id: usize) -> Option<&[Particle]> {
        let (_, particles) = self.clouds.iter().find(|(object, _)| *object == id)?;
        Some(particles)
    }

    /// World bounds of the visible triangle objects.
    pub fn bounds(&self) -> Aabb {
        let visible = |o: &&Object| {
            o.visible && o.casts_shadow && self.meshes[o.mesh].kind == Kind::Triangles
        };
        let mut all = Aabb::default();
        for (id, o) in self.objects.iter().enumerate() {
            if visible(&o) {
                self.each_instance(id, o, |frame, scale, _, _| {
                    all = all.union(scaled(self.meshes[o.mesh].bounds, scale).transform(frame));
                });
            }
        }
        all
    }

    fn each_instance(
        &self,
        id: usize,
        o: &Object,
        mut call: impl FnMut(Frame, Vec3, Color, usize),
    ) {
        match self.particles(id) {
            None => call(o.frame, o.scale, o.tint, 0),
            Some(particles) => {
                for (i, p) in particles.iter().enumerate().filter(|(_, p)| p.visible) {
                    call(
                        o.frame * p.frame,
                        p.scale.component_mul(o.scale),
                        p.color,
                        i,
                    );
                }
            }
        }
    }

    /// The nearest triangle object on a ray, with the index of its particle and the distance.
    pub fn pick(&self, start: Vec3, direction: Vec3) -> Option<(usize, usize, f64)> {
        let mut best: Option<(usize, usize, f64)> = None;
        for (id, o) in self.objects.iter().enumerate() {
            let mesh = &self.meshes[o.mesh];
            if !o.visible || mesh.kind != Kind::Triangles {
                continue;
            }
            let triangles = self.indices[mesh.indices.clone()].as_chunks::<3>().0;
            self.each_instance(id, o, |frame, scale, _, i| {
                let limit = best.map_or(f64::INFINITY, |b| b.2);
                let bounds = scaled(mesh.bounds, scale).transform(frame);
                if !hits_box(bounds, start, direction, limit) {
                    return;
                }
                // Work in the scaled local axes, where distances are the same.
                let p = frame.inverse_transform_point(start);
                let d = frame.inverse_transform_direction(direction);
                for t in triangles {
                    let [a, b, c] = t.map(|k| {
                        let v = &self.vertices[k as usize * VERTEX_FLOATS..];
                        point([v[0], v[1], v[2]]).component_mul(scale)
                    });
                    if let Some(s) = hits_triangle([a, b, c], p, d) {
                        if best.is_none_or(|b| s < b.2) {
                            best = Some((id, i, s));
                        }
                    }
                }
            });
        }
        best
    }

    /// Pack one image. Returns None for a view with invalid settings or too many instances.
    pub fn pack(&self, view: &View) -> Option<Packed> {
        let origin = view.camera.origin();
        let (uniform, shadow_views) = view.pack(self.bounds())?;
        let mut queue: Vec<(Pipeline, f64, usize)> = vec![];
        for (id, o) in self.objects.iter().enumerate().filter(|(_, o)| o.visible) {
            let transparent = self.materials[o.material].is_transparent();
            let pipeline = match self.meshes[o.mesh].kind {
                Kind::Sky => Pipeline::Sky,
                Kind::Billboard => Pipeline::Billboard,
                Kind::Lines if o.overlay => Pipeline::OverlayLines,
                Kind::Lines => Pipeline::Lines,
                Kind::Triangles if o.overlay => Pipeline::OverlaySolid,
                Kind::Triangles if transparent => Pipeline::Transparent,
                Kind::Triangles if o.double_sided => Pipeline::DoubleSided,
                Kind::Triangles => Pipeline::Solid,
            };
            // Transparent objects draw from back to front. The C++ also sorts by the center of
            // the bounds.
            let order = if pipeline == Pipeline::Transparent {
                let b = scaled(self.meshes[o.mesh].bounds, o.scale).transform(o.frame);
                -(b.center() - view.camera.eye).norm()
            } else {
                0.
            };
            queue.push((pipeline, order, id));
        }
        let key = |id: usize| (self.objects[id].mesh, self.objects[id].material);
        queue.sort_by(|a, b| {
            let grouped = a.0 < Pipeline::Transparent;
            a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then_with(|| {
                if grouped {
                    key(a.2).cmp(&key(b.2)).then(a.2.cmp(&b.2))
                } else {
                    a.2.cmp(&b.2)
                }
            })
        });
        let mut instances: Vec<f32> = vec![];
        let mut draws: Vec<Draw> = vec![];
        for (pipeline, _, id) in queue {
            let o = &self.objects[id];
            let mesh = &self.meshes[o.mesh];
            let first = instances.len() / INSTANCE_FLOATS;
            self.each_instance(id, o, |frame, scale, color, _| {
                instances.extend(instance(frame, scale, origin, color));
            });
            let count = instances.len() / INSTANCE_FLOATS - first;
            if count == 0 || mesh.indices.is_empty() {
                continue;
            }
            let draw = Draw {
                pipeline,
                material: o.material as u32,
                first_index: mesh.indices.start as u32,
                indices: mesh.indices.len() as u32,
                first_instance: first as u32,
                instances: count as u32,
            };
            match draws.last_mut() {
                Some(d)
                    if (
                        d.pipeline,
                        d.material,
                        d.first_index,
                        d.first_instance + d.instances,
                    ) == (
                        pipeline,
                        draw.material,
                        draw.first_index,
                        draw.first_instance,
                    ) =>
                {
                    d.instances += draw.instances;
                }
                _ => draws.push(draw),
            }
        }
        // Objects without a shadow need separate instances in the depth pass.
        let mut shadow_draws = vec![];
        if !shadow_views.is_empty() {
            for (id, o) in self.objects.iter().enumerate() {
                let mesh = &self.meshes[o.mesh];
                if !o.visible || !o.casts_shadow || o.overlay || mesh.kind != Kind::Triangles {
                    continue;
                }
                let first = instances.len() / INSTANCE_FLOATS;
                self.each_instance(id, o, |frame, scale, color, _| {
                    instances.extend(instance(frame, scale, origin, color));
                });
                shadow_draws.push(Draw {
                    pipeline: Pipeline::Shadow,
                    material: 0,
                    first_index: mesh.indices.start as u32,
                    indices: mesh.indices.len() as u32,
                    first_instance: first as u32,
                    instances: (instances.len() / INSTANCE_FLOATS - first) as u32,
                });
            }
            shadow_draws.retain(|d| d.indices > 0 && d.instances > 0);
        }
        let [r, g, b] = if view.decode {
            linear(view.background)
        } else {
            [view.background.r, view.background.g, view.background.b]
        };
        (instances.len() <= MAX_INSTANCES * INSTANCE_FLOATS
            && instances.iter().all(|v| v.is_finite()))
        .then_some(Packed {
            view: uniform,
            shadow_views,
            instances,
            draws,
            shadow_draws,
            clear: [r, g, b, 1.],
        })
    }
}

/// `dmat4CH`: scaled axes and the position, relative to the origin of the view.
fn instance(frame: Frame, scale: Vec3, origin: Vec3, color: Color) -> [f32; INSTANCE_FLOATS] {
    let [x, y, z] = [Vec3::X * scale.x, Vec3::Y * scale.y, Vec3::Z * scale.z]
        .map(|axis| frame.rotation.rotate(axis));
    let p = frame.position - origin;
    let [r, g, b] = linear(color);
    [x.x, y.x, z.x, p.x, x.y, y.y, z.y, p.y, x.z, y.z, z.z, p.z]
        .map(|v| v as f32)
        .into_iter()
        .chain([r, g, b, 1.])
        .collect::<Vec<_>>()
        .try_into()
        .expect("16 values")
}

fn scaled(b: Aabb, scale: Vec3) -> Aabb {
    if b.is_inverted() {
        return b;
    }
    let mut out = Aabb::default();
    out.include(b.min.component_mul(scale));
    out.include(b.max.component_mul(scale));
    out
}

fn line_vertices(segments: &Segments, colors: &[[Color; 2]]) -> Option<Vec<[f32; VERTEX_FLOATS]>> {
    let mut out = Vec::with_capacity(4 * segments.len());
    for (i, ends) in segments.iter().enumerate() {
        let [a, b] = ends.map(|p| [p.x as f32, p.y as f32, p.z as f32]);
        let [ca, cb] = colors.get(i).copied().unwrap_or([Color::WHITE; 2]);
        // At the second end the direction to the other end is reversed, and so is the side.
        for (p, q, side, c) in [
            (a, b, 1., ca),
            (a, b, -1., ca),
            (b, a, -1., cb),
            (b, a, 1., cb),
        ] {
            out.push([
                p[0], p[1], p[2], q[0], q[1], q[2], side, 0., c.r, c.g, c.b, 1.,
            ]);
        }
    }
    out.iter().flatten().all(|v| v.is_finite()).then_some(out)
}

fn hits_box(b: Aabb, p: Vec3, d: Vec3, limit: f64) -> bool {
    let (mut near, mut far) = (0f64, limit);
    for (p, d, lo, hi) in [
        (p.x, d.x, b.min.x, b.max.x),
        (p.y, d.y, b.min.y, b.max.y),
        (p.z, d.z, b.min.z, b.max.z),
    ] {
        if d == 0. {
            if p < lo || p > hi {
                return false;
            }
            continue;
        }
        let (t0, t1) = ((lo - p) / d, (hi - p) / d);
        near = near.max(t0.min(t1));
        far = far.min(t0.max(t1));
    }
    near <= far
}

// Moeller and Trumbore. Both sides of the triangle count.
fn hits_triangle([a, b, c]: [Vec3; 3], p: Vec3, d: Vec3) -> Option<f64> {
    let (e1, e2) = (b - a, c - a);
    let h = d.cross(e2);
    let det = e1.dot(h);
    if det == 0. {
        return None;
    }
    let s = (p - a) / det;
    let u = s.dot(h);
    let q = s.cross(e1);
    let v = d.dot(q);
    let t = e2.dot(q);
    (u >= 0. && v >= 0. && u + v <= 1. && t >= 0.).then_some(t)
}
