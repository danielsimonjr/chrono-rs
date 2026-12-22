//! Offscreen images of a display scene, the shaders of `render.wgsl`.
//!
//! `chrono_rs::render` holds the scene and packs all buffers. This module uploads them and
//! records the passes. `rust/web/render.mjs` does the same work in a browser.

use crate::{Error, Gpu};
use chrono_rs::{
    math::f32_from_bytes,
    render::{
        scene::{Draw, Map, Pipeline, INSTANCE_FLOATS, MAPS, MATERIAL_FLOATS, VERTEX_FLOATS},
        view::VIEW_FLOATS,
        Packed, Scene, Texture, View,
    },
};
use std::{collections::HashMap, num::NonZeroU64};
use wgpu::{BufferUsages, ShaderStages, TextureFormat, TextureUsages};

/// The shaders of the renderer.
pub const SOURCE: &str = include_str!("../shaders/render.wgsl");

const DEPTH: TextureFormat = TextureFormat::Depth32Float;
/// Distance of two view uniforms in their buffer, a multiple of 256 bytes.
const VIEW_STRIDE: u64 = (4 * VIEW_FLOATS as u64).next_multiple_of(256);

/// Format of the images.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Store sRGB values, as a window does. Otherwise store the linear shader output.
    pub srgb: bool,
    /// Samples for each pixel, 1 or 4. Chrono uses 1.
    pub samples: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            srgb: true,
            samples: 1,
        }
    }
}

/// One finished image. The first row is the top row.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    /// Reversed depth: 1 at the near plane and 0 for the background. Empty with 4 samples.
    pub depth: Vec<f32>,
}

/// A buffer that grows with its contents.
struct Growing {
    buffer: wgpu::Buffer,
    usage: BufferUsages,
}

impl Growing {
    fn new(gpu: &Gpu, usage: BufferUsages) -> Result<Self, Error> {
        let usage = usage | BufferUsages::COPY_DST;
        let buffer = gpu.buffer(256, usage)?;
        Ok(Self { buffer, usage })
    }

    /// Make room for SIZE bytes. Returns whether the old contents are gone.
    fn reserve(&mut self, gpu: &Gpu, size: u64) -> Result<bool, Error> {
        if size <= self.buffer.size() {
            return Ok(false);
        }
        let limit = gpu.device().limits().max_buffer_size;
        if size > limit {
            return Err(Error::TooLarge("display buffer"));
        }
        let size = size.next_power_of_two().min(limit);
        self.buffer = gpu.buffer(size, self.usage)?;
        Ok(true)
    }
}

struct Target {
    size: [u32; 2],
    /// The multisampled color texture, if any, then the one with one sample.
    color: Vec<wgpu::Texture>,
    depth: wgpu::Texture,
}

struct ShadowMaps {
    size: u32,
    layers: u32,
    /// One view for each layer.
    layer_views: Vec<wgpu::TextureView>,
    /// The view uniform with all layers.
    group: wgpu::BindGroup,
}

/// A display scene with its GPU resources.
pub struct Renderer {
    gpu: Gpu,
    settings: Settings,
    scene: Scene,
    pipelines: Vec<wgpu::RenderPipeline>,
    view_layout: wgpu::BindGroupLayout,
    shadow_layout: wgpu::BindGroupLayout,
    material_layout: wgpu::BindGroupLayout,
    views: Growing,
    vertices: Growing,
    indices: Growing,
    instances: Growing,
    materials: Growing,
    uploaded_indices: usize,
    textures: Vec<wgpu::TextureView>,
    white: wgpu::TextureView,
    sampler: wgpu::Sampler,
    comparison: wgpu::Sampler,
    /// Bind groups for each set of textures.
    material_groups: HashMap<[Option<usize>; MAPS], wgpu::BindGroup>,
    shadow_maps: Option<ShadowMaps>,
    target: Option<Target>,
}

fn uniform(binding: u32, visibility: ShaderStages, size: u64) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: true,
            min_binding_size: NonZeroU64::new(size),
        },
        count: None,
    }
}

fn sampled(
    binding: u32,
    sample_type: wgpu::TextureSampleType,
    view_dimension: wgpu::TextureViewDimension,
) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Texture {
            sample_type,
            view_dimension,
            multisampled: false,
        },
        count: None,
    }
}

fn sampler(binding: u32, kind: wgpu::SamplerBindingType) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Sampler(kind),
        count: None,
    }
}

const VIEW_BYTES: u64 = 4 * VIEW_FLOATS as u64;
const MATERIAL_STRIDE: u64 = 4 * MATERIAL_FLOATS as u64;
/// The shader reads the first half of a material record.
const MATERIAL_BYTES: u64 = 128;

fn compare(name: &str) -> wgpu::CompareFunction {
    match name {
        "less" => wgpu::CompareFunction::Less,
        "greater" => wgpu::CompareFunction::Greater,
        "greater-equal" => wgpu::CompareFunction::GreaterEqual,
        _ => wgpu::CompareFunction::Always,
    }
}

fn extent([width, height]: [u32; 2], layers: u32) -> wgpu::Extent3d {
    wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: layers,
    }
}

/// A texture with one level and one sample.
fn plain(
    size: wgpu::Extent3d,
    format: TextureFormat,
    usage: TextureUsages,
) -> wgpu::TextureDescriptor<'static> {
    wgpu::TextureDescriptor {
        label: None,
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage,
        view_formats: &[],
        texture_binding_view_dimension: None,
    }
}

fn words(data: &[u32]) -> Vec<u8> {
    data.iter().flat_map(|v| v.to_le_bytes()).collect()
}

impl Renderer {
    pub fn new(gpu: &Gpu, scene: Scene, settings: Settings) -> Result<Self, Error> {
        if !matches!(settings.samples, 1 | 4) {
            return Err(Error::InvalidInput("samples for each pixel"));
        }
        let device = gpu.device();
        let float = wgpu::TextureSampleType::Float { filterable: true };
        let flat = wgpu::TextureViewDimension::D2;
        let both = ShaderStages::VERTEX_FRAGMENT;
        let view_entries = [
            uniform(0, both, VIEW_BYTES),
            sampled(
                1,
                wgpu::TextureSampleType::Depth,
                wgpu::TextureViewDimension::D2Array,
            ),
            sampler(2, wgpu::SamplerBindingType::Comparison),
        ];
        let mut material_entries = vec![
            uniform(0, both, MATERIAL_BYTES),
            sampler(1, wgpu::SamplerBindingType::Filtering),
        ];
        material_entries.extend((0..MAPS as u32).map(|i| sampled(2 + i, float, flat)));
        let layout = |entries: &[wgpu::BindGroupLayoutEntry]| {
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: None,
                entries,
            })
        };
        let (view_layout, shadow_layout, material_layout) = gpu.scope(|| {
            (
                layout(&view_entries),
                layout(&view_entries[..1]),
                layout(&material_entries),
            )
        })?;
        let pipelines = Self::pipelines(
            gpu,
            settings,
            [&view_layout, &shadow_layout, &material_layout],
        )?;
        let linear = |compare| wgpu::SamplerDescriptor {
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare,
            ..Default::default()
        };
        let (sampler, comparison) = gpu.scope(|| {
            (
                device.create_sampler(&wgpu::SamplerDescriptor {
                    address_mode_u: wgpu::AddressMode::Repeat,
                    address_mode_v: wgpu::AddressMode::Repeat,
                    mipmap_filter: wgpu::MipmapFilterMode::Linear,
                    ..linear(None)
                }),
                device.create_sampler(&linear(Some(wgpu::CompareFunction::Greater))),
            )
        })?;
        let white = Texture::new(1, 1, vec![255; 4], false).expect("one pixel is valid");
        let white = texture(gpu, &white)?;
        Ok(Self {
            settings,
            pipelines,
            view_layout,
            shadow_layout,
            material_layout,
            views: Growing::new(gpu, BufferUsages::UNIFORM)?,
            vertices: Growing::new(gpu, BufferUsages::VERTEX)?,
            indices: Growing::new(gpu, BufferUsages::INDEX)?,
            instances: Growing::new(gpu, BufferUsages::VERTEX)?,
            materials: Growing::new(gpu, BufferUsages::UNIFORM)?,
            uploaded_indices: 0,
            textures: vec![],
            white,
            sampler,
            comparison,
            material_groups: HashMap::new(),
            shadow_maps: None,
            target: None,
            gpu: gpu.clone(),
            scene,
        })
    }

    fn pipelines(
        gpu: &Gpu,
        settings: Settings,
        [view, shadow, material]: [&wgpu::BindGroupLayout; 3],
    ) -> Result<Vec<wgpu::RenderPipeline>, Error> {
        let device = gpu.device();
        let attribute = |offset: usize, location, format| wgpu::VertexAttribute {
            format,
            offset: 4 * offset as u64,
            shader_location: location,
        };
        use wgpu::VertexFormat::{Float32x2, Float32x3, Float32x4};
        let vertex = [
            attribute(0, 0, Float32x3),
            attribute(3, 1, Float32x3),
            attribute(6, 2, Float32x2),
            attribute(8, 3, Float32x4),
        ];
        let instance = [0, 1, 2, 3].map(|i| attribute(4 * i, 4 + i as u32, Float32x4));
        let buffers = [
            Some(wgpu::VertexBufferLayout {
                array_stride: 4 * VERTEX_FLOATS as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &vertex,
            }),
            Some(wgpu::VertexBufferLayout {
                array_stride: 4 * INSTANCE_FLOATS as u64,
                step_mode: wgpu::VertexStepMode::Instance,
                attributes: &instance,
            }),
        ];
        gpu.scope(|| {
            let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("render"),
                source: wgpu::ShaderSource::Wgsl(SOURCE.into()),
            });
            let layout = |groups: &[Option<&wgpu::BindGroupLayout>]| {
                device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                    label: None,
                    bind_group_layouts: groups,
                    immediate_size: 0,
                })
            };
            let draw = layout(&[Some(view), Some(material)]);
            let depth_only = layout(&[Some(shadow)]);
            Pipeline::ALL
                .map(|pipeline| {
                    let state = pipeline.state();
                    let targets = [Some(wgpu::ColorTargetState {
                        format: color_format(settings.srgb),
                        blend: state.blend.then_some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })];
                    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                        label: Some(state.vertex),
                        layout: Some(if state.fragment.is_some() {
                            &draw
                        } else {
                            &depth_only
                        }),
                        vertex: wgpu::VertexState {
                            module: &module,
                            entry_point: Some(state.vertex),
                            compilation_options: Default::default(),
                            buffers: &buffers,
                        },
                        primitive: wgpu::PrimitiveState {
                            cull_mode: state.cull_back.then_some(wgpu::Face::Back),
                            ..Default::default()
                        },
                        depth_stencil: Some(wgpu::DepthStencilState {
                            format: DEPTH,
                            depth_write_enabled: Some(state.depth_write),
                            depth_compare: Some(compare(state.compare)),
                            stencil: Default::default(),
                            bias: Default::default(),
                        }),
                        multisample: wgpu::MultisampleState {
                            count: if state.fragment.is_some() {
                                settings.samples
                            } else {
                                1
                            },
                            ..Default::default()
                        },
                        fragment: state.fragment.map(|entry| wgpu::FragmentState {
                            module: &module,
                            entry_point: Some(entry),
                            compilation_options: Default::default(),
                            targets: &targets,
                        }),
                        multiview_mask: None,
                        cache: None,
                    })
                })
                .into()
        })
    }

    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// Change the scene. The next image uploads only the changed data.
    pub fn scene_mut(&mut self) -> &mut Scene {
        &mut self.scene
    }

    /// Draw one image and wait for its pixels.
    pub fn render(&mut self, view: &View) -> Result<Frame, Error> {
        let packed = self
            .scene
            .pack(view)
            .ok_or(Error::InvalidInput("camera, light or image size"))?;
        self.upload(&packed)?;
        self.shadow_maps(view.shadows.size, packed.shadow_views.len() as u32)?;
        self.target(view.size)?;
        self.draw(&packed)?;
        self.read(view.size)
    }

    fn upload(&mut self, packed: &Packed) -> Result<(), Error> {
        let gpu = &self.gpu;
        let vertices = self.scene.vertices();
        let size = 4 * vertices.len() as u64;
        let all = self.vertices.reserve(gpu, size)?;
        let changed = self.scene.take_changes();
        let range = if all {
            Some(0..self.scene.vertices().len())
        } else {
            changed
        };
        if let Some(range) = range.filter(|r| !r.is_empty()) {
            let offset = 4 * range.start as u64;
            gpu.write(&self.vertices.buffer, offset, &self.scene.vertices()[range])?;
        }
        // Indices never change, so only new ones need an upload.
        let indices = self.scene.indices();
        if self.indices.reserve(gpu, 4 * indices.len() as u64)? {
            self.uploaded_indices = 0;
        }
        if self.uploaded_indices < indices.len() {
            let bytes = words(&indices[self.uploaded_indices..]);
            let offset = 4 * self.uploaded_indices as u64;
            gpu.scope(|| {
                gpu.queue()
                    .write_buffer(&self.indices.buffer, offset, &bytes);
            })?;
            self.uploaded_indices = indices.len();
        }
        let instances = &packed.instances;
        self.instances.reserve(gpu, 4 * instances.len() as u64)?;
        if !instances.is_empty() {
            gpu.write(&self.instances.buffer, 0, instances)?;
        }
        for t in &self.scene.textures()[self.textures.len()..] {
            self.textures.push(texture(gpu, t)?);
        }
        let materials = self.scene.pack_materials();
        if self
            .materials
            .reserve(gpu, (4 * materials.len() as u64).max(MATERIAL_STRIDE))?
        {
            self.material_groups.clear();
        }
        if !materials.is_empty() {
            gpu.write(&self.materials.buffer, 0, &materials)?;
        }
        for material in self.scene.materials() {
            if self.material_groups.contains_key(&material.maps) {
                continue;
            }
            let mut entries = vec![
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &self.materials.buffer,
                        offset: 0,
                        size: NonZeroU64::new(MATERIAL_BYTES),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
            ];
            for (i, map) in material.maps.iter().enumerate() {
                let view = map.map_or(&self.white, |id| &self.textures[id]);
                entries.push(wgpu::BindGroupEntry {
                    binding: 2 + i as u32,
                    resource: wgpu::BindingResource::TextureView(view),
                });
            }
            let group = gpu.scope(|| {
                gpu.device().create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &self.material_layout,
                    entries: &entries,
                })
            })?;
            self.material_groups.insert(material.maps, group);
        }
        // The views share one buffer: first the camera, then the shadow maps.
        let all = [&packed.view].into_iter().chain(&packed.shadow_views);
        let stride = VIEW_STRIDE as usize / 4;
        let mut views = vec![0.; (1 + packed.shadow_views.len()) * stride];
        for (slot, view) in views.chunks_exact_mut(stride).zip(all) {
            slot[..VIEW_FLOATS].copy_from_slice(view);
        }
        if self.views.reserve(gpu, 4 * views.len() as u64)? {
            // Its bind group refers to the old buffer.
            self.shadow_maps = None;
        }
        gpu.write(&self.views.buffer, 0, &views)
    }

    /// The shader always samples an array of depth maps. Without shadows it has one small layer.
    fn shadow_maps(&mut self, size: u32, layers: u32) -> Result<(), Error> {
        let (size, layers) = if layers == 0 { (1, 1) } else { (size, layers) };
        let known = |m: &ShadowMaps| m.size == size && m.layers == layers;
        if self.shadow_maps.as_ref().is_some_and(known) {
            return Ok(());
        }
        let device = self.gpu.device();
        let maps = self.gpu.scope(|| {
            let usage = TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING;
            let texture = device.create_texture(&plain(extent([size; 2], layers), DEPTH, usage));
            let layer = |i| {
                texture.create_view(&wgpu::TextureViewDescriptor {
                    dimension: Some(wgpu::TextureViewDimension::D2),
                    base_array_layer: i,
                    array_layer_count: Some(1),
                    ..Default::default()
                })
            };
            let all = texture.create_view(&wgpu::TextureViewDescriptor {
                dimension: Some(wgpu::TextureViewDimension::D2Array),
                ..Default::default()
            });
            let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: None,
                layout: &self.view_layout,
                entries: &[
                    self.view_entry(),
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&all),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&self.comparison),
                    },
                ],
            });
            ShadowMaps {
                size,
                layers,
                layer_views: (0..layers).map(layer).collect(),
                group,
            }
        })?;
        self.shadow_maps = Some(maps);
        Ok(())
    }

    fn view_entry(&self) -> wgpu::BindGroupEntry<'_> {
        wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &self.views.buffer,
                offset: 0,
                size: NonZeroU64::new(VIEW_BYTES),
            }),
        }
    }

    fn target(&mut self, size: [u32; 2]) -> Result<(), Error> {
        if self.target.as_ref().is_some_and(|t| t.size == size) {
            return Ok(());
        }
        let create = |format, samples, usage| {
            self.gpu.device().create_texture(&wgpu::TextureDescriptor {
                sample_count: samples,
                ..plain(
                    extent(size, 1),
                    format,
                    usage | TextureUsages::RENDER_ATTACHMENT,
                )
            })
        };
        let format = color_format(self.settings.srgb);
        let samples = self.settings.samples;
        let target = self.gpu.scope(|| {
            let mut color = vec![];
            if samples > 1 {
                color.push(create(format, samples, TextureUsages::empty()));
            }
            color.push(create(format, 1, TextureUsages::COPY_SRC));
            let usage = if samples > 1 {
                TextureUsages::empty()
            } else {
                TextureUsages::COPY_SRC
            };
            Target {
                size,
                color,
                depth: create(DEPTH, samples, usage),
            }
        })?;
        self.target = Some(target);
        Ok(())
    }

    fn draw(&self, packed: &Packed) -> Result<(), Error> {
        let (Some(maps), Some(target)) = (&self.shadow_maps, &self.target) else {
            return Err(Error::InvalidInput("no render target"));
        };
        let shadow_group = self.gpu.scope(|| {
            self.gpu
                .device()
                .create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &self.shadow_layout,
                    entries: &[self.view_entry()],
                })
        })?;
        let color: Vec<_> = target
            .color
            .iter()
            .map(|t| t.create_view(&Default::default()))
            .collect();
        let depth = target.depth.create_view(&Default::default());
        let clear_depth = |view, value| wgpu::RenderPassDepthStencilAttachment {
            view,
            depth_ops: Some(wgpu::Operations {
                load: wgpu::LoadOp::Clear(value),
                store: wgpu::StoreOp::Store,
            }),
            stencil_ops: None,
        };
        let [r, g, b, a] = packed.clear.map(f64::from);
        self.gpu.submit(|encoder| {
            for (i, view) in maps.layer_views.iter().enumerate() {
                if packed.shadow_views.is_empty() {
                    break;
                }
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    depth_stencil_attachment: Some(clear_depth(view, 1.)),
                    ..Default::default()
                });
                let offset = VIEW_STRIDE * (1 + i as u64);
                pass.set_bind_group(0, &shadow_group, &[offset as u32]);
                self.record(&mut pass, &packed.shadow_draws);
            }
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &color[0],
                    depth_slice: None,
                    resolve_target: color.get(1),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(clear_depth(&depth, 0.)),
                ..Default::default()
            });
            pass.set_bind_group(0, &maps.group, &[0]);
            self.record(&mut pass, &packed.draws);
        })
    }

    fn record(&self, pass: &mut wgpu::RenderPass<'_>, draws: &[Draw]) {
        if draws.is_empty() {
            return;
        }
        pass.set_vertex_buffer(0, self.vertices.buffer.slice(..));
        pass.set_vertex_buffer(1, self.instances.buffer.slice(..));
        pass.set_index_buffer(self.indices.buffer.slice(..), wgpu::IndexFormat::Uint32);
        for d in draws {
            pass.set_pipeline(&self.pipelines[d.pipeline as usize]);
            if d.pipeline != Pipeline::Shadow {
                let maps = self.scene.materials()[d.material as usize].maps;
                let offset = d.material * MATERIAL_STRIDE as u32;
                pass.set_bind_group(1, &self.material_groups[&maps], &[offset]);
            }
            pass.draw_indexed(
                d.first_index..d.first_index + d.indices,
                0,
                d.first_instance..d.first_instance + d.instances,
            );
        }
    }

    fn read(&self, [width, height]: [u32; 2]) -> Result<Frame, Error> {
        let Some(target) = &self.target else {
            return Err(Error::InvalidInput("no render target"));
        };
        // Rows of a buffer copy start at multiples of 256 bytes.
        let pitch = (4 * width).next_multiple_of(256);
        let size = u64::from(pitch) * u64::from(height);
        let copy = |texture: &wgpu::Texture| {
            let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
            let buffer = self.gpu.buffer(size, usage)?;
            self.gpu.submit(|encoder| {
                encoder.copy_texture_to_buffer(
                    texture.as_image_copy(),
                    wgpu::TexelCopyBufferInfo {
                        buffer: &buffer,
                        layout: wgpu::TexelCopyBufferLayout {
                            offset: 0,
                            bytes_per_row: Some(pitch),
                            rows_per_image: None,
                        },
                    },
                    extent([width, height], 1),
                );
            })?;
            let bytes = self.gpu.read_bytes(&buffer, size)?;
            let rows = bytes.chunks_exact(pitch as usize);
            Ok::<Vec<u8>, Error>(
                rows.flat_map(|r| &r[..4 * width as usize])
                    .copied()
                    .collect(),
            )
        };
        let color = target.color.last().ok_or(Error::InvalidInput("no image"))?;
        let rgba = copy(color)?;
        let depth = if self.settings.samples == 1 {
            f32_from_bytes(&copy(&target.depth)?)
        } else {
            vec![]
        };
        Ok(Frame {
            width,
            height,
            rgba,
            depth,
        })
    }
}

fn color_format(srgb: bool) -> TextureFormat {
    if srgb {
        TextureFormat::Rgba8UnormSrgb
    } else {
        TextureFormat::Rgba8Unorm
    }
}

fn texture(gpu: &Gpu, t: &Texture) -> Result<wgpu::TextureView, Error> {
    let first = &t.levels[0];
    gpu.scope(|| {
        let texture = gpu.device().create_texture(&wgpu::TextureDescriptor {
            mip_level_count: t.levels.len() as u32,
            ..plain(
                extent([first.width, first.height], 1),
                color_format(t.srgb),
                TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
            )
        });
        for (level, l) in t.levels.iter().enumerate() {
            gpu.queue().write_texture(
                wgpu::TexelCopyTextureInfo {
                    mip_level: level as u32,
                    ..texture.as_image_copy()
                },
                &l.rgba,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(4 * l.width),
                    rows_per_image: None,
                },
                extent([l.width, l.height], 1),
            );
        }
        texture.create_view(&Default::default())
    })
}

// The bindings after the sampler follow the order of the maps.
const _: () = assert!(Map::Base as usize == 0 && Map::Opacity as usize == 6);
