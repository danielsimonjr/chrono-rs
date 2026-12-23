//! ChFsiSphRenderOptions and ChFsiSphRenderSource of ChFsiSphRender.h: the
//! fluid markers of a Chrono::FSI SPH system drawn as copies of small
//! triangle meshes (sprites) in the scene of the rendered sensors, with the
//! render count of ChOptixEngine (EstimateFsiSphRenderCount) and the
//! placement of `update_fsi_sph_sprite_instances` (cuda/fsi_sph_render.cu).
//! Positions are in metres. The placement uses single precision, as the
//! kernel does.

use crate::math::{Frame, Quat, Vec3};
use crate::rays::{Geometry, Mesh, Object, Scene};
use std::sync::Arc;

/// Largest number of attached SPH systems of one manager.
pub const MAX_FSI_SOURCES: usize = 64;
/// Largest number of sprite templates of one system.
pub const MAX_SPRITE_SHAPES: usize = 256;
/// Largest number of markers of one system and of sprites of one scene:
/// each sprite is one object of the scene, about 450 bytes in Wasm with
/// its share of the bounding volume tree. A rebuild keeps the old scene
/// until the new one exists, so a second rebuild of 2^16 sprites takes
/// 60 MiB of Wasm memory.
pub const MAX_SPRITES: usize = 1 << 16;

/// One sprite template: a triangle mesh (`sprite_shapes` holds
/// ChVisualShapeTriangleMesh), its scale and the first scene material that
/// its faces use.
#[derive(Clone, Debug)]
pub struct SpriteShape {
    pub mesh: Arc<Mesh>,
    /// `GetScale` of the mesh shape, per axis.
    pub scale: Vec3,
    pub material: usize,
}

/// ChFsiSphRenderOptions.
#[derive(Clone, Debug)]
pub struct FsiSphRenderOptions {
    /// `sprite_shapes`: the templates; a marker takes one by its hash.
    pub sprite_shapes: Vec<SpriteShape>,
    /// `sprite_position_jitter`: the largest offset of a sprite per axis,
    /// in metres. Default (0.005, 0.005, 0).
    pub sprite_position_jitter: [f32; 3],
    /// `render_particle_spacing`: the spacing of the drawn particles, in
    /// metres. Nothing is drawn unless it is positive. Default 0.
    pub render_particle_spacing: f32,
}

impl Default for FsiSphRenderOptions {
    fn default() -> Self {
        Self {
            sprite_shapes: Vec::new(),
            sprite_position_jitter: [0.005, 0.005, 0.],
            render_particle_spacing: 0.,
        }
    }
}

impl FsiSphRenderOptions {
    fn valid(&self) -> bool {
        self.sprite_shapes.len() <= MAX_SPRITE_SHAPES
            && self.sprite_shapes.iter().all(|s| s.scale.is_finite())
            && self.sprite_position_jitter.iter().all(|j| j.is_finite())
            && self.render_particle_spacing.is_finite()
    }
}

/// ChFsiSphRenderSource: one attached SPH system, by its marker positions
/// and initial spacing (`GetInitialSpacing`, metres).
#[derive(Clone, Debug)]
pub struct FsiSphRenderSource {
    /// `id`: the handle of AttachFsiSphSystem; -1 before attachment.
    pub id: i32,
    positions: Vec<Vec3>,
    initial_spacing: f64,
    pub options: FsiSphRenderOptions,
}

impl FsiSphRenderSource {
    /// None for invalid options, a spacing that is not finite, more than
    /// [MAX_SPRITES] markers or a marker that is not finite.
    pub fn new(
        id: i32,
        positions: Vec<Vec3>,
        initial_spacing: f64,
        options: FsiSphRenderOptions,
    ) -> Option<Self> {
        let ok = options.valid() && initial_spacing.is_finite() && valid_markers(&positions);
        ok.then_some(Self {
            id,
            positions,
            initial_spacing,
            options,
        })
    }

    /// The marker positions.
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }

    /// The initial spacing of the SPH system.
    pub fn initial_spacing(&self) -> f64 {
        self.initial_spacing
    }

    /// Replace the markers; None, with the old ones kept, as in [Self::new].
    pub fn set_positions(&mut self, positions: Vec<Vec3>) -> Option<()> {
        valid_markers(&positions).then(|| self.positions = positions)
    }

    /// The number of sprites that the source draws, by
    /// [estimate_render_count], saturated at `usize::MAX`.
    pub fn render_count(&self) -> usize {
        self.render_count_with(false)
    }

    /// [Self::render_count] by [estimate_render_count_with].
    pub fn render_count_with(&self, compiled_quirks: bool) -> usize {
        if self.options.sprite_shapes.is_empty() {
            return 0;
        }
        let count = estimate_render_count_with(
            self.positions.len() as u64,
            self.initial_spacing,
            self.options.render_particle_spacing,
            compiled_quirks,
        );
        usize::try_from(count).unwrap_or(usize::MAX)
    }
}

fn valid_markers(positions: &[Vec3]) -> bool {
    positions.len() <= MAX_SPRITES && positions.iter().all(|p| p.is_finite())
}

/// EstimateFsiSphRenderCount: as many sprites as markers times the cube of
/// the ratio of the SPH spacing to the drawn spacing, rounded, at least one.
/// Zero without markers or with a drawn spacing that is not positive. A
/// count at or above 2^64 saturates at `u64::MAX` (the `size_t` of the C++,
/// independent of the width of `usize`), also when the product overflows
/// to infinity. The compiled C++ returns 1 for that infinite product (see
/// [estimate_render_count_with]). A NaN spacing gives 1, as in the C++,
/// whose `std::max` keeps a NaN first argument.
pub fn estimate_render_count(markers: u64, source_spacing: f64, render_spacing: f32) -> u64 {
    estimate_render_count_with(markers, source_spacing, render_spacing, false)
}

/// [estimate_render_count], or with `compiled_quirks` the compiled C++ of
/// ChOptixEngine.cpp:82, which returns one sprite when the estimate
/// overflows to infinity although a finite estimate at or above 2^64 gives
/// `size_t` max (for example 5 markers, spacing 1e300 m drawn at 1e-30 m).
pub fn estimate_render_count_with(
    markers: u64,
    source_spacing: f64,
    render_spacing: f32,
    compiled_quirks: bool,
) -> u64 {
    // std::max(a, b) of the C++: b only when a < b, so a NaN `a` stays.
    let cpp_max = |a: f64, b: f64| if a < b { b } else { a };
    if markers == 0 || render_spacing <= 0. {
        return 0;
    }
    let source = cpp_max(source_spacing, 1e-12);
    let target = cpp_max(f64::from(render_spacing), 1e-12);
    let ratio = source / target;
    let estimate = markers as f64 * ratio * ratio * ratio;
    if estimate == f64::INFINITY && !compiled_quirks {
        return u64::MAX;
    }
    if !estimate.is_finite() || estimate <= 1. {
        return 1;
    }
    if estimate >= u64::MAX as f64 {
        return u64::MAX;
    }
    ((estimate + 0.5) as u64).max(1)
}

/// `hash_u32` of fsi_sph_render.cu.
pub fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

/// `hash_unit`: the low 24 bits of the hash as a fraction in [0, 1).
pub fn hash_unit(seed: u32) -> f32 {
    (hash_u32(seed) & 0x00ff_ffff) as f32 / 0x0100_0000 as f32
}

/// One sprite: the template and the position of its origin, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpriteInstance {
    pub template: u32,
    /// The marker that the sprite draws.
    pub source: usize,
    pub position: [f32; 3],
}

/// `update_fsi_sph_sprite_instances` for `render_count` sprites of the
/// markers, `templates` templates, the drawn spacing, the jitter and the
/// origin offset of the scene. When more sprites than markers are drawn,
/// sprite `i` takes marker `floor((i + 0.5) markers / count)` and a random
/// offset of up to half the spacing per axis. Empty when there is nothing
/// to draw, as the C++ returns early. None for more than [MAX_SPRITES]
/// sprites.
pub fn sprite_instances(
    markers: &[Vec3],
    render_count: usize,
    templates: u32,
    render_spacing: f32,
    jitter: [f32; 3],
    origin: [f32; 3],
) -> Option<Vec<SpriteInstance>> {
    if render_count > MAX_SPRITES {
        return None;
    }
    let source_count = markers.len();
    if source_count == 0 || render_count == 0 || templates == 0 {
        return Some(Vec::new());
    }
    let unit = |seed: u32| 2. * hash_unit(seed) - 1.;
    let sprites = (0..render_count)
        .map(|idx| {
            let seed = idx as u32;
            let template = hash_u32(seed) % templates;
            let mut source = idx;
            if render_count != source_count {
                let scaled = (idx as f64 + 0.5) * source_count as f64 / render_count as f64;
                source = (scaled as usize).min(source_count - 1);
            }
            let sprite = [
                unit(seed ^ 0x63d8_3595) * jitter[0],
                unit(seed ^ 0xb7e1_5162) * jitter[1],
                unit(seed ^ 0x8aed_2a6b) * jitter[2],
            ];
            let mut resample = [0f32; 3];
            if render_spacing > 0. && render_count > source_count {
                let radius = 0.5 * render_spacing;
                resample = [
                    unit(seed ^ 0x91e1_0da5) * radius,
                    unit(seed ^ 0xd1b5_4a35) * radius,
                    unit(seed ^ 0x94d0_49bb) * radius,
                ];
            }
            let p = markers[source];
            let at = |k: usize, v: f64| v as f32 + sprite[k] + resample[k] - origin[k];
            SpriteInstance {
                template,
                source,
                position: [at(0, p.x), at(1, p.y), at(2, p.z)],
            }
        })
        .collect();
    Some(sprites)
}

/// The scene with one mesh object for each sprite of each source appended,
/// placed by [sprite_instances] at a zero origin offset. A sprite belongs to
/// no body, so [Scene::advance] refuses such a scene: build it again after
/// the markers move. None when the sprites exceed [MAX_SPRITES] or a
/// template names a material that the scene lacks.
pub fn with_sprites(scene: Scene, sources: &[FsiSphRenderSource]) -> Option<Scene> {
    with_sprites_with(scene, sources, false)
}

/// [with_sprites] with the counts of [FsiSphRenderSource::render_count_with].
pub fn with_sprites_with(
    scene: Scene,
    sources: &[FsiSphRenderSource],
    compiled_quirks: bool,
) -> Option<Scene> {
    let total = sources
        .iter()
        .try_fold(0usize, |n, s| n.checked_add(s.render_count_with(compiled_quirks)))?;
    if total == 0 {
        return Some(scene);
    }
    if total > MAX_SPRITES {
        return None;
    }
    let mut objects = scene.objects().to_vec();
    objects.try_reserve(total).ok()?;
    for source in sources {
        let shapes = &source.options.sprite_shapes;
        let sprites = sprite_instances(
            &source.positions,
            source.render_count_with(compiled_quirks),
            shapes.len() as u32,
            source.options.render_particle_spacing,
            source.options.sprite_position_jitter,
            [0.; 3],
        )?;
        for sprite in sprites {
            let shape = &shapes[sprite.template as usize];
            let [x, y, z] = sprite.position.map(f64::from);
            let mut object = Object::new(
                Geometry::Mesh {
                    mesh: Arc::clone(&shape.mesh),
                    scale: shape.scale,
                },
                Frame::new(Vec3::new(x, y, z), Quat::IDENTITY),
            );
            object.body = None;
            object.material = shape.material;
            objects.push(object);
        }
    }
    Scene::new(objects, scene.materials().to_vec(), scene.keys())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_and_hashes() {
        assert_eq!(estimate_render_count(0, 0.01, 0.01), 0);
        assert_eq!(estimate_render_count(10, 0.01, 0.), 0);
        assert_eq!(estimate_render_count(10, 0.01, 0.02), 1);
        assert_eq!(estimate_render_count(10, 0.02, 0.01), 80);
        assert_eq!(hash_u32(0), 0);
        let s =
            sprite_instances(&[Vec3::new(1., 2., 3.)], 1, 2, 0., [0.; 3], [1., 1., 1.]).unwrap();
        assert_eq!(s[0].position, [0., 1., 2.]);
    }
}
