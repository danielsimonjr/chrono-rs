//! One independent visual model per Wasm instance.
use super::geometry::{read_surface, DATA};
use crate::{
    assets::{Material, MeshBuffers, VisualModel},
    color::Color,
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;
mod commands;
mod contacts;
mod dynamic;
mod items;
mod links;
mod scene;
mod tree;

thread_local! {
    static MODEL: RefCell<VisualModel> = RefCell::new(VisualModel::default());
}

// -1 allocates a new material. Nonnegative IDs edit in place.
#[no_mangle]
pub extern "C" fn visual_material(id: i32, r: f64, g: f64, b: f64, opacity: f64) -> i32 {
    if ![r, g, b, opacity].iter().all(|x| (0.0..=1.0).contains(x)) {
        return -1;
    }
    let material = Material {
        diffuse: Color::new(r as f32, g as f32, b as f32),
        opacity: opacity as f32,
    };
    MODEL.with_borrow_mut(|model| {
        if id == -1 {
            model.add_material(material).map_or(-1, |i| i as i32)
        } else if id >= 0 && model.set_material(id as usize, material) {
            id
        } else {
            -1
        }
    })
}

#[no_mangle]
pub extern "C" fn visual_mesh_add(vertices: usize, faces: usize, material: usize) -> i32 {
    DATA.with_borrow(|data| {
        let mut input = data.as_slice();
        let mesh = read_surface(&mut input, vertices, faces, VisualModel::MAX_VERTICES)?;
        let colors = read_colors(input)?;
        MODEL.with_borrow_mut(|model| model.add_colored_mesh(mesh, material, colors))
    })
    .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_mesh(id: usize) -> usize {
    MODEL.with_borrow(|model| {
        let Some(mesh) = model.mesh(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(mesh.vertices().len() as f64);
            for v in mesh.vertices().iter().chain(mesh.vertex_normals().iter()) {
                data.extend([v.x, v.y, v.z]);
            }
            for face in mesh.faces() {
                data.extend(face.map(|i| i as f64));
            }
            data.len()
        })
    })
}

fn pose() -> Option<Frame> {
    DATA.with_borrow(|data| {
        let &[x, y, z, w, i, j, k] = data.as_slice() else {
            return None;
        };
        Some(Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_add_instance(mesh: usize, wireframe: bool) -> i32 {
    MODEL
        .with_borrow_mut(|model| model.add_instance(mesh, pose()?, wireframe))
        .map_or(-1, |id| id as i32)
}

#[no_mangle]
pub extern "C" fn visual_set_frame(id: usize) -> bool {
    pose().is_some_and(|p| MODEL.with_borrow_mut(|model| model.set_frame(id, p)))
}

#[no_mangle]
pub extern "C" fn visual_set_visible(id: usize, visible: bool) -> bool {
    MODEL.with_borrow_mut(|model| model.set_visible(id, visible))
}

/// ChVisualModel::EnableWireframe(bool) of every instance.
#[no_mangle]
pub extern "C" fn visual_wireframe_all(wireframe: bool) {
    MODEL.with_borrow_mut(|model| model.set_wireframe_all(wireframe));
}

/// ChVisualModel::Erase of a mesh: the number of instances removed.
#[no_mangle]
pub extern "C" fn visual_erase(mesh: usize, compiled_quirks: bool) -> usize {
    MODEL.with_borrow_mut(|model| model.erase(mesh, compiled_quirks))
}

/// ChVisualModel::Clear.
#[no_mangle]
pub extern "C" fn visual_clear() {
    MODEL.with_borrow_mut(VisualModel::clear);
}

/// ChVisualModel::AddShapeFEA of the ten numbers of `display::fea_settings` in the number
/// buffer. Returns the shape index, or -1 with the model unchanged.
#[no_mangle]
pub extern "C" fn visual_fea_add() -> i32 {
    let settings = DATA.with_borrow(|v| super::display::fea_settings(v));
    settings
        .and_then(|s| MODEL.with_borrow_mut(|model| model.add_fea_shape(s)))
        .map_or(-1, |id| id as i32)
}

/// GetNumShapes: the instances and two shapes for each FEA shape.
#[no_mangle]
pub extern "C" fn visual_num_shapes() -> usize {
    MODEL.with_borrow(VisualModel::num_shapes)
}

/// GetNumShapesFEA.
#[no_mangle]
pub extern "C" fn visual_fea_count() -> usize {
    MODEL.with_borrow(|model| model.fea_shapes().len())
}

/// GetShapeFEA: the ten numbers of its settings in the number buffer; returns 10, or 0
/// outside the shapes.
#[no_mangle]
pub extern "C" fn visual_fea_get(id: usize) -> usize {
    let Some(s) = MODEL.with_borrow(|model| model.fea_shape(id).copied()) else {
        return 0;
    };
    let values = fea_values(s);
    DATA.with(|d| d.replace(values.to_vec()));
    values.len()
}

pub(super) fn fea_values(s: crate::render::fea::Settings) -> [f64; 10] {
    let data = crate::render::fea::DataType::ALL
        .iter()
        .position(|&x| x == s.data);
    let colormap = crate::color::Colormap::ALL
        .iter()
        .position(|&x| x == s.colormap);
    [
        data.unwrap_or(0) as f64,
        f64::from(s.smooth),
        s.shrink.unwrap_or(0.),
        f64::from(s.undeformed),
        s.range[0],
        s.range[1],
        colormap.unwrap_or(0) as f64,
        f64::from(s.color.r),
        f64::from(s.color.g),
        f64::from(s.color.b),
    ]
}

fn bounds(b: Aabb) -> [f64; 6] {
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[no_mangle]
pub extern "C" fn visual_snapshot() -> usize {
    let Some(snapshot) = MODEL.with_borrow(|model| model.snapshot(pose()?)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        // Two optional boxes followed by 21 scalars per placement.
        for bound in [snapshot.bounds, snapshot.visible_bounds] {
            data.push(f64::from(bound.is_some()));
            data.extend(bound.map_or([0.; 6], bounds));
        }
        for item in snapshot.instances {
            let p = item.frame.position;
            let q = item.frame.rotation;
            let mat = item.appearance;
            let Color { r, g, b } = mat.diffuse;
            data.extend([
                item.mesh as f64,
                item.material as f64,
                f64::from(item.visible),
                f64::from(item.wireframe),
                r as f64,
                g as f64,
                b as f64,
                mat.opacity as f64,
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
            ]);
            data.extend(bounds(item.bounds));
        }
        data.len()
    })
}

// DATA begins with owners then N frames of body poses xyz,wxyz.
// INPUT receives the assets and one script per frame, with NUL separators.
#[no_mangle]
pub extern "C" fn visual_blender(owners: usize, bodies: usize, y_up: bool) -> usize {
    export_blender(owners, bodies, y_up, None, false, [0; 4])
}

/// After poses: UV layer count, materials per frame, then for each UV layer
/// [mesh,coord count,face count,uv...,ijk...], then nine PBR scalars per
/// frame material. INPUT is a NUL-separated stream of four paths per record.
#[no_mangle]
pub extern "C" fn visual_blender_mapped(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: usize,
) -> usize {
    export_blender(owners, bodies, y_up, Some(frames), false, [0; 4])
}

fn uv_maps(data: &mut &[f64], count: usize) -> Option<Vec<crate::assets::BlenderUv>> {
    use super::geometry::index;
    if count > VisualModel::MAX_ITEMS {
        return None;
    }
    let mut maps = Vec::new();
    for _ in 0..count {
        let [mesh, m, n] = *data.split_off(..3)?.first_chunk::<3>()?;
        let (m, n) = (index(m)?, index(n)?);
        if m == 0 || m > 3 * VisualModel::MAX_FACES || n > VisualModel::MAX_FACES {
            return None;
        }
        let coords = data.split_off(..m * 2)?.as_chunks::<2>().0.to_vec();
        let indices = data
            .split_off(..n * 3)?
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[i, j, k]| Some([index(i)?, index(j)?, index(k)?]))
            .collect::<Option<Vec<_>>>()?;
        maps.push(crate::assets::BlenderUv {
            mesh: index(mesh)?,
            coords,
            indices,
        });
    }
    Some(maps)
}

fn export_blender(
    owners: usize,
    bodies: usize,
    y_up: bool,
    frames: Option<usize>,
    with_scene: bool,
    [contact_values, mesh_values, item_values, link_values]: [usize; 4],
) -> usize {
    use super::geometry::{index, INPUT};
    use crate::assets::{BlenderExport, BlenderMaterial};
    let custom = commands::take();
    DATA.with_borrow(|data| {
        if (bodies == 0 && contact_values == 0)
            || bodies > VisualModel::MAX_ITEMS
            || owners > VisualModel::MAX_ITEMS
        {
            return None;
        }
        let mut data = data.as_slice();
        let mut links = if link_values > 0 {
            Some(links::Links::read(data.split_off(..link_values)?)?)
        } else {
            None
        };
        let items = items::Items::read(
            data.split_off(..item_values)?,
            bodies,
            frames.unwrap_or_default(),
        )?;
        let mut dynamic =
            dynamic::Frames::read(data.split_off(..mesh_values)?, frames.unwrap_or_default())?;
        let mut glyphs = if contact_values == 0 {
            None
        } else {
            Some(contacts::Frames::read(
                data.split_off(..contact_values)?,
                frames?,
            )?)
        };
        let mut options = if with_scene {
            scene::read(&mut data)?
        } else {
            crate::assets::BlenderScene::default()
        };
        let mut custom_frames = None;
        if let Some(custom) = &custom {
            let (script, frames) = custom.split();
            script.clone_into(&mut options.custom_script);
            options.background = custom.background;
            options.compiled_quirks = custom.compiled_quirks;
            custom_frames = Some(frames);
        }
        let (ids, mut poses) = data.split_at_checked(owners)?;
        let owners = ids.iter().copied().map(index).collect::<Option<Vec<_>>>()?;
        let width = bodies * 7;
        let (layers, per_frame, params, paths) = if let Some(count) = frames {
            let (rows, mut tail) = poses.split_at_checked(count.checked_mul(width)?)?;
            poses = rows;
            let layers = index(*tail.split_off_first()?)?;
            let per = index(*tail.split_off_first()?)?;
            let records = per.checked_mul(count)?;
            if records > VisualModel::MAX_ITEMS
                || tail.len()
                    > 3 * VisualModel::MAX_ITEMS + 9 * VisualModel::MAX_FACES + records * 9
            {
                return None;
            }
            let layers = uv_maps(&mut tail, layers)?;
            if tail.len() != records * 9 || tail.iter().any(|v| !(0.0..=1.0).contains(v)) {
                return None;
            }
            let paths = INPUT.with_borrow(|bytes| {
                if bytes.len() > 4 * 1024 * 1024 {
                    return None;
                }
                Some(std::str::from_utf8(bytes).ok()?.to_owned())
            })?;
            if paths.bytes().filter(|&x| x == 0).count() != records * 4
                || !paths.ends_with('\0') && !paths.is_empty()
            {
                return None;
            }
            (layers, per, tail, paths)
        } else {
            (Vec::new(), 0, &[][..], String::new())
        };
        let frame_count = if width == 0 {
            frames?
        } else {
            if poses.len() > 7_000_000 || !poses.len().is_multiple_of(width) {
                return None;
            }
            poses.len() / width
        };
        if !(1..=1_000_000).contains(&frame_count)
            || custom
                .as_ref()
                .is_some_and(|c| !c.fits(frame_count, bodies))
        {
            return None;
        }
        let mut scene = MODEL.with_borrow(|model| {
            BlenderExport::with_items(
                model,
                &owners,
                y_up,
                &layers,
                &options,
                &dynamic.ids,
                items.options(),
            )
        })?;
        let mut paths = paths.split_terminator('\0');
        let mut path = || paths.next().filter(|s| !s.is_empty());
        let mut values = params.as_chunks::<9>().0.iter();
        INPUT.with_borrow_mut(|out| {
            out.clear();
            out.extend_from_slice(scene.assets().as_bytes());
            for i in 0..frame_count {
                items.apply(&mut scene, i, bodies)?;
                if let Some(links) = &mut links {
                    links.apply(&mut scene)?;
                }
                if let Some(frames) = &mut custom_frames {
                    let (data, texts) = frames.next()?;
                    scene.set_custom_data(data).then_some(())?;
                    for (owner, text) in texts.enumerate() {
                        let ok = if text.is_empty() {
                            scene.clear_custom_commands(owner)
                        } else {
                            scene.set_custom_commands(owner, text)
                        };
                        ok.then_some(())?;
                    }
                }
                let row = &poses[i * width..(i + 1) * width];
                let frames: Vec<_> = row
                    .as_chunks::<7>()
                    .0
                    .iter()
                    .map(|&[x, y, z, w, i, j, k]| Frame {
                        position: Vec3::new(x, y, z),
                        rotation: Quat::new(w, i, j, k),
                    })
                    .collect();
                let materials: Vec<_> = values
                    .by_ref()
                    .take(per_frame)
                    .map(|v| {
                        let [r, g, b, opacity, metallic, roughness, x, y, z] = v.map(|x| x as f32);
                        BlenderMaterial {
                            base: Material {
                                diffuse: Color::new(r, g, b),
                                opacity,
                            },
                            metallic,
                            roughness,
                            emissive: Color::new(x, y, z),
                            diffuse_texture: path(),
                            metallic_texture: path(),
                            roughness_texture: path(),
                            bump_map: path(),
                        }
                    })
                    .collect();
                let updates = dynamic.next()?;
                let meshes: Vec<_> = updates.iter().map(dynamic::Snapshot::view).collect();
                let state = if let Some(glyphs) = &mut glyphs {
                    let contacts = glyphs.next()?;
                    scene.frame_with_mesh_contacts(
                        &frames,
                        &materials,
                        &meshes,
                        &contacts,
                        glyphs.style,
                    )?
                } else {
                    scene.frame_with_meshes(&frames, &materials, &meshes)?
                };
                if out.len() + 1 + state.len() > BlenderExport::MAX_BYTES {
                    return None;
                }
                out.push(0);
                out.extend_from_slice(state.as_bytes());
            }
            if links.is_some_and(|l| !l.finished())
                || !dynamic.finished()
                || glyphs.is_some_and(|g| !g.finished())
            {
                return None;
            }
            Some(out.len())
        })
    })
    .unwrap_or(0)
}

fn read_colors(data: &[f64]) -> Option<Vec<Color>> {
    let (colors, rest) = data.as_chunks::<3>();
    if !rest.is_empty()
        || colors.len() > VisualModel::MAX_VERTICES
        || data.iter().any(|v| !(0.0..=1.0).contains(v))
    {
        return None;
    }
    Some(
        colors
            .iter()
            .map(|&[r, g, b]| Color::new(r as f32, g as f32, b as f32))
            .collect(),
    )
}

#[no_mangle]
pub extern "C" fn visual_colors(id: usize) -> usize {
    MODEL.with_borrow(|model| {
        let Some(colors) = model.mesh_colors(id) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for c in colors {
                data.extend([c.r, c.g, c.b].map(f64::from));
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_update(id: usize, heights: usize, has_colors: bool) -> bool {
    DATA.with_borrow(|data| {
        let Some((z, c)) = data.split_at_checked(heights) else {
            return false;
        };
        if !has_colors && !c.is_empty() {
            return false;
        }
        let Some(colors) = read_colors(c) else {
            return false;
        };
        MODEL.with_borrow_mut(|model| {
            model.update_mesh(
                id,
                (!z.is_empty()).then_some(z),
                has_colors.then_some(&colors),
            )
        })
    })
}

#[no_mangle]
pub extern "C" fn visual_modulate(id: usize, factor: f64, low: f64, high: f64) -> bool {
    DATA.with_borrow(|data| {
        let Some(colors) = read_colors(data) else {
            return false;
        };
        let Ok(ramp) = colors.try_into() else {
            return false;
        };
        MODEL.with_borrow_mut(|model| model.modulate_heights(id, factor, [low, high], ramp))
    })
}

#[no_mangle]
pub extern "C" fn visual_reset_mesh(id: usize) -> bool {
    MODEL.with_borrow_mut(|model| model.reset_mesh(id))
}

// Reuse aligned f32 buffers. The wrapper copies them before the next update.
thread_local! {
    static BUFFERS: RefCell<MeshBuffers> = RefCell::new(MeshBuffers::default());
}

#[no_mangle]
pub extern "C" fn visual_buffers(id: usize) -> usize {
    BUFFERS.with_borrow_mut(|buffers| {
        if MODEL.with_borrow(|model| model.write_mesh_buffers(id, buffers)) {
            buffers.positions.len()
        } else {
            0
        }
    })
}

#[no_mangle]
pub extern "C" fn visual_buffer(which: u32) -> *const f32 {
    BUFFERS.with_borrow(|b| match which {
        0 => b.positions.as_flattened().as_ptr(),
        1 => b.normals.as_flattened().as_ptr(),
        2 => b.colors.as_flattened().as_ptr(),
        _ => std::ptr::null(),
    })
}

mod vsg;
