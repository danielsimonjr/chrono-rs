// Generated from rust/gpu/shaders/render.wgsl by rust/gpu/shaders.mjs. Do not edit.
export const shader = /* wgsl */ `
// Display shaders of the run-time visualization, for WebGPU, WebGL2 (as derived GLSL) and
// native wgpu. Reference: data/vsg/shaders/chronoPbrShader.{vert,frag}, shadows_hard.glsl,
// chronoLineShader.*, chrono_vsg/impl/quadmapShaders.h and, for the Phong model of particles,
// standard_phong.frag of VulkanSceneGraph.
//
// rust/src/render packs all buffers. Positions are relative to an origin near the camera.
// Depth is reversed: 1 is the near plane, 0 the far plane and the clear value.

struct View {
    // Origin-relative world to clip space.
    projection: mat4x4f,
    // World to clip space without translation.
    sky: mat4x4f,
    // Origin-relative eye and 1, or the direction to an orthographic camera and 0.
    eye: vec4f,
    // Unit vectors of the image plane. W holds the viewport width and height in pixels.
    right: vec4f,
    up: vec4f,
    // X: 1 decodes vertex colors from sRGB, 0 keeps them. The rest is 0.
    options: vec4f,
    // The layout of vsg::ViewDependentState. First the counts of ambient, directional, point
    // and spot lights. An ambient light has one entry, color and intensity. A point light adds
    // its position. A directional light adds its direction and its shadow settings (number of
    // cascades, bias in m, 0, 0), then 8 entries for each cascade: the matrix from world to
    // shadow texture, then the size of a shadow texel in m and 0. A spot light has color,
    // position with cos(inner), direction with cos(outer) and a last entry of 0.
    lights: array<vec4f, 256>,
}

struct Material {
    // Linear diffuse color and opacity.
    base: vec4f,
    // Linear emission and its factor.
    emissive: vec4f,
    // Factors of the specular-glossiness workflow. SPECULAR also is the Phong color, with the
    // shininess in w.
    diffuse: vec4f,
    specular: vec4f,
    // Phong ambient color and factor.
    ambient: vec4f,
    // Metallic, roughness, alpha cutoff (0 is off) and line width in pixels.
    surface: vec4f,
    // Texture scale, texture brightness of unlit surfaces, relative depth offset of lines.
    scale: vec4f,
    // Bits of the texture maps, shading model, two-sided lighting, 0.
    flags: vec4u,
}

const BASE_MAP = 1u;
const NORMAL_MAP = 2u;
const OCCLUSION_MAP = 4u;
const EMISSIVE_MAP = 8u;
const SPECULAR_MAP = 16u;
const METAL_ROUGH_MAP = 32u;
const OPACITY_MAP = 64u;

const PHYSICAL = 0u;
const SPECULAR_GLOSSINESS = 1u;
const PHONG = 2u;
const UNLIT = 3u;

const PI = 3.14159265359;
const MIN_ROUGHNESS = 0.04;
const MIN_INTENSITY = 0.001;

@group(0) @binding(0) var<uniform> view: View;
@group(0) @binding(1) var shadow_maps: texture_depth_2d_array;
@group(0) @binding(2) var shadow_sampler: sampler_comparison;
@group(1) @binding(0) var<uniform> material: Material;
@group(1) @binding(1) var map_sampler: sampler;
@group(1) @binding(2) var base_map: texture_2d<f32>;
@group(1) @binding(3) var normal_map: texture_2d<f32>;
@group(1) @binding(4) var occlusion_map: texture_2d<f32>;
@group(1) @binding(5) var emissive_map: texture_2d<f32>;
@group(1) @binding(6) var specular_map: texture_2d<f32>;
@group(1) @binding(7) var metal_rough_map: texture_2d<f32>;
@group(1) @binding(8) var opacity_map: texture_2d<f32>;

struct Vertex {
    @location(0) position: vec3f,
    // The other end point in line buffers.
    @location(1) normal: vec3f,
    // X is the side of the line, -1 or 1, in line buffers.
    @location(2) uv: vec2f,
    @location(3) color: vec4f,
    // Rows of the affine transform to origin-relative world space.
    @location(4) row_x: vec4f,
    @location(5) row_y: vec4f,
    @location(6) row_z: vec4f,
    // Linear factor of the color.
    @location(7) tint: vec4f,
}

struct Varying {
    @builtin(position) clip: vec4f,
    @location(0) position: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
    @location(3) color: vec4f,
}

fn srgb_to_linear(c: vec3f) -> vec3f {
    return select(pow((c + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c < vec3f(0.04045));
}

fn vertex_color(v: Vertex) -> vec4f {
    let rgb = select(v.color.rgb, srgb_to_linear(v.color.rgb), view.options.x > 0.);
    return vec4f(rgb, v.color.a) * v.tint;
}

fn world(v: Vertex, p: vec3f) -> vec3f {
    let q = vec4f(p, 1.);
    return vec3f(dot(v.row_x, q), dot(v.row_y, q), dot(v.row_z, q));
}

@vertex
fn vs_mesh(v: Vertex) -> Varying {
    var out: Varying;
    out.position = world(v, v.position);
    out.clip = view.projection * vec4f(out.position, 1.);
    // The cofactor matrix keeps a normal perpendicular to its surface under any scale. The C++
    // multiplies by the matrix itself, which tilts the normals of scaled cones and ellipsoids.
    let a = vec3f(v.row_x.x, v.row_y.x, v.row_z.x);
    let b = vec3f(v.row_x.y, v.row_y.y, v.row_z.y);
    let c = vec3f(v.row_x.z, v.row_y.z, v.row_z.z);
    out.normal = cross(b, c) * v.normal.x + cross(c, a) * v.normal.y + cross(a, b) * v.normal.z;
    out.uv = v.uv * material.scale.xy;
    out.color = vertex_color(v);
    return out;
}

// Move an end of a segment that is in front of the near plane to that plane.
fn clip_near(a: vec4f, b: vec4f) -> vec4f {
    let da = a.w - a.z;
    let db = b.w - b.z;
    if (da < 0. && db > 0.) {
        return mix(a, b, da / (da - db));
    }
    return a;
}

// A line is a quad with a width in pixels. WebGPU has no wide lines and no line fill mode.
@vertex
fn vs_line(v: Vertex) -> Varying {
    var out: Varying;
    out.position = world(v, v.position);
    out.normal = vec3f(0., 0., 1.);
    let p = view.projection * vec4f(out.position, 1.);
    let q = view.projection * vec4f(world(v, v.normal), 1.);
    let a = clip_near(p, q);
    let b = clip_near(q, p);
    let half_size = 0.5 * vec2f(view.right.w, view.up.w);
    let d = (b.xy / b.w - a.xy / a.w) * half_size;
    let n = length(d);
    let along = select(vec2f(1., 0.), d / n, n > 1e-6);
    let offset = vec2f(-along.y, along.x) * (0.5 * v.uv.x * material.surface.w) / half_size;
    out.clip = vec4f(a.xy + offset * a.w, a.z * (1. + material.scale.w), a.w);
    out.uv = vec2f(0.);
    out.color = vertex_color(v);
    return out;
}

// A quad that faces the camera. The instance gives its center and, in row lengths, its size.
@vertex
fn vs_billboard(v: Vertex) -> Varying {
    var out: Varying;
    let size = vec2f(length(v.row_x.xyz), length(v.row_y.xyz)) * v.position.xy;
    out.position = vec3f(v.row_x.w, v.row_y.w, v.row_z.w)
        + view.right.xyz * size.x + view.up.xyz * size.y;
    out.normal = cross(view.right.xyz, view.up.xyz);
    out.clip = view.projection * vec4f(out.position, 1.);
    out.uv = v.uv;
    out.color = vertex_color(v);
    return out;
}

// The sky moves with the camera and lies on the far plane.
@vertex
fn vs_sky(v: Vertex) -> Varying {
    var out: Varying;
    let p = vec4f(v.position, 0.);
    out.position = vec3f(dot(v.row_x, p), dot(v.row_y, p), dot(v.row_z, p));
    out.normal = v.normal;
    let clip = view.sky * vec4f(out.position, 1.);
    out.clip = vec4f(clip.xy, 0., clip.w);
    out.uv = v.uv;
    out.color = v.color;
    return out;
}

// The depth pass of one cascade. PROJECTION is its matrix to clip space.
@vertex
fn vs_shadow(v: Vertex) -> @builtin(position) vec4f {
    return view.projection * vec4f(world(v, v.position), 1.);
}

struct Surface {
    // Unit normal, unit vector to the camera and position.
    n: vec3f,
    v: vec3f,
    p: vec3f,
    // Unit geometric normal, for the shadow bias.
    ng: vec3f,
    base: vec4f,
    metallic: f32,
    roughness: f32,
    occlusion: f32,
    emissive: vec3f,
    // Phong terms.
    specular: vec3f,
    shininess: f32,
    ambient: vec3f,
}

// Physically based reflection of one light with direction L, times the cosine of incidence.
fn brdf(s: Surface, l: vec3f) -> vec3f {
    let h = normalize(l + s.v);
    let n_l = clamp(dot(s.n, l), 0.001, 1.);
    let n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.);
    let n_h = clamp(dot(s.n, h), 0., 1.);
    let v_h = clamp(dot(s.v, h), 0., 1.);
    let f0 = mix(vec3f(0.04), s.base.rgb, s.metallic);
    let f90 = clamp(max(max(f0.r, f0.g), f0.b) * 25., 0., 1.);
    let diffuse = s.base.rgb * 0.96 * (1. - s.metallic);

    // Fresnel, Smith and Trowbridge-Reitz terms.
    let f = f0 + (vec3f(f90) - f90 * f0) * exp2((-5.55473 * v_h - 6.98316) * v_h);
    let alpha = s.roughness * s.roughness;
    let r = alpha * alpha;
    let g = 4. * n_l * n_v / ((n_l + sqrt(r + (1. - r) * n_l * n_l))
        * (n_v + sqrt(r + (1. - r) * n_v * n_v)));
    let q = (n_h * r - n_h) * n_h + 1.;
    // The C++ divides zero by zero for a mirror without roughness at n·h = 1.
    let d = r / max(PI * q * q, 1e-30);

    // Disney diffuse term. The factor 0.9 is 1 - 0.1 for each channel.
    let fd90 = 0.5 + 2. * s.roughness * v_h * v_h;
    let disney = (1. + (fd90 - 1.) * pow(1. - n_l, 5.)) * (1. + (fd90 - 1.) * pow(1. - n_v, 5.))
        * 0.9;
    let specular = f * g * d / (4. * n_l * n_v);
    return n_l * ((1. - f) * diffuse * disney + specular) * s.occlusion;
}

// Phong reflection of standard_phong.frag. There a directional light also scales its highlight
// by the cosine of incidence, a point or spot light does not.
fn phong(s: Surface, l: vec3f, light: vec3f, intensity: f32, directional: bool) -> vec3f {
    let cosine = max(dot(l, s.n), 0.);
    if (cosine <= 0. || (directional && intensity * cosine < MIN_INTENSITY)) {
        return vec3f(0.);
    }
    var color = s.base.rgb * light * cosine;
    if (s.shininess > 0.) {
        let highlight = pow(max(dot(normalize(l + s.v), s.n), 0.), s.shininess);
        color += s.specular * highlight * select(1., cosine, directional);
    }
    return color * intensity;
}

// Fraction of the light that an occluder blocks. The first cascade that contains the point
// decides. The receiver moves along its normal by the texel size, so a surface does not
// shade itself.
fn shadow(s: Surface, first: i32, layer: i32) -> f32 {
    let settings = view.lights[first];
    let count = i32(settings.x);
    for (var i = 0; i < count; i++) {
        let k = first + 1 + 8 * i;
        let texel = view.lights[k + 4].x;
        let p = vec4f(s.p + s.ng * (settings.y + 1.5 * texel), 1.);
        let q = view.lights[k] * p.x + view.lights[k + 1] * p.y + view.lights[k + 2] * p.z
            + view.lights[k + 3];
        if (all(q.xyz >= vec3f(0.)) && all(q.xyz <= vec3f(1.))) {
            return textureSampleCompareLevel(shadow_maps, shadow_sampler, q.xy, layer + i, q.z);
        }
    }
    return 0.;
}

// The light loop of the fragment shaders.
fn shade(s: Surface, phong_model: bool) -> vec3f {
    let counts = vec4i(view.lights[0]);
    var k = 1;
    var color = vec3f(0.);
    for (var i = 0; i < counts.x; i++) {
        let light = view.lights[k];
        let surface = select(s.base.rgb * s.occlusion, s.ambient, phong_model);
        color += surface * light.rgb * light.a;
        k += 1;
    }
    var layer = 0;
    for (var i = 0; i < counts.y; i++) {
        let light = view.lights[k];
        let l = -view.lights[k + 1].xyz;
        let cascades = i32(view.lights[k + 2].x);
        var intensity = light.a;
        if (cascades > 0 && intensity >= MIN_INTENSITY) {
            intensity *= 1. - shadow(s, k + 2, layer);
        }
        k += 3 + 8 * cascades;
        layer += cascades;
        if (intensity >= MIN_INTENSITY) {
            if (phong_model) {
                color += phong(s, l, light.rgb, intensity, true);
            } else {
                color += brdf(s, l) * light.rgb * intensity;
            }
        }
    }
    for (var i = 0; i < counts.z; i++) {
        let light = view.lights[k];
        let delta = view.lights[k + 1].xyz - s.p;
        let d2 = dot(delta, delta);
        let l = delta / sqrt(d2);
        if (phong_model) {
            color += phong(s, l, light.rgb, light.a / d2, false);
        } else {
            color += brdf(s, l) * light.rgb * (light.a / d2);
        }
        k += 2;
    }
    for (var i = 0; i < counts.w; i++) {
        let light = view.lights[k];
        let position = view.lights[k + 1];
        let direction = view.lights[k + 2];
        let delta = position.xyz - s.p;
        let d2 = dot(delta, delta);
        let l = delta / sqrt(d2);
        k += 4;
        if (light.a < MIN_INTENSITY) {
            continue;
        }
        let cone = smoothstep(direction.w, position.w, dot(direction.xyz, -l));
        if (phong_model) {
            color += phong(s, l, light.rgb, light.a * cone / d2, false);
        } else {
            color += brdf(s, l) * light.rgb * (light.a * cone / d2);
        }
    }
    if (phong_model) {
        color *= s.occlusion;
    }
    return color + s.emissive;
}

// Metallic value of a specular-glossiness surface.
fn metallic_from_specular(diffuse: vec3f, specular: vec3f, largest: f32) -> f32 {
    let weights = vec3f(0.299, 0.587, 0.114);
    let d = sqrt(dot(weights, diffuse * diffuse));
    let s = sqrt(dot(weights, specular * specular));
    if (s < MIN_ROUGHNESS) {
        return 0.;
    }
    let a = MIN_ROUGHNESS;
    let b = d * (1. - largest) / (1. - MIN_ROUGHNESS) + s - 2. * MIN_ROUGHNESS;
    let c = MIN_ROUGHNESS - s;
    return clamp((-b + sqrt(max(b * b - 4. * a * c, 0.))) / (2. * a), 0., 1.);
}

// Base color and metallic value of the specular-glossiness workflow.
fn specular_glossiness(diffuse: vec4f, specular: vec3f) -> vec4f {
    let largest = max(max(specular.r, specular.g), specular.b);
    let m = metallic_from_specular(diffuse.rgb, specular, largest);
    let d = diffuse.rgb * ((1. - largest) / (1. - MIN_ROUGHNESS) / max(1. - m, 1e-6))
        * material.diffuse.rgb;
    let s = specular - MIN_ROUGHNESS * (1. - m) / max(m, 1e-6) * material.specular.rgb;
    return vec4f(mix(d, s, m * m), m);
}

// Turn a texel of the normal map into world space with the screen derivatives of the position
// and of the texture coordinates (http://www.thetenthplanet.de/archives/1180).
fn map_normal(texel: vec3f, n: vec3f, d: Derivatives) -> vec3f {
    let t = normalize(d.q1 * d.st2.y - d.q2 * d.st1.y);
    let b = -normalize(cross(n, t));
    let m = texel * 2. - 1.;
    return normalize(t * m.x + b * m.y + n * m.z);
}

struct Texels {
    base: vec4f,
    normal: vec4f,
    occlusion: vec4f,
    emissive: vec4f,
    specular: vec4f,
    metal_rough: vec4f,
    opacity: vec4f,
}

// Screen derivatives of the position and of the texture coordinates.
struct Derivatives {
    q1: vec3f,
    q2: vec3f,
    st1: vec2f,
    st2: vec2f,
}

fn opacity(color: vec4f, t: Texels) -> f32 {
    return color.a * t.base.a * material.base.a * t.opacity.r;
}

// The main function of the C++ fragment shader without its texture access.
fn surface_color(
    color: vec4f,
    position: vec3f,
    normal: vec3f,
    front: bool,
    t: Texels,
    d: Derivatives,
) -> vec4f {
    let maps = material.flags.x;
    let model = material.flags.y;
    var base = vec4f(color.rgb * t.base.rgb * material.base.rgb, opacity(color, t));
    if (model == UNLIT) {
        return vec4f(base.rgb * material.scale.z, base.a);
    }
    var s: Surface;
    s.metallic = material.surface.x * t.metal_rough.b;
    s.roughness = material.surface.y * t.metal_rough.g;
    if (model == SPECULAR_GLOSSINESS) {
        // Without a specular map the surface has no specular color and no roughness.
        let has_map = (maps & SPECULAR_MAP) != 0u;
        let m = specular_glossiness(t.base, select(vec3f(0.), t.specular.rgb, has_map));
        base = vec4f(m.rgb, t.base.a);
        s.metallic = m.w;
        s.roughness = select(0., 1. - t.specular.a, has_map);
    }
    s.base = base;
    s.occlusion = t.occlusion.r;
    s.emissive = material.emissive.rgb * material.emissive.a * t.emissive.rgb;
    s.ng = normalize(normal);
    s.n = s.ng;
    if ((maps & NORMAL_MAP) != 0u) {
        s.n = map_normal(t.normal.xyz, s.ng, d);
    }
    if (material.flags.z != 0u && !front) {
        s.n = -s.n;
        s.ng = -s.ng;
    }
    s.p = position;
    s.v = normalize(view.eye.xyz - view.eye.w * position);
    s.specular = material.specular.rgb * t.specular.rgb;
    s.shininess = material.specular.w;
    s.ambient = base.rgb * material.ambient.rgb * material.ambient.w;
    return vec4f(shade(s, model == PHONG), base.a);
}

@fragment
fn fs_mesh(in: Varying, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    // Derivatives and texture samples need uniform control flow. The flags are uniform.
    let d = Derivatives(dpdx(in.position), dpdy(in.position), dpdx(in.uv), dpdy(in.uv));
    let maps = material.flags.x;
    let one = vec4f(1.);
    var t = Texels(one, one, one, one, one, one, one);
    if ((maps & BASE_MAP) != 0u) {
        t.base = textureSample(base_map, map_sampler, in.uv);
    }
    if ((maps & NORMAL_MAP) != 0u) {
        t.normal = textureSample(normal_map, map_sampler, in.uv);
    }
    if ((maps & OCCLUSION_MAP) != 0u) {
        t.occlusion = textureSample(occlusion_map, map_sampler, in.uv);
    }
    if ((maps & EMISSIVE_MAP) != 0u) {
        t.emissive = textureSample(emissive_map, map_sampler, in.uv);
    }
    if ((maps & SPECULAR_MAP) != 0u) {
        t.specular = textureSample(specular_map, map_sampler, in.uv);
    }
    if ((maps & METAL_ROUGH_MAP) != 0u) {
        t.metal_rough = textureSample(metal_rough_map, map_sampler, in.uv);
    }
    if ((maps & OPACITY_MAP) != 0u) {
        t.opacity = textureSample(opacity_map, map_sampler, in.uv);
    }
    if (opacity(in.color, t) < material.surface.z) {
        discard;
    }
    return surface_color(in.color, in.position, in.normal, front, t, d);
}

@fragment
fn fs_line(in: Varying) -> @location(0) vec4f {
    return in.color * material.base;
}

// The image of a sky or of a symbol.
@fragment
fn fs_image(in: Varying) -> @location(0) vec4f {
    let texel = textureSample(base_map, map_sampler, in.uv) * in.color * material.base;
    return vec4f(texel.rgb * material.scale.z, texel.a);
}

// Copy an sRGB image to a canvas without sRGB conversion. Only the WebGL2 driver uses this
// pass, because its canvas has no sRGB format and its first row is the bottom row.
struct Copy {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
}

@vertex
fn vs_copy(@builtin(vertex_index) i: u32) -> Copy {
    let p = vec2f(f32(i & 1u) * 4. - 1., f32(i >> 1u) * 4. - 1.);
    return Copy(vec4f(p, 0.5, 1.), p * 0.5 + 0.5);
}

@fragment
fn fs_copy(in: Copy) -> @location(0) vec4f {
    let c = textureSample(base_map, map_sampler, in.uv).rgb;
    let encoded = select(1.055 * pow(c, vec3f(1. / 2.4)) - 0.055, c * 12.92, c < vec3f(0.0031308));
    return vec4f(encoded, 1.);
}
`;
