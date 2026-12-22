// Generated from rust/gpu/shaders/render.wgsl by rust/gpu/tests/glsl.rs. Do not edit.
// Each entry point has its source, its uniform blocks and its samplers with the group
// and the binding of the WGSL resource.
export const glsl = {
    fs_copy: {
        blocks: {},
        samplers: { _group_1_binding_2_fs: [1, 2] },
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

uniform highp sampler2D _group_1_binding_2_fs;

smooth in vec2 _vs2fs_location0;
layout(location = 0) out vec4 _fs2p_location0;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

void main() {
    Copy in_3 = Copy(gl_FragCoord, _vs2fs_location0);
    vec4 _e4 = texture(_group_1_binding_2_fs, vec2(in_3.uv));
    vec3 c_2 = _e4.xyz;
    vec3 encoded = mix(((1.055 * pow(c_2, vec3(0.41666666))) - vec3(0.055)), (c_2 * 12.92), lessThan(c_2, vec3(0.0031308)));
    _fs2p_location0 = vec4(encoded, 1.0);
    return;
}

`,
    },
    fs_image: {
        blocks: { Material_block_0Fragment: [1, 0] },
        samplers: { _group_1_binding_2_fs: [1, 2] },
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform Material_block_0Fragment { Material _group_1_binding_0_fs; };

uniform highp sampler2D _group_1_binding_2_fs;

smooth in vec3 _vs2fs_location0;
smooth in vec3 _vs2fs_location1;
smooth in vec2 _vs2fs_location2;
smooth in vec4 _vs2fs_location3;
layout(location = 0) out vec4 _fs2p_location0;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec4 specular_glossiness(vec4 diffuse_1, vec3 specular_1) {
    float largest_1 = max(max(specular_1.x, specular_1.y), specular_1.z);
    float _e8 = metallic_from_specular(diffuse_1.xyz, specular_1, largest_1);
    vec4 _e22 = _group_1_binding_0_fs.diffuse;
    vec3 d_4 = ((diffuse_1.xyz * (((1.0 - largest_1) / 0.96) / max((1.0 - _e8), 1e-6))) * _e22.xyz);
    vec4 _e34 = _group_1_binding_0_fs.specular;
    vec3 s_6 = (specular_1 - (((0.04 * (1.0 - _e8)) / max(_e8, 1e-6)) * _e34.xyz));
    return vec4(mix(d_4, s_6, (_e8 * _e8)), _e8);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

float opacity(vec4 color_2, Texels t_1) {
    float _e9 = _group_1_binding_0_fs.base.w;
    return (((color_2.w * t_1.base.w) * _e9) * t_1.opacity.x);
}

void main() {
    Varying in_2 = Varying(gl_FragCoord, _vs2fs_location0, _vs2fs_location1, _vs2fs_location2, _vs2fs_location3);
    vec4 _e4 = texture(_group_1_binding_2_fs, vec2(in_2.uv));
    vec4 _e9 = _group_1_binding_0_fs.base;
    vec4 texel_1 = ((_e4 * in_2.color) * _e9);
    float _e15 = _group_1_binding_0_fs.scale.z;
    _fs2p_location0 = vec4((texel_1.xyz * _e15), texel_1.w);
    return;
}

`,
    },
    fs_line: {
        blocks: { Material_block_0Fragment: [1, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform Material_block_0Fragment { Material _group_1_binding_0_fs; };

smooth in vec3 _vs2fs_location0;
smooth in vec3 _vs2fs_location1;
smooth in vec2 _vs2fs_location2;
smooth in vec4 _vs2fs_location3;
layout(location = 0) out vec4 _fs2p_location0;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec4 specular_glossiness(vec4 diffuse_1, vec3 specular_1) {
    float largest_1 = max(max(specular_1.x, specular_1.y), specular_1.z);
    float _e8 = metallic_from_specular(diffuse_1.xyz, specular_1, largest_1);
    vec4 _e22 = _group_1_binding_0_fs.diffuse;
    vec3 d_4 = ((diffuse_1.xyz * (((1.0 - largest_1) / 0.96) / max((1.0 - _e8), 1e-6))) * _e22.xyz);
    vec4 _e34 = _group_1_binding_0_fs.specular;
    vec3 s_6 = (specular_1 - (((0.04 * (1.0 - _e8)) / max(_e8, 1e-6)) * _e34.xyz));
    return vec4(mix(d_4, s_6, (_e8 * _e8)), _e8);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

float opacity(vec4 color_2, Texels t_1) {
    float _e9 = _group_1_binding_0_fs.base.w;
    return (((color_2.w * t_1.base.w) * _e9) * t_1.opacity.x);
}

void main() {
    Varying in_1 = Varying(gl_FragCoord, _vs2fs_location0, _vs2fs_location1, _vs2fs_location2, _vs2fs_location3);
    vec4 _e4 = _group_1_binding_0_fs.base;
    _fs2p_location0 = (in_1.color * _e4);
    return;
}

`,
    },
    fs_mesh: {
        blocks: { Material_block_1Fragment: [1, 0], View_block_0Fragment: [0, 0] },
        samplers: { _group_0_binding_1_fs: [0, 1], _group_1_binding_2_fs: [1, 2], _group_1_binding_3_fs: [1, 3], _group_1_binding_4_fs: [1, 4], _group_1_binding_5_fs: [1, 5], _group_1_binding_6_fs: [1, 6], _group_1_binding_7_fs: [1, 7], _group_1_binding_8_fs: [1, 8] },
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Fragment { View _group_0_binding_0_fs; };

uniform highp sampler2DArrayShadow _group_0_binding_1_fs;

layout(std140) uniform Material_block_1Fragment { Material _group_1_binding_0_fs; };

uniform highp sampler2D _group_1_binding_2_fs;

uniform highp sampler2D _group_1_binding_3_fs;

uniform highp sampler2D _group_1_binding_4_fs;

uniform highp sampler2D _group_1_binding_5_fs;

uniform highp sampler2D _group_1_binding_6_fs;

uniform highp sampler2D _group_1_binding_7_fs;

uniform highp sampler2D _group_1_binding_8_fs;

smooth in vec3 _vs2fs_location0;
smooth in vec3 _vs2fs_location1;
smooth in vec2 _vs2fs_location2;
smooth in vec4 _vs2fs_location3;
layout(location = 0) out vec4 _fs2p_location0;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_fs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float shadow(Surface s_2, int first, int layer) {
    int i_1 = 0;
    bool local_3 = false;
    vec4 settings = _group_0_binding_0_fs.lights[first];
    int count = int(settings.x);
    bool loop_init = true;
    while(true) {
        if (!loop_init) {
            int _e89 = i_1;
            i_1 = (_e89 + 1);
        }
        loop_init = false;
        int _e11 = i_1;
        if ((_e11 < count)) {
        } else {
            break;
        }
        {
            int _e15 = i_1;
            int k_1 = ((first + 1) + (8 * _e15));
            float texel_1 = _group_0_binding_0_fs.lights[(k_1 + 4)].x;
            vec4 p_1 = vec4((s_2.p + (s_2.ng * (settings.y + (1.5 * texel_1)))), 1.0);
            vec4 _e39 = _group_0_binding_0_fs.lights[k_1];
            vec4 _e47 = _group_0_binding_0_fs.lights[(k_1 + 1)];
            vec4 _e56 = _group_0_binding_0_fs.lights[(k_1 + 2)];
            vec4 _e65 = _group_0_binding_0_fs.lights[(k_1 + 3)];
            vec4 q_2 = ((((_e39 * p_1.x) + (_e47 * p_1.y)) + (_e56 * p_1.z)) + _e65);
            if (all(greaterThanEqual(q_2.xyz, vec3(0.0)))) {
                local_3 = all(lessThanEqual(q_2.xyz, vec3(1.0)));
            } else {
                local_3 = false;
            }
            bool _e80 = local_3;
            if (_e80) {
                int _e84 = i_1;
                float _e87 = textureGrad(_group_0_binding_1_fs, vec4(q_2.xy, (layer + _e84), q_2.z), vec2(0.0), vec2(0.0));
                return _e87;
            }
        }
    }
    return 0.0;
}

vec3 shade(Surface s_3, bool phong_model) {
    int k = 1;
    vec3 color_1 = vec3(0.0);
    int i_2 = 0;
    int layer_1 = 0;
    int i_3 = 0;
    float intensity_1 = 0.0;
    bool local_4 = false;
    int i_4 = 0;
    int i_5 = 0;
    vec4 _e5 = _group_0_binding_0_fs.lights[0];
    ivec4 counts = ivec4(_e5);
    bool loop_init_1 = true;
    while(true) {
        if (!loop_init_1) {
            int _e38 = i_2;
            i_2 = (_e38 + 1);
        }
        loop_init_1 = false;
        int _e14 = i_2;
        if ((_e14 < counts.x)) {
        } else {
            break;
        }
        {
            int _e19 = k;
            vec4 light_1 = _group_0_binding_0_fs.lights[_e19];
            vec3 surface = (phong_model ? s_3.ambient : (s_3.base.xyz * s_3.occlusion));
            vec3 _e28 = color_1;
            color_1 = (_e28 + ((surface * light_1.xyz) * light_1.w));
            int _e34 = k;
            k = (_e34 + 1);
        }
    }
    bool loop_init_2 = true;
    while(true) {
        if (!loop_init_2) {
            int _e115 = i_3;
            i_3 = (_e115 + 1);
        }
        loop_init_2 = false;
        int _e44 = i_3;
        if ((_e44 < counts.y)) {
        } else {
            break;
        }
        {
            int _e49 = k;
            vec4 light_2 = _group_0_binding_0_fs.lights[_e49];
            int _e54 = k;
            vec4 _e58 = _group_0_binding_0_fs.lights[(_e54 + 1)];
            vec3 l_2 = -(_e58.xyz);
            int _e63 = k;
            float _e68 = _group_0_binding_0_fs.lights[(_e63 + 2)].x;
            int cascades = int(_e68);
            intensity_1 = light_2.w;
            if ((cascades > 0)) {
                float _e76 = intensity_1;
                local_4 = (_e76 >= 0.001);
            } else {
                local_4 = false;
            }
            bool _e80 = local_4;
            if (_e80) {
                float _e81 = intensity_1;
                int _e82 = k;
                int _e85 = layer_1;
                float _e86 = shadow(s_3, (_e82 + 2), _e85);
                intensity_1 = (_e81 * (1.0 - _e86));
            }
            int _e90 = k;
            k = (_e90 + (3 + (8 * cascades)));
            int _e96 = layer_1;
            layer_1 = (_e96 + cascades);
            float _e98 = intensity_1;
            if ((_e98 >= 0.001)) {
                if (phong_model) {
                    vec3 _e101 = color_1;
                    float _e103 = intensity_1;
                    vec3 _e105 = phong(s_3, l_2, light_2.xyz, _e103, true);
                    color_1 = (_e101 + _e105);
                } else {
                    vec3 _e107 = color_1;
                    vec3 _e108 = brdf(s_3, l_2);
                    float _e111 = intensity_1;
                    color_1 = (_e107 + ((_e108 * light_2.xyz) * _e111));
                }
            }
        }
    }
    bool loop_init_3 = true;
    while(true) {
        if (!loop_init_3) {
            int _e160 = i_4;
            i_4 = (_e160 + 1);
        }
        loop_init_3 = false;
        int _e119 = i_4;
        if ((_e119 < counts.z)) {
        } else {
            break;
        }
        {
            int _e124 = k;
            vec4 light_3 = _group_0_binding_0_fs.lights[_e124];
            int _e129 = k;
            vec4 _e133 = _group_0_binding_0_fs.lights[(_e129 + 1)];
            vec3 delta = (_e133.xyz - s_3.p);
            float d2_ = dot(delta, delta);
            vec3 l_3 = (delta / vec3(sqrt(d2_)));
            if (phong_model) {
                vec3 _e141 = color_1;
                vec3 _e146 = phong(s_3, l_3, light_3.xyz, (light_3.w / d2_), false);
                color_1 = (_e141 + _e146);
            } else {
                vec3 _e148 = color_1;
                vec3 _e149 = brdf(s_3, l_3);
                color_1 = (_e148 + ((_e149 * light_3.xyz) * (light_3.w / d2_)));
            }
            int _e156 = k;
            k = (_e156 + 2);
        }
    }
    bool loop_init_4 = true;
    while(true) {
        if (!loop_init_4) {
            int _e223 = i_5;
            i_5 = (_e223 + 1);
        }
        loop_init_4 = false;
        int _e164 = i_5;
        if ((_e164 < counts.w)) {
        } else {
            break;
        }
        {
            int _e169 = k;
            vec4 light_4 = _group_0_binding_0_fs.lights[_e169];
            int _e174 = k;
            vec4 position_1 = _group_0_binding_0_fs.lights[(_e174 + 1)];
            int _e181 = k;
            vec4 direction = _group_0_binding_0_fs.lights[(_e181 + 2)];
            vec3 delta_1 = (position_1.xyz - s_3.p);
            float d2_1 = dot(delta_1, delta_1);
            vec3 l_4 = (delta_1 / vec3(sqrt(d2_1)));
            int _e193 = k;
            k = (_e193 + 4);
            if ((light_4.w < 0.001)) {
                continue;
            }
            float cone = smoothstep(direction.w, position_1.w, dot(direction.xyz, -(l_4)));
            if (phong_model) {
                vec3 _e205 = color_1;
                vec3 _e211 = phong(s_3, l_4, light_4.xyz, ((light_4.w * cone) / d2_1), false);
                color_1 = (_e205 + _e211);
            } else {
                vec3 _e213 = color_1;
                vec3 _e214 = brdf(s_3, l_4);
                color_1 = (_e213 + ((_e214 * light_4.xyz) * ((light_4.w * cone) / d2_1)));
            }
        }
    }
    if (phong_model) {
        vec3 _e225 = color_1;
        color_1 = (_e225 * s_3.occlusion);
    }
    vec3 _e228 = color_1;
    return (_e228 + s_3.emissive);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec4 specular_glossiness(vec4 diffuse_1, vec3 specular_1) {
    float largest_1 = max(max(specular_1.x, specular_1.y), specular_1.z);
    float _e8 = metallic_from_specular(diffuse_1.xyz, specular_1, largest_1);
    vec4 _e22 = _group_1_binding_0_fs.diffuse;
    vec3 d_4 = ((diffuse_1.xyz * (((1.0 - largest_1) / 0.96) / max((1.0 - _e8), 1e-6))) * _e22.xyz);
    vec4 _e34 = _group_1_binding_0_fs.specular;
    vec3 s_6 = (specular_1 - (((0.04 * (1.0 - _e8)) / max(_e8, 1e-6)) * _e34.xyz));
    return vec4(mix(d_4, s_6, (_e8 * _e8)), _e8);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

float opacity(vec4 color_2, Texels t_1) {
    float _e9 = _group_1_binding_0_fs.base.w;
    return (((color_2.w * t_1.base.w) * _e9) * t_1.opacity.x);
}

vec4 surface_color(vec4 color_3, vec3 position, vec3 normal, bool front_1, Texels t_2, Derivatives d_1) {
    vec4 base = vec4(0.0);
    Surface s_4 = Surface(vec3(0.0), vec3(0.0), vec3(0.0), vec3(0.0), vec4(0.0), 0.0, 0.0, 0.0, vec3(0.0), vec3(0.0), 0.0, vec3(0.0));
    bool local_5 = false;
    uint maps = _group_1_binding_0_fs.flags.x;
    uint model = _group_1_binding_0_fs.flags.y;
    vec4 _e20 = _group_1_binding_0_fs.base;
    float _e23 = opacity(color_3, t_2);
    base = vec4(((color_3.xyz * t_2.base.xyz) * _e20.xyz), _e23);
    if ((model == UNLIT)) {
        vec4 _e28 = base;
        float _e33 = _group_1_binding_0_fs.scale.z;
        float _e36 = base.w;
        return vec4((_e28.xyz * _e33), _e36);
    }
    float _e43 = _group_1_binding_0_fs.surface.x;
    s_4.metallic = (_e43 * t_2.metal_rough.z);
    float _e51 = _group_1_binding_0_fs.surface.y;
    s_4.roughness = (_e51 * t_2.metal_rough.y);
    if ((model == SPECULAR_GLOSSINESS)) {
        bool has_map = ((maps & SPECULAR_MAP) != 0u);
        vec4 _e67 = specular_glossiness(t_2.base, (has_map ? t_2.specular.xyz : vec3(0.0)));
        base = vec4(_e67.xyz, t_2.base.w);
        s_4.metallic = _e67.w;
        s_4.roughness = (has_map ? (1.0 - t_2.specular.w) : 0.0);
    }
    vec4 _e82 = base;
    s_4.base = _e82;
    s_4.occlusion = t_2.occlusion.x;
    vec4 _e89 = _group_1_binding_0_fs.emissive;
    float _e94 = _group_1_binding_0_fs.emissive.w;
    s_4.emissive = ((_e89.xyz * _e94) * t_2.emissive.xyz);
    s_4.ng = normalize(normal);
    vec3 _e103 = s_4.ng;
    s_4.n = _e103;
    if (((maps & NORMAL_MAP) != 0u)) {
        vec3 _e112 = s_4.ng;
        vec3 _e113 = map_normal(t_2.normal.xyz, _e112, d_1);
        s_4.n = _e113;
    }
    uint _e117 = _group_1_binding_0_fs.flags.z;
    if ((_e117 != 0u)) {
        local_5 = !(front_1);
    } else {
        local_5 = false;
    }
    bool _e124 = local_5;
    if (_e124) {
        vec3 _e127 = s_4.n;
        s_4.n = -(_e127);
        vec3 _e131 = s_4.ng;
        s_4.ng = -(_e131);
    }
    s_4.p = position;
    vec4 _e137 = _group_0_binding_0_fs.eye;
    float _e142 = _group_0_binding_0_fs.eye.w;
    s_4.v = normalize((_e137.xyz - (_e142 * position)));
    vec4 _e149 = _group_1_binding_0_fs.specular;
    s_4.specular = (_e149.xyz * t_2.specular.xyz);
    float _e158 = _group_1_binding_0_fs.specular.w;
    s_4.shininess = _e158;
    vec4 _e160 = base;
    vec4 _e164 = _group_1_binding_0_fs.ambient;
    float _e170 = _group_1_binding_0_fs.ambient.w;
    s_4.ambient = ((_e160.xyz * _e164.xyz) * _e170);
    Surface _e172 = s_4;
    vec3 _e175 = shade(_e172, (model == PHONG));
    float _e177 = base.w;
    return vec4(_e175, _e177);
}

void main() {
    Varying in_ = Varying(gl_FragCoord, _vs2fs_location0, _vs2fs_location1, _vs2fs_location2, _vs2fs_location3);
    bool front = gl_FrontFacing;
    Texels t = Texels(vec4(0.0), vec4(0.0), vec4(0.0), vec4(0.0), vec4(0.0), vec4(0.0), vec4(0.0));
    vec3 _e3 = dFdx(in_.position);
    vec3 _e5 = dFdy(in_.position);
    vec2 _e7 = dFdx(in_.uv);
    vec2 _e9 = dFdy(in_.uv);
    Derivatives d_5 = Derivatives(_e3, _e5, _e7, _e9);
    uint maps_1 = _group_1_binding_0_fs.flags.x;
    vec4 one = vec4(1.0);
    t = Texels(one, one, one, one, one, one, one);
    if (((maps_1 & BASE_MAP) != 0u)) {
        vec4 _e27 = texture(_group_1_binding_2_fs, vec2(in_.uv));
        t.base = _e27;
    }
    if (((maps_1 & NORMAL_MAP) != 0u)) {
        vec4 _e36 = texture(_group_1_binding_3_fs, vec2(in_.uv));
        t.normal = _e36;
    }
    if (((maps_1 & OCCLUSION_MAP) != 0u)) {
        vec4 _e45 = texture(_group_1_binding_4_fs, vec2(in_.uv));
        t.occlusion = _e45;
    }
    if (((maps_1 & EMISSIVE_MAP) != 0u)) {
        vec4 _e54 = texture(_group_1_binding_5_fs, vec2(in_.uv));
        t.emissive = _e54;
    }
    if (((maps_1 & SPECULAR_MAP) != 0u)) {
        vec4 _e63 = texture(_group_1_binding_6_fs, vec2(in_.uv));
        t.specular = _e63;
    }
    if (((maps_1 & METAL_ROUGH_MAP) != 0u)) {
        vec4 _e72 = texture(_group_1_binding_7_fs, vec2(in_.uv));
        t.metal_rough = _e72;
    }
    if (((maps_1 & OPACITY_MAP) != 0u)) {
        vec4 _e81 = texture(_group_1_binding_8_fs, vec2(in_.uv));
        t.opacity = _e81;
    }
    Texels _e83 = t;
    float _e84 = opacity(in_.color, _e83);
    float _e88 = _group_1_binding_0_fs.surface.z;
    if ((_e84 < _e88)) {
        discard;
    }
    Texels _e93 = t;
    vec4 _e94 = surface_color(in_.color, in_.position, in_.normal, front, _e93, d_5);
    _fs2p_location0 = _e94;
    return;
}

`,
    },
    vs_billboard: {
        blocks: { View_block_0Vertex: [0, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Vertex { View _group_0_binding_0_vs; };

layout(location = 0) in vec3 _p2vs_location0;
layout(location = 1) in vec3 _p2vs_location1;
layout(location = 2) in vec2 _p2vs_location2;
layout(location = 3) in vec4 _p2vs_location3;
layout(location = 4) in vec4 _p2vs_location4;
layout(location = 5) in vec4 _p2vs_location5;
layout(location = 6) in vec4 _p2vs_location6;
layout(location = 7) in vec4 _p2vs_location7;
smooth out vec3 _vs2fs_location0;
smooth out vec3 _vs2fs_location1;
smooth out vec2 _vs2fs_location2;
smooth out vec4 _vs2fs_location3;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_vs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

void main() {
    Vertex v_2 = Vertex(_p2vs_location0, _p2vs_location1, _p2vs_location2, _p2vs_location3, _p2vs_location4, _p2vs_location5, _p2vs_location6, _p2vs_location7);
    Varying out_2 = Varying(vec4(0.0), vec3(0.0), vec3(0.0), vec2(0.0), vec4(0.0));
    vec2 size = (vec2(length(v_2.row_x.xyz), length(v_2.row_y.xyz)) * v_2.position.xy);
    vec4 _e22 = _group_0_binding_0_vs.right;
    vec4 _e29 = _group_0_binding_0_vs.up;
    out_2.position = ((vec3(v_2.row_x.w, v_2.row_y.w, v_2.row_z.w) + (_e22.xyz * size.x)) + (_e29.xyz * size.y));
    vec4 _e37 = _group_0_binding_0_vs.right;
    vec4 _e41 = _group_0_binding_0_vs.up;
    out_2.normal = cross(_e37.xyz, _e41.xyz);
    mat4x4 _e47 = _group_0_binding_0_vs.projection;
    vec3 _e49 = out_2.position;
    out_2.clip = (_e47 * vec4(_e49, 1.0));
    out_2.uv = v_2.uv;
    vec4 _e56 = vertex_color(v_2);
    out_2.color = _e56;
    Varying _e57 = out_2;
    gl_Position = _e57.clip;
    _vs2fs_location0 = _e57.position;
    _vs2fs_location1 = _e57.normal;
    _vs2fs_location2 = _e57.uv;
    _vs2fs_location3 = _e57.color;
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
    vs_copy: {
        blocks: {},
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

smooth out vec2 _vs2fs_location0;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

void main() {
    uint i = uint(gl_VertexID);
    vec2 p_1 = vec2(((float((i & 1u)) * 4.0) - 1.0), ((float((i >> 1u)) * 4.0) - 1.0));
    Copy _tmp_return = Copy(vec4(p_1, 0.5, 1.0), ((p_1 * 0.5) + vec2(0.5)));
    gl_Position = _tmp_return.clip;
    _vs2fs_location0 = _tmp_return.uv;
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
    vs_line: {
        blocks: { Material_block_1Vertex: [1, 0], View_block_0Vertex: [0, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Vertex { View _group_0_binding_0_vs; };

layout(std140) uniform Material_block_1Vertex { Material _group_1_binding_0_vs; };

layout(location = 0) in vec3 _p2vs_location0;
layout(location = 1) in vec3 _p2vs_location1;
layout(location = 2) in vec2 _p2vs_location2;
layout(location = 3) in vec4 _p2vs_location3;
layout(location = 4) in vec4 _p2vs_location4;
layout(location = 5) in vec4 _p2vs_location5;
layout(location = 6) in vec4 _p2vs_location6;
layout(location = 7) in vec4 _p2vs_location7;
smooth out vec3 _vs2fs_location0;
smooth out vec3 _vs2fs_location1;
smooth out vec2 _vs2fs_location2;
smooth out vec4 _vs2fs_location3;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_vs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec4 specular_glossiness(vec4 diffuse_1, vec3 specular_1) {
    float largest_1 = max(max(specular_1.x, specular_1.y), specular_1.z);
    float _e8 = metallic_from_specular(diffuse_1.xyz, specular_1, largest_1);
    vec4 _e22 = _group_1_binding_0_vs.diffuse;
    vec3 d_4 = ((diffuse_1.xyz * (((1.0 - largest_1) / 0.96) / max((1.0 - _e8), 1e-6))) * _e22.xyz);
    vec4 _e34 = _group_1_binding_0_vs.specular;
    vec3 s_6 = (specular_1 - (((0.04 * (1.0 - _e8)) / max(_e8, 1e-6)) * _e34.xyz));
    return vec4(mix(d_4, s_6, (_e8 * _e8)), _e8);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

float opacity(vec4 color_2, Texels t_1) {
    float _e9 = _group_1_binding_0_vs.base.w;
    return (((color_2.w * t_1.base.w) * _e9) * t_1.opacity.x);
}

void main() {
    Vertex v_1 = Vertex(_p2vs_location0, _p2vs_location1, _p2vs_location2, _p2vs_location3, _p2vs_location4, _p2vs_location5, _p2vs_location6, _p2vs_location7);
    Varying out_1 = Varying(vec4(0.0), vec3(0.0), vec3(0.0), vec2(0.0), vec4(0.0));
    vec3 _e4 = world(v_1, v_1.position);
    out_1.position = _e4;
    out_1.normal = vec3(0.0, 0.0, 1.0);
    mat4x4 _e12 = _group_0_binding_0_vs.projection;
    vec3 _e14 = out_1.position;
    vec4 p_1 = (_e12 * vec4(_e14, 1.0));
    mat4x4 _e20 = _group_0_binding_0_vs.projection;
    vec3 _e22 = world(v_1, v_1.normal);
    vec4 q_2 = (_e20 * vec4(_e22, 1.0));
    vec4 _e26 = clip_near(p_1, q_2);
    vec4 _e27 = clip_near(q_2, p_1);
    float _e31 = _group_0_binding_0_vs.right.w;
    float _e35 = _group_0_binding_0_vs.up.w;
    vec2 half_size = (0.5 * vec2(_e31, _e35));
    vec2 d_5 = (((_e27.xy / vec2(_e27.w)) - (_e26.xy / vec2(_e26.w))) * half_size);
    float n_1 = length(d_5);
    vec2 along = ((n_1 > 1e-6) ? (d_5 / vec2(n_1)) : vec2(1.0, 0.0));
    float _e69 = _group_1_binding_0_vs.surface.w;
    vec2 offset = ((vec2(-(along.y), along.x) * ((0.5 * v_1.uv.x) * _e69)) / half_size);
    float _e82 = _group_1_binding_0_vs.scale.w;
    out_1.clip = vec4((_e26.xy + (offset * _e26.w)), (_e26.z * (1.0 + _e82)), _e26.w);
    out_1.uv = vec2(0.0);
    vec4 _e92 = vertex_color(v_1);
    out_1.color = _e92;
    Varying _e93 = out_1;
    gl_Position = _e93.clip;
    _vs2fs_location0 = _e93.position;
    _vs2fs_location1 = _e93.normal;
    _vs2fs_location2 = _e93.uv;
    _vs2fs_location3 = _e93.color;
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
    vs_mesh: {
        blocks: { Material_block_1Vertex: [1, 0], View_block_0Vertex: [0, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Vertex { View _group_0_binding_0_vs; };

layout(std140) uniform Material_block_1Vertex { Material _group_1_binding_0_vs; };

layout(location = 0) in vec3 _p2vs_location0;
layout(location = 1) in vec3 _p2vs_location1;
layout(location = 2) in vec2 _p2vs_location2;
layout(location = 3) in vec4 _p2vs_location3;
layout(location = 4) in vec4 _p2vs_location4;
layout(location = 5) in vec4 _p2vs_location5;
layout(location = 6) in vec4 _p2vs_location6;
layout(location = 7) in vec4 _p2vs_location7;
smooth out vec3 _vs2fs_location0;
smooth out vec3 _vs2fs_location1;
smooth out vec2 _vs2fs_location2;
smooth out vec4 _vs2fs_location3;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_vs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec4 specular_glossiness(vec4 diffuse_1, vec3 specular_1) {
    float largest_1 = max(max(specular_1.x, specular_1.y), specular_1.z);
    float _e8 = metallic_from_specular(diffuse_1.xyz, specular_1, largest_1);
    vec4 _e22 = _group_1_binding_0_vs.diffuse;
    vec3 d_4 = ((diffuse_1.xyz * (((1.0 - largest_1) / 0.96) / max((1.0 - _e8), 1e-6))) * _e22.xyz);
    vec4 _e34 = _group_1_binding_0_vs.specular;
    vec3 s_6 = (specular_1 - (((0.04 * (1.0 - _e8)) / max(_e8, 1e-6)) * _e34.xyz));
    return vec4(mix(d_4, s_6, (_e8 * _e8)), _e8);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

float opacity(vec4 color_2, Texels t_1) {
    float _e9 = _group_1_binding_0_vs.base.w;
    return (((color_2.w * t_1.base.w) * _e9) * t_1.opacity.x);
}

void main() {
    Vertex v = Vertex(_p2vs_location0, _p2vs_location1, _p2vs_location2, _p2vs_location3, _p2vs_location4, _p2vs_location5, _p2vs_location6, _p2vs_location7);
    Varying out_ = Varying(vec4(0.0), vec3(0.0), vec3(0.0), vec2(0.0), vec4(0.0));
    vec3 _e4 = world(v, v.position);
    out_.position = _e4;
    mat4x4 _e8 = _group_0_binding_0_vs.projection;
    vec3 _e10 = out_.position;
    out_.clip = (_e8 * vec4(_e10, 1.0));
    vec3 a_1 = vec3(v.row_x.x, v.row_y.x, v.row_z.x);
    vec3 b_3 = vec3(v.row_x.y, v.row_y.y, v.row_z.y);
    vec3 c_2 = vec3(v.row_x.z, v.row_y.z, v.row_z.z);
    out_.normal = (((cross(b_3, c_2) * v.normal.x) + (cross(c_2, a_1) * v.normal.y)) + (cross(a_1, b_3) * v.normal.z));
    vec4 _e54 = _group_1_binding_0_vs.scale;
    out_.uv = (v.uv * _e54.xy);
    vec4 _e58 = vertex_color(v);
    out_.color = _e58;
    Varying _e59 = out_;
    gl_Position = _e59.clip;
    _vs2fs_location0 = _e59.position;
    _vs2fs_location1 = _e59.normal;
    _vs2fs_location2 = _e59.uv;
    _vs2fs_location3 = _e59.color;
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
    vs_shadow: {
        blocks: { View_block_0Vertex: [0, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Vertex { View _group_0_binding_0_vs; };

layout(location = 0) in vec3 _p2vs_location0;
layout(location = 1) in vec3 _p2vs_location1;
layout(location = 2) in vec2 _p2vs_location2;
layout(location = 3) in vec4 _p2vs_location3;
layout(location = 4) in vec4 _p2vs_location4;
layout(location = 5) in vec4 _p2vs_location5;
layout(location = 6) in vec4 _p2vs_location6;
layout(location = 7) in vec4 _p2vs_location7;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_vs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

void main() {
    Vertex v_4 = Vertex(_p2vs_location0, _p2vs_location1, _p2vs_location2, _p2vs_location3, _p2vs_location4, _p2vs_location5, _p2vs_location6, _p2vs_location7);
    mat4x4 _e3 = _group_0_binding_0_vs.projection;
    vec3 _e5 = world(v_4, v_4.position);
    gl_Position = (_e3 * vec4(_e5, 1.0));
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
    vs_sky: {
        blocks: { View_block_0Vertex: [0, 0] },
        samplers: {},
        source: `#version 300 es

precision highp float;
precision highp int;

struct View {
    mat4x4 projection;
    mat4x4 sky;
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 options;
    vec4 lights[256];
};
struct Material {
    vec4 base;
    vec4 emissive;
    vec4 diffuse;
    vec4 specular;
    vec4 ambient;
    vec4 surface;
    vec4 scale;
    uvec4 flags;
};
struct Vertex {
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
    vec4 row_x;
    vec4 row_y;
    vec4 row_z;
    vec4 tint;
};
struct Varying {
    vec4 clip;
    vec3 position;
    vec3 normal;
    vec2 uv;
    vec4 color;
};
struct Surface {
    vec3 n;
    vec3 v;
    vec3 p;
    vec3 ng;
    vec4 base;
    float metallic;
    float roughness;
    float occlusion;
    vec3 emissive;
    vec3 specular;
    float shininess;
    vec3 ambient;
};
struct Derivatives {
    vec3 q1_;
    vec3 q2_;
    vec2 st1_;
    vec2 st2_;
};
struct Texels {
    vec4 base;
    vec4 normal;
    vec4 occlusion;
    vec4 emissive;
    vec4 specular;
    vec4 metal_rough;
    vec4 opacity;
};
struct Copy {
    vec4 clip;
    vec2 uv;
};
const uint BASE_MAP = 1u;
const uint NORMAL_MAP = 2u;
const uint OCCLUSION_MAP = 4u;
const uint EMISSIVE_MAP = 8u;
const uint SPECULAR_MAP = 16u;
const uint METAL_ROUGH_MAP = 32u;
const uint OPACITY_MAP = 64u;
const uint PHYSICAL = 0u;
const uint SPECULAR_GLOSSINESS = 1u;
const uint PHONG = 2u;
const uint UNLIT = 3u;

layout(std140) uniform View_block_0Vertex { View _group_0_binding_0_vs; };

layout(location = 0) in vec3 _p2vs_location0;
layout(location = 1) in vec3 _p2vs_location1;
layout(location = 2) in vec2 _p2vs_location2;
layout(location = 3) in vec4 _p2vs_location3;
layout(location = 4) in vec4 _p2vs_location4;
layout(location = 5) in vec4 _p2vs_location5;
layout(location = 6) in vec4 _p2vs_location6;
layout(location = 7) in vec4 _p2vs_location7;
smooth out vec3 _vs2fs_location0;
smooth out vec3 _vs2fs_location1;
smooth out vec2 _vs2fs_location2;
smooth out vec4 _vs2fs_location3;

vec3 srgb_to_linear(vec3 c) {
    return mix(pow(((c + vec3(0.055)) / vec3(1.055)), vec3(2.4)), (c / vec3(12.92)), lessThan(c, vec3(0.04045)));
}

vec4 vertex_color(Vertex v_5) {
    vec3 _e5 = srgb_to_linear(v_5.color.xyz);
    float _e9 = _group_0_binding_0_vs.options.x;
    vec3 rgb = ((_e9 > 0.0) ? _e5 : v_5.color.xyz);
    return (vec4(rgb, v_5.color.w) * v_5.tint);
}

vec3 world(Vertex v_6, vec3 p) {
    vec4 q = vec4(p, 1.0);
    return vec3(dot(v_6.row_x, q), dot(v_6.row_y, q), dot(v_6.row_z, q));
}

vec4 clip_near(vec4 a, vec4 b) {
    bool local = false;
    float da = (a.w - a.z);
    float db = (b.w - b.z);
    if ((da < 0.0)) {
        local = (db > 0.0);
    } else {
        local = false;
    }
    bool _e15 = local;
    if (_e15) {
        return mix(a, b, (da / (da - db)));
    }
    return a;
}

vec3 brdf(Surface s, vec3 l) {
    vec3 h = normalize((l + s.v));
    float n_l = clamp(dot(s.n, l), 0.001, 1.0);
    float n_v = clamp(abs(dot(s.n, s.v)), 0.001, 1.0);
    float n_h = clamp(dot(s.n, h), 0.0, 1.0);
    float v_h = clamp(dot(s.v, h), 0.0, 1.0);
    vec3 f0_ = mix(vec3(0.04), s.base.xyz, s.metallic);
    float f90_ = clamp((max(max(f0_.x, f0_.y), f0_.z) * 25.0), 0.0, 1.0);
    vec3 diffuse_2 = ((s.base.xyz * 0.96) * (1.0 - s.metallic));
    vec3 f = (f0_ + ((vec3(f90_) - (f90_ * f0_)) * exp2((((-5.55473 * v_h) - 6.98316) * v_h))));
    float alpha = (s.roughness * s.roughness);
    float r = (alpha * alpha);
    float g = (((4.0 * n_l) * n_v) / ((n_l + sqrt((r + (((1.0 - r) * n_l) * n_l)))) * (n_v + sqrt((r + (((1.0 - r) * n_v) * n_v))))));
    float q_1 = ((((n_h * r) - n_h) * n_h) + 1.0);
    float d_2 = (r / max(((3.1415927 * q_1) * q_1), 1e-30));
    float fd90_ = (0.5 + (((2.0 * s.roughness) * v_h) * v_h));
    float disney = (((1.0 + ((fd90_ - 1.0) * pow((1.0 - n_l), 5.0))) * (1.0 + ((fd90_ - 1.0) * pow((1.0 - n_v), 5.0)))) * 0.9);
    vec3 specular_2 = (((f * g) * d_2) / vec3(((4.0 * n_l) * n_v)));
    return ((n_l * ((((vec3(1.0) - f) * diffuse_2) * disney) + specular_2)) * s.occlusion);
}

vec3 phong(Surface s_1, vec3 l_1, vec3 light, float intensity, bool directional) {
    bool local_1 = false;
    bool local_2 = false;
    vec3 color = vec3(0.0);
    float cosine = max(dot(l_1, s_1.n), 0.0);
    if (!((cosine <= 0.0))) {
        if (directional) {
            local_2 = ((intensity * cosine) < 0.001);
        } else {
            local_2 = false;
        }
        bool _e20 = local_2;
        local_1 = _e20;
    } else {
        local_1 = true;
    }
    bool _e22 = local_1;
    if (_e22) {
        return vec3(0.0);
    }
    color = ((s_1.base.xyz * light) * cosine);
    if ((s_1.shininess > 0.0)) {
        float highlight = pow(max(dot(normalize((l_1 + s_1.v)), s_1.n), 0.0), s_1.shininess);
        vec3 _e42 = color;
        color = (_e42 + ((s_1.specular * highlight) * (directional ? cosine : 1.0)));
    }
    vec3 _e49 = color;
    return (_e49 * intensity);
}

float metallic_from_specular(vec3 diffuse, vec3 specular, float largest) {
    vec3 weights = vec3(0.299, 0.587, 0.114);
    float d_3 = sqrt(dot(weights, (diffuse * diffuse)));
    float s_5 = sqrt(dot(weights, (specular * specular)));
    if ((s_5 < 0.04)) {
        return 0.0;
    }
    float b_1 = ((((d_3 * (1.0 - largest)) / 0.96) + s_5) - 0.08);
    float c_1 = (0.04 - s_5);
    return clamp(((-(b_1) + sqrt(max(((b_1 * b_1) - ((4.0 * 0.04) * c_1)), 0.0))) / (2.0 * 0.04)), 0.0, 1.0);
}

vec3 map_normal(vec3 texel, vec3 n, Derivatives d) {
    vec3 t_3 = normalize(((d.q1_ * d.st2_.y) - (d.q2_ * d.st1_.y)));
    vec3 b_2 = -(normalize(cross(n, t_3)));
    vec3 m = ((texel * 2.0) - vec3(1.0));
    return normalize((((t_3 * m.x) + (b_2 * m.y)) + (n * m.z)));
}

void main() {
    Vertex v_3 = Vertex(_p2vs_location0, _p2vs_location1, _p2vs_location2, _p2vs_location3, _p2vs_location4, _p2vs_location5, _p2vs_location6, _p2vs_location7);
    Varying out_3 = Varying(vec4(0.0), vec3(0.0), vec3(0.0), vec2(0.0), vec4(0.0));
    vec4 p_1 = vec4(v_3.position, 0.0);
    out_3.position = vec3(dot(v_3.row_x, p_1), dot(v_3.row_y, p_1), dot(v_3.row_z, p_1));
    out_3.normal = v_3.normal;
    mat4x4 _e17 = _group_0_binding_0_vs.sky;
    vec3 _e19 = out_3.position;
    vec4 clip = (_e17 * vec4(_e19, 1.0));
    out_3.clip = vec4(clip.xy, 0.0, clip.w);
    out_3.uv = v_3.uv;
    out_3.color = v_3.color;
    Varying _e32 = out_3;
    gl_Position = _e32.clip;
    _vs2fs_location0 = _e32.position;
    _vs2fs_location1 = _e32.normal;
    _vs2fs_location2 = _e32.uv;
    _vs2fs_location3 = _e32.color;
    gl_Position.yz = vec2(-gl_Position.y, gl_Position.z * 2.0 - gl_Position.w);
    return;
}

`,
    },
};
