#!/usr/bin/env bash
# bash vsg-offscreen.sh BUILD OUT
# Requires VSG_SOURCE and VSG_BUILD (VulkanSceneGraph, tested at 1.1.10 with
# VSG_SUPPORTS_Windowing=0 and VSG_SUPPORTS_ShaderCompiler=0), Vulkan SDK,
# glslangValidator and a graphics queue. Can use Mesa lavapipe via VK_ICD_FILENAMES.
# Outputs use packed little-endian RGBA8 for every pixel (32 x 16).
# cpp.csv: frame, three visibility flags, pixels. wave.csv: time, visible, pixels.
# perspective.csv: frame, visibility flags, pixels, then 512 D32 depth samples.
# buffers.csv: frame, draw, corner, index, position, normal, UV, RGBA.
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?Output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
: "${VSG_SOURCE:?Set VSG_SOURCE}" "${VSG_BUILD:?Set VSG_BUILD}"
python3 - "$root/src/chrono_vsg" "$out" <<'PY'
# Use the upstream CPU-side bodies directly. Leave out GUI and PBR state
# construction, replacing those stages with a single unlit render pass.
import sys
from pathlib import Path
src, out = map(Path,sys.argv[1:])
def section(text,begin,end):
    start = text.index(begin)
    return text[start:text.index(end,start)]
h = (src/'utils/ChDataUtilsVSG.h').read_text()
cpp = (src/'utils/ChDataUtilsVSG.cpp').read_text()
with (out/'convert.inc').open('w') as f:
    print('#define CH_VSG_API\nnamespace vsg {',file=f)
    print(section(h,'class CH_VSG_API vec3CH :','/// Chrono color'),file=f)
    print(section(h,'class CH_VSG_API dmat4CH','}  // namespace'),file=f)
    print(section(cpp,'vec3CH::vec3CH','vec3CHLinear::vec3CHLinear'),file=f)
    print(section(cpp,'dmat4CH::dmat4CH','}  // namespace'),file=f)
    print('}\n#undef CH_VSG_API',file=f)
shapes = (src/'utils/ChShapeBuilderVSG.cpp').read_text()
for name,key in [('indexed','CreateTrimeshColAvgShape'),('soup','CreateTrimeshColShape')]:
    method = shapes[shapes.index('ShapeBuilder::'+key+'('):]
    (out/(name+'.inc')).write_text(section(method,'    const auto& vertices','    auto stategraph ='))
demo = (src.parent/'demos/vsg/demo_VSG_wave.cpp').read_text()
(out/'wave.inc').write_text(section(demo,'std::shared_ptr<ChTriangleMeshConnected> CreateMesh','\n}')+'\n}\n')
(out/'modulate.inc').write_text(section(demo,'double modulation = ','\n        }')+'\n        }\n')
vis = (src/'ChVisualSystemVSG.cpp').read_text()
(out/'update.inc').write_text(section(vis,'    // Dynamic data transfer CPU->GPU for deformable meshes','    m_viewer->recordAndSubmit();'))
(out/'mask.inc').write_text(section(vis,'void ChVisualSystemVSG::SetBodyObjVisibility','void ChVisualSystemVSG::SetLinkObjVisibility'))
PY
cat > "$out/flat.vert" <<'GLSL'
#version 450
layout(push_constant) uniform Transform { mat4 model; };
layout(location=0) in vec3 position;
layout(location=1) in vec4 color;
layout(location=0) out vec4 rgba;
void main() { gl_Position = model*vec4(position,1); rgba = color; }
GLSL
cat > "$out/flat.frag" <<'GLSL'
#version 450
layout(location=0) in vec4 rgba;
layout(location=0) out vec4 result;
void main() { result = rgba; }
GLSL
for stage in vert frag; do
    glslangValidator -V "$out/flat.$stage" -o "$out/$stage.spv"
done
# Vulkan headers: a custom VULKAN_INCLUDE is added as a system include. The default system location
# /usr/include must not be passed with -isystem: that puts it ahead of the C++ library directories, so
# libstdc++'s #include_next <stdlib.h> from <cstdlib> fails with "stdlib.h: No such file or directory".
vulkan_include=()
case "${VULKAN_INCLUDE:-}" in
    "" | /usr/include | /usr/include/ | /usr/local/include | /usr/local/include/) ;;
    *) vulkan_include=(-isystem "$VULKAN_INCLUDE") ;;
esac
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" -I"$out" \
    -I"$VSG_SOURCE/include" -I"$VSG_BUILD/include" "${vulkan_include[@]}" \
    "$(dirname "$0")/vsg-offscreen.cpp" -L"$build/lib" -L"$VSG_BUILD/lib" \
    -Wl,-rpath,"$build/lib:$VSG_BUILD/lib" -lChrono_core -lvsg "${VULKAN_LIBRARY:--lvulkan}" -o "$out/probe"
(cd "$out" && ./probe)
