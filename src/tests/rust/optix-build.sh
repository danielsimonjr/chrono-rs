# Sourced by the optix-*.sh generators. Extracts the host functions that the scenes use and compiles the shader files.
# Usage: optix_build PROGRAM.cpp BINARY SHADER.cu... with tmp, build, root, compiler and eigen set.
host_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/optix-host
host_flags=()
optix_build() {
    local source=$1 binary=$2 sensor=$root/src/chrono_sensor file; shift 2
    { sed -n '/^void ChOptixGeometry::GetT3x4FromSRT(/,/^}/p' "$sensor/optix/ChOptixGeometry.cpp" | sed 's/ChOptixGeometry:://; s/^void/inline void/'
      sed -n '/^LensParams ChCameraSensor::CalcInvRadialModel(/,/^}/p' "$sensor/sensors/ChCameraSensor.cpp" | sed 's/ChCameraSensor:://; s/^LensParams/inline LensParams/'
    } > "$tmp/transform.inc"
    sed -n '/m_end_time = m_end_time >/p' "$sensor/optix/ChOptixGeometry.cpp" > "$tmp/interval.inc"
    grep -q GetT3x4FromSRT "$tmp/transform.inc" && grep -q CalcInvRadialModel "$tmp/transform.inc" && test -s "$tmp/interval.inc"
    # nvcc evaluates the arguments of a call from left to right. host_draw gives this order with every compiler.
    mkdir -p "$tmp/chrono_sensor/optix/shaders"
    for file in "$sensor"/optix/shaders/*; do
        sed 's/curand_uniform(\(&[a-z_>-]*\)), curand_uniform(\1)/host_draw(\1, 0), host_draw(\1, 1)/' "$file" > "$tmp/chrono_sensor/optix/shaders/${file##*/}"
    done
    local flags=("${host_flags[@]}" -std=c++17 -O1 -fno-strict-aliasing -ffp-contract=off -Wno-attributes -I"$tmp" -I"$host_dir" -I"$root/src" -I"$build" -I"$eigen") objects=()
    for file in "$@"; do
        "$compiler" "${flags[@]}" -x c++ -c "$tmp/chrono_sensor/optix/shaders/$file" -o "$tmp/${file%.cu}.o"
        objects+=("$tmp/${file%.cu}.o")
    done
    "$compiler" "${flags[@]}" "$source" "${objects[@]}" -L"$build/lib" -L"$build/bin" -lChrono_core -o "$binary"
}
