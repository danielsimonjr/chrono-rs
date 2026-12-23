#!/usr/bin/env bash
# Host reference for the text files of Chrono::DEM. No CUDA compiler or
# device required: the generator extracts WriteMesh, WriteMeshes,
# WriteHstHistory, ReadHstHistory and quarryHistoryFormat from
# ChSystemDem.cpp, WriteContactInfoFile from ChSystemDem_impl.cpp,
# ApplyFrameTransform and generate_rot_matrix from ChSystemDemMesh_impl.cpp,
# ShowJSONUsage from ChDemJsonParser.h, and Dot and Length from
# ChDemGpuMathUtils.cuh, and compiles them with g++ on plain structures that hold the same members
# (float stays float).
# Run: dem-files.sh BUILD OUT   (BUILD is unused)
# Output: dem-files.txt, sections that start with "== NAME". The scene and
# the contact values are the literals of rust/tests/dem_files.rs.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-files.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
dem=$root/src/chrono_dem
body() { sed -n "/^$1/,/^}/p" "$2"; }
{
    for f in 'Dot(const float3& v1, const float3& v2)' 'Length(const float3& v)'; do
        body "inline __device__ float $f" "$dem/gpu/ChDemGpuMathUtils.cuh" | sed 's/__device__//'
    done
    body 'inline unsigned int quarryHistoryFormat(' "$dem/physics/ChSystemDem.cpp"
    body 'void ChSystemDem::ReadHstHistory(' "$dem/physics/ChSystemDem.cpp"
    body 'void ChSystemDem::WriteHstHistory(' "$dem/physics/ChSystemDem.cpp"
    body 'void ChSystemDemMesh::WriteMesh(' "$dem/physics/ChSystemDem.cpp"
    body 'void ChSystemDemMesh::WriteMeshes(' "$dem/physics/ChSystemDem.cpp"
    body 'void ChSystemDem_impl::WriteContactInfoFile(' "$dem/physics/ChSystemDem_impl.cpp"
    body 'void ChSystemDemMesh_impl::ApplyFrameTransform(' "$dem/physics/ChSystemDemMesh_impl.cpp"
    echo 'template <typename T>'
    body 'void ChSystemDemMesh_impl::generate_rot_matrix(' "$dem/physics/ChSystemDemMesh_impl.cpp"
    body 'void ShowJSONUsage(' "$dem/utils/ChDemJsonParser.h"
} > "$tmp/files.inc"
test "$(grep -c '^}' "$tmp/files.inc")" -eq 11
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono_dem/ChDemDefines.h"
using namespace chrono::dem;
#define CHDEM_ERROR(...) { std::fprintf(stderr, __VA_ARGS__); std::exit(1); }
template <class T> struct V3 { T a, b, c; T x() const { return a; } T y() const { return b; } T z() const { return c; } };
struct MeshData {
    std::vector<V3<double>> v; std::vector<V3<int>> f;
    const std::vector<V3<double>>& GetCoordsVertices() const { return v; }
    const std::vector<V3<int>>& GetIndicesVertices() const { return f; }
};
struct Params {
    CHDEM_FRICTION_MODE friction_mode = CHDEM_FRICTION_MODE::MULTI_STEP;
    CHDEM_ROLLING_MODE rolling_mode = CHDEM_ROLLING_MODE::NO_RESISTANCE;
    bool recording_contactInfo = true;
};
struct ChSystemDem_impl {
    Params params; Params* gran_params = &params;
    unsigned int nSpheres = 0;
    double FORCE_SU2UU = 1, LENGTH_SU2UU = 1;
    CHDEM_OUTPUT_MODE file_write_mode = CHDEM_OUTPUT_MODE::CSV;
    std::vector<unsigned int> contact_partners_map, user_partner_map;
    std::vector<float3> contact_history_map, user_friction_history;
    std::vector<float3> normal_contact_force, tangential_friction_force, rolling_friction_torque;
    bool defragment_on_start = true;
    void WriteContactInfoFile(const std::string& outfilename) const;
};
struct Frame { float rot_mat[9]; float pos[3]; };
struct TriParams { Frame fam_frame_broad[4]; };
struct ChSystemDemMesh_impl : ChSystemDem_impl {
    TriParams tri; TriParams* tri_params = &tri;
    static void ApplyFrameTransform(float3& p, float* pos, float* rot_mat);
    template <typename T> void generate_rot_matrix(const double* ep, T* rot_mat);
};
struct ChSystemDem {
    ChSystemDem_impl* m_sys = nullptr;
    void ReadHstHistory(std::ifstream& ifile, unsigned int totItem);
    void WriteHstHistory(std::ofstream& histFile) const;
};
struct ChSystemDemMesh : ChSystemDem {
    std::vector<std::shared_ptr<MeshData>> m_meshes;
    void WriteMesh(const std::string& outfilename, unsigned int i) const;
    void WriteMeshes(const std::string& outfilename) const;
};
#include "files.inc"

static std::string dir;
static void show(const char* name, const std::string& file) {
    std::ifstream in(file);
    std::cout << "== " << name << "\n" << in.rdbuf();
}
int main(int, char** argv) {
    dir = argv[1];
    std::cout << "== usage\n";
    ShowJSONUsage();

    ChSystemDemMesh_impl impl;
    ChSystemDemMesh sys;
    sys.m_sys = &impl;
    auto a = std::make_shared<MeshData>();
    a->v = {{-1.5, -1, 0}, {1.25, -1, 1. / 3}, {0, 2.000001, 1e-7}, {123456.75, 1, 2}};
    a->f = {{0, 1, 2}, {1, 3, 2}};
    auto b = std::make_shared<MeshData>();
    b->v = {{0, 0, 0}, {0.1, 0, 0}, {0, 0.2, 0}};
    b->f = {{2, 0, 1}};
    // The third mesh shows whether the vertex offsets add up.
    sys.m_meshes = {a, b, b};
    const double unit[4] = {1, 0, 0, 0}, turn[4] = {0.5, 0.1, -0.7, 0.5};
    const double pos[3] = {0.1, -2.7, 3.3};
    impl.generate_rot_matrix<float>(unit, impl.tri.fam_frame_broad[0].rot_mat);
    impl.generate_rot_matrix<float>(turn, impl.tri.fam_frame_broad[1].rot_mat);
    impl.generate_rot_matrix<float>(unit, impl.tri.fam_frame_broad[2].rot_mat);
    for (int k = 0; k < 3; k++) {
        impl.tri.fam_frame_broad[0].pos[k] = 0;
        impl.tri.fam_frame_broad[2].pos[k] = 1;
        impl.tri.fam_frame_broad[1].pos[k] = (float)pos[k];
    }
    // The suffix rule: a name without .vtk gets it.
    sys.WriteMesh(dir + "/mesh0", 0);
    show("mesh 0", dir + "/mesh0.vtk");
    sys.WriteMesh(dir + "/mesh1.vtk", 1);
    show("mesh 1", dir + "/mesh1.vtk");
    sys.WriteMeshes(dir + "/meshes.VTK");
    show("meshes", dir + "/meshes.VTK");

    // Four grains; slots in ascending order of the partner. Grain 2 touches
    // boundary 4 (label 4 + 4 + 1).
    impl.nSpheres = 4;
    const size_t slots = 4 * MAX_SPHERES_TOUCHED_BY_SPHERE;
    impl.contact_partners_map.assign(slots, NULL_CHDEM_ID);
    for (auto* v : {&impl.contact_history_map, &impl.normal_contact_force, &impl.tangential_friction_force, &impl.rolling_friction_torque})
        v->assign(slots, float3{0, 0, 0});
    auto put = [&](unsigned i, unsigned slot, unsigned partner, float s) {
        const size_t k = i * MAX_SPHERES_TOUCHED_BY_SPHERE + slot;
        impl.contact_partners_map[k] = partner;
        impl.normal_contact_force[k] = {s * 1.5f, s * -2.25f, s * 1234567.f};
        impl.tangential_friction_force[k] = {s * 0.1f, s * 1e-9f, s * 3.f};
        impl.rolling_friction_torque[k] = {s * 0.01f, 0, s * -7.f};
        impl.contact_history_map[k] = {s * 1e-3f, s * 0.333333f, s * -2e-8f};
    };
    put(0, 0, 1, 1);
    put(0, 1, 3, 0.7f);
    put(1, 0, 0, -1);
    put(1, 1, 2, 3);
    put(2, 0, 1, -3);
    put(2, 1, 9, 0.5f);
    put(3, 0, 0, -0.7f);
    impl.WriteContactInfoFile(dir + "/info");
    show("info", dir + "/info");
    impl.params.rolling_mode = CHDEM_ROLLING_MODE::SCHWARTZ;
    impl.WriteContactInfoFile(dir + "/rolling");
    show("info rolling", dir + "/rolling");
    {
        std::ofstream f(dir + "/history");
        sys.WriteHstHistory(f);
    }
    show("history multi", dir + "/history");
    // Read it back and write it again: the maps that the reader fills.
    {
        std::ifstream in(dir + "/history");
        sys.ReadHstHistory(in, UINT_MAX);
        impl.contact_partners_map = impl.user_partner_map;
        impl.contact_history_map = impl.user_friction_history;
        std::ofstream f(dir + "/again");
        sys.WriteHstHistory(f);
    }
    show("history again", dir + "/again");
    impl.params.friction_mode = CHDEM_FRICTION_MODE::SINGLE_STEP;
    {
        std::ofstream f(dir + "/single");
        sys.WriteHstHistory(f);
    }
    show("history single", dir + "/single");
}
CPP
g++ -std=c++17 -O0 -ffp-contract=off -I"$root/src" -I"$tmp" -o "$tmp/reference" "$tmp/reference.cpp"
"$tmp/reference" "$tmp" > "$out/dem-files.txt"
