#!/usr/bin/env bash
# Host reference for the simulation units and the subdomain partition of
# ChSystemDem_impl. No CUDA compiler or device required: the generator extracts
# get_max_K, switchToSimUnits, combineMaterialSurface, partitionBD,
# copyConstSphereDataToDevice, SetParticlePosition and GetParticlePosition
# from ChSystemDem_impl.cpp, the mesh get_max_K from ChSystemDemMesh_impl.cpp,
# SDIDTriplet from ChDemHelpers.cuh, the query kernels from ChDemSMC.cuh,
# materialPropertyCombine from ChDemUtilities.h and CH_PI and CH_4_3 from
# ChConstants.h, and compiles them with g++.
# Run: dem-units.sh BUILD OUT   (BUILD is unused; the code needs no library)
# Rows with kind 0: the inputs of a case, then every derived quantity.
# Rows with kind 1: case, user position, owner subdomain, local SU position,
# the user position that GetParticlePosition returns, and the X and Z values
# of the query kernels elementalXAboveValue and elementalZLocalToGlobal.
# Rows with kind 2: case, threshold, GetNumParticleAboveZ and
# GetNumParticleAboveX over the points of the case, then GetMaxParticleZ and
# GetMaxParticleZ(false), as the kernels of ChDemSMC.cuh compute them.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-units.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
impl=$root/src/chrono_dem/physics/ChSystemDem_impl.cpp
mesh=$root/src/chrono_dem/physics/ChSystemDemMesh_impl.cpp
helpers=$root/src/chrono_dem/gpu/ChDemHelpers.cuh
grab() { sed -n "/^$1/,/^}/p" "$2"; }
{
    grab 'inline __host__ __device__ int3 SDIDTriplet' "$helpers" | sed 's/inline __host__ __device__//'
    for f in 'double ChSystemDem_impl::get_max_K' 'void ChSystemDem_impl::combineMaterialSurface' \
        'void ChSystemDem_impl::switchToSimUnits' 'void ChSystemDem_impl::partitionBD' \
        'void ChSystemDem_impl::copyConstSphereDataToDevice' 'void ChSystemDem_impl::SetParticlePosition' \
        'float3 ChSystemDem_impl::GetParticlePosition'; do
        grab "$f" "$impl"
    done
    grab 'double ChSystemDemMesh_impl::get_max_K' "$mesh" | sed 's/ChSystemDemMesh_impl::get_max_K/ChSystemDem_impl::mesh_max_K/'
} > "$tmp/body.inc"
test "$(grep -c '^}' "$tmp/body.inc")" -eq 9
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>
#include "constants.inc"
struct int3 { int x, y, z; };
struct float3 { float x, y, z; };
struct double3 { double x, y, z; };
float3 make_float3(float x, float y, float z) { return {x, y, z}; }
#define AVERAGE_SPHERES_PER_SD_X_DIR 3.5
#define AVERAGE_SPHERES_PER_SD_Y_DIR 3.5
#define AVERAGE_SPHERES_PER_SD_Z_DIR 3.5
#define INFO_PRINTF(...)
#define TRACK_VECTOR_RESIZE(...)
struct int64_t3 { int64_t x, y, z; };
int64_t3 make_longlong3(int64_t x, int64_t y, int64_t z) { return {x, y, z}; }
#include "combine.inc"
struct GranParams {
    float Gamma_n_s2s_SU, Gamma_n_s2w_SU, Gamma_t_s2s_SU, Gamma_t_s2w_SU;
    float K_n_s2s_SU, K_n_s2w_SU, K_t_s2s_SU, K_t_s2w_SU;
    float rolling_coeff_s2s_SU, rolling_coeff_s2w_SU;
    bool use_mat_based;
    float E_eff_s2s_SU, E_eff_s2w_SU, G_eff_s2s_SU, G_eff_s2w_SU, COR_s2s_SU, COR_s2w_SU;
    unsigned int sphereRadius_SU;
    float sphereInertia_by_r;
    unsigned int SD_size_X_SU, SD_size_Y_SU, SD_size_Z_SU;
    unsigned int nSDs, nSDs_X, nSDs_Y, nSDs_Z;
    int64_t max_x_pos, max_y_pos, max_z_pos;
    float gravAcc_X_SU, gravAcc_Y_SU, gravAcc_Z_SU;
    int64_t BD_frame_X, BD_frame_Y, BD_frame_Z;
    float cohesionAcc_s2s, adhesionAcc_s2w;
    double LENGTH_UNIT, TIME_UNIT, MASS_UNIT;
    float stepSize_SU;
    constexpr static float sphere_mass_SU = 1.f;
};
typedef const GranParams* GranParamsPtr;
struct SphereData { int sphere_local_pos_X[1], sphere_local_pos_Y[1], sphere_local_pos_Z[1]; unsigned int sphere_owner_SDs[1]; };
#include "triplet.inc"
typedef const SphereData* GranSphereDataPtr;
// One thread of a one-element launch.
struct { unsigned int x = 0; } threadIdx, blockIdx, blockDim;
#include "kernels.inc"
struct TriParams { bool use_mat_based; };
struct ChSystemDem_impl {
    GranParams params{};
    GranParams* gran_params = &params;
    SphereData data{};
    SphereData* sphere_data = &data;
    TriParams tri{};
    TriParams* tri_params = &tri;
    double LENGTH_SU2UU, TIME_SU2UU, MASS_SU2UU, FORCE_SU2UU, TORQUE_SU2UU, VEL_SU2UU;
    unsigned int psi_T, psi_L; float psi_R;
    bool use_min_length_unit;
    unsigned int nSDs;
    float X_accGrav, Y_accGrav, Z_accGrav;
    float stepSize_UU, stepSize_SU;
    double K_n_s2s_UU, K_n_s2w_UU, K_n_s2m_UU, Gamma_n_s2s_UU, Gamma_n_s2w_UU, K_t_s2s_UU, K_t_s2w_UU, Gamma_t_s2s_UU, Gamma_t_s2w_UU;
    double YoungsModulus_sphere_UU, YoungsModulus_wall_UU, YoungsModulus_mesh_UU, COR_sphere_UU, COR_wall_UU;
    double PoissonRatio_sphere_UU, PoissonRatio_wall_UU, PoissonRatio_mesh_UU;
    double rolling_coeff_s2s_UU, rolling_coeff_s2w_UU;
    float cohesion_over_gravity, adhesion_s2w_over_gravity;
    int64_t3 BD_rest_frame_SU;
    float sphere_radius_UU, sphere_density_UU, box_size_X, box_size_Y, box_size_Z, user_coord_O_X, user_coord_O_Y, user_coord_O_Z;
    bool mesh = false;
    std::vector<unsigned int> sphere_owner_SDs{0};
    std::vector<int> sphere_local_pos_X{0}, sphere_local_pos_Y{0}, sphere_local_pos_Z{0};
    void CreateWallBCs() {}
    void setBDWallsMotionFunction(int) {}
    int3 getSDTripletFromID(unsigned int id) const { return SDIDTriplet(id, gran_params); }
    double get_max_K() const;
    double mesh_max_K() const;
    // The mesh system overrides get_max_K.
    double max_K() const { return mesh ? mesh_max_K() : get_max_K(); }
    void combineMaterialSurface();
    void switchToSimUnits();
    void partitionBD();
    void copyConstSphereDataToDevice();
    void SetParticlePosition(int nSphere, double3 position);
    float3 GetParticlePosition(int nSphere) const;
};
static const int GranPosFunction_default = 0;
#include "body.inc"

static void put(double v) { std::printf(",%.17g", v); }

int main() {
    // radius, density, box, origin, gravity, step, psi T/L/R, min length, material law,
    // Kn s2s/s2w, Kt s2s/s2w, Gn s2s/s2w, Gt s2s/s2w, E/nu/COR sphere and wall,
    // cohesion, adhesion, rolling s2s/s2w, mesh, Kn s2m, E/nu mesh
    const double cases[][40] = {
        // Coefficient law, default psi, minimum length unit, odd counts made even.
        {0.5, 2500, 40, 30, 50, 0, 0, 0, 0, 0, -980, 2e-5, 32, 16, 1, 1, 0,
         1e7, 2e7, 2e6, 3e6, 2e4, 1e4, 50, 40, 0, 0, 0, 0, 0, 0, 0.5, 0.25, 0.1, 0.2, 0, 0, 0, 0},
        // Same scene without the minimum length unit: psi_R limits the length unit.
        {0.5, 2500, 40, 30, 50, 0, 0, 0, 0, 0, -980, 2e-5, 32, 16, 1, 0, 0,
         1e7, 2e7, 2e6, 3e6, 2e4, 1e4, 50, 40, 0, 0, 0, 0, 0, 0, 0.5, 0.25, 0.1, 0.2, 0, 0, 0, 0},
        // Hertz length unit below the radius limit, shifted origin, tilted gravity.
        {0.01, 2000, 1.2, 0.7, 3.3, 0.35, -1.25, 2.5, 3, -4, -9.81, 1e-6, 8, 4, 2, 0, 0,
         5e5, 7e5, 1e5, 2e5, 1e3, 2e3, 10, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        // Material law with different Poisson ratios (wall sigma uses the sphere ratio).
        {0.002, 2600, 0.1, 0.1, 0.2, -0.05, 0.05, 0.1, 0, 0, -9.81, 1e-7, 16, 16, 1, 0, 1,
         0, 0, 0, 0, 0, 0, 0, 0, 7e10, 2e11, 0.22, 0.3, 0.6, 0.8, 0.3, 0.1, 0.05, 0.1, 0, 0, 0, 0},
        // Material law with equal ratios and minimum length unit.
        {0.002, 2600, 0.1, 0.1, 0.2, 0, 0, 0, 0, 0, -9.81, 1e-7, 16, 16, 1, 1, 1,
         0, 0, 0, 0, 0, 0, 0, 0, 7e10, 2e11, 0.3, 0.3, 0.9, 0.6, 0, 0, 0, 0, 0, 0, 0, 0},
        // Mesh system, coefficient law: the mesh stiffness dominates.
        {0.1, 1500, 8, 8, 12, 0, 0, 2, 0, 0, -9.81, 1e-5, 32, 16, 1, 0, 0,
         1e5, 1e5, 2e4, 2e4, 100, 100, 10, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 9e5, 0, 0},
        // Mesh system, material law: the mesh is the softest surface.
        {0.1, 1500, 8, 8, 12, 0, 0, 2, 0, 0, -9.81, 1e-5, 32, 16, 0.5, 0, 1,
         0, 0, 0, 0, 0, 0, 0, 0, 1e8, 2e9, 0.25, 0.3, 0.5, 0.7, 0, 0, 0, 0, 1, 0, 5e7, 0.45},
        // Box an exact multiple of the subdomain length.
        {0.25, 1000, 7, 14, 21, 1, 2, 3, 0, -9.81, 0, 1e-4, 64, 32, 1, 0, 0,
         2e6, 2e6, 1e6, 1e6, 1e3, 1e3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    };
    // Points per case, relative to the box centre in multiples of the half box.
    const double points[][3] = {{0, 0, 0}, {-0.999, -0.999, -0.999}, {0.999, 0.999, 0.999}, {0.31, -0.62, 0.77}, {-0.5, 0.25, -0.125}};
    const int count = sizeof(points) / sizeof(points[0]);
    int index = 0;
    for (const auto& c : cases) {
        ChSystemDem_impl s;
        s.sphere_radius_UU = (float)c[0];
        s.sphere_density_UU = (float)c[1];
        s.box_size_X = (float)c[2]; s.box_size_Y = (float)c[3]; s.box_size_Z = (float)c[4];
        s.user_coord_O_X = (float)c[5]; s.user_coord_O_Y = (float)c[6]; s.user_coord_O_Z = (float)c[7];
        s.X_accGrav = (float)c[8]; s.Y_accGrav = (float)c[9]; s.Z_accGrav = (float)c[10];
        s.stepSize_UU = (float)c[11];
        s.psi_T = (unsigned int)c[12]; s.psi_L = (unsigned int)c[13]; s.psi_R = (float)c[14];
        s.use_min_length_unit = c[15] != 0;
        s.gran_params->use_mat_based = c[16] != 0;
        s.tri_params->use_mat_based = c[16] != 0;
        s.K_n_s2s_UU = c[17]; s.K_n_s2w_UU = c[18]; s.K_t_s2s_UU = c[19]; s.K_t_s2w_UU = c[20];
        s.Gamma_n_s2s_UU = c[21]; s.Gamma_n_s2w_UU = c[22]; s.Gamma_t_s2s_UU = c[23]; s.Gamma_t_s2w_UU = c[24];
        s.YoungsModulus_sphere_UU = c[25]; s.YoungsModulus_wall_UU = c[26];
        s.PoissonRatio_sphere_UU = c[27]; s.PoissonRatio_wall_UU = c[28];
        s.COR_sphere_UU = c[29]; s.COR_wall_UU = c[30];
        s.cohesion_over_gravity = (float)c[31]; s.adhesion_s2w_over_gravity = (float)c[32];
        s.rolling_coeff_s2s_UU = c[33]; s.rolling_coeff_s2w_UU = c[34];
        s.mesh = c[35] != 0; s.K_n_s2m_UU = c[36]; s.YoungsModulus_mesh_UU = c[37]; s.PoissonRatio_mesh_UU = c[38];
        s.switchToSimUnits();
        s.partitionBD();
        s.copyConstSphereDataToDevice();
        const GranParams& p = *s.gran_params;
        std::printf("0,%d", index);
        for (int k = 0; k < 39; k++) put(c[k]);
        for (double v : {s.MASS_SU2UU, s.TIME_SU2UU, s.LENGTH_SU2UU, s.VEL_SU2UU, s.FORCE_SU2UU, s.TORQUE_SU2UU}) put(v);
        for (double v : {(double)s.stepSize_SU, (double)p.sphereRadius_SU, (double)p.gravAcc_X_SU, (double)p.gravAcc_Y_SU,
                         (double)p.gravAcc_Z_SU, (double)p.cohesionAcc_s2s, (double)p.adhesionAcc_s2w,
                         (double)p.K_n_s2s_SU, (double)p.K_n_s2w_SU, (double)p.K_t_s2s_SU, (double)p.K_t_s2w_SU,
                         (double)p.Gamma_n_s2s_SU, (double)p.Gamma_n_s2w_SU, (double)p.Gamma_t_s2s_SU, (double)p.Gamma_t_s2w_SU,
                         (double)p.E_eff_s2s_SU, (double)p.E_eff_s2w_SU, (double)p.G_eff_s2s_SU, (double)p.G_eff_s2w_SU,
                         (double)p.COR_s2s_SU, (double)p.COR_s2w_SU, (double)p.rolling_coeff_s2s_SU, (double)p.rolling_coeff_s2w_SU,
                         (double)p.nSDs, (double)p.nSDs_X, (double)p.nSDs_Y, (double)p.nSDs_Z,
                         (double)p.SD_size_X_SU, (double)p.SD_size_Y_SU, (double)p.SD_size_Z_SU,
                         (double)p.BD_frame_X, (double)p.BD_frame_Y, (double)p.BD_frame_Z,
                         (double)p.max_x_pos, (double)p.max_y_pos, (double)p.max_z_pos, (double)p.sphereInertia_by_r})
            put(v);
        std::printf("\n");
        std::vector<float> xs, zs;
        std::vector<SphereData> states;
        for (const auto& f : points) {
            double3 x = {c[5] + f[0] * 0.5 * (float)c[2], c[6] + f[1] * 0.5 * (float)c[3], c[7] + f[2] * 0.5 * (float)c[4]};
            s.SetParticlePosition(0, x);
            s.sphere_owner_SDs[0] = s.sphere_data->sphere_owner_SDs[0];
            s.sphere_local_pos_X[0] = s.sphere_data->sphere_local_pos_X[0];
            s.sphere_local_pos_Y[0] = s.sphere_data->sphere_local_pos_Y[0];
            s.sphere_local_pos_Z[0] = s.sphere_data->sphere_local_pos_Z[0];
            float3 back = s.GetParticlePosition(0);
            float z;
            elementalZLocalToGlobal(&z, s.sphere_data, 1, s.gran_params);
            // The X kernel only compares, so bisect its threshold: the
            // smallest float value v with YorN = 0 for every larger v.
            unsigned int above;
            float low = -1e30f, high = 1e30f;
            for (int k = 0; k < 400 && std::nextafter(low, high) != high; k++) {
                float mid = 0.5f * low + 0.5f * high;
                elementalXAboveValue(&above, s.sphere_data, 1, s.gran_params, mid);
                (above ? low : high) = mid;
            }
            xs.push_back(low);
            zs.push_back(z);
            states.push_back(*s.sphere_data);
            std::printf("1,%d", index);
            for (double v : {x.x, x.y, x.z, (double)s.sphere_owner_SDs[0], (double)s.sphere_local_pos_X[0],
                             (double)s.sphere_local_pos_Y[0], (double)s.sphere_local_pos_Z[0], (double)back.x, (double)back.y,
                             (double)back.z, (double)low, (double)z})
                put(v);
            std::printf("\n");
        }
        // Thresholds at each point, just above it and between the extremes.
        std::vector<float> thresholds;
        for (int k = 0; k < count; k++) {
            thresholds.push_back(zs[k]);
            thresholds.push_back(std::nextafter(zs[k], 1e30f));
            thresholds.push_back(xs[k]);
        }
        float zmax = *std::max_element(zs.begin(), zs.end()), zmin = *std::min_element(zs.begin(), zs.end());
        for (float t : thresholds) {
            unsigned int nz = 0, nx = 0;
            for (auto& state : states) {
                unsigned int flag;
                elementalZAboveValue(&flag, &state, 1, s.gran_params, t);
                nz += flag;
                elementalXAboveValue(&flag, &state, 1, s.gran_params, t);
                nx += flag;
            }
            std::printf("2,%d", index);
            for (double v : {(double)t, (double)nz, (double)nx, (double)zmax, (double)zmin}) put(v);
            std::printf("\n");
        }
        index++;
    }
}
CPP
grep -E '^static constexpr double CH_(PI|4_3) = ' "$root/src/chrono/utils/ChConstants.h" > "$tmp/constants.inc"
test "$(wc -l < "$tmp/constants.inc")" -eq 2
grab 'inline void materialPropertyCombine' "$root/src/chrono_dem/utils/ChDemUtilities.h" > "$tmp/combine.inc"
test "$(grep -c '^}' "$tmp/combine.inc")" -eq 1
grab 'inline __host__ __device__ int3 SDIDTriplet' "$helpers" | sed 's/inline __host__ __device__//' | sed 's/ChSystemDem_impl::GranParamsPtr/GranParamsPtr/' > "$tmp/triplet.inc"
smc=$root/src/chrono_dem/gpu/ChDemSMC.cuh
for k in elementalZLocalToGlobal elementalZAboveValue elementalXAboveValue; do
    sed -n "/^static __global__ void $k(/,/^}/p" "$smc"
done | sed 's/static __global__//; s/ChSystemDem_impl::GranSphereDataPtr/GranSphereDataPtr/; s/ChSystemDem_impl::GranParamsPtr/GranParamsPtr/' > "$tmp/kernels.inc"
test "$(grep -c '^}' "$tmp/kernels.inc")" -eq 3
sed -i '1,/^}/d; s/K_star = get_max_K()/K_star = max_K()/' "$tmp/body.inc"
grep -q 'K_star = max_K()' "$tmp/body.inc"
g++ -std=c++17 -O0 -ffp-contract=off -fno-fast-math -I"$tmp" -o "$tmp/reference" "$tmp/reference.cpp"
"$tmp/reference" > "$out/dem-units.csv"
