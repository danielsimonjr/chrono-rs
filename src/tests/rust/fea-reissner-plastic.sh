#!/usr/bin/env bash
# Usage: bash fea-reissner-plastic.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes one headerless CSV file with 17 significant digits to OUT:
#   reissner-plastic.csv   ChMaterialShellReissner with a plasticity model: the dispatch of ComputeStress and
#                          ComputeStiffnessMatrix, the finite-difference tangent of ChPlasticityReissner and
#                          CreatePlasticityData
# Chrono has no concrete ChPlasticityReissner, so the generator derives a test model from it: the stress 12-vector of
# the elasticity is scaled back to the length sy (1 + h acc) when it is longer, and acc grows by the relative excess.
# Setting GEN_SYNTAX_ONLY=1 only checks that the generator compiles.
# Records:
#   1 case, kind (0 isotropic, 1 orthotropic), E, Ey, nu, Gxy, Gxz, Gyz, alpha, beta, sy, h, z_inf, z_sup, angle
#   3 case, strain[12], acc, plastic, stress[12], acc_new, K[144], elastic stress[12], elastic K[144]
#        plastic is the return value of ComputeStressWithReturnMapping; stress, acc_new and K come from the material
#        with the model and the data, the elastic ones from the material without data
#   4 case, n, acc[n]                     CreatePlasticityData(n)
#   5 nr_yeld_tolerance, nr_yeld_maxiters of a new model
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: $0 BUILD OUT" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/reissner-plastic.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <vector>

#include "chrono/fea/ChMaterialShellReissner.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

class TestPlasticity : public ChPlasticityReissner {
  public:
    TestPlasticity(double sy, double h) : m_sy(sy), m_h(h) {}
    bool ComputeStressWithReturnMapping(Vec& n_u, Vec& n_v, Vec& m_u, Vec& m_v, ChShellReissnerInternalData& data_new,
                                        const Vec& eps_u, const Vec& eps_v, const Vec& kur_u, const Vec& kur_v,
                                        const ChShellReissnerInternalData& data, const double z_inf, const double z_sup,
                                        const double angle) override {
        section->GetElasticity()->ComputeStress(n_u, n_v, m_u, m_v, eps_u, eps_v, kur_u, kur_v, z_inf, z_sup, angle);
        double norm = std::sqrt(n_u.Length2() + n_v.Length2() + m_u.Length2() + m_v.Length2());
        double limit = m_sy * (1.0 + m_h * data.p_strain_acc);
        data_new.p_strain_acc = data.p_strain_acc;
        if (norm <= limit)
            return false;
        double s = limit / norm;
        n_u *= s;
        n_v *= s;
        m_u *= s;
        m_v *= s;
        data_new.p_strain_acc = data.p_strain_acc + (norm - limit) / norm;
        return true;
    }

  private:
    double m_sy, m_h;
};

struct Row {
    std::ostream& o;
    Row(std::ostream& s, int code) : o(s) { o << code; }
    ~Row() { o << '\n'; }
    Row& operator()(double v) {
        o << ',' << v;
        return *this;
    }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& M(const ChMatrixNM<double, 12, 12>& m) {
        for (int i = 0; i < 12; ++i)
            for (int j = 0; j < 12; ++j)
                (*this)(m(i, j));
        return *this;
    }
};

struct Case {
    int kind;
    double p[8];  // E, Ey, nu, Gxy, Gxz, Gyz, alpha, beta
    double sy, h, z_inf, z_sup, angle;
};

int main() {
    std::ofstream out("reissner-plastic.csv");
    out << std::setprecision(17);
    const std::vector<Case> cases = {
        {0, {2.0e9, 0., 0.3, 0., 0., 0., 1.0, 0.1}, 3.0e3, 0.5, -0.005, 0.005, 0.},     // symmetric isotropic layer
        {0, {2.0e9, 0., 0.25, 0., 0., 0., 0.8, 0.2}, 2.0e3, 0., 0.0, 0.01, 0.},        // general isotropic branch, perfect
        {1, {3.0e9, 1.0e9, 0.2, 5.0e8, 3.0e8, 2.0e8, 1.0, 0.1}, 4.0e3, 2.0, -0.002, 0.006, 0.3},  // orthotropic, rotated
    };
    const double dir[12] = {1.0, -0.3, 0.2, 0.4, 0.8, -0.1, 2.0, -1.5, 0.3, 0.7, 1.2, -0.4};
    const double scales[6] = {0., 1e-5, 1e-4, 5e-4, -2e-3, 1e-2};
    const double accs[2] = {0., 0.4};
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Case& k = cases[ci];
        std::shared_ptr<ChElasticityReissner> el;
        if (k.kind == 0)
            el = std::make_shared<ChElasticityReissnerIsothropic>(k.p[0], k.p[2], k.p[6], k.p[7]);
        else
            el = std::make_shared<ChElasticityReissnerOrthotropic>(k.p[0], k.p[1], k.p[2], k.p[3], k.p[4], k.p[5], k.p[6], k.p[7]);
        auto plast = std::make_shared<TestPlasticity>(k.sy, k.h);
        auto mat = std::make_shared<ChMaterialShellReissner>(el, plast);
        {
            Row r(out, 1);
            r(double(ci))(double(k.kind));
            for (double v : k.p)
                r(v);
            r(k.sy)(k.h)(k.z_inf)(k.z_sup)(k.angle);
        }
        for (double sc : scales) {
            for (double acc : accs) {
                Vec e[4];
                for (int i = 0; i < 4; ++i)
                    e[i] = Vec(sc * dir[3 * i], sc * dir[3 * i + 1], sc * dir[3 * i + 2]);
                ChShellReissnerInternalData data, data_new;
                data.p_strain_acc = acc;
                Vec n_u, n_v, m_u, m_v;
                ChShellReissnerInternalData probe;
                bool plastic = plast->ComputeStressWithReturnMapping(n_u, n_v, m_u, m_v, probe, e[0], e[1], e[2], e[3],
                                                                     data, k.z_inf, k.z_sup, k.angle);
                mat->ComputeStress(n_u, n_v, m_u, m_v, e[0], e[1], e[2], e[3], k.z_inf, k.z_sup, k.angle, &data_new, &data);
                ChMatrixNM<double, 12, 12> K, Ke;
                mat->ComputeStiffnessMatrix(K, e[0], e[1], e[2], e[3], k.z_inf, k.z_sup, k.angle, &data);
                Vec en_u, en_v, em_u, em_v;
                mat->ComputeStress(en_u, en_v, em_u, em_v, e[0], e[1], e[2], e[3], k.z_inf, k.z_sup, k.angle);
                mat->ComputeStiffnessMatrix(Ke, e[0], e[1], e[2], e[3], k.z_inf, k.z_sup, k.angle);
                Row r(out, 3);
                r(double(ci));
                for (int i = 0; i < 4; ++i)
                    r(e[i]);
                r(acc)(double(plastic))(n_u)(n_v)(m_u)(m_v)(data_new.p_strain_acc).M(K);
                r(en_u)(en_v)(em_u)(em_v).M(Ke);
            }
        }
        std::vector<std::unique_ptr<ChShellReissnerInternalData>> pd;
        plast->CreatePlasticityData(3, pd);
        Row r(out, 4);
        r(double(ci))(double(pd.size()));
        for (auto& d : pd)
            r(d->p_strain_acc);
    }
    TestPlasticity fresh(1., 0.);
    Row(out, 5)(fresh.nr_yeld_tolerance)(double(fresh.nr_yeld_maxiters));
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/reissner-plastic.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/reissner-plastic.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reissner-plastic"
(cd "$out" && timeout 300 "$out/reissner-plastic")
