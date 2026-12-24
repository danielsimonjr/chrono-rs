#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-callbacks.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# What a caller changes in the contacts of Chrono::Multicore, 15 steps of
# 0.002 s of six scenes, 0 to 2 with ChSystemMulticoreNSC (SLIDING, APGD, 30
# iterations) and 3 to 5 with ChSystemMulticoreSMC (Hertz, OneStep):
#   0, 3  SetMaterialCompositionStrategy: max for friction, cohesion,
#         restitution, damping factor, adhesion multipliers and damping
#         coefficients, mean for compliance, min for stiffness
#   1, 4  RegisterAddContactCallback: scales the friction of a contact by
#         1 + point.x of its first point and, where the second point has
#         y > 0.5, sets the cohesion (NSC) or adhesion (SMC) to 0.25 and the
#         friction to 0
#   2, 5  RegisterCustomCollisionCallback: at every step a contact of body 3
#         (first) with the ground at the plane z = 0.3 through
#         AddContact(cinfo, material, material)
# Bodies: 0 a fixed floor box, 1 and 2 spheres on it, 3 a sphere above it
# with a velocity along X.
# Rows (no header): scene,step,0, contact count, then per contact: the bodies
# (2), the composite material (NSC: the three frictions, the cohesion and
# the four compliances; SMC: the three frictions, E, G, the three adhesions,
# the restitution and kn, kt, gn, gt), then 13 values per body after the
# step (position, rotation wxyz, linear velocity, angular velocity in the
# body frame); scene,step,1 (scenes 1 and 4): per call of the callback the
# bodies (2), vN, vpA, vpB (3 each), the distance and the effective radius.
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
module=${CHRONO_MULTICORE_BUILD:-$build/lib}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <memory>
#include <vector>
using namespace chrono;
static_assert(sizeof(real) == 8);
static std::ofstream out;

class Strategy : public ChContactMaterialCompositionStrategy {
    virtual float CombineFriction(float a, float b) const override { return std::max(a, b); }
    virtual float CombineCohesion(float a, float b) const override { return std::max(a, b); }
    virtual float CombineRestitution(float a, float b) const override { return std::max(a, b); }
    virtual float CombineDamping(float a, float b) const override { return std::max(a, b); }
    virtual float CombineCompliance(float a, float b) const override { return (a + b) / 2; }
    virtual float CombineAdhesionMultiplier(float a, float b) const override { return std::max(a, b); }
    virtual float CombineStiffnessCoefficient(float a, float b) const override { return std::min(a, b); }
    virtual float CombineDampingCoefficient(float a, float b) const override { return std::max(a, b); }
};

class Added : public ChContactContainer::AddContactCallback {
  public:
    std::vector<double> calls;
    virtual void OnAddContact(const ChCollisionInfo& c, ChContactMaterialComposite* const m) override {
        calls.push_back(static_cast<ChBody*>(c.modelA->GetContactable())->GetIndex());
        calls.push_back(static_cast<ChBody*>(c.modelB->GetContactable())->GetIndex());
        for (const ChVector3d& v : {c.vN, c.vpA, c.vpB})
            for (int i = 0; i < 3; ++i)
                calls.push_back(v[i]);
        calls.push_back(c.distance);
        calls.push_back(c.eff_radius);
        const float scale = (float)(1 + c.vpA.x());
        const bool far = c.vpB.y() > 0.5;
        if (auto n = dynamic_cast<ChContactMaterialCompositeNSC*>(m)) {
            n->sliding_friction = far ? 0 : n->sliding_friction * scale;
            if (far)
                n->cohesion = 0.25f;
        } else {
            auto s = static_cast<ChContactMaterialCompositeSMC*>(m);
            s->mu_eff = far ? 0 : s->mu_eff * scale;
            if (far)
                s->adhesion_eff = 0.25f;
        }
    }
};

template <class M>
class Plane : public ChSystem::CustomCollisionCallback {
  public:
    std::shared_ptr<ChBody> body, ground;
    std::shared_ptr<M> a, b;
    virtual void OnCustomCollision(ChSystem* sys) override {
        ChCollisionInfo c;
        c.modelA = body->GetCollisionModel().get();
        c.modelB = ground->GetCollisionModel().get();
        const ChVector3d p = body->GetPos();
        c.vN = ChVector3d(0, 0, -1);
        c.vpA = ChVector3d(p.x(), p.y(), p.z() - 0.125);
        c.vpB = ChVector3d(p.x(), p.y(), 0.3);
        c.distance = c.vpA.z() - 0.3;
        c.eff_radius = 0.125;
        sys->GetContactContainer()->AddContact(c, a, b);
    }
};

static std::shared_ptr<ChContactMaterialNSC> material(int k, ChContactMaterialNSC*) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(k ? 0.25f * k : 0.4f);
    m->SetRollingFriction(0.01f * k);
    m->SetSpinningFriction(0.02f * k);
    m->SetCohesion(0.001f * (k + 1));
    m->SetCompliance(1e-5f * (k + 1));
    m->SetComplianceT(2e-5f * (k + 1));
    m->SetComplianceRolling(3e-5f * (k + 1));
    m->SetComplianceSpinning(4e-5f * (k + 1));
    return m;
}

static std::shared_ptr<ChContactMaterialSMC> material(int k, ChContactMaterialSMC*) {
    auto m = chrono_types::make_shared<ChContactMaterialSMC>();
    m->SetFriction(k ? 0.25f * k : 0.4f);
    m->SetRollingFriction(0.01f * k);
    m->SetSpinningFriction(0.02f * k);
    m->SetYoungModulus(1e6f * (k + 1));
    m->SetPoissonRatio(0.3f);
    m->SetRestitution(0.1f * (k + 1));
    m->SetAdhesion(0.01f * (k + 1));
    m->SetAdhesionMultDMT(0.1f * (k + 1));
    m->SetAdhesionSPerko(0.2f * (k + 1));
    m->SetKn(1e5f * (k + 1));
    m->SetKt(1.5e5f * (k + 1));
    m->SetGn(10.f * (k + 1));
    m->SetGt(5.f * (k + 1));
    return m;
}

static void composite(ChMulticoreDataManager& dm, int i, bool nsc) {
    const auto& h = dm.host_data;
    const real3 f = h.fric_rigid_rigid[i];
    out << ',' << f.x << ',' << f.y << ',' << f.z;
    if (nsc) {
        const real4 c = h.compliance_rigid_rigid[i];
        out << ',' << h.coh_rigid_rigid[i] << ',' << c.x << ',' << c.y << ',' << c.z << ',' << c.w;
    } else {
        const real2 e = h.modulus_rigid_rigid[i];
        const real3 a = h.adhesion_rigid_rigid[i];
        const real4 k = h.smc_rigid_rigid[i];
        out << ',' << e.x << ',' << e.y << ',' << a.x << ',' << a.y << ',' << a.z << ',' << h.cr_rigid_rigid[i] << ',' << k.x << ',' << k.y << ',' << k.z << ','
            << k.w;
    }
}

template <class System, class M>
static void run(int scene) {
    const bool nsc = scene < 3;
    System sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    if (nsc) {
        sys.GetSettings()->collision.collision_envelope = 0.005;
        sys.GetSettings()->solver.max_iteration_sliding = 30;
        sys.GetSettings()->solver.max_iteration_bilateral = 0;
    }
    M* tag = nullptr;
    const ChVector3d at[4] = {{0, 0, 0}, {-0.5, 0.25, 0.1496}, {0.25, 0.75, 0.1496}, {0.75, -0.5, 0.424}};
    const ChVector3d speed[4] = {{0, 0, 0}, {0.5, 0.25, 0}, {-0.25, 0.5, 0}, {0.75, 0, 0}};
    for (int k = 0; k < 4; ++k) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(0.4);
        b->SetInertiaXX({0.004, 0.005, 0.006});
        b->SetPos(at[k]);
        b->SetPosDt(speed[k]);
        b->SetFixed(k == 0);
        b->EnableCollision(true);
        if (k == 0)
            utils::AddBoxGeometry(b.get(), material(0, tag), ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
        else
            utils::AddSphereGeometry(b.get(), material(k, tag), k == 3 ? 0.05 : 0.15);
        sys.AddBody(b);
    }
    auto added = chrono_types::make_shared<Added>();
    if (scene % 3 == 0) {
        sys.SetMaterialCompositionStrategy(std::make_unique<Strategy>());
    } else if (scene % 3 == 1) {
        sys.GetContactContainer()->RegisterAddContactCallback(added);
    } else {
        auto plane = chrono_types::make_shared<Plane<M>>();
        plane->body = sys.GetBodies()[3];
        plane->ground = sys.GetBodies()[0];
        plane->a = material(3, tag);
        plane->b = material(1, tag);
        sys.RegisterCustomCollisionCallback(plane);
    }
    for (int step = 0; step <= 15; ++step) {
        if (step)
            sys.DoStepDynamics(0.002);
        auto& dm = *sys.data_manager;
        const int nc = step ? dm.cd_data->num_rigid_contacts : 0;
        out << scene << ',' << step << ",0," << nc;
        for (int i = 0; i < nc; ++i) {
            const vec2 ids = dm.cd_data->bids_rigid_rigid[i];
            out << ',' << ids.x << ',' << ids.y;
            composite(dm, i, nsc);
        }
        for (auto& b : sys.GetBodies()) {
            const ChVector3d p = b->GetPos();
            const ChQuaterniond q = b->GetRot();
            const ChVector3d v = b->GetPosDt();
            const ChVector3d w = b->GetAngVelLocal();
            out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ','
                << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z();
        }
        out << '\n';
        if (step && scene % 3 == 1) {
            out << scene << ',' << step << ",1";
            for (double v : added->calls)
                out << ',' << v;
            out << '\n';
            added->calls.clear();
        }
    }
}

int main(int argc, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    for (int scene = 0; scene < 3; ++scene)
        run<ChSystemMulticoreNSC, ChContactMaterialNSC>(scene);
    for (int scene = 3; scene < 6; ++scene)
        run<ChSystemMulticoreSMC, ChContactMaterialSMC>(scene);
    out.close();
    return out ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-callbacks.csv" >/dev/null
