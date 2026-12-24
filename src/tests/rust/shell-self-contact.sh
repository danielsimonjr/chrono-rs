#!/usr/bin/env bash
# Generate a swept shell contact trace with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
usage() {
    echo "Usage: $0 BUILD OUT [--slide|--fold|--multi|--pair|--materials|--combined|--group|--filtered|--group-reverse|--filtered-reverse]" >&2
    exit 2
}
(( $# <= 3 )) || usage
case ${3:-} in
    ""|--slide|--fold|--multi|--pair|--materials|--combined|--group|--filtered|--group-reverse|--filtered-reverse) ;;
    *) usage ;;
esac
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/self.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

// Each unfiltered group records one row for each contact in forces.csv. The SMC
// reaction in the contact frame acts on B. Emit the world force on the
// higher numbered mesh. Swap witnesses and flip the A-to-B normal when
// reversing a pair. Distance is signed and negative on penetration.
struct Report : ChContactContainer::ReportContactCallback {
    struct Hit {
        int i, j;
        ChVector3d a, b, force, normal;
        double distance, radius;
    };
    std::vector<ChMesh*> meshes;
    std::vector<Hit> hits;

    int index(ChContactable* obj) const {
        for (size_t i = 0; i < meshes.size(); ++i)
            if (obj && meshes[i] == obj->GetPhysicsItem())
                return static_cast<int>(i);
        throw std::runtime_error("Unknown shell in contact report");
    }

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double distance, double radius, const ChVector3d& force, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        int i = index(first), j = index(second);
        ChVector3d f = plane * force;
        if (i == j)
            throw std::runtime_error("Unexpected self-contact on a single triangle");
        const auto normal = plane.GetAxisX();
        hits.push_back(i < j ? Hit{i, j, a, b, f, normal, distance, radius}
                             : Hit{j, i, b, a, -f, -normal, distance, radius});
        return true;
    }

    void write(std::ostream& out, int step) {
        std::stable_sort(hits.begin(), hits.end(), [](const Hit& x, const Hit& y) {
            return std::tie(x.i, x.j) < std::tie(y.i, y.j);
        });
        for (const auto& h : hits) {
            out << step << ',' << h.i << ',' << h.j;
            for (const auto& v : {h.a, h.b, h.force, h.normal})
                out << ',' << v.x() << ',' << v.y() << ',' << v.z();
            out << ',' << h.distance << ',' << h.radius << '\n';
        }
        hits.clear();
    }
};

int main(int argc, char** argv) {
    if (argc != 4)
        return 1;
    const std::string mode = argv[2];
    const bool reverse = mode == "--group-reverse" || mode == "--filtered-reverse";
    const bool filtered = mode == "--filtered" || mode == "--filtered-reverse";
    const bool group = filtered || reverse || mode == "--group";
    const bool combined = group || mode == "--combined";
    const bool materials = mode == "--materials";
    const bool pair = materials || mode == "--pair";
    const bool multi = pair || mode == "--multi";
    const bool slide = combined || multi || mode == "--slide";
    const bool fold = mode == "--fold";
    std::ofstream csv(argv[1]);
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17);
    constexpr double d = 1. / 32.;
    constexpr double dt = 1. / 1024.;
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.UseMaterialProperties(false);
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    sys.SetContactStiff(false);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys));
    sys.SetSolver(std::make_shared<ChSolverLumped>());

    auto base = std::make_shared<ChMesh>();
    auto top = (combined || pair) ? std::make_shared<ChMesh>() : base;
    auto stationary = group ? std::make_shared<ChMesh>() : base;
    auto elastic = std::make_shared<ChElasticityKirchhoffIsothropic>(1000., 0.);
    auto material = std::make_shared<ChMaterialShellKirchhoff>(elastic);
    material->SetDensity(60.);
    std::vector<ChVector3d> positions = {
        {-1, -1, 0}, {1, -1, 0}, {0, 1, 0},
        {0, 0, d}, {0.5, 0, 0.5 + d}, {0, 0.5, 0.5 + d}
    };
    if (combined) {
        // The grouped cases put the stationary tip on a separate shell.
        positions[3] = {-0.375, -0.25, d};
        positions[4] = {-0.625, -0.25, 0.5 + d};
        positions[5] = {-0.375, -0.5, 0.5 + d};
        positions.push_back({0.375, -0.25, d});
        positions.push_back({0.625, -0.25, 0.5 + d});
        positions.push_back({0.375, 0, 0.5 + d});
    } else if (fold) {
        positions[3] = {1, -1, 0.5};
        positions[4] = {0, 1, 0.5};
        positions[5] = {0, 0, d};
    } else if (multi) {
        positions[3] = {-0.25, -0.25, d};
        positions[4] = {0.25, -0.25, d};
        positions[5] = {0, 0.25, d};
    }
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes(positions.size());
    const size_t first_top = combined ? 6 : 3;
    auto owner = [&](size_t vertex) {
        return vertex < 3 ? base : (vertex < first_top ? stationary : top);
    };
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);  // Only the shell contributes mass.
        if (slide && i >= first_top)
            nodes[i]->SetPosDt(ChVector3d(0.25, 0., -0.125));
        owner(i)->AddNode(nodes[i]);
    }
    // Three CCW corners followed by the node opposite each shared
    // edge in the adjacent face. A negative index denotes a free edge.
    constexpr int strip[][6] = {
        {0, 1, 2,  3, -1, -1},
        {2, 1, 3, -1,  4,  0},
        {2, 3, 4,  5, -1,  1},
        {4, 3, 5, -1, -1,  2}
    };
    constexpr int panels[][6] = {
        {0, 1, 2, -1, -1, -1},
        {3, 4, 5, -1, -1, -1},
        {6, 7, 8, -1, -1, -1}
    };
    const auto* ids = fold ? strip : panels;
    const size_t count = fold ? 4 : nodes.size() / 3;
    for (size_t i = 0; i < count; ++i) {
        auto node = [&](int j) { return ids[i][j] < 0 ? nullptr : nodes[ids[i][j]]; };
        auto face = std::make_shared<ChElementShellBST>();
        face->SetNodes(node(0), node(1), node(2), node(3), node(4), node(5));
        face->AddLayer(0.1, 0., material);
        owner(ids[i][0])->AddElement(face);
    }

    const bool damped = multi || combined;
    auto attach = [&](const std::shared_ptr<ChMesh>& mesh, size_t first, size_t faces, double radius) {
        const bool alternate = (materials || group) && mesh == top;
        auto contact = std::make_shared<ChContactMaterialSMC>();
        contact->SetKn(alternate ? 256 : 128);
        contact->SetKt(alternate ? 2048 : 4096);
        contact->SetGn(alternate ? 6 : (damped ? 2 : 0));
        contact->SetGt(alternate ? 3 : (damped ? 1 : 0));
        contact->SetFriction(alternate ? 0.125f : 0.5f);
        contact->SetRestitution(alternate ? 0.25f : 0.4f);
        mesh->SetAutomaticGravity(false);
        auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
        if (pair)
            skin->DisableSelfCollisions(1 + static_cast<int>(first));
        skin->AddFacesFromBoundary(*mesh, radius, true);
        if (filtered) {
            for (const auto& triangle : skin->GetTrianglesXYZ()) {
                auto model = triangle->GetCollisionModel();
                model->SetFamily(1 + static_cast<int>(first));
                if (mesh == stationary)
                    model->DisallowCollisionsWith(1);
            }
        }
        mesh->AddContactSurface(skin);
        if (!reverse)
            sys.Add(mesh);
        if (skin->GetTrianglesXYZ().size() != faces)
            throw std::runtime_error("Unexpected number of contact triangles");
        for (size_t i = 0; i < faces; ++i)
            for (int j = 0; j < 3; ++j)
                if (skin->GetTrianglesXYZ()[i]->GetNode(j) != nodes[ids[first + i][j]])
                    throw std::runtime_error("Unexpected contact triangle order");
    };
    if (group) {
        attach(base, 0, 1, d);
        attach(stationary, 1, 1, d);
        attach(top, 2, 1, d);
        if (reverse) {
            // Change only system insertion, preserving canonical node and mesh IDs.
            sys.Add(top);
            sys.Add(stationary);
            sys.Add(base);
        }
    } else if (combined) {
        attach(base, 0, 2, d);
        attach(top, 2, 1, d);
    } else if (pair) {
        attach(base, 0, 1, 1. / 64.);
        attach(top, 1, 1, 3. / 64.);
    } else {
        attach(base, 0, count, d);
    }

    std::shared_ptr<Report> report;
    std::ofstream forces;
    if (group && !filtered) {
        report = std::make_shared<Report>();
        report->meshes = {base.get(), stationary.get(), top.get()};
        forces.exceptions(std::ios::badbit | std::ios::failbit);
        forces.open(argv[3]);
        forces << std::setprecision(17);
    }
    for (int step = 0; step < 256; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        if (report) {
            sys.GetContactContainer()->ReportAllContacts(report);
            if (report->hits.size() != sys.GetNumContacts())
                throw std::runtime_error("Incomplete contact report");
            report->write(forces, step);
        }
        if (step == 0) {
            const unsigned int initial = multi ? 3 : (combined && !filtered ? 2 : 1);
            if (sys.GetNumContacts() != initial)
                throw std::runtime_error("Unexpected initial swept contact count");
            ChVectorDynamic<> mass = ChVectorDynamic<>::Zero(3 * nodes.size());
            double error = 0.;
            sys.LoadLumpedMass_Md(mass, error, 1.);
            // Each face contributes twice its reference area to each
            // corner (density * thickness / 3). The wall has two faces.
            const double wall = std::sqrt(5.) / 2.;
            const double dz = 0.5 - d;
            const double tip = std::sqrt(1. + 5. * dz * dz);
            const double folded[] = {4., 4. + wall, 4. + 2.*wall, 2.*wall + tip, wall + tip, tip};
            const double upper = combined ? 3. / 16. : (multi ? 0.25 : std::sqrt(3.) / 4.);
            for (int i = 0; i < mass.size(); ++i) {
                // Unlike the CSV, the mass vector is in system insertion order.
                const bool base_dof = reverse ? i >= 18 : i < 9;
                double expected = fold ? folded[i / 3] : (base_dof ? 4. : upper);
                if (!(std::abs(mass(i) - expected) < 1e-12))
                    throw std::runtime_error("Unexpected shell mass");
            }
            std::cerr << std::setprecision(17) << "BST mass per node (kg)";
            for (int i = 0; i < mass.size(); i += 3)
                std::cerr << ' ' << mass(i);
            std::cerr << '\n';
        }
        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            for (const auto& v : {node->GetPos(), node->GetPosDt()}) {
                if (!std::isfinite(v.Length()))
                    throw std::runtime_error("Non-finite node state");
                csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
        }
        csv << '\n';
    }
    csv.close();
    if (report)
        forces.close();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" -c "$out/self.cpp" -o "$out/self.o"
"${CXX:-$compiler}" "$out/self.o" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_core -o "$out/self"
"$out/self" "$out/cpp.csv" "${3:-}" "$out/forces.csv"
