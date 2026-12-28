// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.

#include <algorithm>
#include <array>
#include <memory>
#include <gtest/gtest.h>

#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBodyEasy.h"

using namespace chrono;

static ChTriangleMeshConnected Tetrahedron(const ChVector3d& t, const ChVector3d& size = ChVector3d(1, 1, 1)) {
    ChTriangleMeshConnected mesh;
    mesh.GetCoordsVertices() = {t, t + size.x() * VECT_X, t + size.y() * VECT_Y, t + size.z() * VECT_Z};
    mesh.GetIndicesVertices() = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
    return mesh;
}

TEST(MeshMass, TranslatedSimplex) {
    for (double d : {0., 1000., 100000., -1000000., 10000000.}) {
        SCOPED_TRACE(d);
        auto mesh = Tetrahedron({d, d, d});
        for (bool centroid : {true, false}) {
            auto p = mesh.ComputeMassProperties(centroid);
            double mass;
            ChVector3d center;
            ChMatrix33d inertia;
            mesh.ComputeMassProperties(centroid, mass, center, inertia);
            EXPECT_NEAR(mass, 1. / 6, 1e-14);
            EXPECT_EQ(p.mass, mass);
            double c = d + 0.25;
            for (int i = 0; i < 3; ++i) {
                EXPECT_EQ(center[i], c);
                EXPECT_EQ(p.com[i], c);
                for (int j = 0; j < 3; ++j) {
                    double expected = i == j ? 1. / 80 : 1. / 480;
                    if (!centroid)
                        expected += (i == j ? 2 : -1) * (c * c / 6);
                    EXPECT_DOUBLE_EQ(inertia(i, j), expected);
                    EXPECT_EQ(p.inertia(i, j), inertia(i, j));
                }
            }
        }

        ChBodyEasyMesh body(std::make_shared<ChTriangleMeshConnected>(mesh), 6., true, false, false);
        EXPECT_NEAR(body.GetMass(), 1., 1e-14);
        auto diag = body.GetInertiaXX();
        std::array<double, 3> principal = {diag.x(), diag.y(), diag.z()};
        std::sort(principal.begin(), principal.end());
        EXPECT_NEAR(principal[0], 6. / 96, 1e-13);
        EXPECT_NEAR(principal[1], 6. / 96, 1e-13);
        EXPECT_NEAR(principal[2], 6. / 60, 1e-13);
    }
}

TEST(MeshMass, IndependentTranslationsAndWinding) {
    ChVector3d size(1, 2, 3);
    auto origin = Tetrahedron(VNULL, size).ComputeMassProperties(true);
    ChVector3d t(-1e6, 2e7, 1e5);
    auto moved = Tetrahedron(t, size);
    // An unused point must not make the referenced solid look centered.
    moved.GetCoordsVertices().push_back(-t);
    for (auto& face : moved.GetIndicesVertices())
        std::swap(face.y(), face.z());
    auto p = moved.ComputeMassProperties(true, 2.);
    EXPECT_NEAR(p.mass, -8 * origin.mass, 1e-14);
    EXPECT_TRUE((p.inertia + 32 * origin.inertia).isZero(1e-13));
    EXPECT_EQ(p.com, t + origin.com);
}

TEST(MeshMass, OpenFluxAndCoincidentCopies) {
    ChTriangleMeshConnected open;
    open.AddTriangle({2, 0, 0}, {2, 1, 0}, {2, 0, 1});
    EXPECT_DOUBLE_EQ(open.ComputeMassProperties(false).mass, 1.);

    auto mesh = Tetrahedron({1e6, 1e6, 1e6});
    const auto& v = mesh.GetCoordsVertices();
    ChTriangleMeshConnected copies;
    for (int i = 0; i < 2; ++i)
        for (const auto& f : mesh.GetIndicesVertices())
            copies.AddTriangle(v[f.x()], v[f.y()], v[f.z()]);
    auto p = copies.ComputeMassProperties(true);
    EXPECT_NEAR(p.mass, 2. / 6, 1e-14);
    EXPECT_NEAR(p.inertia(0, 0), 2. / 80, 1e-13);
    EXPECT_NEAR(p.inertia(0, 1), 2. / 480, 1e-13);
}
