// Single-precision Bullet input transforms of M113 bodies 89 and 123, both child
// indices 1. See box-cylinder-face.sh. A separate dispatcher check uses a fresh manifold.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "BulletCollision/CollisionDispatch/cbtCollisionObjectWrapper.h"
#include "BulletCollision/CollisionDispatch/cbtConvexConvexAlgorithm.h"
#include "BulletCollision/CollisionDispatch/cbtDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionShapes/cbtBoxShape.h"
#include "BulletCollision/CollisionShapes/cbtCylinderShape.h"
#include "BulletCollision/NarrowPhaseCollision/cbtGjkPairDetector.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPointCollector.h"
#include "BulletCollision/NarrowPhaseCollision/cbtVoronoiSimplexSolver.h"

void EnableBoxCylinderFace(bool);

static void print_transform(const cbtTransform& t) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::printf(",%.17g", t.getBasis()[i][j]);
    for (int i = 0; i < 3; ++i)
        std::printf(",%.17g", t.getOrigin()[i]);
}

static void require(bool ok, const char* failure) {
    if (!ok) {
        std::fprintf(stderr, "%s\n", failure);
        std::exit(1);
    }
}

static cbtTransform idler(bool perturbed) {
    const cbtMatrix3x3 basis(1, 3.13269680419e-7f, perturbed ? 3.24858113743e-8f : 3.24861666456e-8f,
                             perturbed ? 3.24857936107e-8f : 3.24861524348e-8f,
                             perturbed ? 4.90211817805e-8f : 4.90212705984e-8f, -1,
                             -3.13269680419e-7f, 1, perturbed ? 4.90211711224e-8f : 4.90212599402e-8f);
    return cbtTransform(basis, cbtVector3(1.04811406136f, -1.13750004768f, 0.520004451275f));
}

static cbtTransform shoe() {
    const cbtMatrix3x3 basis(-0.0455462522805f, 2.04599039932e-8f, 0.99896222353f,
                             -8.92219844673e-8f, 1, -2.45491076356e-8f,
                             -0.99896222353f, -9.02475107978e-8f, -0.0455462522805f);
    return cbtTransform(basis, cbtVector3(0.780100703239f, -1.07949995995f, 0.542673647404f));
}

// Lower support of a finite cylinder against the positive Z plane, computed
// independently of the query's local witness, with the measured core dimensions.
static long double plane_distance(const cbtTransform& c, const cbtTransform& b) {
    const auto axis = c.getBasis().getColumn(2);
    const auto n = b.getBasis().getColumn(2);
    long double u = 0, height = 0;
    for (int i = 0; i < 3; ++i) {
        u += static_cast<long double>(axis[i]) * n[i];
        height += (static_cast<long double>(c.getOrigin()[i]) - b.getOrigin()[i]) * n[i];
    }
    return height - 0.0224999990314L * std::abs(u) - 0.244999989867L * std::sqrt(1 - u * u) -
           0.00500000081956L - 2 * 0.00999999977648L;
}

// Compare both world-local dispatchers against the independent direct queries.
// A shared manifold retains the exact points before the usual refresh.
static void check_dispatch(cbtCollisionDispatcher& dispatcher,
                           cbtConvexShape* first,
                           cbtConvexShape* second,
                           const cbtGjkPairDetector::ClosestPointInput& input,
                           const cbtPointCollector& expected) {
    cbtCollisionObject a, b;
    a.setCollisionShape(first);
    b.setCollisionShape(second);
    a.setWorldTransform(input.m_transformA);
    b.setWorldTransform(input.m_transformB);
    cbtCollisionObjectWrapper wa(nullptr, first, &a, input.m_transformA, -1, -1);
    cbtCollisionObjectWrapper wb(nullptr, second, &b, input.m_transformB, -1, -1);
    cbtPersistentManifold manifold(&a, &b, 0, 0.02f, BT_LARGE_FLOAT);
    cbtManifoldResult report(&wa, &wb);
    cbtCollisionAlgorithmConstructionInfo ci;
    ci.m_dispatcher1 = &dispatcher;
    cbtConvexConvexAlgorithm algorithm(&manifold, ci, &wa, &wb, nullptr, 0, 0);
    algorithm.processCollision(&wa, &wb, cbtDispatcherInfo(), &report);
    require(manifold.getNumContacts() == 1, "expected one dispatcher contact");
    const auto& pt = manifold.getContactPoint(0);
    require(pt.getDistance() == expected.m_distance && pt.m_normalWorldOnB == expected.m_normalOnBInWorld &&
                pt.getPositionWorldOnB() == expected.m_pointInWorld,
            "dispatcher disagrees with direct query");
}

int main(int argc, char** argv) {
    const bool stock = argc == 2 && std::strcmp(argv[1], "--stock") == 0;
    require(argc == 1 || stock, "usage: probe [--stock]");
    static_assert(sizeof(cbtScalar) == 4, "the archived transforms use single precision");
    EnableBoxCylinderFace(true);
    cbtBoxShape box(cbtVector3(0.05f, 0.09f, 0.015f));
    cbtCylinderShapeZ cylinder(cbtVector3(0.255f, 0.255f, 0.0325f));
    box.setMargin(0.01f);
    cylinder.setMargin(0.01f);
    box.setImplicitShapeDimensions(cbtVector3(0.0399999991059f, 0.0800000056624f, 0.00500000081956f));
    cylinder.setImplicitShapeDimensions(cbtVector3(0.244999989867f, 0.244999989867f, 0.0224999990314f));
    const auto b = shoe();
    cbtConvexShape* shapes[] = {&cylinder, &box};
    cbtDefaultCollisionConfiguration config;
    cbtCollisionDispatcher ordinary(&config), enabled(&config);
    enabled.setDispatcherFlags(enabled.getDispatcherFlags() | cbtCollisionDispatcher::CD_BOX_CYLINDER_FACE);
    int certified = 0;
    for (int pose = 0; pose < 2; ++pose) {
        for (int j = -12; j <= 12; ++j) {
            auto c = idler(pose != 0);
            if (j) {
                const auto angle = std::copysign(std::pow(10., -std::abs(j)), j);
                c.setBasis(c.getBasis() * cbtMatrix3x3(cbtQuaternion(cbtVector3(0, 1, 0), cbtScalar(angle))));
            }
            cbtVector3 point(0, 0, 0);
            for (int reverse = 0; reverse < 2; ++reverse) {
                cbtVoronoiSimplexSolver solver;
                cbtGjkPairDetector detector(shapes[reverse], shapes[1 - reverse], &solver, nullptr);
                cbtGjkPairDetector::ClosestPointInput input;
                input.m_transformA = reverse ? b : c;
                input.m_transformB = reverse ? c : b;
                cbtPointCollector result;
                detector.getClosestPoints(input, result, nullptr);
                require(result.m_hasResult, "no closest points");
                auto p = result.m_pointInWorld;
                if (!reverse)
                    p += result.m_normalOnBInWorld * result.m_distance;
                const auto expected = plane_distance(c, b);
                const auto& normal = result.m_normalOnBInWorld;
                cbtVoronoiSimplexSolver legacy_solver;
                cbtGjkPairDetector original(shapes[reverse], shapes[1 - reverse], &legacy_solver, nullptr);
                cbtPointCollector legacy;
                original.getClosestPointsNonVirtual(input, legacy, nullptr);
                require(legacy.m_hasResult, "legacy GJK has no result");
                // Disable the test-only interception. Only the per-dispatcher flag can select the face query here.
                EnableBoxCylinderFace(false);
                check_dispatch(enabled, shapes[reverse], shapes[1 - reverse], input, result);
                check_dispatch(ordinary, shapes[reverse], shapes[1 - reverse], input, legacy);
                EnableBoxCylinderFace(true);
                const auto& sample = stock ? legacy : result;
                const auto& direction = sample.m_normalOnBInWorld;
                const auto witness = reverse ? sample.m_pointInWorld : sample.m_pointInWorld + direction * sample.m_distance;
                std::printf("%d,%d,%d,%d", pose, j, reverse, !stock && detector.m_lastUsedMethod == 11);
                print_transform(c);
                print_transform(b);
                std::printf(",%.17g,%.17Lg,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", sample.m_distance, expected,
                            witness.x(), witness.y(), witness.z(), direction.x(), direction.y(), direction.z());
                if (!j && !reverse) {
                    std::fprintf(stderr, "pose %d: GJK %.12g, face %.12g, support %.12Lg\n", pose,
                                 legacy.m_distance, result.m_distance, expected);
                }
                // At these three tilts the supporting cap projects beyond the edge.
                const bool edge = j >= -5 && j <= -3;
                require((detector.m_lastUsedMethod == 11) != edge, "unexpected certificate decision");
                if (edge) {
                    require(result.m_distance == legacy.m_distance && normal == legacy.m_normalOnBInWorld &&
                                result.m_pointInWorld == legacy.m_pointInWorld,
                            "edge fallback disagrees with legacy GJK");
                    continue;
                }
                ++certified;
                require(std::abs(result.m_distance - expected) < 5e-8L, "support distance mismatch");
                auto n = b.getBasis().getColumn(2);
                require((result.m_normalOnBInWorld - (reverse ? -n : n)).length() < 2e-7, "wrong normal");
                if (!reverse)
                    point = p;
                else
                    require((p - point).length() < 1.5e-7, "reversed witness mismatch");
            }
        }
    }
    require(certified == 88, "wrong number of certified poses");
}
