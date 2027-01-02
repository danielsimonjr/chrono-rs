// Test-only interposition of the Bullet entry point for the #621 diagnostic.
// Link only in the isolated executables, never into Chrono_core. The ordinary
// implementation delegates to getClosestPointsNonVirtual, also our fallback.
#include "BulletCollision/NarrowPhaseCollision/cbtBoxCylinderFace.h"
#include "BulletCollision/NarrowPhaseCollision/cbtGjkPairDetector.h"

static bool enabled = false;
void EnableBoxCylinderFace(bool value) {
    enabled = value;
}

void cbtGjkPairDetector::getClosestPoints(const ClosestPointInput& input, Result& output, cbtIDebugDraw* debug, bool) {
    const bool first = m_minkowskiA->getShapeType() == CYLINDER_SHAPE_PROXYTYPE;
    const auto* cylinder = first ? m_minkowskiA : m_minkowskiB;
    const auto* box = first ? m_minkowskiB : m_minkowskiA;
    cbtVector3 normal, point;
    cbtScalar distance;
    if (enabled && !m_ignoreMargin && cylinder->getShapeType() == CYLINDER_SHAPE_PROXYTYPE &&
        box->getShapeType() == BOX_SHAPE_PROXYTYPE &&
        cbtCylinderBoxFace(*static_cast<const cbtCylinderShape*>(cylinder), first ? input.m_transformA : input.m_transformB,
                        first ? m_marginA : m_marginB, *static_cast<const cbtBoxShape*>(box),
                        first ? input.m_transformB : input.m_transformA, first ? m_marginB : m_marginA,
                        first, normal, point, distance)) {
        m_curIter = 0;
        m_degenerateSimplex = 0;
        m_lastUsedMethod = 11;
        m_cachedSeparatingAxis = normal;
        m_cachedSeparatingDistance = distance;
        output.addContactPoint(normal, point, distance);
        return;
    }
    getClosestPointsNonVirtual(input, output, debug);
}
