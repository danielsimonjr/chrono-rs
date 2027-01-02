// Project Chrono extension. See LICENSE for the BSD license.
#ifndef CBT_BOX_CYLINDER_FACE_H
#define CBT_BOX_CYLINDER_FACE_H

#include "BulletCollision/CollisionShapes/cbtBoxShape.h"
#include "BulletCollision/CollisionShapes/cbtCylinderShape.h"

// A support-plane certificate for separated cores whose rounded margins overlap.
// The cylinder witness projects inside the flat box face, so the plane distance
// equals the Euclidean core distance, up to rounding at an axial tie. Leave cap,
// edge, deep penetration and near-threshold cases to the original GJK query.
inline bool cbtCylinderBoxFace(const cbtCylinderShape& cylinder,
                               const cbtTransform& tc,
                               cbtScalar mc,
                               const cbtBoxShape& box,
                               const cbtTransform& tb,
                               cbtScalar mb,
                               bool cylinder_first,
                               cbtVector3& normal_b,
                               cbtVector3& point_b,
                               cbtScalar& distance) {
    const int up = cylinder.getUpAxis();
    const cbtVector3& dims = cylinder.getHalfExtentsWithoutMargin();
    const cbtScalar radius = dims[up == 0 ? 1 : 0];
    const cbtScalar h = dims[up];
    const cbtVector3 b = box.getHalfExtentsWithoutMargin();
    if (!(mc > 0 && mb > 0 && h > 0 && radius > 0 && b[b.minAxis()] > 0))
        return false;

    const cbtVector3 c = (tc.getOrigin() - tb.getOrigin()) * tb.getBasis();
    const cbtVector3 a = tc.getBasis().getColumn(up) * tb.getBasis();
    const cbtVector3 abs_c = c.absolute();
    const cbtScalar margins = mc + mb;
    const cbtScalar scale = cbtMax(cbtMax(abs_c[abs_c.maxAxis()], b[b.maxAxis()]), cbtMax(margins, cbtMax(h, radius)));
    const cbtScalar guard = 32 * SIMD_EPSILON * scale;
    for (int k = 0; k < 3; ++k) {
        const cbtScalar sign = c[k] < 0 ? -1 : 1;
        const cbtScalar u = sign * a[k];
        if (!(u * u < cbtScalar(0.5)))
            continue;
        cbtVector3 n(0, 0, 0);
        n[k] = sign;
        // In a nearly parallel line contact, either cap can be numerically
        // selected. Use the midpoint only within one relative rounding unit
        // of the support plane, with the full interior-face check below.
        const cbtScalar axial = cbtFabs(u) * h <= SIMD_EPSILON * scale ? 0 : (u < 0 ? -h : h);
        const cbtVector3 p = (c - a * axial) - (n - a * u) * (radius / cbtSqrt(1 - u * u));
        const cbtScalar gap = sign * p[k] - b[k];
        const int i = (k + 1) % 3, j = (k + 2) % 3;
        if (!(gap > guard && gap < margins - guard && cbtFabs(p[i]) < b[i] - guard && cbtFabs(p[j]) < b[j] - guard))
            continue;
        normal_b = tb.getBasis().getColumn(k) * (cylinder_first ? sign : -sign);
        point_b = tb(p - n * (cylinder_first ? gap - mb : mc));
        distance = gap - margins;
        return true;
    }
    return false;
}

#endif
