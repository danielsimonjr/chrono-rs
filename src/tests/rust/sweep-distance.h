// Independent static distance queries used by both sweep references.
#pragma once
#include "chrono/utils/ChUtilsGeometry.h"
#include <algorithm>
#include <array>
#include <limits>

using namespace chrono;
using Face = std::array<ChVector3d,3>;

inline double distance(const Face& a, const Face& b) {
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            ChVector3d pa, pb;
            double s,t;
            if (utils::ClosestLinesPoints(a[i],a[(i+1)%3],b[j],b[(j+1)%3],pa,pb,s,t)
                && s>=0 && s<=1 && t>=0 && t<=1)
                best = std::min(best, (pb-pa).Length());
        }
        for (bool reverse : {false,true}) {
            const auto& tri = reverse ? a : b;
            const auto& other = reverse ? b : a;
            auto gap = [&](const ChVector3d& p) {
                return (p-utils::ClosestTrianglePointToPoint(p,tri[0],tri[1],tri[2])).Length();
            };
            auto p = other[i], q = other[(i+1)%3];
            best = std::min(best, gap(p));
            // An edge can cross the opposite face away from both endpoints.
            auto n = Vcross(tri[1]-tri[0],tri[2]-tri[0]);
            double u = Vdot(n,p-tri[0]), v = Vdot(n,q-tri[0]);
            if (u*v<0 && gap(p+(q-p)*(u/(u-v)))<1e-12) return 0.;
        }
    }
    return best;
}
