// Independent Chrono_core motion oracle shared by triangle and mesh tests.
#pragma once
#include "chrono/core/ChQuaternion.h"
#include <stdexcept>
#include "sweep-distance.h"

struct Motion {
    Face local;
    ChVector3d origin, travel, spin;
    ChQuaterniond rotation;

    Face at(double t) const {
        ChQuaterniond dq;
        dq.SetFromAngleAxis(spin.Length()*t,spin.GetNormalized());
        auto result = local;
        for (auto& p : result)
            p = origin + travel*t + dq.Rotate(rotation.Rotate(p));
        return result;
    }

    double rotational_speed() const {
        double radius=0;
        for (const auto& p : local)
            radius=std::max(radius,p.Length());
        return radius*spin.Length();
    }
};

// Advance by a fraction of gap / maximum relative speed, so a narrow
// passage cannot be skipped. Once the gap is tiny require actual overlap
// within 1e-12 of the last separated time before accepting a hit.
inline double first(const Motion& a, const Motion& b, double radius) {
    const double bound = (b.travel-a.travel).Length()+a.rotational_speed()+b.rotational_speed();
    auto gap = [&](double t){ return distance(a.at(t),b.at(t))-radius; };
    double t=0.;
    for (int i=0; i<50000; ++i) {
        const double g=gap(t);
        if (g<=0.) return t;
        if (g>bound*(1.-t)) return -1.;
        const double step=.9*g/bound;
        if (step<1e-13) {
            double hi=std::min(1., t+1e-12);
            if (gap(hi)<=0.) {
                for (int j=0;j<20;++j) {
                    const double mid=(hi+t)*.5;
                    if (gap(mid)>0.) t=mid; else hi=mid;
                }
                return hi;
            }
        }
        if (t+step==t) break;
        t+=step;
    }
    throw std::runtime_error("inconclusive reference motion");
}
