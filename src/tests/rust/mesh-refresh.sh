#!/usr/bin/env bash
# Trace one-step Bullet contacts from mesh-box.sh or mesh-cylinder.sh.
# Requires the same single-precision, shared Linux Chrono_core build as the
# selected fixture. Run separately for each shape, using separate directories.
#   bash src/tests/rust/mesh-refresh.sh build out/refresh-box box
#   bash src/tests/rust/mesh-refresh.sh build out/refresh-cylinder cylinder
#
# raw.csv contains the unmodified fixture output. trial in trace.csv indexes
# its data rows from 1. ordinal indexes started contacts from 0 per trial.
# A and B follow Bullet manifold order. Rotations are row-major. All vector
# components come from Bullet before refresh. reportMargin is the sum of the
# two float margins promoted separately to double by ReportContacts.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
out=${2:?Provide a scratch output directory}
shape=${3:-box}
case $shape in
    box|cylinder) ;;
    *) echo "Expected box or cylinder" >&2; exit 2 ;;
esac
mkdir -p "$out"
out=$(realpath "$out")
cache=$build/CMakeCache.txt
if [[ ! -r "$build/lib/libChrono_core.so" || ! -r "$cache" ]]; then
    echo "Expected a shared Chrono_core build with CMakeCache.txt under $build" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    echo "Set EIGEN3_INCLUDE_DIR to the Eigen include directory used by Chrono_core" >&2
    exit 1
fi
fixture=$(dirname "$0")/mesh-$shape.sh
cat > "$out/trace.cpp" <<'CPP'
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include "BulletCollision/CollisionDispatch/cbtCollisionObject.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <vector>

namespace trace {
static_assert(sizeof(cbtScalar) == 4, "This trace requires single-precision Bullet");

struct Record {
    const cbtPersistentManifold* manifold;
    const cbtManifoldPoint* point;
    float threshold, initial, distance, lateral2;
    cbtVector3 localA, localB, normal, worldA, worldB;
    cbtTransform frameA, frameB;
    int processed = 0, ended = 0;
};

static std::vector<Record> records;
static std::ofstream csv;
static int trial = 0;

void started(cbtPersistentManifold* const& m) {
    // Each convex triangle child in these fixtures emits just one point.
    if (m->getNumContacts() != 1)
        throw std::runtime_error("Expected a single contact per child");
    const auto& p = m->getContactPoint(0);
    const auto& fa = m->getBody0()->getWorldTransform();
    const auto& fb = m->getBody1()->getWorldTransform();

    // Reproduce cbtPersistentManifold::refreshContactPoints before
    // the engine can remove the point. Never change the live manifold.
    const auto a = fa(p.m_localPointA);
    const auto b = fb(p.m_localPointB);
    const auto d = (a - b).dot(p.m_normalWorldOnB);
    const auto v = b - (a - p.m_normalWorldOnB * d);
    records.push_back({m, &p, m->getContactBreakingThreshold(), p.getDistance(), d, v.dot(v),
                       p.m_localPointA, p.m_localPointB, p.m_normalWorldOnB,
                       p.m_positionWorldOnA, p.m_positionWorldOnB, fa, fb});
}

bool processed(cbtManifoldPoint& p, void*, void*) {
    for (auto& record : records) {
        if (record.point == &p) {
            ++record.processed;
            return true;
        }
    }
    throw std::runtime_error("Processed an unregistered point");
}

void ended(cbtPersistentManifold* const& m) {
    for (auto& record : records) {
        if (record.manifold == m) {
            ++record.ended;
            return;
        }
    }
    throw std::runtime_error("Ended an unregistered manifold");
}

void begin() {
    if (gContactStartedCallback || gContactProcessedCallback || gContactEndedCallback)
        throw std::runtime_error("Expected unused global Bullet contact callbacks");
    records.clear();
    if (++trial == 1) {
        csv.exceptions(std::ios::badbit | std::ios::failbit);
        csv.open("trace.csv");
        csv << std::setprecision(17)
            << "trial,ordinal,T,initial,refreshDistance,transverseSquared,processed,ended,reportMargin";
        for (auto name : {"localA", "localB", "normal", "worldA", "worldB"})
            for (char axis : {'x', 'y', 'z'})
                csv << ',' << name << axis;
        for (char id : {'A', 'B'}) {
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    csv << ",rotation" << id << i << j;
            for (char axis : {'x', 'y', 'z'})
                csv << ",origin" << id << axis;
        }
        csv << '\n';
    }
    gContactStartedCallback = started;
    gContactProcessedCallback = processed;
    gContactEndedCallback = ended;
}

void xyz(const cbtVector3& p) {
    csv << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void transform(const cbtTransform& f) {
    for (int i = 0; i < 3; ++i)
        xyz(f.getBasis()[i]);
    xyz(f.getOrigin());
}

void finish(double marginA, double marginB) {
    // Exclude teardown callbacks when the system clears its manifolds.
    gContactStartedCallback = nullptr;
    gContactProcessedCallback = nullptr;
    gContactEndedCallback = nullptr;
    int ordinal = 0;
    for (const auto& r : records) {
        csv << trial << ',' << ordinal++ << ',' << r.threshold << ',' << r.initial << ','
            << r.distance << ',' << r.lateral2 << ',' << r.processed << ',' << r.ended
            << ',' << marginA + marginB;
        xyz(r.localA);
        xyz(r.localB);
        xyz(r.normal);
        xyz(r.worldA);
        xyz(r.worldB);
        transform(r.frameA);
        transform(r.frameB);
        csv << '\n';
    }
    csv.flush();
}
}  // namespace trace
CPP

# Reuse the exact fixture source. Insert only the two measurement hooks
# around DoStepDynamics in the generated copy, and fail on fixture drift.
awk '
    /^cat .*\.cpp.*<<.*CPP/ { active=1; next }
    active && /^CPP$/ { active=0; next }
    active && /if\(!sys.DoStepDynamics/ {
        print "    trace::begin();"
        print
        print "    trace::finish(floor->GetCollisionModel()->GetSafeMargin(), body->GetCollisionModel()->GetSafeMargin());"
        hooks++
        next
    }
    active { print }
    END { if (active || hooks != 1) exit 1 }
' "$fixture" >> "$out/trace.cpp"

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/trace.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/trace"
(cd "$out" && ./trace > raw.csv)
