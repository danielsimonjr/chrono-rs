#!/usr/bin/env bash
# Usage: bash core-bezier.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# Columns: case, segment, local t, query XYZ, global t and Eval XYZ,
# segment Eval, EvalDer, EvalDer2 (XYZ), local projection t and XYZ,
# tracker endpoint flag, XYZ, curvature, then T, N, B (XYZ).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-bezier.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include "chrono/core/ChBezierCurve.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/core/ChFrame.h"
using namespace chrono;
using Points = std::vector<ChVector3d>;

// ChBezierCurve::ArchiveIn targets static const tolerances and omits
// m_closed. Read the same fields with Chrono into writable storage.
struct CurveFields {
    Points m_points, m_inCV, m_outCV;

    void ArchiveIn(ChArchiveIn& ar) {
        if (ar.VersionRead<ChBezierCurve>() != 0) throw std::runtime_error("version");
        size_t m_maxNumIters = 0;
        double m_sqrDistTol = 0, m_cosAngleTol = 0, m_paramTol = 0;
        ar >> CHNVP(m_points);
        ar >> CHNVP(m_inCV);
        ar >> CHNVP(m_outCV);
        ar >> CHNVP(m_maxNumIters);
        ar >> CHNVP(m_sqrDistTol);
        ar >> CHNVP(m_cosAngleTol);
        ar >> CHNVP(m_paramTol);
        if (m_maxNumIters != 50 || m_sqrDistTol != 1e-6 || m_cosAngleTol != 1e-4 || m_paramTol != 1e-5 ||
            m_points.size() < 2 || m_points.size() != m_inCV.size() || m_points.size() != m_outCV.size())
            throw std::runtime_error("invalid curve");
    }
};

void Print(const ChVector3d& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) return 1;
    std::cout << std::setprecision(17);
    const Points knots{{0,0,0},{1,1,.25},{2,-.25,.75},{3,1,0}};
    const Points explicitPts{{0,0,0},{2,1,.25},{1,2,.5}};
    const Points in{{-1,1,0},{1,1,.5},{2,2,.75}}, out{{1,0,.25},{3,1,.5},{0,2,0}};
    for (int id = 0; id < 6; ++id) {
        bool closed = id == 1 || id >= 4;
        const std::string path = std::string(argv[1]) + "/core-bezier-" + std::to_string(id) + ".json";
        if (argc == 3) {
            ChBezierCurve c(knots, closed);
            if (id == 2) c.setPoints(explicitPts, in, out);
            if (id == 3) c = ChBezierCurve(Points{{0,0,0},{2,0,1}});
            if (id == 4) c = ChBezierCurve(Points{{0,0,0},{1,0,0},{0,1,0},{0,.0005,0}}, true);
            if (id == 5) c = ChBezierCurve(explicitPts, in, out, true);
            std::ofstream file(path);
            file.exceptions(std::ios::failbit | std::ios::badbit);
            ChArchiveOutJSON archive(file);
            archive << CHNVP(c, "guide");
        }
        std::ifstream file(path);
        if (!file) throw std::runtime_error("missing curve");
        ChArchiveInJSON archive(file);
        CurveFields data;
        archive >> CHNVP(data, "guide");
        auto c = std::make_shared<ChBezierCurve>(knots, closed);
        c->setPoints(data.m_points, data.m_inCV, data.m_outCV);
        ChBezierCurveTracker tracker(c);
        tracker.Reset(c->GetPoint(0));
        const size_t n = c->GetNumSegments();
        auto trace = [&](size_t i, double t, ChVector3d loc) {
            std::cout << id << ',' << i << ',' << t;
            Print(loc);
            double global = (i+t)/n;
            std::cout << ',' << global;
            Print(c->Eval(global));
            Print(c->Eval(i,t));
            Print(c->EvalDer(i,t));
            Print(c->EvalDer2(i,t));
            double projection = .5;
            auto p = c->CalcClosestPoint(loc,i,projection);
            std::cout << ',' << projection;
            Print(p);
            ChFrame<> frame;
            double curvature;
            std::cout << ',' << tracker.CalcClosestPoint(loc,frame,curvature);
            Print(frame.GetPos());
            std::cout << ',' << curvature;
            Print(frame.GetRotMat().GetAxisX());
            Print(frame.GetRotMat().GetAxisY());
            Print(frame.GetRotMat().GetAxisZ());
            std::cout << '\n';
        };
        if (!closed) trace(0,0,c->GetPoint(0)-c->EvalDer(0,0)*.1);
        for (size_t i=0; i<n; ++i)
            for (double t : {.125,.375,.625,.875})
                trace(i,t,c->Eval(i,t)+ChVector3d(.007,-.01,.003));
        if (!closed) trace(n-1,1,c->GetPoint(n)+c->EvalDer(n-1,1)*.1);
    }
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" generate > "$out/cpp.csv"
sed -i 's/[[:blank:]]*$//' "$out"/core-bezier-{0..5}.json
awk -F, 'NF != 37 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 70) exit 1 }' "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/core_bezier.mjs" "$3" "$out" "$rewritten"
    fi
    "$tmp/reference" "$rewritten" > "$out/reloaded.csv"
    cmp "$out/cpp.csv" "$out/reloaded.csv"
fi
