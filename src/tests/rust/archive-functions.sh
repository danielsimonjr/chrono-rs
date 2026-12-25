#!/usr/bin/env bash
# Usage: bash src/tests/rust/archive-functions.sh BUILD OUT
# ArchiveOut and ArchiveIn of the classes of chrono/functions (ChFunction*.h) against a
# shared Chrono_core build. Each class, as its default constructor makes it and with
# parameters set, is written through a std::shared_ptr by ChArchiveOutJSON and
# ChArchiveOutBinary, and read back by ChArchiveInJSON and ChArchiveInBinary. Each case
# runs in a child process, and each read in one more, since some of them crash.
#
# Headerless archive-laws.csv (the scalar laws), archive-graphs.csv (functions of
# functions), archive-position-laws.csv and archive-rotation-laws.csv; the first column
# is the kind:
#   json: case, line index, the line of the JSON text (tabs kept)
#   binary: case and the stream in hexadecimal
#   write: case and "ok", or why the class cannot be made or written
#   read: case, what is read (1 the JSON text, 2 the stream, 3 and 4 the same with the
#         version of the class itself, which ArchiveOut of two position classes leaves
#         out and ArchiveIn asks for), and "ok", the exception text or the signal
#   sample: case, what is sampled (0 the function written, else as read), the argument, and
#             GetVal, GetDer, GetDer2, GetDer3 of a ChFunction,
#             GetPos, GetLinVel, GetLinAcc of a ChFunctionPosition (x, y, z),
#             GetQuat, GetAngVel, GetAngAcc of a ChFunctionRotation
#   knots: case, what is read, and the numbers of knots written and read of a rotation
#          B-spline, whose knots the archive does not hold (it is not sampled: the
#          compiled class reads past the end of the knots)
#          (the archive of a SQUAD also holds p, which no constructor sets: 3 here)
#   refused: case, text replaced, replacement, and the exception text of the JSON reader
# Numbers have 17 significant digits.
# ChFunctionFillet3::Setup leaves seven entries of its matrix unset, so that malloc fills
# its blocks with zeros here (glibc: MALLOC_PERTURB_=255, without the thread cache, which
# hands out blocks unfilled). Any other value shows what else
# depends on memory that is not set: only the samples of ChFunctionFillet3 do.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-functions.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>
#include "chrono/functions/ChFunction.h"
#include "chrono/functions/ChFunctionPositionLine.h"
#include "chrono/functions/ChFunctionPositionSetpoint.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/functions/ChFunctionRotationAxis.h"
#include "chrono/functions/ChFunctionRotationBSpline.h"
#include "chrono/functions/ChFunctionRotationSQUAD.h"
#include "chrono/functions/ChFunctionRotationSetpoint.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;
using std::make_shared;
using std::shared_ptr;

static void row(const std::vector<double>& v) {
    for (double x : v)
        std::printf(",%.17g", x);
    std::printf("\n");
}
static void add(std::vector<double>& v, const ChVector3d& a) {
    v.insert(v.end(), {a.x(), a.y(), a.z()});
}
static std::vector<double> sample(ChFunction& f, double x) {
    return {x, f.GetVal(x), f.GetDer(x), f.GetDer2(x), f.GetDer3(x)};
}
static std::vector<double> sample(ChFunctionPosition& f, double x) {
    std::vector<double> v{x};
    add(v, f.GetPos(x));
    add(v, f.GetLinVel(x));
    add(v, f.GetLinAcc(x));
    return v;
}
static std::vector<double> sample(ChFunctionRotation& f, double x) {
    ChQuaterniond q = f.GetQuat(x);
    std::vector<double> v{x, q.e0(), q.e1(), q.e2(), q.e3()};
    add(v, f.GetAngVel(x));
    add(v, f.GetAngAcc(x));
    return v;
}
static const double points[] = {0.125, 0.4375, 0.75, 1.5};

template <class T>
static void samples(const std::string& name, int what, T& f) {
    for (double x : points) {
        std::vector<double> v = sample(f, x);
        std::printf("sample,%s,%d", name.c_str(), what);
        row(v);
    }
}

// Run `body` in a child process: "ok", the text of what it throws, or the signal.
template <class F>
static std::string outcome(F body) {
    int fd[2];
    if (pipe(fd))
        std::exit(1);
    pid_t child = fork();
    if (child == 0) {
        std::string text = "ok";
        try {
            body();
        } catch (const std::exception& e) {
            text = e.what();
        } catch (const std::string& e) {
            text = e;
        } catch (const char* e) {
            text = e;
        } catch (...) {
            text = "unknown exception";
        }
        if (write(fd[1], text.data(), text.size()) < 0)
            std::exit(1);
        _exit(0);
    }
    close(fd[1]);
    std::string text;
    char buffer[256];
    for (ssize_t n; (n = read(fd[0], buffer, sizeof buffer)) > 0;)
        text.append(buffer, n);
    close(fd[0]);
    int status = 0;
    waitpid(child, &status, 0);
    if (WIFSIGNALED(status))
        text = "signal " + std::to_string(WTERMSIG(status));
    for (char& c : text)
        if (c == '\n')
            c = ' ';
    return text;
}

template <class In, class T>
static shared_ptr<T> parse(const std::string& text) {
    std::stringstream ss(text);
    In ar(ss);
    shared_ptr<T> fun;
    ar >> CHNVP(fun);
    return fun;
}

template <class T, class In>
static void load(const std::string& name, int what, const std::string& text, const shared_ptr<T>& original) {
    std::string result = outcome([&] {
        auto fun = parse<In, T>(text);
        auto was = std::dynamic_pointer_cast<ChFunctionRotationBSpline>(original);
        if (auto spline = std::dynamic_pointer_cast<ChFunctionRotationBSpline>(fun))
            std::printf("knots,%s,%d,%d,%d\n", name.c_str(), what, (int)was->Knots().size(), (int)spline->Knots().size());
        else
            samples(name, what, *fun);
    });
    std::printf("read,%s,%d,%s\n", name.c_str(), what, result.c_str());
}

template <class T>
static void refused(const std::string& name, const std::string& json) {
    for (auto [from, to] : std::initializer_list<std::pair<const char*, const char*>>{
             {"\"ChFunction", "\"ChFunctionNone"},
             {"\"_object_ID\"", "\"_object\""},
             {"\"fun\"", "\"function\""},
             {"\"m_", "\"n_"},
             {"\"m_ampl\"\t: ", "\"m_ampl\"\t: \"text\", \"rest\"\t: "}}) {
        std::string text = json;
        size_t at = text.find(from);
        if (at == std::string::npos)
            continue;
        text.replace(at, std::strlen(from), to);
        std::string result = outcome([&] { parse<ChArchiveInJSON, T>(text); });
        std::string one = from, two = to;
        for (std::string* w : {&one, &two})
            for (char& c : *w)
                if (c == '\t')
                    c = '~';
        std::printf("refused,%s,%s,%s,%s\n", name.c_str(), one.c_str(), two.c_str(), result.c_str());
    }
}

static std::vector<std::string> names;
template <class T, class Make>
static void show(const std::string& name, Make make) {
    names.push_back(name);
    std::string result = outcome([&] {
        shared_ptr<T> fun = make();
        std::stringstream out, stream;
        {
            ChArchiveOutJSON ar(out);
            ar << CHNVP(fun);
        }
        {
            ChArchiveOutBinary ar(stream);
            ar << CHNVP(fun);
        }
        std::string json = out.str(), binary = stream.str();
        if (auto squad = std::dynamic_pointer_cast<ChFunctionRotationSQUAD>(fun)) {
            // No constructor sets p, so that the archive holds an uninitialized int: 3 here.
            size_t at = json.find("\"p\"\t: ") + 6;
            json.replace(at, json.find(',', at) - at, "3");
            // typ, the class name, oID and the number, two versions, the count of the
            // rotations, their version and four numbers each.
            size_t p = 8 + 3 + 8 + 23 + 8 + 3 + 8 + 2 * 4 + 8 + 4 + 32 * squad->Rotations().size();
            binary.replace(p, 4, std::string("\3\0\0\0", 4));
        }
        std::istringstream in(json);
        std::string line;
        for (int k = 0; std::getline(in, line); ++k)
            std::printf("json,%s,%d,%s\n", name.c_str(), k, line.c_str());
        std::printf("binary,%s,", name.c_str());
        for (unsigned char c : binary)
            std::printf("%02x", c);
        std::printf("\n");
        // ChFunctionIntegral() leaves its table uninitialized; ArchiveIn computes it.
        if (name != "integral-default")
            samples(name, 0, *fun);
        load<T, ChArchiveInJSON>(name, 1, json, fun);
        load<T, ChArchiveInBinary>(name, 2, binary, fun);
        if (name == "ramp" || name == "sine" || name == "repeat" || name == "position-xyz" || name == "rotation-axis")
            refused<T>(name, json);
        std::string type = ChClassFactory::GetClassTagName(typeid(*fun));
        size_t at = json.find("\t\t\"_version_N6chrono18ChFunctionPositionE\"");
        if (at != std::string::npos && json.find("_version_" + type) == std::string::npos) {
            json.insert(at, "\t\t\"_version_" + type + "\"\t: 0,\n");
            // typ and the class name, oID and the number: strings of a size_t and the text.
            binary.insert(8 + 3 + 8 + type.size() + 8 + 3 + 8, std::string(4, '\0'));
            load<T, ChArchiveInJSON>(name, 3, json, fun);
            load<T, ChArchiveInBinary>(name, 4, binary, fun);
        }
    });
    std::printf("write,%s,%s\n", name.c_str(), result.c_str());
}
#define FUN(name, ...) show<ChFunction>(name, [&]() -> shared_ptr<ChFunction> { __VA_ARGS__ })
#define POS(name, ...) show<ChFunctionPosition>(name, [&]() -> shared_ptr<ChFunctionPosition> { __VA_ARGS__ })
#define ROT(name, ...) show<ChFunctionRotation>(name, [&]() -> shared_ptr<ChFunctionRotation> { __VA_ARGS__ })

#define MAKE(kind, name, ...) kind(name, return make_shared<__VA_ARGS__>();)

static shared_ptr<ChFunctionRamp> ramp;
static shared_ptr<ChFunctionSine> sine;
static shared_ptr<ChFunctionPoly> poly;

static void laws() {
    MAKE(FUN, "const-default", ChFunctionConst);
    FUN("const", return make_shared<ChFunctionConst>(-2.75););
    MAKE(FUN, "ramp-default", ChFunctionRamp);
    FUN("ramp", return ramp;);
    MAKE(FUN, "sine-default", ChFunctionSine);
    FUN("sine", return sine;);
    MAKE(FUN, "poly-default", ChFunctionPoly);
    FUN("poly", return poly;);
    MAKE(FUN, "poly23-default", ChFunctionPoly23);
    FUN("poly23", return make_shared<ChFunctionPoly23>(2.5, 0.25, 1.75););
    MAKE(FUN, "poly345-default", ChFunctionPoly345);
    FUN("poly345", return make_shared<ChFunctionPoly345>(-1.5, 1.25););
    MAKE(FUN, "cycloidal-default", ChFunctionCycloidal);
    FUN("cycloidal", return make_shared<ChFunctionCycloidal>(1.75, 1.25););
    MAKE(FUN, "constacc-default", ChFunctionConstAcc);
    FUN("constacc", return make_shared<ChFunctionConstAcc>(2.0, 0.25, 0.625, 1.25););
    MAKE(FUN, "fillet3-default", ChFunctionFillet3);
    FUN("fillet3", auto f = make_shared<ChFunctionFillet3>(); f->SetStartVal(0.5); f->SetEndVal(-1);
        f->SetStartDer(0.75); f->SetEndDer(2); f->SetWidth(1.25); f->Setup(); return f;);
    FUN("sinestep", return make_shared<ChFunctionSineStep>(ChVector2d(0.25, -1), ChVector2d(1.25, 2)););
    MAKE(FUN, "constjerk-default", ChFunctionConstJerk);
    FUN("constjerk", return make_shared<ChFunctionConstJerk>(0.5, 3.5, 2.5, 5.0, 25.0););
    // Speeds that differ at the ends, so that Ta and Td, Tj1 and Tj2, and the accelerations differ.
    FUN("constjerk-general", bool feasible = false;
        auto f = make_shared<ChFunctionConstJerk>(feasible, 0.5, 3.5, 0.25, 2.375, 2.5, 5.0, 25.0);
        if (!feasible) throw std::invalid_argument("not feasible"); return f;);
    FUN("constjerk-back", bool feasible = false;
        auto f = make_shared<ChFunctionConstJerk>(feasible, 1.5, -0.5, -0.875, 0.0, 1.0, 3.0, 8.0);
        if (!feasible) throw std::invalid_argument("not feasible"); return f;);
    FUN("bspline", ChVectorDynamic<> c(6); c << 0, 1, -0.5, 2, 1, 0.25; ChVectorDynamic<> k(10);
        k << 0, 0, 0, 0, 0.5, 1.25, 2, 2, 2, 2; return make_shared<ChFunctionBSpline>(3, c, &k););
    FUN("bspline-uniform", ChVectorDynamic<> c(6); c << 0, 1, -0.5, 2, 1, 0.25;
        return make_shared<ChFunctionBSpline>(2, c););
    MAKE(FUN, "interp-default", ChFunctionInterp);
    for (bool extrapolate : {false, true})
        FUN(extrapolate ? "interp-extrapolate" : "interp", auto f = make_shared<ChFunctionInterp>();
            f->AddPoint(1, -2); f->AddPoint(0.25, 0.5); f->AddPoint(0.5, 3.25); f->SetExtrapolate(extrapolate);
            return f;);
    MAKE(FUN, "setpoint-default", ChFunctionSetpoint);
    FUN("setpoint", auto f = make_shared<ChFunctionSetpoint>(); f->SetSetpointAndDerivatives(1.25, -0.5, 3); return f;);
}

static void graphs() {
    MAKE(FUN, "mirror-default", ChFunctionMirror);
    FUN("mirror", auto f = make_shared<ChFunctionMirror>(); f->SetOperandFunction(poly); f->SetMirrorAxis(0.625);
        return f;);
    MAKE(FUN, "repeat-default", ChFunctionRepeat);
    FUN("repeat", return make_shared<ChFunctionRepeat>(sine, 0.25, 0.5, 0.125););
    MAKE(FUN, "operator-default", ChFunctionOperator);
    for (auto [name, op] : std::initializer_list<std::pair<const char*, ChFunctionOperator::OpType>>{
             {"operator-add", ChFunctionOperator::ADD}, {"operator-sub", ChFunctionOperator::SUB},
             {"operator-mul", ChFunctionOperator::MUL}, {"operator-div", ChFunctionOperator::DIV},
             {"operator-pow", ChFunctionOperator::POW}, {"operator-max", ChFunctionOperator::MAX},
             {"operator-min", ChFunctionOperator::MIN}, {"operator-modulo", ChFunctionOperator::MODULO},
             {"operator-fabs", ChFunctionOperator::FABS}, {"operator-funct", ChFunctionOperator::FUNCT}}) {
        auto type = op;
        FUN(name, auto f = make_shared<ChFunctionOperator>(); f->SetOperationType(type);
            f->SetFirstOperandFunction(type == ChFunctionOperator::POW ? shared_ptr<ChFunction>(ramp) : sine);
            f->SetSecondOperandFunction(type == ChFunctionOperator::POW ? shared_ptr<ChFunction>(poly) : ramp);
            return f;);
    }
    // Shared operands: one node of the graph is written once.
    FUN("operator-shared", auto product = make_shared<ChFunctionOperator>();
        product->SetOperationType(ChFunctionOperator::MUL); product->SetFirstOperandFunction(ramp);
        product->SetSecondOperandFunction(ramp); auto sum = make_shared<ChFunctionOperator>();
        sum->SetFirstOperandFunction(product); sum->SetSecondOperandFunction(product); return sum;);
    MAKE(FUN, "derivative-default", ChFunctionDerivative);
    FUN("derivative", auto f = make_shared<ChFunctionDerivative>(); f->SetOperandFunction(sine); return f;);
    FUN("derivative-2", auto f = make_shared<ChFunctionDerivative>(); f->SetOperandFunction(poly); f->SetOrder(2);
        return f;);
    MAKE(FUN, "integral-default", ChFunctionIntegral);
    FUN("integral", auto f = make_shared<ChFunctionIntegral>(); f->SetIntegrandFunction(sine); f->SetOffsetVal(0.375);
        f->SetNumSamples(33); f->SetInterval(0, 1.25); f->Setup(); return f;);
}

static void position() {
    MAKE(POS, "position-xyz-default", ChFunctionPositionXYZFunctions);
    POS("position-xyz", auto f = make_shared<ChFunctionPositionXYZFunctions>(); f->SetFunctionX(ramp);
        f->SetFunctionY(sine); f->SetFunctionZ(poly); return f;);
    POS("position-xyz-shared", auto f = make_shared<ChFunctionPositionXYZFunctions>(); f->SetFunctionX(ramp);
        f->SetFunctionY(sine); f->SetFunctionZ(ramp); return f;);
    MAKE(POS, "position-line-default", ChFunctionPositionLine);
    POS("position-line", auto f = make_shared<ChFunctionPositionLine>(
            make_shared<ChLineSegment>(ChVector3d(1, 2, 3), ChVector3d(-1, 0.5, 4)));
        f->SetSpaceFunction(sine); return f;);
    MAKE(POS, "position-setpoint-default", ChFunctionPositionSetpoint);
    for (auto [name, mode] : std::initializer_list<std::pair<const char*, ChFunctionPositionSetpoint::eChSetpointMode>>{
             {"position-setpoint-zoh", ChFunctionPositionSetpoint::ZERO_ORDER_HOLD},
             {"position-setpoint-foh", ChFunctionPositionSetpoint::FIRST_ORDER_HOLD},
             {"position-setpoint-soh", ChFunctionPositionSetpoint::SOH},
             {"position-setpoint-override", ChFunctionPositionSetpoint::OVERRIDE}}) {
        auto type = mode;
        POS(name, auto f = make_shared<ChFunctionPositionSetpoint>();
            f->SetSetpointAndDerivatives(ChVector3d(1, -2, 0.5), ChVector3d(0.25, 0.5, -1), ChVector3d(2, 0, 1));
            f->SetMode(type); return f;);
    }
}

static void rotation() {
    MAKE(ROT, "rotation-abc-default", ChFunctionRotationABCFunctions);
    for (auto [name, set] : std::initializer_list<std::pair<const char*, RotRepresentation>>{
             {"rotation-abc-zxz", RotRepresentation::EULER_ANGLES_ZXZ},
             {"rotation-abc-zxy", RotRepresentation::CARDAN_ANGLES_ZXY},
             {"rotation-abc-zyx", RotRepresentation::CARDAN_ANGLES_ZYX},
             {"rotation-abc-xyz", RotRepresentation::CARDAN_ANGLES_XYZ}}) {
        auto type = set;
        ROT(name, auto f = make_shared<ChFunctionRotationABCFunctions>(); f->SetRotationRepresentation(type);
            f->SetFunctionAngleA(sine); f->SetFunctionAngleB(ramp); f->SetFunctionAngleC(poly); return f;);
    }
    MAKE(ROT, "rotation-axis-default", ChFunctionRotationAxis);
    ROT("rotation-axis", auto f = make_shared<ChFunctionRotationAxis>(); f->SetFunctionAngle(sine);
        f->SetAxis(ChVector3d(0.6, 0, 0.8)); return f;);
    std::vector<ChQuaterniond> q;
    for (int k = 0; k < 5; ++k)
        q.push_back(QuatFromAngleAxis(0.4 * k - 0.3, ChVector3d(1, 0.5 * k, -0.25).GetNormalized()));
    MAKE(ROT, "rotation-bspline-default", ChFunctionRotationBSpline);
    ROT("rotation-bspline", return make_shared<ChFunctionRotationBSpline>(3, q););
    ROT("rotation-bspline-closed", auto f = make_shared<ChFunctionRotationBSpline>(2, q);
        f->SetSpaceFunction(make_shared<ChFunctionRamp>(0.0625, 0.5)); f->SetClosed(true); return f;);
    ROT("rotation-bspline-knots", ChVectorDynamic<> k(8); k << 0, 0, 0, 0.2, 0.7, 1, 1, 1;
        return make_shared<ChFunctionRotationBSpline>(2, q, &k););
    MAKE(ROT, "rotation-squad-default", ChFunctionRotationSQUAD);
    ROT("rotation-squad", return make_shared<ChFunctionRotationSQUAD>(q););
    ROT("rotation-squad-closed", auto f = make_shared<ChFunctionRotationSQUAD>(q);
        f->SetSpaceFunction(make_shared<ChFunctionRamp>(0.0625, 0.5)); f->SetClosed(true); return f;);
    ROT("rotation-squad-knots", ChVectorDynamic<> k(5); k << 0, 0.2, 0.3, 0.7, 1;
        return make_shared<ChFunctionRotationSQUAD>(q, &k););
    MAKE(ROT, "rotation-setpoint-default", ChFunctionRotationSetpoint);
    for (auto [name, mode] : std::initializer_list<std::pair<const char*, ChFunctionRotationSetpoint::eChSetpointMode>>{
             {"rotation-setpoint-zoh", ChFunctionRotationSetpoint::ZERO_ORDER_HOLD},
             {"rotation-setpoint-foh", ChFunctionRotationSetpoint::FIRST_ORDER_HOLD},
             {"rotation-setpoint-override", ChFunctionRotationSetpoint::OVERRIDE}}) {
        auto type = mode;
        ROT(name, auto f = make_shared<ChFunctionRotationSetpoint>();
            f->SetSetpointAndDerivatives(QuatFromAngleAxis(0.75, ChVector3d(0, 0.6, 0.8)), ChVector3d(0.25, 0.5, -1),
                                         ChVector3d(2, 0, 1));
            f->SetMode(type); return f;);
    }
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    ramp = make_shared<ChFunctionRamp>(0.25, 1.5);
    sine = make_shared<ChFunctionSine>(1.5, 0.75, -0.25, 0.5);
    poly = make_shared<ChFunctionPoly>();
    poly->SetCoefficients({0.5, -1.25, 0.75, 0.125});
    std::string family = argc > 1 ? argv[1] : "";
    size_t cases = 0;
    if (family == "laws")
        laws(), cases = 30;
    else if (family == "graphs")
        graphs(), cases = 21;
    else if (family == "position-laws")
        position(), cases = 10;
    else if (family == "rotation-laws")
        rotation(), cases = 19;
    // Every case ran to its write row.
    std::fprintf(stderr, "%s: %zu cases\n", family.c_str(), names.size());
    return names.size() == cases && cases ? 0 : 1;
}
CPP

"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/probe.cpp" -L"$build/lib" -lChrono_core \
    -Wl,-rpath,"$build/lib" -o "$tmp/probe"
for family in laws graphs position-laws rotation-laws; do
    GLIBC_TUNABLES=glibc.malloc.tcache_count=0 MALLOC_PERTURB_=${MALLOC_PERTURB_:-255} "$tmp/probe" "$family" > "$tmp/$family.csv"
    cp "$tmp/$family.csv" "$out/archive-$family.csv"
done
