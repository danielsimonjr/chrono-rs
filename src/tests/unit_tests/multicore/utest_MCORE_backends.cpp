// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by the BSD-style license in LICENSE.
// =============================================================================
//
// Also compiled by src/tests/rust/multicore-regression.sh against each backend.
// Keep real3.h first to exercise the public three-argument Sort overload.

#include "chrono/multicore_math/real3.h"
#include "chrono/multicore_math/matrix.h"
#if defined(USE_AVX)
    #include "chrono/multicore_math/simd_avx.h"
#elif defined(USE_SSE)
    #include "chrono/multicore_math/simd_sse.h"
#else
    #include "chrono/multicore_math/simd_non.h"
#endif

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <new>

using namespace chrono;

namespace {

// Keep all checks active in release builds, including the standalone consumer.
#define CHECK_RESULT(condition)                                                      \
    do {                                                                             \
        if (!(condition)) {                                                          \
            std::cerr << __FILE__ << ':' << __LINE__ << ": " #condition << std::endl; \
            std::exit(EXIT_FAILURE);                                                 \
        }                                                                            \
    } while (false)

bool Same(real a, real b) {
    return a == b && std::signbit(a) == std::signbit(b);
}

void CheckSubtraction() {
    const real4 a(10, 20, 30, 40);
    for (const auto& b : {real4(1, 2, 3, 4), real4(-1, -2, 3, -4), a}) {
        const real3 xyz(b.x, b.y, b.z);
        const real4 difference = a - b;
        const quaternion q = simd::Sub(quaternion(a.x, a.y, a.z, a.w), quaternion(b.x, b.y, b.z, b.w));
        const real4 mixed = simd::Sub(a, xyz);
#if defined(USE_AVX) || defined(USE_SSE)
        const real4 scalar = a - b.y;
#else
        const real4 scalar = simd::Sub(a, b.y);
#endif
        for (int i = 0; i < 4; ++i) {
            CHECK_RESULT(difference[i] == a[i] - b[i]);
            CHECK_RESULT(q[i] == a[i] - b[i]);
            CHECK_RESULT(mixed[i] == (i == 3 ? a.w : a[i] - b[i]));
            CHECK_RESULT(scalar[i] == a[i] - b.y);
        }
    }
}

void CheckRounding() {
    const int original = std::fegetround();
    for (int mode : {FE_TONEAREST, FE_DOWNWARD, FE_UPWARD, FE_TOWARDZERO}) {
        CHECK_RESULT(std::fesetround(mode) == 0);
        for (real sign : {real(1), real(-1)}) {
            for (int i = 0; i < 4; ++i) {
                const real tie = real(i) + real(0.5);
                const real3 rounded = Round(real3(sign * std::nextafter(tie, real(0)), sign * tie, sign * std::nextafter(tie, real(4))));
                CHECK_RESULT(Same(rounded.x, sign * i));
                CHECK_RESULT(Same(rounded.y, sign * (i + i % 2)));
                CHECK_RESULT(Same(rounded.z, sign * (i + 1)));
            }
        }
        CHECK_RESULT(Round(real3(-3.25, 5.75, 1)) == real3(-3, 6, 1));
        CHECK_RESULT(std::signbit(Round(real3(-0.0)).x));
    }
    CHECK_RESULT(std::fesetround(original) == 0);
}

void CheckSortAndReductions() {
    for (auto v : {std::array<real, 3>{-7, 2, 5}, {-4, -4, 1}, {-0.0, 0.0, 0.0}, {0.0, -0.0, -0.0}}) {
        do {
            auto sorted = v;
            Sort(sorted[0], sorted[1], sorted[2]);
            auto control = v;
            Sort<real>(control[0], control[1], control[2]);
            CHECK_RESULT(std::is_sorted(sorted.begin(), sorted.end()));
            for (int i = 0; i < 3; ++i)
                CHECK_RESULT(Same(sorted[i], control[i]));
            for (int pad : {-100, 100}) {
                real3 a(v[0], v[1], v[2]);
                a[3] = real(pad);
                CHECK_RESULT(Same(Min(a), *std::min_element(v.begin(), v.end())));
                CHECK_RESULT(Same(Max(a), *std::max_element(v.begin(), v.end())));
            }
        } while (std::next_permutation(v.begin(), v.end()));
    }
}

void CheckEquality() {
#if defined(USE_AVX)
    auto check = [](const real3& a, const real3& b) {
        CHECK_RESULT(simd::IsEqual(a, b) == (a.x == b.x && a.y == b.y && a.z == b.z));
    };
    const real3 value(0.5, -0.5, 2.5);
    check(value, value);
    for (int lane = 0; lane < 4; ++lane) {
        auto other = value;
        other[lane] = std::nextafter(other[lane], real(3));
        check(value, other);
        other[lane] = std::numeric_limits<real>::quiet_NaN();
        check(other, other);
    }
    const auto inf = std::numeric_limits<real>::infinity();
    check(real3(0, -inf, inf), real3(-0.0, -inf, inf));
    check(real3(inf), real3(-inf));
#endif
}

void CheckClamp() {
    CHECK_RESULT(Clamp(real3(2, 0, 0), 4) == real3(2, 0, 0));
    CHECK_RESULT(Clamp(real3(0.5, 0, 0), real(0.25)) == real3(0.25, 0, 0));
    CHECK_RESULT(Clamp(real3(0), 0) == real3(0));
    CHECK_RESULT(Clamp(real3(0), 1) == real3(0));
    const real3 v(3, -4, 0);
    CHECK_RESULT(Clamp(v, 0) == real3(0));
    CHECK_RESULT(Clamp(v, 5) == v);
    CHECK_RESULT(Clamp(v, std::nextafter(real(5), real(6))) == v);
    CHECK_RESULT(!(Clamp(v, std::nextafter(real(5), real(0))) == v));
    CHECK_RESULT(Clamp(v, -1) == v);
    CHECK_RESULT(Clamp(real3(real(1e10), 0, 0), CH_REAL_MIN) == real3(CH_REAL_MIN, 0, 0));
    CHECK_RESULT(Clamp(v, std::numeric_limits<real>::infinity()) == v);
    CHECK_RESULT(Clamp(v, std::numeric_limits<real>::quiet_NaN()) == v);
    CHECK_RESULT(Clamp(v, real3(-1), real3(2)) == real3(2, -1, 0));

    // A normal scale must retain small coordinates even if dividing them by peak would underflow.
    const real peak = std::ldexp(real(1), std::numeric_limits<real>::max_exponent - 1);
    const real minor = std::ldexp(real(1), -100);
    CHECK_RESULT(Clamp(real3(peak, -minor, 0), peak / 2) == real3(peak / 2, -minor / 2, 0));

    const real tiny = std::numeric_limits<real>::denorm_min();
    CHECK_RESULT(Clamp(real3(real(1e10), 0, 0), tiny) == real3(tiny, 0, 0));
    for (real x : {real(1e10), real(0.125), 2 * tiny}) {
        for (real limit : {tiny, 3 * tiny, 11 * tiny}) {
            const real3 output = Clamp(real3(x, -x, x), limit);
            CHECK_RESULT(std::hypot(output.x / limit, output.y / limit, output.z / limit) <= 1);
            if (limit == tiny)
                CHECK_RESULT(output == real3(0));
        }
    }

    // Input length is 5 * scale, including cases where this length overflows.
    for (real scale : {real(1), CH_REAL_MAX / 4, CH_REAL_MIN, std::sqrt(CH_REAL_MIN) / 32}) {
        const real3 input(3 * scale, -4 * scale, 0);
        const real bound = 2 * scale;
        const real3 output = Clamp(input, bound);
        CHECK_RESULT(std::abs(output.x / bound - real(0.6)) <= 4 * CH_REAL_EPSILON);
        CHECK_RESULT(std::abs(output.y / bound + real(0.8)) <= 4 * CH_REAL_EPSILON);
        CHECK_RESULT(output.z == 0);
        CHECK_RESULT(std::hypot(output.x / bound, output.y / bound) <= 1 + 4 * CH_REAL_EPSILON);
    }
}

void CheckMatrix() {
    for (const auto& q : {quaternion(1, 0, 0, 0), quaternion(0.5, 0.5, 0.5, 0.5), quaternion(1, 2, -3, 4)}) {
        for (int seed : {0, 2, -19}) {
            real poison[12] = {};
            poison[3] = real(seed);
            poison[7] = real(seed + 1);
            poison[11] = real(seed + 2);
            alignas(Mat33) unsigned char storage[sizeof(Mat33)];
            static_assert(sizeof(storage) == sizeof(poison));
            std::memcpy(storage, poison, sizeof(storage));
            const Mat33& matrix = *new (storage) Mat33(q);
            const real3 u = q.vect();
            // Independent form of the quaternion formula, also for non-unit inputs.
            const Mat33 expected = Mat33(1 - 2 * Dot(u)) + 2 * OuterProduct(u, u) + (2 * q.w) * SkewSymmetric(u);
            real sum = 0;
            for (int j = 0; j < 3; ++j) {
                CHECK_RESULT(matrix[4 * j + 3] == 0);
                CHECK_RESULT(matrix.col(j) == expected.col(j));
                sum += Dot(expected.col(j));
            }
            CHECK_RESULT(InnerProduct(matrix, matrix) == sum);
            CHECK_RESULT(DoubleDot(matrix, matrix) == sum);
        }
    }
    CHECK_RESULT(LargestColumnNormalized(Mat33(real3(5, 1, 2))) == real3(1, 0, 0));
    CHECK_RESULT(LargestColumnNormalized(Mat33(real3(1, 5, 2))) == real3(0, 1, 0));
    CHECK_RESULT(LargestColumnNormalized(Mat33(real3(1, 2, 5))) == real3(0, 0, 1));
}

}  // namespace

int main() {
    CheckSubtraction();
    CheckRounding();
    CheckSortAndReductions();
    CheckEquality();
    CheckClamp();
    CheckMatrix();
    return 0;
}
