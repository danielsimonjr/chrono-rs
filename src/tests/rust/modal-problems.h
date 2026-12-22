// Linear systems with constraints for the modal fixtures: (M, R, K, Cq) of n coordinates and m constraints.
// Each system is a closed formula of its id, so the fixtures stay small.
#pragma once
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChMatrix.h"

struct ModalSystem {
    chrono::ChSparseMatrix M, R, K, Cq;
};

inline void spring(chrono::ChSparseMatrix& K, int i, int j, double k) {
    K.coeffRef(i, i) += k;
    K.coeffRef(j, j) += k;
    K.coeffRef(i, j) -= k;
    K.coeffRef(j, i) -= k;
}

// Axial bar between two planar nodes, with the nodal coordinates (2*a, 2*a+1) and (2*b, 2*b+1).
inline void bar(chrono::ChSparseMatrix& K, int a, int b, double dx, double dy, double k) {
    const double l = std::hypot(dx, dy);
    const double d[2] = {dx / l, dy / l};
    for (int p = 0; p < 2; p++)
        for (int q = 0; q < 2; q++) {
            const double v = k * d[p] * d[q];
            K.coeffRef(2 * a + p, 2 * a + q) += v;
            K.coeffRef(2 * b + p, 2 * b + q) += v;
            K.coeffRef(2 * a + p, 2 * b + q) -= v;
            K.coeffRef(2 * b + p, 2 * a + q) -= v;
        }
}

// 0 free chain of 12 | 1 clamped chain of 9 | 2 free chain of 40 with SI units and varying properties |
// 3 two chains tied by a constraint | 4 free triangulated 3x3 grid | 5 grid pinned at a node | 6 grid pinned and supported |
// 7 free chain with a massless coordinate | 8 clamped chain of 15 with redundant constraints | 9 free chain of 150 |
// 10 ring of 24 masses | 11 two identical clamped chains of 10 | 12 clamped chain of 60 with a base excitation constraint pair
inline ModalSystem modal_system(int id) {
    using namespace chrono;
    int n = 0, m = 0;
    switch (id) {
        case 0: n = 12; break;
        case 1: n = 9; m = 1; break;
        case 2: n = 40; break;
        case 3: n = 11; m = 1; break;
        case 4: n = 18; break;
        case 5: n = 18; m = 2; break;
        case 6: n = 18; m = 3; break;
        case 7: n = 10; break;
        case 8: n = 15; m = 3; break;
        case 9: n = 150; break;
        case 10: n = 24; break;
        case 11: n = 20; m = 2; break;
        case 12: n = 60; m = 1; break;
    }
    ModalSystem s{ChSparseMatrix(n, n), ChSparseMatrix(n, n), ChSparseMatrix(n, n), ChSparseMatrix(m, n)};
    for (int i = 0; i < n; i++)
        s.M.coeffRef(i, i) = 1.0;
    auto chain = [&s](int first, int count, double mass, double k, bool ring) {
        for (int i = first; i < first + count; i++)
            s.M.coeffRef(i, i) = mass * (1 + 0.1 * std::sin(i));
        for (int i = first; i + 1 < first + count; i++)
            spring(s.K, i, i + 1, k * (1 + 0.05 * std::cos(i)));
        if (ring)
            spring(s.K, first, first + count - 1, k);
    };
    switch (id) {
        case 0: chain(0, 12, 1, 1, false); break;
        case 1: chain(0, 9, 1, 1, false); s.Cq.coeffRef(0, 0) = 1; break;
        case 2: chain(0, 40, 2.5, 1e6, false); break;
        case 3:
            chain(0, 5, 1, 1, false);
            chain(5, 6, 3, 40, false);
            s.Cq.coeffRef(0, 0) = 1; s.Cq.coeffRef(0, 5) = -1;
            break;
        case 4: case 5: case 6: {
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) {
                    const int a = 3 * i + j;
                    if (j < 2) bar(s.K, a, a + 1, 1, 0, 10);
                    if (i < 2) bar(s.K, a, a + 3, 0, 1, 10);
                    if (i < 2 && j < 2) bar(s.K, a, a + 4, 1, 1, 7);
                    s.M.coeffRef(2 * a, 2 * a) = s.M.coeffRef(2 * a + 1, 2 * a + 1) = 1 + 0.1 * a;
                }
            if (id >= 5) { s.Cq.coeffRef(0, 0) = 1; s.Cq.coeffRef(1, 1) = 1; }
            if (id == 6) s.Cq.coeffRef(2, 5) = 1;
            break;
        }
        case 7: chain(0, 10, 1, 1, false); s.M.coeffRef(4, 4) = 0; break;
        case 8:
            chain(0, 15, 1, 1, false);
            s.Cq.coeffRef(0, 0) = 1; s.Cq.coeffRef(1, 0) = 1; s.Cq.coeffRef(2, 0) = -3;
            break;
        case 9: chain(0, 150, 1, 1, false); break;
        case 10: chain(0, 24, 1, 1, true); break;
        case 11:
            chain(0, 10, 1, 1, false); chain(10, 10, 1, 1, false);


            s.Cq.coeffRef(0, 0) = 1; s.Cq.coeffRef(1, 10) = 1;
            break;
        case 12: chain(0, 60, 1, 1, false); s.Cq.coeffRef(0, 59) = 1; break;
    }
    if (id == 0 || id == 9 || id == 10 || id == 11) {  // uniform masses
        for (int i = 0; i < n; i++) s.M.coeffRef(i, i) = 1;
    }
    if (id == 10) {  // uniform ring: pairs of equal eigenvalues
        s.K.setZero();
        for (int i = 0; i < n; i++) spring(s.K, i, (i + 1) % n, 1);
    }
    if (id == 11) {  // identical chains: the same masses and springs
        s.K.setZero(); 
        for (int c = 0; c < 2; c++) for (int i = 0; i + 1 < 10; i++) spring(s.K, 10 * c + i, 10 * c + i + 1, 1);
    }
    // damping: Rayleigh part and a few dashpots to the ground
    s.R = 0.002 * s.K + 0.01 * s.M;
    for (int i = 0; i < n; i += 7)
        s.R.coeffRef(i, i) += 0.05;
    s.M.makeCompressed(); s.K.makeCompressed(); s.R.makeCompressed(); s.Cq.makeCompressed();
    return s;
}

inline void emit_sparse(const chrono::ChSparseMatrix& A) {
    int count = 0;
    for (int i = 0; i < A.outerSize(); i++)
        for (chrono::ChSparseMatrix::InnerIterator it(A, i); it; ++it)
            count++;
    std::cout << ',' << count;
    for (int i = 0; i < A.outerSize(); i++)
        for (chrono::ChSparseMatrix::InnerIterator it(A, i); it; ++it)
            std::cout << ',' << it.row() << ',' << it.col() << ',' << it.value();
}

// n, m, then M, R, K and Cq as counted triplet lists.
inline void emit_system(const ModalSystem& s) {
    std::cout << ',' << s.M.rows() << ',' << s.Cq.rows();
    emit_sparse(s.M);
    emit_sparse(s.R);
    emit_sparse(s.K);
    emit_sparse(s.Cq);
}

template <typename V>
void emit_vector(const V& v) {
    std::cout << ',' << v.size();
    for (int i = 0; i < v.size(); i++)
        std::cout << ',' << v(i);
}
