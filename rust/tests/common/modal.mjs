// Support shared by the replays of the modal solvers: complex vectors as [re, im] pairs, the reader
// of a fixture row, sparse products and the comparison of the span of eigenvectors per cluster.
export const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
export const dotc = (a, b) => a.reduce((s, x, i) => {
    const p = mul([x[0], -x[1]], b[i]);
    return [s[0] + p[0], s[1] + p[1]];
}, [0, 0]);
export const norm = a => Math.sqrt(a.reduce((s, x) => s + x[0] * x[0] + x[1] * x[1], 0));
export const frobenius = t => Math.sqrt(t.reduce((s, e) => s + e[2] * e[2], 0));

// Product of a triplet list with a complex vector, or of its transpose, with `rows` result entries.
export function times(triplets, x, rows, transposed = false) {
    const y = Array.from({ length: rows }, () => [0, 0]);
    for (const [i, j, v] of triplets) {
        const [r, c] = transposed ? [j, i] : [i, j];
        y[r][0] += v * x[c][0];
        y[r][1] += v * x[c][1];
    }
    return y;
}

// One comma-separated row of a fixture, read value by value.
export function reader(line) {
    const v = line.split(",").map(Number);
    let at = 0;
    const next = () => v[at++];
    return {
        next,
        sparse: () => Array.from({ length: next() }, () => [next(), next(), next()]),
        // The fixtures hold the angular frequencies (rad/s) that the C++ eigensolvers take; the module takes Hz.
        requests: () => Array.from({ length: next() }, () => [next(), next() / (2 * Math.PI)]),
        complex: count => Array.from({ length: count }, () => [next(), next()]),
        vectors: count => Array.from({ length: count }, () => Array.from({ length: next() }, () => [next(), next()])),
    };
}

// Relative residual of the constraints Cq u = 0, with the equation residual passed through.
export function constraintResidual(jacobian, constraints, u, equation) {
    const cu = times(jacobian, u, constraints);
    return [equation, norm(cu) / Math.max(norm(u) * frobenius(jacobian), 1e-300)];
}

// Largest fraction of a vector of `theirs` outside the span of the vectors of `ours` of its cluster
// (eigenvalues of `reference` within 1e-6 of the magnitude), for the first n entries.
export function worstSpan(reference, magnitude, ours, theirs, n) {
    let worst = { left: 0, start: 0, end: 0 };
    const remove = (w, basis) => basis.reduce((acc, b) => {
        const d = dotc(b, acc);
        return acc.map((z, i) => { const p = mul(d, b[i]); return [z[0] - p[0], z[1] - p[1]]; });
    }, w);
    for (let start = 0; start < reference.length;) {
        let end = start + 1;
        while (end < reference.length && Math.hypot(reference[end][0] - reference[start][0],
            reference[end][1] - reference[start][1]) <= 1e-6 * magnitude) end++;
        const basis = [];
        for (const x of ours.slice(start, end)) {
            const w = remove(remove(x.slice(0, n), basis), basis);
            const length = norm(w);
            basis.push(w.map(z => [z[0] / length, z[1] / length]));
        }
        for (const x of theirs.slice(start, end)) {
            const w = x.slice(0, n);
            const left = norm(remove(w, basis)) / norm(w);
            if (left > worst.left) worst = { left, start, end };
        }
        start = end;
    }
    return worst;
}

// Relative residual of (K + lambda M) u + Cq' mu = 0 and of Cq u = 0 for the vector [u; mu].
export function undampedResidual(sys, lambda, x) {
    const n = sys.size, u = x.slice(0, n), mu = x.slice(n);
    const ku = times(sys.stiffness, u, n), mu_u = times(sys.mass, u, n), mt = times(sys.jacobian, mu, n, true);
    const total = ku.map((k, i) => { const l = mul(lambda, mu_u[i]); return [k[0] + l[0] + mt[i][0], k[1] + l[1] + mt[i][1]]; });
    const scale = (frobenius(sys.stiffness) + Math.hypot(...lambda) * frobenius(sys.mass)) * norm(u) + frobenius(sys.jacobian) * norm(mu);
    return constraintResidual(sys.jacobian, sys.constraints, u, norm(total) / scale);
}

// Replay the rows of an undamped fixture with the Wasm solver `solve(system, options)`, with the
// declared tolerances of the native replay: eigenvalues within 100 tol, cluster subspaces within
// 1e4 tol plus 100 times the equation residual of Chrono's vectors, equations within 1e3 tol, and a
// rejected request (count -1) throws a RangeError. Returns the largest eigenvalue and subspace
// differences as fractions of these bounds.
export function replayUndamped(lines, solve, assert) {
    let worstValue = 0, worstVector = 0;
    for (const line of lines) {
        const row = reader(line);
        const id = row.next();
        row.next();
        const scale = row.next() !== 0, positionsOnly = row.next() !== 0, tol = row.next();
        const requests = row.requests();
        const n = row.next(), m = row.next();
        const system = { size: n, constraints: m, mass: row.sparse(), damping: row.sparse(), stiffness: row.sparse(), jacobian: row.sparse() };
        const count = row.next();
        const options = { requests, scaleConstraints: scale, positionsOnly, tolerance: tol };
        if (count < 0) {
            assert.throws(() => solve(system, options), RangeError, `case ${id}`);
            continue;
        }
        const result = solve(system, options);
        assert.equal(result.eigenvalues.length, count, `case ${id}`);
        const reference = row.complex(count);
        const vectors = row.vectors(count);
        const magnitude = Math.max(1e-300, ...reference.map(z => Math.hypot(...z)));
        result.eigenvalues.forEach((a, i) => {
            const d = Math.hypot(a[0] - reference[i][0], a[1] - reference[i][1]) / magnitude;
            worstValue = Math.max(worstValue, d / (100 * tol));
            assert.ok(d <= 100 * tol, `case ${id}`);
        });
        let theirs = 0;
        if (!positionsOnly) {
            result.eigenvalues.forEach((l, i) => {
                const [equation, constraint] = undampedResidual(system, l, result.vectors[i]);
                assert.ok(equation <= 1e3 * tol && constraint <= 1e3 * tol, `case ${id}: residuals ${equation} ${constraint}`);
            });
            theirs = Math.max(...reference.map((l, i) => undampedResidual(system, l, vectors[i])[0]));
        }
        const { left, start, end } = worstSpan(reference, magnitude, result.vectors, vectors, n);
        worstVector = Math.max(worstVector, left / (1e4 * tol + 100 * theirs));
        assert.ok(left <= 1e4 * tol + 100 * theirs, `case ${id}: cluster ${start}..${end} left ${left}`);
    }
    return { worstValue, worstVector };
}
