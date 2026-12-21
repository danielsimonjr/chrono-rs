import assert from "node:assert/strict";

export const dt = 1 / 128;
export function checkStep(rows, line, id, step, state) {
    const count = id < 2 ? 1 : 2;
    assert.equal(state.bodies.length, count + 1);
    assert.equal(state.time, step * dt);
    assert.equal(state.torques.length, count);
    for (const [index, body] of state.bodies.entries()) {
        const row = rows[line++];
        assert.equal(row.length, 19);
        assert.deepEqual(row.slice(0, 4), [id, step, index, state.time]);
        const values = [...body.position, ...body.rotation, ...body.velocity, ...body.angularVelocity,
            state.torques[0], state.torques[1] ?? 0];
        for (const [field, value] of values.entries()) {
            const expected = row[4 + field];
            assert.ok(Math.abs(value - expected) < 1e-10,
                "row " + line + ", column " + (4 + field) + " got " + value + " expected " + expected);
        }
    }
    return line;
}
