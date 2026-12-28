// SolidFEATire with the same HMMWV and moving one-cell probes as solid_tire.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSolidFeaTire } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const read = name => readFile(new URL("../../data/vehicle/hmmwv/tire/" + name, import.meta.url), "utf8");
const json = await read("HMMWV_SolidFEATire.json");
const inp = await read("HMMWV_lugged_coarse.inp");
const cell = `*NODE
30,0,1,0
10,0,0,0
40,0,0,1
20,1,0,0
*ELEMENT,TYPE=C3D4
1,10,20,30,40
*NSET,NSET=BC_INT
10,20,30
*NSET,NSET=BC_CONN
40,20`;
const single = await createSolidFeaTire(module, json, cell, {
    position: [1, 2, 3], velocity: [4, 5, 6], angularVelocity: [0, 0, 2], contact: "cloud", radius: 0.01,
});
assert.equal(single.templateName, "SolidFEATire");
assert.deepEqual([single.tireRadius, single.rimRadius, single.width, single.defaultPressure], [0.7, 0.4, 0.3, 10000]);
assert.deepEqual(single.continuum, { young: 16e6, poisson: 0.4, damping: 0.004, density: 1000 });
assert.equal(single.material.friction, Math.fround(0.3));
assert.deepEqual(single.internal, [0, 1, 2]);
assert.deepEqual(single.connected, [3, 1]);
assert.deepEqual(single.tetrahedra, [[3, 1, 2, 0]]);
assert.deepEqual(single.nodes[1], { position: [1, 3, 3], velocity: [2, 5, 6] });
assert.deepEqual(single.cloud, [0, 1, 2, 3]);
assert.deepEqual(single.rimLinks, [{ node: 3, position: [0, 0, 1] }, { node: 1, position: [0, 1, 0] }]);
for (const field of ["BC_INT", "BC_CONN"])
    await assert.rejects(createSolidFeaTire(module, json, cell.replace(field, "OTHER")), RangeError);
await assert.rejects(createSolidFeaTire(module, json.replace("0.016e9", "-1"), cell), RangeError);
for (const compiledQuirks of [false, true]) {
    const tire = await createSolidFeaTire(module, json, inp, { compiledQuirks });
    assert.deepEqual([tire.nodes.length, tire.internal.length, tire.connected.length],
        compiledQuirks ? [4499, 1130, 151] : [3548, 291, 39]);
    assert.equal(tire.tetrahedra.length, 11171);
    assert.deepEqual(tire.tetrahedra[0], [1515, 3093, 267, 3092]);
    assert.equal(tire.pressure, 10000);
    assert.equal(tire.pressureFaces.length, 548);
    assert.equal(tire.triangles.length, 6184);
    assert.deepEqual(tire.rimLinks.map(link => link.node), tire.connected);
}

const reduced = `*NODE
1,0,0,0
2,1,0,0
3,0,1,0
4,0,0,1
5,.5,0,0
6,.5,.5,0
7,0,.5,0
8,0,0,.5
9,.5,0,.5
10,0,.5,.5
11,2,2,2
*ELEMENT,TYPE=C3D10,ELSET=TEST
1,1,2,3,4,5,6,7,8,9,10
*NSET,NSET=BC_INT
1,2,3,5,6
*NSET,NSET=BC_CONN
2,3,4,8,9,10
*NSET,NSET=OTHER
7,11`;
for (const compiledQuirks of [false, true]) {
    const tire = await createSolidFeaTire(module, json, reduced, { compiledQuirks });
    assert.deepEqual([tire.nodes.length, tire.internal.length, tire.connected.length],
        compiledQuirks ? [11, 5, 6] : [4, 3, 3]);
    assert.deepEqual(tire.tetrahedra, [[3, 1, 2, 0]]);
    assert.deepEqual(tire.internal.slice(0, 3), [0, 1, 2]);
    assert.deepEqual(tire.connected.slice(0, 3), [1, 2, 3]);
    assert.deepEqual(tire.rimLinks.map(link => link.node), tire.connected);
    assert.equal(tire.pressureFaces.length, 1);
}
