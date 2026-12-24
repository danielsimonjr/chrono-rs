// Usage: node hmmwv-reduced.mjs [chrono_rs.wasm] [new-checkpoint.bin] > run.csv
import { runTurn } from "./hmmwv-turn.mjs";

// Put the spindles 440 mm above the road, matching the full model.
await runTurn((system, speed) => system.addHmmwvReduced({
    position: [0, 0, 0.44 - 1.039 * 0.0254 + 0.026], speed,
}));
