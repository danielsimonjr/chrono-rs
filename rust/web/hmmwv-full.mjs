// Usage: node hmmwv-full.mjs [chrono_rs.wasm] [new-checkpoint.bin] > run.csv
import { runTurn } from "./hmmwv-turn.mjs";

await runTurn((system, speed) => system.addHmmwvFull({ speed }));
