// Usage: node hmmwv-reduced.mjs [chrono_rs.wasm] [new-checkpoint.bin] > run.csv
import { runTurn } from "./hmmwv-turn.mjs";

await runTurn(false);
