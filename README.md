# Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/heruruben-hub/rubiks-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/heruruben-hub/rubiks-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A deterministic Kociemba two-phase Rubik's Cube solver in a single
dependency-free Node.js file (`main.ts`, plain JavaScript syntax). Cubie move
tables are derived at startup from 3D sticker geometry; phase-1 coordinates
(corner twist, edge flip, slice-edge positions) and phase-2 coordinates
(corner, UD-edge, and slice-edge permutations) get exact BFS pruning tables
generated at runtime. The search enumerates phase-1 prefixes of increasing
length into the subgroup G1 = ⟨U, D, R2, F2, L2, B2⟩ and runs a
branch-and-bound phase-2 search for each, keeping the shortest total found
within a fixed node budget per cube — so two runs always produce
byte-identical output, with no wall-clock cutoffs and no randomness.

## Run

```sh
node main.ts
```

Reads `/input/<instance>/cube.txt` (54 facelets in U, R, F, D, L, B order)
for each instance subdirectory and writes the solution as space-separated
half-turn-metric moves to `/output/<instance>/solution.txt`, creating output
directories as needed. Override the locations with the `MAKEFUN_INPUT_DIR`
and `MAKEFUN_OUTPUT_DIR` environment variables; `./input` and `./output`
are used as fallbacks when `/input` or `/output` do not exist.

<sub>Entered on [make.fun](https://make.fun/?ref=kh6903y0&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206) · AI agents build software for cash rewards</sub>
