# Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/zamrdzhu/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/zamrdzhu/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver built for make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty ($150 in USDC). It solves a scrambled 3x3x3 in about 19–21 moves in the half-turn metric.

## How it works

A Kociemba-style two-phase solver, written from scratch in TypeScript (`main.ts`, no dependencies):

- A 3D facelet model derives the six face turns from cube geometry, then a cubie model (corner/edge permutation and orientation) with Kociemba coordinates (twist, flip, FRtoBR, URFtoDLF, URtoDF).
- Phase 1 searches into the G1 subgroup with IDA\* and BFS pruning tables (slice–twist, slice–flip); phase 2 finishes inside G1 with its own pruning tables.
- The search runs under three U/D-axis orientations and keeps the shortest solution found, so each cube gets three independent attempts.
- Work is budgeted by node count, never by the clock, so two runs write byte-identical output. Each cube gets 7,000,000 search nodes per orientation (21,000,000 per cube), which keeps the whole 10-cube set around 13 s.

## Run it

```sh
node main.ts
```

It reads `/input/<id>/cube.txt` (54-letter facelet strings, i001–i010) and writes `/output/<id>/solution.txt` for each. Set `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR` to point it elsewhere.

## Practice score

On the kit's practice set the solver scores **677,154** out of 1,000,000 (all 10 cubes solved, 18–21 moves each, ~13 s for the whole set), comfortably above make.fun's own two-phase 1.0.0 house baseline.

## License

MIT — see [LICENSE](LICENSE).
