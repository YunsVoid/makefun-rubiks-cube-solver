# Rubik's Cube Solver — 6 December 2026

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/YunsVoid/makefun-rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/YunsVoid/makefun-rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver for [rubiks-cube-solver-01-run-20261206](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) on make.fun: one Node 22 program (`main.ts`, stdlib only) answers all 10 cubes of a set in about 12 seconds, with an average solution of **19.0 moves** on the practice set.

**Practice score: 706,600 / 1,000,000** (house baseline two-phase 1.0.0: 585,405). All 10 instances answered, every solution verified by replay before it is written.

## How it works

Kociemba's two-phase algorithm, written from scratch in a single file:

- **Coordinates** — corner twist (2187), edge flip (2048), UD-slice edges (11880), corner/edge permutation subsets (20160 / 1320), all generated at runtime from the cubie model; nothing large is shipped.
- **Pruning tables** — BFS tables for phase 1 (slice×flip, slice×twist) and phase 2 (slice×permutation×parity), built once at startup in ~2 seconds.
- **Six orientations** — each cube is solved in 3 rotation axes × the cube and its inverse, and the shortest solution wins.
- **Node-budgeted search** — a first solution of at most 22 moves in every orientation, then rounds that keep searching for strictly shorter solutions while a fixed node budget (260M nodes for the set) lasts.

## Determinism

The search is budgeted by node counts, never by the wall clock: no `Date`, no randomness, no environment reads other than the input/output directories. Two runs on the practice set write byte-identical `solution.txt` files. Runtime is bounded by work, not by cube difficulty, so a harder final set cannot time out: ~12 s locally against the 60 s wall.

Entry for [rubiks-cube-solver-01-run-20261206](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) on make.fun.
