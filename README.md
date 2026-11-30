# Rubik's Cube Solver (v2 — Thistlethwaite)

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

An entry for make.fun's **"Build the best Rubik's Cube solver, 29 November 2026"** bounty
($175 in USDC): one program answers a set of 10 scrambled 3x3x3 cubes in a single run, as
short as it can, in the half-turn metric.

This is the second variant of the entry (the first uses Kociemba's two-phase algorithm).
It is a genuinely different algorithm: Herbert Thistlethwaite's four-stage algorithm,
written from scratch in `solver.mjs` (my own cubie cube, my own coordinate and table
generation, my own search driver).

## How it works

Four nested subgroups, restricting one face pair to half-turns per stage:

- **G0 → G1** (`<U,D,L,R,F2,B2>`, 18 moves): greedy descent on the exact edge-orientation
  distance until every edge is oriented.
- **G1 → G2** (`<U,D,R2,L2,F2,B2>`, 14 moves): exact table lookup over the
  (corner-orientation, E-slice) coset space — 1,082,565 cosets, built by BFS at startup —
  until corners are oriented and the E-slice edges sit in the middle layer.
- **G2 → G3** (half-turns only, 10 moves): IDA\* over G2 moves with the exact
  (tetrad, edge-set, parity) joint distance as heuristic and an exact half-turn-group
  membership test as goal, minimising the combined stage-3 + stage-4 length.
- **G3 → solved** (6 moves): exact table lookup over the 663,552 half-turn-group
  states, built by BFS at startup.

## Properties

- **Deterministic:** every search counts nodes, never the clock, and all tables are built
  by deterministic BFS, so two executions on the same set write the same bytes.
- **Bounded work:** stage 3 is capped at a fixed 3,000,000 nodes per cube, so the whole
  set of 10 cubes runs in ~9 s on one CPU — well inside the 60 s wall.
- **No shipped tables:** every table is generated at run time, so the repository stays
  far under the 1 MiB limit (26 KiB total).

## Practice-set results

All 10 practice cubes solved (verified by replaying each solution with the kit's own
checker): 25–31 moves, mean 28.0, practice score **423,069 / 1,000,000**.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` (Node 22, plain JavaScript, no dependencies, no network) builds the tables
once, solves each cube in `/input/<id>/cube.txt`, and writes its move string to
`/output/<id>/solution.txt`.
