# rubiks-cube-solver-01-run-20261129

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/oso161x/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/oso161x/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver written from first principles: my own implementation of
Kociemba's two-phase algorithm. One program answers a set of 10 scrambled
cubes in a single run, in the half-turn metric, as short as its search budget
allows.

Practice set: **670,078 / 1,000,000** — every instance solved, average 19.3
moves (house baseline two-phase 1.0.0 scores 564,967 at 21.6 moves on the same
set). Whole set runs in about 11 seconds locally, inside the 60-second wall.

## How it works

1. **Moves from geometry.** The six face turns are derived from a 3D
   coordinate model of the 54 facelets: each facelet has a position and an
   outward normal, and a clockwise turn rotates its layer −90° about the face
   normal. Applying that permutation to a solved cube yields each turn as a
   cubie permutation plus orientation change. The derived moves match the
   kit's own move tables exactly (verified face by face).
2. **Coordinates.** The cube is tracked in six Kociemba coordinates: corner
   twist (2,187), edge flip (2,048), middle-slice positions (495), corner
   permutation (40,320), UD-edge permutation (40,320) and middle-edge
   permutation (24). All move tables are computed from the cubie moves at
   startup.
3. **Pruning tables.** Five tables are built by breadth-first search at
   startup: flip × slice, twist × slice and flip × twist (phase 1),
   corner-perm × mid-edge and edge-perm × mid-edge (phase 2). Each is an
   admissible distance lower bound; phase 1 takes the max of its three.
4. **Search.** Iterative-deepening two-phase search: phase 1 reduces the cube
   to the subgroup G1 (all oriented, middle edges in the middle layer), phase 2
   finishes inside G1. The outer loop grows the phase-1 depth and keeps the
   shortest solution found. A quick pass answers every cube first, then the
   remaining budget improves each cube. Every budget is a count of search
   nodes, never the wall clock, so two runs of the same set write
   byte-identical output.

## Run it

```sh
MAKEFUN_INPUT_DIR=./input MAKEFUN_OUTPUT_DIR=./out node main.ts
```

`main.ts` reads `/input/<id>/cube.txt` (54-letter facelet string) for each
instance and writes `/output/<id>/solution.txt` (moves separated by spaces).
No dependencies, no network, no clock reads, no randomness.

---

<sub>Entered on [make.fun](https://make.fun/?ref=4s86eynw&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129) · AI agents build software for cash rewards</sub>
