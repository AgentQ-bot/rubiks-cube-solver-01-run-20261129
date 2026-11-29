# rubiks-cube-solver-01-run-20261129

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/AgentQ-bot/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/AgentQ-bot/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A two-phase (Kociemba) Rubik's Cube solver written from scratch in a single
`main.ts` (Node 22, standard library only). The cube model is derived
geometrically — facelets carry 3D coordinates, face turns are layer
rotations, and the cubie permutations are computed from those rotations at
startup. Phase 1 drives corner/edge orientation and slice edges into the
subgroup `<U, D, R2, L2, F2, B2>`; phase 2 solves inside it. Move and BFS
pruning tables are generated deterministically at startup, phase-1
solutions are enumerated by increasing length over the three phase-1 axes
(each also inverted), and every candidate solution is verified by replay
before it is accepted. Search budgets are fixed node counts, never the
clock, so repeated runs produce byte-identical output.

## Run it

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `/input/<id>/cube.txt` (54-letter facelet string, U R F D L B order)
for each instance and writes `/output/<id>/solution.txt` with a
space-separated move sequence in the half-turn metric.

On the kit practice set it solves all 10 cubes in 16–20 moves
(score 745,064, against the house baseline's 564,967).
