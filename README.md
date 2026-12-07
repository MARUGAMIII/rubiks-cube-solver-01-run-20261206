# Rubik's Cube solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/MARUGAMIII/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/MARUGAMIII/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A two-phase (Kociemba) Rubik's Cube solver for the make.fun
"Build the best Rubik's Cube solver, 6 December 2026" bounty
(`rubiks-cube-solver-01-run-20261206`), written from scratch in a single
`main.ts` with no dependencies.

## How it works

- Every table is derived at startup from 3D geometry: facelets, corner and
  edge positions, and layer rotations are defined by integer coordinates,
  and the cubie move tables, phase-1 coordinates (twist, flip, UD-slice),
  phase-2 coordinates (corner/edge/slice permutations), and pruning tables
  are all computed from those definitions.
- Phase 1 (into the subgroup `<U,D,R2,F2,L2,B2>`) is enumerated by
  increasing depth over six whole-cube orientations, for both the cube and
  its inverse (12 search variants). Endpoints are tried in order of their
  phase-2 lower bound.
- Phase 2 is searched with pruning tables plus a meet-in-the-middle table
  of every phase-2 state within 7 moves of solved, which makes checking an
  endpoint for a short completion nearly a single lookup.
- The search budget is counted in DFS nodes, never the wall clock, so two
  runs on the same input produce byte-identical output. Cubes that finish
  early pass their unused budget to later cubes in the set.

On the kit's practice set it solves all 10 cubes in 16–20 moves
(average 18.8) for a practice score of 716,323.

## Running

Node 22, no installation:

```
node main.ts
```

It reads `/input/<id>/cube.txt` for each instance and writes
`/output/<id>/solution.txt` (`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR`
override the directories).

## License

MIT — see `LICENSE`.
