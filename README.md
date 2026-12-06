# Near-Optimal Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Barkie303/rubiks-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Barkie303/rubiks-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver built on Kociemba's two-phase method, tuned to
find near-optimal solutions (half-turn metric) under a strict time
budget. It reads one 54-character facelet string per instance and
writes a solution move sequence for each. No dependencies; plain
Node.js (22+).

## How it works

- **Geometry-derived cubie model.** Face turns are integer rotations
  of cubie positions and sticker normals in 3D, so every move
  permutation is derived from the cube's geometry rather than copied
  from a table.
- **Coordinates and pruning tables.** Twist, flip, slice, corner
  permutation, UD-edge permutation, and slice permutation coordinates
  get move tables plus BFS pruning tables, including joint bounds for
  (slice, cornerPerm), (twist, flip), (twist, slice), and (flip,
  slice), and phase-2 joint bounds for (cornerPerm, slicePerm) and
  (udEdgePerm, slicePerm).
- **Optimal-seeking search.** A fast two-phase solve gives a first
  solution; then phase-1 lengths are swept upward from the minimum,
  running a bounded phase-2 search at every G1 state reached. Moves
  are ordered by an estimated total (phase-1 bound plus joint phase-2
  corner/edge bounds) so promising G1 states surface early, and each
  improvement tightens the pruning bound.
- **Variants.** The same search also runs on two whole-cube rotations
  and on the inverse cube; the shortest verified solution wins.
- **Deterministic budgets.** All search limits are node counts (about
  4.1M nodes per cube across variants), never wall-clock time, so
  repeated runs produce identical output.

## Practice results

Practice score: **707,227 / 1,000,000** (10 instances, all solved;
~35 s total runtime locally, including ~6.5 s of table building).

| Instance | Moves | Par |
|----------|-------|-----|
| i001 | 19 | 16 |
| i002 | 20 | 14 |
| i003 | 20 | 15 |
| i004 | 20 | 14 |
| i005 | 19 | 16 |
| i006 | 19 | 14 |
| i007 | 20 | 16 |
| i008 | 18 | 15 |
| i009 | 19 | 15 |
| i010 | 16 | 15 |

A separate stress test with 10 freshly generated scrambles (length
16–18) also solved every cube (18–20 moves) in ~41 s, and two
identical practice runs produced byte-identical output.

## Running it

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

Input: `<input-dir>/<id>/cube.txt` with a 54-character facelet string
(faces U, R, F, D, L, B, row by row). Output:
`<output-dir>/<id>/solution.txt` with whitespace-separated moves.
Set `MAKEFUN_DEBUG=1` for per-instance diagnostics on stderr.
