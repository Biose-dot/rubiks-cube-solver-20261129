# Rubik's Cube Solver — make.fun `rubiks-cube-solver-01`

A two-phase Rubik's Cube solver (Herbert Kociemba's algorithm, implemented from
scratch in a single `main.ts`, Node 22+, standard library only, no dependencies),
written for make.fun's `rubiks-cube-solver-01-run-20261129` competition.

## How it works

- **Phase 1** drives the cube into the subgroup `G1 = <U, D, R2, L2, F2, B2>` with
  the coordinates corner twist (2187), edge flip (2048) and slice (495).
- **Phase 2** solves inside `G1` with corner permutation (40320), U/D-edge
  permutation (40320) and middle-edge permutation (24).
- All move tables and BFS pruning tables are generated at run time from the cube
  geometry, so the repository ships no lookup data — just code.
- The search is iterative deepening over the phase-1 depth and keeps the shortest
  solution found within a fixed node budget (40,000,000 search nodes per cube).

## Determinism

The work budget is counted in search nodes, never in wall-clock time, and the
program reads no clock, no randomness and no files outside `/bot`, `/input`,
`/output` and `/tmp`. Two runs on the same set produce byte-identical outputs.

## Run locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Then score with the kit's scorer:

```sh
MAKEFUN_OUTPUT_DIR=out MAKEFUN_REFERENCE_DIR=<kit>/practice/reference \
  MAKEFUN_SCORES_DIR=scores node <kit>/program/scorer/score.ts
```

## Practice result (kit practice set, 2026-11-29)

| cube | moves | points |
|------|-------|--------|
| i001 | 16 | 812.5 |
| i002 | 20 | 650 |
| i003 | 19 | 634.3 |
| i004 | 21 | 555.6 |
| i005 | 19 | 767.3 |
| i006 | 20 | 592 |
| i007 | 20 | 592 |
| i008 | 19 | 698.6 |
| i009 | 20 | 712 |
| i010 | 20 | 650 |

Score **666,433** (house baseline two-phase 1.0.0 scores 564,967 on the same set).
Average solution length 19.4 moves. Runtime ~19 s for the set (limit 60 s);
two runs produce byte-identical outputs.

## License

MIT — see `LICENSE`.
