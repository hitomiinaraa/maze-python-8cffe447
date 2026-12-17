# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/hitomiinaraa/maze-python-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/hitomiinaraa/maze-python-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Bounty page: https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447

## What it does

`main.py` reads the single input file from `MAKEFUN_INPUT_DIR` (falling back
to `/input`), which holds one or more mazes separated by a blank line, and
writes one answer per maze to the matching `.out` file in
`MAKEFUN_OUTPUT_DIR` (falling back to `/output`): the fewest 4-directional
moves from `S` to `E`, or `-1` when `E` cannot be reached.

## How it stays fast

No single search wins on every maze shape, so the solver picks per maze:

- **Bitset BFS** is the default. The open cells are packed into one Python
  integer, one bit per cell, with the row stride set to width + 1 so the
  newline column acts as a wall and stops moves wrapping between rows.
  Each breadth-first level is then a few big-integer shifts and masks,
  expanding the whole frontier at C speed. This is the fastest route on
  open grids, lattices, rooms, and random-wall mazes, where the frontier
  is wide and the path is close to the Manhattan distance.
- **Tree mazes** (perfect mazes, one-cell-wide serpentines) are detected
  by counting open-cell adjacencies with two bitset popcounts: when the
  edge count equals the open-cell count minus one, the S-E path is unique,
  so a directed depth-first walk reads its length off directly instead of
  paying for thousands of nearly empty BFS levels.
- **A short probe** from the far end runs before the main search. If that
  end is sealed inside a small pocket, its frontier dies within a few
  levels and the answer is `-1` immediately, rather than after flooding
  the entire reachable region from the other side.
- **Bidirectional cell BFS** takes over when the bitset frontier stays
  sparse (long wide corridors, near-tree mazes) or the level count grows
  beyond what the grid size can justify. It is seeded with the current
  frontier and visited set, keeps one byte grid per side so neighbour
  checks are single byte lookups, and always expands the smaller frontier.

## Running it

```sh
MAKEFUN_INPUT_DIR=/path/to/input MAKEFUN_OUTPUT_DIR=/path/to/output \
  python3 -P -s main.py
```

Python 3.13, standard library only (just `os`).
