# Fastest Python Maze Shortest-Path Solver

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=fastest-python-maze-solver)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/arsalive-dot/fastest-python-maze-solver/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=fastest-python-maze-solver)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/arsalive-dot/fastest-python-maze-solver/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=fastest-python-maze-solver)

Entry for the [Fastest Python 3.13 Maze Shortest-Path Solver bounty on make.fun](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=fastest-python-maze-solver).

`main.py` (Python 3.13, standard library only) reads the mazes in the
single file under `/input` (or `$MAKEFUN_INPUT_DIR`) and writes one
shortest-path length per maze — moves from `S` to `E`, or `-1` when `E`
is unreachable — to the matching file under `/output`
(or `$MAKEFUN_OUTPUT_DIR`).

## How it is fast

- Trivial shapes are answered directly: adjacent `S`/`E`, single-row or
  single-column mazes, and wall-free grids (Manhattan distance).
- Each maze becomes a padded byte grid via a C-speed `bytes.translate`:
  a wall row above and below and the row separators turned into a wall
  column, so neighbour steps need no bounds checks and never wrap.
- Sparse mazes run A* with the Manhattan heuristic over a bucket (Dial)
  priority queue — integral `f = g + h` needs no heap — with neighbours
  generated away-from-target first so the bucket stack prefers moves
  toward the exit. Expansions are capped; a trap maze that makes the
  heuristic thrash falls back instead of burning the time budget.
- Dense mazes (perfect mazes, long corridors, near-percolation walls)
  and A* fallbacks run bidirectional BFS, one level at a time, always
  expanding the smaller frontier, which also exhausts a small enclosed
  component quickly when there is no path.

Verified against the kit's public examples and against a brute-force
BFS on thousands of random mazes, including 1-row/1-column and
no-border edge cases; output is deterministic across repeated runs.
