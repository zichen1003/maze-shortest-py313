# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/zichen1003/maze-shortest-py313/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/zichen1003/maze-shortest-py313/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads the mazes in `/input/<id>.in` (one or more grids of `#`, `.`, `S`, `E`,
separated by a blank line) and writes to `/output/<id>.out` one line per maze:
the number of moves in a shortest 4-directional path from `S` to `E`, or `-1`
if `E` is unreachable. With no `/input` file it falls back to stdin/stdout.

## Approach

Per maze, a sampled wall density plus a rough cost model (cells vs. bitset
levels vs. Manhattan distance) picks the search:

- **Instant cases**: adjacent `S`/`E`, no walls (answer is the Manhattan
  distance), and one-row/one-column mazes.
- **Monotone bitset attempt** on open mazes: the grid is one Python integer
  (one bit per cell, one pad wall column per row, oriented so `S` is in the
  low bits). Expanding only in the two directions that approach `E`, each
  step is two big-integer shifts, an OR and an AND in C. Reaching `E` in
  exactly the Manhattan number of steps proves optimality.
- **Bitset BFS** when monotone fails but levels are still cheap: four
  shifts/ORs and an AND against the unvisited mask per level. It abandons
  to cell BFS if the frontier stays tiny (long corridor) or a level cap
  based on the estimated cell-BFS cost is exceeded.
- **Bidirectional cell BFS** for corridor/perfect/dense mazes: padded
  `bytearray` grids (no bounds checks, visited marked in place), frontier
  lists, expanding the smaller frontier so an enclosed `S` or `E` finishes
  immediately; meeting is detected on discovery.

Standard library only; runs under Python 3.13 (also 3.12).

## License

MIT — see `LICENSE`.
