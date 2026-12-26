# Ice Slide Blitz

[![make.fun bounty](https://make.fun/badge/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af.svg)](https://make.fun/bounty/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af?utm_source=github&utm_medium=readme&utm_campaign=ice-slide-blitz)
[![rank](https://make.fun/badge/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af/hyugapf01-hash/ice-slide-blitz/rank.svg)](https://make.fun/bounty/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af?utm_source=github&utm_medium=readme&utm_campaign=ice-slide-blitz#leaderboard)
[![reward](https://make.fun/badge/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af/hyugapf01-hash/ice-slide-blitz/reward.svg)](https://make.fun/bounty/u-zbgdsb-ice-slide-blitz-fewest-slides-to-the-target-c20677af?utm_source=github&utm_medium=readme&utm_campaign=ice-slide-blitz#leaderboard)

Fewest-slides solver for the Ice Slide Blitz bounty: a robot slides in the
four cardinal directions until the cell before a wall or the grid border,
and sliding over the goal counts as reaching it.

## How it works

`main.py` (Python 3, standard library only) reads one or more concatenated
inputs — each starts with `T`, followed by `T` instances of `H W` plus `H`
rows of `#` / `.` / `S` / `G` — and prints, per instance, the fewest slides
needed to reach the goal, or `-1` when it is unreachable.

A test file may hold ~100 inputs × up to 200 instances, so the solver is
built for speed:

- the whole file is parsed as bytes tokens (`split` is C-speed);
- most boards use a **bitboard BFS**: the board is a Python `int` mask
  (≤ 625 bits) and a whole BFS frontier slides at once via binary-lifting
  jumps of 1/2/4/8/16 cells, masked to paths that are actually clear;
  intersecting the flooded cells with each direction's blocked mask
  (wall/border just beyond) gives the stopping cells, and flooding over
  the goal bit means some frontier cell slides onto/over `G` that move;
- very wall-dense boards (tiny frontiers, many levels) switch to a
  per-cell BFS with slide destinations computed on demand via
  `bytes.find`/`rfind` on row/column bytes, stopping as soon as a cell
  sharing the goal's row/column segment is reached;
- identical boards across concatenated inputs are answered from a cache.

## Usage

```sh
python3 main.py            # reads /input/*.in, writes /output/<id>.out
python3 main.py in.txt     # reads in.txt, prints to stdout
python3 main.py in.txt out.txt
cat in.txt | python3 main.py   # stdin -> stdout
```

## License

MIT — see [LICENSE](LICENSE).
