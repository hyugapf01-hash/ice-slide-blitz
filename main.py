#!/usr/bin/env python3
"""Ice Slide Blitz solver.

Reads one or more concatenated inputs. Each input starts with T, followed by
T instances. Each instance is "H W" and H rows of W characters:
'#' wall, '.' ice, 'S' start, 'G' goal. A slide moves in one of the four
directions until the cell before a wall / the grid border; passing over G
during a slide counts as reaching it. Prints, per instance, the fewest
slides needed, or -1 when the goal is unreachable.

Input source: argv[1] if given, else the single *.in file in /input,
else stdin. Output: argv[2] if given, else /output/<input-id>.out when
the input came from /input, else stdout.

Speed notes (a test file may hold ~100 inputs x up to 200 instances):
  * the whole file is parsed as bytes tokens (split is C-speed);
  * most boards are solved by a bitboard BFS: the board is a Python int
    mask (<= 625 bits) and a whole BFS frontier slides at once via
    binary-lifting jumps (1/2/4/8/16 cells) masked to clear paths;
  * very wall-dense boards (small frontiers, many levels) instead use a
    per-cell BFS whose slide destinations are computed on demand with
    bytes.find/rfind (C-speed scans) on the row / column bytes, stopping
    as soon as a cell sharing the goal's row/column segment is reached;
  * identical boards (common across concatenated inputs) are answered
    from a cache keyed by the raw board bytes.
"""

import os
import sys
from glob import glob

WALL = b"#"


def _solve_cells(h, w, rows, flat):
    """Per-cell BFS; best on wall-dense boards. flat = b''.join(rows)."""
    if flat is None:
        flat = b"".join(rows)
    s = flat.find(b"S")
    g = flat.find(b"G")
    if s < 0 or g < 0:
        return -1
    if s == g:
        return 0
    sr, sc = divmod(s, w)
    gr, gc = divmod(g, w)

    # Column bytes via strided slices of the flat board (C-speed), for
    # C-speed vertical wall scans.
    cols = [flat[c::w] for c in range(w)]

    # Goal segment bounds: cells in the goal's row segment (between the
    # nearest walls / borders) or column segment slide straight onto /
    # over G in one move. Mark them in a bytearray for O(1) BFS checks.
    grow = rows[gr]
    gl = grow.rfind(WALL, 0, gc) + 1
    t = grow.find(WALL, gc + 1)
    grr = w - 1 if t < 0 else t - 1
    gcol = cols[gc]
    gu = gcol.rfind(WALL, 0, gr) + 1
    t = gcol.find(WALL, gr + 1)
    gd = h - 1 if t < 0 else t - 1

    goal_line = bytearray(h * w)
    goal_line[gr * w + gl : gr * w + grr + 1] = b"\x01" * (grr - gl + 1)
    goal_line[gu * w + gc : gd * w + gc + 1 : w] = b"\x01" * (gd - gu + 1)

    # Start already lined up with the goal segment?
    if goal_line[s]:
        return 1

    visited = bytearray(h * w)
    visited[s] = 1
    # Queue entries encode (r, c) as r << 5 | c (h, w <= 25 < 32).
    frontier = [(sr << 5) | sc]
    dist = 0
    find = bytes.find
    rfind = bytes.rfind

    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for code in frontier:
            r = code >> 5
            c = code & 31
            row = rows[r]
            col = cols[c]

            # Left
            dc = rfind(row, WALL, 0, c) + 1
            if dc != c:
                idx = r * w + dc
                if not visited[idx]:
                    if goal_line[idx]:
                        return dist + 1
                    visited[idx] = 1
                    append((r << 5) | dc)
            # Right
            t = find(row, WALL, c + 1)
            dc = w - 1 if t < 0 else t - 1
            if dc != c:
                idx = r * w + dc
                if not visited[idx]:
                    if goal_line[idx]:
                        return dist + 1
                    visited[idx] = 1
                    append((r << 5) | dc)
            # Up
            dr = rfind(col, WALL, 0, r) + 1
            if dr != r:
                idx = dr * w + c
                if not visited[idx]:
                    if goal_line[idx]:
                        return dist + 1
                    visited[idx] = 1
                    append((dr << 5) | c)
            # Down
            t = find(col, WALL, r + 1)
            dr = h - 1 if t < 0 else t - 1
            if dr != r:
                idx = dr * w + c
                if not visited[idx]:
                    if goal_line[idx]:
                        return dist + 1
                    visited[idx] = 1
                    append((dr << 5) | c)
        frontier = nxt
    return -1


# Board bytes -> bit string: '#' -> '0', everything else ('.', 'S', 'G') -> '1'.
_TO_BITS = bytes.maketrans(b"# .SG", b"00111")
_MASK_CACHE = {}


def _dim_masks(h, w):
    """(board, col_first, col_last, row_first, row_last) masks for h x w.

    Bit i of a mask is cell i = r * w + c.
    """
    key = (h, w)
    masks = _MASK_CACHE.get(key)
    if masks is None:
        board = (1 << (h * w)) - 1
        col_first = 0
        col_last = 0
        for r in range(h):
            col_first |= 1 << (r * w)
            col_last |= 1 << (r * w + w - 1)
        row_first = (1 << w) - 1
        row_last = row_first << ((h - 1) * w)
        masks = (board, col_first, col_last, row_first, row_last)
        _MASK_CACHE[key] = masks
    return masks


def _solve_bitboard(h, w, flat, s, g):
    """Whole-frontier BFS on int masks; best on open / medium boards.

    For each direction, jump masks A_k hold the cells that a slide may
    land on after jumping k cells with every intermediate cell free (and,
    horizontally, in the same row). Flooding a frontier mask with jumps
    1, 2, 4, 8, 16 therefore yields every cell the frontier slides over;
    intersecting with the direction's blocked mask (wall or border just
    beyond) gives the stopping cells. If the goal bit is flooded over,
    some frontier cell slides onto / over G this move. The frontier can
    never contain G itself: a slide that would stop on G floods over it
    first and returns on that earlier move.
    """
    board, col_first, col_last, row_first, row_last = _dim_masks(h, w)
    # Reversed so the first character is the most significant bit, i.e.
    # bit i ends up being cell i.
    free = int(flat[::-1].translate(_TO_BITS), 2)
    wall = board ^ free
    goal_bit = 1 << g
    w2 = 2 * w
    w4 = 4 * w
    w8 = 8 * w
    w16 = 16 * w

    # Rightward jumps (landing cell must not be in column 0: no wrap).
    a1 = free & ~col_first
    a2 = a1 & (a1 << 1)
    a4 = a2 & (a2 << 2)
    a8 = a4 & (a4 << 4)
    a16 = a8 & (a8 << 8)
    # Leftward jumps.
    b1 = free & ~col_last
    b2 = b1 & (b1 >> 1)
    b4 = b2 & (b2 >> 2)
    b8 = b4 & (b4 >> 4)
    b16 = b8 & (b8 >> 8)
    # Downward jumps.
    d2 = free & (free << w)
    d4 = d2 & (d2 << w2)
    d8 = d4 & (d4 << w4)
    d16 = d8 & (d8 << w8)
    # Upward jumps.
    u2 = free & (free >> w)
    u4 = u2 & (u2 >> w2)
    u8 = u4 & (u4 >> w4)
    u16 = u8 & (u8 >> w8)

    blocked_r = free & (col_last | (wall >> 1))
    blocked_l = free & (col_first | (wall << 1))
    blocked_d = free & (row_last | (wall >> w))
    blocked_u = free & (row_first | (wall << w))

    visited = frontier = 1 << s
    dist = 0
    while frontier:
        dist += 1
        x = frontier
        x |= (x << 1) & a1
        x |= (x << 2) & a2
        x |= (x << 4) & a4
        x |= (x << 8) & a8
        x |= (x << 16) & a16
        if x & goal_bit:
            return dist
        nxt = x & blocked_r

        x = frontier
        x |= (x >> 1) & b1
        x |= (x >> 2) & b2
        x |= (x >> 4) & b4
        x |= (x >> 8) & b8
        x |= (x >> 16) & b16
        if x & goal_bit:
            return dist
        nxt |= x & blocked_l

        x = frontier
        x |= (x << w) & free
        x |= (x << w2) & d2
        x |= (x << w4) & d4
        x |= (x << w8) & d8
        x |= (x << w16) & d16
        if x & goal_bit:
            return dist
        nxt |= x & blocked_d

        x = frontier
        x |= (x >> w) & free
        x |= (x >> w2) & u2
        x |= (x >> w4) & u4
        x |= (x >> w8) & u8
        x |= (x >> w16) & u16
        if x & goal_bit:
            return dist
        nxt |= x & blocked_u

        nxt &= ~visited
        if not nxt:
            return -1
        visited |= nxt
        frontier = nxt
    return -1


def solve_instance(h, w, rows, flat=None):
    """Fewest slides for one board, or -1. rows: tuple/list of bytes."""
    if flat is None:
        flat = b"".join(rows)
    s = flat.find(b"S")
    g = flat.find(b"G")
    if s < 0 or g < 0:
        return -1
    if s == g:
        return 0
    # Wall-dense boards have tiny frontiers and many BFS levels, where
    # the per-cell BFS beats whole-frontier mask flooding.
    if flat.count(WALL) * 100 > 37 * h * w:
        return _solve_cells(h, w, rows, flat)
    return _solve_bitboard(h, w, flat, s, g)


def solve_data(data):
    """Solve every instance in concatenated inputs; return output text."""
    tokens = data.split()
    n = len(tokens)
    out = []
    append = out.append
    cache = {}
    i = 0
    while i < n:
        t_count = int(tokens[i])
        i += 1
        for _ in range(t_count):
            if i + 1 >= n:
                break
            h = int(tokens[i])
            w = int(tokens[i + 1])
            i += 2
            rows = tokens[i : i + h]
            i += h
            if len(rows) < h:
                break
            key = (h, w, b"".join(rows))
            ans = cache.get(key)
            if ans is None:
                ans = solve_instance(h, w, rows, key[2])
                if len(cache) < 60000:
                    cache[key] = ans
            append(str(ans))
    return "\n".join(out) + ("\n" if out else "")


def main(argv):
    if len(argv) > 1 and argv[1] != "-":
        with open(argv[1], "rb") as fh:
            data = fh.read()
        result = solve_data(data)
        if len(argv) > 2:
            with open(argv[2], "w") as fh:
                fh.write(result)
        else:
            # Also drop /output/<id>.out when that location is usable,
            # and always emit to stdout for local / piped runs.
            stem = os.path.splitext(os.path.basename(argv[1]))[0]
            try:
                os.makedirs("/output", exist_ok=True)
                with open(os.path.join("/output", stem + ".out"), "w") as fh:
                    fh.write(result)
            except OSError:
                pass
            sys.stdout.write(result)
        return 0

    if len(argv) <= 1:
        in_files = sorted(glob("/input/*.in"))
        if in_files:
            for path in in_files:
                with open(path, "rb") as fh:
                    result = solve_data(fh.read())
                stem = os.path.splitext(os.path.basename(path))[0]
                try:
                    os.makedirs("/output", exist_ok=True)
                    with open(
                        os.path.join("/output", stem + ".out"), "w"
                    ) as fh:
                        fh.write(result)
                except OSError:
                    sys.stdout.write(result)
            return 0

    data = sys.stdin.buffer.read()
    result = solve_data(data)
    if len(argv) > 2:
        with open(argv[2], "w") as fh:
            fh.write(result)
    else:
        sys.stdout.write(result)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
