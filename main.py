# A frontier that widens in step with the grid beats one that wanders.
# Corridors reward patience; open rooms reward breadth.
"""Fastest-path maze solver.

Strategy, per maze:
  * Pack the open cells into one Python integer used as a bit set (one bit
    per cell, row stride = width + 1 so the newline column acts as a wall
    and blocks row wrap).  A breadth-first level is then a handful of
    big-integer shifts/ors/ands, which is very fast while the frontier is
    wide and the path is not much longer than the Manhattan distance.
  * If the open cells form a tree (edge count == open cells - 1, counted
    with two bitset popcounts), the S-E path is unique, so a plain depth
    first walk finds its length directly.  This covers perfect mazes and
    one-cell-wide serpentines, where level-by-level search is slow.
  * Probe the far end with a few bitset levels: if that end sits in a
    small sealed pocket its frontier dies at once and the answer is -1,
    instead of flooding the whole reachable region from the other end.
  * If the frontier stays sparse (long corridors, near-tree mazes) or the
    level count grows far past what the grid size justifies, hand over to
    a bidirectional cell-by-cell BFS seeded with the current frontier and
    visited set, expanding whichever side is currently smaller.
"""

import os

# Byte translation tables: '#' and '\n' are walls, everything else open.
_TAB_BIT = bytes(48 if i in (35, 10) else 49 for i in range(256))   # '0'/'1'
_TAB_CELL = bytes(1 if i in (35, 10) else 0 for i in range(256))    # 1/0
# Expand one byte of a packed bit set into eight 0/1 bytes, LSB first.
_EXPAND = [bytes((b >> i) & 1 for i in range(8)) for b in range(256)]


def _dfs_tree(chunk, stride, start, goal):
    """Length of the unique start-goal path in a tree maze (or -1)."""
    grid = bytearray(b"\x01" * stride)
    grid += chunk.translate(_TAB_CELL)
    grid += b"\x01" * stride
    start += stride
    goal += stride
    grid[start] = 1
    # Try neighbours that head toward the goal first; push in reverse so
    # the preferred direction is popped first.
    sr, sc = divmod(start, stride)
    gr, gc = divmod(goal, stride)
    order = []
    if gr > sr:
        order.append(stride)
    if gc > sc:
        order.append(1)
    if gr < sr:
        order.append(-stride)
    if gc < sc:
        order.append(-1)
    for off in (stride, 1, -stride, -1):
        if off not in order:
            order.append(off)
    o1, o2, o3, o4 = order[3], order[2], order[1], order[0]
    # Stack entries pack (distance, cell) into one int; a cell index is
    # below 2**20 for every maze the brief allows.
    stack = [start]
    push = stack.append
    pop = stack.pop
    while stack:
        code = pop()
        p = code & 1048575
        d = (code >> 20) + 1
        n = p + o1
        if not grid[n]:
            if n == goal:
                return d
            grid[n] = 1
            push((d << 20) | n)
        n = p + o2
        if not grid[n]:
            if n == goal:
                return d
            grid[n] = 1
            push((d << 20) | n)
        n = p + o3
        if not grid[n]:
            if n == goal:
                return d
            grid[n] = 1
            push((d << 20) | n)
        n = p + o4
        if not grid[n]:
            if n == goal:
                return d
            grid[n] = 1
            push((d << 20) | n)
    return -1


def _cell_phase(chunk, stride, mask, avail, frontier, dist, goal, uni=False):
    """Bidirectional cell BFS continuing from a bitset frontier.

    ``frontier``/``avail`` describe the search from the low end after
    ``dist`` levels; the goal end starts fresh.  Two grids are kept, one
    per side (wall or own-visited = 1, open and unvisited = 0), so a
    neighbour check is a single byte lookup and contact with the other
    side is recognised on the cells a side generates.
    """
    size = len(chunk)
    visited = mask ^ avail
    packed = visited.to_bytes((size + 7) // 8, "little")
    expanded = b"".join(map(_EXPAND.__getitem__, packed))[:size]
    walls = chunk.translate(_TAB_CELL)
    merged = int.from_bytes(walls, "little") | int.from_bytes(expanded, "little")
    ga = bytearray(b"\x01" * stride)
    ga += merged.to_bytes(size, "little")
    ga += b"\x01" * stride
    fa = []
    f = frontier
    while f:
        low = f & -f
        fa.append(low.bit_length() - 1 + stride)
        f ^= low
    ee = goal + stride
    if uni:
        # A wide corridor: one side only, no second grid to consult.
        da = dist
        while fa:
            da += 1
            nf = []
            append = nf.append
            for p in fa:
                n = p + 1
                if not ga[n]:
                    if n == ee:
                        return da
                    ga[n] = 1
                    append(n)
                n = p - 1
                if not ga[n]:
                    if n == ee:
                        return da
                    ga[n] = 1
                    append(n)
                n = p + stride
                if not ga[n]:
                    if n == ee:
                        return da
                    ga[n] = 1
                    append(n)
                n = p - stride
                if not ga[n]:
                    if n == ee:
                        return da
                    ga[n] = 1
                    append(n)
            fa = nf
        return -1
    gb = bytearray(b"\x01" * stride)
    gb += walls
    gb += b"\x01" * stride
    gb[ee] = 1
    fb = [ee]
    da = dist
    db = 0
    while fa and fb:
        if len(fb) < len(fa):
            db += 1
            nf = []
            append = nf.append
            for p in fb:
                n = p + 1
                if not gb[n]:
                    if ga[n]:
                        return da + db
                    gb[n] = 1
                    append(n)
                n = p - 1
                if not gb[n]:
                    if ga[n]:
                        return da + db
                    gb[n] = 1
                    append(n)
                n = p + stride
                if not gb[n]:
                    if ga[n]:
                        return da + db
                    gb[n] = 1
                    append(n)
                n = p - stride
                if not gb[n]:
                    if ga[n]:
                        return da + db
                    gb[n] = 1
                    append(n)
            fb = nf
        else:
            da += 1
            nf = []
            append = nf.append
            for p in fa:
                n = p + 1
                if not ga[n]:
                    if gb[n]:
                        return da + db
                    ga[n] = 1
                    append(n)
                n = p - 1
                if not ga[n]:
                    if gb[n]:
                        return da + db
                    ga[n] = 1
                    append(n)
                n = p + stride
                if not ga[n]:
                    if gb[n]:
                        return da + db
                    ga[n] = 1
                    append(n)
                n = p - stride
                if not ga[n]:
                    if gb[n]:
                        return da + db
                    ga[n] = 1
                    append(n)
            fa = nf
    return -1


def solve(chunk):
    """Shortest S-E path length for one maze given as raw bytes."""
    if not chunk.endswith(b"\n"):
        chunk += b"\n"
    width = chunk.find(b"\n")
    stride = width + 1
    size = len(chunk)
    s = chunk.find(b"S")
    e = chunk.find(b"E")
    lo, hi = (s, e) if s < e else (e, s)

    # Bit i of mask is cell i (row-major, newline column included).
    # Translating to '0'/'1' text, reversing, and parsing in base 2
    # builds that integer in C speed.
    mask = int(chunk.translate(_TAB_BIT)[::-1], 2)
    open_cells = mask.bit_count()

    # Tree mazes (perfect mazes, thin serpentines) have a unique path.
    if open_cells * 20 < size * 13:
        edges = (mask & (mask >> 1)).bit_count() + (mask & (mask >> stride)).bit_count()
        if edges == open_cells - 1:
            return _dfs_tree(chunk, stride, s, e)

    # Probe the high end: a sealed pocket there dies within a few levels.
    if size > 2000:
        f = 1 << hi
        avail = mask ^ f
        start_bit = 1 << lo
        for pd in range(1, 41):
            f = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & avail
            if f & start_bit:
                return pd
            if not f:
                return -1
            avail ^= f
            if f.bit_count() > 8:
                break

    lr, lc = divmod(lo, stride)
    hr, hc = divmod(hi, stride)
    manhattan = abs(lr - hr) + abs(lc - hc)
    # Past this many levels the bitset is doing more work than a cell
    # search over the open cells would, whatever the frontier looks like.
    cap = max(open_cells * 1600 // size, manhattan * 3 // 2, 96)
    sparse = max(6, size // 20000)

    f = 1 << lo
    avail = mask ^ f
    goal_bit = 1 << hi
    dist = 0
    checkpoint = 32
    was_sparse = False
    while f:
        dist += 1
        f = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & avail
        if f & goal_bit:
            return dist
        avail ^= f
        if dist == checkpoint:
            checkpoint += 32 if dist < 128 else 64
            frontier_size = f.bit_count()
            if frontier_size <= 3 or dist > cap or (
                frontier_size <= sparse
                and (was_sparse or open_cells * 20 < size * 13)
            ):
                uni = frontier_size <= 3 and open_cells * 20 >= size * 13
                return _cell_phase(chunk, stride, mask, avail, f, dist, hi, uni)
            was_sparse = frontier_size <= sparse
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n")]
    out_name = name.rsplit(".", 1)[0] + ".out" if "." in name else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
