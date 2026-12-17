import os

# Byte translation: wall '#' (35) and row separator '\n' (10) become 3,
# every open cell ('.', 'S', 'E') becomes 0.  In the search grids below
# 0 = open/unseen, 1 = reached from S, 2 = reached from E, 3 = wall.
_TABLE = b"\x00" * 10 + b"\x03" + b"\x00" * 24 + b"\x03" + b"\x00" * 220


def _bidir_bfs(vis, s, e, stride):
    """Bidirectional BFS, one whole level at a time, always expanding the
    smaller frontier.  The first cell generated that the other side has
    already reached lies on that side's current frontier level (any
    interior cell's neighbours were all reached by that side earlier, so
    contact would have happened a level sooner), hence the answer is the
    sum of the two level counters at contact."""
    vis[s] = 1
    vis[e] = 2
    front_f = [s]
    front_b = [e]
    dist_f = 0
    dist_b = 0
    while front_f and front_b:
        if len(front_f) <= len(front_b):
            dist_f += 1
            nxt = []
            append = nxt.append
            for pos in front_f:
                n = pos - 1
                v = vis[n]
                if v == 0:
                    vis[n] = 1
                    append(n)
                elif v == 2:
                    return dist_f + dist_b
                n = pos + 1
                v = vis[n]
                if v == 0:
                    vis[n] = 1
                    append(n)
                elif v == 2:
                    return dist_f + dist_b
                n = pos - stride
                v = vis[n]
                if v == 0:
                    vis[n] = 1
                    append(n)
                elif v == 2:
                    return dist_f + dist_b
                n = pos + stride
                v = vis[n]
                if v == 0:
                    vis[n] = 1
                    append(n)
                elif v == 2:
                    return dist_f + dist_b
            front_f = nxt
        else:
            dist_b += 1
            nxt = []
            append = nxt.append
            for pos in front_b:
                n = pos - 1
                v = vis[n]
                if v == 0:
                    vis[n] = 2
                    append(n)
                elif v == 1:
                    return dist_f + dist_b
                n = pos + 1
                v = vis[n]
                if v == 0:
                    vis[n] = 2
                    append(n)
                elif v == 1:
                    return dist_f + dist_b
                n = pos - stride
                v = vis[n]
                if v == 0:
                    vis[n] = 2
                    append(n)
                elif v == 1:
                    return dist_f + dist_b
                n = pos + stride
                v = vis[n]
                if v == 0:
                    vis[n] = 2
                    append(n)
                elif v == 1:
                    return dist_f + dist_b
            front_b = nxt
    return -1


def _dial_astar(vis, s, e, stride, sr, sc, er, ec, cap):
    """A* with the Manhattan heuristic and a bucket (Dial) priority queue:
    f = g + h is integral and never decreases along a path, so buckets
    indexed by f replace a heap.  Neighbours are generated away-from-target
    first so the bucket's LIFO pop prefers moves toward the target, which
    keeps expansions near the optimal contour on open ground.  Returns
    None if the expansion cap is hit (caller falls back to BFS), else the
    exact shortest distance, or -1 when E is unreachable."""
    g = [-1] * len(vis)
    g[s] = 0
    h0 = abs(sr - er) + abs(sc - ec)
    er += 1  # rows from divmod(pos, stride) count the padded wall row
    buckets = [[] for _ in range(h0 + 1)]
    buckets[h0].append(s)
    # Neighbour kinds: 0 left, 1 right, 2 up, 3 down.
    horiz_toward = 1 if ec >= sc else 0
    vert_toward = 3 if er >= sr else 2
    if abs(ec - sc) >= abs(er - sr):
        order = (5 - vert_toward, 1 - horiz_toward, vert_toward, horiz_toward)
    else:
        order = (1 - horiz_toward, 5 - vert_toward, horiz_toward, vert_toward)
    offsets = ((-1, 0), (1, 1), (-stride, 2), (stride, 3))
    offs = (offsets[order[0]], offsets[order[1]],
            offsets[order[2]], offsets[order[3]])
    cur = h0
    expansions = 0
    while cur < len(buckets):
        bucket = buckets[cur]
        while bucket:
            pos = bucket.pop()
            if vis[pos] == 1:
                continue
            gv = g[pos]
            if pos == e:
                return gv
            vis[pos] = 1
            expansions += 1
            if expansions > cap:
                return None
            r, c = divmod(pos, stride)
            ng = gv + 1
            hh0 = cur - gv
            for off, kind in offs:
                n = pos + off
                if vis[n] == 0 and (g[n] < 0 or ng < g[n]):
                    g[n] = ng
                    if kind == 0:
                        dh = -1 if c > ec else 1
                    elif kind == 1:
                        dh = -1 if c < ec else 1
                    elif kind == 2:
                        dh = -1 if r > er else 1
                    else:
                        dh = -1 if r < er else 1
                    f = ng + hh0 + dh
                    try:
                        buckets[f].append(n)
                    except IndexError:
                        buckets.extend(
                            [] for _ in range(f - len(buckets) + 1))
                        buckets[f].append(n)
        cur += 1
    return -1


def solve(m):
    """Shortest S->E distance in one maze given as bytes, rows joined by
    single '\\n' bytes with no trailing newline; -1 if unreachable."""
    nl = m.find(b"\n")
    cols = nl if nl >= 0 else len(m)
    stride = cols + 1
    s0 = m.find(b"S")
    e0 = m.find(b"E")
    sr, sc = divmod(s0, stride)
    er, ec = divmod(e0, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    if manhattan == 1:
        return 1
    rows = (len(m) + 1) // stride
    if rows == 1 or cols == 1:
        lo, hi = (s0, e0) if s0 < e0 else (e0, s0)
        return -1 if b"#" in m[lo:hi] else manhattan
    walls = m.count(b"#")
    if walls == 0:
        return manhattan
    cells = rows * cols
    # Padded grid: a wall row above and below, and each row's '\n' turned
    # into a wall column, so neighbour steps never need bounds checks and
    # never wrap from one row to the next.
    vis = (bytearray(b"\x03" * stride)
           + bytearray(m).translate(_TABLE)
           + bytearray(b"\x03" * stride))
    s = s0 + stride
    e = e0 + stride
    # A* wins by a wide margin when walls are sparse enough that the
    # Manhattan heuristic guides it, but can thrash on traps (a wall line
    # with one far gap) and near-percolation grids.  Cap its expansions;
    # on abort the untouched grid goes to bidirectional BFS, bounding the
    # wasted work to a fraction of the BFS cost.
    if cells >= 3000 and manhattan >= 32 and walls * 100 <= cells * 42:
        cap = cells // 6
        floor = 18 * manhattan
        if floor < 12000:
            floor = 12000
        if cap > floor:
            cap = floor
        ans = _dial_astar(bytearray(vis), s, e, stride, sr, sc, er, ec, cap)
        if ans is not None:
            return ans
    return _bidir_bfs(vis, s, e, stride)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    if name is None:
        name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(m)) for m in data.rstrip(b"\n").split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    try:
        out = open(os.path.join(out_dir, out_name), "w")
    except FileNotFoundError:
        os.makedirs(out_dir, exist_ok=True)
        out = open(os.path.join(out_dir, out_name), "w")
    with out:
        out.write("\n".join(answers))
        out.write("\n")


if __name__ == "__main__":
    main()
