# SPDX-License-Identifier: MIT
"""64-Maze Blitz solver: shortest 4-direction path per maze, fast.

Hybrid strategy, chosen per maze:
  * trivial cases (adjacent, enclosed, wall-free) answered directly;
  * lattice / corridor mazes use a bidirectional cell BFS on a padded
    flat grid, with a direction-agnostic corridor walk whenever a
    frontier collapses to a single cell;
  * everything else uses a bidirectional bit-parallel BFS where the
    whole grid is one Python int and a BFS layer is a few shifts/ANDs.
    If that degenerates into a long single-cell corridor, it restarts
    with the cell solver.
"""
import os
import sys

# '.SE' -> '1' (open), '#\n' -> '0' (blocked).  The newline column of the
# joined rows becomes a zero padding column, which stops horizontal
# shifts from wrapping between rows.
_TABLE = bytes.maketrans(b".SE#\n", b"11100")
_WALL = 35  # ord('#')


def solve_cell(rows, R, C, sr, sc, er, ec):
    """Bidirectional BFS over individual cells on a wall-padded grid.

    The padding border means neighbour offsets (+-1, +-W) never need
    bounds checks.  The smaller frontier is always expanded next; a
    one-cell frontier is walked straight down its corridor until it
    branches, dies, or meets the other side's visited ball.  The first
    layer that touches the other ball contains an optimal meeting
    cell, so the minimum over that layer is the exact distance.
    """
    W = C + 2
    grid = bytearray(b"#" * ((R + 2) * W))
    for r in range(R):
        a = (r + 1) * W + 1
        grid[a:a + C] = rows[r]
    size = (R + 2) * W
    dist_a = [-1] * size
    dist_b = [-1] * size
    s = (sr + 1) * W + sc + 1
    e = (er + 1) * W + ec + 1
    dist_a[s] = 0
    dist_b[e] = 0
    front_a = [s]
    front_b = [e]
    da = 0
    db = 0
    while True:
        if len(front_a) > len(front_b):
            front_a, front_b = front_b, front_a
            dist_a, dist_b = dist_b, dist_a
            da, db = db, da
        if len(front_a) == 1:
            # Corridor walk: follow the unique continuation cell by
            # cell without rebuilding frontier lists each step.
            pos = front_a[0]
            while True:
                cand1 = cand2 = cand3 = cand4 = -1
                ncand = 0
                best = -1
                n = pos + 1
                if dist_a[n] < 0 and grid[n] != _WALL:
                    d = dist_b[n]
                    if d >= 0:
                        best = d
                    else:
                        cand1 = n
                        ncand = 1
                n = pos - 1
                if dist_a[n] < 0 and grid[n] != _WALL:
                    d = dist_b[n]
                    if d >= 0:
                        if best < 0 or d < best:
                            best = d
                    elif ncand == 0:
                        cand1 = n
                        ncand = 1
                    elif ncand == 1:
                        cand2 = n
                        ncand = 2
                    elif ncand == 2:
                        cand3 = n
                        ncand = 3
                    else:
                        cand4 = n
                        ncand = 4
                n = pos + W
                if dist_a[n] < 0 and grid[n] != _WALL:
                    d = dist_b[n]
                    if d >= 0:
                        if best < 0 or d < best:
                            best = d
                    elif ncand == 0:
                        cand1 = n
                        ncand = 1
                    elif ncand == 1:
                        cand2 = n
                        ncand = 2
                    elif ncand == 2:
                        cand3 = n
                        ncand = 3
                    else:
                        cand4 = n
                        ncand = 4
                n = pos - W
                if dist_a[n] < 0 and grid[n] != _WALL:
                    d = dist_b[n]
                    if d >= 0:
                        if best < 0 or d < best:
                            best = d
                    elif ncand == 0:
                        cand1 = n
                        ncand = 1
                    elif ncand == 1:
                        cand2 = n
                        ncand = 2
                    elif ncand == 2:
                        cand3 = n
                        ncand = 3
                    else:
                        cand4 = n
                        ncand = 4
                if best >= 0:
                    return da + 1 + best
                if ncand == 0:
                    return -1
                if ncand > 1:
                    front_a = [cand1, cand2, cand3, cand4][:ncand]
                    da += 1
                    for x in front_a:
                        dist_a[x] = da
                    break
                pos = cand1
                da += 1
                dist_a[pos] = da
            continue
        # Ordinary layer expansion of the smaller frontier.
        nd = da + 1
        nxt = []
        append = nxt.append
        best = -1
        for pos in front_a:
            n = pos + 1
            if dist_a[n] < 0 and grid[n] != _WALL:
                d = dist_b[n]
                if d >= 0:
                    if best < 0 or d < best:
                        best = d
                else:
                    dist_a[n] = nd
                    append(n)
            n = pos - 1
            if dist_a[n] < 0 and grid[n] != _WALL:
                d = dist_b[n]
                if d >= 0:
                    if best < 0 or d < best:
                        best = d
                else:
                    dist_a[n] = nd
                    append(n)
            n = pos + W
            if dist_a[n] < 0 and grid[n] != _WALL:
                d = dist_b[n]
                if d >= 0:
                    if best < 0 or d < best:
                        best = d
                else:
                    dist_a[n] = nd
                    append(n)
            n = pos - W
            if dist_a[n] < 0 and grid[n] != _WALL:
                d = dist_b[n]
                if d >= 0:
                    if best < 0 or d < best:
                        best = d
                else:
                    dist_a[n] = nd
                    append(n)
        if best >= 0:
            return nd + best
        if not nxt:
            return -1
        front_a = nxt
        da = nd


def solve_bits(joined, C, s_pos, e_pos):
    """Bidirectional bit-parallel BFS; returns None to request a
    restart with the cell solver when the search degenerates into a
    long single-cell corridor (where per-layer big-int shifts lose to
    walking cells).

    The joined rows become one int, first character most significant.
    Neighbours of a frontier are shifts by 1 (left/right) and by C+1
    (up/down, skipping the zero padding column).  The E side expands
    16 layers first, then the S side 16, then whichever frontier has
    the smaller popcount in chunks of 8.  Every layer is checked
    against the other side's visited ball; the first touching layer
    yields the exact distance (the touching cell sits in the other
    side's last or second-last layer, with a full layer scan as a
    safety net).
    """
    W = C + 1
    L = len(joined)
    open_mask = int(joined.translate(_TABLE), 2)
    # Side A starts as the E side, side B as the S side; the tuples
    # swap whenever the other frontier should expand next.
    front_a = 1 << (L - 1 - e_pos)
    front_b = 1 << (L - 1 - s_pos)
    avail_a = open_mask ^ front_a
    avail_b = open_mask ^ front_b
    seen_a = front_a
    seen_b = front_b
    layers_a = [front_a]
    layers_b = [front_b]
    da = 0
    db = 0
    chunk = 16
    phase = 0
    expansions = 0
    next_checkpoint = 64
    while True:
        for _ in range(chunk):
            f = front_a
            nf = ((f << 1) | (f >> 1) | (f << W) | (f >> W)) & avail_a
            if not nf:
                return -1
            da += 1
            expansions += 1
            if nf & seen_b:
                prev_b = layers_b[-2] if len(layers_b) > 1 else 0
                rest = seen_b & ~layers_b[-1] & ~prev_b
                if nf & rest:
                    for k, layer in enumerate(layers_b):
                        if nf & layer:
                            return da + k
                if nf & prev_b:
                    return da + db - 1
                return da + db
            avail_a &= ~nf
            seen_a |= nf
            layers_a.append(nf)
            front_a = nf
        if expansions >= next_checkpoint:
            next_checkpoint += 64
            ca = front_a.bit_count()
            cb = front_b.bit_count()
            lo = ca if ca < cb else cb
            hi = cb if ca < cb else ca
            if lo == 1 and (hi >= 6 or (hi == 1 and expansions >= 128)):
                return None
        if phase == 0:
            phase = 1
            front_a, front_b = front_b, front_a
            avail_a, avail_b = avail_b, avail_a
            seen_a, seen_b = seen_b, seen_a
            layers_a, layers_b = layers_b, layers_a
            da, db = db, da
            chunk = 16
            continue
        phase = 2
        if front_a.bit_count() > front_b.bit_count():
            front_a, front_b = front_b, front_a
            avail_a, avail_b = avail_b, avail_a
            seen_a, seen_b = seen_b, seen_a
            layers_a, layers_b = layers_b, layers_a
            da, db = db, da
        chunk = 8


def _is_lattice(rows, sr, sc):
    """True when the parity class diagonally opposite S is almost all
    wall: the pillar lattice of a corridor maze (or the wall rows of
    a snake), where cell BFS beats bit-parallel layers."""
    wall = 0
    total = 0
    c0 = 1 - (sc & 1)
    for row in rows[1 - (sr & 1)::2]:
        seg = row[c0::2]
        wall += seg.count(b"#")
        total += len(seg)
    return total > 0 and wall * 10 >= total * 9


def _enclosed(rows, R, C, r, c):
    return ((r == 0 or rows[r - 1][c] == _WALL)
            and (r == R - 1 or rows[r + 1][c] == _WALL)
            and (c == 0 or rows[r][c - 1] == _WALL)
            and (c == C - 1 or rows[r][c + 1] == _WALL))


def solve_one(rows, R, C):
    joined = b"\n".join(rows)
    if len(joined) != R * (C + 1) - 1:
        rows = [(row + b"#" * C)[:C] for row in rows]
        joined = b"\n".join(rows)
    s_pos = joined.find(b"S")
    e_pos = joined.find(b"E")
    sr, sc = divmod(s_pos, C + 1)
    er, ec = divmod(e_pos, C + 1)
    manhattan = abs(sr - er) + abs(sc - ec)
    if manhattan == 1:
        return 1
    walls = joined.count(b"#")
    if walls == 0:
        return manhattan
    if (_enclosed(rows, R, C, sr, sc)
            or _enclosed(rows, R, C, er, ec)):
        return -1
    cells = R * C
    if R <= 3 or C <= 3:
        # Thin strip: walk cells when it is open or a single
        # corridor, use bit layers for the branched middle ground.
        if walls * 5 < cells or walls * 20 > cells * 9:
            return solve_cell(rows, R, C, sr, sc, er, ec)
    elif (cells >= 2500 and cells * 38 <= walls * 100 <= cells * 65
            and _is_lattice(rows, sr, sc)):
        return solve_cell(rows, R, C, sr, sc, er, ec)
    answer = solve_bits(joined, C, s_pos, e_pos)
    if answer is None:
        return solve_cell(rows, R, C, sr, sc, er, ec)
    return answer


def solve_all(data):
    if data[:3] == b"\xef\xbb\xbf":
        data = data[3:]
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    lines = data.split(b"\n")
    if not lines or not lines[0].strip():
        return b""
    total = int(lines[0])
    idx = 1
    out = []
    for _ in range(total):
        while idx < len(lines) and not lines[idx].strip():
            idx += 1
        head = lines[idx].split()
        idx += 1
        R = int(head[0])
        C = int(head[1])
        rows = lines[idx:idx + R]
        idx += R
        out.append(str(solve_one(rows, R, C)))
    return ("\n".join(out) + "\n").encode()


def main():
    in_path = None
    out_path = None
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            in_path = "/input/" + name
            out_path = "/output/" + name[:-3] + ".out"
            break
    if in_path is None:
        # Local fallback only; the grader always provides /input.
        argv = sys.argv
        if len(argv) > 2:
            in_path, out_path = argv[1], argv[2]
        elif os.environ.get("INPUT"):
            in_path = os.environ["INPUT"]
            out_path = os.environ.get("OUTPUT")
    if in_path is None:
        sys.stdout.buffer.write(solve_all(sys.stdin.buffer.read()))
        return
    with open(in_path, "rb") as fh:
        result = solve_all(fh.read())
    if out_path is None:
        sys.stdout.buffer.write(result)
        return
    try:
        with open(out_path, "wb") as fh:
            fh.write(result)
    except FileNotFoundError:
        os.makedirs(os.path.dirname(out_path), exist_ok=True)
        with open(out_path, "wb") as fh:
            fh.write(result)


if __name__ == "__main__":
    main()
