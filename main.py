# 64-Maze Blitz solver (make.fun program/v1, Python 3.13 stdlib only).
# Reads a batch of mazes and writes one shortest-path length per line.
# Grading mode: reads /input/<id>.in, writes /output/<id>.out.
# Sample mode: stdin -> stdout (when no /input case file exists).
#
# Design: three exact shortest-path engines behind cheap gates that
# only choose WHICH exact method runs (correctness never depends on
# a gate):
#   1. junction-graph compression -- contract every maximal straight
#      corridor into one weighted edge between junction cells (S/E
#      forced); Dijkstra on the contracted graph equals the grid
#      distance. Wins on long-corridor mazes (serpentines, spirals)
#      where the answer is thousands of steps but junctions are few.
#      Gate: exact whole-grid classification (node_count <= 4096 and
#      8*node_count <= free_cells), a 32-row sample pre-gate on huge
#      grids, and a mid-size dense skip.
#   2. column-strip bit-parallel BFS -- the grid is split into
#      vertical strips of 64 columns, one bigint per strip; a BFS
#      level touches only strips holding frontier cells, so the
#      per-level cost tracks the frontier's footprint. A deque
#      fallback with a recalibrated trigger (fires only when the
#      whole remaining problem is provably small) covers thin-neck
#      mazes opening into wide chambers.
#   3. whole-grid bit-parallel BFS (the base engine): one bigint of
#      free cells, stride C+1 with a per-row guard bit; fully-open
#      mazes shortcut to Manhattan distance; an adaptive deque
#      fallback at levels 500 and 3000 (tiny frontier + path-like
#      explored region + cost model) restarts long thin paths with a
#      padded flat deque BFS.
# The block is joined and parsed ONCE per maze; the gate and every
# engine share that parse, so a maze delegated to the base engine
# pays exactly the base solver's own cost.
import heapq
import os
import sys

_TR = bytes.maketrans(b'.SE#', b'1110')
# newline (0x0A) must map to '0' (the per-row guard bit), as in the
# submitted solver
_TR = _TR[:10] + b'0' + _TR[11:]

_SWITCH_LEVEL = 500
_SWITCH_FRONTIER = 4
_SWITCH_LEVEL_2 = 3000
_SWITCH_FRONTIER_2 = 8

_GATE_MAX_NODES = 4096
_GATE_RATIO = 8

_STRIP_W = 64
_UNVIS_FACTOR = 6

# Optional path statistics (bench instrumentation; None = disabled,
# costs one `is not None` test per maze).
_STATS = None


def _note(path):
    if _STATS is not None:
        _STATS[path] = _STATS.get(path, 0) + 1


def bfs_flat(rows, R, C, sr, sc, er, ec):
    # Padded flat-array deque BFS (verbatim from the submitted
    # solver). Exact; used for long thin paths.
    W = C + 2
    wall = b'#' * W
    flat = wall + b''.join(b'#' + row + b'#' for row in rows) + wall
    dist = [-1] * ((R + 2) * W)
    s = (sr + 1) * W + (sc + 1)
    e = (er + 1) * W + (ec + 1)
    dist[s] = 0
    q = [s]
    head = 0
    while head < len(q):
        cur = q[head]
        head += 1
        nd = dist[cur] + 1
        nb = cur - 1
        if nb == e:
            return nd
        if dist[nb] < 0 and flat[nb] != 35:
            dist[nb] = nd
            q.append(nb)
        nb = cur + 1
        if nb == e:
            return nd
        if dist[nb] < 0 and flat[nb] != 35:
            dist[nb] = nd
            q.append(nb)
        nb = cur - W
        if nb == e:
            return nd
        if dist[nb] < 0 and flat[nb] != 35:
            dist[nb] = nd
            q.append(nb)
        nb = cur + W
        if nb == e:
            return nd
        if dist[nb] < 0 and flat[nb] != 35:
            dist[nb] = nd
            q.append(nb)
    return -1


def _hybrid_core(rows, R, C, free, si, ei):
    # The submitted solver's BFS loop, verbatim logic; `free`, `si`,
    # `ei` are precomputed by the caller (bit index of a cell in the
    # joined block = r*(C+1)+c, MSB-first).
    S = C + 1                      # stride (guard bit per row)
    N = R * S - 1                  # bits in block
    sbit = 1 << (N - 1 - si)
    ebit = 1 << (N - 1 - ei)
    sr, sc = si // S, si % S
    er, ec = ei // S, ei % S
    # Fully open maze: Manhattan distance, no BFS at all.
    if free.bit_count() == R * C:
        return abs(sr - er) + abs(sc - ec)
    u = free ^ sbit                # unvisited free cells
    f = sbit
    d = 1
    while True:
        f = ((f << 1) | (f >> 1) | (f << S) | (f >> S)) & u
        if not f:
            return -1
        if f & ebit:
            return d
        u ^= f
        if d == _SWITCH_LEVEL or d == _SWITCH_LEVEL_2:
            lim = _SWITCH_FRONTIER if d == _SWITCH_LEVEL else \
                _SWITCH_FRONTIER_2
            if f.bit_count() <= lim:
                visited = (free ^ u).bit_count()
                if visited <= (2 if d == _SWITCH_LEVEL else 3) * d:
                    unvis = u.bit_count()
                    level_cost = 0.3 + N / 6000.0   # us per BFS level
                    if unvis * level_cost > free.bit_count() * 0.4:
                        return bfs_flat(rows, R, C, sr, sc, er, ec)
        d += 1


def _hybrid_solve(rows, R, C):
    # The submitted solve_maze, unchanged (own join + parse).
    block = b'\n'.join(rows)
    si = block.find(b'S')
    ei = block.find(b'E')
    free = int(block.translate(_TR), 2)
    return _hybrid_core(rows, R, C, free, si, ei)


def _compress_solve(rows, R, C, block, free_big, si, ei):
    """Exact distance via the junction graph, or None when the maze
    does not pass the compression gate. Preconditions (caller):
    R*(C+1) >= 8192, block contains at least one '#', S and E exist.
    `free_big` is the caller's shared whole-grid parse."""
    S = C + 1
    sr, sc = si // S, si % S
    er, ec = ei // S, ei % S
    if R * S >= 65536:
        # Sample gate for huge grids, BEFORE the classification:
        # classifying all bits costs ~ms, pure tax when the maze is
        # junction-dense. Classify 32 evenly spaced rows from
        # per-row ints; bail if the sampled node fraction is clearly
        # over the gate (3/16 vs the gate's 1/8, sampling margin).
        idxs = sorted({round(i * (R - 1) / 31.0) for i in range(32)})
        cache = {}

        def rowint(r):
            if r not in cache:
                cache[r] = int(rows[r].translate(_TR), 2)
            return cache[r]

        s_nodes = 0
        s_free = 0
        for r in idxs:
            fr = rowint(r)
            up = rowint(r - 1) if r > 0 else 0
            dn = rowint(r + 1) if r < R - 1 else 0
            hL = fr & (fr >> 1)
            hR = fr & (fr << 1)
            hU = fr & up
            hD = fr & dn
            nd = fr & ~((hL & hR & ~hU & ~hD) |
                        (hU & hD & ~hL & ~hR))
            s_nodes += nd.bit_count()
            s_free += fr.bit_count()
        if s_free and s_nodes * 16 > s_free * 3:
            return None
    free_cells = free_big.bit_count()
    if free_cells > 8192 and R * S < 32768:
        # Mid-size junction-dense territory (catC/catD archetype):
        # bit-parallel is already fast, answers are short, and the
        # classification + graph attempt measurably taxes. (In v2
        # this check costs nothing extra: free_cells comes from the
        # shared parse the hybrid core needs anyway.)
        return None
    hasL = free_big & (free_big >> 1)
    hasR = free_big & (free_big << 1)
    hasU = free_big & (free_big >> S)
    hasD = free_big & (free_big << S)
    nodes_big = free_big & ~((hasL & hasR & ~hasU & ~hasD) |
                             (hasU & hasD & ~hasL & ~hasR))
    node_count = nodes_big.bit_count() + 2  # + forced S/E
    if node_count > _GATE_MAX_NODES or node_count * _GATE_RATIO > free_cells:
        return None
    # Gate passed: build the contracted graph from per-row ints.
    f = [int(r.translate(_TR), 2) for r in rows]
    full = (1 << C) - 1
    sH = [0] * R
    sV = [0] * R
    nodes_r = [0] * R
    for r in range(R):
        fr = f[r]
        up = f[r - 1] if r > 0 else 0
        dn = f[r + 1] if r < R - 1 else 0
        hasL = fr & (fr >> 1)
        hasR = fr & (fr << 1)
        hasU = fr & up
        hasD = fr & dn
        sH[r] = hasL & hasR & ~hasU & ~hasD & full
        sV[r] = hasU & hasD & ~hasL & ~hasR & full
        nodes_r[r] = fr & ~(sH[r] | sV[r]) & full
    nodes_r[sr] |= 1 << (C - 1 - sc)
    nodes_r[er] |= 1 << (C - 1 - ec)

    # index nodes; per-row sorted node columns
    index = {}
    cols_r = [None] * R
    n = 0
    for r in range(R):
        x = nodes_r[r]
        cols = []
        while x:
            b = x & -x
            p = b.bit_length() - 1
            c = C - 1 - p
            index[r * C + c] = n
            n += 1
            cols.append(c)
            x ^= b
        cols.sort()
        cols_r[r] = cols
    adj = [[] for _ in range(n)]

    def add_edge(a, b, w):
        adj[a].append((b, w))
        adj[b].append((a, w))

    # horizontal edges: consecutive node columns in a row
    for r in range(R):
        cols = cols_r[r]
        fr = f[r]
        shr = sH[r]
        base = r * C
        for i in range(len(cols) - 1):
            c1 = cols[i]
            c2 = cols[i + 1]
            gap = c2 - c1 - 1
            if gap:
                mask = ((1 << gap) - 1) << (C - c2)
                if (fr & mask) != mask or (shr & mask) != mask:
                    continue
            add_edge(index[base + c1], index[base + c2], c2 - c1)
    # vertical edges: adjacent-row node pairs (weight 1)
    for r in range(R - 1):
        inter = nodes_r[r] & nodes_r[r + 1]
        x = inter
        while x:
            b = x & -x
            p = b.bit_length() - 1
            c = C - 1 - p
            add_edge(index[r * C + c], index[(r + 1) * C + c], 1)
            x ^= b
    # vertical segments: from a node, if the cell below is straightV
    # and not itself a node, walk the run to the next node below.
    for r in range(R - 1):
        x = nodes_r[r]
        while x:
            b = x & -x
            p = b.bit_length() - 1
            c = C - 1 - p
            bit = 1 << p
            if (sV[r + 1] & bit) and not (nodes_r[r + 1] & bit):
                rr = r + 1
                while (sV[rr] & bit) and not (nodes_r[rr] & bit):
                    rr += 1
                # (rr, c) is a node by construction (free, not sV,
                # has a free neighbour above so it is not sH either)
                if nodes_r[rr] & bit:
                    add_edge(index[r * C + c], index[rr * C + c], rr - r)
            x ^= b

    s_idx = index[sr * C + sc]
    e_idx = index[er * C + ec]
    dist = [-1] * n
    dist[s_idx] = 0
    pq = [(0, s_idx)]
    while pq:
        d, v = heapq.heappop(pq)
        if d != dist[v]:
            continue
        if v == e_idx:
            return d
        for w, wt in adj[v]:
            nd = d + wt
            if dist[w] < 0 or nd < dist[w]:
                dist[w] = nd
                heapq.heappush(pq, (nd, w))
    return -1


def _strip_solve(rows, R, C, sr, sc, er, ec):
    # Column-strip bit-parallel BFS (from proto_stack): the grid is
    # split into vertical strips of 64 columns, each strip its own
    # bigint (uniform stride W+1, last strip wall-padded). A BFS
    # level only touches strips that hold frontier cells (plus
    # neighbours for cross-strip flow), so per-level cost tracks the
    # frontier's footprint instead of the whole grid. Deque fallback
    # with the recalibrated trigger (see module header).
    W = _STRIP_W if C > _STRIP_W else C
    S = W + 1
    nstrips = (C + W - 1) // W
    N = R * S - 1
    free = []
    for k in range(nstrips):
        blk = b'\n'.join(row[k * W:(k + 1) * W].ljust(W, b'#')
                         for row in rows)
        free.append(int(blk.translate(_TR), 2))
    total_free = 0
    for x in free:
        total_free += x.bit_count()
    if total_free == R * C:
        return abs(sr - er) + abs(sc - ec)
    ks, ls = divmod(sc, W)
    ke, le = divmod(ec, W)
    sbit = 1 << (N - 1 - (sr * S + ls))
    ebit = 1 << (N - 1 - (er * S + le))
    u = free[:]
    u[ks] ^= sbit
    f = [0] * nstrips
    f[ks] = sbit
    # column masks (bit of local col 0 / col W-1 in every row)
    left_mask = 0
    right_mask = 0
    for r in range(R):
        left_mask |= 1 << (N - 1 - r * S)
        right_mask |= 1 << (N - 1 - (r * S + W - 1))
    active = {ks}
    d = 1
    while True:
        # strips that can receive or spread this level
        cand = set()
        for k in active:
            cand.add(k)
            if k > 0:
                cand.add(k - 1)
            if k < nstrips - 1:
                cand.add(k + 1)
        newf = [0] * nstrips
        any_new = False
        for k in cand:
            fk = f[k]
            spread = ((fk << 1) | (fk >> 1) | (fk << S) | (fk >> S))
            inflow = 0
            if k > 0:
                inflow |= (f[k - 1] & right_mask) << (W - 1)
            if k < nstrips - 1:
                inflow |= (f[k + 1] & left_mask) >> (W - 1)
            nf = (spread | inflow) & u[k]
            newf[k] = nf
            if nf:
                any_new = True
        if not any_new:
            return -1
        if newf[ke] & ebit:
            return d
        new_active = set()
        for k in cand:
            if newf[k]:
                u[k] ^= newf[k]
                new_active.add(k)
        f = newf
        active = new_active
        if d == _SWITCH_LEVEL or d == _SWITCH_LEVEL_2:
            lim = _SWITCH_FRONTIER if d == _SWITCH_LEVEL else \
                _SWITCH_FRONTIER_2
            fcount = 0
            for k in active:
                fcount += f[k].bit_count()
            if fcount <= lim:
                unvis = 0
                for x in u:
                    unvis += x.bit_count()
                visited = total_free - unvis
                if visited <= (2 if d == _SWITCH_LEVEL else 3) * d \
                        and unvis <= _UNVIS_FACTOR * d:
                    return bfs_flat(rows, R, C, sr, sc, er, ec)
        d += 1


def solve_maze(rows, R, C):
    # Orchestration (v2):
    # 1. small grids -> the submitted hybrid solver, untouched;
    # 2. one join; S/E located once;
    # 3. no wall byte at all -> Manhattan for the price of the scan
    #    (BEFORE any delegation, fixing proto_stack's open-grid tax);
    # 4. one shared whole-grid parse;
    # 5. near-solid-free huge grids (>= 90% free) -> hybrid core:
    #    the compression gate cannot pass there and strips lose when
    #    the frontier runs wide; the threshold stays well clear of
    #    the serpentine family (~50% free);
    # 6. compression gate (shared parse; sample pre-gate on huge
    #    grids; mid-size dense skip);
    # 7. medium grids -> hybrid core (strip loop overhead > savings);
    # 8. open-ish grids (free >= 50%) -> hybrid core (strips lose
    #    when the frontier runs wide);
    # 9. strips (wall-dense big grids: the neck family).
    N = R * (C + 1)
    if N < 8192:
        _note('small-hybrid')
        return _hybrid_solve(rows, R, C)
    block = b'\n'.join(rows)
    si = block.find(b'S')
    ei = block.find(b'E')
    if si < 0 or ei < 0:
        return -1  # degenerate maze (no S or no E): no path exists
    S = C + 1
    sr, sc = si // S, si % S
    er, ec = ei // S, ei % S
    if b'#' not in block:
        _note('manhattan-nowall')
        return abs(sr - er) + abs(sc - ec)
    free = int(block.translate(_TR), 2)
    free_cells = free.bit_count()
    if N >= 65536 and R >= 32 and C >= 32 \
            and free_cells * 10 >= R * C * 9:
        _note('huge-open-hybrid')
        return _hybrid_core(rows, R, C, free, si, ei)
    res = _compress_solve(rows, R, C, block, free, si, ei)
    if res is not None:
        _note('compress')
        return res
    if N < 32768:
        _note('mid-hybrid')
        return _hybrid_core(rows, R, C, free, si, ei)
    if free_cells * 2 >= R * C:
        _note('open-hybrid')
        return _hybrid_core(rows, R, C, free, si, ei)
    _note('strips')
    return _strip_solve(rows, R, C, sr, sc, er, ec)


def solve_all(data):
    lines = data.split(b'\n')
    n = len(lines)
    i = 0
    while i < n and not lines[i].strip():
        i += 1
    if i >= n:
        return b''
    T = int(lines[i])
    i += 1
    out = []
    ap = out.append
    for _ in range(T):
        while i < n and not lines[i].strip():
            i += 1
        R, C = map(int, lines[i].split())
        i += 1
        rows = lines[i:i + R]
        i += R
        ap(str(solve_maze(rows, R, C)).encode())
    return b'\n'.join(out) + b'\n'


def main():
    try:
        names = os.listdir('/input')
    except OSError:
        names = []
    in_name = None
    for nm in names:
        if nm.endswith('.in'):
            in_name = nm
            break
    if in_name is not None:
        with open('/input/' + in_name, 'rb') as fh:
            data = fh.read()
        res = solve_all(data)
        out_name = in_name[:-3] + '.out'
        try:
            os.makedirs('/output', exist_ok=True)
        except OSError:
            pass
        with open('/output/' + out_name, 'wb') as fh:
            fh.write(res)
    else:
        data = sys.stdin.buffer.read()
        if data:
            sys.stdout.buffer.write(solve_all(data))


if __name__ == '__main__':
    main()
