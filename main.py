import os
import sys

# Translate maze bytes to a '0'/'1' string for int(..., 2): walls and row
# separators become '0' (the separator is the pad wall column), open cells '1'.
_TRANS = bytearray(range(256))
for _ch in b'#\n':
    _TRANS[_ch] = 48
for _ch in b'.SE':
    _TRANS[_ch] = 49
_TRANS = bytes(_TRANS)


def bi_cell(chunk, w, s, e):
    """Bidirectional BFS on padded bytearray grids, expanding the smaller
    frontier. Two grids (one per side) so a neighbour check is a single
    compare; meeting is detected when a newly discovered cell is already
    visited by the other side."""
    base = b'#' * w + chunk.replace(b'\n', b'#') + b'#' + b'#' * w
    ga = bytearray(base)
    gb = bytearray(base)
    ga[s] = 35
    gb[e] = 35
    fa = [s]
    fb = [e]
    da = 0
    db = 0
    while fa and fb:
        if len(fb) < len(fa):
            ga, gb = gb, ga
            fa, fb = fb, fa
            da, db = db, da
        da += 1
        nxt = []
        append = nxt.append
        grid = ga
        other = gb
        for p in fa:
            q = p - 1
            if grid[q] != 35:
                if other[q] == 35:
                    return da + db
                grid[q] = 35
                append(q)
            q = p + 1
            if grid[q] != 35:
                if other[q] == 35:
                    return da + db
                grid[q] = 35
                append(q)
            q = p - w
            if grid[q] != 35:
                if other[q] == 35:
                    return da + db
                grid[q] = 35
                append(q)
            q = p + w
            if grid[q] != 35:
                if other[q] == 35:
                    return da + db
                grid[q] = 35
                append(q)
        fa = nxt
    return -1


def solve(chunk):
    # chunk: maze rows joined by b'\n', no trailing newline
    c = chunk.find(b'\n')
    if c < 0:
        c = len(chunk)
        r = 1
    else:
        r = (len(chunk) + 1) // (c + 1)
    w = c + 1  # padded width: one wall column at the end of each row
    so = chunk.find(b'S')
    eo = chunk.find(b'E')
    sr, sc = divmod(so, w)
    er, ec = divmod(eo, w)
    dr = er - sr
    dc = ec - sc
    d0 = abs(dr) + abs(dc)  # Manhattan distance: lower bound on the answer
    if d0 == 1:
        return 1
    n = r * c
    if chunk.find(b'#') < 0:
        return d0
    if r == 1 or c == 1:
        lo, hi = (so, eo) if so < eo else (eo, so)
        return -1 if b'#' in chunk[lo:hi] else d0
    s = (sr + 1) * w + sc
    e = (er + 1) * w + ec

    # Wall density, sampled on large mazes (exact count is surprisingly
    # expensive: it costs per match). Only used to pick the search.
    if n <= 8192:
        wall_frac = chunk.count(b'#') / n
    else:
        sample = chunk[::17]
        wall_frac = sample.count(b'#') / len(sample) * w / c

    # Rough cost estimates (microseconds) to pick the search per maze.
    cell_est = n * (1.0 - wall_frac) * 0.26 + 20.0
    bit_level = 0.45 + n * 0.00017
    mono_step = 0.30 + n * 0.00010
    setup_bit = 5.0 + n * 0.003
    mono_try = wall_frac <= 0.28 and d0 * mono_step + setup_bit < 0.75 * cell_est
    bit_try = wall_frac < 0.44 and d0 * bit_level + setup_bit < cell_est

    if mono_try or bit_try:
        # Bitset layout: bit i (from the low end) is string position i if we
        # reverse the '0'/'1' string, else position L-1-i. Orient so S is
        # in the low half: frontier integers then grow gradually.
        t = chunk.translate(_TRANS) + b'0'
        si = sr * w + sc
        ei = er * w + ec
        length = len(t)
        if si <= length // 2:
            t = t[::-1]
            s_bit = 1 << si
            e_bit = 1 << ei
            down = w
            right = 1
        else:
            s_bit = 1 << (length - 1 - si)
            e_bit = 1 << (length - 1 - ei)
            down = -w
            right = -1
        open_mask = int(t, 2)

        if mono_try:
            # Monotone attempt: only moves that reduce the Manhattan
            # distance. Success in exactly d0 steps proves answer == d0.
            # No visited set needed: the distance-to-E strictly decreases.
            f = s_bit
            va = down if dr > 0 else -down if dr < 0 else 0
            hb = right if dc > 0 else -right if dc < 0 else 0
            steps = 0
            if va > 0 and hb > 0:
                while f and steps < d0:
                    steps += 1
                    f = ((f << va) | (f << hb)) & open_mask
            elif va > 0 and hb < 0:
                hb = -hb
                while f and steps < d0:
                    steps += 1
                    f = ((f << va) | (f >> hb)) & open_mask
            elif va < 0 and hb > 0:
                va = -va
                while f and steps < d0:
                    steps += 1
                    f = ((f >> va) | (f << hb)) & open_mask
            elif va < 0 and hb < 0:
                va = -va
                hb = -hb
                while f and steps < d0:
                    steps += 1
                    f = ((f >> va) | (f >> hb)) & open_mask
            elif va:
                if va > 0:
                    while f and steps < d0:
                        steps += 1
                        f = (f << va) & open_mask
                else:
                    va = -va
                    while f and steps < d0:
                        steps += 1
                        f = (f >> va) & open_mask
            elif hb > 0:
                while f and steps < d0:
                    steps += 1
                    f = (f << hb) & open_mask
            else:
                hb = -hb
                while f and steps < d0:
                    steps += 1
                    f = (f >> hb) & open_mask
            # Frontier cells may overshoot E's row/column, so success is
            # exactly E being in the frontier after d0 steps.
            if f & e_bit:
                return d0
            # Monotone failed: the answer exceeds d0 (or is -1).
            bit_try = wall_frac < 0.44 and d0 * bit_level < cell_est

        if bit_try:
            # Bitset BFS: one big-integer shift/OR/AND set per level.
            # avail = open cells not yet visited.
            break_even = cell_est / bit_level
            cap = int(max(2 * d0 + 64, break_even))
            avail = open_mask ^ s_bit
            f = s_bit
            dist = 0
            while f and dist < cap:
                dist += 1
                nf = ((f << 1) | (f >> 1) | (f << w) | (f >> w)) & avail
                if dist >= d0 and nf & e_bit:
                    return dist
                avail ^= nf
                f = nf
                # A frontier that stays tiny means a long corridor: cell
                # BFS will be far cheaper than thousands of bitset levels.
                if dist == 32 and d0 >= 64 and f.bit_count() <= 4:
                    break
                if dist == 96 and d0 >= 128 and f.bit_count() <= 8:
                    break
            else:
                if not f:
                    return -1
            # Abandoned (cap or corridor): fall through to cell BFS.
    return bi_cell(chunk, w, s, e)


def main():
    try:
        names = os.listdir('/input')
    except OSError:
        names = []
    if names:
        name = names[0]
        with open('/input/' + name, 'rb') as fh:
            data = fh.read()
        out_path = '/output/' + (name[:-3] + '.out' if name.endswith('.in') else name + '.out')
    else:
        data = sys.stdin.buffer.read()
        out_path = None
    answers = []
    for chunk in data.split(b'\n\n'):
        if chunk.endswith(b'\n'):
            chunk = chunk[:-1]
        if chunk:
            answers.append(str(solve(chunk)))
    text = '\n'.join(answers) + '\n'
    if out_path is not None:
        with open(out_path, 'w') as fh:
            fh.write(text)
    else:
        sys.stdout.write(text)


if __name__ == '__main__':
    main()
