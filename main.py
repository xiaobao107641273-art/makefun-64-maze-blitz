"""Fastest maze solver: bidirectional bitboard BFS, cell-level fallback.

Reads a batch of mazes from /input/<id>.in (MAKEFUN_INPUT_DIR overrides)
and writes the fewest-step count, or -1, per maze to /output/<id>.out.
"""
import os

TABLE = bytes.maketrans(b'.#SE', b'1011')


def cell_bidirectional(grid, width):
    """Level-by-level bidirectional BFS over a wall-padded flat grid."""
    grid = b'#' * width + grid + b'#' * width
    start = grid.find(83)
    goal = grid.find(69)
    size = len(grid)
    dist_f = [-1] * size
    dist_b = [-1] * size
    dist_f[start] = 0
    dist_b[goal] = 0
    front_f = [start]
    front_b = [goal]
    depth_f = depth_b = 0
    best = size + 1
    while front_f and front_b:
        if len(front_b) < len(front_f):
            front_f, front_b = front_b, front_f
            dist_f, dist_b = dist_b, dist_f
            depth_f, depth_b = depth_b, depth_f
        depth_f += 1
        nxt = []
        append = nxt.append
        for x in front_f:
            y = x - 1
            if grid[y] != 35 and dist_f[y] < 0:
                dist_f[y] = depth_f
                append(y)
                if 0 <= dist_b[y] and depth_f + dist_b[y] < best:
                    best = depth_f + dist_b[y]
            y = x + 1
            if grid[y] != 35 and dist_f[y] < 0:
                dist_f[y] = depth_f
                append(y)
                if 0 <= dist_b[y] and depth_f + dist_b[y] < best:
                    best = depth_f + dist_b[y]
            y = x - width
            if grid[y] != 35 and dist_f[y] < 0:
                dist_f[y] = depth_f
                append(y)
                if 0 <= dist_b[y] and depth_f + dist_b[y] < best:
                    best = depth_f + dist_b[y]
            y = x + width
            if grid[y] != 35 and dist_f[y] < 0:
                dist_f[y] = depth_f
                append(y)
                if 0 <= dist_b[y] and depth_f + dist_b[y] < best:
                    best = depth_f + dist_b[y]
        front_f = nxt
        if depth_f + depth_b >= best - 1:
            break
    return -1 if best > size else best


def solve(grid, width):
    """Bidirectional bitboard BFS; fall back to cell BFS on corridors.

    One bit per cell in a Python int: a whole frontier expands with a
    few C-level shifts.  Long one-cell corridors need thousands of
    layers, so past a layer cap (scaled by grid size and wall density)
    the cell search, whose cost tracks visited cells, takes over.
    """
    size = len(grid)
    if size < 700:
        return cell_bidirectional(grid, width)
    cap = 4000000 // size
    if grid.count(35) * 10 < size * 3:
        cap *= 2
    start = grid.find(83)
    goal = grid.find(69)
    open_mask = int(grid.translate(TABLE), 2)
    front_f = 1 << (size - 1 - start)
    front_b = 1 << (size - 1 - goal)
    rest_f = open_mask ^ front_f
    rest_b = open_mask ^ front_b
    seen_f = front_f
    seen_b = front_b
    depth_f = depth_b = 0
    while front_f and front_b:
        if depth_f > cap:
            return cell_bidirectional(grid, width)
        depth_f += 1
        front_f = ((front_f << 1) | (front_f >> 1) |
                   (front_f << width) | (front_f >> width)) & rest_f
        rest_f ^= front_f
        seen_f |= front_f
        meet = front_f & seen_b
        if meet:
            return depth_f + depth_b - 1 if meet & ~front_b else depth_f + depth_b
        if not front_f:
            break
        depth_b += 1
        front_b = ((front_b << 1) | (front_b >> 1) |
                   (front_b << width) | (front_b >> width)) & rest_b
        rest_b ^= front_b
        seen_b |= front_b
        meet = front_b & seen_f
        if meet:
            return depth_f + depth_b - 1 if meet & ~front_f else depth_f + depth_b
    return -1


def main():
    in_dir = os.environ.get('MAKEFUN_INPUT_DIR', '/input')
    out_dir = os.environ.get('MAKEFUN_OUTPUT_DIR', '/output')
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), 'rb') as fh:
        tokens = fh.read().split()
    answers = []
    i = 1
    while i < len(tokens):
        rows = int(tokens[i])
        cols = int(tokens[i + 1])
        i += 2
        grid = b'#'.join(tokens[i:i + rows])
        i += rows
        answers.append(str(solve(grid, cols + 1)))
    out_name = name[:-2] + 'out' if name.endswith('.in') else name + '.out'
    with open(os.path.join(out_dir, out_name), 'w') as fh:
        fh.write('\n'.join(answers))


if __name__ == '__main__':
    main()
