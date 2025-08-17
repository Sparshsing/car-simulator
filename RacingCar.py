import sys
import math
from collections import deque


# Global variables for simulation parameters and car state
N, K, maxTurns = 0, 0, 0
baseline, maxAcceleration, deltaStep = 0.0, 0.0, 0.0
carRow, carCol = 0, 0
carX, carY, carAngle, leftWheelSpeed, rightWheelSpeed = 0.0, 0.0, 0.0, 0.0, 0.0
elapsedTime = 0
turn = 0


class CommandResult:
    def __init__(self, acceleration: float, steps: int):
        self.acceleration = acceleration
        self.steps = steps


def read_input():
    r = sys.stdin.readline().strip()
    return r


def getPosition():
    global elapsedTime, carCol, carRow, carX, carY, carAngle, leftWheelSpeed, rightWheelSpeed
    try:
        elapsedTime = int(read_input())
        carCol, carRow = map(int, read_input().split())
        carX, carY, carAngle = map(float, read_input().split())
        leftWheelSpeed, rightWheelSpeed = map(float, read_input().split())
        return True
    except (IOError, ValueError):
        return False


def publishCommand(left: float, right: float):
    global turn
    turn += 1
    sys.stdout.write(f"{left:.20f} {right:.20f}\n")
    sys.stdout.flush()
    try:
        result = int(read_input())
        getPosition()
        return result
    except (IOError, ValueError):
        return -1


def rotateTo(angle: float) -> CommandResult:
    global carAngle, baseline, maxAcceleration, deltaStep
    target_delta = angle - carAngle
    if target_delta < -math.pi:
        target_delta += 2 * math.pi
    if target_delta > math.pi:
        target_delta -= 2 * math.pi

    rotation_time = math.sqrt(abs(target_delta) / (2 * maxAcceleration / baseline))
    rotation_steps = int(math.ceil(rotation_time / deltaStep))
    if rotation_steps == 0:
        rotation_accel = 0.0
    else:
        rotation_accel = baseline * target_delta / (deltaStep * rotation_steps) ** 2 / 2.0
    return CommandResult(rotation_accel, rotation_steps)


def moveDistance(distance: float) -> CommandResult:
    global maxAcceleration, deltaStep
    forward_time = math.sqrt(max(0.0, distance) / maxAcceleration) if distance > 0 else 0.0
    forward_steps = int(math.ceil(forward_time / deltaStep)) if forward_time > 0 else 0
    if forward_steps == 0:
        forward_accel = 0.0
    else:
        forward_accel = distance / (deltaStep * forward_steps) ** 2
    return CommandResult(forward_accel, forward_steps)


def bfs_path(start_rc, goal_rc, type_grid):
    sr, sc = start_rc
    gr, gc = goal_rc
    if (sr, sc) == (gr, gc):
        return [(sr, sc)]

    visited = [[False] * N for _ in range(N)]
    parent = [[None] * N for _ in range(N)]
    q = deque()
    q.append((sr, sc))
    visited[sr][sc] = True

    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if nr < 0 or nr >= N or nc < 0 or nc >= N:
                continue
            if visited[nr][nc]:
                continue
            if type_grid[nr][nc] == 1:
                continue
            visited[nr][nc] = True
            parent[nr][nc] = (r, c)
            if (nr, nc) == (gr, gc):
                # reconstruct path
                path = [(gr, gc)]
                cr, cc = r, c
                while (cr, cc) != (sr, sc):
                    path.append((cr, cc))
                    cr, cc = parent[cr][cc]
                path.append((sr, sc))
                path.reverse()
                return path
            q.append((nr, nc))

    # No path found; fallback to start only path
    return [(sr, sc)]


def manhattan_distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def choose_checkpoint_order(start_rc, checkpoints, type_grid):
    remaining = set(checkpoints)
    order = []
    current = start_rc
    # Greedy nearest (by BFS length; Manhattan as tie-breaker)
    while remaining:
        best = None
        best_len = None
        for cp in remaining:
            path = bfs_path(current, cp, type_grid)
            length = len(path)
            if best is None or length < best_len or (length == best_len and manhattan_distance(current, cp) < manhattan_distance(current, best)):
                best = cp
                best_len = length
        order.append(best)
        remaining.remove(best)
        current = best
    return order


def cell_center_xy(r, c, X, Y):
    cx = 0.5 * (X[c] + X[c + 1])
    cy = 0.5 * (Y[r] + Y[r + 1])
    return cx, cy


def build_route_points(route_cells, X, Y):
    pts = []
    if not route_cells:
        return pts
    # start at center of the first cell
    r0, c0 = route_cells[0]
    x0 = 0.5 * (X[c0] + X[c0 + 1])
    y0 = 0.5 * (Y[r0] + Y[r0 + 1])
    pts.append((x0, y0))
    for i in range(len(route_cells) - 1):
        r1, c1 = route_cells[i]
        r2, c2 = route_cells[i + 1]
        # center of next cell
        cx2 = 0.5 * (X[c2] + X[c2 + 1])
        cy2 = 0.5 * (Y[r2] + Y[r2 + 1])
        # center of the shared edge between (r1,c1) and (r2,c2)
        if r1 == r2 and c2 == c1 + 1:
            ex = X[c1 + 1]
            ey = 0.5 * (Y[r1] + Y[r1 + 1])
        elif r1 == r2 and c2 == c1 - 1:
            ex = X[c1]
            ey = 0.5 * (Y[r1] + Y[r1 + 1])
        elif c1 == c2 and r2 == r1 + 1:
            ex = 0.5 * (X[c1] + X[c1 + 1])
            ey = Y[r1 + 1]
        elif c1 == c2 and r2 == r1 - 1:
            ex = 0.5 * (X[c1] + X[c1 + 1])
            ey = Y[r1]
        else:
            ex, ey = cx2, cy2
        edge_mid = (ex, ey)
        if pts[-1] != edge_mid:
            pts.append(edge_mid)
        next_center = (cx2, cy2)
        if pts[-1] != next_center:
            pts.append(next_center)
    return pts


def polyline_segments(points):
    segs = []
    lens = []
    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        dx = x2 - x1
        dy = y2 - y1
        L = math.hypot(dx, dy)
        segs.append((x1, y1, x2, y2))
        lens.append(L)
    cum = [0.0]
    for L in lens:
        cum.append(cum[-1] + L)
    return segs, lens, cum


def project_point_to_segment(px, py, seg):
    x1, y1, x2, y2 = seg
    vx = x2 - x1
    vy = y2 - y1
    seg_len2 = vx * vx + vy * vy
    if seg_len2 <= 1e-12:
        return 0.0, x1, y1
    t = ((px - x1) * vx + (py - y1) * vy) / seg_len2
    t_clamped = max(0.0, min(1.0, t))
    qx = x1 + t_clamped * vx
    qy = y1 + t_clamped * vy
    return t_clamped, qx, qy


def point_at_s(segs, lens, cum, s):
    total = cum[-1]
    if s <= 0:
        x1, y1, _, _ = segs[0]
        return x1, y1, 0, 0.0
    if s >= total:
        _, _, x2, y2 = segs[-1]
        return x2, y2, len(segs) - 1, 1.0
    # binary search for segment index
    lo, hi = 0, len(segs) - 1
    while lo <= hi:
        mid = (lo + hi) // 2
        if cum[mid] <= s <= cum[mid + 1]:
            idx = mid
            break
        if s < cum[mid]:
            hi = mid - 1
        else:
            lo = mid + 1
    else:
        idx = max(0, min(len(segs) - 1, lo))
    s_local = s - cum[idx]
    t = 0.0 if lens[idx] <= 1e-12 else s_local / lens[idx]
    x1, y1, x2, y2 = segs[idx]
    x = x1 + (x2 - x1) * t
    y = y1 + (y2 - y1) * t
    return x, y, idx, t


def closest_progress_s(px, py, segs, lens, cum, guess_idx):
    n = len(segs)
    best_s = 0.0
    best_d2 = float('inf')
    best_idx = max(0, min(n - 1, guess_idx))
    for di in range(-3, 7):
        i = best_idx + di
        if i < 0 or i >= n:
            continue
        t, qx, qy = project_point_to_segment(px, py, segs[i])
        d2 = (qx - px) * (qx - px) + (qy - py) * (qy - py)
        if d2 < best_d2:
            best_d2 = d2
            best_s = cum[i] + t * (lens[i] if i < len(lens) else 0.0)
            best_idx = i
    return best_s, best_idx


def wrap_angle(a):
    if a < -math.pi:
        a += 2.0 * math.pi
    if a > math.pi:
        a -= 2.0 * math.pi
    return a


def main():
    global N, K, maxTurns, baseline, maxAcceleration, deltaStep, carRow, carCol, carAngle, turn

    # Read simulation parameters
    N = int(read_input())
    K = int(read_input())
    baseline = float(read_input())
    maxAcceleration = float(read_input())
    deltaStep = float(read_input())
    maxTurns = int(read_input())

    # Grid coordinates
    Y = [float(read_input()) for _ in range(N + 1)]
    X = [float(read_input()) for _ in range(N + 1)]

    # Types and checkpoints
    type_grid = []
    checkpoints = []
    start_cell = None
    for r in range(N):
        row = [int(read_input()) for _ in range(N)]
        type_grid.append(row)
        for c in range(N):
            if row[c] == 2:
                checkpoints.append((r, c))
            elif row[c] == 3:
                start_cell = (r, c)

    # Initial car state
    getPosition()

    # Use actual position as starting node
    start_rc = (carRow, carCol)

    # Choose order and plan full route of cells
    ordered_checkpoints = choose_checkpoint_order(start_rc, checkpoints, type_grid)
    route_cells = [start_rc]
    for cp in ordered_checkpoints:
        segment = bfs_path(route_cells[-1], cp, type_grid)
        route_cells.extend(segment[1:])

    # Build continuous path and helpers for pure pursuit
    route_points = build_route_points(route_cells, X, Y)
    segs, lens, cum = polyline_segments(route_points)
    total_length = cum[-1] if cum else 0.0

    # Tracking state
    progress_s = 0.0
    guess_idx = 0
    visited_count = 0

    # Tunable parameters
    base_cell_w = X[min(carCol + 1, N)] - X[carCol]
    base_cell_h = Y[min(carRow + 1, N)] - Y[carRow]
    base_cell = max(1e-3, 0.5 * (abs(base_cell_w) + abs(base_cell_h)))
    v_max_straight = 2.0
    v_max_turn = 0.9
    k_pp = 1.0

    while turn < maxTurns:
        if visited_count >= K:
            break

        # Reproject to path to get current progress
        if segs:
            s_closest, guess_idx = closest_progress_s(carX, carY, segs, lens, cum, guess_idx)
            progress_s = max(progress_s, s_closest)
        else:
            res = publishCommand(0.0, 0.0)
            if res == 1:
                visited_count += 1
            continue

        # Determine local cell scale for cautious lookahead
        cw = X[min(carCol + 1, N)] - X[carCol]
        ch = Y[min(carRow + 1, N)] - Y[carRow]
        cell_scale = max(1e-3, 0.5 * (abs(cw) + abs(ch)))

        # Detect if a turn is upcoming within the next cell length
        is_turn_ahead = False
        if len(route_cells) >= 3 and segs:
            _, seg_idx = closest_progress_s(carX, carY, segs, lens, cum, guess_idx)
            cell_idx = min(seg_idx + 1, len(route_cells) - 2)
            r0, c0 = route_cells[max(0, cell_idx - 1)]
            r1, c1 = route_cells[cell_idx]
            r2, c2 = route_cells[min(len(route_cells) - 1, cell_idx + 1)]
            is_turn_ahead = not ((r2 - r1 == r1 - r0) and (c2 - c1 == c1 - c0))

        # Choose lookahead and speed caps
        lookahead = (0.5 if is_turn_ahead else 1.0) * cell_scale
        v_cap = v_max_turn if is_turn_ahead else v_max_straight

        # Compute target point at lookahead
        s_target = min(total_length, progress_s + lookahead)
        tx, ty, _, _ = point_at_s(segs, lens, cum, s_target)

        # Pure pursuit curvature
        dx = tx - carX
        dy = ty - carY
        bearing = math.atan2(dy, dx)
        alpha = wrap_angle(bearing - carAngle)
        Ld = max(1e-3, lookahead)
        kappa = 2.0 * math.sin(alpha) / max(1e-3, Ld)

        # Current forward speed and target speed
        v_now = 0.5 * (leftWheelSpeed + rightWheelSpeed)
        v_target = min(v_cap, v_max_straight / (1.0 + abs(kappa) * 0.8))
        v_next_desired = v_target

        # Desired angular velocity
        omega_desired = v_next_desired * kappa * k_pp

        # Compute desired next wheel speeds
        Vl_next = v_next_desired + 0.5 * omega_desired * baseline
        Vr_next = v_next_desired - 0.5 * omega_desired * baseline

        # Map to accelerations and clamp
        Al = (Vl_next - leftWheelSpeed) / max(1e-9, deltaStep)
        Ar = (Vr_next - rightWheelSpeed) / max(1e-9, deltaStep)
        if Al > maxAcceleration:
            Al = maxAcceleration
        if Al < -maxAcceleration:
            Al = -maxAcceleration
        if Ar > maxAcceleration:
            Ar = maxAcceleration
        if Ar < -maxAcceleration:
            Ar = -maxAcceleration

        res = publishCommand(Al, Ar)
        if res == 1:
            visited_count += 1
        # If crash (-1), continue; visualizer respawns and we keep following the path

    # Terminate simulation
    sys.stdout.write("-1\n")
    sys.stdout.flush()


if __name__ == "__main__":
    main()