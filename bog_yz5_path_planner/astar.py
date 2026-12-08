import heapq
import math


def is_free(grid, width, height, x, y):
    if x < 0 or x >= width or y < 0 or y >= height:
        return False
    val = grid[y * width + x]
    return 0 <= val < 50


def has_adjacent_wall(grid, width, height, x, y):
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        if not is_free(grid, width, height, x + dx, y + dy):
            return True
    return False


def heuristic(a, b, allow_diagonal=True):
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    if allow_diagonal:
        return math.hypot(dx, dy)
    return dx + dy


def astar_search(
    grid, width, height, start, goal, allow_diagonal=True, return_explored=False, safety_weight=0.0
):
    if not is_free(grid, width, height, start[0], start[1]):
        return (None, []) if return_explored else None
    if not is_free(grid, width, height, goal[0], goal[1]):
        return (None, []) if return_explored else None

    neighbors = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
    ]
    if allow_diagonal:
        diag_cost = math.sqrt(2.0)
        neighbors.extend([
            (1, 1, diag_cost),
            (1, -1, diag_cost),
            (-1, 1, diag_cost),
            (-1, -1, diag_cost),
        ])

    open_heap = []
    heapq.heappush(open_heap, (heuristic(start, goal, allow_diagonal), 0.0, start))

    came_from = {}
    g_score = {start: 0.0}
    closed = set()
    explored = []

    while open_heap:
        _, current_g, current = heapq.heappop(open_heap)

        if current in closed:
            continue

        closed.add(current)
        explored.append(current)

        if current == goal:
            # utvonal visszafejtese
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return (path, explored) if return_explored else path

        for dx, dy, step_cost in neighbors:
            nx = current[0] + dx
            ny = current[1] + dy
            nxt = (nx, ny)

            if nxt in closed or not is_free(grid, width, height, nx, ny):
                continue

            # sarokvagas elkerulese atlos lepesnel
            if dx != 0 and dy != 0:
                if not is_free(grid, width, height, current[0] + dx, current[1]):
                    continue
                if not is_free(grid, width, height, current[0], current[1] + dy):
                    continue

            extra_cost = 0.0
            if safety_weight > 0.0 and nxt != goal and has_adjacent_wall(grid, width, height, nx, ny):
                # fal melletti cellak enyhe buntetese
                extra_cost = safety_weight

            tentative_g = current_g + step_cost + extra_cost
            if nxt not in g_score or tentative_g < g_score[nxt]:
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f_score = tentative_g + heuristic(nxt, goal, allow_diagonal)
                heapq.heappush(open_heap, (f_score, tentative_g, nxt))

    return (None, explored) if return_explored else None
