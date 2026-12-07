import heapq


def is_free(grid, width, height, x, y):
    if x < 0 or x >= width or y < 0 or y >= height:
        return False
    val = grid[y * width + x]
    return 0 <= val < 50


def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar_search(grid, width, height, start, goal):
    if not is_free(grid, width, height, start[0], start[1]):
        return None
    if not is_free(grid, width, height, goal[0], goal[1]):
        return None

    # 4 iranyu lepesek
    neighbors = [(1, 0), (-1, 0), (0, 1), (0, -1)]

    open_heap = []
    heapq.heappush(open_heap, (heuristic(start, goal), 0, start))

    came_from = {}
    g_score = {start: 0}
    closed = set()

    while open_heap:
        _, current_g, current = heapq.heappop(open_heap)

        if current in closed:
            continue
        if current == goal:
            # utvonal visszafejtese
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path

        closed.add(current)

        for dx, dy in neighbors:
            nx = current[0] + dx
            ny = current[1] + dy
            nxt = (nx, ny)

            if nxt in closed or not is_free(grid, width, height, nx, ny):
                continue

            tentative_g = current_g + 1
            if nxt not in g_score or tentative_g < g_score[nxt]:
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f_score = tentative_g + heuristic(nxt, goal)
                heapq.heappush(open_heap, (f_score, tentative_g, nxt))

    return None
