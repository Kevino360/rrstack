"""PRM path planning without ROS: sample free points, connect neighbours, Dijkstra."""
import heapq
import math
import random


def distance(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def line_is_free(p1, p2, is_free, step):
    """Check points every `step` metres along the straight line from p1 to p2."""
    steps = max(1, int(distance(p1, p2) / step))
    for i in range(steps + 1):
        t = i / steps
        if not is_free((p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))):
            return False
    return True


def plan(start, goal, is_free, bounds, num_samples=500, radius=1.0, step=0.05, rng=random):
    """Return a list of (x, y) from start to goal, or [] if no path was found.

    is_free(p) -> bool decides whether a point is drivable.
    bounds = (xmin, xmax, ymin, ymax) is the area to sample in.
    """
    if not is_free(start) or not is_free(goal):
        return []

    xmin, xmax, ymin, ymax = bounds
    nodes = [start, goal]          # index 0 = start, index 1 = goal
    tries = 0
    while len(nodes) < num_samples + 2 and tries < num_samples * 50:
        tries += 1
        p = (rng.uniform(xmin, xmax), rng.uniform(ymin, ymax))
        if is_free(p):
            nodes.append(p)

    graph = {i: [] for i in range(len(nodes))}
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            d = distance(nodes[i], nodes[j])
            if d <= radius and line_is_free(nodes[i], nodes[j], is_free, step):
                graph[i].append((j, d))
                graph[j].append((i, d))

    # Dijkstra from start (0) to goal (1)
    cost = {0: 0.0}
    parent = {0: None}
    queue = [(0.0, 0)]
    while queue:
        c, current = heapq.heappop(queue)
        if current == 1:
            break
        if c > cost[current]:
            continue
        for neighbor, d in graph[current]:
            if neighbor not in cost or c + d < cost[neighbor]:
                cost[neighbor] = c + d
                parent[neighbor] = current
                heapq.heappush(queue, (c + d, neighbor))

    if 1 not in parent:
        return []
    path = []
    node = 1
    while node is not None:
        path.append(nodes[node])
        node = parent[node]
    return path[::-1]
