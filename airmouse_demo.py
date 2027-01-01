"""AirMouse grid exploration demo. Run with Python 3.8+; no dependencies."""
import argparse
import json
from collections import deque


# Synthetic test fixture. Only the simulated sensors can see this map.
# Rows progress from south to north. E is the first indoor cell. S denotes a
# wall-mounted test marker visible from an adjacent cell in this toy sensor.
ARENA = (
    "##E####",
    "#....##",
    "#.##.S#",
    "#S##..#",
    "#.....#",
    "#######",
)
DIRECTIONS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
OPPOSITE = {"N": "S", "E": "W", "S": "N", "W": "E"}


def neighbour(cell, direction):
    dx, dy = DIRECTIONS[direction]
    return cell[0] + dx, cell[1] + dy


def tile(cell):
    x, y = cell
    if 0 <= y < len(ARENA) and 0 <= x < len(ARENA[y]):
        return ARENA[y][x]
    return "#"


def simulated_scan(cell):
    edges = {}
    tags = set()
    for heading in DIRECTIONS:
        adjacent = neighbour(cell, heading)
        value = tile(adjacent)
        edges[heading] = "wall" if value == "#" else "open"
        if tile(cell) == "E" and heading == "S":
            edges[heading] = "exit"
        if value == "S":
            tags.add(adjacent)
    return edges, tags


def route(start, observations, is_goal):
    """Shortest route on observed open edges; unknown cells are endpoints."""
    queue = deque([start])
    parent = {start: None}
    while queue:
        cell = queue.popleft()
        if is_goal(cell):
            path = []
            while cell != start:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        for heading, state in observations.get(cell, {}).items():
            adjacent = neighbour(cell, heading)
            if state == "open" and adjacent not in parent:
                parent[adjacent] = cell
                queue.append(adjacent)
    return None


def simulated_move(position, target):
    """Return the confirmed grid position after a simulated move."""
    if target in (neighbour(position, d) for d in DIRECTIONS) and tile(target) != "#":
        return target
    return position


def mission(entry, scan, step_budget, move=None, recall=lambda distance: None, replan=False):
    """Yield decisions before each grid move. Resume iteration to execute it.

    move(current, target) returns the confirmed cell. Omitting it preserves
    the original ideal grid model. Only completed moves consume the budget.
    With replan, a move that confirms the starting cell is a refused leg: scan
    again and choose another route. The scan must then report that edge as wall.
    """
    if type(step_budget) is not int or step_budget < 0:
        raise ValueError("step_budget must be a nonnegative integer")
    position = entry
    observations = {}
    survivors = set()
    moves = 0
    returning = False
    reason = None
    while True:
        try:
            edges, detections = scan(position)
            if set(edges) != set(DIRECTIONS) or any(
                value not in ("open", "exit", "wall") for value in edges.values()
            ):
                raise ValueError("invalid scan")
            edges = dict(edges)
            tags = set(detections)
            if any(not isinstance(tag, tuple) or len(tag) != 2 or
                   any(type(n) is not int for n in tag) for tag in tags):
                raise ValueError("invalid marker coordinates")
        except (OSError, TypeError, ValueError):
            yield {"phase": "ABORT", "cell": position, "moves": moves,
                   "scanned_cells": len(observations), "cell_edges": {},
                   "survivor_cells": sorted(survivors), "return_reason": "scan failed",
                   "target": None}
            return
        # Grid passages are bidirectional. Remove stale reverse edges too.
        for heading, state in edges.items():
            adjacent = neighbour(position, heading)
            if adjacent in observations:
                observations[adjacent][OPPOSITE[heading]] = state
        observations[position] = edges
        survivors.update(tags)
        home = route(position, observations, lambda cell: cell == entry)
        frontier = route(position, observations, lambda cell: cell not in observations)
        if not returning:
            request = recall(len(home)) if home is not None else None
            if request:
                returning, reason = True, request
            elif frontier is None:
                returning, reason = True, "reachable cells explored"
            elif home is None or moves + 1 + 1 + len(home) > step_budget:
                # Reserve one move back from the next cell plus the known way home.
                returning, reason = True, "return reserve"
        path = home if returning else frontier
        phase = "RETURN" if returning else "EXPLORE"
        if home is None or moves + len(home) > step_budget:
            phase, path = "ABORT", None
            reason = "no route home" if home is None else "insufficient return budget"
        elif returning and position == entry:
            phase = "AT_EXIT_THRESHOLD"
        update = {"phase": phase, "cell": position, "moves": moves,
                  "scanned_cells": len(observations), "cell_edges": edges.copy(),
                  "survivor_cells": sorted(survivors), "return_reason": reason,
                  "target": path[0] if path else None}
        yield update.copy()
        if not path:
            return
        try:
            confirmed = path[0] if move is None else move(position, path[0])
        except OSError:
            confirmed = None
        if replan and confirmed == position:
            continue
        if confirmed != path[0]:
            # cell remains the last confirmed position.
            yield dict(update, phase="ABORT", target=None,
                       return_reason="movement unconfirmed")
            return
        position = path[0]
        moves += 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=100)
    args = parser.parse_args()
    if args.steps < 0:
        parser.error("--steps must be nonnegative")
    for update in mission((2, 0), simulated_scan, args.steps, simulated_move):
        print(json.dumps(update))
        if update["phase"] == "ABORT":
            raise SystemExit(1)
