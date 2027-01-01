"""AirMouse PS2. Offline grid simulator and ArduCopter SITL mission."""
import argparse
import json
from pathlib import Path
from airmouse_demo import mission, simulated_scan, neighbour

ENTRY = (2, 0)
PAD = (2, -1)
LIMIT = 1800


def inside(cell):
    return all(0 <= n < 15 for n in cell)


def display(state, grid):
    print(json.dumps(state), flush=True)
    # Each row is one metre. Show known passages and wall segments.
    for y in reversed(range(15)):
        top, mid, bottom = "", "", ""
        for x in range(15):
            cell = (x, y)
            edges = grid.get(cell, {})
            symbol = "S" if cell in state["survivor_cells"] else "." if edges else " "
            if cell == state["cell"]:
                symbol = "@"
            top += "+---" if edges.get("N") == "wall" else "+   "
            mid += ("|" if edges.get("W") == "wall" else " ") + " " + symbol
            mid += "|" if edges.get("E") == "wall" else " "
            bottom += "+---" if edges.get("S") == "wall" else "+   "
        if mid.strip():
            print("   " + top, f"{y:2} " + mid, "   " + bottom, sep="\n")
    print("   " + "".join(f"{x:3} " for x in range(15)), flush=True)


class GridSim:
    def __init__(self):
        self.cell = PAD
        self.seconds = 0
        self.battery = 100
        self.link = True
        self.abort = False
        self.recall = False
        self.landed = True

    def takeoff(self):
        self.landed = False
        self.seconds += 5

    def goto(self, target):
        self.seconds += 5
        self.cell = target
        return target

    def land(self):
        self.seconds += 5
        self.landed = True

    def scan(self, cell):
        return simulated_scan(cell)


def run(vehicle, emit=display, steps=450):
    grid = {}
    state = dict(cell=PAD, phase="READY", survivor_cells=[], moves=0,
                 scanned_cells=0, target=None, return_reason=None)

    def report(**changes):
        state.update(changes)
        state.update(elapsed_s=round(vehicle.seconds, 2), battery=vehicle.battery)
        emit(state.copy(), grid)

    def check():
        if vehicle.abort or not vehicle.link or vehicle.seconds >= LIMIT or vehicle.battery <= 10:
            raise RuntimeError("abort, lost telemetry, deadline or critical battery")
        if vehicle.cell != PAD and not inside(vehicle.cell):
            raise RuntimeError("geofence breach")

    def recall(distance=0):
        if vehicle.recall or vehicle.battery <= 25:
            return "recall or low battery"
        # Conservative simulated allowance per leg, including the doorway.
        if vehicle.seconds + 15 * (distance + 4) >= LIMIT:
            return "time reserve"

    def move(current, target):
        check()
        if current != vehicle.cell or not inside(target):
            raise RuntimeError("unexpected position or target")
        if not any(neighbour(current, h) == target and edge == "open"
                   for h, edge in grid[current].items()):
            raise RuntimeError("unobserved passage")
        return vehicle.goto(target)

    try:
        check()
        if recall() or vehicle.cell != PAD:
            raise RuntimeError("launch rejected")
        report(phase="TAKEOFF")
        vehicle.takeoff()
        check()
        report(phase="ENTER", target=ENTRY)
        if vehicle.goto(ENTRY) != ENTRY:
            raise RuntimeError("entry failed")
        for update in mission(ENTRY, vehicle.scan, steps, move, recall):
            check()
            if update["cell_edges"]:
                grid[update["cell"]] = update["cell_edges"]
            report(**update)
            if update["phase"] == "ABORT":
                raise RuntimeError(update["return_reason"])
        if vehicle.cell != ENTRY or grid[ENTRY].get("S") != "exit":
            raise RuntimeError("exit not confirmed")
        check()
        report(phase="EXIT", target=PAD)
        if vehicle.goto(PAD) != PAD:
            raise RuntimeError("exit failed")
        check()
        report(phase="LAND", cell=PAD, target=None, cell_edges={})
        vehicle.land()
        if not vehicle.landed:
            raise RuntimeError("landing unconfirmed")
        report(phase="COMPLETE")
    except (Exception, KeyboardInterrupt) as error:
        reason = str(error) or "operator abort"
        if not vehicle.landed:
            try:
                vehicle.land()
            except Exception as failure:
                reason += f" / landing unconfirmed {failure}"
        report(phase="ABORT", target=None, cell=vehicle.cell, return_reason=reason)
    return state


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sitl", action="store_true")
    parser.add_argument("--steps", type=int, default=450)
    args = parser.parse_args()
    if args.steps < 0:
        parser.error("negative step budget")
    drone = GridSim()
    if args.sitl:
        from pixhawk import SITL
        drone = SITL()
    with Path("mission.jsonl").open("a", encoding="utf8") as log:
        def record(event, grid):
            print(json.dumps(event), file=log, flush=True)
            display(event, grid)
        result = run(drone, record, args.steps)
    raise SystemExit(0 if result["phase"] == "COMPLETE" else 1)
