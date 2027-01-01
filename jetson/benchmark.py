"""Offline timing exercise. No MAVLink connection or aircraft commands."""
import asyncio
from collections import Counter
import json
import math
from types import SimpleNamespace
from time import monotonic
import numpy as np
from .inputs import classify
from .runtime import Periodic, Recorder, Monitor


async def measure(log, seconds=8):
    # Model different sensor arrival rates without opening any device.
    io = SimpleNamespace(counts=Counter(), samples={}, state={"phase":"BENCH"})
    link = SimpleNamespace(messages={}, tick=lambda: None, last_pose=-math.inf)
    def pose(stamp, value):
        link.last_pose = stamp
    link.external = pose
    io.read = lambda key, age: io.samples[key]
    pilot = SimpleNamespace(period=Periodic(25), streaming=True, publish=lambda:None)
    monitor = Monitor(io,link,log,pilot)
    async def sensor(key,hz,data):
        rate = Periodic(hz)
        while True:
            io.samples[key] = monotonic(),data
            io.counts[key] += 1
            await rate.wait()
    jobs = [sensor("pose",30,(0.,)*6),sensor("laser",10,None),sensor("floor",100,1.0),
            sensor("vision",10,([],2.0)),monitor.poll(),monitor.telemetry()]
    tasks = [asyncio.create_task(job) for job in jobs]
    stamps = []
    scan = np.linspace(-math.pi,math.pi,720), np.ones(720)*2
    start = monotonic()
    try:
        while monotonic()-start < seconds:
            stamps.append(monotonic())
            monitor.counts["control"] += 1
            for angle in (0,math.pi/2,math.pi,-math.pi/2):
                classify(scan,angle,.35)
            for i in range(10):
                log.emit("load", batch=i, values=list(range(50)))
            await pilot.period.wait()
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
    elapsed = monotonic()-start
    intervals = np.diff(stamps)*1000
    return dict(control_hz=round(len(stamps)/elapsed,2),
                poll_hz=round(monitor.counts["poll"]/elapsed,2),
                pose_sent_hz=round(monitor.counts["external"]/elapsed,2),
                control_interval_ms_p99=round(float(np.percentile(intervals,99)),2),
                control_interval_ms_max=round(float(max(intervals)),2),
                skipped_control=pilot.period.skipped,skipped_poll=monitor.period.skipped)


if __name__ == "__main__":
    log = Recorder("logs/bench")
    try:
        result = asyncio.run(measure(log))
    finally:
        log.close()
    rows = [json.loads(line) for line in log.path.read_text().splitlines()]
    print(json.dumps(dict(result,log_file=str(log.path),records=len(rows),
                          dropped=log.dropped,error=log.error),indent=2))
