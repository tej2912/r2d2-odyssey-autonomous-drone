"""Soft real-time pacing and bounded, non-blocking flight recording."""
import asyncio
import json
import math
import queue
import threading
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path


class Periodic:
    """Absolute deadlines. After a stall skip expired slots instead of replaying work."""
    def __init__(self, hz, clock=time.monotonic):
        self.period = 1 / hz
        self.clock = clock
        self.deadline = None
        self.skipped = 0
        self.max_late = 0.

    async def wait(self):
        t = self.clock()
        if self.deadline is None:
            self.deadline = t + self.period
        await asyncio.sleep(max(0., self.deadline-t))
        t = self.clock()
        late = max(0., t-self.deadline)
        self.max_late = max(self.max_late, late)
        missed = math.floor(late/self.period)
        self.skipped += missed
        self.deadline += (missed+1)*self.period
        if self.deadline-t < self.period*.25:
            self.deadline += self.period
            self.skipped += 1


class Recorder:
    """One disk writer. Saturation drops records and never waits on disk in flight."""
    def __init__(self, directory="logs", capacity=2048):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        name = datetime.now(timezone.utc).strftime("airmouse-%Y%m%dT%H%M%S.%fZ.jsonl")
        self.path = directory / name
        self.out = self.path.open("x", encoding="utf8")
        self.pending = queue.Queue(maxsize=capacity)
        self.dropped = 0
        self.error = None
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self.write, name="flight-log", daemon=True)
        self.thread.start()

    def emit(self, event, **fields):
        record = dict(event=event, unix_ns=time.time_ns(), mono_ns=time.monotonic_ns(),
                      dropped=self.dropped, **fields)
        if self.error or self.closed.is_set():
            self.dropped += 1
            return
        try:
            self.pending.put_nowait(record)
        except queue.Full:
            self.dropped += 1

    def write(self):
        try:
            with self.out:
                flush_at = time.monotonic()+.2
                while not self.closed.is_set() or not self.pending.empty():
                    try:
                        row = self.pending.get(timeout=.05)
                    except queue.Empty:
                        row = None
                    if row:
                        self.out.write(json.dumps(row, allow_nan=False, separators=(",",":"))+"\n")
                    if time.monotonic() >= flush_at or (row and row["event"] in ("fault","phase")):
                        self.out.flush()
                        flush_at = time.monotonic()+.2
                self.out.write(json.dumps(dict(event="closed", dropped=self.dropped,
                                               unix_ns=time.time_ns(),mono_ns=time.monotonic_ns()))+"\n")
        except Exception as exc:
            self.error = repr(exc)

    def close(self):
        self.closed.set()
        self.thread.join(3)
        if self.thread.is_alive():
            self.error = "log drain timed out"


class Monitor:
    def __init__(self, io, link, log, pilot=None):
        self.io, self.link, self.log, self.pilot = io, link, log, pilot
        self.counts = Counter()
        self.rates = {}
        self.period = Periodic(50)
        self.sample = Periodic(10)
        self.last_poll = None
        self.failure = None
        link.on_text = lambda text: log.emit("pixhawk_text", text=text)

    async def poll(self):
        while True:
            try:
                self.link.tick()
                self.last_poll = time.monotonic()
                self.counts["poll"] += 1
                if self.pilot and self.pilot.streaming:
                    stamp, pose = self.io.read("pose", .22)
                    if stamp > self.link.last_pose:
                        self.link.external(stamp, pose)
                        self.counts["external"] += 1
            except Exception as exc:
                if self.failure is None:
                    self.log.emit("link_fault", reason=repr(exc))
                self.failure = exc
            else:
                self.failure = None
            await self.period.wait()

    async def telemetry(self):
        start = time.monotonic()
        previous = Counter()
        n = 0
        while True:
            t = time.monotonic()
            samples = self.io.samples.copy()
            ages = {k:round((t-v[0])*1000,1) for k,v in samples.items()}
            pilot = self.pilot
            if t-start >= 1:
                current = self.counts + self.io.counts.copy() + getattr(self.link,"counts",Counter())
                self.rates = {k:round((current[k]-previous[k])/(t-start),1)
                              for k in current.keys() | previous.keys()}
                previous, start = current, t
            timers = dict(poll=self.period, telemetry=self.sample)
            if pilot:
                timers["control"] = pilot.period
            timing = dict(hz=self.rates, age_ms=ages,
                          skipped={k:v.skipped for k,v in timers.items()},
                          max_late_ms={k:round(v.max_late*1000,2) for k,v in timers.items()},
                          log_dropped=self.log.dropped, log_error=self.log.error)
            if n % 2 == 0:
                if pilot:
                    pilot.publish()
                self.io.state = dict(self.io.state, **timing)
                self.io.updated = t
            n += 1
            h = self.link.messages.get("HEARTBEAT")
            b = self.link.messages.get("SYS_STATUS")
            ekf = self.link.messages.get("EKF_STATUS_REPORT")
            ned = self.link.messages.get("LOCAL_POSITION_NED")
            motion = ([getattr(ned[1],k) for k in ("x","y","z","vx","vy","vz")] if ned else None)
            if motion and not all(map(math.isfinite,motion)):
                motion = None
            self.log.emit("telemetry", phase=self.io.state["phase"], **timing,
                          ned=motion, link_fault=str(self.failure) if self.failure else None,
                          link_age_ms={k:round((t-val[0])*1000,1) for k,val in self.link.messages.items()
                                       if k in ("LOCAL_POSITION_NED","HEARTBEAT","ATTITUDE","SYS_STATUS","EKF_STATUS_REPORT")},
                          pose=samples.get("pose",(None,None))[1],
                          range_m=samples.get("floor",(None,None))[1],
                          forward_m=samples.get("vision",(None,(None,None)))[1][1],
                          mode=h[1].custom_mode if h else None,
                          armed=bool(h[1].base_mode & 128) if h else None,
                          battery=b[1].battery_remaining if b else None,
                          ekf_flags=ekf[1].flags if ekf else None,
                          position=self.io.state.get("position"))
            await self.sample.wait()
