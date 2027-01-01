import asyncio
import json
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch, Mock
from .runtime import Recorder, Periodic, Monitor
from .flight import Pilot, GUIDED, LAND
from .benchmark import measure


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_overrun_skips_no_replay(self):
        clock = SimpleNamespace(t=0.)
        async def advance(dt):
            clock.t += dt
        rate = Periodic(25, lambda: clock.t)
        with patch("jetson.runtime.asyncio.sleep",advance):
            await rate.wait()
            clock.t += .105
            await rate.wait()
            # The 80 ms slot runs late at 145 ms. Only the 120 ms slot is skipped.
            self.assertEqual(rate.skipped,1)
            self.assertAlmostEqual(rate.max_late,.065)
            await rate.wait()
            self.assertAlmostEqual(clock.t,.16)

    async def test_full_queue_does_not_wait(self):
        gate = threading.Event()
        class Blocked(Recorder):
            def write(self):
                gate.wait(2)
                super().write()
        with tempfile.TemporaryDirectory() as root:
            log = Blocked(root,capacity=1)
            try:
                log.emit("first")
                log.emit("overflow")
                self.assertEqual(log.dropped,1)
            finally:
                gate.set()
                log.close()
            rows = [json.loads(l) for l in log.path.read_text().splitlines()]
            self.assertEqual([r["event"] for r in rows],["first","closed"])
            self.assertEqual(rows[-1]["dropped"],1)

    async def test_concurrent_logging(self):
        with tempfile.TemporaryDirectory() as root:
            log = Recorder(root)
            try:
                await measure(log,.4)
            finally:
                log.close()
            self.assertIsNone(log.error)
            rows = [json.loads(l) for l in log.path.read_text().splitlines()]
            self.assertTrue(any(r["event"]=="telemetry" and "age_ms" in r for r in rows))
            self.assertEqual(rows[-1]["event"],"closed")

    async def test_pose_not_repeated(self):
        link = Mock(last_pose=-1.)
        def external(t,pose):
            link.last_pose=t
        link.external.side_effect = external
        io = Mock()
        io.read.return_value = 1.,(0,)*6
        monitor = Monitor(io,link,Mock(),SimpleNamespace(streaming=True))
        task = asyncio.create_task(monitor.poll())
        await asyncio.sleep(.1)
        task.cancel()
        await asyncio.gather(task,return_exceptions=True)
        self.assertGreater(link.tick.call_count,1)
        link.external.assert_called_once()

    async def test_cancel_attempts_land(self):
        fc = Mock()
        fc.status.side_effect = [(True,GUIDED),(False,LAND)]
        fc.get.return_value.landed_state = 1
        io = Mock()
        io.read.return_value = 1.,(0.,)*6
        p = Pilot(dict(entry=[7,0],guard_radius_m=.25,margin_m=.1),io,fc)
        started = asyncio.Event()
        async def ready():
            return
        async def launch():
            p.claimed = True
            started.set()
            await asyncio.sleep(30)
        p.preflight,p.launch = ready,launch
        task = asyncio.create_task(p.fly())
        await started.wait()
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        self.assertFalse(p.claimed)
        self.assertEqual(fc.cmd.call_args.args[-1],LAND)
