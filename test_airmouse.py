import io
import unittest
from unittest.mock import patch
from airmouse import run, GridSim, PAD, ENTRY
from airmouse_demo import mission, simulated_scan
from sensors import oak_cell, lidar_edges, benewake_metres


def quiet(*args):
    pass


class MissionTests(unittest.TestCase):
    def test_complete(self):
        events = []
        result = run(GridSim(), lambda state, grid: events.append(state))
        self.assertEqual(result["phase"], "COMPLETE")
        self.assertEqual(result["cell"], PAD)
        self.assertEqual(result["scanned_cells"], 16)
        self.assertEqual(result["survivor_cells"], [(1, 3), (5, 2)])
        self.assertEqual([s["phase"] for s in events[-4:]],
                         ["AT_EXIT_THRESHOLD", "EXIT", "LAND", "COMPLETE"])

    def test_reserve(self):
        for limit in range(41):
            final = list(mission(ENTRY, simulated_scan, limit))[-1]
            self.assertEqual(final["cell"], ENTRY)
            self.assertLessEqual(final["moves"], limit)

    def test_lost_position(self):
        final = list(mission(ENTRY, simulated_scan, 10, lambda p, q: None))[-1]
        self.assertEqual((final["phase"], final["moves"]), ("ABORT", 0))

    def test_invalid_scan(self):
        self.assertEqual(next(mission(ENTRY, lambda c: ({}, []), 10))["phase"], "ABORT")

    def test_blocked_return(self):
        def blocked(cell):
            edges, tags = simulated_scan(cell)
            if cell != ENTRY:
                edges["S"] = "wall"
            return edges, tags
        self.assertEqual(list(mission(ENTRY, blocked, 12))[-1]["return_reason"], "no route home")

    def test_critical(self):
        for key, value in (("battery", 9), ("link", False), ("abort", True),
                           ("cell", (15, 1)), ("seconds", 1800)):
            sim = GridSim()
            setattr(sim, key, value)
            self.assertEqual(run(sim, quiet)["phase"], "ABORT")
            self.assertTrue(sim.landed)

    def test_recall(self):
        for key, value in (("recall", True), ("battery", 20), ("seconds", 1750)):
            sim = GridSim()
            def emit(state, grid):
                if state["moves"] == 2:
                    setattr(sim, key, value)
            result = run(sim, emit)
            self.assertEqual(result["phase"], "COMPLETE")
            self.assertLess(result["scanned_cells"], 16)

    def test_six_tags(self):
        tags = {(x, 1) for x in range(6)}
        sim = GridSim()
        sim.scan = lambda c: (simulated_scan(c)[0], tags)
        self.assertEqual(run(sim, quiet)["survivor_cells"], sorted(tags))

    def test_geometry(self):
        self.assertEqual(oak_cell(0, 0, 2000, (1.5, 2.5), 90), (3, 2))
        ranges = [3.] * 360
        ranges[90] = .5
        self.assertEqual(lidar_edges(ranges, .25, .1),
                         dict(N="open", E="wall", S="open", W="open"))
        ranges[7] = float("nan")
        with self.assertRaises(ValueError):
            lidar_edges(ranges, .25, .1)

    def test_range(self):
        data = bytes([89, 89, 120, 0, 200, 0, 0, 0])
        self.assertEqual(benewake_metres(data + bytes([sum(data) % 256])), 1.2)
        with self.assertRaises(ValueError):
            benewake_metres(data + b"X")

    def test_mavlink(self):
        from pixhawk import M, send_target, target_ned
        buf = io.BytesIO()
        send_target(M.MAVLink(buf), 1, target_ned((0, 0, 0), ENTRY))
        msg = M.MAVLink(None).parse_char(buf.getvalue())
        self.assertEqual(msg.get_type(), "SET_POSITION_TARGET_LOCAL_NED")
        self.assertEqual((msg.x, msg.y, msg.type_mask, msg.coordinate_frame), (1, 0, 3576, 1))
        self.assertAlmostEqual(msg.z, -1.2)

    def test_reject_hardware(self):
        from pixhawk import SITL, M
        with patch("pixhawk.mavutil.mavlink_connection") as connect:
            conn = connect.return_value
            conn.wait_heartbeat.return_value = M.MAVLink_heartbeat_message(2, 3, 0, 0, 3, 3)
            with self.assertRaises(RuntimeError):
                SITL()
            conn.mav.command_long_send.assert_not_called()

    def test_scripted_autopilot(self):
        from pixhawk import M, SITL
        from collections import deque
        packets = deque()
        def packet(kind, **values):
            from types import SimpleNamespace
            return SimpleNamespace(get_type=lambda: kind, get_srcComponent=lambda: 1,
                                   get_srcSystem=lambda: 1, **values)
        def heartbeat(mode=0, armed=False):
            return packet("HEARTBEAT", type=2, autopilot=3, custom_mode=mode,
                          base_mode=128 if armed else 0)
        def pose(x, y, z):
            return packet("LOCAL_POSITION_NED", x=x, y=y, z=z, vx=0, vy=0, vz=0)
        packets.extend([packet("PARAM_VALUE", param_id="SIM_SPEEDUP", param_value=1),
                        packet("SYS_STATUS", battery_remaining=99), pose(0,0,0),
                        heartbeat(), heartbeat(4), heartbeat(4, True), pose(0,0,-1.2)])
        def command(sys, comp, cmd, *args):
            if cmd == M.MAV_CMD_NAV_LAND:
                packets.append(heartbeat(9))
        def target(t, sys, comp, frame, mask, x, y, z, *args):
            packets.append(pose(x, y, z))
        with patch("pixhawk.mavutil.mavlink_connection") as connect:
            conn = connect.return_value
            conn.wait_heartbeat.return_value = heartbeat()
            conn.mode_mapping.return_value = {"GUIDED": 4}
            conn.recv_match.side_effect = lambda **kwargs: packets.popleft()
            conn.mav.command_long_send.side_effect = command
            conn.mav.set_position_target_local_ned_send.side_effect = target
            result = run(SITL(), quiet)
            self.assertEqual(result["phase"], "COMPLETE", result)
            self.assertEqual(conn.mav.set_position_target_local_ned_send.call_count, 22)
