# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline tests for tool_session + swap_routine save/load (mock bus, no hardware).
python -m unittest test_tool_session   (cwd toolchanger/swap, lerobot venv for numpy)"""
import os
import sys
import tempfile
import types
import unittest
from unittest import mock

import swap_routine as S
import tool_session as T


class Bus:
    def __init__(self):
        self.r = {"Torque_Limit": 500}

    def write(self, name, motor, value, normalize=True):
        self.r[name] = value

    def read(self, name, motor, normalize=True):
        return self.r.get(name, 0)


class ToolSession(unittest.TestCase):
    def test_session_cap(self):
        b = Bus()
        self.assertEqual(T.apply_session_limits(b), 45)              # no number given: 0.132 N.m
        self.assertEqual(b.r["Torque_Limit"], 45)
        self.assertEqual(T.apply_session_limits(b, T.grip_cap.CHANGER_MAX_NM), 85)      # 0.25 still allowed
        with self.assertRaises(ValueError):
            T.apply_session_limits(Bus(), 0.3)

    def test_teleop_cap(self):
        """tc_teleop's configure() on the mock bus, with stand-ins for lerobot and robust_teleop."""
        class Follower:
            def configure(self):
                self.bus.write("Torque_Limit", "gripper", 500)

            def send_action(self, action):
                return action
        mods = {n: types.ModuleType(n) for n in ("robust_teleop", "lerobot", "lerobot.robots", "lerobot.robots.so_follower",
                                                 "lerobot.robots.so_follower.so_follower")}
        mods["lerobot.robots.so_follower.so_follower"].SOFollower = Follower
        path = list(sys.path)
        self.addCleanup(lambda: sys.path.__setitem__(slice(None), path))
        self.addCleanup(sys.modules.pop, "tc_teleop", None)
        with mock.patch.dict(sys.modules, mods):
            import tc_teleop  # noqa: F401  (patches Follower.configure)
        rob, caps = Follower(), {}
        rob.bus = types.SimpleNamespace(motors=["gripper"], read=lambda n, m, normalize=True: caps[n, m],
                                        write=lambda n, m, v, normalize=True: caps.__setitem__((n, m), v))
        rob.config = types.SimpleNamespace(max_relative_target=8.0)
        rob.configure()
        self.assertEqual(caps["Torque_Limit", "gripper"], 45)

    def test_fingerprint_ignores_gripper(self):
        d = {"shoulder_lift": {"homing_offset": 1, "range_min": 2, "range_max": 3},
             "gripper": {"homing_offset": 9, "range_min": 9, "range_max": 9}}
        import json
        with tempfile.TemporaryDirectory() as t:
            p = os.path.join(t, "c.json")
            json.dump(d, open(p, "w"))
            a = T.calibration_fingerprint(p)
            d["gripper"]["range_max"] = 10
            json.dump(d, open(p, "w"))
            self.assertEqual(a, T.calibration_fingerprint(p))
            d["shoulder_lift"]["homing_offset"] = 5
            json.dump(d, open(p, "w"))
            self.assertNotEqual(a, T.calibration_fingerprint(p))

    def test_dock_load_guards(self):
        with tempfile.TemporaryDirectory() as t:
            p = os.path.join(t, "docks.json")
            S.save(p, {"a": S.DockTeach("a", [0, 0, 0, 0, 2.79])}, S.FrictionCal(), "abc")
            self.assertEqual(S.load(p, "abc")[0]["a"].q_seat[4], 2.79)
            for bad in ("xyz", None):
                with self.assertRaises(S.SwapError):
                    S.load(p, bad)
            S.save(p, {"a": S.DockTeach("a", [0, 0, 0, 0, 170.0])}, S.FrictionCal(), "abc")
            with self.assertRaises(S.SwapError):
                S.load(p, "abc")


if __name__ == "__main__":
    unittest.main()
