# SPDX-License-Identifier: GPL-3.0-or-later
"""Fast offline tests for real_io / jobs / gripcal on the kinematic fake bus (no serial port, no MuJoCo).
    cd toolchanger/swap;  python -m unittest test_real_io -v
The MuJoCo end-to-end fault tests are in test_real_io_twin.py."""
import contextlib
import io
import json
import math
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

import fakebus as FB
import gripcal
import jobs
import real_io as R
import run_swap
import swap_routine as SR
import tool_session
from real_io import J, sweep

STOP = R.HERE / "STOP_TEST_FAST"


def session(robot, job, ask=None, speed=1.0, on_tc=None, max_s=600.0):
    stop = R.StopFlag(STOP)
    try:
        STOP.unlink()
    except FileNotFoundError:
        pass
    return jobs.run_session(robot, job, R.RealConfig(speed=speed), ask=ask or (lambda p: ""), clock=robot.clock,
                            sleep=robot.sleep, stop=stop, on_tc=on_tc, max_runtime_s=max_s)


def writes(bus, reg, after=0.0):
    return [(t, v) for t, op, r, v in bus.ops if op == "write" and r == reg and t >= after]


class Pure(unittest.TestCase):
    def test_decode_load(self):
        self.assertEqual(R.decode_load(-20), -20)          # lerobot-decoded negative stays (camarm 10/04 bug)
        self.assertEqual(R.decode_load(20), 20)
        self.assertEqual(R.decode_load(0x400 | 20), -20)   # raw sign-magnitude
        self.assertEqual(R.decode_load(1000), 1000)

    def test_limiter_no_overshoot(self):
        L = R.Limiter([25.0], [100.0], 0.04)
        L.reset([0.0])
        xs = [float(L.step([10.0])[0]) for _ in range(200)]
        self.assertLessEqual(max(xs), 10.0 + 1e-9)
        self.assertAlmostEqual(xs[-1], 10.0)
        steps = np.diff([0.0] + xs)
        self.assertLessEqual(steps.max(), 25.0 * 0.04 + 1e-9)
        self.assertLessEqual(np.diff(steps).max(), 100.0 * 0.04 ** 2 + 1e-9)

    def test_blade_cal(self):
        wide = R.BladeCal(57, 4039)
        self.assertEqual(wide.problems_for_swap(), [])
        for d in (10.0, 150.0, 340.0):
            self.assertAlmostEqual(wide.deg(wide.pct(d)), d, places=6)
        stock = R.BladeCal(1270, 2667)
        self.assertTrue(any("stock" in p for p in stock.problems_for_swap()))

    def test_protection_verdict(self):
        rep = dict(Max_Torque_Limit=1000, Overload_Torque=80, Protection_Time=200, Protective_Torque=20)
        block, notes = R.protection_verdict(rep, 0.85, 3.6)
        self.assertEqual(block, [])
        self.assertTrue(notes)
        block, _ = R.protection_verdict(dict(rep, Max_Torque_Limit=500), 0.85, 1.8)
        self.assertTrue(block)

    def test_bridge_and_waypoints(self):
        qs = [0.0, 17.9, 48.5, -38.3, -4.1]                 # a 310 mm seat (twin) in lerobot degrees
        kin = R.FaceKinematics()
        self.assertLess(tool_session.check_kinematics_bridge(kin.face_offset_q, qs), 0.5)
        for name, w in jobs.routine_waypoints().items():
            q = kin.face_offset_q(qs, *w, qs)
            c = kin.dock_coords(qs, q)
            self.assertLess(math.hypot(c[0] - w[0], c[2] - w[1]), 0.5, name)
            self.assertLess(abs(c[1]), 0.5, name)

    def test_zone(self):
        self.assertTrue(R.in_zone((0, 3, 0)))
        self.assertTrue(R.in_zone((1.7, 0, 45)))
        self.assertFalse(R.in_zone((0, 35, 0)))             # A
        self.assertFalse(R.in_zone((-30, 0, 45)))           # E
        self.assertFalse(R.in_zone((-60, 45, 0)))           # F

    def test_missing_robust_teleop_stops_before_connecting(self):
        a, out = SimpleNamespace(no_server_check=False, server="", port="none", id="none"), io.StringIO()
        with mock.patch.object(run_swap, "server_busy", return_value=None) as busy, \
                mock.patch.object(run_swap.sweep, "connect_real", return_value="robot") as connect:
            with mock.patch.object(run_swap.importlib.util, "find_spec", return_value=None), contextlib.redirect_stdout(out):
                self.assertIsNone(run_swap.connect(a))
            self.assertEqual(out.getvalue(), "robust_teleop.py is missing, arm not touched\n")
            busy.assert_not_called()
            connect.assert_not_called()
            with mock.patch.object(run_swap.importlib.util, "find_spec", return_value=object()):
                self.assertEqual(run_swap.connect(a), "robot")

    def test_gripcal(self):
        stock = json.loads(json.dumps(FB.DEFAULT_CAL))
        stock["gripper"] = dict(FB.STOCK_GRIPPER)
        tc = gripcal.make_tc(stock, 2100)
        for j in J:
            self.assertEqual(tc[j], stock[j])
        g = tc["gripper"]
        self.assertEqual((g["range_min"], g["range_max"]), (gripcal.TC_MIN, gripcal.TC_MAX))
        self.assertEqual((2100 + stock["gripper"]["homing_offset"] - g["homing_offset"]) % 4096, gripcal.ENTRY_TICK)
        self.assertLessEqual(abs(g["homing_offset"]), 2047)
        self.assertEqual([p for p in gripcal.problems(tc, stock) if "fingerprint" not in p], [])

    def test_dock_file_guards(self):
        with tempfile.TemporaryDirectory() as t:
            p = os.path.join(t, "d.json")
            SR.save(p, {"a": SR.DockTeach("a", [0, 0, 0, 0, -4.0])}, SR.FrictionCal(), "fp1")
            with self.assertRaises(SR.SwapError):
                SR.load(p, "fp2")


class Sessions(unittest.TestCase):
    def test_twist_ok_parks_and_restores(self):
        rob = FB.kinematic_robot()
        out = {}
        code, tc = session(rob, jobs.job_twist([0.45, 0.85], 1, out))
        self.assertEqual(code, 0)
        self.assertEqual(len(out["twists"]), 4)
        self.assertEqual(rob.bus.regs["Torque_Limit"]["wrist_roll"], 1000)          # restored at the end
        self.assertEqual(rob.bus.regs["Torque_Limit"]["gripper"], 45)               # 0.132 N.m at the end
        self.assertFalse(any(rob.bus.torque_on(m) for m in FB.ALL))                 # released at home (rest)
        self.assertLess(max(abs(rob.arm.pos[j] - sweep.REST_EXPECTED[j]) for j in J[:4]), sweep.PARK_TOL_DEG)
        caps = [v for _, v in writes(rob.bus, "Torque_Limit") if "gripper" in v]
        self.assertEqual([v["gripper"] for v in caps], [45, 85, 45, 45])     # connect, ladder, after it, park

    def test_estop_outside_contact_holds(self):
        rob = FB.kinematic_robot()
        fired = {}

        def hook(arm):
            if "t" not in fired and rob.bus.regs["Torque_Limit"]["wrist_roll"] == 450:
                fired["t"] = arm.t
                fired["q"] = dict(arm.pos)
                STOP.write_text("stop")
        rob.arm.hooks.append(hook)
        code, tc = session(rob, jobs.job_twist([0.45], 1, {}))
        self.assertEqual(code, sweep.EXIT_NEEDS_ATTENTION)
        self.assertTrue(all(rob.bus.torque_on(m) for m in FB.ALL))                  # torque held
        self.assertEqual(writes(rob.bus, "P_Coefficient", fired["t"]) and
                         [v for _, v in writes(rob.bus, "P_Coefficient", fired["t"]) if 32 in v.values()], [])
        moved = max(abs(rob.arm.pos[j] - fired["q"][j]) for j in J[:4])
        self.assertLess(moved, 3.0)                                                 # no park motion
        self.assertEqual(rob.bus.regs["Torque_Limit"]["wrist_roll"], 250)
        self.assertFalse([o for o in rob.bus.ops if o[1] == "disconnect" and o[3]["disable_torque"]])

    def test_estop_then_operator_park(self):
        rob = FB.kinematic_robot()
        rob.arm.hooks.append(lambda arm: STOP.write_text("stop") if rob.bus.regs["Torque_Limit"]["wrist_roll"] == 450
                             and not STOP.exists() and arm.t < 1e9 and not getattr(arm, "_done", False)
                             and setattr(arm, "_done", True) is None else None)
        code, tc = session(rob, jobs.job_twist([0.45], 1, {}), ask=lambda p: "PARK" if "PARK" in p else "")
        self.assertNotEqual(code, sweep.EXIT_NEEDS_ATTENTION)
        self.assertLess(max(abs(rob.arm.pos[j] - sweep.REST_EXPECTED[j]) for j in J[:4]), sweep.PARK_TOL_DEG)
        self.assertFalse(any(rob.bus.torque_on(m) for m in FB.ALL))

    def test_ctrl_c_flag(self):
        rob = FB.kinematic_robot()
        holder = {}
        rob.arm.hooks.append(lambda arm: setattr(holder["tc"].stop, "sigint", True)
                             if "tc" in holder and rob.bus.regs["Torque_Limit"]["wrist_roll"] == 450 else None)
        code, tc = session(rob, jobs.job_twist([0.45], 1, {}), on_tc=lambda t: holder.setdefault("tc", t))
        self.assertEqual(code, sweep.EXIT_NEEDS_ATTENTION)
        self.assertIn("Ctrl-C", tc.fault_reason)

    def test_comms_dropout_holds(self):
        rob = FB.kinematic_robot()
        st = {}

        def hook(arm):
            if "t" not in st and rob.bus.regs["Torque_Limit"]["wrist_roll"] == 450:
                st["t"] = arm.t
                rob.bus.fail_when(lambda op, reg: True)
        rob.arm.hooks.append(hook)
        code, tc = session(rob, jobs.job_twist([0.45], 1, {}))
        self.assertEqual(code, sweep.EXIT_NEEDS_ATTENTION)                          # park fails -> hold
        self.assertTrue(all(rob.bus.torque_on(m) for m in FB.ALL))

    def test_gripper_reboot_detected(self):
        rob = FB.kinematic_robot()
        rob.arm.hooks.append(lambda arm: rob.bus.reboot("gripper") if 4.0 < arm.t < 4.01 else None)
        code, tc = session(rob, jobs.job_twist([0.45], 2, {}))
        self.assertNotEqual(code, 0)
        self.assertTrue(any("gripper cap lost" in e for e in tc.events))
        self.assertEqual(rob.bus.regs["Torque_Limit"]["gripper"], 45)               # re-capped

    def test_gripper_limit_around_a_swap(self):
        """0.132 N.m (raw 45) after connect and after every swap, 0.25 (85) inside it, for each way a swap can end."""
        def swap_that(ending):
            def fn(dock):
                sw = self.sw
                sw.io.set_gripper_torque(sw.cfg.gripper_torque)     # what Swapper.pick / drop do first
                self.during = self.reg()
                if ending == "stopped while engaged":
                    sw.io.tc.engaged = True
                if ending in ("ok", "not ok"):
                    return {"ok": ending == "ok"}
                raise SR.SwapError(ending)
            return fn

        for ending in ("ok", "not ok", "stopped in free air", "stopped while engaged"):
            with self.subTest(ending):
                rob = FB.kinematic_robot()
                self.reg = lambda: rob.bus.regs["Torque_Limit"]["gripper"]
                seen = {}

                def job(tc):
                    io = R.RealIO(tc)
                    seen["before connect limits"] = self.reg()
                    io.setup(False)
                    seen["connect"] = self.reg()
                    io.resync()
                    self.sw = R.RealSwapper(io, SR.Config(), SR.FrictionCal(), log=tc.note)
                    seen["swapper"] = self.reg()
                    seen["ok"] = self.sw.run(swap_that(ending), SR.DockTeach("d", [0] * 5))["ok"]
                    seen["after"], seen["expected"] = self.reg(), tc.grip_raw
                session(rob, job)
                self.assertEqual(seen, {"before connect limits": 500, "connect": 45, "swapper": 45, "ok": ending == "ok",
                                        "after": 45, "expected": 45})
                self.assertEqual(self.during, 85)
                self.assertEqual(self.reg(), 45)                    # after the park / hold

    def test_gripper_limit_around_the_twist_test(self):
        """0.25 N.m (85) on every tick of a twist, 0.132 (45) after it: finished, quit, error, STOP file, Ctrl-C."""
        for ending in ("done", "quit", "error", "stop file", "ctrl-c"):
            with self.subTest(ending):
                rob = FB.kinematic_robot()
                regs, holder, seen, asked = rob.bus.regs["Torque_Limit"], {}, set(), []

                def hook(arm):
                    if regs["wrist_roll"] != 450:                   # only while a 45 % twist runs
                        return
                    seen.add(regs["gripper"])
                    if ending == "error":
                        raise RuntimeError("injected")
                    if ending == "stop file":
                        STOP.write_text("stop")
                    if ending == "ctrl-c":
                        holder["tc"].stop.sigint = True

                def ask(p):
                    asked.append(p)
                    return "q" if ending == "quit" and len(asked) == 2 else ""
                rob.arm.hooks.append(hook)
                code, tc = session(rob, jobs.job_twist([0.45], 1, {}), ask=ask, on_tc=lambda t: holder.setdefault("tc", t))
                self.assertEqual(code == 0, ending in ("done", "quit"))
                self.assertEqual(seen, {85})
                self.assertEqual((regs["gripper"], tc.grip_raw), (45, 45))

    def test_failed_limit_write_after_a_good_swap_is_a_fault(self):
        rob = FB.kinematic_robot()
        caught = []

        def job(tc):
            io = R.RealIO(tc)
            io.setup(False)
            sw = R.RealSwapper(io, SR.Config(), SR.FrictionCal(), log=tc.note)

            def fn(dock):
                rob.bus.fail_when(lambda op, reg: reg == "Torque_Limit")
                return {"ok": True}
            try:
                sw.run(fn, SR.DockTeach("d", [0] * 5))
            except R.ContactFault as e:
                caught.append(str(e))
            rob.bus.fail_when(None)
        session(rob, job)
        self.assertEqual(len(caught), 1)

    def test_teach_limp_body_only(self):
        rob = FB.kinematic_robot()
        out = {}
        answers = iter(["LIMP", "", "", "", ""])
        code, tc = session(rob, jobs.job_teach("post1", 3, out), ask=lambda p: next(answers, ""))
        self.assertEqual(code, 0)
        self.assertEqual(len(out["samples"]), 3)
        tl = [v for _, v in writes(rob.bus, "Torque_Enable") if "gripper" in v and v["gripper"] == 0]
        body_off = [v for _, v in writes(rob.bus, "Torque_Enable") if "shoulder_lift" in v and v["shoulder_lift"] == 0]
        self.assertTrue(body_off)
        self.assertEqual(len(tl), 1)                       # the gripper only goes limp at the final disconnect
        self.assertFalse([1 for t, o in rob.sent])         # no Goal_Position stream while limp... (none at all here)

    def test_teach_cancel_no_limp(self):
        rob = FB.kinematic_robot()
        out = {}
        code, tc = session(rob, jobs.job_teach("post1", 3, out), ask=lambda p: "no")
        self.assertTrue(out.get("cancelled"))
        self.assertFalse([v for _, v in writes(rob.bus, "Torque_Enable") if v.get("shoulder_lift") == 0][:-1])

    def test_protection_block_refuses_before_motion(self):
        rob = FB.kinematic_robot()
        rob.bus.regs["Max_Torque_Limit"]["wrist_roll"] = 500
        code, tc = session(rob, jobs.job_twist([0.85], 1, {}))
        self.assertNotEqual(code, 0)
        self.assertEqual(rob.sent and max(abs(v["shoulder_lift.pos"] - sweep.REST_EXPECTED["shoulder_lift"])
                                          for _, v in rob.sent), 0.0 if rob.sent else [])

    def test_stock_gripper_refused_for_swap(self):
        rob = FB.kinematic_robot(gripper_cal=FB.STOCK_GRIPPER, start={"gripper": 180.0})
        qs = [0.0, 17.9, 48.5, -38.3, -4.1]
        code, tc = session(rob, jobs.job_swap([("drop", "d")], {"d": SR.DockTeach("d", qs)}, SR.FrictionCal(), True, {}))
        self.assertNotEqual(code, 0)
        self.assertFalse(rob.sent)                         # nothing moved

    def test_jump_guard(self):
        rob = FB.kinematic_robot()
        caught = {}

        def job(tc):
            io = R.RealIO(tc)
            io.setup(False)
            q = R.deg5(tc.robot.get_observation())
            io.resync()
            io.set_blade_ref(io.blade.deg(float(tc.robot.get_observation()["gripper.pos"])))
            io.write(q, 0.0)
            try:
                io.write(q + np.array([0, 20.0, 0, 0, 0]), 0.0)
            except SR.SwapError as e:
                caught["e"] = str(e)
        code, tc = session(rob, job)
        self.assertIn("jump", caught.get("e", ""))


if __name__ == "__main__":
    unittest.main()
