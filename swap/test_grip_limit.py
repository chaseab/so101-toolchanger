# SPDX-License-Identifier: GPL-3.0-or-later
"""Gripper motor limit in the raw-bus scripts (nudge_web.py, seat.py, jog.py) on jog.py's fake bus: no serial port, no motion.
    cd swap;  python -m unittest test_grip_limit -v
This proves which numbers are written and when, not that a real arm swaps with them."""
import contextlib
import importlib
import io
import json
import os
import runpy
import sys
import tempfile
import types
import unittest
from unittest import mock

import fakebus as FB

HERE = os.path.dirname(os.path.abspath(__file__))
MODS = ("jog", "tc_config", "where", "plan", "nudge", "nudge_web", "seat")


class GripLimit(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        cal = os.path.join(d.name, "cal.json")
        with open(cal, "w") as f:
            json.dump(FB.DEFAULT_CAL, f)
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        stubs = {"scservo_sdk": types.SimpleNamespace(PacketHandler=None, PortHandler=None),
                 "capguard": types.SimpleNamespace(require=lambda *a: None, release=lambda *a: None)}
        for p in (mock.patch.dict(os.environ, TC_FAKE_BUS="1", TC_CALIBRATION=cal), mock.patch.dict(sys.modules, stubs),
                  mock.patch.object(sys, "argv", ["test"])):
            p.start()
            self.addCleanup(p.stop)
        for m in MODS:                                      # fresh copies on the fake bus; patch.dict puts the old ones back
            sys.modules.pop(m, None)
        self.J = importlib.import_module("jog")
        self.assertTrue(self.J.FAKE)
        self.writes = []
        real = self.J.pk.write2ByteTxRx

        def write(port, i, addr, v):
            self.writes.append((i, addr, v))
            return real(port, i, addr, v)
        self.J.pk.write2ByteTxRx = self.J.pk.write1ByteTxRx = write

    def limit(self):
        return self.J.rd(6, 48, 2)

    def wrong_read_back(self):
        """The servo takes the write but reads back another value."""
        real = self.J.pk.read2ByteTxRx
        self.J.pk.read2ByteTxRx = lambda port, i, addr: (500, 0, 0) if (i, addr) == (6, 48) else real(port, i, addr)

    # -- jog
    def jog(self, *argv, wrong=False):
        """`python jog.py ...` (or an import, without arguments) with a stand-in for the serial library."""
        pk, writes = self.J._FakePK(), []

        class Packets:
            def write2ByteTxRx(self, port, i, addr, v):
                writes.append((i, addr, v))
                return pk.write2ByteTxRx(port, i, addr, v)
            write1ByteTxRx = write2ByteTxRx
            read1ByteTxRx = pk.read1ByteTxRx

            def read2ByteTxRx(self, port, i, addr):
                return (500, 0, 0) if wrong and (i, addr) == (6, 48) else pk.read2ByteTxRx(port, i, addr)
        sdk = types.SimpleNamespace(PacketHandler=lambda v: Packets(), PortHandler=lambda name: self.J._FakePort())
        log = self.J.LOG
        if not os.path.exists(log):
            self.addCleanup(lambda: os.path.exists(log) and os.remove(log))
        with mock.patch.dict(sys.modules, scservo_sdk=sdk), mock.patch.dict(os.environ, TC_FAKE_BUS="0"), \
                mock.patch.object(sys, "argv", ["jog.py", *argv]), contextlib.redirect_stdout(io.StringIO()):
            try:
                runpy.run_path(os.path.join(HERE, "jog.py"), run_name="__main__" if argv else "jog")
            except SystemExit as e:
                return writes, str(e)
        return writes, None

    def test_jog_with_grip_sets_the_limit_first(self):
        for argv in (("move", "grip", "2"), ("goto", "pan", "2060", "grip", "2060")):
            with self.subTest(argv):
                writes, err = self.jog(*argv)
                self.assertIsNone(err)
                self.assertEqual(writes[0], (6, 48, 45))
                self.assertEqual([w for w in writes if w[1] == 48], [(6, 48, 45)])
                self.assertTrue([w for w in writes if w[:2] == (6, 42)])            # and then it moves

    def test_jog_without_grip_leaves_the_limit(self):
        writes, err = self.jog("move", "pan", "2")
        self.assertIsNone(err)
        self.assertTrue([w for w in writes if w[:2] == (1, 42)])
        self.assertEqual([w for w in writes if w[0] == 6], [])

    def test_jog_stops_on_a_wrong_read_back(self):
        writes, err = self.jog("move", "pan", "2", "grip", "2", wrong=True)
        self.assertIn("nothing moved", err)
        self.assertEqual(writes, [(6, 48, 45)])

    def test_import_of_jog_writes_nothing(self):
        self.assertEqual(self.jog(), ([], None))

    # -- nudge_web
    def desk(self):
        W = importlib.import_module("nudge_web")
        with mock.patch.object(W.N, "Ctl", lambda: types.SimpleNamespace(meas=W.N.read5())), \
                mock.patch.object(W.N, "ev"), mock.patch.object(W.threading, "Thread"):
            return W.Desk()

    def test_nudge_web_sets_the_limit_first(self):
        self.desk()
        self.assertEqual(self.writes[0], (6, 48, 45))
        self.assertEqual([w for w in self.writes if w[0] == 6], [(6, 48, 45)])      # no goal, no torque switch
        self.assertEqual(self.limit(), 45)

    def test_nudge_web_stops_on_a_wrong_read_back(self):
        self.wrong_read_back()
        with self.assertRaises(SystemExit) as e:
            self.desk()
        self.assertIn("reads 500, wrote 45", str(e.exception))
        self.assertEqual(self.writes, [(6, 48, 45)])                                # nothing else was written

    def test_nudge_web_stops_when_the_motor_does_not_answer(self):
        self.J.pk.write2ByteTxRx = lambda *a: (-6, 0)
        with self.assertRaises(SystemExit) as e:
            self.desk()
        self.assertIn("limit not set", str(e.exception))

    # -- seat
    def seat(self, blade, *argv):
        """seat.main() with the arm's own motion stubbed; `blade` runs in place of the blade sweep."""
        with mock.patch.object(sys, "argv", ["seat.py", *argv]):
            S = importlib.import_module("seat")
        self.addCleanup(lambda: os.path.exists(S.LOG.name) and os.remove(S.LOG.name))
        self.addCleanup(S.LOG.close)
        st = types.SimpleNamespace(go=lambda *a: None, close=lambda: None, sgrid=[0.0, 14.0])
        out = io.StringIO()
        with mock.patch.multiple(S, Streamer=lambda: st, advance_to_contact=lambda *a, **k: (5.0, 5.0),
                                 hold_at=lambda *a: 8.0, blade_search=blade), \
                mock.patch.object(S.J, "start_trace"), contextlib.redirect_stdout(out), self.assertRaises(SystemExit) as e:
            S.main()
        return e.exception.code, out.getvalue()

    def test_seat_limit_for_every_ending(self):
        def ends(exc):
            def blade(*a):
                self.during = self.limit()
                if exc:
                    raise exc
                return True, 2048, 8.0
            return blade
        for exc, code in ((None, 0), (RuntimeError("watchdog"), 1), (KeyboardInterrupt(), 1), (IOError("bus"), 1),
                          (ValueError("bug"), 1)):
            with self.subTest(repr(exc)):
                sys.modules.pop("seat", None)
                self.assertEqual(self.seat(ends(exc), "--no-lock")[0], code)
                self.assertEqual(self.during, 85)
                self.assertEqual(self.limit(), 45)

    def test_jog_functions_do_not_lower_the_limit_of_seat(self):
        def blade(*a):
            with mock.patch.object(self.J, "LOG", os.devnull):
                self.J.move({"grip": 2060})
            self.J.hold()
            self.during = self.limit()
            return False, 0, 0.0
        self.seat(blade)
        self.assertEqual(self.during, 85)
        self.assertEqual(self.limit(), 45)

    def test_seat_contact_only_never_raises_the_limit(self):
        self.seat(None, "--contact-only")
        self.assertEqual([w for w in self.writes if w[:2] == (6, 48)], [(6, 48, 45)])

    def test_seat_wrong_read_back_never_turns_the_blade(self):
        self.wrong_read_back()
        blade = mock.Mock()
        code, out = self.seat(blade)
        blade.assert_not_called()
        self.assertEqual(code, 1)
        self.assertIn("NOT back at 0.132", out)

    def test_seat_restores_the_limit_when_the_hold_fails(self):
        with mock.patch.object(self.J, "hold", side_effect=IOError("bus")):
            self.seat(lambda *a: (False, 0, 0.0))
        self.assertEqual(self.limit(), 45)


if __name__ == "__main__":
    unittest.main()
