"""Small tests of the freeze scheduler and its reports. No robot is built or measured."""
import contextlib
import io
import json
import os
import signal
import subprocess
import sys
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch, Mock

import freeze as F


class Freeze(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.work = self.root / "work"
        self.tree = self.work / "tree"
        self.out = self.tree / "mk3/out"
        self.note = self.work / "state.json"
        self.log = self.work / "log"
        self.margins = self.work / "margins"
        for d in (self.out, self.log, self.margins, self.tree / "mk3/cad", self.root / "mk3/handoff"):
            d.mkdir(parents=True)
        self.tilt = self.tree / "mk3/cad/tilt.json"
        self.tilt.write_text("{}")
        self.notes = self.root / "mk3/handoff/freeze.md"
        self.shell = "pinched cylinder: 1.8000e-05, reference 1.8248e-05, error -1.4 %"
        self.notes.write_text(f"## Accepted lines\n| shell model | {self.shell} | test fixture |\n")
        self.state = dict(commit="123abcd", inputs=F.inputs(self.tree), steps={}, start=1, before={})
        self.note.write_text(json.dumps(self.state))
        self.ran = []
        self.failure = None

    def worker(self, command, stdout, env, **kw):
        """Stand in for the expensive subprocesses only. Use their actual names and log formats."""
        tool = command[4:]
        self.ran.append(tool[0])
        self.assertEqual(kw.get("start_new_session"), os.name == "posix")
        self.assertNotIn("GYRA_KEEP", env)
        self.assertNotIn("PYTHONOPTIMIZE", env)
        if tool[0] == self.failure:
            print("failed", file=stdout)
            return Mock(poll=lambda: 1, returncode=1)
        if tool[0] == "build":
            (self.work / "build.pkl").write_bytes(b"build")
        elif tool[0] == "sequence.py":
            (self.work / "proof.pkl").write_bytes(b"proof")
        elif tool[0] == "wheel_fe.py":
            print(self.shell, file=stdout)
        elif tool[0] == "wiring.py":
            (self.out / "wiring.csv").write_text("wires")
        rows = [["LC5", "part", "stress", 1.5, 1.5]]
        if tool[0] == "fea.py":
            rows = {"piece": 1.5}
            print(f"{tool[1]}  piece  max  40.1 MPa at [1, 2, 3]  SF 2.00 ok", file=stdout)
        elif tool[0] == "calc_plate.py":
            print("LC5    with trunnion, 1e+07 N mm/rad  30.1 MPa at [0]  SF  1.61 (needs 1.5)", file=stdout)
        elif tool[0] in ("calc_drop.py", "calc_landing.py"):
            print("level landing\n   deck   210 MPa    SF 1.25 (needs 1.15)", file=stdout)
        (self.margins / ("_".join(tool) + ".json")).write_text(json.dumps(rows))
        print("done", file=stdout)
        return Mock(poll=lambda: 0, returncode=0)

    def invoke(self, *args):
        self.ran.clear()
        with (patch.object(F, "ROOT", str(self.root)),
              patch.object(F.sys, "argv", ["freeze.py", "--work", str(self.work), *args]),
              patch.dict(F.os.environ, GYRA_KEEP="stale", PYTHONOPTIMIZE="1"),
              patch.object(F.subprocess, "Popen", self.worker), patch.object(F.time, "sleep"),
              patch.object(F.signal, "signal"), patch.object(F.atexit, "register"),
              contextlib.redirect_stdout(io.StringIO())):
            code = F.main()
        self.report = json.loads((self.out / "freeze.json").read_text())
        self.assertTrue((self.out / "freeze.md").read_text().endswith(self.report["verdict"] + "\n"))
        return code

    def test_frame_consumers_wait_for_the_shared_assembly(self):
        for consumer in ("calc body", "tilted drop", "fea body",
                         "printed rim", "room in the wheels", "plate under load"):
            with self.subTest(consumer=consumer):
                todo = [("build", ["build"], (), 30, None), *F.STEPS]
                _, selected = F.plan(todo, {}, str(self.work), [consumer])
                self.assertEqual([s[0] for s in selected], ["build", consumer])
                self.assertIn("build", selected[-1][2])

    def test_slow_host_changes_only_time_allowance(self):
        for args in (["--time-factor"], ["--time-factor", "2"] * 2,
                     *(["--time-factor", x] for x in ("inf", "nan", "-1", ".99", "1e308", "oops"))):
            with self.assertRaisesRegex(SystemExit, "time-factor"):
                self.invoke(*args)
        self.assertTrue(self.invoke("--only", "calc arm", "--time-factor", "2.5"))
        self.assertEqual(self.ran, ["build", "calc_plate.py", "calc_arm.py"])
        record = self.report["steps"]["plate under load"]
        self.assertEqual(record["timeout_minutes"], 750.)
        self.assertEqual(record["result"], "passed")
        self.assertEqual(self.invoke(), 0)
        self.assertNotIn("calc_plate.py", self.ran)

    def test_timeout_keeps_a_failed_ledger_and_skips_dependants(self):
        class Pending:
            pid = 1234567
            returncode = None
            def poll(self):
                return self.returncode
            def wait(self):
                self.returncode = -9
            def kill(self):
                self.returncode = -9
        first = self.worker
        def lag(command, *args, **kw):
            if command[-1] == "calc_plate.py":
                print("load calculation", file=kw["stdout"])
                return Pending()
            return first(command, *args, **kw)
        with (patch.object(self, "worker", lag), patch.object(F.os, "killpg", create=True) as stop,
              patch.object(F.time, "monotonic", side_effect=[0, 1, 2, 36003, 36004])):
            self.assertTrue(self.invoke("--only", "calc arm", "--time-factor", "2"))
        if os.name == "posix":
            stop.assert_called_once_with(1234567, signal.SIGKILL)
        record = self.report["steps"]["plate under load"]
        self.assertEqual(record["result"], "failed")
        self.assertIn("stopped after 600 min", record["say"])
        self.assertNotIn("evidence", record)
        self.assertEqual(self.report["steps"]["calc arm"]["result"], "not run")

    @unittest.skipUnless(os.name == "posix", "private process groups require POSIX")
    def test_stop_reaches_the_solver_grandchild(self):
        # The pipe remains open as long as *either* process is alive.
        code = ("import os, signal; pid = os.fork(); "
                "pid or print(os.getpgrp(), flush=True); signal.pause()")
        with subprocess.Popen([sys.executable, "-c", code], start_new_session=True,
                              stdout=subprocess.PIPE, text=True) as worker:
            group = worker.pid
            try:
                self.assertEqual(int(worker.stdout.readline()), group)
                self.assertNotEqual(group, os.getpgrp())
                F.stop_worker(worker)
                self.assertEqual(worker.returncode, -signal.SIGKILL)
                worker.communicate(timeout=5)
                F.stop_worker(worker)
            finally:
                if worker.poll() is None:
                    with contextlib.suppress(ProcessLookupError):
                        os.killpg(group, signal.SIGKILL)

    def test_only_and_resume(self):
        self.assertTrue(self.invoke("--only", "modules in a landing", "--copy"))
        self.assertEqual(self.ran, ["build", "calc_landing.py", "calc_modules.py"])
        self.assertFalse((self.root / "mk3/out").exists())
        self.assertTrue(self.invoke("--only", "calc arm"))
        self.assertEqual(self.ran, ["calc_plate.py", "calc_arm.py"])
        self.assertEqual(self.invoke(), 0)
        self.assertNotIn("build", self.ran)
        self.assertTrue({"printed rim", "landing in time", "modules in a landing", "calc belt"} <= {r[3] for r in self.report["margins"]})
        first = self.report
        self.assertEqual(first["inputs"], {"mk3/cad/tilt.json": F.checksum(self.tilt)})
        self.assertEqual(self.invoke("--table", "--copy"), 0)
        self.assertFalse(self.ran)
        self.assertEqual(self.report, first)
        self.assertEqual(first["files"], {"mk3/out/wiring.csv": F.checksum(self.out / "wiring.csv")[:16]})
        self.assertEqual((self.root / "mk3/out/wiring.csv").read_text(), "wires")

    def test_failed_repeat_invalidates_dependants(self):
        self.assertEqual(self.invoke(), 0)
        self.failure = "calc_landing.py"
        self.assertTrue(self.invoke("--only", "landing in time"))
        self.assertTrue(self.invoke("--table"))
        self.assertEqual(self.report["steps"]["modules in a landing"]["result"], "not run")
        self.assertEqual(self.report["steps"]["calc belt"]["result"], "not run")
        self.failure = None
        self.assertEqual(self.invoke(), 0)
        self.assertEqual(self.ran, ["calc_landing.py", "calc_modules.py", "calc_belt.py"])

    def test_belt_requires_both_landing_and_evidence(self):
        self.assertTrue(self.invoke("--only", "calc belt"))
        self.assertEqual(self.ran, ["build", "calc_landing.py", "calc_belt.py"])
        self.assertEqual(self.invoke(), 0)
        (self.margins / "calc_belt.py_--case_all.json").unlink()
        self.assertTrue(self.invoke("--table", "--copy"))
        self.assertFalse((self.root / "mk3/out").exists())
        self.assertEqual(self.invoke(), 0)
        self.assertEqual(self.ran, ["calc_belt.py"])

    def test_failed_prerequisite_stops_chain(self):
        self.failure = "build"
        self.assertTrue(self.invoke("--only", "calc arm"))
        self.assertEqual(self.ran, ["build"])
        self.assertEqual(self.report["steps"]["calc arm"]["result"], "not run")

    def test_rewritten_input_blocks_resume_and_copy(self):
        self.assertEqual(self.invoke(), 0)
        self.tilt.write_text('{"new": 1}')
        self.assertTrue(self.invoke("--table", "--copy"))
        self.assertIn("tilt.json", self.report["verdict"])
        self.assertFalse((self.root / "mk3/out").exists())
        with self.assertRaisesRegex(SystemExit, "inputs"):
            self.invoke()
        self.assertEqual(self.tilt.read_text(), '{"new": 1}')

    def test_rehearsal_never_freezes(self):
        self.state["commit"] += " + changes"
        self.note.write_text(json.dumps(self.state))
        self.assertTrue(self.invoke("--copy"))
        self.assertIn("not a commit", self.report["verdict"])
        self.assertFalse((self.root / "mk3/out").exists())

    def test_missing_or_changed_evidence(self):
        self.assertEqual(self.invoke(), 0)
        (self.log / "plate_under_load.log").unlink()
        (self.margins / "calc_ring.py.json").write_text("[]")
        self.assertTrue(self.invoke("--table", "--copy"))
        self.assertFalse((self.root / "mk3/out").exists())
        self.assertEqual(self.invoke(), 0)
        self.assertCountEqual(self.ran, ["calc_plate.py", "calc_arm.py", "calc_ring.py"])
        (self.out / "wiring.csv").write_text("changed")
        self.assertTrue(self.invoke("--table", "--copy"))
        self.assertFalse((self.root / "mk3/out").exists())
        with self.assertRaisesRegex(SystemExit, "wiring.csv"):
            self.invoke("--only", "calc arm", "--copy")

    def test_missing_margin_and_review_line(self):
        self.notes.write_text("")
        self.assertTrue(self.invoke())
        self.assertEqual(self.report["wanting"], [["shell model", self.shell, ""]])
        self.notes.write_text(f"## Accepted lines\n| shell model | {self.shell} | reviewed |\n")
        self.assertEqual(self.invoke("--table"), 0)
        # Reproduce a changed log format with a successful exit.
        with patch.object(self, "shell", "error"):
            self.assertTrue(self.invoke("--only", "shell model"))
        self.assertEqual(self.report["steps"]["shell model"]["result"], "failed")
        self.assertEqual(self.invoke(), 0)
        (self.log / "tilted_drop.log").write_text("unknown format")
        state = json.loads(self.note.read_text())
        step = next(s for s in F.STEPS if s[0] == "tilted drop")
        state["steps"]["tilted drop"]["evidence"] = F.evidence(self.work, step)
        self.note.write_text(json.dumps(state))
        self.assertTrue(self.invoke("--table", "--copy"))
        self.assertEqual(self.report["missing"], ["tilted drop"])

    def test_decimal_zero_is_not_a_zero_count(self):
        log = self.log / "calc.log"
        log.write_text("0 violations\n0 LOW\nSF 1.0 LOW\nPASS with 1 violation\n")
        self.assertEqual(F.wanting({"calc": log}), [("calc", "SF 1.0 LOW", ""), ("calc", "PASS with 1 violation", "")])

    def test_build_uses_the_strength_calculation_mass(self):
        cad = Mock(MODULES=(), build=Mock(return_value=([], [], [])))
        with (patch.dict(F.sys.modules, assemble=cad, iface=Mock(M_ROBOT=35.7), cadquery=Mock()),
              patch.object(F.sys, "path", F.sys.path.copy()), contextlib.redirect_stdout(io.StringIO())):
            for mass in (35.7001, 0, float("nan")):
                cad.masses.return_value = None, None, dict(mass=mass)
                with self.assertRaisesRegex(SystemExit, "CAD mass"):
                    F.run(["build"], self.work)
                self.assertFalse((self.work / "build.pkl").exists())
            cad.masses.return_value = None, None, dict(mass=35.7, com_mm=[0, 0, -20])
            F.run(["build"], self.work)
            self.assertTrue((self.work / "build.pkl").is_file())


if __name__ == "__main__":
    unittest.main()
