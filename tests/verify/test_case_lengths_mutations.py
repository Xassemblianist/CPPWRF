# SPDX-License-Identifier: GPL-3.0-or-later
"""The end times of the cases of nests without an input file (cases/94 ... 96) are their WRF runs' (refs/parent_input_lengths.tsv,
from the runs' namelist.input): a later end has no reference frame, an earlier one gives other alarms in the restart file of
that time and leaves frames out. And the ctests that run N3s hold the lock that keeps them from running side by side.
No model, no data."""
import importlib
import os
import re
import sys
import unittest
import unittest.mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
MODULES = ("94_parent_input", "95_parent_input2", "96_parent_input3")


def lengths():
    with open(os.path.join(HERE, "refs", "parent_input_lengths.tsv")) as f:
        rows = [ln.split() for ln in f if ln.strip() and not ln.startswith("#")]
    return {r[0]: (int(r[1]), int(r[2])) for r in rows}


def wrong_ends(cases, table):
    """The cases whose end (or run.run_time) is not the end of their WRF run, or not a history time of it."""
    from cases.common import WR
    bad = []
    for name, _, _, sets, refs, t, _ in cases:
        for ref in refs.values() if isinstance(refs, dict) else [refs]:
            run = os.path.relpath(os.path.dirname(ref), WR)
            if run not in table:
                bad.append(f"{name}: no row for {run}")
                continue
            end, interval = table[run]
            if t != end or t % interval:
                bad.append(f"{name}: ends at {t} s, {run} at {end} s (a frame every {interval} s)")
        own = [float(x.split("=", 1)[1]) for x in sets if x.startswith("run.run_time=")]
        if own and own[-1] != t:
            bad.append(f"{name}: run.run_time {own[-1]:g}, compared to {t} s")
    return sorted(set(bad))


def unlocked(text):
    """The ctests whose script runs N3s (run_N3s_r8) and that have neither RESOURCE_LOCK nest_memory nor RUN_SERIAL."""
    out, seen = [], 0
    for name, script in re.findall(r"add_test\(NAME (\w+) COMMAND python3 \$\{CMAKE_SOURCE_DIR\}/(tests/verify/\w+\.py)", text):
        with open(os.path.join(HERE, "..", "..", script)) as f:
            if "run_N3s_r8" not in f.read():
                continue
        seen += 1
        props = "".join(re.findall(rf"set_tests_properties\({name} PROPERTIES([^)]*)\)", text))
        if "RESOURCE_LOCK nest_memory" not in props and "RUN_SERIAL TRUE" not in props:
            out.append(name)
    return out, seen


class CaseLengths(unittest.TestCase):
    def test_ends_are_the_wrf_runs(self):
        table = lengths()
        for m in MODULES:
            with self.subTest(module=m):
                cases = importlib.import_module("cases." + m).CASES
                self.assertGreater(len(cases), 20)
                self.assertEqual(wrong_ends(cases, table), [])

    def test_a_wrong_end_is_found(self):
        table = lengths()
        cases = {c[0]: c for c in importlib.import_module("cases.96_parent_input3").CASES}
        for name, t in (("dropin_q3a_fp32_cpu", 180), ("dropin_qw3_fp32_cpu", 180), ("ideal_qsswo_fp64_cpu", 7200)):
            c = list(cases[name])
            c[5] = t
            self.assertTrue(wrong_ends([c], table), name)

    def test_a_drop_in_case_gets_its_environment(self):
        import tempfile
        import wrf_suite
        from test_exact_mutations import SCRATCH
        SCRATCH.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="case-lengths-", dir=SCRATCH) as d:
            src = os.path.join(d, "src")
            os.mkdir(src)
            open(os.path.join(src, "namelist.input"), "w").close()
            seen = {}

            def stub(cmd, env=None, **kw):
                seen.update(env)
                return wrf_suite.subprocess.CompletedProcess(cmd, 0, "", "")

            with unittest.mock.patch.object(wrf_suite.subprocess, "run", stub):
                wrf_suite.dropin_run("stub", f"dropin:{src}", ["suite.env=CPPWRF_X=1"], os.path.join(d, "out"))
            self.assertEqual(seen.get("CPPWRF_X"), "1")

    def test_nest_tests_do_not_run_side_by_side(self):
        with open(os.path.join(HERE, "..", "..", "CMakeLists.txt")) as f:
            text = f.read()
        out, seen = unlocked(text)
        self.assertEqual(out, [])
        self.assertGreaterEqual(seen, 5)
        for name in ("nest_guard", "parent_input_guard", "output_state", "nest_urban_feedback"):
            head = f"set_tests_properties({name} PROPERTIES"
            i = text.index(head)
            mutant = text[:i] + text[i:].replace(" RESOURCE_LOCK nest_memory", "", 1)
            self.assertEqual(unlocked(mutant)[0], [name])


if __name__ == "__main__":
    unittest.main()
