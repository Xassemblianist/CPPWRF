# SPDX-License-Identifier: GPL-3.0-or-later
"""tools/varmax.py: the tie side of WRF's MAX / MIN of two variables and of a variable and a constant, read from
gfortran's final RTL (operand 2 of smax / smin, maxsd's source operand), checked against what the compiled code returns
(tests/tools/varmax_probe: NaN operands, which maxsd / minsd treat as a tie), and the C++ comparisons with their
mutants."""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import varmax  # noqa: E402

PROBE = os.path.join(ROOT, "tests", "tools", "varmax_probe")
WRF_FLAGS = ["-O2", "-ftree-vectorize", "-funroll-loops"]  # configure.wrf FCOPTIM (gfortran)


def work_dir():
    base = os.environ.get("CPPWRF_TEST_DIR") or tempfile.gettempdir()
    d = tempfile.mkdtemp(prefix="varmax_", dir=base)
    return d


class Probe(unittest.TestCase):
    """The oracle's tie side against the probe program's, real*4 and real*8 (-fdefault-real-8), WRF's flags."""

    def run_kind(self, kind):
        if not shutil.which("gfortran"):
            self.skipTest("no gfortran")
        d = work_dir()
        try:
            prom = ["-fdefault-real-8"] if kind == 8 else []
            lib = os.path.join(PROBE, "probe_lib.F90")
            subprocess.run(["gfortran", "-c"] + WRF_FLAGS + prom + [lib, "-o", "probe_lib.o", "-J", d,
                            "-fdump-tree-optimized-lineno", "-fdump-rtl-final", "-dumpdir", d + "/"],
                           cwd=d, check=True)
            subprocess.run(["gfortran", "-cpp", f"-DRK={kind}", "-O0"] + prom + ["-I", d,
                            os.path.join(PROBE, "probe_main.F90"), "probe_lib.o", "-o", "probe"], cwd=d, check=True)
            got = dict(l.split() for l in subprocess.run(["./probe"], cwd=d, check=True, capture_output=True,
                                                         text=True).stdout.split("\n") if l.strip())
            fs = os.listdir(d)
            opt = [f for f in fs if f.endswith("optimized")][0]
            fin = [f for f in fs if f.endswith("final")][0]
            recs = varmax.oracle_file(lib, os.path.join(d, opt), os.path.join(d, fin))
            seen = set()
            for r in recs:
                w = varmax.winner(r)
                self.assertIsNotNone(w, r)
                self.assertEqual(w + 1, int(got[r["func"]]), (kind, r))
                seen.add(r["func"])
            self.assertEqual(seen, set(got), "a probe call without an oracle record")
            # the GIMPLE operand order is not the tie side: expr_late's MAX_EXPR is <cxch, ustar / simm>, its maxsd
            # returns cxch (the register allocator puts the quotient in the destination)
            g = {r["func"]: varmax.winner(r) for r in varmax.oracle_file(lib, os.path.join(d, opt))}
            self.assertNotEqual(g["expr_late"], int(got["expr_late"]) - 1)
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_real4(self):
        self.run_kind(4)

    def test_real8(self):
        self.run_kind(8)


class VecProbe(unittest.TestCase):
    """The oracle against the probe program element by element (vector body and scalar epilogue), real*4 and real*8:
    the packed maxps / maxpd / minps / minpd of vectorised loops (UNSPEC_IEEE_MAX / MIN), an operand computed by the
    statement before, an automatic array, PARAMETERs folded to a constant. A decided call returns its winner in every
    element; a call whose elements differ is undecided; every uniform probe is decided."""

    def run_kind(self, kind):
        if not shutil.which("gfortran"):
            self.skipTest("no gfortran")
        d = work_dir()
        try:
            prom = ["-fdefault-real-8"] if kind == 8 else []
            lib = os.path.join(PROBE, "probe_vec_lib.F90")
            subprocess.run(["gfortran", "-c"] + WRF_FLAGS + prom + [lib, "-o", "probe_lib.o", "-J", d,
                            "-fdump-tree-optimized-lineno", "-fdump-rtl-final", "-dumpdir", d + "/"],
                           cwd=d, check=True)
            subprocess.run(["gfortran", "-cpp", f"-DRK={kind}", "-O0"] + prom + ["-I", d,
                            os.path.join(PROBE, "probe_vec_main.F90"), "probe_lib.o", "-o", "probe"], cwd=d,
                           check=True)
            got = dict(l.split() for l in subprocess.run(["./probe"], cwd=d, check=True, capture_output=True,
                                                         text=True).stdout.split("\n") if l.strip())
            fs = os.listdir(d)
            opt = [f for f in fs if f.endswith("optimized")][0]
            fin = [f for f in fs if f.endswith("final")][0]
            recs = varmax.oracle_file(lib, os.path.join(d, opt), os.path.join(d, fin), frozenset({"pmx", "pmn"}))
            seen = set()
            for r in recs:
                w = varmax.winner(r)
                g = got[r["func"]]
                # the probe prints the NaN argument returned (1, 2) or 0 for the constant (vparam's argument 2)
                g = g.replace("0", "2") if r["func"] == "vparam" else g
                if len(set(g)) == 1:
                    self.assertIsNotNone(w, (kind, r, g))
                    self.assertEqual(str(w + 1), g[0], (kind, r, g))
                else:
                    self.assertIsNone(w, (kind, r, g))
                seen.add(r["func"])
            self.assertEqual(seen, set(got), "a probe call without an oracle record")
            self.assertTrue(any(r.get("vector") for r in recs), "no packed min / max read")
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_real4(self):
        self.run_kind(4)

    def test_real8(self):
        self.run_kind(8)


class ConstProbe(unittest.TestCase):
    """The constant-operand oracle's tie side against the probe program's (a NaN variable: the constant or the NaN
    comes back), real*4 and real*8, WRF's flags; the probe has calls of both outcomes."""

    def run_kind(self, kind):
        if not shutil.which("gfortran"):
            self.skipTest("no gfortran")
        d = work_dir()
        try:
            prom = ["-fdefault-real-8"] if kind == 8 else []
            lib = os.path.join(PROBE, "probe_const_lib.F90")
            subprocess.run(["gfortran", "-c"] + WRF_FLAGS + prom + [lib, "-o", "probe_lib.o", "-J", d,
                            "-fdump-tree-optimized-lineno", "-fdump-rtl-final", "-dumpdir", d + "/"],
                           cwd=d, check=True)
            subprocess.run(["gfortran", "-cpp", f"-DRK={kind}", "-O0"] + prom + ["-I", d,
                            os.path.join(PROBE, "probe_const_main.F90"), "probe_lib.o", "-o", "probe"], cwd=d,
                           check=True)
            got = dict(l.split() for l in subprocess.run(["./probe"], cwd=d, check=True, capture_output=True,
                                                         text=True).stdout.split("\n") if l.strip())
            fs = os.listdir(d)
            opt = [f for f in fs if f.endswith("optimized")][0]
            fin = [f for f in fs if f.endswith("final")][0]
            recs = varmax.const_file(lib, os.path.join(d, opt), os.path.join(d, fin), {"epsq"})
            seen = {}
            for r in recs:
                self.assertIsNotNone(r["cw"], r)
                self.assertTrue(r["args"], r)
                seen[r["func"]] = r["cw"]
            self.assertEqual(seen, got, kind)
            self.assertEqual(set(got.values()), {"C", "V"})  # both outcomes exercised
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_real4(self):
        self.run_kind(4)

    def test_real8(self):
        self.run_kind(8)


def crec(cw, args=("qa", "0."), cidx=1, kind="max", file="phys/module_mp_x.F", line=10, cval=0.0):
    vset = [1 - cidx]
    return {"file": file, "line": line, "kind": kind, "func": "f", "stmt": f"r = {kind}({', '.join(args)})",
            "args": list(args), "ids": [[] if i == cidx else [args[i]] for i in range(2)], "cidx": [cidx],
            "vset": vset, "ws": [cw] if cw else ["C", "V"], "cw": cw, "cval": [cval], "mixed": cw is None,
            "winner": None, "nodes": [], "const": True}


class ConstCompare(unittest.TestCase):
    """The C++ side of the constant-operand check: each helper's tie side for a literal, against the oracle, the split
    of r8 and r4 into c_m*_r4first, and --fix."""

    def setUp(self):
        self.root = work_dir()
        os.makedirs(os.path.join(self.root, "phys", "mp_x"))
        varmax.SOURCES["phys/mp_x"] = ["module_mp_x"]

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)

    def verdicts(self, code, recs, flavor="r8"):
        p = os.path.join(self.root, "phys", "mp_x", "x.hpp")
        open(p, "w").write(code)
        return [x["verdict"] for x in varmax.const_compare(self.root, recs, flavor=flavor)]

    def test_helpers(self):
        for cw, code, want in [("C", "r = c_max(qa, Real(0.));", "ok"), ("C", "r = c_max(Real(0.), qa);", "swap"),
                               ("V", "r = c_max(qa, Real(0.));", "swap"), ("V", "r = c_max(Real(0.), qa);", "ok"),
                               ("C", "r = std::max(0.0, qa);", "ok"), ("V", "r = std::max(0.0, qa);", "swap"),
                               ("V", "r = CPPWRF_STD_MAX(qa, 0.0);", "ok"), ("V", "r = fmax_(qa, Real(0.));", "ok"),
                               ("C", "r = fmax_x86(0.0, qa);", "ok"), ("V", "r = fmax_x86(qa, 0.0);", "swap"),
                               ("C", "r = c_max(qa, Real(1.5));", "nomatch"),  # another constant
                               ("C", "r = c_min(qa, Real(0.));", "nomatch"),  # a MIN does not port a MAX
                               ("V", "r = c_max(qa, Real(0.));  // varmax: keep (test)", "keep")]:
            self.assertEqual(self.verdicts(code, [crec(cw)]), [want], (cw, code))
        self.assertEqual(self.verdicts("r = c_max(qa, Real(0.));", [crec(None)]), ["mixed"])
        self.assertEqual(self.verdicts("r = c_max(qa, Real(0.));", [crec("C"), crec("V", line=20)]), ["ambiguous"])
        # `varmax: F90 <line>` picks one of identical candidates (one C++ path porting two Fortran statements)
        for pin, want in (("10", "ok"), ("20", "swap"), ("30", "nomatch")):  # 30: no call there
            self.assertEqual(self.verdicts(f"r = c_max(qa, Real(0.));  // varmax: F90 {pin}",
                                           [crec("C"), crec("V", line=20)]), [want], pin)
        # c_m*_r4first: the second operand in FP64 (r8), the first in FP32 (r4)
        self.assertEqual(self.verdicts("r = c_max_r4first(qa, Real(0.));", [crec("C")], "r8"), ["ok"])
        self.assertEqual(self.verdicts("r = c_max_r4first(qa, Real(0.));", [crec("V")], "r4"), ["ok"])
        self.assertEqual(self.verdicts("r = c_max_r4first(qa, Real(0.));", [crec("C")], "r4"), ["swap"])

    def test_fix(self):
        p = os.path.join(self.root, "phys", "mp_x", "x.hpp")
        src = "r = c_max(Real(0.), qa) + std::min(qb, Real(2.)) + c_max(qc, Real(0.));\n"
        open(p, "w").write(src)
        r8 = [crec("C", line=1), crec("C", ("qb", "2."), kind="min", line=2, cval=2.0), crec("C", ("qc", "0."), line=3)]
        r4 = [crec("C", line=1), crec("C", ("qb", "2."), kind="min", line=2, cval=2.0), crec("V", ("qc", "0."), line=3)]
        d = work_dir()
        try:
            files = []
            for fl, recs in (("r8", r8), ("r4", r4)):
                f = os.path.join(d, f"varmaxc_{fl}.json")
                json.dump({"sites": recs}, open(f, "w"))
                files.append(f)
            n = varmax.const_fix(self.root, [x for x in varmax.const_results(self.root, files).values()
                                             if any(v[0] == "swap" for v in x["verdicts"].values())])
            self.assertEqual(n, 3)
            self.assertEqual(open(p).read(), "r = c_max(qa, Real(0.)) + std::min(Real(2.), qb) + "
                                             "c_max_r4first(qc, Real(0.));\n")
            res = varmax.const_results(self.root, files)
            self.assertEqual({v[0] for x in res.values() for v in x["verdicts"].values()}, {"ok"})
        finally:
            shutil.rmtree(d, ignore_errors=True)


def oracle(winner, args=("qa", "qb"), kind="max", file="phys/module_mp_x.F", line=10, ids=None):
    ids = ids or [[x] for x in args]
    return {"file": file, "line": line, "kind": kind, "func": "f", "stmt": f"r = {kind}({', '.join(args)})",
            "args": list(args), "ids": ids, "nodes": [[winner]], "winner": winner, "mixed": False}


class Compare(unittest.TestCase):
    """The C++ side: the helper's tie side and the operand order against the oracle, and --fix."""

    def setUp(self):
        self.root = work_dir()
        os.makedirs(os.path.join(self.root, "phys", "mp_x"))
        varmax.SOURCES["phys/mp_x"] = ["module_mp_x"]

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)

    def verdicts(self, code, recs):
        p = os.path.join(self.root, "phys", "mp_x", "x.hpp")
        open(p, "w").write(code)
        return [x["verdict"] for x in varmax.compare(self.root, recs)]

    def test_helpers(self):
        # WRF returns qb on a tie (operand 2 of its maxsd is qb)
        recs = [oracle(1)]
        for code, want in [("r = c_max(qa, qb);", "ok"), ("r = c_max(qb, qa);", "swap"),
                           ("r = CPPWRF_STD_MAX(qb, qa);", "ok"), ("r = CPPWRF_STD_MAX(qa, qb);", "swap"),
                           ("r = std::max(qb, qa);", "ok"), ("r = std::max(qa, qb);", "swap"),
                           ("r = fmax_x86(qa, qb);", "ok"), ("r = fmax_x86(qb, qa);", "swap"),
                           ("r = c_min(qa, qb);", "nomatch"),  # a MIN does not port a MAX
                           ("r = c_max(qb, qa);  // varmax: keep (test)", "keep")]:
            self.assertEqual(self.verdicts(code, recs), [want], code)
        # WRF returns qa: every verdict turns over (the mutant of each accepted form is caught)
        recs = [oracle(0)]
        for code, want in [("r = c_max(qa, qb);", "swap"), ("r = c_max(qb, qa);", "ok"),
                           ("r = CPPWRF_STD_MAX(qa, qb);", "ok"), ("r = std::max(qb, qa);", "swap")]:
            self.assertEqual(self.verdicts(code, recs), [want], code)

    def test_mixed_unknown_ambiguous(self):
        r = oracle(1); r["mixed"] = True; r["winner"] = None
        self.assertEqual(self.verdicts("r = c_max(qa, qb);", [r]), ["mixed"])
        r = oracle(None); r["no_node"] = True; r["nodes"] = []
        self.assertEqual(self.verdicts("r = c_max(qa, qb);", [r]), ["unknown"])
        self.assertEqual(self.verdicts("r = c_max(qa, qb);", [oracle(1), oracle(0, line=20)]), ["ambiguous"])

    def test_fix(self):
        p = os.path.join(self.root, "phys", "mp_x", "x.hpp")
        open(p, "w").write("r = c_max(qb, c_min(qc, qd)) + std::max(qa, qb);\n")
        recs = [oracle(0, args=("qb", "min(qc, qd)"), ids=[["qb"], ["qc", "qd"]], line=1),
                oracle(1, args=("qa", "qb"), line=2)]
        n = 1
        while n:
            n = varmax.fix(self.root, recs, None)
        self.assertEqual(open(p).read(), "r = c_max(c_min(qc, qd), qb) + std::max(qb, qa);\n")
        self.assertEqual(set(x["verdict"] for x in varmax.compare(self.root, recs)), {"ok", "nomatch"})


def crec2(cw, args, stmt, line, cidx=1, kind="max", file="phys/module_mp_x.F", cval=0.0):
    r = crec(cw, args, cidx, kind, file, line, cval)
    r["stmt"] = stmt
    return r


class Matching(unittest.TestCase):
    """The tool's matching of C++ calls to Fortran calls (the ORACLEFIX review findings), each with its mutant: the
    oracle's other tie side turns the verdict over, so a match to the wrong call cannot pass for the right one."""

    def setUp(self):
        self.root = work_dir()
        os.makedirs(os.path.join(self.root, "phys", "mp_x"))
        varmax.SOURCES["phys/mp_x"] = ["module_mp_x", "module_mp_y"]

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)
        varmax.LINE_TAGGED.discard("phys/mp_x/x.hpp")

    def put(self, code):
        open(os.path.join(self.root, "phys", "mp_x", "x.hpp"), "w").write(code)

    def const(self, code, recs, flavor="r8"):
        self.put(code)
        return [(x["verdict"], x["rec"]["line"] if x["verdict"] in ("ok", "swap") else None)
                for x in varmax.const_compare(self.root, recs, flavor=flavor)]

    def var(self, code, recs, flavor="r8"):
        self.put(code)
        return [(x["verdict"], x["rec"]["line"] if x["verdict"] in ("ok", "swap") else None)
                for x in varmax.compare(self.root, recs, flavor=flavor)]

    def test_exact_name_beats_prefix(self):
        """qcw = max(0, qcw) is not qcw = max(0, qcw1) (NSSL nssl_kernel.hpp:1970): loose name matching ties them, the
        exact names decide."""
        for cw1, cw2, want in (("V", "C", "ok"), ("C", "V", "swap")):
            recs = [crec2(cw1, ("0.0", "qcw1(mgs)"), "qcw(mgs) = max( 0.0, qcw1(mgs) )", 10, cidx=0),
                    crec2(cw2, ("0.0", "qcw(mgs)"), "qcw(mgs) = max( 0.0, qcw(mgs) )", 89, cidx=0)]
            self.assertEqual(self.const("qcw(mgs) = c_max(qcw(mgs), NR(0.0));", recs), [(want, 89)], (cw1, cw2))

    def test_kind_suffix(self):
        """0.04_kind_phys names no variable (MYNN mynnsfc.hpp:32): the true call scores in full and beats a call whose
        PARAMETER constant matches any literal."""
        for cw, want in (("C", "ok"), ("V", "swap")):
            recs = [crec2(cw, ("0.04_kind_phys*sqrt(u_1*u_1 + v_1*v_1)", "0.001_kind_phys"),
                          "ust(i,j) = max(0.04_kind_phys*sqrt(u_1*u_1 + v_1*v_1),0.001_kind_phys)", 374, cval=0.001),
                    crec2("C" if cw == "V" else "V", ("sqrt(u_1*u_1 + v_1*v_1)", "wmin"),
                          "wspdi=max(sqrt(u_1*u_1 + v_1*v_1), wmin)", 679, cval=None, file="phys/module_mp_y.F")]
            recs[1]["cval"] = []
            got = self.const("ust(i, j) = c_max(real(0.04) * std::sqrt(u_1 * u_1 + v_1 * v_1), real(0.001));", recs)
            self.assertEqual(got, [(want, 374)], cw)

    def test_no_node_keeps_ambiguity(self):
        """A textually alike call without a MIN / MAX node (its tie side unknown) never agrees with one that has a
        winner (YSU ysu.hpp:611): ambiguous, whichever the other's winner is."""
        for w in (0, 1):
            nn = oracle(None, line=20); nn["no_node"] = True; nn["nodes"] = []
            self.assertEqual(self.var("r = c_max(qa, qb);", [oracle(w), nn])[0][0], "ambiguous", w)

    def test_order_needs_both_neighbours(self):
        """A C++ routine placed before the routine it ports next to (slope_snow ahead of the kernel, its Fortran after
        it) has no neighbour before it: the alike calls stay ambiguous (WSM5 wsm5.hpp:191); bracketed on both sides by
        uniquely matched calls the one in between is taken, with its own tie side."""
        recs = [oracle(0, line=100), oracle(1, line=10),
                oracle(1, args=("qc", "qd"), line=20), oracle(1, args=("qe", "qf"), line=30)]
        code = "a = c_max(qa, qb);\nb = c_max(qc, qd);\nc = c_max(qe, qf);\n"
        self.assertEqual(self.var(code, recs)[0], ("ambiguous", None))
        for w, want in ((1, "ok"), (0, "swap")):
            recs = [oracle(1 - w, line=100), oracle(w, line=25),
                    oracle(1, args=("qc", "qd"), line=20), oracle(1, args=("qe", "qf"), line=30)]
            code = "b = c_max(qc, qd);\na = c_max(qa, qb);\nc = c_max(qe, qf);\n"
            self.assertEqual(self.var(code, recs)[1], (want, 25), w)

    def test_order_ignores_alike_anchor(self):
        """A neighbour matched to one of several alike lines that happen to agree (MYNN mynnsfc_land.hpp:99, YSU
        ysu.hpp:763) anchors nothing: its line may be another routine's."""
        recs = [oracle(1, args=("qc", "qd"), line=5), oracle(0, line=10), oracle(1, line=50),
                oracle(1, args=("qe", "qf"), line=30), oracle(1, args=("qe", "qf"), line=70)]
        code = "b = c_max(qc, qd);\na = c_max(qa, qb);\nc = c_max(qe, qf);\n"
        self.assertEqual(self.var(code, recs)[1], ("ambiguous", None))

    def test_line_tag(self):
        """A LINE_TAGGED file's `// <line>` (the line before the statement in the preprocessed .f90) picks the
        statement among alike ones and nothing outside it (NSSL); untagged, the alike calls are ambiguous."""
        varmax.LINE_TAGGED.add("phys/mp_x/x.hpp")
        for w in (0, 1):
            recs = [oracle(w, line=101), oracle(1 - w, line=11)]
            self.assertEqual(self.var("r = c_max(qa, qb);  // 100", recs), [("ok" if w == 1 else "swap", 101)])
            self.assertEqual(self.var("r = c_max(qa, qb);  // 10", recs), [("ok" if w == 0 else "swap", 11)])
            self.assertEqual(self.var("r = c_max(qa, qb);  // 50", recs), [("nomatch", None)])
            cr = [crec("C" if w else "V", line=101), crec("V" if w else "C", line=11)]
            self.assertEqual(self.const("r = c_max(qa, Real(0.));  // 100", cr), [("ok" if w else "swap", 101)])
        varmax.LINE_TAGGED.discard("phys/mp_x/x.hpp")
        self.assertEqual(self.var("r = c_max(qa, qb);  // 100", [oracle(1, line=101), oracle(0, line=11)]),
                         [("ambiguous", None)])

    def test_loop_index_is_no_operand(self):
        """A shared loop index (NSSL's mgs) does not make qvap(mgs) port qcw1(mgs)."""
        recs = [crec2("V", ("0.0", "qcw1(mgs)"), "qcw(mgs) = max( 0.0, qcw1(mgs) )", 10, cidx=0)]
        self.assertEqual(self.const("qwv(mgs) = c_max(qvap(mgs), NR(0.0));", recs), [("nomatch", None)])
        self.assertEqual(self.var("r = c_max(qa(mgs), qb(mgs));", [oracle(1, args=("qc(mgs)", "qd(mgs)"),
                                                                          ids=[["qc", "mgs"], ["qd", "mgs"]])]),
                         [("nomatch", None)])

    def test_pin_other_file(self):
        """`varmax: F90 <file>:<line>` takes the call from that file (WSM5's slope_wsm3 branch ports
        module_mp_wsm3), each tie side."""
        varmax.SOURCES["phys/mp_x"] = ["module_mp_x"]
        for w in (0, 1):
            recs = [oracle(1 - w, line=10), oracle(w, line=10, file="phys/module_mp_z.F")]
            got = self.var("r = c_max(qa, qb);  // varmax: F90 module_mp_z:10", recs)
            self.assertEqual(got, [("ok" if w == 1 else "swap", 10)], w)
            self.assertEqual(self.var("r = c_max(qa, qb);", recs), [("ok" if w == 0 else "swap", 10)], w)

    def test_literal_value(self):
        """0, 1e-15 and 1e-25 are three constants (a zero literal does not port a 1e-15 clamp); a real*4 rounding of
        the same constant still matches."""
        for val, want in ((1e-15, "nomatch"), (1e-25, "nomatch"), (0.0, "ok"), (float.fromhex("0x1.99999ap-4"), "ok")):
            got = self.const("r = c_max(qa, Real(0.1));" if want == "ok" and val else "r = c_max(qa, Real(0.));",
                             [crec("C", cval=val)])
            self.assertEqual(got[0][0], want, val)

    def test_sel_kind(self):
        self.assertEqual(varmax.maxlit.kind_of("sel_gt"), "max")
        self.assertEqual(varmax.maxlit.kind_of("sel_lt"), "min")
        self.assertEqual(varmax.maxlit.kind_of("c_max_r4first"), "max")

    def test_r8d8_dirs(self):
        """R8D8_DIRS is the set of scheme directories whose column test takes WRF's -r8 -fdefault-double-8 build
        (tests/phys/<dir>/run_test.sh), NSSL and P3 included; diag_nwp lives in phys/driver (r8 and r8d8 agree)."""
        want = set()
        for d in sorted(os.listdir(os.path.join(ROOT, "tests", "phys"))):
            f = os.path.join(ROOT, "tests", "phys", d, "run_test.sh")
            if os.path.exists(f) and re.search(r"^\s*(?:FLAG=\S*\s+)?(?:wrf_need|run_kind)\s+r8d8\b", open(f).read(),
                                               re.M):
                want.add("phys/" + d)
        want.discard("phys/diag_nwp")
        self.assertIn("phys/mp_nssl", want)
        self.assertEqual(varmax.R8D8_DIRS, want)
        self.assertTrue(varmax.flavor_applies("r8d8", "phys/mp_nssl"))
        self.assertFalse(varmax.flavor_applies("r8", "phys/mp_nssl"))


class Data(unittest.TestCase):
    """The committed oracles (tools/data/varmax_*.json.gz) and ctest varmax's scan of src/."""

    def test_scan_clean(self):
        files = varmax.default_oracles()
        self.assertTrue(files)
        p = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "varmax.py"), "check", "--bad"],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stdout[-2000:])

    def test_mutant_of_a_fixed_site(self):
        """Swapping a site the oracles decide makes ctest varmax fail."""
        recs = varmax.load_oracle(varmax.default_oracles()[0])
        src = os.path.join(ROOT, "src")
        res = [x for x in varmax.compare(src, recs, ["phys/lsm_noah"]) if x["verdict"] == "ok"]
        self.assertTrue(res)
        x = res[0]
        d = work_dir()
        try:
            shutil.copytree(os.path.join(src, "phys", "lsm_noah"), os.path.join(d, "phys", "lsm_noah"))
            p = os.path.join(d, "phys", "lsm_noah", os.path.basename(x["file"]))
            s = open(p).read()
            body = s[x["ae"]:x["end"] - 1]
            a0, a1 = x["args"]
            i0 = body.index(a0); i1 = body.rindex(a1)
            mut = body[:i0] + a1 + body[i0 + len(a0):i1] + a0 + body[i1 + len(a1):]
            open(p, "w").write(s[:x["ae"]] + mut + s[x["end"] - 1:])
            v = {(y["file"], y["line"]): y["verdict"] for y in varmax.compare(d, recs, ["phys/lsm_noah"])}
            self.assertEqual(v[(x["file"], x["line"])], "swap")
        finally:
            shutil.rmtree(d, ignore_errors=True)


    def test_mutants_vector(self):
        """Swapping a site decided by the packed min / max of a vectorised loop (maxpd / minpd), one where WRF returns
        the first C++ operand and one where it returns the second, makes ctest varmax fail."""
        of = [f for f in varmax.default_oracles() if f.endswith("varmax_r8.json.gz")][0]
        recs = varmax.load_oracle(of)
        src = os.path.join(ROOT, "src")
        res = [x for x in varmax.compare(src, recs, flavor="r8")
               if x["verdict"] == "ok" and x["rec"] and x["rec"].get("vector")
               and x["fn"] in ("c_max", "c_min", "CPPWRF_STD_MAX", "CPPWRF_STD_MIN")]
        for want in (0, 1):
            x = next(y for y in res if y["want"] == want)
            dd = os.path.dirname(x["file"])
            d = work_dir()
            try:
                shutil.copytree(os.path.join(src, dd), os.path.join(d, dd))
                p = os.path.join(d, x["file"])
                s = open(p).read()
                body = s[x["ae"]:x["end"] - 1]
                a0, a1 = x["args"]
                i0 = body.index(a0); i1 = body.rindex(a1)
                mut = body[:i0] + a1 + body[i0 + len(a0):i1] + a0 + body[i1 + len(a1):]
                open(p, "w").write(s[:x["ae"]] + mut + s[x["end"] - 1:])
                v = {(y["file"], y["line"], y["start"]): y["verdict"] for y in varmax.compare(d, recs, [dd], flavor="r8")}
                self.assertEqual(v[(x["file"], x["line"], x["start"])], "swap", (want, x["file"], x["line"]))
            finally:
                shutil.rmtree(d, ignore_errors=True)


class ConstData(unittest.TestCase):
    """The committed constant-operand oracles (tools/data/varmaxc_*.json.gz) and ctest varmax_const's scan of src/."""

    def test_scan_clean(self):
        self.assertEqual(len(varmax.default_const_oracles()), 3)
        p = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "varmax.py"), "const", "--bad"],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stdout[-2000:])

    def test_mutants(self):
        """Swapping a decided zero-literal site, one where the constant wins and one where the variable wins, makes
        ctest varmax_const fail."""
        recs = varmax.load_oracle([f for f in varmax.default_const_oracles() if f.endswith("varmaxc_r8d8.json.gz")][0])
        src = os.path.join(ROOT, "src")
        res = [x for x in varmax.const_compare(src, recs, ["phys/mp_nssl"], flavor="r8d8")
               if x["verdict"] == "ok" and x["zero"] and x["how"] in ("ids", "line")]
        for cw in ("C", "V"):
            x = next(y for y in res if y["cw"] == cw)
            d = work_dir()
            try:
                shutil.copytree(os.path.join(src, "phys", "mp_nssl"), os.path.join(d, "phys", "mp_nssl"))
                p = os.path.join(d, "phys", "mp_nssl", os.path.basename(x["file"]))
                s = open(p).read()
                body = s[x["ae"]:x["end"] - 1]
                a0, a1 = x["args"]
                i0 = body.index(a0); i1 = body.rindex(a1)
                mut = body[:i0] + a1 + body[i0 + len(a0):i1] + a0 + body[i1 + len(a1):]
                open(p, "w").write(s[:x["ae"]] + mut + s[x["end"] - 1:])
                v = {(y["file"], y["line"], y["start"]): y["verdict"]
                     for y in varmax.const_compare(d, recs, ["phys/mp_nssl"], flavor="r8d8")}
                self.assertEqual(v[(x["file"], x["line"], x["start"])], "swap", (cw, x["line"]))
            finally:
                shutil.rmtree(d, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
