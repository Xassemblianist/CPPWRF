#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Verification tiers (data/option_tiers.txt; src/io/option_tiers.cpp, tools/wrf2cppwrf.py) with a dummy row that
puts Kessler (mp_physics = 1) below verified, through $CPPWRF_OPTION_TIERS_EXTRA:
- the translator warns and passes &cppwrf allow_unverified on as [cppwrf] allow_unverified;
- the model (tests/tools/test_dropin.py's tiny em_quarter_ss through cppwrf-wrf) stops without the switch, naming the
  option, the value and the tier; runs with it, the wrfout and wrfrst files carrying CPPWRF_UNVERIFIED_OPTIONS;
- without a row, the switch changes no byte of the wrfout files;
- cppwrf_real (cppwrf-realexe) stops on the row without &cppwrf allow_unverified.

  CPPWRF_BIN=<build>/cppwrf CPPWRF_REAL_BIN=<build>/src/init_real/cppwrf_real CPPWRF_TEST_DIR=<dir> \\
      python3 -m unittest tests/tools/test_option_tiers.py"""
import filecmp
import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "tools"))
import test_dropin as td  # noqa: E402
import wrf2cppwrf as w2c  # noqa: E402

DUMMY = "phys.mp_physics  physics.mp_physics  1  column_verified  dummy row of the tier test\n"
ALLOW = "&cppwrf\n allow_unverified = .true.,\n/\n"


def extra_file() -> str:
    os.makedirs(td.WORK, exist_ok=True)
    p = os.path.join(td.WORK, "tiers_dummy.txt")
    with open(p, "w") as f:
        f.write(DUMMY)
    return p


# values no FP32 suite case may run, tried in turn (km_opt = 1 in the tiny em_quarter_ss: tke_adv_opt acts on no field;
# tke_adv_opt 3 has no suite case of any build, the &dynamics values of the FP64 cases all FP32 cases since FP32 parity 2)
FP64_ONLY_CANDIDATES = (("tke_adv_opt", "2"), ("momentum_adv_opt", "3"), ("tke_adv_opt", "3"))


def fp64_only_option(build):
    """(&dynamics key, value): the first candidate value without a row of the FP32 build (and, for cuda_fast, of
    cuda_sp_id) in data/verified_options.txt, a key of the option rule; taken from the table, so that the choice
    follows it as FP32 cases are added (the tiny em_quarter_ss's own values have FP32 cases since FP32 parity 1)"""
    lookup = {build, "cuda_sp_id"} if build == "cuda_fast" else {build}
    rows, keys = set(), {}
    with open(os.path.join(REPO, "data", "verified_options.txt")) as f:
        for ln in f:
            p = ln.split()
            if len(p) >= 4 and p[0] == "key":
                keys[p[1]] = p[3]
            elif len(p) >= 3 and p[0] in lookup:
                rows.add((p[1], p[2]))
    for key, value in FP64_ONLY_CANDIDATES:
        if "dyn." + key in keys and keys["dyn." + key] != value and ("dyn." + key, value) not in rows:
            return key, value
    raise AssertionError(f"every candidate of FP64_ONLY_CANDIDATES has an FP32 case of {build}: add another")


def make(name, allow=False, restart=".false.", mp=1):
    """td.make_dir; an FP32 build: with an option value no suite case of the build runs (fp64_only_option), so that
    the FP32 option rule has a value to stop on or mark"""
    d = td.make_dir(name, restart=restart, mp=mp)
    p = os.path.join(d, "namelist.input")
    nl = td.text(p)
    if td.FP32_BUILD:
        key, value = fp64_only_option(td.FP32_BUILD)
        nl = nl.replace("&dynamics\n", f"&dynamics\n {key} = {value},\n", 1)
    with open(p, "w") as f:
        f.write(nl + (ALLOW if allow else ""))
    return d


def run(tool, d, rows, *args):
    env = dict(os.environ, OMP_NUM_THREADS="2", OMP_WAIT_POLICY="passive")
    env.pop("CPPWRF_OPTION_TIERS_EXTRA", None)
    if rows:
        env["CPPWRF_OPTION_TIERS_EXTRA"] = extra_file()
    return subprocess.run([sys.executable, tool, *args], cwd=d, env=env, capture_output=True, text=True)


def global_att(path, name):
    import netCDF4
    with netCDF4.Dataset(path) as nc:
        return nc.getncattr(name) if name in nc.ncattrs() else None


def thompson_tables(d):
    """Thompson's three table files with zeros (sparse) in `d`, so that the model does not compute the tables (about 13
    minutes on one core): the tests that use them look at the combination's check and marks, not at the fields."""
    racg, racs, qrfz, qcfz = 37**4, 37 * 9 * 37 * 37, 37 * 37 * 45 * 55, 37 * 100 * 45 * 55
    for name, sizes in (("qr_acr_qg_V4.dat", [racg] * 5), ("qr_acr_qsV2.dat", [racs] * 12),
                        ("freezeH2O.dat", [qrfz] * 4 + [qcfz] * 2)):
        with open(os.path.join(d, name), "wb") as f:
            for n in sizes:
                mark = (8 * n).to_bytes(4, sys.byteorder)
                f.write(mark)
                f.seek(8 * n, os.SEEK_CUR)
                f.write(mark)


def split_marks(att):
    """CPPWRF_UNVERIFIED_OPTIONS as (its entries other than the FP32 option rule's, joined; the option rule's
    entries). An FP32 build (test_dropin.FP32_BUILD) marks the option values of make's tiny em_quarter_ss that no FP32
    suite case runs (data/verified_options.txt) as option=<build>:KEY=VALUE:unverified; an FP64 build marks none"""
    parts = [x for x in (att or "").split(";") if x]
    return ";".join(x for x in parts if not x.startswith("option=")) or None, \
        [x for x in parts if x.startswith("option=")]


class Table(unittest.TestCase):
    def test_builtin_table(self):
        # the shipped table parses; each row (a port merged before its whole-model proof) names a WRF option (or, for a
        # CPPWRF key no namelist option selects, its configuration key) and its scheme and column driver, or why there
        # is none
        with open(os.path.join(REPO, "data", "option_tiers.txt")) as f:
            for row in w2c.parse_option_tiers(f.read(), "data/option_tiers.txt"):
                self.assertTrue((row["wrf_key"] or row["config_key"]) and row["note"], row)
                self.assertIn(row["tier"], w2c.TIERS)

    def test_audit_rows(self):
        # AUD185: the values no suite case compares with WRF in any build are rows of the shipped table
        with open(os.path.join(REPO, "data", "option_tiers.txt")) as f:
            rows = {r["config_key"]: r for r in w2c.parse_option_tiers(f.read(), "data/option_tiers.txt")}
        hit = lambda key, v: key in rows and w2c.tier_value_matches(rows[key]["values"], v)
        for v in (2, 3, 5, 6, 8, 9, 11, 16, -1, -3):
            self.assertTrue(hit("phys.clos_choice", v), v)
        for v in (0, 1, 4, 7, 10):  # the full ensemble and the closures of GFC* / G3C*
            self.assertFalse(hit("phys.clos_choice", v), v)
        self.assertTrue(hit("phys.bl_mynn_edmf_mom", 0))
        self.assertFalse(hit("phys.bl_mynn_edmf_mom", 1))
        for v in (5.0, 0.001, 10.5, 9.99):
            self.assertTrue(hit("phys.mp_tend_lim", v), v)
        for v in (10, 10.0, "10.", "1.0e1"):
            self.assertFalse(hit("phys.mp_tend_lim", v), v)
        # AUD2: the second wave's values without a case
        for key, bad, ok in (("dyn.tke_upper_bound", 2.0, 1000.0),
                             ("phys.rdmaxalb", False, True), ("phys.tice2tsk_if2cold", True, False),
                             ("fdda.obs_nudgezrampmin", 100.0, 50.0)):
            self.assertTrue(hit(key, bad), (key, bad))
            self.assertFalse(hit(key, ok), (key, ok))

    def test_cases_run(self):
        # a suite case that sets a value of the table stops unless it sets cppwrf.allow_unverified: the row of a value
        # the suite proves goes in the same change as its case
        sys.path.insert(0, os.path.join(REPO, "tools"))
        import claims
        with open(os.path.join(REPO, "data", "option_tiers.txt")) as f:
            rows = [r for r in w2c.parse_option_tiers(f.read(), "data/option_tiers.txt") if r["config_key"]]
        cases = claims.load_cases()
        self.assertGreater(len(cases), 1000)
        self.assertEqual(self.stopped(cases, rows), [])
        # the check sees a row that a case contradicts
        bad = w2c.parse_option_tiers("dyn.c_s dynamics.c_s 0.2 unverified x\n", "t")
        self.assertIn("real_cs20_r8_fp64_cpu_1h", " ".join(self.stopped(cases, bad)))

    @staticmethod
    def stopped(cases, rows):
        out = []
        for c in cases:
            if str(c.opts.get("cppwrf.allow_unverified", "")).lower() in ("true", "1", "yes", ".true."):
                continue
            out += [f"{c.name}: {r['config_key']} = {c.opts[r['config_key']]}" for r in rows
                    if r["config_key"] in c.opts and w2c.tier_value_matches(r["values"], c.opts[r["config_key"]])]
        return out

    def test_parse_and_match(self):
        rows = w2c.parse_option_tiers("phys.mp_physics physics.mp_physics 4,20:23 column_verified WSM5 (x)\n"
                                      "- physics.sst_skin true unverified\n", "t")
        self.assertEqual(rows[0]["note"], "WSM5 (x)")
        self.assertIsNone(rows[1]["config_key"])
        self.assertTrue(w2c.tier_value_matches(rows[0]["values"], 21))
        self.assertTrue(w2c.tier_value_matches(rows[0]["values"], 23))
        self.assertTrue(w2c.tier_value_matches(rows[0]["values"], 20))
        self.assertFalse(w2c.tier_value_matches(rows[0]["values"], 19))
        self.assertTrue(w2c.tier_value_matches(rows[0]["values"], 4.0))
        self.assertFalse(w2c.tier_value_matches(rows[0]["values"], 5))
        self.assertTrue(w2c.tier_value_matches(rows[1]["values"], True))
        self.assertFalse(w2c.tier_value_matches(rows[1]["values"], False))
        for bad in ("a b c", "a physics.x 1 verified", "a physicsx 1 unverified", "a physics.x 3:2 unverified"):
            with self.assertRaises(ValueError):
                w2c.parse_option_tiers(bad, "t")


class Translator(unittest.TestCase):
    def translate(self, text, rows):
        saved = w2c.OPTION_TIERS
        w2c.OPTION_TIERS = w2c.parse_option_tiers(rows, "dummy")
        try:
            tr = w2c.WrfTranslator(w2c.parse_namelist(text), namelist_path="/x/qss/namelist.input")
            sections = tr.translate()
            return tr, sections, tr.format_ini(sections)
        finally:
            w2c.OPTION_TIERS = saved

    def test_warns_without_switch(self):
        tr, sections, ini = self.translate(td.NAMELIST.format(restart=".false.", mp=1, extra_tc=""), DUMMY)
        self.assertEqual(tr.errors, [])
        w = [x for x in tr.warnings if "verification tier" in x]
        self.assertEqual(len(w), 1, tr.warnings)
        self.assertIn("&physics.mp_physics = 1: verification tier column_verified", w[0])
        self.assertIn("stops on it unless &cppwrf allow_unverified = .true.", w[0])
        self.assertNotIn("cppwrf", sections)
        self.assertNotIn("[cppwrf]", ini)

    def test_switch_passed_through(self):
        text = td.NAMELIST.format(restart=".false.", mp=1, extra_tc="") + ALLOW
        tr, sections, ini = self.translate(text, DUMMY)
        self.assertEqual(tr.errors, [])
        self.assertIn("runs because &cppwrf allow_unverified = .true.", " ".join(tr.warnings))
        self.assertIn("[cppwrf]\nallow_unverified = true\n", ini)
        # no row: no warning, the switch still passed on; another value of the option: no warning
        tr, sections, ini = self.translate(text, "")
        self.assertFalse([x for x in tr.warnings if "verification tier" in x or "&cppwrf" in x], tr.warnings)
        self.assertEqual(sections["cppwrf"], {"allow_unverified": True})
        tr, _, _ = self.translate(td.NAMELIST.format(restart=".false.", mp=6, extra_tc=""), DUMMY)
        self.assertFalse([x for x in tr.warnings if "verification tier" in x])

    def test_bad_cppwrf_group(self):
        base = td.NAMELIST.format(restart=".false.", mp=1, extra_tc="")
        tr, _, _ = self.translate(base + "&cppwrf\n allow_unverified = 3,\n/\n", "")
        self.assertTrue([e for e in tr.errors if "allow_unverified = 3" in e], tr.errors)
        tr, _, _ = self.translate(base + "&cppwrf\n allow_unverifed = .true.,\n/\n", "")
        self.assertTrue([e for e in tr.errors if "&cppwrf.allow_unverifed is not a CPPWRF option" in e], tr.errors)

    def test_checker_reports_ported(self):
        # cppwrf-check: the option is ported (below verified), not "not ported" or "ignored"
        r = run(td.CHECK, make("tier_check"), True, "--verbose")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertNotIn("NOT PORTED", r.stdout)
        self.assertIn("verification tier column_verified", r.stdout)
        self.assertRegex(r.stdout, r"PORTED +&physics\.mp_physics +=")
        self.assertIn(" 0 ignored, 0 not ported", r.stdout)


@unittest.skipUnless(td.BIN and os.path.exists(td.BIN), "CPPWRF_BIN (a cppwrf binary) not set")
class Model(unittest.TestCase):
    def test_rejected_then_allowed(self):
        d = make("tier_rejected")
        r = run(td.WRF, d, True, "--exe", td.BIN)
        err = td.text(os.path.join(d, "rsl.error.0000"))
        self.assertNotEqual(r.returncode, 0, r.stdout + err)
        self.assertIn("phys.mp_physics = 1 is column_verified (dummy row of the tier test)", err)
        self.assertIn("set cppwrf.allow_unverified = true", err)
        self.assertFalse([f for f in os.listdir(d) if f.startswith("wrfout")])

        d = make("tier_allowed", allow=True)
        r = run(td.WRF, d, True, "--exe", td.BIN)
        err = td.text(os.path.join(d, "rsl.error.0000"))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr + err)
        self.assertIn("cppwrf: warning: phys.mp_physics = 1 is column_verified", err)
        for f in ("wrfout_d01_0001-01-01_00:00:00", "wrfout_d01_0001-01-01_00:00:48", "wrfrst_d01_0001-01-01_00:01:00"):
            tiers, opts = split_marks(global_att(os.path.join(d, f), "CPPWRF_UNVERIFIED_OPTIONS"))
            self.assertEqual(tiers, "mp_physics=1:column_verified", f)
            self.assert_option_marks(opts, f)

    def assert_option_marks(self, opts, what):
        """the option rule's entries: present in an FP32 build only (make's value among them), each naming the build"""
        if td.FP32_BUILD:
            key, value = fp64_only_option(td.FP32_BUILD)
            self.assertIn(f"option={td.FP32_BUILD}:dyn.{key}={value}:unverified", opts, what)
            for x in opts:
                self.assertRegex(x, rf"^option={td.FP32_BUILD}:[\w.]+=.*:unverified$", what)
        else:
            self.assertEqual(opts, [], what)

    def test_unverified_combination(self):
        # the verified combinations (data/verified_combos.txt): the tiny em_quarter_ss with Thompson (no column physics)
        # resumed from its own wrfrst file is no suite case: stopped without the switch, naming the combination and the
        # nearest verified one; with it the run goes on and its files carry the combination
        def wrf(d):
            thompson_tables(d)
            return run(td.WRF, d, False, "--exe", td.BIN, "--set", f"phys.table_dir={d}",
                       "--set", "phys.force_read_thompson=true")
        first = make("combo_first", allow=True, mp=8)
        r = wrf(first)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr + td.text(os.path.join(first, "rsl.error.0000")))
        for name, allow in (("combo_resumed", False), ("combo_resumed_allowed", True)):
            d = make(name, allow=allow, restart=".true.", mp=8)
            nl = td.text(os.path.join(d, "namelist.input")).replace("start_minute = 00", "start_minute = 01")
            with open(os.path.join(d, "namelist.input"), "w") as f:
                f.write(nl)
            os.symlink(os.path.join(first, "wrfrst_d01_0001-01-01_00:01:00"),
                       os.path.join(d, "wrfrst_d01_0001-01-01_00:01:00"))
            r = wrf(d)
            err = td.text(os.path.join(d, "rsl.error.0000"))
            if not allow:
                self.assertNotEqual(r.returncode, 0, r.stdout + err)
                self.assertIn("this combination is not verified", err)
                self.assertIn("features restart", err)
                self.assertIn("d01's physics (mp=8 cu=0 pbl=0 sfclay=0 lsm=0", err)
                self.assertIn("the nearest verified combination is ", err)
                self.assertIn("set cppwrf.allow_unverified = true", err)
                self.assertFalse([f for f in os.listdir(d) if f.startswith("wrfout")])
                continue
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr + err)
            self.assertIn("cppwrf: warning: this combination is not verified", err)
            att, opts = split_marks(global_att(os.path.join(d, "wrfout_d01_0001-01-01_00:01:12"),
                                               "CPPWRF_UNVERIFIED_OPTIONS"))
            self.assertRegex(att or "", r"^combination=\w+:restart:8\.0\.0\.0\.0\.0\.0\.0\.0\.0:unverified$")
            self.assert_option_marks(opts, "wrfout_d01_0001-01-01_00:01:12")

    def test_switch_alone_changes_no_byte(self):
        plain, allowed = make("tier_plain"), make("tier_switch_only", allow=True)
        if td.FP32_BUILD:
            # an FP32 build: the tiny em_quarter_ss sets an option value no FP32 suite case runs (make), so the plain
            # run stops (the FP32 option rule) and the switch's run marks it; the switch alone is checked in the FP64
            # builds
            r = run(td.WRF, plain, False, "--exe", td.BIN)
            err = td.text(os.path.join(plain, "rsl.error.0000"))
            self.assertNotEqual(r.returncode, 0, r.stdout + err)
            self.assertIn(f"this FP32 run sets option values that no suite case of the {td.FP32_BUILD} build", err)
            self.assertFalse([f for f in os.listdir(plain) if f.startswith("wrfout")])
            r = run(td.WRF, allowed, False, "--exe", td.BIN)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr + td.text(os.path.join(allowed, "rsl.error.0000")))
            outs = sorted(f for f in os.listdir(allowed) if f.startswith(("wrfout", "wrfrst")))
            self.assertEqual(len(outs), 3)
            for f in outs:
                tiers, opts = split_marks(global_att(os.path.join(allowed, f), "CPPWRF_UNVERIFIED_OPTIONS"))
                self.assertIsNone(tiers, f)
                self.assert_option_marks(opts, f)
            return
        for d in (plain, allowed):
            r = run(td.WRF, d, False, "--exe", td.BIN)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr + td.text(os.path.join(d, "rsl.error.0000")))
        outs = sorted(f for f in os.listdir(plain) if f.startswith(("wrfout", "wrfrst")))
        self.assertEqual(len(outs), 3)
        for f in outs:
            self.assertIsNone(global_att(os.path.join(allowed, f), "CPPWRF_UNVERIFIED_OPTIONS"))
            self.assertTrue(filecmp.cmp(os.path.join(plain, f), os.path.join(allowed, f), shallow=False), f)


@unittest.skipUnless(td.REAL_BIN and os.path.exists(td.REAL_BIN), "CPPWRF_REAL_BIN (cppwrf_real) not set")
class RealExe(unittest.TestCase):
    def test_gate(self):
        # a met_em file that is not NetCDF: the gate comes first, with the switch cppwrf_real goes on and fails on it
        for name, allow in (("tier_realexe", False), ("tier_realexe_allowed", True)):
            d = make(name, allow=allow)
            with open(os.path.join(d, "met_em.d01.0001-01-01_00:00:00.nc"), "w") as f:
                f.write("not netcdf\n")
            r = run(td.REALEXE, d, True, "--exe", td.REAL_BIN)
            self.assertNotEqual(r.returncode, 0)
            out = r.stdout + r.stderr + td.text(os.path.join(d, "rsl.error.0000"))
            if allow:
                self.assertNotIn("verified tier", out)
                self.assertIn("warning: real: d01: &physics.mp_physics = 1 is column_verified", out)
            else:
                self.assertIn("real: d01: options below the verified tier", out)
                self.assertIn("&physics.mp_physics = 1 is column_verified", out)


if __name__ == "__main__":
    unittest.main()
