#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The FP32 builds' verified option values (tools/verified_options.py, data/verified_options.txt), without a model
binary (the model's copy of the rule: tests/unit/io/test_verified_options.cpp; every suite run through the model:
tests/verify/combo_cases_test.py):
- the scan of the model's sources: classes and defaults of known options, the selectors and paths left out;
- a run's domains (the [d0N] entries as src/cases/nest_driver.cpp parse_nest_specs maps them);
- the rule on small tables, with mutants of the table and of the run (each must change the verdict);
- the table itself: every run of an FP32 build of the suite is accepted (cpu_sp, cuda_sp_id, cuda_fast), and without
  any one row (a mutant) a suite run of its build is refused;
- what the FP32 builds refuse: option values only FP64 cases run (the list of --unproven) and the idealised cases;
- the translator's notice (tools/wrf2cppwrf.py check_verified_options).

  python3 -m unittest discover -s tests/tools -p test_verified_options.py   (from the repository root)"""
import os
import sys
import unittest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools"))
import verified_combos as vc  # noqa: E402
import verified_options as vo  # noqa: E402
import wrf2cppwrf as tr  # noqa: E402

SMALL = """
sections phys dyn fdda stoch diags
key phys.skin  switch   0
key phys.cld   switch   2
key phys.radt  quantity 0
key phys.len   quantity ?
key phys.dir   free     -
key run.case   word     ?
key domains.feedback switch 1
cpu_sp     phys.skin 1    case_a
cpu_sp     phys.radt *    case_a
cpu_sp     phys.len  30   case_a
cpu_sp     run.case  real case_a
cuda_sp_id phys.cld  3    case_b
cuda_fast  phys.cld  4    case_c
"""


def misses(table, build, *domains):
    return [(k, v, ds) for k, v, ds in vo.option_misses(table, build, list(domains))]


def suite_runs():
    """[(build, case, the run's domains)] of the suite's FP32 runs."""
    legs, missing = vc.suite_legs()
    assert not missing, missing
    out = []
    for build, name, cfg, sets, _ in legs:
        if build in vo.BUILDS:
            c = vc.configuration(cfg, [s.replace("${CPPWRF_SCRATCH:-/nonexistent}", "/nonexistent") for s in sets])
            out.append((build, name, vo.domain_configs(c)))
    return out


class Values(unittest.TestCase):
    def test_canon(self):
        self.assertEqual(vo.canon(" True "), 1.0)
        self.assertEqual(vo.canon("no"), 0.0)
        self.assertEqual(vo.canon("3.e8"), 3e8)
        self.assertEqual(vo.canon("5."), 5.0)
        self.assertEqual(vo.canon("Real"), "real")
        self.assertNotEqual(vo.canon("1"), vo.canon("real"))
        self.assertEqual([vo.text(vo.canon(v)) for v in ("1.0", "-1", "0.0003", "true", "em_b")],
                         ["1", "-1", "0.0003", "1", "em_b"])


class Scan(unittest.TestCase):
    """The model's sources give the options, their classes and defaults."""

    @classmethod
    def setUpClass(cls):
        cls.keys = vo.scan_keys()

    def test_known_options(self):
        k = self.keys
        self.assertEqual(k["phys.sst_skin"], ("switch", 0.0))
        self.assertEqual(k["phys.tmn_update"], ("switch", 0.0))
        self.assertEqual(k["phys.do_radar_ref"], ("switch", 0.0))
        self.assertEqual(k["phys.cldovrlp"], ("switch", 2.0))
        self.assertEqual(k["phys.usemonalb"], ("switch", 0.0))      # get_bool(..., false)
        self.assertEqual(k["phys.rdmaxalb"], ("switch", 1.0))       # get_bool(..., true)
        self.assertEqual(k["phys.radt"], ("quantity", 0.0))
        self.assertEqual(k["phys.bucket_mm"], ("quantity", -1.0))
        self.assertEqual(k["dyn.diff_6th_opt"], ("switch", 0.0))
        self.assertEqual(k["dyn.diff_6th_factor"], ("quantity", 0.12))
        self.assertEqual(k["phys.dveg"], ("switch", 4.0))           # the struct member's initialiser (nm.dveg)
        self.assertEqual(k["phys.opt_alb"], ("switch", 2.0))
        self.assertEqual(k["stoch.sppt"], ("switch", 0.0))          # the local helper sw()
        self.assertEqual(k["stoch.nens"], ("quantity", 1.0))        # an integer magnitude (INT_QUANTITIES)
        self.assertEqual(k["phys.bl_mynn_closure"], ("switch", 2.6))  # a real value that chooses code (EXACT_REALS)
        self.assertEqual(k["run.case"], ("word", None))
        self.assertEqual(k["domains.feedback"], ("switch", 1.0))
        self.assertEqual(k["domains.smooth_option"], ("switch", 2.0))
        self.assertEqual(k["time.time_step_sound"], ("quantity", 0.0))
        self.assertEqual(k["fdda.obs_nudgezfullr4_t"], ("quantity", -5000.0))  # read through a table of key names
        self.assertEqual(k["fdda.obs_nudgezrampr1_uv"], ("quantity", 50.0))

    def test_no_single_default(self):
        # two readers with different defaults (the real and the idealised cases), or a computed default
        for key in ("dyn.hypsometric_opt", "dyn.diff_opt", "phys.num_soil_layers"):
            self.assertEqual(self.keys[key][1], None, key)

    def test_left_out(self):
        for key in vo.SELECTOR_KEYS + ("phys.table_dir", "diags.press_levels", "time.dt", "time.adaptive",
                                       "run.restart_file", "output.format", "fdda.obs_grid_id"):
            self.assertNotIn(key, self.keys, key)
        self.assertIn("phys.table_dir", vo._free_keys())
        self.assertIn("fdda.obs_grid_id", vo._free_keys())

    def test_every_key_has_a_class(self):
        self.assertGreater(len(self.keys), 300)
        for key, (cls, default) in self.keys.items():
            self.assertIn(cls, ("switch", "quantity", "word"), key)
            self.assertTrue(default is None or isinstance(default, float), key)


class Domains(unittest.TestCase):
    def test_one_domain(self):
        c = {"phys.sst_skin": "1", "dyn.km_opt": "4", "run.case": "real", "time.dt": "60", "time.target_cfl": "1.0",
             "domains.feedback": "0", "output.format": "wrf", "real.dir": "x", "fdda.grid_fdda": "1"}
        self.assertEqual(vo.domain_configs(c), [{"phys.sst_skin": "1", "dyn.km_opt": "4", "run.case": "real",
                                                 "time.target_cfl": "1.0", "fdda.grid_fdda": "1"}])

    def test_nests(self):
        c = {"domains.max_dom": "3", "phys.radt": "10", "dyn.km_opt": "4", "domains.feedback": "0",
             "d02.phys_radt": "5", "d02.km_opt": "2", "d02.time_step_sound": "6", "d02.time_target_cfl": "1.1",
             "d02.fdda_grid_fdda": "1", "d02.dt": "20", "d02.parent_grid_ratio": "3", "d02.wrfinput": "wrfinput_d02",
             "d02.smooth_option": "1", "domains.d03_phys_radt": "2", "d03.feedback": "1",
             "domains.d03_feedback": "0", "d03.stoch.sppt": "1"}
        d1, d2, d3 = vo.domain_configs(c)
        self.assertEqual(d1, {"phys.radt": "10", "dyn.km_opt": "4"})
        self.assertEqual(d2, {"phys.radt": "5", "dyn.km_opt": "2", "time.time_step_sound": "6",
                              "time.target_cfl": "1.1", "fdda.grid_fdda": "1", "domains.feedback": "0",
                              "domains.smooth_option": "1"})
        # [d03] feedback holds over domains.d03_feedback (parse_nest_specs get_int_dom)
        self.assertEqual(d3, {"phys.radt": "2", "dyn.km_opt": "4", "domains.feedback": "1", "stoch.sppt": "1"})


class Rule(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.t = vo.parse_table(SMALL, "small")

    def tearDown(self):
        vo.parse_table(SMALL, "small")  # the rule's set of free keys is the last table's

    def test_parse(self):
        keys, rows = self.t
        self.assertEqual(keys["phys.cld"], ("switch", 2.0))
        self.assertEqual(keys["phys.len"], ("quantity", None))
        self.assertNotIn("phys.dir", keys)
        self.assertEqual(rows[0], ("cpu_sp", "phys.skin", 1.0, "case_a"))
        self.assertEqual(rows[1], ("cpu_sp", "phys.radt", "*", "case_a"))
        for bad, why in (("cpu_sp phys.x 1\n", "a row is"), ("cpu_dp phys.x 1 c\n", "unknown build"),
                         ("key phys.x choice 1\n", "unknown class"), ("sections phys\n", "the sections are")):
            with self.assertRaisesRegex(ValueError, why):
                vo.parse_table(bad, "bad")

    def test_rule(self):
        t = self.t
        self.assertEqual(misses(t, "cpu_sp", {}), [])
        self.assertEqual(misses(t, "cpu_sp", {"phys.skin": "0", "phys.cld": "2.0"}), [])          # defaults
        self.assertEqual(misses(t, "cpu_sp", {"phys.skin": "true"}), [])                            # a row
        self.assertEqual(misses(t, "cpu_sp", {"phys.skin": "2"}), [("phys.skin", "2", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.radt": "17.5"}), [])                            # a quantity
        self.assertEqual(misses(t, "cuda_sp_id", {"phys.radt": "17.5"}), [("phys.radt", "17.5", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.len": "30.0"}), [])                             # no default
        self.assertEqual(misses(t, "cpu_sp", {"phys.len": "31"}), [("phys.len", "31", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"dyn.new_opt": "0"}), [("dyn.new_opt", "0", [1])])    # no key row
        self.assertEqual(misses(t, "cpu_sp", {"phys.dir": "/x", "phys.mp_physics": "99", "output.format": "wrf"}), [])
        self.assertEqual(misses(t, "cpu_sp", {"run.case": "real"}), [])
        self.assertEqual(misses(t, "cpu_sp", {"run.case": "em_hill2d_x"}), [("run.case", "em_hill2d_x", [1])])
        self.assertEqual(misses(t, "cuda_fast", {"phys.cld": "3"}, {"phys.cld": "4"}), [])          # also cuda_sp_id's
        self.assertEqual(misses(t, "cuda_sp_id", {"phys.cld": "4"}), [("phys.cld", "4", [1])])
        self.assertEqual(misses(t, "hip_sp", {"phys.skin": "1", "phys.cld": "2"}), [("phys.skin", "1", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.skin": "1", "phys.cld": "5"}, {"phys.skin": "3", "phys.cld": "5"}),
                         [("phys.cld", "5", [1, 2]), ("phys.skin", "3", [2])])
        self.assertTrue(all(vo.applies(b) for b in ("cpu_sp", "cuda_sp_id", "cuda_fast", "hip_sp")))
        self.assertFalse(any(vo.applies(b) for b in ("cpu_dp", "cuda_dp", "hip_dp")))

    def test_mutants(self):
        def mutant(a, b):
            self.assertIn(a, SMALL)
            return vo.parse_table(SMALL.replace(a, b), "mutant")
        # a row dropped, or moved to another build: its value is refused
        self.assertEqual(misses(mutant("cpu_sp     phys.skin 1    case_a\n", ""), "cpu_sp", {"phys.skin": "1"}),
                         [("phys.skin", "1", [1])])
        self.assertEqual(misses(mutant("cpu_sp     phys.radt *", "cuda_fast  phys.radt *"), "cpu_sp", {"phys.radt": "5"}),
                         [("phys.radt", "5", [1])])
        # a changed default
        m = mutant("key phys.cld   switch   2", "key phys.cld   switch   1")
        self.assertEqual(misses(m, "cpu_sp", {"phys.cld": "2"}), [("phys.cld", "2", [1])])
        self.assertEqual(misses(m, "cpu_sp", {"phys.cld": "1"}), [])
        # a lost default
        self.assertEqual(misses(mutant("key phys.skin  switch   0", "key phys.skin  switch   ?"), "cpu_sp",
                                {"phys.skin": "0"}), [("phys.skin", "0", [1])])
        # a quantity turned into a switch, and a switch into a quantity
        self.assertEqual(misses(mutant("key phys.radt  quantity 0", "key phys.radt  switch   0"), "cpu_sp",
                                {"phys.radt": "5"}), [("phys.radt", "5", [1])])
        self.assertEqual(misses(mutant("key phys.skin  switch   0", "key phys.skin  quantity 0"), "cpu_sp",
                                {"phys.skin": "1"}), [("phys.skin", "1", [1])])
        # a key made free
        self.assertEqual(misses(mutant("key phys.skin  switch   0", "key phys.skin  free     -"), "cpu_sp",
                                {"phys.skin": "7"}), [])


class Table(unittest.TestCase):
    """data/verified_options.txt and the suite."""

    @classmethod
    def setUpClass(cls):
        cls.runs = suite_runs()

    def setUp(self):
        self.table = vo.load_table()

    def test_current(self):
        with open(vo.TABLE, encoding="utf-8") as f:
            self.assertEqual(f.read(), vo.render(*vo.build_table()),
                             "data/verified_options.txt is out of date: run tools/verified_options.py")

    def test_every_fp32_suite_run_is_accepted(self):
        builds = {b for b, _, _ in self.runs}
        self.assertEqual(builds, set(vo.BUILDS))
        self.assertGreater(len(self.runs), 400)
        for build, name, doms in self.runs:
            self.assertEqual(vo.option_misses(self.table, build, doms), [], f"{name} ({build})")

    def test_every_row_is_needed(self):
        """Mutants of the table: without any one row, a suite run of the row's build is refused."""
        keys, rows = self.table
        self.assertEqual(sum(r[0] == "cpu_sp" for r in rows), sum(r[0] == "cuda_sp_id" for r in rows))
        seen = 0
        for i, row in enumerate(rows):
            # (a row of the fast build that the identity build has too is not needed: the fast build reads both)
            if row[0] == "cuda_fast" and ("cuda_sp_id",) + row[1:3] in {r[:3] for r in rows}:
                continue
            seen += 1
            m = (keys, rows[:i] + rows[i + 1:])
            refused = any(any(k == row[1] for k, _, _ in vo.option_misses(m, b, doms))
                          for b, _, doms in self.runs if b == row[0])
            self.assertTrue(refused, f"the table without {row} still accepts every {row[0]} run")
        self.assertGreaterEqual(seen, 2 * sum(r[0] == "cpu_sp" for r in rows))

    def test_rows_are_not_defaults(self):
        keys, rows = self.table
        for b, k, v, _ in rows:
            if k in keys and keys[k][1] is not None:
                self.assertNotEqual(v, keys[k][1], (b, k))
                self.assertEqual(v == "*", keys[k][0] == "quantity", (b, k))

    def test_fp32_refusals(self):
        """What no FP32 case runs is refused in the FP32 builds: the options the reviews named and the idealised
        cases; the values the cases run and the defaults are accepted."""
        t = self.table
        for b in ("cpu_sp", "cuda_sp_id"):
            for k, v in (("phys.kfeta_trigger", "3"), ("phys.opt_thcnd", "2"), ("phys.shadlen", "20000"),
                         ("phys.topo_wind", "1"), ("phys.opt_runsrf", "7"), ("phys.bl_mynn_closure", "2.7"),
                         ("run.case", "em_quarter_ss"), ("dyn.diff_6th_opt", "3"), ("phys.sst_skin", "2")):
                self.assertEqual(misses(t, b, {k: v}), [(k, v, [1])], (b, k))
            for k, v in (("phys.sst_skin", "1"), ("phys.tmn_update", "1"), ("phys.do_radar_ref", "1"),
                         ("phys.cldovrlp", "2"), ("phys.radt", "30"), ("run.case", "real"), ("phys.dveg", "4"),
                         ("dyn.diff_6th_opt", "0"), ("phys.usemonalb", "false"), ("phys.table_dir", "/anywhere")):
                self.assertEqual(misses(t, b, {k: v}), [], (b, k))
        # a nest's value counts on its domain
        self.assertEqual(misses(t, "cpu_sp", {"phys.radt": "30"}, {"phys.radt": "30", "phys.kfeta_trigger": "3"}),
                         [("phys.kfeta_trigger", "3", [2])])

    def test_unproven_list(self):
        un = vo.unproven()
        self.assertEqual(set(un), set(vo.BUILDS))
        ids = {(k, v) for k, v, _ in un["cuda_sp_id"]}
        self.assertEqual(ids, {(k, v) for k, v, _ in un["cpu_sp"]})
        self.assertIn(("phys.kfeta_trigger", "3"), ids)
        self.assertIn(("run.case", "em_quarter_ss"), ids)
        self.assertNotIn(("phys.sst_skin", "1"), ids)
        for k, v, _ in un["cpu_sp"]:
            self.assertNotEqual(misses(self.table, "cpu_sp", {k: "12345.5" if v == "*" else v}), [], (k, v))


NAMELIST = """
&time_control /
&domains time_step = 60, dx = 15000, dy = 15000 /
&physics mp_physics = 6, cu_physics = 1, bl_pbl_physics = 1, sf_sfclay_physics = 1, sf_surface_physics = 2,
         ra_lw_physics = 4, ra_sw_physics = 4, radt = 15{physics} /
&dynamics diff_opt = 1, km_opt = 4{dynamics} /
&bdy_control specified = .true. /
{more}
"""


class Translator(unittest.TestCase):
    def translate(self, physics="", dynamics="", more=""):
        t = tr.WrfTranslator(tr.parse_namelist(NAMELIST.format(physics=physics, dynamics=dynamics, more=more)))
        t.translate()
        self.assertEqual(t.errors, [])
        return t

    def test_proven_run_has_no_notice(self):
        t = self.translate()
        self.assertEqual(t.fp32_options, "")
        self.assertFalse(any("Verified option values" in n for n in t.notices), t.notices)

    def test_unproven_value_is_named(self):
        t = self.translate(physics=", kfeta_trigger = 3", dynamics=", moist_adv_opt = 4")
        self.assertIn("phys.kfeta_trigger = 3", t.fp32_options)
        self.assertIn("dyn.moist_adv_opt = 4", t.fp32_options)
        self.assertIn("an FP32 build's model stops on them unless &cppwrf allow_unverified = .true.", t.fp32_options)
        self.assertIn("the FP64 builds are not checked against this table", t.fp32_options)
        self.assertIn(t.fp32_options, t.notices)
        t = self.translate(physics=", kfeta_trigger = 3", more="&cppwrf allow_unverified = .true. /")
        self.assertIn("runs there because &cppwrf allow_unverified = .true.", t.fp32_options)


if __name__ == "__main__":
    unittest.main()
