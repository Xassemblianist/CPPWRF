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
sys.path.insert(0, os.path.join(REPO, "tests", "verify"))
import combo_cases_test as cc  # noqa: E402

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
# a real case's proven options (damp_opt 3; OPC (89_fp32_parity.py) runs its default 0 too)
P4 = {"dyn.damp_opt": "3", "dyn.diff_opt": "1", "dyn.km_opt": "4", "phys.bl_pbl_physics": "1"}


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
            if vo.canon(c.get("cppwrf.allow_unverified", "0")) == 1.0:
                ALLOW_UNVERIFIED.add(name)
            out.append((build, name, vo.domain_configs(c)))
    return out


ALLOW_UNVERIFIED = set()  # the FP32 runs with cppwrf.allow_unverified (suite_runs)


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
        # decimal numbers only, as the model's canon: hex, underscores, nan and inf are words
        for w in ("0x1", "1_0", "nan", "inf", "1e", "--1"):
            self.assertEqual(vo.canon(w), w)
        self.assertEqual(vo.canon("1E3"), 1000.0)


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
        self.assertEqual(k["fdda.dtramp_min"], ("signed", 0.0))            # the sign chooses the ramp's side
        self.assertEqual(k["dyn.hypsometric_opt"], ("switch", 2.0))        # DEFAULT_OVERRIDES
        self.assertEqual(k["phys.convtrans_avglen_m"], ("quantity", 30.0))
        self.assertEqual(k["domains.corral_dist"], ("quantity", 8.0))      # NEST_KEYS
        self.assertEqual(k["domains.track_level"], ("switch", 50000.0))
        self.assertEqual(k["domains.spec_bdy_width"], ("switch", 5.0))
        self.assertEqual(k["tracers.names"], ("word", None))
        self.assertEqual(k["time.step_to_output_time"], ("switch", 1.0))  # a logical, not a magnitude
        self.assertEqual(k["time.adaptation_domain"], ("switch", 1.0))

    def test_no_single_default(self):
        # two readers with different defaults (the real and the idealised cases), or a computed default
        for key in ("dyn.diff_opt", "phys.num_soil_layers", "phys.prec_acc_opt"):
            self.assertEqual(self.keys[key][1], None, key)

    def test_left_out(self):
        for key in vo.SELECTOR_KEYS + ("phys.table_dir", "diags.press_levels", "time.dt", "time.adaptive",
                                       "run.restart_file", "output.format", "fdda.obs_grid_id", "stoch.hrrr_cycling"):
            self.assertNotIn(key, self.keys, key)
        self.assertIn("phys.table_dir", vo._free_keys())
        self.assertIn("fdda.obs_grid_id", vo._free_keys())
        self.assertIn("stoch.hrrr_cycling", vo._free_keys())

    def test_every_key_has_a_class(self):
        self.assertGreater(len(self.keys), 300)
        for key, (cls, default) in self.keys.items():
            self.assertIn(cls, ("switch", "quantity", "signed", "word"), key)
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
             "d02.smooth_option": "1", "d02.auxhist23_interval": "15", "domains.d03_phys_radt": "2", "d03.feedback": "1",
             "domains.d03_feedback": "0", "d03.stoch.sppt": "1"}
        d1, d2, d3 = vo.domain_configs(c)
        self.assertEqual(d1, {"phys.radt": "10", "dyn.km_opt": "4"})
        self.assertEqual(d2, {"phys.radt": "5", "dyn.km_opt": "2", "time.time_step_sound": "6",
                              "time.target_cfl": "1.1", "fdda.grid_fdda": "1", "domains.feedback": "0",
                              "domains.smooth_option": "1"})
        # [d03] feedback holds over domains.d03_feedback (parse_nest_specs get_int_dom)
        self.assertEqual(d3, {"phys.radt": "2", "dyn.km_opt": "4", "domains.feedback": "1", "stoch.sppt": "1"})

    def test_d01_entries_and_nest_config(self):
        # [d01] / domains.d01_ entries reach domain 1 of a nested run (parse_nest_specs maps them for every domain)
        c = {"domains.max_dom": "2", "phys.radt": "10", "d01.phys_kfeta_trigger": "3", "domains.d01_km_opt": "2",
             "domains.spec_bdy_width": "6", "d02.corral_dist": "28", "d02.vortex_interval": "1"}
        d1, d2 = vo.domain_configs(c)
        self.assertEqual(d1, {"phys.radt": "10", "phys.kfeta_trigger": "3", "dyn.km_opt": "2"})
        self.assertEqual(d2, {"phys.radt": "10", "domains.spec_bdy_width": "6", "domains.corral_dist": "28",
                              "domains.vortex_interval": "1"})
        # one domain: [d01] entries are no nest's (the model reads the run's keys)
        self.assertEqual(vo.domain_configs({"phys.radt": "10", "d01.phys_radt": "5"}), [{"phys.radt": "10"}])
        # a nest's d0N.config file replaces the run's keys for that domain (Config::load of the file)
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False) as f:
            f.write("[phys]\nkfeta_trigger = 3\n")
        try:
            d1, d2 = vo.domain_configs({"domains.max_dom": "2", "phys.radt": "10", "d02.config": f.name})
        finally:
            os.unlink(f.name)
        self.assertEqual(d1, {"phys.radt": "10"})
        self.assertEqual(d2, {"phys.kfeta_trigger": "3"})

    def test_normalize(self):
        n = lambda c: vo.domain_configs(c)[0]  # noqa: E731
        self.assertEqual(n({"stoch.stoch_force_opt": "1", "stoch.stoch_vertstruc_opt": "1"}),
                         {"stoch.skebs": "1", "stoch.skebs_vertstruc": "1"})
        self.assertEqual(n({"stoch.stoch_force_opt": "0", "stoch.skebs": "1"}), {"stoch.skebs": "1"})
        self.assertEqual(n({"phys.prec_acc_dt": "30", "phys.prec_acc_opt": "1"}), {"phys.prec_acc_dt": "30"})
        self.assertEqual(n({"phys.prec_acc_opt": "false"}), {})
        self.assertEqual(n({"phys.prec_acc_opt": "1"}), {"phys.prec_acc_opt": "1"})  # no prec_acc_dt: not derived
        self.assertEqual(n({"tracers.names": " "}), {})

    def test_inert(self):
        self.assertTrue(vo.inert("dyn.km_opt", "1", {"dyn.diff_opt": "0"}))
        self.assertTrue(vo.inert("dyn.km_opt", "1", {}))                       # diff_opt's default 0
        self.assertFalse(vo.inert("dyn.km_opt", "1", {"dyn.khdif": "100"}))    # khdif > 0: diff_opt 1
        self.assertFalse(vo.inert("dyn.km_opt", "2", {"dyn.diff_opt": "0"}))   # the TKE fields
        self.assertTrue(vo.inert("domains.smooth_option", "0", {"domains.feedback": "0"}))  # no feedback, no smoother
        self.assertFalse(vo.inert("domains.smooth_option", "0", {}))                         # feedback's default 1
        self.assertFalse(vo.inert("dyn.km_opt", "1", {"dyn.diff_opt": "1"}))
        self.assertTrue(vo.inert("dyn.khdif", "100", {"dyn.diff_opt": "2", "dyn.km_opt": "2"}))
        self.assertFalse(vo.inert("dyn.khdif", "100", {"dyn.diff_opt": "1", "dyn.km_opt": "1"}))
        # kvdif: only the vertical diffusion without a PBL scheme reads it (diff_opt 1's, or diff_opt 2's with km_opt
        # 1's constant K)
        self.assertTrue(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "2", "dyn.km_opt": "2"}))
        self.assertTrue(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "0"}))
        self.assertFalse(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "1", "dyn.km_opt": "4"}))
        self.assertTrue(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "1", "dyn.km_opt": "4", "phys.bl_pbl_physics": "1"}))
        self.assertFalse(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "2", "dyn.km_opt": "1"}))
        self.assertTrue(vo.inert("dyn.kvdif", "1", {"dyn.diff_opt": "2", "dyn.km_opt": "1", "phys.bl_pbl_physics": "1"}))


class Rule(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.t = vo.parse_table(SMALL, "small")

    def test_parse(self):
        keys, rows = self.t
        self.assertEqual(keys["phys.cld"], ("switch", 2.0))
        self.assertEqual(keys["phys.len"], ("quantity", None))
        self.assertEqual(keys["phys.dir"], ("free", None))
        self.assertEqual(keys.sections, ("phys", "dyn", "fdda", "stoch", "diags"))
        self.assertEqual(rows[0], ("cpu_sp", "phys.skin", 1.0, "case_a"))
        self.assertEqual(rows[1], ("cpu_sp", "phys.radt", "*", "case_a"))
        for bad, why in (("cpu_sp phys.x 1\n", "a row is"), ("cpu_dp phys.x 1 c\n", "unknown build"),
                         ("key phys.x choice 1\n", "unknown class"), ("nodefault cpu_dp phys.x -\n", "unknown build")):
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
        # a table's free keys and sections are its own (another table parsed later changes nothing)
        other = vo.parse_table("sections phys\nkey phys.dir switch 0\n", "other")
        self.assertEqual(misses(t, "cpu_sp", {"phys.dir": "/x"}), [])
        self.assertEqual(misses(other, "cpu_sp", {"phys.dir": "/x"}), [("phys.dir", "/x", [1])])
        self.assertEqual(misses(other, "cpu_sp", {"dyn.x": "1"}), [])  # not a section of that table
        self.assertEqual(misses(vo.parse_table("key phys.a switch 0\n"), "cpu_sp", {"dyn.x": "1"}), [])

    def test_nodefault_inert_signed(self):
        t = vo.parse_table(SMALL + "key dyn.damp_opt switch 0\nkey dyn.km_opt switch 1\nkey dyn.diff_opt switch ?\n"
                           "key fdda.ramp signed 0\nnodefault cpu_sp dyn.damp_opt -\nnodefault cpu_sp dyn.km_opt -\n"
                           "cpu_sp dyn.damp_opt 3 case_a\ncpu_sp dyn.diff_opt 1 case_a\ncpu_sp dyn.km_opt 4 case_a\n"
                           "cpu_sp fdda.ramp * case_a\n", "nd")
        # the default of a nodefault key is refused, set or not; the rows' values pass
        self.assertEqual(misses(t, "cpu_sp", {}), [("dyn.damp_opt", "0", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "0"}), [("dyn.damp_opt", "0", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "3"}), [])
        self.assertEqual(misses(t, "cuda_sp_id", {}), [])  # another build's nodefault rows
        # km_opt 1 (its default) is inert without diffusion and refused with it
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "3", "dyn.diff_opt": "1"}), [("dyn.km_opt", "1", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "3", "dyn.diff_opt": "1", "dyn.km_opt": "4"}), [])
        # a signed quantity: * covers values above zero only
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "3", "fdda.ramp": "30"}), [])
        self.assertEqual(misses(t, "cpu_sp", {"dyn.damp_opt": "3", "fdda.ramp": "-30"}), [("fdda.ramp", "-30", [1])])
        self.assertFalse(any(vo.applies(b) for b in ("cpu_dp", "cuda_dp", "hip_dp")))

    def test_acts(self):
        t = vo.parse_table(SMALL + "key phys.mf switch 1\nnodefault cpu_sp phys.mf -\nnodefault cpu_sp phys.radt -\n"
                           "acts phys.mf phys.bl_pbl_physics=0 4\nacts phys.radt phys.ra_lw_physics=0 !0\n"
                           "acts phys.radt phys.ra_sw_physics=0 !0\ncpu_sp phys.mf 0 case_a\n", "acts")
        self.assertEqual(t[0].acts["phys.radt"], (("phys.ra_lw_physics", 0.0, (0.0,), False),
                                                  ("phys.ra_sw_physics", 0.0, (0.0,), False)))
        # a nodefault key's default is refused only where it acts; a value away from it is checked everywhere
        self.assertEqual(misses(t, "cpu_sp", {}), [])
        self.assertEqual(misses(t, "cpu_sp", {"phys.bl_pbl_physics": "4"}), [("phys.mf", "1", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.bl_pbl_physics": "4", "phys.mf": "0"}), [])
        self.assertEqual(misses(t, "cpu_sp", {"phys.mf": "2"}), [("phys.mf", "2", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.ra_sw_physics": "1"}), [("phys.radt", "0", [1])])
        self.assertEqual(misses(t, "cpu_sp", {"phys.ra_sw_physics": "1", "phys.radt": "10"}), [])
        self.assertEqual(misses(t, "cpu_sp", {"phys.ra_lw_physics": "0", "phys.ra_sw_physics": "0"}), [])
        # per domain: the nest with the scheme
        self.assertEqual(misses(t, "cpu_sp", {}, {"phys.bl_pbl_physics": "4"}), [("phys.mf", "1", [2])])
        for bad in ("acts phys.mf phys.bl_pbl_physics 4\n", "acts phys.mf =0 4\n", "acts phys.mf phys.x=0 !\n"):
            with self.assertRaisesRegex(ValueError, "an acts row"):
                vo.parse_table(bad, "bad")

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
        allowed = 0
        for build, name, doms in self.runs:
            miss = vo.option_misses(self.table, build, doms)
            if name in ALLOW_UNVERIFIED:
                # a case that runs its reference's unproven values with cppwrf.allow_unverified: only the keys its data
                # do not prove (DATA_ACTIVE / DATA_INERT)
                allowed += 1
                self.assertNotEqual(miss, [], f"{name} ({build}) needs no cppwrf.allow_unverified")
                for k, _, _ in miss:
                    self.assertTrue(vo.unproven_by_data(k, name, doms, self.table[0]), (name, k))
                continue
            self.assertEqual(miss, [], f"{name} ({build})")
        # real_{aer3,x4gl,myo2,lt1b}_fp32_{cpu,cuda_id}{,_1h}, real_{x4ob,x4od,x4oe}_fp32_{cpu,cuda_id}{,_6h},
        # real_vx2_fp32_{cpu,cuda_id}, real_{ads,adsc,adsh,adsm,n2s0}_fp32_{cpu,cuda_id}{,_1h} (min_time_step,
        # smooth_option 0), real_n2_fp32_1h
        self.assertEqual(allowed, 51)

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
                self.assertEqual(v in ("*", "-*"), keys[k][0] in ("quantity", "signed"), (b, k))

    def test_fp32_refusals(self):
        """What no FP32 case runs is refused in the FP32 builds: the options the reviews named and the idealised
        cases; the values the cases run and the defaults are accepted."""
        t = self.table
        for b in ("cpu_sp", "cuda_sp_id"):
            for k, v in (("dyn.smdiv", "0.2"), ("dyn.emdiv", "0.02"), ("phys.tofd_factor", "0.004"), ("phys.ifsnow", "0"),
                         ("phys.aer_opt", "3"), ("phys.bl_mynn_closure", "2.7"), ("dyn.diff_6th_opt", "3"),
                         ("phys.sst_skin", "2")):
                self.assertEqual(misses(t, b, {**P4, k: v}), [(k, v, [1])], (b, k))
            for k, v in (("phys.sst_skin", "1"), ("phys.tmn_update", "1"), ("phys.do_radar_ref", "1"),
                         ("phys.cldovrlp", "2"), ("phys.radt", "30"), ("run.case", "real"), ("phys.dveg", "4"),
                         ("dyn.diff_6th_opt", "0"), ("phys.usemonalb", "false"), ("phys.table_dir", "/anywhere"),
                         ("phys.kfeta_trigger", "3"), ("dyn.damp_opt", "0"), ("dyn.moist_adv_opt", "4"),
                         ("dyn.momentum_adv_opt", "3"), ("phys.opt_thcnd", "2"),
                         ("phys.swrad_scat", "2"), ("phys.topo_wind", "1"), ("phys.opt_runsrf", "7"),
                         ("dyn.damp_opt", "2"), ("dyn.top_lid", "1"),
                         # the last FP64-only values, FP32 cases since FP32 parity 3 (KTOFD, U4L, AER3)
                         ("phys.kim_tofd", "1"), ("phys.use_wudapt_lcz", "1")):
                self.assertEqual(misses(t, b, {**P4, k: v}), [], (b, k))
            # the idealized cases with the hybrid_opt and boundaries their FP32 cases run (PAIRED: test_paired)
            for k, v, bc in (("run.case", "em_quarter_ss", "periodic"), ("run.case", "em_squall2d_x", "open")):
                self.assertEqual(misses(t, b, {**P4, k: v, "dyn.hybrid_opt": "0", "domain.bc_x": bc}), [], (b, k))
            # the review's findings: values no FP32 case runs (km_opt 1 without khdif: its default 0 where it acts,
            # tracers' options, other boundary widths) are refused (the moving nests' since FP32 parity 3: MV2, VX2); damp_opt 2 and a ramp
            # before end_h (dtramp_min < 0) have FP32 cases since FP32 parity 2 (SQX, FDY)
            for extra, want in (({"dyn.km_opt": "1"}, ("dyn.khdif", "0")),
                                ({"tracers.names": "tr1"}, ("tracers.names", "tr1"))):
                self.assertIn(want + ([1],), misses(t, b, {**P4, **extra}), (b, extra))
            self.assertEqual(misses(t, b, {**P4, "fdda.dtramp_min": "30"}), [])
            self.assertEqual(misses(t, b, {**P4, "fdda.dtramp_min": "-30"}), [])
            d1, d2 = vo.domain_configs({**P4, "domains.max_dom": "2", "domains.track_level": "70000",
                                        "d02.corral_dist": "28", "d02.time_to_move": "2", "domains.blend_width": "6"})
            got = {k for k, _, _ in misses(t, b, d1, d2)}
            self.assertEqual(got, {"domains.blend_width"}, b)
            # the aliases and derived values of verified runs pass: stoch_force_opt / stoch_vertstruc_opt (skebs,
            # skebs_vertstruc), hrrr_cycling (no option value), prec_acc_opt with prec_acc_dt, the real cases'
            # hypsometric_opt and WRF's convtrans_avglen_m
            for extra in ({"stoch.stoch_force_opt": "1", "stoch.stoch_vertstruc_opt": "1"},
                          {"stoch.skebs": "1", "stoch.hrrr_cycling": "false"},
                          {"phys.prec_acc_dt": "30", "phys.prec_acc_opt": "1"},
                          {"dyn.hypsometric_opt": "2"}, {"phys.convtrans_avglen_m": "30"}):
                self.assertEqual(misses(t, b, vo.domain_configs({**P4, **extra})[0]), [], (b, extra))
        # a nest's value counts on its domain
        self.assertEqual(misses(t, "cpu_sp", {**P4, "phys.radt": "30"},
                                {**P4, "phys.radt": "30", "dyn.smdiv": "0.2"}),
                         [("dyn.smdiv", "0.2", [2])])

    def test_scheme_defaults_where_they_act(self):
        """A default credited only by cases where its scheme is off is refused where the scheme runs (REV181 H1), and
        the soil layers are the ones the model runs (H2)."""
        t = self.table
        cfg = lambda p, **kw: {**vc.configuration(p), **kw}  # noqa: E731
        drop = lambda c, *ks: {k: v for k, v in c.items() if k not in ks}  # noqa: E731
        for b in ("cpu_sp", "cuda_sp_id"):
            # the lake model's use_lakedepth at its default 1: the FP32 lake cases run 0 only (with the lake model
            # off its default counts nowhere)
            lk = cfg("configs/real_lk1_r8.ini")
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(drop(lk, "phys.use_lakedepth"))),
                             [("phys.use_lakedepth", "1", [1])], b)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(lk)), [], b)
            # QNSE's EDKF (mfshconv 1, its default) and without it: FP32 cases run both (OPJ, Q4)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(cfg("configs/real_q4m_r8.ini"))), [], b)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(cfg("configs/real_q4_r8.ini"))), [], b)
            # radiation every step (radt 0): refused; without radiation radt is no option of the run
            p4 = cfg("configs/real_p4_r8.ini")
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(drop(p4, "phys.radt"))),
                             [("phys.radt", "0", [1])], b)
            norad = {**drop(p4, "phys.radt"), "phys.ra_lw_physics": "0", "phys.ra_sw_physics": "0"}
            self.assertNotIn("phys.radt", [m[0] for m in vo.option_misses(t, b, vo.domain_configs(norad))], b)
            # observation nudging at the default of a nudging switch: refused; obs_ionf's default 1 has FP32 cases
            # since FP32 parity 2 (OBX, OBZ)
            ob = cfg("configs/real_ob1_r8.ini")
            got = {m[0] for m in vo.option_misses(t, b, vo.domain_configs(
                drop(ob, "fdda.obs_ionf", "fdda.obs_nudge_wind")))}
            self.assertEqual(got, {"fdda.obs_nudge_wind"}, b)
            # RUC: without num_soil_layers, or with 4 / 5 (replaced by 6), the model runs 6 layers, which an FP32
            # case runs since FP32 parity 2 (RUC6); the rule names the layers the model runs, not the configured ones
            ruc = cfg("configs/real_ruc4_r8.ini")
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(ruc)), [], b)
            for c in (drop(ruc, "phys.num_soil_layers"), {**ruc, "phys.num_soil_layers": "4"},
                      {**ruc, "phys.num_soil_layers": "5"}):
                self.assertEqual(vo.option_misses(t, b, vo.domain_configs(c)), [], b)
            nt = vo.parse_table(open(vo.TABLE).read().replace(f"{b:<10} phys.num_soil_layers          6", "#"))
            for c in (drop(ruc, "phys.num_soil_layers"), {**ruc, "phys.num_soil_layers": "4"}):
                self.assertEqual(vo.option_misses(nt, b, vo.domain_configs(c)), [("phys.num_soil_layers", "6", [1])])
        # cuda_fast has a 6-layer RUC case and a QNSE EDKF case
        self.assertEqual(vo.option_misses(t, "cuda_fast", vo.domain_configs(cfg("configs/real_q4m_r8.ini"))), [])
        self.assertEqual(vo.soil_layers({"phys.sf_surface_physics": "2", "phys.num_soil_layers": "9"}), "4")
        self.assertEqual(vo.soil_layers({"phys.sf_surface_physics": "3", "phys.num_soil_layers": "9"}), "9")
        self.assertEqual(vo.soil_layers({"phys.sf_surface_physics": "3"}), "6")
        self.assertEqual(vo.soil_layers({"phys.num_soil_layers": "4"}), "5")
        # every acts row names a key of the table and a controller the domains carry
        for k, rel in t[0].acts.items():
            self.assertIn(k, t[0], k)
            for ctl, *_ in (t for e in rel for t in vo._terms(e)):
                self.assertTrue(ctl in vo.SELECTOR_KEYS or vo._gated_key(ctl) or ctl in vo.RUN_CONTROLLERS, ctl)

    def test_paired(self):
        """PAIRED (PRETAG182 1.1-1.4): an idealized case's hybrid_opt, boundaries, tiles and restart, and lightning
        on a resumed run, are proven only as the FP32 cases run them; the real cases' values do not count for an
        idealized case. Each refusal is a pair miss; the cases' own configurations pass; a table without the pair row
        that a suite run needs refuses it (the rows are no decoration)."""
        t = self.table
        cfg = lambda p, **kw: {**vc.configuration(p), **kw}  # noqa: E731
        drop = lambda c, *ks: {k: v for k, v in c.items() if k not in ks}  # noqa: E731
        qss, grv = cfg("configs/wrf_quarter_ss.ini"), cfg("configs/wrf_grav2d_x.ini")
        lt1 = vc.configuration("configs/real_p4_r8.ini", ["phys.lightning_option=1", "phys.do_radar_ref=1"])
        for b in ("cpu_sp", "cuda_sp_id", "cuda_fast"):
            for c in (qss, grv, cfg("configs/wrf_squall2d_x.ini"), cfg("configs/wrf_hill2d_x.ini")):
                self.assertEqual(vo.option_misses(t, b, vo.domain_configs(c)), [], (b, c["run.case"]))
            # 1.1: hybrid_opt 2 (set, or the default without the key) on an idealized case
            for c in ({**qss, "dyn.hybrid_opt": "2"}, drop(qss, "dyn.hybrid_opt")):
                self.assertEqual(vo.option_misses(t, b, vo.domain_configs(c)),
                                 [("dyn.hybrid_opt", "2,run.case=em_quarter_ss", [1])], b)
            # ... and hybrid_opt 0 on a real-data case (only the idealized cases run 0 in FP32)
            self.assertEqual(misses(t, b, {**P4, "dyn.hybrid_opt": "0"}), [("dyn.hybrid_opt", "0,run.case=real", [1])])
            # 1.2: symmetric boundaries; open on a case whose FP32 case runs periodic
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs({**grv, "domain.bc_x": "symmetric"})),
                             [("domain.bc_x", "symmetric,run.case=em_grav2d_x", [1])], b)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs({**qss, "domain.bc_y": "open"})),
                             [("domain.bc_y", "open,run.case=em_quarter_ss", [1])], b)
            # a real-data case's boundaries are not looked at (skip real)
            self.assertEqual(misses(t, b, {**P4, "domain.bc_x": "symmetric"}), [], b)
            # 1.4: an idealized case decomposed or resumed (features from the configuration or given)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs({**grv, "run.tiles": "2x2"})),
                             [("feature.decomposed", "1,run.case=em_grav2d_x", [1])], b)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs({**grv, "run.restart_file": "r.nc"})),
                             [("feature.restart", "1,run.case=em_grav2d_x", [1])], b)
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs(grv, features={"decomposed"})),
                             [("feature.decomposed", "1,run.case=em_grav2d_x", [1])], b)
            # the real cases run tiled and resumed
            self.assertEqual(misses(t, b, {**P4, "feature.decomposed": "1", "feature.restart": "1"}), [], b)
            # 1.3: lightning resumed; cold, and a resumed run without lightning, pass
            self.assertEqual(vo.option_misses(t, b, vo.domain_configs({**lt1, "run.restart_file": "r.nc"})),
                             [("feature.restart", "1,phys.lightning_option=1", [1])], b)
            self.assertEqual([m for m in vo.option_misses(t, b, vo.domain_configs(lt1)) if m[0].startswith("feature")],
                             [], b)
        # a mutant table without the pair row of a suite run refuses that run
        txt = open(vo.TABLE).read()
        for row, c in (("dyn.hybrid_opt=0             run.case=em_grav2d_x", grv),
                       ("feature.restart=0            phys.lightning_option=1", lt1)):
            line = next(x for x in txt.splitlines() if x.startswith("pair cpu_sp") and row in x)
            nt = vo.parse_table(txt.replace(line + "\n", ""))
            self.assertNotEqual(vo.option_misses(nt, "cpu_sp", vo.domain_configs(c)), [], row)
        # parse / render round trip of the paired and pair rows
        keys, _ = vo.parse_table(txt)
        self.assertEqual(keys.paired, vo.PAIRED)
        self.assertEqual(keys.pairs, vo.build_table()[0].pairs)

    def test_unproven_list(self):
        un = vo.unproven()
        self.assertEqual(set(un), set(vo.BUILDS))
        ids = {(k, v) for k, v, _ in un["cuda_sp_id"]}
        self.assertEqual(ids, {(k, v) for k, v, _ in un["cpu_sp"]})
        # the last FP64-only values have FP32 cases since FP32 parity 3; five not: their cases' data do not reach
        # them (a mutant without the value passes: DATA_ACTIVE / DATA_INERT)
        for kv in (("phys.ifsnow", "0"), ("phys.aer_opt", "3"), ("phys.opt_gla", "2"),
                   ("domains.vortex_interval", "*"), ("domains.max_vortex_speed", "*")):
            self.assertIn(kv, ids)
        self.assertEqual(vo.DATA_ACTIVE["phys.ifsnow"], ())
        self.assertEqual(vo.DATA_ACTIVE["phys.opt_gla"], ())
        # RULES 15 (FP32PAR4): values whose cases ran without reaching their code; four have no code of their own
        # (aliases, never proven), opt_stc 3 no case whose snow reaches it; kvdif's default where kvdif acts (diff_opt
        # 1 without a PBL scheme or km_opt 1): no FP32 case
        for kv in (("phys.opt_stc", "3"), ("phys.opt_runsub", "6"), ("phys.opt_runsub", "7"),
                   ("phys.bl_mynn_mixscalars", "1"), ("phys.iccg_method", "2"), ("dyn.kvdif", "0")):
            self.assertIn(kv, ids)
        for k in ("phys.opt_runsub=6", "phys.opt_runsub=7", "phys.bl_mynn_mixscalars=1", "phys.iccg_method=2",
                  "phys.opt_stc=3"):
            self.assertEqual(vo.DATA_ACTIVE[k], ())
        # min_time_step and smooth_option 0: their cases run, but no mutant has failed them on their results (GitLab
        # 3184048343): unproven
        for kv in (("time.min_time_step", "*"), ("domains.smooth_option", "0")):
            self.assertIn(kv, ids)
        self.assertEqual(vo.DATA_ACTIVE["time.min_time_step"], ())
        self.assertEqual(vo.DATA_ACTIVE["domains.smooth_option=0"], ())
        # ... and the ones whose new cases reach them (each with a mutant failing the case)
        for kv in (("dyn.w_damping", "1"), ("dyn.w_crit_cfl", "*"), ("time.target_cfl", "*"),
                   ("time.target_hcfl", "*"),
                   ("dyn.scalar_adv_opt", "0"), ("dyn.scalar_adv_opt", "3"), ("dyn.scalar_adv_opt", "4"),
                   ("diags.p_lev_missing", "*"), ("fdda.dtramp_min", "*")):
            self.assertNotIn(kv, ids)
        for kv in (("phys.kim_tofd", "1"), ("phys.use_wudapt_lcz", "1"), ("fdda.obs_twindo", "0"),
                   ("domains.track_level", "70000"), ("domains.corral_dist", "*"), ("domains.time_to_move", "*")):
            self.assertNotIn(kv, ids)
        self.assertNotIn(("dyn.momentum_adv_opt", "3"), ids)
        self.assertNotIn(("run.case", "em_squall2d_x"), ids)
        self.assertNotIn(("run.case", "em_quarter_ss"), ids)
        self.assertNotIn(("phys.sst_skin", "1"), ids)
        for k, v, _ in un["cpu_sp"]:
            val = {"*": "12345.5", "-*": "-12345.5"}.get(v, v)
            # khdif: constant K; kvdif: constant K without a PBL scheme
            base = next(b for b in (P4, {**P4, "dyn.km_opt": "1"}, {**P4, "dyn.km_opt": "1", "phys.bl_pbl_physics": "0"})
                        if not vo.inert(k, val, {**b, k: val}))
            if not vo.acts(k, {**base, k: val}, self.table[0]):  # a default refused where the key acts: switch it on
                for ctl, _, values, inside in vo._terms(self.table[0].acts[k][0]):
                    off = next(str(x) for x in (1, 0, 2) if float(x) not in values)
                    base = {**base, ctl: vo.text(values[0]) if inside else off}
            self.assertIn(k, [m[0] for m in misses(self.table, "cpu_sp", {**base, k: val})], (k, v))


NAMELIST = """
&time_control /
&domains time_step = 60, dx = 15000, dy = 15000 /
&physics mp_physics = 6, cu_physics = 1, bl_pbl_physics = 1, sf_sfclay_physics = 1, sf_surface_physics = 2,
         ra_lw_physics = 4, ra_sw_physics = 4, radt = 15{physics} /
&dynamics diff_opt = 1, km_opt = {km_opt}, damp_opt = {damp_opt}{dynamics} /
&bdy_control specified = .true. /
{more}
"""


class ComboLegs(unittest.TestCase):
    """tools/verified_combos.py suite_legs: only what a case runs is evidence."""

    @classmethod
    def setUpClass(cls):
        cls.cases = vc._cases()[0]
        cls.legs = vc.suite_legs()[0]

    def test_resumed_dropin_gives_no_cold_leg(self):
        resumed = {c[0] for c in self.cases.CASES if c[2].startswith("dropin:") and
                   any(s.startswith("suite.dropin_link=") and "/wrfrst_" in s for s in c[3])}
        self.assertIn("dropin_m187knr_r8_fp64_cpu", resumed)
        expected = resumed - self.cases.GPU_OWED
        self.assertIn("dropin_m187knr_r8_fp64_cpu", expected)
        self.assertCountEqual([n for _, n, _, sets, _ in self.legs if n in resumed and vc._RST in sets], expected)
        cold = [n for _, n, _, sets, _ in self.legs if n in resumed and vc._RST not in sets]
        self.assertEqual(cold, [])

    def test_owed_gpu_cases_give_no_row(self):
        # a GPU case that no GPU has run: no leg, no row, and it runs with cppwrf.allow_unverified
        owed = self.cases.GPU_OWED
        expected = {f"dropin_m187{n}_r8_fp64_cuda" for n in
                    ("ksr", "in", "on", "os", "knr", "krr", "kxr", "kar", "kx", "tx", "txr", "tn")}
        expected.update(f"dropin_m187{n}_fp32_cuda_id" for n in ("myr", "mqr", "hlr", "ksr", "sv", "qs"))
        self.assertEqual(owed, expected)
        self.assertCountEqual([c[0] for c in self.cases.CASES if c[0] in owed], expected)
        self.assertEqual([n for _, n, *_ in self.legs if n in owed], [])
        self.assertEqual([r for r in vc.load_table() if r[3] in owed], [])
        for c in self.cases.CASES:
            if c[0] in owed:
                self.assertTrue(c[1].startswith("cuda") and "cppwrf.allow_unverified=true" in c[3], c[0])


class ComboCheck5(unittest.TestCase):
    """tests/verify/combo_cases_test.py check 5 (suite_option_failures) on model verdicts made from the Python rule
    (the model's list lines, as combo_cases check 6 compares them): the suite passes, and its mutants fail."""

    @classmethod
    def setUpClass(cls):
        cls.table = vo.load_table()
        cls.legs, missing = vc.suite_legs()
        assert not missing, missing
        cls.verdicts, cls.allow, cls.plain = [], [], []
        for i, (b, name, cfg, sets, _) in enumerate(cls.legs):
            c = cc._cfg(cfg, sets)
            miss = vo.option_misses(cls.table, b, vo.domain_configs(c)) if b in vo.BUILDS else []
            toks = " ".join(f"{k}={v}@{','.join(str(d) for d in ds)}" for k, v, ds in miss)
            cls.verdicts.append((not miss, f"{i} not verified: {b} options: {toks}" if miss else f"{i} verified"))
            if b in vo.BUILDS and vo.canon(c.get("cppwrf.allow_unverified", "0")) == 1.0:
                cls.allow.append(i)
            elif b in vo.BUILDS:
                cls.plain.append(i)

    def fails(self, verdicts):
        return cc.suite_option_failures(verdicts, self.legs, self.table)

    def test_suite_passes(self):
        bad, allowed = self.fails(self.verdicts)
        self.assertEqual(bad, [])
        self.assertEqual(allowed, 51)
        self.assertEqual(len(self.allow), 51)

    def test_allow_unverified_refused_for_an_extra_value(self):
        """Mutant (a): an allow_unverified run refused for one more value than option_misses lists."""
        for i in self.allow:
            v = list(self.verdicts)
            v[i] = (False, v[i][1] + " dyn.smdiv=0.2@1")
            bad, _ = self.fails(v)
            self.assertEqual(len(bad), 1, (self.legs[i][1], bad))
            self.assertIn("with cppwrf.allow_unverified", bad[0])

    def test_allow_unverified_accepted(self):
        """An allow_unverified run the model accepts: it needs no cppwrf.allow_unverified (or the model misses a value)."""
        v = list(self.verdicts)
        i = self.allow[0]
        v[i] = (True, f"{i} verified")
        self.assertEqual(len(self.fails(v)[0]), 1)

    def test_plain_run_refused(self):
        """Mutant (b): a run without cppwrf.allow_unverified refused (the first, the last and the AER2 / VX1 runs)."""
        picks = {self.plain[0], self.plain[-1]} | {i for i in self.plain
                                                    if self.legs[i][1] in ("real_aer2_fp32_cpu", "real_vx1_fp32_cpu")}
        self.assertGreaterEqual(len(picks), 4)
        for i in picks:
            b = self.legs[i][0]
            v = list(self.verdicts)
            v[i] = (False, f"{i} not verified: {b} options: dyn.smdiv=0.2@1")
            bad, _ = self.fails(v)
            self.assertEqual(len(bad), 1, (self.legs[i][1], bad))
            self.assertIn(f"options: {self.legs[i][1]} ({b}): ", bad[0])


class Translator(unittest.TestCase):
    def translate(self, physics="", dynamics="", more="", km_opt=4, damp_opt=3):
        t = tr.WrfTranslator(tr.parse_namelist(NAMELIST.format(physics=physics, dynamics=dynamics, more=more,
                                                               km_opt=km_opt, damp_opt=damp_opt)))
        t.translate()
        self.assertEqual(t.errors, [])
        return t

    def test_proven_run_has_no_notice(self):
        t = self.translate()
        self.assertEqual(t.fp32_options, "")
        self.assertFalse(any("Verified option values" in n for n in t.notices), t.notices)

    def test_unproven_value_is_named(self):
        t = self.translate(dynamics=", smdiv = 0.2")
        self.assertIn("dyn.smdiv = 0.2", t.fp32_options)
        self.assertIn("an FP32 build's model stops on them unless &cppwrf allow_unverified = .true.", t.fp32_options)
        self.assertIn("the FP64 builds are not checked against this table", t.fp32_options)
        self.assertIn(t.fp32_options, t.notices)
        t = self.translate(dynamics=", smdiv = 0.2", more="&cppwrf allow_unverified = .true. /")
        self.assertIn("runs there because &cppwrf allow_unverified = .true.", t.fp32_options)

    def test_review_cases(self):
        # prec_acc_dt (OPB's): the translator writes prec_acc_opt = 1, the derived value: no notice
        self.assertEqual(self.translate(physics=", prec_acc_dt = 30").fp32_options, "")
        # SKEBS through WRF's alias, with hrrr_cycling = .false. on a fresh run: no notice
        t = self.translate(more="&stoch stoch_force_opt = 1, stoch_vertstruc_opt = 1, hrrr_cycling = .false. /")
        self.assertEqual(t.fp32_options, "")
        # damp_opt 0 and constant K with khdif (km_opt 1: QSS, OPC of 89_fp32_parity.py) pass; km_opt 1 without khdif
        # (its default 0 where it acts, which no FP32 case runs) is named
        self.assertEqual(self.translate(damp_opt=0).fp32_options, "")
        self.assertEqual(self.translate(km_opt=1, dynamics=", khdif = 100").fp32_options, "")
        self.assertIn("dyn.khdif = 0", self.translate(km_opt=1).fp32_options)


if __name__ == "__main__":
    unittest.main()
