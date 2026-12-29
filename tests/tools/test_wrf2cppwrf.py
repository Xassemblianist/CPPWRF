#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/wrf2cppwrf.py namelist translator.

Tests:
1. Pure Python Fortran namelist tokenizer and parser.
2. Translation and key-by-key comparison against CPPWRF reference configs.
3. Multiple domains detection and warning emission.
4. Error detection on unsupported physics/dynamics options.
5. 2-step model execution under tools/heavy.sh.

The tests of WRF reference runs read ${CPPWRF_WRF_RUNS} and ${CPPWRF_WRF_REF} (defaults as tests/verify/wrf_suite.py:
~/wrf_real480, ~/wrf_ref480) and skip when the files are missing; the model runs also need $CPPWRF_BIN.
"""

import os
import re
import subprocess
import sys
import tempfile
import unittest

# set in the environment: the configurations and the model read ${CPPWRF_WRF_RUNS}
os.environ.setdefault("CPPWRF_WRF_RUNS", os.path.expanduser("~/wrf_real480"))
os.environ.setdefault("CPPWRF_WRF_REF", os.path.expanduser("~/wrf_ref480"))


def wrf_runs_path(rel: str) -> str:
    """Path of a WRF reference run file under ${CPPWRF_WRF_RUNS}."""
    return os.path.join(os.environ["CPPWRF_WRF_RUNS"], rel)


def wrf_ref_path(rel: str) -> str:
    """Path of a WRF ideal-case run file under ${CPPWRF_WRF_REF}."""
    return os.path.join(os.environ["CPPWRF_WRF_REF"], rel)

from typing import Any, Dict, List, Optional

# Add workspace to path
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_ROOT)

from tools.wrf2cppwrf import parse_namelist, WrfTranslator, NamelistParseError


CORE_PHYSICS = ("mp_physics", "cu_physics", "ra_lw_physics", "ra_sw_physics", "bl_pbl_physics", "sf_sfclay_physics",
                "sf_surface_physics")


def complete(text: str) -> str:
    """The options a test namelist leaves out and wrf.exe needs: without a physics_suite the seven physics options
    (Registry default -1: wrf.exe stops), diff_opt and km_opt (check_a_mundo stops without them), dx / dy (Registry
    default 200 m: the real case's time-step check and input_wrf's DX check stop wrf.exe). They get WRF's no-physics,
    no-diffusion values, every domain's entry, and 15 km."""
    m = re.search(r"\bmax_dom\s*=\s*(\d+)", text)
    n = int(m.group(1)) if m else 1
    adds = {"physics": [] if "physics_suite" in text else [f"{k} = {n}*0" for k in CORE_PHYSICS
                                                            if not re.search(rf"\b{k}\s*=", text)],
            "dynamics": [f"{k} = {v}" for k, v in (("diff_opt", 0), ("km_opt", 1)) if not re.search(rf"\b{k}\s*=", text)],
            "domains": [f"{k} = 15000" for k in ("dx", "dy") if not re.search(rf"\b{k}\s*=", text)]}
    for grp, items in adds.items():
        if not items:
            continue
        g = re.search(rf"&{grp}\b", text, re.I)
        if g:
            text = text[:g.end()] + " " + ", ".join(items) + "," + text[g.end():]
        else:
            text += f"\n&{grp} " + ", ".join(items) + " /\n"
    return text


def real_case(text: str) -> str:
    """A real-case namelist: domain 1 needs specified = .true. (Registry default .false.; with no condition on a
    side wrf.exe stops in share/module_bc.F boundary_condition_check, and the translator asks for --case); the
    options complete() adds."""
    return complete(text) + "\n&bdy_control specified = .true. /\n"


# real-case keys of the translation that wrf.exe checks against the input file: (namelist group, key, Registry
# default; None: written only when the namelist has it)
REAL_INPUT_CHECKS = {
    ("real", "p_top_requested"): ("domains", "p_top_requested", 5000.0),
    ("real", "iso_temp"): ("dynamics", "iso_temp", 200.0),
    ("real", "dx"): ("domains", "dx", 200.0),
    ("real", "dy"): ("domains", "dy", 200.0),
    ("dyn", "hybrid_opt"): ("dynamics", "hybrid_opt", 2),
    ("real", "e_we"): ("domains", "e_we", 32),
    ("real", "e_sn"): ("domains", "e_sn", 32),
    ("real", "e_vert"): ("domains", "e_vert", 31),
    ("real", "num_land_cat"): ("physics", "num_land_cat", 21),
}


def load_ini_dict(path_or_text: str, is_text: bool = False) -> dict:
    """Parse INI file or text into a dict of {section: {key: value}}."""
    sections = {}
    cur_sec = None
    if is_text:
        lines = path_or_text.splitlines()
    else:
        with open(path_or_text) as f:
            lines = f.readlines()
    for line in lines:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("[") and line.endswith("]"):
            cur_sec = line[1:-1]
            sections[cur_sec] = {}
        elif "=" in line and cur_sec:
            k, v = line.split("=", 1)
            sections[cur_sec][k.strip()] = v.strip()
    return sections


class TestNamelistParser(unittest.TestCase):
    """Test suite for the f90nml-free Fortran namelist parser."""

    def test_basic_parsing(self):
        text = """
        &time_control
         run_days = 0,
         run_hours = 1,
         restart = .false.,
         debug_level = 0
        /
        &domains
         time_step = 60,
         dx = 15000,
         dy = 15000.0,
        /
        """
        nml = parse_namelist(text)
        self.assertIn("time_control", nml)
        self.assertIn("domains", nml)
        self.assertEqual(nml["time_control"]["run_days"], [0])
        self.assertEqual(nml["time_control"]["run_hours"], [1])
        self.assertEqual(nml["time_control"]["restart"], [False])
        self.assertEqual(nml["domains"]["time_step"], [60])
        self.assertEqual(nml["domains"]["dx"], [15000])
        self.assertEqual(nml["domains"]["dy"], [15000.0])

    def test_comments_and_whitespace(self):
        text = """
        ! Top-level comment
        &time_control ! inline comment
         run_days = 2, ! days
         ! full line comment in group
         run_hours = 12
        /
        """
        nml = parse_namelist(text)
        self.assertEqual(nml["time_control"]["run_days"], [2])
        self.assertEqual(nml["time_control"]["run_hours"], [12])

    def test_string_literals(self):
        text = '''
        &io
         filename = 'my_file.nc',
         msg = "Hello, world!",
         nested_quotes = 'It''s fine'
        /
        '''
        nml = parse_namelist(text)
        self.assertEqual(nml["io"]["filename"], ["my_file.nc"])
        self.assertEqual(nml["io"]["msg"], ["Hello, world!"])
        self.assertEqual(nml["io"]["nested_quotes"], ["It's fine"])

    def test_booleans(self):
        text = """
        &flags
         b1 = .true.,
         b2 = .FALSE.,
         b3 = .t.,
         b4 = .f.,
         b5 = T,
         b6 = F
        /
        """
        nml = parse_namelist(text)
        grp = nml["flags"]
        self.assertEqual(grp["b1"], [True])
        self.assertEqual(grp["b2"], [False])
        self.assertEqual(grp["b3"], [True])
        self.assertEqual(grp["b4"], [False])
        self.assertEqual(grp["b5"], [True])
        self.assertEqual(grp["b6"], [False])

    def test_repetition_syntax(self):
        text = """
        &dynamics
         diff_opt = 3*0,
         factors = 2*0.12, 1.0
        /
        """
        nml = parse_namelist(text)
        self.assertEqual(nml["dynamics"]["diff_opt"], [0, 0, 0])
        self.assertEqual(nml["dynamics"]["factors"], [0.12, 0.12, 1.0])

    def test_scientific_notation_and_fortran_d(self):
        text = """
        &floats
         a = 1.0d-4,
         b = 2.5D+02,
         c = 5000.,
         d = .12,
         e = -1.5e-3
        /
        """
        nml = parse_namelist(text)
        grp = nml["floats"]
        self.assertAlmostEqual(grp["a"][0], 1.0e-4)
        self.assertAlmostEqual(grp["b"][0], 250.0)
        self.assertAlmostEqual(grp["c"][0], 5000.0)
        self.assertAlmostEqual(grp["d"][0], 0.12)
        self.assertAlmostEqual(grp["e"][0], -1.5e-3)

    def test_multiple_domains_translation(self):
        text = """
        &time_control
         run_hours = 1,
         history_interval = 10, 10, 10,
         input_from_file = .true., .true., .true.
        /
        &domains
         time_step = 60,
         max_dom = 3,
         e_we = 120, 121, 91,
         e_sn = 90, 91, 61,
         e_vert = 45, 45, 45,
         dx = 15000, 5000, 1000,
         dy = 15000, 5000, 1000,
         parent_id = 0, 1, 2,
         i_parent_start = 1, 40, 30,
         j_parent_start = 1, 30, 20,
         parent_grid_ratio = 1, 3, 5,
         parent_time_step_ratio = 1, 3, 5,
         feedback = 1,
         smooth_option = 2
        /
        &dynamics
         khdif = 0, 0, 10,
         kvdif = 0, 0, 5
        /
        &bdy_control
         specified = .true., .false., .false.,
         nested = .false., .true., .true.
        /
        """
        nml = parse_namelist(complete(text))
        translator = WrfTranslator(nml)
        gen = translator.translate()
        self.assertEqual(translator.errors, [])
        self.assertEqual(translator.warnings, [])
        self.assertEqual(gen["domains"]["max_dom"], 3)
        self.assertEqual(gen["domains"]["feedback"], 1)
        self.assertEqual(gen["domains"]["smooth_option"], 2)
        self.assertEqual(gen["domains"]["i_parent_start"], 40)
        self.assertEqual(gen["domains"]["j_parent_start"], 30)
        self.assertEqual(gen["domains"]["parent_grid_ratio"], 3)
        self.assertEqual(gen["domains"]["parent_time_step_ratio"], 3)
        self.assertEqual(gen["d02"]["wrfinput"], "wrfinput_d02")
        # no [d0N] dt: the model takes the parent's dt / parent_time_step_ratio (20 s, 4 s) as WRF does and
        # refuses another value (src/cases/nest_driver.cpp); the history intervals below are in those steps
        self.assertNotIn("dt", gen["d02"])
        self.assertEqual(gen["d02"]["out_interval"], 30)
        self.assertEqual(gen["d02"]["diag_interval"], 30)
        self.assertEqual(gen["d03"]["parent_id"], 2)
        self.assertEqual(gen["d03"]["i_parent_start"], 30)
        self.assertEqual(gen["d03"]["j_parent_start"], 20)
        self.assertEqual(gen["d03"]["parent_grid_ratio"], 5)
        self.assertEqual(gen["d03"]["parent_time_step_ratio"], 5)
        self.assertEqual(gen["d03"]["wrfinput"], "wrfinput_d03")
        self.assertNotIn("dt", gen["d03"])
        self.assertEqual(gen["d03"]["out_interval"], 150)
        self.assertEqual(gen["d03"]["diag_interval"], 150)
        self.assertEqual(gen["d03"]["khdif"], 10)
        self.assertEqual(gen["d03"]["kvdif"], 5)


class TestRealCasesReproduction(unittest.TestCase):
    """Test suite comparing generated INI against configs/real_*.ini key by key."""

    def _compare_configs(self, nml_rel_path: str, ref_ini_rel_path: str,
                          ignore_keys: Optional[dict] = None, sections: Optional[tuple] = None):
        nml_path = wrf_runs_path(nml_rel_path)
        ref_path = os.path.join(REPO_ROOT, ref_ini_rel_path)
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")
        if not os.path.exists(ref_path):
            self.skipTest(f"Reference INI not found: {ref_path}")

        with open(nml_path) as f:
            nml = parse_namelist(f.read())
        translator = WrfTranslator(nml, namelist_path=nml_path)
        gen = translator.translate()
        ref = load_ini_dict(ref_path)
        self.assertEqual(translator.errors, [])

        ignore_keys = {s: set(keys) for s, keys in (ignore_keys or {}).items()}
        if gen["run"]["case"] == "real":
            # namelist values the model checks against wrfinput_d01 as wrf.exe does (start_em.F, input_wrf.F stop
            # when they differ): the namelist's value or the Registry default; the hand-written configs leave them
            # to the input file
            for (sec, key), (grp, nkey, default) in REAL_INPUT_CHECKS.items():
                nvals = nml.get(grp, {}).get(nkey)
                if not nvals and default is None:
                    self.assertNotIn(key, gen.get(sec, {}), f"[{sec}].{key}")
                    continue
                self.assertEqual(float(gen[sec][key]), float(nvals[0] if nvals else default), f"[{sec}].{key}")
                if key not in ref.get(sec, {}):
                    ignore_keys.setdefault(sec, set()).add(key)
        # WRF writes wrfrst files every restart_interval minutes whatever restart is; a hand-written config of a run
        # that ends before the first restart time has no [restart]
        rst = nml.get("time_control", {}).get("restart_interval", [0])[0]
        if rst > 0 and "restart" not in ref:
            self.assertLess(gen["run"]["run_time"], rst * 60)
            self.assertEqual(gen.pop("restart"), {"interval": rst * 60})

        all_secs = sorted(set(list(gen.keys()) + list(ref.keys())))
        if sections:  # only these sections (the hand-written configs add run/output settings)
            all_secs = [x for x in all_secs if x in sections]
        for s in all_secs:
            self.assertIn(s, gen, f"[{s}] missing in generated config")
            self.assertIn(s, ref, f"[{s}] extra in generated config")

            all_keys = sorted(set(list(gen[s].keys()) + list(ref[s].keys())))
            for k in all_keys:
                if ignore_keys and s in ignore_keys and k in ignore_keys[s]:
                    continue
                if sections and (k not in ref[s] or k not in gen[s]):
                    continue  # default values written by one side only
                self.assertIn(k, gen[s], f"[{s}].{k} missing in generated config")
                self.assertIn(k, ref[s], f"[{s}].{k} extra in generated config")

                # Compare normalized string values (treating '20' and '20.0' as equal)
                gv = str(gen[s][k]).replace(" ", "")
                rv = str(ref[s][k]).replace(" ", "")
                if gv != rv and (gv.endswith(".0") or rv.endswith(".0")):
                    try:
                        if float(gv) == float(rv):
                            gv = rv
                    except ValueError:
                        pass
                self.assertEqual(gv, rv, f"[{s}].{k} mismatch: generated '{gen[s][k]}' vs ref '{ref[s][k]}'")

    def test_real_r0_key_by_key(self):
        self._compare_configs("run_R0_r8/namelist.input", "configs/real_r0.ini")

    def test_real_r1_key_by_key(self):
        self._compare_configs("run_R1_r8/namelist.input", "configs/real_r1.ini")

    def test_real_r2_key_by_key(self):
        self._compare_configs("run_R2/namelist.input", "configs/real_r2.ini")

    def test_real_r3_key_by_key(self):
        self._compare_configs("run_R3/namelist.input", "configs/real_r3.ini")

    def test_real_mp6_key_by_key(self):
        self._compare_configs("run_mp6/namelist.input", "configs/real_mp6.ini")

    def test_real_p1_key_by_key(self):
        self._compare_configs("run_P1_r8/steps/namelist.input", "configs/real_p1_r8.ini", sections=("phys", "dyn"))

    def test_real_p2_key_by_key(self):
        self._compare_configs("run_P2_r8/steps/namelist.input", "configs/real_p2_r8.ini", sections=("phys", "dyn"))

    def test_real_p3_key_by_key(self):
        self._compare_configs("run_P3_r8/steps/namelist.input", "configs/real_p3_r8.ini", sections=("phys", "dyn"))

    def test_real_p8_key_by_key(self):
        self._compare_configs("run_P8_r8/steps/namelist.input", "configs/real_p8_r8.ini", sections=("phys", "dyn"))

    def test_real_n1_key_by_key(self):
        self._compare_configs("run_N1/namelist.input", "configs/real_n1.ini", sections=("domains", "d02"))

    def test_real_n2_key_by_key(self):
        self._compare_configs("run_N2/namelist.input", "configs/real_n2.ini", sections=("domains", "d02"))

    def test_real_n1_steps_key_by_key(self):
        self._compare_configs("run_N1_r8/steps/namelist.input", "configs/real_n1_steps.ini", sections=("domains", "d02"))

    def test_real_n2_steps_key_by_key(self):
        self._compare_configs("run_N2_r8/steps/namelist.input", "configs/real_n2_steps.ini", sections=("domains", "d02"))

    def test_real_p4_diff_opt_mapped(self):
        # run_P4 namelist specifies diff_opt = 1, km_opt = 4
        nml_path = wrf_runs_path("run_P4/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")
        with open(nml_path) as f:
            nml = parse_namelist(f.read())
        t = WrfTranslator(nml, namelist_path=nml_path)
        gen = t.translate()
        self.assertEqual(gen["dyn"].get("diff_opt"), 1)
        self.assertEqual(gen["dyn"].get("km_opt"), 4)
        self.assertEqual(gen["phys"].get("mp_physics"), 6)


class TestIdealCases(unittest.TestCase):
    """Test suite for ideal cases translation."""

    def test_hill2d_mapping(self):
        nml_path = wrf_ref_path("run_hill_p0/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")
        with open(nml_path) as f:
            nml = parse_namelist(f.read())
        t = WrfTranslator(nml, namelist_path=nml_path)
        gen = t.translate()
        self.assertEqual(gen["run"]["case"], "em_hill2d_x")
        self.assertEqual(gen["domain"]["nx"], 201)
        self.assertEqual(gen["domain"]["ny"], 1)
        self.assertEqual(gen["domain"]["nz"], 40)
        self.assertEqual(gen["domain"]["dx"], 2000)
        self.assertEqual(gen["time"]["dt"], 20)
        self.assertEqual(gen["time"]["time_step_sound"], 6)

    def test_quarter_ss_mapping(self):
        nml_path = wrf_ref_path("run_qss/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")
        with open(nml_path) as f:
            nml = parse_namelist(f.read())
        t = WrfTranslator(nml, namelist_path=nml_path)
        gen = t.translate()
        self.assertEqual(gen["run"]["case"], "em_quarter_ss")
        self.assertEqual(gen["domain"]["nx"], 41)
        self.assertEqual(gen["domain"]["ny"], 41)
        self.assertEqual(gen["domain"]["nz"], 40)
        self.assertEqual(gen["time"]["dt"], 12)
        self.assertEqual(gen["time"]["time_step_sound"], 6)

    def test_straka_mapping(self):
        nml_path = wrf_ref_path("run_straka_d1/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")
        with open(nml_path) as f:
            nml = parse_namelist(f.read())
        t = WrfTranslator(nml, namelist_path=nml_path)
        gen = t.translate()
        self.assertEqual(gen["run"]["case"], "em_grav2d_x")
        self.assertEqual(gen["domain"]["nx"], 512)
        self.assertEqual(gen["domain"]["ny"], 1)
        self.assertEqual(gen["domain"]["nz"], 64)
        self.assertEqual(gen["time"]["dt"], 1)
        self.assertEqual(gen["time"]["time_step_sound"], 6)

    def test_wrf_ideal_case_names_and_keys(self):
        # Every WRF ideal_case that CPPWRF ports maps to the src/cases/wrf_ideal.cpp case name; the
        # sounding is the input_sounding next to the namelist; hybrid_opt = 0 is kept (the model's
        # default is 2); open_xs/open_xe give bc_x = open.
        tmp = tempfile.mkdtemp()
        nml_path = os.path.join(tmp, "namelist.input")
        expected = {1: "em_hill2d_x", 2: "em_quarter_ss", 4: "em_squall2d_x", 5: "em_squall2d_y", 6: "em_grav2d_x"}
        for ideal_case, name in expected.items():
            text = f"""
            &time_control run_minutes = 10 /
            &domains time_step = 3, e_we = 202, e_sn = 3, e_vert = 81, dx = 250, dy = 250, ztop = 20000 /
            &dynamics hybrid_opt = 0 /
            &bdy_control periodic_x = .false., open_xs = .true., open_xe = .true., periodic_y = .true. /
            &ideal ideal_case = {ideal_case} /
            """
            t = WrfTranslator(parse_namelist(complete(text)), namelist_path=nml_path)
            gen = t.translate()
            self.assertEqual(t.errors, [], msg=f"ideal_case = {ideal_case}")
            self.assertEqual(gen["run"]["case"], name)
            self.assertEqual(gen["case"]["sounding_file"], os.path.join(tmp, "input_sounding"))
            self.assertEqual(gen["dyn"]["hybrid_opt"], 0)
            self.assertEqual(gen["domain"]["bc_x"], "open")
            self.assertEqual(gen["domain"]["dy"], 250)
            # no damp_opt in the namelist: WRF's Registry default 3 (the model's own default is 0)
            self.assertEqual(gen["dyn"]["damp_opt"], 3)


class TestValidationAndWarnings(unittest.TestCase):
    """Test error and warning detection on unsupported/deviating options."""

    def test_unsupported_mp_physics(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &physics mp_physics = 15 /
        &dynamics /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        t.translate()
        self.assertTrue(any("mp_physics = 15" in e for e in t.errors), t.errors)

    def test_unsupported_diff_opt(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &dynamics diff_opt = 3 /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        t.translate()
        self.assertTrue(any("diff_opt = 3" in e for e in t.errors), t.errors)

    def test_hydrostatic_error(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &dynamics non_hydrostatic = .false. /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        t.translate()
        self.assertTrue(any("non_hydrostatic = .false." in e for e in t.errors))

    def test_noahmp_mapping(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &physics sf_sfclay_physics = 1, sf_surface_physics = 4, bl_pbl_physics = 1 /
        &noah_mp dveg = 4, opt_runsrf = 3, opt_runsub = 3 /
        &dynamics /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        gen = t.translate()
        self.assertEqual(t.warnings, [])
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["phys"]["sf_surface_physics"], 4)
        self.assertEqual(gen["phys"]["num_soil_layers"], 4)
        self.assertEqual(gen["phys"]["dveg"], 4)
        self.assertEqual(gen["phys"]["opt_runsrf"], 3)
        self.assertEqual(gen["phys"]["opt_runsub"], 3)

    def test_noahmp_option_values(self):
        # the Noah-MP option values of WRF 4.8.0 that are ported pass through; the others are errors
        def run(nmp):
            text = f"""
            &time_control /
            &domains time_step = 60 /
            &physics sf_sfclay_physics = 1, sf_surface_physics = 4, bl_pbl_physics = 1 /
            &noah_mp {nmp} /
            &dynamics /
            """
            t = WrfTranslator(parse_namelist(real_case(text)))
            return t, t.translate()
        ok = ("dveg = 2, opt_crs = 2, opt_btr = 3, opt_runsrf = 7, opt_runsub = 7, opt_sfc = 2, opt_frz = 2, "
              "opt_inf = 2, opt_rad = 1, opt_alb = 1, opt_snf = 5, opt_tbot = 1, opt_stc = 3, opt_gla = 2, "
              "opt_rsf = 4, opt_tksno = 5, opt_compact = 1, opt_scf = 2, opt_wetland = 1, soiltstep = 180.")
        t, gen = run(ok)
        self.assertEqual(t.errors, [])
        for k, v in (("dveg", 2), ("opt_runsrf", 7), ("opt_snf", 5), ("opt_scf", 2), ("opt_wetland", 1)):
            self.assertEqual(gen["phys"][k], v)
        for bad in ("dveg = 10", "opt_runsrf = 8, opt_runsub = 8", "opt_runsrf = 5, opt_runsub = 5",
                    "opt_infdv = 1", "opt_alb = 3", "opt_soil = 2", "opt_crop = 1", "opt_irr = 1",
                    "opt_tdrn = 1", "opt_wetland = 2", "opt_scf = 3"):
            t, _ = run(bad)
            self.assertTrue(any("Noah-MP" in e and bad.split()[0] in e for e in t.errors), (bad, t.errors))

    def test_extended_physics_options_mapping(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &physics
         mp_physics = 6,
         mp_tend_lim = 5.0,
         hail_opt = 1,
         use_mp_re = 0,
         sf_sfclay_physics = 1,
         sf_surface_physics = 2,
         num_soil_layers = 4,
         bl_pbl_physics = 1,
         ysu_topdown_pblmix = 0,
         cu_physics = 3,
         ishallow = 1,
         clos_choice = 2,
         kfeta_trigger = 3,
         convtrans_avglen_m = 45.0,
         ra_lw_physics = 4,
         ra_sw_physics = 4,
         radt = 10,
         icloud = 0,
         cldovrlp = 4,
         idcor = 1,
         o3input = 0,
         ghg_input = 0,
         aer_opt = 0,
         rdmaxalb = .false.,
         opt_thcnd = 2,
         kim_tofd = .true.,
         tofd_factor = 0.005
        /
        &dynamics /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        gen = t.translate()
        self.assertEqual(t.errors, [])
        p = gen["phys"]
        self.assertEqual(p["mp_tend_lim"], 5.0)
        self.assertEqual(p["hail_opt"], 1)
        self.assertEqual(p["use_mp_re"], 0)
        self.assertEqual(p["num_soil_layers"], 4)
        self.assertEqual(p["ysu_topdown_pblmix"], 0)
        self.assertEqual(p["ishallow"], 1)
        self.assertEqual(p["clos_choice"], 2)
        self.assertEqual(p["kfeta_trigger"], 3)
        self.assertEqual(p["convtrans_avglen_m"], 45.0)
        self.assertEqual(p["icloud"], 0)
        self.assertEqual(p["cldovrlp"], 4)
        self.assertEqual(p["idcor"], 1)
        self.assertEqual(p["o3input"], 0)
        self.assertEqual(p["ghg_input"], 0)
        self.assertEqual(p["rdmaxalb"], False)
        self.assertEqual(p["opt_thcnd"], 2)
        self.assertEqual(p["kim_tofd"], True)
        self.assertEqual(p["tofd_factor"], 0.005)

    def test_do_radar_ref(self):
        # do_radar_ref 1: REFL_10CM of WSM6 and Thompson at history steps; 0 (default) is not written; other values
        # are rejected
        def translate(value):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = 6, do_radar_ref = {value} /
            &dynamics /
            """)))
            return t, t.translate()
        t, gen = translate(1)
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["phys"]["do_radar_ref"], 1)
        t, gen = translate(0)
        self.assertEqual(t.errors, [])
        self.assertNotIn("do_radar_ref", gen["phys"])
        t, _ = translate(2)
        self.assertTrue(any("do_radar_ref = 2 is not supported" in e for e in t.errors), t.errors)

    def test_usemonalb_rdlai2d(self):
        # usemonalb: landuse_init for every LSM; rdlai2d: Noah only (Noah-MP and no LSM ignore it)
        def phys(extra):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics {extra} /
            &dynamics /
            """)))
            gen = t.translate()
            self.assertEqual(t.errors, [], extra)
            return gen.get("phys", {})
        p = phys("sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1, usemonalb = .true., rdlai2d = .true.")
        self.assertEqual((p["usemonalb"], p["rdlai2d"]), (True, True))
        p = phys("sf_sfclay_physics = 1, sf_surface_physics = 4, bl_pbl_physics = 1, usemonalb = .true., rdlai2d = .true.")
        self.assertEqual(p["usemonalb"], True)
        self.assertNotIn("rdlai2d", p)
        p = phys("sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1, usemonalb = .false., rdlai2d = .false.")
        self.assertNotIn("usemonalb", p)
        self.assertNotIn("rdlai2d", p)
        p = phys("usemonalb = .true.")
        self.assertEqual(p["usemonalb"], True)

    def test_slab_lsm(self):
        # sf_surface_physics = 1 (module_sf_slab.F): 5 soil layers (the Registry default), ifsnow 1 (default) or 0
        def phys(extra):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics sf_sfclay_physics = 1, sf_surface_physics = 1, bl_pbl_physics = 1{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t.errors, gen.get("phys", {})
        err, p = phys("")
        self.assertEqual(err, [])
        self.assertEqual((p["sf_surface_physics"], p["num_soil_layers"]), (1, 5))
        self.assertNotIn("ifsnow", p)
        err, p = phys(", num_soil_layers = 5, ifsnow = 0")
        self.assertEqual(err, [])
        self.assertEqual(p["ifsnow"], 0)
        for extra, msg in ((", ifsnow = 2", "ifsnow = 2"),
                           (", fractional_seaice = 1", "fractional_seaice = 1"),
                           (", sst_update = 1", "sst_update = 1 with sf_surface_physics = 1")):
            err, _ = phys(extra)
            self.assertIn(msg, " ".join(err), extra)

    def test_num_soil_layers_as_check_a_mundo(self):
        # share/module_check_a_mundo.F set_physics_rconfigs sets num_soil_layers from sf_surface_physics before
        # wrf.exe allocates the domains (WRF 4.8.0 real*8 P1 with num_soil_layers = 5: wrfout identical to 4); the
        # translator writes WRF's value and notes the namelist value it replaces
        def phys(lsm, extra):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = 6, sf_sfclay_physics = 1, sf_surface_physics = {lsm}, bl_pbl_physics = 1{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t.errors, t.notices, gen.get("phys", {})
        for lsm, nl, want in ((2, 5, 4), (2, 3, 4), (4, 5, 4), (1, 4, 5), (3, 4, 6), (3, 9, 9), (3, 6, 6),
                              (2, None, 4), (1, None, 5), (3, None, 6)):
            err, notes, p = phys(lsm, "" if nl is None else f", num_soil_layers = {nl}")
            # (the FP32 builds' notice of option values without a real*4 case names the written value: RUC's 6)
            notes = [n for n in notes if not n.startswith("Verified option values of the FP32 builds")]
            self.assertEqual(err, [], (lsm, nl))
            self.assertEqual(p["num_soil_layers"], want, (lsm, nl))
            replaced = f"num_soil_layers = {nl} is replaced by {want}"
            if nl is not None and nl != want:
                self.assertIn(replaced, " ".join(notes), (lsm, nl))
            else:
                self.assertNotIn("num_soil_layers", " ".join(notes), (lsm, nl))

    def test_surface_layer_and_land_surface_together(self):
        # CPPWRF's column physics runs a surface layer over a land surface model (the model stops at its start
        # otherwise: "PhysicsSuite: only sf_sfclay_physics=1|2|4|5|7, sf_surface_physics=1|2|3|4"); wrf.exe runs
        # either alone
        def errors(phys):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = 6, {phys} /
            &dynamics /
            """)))
            t.translate()
            return " ".join(t.errors)
        for phys, msg in (("sf_sfclay_physics = 1, sf_surface_physics = 0, bl_pbl_physics = 1",
                           "sf_surface_physics = 0 (no land surface model) with sf_sfclay_physics = 1, bl_pbl_physics = 1"),
                          ("sf_sfclay_physics = 1",
                           "sf_surface_physics = 0 (no land surface model) with sf_sfclay_physics = 1 is not"),
                          ("sf_sfclay_physics = 2, sf_surface_physics = 0, bl_pbl_physics = 2, num_soil_layers = 5",
                           "sf_surface_physics = 0 (no land surface model)"),
                          ("sf_surface_physics = 2", "sf_sfclay_physics = 0 (no surface layer) with sf_surface_physics = 2")):
            self.assertIn(msg, errors(phys), phys)
        self.assertEqual(errors("sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1"), "")

    def test_cumulus_or_radiation_without_surface(self):
        # wrf.exe runs cumulus or radiation without a surface layer and a land surface model (module_physics_init.F
        # sfclay_select / sfc_select do nothing for 0); cppwrf stops at its start, so the translator gives the
        # model's error: PhysicsSuite's (src/phys/driver/suite.cpp) with a cumulus scheme, model.cpp's with
        # radiation only
        def errors(phys):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = 6, {phys} /
            &dynamics /
            """)))
            t.translate()
            return " ".join(t.errors)
        suite_msg = ("PhysicsSuite: only sf_sfclay_physics=1|2|4|5|7, sf_surface_physics=1|2|3|4|7, "
                     "bl_pbl_physics=0|1|2|4|5|7|8")
        rad_msg = ("phys.ra_lw/ra_sw_physics without surface-layer, land-surface, PBL or cumulus physics is not "
                   "supported")
        for phys, msg in (("cu_physics = 1", suite_msg),
                          ("cu_physics = 2", suite_msg),
                          ("cu_physics = 3", suite_msg),
                          ("cu_physics = 16", suite_msg),
                          ("cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4", suite_msg),
                          ("cu_physics = 1, ra_lw_physics = 1, ra_sw_physics = 1", suite_msg),
                          ("ra_lw_physics = 4, ra_sw_physics = 4", rad_msg),
                          ("ra_lw_physics = 1, ra_sw_physics = 1", rad_msg),
                          ("ra_lw_physics = 4, ra_sw_physics = 1", rad_msg)):
            err = errors(phys)
            self.assertIn(msg, err, phys)
            self.assertEqual(err.count("cppwrf would stop"), 1, phys)
        # with a surface layer and a land surface model both run
        for phys in ("sf_sfclay_physics = 1, sf_surface_physics = 2, cu_physics = 1",
                     "sf_sfclay_physics = 1, sf_surface_physics = 2, ra_lw_physics = 4, ra_sw_physics = 4",
                     "sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, "
                     "ra_lw_physics = 4, ra_sw_physics = 4"):
            self.assertNotIn("cppwrf would stop", errors(phys), phys)

    def test_boulac(self):
        # bl_pbl_physics = 8 (module_bl_boulac.F) over sf_sfclay_physics = 1 or 2 (module_physics_init: 'use sfclay or
        # myjsfc scheme for this pbl option'); verified: no tier warning; GBM (12) is not ported
        def phys(sfc, pbl, mp=0, extra=""):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = {sfc}, sf_surface_physics = 2, bl_pbl_physics = {pbl} /
            &dynamics /
            {extra}""")))
            gen = t.translate()
            return t.errors, t.warnings, gen
        for sfc, mp in ((1, 0), (2, 6), (1, 8)):
            err, warn, gen = phys(sfc, 8, mp)
            self.assertEqual(err, [])
            self.assertEqual((gen["phys"]["sf_sfclay_physics"], gen["phys"]["bl_pbl_physics"]), (sfc, 8))
            self.assertNotIn("verification tier", " ".join(warn))
        err, _, gen = phys(1, 8, 0, "&cppwrf allow_unverified = .true. /")
        self.assertEqual((err, gen["cppwrf"]["allow_unverified"]), ([], True))
        for sfc in (5, 7):
            err, _, _ = phys(sfc, 8)
            self.assertIn("needs sf_sfclay_physics = 1 or 2", " ".join(err))
        err, _, _ = phys(1, 12)  # GBM: no port
        self.assertIn("bl_pbl_physics = 12 is not supported", " ".join(err))

    def test_qnse(self):
        # bl_pbl_physics = 4 (module_bl_qnsepbl.F) with sf_sfclay_physics = 4 (module_physics_init: 'use qnsesfc scheme
        # for this pbl option'); column-verified (data/option_tiers.txt: a warning). mfshconv 0 or 1 (WRF's default 1
        # runs the EDKF mass flux, module_bl_mfshconvpbl.F; column-verified too); no sea-ice wrapper, no isfflx = 0
        def phys(sfc, pbl, extra_phys="mfshconv = 0,", extra=""):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = 6, sf_sfclay_physics = {sfc}, sf_surface_physics = 2, bl_pbl_physics = {pbl},
             {extra_phys} /
            &dynamics /
            {extra}""")))
            gen = t.translate()
            return t.errors, t.warnings, gen
        err, warn, gen = phys(4, 4)
        self.assertEqual(err, [])
        self.assertEqual((gen["phys"]["sf_sfclay_physics"], gen["phys"]["bl_pbl_physics"], gen["phys"]["mfshconv"]),
                         (4, 4, 0))
        self.assertNotIn("verification tier", " ".join(warn))
        for extra_phys in ("", "mfshconv = 1,"):  # WRF's default: the EDKF mass flux, written to [phys]
            err, warn, gen = phys(4, 4, extra_phys)
            self.assertEqual((err, gen["phys"]["mfshconv"]), ([], 1), extra_phys)
            self.assertNotIn("verification tier", " ".join(warn), extra_phys)
        err, _, _ = phys(4, 4, "mfshconv = 2,")
        self.assertIn("supports 0 and 1", " ".join(err))
        err, _, gen = phys(1, 1, "mfshconv = 1,")  # check_a_mundo resets it for the other PBL schemes
        self.assertEqual(err, [])
        self.assertNotIn("mfshconv", gen["phys"])
        for sfc, pbl, msg in ((1, 4, "needs sf_sfclay_physics = 4"), (4, 1, "with bl_pbl_physics = 4"),
                              (4, 2, "with bl_pbl_physics = 4")):
            err, _, _ = phys(sfc, pbl)
            self.assertIn(msg, " ".join(err), (sfc, pbl))
        err, _, _ = phys(4, 4, "mfshconv = 0, fractional_seaice = 1,")
        self.assertIn("QNSESFC_SEAICE_WRAPPER", " ".join(err))
        err, _, _ = phys(4, 4, "mfshconv = 0, isfflx = 0,")
        self.assertIn("4 (QNSE)", " ".join(err))
        # mfshconv is a max_domains option with Registry default 1 on every domain: "mfshconv = 0" with max_dom 2 runs
        # d02 with mfshconv(2) = 1 in WRF (pad_max_domains gives [0, 1], refused: one value for every domain); the full
        # list and the default are one value
        nest = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /")

        def nested(mfs):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            {nest}
            &physics mp_physics = 6, 6, sf_sfclay_physics = 4, 4, sf_surface_physics = 2, 2,
             bl_pbl_physics = 4, 4, {mfs} /
            &dynamics /""")))
            gen = t.translate()
            return t.errors, gen
        err, _ = nested("mfshconv = 0,")
        self.assertIn("WRF mfshconv = [0, 1]", " ".join(err))
        for mfs, v in (("mfshconv = 0, 0,", 0), ("", 1), ("mfshconv = 1,", 1)):
            err, gen = nested(mfs)
            self.assertNotIn("mfshconv", " ".join(err), mfs)
            self.assertEqual(gen["phys"]["mfshconv"], v, mfs)

    def test_acm2_pleim_xiu(self):
        # bl_pbl_physics = 7 (module_bl_acm.F) over sf_sfclay_physics = 1 or 7 (module_physics_init: 'use sfclay or
        # pxsfc scheme for this pbl option'), with qc and qi; the Pleim-Xiu surface layer with ACM2 over Noah or the
        # PX land surface (sf_surface_physics = 7, test_pleim_xiu_lsm)
        def phys(sfc, pbl, extra="", mp=6, lsm=2):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = {sfc}, sf_surface_physics = {lsm}, bl_pbl_physics = {pbl}{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t.errors, gen.get("phys", {})
        for sfc in (1, 7):
            err, p = phys(sfc, 7)
            self.assertEqual(err, [])
            self.assertEqual((p["sf_sfclay_physics"], p["bl_pbl_physics"]), (sfc, 7))
        err, p = phys(7, 7, ", bldt = 3")
        self.assertEqual((err, p["bldt"]), ([], 3))
        for args, msg in (((2, 7), "needs sf_sfclay_physics = 1 or 7"), ((5, 7), "needs sf_sfclay_physics = 1 or 7"),
                          ((7, 1), "sf_sfclay_physics = 7 (Pleim-Xiu) is supported with"),
                          ((7, 0), "sf_sfclay_physics = 7 (Pleim-Xiu) is supported with"),
                          ((7, 7, "", 1), "needs a microphysics with qc and qi"),
                          ((1, 7, "", 0), "needs a microphysics with qc and qi"),
                          ((7, 7, "", 6, 4), "sf_sfclay_physics = 7 (Pleim-Xiu) is supported with"),
                          ((7, 7, ", fractional_seaice = 1"), "fractional_seaice = 1"),
                          ((7, 7, ", isfflx = 0"), "sf_sfclay_physics = 7 with isfflx = 0"),
                          ((7, 7, "", 6, 3), "sf_sfclay_physics = 7 (Pleim-Xiu) is supported with")):
            err, _ = phys(*args)
            self.assertIn(msg, " ".join(err), args)

    def test_morrison_two_moment(self):
        # mp_physics = 10 (module_mp_morr_two_moment.F): moist qv qc qr qi qs qg and scalar qni qns qnr qng (Registry
        # package morr_two_moment); morr_rimed_ice = 1 (default, hail) or graupel for any other value; not ported:
        # mp_physics = 40, progn = 1, do_radar_ref = 1 with Morrison, the ideal cases
        def tr(extra="", mp=10, case=real_case, cu=1):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = {cu}{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        t, g = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qs,qg,qni,qns,qnr,qng")
        self.assertEqual(g["phys"]["mp_physics"], 10)
        self.assertNotIn("morr_rimed_ice", g["phys"])
        for v, note in (("0", False), ("2", True)):
            t, g = tr(f", morr_rimed_ice = {v}", cu=0)
            self.assertEqual(t.errors, [], v)
            self.assertEqual(g["phys"]["morr_rimed_ice"], 0, v)
            self.assertEqual(any("graupel" in n for n in t.notices), note, v)
        t, g = tr(", morr_rimed_ice = 0", mp=6)  # read by Morrison only
        self.assertEqual(t.errors, [])
        self.assertNotIn("morr_rimed_ice", g["phys"])
        for args, msg in (((", do_radar_ref = 1",), "do_radar_ref = 1 with mp_physics = 10"),
                          ((", progn = 1",), "progn = [1]"),
                          (("", 40), "mp_physics = 40 (Morrison with aerosols"),
                          ((", progn = 1", 6), "progn = [1]")):
            t, _ = tr(*args)
            self.assertIn(msg, " ".join(t.errors), args)
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 10 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 10 (Morrison two-moment) is supported for real-data runs only", " ".join(t.errors))

    def test_p3_one_category(self):
        # mp_physics = 50 / 51 (module_mp_p3.F, one ice category): moist qv qc qr qi and scalar qni qnr qir qib (51:
        # qnc first, Registry packages p3_1category / p3_1category_nc); not ported: 52 (two ice categories), 53
        # (three-moment ice), do_radar_ref = 1, nests, the ideal cases; Milbrandt (9) stays rejected
        def tr(extra="", mp=50, case=real_case):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = 1{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        for mp, sp in ((50, "qv,qc,qr,qi,qni,qnr,qir,qib"), (51, "qv,qc,qr,qi,qnc,qni,qnr,qir,qib")):
            t, g = tr(mp=mp)
            self.assertEqual(t.errors, [], mp)
            self.assertEqual(g["moist"]["species"], sp)
            self.assertEqual(g["phys"]["mp_physics"], mp)
        for args, msg in (((", do_radar_ref = 1",), "do_radar_ref = 1 with mp_physics = 50"),
                          (("", 52), "mp_physics"), (("", 53), "mp_physics"), (("", 9), "mp_physics")):
            t, _ = tr(*args)
            self.assertIn(msg, " ".join(t.errors), args)
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n{doms}&physics mp_physics = 51, 51 /\n")))
        t.translate()
        self.assertNotIn("(P3) with nests", " ".join(t.errors))  # nests: FP64 and FP32, section 6 of the nest test
        self.assertFalse(any("(P3) with nests" in x for x in t.warnings), t.warnings)  # FP32 proven too
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 50 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 50 (P3) is supported for real-data runs only", " ".join(t.errors))

    def test_ferrier_aligo(self):
        # mp_physics = 5 (module_mp_fer_hires.F): moist qv, qc, qr, qi and the scalar qt (CWM), FP64 and FP32, one
        # nest; 15 / 95, max_dom > 2, the adaptive time step, do_radar_ref / nwp_diagnostics, RRTMG with icloud = 0
        # and the ideal cases are errors
        def tr(extra="", mp=5, case=real_case, tc="", dom="time_step = 60"):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control {tc} /
            &domains {dom} /
            &physics mp_physics = {mp}, sf_sfclay_physics = 2, sf_surface_physics = 2, bl_pbl_physics = 2,
                     cu_physics = 2, ra_lw_physics = 4, ra_sw_physics = 4, radt = 10{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        t, g = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qt")
        self.assertEqual(g["phys"]["mp_physics"], 5)
        self.assertFalse(any("mp_physics = 5" in x for x in t.warnings), t.warnings)
        t, g = tr(", icloud = 0, ra_lw_physics = 1, ra_sw_physics = 1")  # icloud = 0 without RRTMG: no FER branch
        self.assertEqual(t.errors, [])
        for kw, msg in (({"mp": 15}, "mp_physics = 15"), ({"mp": 95}, "mp_physics = 95"),
                        ({"extra": ", do_radar_ref = 1"}, "do_radar_ref"), ({"extra": ", icloud = 0"}, "icloud = 0"),
                        ({"tc": "nwp_diagnostics = 1"}, "nwp_diagnostics"),
                        ({"dom": "time_step = 60, use_adaptive_time_step = .true."}, "use_adaptive_time_step"),
                        ({"extra": ", bl_pbl_physics = 7, sf_sfclay_physics = 7, sf_surface_physics = 7"},
                         "bl_pbl_physics = 7 (ACM2) with mp_physics = 5 (Ferrier-Aligo) is not supported")):
            t, _ = tr(**kw)
            self.assertIn(msg, " ".join(t.errors), kw)
            self.assertNotIn("WRF stops without qc", " ".join(t.errors), kw)  # mp_physics 5 carries qc and qi
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control input_from_file = .true., .true. /\n{doms}"
                                                   "&physics mp_physics = 5, 5 /\n")))
        t.translate()
        self.assertNotIn("Ferrier-Aligo", " ".join(t.errors))
        doms3 = ("&domains time_step = 60, max_dom = 3, e_we = 100, 61, 61, e_sn = 100, 61, 61, e_vert = 45, 45, 45,"
                 " parent_id = 0, 1, 2, i_parent_start = 1, 30, 20, j_parent_start = 1, 30, 20,"
                 " parent_grid_ratio = 1, 3, 3, parent_time_step_ratio = 1, 3, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control input_from_file = .true., .true., .true. /\n"
                                                   f"{doms3}&physics mp_physics = 5, 5, 5 /\n")))
        t.translate()
        self.assertIn("mp_physics = 5 (Ferrier-Aligo) with more than one nest", " ".join(t.errors))
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 5 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 5 (Ferrier-Aligo) is supported for real-data runs only", " ".join(t.errors))

    def test_goddard_4ice(self):
        # mp_physics = 7 (module_mp_gsfcgce_4ice_nuwrf.F): moist qv, qc, qr, qi, qs, qg, qh, one domain, RRTMG, FP64
        # only (warning); nests, the adaptive time step, nwp_diagnostics, other radiation and the ideal cases are errors
        def tr(extra="", case=real_case, tc="", dom="time_step = 60"):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control {tc} /
            &domains {dom} /
            &physics mp_physics = 7, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, radt = 10{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        t, g = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qs,qg,qh")
        self.assertEqual(g["phys"]["mp_physics"], 7)
        self.assertTrue(any("mp_physics = 7" in x and "FP64 only" in x for x in t.warnings), t.warnings)
        t, g = tr(", do_radar_ref = 1, use_mp_re = 0")  # proven (GODR)
        self.assertEqual(t.errors, [])
        t, g = tr(", scalar_pblmix = 1")  # NUWRF4ICESCHEME has no 4-D scalars: diff4d mixes nothing
        self.assertEqual(t.errors, [])
        for kw, msg in (({"extra": ", ra_lw_physics = 1"}, "RRTMG LW and SW only"),
                        ({"extra": ", ra_sw_physics = 1"}, "RRTMG LW and SW only"),
                        ({"tc": "nwp_diagnostics = 1"}, "nwp_diagnostics"),
                        ({"dom": "time_step = 60, use_adaptive_time_step = .true."}, "use_adaptive_time_step"),
                        ({"extra": ", bl_pbl_physics = 7"},
                         "bl_pbl_physics = 7 (ACM2) with mp_physics = 7 (Goddard 4-ice) is not supported"),
                        ({"extra": ", bl_pbl_physics = 5"},
                         "bl_pbl_physics = 5 (MYNN) with mp_physics = 7 (Goddard 4-ice) is not supported")):
            t, _ = tr(**kw)
            self.assertIn(msg, " ".join(t.errors), kw)
            self.assertNotIn("needs a microphysics with", " ".join(t.errors), kw)  # mp_physics 7 carries qc, qi, qs
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control input_from_file = .true., .true. /\n{doms}"
                                                   "&physics mp_physics = 7, 7 /\n")))
        t.translate()
        self.assertIn("mp_physics = 7 (Goddard 4-ice) with nests", " ".join(t.errors))
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 7 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 7 (Goddard 4-ice) is supported for real-data runs only", " ".join(t.errors))

    def test_nssl(self):
        # mp_physics = 18 with its defaults (2-moment, hail, CCN, graupel / hail volume) and 17 (check_a_mundo makes
        # it 18): moist qh and the scalars of the packages nssl2mconc, nssl_hail, nssl_ccn_opt, nssl_hailvol; every
        # other NSSL setting, &nssl_mp_params, nests and the ideal cases are errors; 19, 21 and 22 stay unsupported
        def tr(extra="", mp=18, case=real_case, group=""):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = 1{extra} /
            &dynamics /
            {group}""")))
            gen = t.translate()
            return t, gen
        sp = "qv,qc,qr,qi,qs,qg,qh,qndrop,qnr,qni,qns,qng,qnh,qnn,qvolg,qvolh"
        for mp, extra in ((18, ""), (17, ""), (18, ", nssl_2moment_on = 1, nssl_hail_on = 1, nssl_ccn_on = 1, "
                                                   "nssl_density_on = 2, nssl_cccn = 0.5e9, nssl_ccn_is_ccna = 1"),
                          (17, ", nssl_hail_on = 0, nssl_density_on = 1"), (18, ", do_radar_ref = 1")):
            t, g = tr(extra, mp)
            self.assertEqual(t.errors, [], (mp, extra))
            self.assertEqual(g["moist"]["species"], sp)
            self.assertEqual(g["phys"]["mp_physics"], 18)
        for args, msg in (((", nssl_hail_on = 0",), "nssl_hail_on = 0"), ((", nssl_density_on = 1",), "nssl_density_on"),
                          ((", nssl_2moment_on = 0",), "nssl_2moment_on"), ((", nssl_ccn_on = 0",), "nssl_ccn_on"),
                          ((", nssl_3moment = 1",), "nssl_3moment"), ((", nssl_3moment = 1", 17), "nssl_3moment"),
                          ((", nssl_cccn = 1.e9",), "nssl_cccn"), ((", nssl_alphah = 1.",), "nssl_alphah"),
                          ((", nssl_cnoh = 1.e5",), "nssl_cnoh"), ((", nssl_icdx = 3",), "nssl_icdx"),
                          ((", nssl_ssat_output = 1",), "nssl_ssat_output"), (("", 19), "mp_physics"),
                          (("", 21), "mp_physics"), (("", 22), "mp_physics"),
                          (("", 18, real_case, "&nssl_mp_params irenuc = 2 /"), "nssl_mp_params")):
            t, _ = tr(*args)
            self.assertIn(msg, " ".join(t.errors), args)
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control input_from_file = .true., .true. /\n{doms}"
                                                   "&physics mp_physics = 18, 18 /\n")))
        out = t.translate()  # NSSL on nests: translated with the FP64-only warning
        self.assertEqual(t.errors, [])
        self.assertEqual(out["phys"]["mp_physics"], 18)
        self.assertFalse(any("(NSSL) with nests" in x for x in t.warnings), t.warnings)  # FP32 proven too
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 18 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 18 (NSSL) is supported for real-data runs only", " ".join(t.errors))

    def test_wsm3_wsm5(self):
        # mp_physics = 3 / 4 (module_mp_wsm3.F / module_mp_wsm5.F; verified: no tier warning): moist qv qc qr (WSM3) or qv qc qr qi qs (WSM5, Registry packages wsm3scheme / wsm5scheme);
        # not ported: do_radar_ref = 1, the ideal cases; WSM7 (24) and WSM6R (106) are named errors
        def tr(extra="", mp=4, case=real_case):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = 1{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        for mp, sp in ((4, "qv,qc,qr,qi,qs"), (3, "qv,qc,qr")):
            t, g = tr(mp=mp)
            self.assertEqual(t.errors, [], mp)
            self.assertEqual(g["moist"]["species"], sp)
            self.assertEqual(g["phys"]["mp_physics"], mp)
            self.assertFalse(any("verification tier" in w for w in t.warnings), mp)
        for args, msg in (((", do_radar_ref = 1", 4), "do_radar_ref = 1 with mp_physics = 4 (WSM5)"),
                          ((", do_radar_ref = 1", 3), "do_radar_ref = 1 with mp_physics = 3 (WSM3)"),
                          (("", 24), "mp_physics = 24 (WSM7"), (("", 106), "mp_physics = 106 (WSM6R")):
            t, _ = tr(*args)
            self.assertIn(msg, " ".join(t.errors), args)
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 4 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 4 (WSM5) is supported for real-data runs only", " ".join(t.errors))

    def test_lin(self):
        # mp_physics = 2 (module_mp_lin.F; verified: suite cases L4, LINN3): moist qv qc qr qi qs qg (Registry
        # package linscheme); nests: FP64 only (a warning); not ported: do_radar_ref = 1 (refl10cm_lin;
        # nwp_diagnostics = 1 sets it), the ideal cases, progn = 1, MYNN and ACM2 (not proven)
        def tr(extra="", tc="", case=real_case, doms="&domains time_step = 60 /"):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control {tc}/
            {doms}
            &physics mp_physics = 2, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1,
                     cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        t, g = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qs,qg")
        self.assertEqual(g["phys"]["mp_physics"], 2)
        self.assertFalse(any("verification tier" in w for w in t.warnings))
        for kw, msg in (({"extra": ", do_radar_ref = 1"}, "do_radar_ref = 1 (or nwp_diagnostics = 1, which sets it) "
                         "with mp_physics = 2"),
                        ({"tc": "nwp_diagnostics = 1, history_interval = 60 "}, "with mp_physics = 2 (Lin's"),
                        ({"extra": ", progn = 1"}, "progn"),
                        ({"extra": ", bl_pbl_physics = 5, sf_sfclay_physics = 5"},
                         "bl_pbl_physics = 5 (MYNN) with mp_physics = 2 (Lin) is not supported"),
                        ({"extra": ", bl_pbl_physics = 7"},
                         "bl_pbl_physics = 7 (ACM2) with mp_physics = 2 (Lin) is not supported")):
            t, _ = tr(**kw)
            self.assertIn(msg, " ".join(t.errors), kw)
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n{doms}&physics mp_physics = 2, 2 /\n")))
        t.translate()
        self.assertFalse(any("Lin" in e for e in t.errors), t.errors)
        self.assertFalse(any("Lin" in w for w in t.warnings), t.warnings)  # nests: FP64 and FP32 (LINN3)
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 2 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 2 (Lin) is supported for real-data runs only", " ".join(t.errors))

    def test_wdm6(self):
        # mp_physics = 16 (module_mp_wdm6.F): moist qv qc qr qi qs qg, scalars qnn qnc qnr (Registry package
        # wdm6scheme); hail_opt and ccn_conc pass through; not ported: do_radar_ref = 1, nests, ideal cases, no column
        # physics. mp_physics = 14 (WDM5, wdm5scheme): qv qc qr qi qs qnn qnc qnr, also without the column physics.
        # WDM7 (26) is a named error
        def tr(extra="", mp=16, phys=", sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1",
               doms="", case=real_case):
            t = WrfTranslator(parse_namelist(case(f"""
            &time_control /
            &domains time_step = 60{doms} /
            &physics mp_physics = {mp}{phys}{extra} /
            &dynamics /
            """)))
            gen = t.translate()
            return t, gen
        t, g = tr(", hail_opt = 1, ccn_conc = 3.e8")
        self.assertEqual(t.errors, [])
        self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qs,qg,qnn,qnc,qnr")
        self.assertEqual(g["phys"]["mp_physics"], 16)
        self.assertEqual(g["phys"]["hail_opt"], 1)
        self.assertEqual(g["phys"]["ccn_conc"], 3.e8)
        t, g = tr()
        self.assertEqual(t.errors, [])
        self.assertNotIn("ccn_conc", g["phys"])
        for phys in ("", ", sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1"):
            t, g = tr(", ccn_conc = 2.e8", mp=14, phys=phys)
            self.assertEqual(t.errors, [])
            self.assertEqual(g["moist"]["species"], "qv,qc,qr,qi,qs,qnn,qnc,qnr")
            self.assertEqual((g["phys"]["mp_physics"], g["phys"]["ccn_conc"]), (14, 2.e8))
        for kw, msg in (({"extra": ", do_radar_ref = 1"}, "do_radar_ref = 1 with mp_physics = 16"),
                        ({"extra": ", do_radar_ref = 1", "mp": 14}, "do_radar_ref = 1 with mp_physics = 14"),
                        ({"phys": ""}, "mp_physics = 16 (WDM6) needs the column physics"),
                        ({"mp": 26}, "mp_physics = 26 (WDM7")):
            t, _ = tr(**kw)
            self.assertIn(msg, " ".join(t.errors), kw)
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6 /\n"
                                                   "&physics mp_physics = 16 /\n")), override_case="quarter_ss")
        t.translate()
        self.assertIn("mp_physics = 16 (WDM6) is supported for real-data runs only", " ".join(t.errors))
        # WDM5 / WDM6 on nests: translated, no precision warning (FP64 and FP32: D6N3, D5N3)
        for mp in (14, 16):
            t = WrfTranslator(parse_namelist(real_case(
                "&time_control input_from_file = .true., .true. /\n&domains time_step = 60, max_dom = 2, "
                "e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45, parent_id = 0, 1, i_parent_start = 1, 30, "
                "j_parent_start = 1, 30, parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n"
                f"&physics mp_physics = {mp}, {mp}, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, "
                "bl_pbl_physics = 1, 1 /\n")))
            g = t.translate()
            self.assertEqual(t.errors, [])
            self.assertEqual(g["phys"]["mp_physics"], mp)
            self.assertFalse(any("WDM" in x for x in t.warnings), t.warnings)

    def test_fine_input_stream(self):
        # fine_input_stream = 2 (a nest's wrfinput through input stream 2) with io_form_auxinput2 = 2: [d02]
        # fine_input_stream = 2; without io_form_auxinput2 WRF stops (check_a_mundo); other streams and forms refused
        # the P4 physics (FIS3's) unless a test gives its own &physics
        p4 = ("mp_physics = 6, 6, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, bl_pbl_physics = 1, 1, "
              "cu_physics = 1, 1")

        def nest(tc, dom="", phys=p4, dyn=""):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control input_from_file = .true., .true. {tc} /\n&domains time_step = 60, max_dom = 2, "
                f"{dom}e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45, parent_id = 0, 1, i_parent_start = 1, 30, "
                "j_parent_start = 1, 30, parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n"
                + (f"&physics {phys} /\n" if phys else "") + (f"&dynamics {dyn} /\n" if dyn else ""))))
            return t, t.translate()
        t, g = nest("fine_input_stream = 0, 2, io_form_auxinput2 = 2")
        self.assertEqual(t.errors, [])
        self.assertEqual(g["d02"]["fine_input_stream"], 2)
        t, g = nest("fine_input_stream = 0, 0, io_form_auxinput2 = 2")
        self.assertNotIn("fine_input_stream", g.get("d02", {}))
        t, g = nest("fine_input_stream = 0, 2")
        self.assertIn("needs io_form_auxinput2 /= 0", " ".join(t.errors))
        t, g = nest("fine_input_stream = 0, 1, io_form_auxinput2 = 2")
        self.assertIn("fine_input_stream = 1 is not supported", " ".join(t.errors))
        t, g = nest("fine_input_stream = 0, 2, io_form_auxinput2 = 11")
        self.assertIn("io_form_auxinput2 = 11 is not supported", " ".join(t.errors))
        # proven with the P4 physics at a fixed time step (FIS3): the adaptive time step, Ferrier-Aligo and the ocean
        # mixed layer on a nest from input stream 2 are errors; the same options with fine_input_stream = 0 are not
        # refused for that reason
        fis2 = "fine_input_stream = 0, 2, io_form_auxinput2 = 2"
        for kw, why in (({"dom": "use_adaptive_time_step = .true., "}, "use_adaptive_time_step"),
                        ({"phys": "mp_physics = 5, 5"}, "mp_physics = 5 (Ferrier-Aligo)"),
                        ({"phys": "sf_ocean_physics = 1"}, "sf_ocean_physics = 1 (the ocean mixed layer)")):
            msg = f"fine_input_stream = 2 with {why} is not supported"
            t, _ = nest(fis2, **kw)
            self.assertIn(msg, " ".join(t.errors), kw)
            t, _ = nest("fine_input_stream = 0, 0, io_form_auxinput2 = 2", **kw)
            self.assertNotIn("fine_input_stream = 2 with", " ".join(t.errors), kw)
        # the branches of the stream-2 start FIS3 does not reach (as src/cases/nest_driver.cpp refuses them)
        for kw, why in (({"phys": p4.replace("mp_physics = 6, 6", "mp_physics = 8, 8")},
                         "a microphysics with number concentrations"),
                        ({"dom": "feedback = 0, "}, "a one-way nest (feedback = 0)"),
                        ({"phys": p4.replace("sf_sfclay_physics = 1, 1", "sf_sfclay_physics = 2, 2").replace(
                            "bl_pbl_physics = 1, 1", "bl_pbl_physics = 2, 2")}, "sf_sfclay_physics = 2 / 4 (MYJ / QNSE)"),
                        ({"phys": p4.replace("sf_surface_physics = 2, 2", "sf_surface_physics = 1, 1")},
                         "sf_surface_physics other than 2 (Noah)"),
                        ({"phys": p4.replace("cu_physics = 1, 1", "cu_physics = 0, 0")},
                         "cu_physics other than 1 (Kain-Fritsch)"),
                        ({"dyn": "diff_opt = 2, km_opt = 2, 2"}, "km_opt = 2 / 3")):
            t, _ = nest(fis2, **kw)
            self.assertIn(f"fine_input_stream = 2 with {why} is not supported", " ".join(t.errors), kw)

    def test_pleim_xiu_lsm(self):
        # sf_surface_physics = 7 (module_sf_pxlsm.F): 2 soil layers (check_a_mundo), with PXSFCLAY and ACM2,
        # pxlsm_smois_init / pxlsm_modis_veg 0 or 1 (written when not WRF's default), a warning (FP64, one domain); errors: soil nudging, other surface layers / PBL schemes, fractional sea ice, num_soil_cat other than
        # 16, nests
        def phys(extra="", sfc=7, pbl=7, nl=4, more="", dom=""):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 {dom}/
            &physics mp_physics = 6, sf_sfclay_physics = {sfc}, sf_surface_physics = 7, bl_pbl_physics = {pbl},
                     num_soil_layers = {nl}{extra} /
            &dynamics /
            {more}""")))
            gen = t.translate()
            return t.errors, t.warnings, gen.get("phys", {})
        err, warn, p = phys()
        self.assertEqual(err, [])
        self.assertEqual((p["sf_surface_physics"], p["num_soil_layers"]), (7, 2))
        self.assertNotIn("pxlsm_smois_init", p)
        self.assertNotIn("pxlsm_modis_veg", p)
        self.assertIn("Pleim-Xiu LSM): CPPWRF matches WRF (FP64 and FP32) on one domain", " ".join(warn))
        err, _, p = phys(", pxlsm_smois_init = 0, pxlsm_modis_veg = 1")
        self.assertEqual((err, p["pxlsm_smois_init"], p["pxlsm_modis_veg"]), ([], 0, 1))
        err, _, p = phys("", more="&fdda pxlsm_soil_nudge = 0 /")
        self.assertEqual(err, [])
        for kw, msg in (({"more": "&fdda pxlsm_soil_nudge = 1 /"}, "soil nudging"),
                        ({"sfc": 1, "pbl": 7}, "sf_surface_physics = 7 (Pleim-Xiu LSM) is supported with"),
                        ({"sfc": 7, "pbl": 1}, "sf_surface_physics = 7 (Pleim-Xiu LSM) is supported with"),
                        ({"extra": ", pxlsm_modis_veg = 2"}, "pxlsm_modis_veg = 2"),
                        ({"extra": ", pxlsm_smois_init = 3"}, "pxlsm_smois_init = 3"),
                        ({"extra": ", fractional_seaice = 1"}, "fractional_seaice = 1"),
                        ({"extra": ", num_soil_cat = 19"}, "num_soil_cat = 16")):
            err, _, _ = phys(**kw)
            self.assertIn(msg, " ".join(err), kw)

    def test_ruc_lsm(self):
        # sf_surface_physics = 3 (module_sf_ruclsm.F): 6 or 9 soil levels (check_a_mundo), sfclayrev or MYJSFC, a
        # microphysics with qc; column-verified (tier warning); MYNNSFC, mosaic_lu / mosaic_soil, sst_update, nests
        # and other level counts are errors
        def phys(extra, sfc=1, pbl=1, mp=6, nl=9, more=""):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, sf_sfclay_physics = {sfc}, sf_surface_physics = 3, bl_pbl_physics = {pbl},
                     num_soil_layers = {nl}{extra} /
            &dynamics /
            {more}""")))
            gen = t.translate()
            return t.errors, t.warnings, gen.get("phys", {})
        for nl, sfc, pbl in ((9, 1, 1), (6, 1, 1), (9, 2, 2)):
            err, warn, p = phys("", sfc, pbl, nl=nl)
            self.assertEqual(err, [])
            self.assertEqual((p["sf_surface_physics"], p["num_soil_layers"]), (3, nl))
            self.assertNotIn("verification tier", " ".join(warn))
        err, _, p = phys(", rdlai2d = .true.")
        self.assertEqual((err, p["rdlai2d"]), ([], True))
        for kw, msg in (({"sfc": 5, "pbl": 5}, "MYNN surface layer"),
                        ({"mp": 0}, "cloud water"), ({"extra": ", mosaic_lu = 1"}, "mosaic_lu"),
                        ({"extra": ", mosaic_soil = 1"}, "mosaic_soil"),
                        ({"extra": ", fractional_seaice = 1"}, "fractional_seaice = 1"),
                        ({"extra": ", sst_update = 1"}, "sst_update = 1 with sf_surface_physics = 3")):
            kw.setdefault("extra", "")
            err, _, _ = phys(**kw)
            self.assertIn(msg, " ".join(err), kw)

    def test_force_read_thompson(self):
        def phys(mp, extra):
            t = WrfTranslator(parse_namelist(real_case(f"""
            &time_control /
            &domains time_step = 60 /
            &physics mp_physics = {mp}, {extra} /
            &dynamics /
            """)))
            gen = t.translate()
            self.assertEqual(t.errors, [])
            self.assertFalse([w for w in t.warnings if "thompson" in w])
            return gen["phys"]
        self.assertTrue(phys(8, "force_read_thompson = .true.")["force_read_thompson"])
        self.assertNotIn("force_read_thompson", phys(8, "force_read_thompson = .false."))
        self.assertNotIn("force_read_thompson", phys(6, "force_read_thompson = .true."))  # read only by Thompson
        self.assertNotIn("write_thompson_tables", phys(8, "write_thompson_tables = .false."))

    def test_thompson_aerosol_aware(self):
        """mp_physics = 28 with aer_init_opt = 0: the thompsonaero scalars, wif_input_opt 0 / 1, grav_settling reset to 0
        (check_a_mundo); wif_input_opt = 2, use_aero_icbc, use_rap_aero_icbc, qna_update, dust_emis and MYNN
        are errors."""
        def tr(extra, domains="", case=real_case):
            t = WrfTranslator(parse_namelist(case(f"&time_control /\n&domains time_step = 60{domains} /\n"
                                                  f"&physics mp_physics = 28{extra} /\n&dynamics /\n")))
            return t, t.translate()
        t, gen = tr(", sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1, grav_settling = 1",
                    ", wif_input_opt = 1")
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["moist"]["species"], "qv,qc,qr,qi,qs,qg,qni,qnr,qnc,qnwfa,qnifa,qnbca")
        self.assertEqual((gen["phys"]["mp_physics"], gen["phys"]["wif_input_opt"]), (28, 1))
        self.assertNotIn("grav_settling", gen["phys"])
        self.assertTrue(any("grav_settling" in n and "reset to 0" in n for n in t.notices), t.notices)
        t, gen = tr(", force_read_thompson = .true.")
        self.assertEqual(t.errors, [])
        self.assertTrue(gen["phys"]["force_read_thompson"])
        self.assertNotIn("wif_input_opt", gen["phys"])
        for extra, domains, err in ((", sf_sfclay_physics = 1, bl_pbl_physics = 5", "", "bl_mynn_mixaerosols"),
                                    ("", ", wif_input_opt = 2", "wif_input_opt = 2"),
                                    (", use_aero_icbc = .true.", "", "use_aero_icbc"),
                                    (", use_rap_aero_icbc = .true.", "", "use_rap_aero_icbc"),
                                    (", qna_update = 1", "", "qna_update"),
                                    (", dust_emis = 1", "", "dust_emis")):
            t, _ = tr(extra, domains)
            self.assertIn(err, " ".join(t.errors), (extra, domains))
        # wif_input_opt is read only by the aerosol-aware schemes
        t = WrfTranslator(parse_namelist(real_case("&time_control /\n&domains time_step = 60, wif_input_opt = 1 /\n"
                                                   "&physics mp_physics = 8 /\n&dynamics /\n")))
        t.translate()
        self.assertEqual(t.errors, [])

    def test_opt_thcnd(self):
        base = """
        &time_control /
        &domains time_step = 60 /
        &physics sf_sfclay_physics = 1, sf_surface_physics = 2, num_soil_layers = 4, bl_pbl_physics = 1,
         opt_thcnd = {} /
        &dynamics /
        """
        t = WrfTranslator(parse_namelist(real_case(base.format(2))))
        gen = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["phys"]["opt_thcnd"], 2)
        t = WrfTranslator(parse_namelist(real_case(base.format(1))))
        gen = t.translate()
        self.assertEqual(t.errors, [])
        self.assertNotIn("opt_thcnd", gen["phys"])
        t = WrfTranslator(parse_namelist(real_case(base.format(3))))
        t.translate()
        self.assertTrue(any("opt_thcnd = 3" in e for e in t.errors))

    def test_unported_dynamics_switches_rejected(self):
        for key, val in (("diff_6th_slopeopt", "1"), ("sfs_opt", "1"), ("m_opt", "1"), ("tracer_mix6_off", ".true.")):
            text = f"&time_control /\n&domains time_step = 60 /\n&physics /\n&dynamics {key} = {val} /\n"
            t = WrfTranslator(parse_namelist(real_case(text)))
            t.translate()
            self.assertTrue(any(key in e for e in t.errors), key)
        t = WrfTranslator(parse_namelist(real_case("&time_control /\n&domains time_step = 60 /\n&physics /\n&dynamics sfs_opt = 0 /\n")))
        t.translate()
        self.assertEqual(t.errors, [])

    def test_seaice_parameters_rejected(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &physics sf_sfclay_physics = 1, sf_surface_physics = 2, num_soil_layers = 4, bl_pbl_physics = 1,
         seaice_albedo_default = {} /
        &dynamics /
        """
        t = WrfTranslator(parse_namelist(real_case(text.format(0.65))))
        t.translate()
        self.assertEqual(t.errors, [])
        t = WrfTranslator(parse_namelist(real_case(text.format(0.8))))
        t.translate()
        self.assertTrue(any("seaice_albedo_default = 0.8" in e for e in t.errors))
        # AUD185: any other value, however close (WRF reads it as given: the translator dropped 0.6500000000001)
        t = WrfTranslator(parse_namelist(real_case(text.format("0.6500000000001"))))
        t.translate()
        self.assertTrue(any("seaice_albedo_default = 0.6500000000001" in e for e in t.errors), t.errors)

    def test_negative_cudt_and_grell_y_tiles(self):
        """AUD185: a negative cudt (WRF keeps it where Kain-Fritsch reads cudt) and WRF tiles in y with the Grell
        schemes (Grell-Freitas-Li's k = jts clearing, convtrans_prep's counter per tile) are refused."""
        def tr(phys, dom=""):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control /\n&domains time_step = 60 {dom} /\n&physics sf_sfclay_physics = 1, "
                f"sf_surface_physics = 2, num_soil_layers = 4, bl_pbl_physics = 1, {phys} /\n&dynamics /\n")))
            t.translate()
            return t.errors
        self.assertEqual(tr("cu_physics = 1, cudt = 5"), [])
        self.assertTrue(any("cudt = -1" in e for e in tr("cu_physics = 1, cudt = -1")))
        self.assertEqual(tr("cu_physics = 1", ", numtiles = 2"), [])
        self.assertTrue(any("tiles in y" in e and "cu_physics = 3" in e for e in tr("cu_physics = 3", ", numtiles = 2")))
        self.assertTrue(any("tiles in y" in e for e in tr("cu_physics = 5", ", numtiles_y = 2, numtiles_x = 1")))
        self.assertEqual(tr("cu_physics = 3"), [])

    def test_aud2_translator_checks(self):
        """AUD2: WRF tilings as set_tiles2 makes them (tile_strategy 4 = XY, part-domain tilings, y tiles of QNSE-EDMF,
        3-D PWP, WDM5 / WDM6), negative time_step_sound and adaptive negative bldt, damp_opt 3 with zdamp 0, isfflx
        with diff_opt 1, a nest's nwp history_interval without its own entry, real literals that the shortest double
        text would round to another float."""
        def tr(phys="", dom="", dyn="", tc=""):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control {tc} /\n&domains time_step = 60 {dom} /\n&physics sf_sfclay_physics = 1, "
                f"sf_surface_physics = 2, num_soil_layers = 4, bl_pbl_physics = 1, {phys} /\n&dynamics {dyn} /\n")))
            sec = t.translate()
            return t.errors, sec
        self.assertEqual(tr(dom=", numtiles = 4, tile_strategy = 2")[0], [])
        self.assertTrue(any("tiles in x" in e for e in tr(dom=", numtiles = 4, tile_strategy = 4")[0]))
        self.assertTrue(any("tiles in x" in e for e in tr(dom=", numtiles = 4, tile_strategy = 3")[0]))
        self.assertTrue(any("covers only part" in e for e in tr(dom=", numtiles = 2, numtiles_y = 4")[0]))
        self.assertEqual(tr(dom=", numtiles = 4, numtiles_y = 4")[0], [])
        self.assertTrue(any("tiles in y" in e and "mp_physics = 16" in e
                            for e in tr("mp_physics = 16", ", numtiles = 2")[0]))
        self.assertEqual(tr("mp_physics = 16")[0], [])
        self.assertTrue(any("tiles in y" in e and "mp_physics = 14" in e
                            for e in tr("mp_physics = 14", ", numtiles = 2")[0]))
        self.assertTrue(any("tiles in y" in e and "sf_ocean_physics = 2" in e
                            for e in tr("sf_ocean_physics = 2", ", numtiles = 2")[0]))
        q = "bl_pbl_physics = 4, sf_sfclay_physics = 4, mfshconv = 1"
        self.assertTrue(any("tiles in y" in e and "mfshconv = 1" in e for e in tr(q, ", numtiles = 2")[0]))
        self.assertFalse(any("tiles in y" in e for e in tr(q)[0]))
        self.assertTrue(any("time_step_sound = -2" in e for e in tr(dyn="time_step_sound = -2")[0]))
        self.assertFalse(any("time_step_sound" in e for e in tr(dyn="time_step_sound = 4")[0]))
        self.assertTrue(any("bldt = -1" in e for e in tr("bldt = -1", ", use_adaptive_time_step = .true.")[0]))
        self.assertFalse(any("bldt" in e for e in tr("bldt = -1")[0]))
        self.assertTrue(any("zdamp = 0" in e for e in tr(dyn="damp_opt = 3, zdamp = 0.")[0]))
        self.assertFalse(any("zdamp" in e for e in tr(dyn="damp_opt = 3, zdamp = 5000.")[0]))
        # isfflx = 0 with diff_opt 1 (km_opt 2: calculate_km_kh's TKE seed) in an ideal case without column physics
        t = WrfTranslator(parse_namelist(complete("&time_control /\n&domains time_step = 6, dx = 2000, dy = 2000 /\n"
                                                  "&physics isfflx = 0 /\n&dynamics diff_opt = 1, km_opt = 2 /\n"
                                                  "&ideal ideal_case = 2 /\n")))
        sec = t.translate()
        self.assertEqual(sec.get("phys", {}).get("isfflx"), 0, t.errors)
        # FP32 literals: 2.4999998807907105 is below a float midpoint, its shortest double text (…104) is not
        errs, sec = tr("sf_ocean_physics = 2, omdt = 2.4999998807907105")
        self.assertEqual(sec["phys"].get("omdt"), 2.4999998807907105)
        import wrf2cppwrf as w2c
        self.assertEqual(w2c._format_num(w2c._parse_scalar_value("2.4999998807907105")), "2.4999998807907105")
        self.assertEqual(w2c._format_num(w2c._parse_scalar_value("1.5d-3")), "0.0015")
        self.assertEqual(w2c._format_num(w2c._parse_scalar_value("15.0000004768371583")), "15.0000004768371583")
        self.assertNotEqual(w2c._f32_nearest(w2c.Fraction("15.0000004768371583")),
                            w2c._f32_nearest(w2c.Fraction(repr(15.0000004768371583))))

    def test_ieva_zadvect_implicit(self):
        """zadvect_implicit (IEVA, module_ieva_em.F): any value > 0 is IEVA on the last RK stage (dyn.zadvect_implicit
        = 1); real-data single domains only; WRF's time-step check (start_em.F) still applies: the WRF example
        test/em_real/namelist.input.IEVA.4km (dt 30 s, dx 4 km: 7.5 s/km) stops without reasonable_time_step_ratio."""
        text = """
        &time_control /
        &domains time_step = {dt}, dx = 4000, dy = 4000 {extra} /
        &dynamics zadvect_implicit = {zi}, w_damping = 1, w_crit_cfl = 2.0, km_opt = 4 /
        """
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=20, extra="", zi=1))))
        d = t.translate()["dyn"]
        self.assertEqual(t.errors, [])
        self.assertEqual(d["zadvect_implicit"], 1)
        self.assertEqual(d["w_crit_cfl"], 2.0)
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=20, extra="", zi=3))))
        d = t.translate()["dyn"]
        self.assertEqual(t.errors, [])
        self.assertEqual(d["zadvect_implicit"], 1)
        self.assertTrue(any("zadvect_implicit = 3" in n for n in t.notices))
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=20, extra="", zi=0))))
        self.assertNotIn("zadvect_implicit", t.translate()["dyn"])
        # dt / dx = 7.5 s/km: stopped like WRF unless reasonable_time_step_ratio is above it
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=30, extra="", zi=1))))
        t.translate()
        self.assertTrue(any("Time step too large" in e for e in t.errors))
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=30, extra=", reasonable_time_step_ratio = 8", zi=1))))
        d = t.translate()["dyn"]
        self.assertEqual(t.errors, [])
        self.assertEqual(d["zadvect_implicit"], 1)
        # nests: not supported
        nest = """
        &time_control /
        &domains time_step = 20, max_dom = 2, dx = 4000, dy = 4000, parent_id = 0, 1, parent_grid_ratio = 1, 3,
         parent_time_step_ratio = 1, 3, i_parent_start = 1, 10, j_parent_start = 1, 10, e_we = 40, 31, e_sn = 40, 31 /
        &dynamics zadvect_implicit = 1 /
        """
        t = WrfTranslator(parse_namelist(real_case(nest)))
        t.translate()
        self.assertTrue(any("zadvect_implicit > 0 (IEVA) with nests" in e for e in t.errors))
        # combinations without a case (IEV, IEVK run moist / scalar_adv_opt 1 / 2, km_opt 4, a fixed step): errors
        one = """
        &time_control /
        &domains time_step = 20, dx = 4000, dy = 4000 {dom} /
        &dynamics zadvect_implicit = 1 {dyn} /
        """
        for dom, dyn, msg in (
                (", use_adaptive_time_step = .true.", "", "with use_adaptive_time_step"),
                ("", ", scalar_adv_opt = 3", "with scalar_adv_opt = 3"),
                ("", ", moist_adv_opt = 4", "with moist_adv_opt = 4"),
                ("", ", moist_adv_opt = 0", "with moist_adv_opt = 0"),
                ("", ", momentum_adv_opt = 3", "with momentum_adv_opt = 3"),
                ("", ", km_opt = 2", "with km_opt = 2"),
                ("", ", km_opt = 3", "with km_opt = 3")):
            t = WrfTranslator(parse_namelist(real_case(one.format(dom=dom, dyn=dyn))))
            t.translate()
            self.assertTrue(any("(IEVA) " + msg in e for e in t.errors), (dyn, dom, t.errors))
        t = WrfTranslator(parse_namelist(real_case(one.format(dom="", dyn=", moist_adv_opt = 2, scalar_adv_opt = 2, "
                                                                          "km_opt = 4"))))
        t.translate()
        self.assertFalse(any("(IEVA) with" in e for e in t.errors), t.errors)
        # km_opt other than 2 / 3 / 4 (WRF's default 1): unverified, refused unless &cppwrf allow_unverified
        t = WrfTranslator(parse_namelist(real_case(one.format(dom="", dyn=", km_opt = 1"))))
        t.translate()
        self.assertTrue(any("(IEVA) with km_opt = 1 is unverified" in e for e in t.errors), t.errors)
        t = WrfTranslator(parse_namelist(real_case(one.format(dom="", dyn=", km_opt = 1"))
                                         + "&cppwrf allow_unverified = .true. /\n"))
        t.translate()
        self.assertFalse(any("(IEVA) with" in e for e in t.errors), t.errors)
        self.assertTrue(any("(IEVA) with km_opt = 1: unverified" in w for w in t.warnings), t.warnings)

    def test_extended_dynamics_options_mapping(self):
        text = """
        &time_control /
        &domains time_step = 60 /
        &dynamics
         diff_opt = 2,
         km_opt = 2,
         c_s = 0.18,
         c_k = 0.12,
         mix_isotropic = 1,
         mix_upper_bound = 0.2,
         mix_full_fields = .true.,
         tke_drag_coefficient = 0.01,
         tke_heat_flux = 0.05,
         tke_upper_bound = 500.0,
         moist_mix2_off = .true.,
         scalar_mix2_off = .true.,
         tke_mix2_off = .true.,
         moist_mix6_off = .true.,
         scalar_mix6_off = .true.,
         tke_mix6_off = .true.,
         w_damping = 1,
         w_crit_cfl = 1.2,
         scalar_adv_opt = 0,
         tke_adv_opt = 0,
         epssm = 0.2,
         smdiv = 0.15,
         emdiv = 0.02,
         etac = 0.25
        /
        """
        nml = parse_namelist(real_case(text))
        t = WrfTranslator(nml)
        gen = t.translate()
        self.assertEqual(t.errors, [])
        d = gen["dyn"]
        self.assertEqual(d["c_s"], 0.18)
        self.assertEqual(d["c_k"], 0.12)
        self.assertEqual(d["mix_isotropic"], 1)
        self.assertEqual(d["mix_upper_bound"], 0.2)
        self.assertEqual(d["mix_full_fields"], True)
        self.assertEqual(d["tke_drag_coefficient"], 0.01)
        self.assertEqual(d["tke_heat_flux"], 0.05)
        self.assertEqual(d["tke_upper_bound"], 500.0)
        self.assertEqual(d["moist_mix2_off"], True)
        self.assertEqual(d["scalar_mix2_off"], True)
        self.assertEqual(d["tke_mix2_off"], True)
        self.assertEqual(d["moist_mix6_off"], True)
        self.assertEqual(d["scalar_mix6_off"], True)
        self.assertEqual(d["tke_mix6_off"], True)
        self.assertEqual(d["w_crit_cfl"], 1.2)
        self.assertEqual(d["scalar_adv_opt"], 0)
        self.assertEqual(d["tke_adv_opt"], 0)
        self.assertEqual(d["epssm"], 0.2)
        self.assertEqual(d["smdiv"], 0.15)
        self.assertEqual(d["emdiv"], 0.02)
        self.assertEqual(d["etac"], 0.25)

    def test_physics_suite_conus(self):
        """WRF's default test/em_real namelist: physics_suite CONUS, -1 options, gwd_opt and fractional_seaice."""
        text = ("&time_control /\n&domains time_step = 90, max_dom = 1 /\n"
                "&physics physics_suite = 'CONUS', mp_physics = -1, cu_physics = -1, ra_lw_physics = -1,\n"
                " ra_sw_physics = -1, bl_pbl_physics = -1, sf_sfclay_physics = -1, sf_surface_physics = -1,\n"
                " radt = 15, fractional_seaice = 1 /\n&dynamics gwd_opt = 1, diff_opt = 2, km_opt = 4 /\n")
        t = WrfTranslator(parse_namelist(real_case(text)))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        expect = {"mp_physics": 8, "cu_physics": 6, "ra_lw_physics": 4, "ra_sw_physics": 4, "bl_pbl_physics": 2,
                  "sf_sfclay_physics": 2, "sf_surface_physics": 2, "fractional_seaice": 1}
        for k, v in expect.items():
            self.assertEqual(sec["phys"][k], v, k)
        self.assertEqual(sec["dyn"]["gwd_opt"], 1)

    def test_sst_update(self):
        """sst_update = 1: the auxinput4 interval and a custom wrflowinp name."""
        text = ("&time_control auxinput4_inname = 'lowinp_d<domain>', auxinput4_interval = 180,\n"
                " io_form_auxinput4 = 2 /\n&domains time_step = 60 /\n&physics sst_update = 1, mp_physics = 6, sf_sfclay_physics = 1,\n"
                " sf_surface_physics = 2, bl_pbl_physics = 1 /\n")
        t = WrfTranslator(parse_namelist(real_case(text)))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sst_update"], 1)
        self.assertEqual(sec["phys"]["auxinput4_interval"], 180)
        self.assertEqual(sec["real"]["wrflowinp"], "lowinp_d01")
        # an interval below 0 (an alarm that never rings) is not supported
        t = WrfTranslator(parse_namelist(real_case(text.replace("auxinput4_interval = 180", "auxinput4_interval = -60"))))
        t.translate()
        self.assertTrue(any("auxinput4_interval < 0" in e for e in t.errors), t.errors)

    def test_sst_update_interval_and_time_step(self):
        """auxinput4_interval that is not a multiple of the time step: WRF's AUXINPUT4 alarm rings at the first step
        past the interval (ESMF_ClockAdvance), input_wrf finds no record of that time in wrflowinp and WRF stops with
        'Could not find matching time in input file' (share/input_wrf.F). An error, not a run that never reads the
        later records (6 h = 21600 s is not a multiple of 70 s; it is one of 60 s and of 50 s)."""
        text = ("&time_control auxinput4_inname = 'wrflowinp_d<domain>', auxinput4_interval = 360,\n"
                " io_form_auxinput4 = 2 /\n&domains time_step = {dt} /\n&physics sst_update = 1, mp_physics = 6,\n"
                " sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1 /\n")
        for dt in (60, 50):
            t = WrfTranslator(parse_namelist(real_case(text.format(dt=dt))))
            t.translate()
            self.assertEqual(t.errors, [], dt)
        t = WrfTranslator(parse_namelist(real_case(text.format(dt=70))))
        t.translate()
        self.assertTrue(any("auxinput4_interval" in e and "time step" in e for e in t.errors), t.errors)

    def test_sst_skin_tmn_update(self):
        """sst_skin = 1 and tmn_update = 1 (with lagday) with Noah; the other LSMs, lagday = 1, values other than 0 / 1
        and the adaptive time step are errors; lagday without tmn_update has no effect."""
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 1,\n"
                " sf_surface_physics = {lsm}, bl_pbl_physics = 1, {opts} /\n")
        t = WrfTranslator(parse_namelist(real_case(base.format(lsm=2, opts="sst_skin = 1, tmn_update = 1"))))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sst_skin"], 1)
        self.assertEqual(sec["phys"]["tmn_update"], 1)
        self.assertNotIn("lagday", sec["phys"])
        t = WrfTranslator(parse_namelist(real_case(base.format(lsm=2, opts="tmn_update = 1, lagday = 5"))))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["lagday"], 5)
        self.assertNotIn("sst_skin", sec["phys"])
        t = WrfTranslator(parse_namelist(real_case(base.format(lsm=2, opts="lagday = 5"))))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertNotIn("lagday", sec["phys"])
        self.assertTrue(any("lagday = 5" in n and "tmn_update = 0" in n for n in t.notices), t.notices)
        for lsm, opts, err in ((4, "sst_skin = 1", "sst_skin = 1 is supported with sf_surface_physics = 2"),
                               (1, "tmn_update = 1", "tmn_update = 1 is supported with sf_surface_physics = 2"),
                               (2, "tmn_update = 1, lagday = 1", "requires lagday=150"),
                               (2, "sst_skin = 2", "sst_skin = 2 is not supported")):
            t = WrfTranslator(parse_namelist(real_case(base.format(lsm=lsm, opts=opts))))
            t.translate()
            self.assertIn(err, " ".join(t.errors), f"{lsm} {opts}: {t.errors}")

    def test_physics_suite_tropical_keeps_explicit_values(self):
        text = ("&time_control /\n&domains time_step = 60 /\n"
                "&physics physics_suite = 'tropical', cu_physics = 1 /\n")
        t = WrfTranslator(parse_namelist(real_case(text)))
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["mp_physics"], 6)
        self.assertEqual(sec["phys"]["cu_physics"], 1)
        self.assertEqual(sec["phys"]["bl_pbl_physics"], 1)
        self.assertEqual(sec["phys"]["sf_sfclay_physics"], 1)

    def test_physics_suite_errors(self):
        for fragment, expected_err in [
                ("&physics mp_physics = -1 /", "needs a physics_suite"),
                ("&physics physics_suite = 'arctic' /", "not recognized"),
                # setup_physics_suite: TRIM drops the trailing blanks only
                ("&physics physics_suite = ' conus' /", "not recognized"),
                ("&physics physics_suite = 'co nus' /", "not recognized"),
                ("&dynamics gwd_opt = 2 /", "gwd_opt = 2"),
                ("&physics sf_sfclay_physics = 1, sf_surface_physics = 2, fractional_seaice = 2 /",
                 "fractional_seaice = 2"),
                ("&physics sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 2 /",
                 "use myjsfc scheme"),
                ("&physics sf_sfclay_physics = 2, sf_surface_physics = 2, bl_pbl_physics = 1 /",
                 "use sfclay scheme"),
                ("&physics sf_sfclay_physics = 2, sf_surface_physics = 2, bl_pbl_physics = 2, isfflx = 0 /",
                 "uninitialised memory")]:
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{fragment}\n")))
            t.translate()
            self.assertIn(expected_err, " ".join(t.errors), fragment)

    def test_gwd_opt_gsl(self):
        """gwd_opt = 3 (NOAA/GSL drag) with gwd_diags: one domain with YSU; refused with another PBL, on nests, and
        gwd_diags other than 0 / 1."""
        ysu = "&physics sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1 /\n"
        for diags, want in (("", None), (", gwd_diags = 0", None), (", gwd_diags = 1", 1)):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control /\n&domains time_step = 60 /\n{ysu}&dynamics gwd_opt = 3{diags} /\n")))
            sec = t.translate()
            self.assertEqual(t.errors, [], diags)
            self.assertEqual(sec["dyn"]["gwd_opt"], 3)
            self.assertEqual(sec["dyn"].get("gwd_diags"), want, diags)
        for frag, err in (
                ("&physics sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 5 /\n"
                 "&dynamics gwd_opt = 3 /", "gwd_opt = 3 (NOAA/GSL drag) with bl_pbl_physics = 5"),
                (ysu + "&dynamics gwd_opt = 3, gwd_diags = 2 /", "gwd_diags = 2")):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{frag}\n")))
            t.translate()
            self.assertIn(err, " ".join(t.errors), frag)
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(f"&time_control /\n{doms}{ysu}&dynamics gwd_opt = 3, 0 /\n"))
        t.translate()
        self.assertTrue(any("gwd_opt = 3 (NOAA/GSL drag) on a nested run" in e for e in t.errors), t.errors)
        t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{ysu}"
                                                   "&dynamics gwd_opt = 1, gwd_diags = 1 /\n")))
        t.translate()
        self.assertTrue(any("gwd_diags = 1: no effect" in n for n in t.notices), t.notices)

    def test_shinhong_pbl(self):
        """bl_pbl_physics = 11 (Shin-Hong): with sf_sfclay_physics = 1 on one domain, its options passed on (the
        defaults left out); refused with another surface layer, on nests, and with shinhong_scu_mixing and
        shinhong_nonlocal_flux both .true."""
        sh = "&physics sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 11"
        for opts, want in (("", {}), (", shinhong_nonlocal_flux = .false., shinhong_scu_mixing = .true., "
                                      "shinhong_ke_dissipation = .true., shinhong_tke_diag = 1",
                                      {"shinhong_nonlocal_flux": False, "shinhong_scu_mixing": True,
                                       "shinhong_ke_dissipation": True})):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{sh}{opts} /\n")))
            sec = t.translate()
            self.assertEqual(t.errors, [], opts)
            self.assertEqual(sec["phys"]["bl_pbl_physics"], 11)
            self.assertEqual({k: v for k, v in sec["phys"].items() if k.startswith("shinhong_")}, want, opts)
            self.assertTrue(any("wrf-model/WRF PR 2376" in w for w in t.warnings), t.warnings)
        for frag, err in (
                ("&physics sf_sfclay_physics = 5, sf_surface_physics = 2, bl_pbl_physics = 11 /",
                 "bl_pbl_physics = 11 (Shin-Hong) needs sf_sfclay_physics = 1"),
                (sh + ", shinhong_scu_mixing = .true. /", "shinhong_scu_mixing = .true. and shinhong_nonlocal_flux")):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{frag}\n")))
            t.translate()
            self.assertIn(err, " ".join(t.errors), frag)
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        t = WrfTranslator(parse_namelist(f"&time_control /\n{doms}{sh} /\n"))
        t.translate()
        self.assertTrue(any("bl_pbl_physics = 11 (Shin-Hong) on a nested run" in e for e in t.errors), t.errors)

    def test_nest_gwd_opt_equal_or_zero(self):
        """check_a_mundo: a nest's gwd_opt is domain 1's or 0."""
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        for gwd, bad in (("0, 1", True), ("1, 0", False), ("1", False), ("1, 1", False)):
            t = WrfTranslator(parse_namelist(f"&time_control /\n{doms}&dynamics gwd_opt = {gwd} /\n"))
            t.translate()
            self.assertEqual(any("gwd_opt must be equal for all domains" in e for e in t.errors), bad, gwd)

    def test_nest_mynn_options_checked_on_every_domain(self):
        """sf_mynn_sfcflux_land / _water are max_domains options: CPPWRF needs one value on all domains; the GFS
        forms (land 4, water 5) are not ported."""
        doms = ("&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30,"
                " parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3 /\n")
        phys = "mp_physics = 6, 6, sf_sfclay_physics = 5, 5, sf_surface_physics = 2, 2, bl_pbl_physics = 5, 5"
        for opt, bad in (("sf_mynn_sfcflux_water = 1, 0", True), ("sf_mynn_sfcflux_water = 1, 1", False),
                         ("sf_mynn_sfcflux_water = 1", False), ("sf_mynn_sfcflux_land = 0, 2", True),
                         ("sf_mynn_sfcflux_land = 0", False), ("sf_mynn_sfcflux_water = 0, 0", False),
                         ("sf_mynn_sfcflux_land = 2, 2", False), ("sf_mynn_sfcflux_water = 2*5", True),
                         ("sf_mynn_sfcflux_land = 2*4", True)):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n{doms}&physics {phys}, {opt} /\n")))
            t.translate()
            self.assertEqual(any("sf_mynn_sfcflux" in e for e in t.errors), bad, (opt, t.errors))

    def test_mynn_pbl_surface_layers(self):
        """module_physics_init.F pbl_init: the MYNN PBL runs with sf_sfclay_physics 5, 1 or 2 and stops otherwise;
        CPPWRF rejects it with fractional_seaice = 1 (sfclayrev / MYJSFC sea-ice wrappers not verified with MYNN)."""
        for sf, extra, err in (("1", "", None), ("2", "", None), ("5", "", None),
                               ("0", "", "needs sf_sfclay_physics = 1, 2 or 5"),
                               ("1", ", fractional_seaice = 1", "fractional_seaice = 1 is not supported"),
                               ("2", ", fractional_seaice = 1", "fractional_seaice = 1 is not supported")):
            phys = f"&physics mp_physics = 8, sf_sfclay_physics = {sf}, sf_surface_physics = 2, bl_pbl_physics = 5{extra} /"
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{phys}\n")))
            cfg = t.translate()
            if err is None:
                self.assertEqual(t.errors, [], (sf, extra))
                self.assertEqual((cfg["phys"]["bl_pbl_physics"], cfg["phys"]["sf_sfclay_physics"]), (5, int(sf)))
            else:
                self.assertIn(err, " ".join(t.errors), (sf, extra))

    def test_dudhia_shortwave(self):
        # RRTMG LW with Dudhia SW (module_ra_sw.F); swrad_scat (swinit) only with Dudhia
        for extra, scat in (("", None), (", swrad_scat = 0.5", 0.5)):
            phys = f"&physics ra_lw_physics = 4, ra_sw_physics = 1, radt = 15, sf_sfclay_physics = 1, sf_surface_physics = 2{extra} /"
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{phys}\n")))
            cfg = t.translate()
            self.assertEqual(t.errors, [], extra)
            self.assertEqual((cfg["phys"]["ra_lw_physics"], cfg["phys"]["ra_sw_physics"]), (4, 1))
            self.assertEqual(cfg["phys"].get("swrad_scat"), scat)
        phys = "&physics ra_lw_physics = 4, ra_sw_physics = 4, sf_sfclay_physics = 1, sf_surface_physics = 2, swrad_scat = 0.5 /"
        t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{phys}\n")))
        cfg = t.translate()
        self.assertEqual(t.errors, [])
        self.assertNotIn("swrad_scat", cfg["phys"])

    def test_rrtm_longwave(self):
        # RRTM LW (module_ra_rrtm.F) with RRTMG or Dudhia SW
        for sw in (4, 1):
            phys = f"&physics ra_lw_physics = 1, ra_sw_physics = {sw}, radt = 15, sf_sfclay_physics = 1, sf_surface_physics = 2 /"
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{phys}\n")))
            cfg = t.translate()
            self.assertEqual(t.errors, [], sw)
            self.assertEqual((cfg["phys"]["ra_lw_physics"], cfg["phys"]["ra_sw_physics"]), (1, sw))

    def test_monotonic_advection(self):
        # moist_adv_opt / scalar_adv_opt / tke_adv_opt = 2: advect_scalar_mono on the last RK stage (module_em.F)
        t = WrfTranslator(parse_namelist(real_case(
            "&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, bl_pbl_physics = 1, sf_sfclay_physics = 1, sf_surface_physics = 2 /\n"
            "&dynamics moist_adv_opt = 2, scalar_adv_opt = 2, diff_opt = 2, km_opt = 2, tke_adv_opt = 2 /\n")))
        d = t.translate()["dyn"]
        self.assertEqual(t.errors, [])
        self.assertEqual((d["moist_adv_opt"], d["scalar_adv_opt"], d["tke_adv_opt"]), (2, 2, 2))

    def test_weno_advection(self):
        # 3 / 4: advect_scalar_weno / advect_scalar_wenopd on the last RK stage (any h/v_sca_adv_order)
        for opt in (3, 4):
            t = WrfTranslator(parse_namelist(real_case(
                "&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, bl_pbl_physics = 1, "
                f"sf_sfclay_physics = 1, sf_surface_physics = 2 /\n&dynamics moist_adv_opt = {opt}, scalar_adv_opt = {opt}, diff_opt = 2, "
                f"km_opt = 2, tke_adv_opt = {opt} /\n")))
            d = t.translate()["dyn"]
            self.assertEqual(t.errors, [])
            self.assertEqual((d["moist_adv_opt"], d["scalar_adv_opt"], d["tke_adv_opt"]), (opt, opt, opt))

    def test_weno_momentum_advection(self):
        # momentum_adv_opt 3: advect_weno_u / _v / _w on the last RK stage; 1 is the default (not written)
        base = "&time_control /\n&domains time_step = 60 /\n&physics sf_sfclay_physics = 1, sf_surface_physics = 2 /\n"
        for opt, want, err in ((3, 3, None), (1, None, None), (2, None, "momentum_adv_opt = 2"),
                               (4, None, "momentum_adv_opt = 4")):
            t = WrfTranslator(parse_namelist(real_case(base + f"&dynamics momentum_adv_opt = {opt} /\n")))
            d = t.translate()["dyn"]
            if err:
                self.assertIn(err, " ".join(t.errors), opt)
            else:
                self.assertEqual(t.errors, [], opt)
                self.assertEqual(d.get("momentum_adv_opt"), want, opt)

    def test_unsupported_physics_and_dynamics_errors(self):
        cases = [
            # share/module_check_a_mundo.F: "bl_mynn_edmf > 0 requires both shcu_physics=0 & ishallow=0"
            ("&physics mp_physics = 6, sf_sfclay_physics = 5, bl_pbl_physics = 5, ishallow = 1 /",
             "requires shcu_physics = 0 and ishallow = 0"),
            ("&physics cu_physics = 3, clos_choice = 99 /", "clos_choice = 99"),
            ("&physics cu_physics = 1, kfeta_trigger = 2 /", "kfeta_trigger = 2"),
            ("&physics sf_surface_physics = 4, opt_crop = 1 /", "opt_crop = 1"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 0 /", "a longwave scheme needs a shortwave scheme"),
            ("&physics ra_lw_physics = 0, ra_sw_physics = 1 /", "a longwave scheme needs a shortwave scheme"),
            ("&physics ra_lw_physics = 1, ra_sw_physics = 0 /", "a longwave scheme needs a shortwave scheme"),
            ("&physics ra_lw_physics = 1, ra_sw_physics = 2 /", "ra_sw_physics = 2 is not supported"),
            ("&physics ra_lw_physics = 3, ra_sw_physics = 4 /", "ra_lw_physics = 3 is not supported"),
            ("&physics ra_lw_physics = 3, ra_sw_physics = 3 /", "CAM radiation (ra_lw_physics = 3 / ra_sw_physics = 3) "
             "is not ported"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 3 /", "CAM radiation"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 2 /", "ra_sw_physics = 2 is not supported"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 1, cu_physics = 3, cu_rad_feedback = .true. /",
             "cu_rad_feedback with Grell-Freitas cumulus and the Dudhia shortwave"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 4, aer_opt = 4 /", "aer_opt = 4"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 4, cldovrlp = 9 /", "cldovrlp = 9"),
            ("&physics ra_lw_physics = 4, ra_sw_physics = 4, cldovrlp = -1 /", "cldovrlp = -1"),
            ("&physics shcu_physics = 2 /", "shcu_physics"),
            # the diagnostics name WRF's group (Registry.EM_COMMON: shalwater_z0 &physics, scm_force_flux &scm)
            ("&physics shalwater_z0 = 2 /", "WRF &physics.shalwater_z0 = 2 (Shallow-water roughness"),
            ("&scm scm_force_flux = 1 /", "WRF &scm.scm_force_flux = 1 (Single-column model prescribed surface flux"),
            ("&physics topo_wind = 3 /", "topo_wind = [3]"),
            ("&dynamics moist_adv_opt = 5 /", "moist_adv_opt = 5"),
            ("&dynamics scalar_adv_opt = -1 /", "scalar_adv_opt = -1"),
            ("&dynamics diff_opt = 2, km_opt = 2, tke_adv_opt = 5 /", "tke_adv_opt = 5"),
            # module_advect_em.F advect_scalar_mono stops for h_sca_adv_order /= 5 and v_sca_adv_order /= 3, 5
            ("&dynamics moist_adv_opt = 2, h_mom_adv_order = 6, h_sca_adv_order = 6 /", "needs h_sca_adv_order = 5"),
            ("&dynamics tke_adv_opt = 2, v_mom_adv_order = 4, v_sca_adv_order = 4 /", "needs h_sca_adv_order = 5"),
            ("&dynamics diff_6th_opt = 3 /", "diff_6th_opt = 3"),
            ("&dynamics h_mom_adv_order = 5, h_sca_adv_order = 6 /", "h_sca_adv_order = 6"),
            ("&dynamics hybrid_opt = 9 /", "hybrid_opt = 9"),
        ]
        for fragment, expected_err in cases:
            text = f"&time_control /\n&domains time_step = 60 /\n{fragment}\n"
            nml = parse_namelist(real_case(text))
            t = WrfTranslator(nml)
            t.translate()
            joined = " ".join(t.errors)
            self.assertIn(expected_err, joined, f"Expected '{expected_err}' in errors for {fragment}, got {t.errors}")

    def test_real_case_needs_specified(self):
        # specified defaults to .false. (Registry); a real case without it has no lateral boundary condition on
        # domain 1 and wrf.exe stops in share/module_bc.F boundary_condition_check
        text = complete("&time_control /\n&domains time_step = 60 /\n")
        t = WrfTranslator(parse_namelist(text))
        t.translate()
        self.assertEqual(len(t.errors), 1, t.errors)
        self.assertIn("pass --case", t.errors[0])
        t = WrfTranslator(parse_namelist(text), override_case="real")
        t.translate()
        self.assertEqual(len(t.errors), 1, t.errors)
        self.assertIn("specified = .false. in a real case", t.errors[0])
        t = WrfTranslator(parse_namelist(real_case(text)), override_case="real")
        self.assertEqual(t.translate()["run"]["case"], "real")
        self.assertEqual(t.errors, [])

    def test_ishallow_without_grell_freitas(self):
        # WRF passes ishallow to the G3 and GF schemes only (phys/module_cumulus_driver.F) and check_a_mundo has no
        # rule for it with other cumulus schemes: Kain-Fritsch with ishallow = 1 runs as without it
        t = WrfTranslator(parse_namelist(real_case("&time_control /\n&domains time_step = 60 /\n"
                                                   "&physics sf_sfclay_physics = 1, sf_surface_physics = 2, cu_physics = 1, ishallow = 1 /\n")))
        t.translate()
        self.assertEqual(t.errors, [])

    def test_invalid_nest_configurations_errors(self):
        base = """
        &time_control input_from_file = .true., .true. /
        &domains
         time_step = 60, max_dom = 2, dx = 30000, 10000, dy = 30000, 10000,
         e_we = 120, {e_we}, e_sn = 90, 91, e_vert = 45, {e_vert},
         parent_id = 0, 1, i_parent_start = 1, {i_start}, j_parent_start = 1, 30,
         parent_grid_ratio = 1, 3, parent_time_step_ratio = 1, 3{extra}
        /
        &bdy_control specified = .true., .false. /
        """

        def errors(e_we=121, e_vert=45, i_start=40, extra=""):
            t = WrfTranslator(parse_namelist(complete(base.format(e_we=e_we, e_vert=e_vert, i_start=i_start, extra=extra))))
            t.translate()
            return t.errors

        self.assertEqual(errors(), [])
        # 1. (e_we - s_we) not a multiple of parent_grid_ratio: "Nested dimensions are illegal" (dyn_em/start_em.F)
        e = errors(e_we=120)
        self.assertEqual(len(e), 1, e)
        self.assertIn("not divisible by parent_grid_ratio", e[0])

        # 2. the nest (40 parent cells from i_parent_start) must end 2 parent cells inside d01 (nx = 119): SINT's
        # stencil reaches 2 cells beyond the nest; 78 + 40 - 1 = 117 is the last allowed end
        self.assertEqual(errors(i_start=78), [])
        for i_start in (79, 100):
            e = errors(i_start=i_start)
            self.assertEqual(len(e), 1, e)
            self.assertIn("reaches within 2 cells of parent domain d01's edge", e[0])

        # 3. Mismatched e_vert and invalid smooth_option
        e = errors(e_vert=60, extra=",\n         smooth_option = 5")
        self.assertTrue(any("e_vert" in x for x in e), e)
        self.assertTrue(any("smooth_option = 5" in x for x in e), e)

        # 4. Noah-MP with nests: translated (FP64 against WRF with the Registry fix of the Noah-MP integer fields'
        # nest interpolation, stock -r8 aborts) with a warning: FP32 matches stock real*4 (crops / irrigation refused)
        t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                  "&physics sf_surface_physics = 4, 4, sf_sfclay_physics = 1, 1 /\n")))
        out = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(out["phys"]["sf_surface_physics"], 4)
        self.assertTrue(any("Noah-MP" in x and "FP32 matches stock WRF real*4" in x for x in t.warnings), t.warnings)

        # 5. aerosol-aware Thompson (mp_physics 28) with nests: translated, no precision warning (FP64 and FP32: TAN3;
        # wif_input_opt = 1, the nest's wrfinput from real.exe with mp_physics 28: TAN3W)
        t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                  "&physics mp_physics = 28, 28, sf_sfclay_physics = 1, 1, "
                                                  "sf_surface_physics = 2, 2 /\n")))
        out = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(out["phys"]["mp_physics"], 28)
        self.assertFalse(any("mp_physics = 28" in x for x in t.warnings), t.warnings)
        t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40,
                                                              extra=",\n         wif_input_opt = 1") +
                                                  "&physics mp_physics = 28, 28, sf_sfclay_physics = 1, 1, "
                                                  "sf_surface_physics = 2, 2 /\n")))
        out = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual((out["phys"]["mp_physics"], out["phys"]["wif_input_opt"]), (28, 1))
        self.assertFalse(any("mp_physics = 28" in x for x in t.warnings), t.warnings)

        # 6. P3 (mp_physics 50 / 51) with nests: translated with the FP64-only warning
        for mp in (50, 51):
            t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                      f"&physics mp_physics = {mp}, {mp}, sf_sfclay_physics = 1, 1, "
                                                      "sf_surface_physics = 2, 2 /\n")))
            out = t.translate()
            self.assertEqual(t.errors, [])
            self.assertEqual(out["phys"]["mp_physics"], mp)
            self.assertFalse(any("(P3) with nests" in x for x in t.warnings), t.warnings)  # FP32 proven too

        # 7. RUC (sf_surface_physics 3) with nests: translated with the FP64-only warning
        t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                  "&physics sf_surface_physics = 3, 3, sf_sfclay_physics = 1, 1, "
                                                  "num_soil_layers = 9, mp_physics = 6, 6 /\n")))
        out = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(out["phys"]["sf_surface_physics"], 3)
        self.assertFalse(any("(RUC) with nests" in x for x in t.warnings), t.warnings)  # FP32 proven too
        for phys in ("num_soil_layers = 6, mp_physics = 6, 6", "num_soil_layers = 9, mp_physics = 6, 6, "
                     "sf_sfclay_physics = 2, 2, bl_pbl_physics = 2, 2"):
            t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                      f"&physics sf_surface_physics = 3, 3, {phys} /\n")))
            t.translate()
            self.assertTrue(any("(RUC) with nests is supported with num_soil_layers = 9" in x for x in t.errors),
                            (phys, t.errors))
        # 8. the lake model with nests: translated (FP64 and FP32, no warning) when the lake options are the same on
        # every domain; the lake on d01 only (d02 has the Registry default 0) or other per-domain values are errors
        lk = ("&physics sf_surface_physics = 2, 2, sf_sfclay_physics = 1, 1, mp_physics = 6, 6, "
              "use_lakedepth = 0, 0, {lake} /\n")
        t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                  lk.format(lake="sf_lake_physics = 1, 1"))))
        out = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual((out["phys"]["sf_lake_physics"], out["phys"]["use_lakedepth"]), (1, 0))
        self.assertFalse(any("sf_lake_physics = 1 with nests" in x for x in t.warnings), t.warnings)  # FP32 proven too
        for lake, key in (("sf_lake_physics = 1", "sf_lake_physics"),
                          ("sf_lake_physics = 1, 1, lakedepth_default = 50., 10.", "lakedepth_default"),
                          ("sf_lake_physics = 1, 1, lake_min_elev = 5., 1.", "lake_min_elev")):
            t = WrfTranslator(parse_namelist(complete(base.format(e_we=121, e_vert=45, i_start=40, extra="") +
                                                      lk.format(lake=lake))))
            t.translate()
            self.assertTrue(any(key in x and "differing between the domains" in x for x in t.errors), (lake, t.errors))


class TestWrfNamelistSemantics(unittest.TestCase):
    """WRF's namelist read, check_a_mundo, start_em and input_wrf rules (variants_pm_R32_*.txt on the VM)."""

    NEST = ("&time_control input_from_file = .true., .true. /\n"
            "&domains time_step = 60, max_dom = 2, e_we = 120, 121, e_sn = 90, 91, e_vert = 45, 45, dx = 15000,"
            " dy = 15000, parent_id = 0, 1, i_parent_start = 1, 40, j_parent_start = 1, 30, parent_grid_ratio = 1, 3,"
            " parent_time_step_ratio = 1, 3 /\n&bdy_control specified = .true., .false. /\n")
    FULL = ("&time_control /\n&domains time_step = 60, dx = 15000, dy = 15000 /\n"
            "&physics mp_physics = 0, cu_physics = 0, ra_lw_physics = 0, ra_sw_physics = 0, bl_pbl_physics = 0,"
            " sf_sfclay_physics = 0, sf_surface_physics = 0 /\n&dynamics diff_opt = 0, km_opt = 1 /\n"
            "&bdy_control specified = .true. /\n")

    @staticmethod
    def translate(text, **kw):
        t = WrfTranslator(parse_namelist(complete(text)), **kw)
        return t, t.translate()

    @staticmethod
    def errors(text):
        t = WrfTranslator(parse_namelist(text))
        t.translate()
        return t.errors

    def test_parser_fortran_semantics(self):
        # config_reads.inc: REWIND and one READ per group (a repeated group is not read); key(i) assigns from
        # element i, a repeated key again from its first element, null values keep the element
        nml = parse_namelist("&physics cudt = 5, 5, cudt(2) = 0, radt = , 10, bldt = 1, bldt = 2 /\n"
                             "&dynamics km_opt = 2*, 4 /\n&physics cudt = 9 /\n")
        self.assertEqual(nml["physics"]["cudt"], [5, 0])
        self.assertEqual(nml["physics"]["radt"], [None, 10])
        self.assertEqual(nml["physics"]["bldt"], [2])
        self.assertEqual(nml["dynamics"]["km_opt"], [None, None, 4])
        # gfortran's logical input: an optional '.', then T or F (true, F, .tru); a number is an error
        nml = parse_namelist("&bdy_control specified = true, nested = F, periodic_x = .tru /\n")
        self.assertEqual(nml["bdy_control"], {"specified": [True], "nested": [False], "periodic_x": [True]})
        with self.assertRaises(NamelistParseError):
            parse_namelist("&bdy_control specified = 1 /\n")
        # radt(1) unset: the Registry default 0
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 2*1, radt(2) = 3 /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("radt", sec["phys"])
        self.assertEqual(sec["d02"]["phys_radt"], 3)

    def test_iofields_input_streams(self):
        # modify_io_masks1 changes what input_wrf reads from any input stream; CPPWRF reads wrfinput (i:0), wrflowinp
        # (i:4) and wrffdda (i:10) whole, also with --format native (no WrfHistory to check it): an error each;
        # output stream changes (h:0, ...) and other input streams pass
        with tempfile.TemporaryDirectory() as d:
            for line, bad in (("-:i:10:q_ndg_old,q_ndg_new", True), ("+:i:4:sst", True), ("-:i:0:tsk", True),
                              ("+:i:010:u_ndg_old", True), ("-:h:0:rainc", False), ("+:i:11:sst", False)):
                path = os.path.join(d, "iof.txt")
                with open(path, "w") as f:
                    f.write(line + "\n")
                t, _ = self.translate(self.FULL.replace("&time_control /",
                                                        f"&time_control iofields_filename = '{path}' /"))
                hit = [e for e in t.errors if "input stream changes" in e]
                self.assertEqual(bool(hit), bad, (line, t.errors))
                if bad:
                    self.assertIn("wrffdda", hit[0])
            # READ(strmid,'(I3)'): -0 is stream 0; a line of an unknown stream type keeps the last known one
            # (strmtyp_int); ++0 is a Fortran read error
            for text, want in (("-:i:-0:tsk\n", "input stream changes"), ("+:i:11:sst\n-:x:10:u_ndg_old\n", "input stream changes"),
                               ("+:h:0:rainc\n-:x:10:u_ndg_old\n", None), ("+:i:++0:tsk\n", "bad stream id"),
                               # get_fieldstr: the stream type of a line with a bad operation still counts; a
                               # missing field list is no error, the stream id is still read (++0, ':ts' of
                               # '+:i::tsk': read errors); ':0' of '+:i::0:tsk' too; Unicode digits are no digits
                               ("+++:i:11:sst\n-:x:0:tsk\n", "input stream changes"), ("+:i:++0\n", "bad stream id"),
                               ("+:i::tsk\n", "bad stream id"), ("+:i::0:tsk\n", "bad stream id"),
                               ("+:i:\u00b2:tsk\n", "bad stream id"), ("+:i:0\n", None)):
                path = os.path.join(d, "iof.txt")
                with open(path, "w") as f:
                    f.write(text)
                t, _ = self.translate(self.FULL.replace("&time_control /",
                                                        f"&time_control iofields_filename = '{path}' /"))
                if want:
                    self.assertTrue(any(want in e for e in t.errors), (text, t.errors))
                else:
                    self.assertFalse(any("stream" in e for e in t.errors), (text, t.errors))

    def test_urban_canopy(self):
        # sf_urban_physics = 1 (single-layer UCM) with Noah on one domain, URBPARM.TBL or URBPARM_LCZ.TBL
        # (use_wudapt_lcz = 1); BEP / BEP+BEM with another PBL, other land surfaces, distributed drag,
        # nests and restarts are errors
        noah = self.FULL.replace("bl_pbl_physics = 0,", "bl_pbl_physics = 1,").replace(
            "sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, sf_surface_physics = 2")
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_urban_physics = 1, use_wudapt_lcz = 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sf_urban_physics"], 1)
        self.assertEqual(sec["phys"]["use_wudapt_lcz"], 1)
        self.assertFalse(any("verification tier" in w for w in t.warnings), t.warnings)
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_urban_physics = 1, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("use_wudapt_lcz", sec["phys"])
        # BEP (sf_urban_physics = 2) with Noah and YSU on one domain; with another PBL, use_wudapt_lcz or a restart
        # an error
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_urban_physics = 2, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sf_urban_physics"], 2)
        for extra, msg in (("sf_urban_physics = 2, use_wudapt_lcz = 1", "BEP) with use_wudapt_lcz = 1"),
                           ("sf_urban_physics = 2, slucm_distributed_drag = .true.", "slucm_distributed_drag"),
                           ("sf_urban_physics = 2, fractional_seaice = 1", "BEP) with fractional_seaice = 1"),
                           ("sf_urban_physics = 3, fractional_seaice = 1", "BEP+BEM) with fractional_seaice = 1")):
            errs = self.errors(complete(noah.replace("&physics ", "&physics " + extra + ", ")))
            self.assertTrue(any(msg in e for e in errs), (extra, errs))
        boulac = noah.replace("bl_pbl_physics = 1,", "bl_pbl_physics = 8,")
        t, sec = self.translate(boulac.replace("&physics ", "&physics sf_urban_physics = 2, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sf_urban_physics"], 2)
        self.assertTrue(any("BouLac): CPPWRF matches WRF in FP64 only" in w for w in t.warnings), t.warnings)
        myj = noah.replace("bl_pbl_physics = 1,", "bl_pbl_physics = 2,")
        errs = self.errors(complete(myj.replace("&physics ", "&physics sf_urban_physics = 2, ")))
        self.assertTrue(any("BEP) with bl_pbl_physics = 2" in e for e in errs), errs)
        # restarts resume (WRF's wrfrst files: suite cases BP4R, BM4R)
        rst = noah.replace("&physics ", "&physics sf_urban_physics = 2, ").replace("&time_control /",
                                                                                  "&time_control restart = .true. /")
        self.assertFalse(any("restart = .true. with sf_urban_physics" in e for e in self.errors(complete(rst))))
        # BEP+BEM (3) likewise
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_urban_physics = 3, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sf_urban_physics"], 3)
        errs = self.errors(complete(boulac.replace("&physics ", "&physics sf_urban_physics = 3, ")))
        self.assertTrue(any("BEP+BEM) with bl_pbl_physics = 8" in e for e in errs), errs)
        rst3 = noah.replace("&physics ", "&physics sf_urban_physics = 3, ").replace("&time_control /",
                                                                                   "&time_control restart = .true. /")
        self.assertFalse(any("restart = .true. with sf_urban_physics" in e for e in self.errors(complete(rst3))))
        # ... and with sf_sfclay_physics = 1 only (BP4, BPL4, BM4)
        sfc91 = noah.replace("sf_sfclay_physics = 1, sf_surface_physics = 2", "sf_sfclay_physics = 91, sf_surface_physics = 2")
        for su in (2, 3):
            errs = self.errors(complete(sfc91.replace("&physics ", f"&physics sf_urban_physics = {su}, ")))
            self.assertTrue(any("with sf_sfclay_physics = 91 is not supported" in e for e in errs), errs)
        # BEP and BEP+BEM are proven at a fixed time step only (BP4, BM4)
        for su, nm in ((2, "BEP"), (3, "BEP+BEM")):
            adapt = noah.replace("&physics ", f"&physics sf_urban_physics = {su}, ").replace(
                "&domains ", "&domains use_adaptive_time_step = .true., ")
            self.assertTrue(any(f"sf_urban_physics = {su} ({nm}) with use_adaptive_time_step" in e
                                for e in self.errors(complete(adapt))), su)
        for extra, msg in (("sf_urban_physics = 4", "sf_urban_physics = 4"),
                           ("sf_urban_physics = 1, slucm_distributed_drag = .true.", "slucm_distributed_drag"),
                           ("sf_urban_physics = 1, use_wudapt_lcz = 2", "use_wudapt_lcz = 2"),
                           ("use_wudapt_lcz = 1", "use_wudapt_lcz")):
            errs = self.errors(complete(noah.replace("&physics ", "&physics " + extra + ", ")))
            self.assertTrue(any(msg in e for e in errs), (extra, errs))
        slab = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, "
                                 "sf_surface_physics = 1").replace("&physics ", "&physics sf_urban_physics = 1, ")
        self.assertTrue(any("Noah LSM" in e for e in self.errors(complete(slab))))
        rst = noah.replace("&physics ", "&physics sf_urban_physics = 1, ").replace("&time_control /",
                                                                                  "&time_control restart = .true. /")
        # a resumed UCM run: with URBPARM.TBL translated, with use_wudapt_lcz = 1 an error
        self.assertFalse(any("sf_urban_physics" in e for e in self.errors(complete(rst))))
        lczr = rst.replace("&physics ", "&physics use_wudapt_lcz = 1, ")
        self.assertTrue(any("restart = .true. with sf_urban_physics = 1 and use_wudapt_lcz = 1" in e
                            for e in self.errors(complete(lczr))))

    def test_lake_model(self):
        # sf_lake_physics = 1 (the CLM lake model) with Noah / Noah-MP on one domain with a fixed time step; the
        # lakeini options pass on; other values, other land surfaces, nests, SST update / skin SST / fractional sea
        # ice and the adaptive time step are errors
        noah = self.FULL.replace("bl_pbl_physics = 0,", "bl_pbl_physics = 1,").replace(
            "sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, sf_surface_physics = 2")
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_lake_physics = 1, use_lakedepth = 0, "
                                                          "lakedepth_default = 10., lake_min_elev = 3., "))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["sf_lake_physics"], sec["phys"]["use_lakedepth"]), (1, 0))
        self.assertEqual((sec["phys"]["lakedepth_default"], sec["phys"]["lake_min_elev"]), (10.0, 3.0))
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_lake_physics = 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["use_lakedepth"], sec["phys"]["lakedepth_default"],
                          sec["phys"]["lake_min_elev"]), (1, 50.0, 5.0))
        t, sec = self.translate(noah)
        self.assertNotIn("sf_lake_physics", sec.get("phys", {}))
        # without the lake model its options have no effect (WRF reads them only in lakeini / Lake)
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_lake_physics = 0, use_lakedepth = 0, "
                                                          "lakedepth_default = 10., lake_min_elev = 10., "))
        self.assertEqual(t.errors, [])
        self.assertFalse(any(k in sec.get("phys", {}) for k in ("use_lakedepth", "lakedepth_default", "lake_min_elev")))
        for extra, msg in (("sf_lake_physics = 2", "sf_lake_physics = [2]"),
                           ("sf_lake_physics = 1, use_lakedepth = 2", "use_lakedepth = 2"),
                           ("sf_lake_physics = 1, sst_update = 1", "sst_update = 1"),
                           ("sf_lake_physics = 1, fractional_seaice = 2", "fractional_seaice = 2"),
                           ("sf_lake_physics = 1, sst_skin = 1", "sst_skin = 1"),
                           ("sf_lake_physics = 1, fractional_seaice = 1", "fractional_seaice = 1")):
            errs = self.errors(complete(noah.replace("&physics ", "&physics " + extra + ", ")))
            self.assertTrue(any(msg in e for e in errs), (extra, errs))
        slab = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, "
                                 "sf_surface_physics = 1").replace("&physics ", "&physics sf_lake_physics = 1, ")
        self.assertTrue(any("Noah (2) and Noah-MP (4)" in e for e in self.errors(complete(slab))))
        adapt = noah.replace("&physics ", "&physics sf_lake_physics = 1, ").replace(
            "&domains ", "&domains use_adaptive_time_step = .true., ")
        self.assertTrue(any("sf_lake_physics = 1 with use_adaptive_time_step" in e
                            for e in self.errors(complete(adapt))))

    def test_ocean_mixed_layer(self):
        # sf_ocean_physics = 1 (the 1-D ocean mixed layer) with sfclayrev and Noah / Noah-MP: the OML options pass on;
        # the 3-D PWP ocean (2), omlcall (renamed in WRF), other surface schemes, the lake model, SST update / skin SST,
        # the adaptive time step and oml_hml0 <= 0 with nests are errors
        noah = self.FULL.replace("bl_pbl_physics = 0,", "bl_pbl_physics = 1,").replace(
            "sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, sf_surface_physics = 2")
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_ocean_physics = 1, oml_hml0 = 20., "
                                                          "oml_gamma = 0.2, oml_relaxation_time = 3600., omdt = 1., "))
        self.assertEqual(t.errors, [])
        ph = sec["phys"]
        self.assertEqual((ph["sf_ocean_physics"], ph["oml_hml0"], ph["oml_gamma"], ph["oml_relaxation_time"]),
                         (1, 20.0, 0.2, 3600.0))
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_ocean_physics = 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["oml_hml0"], sec["phys"]["oml_gamma"], sec["phys"]["oml_relaxation_time"]),
                         (50.0, 0.14, 0.0))
        # without the ocean model its options have no effect
        t, sec = self.translate(noah.replace("&physics ", "&physics oml_hml0 = 20., oml_gamma = 0.2, "))
        self.assertEqual(t.errors, [])
        self.assertFalse(any(k in sec.get("phys", {}) for k in ("sf_ocean_physics", "oml_hml0", "oml_gamma")))
        for extra, msg in (("sf_ocean_physics = 3", "sf_ocean_physics = 3 is not supported"),
                           ("sf_ocean_physics = 2, omdt = 0.", "omdt > 0"),
                           ("omlcall = 1", "omlcall has been renamed"),
                           ("sf_ocean_physics = 1, sf_lake_physics = 1, use_lakedepth = 0", "sf_lake_physics = 1"),
                           ("sf_ocean_physics = 1, sst_update = 1", "sst_update = 1"),
                           ("sf_ocean_physics = 1, sst_skin = 1", "sst_skin = 1"),
                           ("sf_ocean_physics = 1, fractional_seaice = 1", "sf_ocean_physics = 1 with fractional_seaice = 1"),
                           ("sf_ocean_physics = 2, omdt = 1., fractional_seaice = 1",
                            "sf_ocean_physics = 2 with fractional_seaice = 1")):
            errs = self.errors(complete(noah.replace("&physics ", "&physics " + extra + ", ")))
            self.assertTrue(any(msg in e for e in errs), (extra, errs))
        slab = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, "
                                 "sf_surface_physics = 1").replace("&physics ", "&physics sf_ocean_physics = 1, ")
        self.assertTrue(any("Noah (2) or Noah-MP (4)" in e for e in self.errors(complete(slab))))
        adapt = noah.replace("&physics ", "&physics sf_ocean_physics = 1, ").replace(
            "&domains ", "&domains use_adaptive_time_step = .true., ")
        self.assertTrue(any("sf_ocean_physics = 1 with use_adaptive_time_step" in e
                            for e in self.errors(complete(adapt))))
        # on a two-way nest (OMLN3, FP64: a warning); with the Ferrier-Aligo microphysics there (proven apart only:
        # OMLN3, FEN3) an error
        nest = self.NEST + ("&physics sf_ocean_physics = 1, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, "
                            "bl_pbl_physics = 1, 1 /\n")
        t, sec = self.translate(nest)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["sf_ocean_physics"], 1)
        self.assertTrue(any("verified in FP64 only" in w for w in t.warnings), t.warnings)
        errs = self.errors(complete(nest.replace("&physics ", "&physics mp_physics = 5, 5, ")))
        self.assertTrue(any("sf_ocean_physics = 1 with nests and mp_physics = 5 (Ferrier-Aligo)" in e for e in errs),
                        errs)

    def test_pwp_ocean(self):
        # sf_ocean_physics = 2 (the 3-D PWP ocean): omdt, ocean_levels and oml_hml0 (omlinit) pass on, ocean_z / t / s
        # are real.exe's (a notice), OML1D's options have no effect; nests are an error
        noah = self.FULL.replace("bl_pbl_physics = 0,", "bl_pbl_physics = 1,").replace(
            "sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, sf_surface_physics = 2")
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_ocean_physics = 2, omdt = 3., oml_gamma = 0.2, ")
                                .replace("&domains ", "&domains ocean_levels = 20, ocean_z = 5., 15., "))
        self.assertEqual(t.errors, [])
        ph = sec["phys"]
        self.assertEqual((ph["sf_ocean_physics"], ph["omdt"], ph["ocean_levels"], ph["oml_hml0"]), (2, 3.0, 20, 50.0))
        self.assertNotIn("oml_gamma", ph)
        self.assertTrue(any("ocean_z" in n and "real.exe" in n for n in t.notices), t.notices)
        self.assertTrue(any("oml_gamma" in n and "no effect" in n for n in t.notices), t.notices)
        self.assertTrue(any("OM_*" in w for w in t.warnings), t.warnings)
        t, sec = self.translate(noah.replace("&physics ", "&physics sf_ocean_physics = 2, "))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["omdt"], sec["phys"]["ocean_levels"]), (1.0, 30))
        # proven with Noah only (PWP1, PWP2, PWPV): Noah-MP is an error (the OML accepts it)
        t, _ = self.translate(noah.replace("sf_surface_physics = 2", "sf_surface_physics = 4")
                              .replace("&physics ", "&physics sf_ocean_physics = 2, "))
        self.assertTrue(any("(the 3-D PWP ocean) with sf_surface_physics = 4 (Noah-MP)" in e for e in t.errors),
                        t.errors)
        t, _ = self.translate(noah.replace("sf_surface_physics = 2", "sf_surface_physics = 4")
                              .replace("&physics ", "&physics sf_ocean_physics = 1, "))
        self.assertFalse(any("Noah-MP" in e and "sf_ocean_physics" in e for e in t.errors), t.errors)

    def test_terrain_options(self):
        # topo_wind 1 / 2, slope_rad 1, topo_shading 1 (with shadlen) on one real-data domain; other values, nests and
        # slope_rad / topo_shading with the adaptive time step are errors
        noah = self.FULL.replace("bl_pbl_physics = 0,", "bl_pbl_physics = 1,").replace(
            "sf_sfclay_physics = 0, sf_surface_physics = 0", "sf_sfclay_physics = 1, sf_surface_physics = 2")
        t, sec = self.translate(noah.replace("&physics ", "&physics topo_wind = 2, slope_rad = 1, topo_shading = 1, "
                                                          "shadlen = 50000., "))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["topo_wind"], sec["phys"]["slope_rad"], sec["phys"]["topo_shading"]), (2, 1, 1))
        self.assertEqual(sec["phys"]["shadlen"], 50000.)
        t, sec = self.translate(noah.replace("&physics ", "&physics topo_wind = 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["topo_wind"], 1)
        self.assertNotIn("slope_rad", sec["phys"])
        for extra, msg in (("topo_wind = 3", "topo_wind = [3]"), ("slope_rad = 2", "slope_rad = [2]"),
                           ("topo_shading = 2", "topo_shading = [2]")):
            errs = self.errors(complete(noah.replace("&physics ", "&physics " + extra + ", ")))
            self.assertTrue(any(msg in e for e in errs), (extra, errs))
        # nests: topo_wind the same on every domain translates with the FP64-only warning; differing values (also a
        # nest without an entry: 0) and slope_rad / topo_shading are errors
        t = WrfTranslator(parse_namelist(complete(self.NEST + "&physics topo_wind = 1, 1 /\n")))
        t.translate()
        self.assertFalse(any("topo_wind" in e for e in t.errors), t.errors)
        self.assertTrue(any("topo_shading with nests" in x and "FP64 only" in x for x in t.warnings), t.warnings)
        t = WrfTranslator(parse_namelist(complete(self.NEST + "&physics slope_rad = 1, 1, topo_shading = 1, 1 /\n")))
        sec = t.translate()
        self.assertFalse(any("slope_rad" in e or "topo_shading" in e for e in t.errors), t.errors)
        self.assertEqual((sec["phys"]["slope_rad"], sec["phys"]["topo_shading"]), (1, 1))
        for phys, msg in (("topo_wind = 1", "topo_wind differing between the domains"),
                          ("topo_wind = 2, 1", "topo_wind differing between the domains"),
                          ("slope_rad = 1", "slope_rad differing between the domains"),
                          ("topo_shading = 1, 1, slope_rad = 1, 1, shadlen = 25000., 50000.",
                           "shadlen differing between the domains")):
            errs = self.errors(complete(self.NEST + f"&physics {phys} /\n"))
            self.assertTrue(any(msg in e for e in errs), (phys, errs))
        ad = noah.replace("&physics ", "&physics slope_rad = 1, ").replace("&domains ", "&domains use_adaptive_time_step = .true., ")
        self.assertTrue(any("use_adaptive_time_step are not" in e for e in self.errors(complete(ad))))

    def test_cu_rad_feedback_cldovrlp_0(self):
        # cldovrlp 0: RRTMG without clouds; cu_rad_feedback per domain (phy_init's icloud_cu); shallowcu_forced_ra
        # acts only with KF-CuP (cu_physics 10)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 1, 1, ra_lw_physics = 2*4, ra_sw_physics = 2*4, "
                                "cldovrlp = 0, cu_rad_feedback = .true., .false., shallowcu_forced_ra = 2*.true. /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["cldovrlp"], 0)
        self.assertEqual(sec["phys"]["cu_rad_feedback"], True)
        self.assertEqual(sec["d02"]["phys_cu_rad_feedback"], False)
        # a nest without an entry: the Registry default .false.
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 3, 3, cu_rad_feedback = .true. /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["d02"]["phys_cu_rad_feedback"], False)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 6, 6, cu_rad_feedback = .false., .true. /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("cu_rad_feedback", sec["phys"])
        self.assertEqual(sec["d02"]["phys_cu_rad_feedback"], True)

    def test_bmj_and_bmj_rad_feedback(self):
        # cu_physics = 2 (BMJ, verified: no tier warning); bmj_rad_feedback per domain, used by BMJ only; with
        # the radiation it needs cloud water and ice (QCCONV / QICONV go into the radiation's QC / QI)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 2, 2, bmj_rad_feedback = .true., .false. /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["cu_physics"], 2)
        self.assertEqual(sec["phys"]["bmj_rad_feedback"], True)
        self.assertEqual(sec["d02"]["phys_bmj_rad_feedback"], False)
        self.assertFalse(any("verification tier" in w for w in t.warnings), t.warnings)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 1, 1, bmj_rad_feedback = 2*.true. /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("bmj_rad_feedback", sec["phys"])
        self.assertTrue(any("bmj_rad_feedback" in n and "no effect" in n for n in t.notices), t.notices)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 2, 2, mp_physics = 2*1, ra_lw_physics = 2*4, "
                              "ra_sw_physics = 2*4, bmj_rad_feedback = .true. /\n")
        self.assertTrue(any("bmj_rad_feedback = .true. with the radiation and mp_physics = 1" in e for e in t.errors),
                        t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 2, 2, mp_physics = 2*6, ra_lw_physics = 2*4, "
                              "ra_sw_physics = 2*4, bmj_rad_feedback = .true. /\n")
        self.assertEqual(t.errors, [])

    def test_grell_3d(self):
        # cu_physics = 5 (Grell-3D, verified: no tier warning); cugd_avedx 1 / 3
        # (other values rejected), the ensemble sizes fixed; ishallow and clos_choice as with Grell-Freitas;
        # cu_physics = 93 (Grell-Devenyi) is not ported
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5, ishallow = 1, cugd_avedx = 3, "
                                "clos_choice = 4 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["cu_physics"], 5)
        self.assertEqual(sec["phys"]["ishallow"], 1)
        self.assertEqual(sec["phys"]["cugd_avedx"], 3)
        self.assertEqual(sec["phys"]["clos_choice"], 4)
        self.assertFalse(any("verification tier" in w for w in t.warnings), t.warnings)
        # clos_choice values no case runs (data/option_tiers.txt: 2, 3, 5, 6, 8, 9, 11-16, negative): a tier warning
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5, ishallow = 1, cugd_avedx = 3, "
                                "clos_choice = 3 /\n")
        self.assertEqual(sec["phys"]["clos_choice"], 3)
        self.assertTrue(any("clos_choice = 3: verification tier unverified" in w for w in t.warnings), t.warnings)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5 /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("cugd_avedx", sec["phys"])
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5, cugd_avedx = 2 /\n")
        self.assertTrue(any("cugd_avedx = 2" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5, maxens3 = 12 /\n")
        self.assertTrue(any("maxens3 = 12" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 93, 93 /\n")
        self.assertTrue(any("Grell-Devenyi" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 5, 5, ra_sw_physics = 2*1, cu_rad_feedback = .true. /\n")
        self.assertTrue(any("Dudhia shortwave" in e for e in t.errors), t.errors)

    def test_sms3dtke_km_opt_5(self):
        """km_opt = 5 (SMS-3DTKE): diff_opt 2, bl_pbl_physics 0, sf_sfclay_physics 1 or 5 on one real-data domain;
        check_a_mundo's fatal pairings and the unverified ones refused."""
        real = "&domains time_step = 60 /\n&bdy_control specified = .true. /\n"
        def tr(phys, dyn="diff_opt = 2, km_opt = 5"):
            return self.translate(real + f"&physics sf_surface_physics = 2, {phys} /\n&dynamics {dyn} /\n")
        for sfc in (1, 5):
            t, sec = tr(f"bl_pbl_physics = 0, sf_sfclay_physics = {sfc}", "diff_opt = 2, km_opt = 5, c_k = 0.1")
            self.assertEqual(t.errors, [], sfc)
            self.assertEqual(sec["dyn"]["km_opt"], 5)
            self.assertEqual(sec["dyn"]["diff_opt"], 2)
            self.assertEqual(sec["dyn"]["c_k"], 0.1)
        errs = lambda *a: " ".join(tr(*a)[0].errors)  # noqa: E731
        self.assertIn("needs diff_opt = 2", errs("bl_pbl_physics = 0, sf_sfclay_physics = 1", "diff_opt = 1, km_opt = 5"))
        self.assertIn("needs bl_pbl_physics = 0", errs("bl_pbl_physics = 1, sf_sfclay_physics = 1"))
        self.assertIn("check_a_mundo: 0, 1, 5 or 91", errs("bl_pbl_physics = 0, sf_sfclay_physics = 2"))
        self.assertIn("CPPWRF supports SMS-3DTKE with sf_sfclay_physics 1 and 5",
                      errs("bl_pbl_physics = 0, sf_sfclay_physics = 91"))
        self.assertIn("cu_physics = 11", errs("bl_pbl_physics = 0, sf_sfclay_physics = 1, cu_physics = 11"))
        self.assertIn("isfflx = 1 only", errs("bl_pbl_physics = 0, sf_sfclay_physics = 1, isfflx = 0"))
        t, _ = self.translate(real.replace("time_step = 60", "time_step = 60, use_adaptive_time_step = .true.")
                              + "&physics sf_surface_physics = 2, bl_pbl_physics = 0, sf_sfclay_physics = 1 /\n"
                              "&dynamics diff_opt = 2, km_opt = 5 /\n")
        self.assertIn("km_opt = 5 (SMS-3DTKE) with use_adaptive_time_step", " ".join(t.errors))
        t, _ = self.translate(self.NEST + "&physics bl_pbl_physics = 0, 0, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2 /\n"
                              "&dynamics diff_opt = 2, 2, km_opt = 5, 5 /\n")
        self.assertIn("in a nested run is not supported", " ".join(t.errors))

    def test_values_wrf_runs_differently(self):
        """Values the translator accepted while wrf.exe runs (or stops) otherwise."""
        def errs(text):
            t, _ = self.translate(text)
            return " ".join(t.errors)
        real = "&domains time_step = 60 /\n&bdy_control specified = .true. /\n"
        # use_theta_m: only 1 (2 mixes the == 1 and /= 0 tests of the dycore)
        self.assertIn("use_theta_m = 2", errs(real + "&dynamics use_theta_m = 2 /\n"))
        # km_opt = 0 with diffusion: calculate_km_kh's CASE DEFAULT stops wrf.exe
        self.assertIn("km_opt = 0", errs(real + "&dynamics diff_opt = 1, km_opt = 0 /\n"))
        self.assertNotIn("km_opt", errs(real + "&dynamics diff_opt = 0, km_opt = 0 /\n"))
        self.assertIn("km_opt = 0", errs(self.NEST + "&dynamics diff_opt = 1, 1, km_opt = 4, 0 /\n"))
        # wif_input_opt = 2 adds QNBCA / QNBCA2D whatever mp_physics; 1 has no effect without mp_physics 28
        self.assertIn("wif_input_opt = 2", errs(real.replace("/\n", ", wif_input_opt = 2 /\n", 1) + "&physics mp_physics = 6 /\n"))
        self.assertIn("wif_input_opt = 3", errs(real.replace("/\n", ", wif_input_opt = 3 /\n", 1) + "&physics mp_physics = 6 /\n"))
        self.assertEqual(errs(real.replace("/\n", ", wif_input_opt = 1 /\n", 1) + "&physics mp_physics = 6 /\n"), "")
        # spec_bdy_width other than 5: refused with nests too (d01 reads a 5-point wrfbdy)
        self.assertIn("spec_bdy_width = 7", errs(self.NEST.replace(".false. /", ".false., spec_bdy_width = 7 /")))
        # check_a_mundo: cu_rad_feedback gives cu_diag = 1 on every such domain when d01 runs GF / G3 / GD
        self.assertIn("cu_diag = 1 on domain 2", errs(
            self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 3, 0, cu_rad_feedback = .true., .true., sf_sfclay_physics = 1, 1,"
            " sf_surface_physics = 2, 2, bl_pbl_physics = 1, 1 /\n"))
        # a nest without an e_vert entry has the Registry default 31
        nest_ev = self.NEST.replace("e_vert = 45, 45,", "e_vert = 45,")
        self.assertIn("e_vert = 31 must match parent domain e_vert = 45", errs(nest_ev))
        # the domain start index of a real case
        self.assertIn("s_we other than 1", errs(real.replace("/\n", ", s_we = 2 /\n", 1)))
        # sst_update: NetCDF wrflowinp with a name of <domain> only (Registry default auxinput4_d<domain>_<date>)
        sst = real + "&physics sst_update = 1, sf_surface_physics = 2 /\n"
        self.assertIn("auxinput4_inname", errs(sst + "&time_control io_form_auxinput4 = 2, auxinput4_interval = 360 /\n"))
        self.assertIn("io_form_auxinput4 = 1", errs(
            sst + "&time_control io_form_auxinput4 = 1, auxinput4_interval = 360,"
            " auxinput4_inname = 'wrflowinp_d<domain>' /\n"))
        self.assertNotIn("auxinput4", errs(
            sst + "&time_control io_form_auxinput4 = 2, auxinput4_interval = 360,"
            " auxinput4_inname = 'wrflowinp_d<domain>' /\n"))

    def test_tslist_in_run_dir(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            nml = os.path.join(d, "namelist.input")
            with open(nml, "w") as f:
                f.write(complete("&domains time_step = 60 /\n&bdy_control specified = .true. /\n"))
            t = WrfTranslator(parse_namelist(open(nml).read()), namelist_path=nml)
            t.translate()
            self.assertFalse(any("tslist" in e for e in t.errors), t.errors)
            # a tslist file next to the namelist turns the time series on: [output] tslist, &domains' time series
            # options only where they differ from WRF's defaults (max_ts_locs 5, ts_buf_size 200, max_ts_level 15)
            open(os.path.join(d, "tslist"), "w").close()
            t = WrfTranslator(parse_namelist(open(nml).read()), namelist_path=nml)
            sec = t.translate()
            self.assertEqual(t.errors, [])
            self.assertEqual(sec["output"]["tslist"], os.path.join(os.path.abspath(d), "tslist"))
            # proven against WRF -r8 only: the FP32 build refuses the time series
            self.assertTrue(any("tslist" in w and "FP64 only" in w for w in t.warnings), t.warnings)
            for k in ("max_ts_locs", "ts_buf_size", "max_ts_level", "tslist_unstagger_winds"):
                self.assertNotIn(k, sec["output"])
            with open(nml, "w") as f:
                f.write(complete("&domains time_step = 60, max_ts_locs = 8, ts_buf_size = 7, max_ts_level = 20,"
                                 " tslist_unstagger_winds = .true. /\n&bdy_control specified = .true. /\n"))
            t = WrfTranslator(parse_namelist(open(nml).read()), namelist_path=nml)
            sec = t.translate()
            self.assertEqual(t.errors, [])
            self.assertEqual((sec["output"]["max_ts_locs"], sec["output"]["ts_buf_size"], sec["output"]["max_ts_level"],
                              sec["output"]["tslist_unstagger_winds"]), (8, 7, 20, True))

    def test_mskf_and_unported_kf_variants(self):
        # cu_physics = 11 (multi-scale Kain-Fritsch) is ported; 10 (KF-CuP) and 99 (old Kain-Fritsch) are not
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 11, 11, kfeta_trigger = 3 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["cu_physics"], 11)
        self.assertEqual(sec["phys"]["kfeta_trigger"], 3)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 11, 11, kfeta_trigger = 2 /\n")
        self.assertTrue(any("kfeta_trigger = 2" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 11, 11, aercu_opt = 1 /\n")
        self.assertTrue(any("aercu_opt" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 11, 11, kf_edrates = 1, 1 /\n")
        self.assertTrue(any("kf_edrates" in e for e in t.errors), t.errors)
        # check_a_mundo: MSKF on any domain sets icloud = 1 for every domain (a nest without cumulus included)
        # (the nest keeps column physics: a parent with it and a nest without is refused)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 11, 0, icloud = 0, ra_lw_physics = 4, 4,"
                                " ra_sw_physics = 4, 4, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2,"
                                " bl_pbl_physics = 1, 1 /\n")
        self.assertEqual(t.errors, [])
        self.assertTrue(all("icloud" not in v for v in sec.values() if isinstance(v, dict)), sec)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 1, 0, icloud = 0, ra_lw_physics = 4, 4,"
                                " ra_sw_physics = 4, 4, sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2,"
                                " bl_pbl_physics = 1, 1 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["icloud"], 0)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 10, 10 /\n")
        self.assertTrue(any("KF-CuP" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 99, 99 /\n")
        self.assertTrue(any("old Kain-Fritsch" in e for e in t.errors), t.errors)

    def test_nest_entries_take_registry_defaults(self):
        # r32cudt1 / r32bldt1: a nest without a cudt / bldt entry calls the scheme every step (Registry default 0,
        # rconfig CUDT / BLDT in upper case)
        t, sec = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 1, 1, cudt = 5, bldt = 1 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["cudt"], 5)
        self.assertEqual(sec["d02"]["phys_cudt"], 0)
        self.assertEqual(sec["d02"]["phys_bldt"], 0)

    def test_mp_physics_of_the_highest_domain(self):
        # frame/module_configure.F: every domain runs mp_physics(max_dom)
        t, sec = self.translate(self.NEST + "&physics mp_physics = 8, 6 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["mp_physics"], 6)
        t, _ = self.translate(self.NEST + "&physics mp_physics = 6, bl_pbl_physics = 1, sf_sfclay_physics = 1, sf_surface_physics = 2 /\n")  # domain 2 has the default -1
        self.assertTrue(any("mp_physics = -1" in e for e in t.errors), t.errors)

    def test_cu_physics_on_a_nest(self):
        # check_a_mundo: a nest's cu_physics is domain 1's or 0
        sfc = "sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, bl_pbl_physics = 1, 1, "
        t, _ = self.translate(self.NEST + f"&physics {sfc}cu_physics = 1, 0 /\n")
        self.assertEqual(t.errors, [])
        t, _ = self.translate(self.NEST + f"&physics {sfc}cu_physics = 0, 1 /\n")
        self.assertTrue(any("cu_physics must be equal" in e for e in t.errors), t.errors)
        # the cumulus scheme alone on the parent: the nest has no column physics, whose state arrays WRF feeds back
        t, _ = self.translate(self.NEST + "&physics cu_physics = 1, 0 /\n")
        self.assertTrue(any("no surface layer, LSM or PBL" in e for e in t.errors), t.errors)
        # the cumulus scheme alone on both domains: cppwrf's column physics suite needs a surface layer and an LSM
        t, _ = self.translate(self.NEST + "&physics cu_physics = 1, 1 /\n")
        self.assertTrue(any("PhysicsSuite: only sf_sfclay_physics" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, cu_physics = 1, 1 /\n")
        self.assertEqual(t.errors, [])

    def test_bl_pbl_physics_on_a_nest(self):
        # check_a_mundo: a nest's bl_pbl_physics is domain 1's or 0 (an LES nest, WRF's namelist.input.pbl-les); 0
        # under MYNN / EEPS stops wrf.exe; MYJSFC without a PBL reads a TKE_PBL that no PBL scheme computes there
        # (package myjsfcscheme allocates it), QNSESFC an unallocated one (qnsesfcscheme: U10E / V10E only)
        sfc = "sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, "
        dyn = "&dynamics diff_opt = 2, 2, km_opt = 4, 3 /\n"
        t, sec = self.translate(self.NEST + f"&physics {sfc}bl_pbl_physics = 1, 0 /\n" + dyn)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["bl_pbl_physics"], 1)
        self.assertEqual(sec["d02"]["phys_bl_pbl_physics"], 0)
        self.assertEqual(sec["d02"]["km_opt"], 3)
        t, _ = self.translate(self.NEST + f"&physics {sfc}bl_pbl_physics = 0, 1 /\n" + dyn)
        self.assertTrue(any("bl_pbl_physics must be equal" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + f"&physics {sfc}bl_pbl_physics = 1, 7 /\n" + dyn)
        self.assertTrue(any("bl_pbl_physics must be equal" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 5, 5, sf_surface_physics = 2, 2, mp_physics = 6, 6,"
                              " bl_pbl_physics = 5, 0 /\n" + dyn)
        self.assertTrue(any("LES PBL on fine grid" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2, 2, sf_surface_physics = 2, 2,"
                              " bl_pbl_physics = 2, 0 /\n" + dyn)
        self.assertTrue(any("MYJSFC" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 4, 4, sf_surface_physics = 2, 2,"
                              " bl_pbl_physics = 4, 0 /\n" + dyn)
        self.assertTrue(any("sf_sfclay_physics = 4 (QNSESFC)" in e for e in t.errors), t.errors)
        # WRF's test/em_real/namelist.input.pbl-les: three domains, bl_pbl_physics = 1, 0, 0, km_opt = 4, 3, 3
        les = ("&time_control input_from_file = .true., .true., .true. /\n"
               "&domains time_step = 5, max_dom = 3, e_we = 225, 112, 94, e_sn = 202, 97, 91, e_vert = 35, 35, 35,"
               " dx = 1000, dy = 1000, grid_id = 1, 2, 3, parent_id = 0, 1, 2, i_parent_start = 1, 31, 30,"
               " j_parent_start = 1, 17, 30, parent_grid_ratio = 1, 3, 3, parent_time_step_ratio = 1, 3, 3,"
               " feedback = 1, smooth_option = 0 /\n&bdy_control specified = .true. /\n"
               "&physics mp_physics = 8, 8, 8, ra_lw_physics = 4, 4, 4, ra_sw_physics = 4, 4, 4, radt = 1, 1, 1,"
               " sf_sfclay_physics = 1, 1, 1, sf_surface_physics = 2, 2, 2, bl_pbl_physics = 1, 0, 0,"
               " cu_physics = 0, 0, 0 /\n&dynamics diff_opt = 2, 2, 2, km_opt = 4, 3, 3 /\n")
        t, sec = self.translate(les)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["d02"]["phys_bl_pbl_physics"], 0)
        self.assertEqual(sec["d03"]["phys_bl_pbl_physics"], 0)
        self.assertEqual(sec["d03"]["km_opt"], 3)

    def test_options_wrf_needs(self):
        self.assertEqual(self.errors(self.FULL), [])
        for text, err in ((self.FULL.replace("time_step = 60, ", ""), "time_step is not set"),
                          (self.FULL.replace("diff_opt = 0, ", ""), "diff_opt and km_opt must both be set"),
                          (self.FULL.replace("mp_physics = 0, ", ""), "mp_physics = -1"),
                          (self.FULL.replace("time_step = 60", "time_step = 100"), "reasonable_time_step_ratio"),
                          (self.FULL.replace("dx = 15000, dy = 15000", ""), "reasonable_time_step_ratio")):
            self.assertTrue(any(err in e for e in self.errors(text)), (text, err))
        self.assertEqual(self.errors(self.FULL.replace("time_step = 60", "time_step = 100, reasonable_time_step_ratio = 7")), [])

    def test_unported_options(self):
        # r32tempo: WRF writes QNCLOUD, QNWFA, QNIFA; r32cor / r32curv: do_coriolis, do_curvature are not used by
        # wrf.exe; r32nssl: check_a_mundo turns the NSSL options off without NSSL microphysics
        for text, err in ((self.FULL.replace("&physics ", "&physics tempo_aerosolaware = 1, "), "tempo_aerosolaware"),
                          (self.FULL + "&afwa afwa_diag_opt = 1 /\n", "afwa_diag_opt"),
                          (self.FULL.replace("&domains ", "&domains perturb_input = .true., "), "perturb_input"),
                          (self.FULL.replace("&time_control ", "&time_control io_form_history = 102, "), "io_form_history = 102"),
                          (self.FULL.replace("&time_control ", "&time_control history_outname = 'out/x_d<domain>', "),
                           "history_outname")):
            self.assertTrue(any(err in e for e in self.errors(text)), (text, err))
        for text in (self.FULL.replace("&physics ", "&physics tempo_aerosolaware = 0, "),
                     self.FULL.replace("&dynamics ", "&dynamics do_coriolis = .false., do_curvature = .false., "),
                     self.FULL.replace("&physics ", "&physics nssl_2moment_on = 1, "),
                     self.FULL.replace("&dynamics ", "&dynamics damp_opt = 0, zdamp = 3000., ")):
            self.assertEqual(self.errors(text), [], text)

    def test_single_entry_options(self):
        # r34_t1_*: WRF's namelist read stops on more values than a single-entry option (Registry "1") holds
        for opt in ("isfflx = 1, 1", "cldovrlp = 2, 2", "bl_mynn_closure = 2.6, 2.6"):
            text = self.FULL.replace("&physics ", f"&physics {opt}, ")
            self.assertTrue(any("takes one value" in e for e in self.errors(text)), opt)
        for opt in ("isfflx = 1", "cudt = 5, 5"):  # cudt: max_domains entries
            self.assertEqual(self.errors(self.FULL.replace("&physics ", f"&physics {opt}, ")), [], opt)

    def test_namelist_outside_real_dir(self):
        # the model reads the output options and global attributes from real.dir/namelist.input unless
        # output.wrf_namelist names the translated namelist
        tmp = tempfile.mkdtemp()
        for d in ("a", "b"):
            os.makedirs(os.path.join(tmp, d))
            with open(os.path.join(tmp, d, "namelist.input"), "w") as f:
                f.write(self.FULL)
        nml = os.path.join(tmp, "a", "namelist.input")
        for real_dir, expect in ((None, None), (os.path.join(tmp, "a"), None), (os.path.join(tmp, "b"), nml)):
            t = WrfTranslator(parse_namelist(self.FULL), namelist_path=nml, real_dir=real_dir)
            sec = t.translate()
            self.assertEqual(t.errors, [])
            self.assertEqual(sec["output"].get("wrf_namelist"), expect, real_dir)

    def test_output_file_names(self):
        # history_outname / rst_outname: the model names its files as construct_filename2a does; a directory part
        # (CPPWRF writes into output.dir) or an empty name is an error
        def errors(extra):
            t = WrfTranslator(parse_namelist(self.FULL.replace("&time_control ", "&time_control history_interval = 1, " + extra)),
                              output_format="wrfout")
            t.translate()
            return t.errors
        for extra in ("history_outname = 'hist_d<domain>_<year><month><day>_<hour>', ",
                      "restart_interval = 1, rst_outname = 'rst_d<domain>_<date>.nc', ",
                      "use_netcdf_classic = .true., "):  # the model writes NetCDF classic files
            self.assertEqual(errors(extra), [], extra)
        for extra, err in (("history_outname = 'out/wrfout_d<domain>_<date>', ", "history_outname"),
                           ("history_outname = '', ", "history_outname"),
                           ("restart_interval = 1, rst_outname = '/x/wrfrst_d<domain>', ", "rst_outname")):
            self.assertTrue(any(err in e for e in errors(extra)), (extra, errors(extra)))

    def test_input_file_checks(self):
        # input_wrf.F stops when e_we / e_sn / e_vert / num_land_cat differ from the input (r32ewe, r32nlc): the
        # model compares the values the translator passes, a missing entry being the Registry default
        t, sec = self.translate(self.NEST + "&physics num_land_cat = 20 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual([sec["real"][k] for k in ("e_we", "e_sn", "e_vert", "num_land_cat")], [120, 90, 45, 20])
        self.assertEqual([sec["d02"][k] for k in ("e_we", "e_sn", "e_vert")], [121, 91, 45])
        t, sec = self.translate("&time_control /\n&domains time_step = 60 /\n&bdy_control specified = .true. /\n")
        self.assertEqual([sec["real"][k] for k in ("e_we", "e_sn", "e_vert", "num_land_cat")], [32, 32, 31, 21])

    def test_sst_update_on_nests(self):
        # set_timekeeping_alarms: each domain reads its wrflowinp_d0N every auxinput4_interval(id); a missing
        # entry is 0 and that domain's alarm never rings
        text = self.NEST.replace("input_from_file", "auxinput4_inname = 'lowinp_d<domain>', auxinput4_interval = 360,"
                                 " io_form_auxinput4 = 2, input_from_file") + \
            "&physics sst_update = 1, mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2," \
            " bl_pbl_physics = 2*1 /\n"
        t, sec = self.translate(text)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["auxinput4_interval"], 360)
        self.assertEqual(sec["d02"]["phys_auxinput4_interval"], 0)
        self.assertEqual(sec["d02"]["wrflowinp"], "lowinp_d02")

    FDDA_PHYS = "&physics mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, bl_pbl_physics = 2*1 /\n"

    def test_grid_fdda(self):
        # grid_fdda = 1 (PSUFDDAGD): the &fdda options to [fdda], a nest's own entries to [d02] fdda_*, the auxinput10
        # file name from gfdda_inname (real.exe writes wrffdda_d0N; WRF's default name is gfdda_d<domain>)
        text = self.NEST + self.FDDA_PHYS + (
            "&fdda grid_fdda = 1, 1, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, 360,"
            " gfdda_end_h = 6, 3, io_form_gfdda = 2, guv = 0.0003, 0.0006, gt = 0.0003, 0.0003, gq = 0.0003, 0.0003,"
            " fgdt = 3, 3, if_no_pbl_nudging_uv = 1, 1, if_zfac_t = 1, 1, k_zfac_t = 5, 5, if_ramping = 1,"
            " dtramp_min = -30. /\n")
        t, sec = self.translate(text)
        self.assertEqual(t.errors, [])
        f = sec["fdda"]
        self.assertEqual((f["grid_fdda"], f["gfdda_interval_m"], f["gfdda_end_h"]), (1, 360, 6))
        self.assertEqual((f["guv"], f["fgdt"], f["if_no_pbl_nudging_uv"], f["k_zfac_t"]), (0.0003, 3, 1, 5))
        self.assertEqual((f["if_ramping"], f["dtramp_min"]), (1, -30.0))
        self.assertEqual(sec["d02"]["fdda_guv"], 0.0006)
        self.assertEqual(sec["d02"]["fdda_gfdda_end_h"], 3)
        self.assertNotIn("fdda_gt", sec["d02"])
        self.assertNotIn("wrffdda", sec.get("real", {}))
        # the default name: the model reads gfdda_d01 / gfdda_d02 from real.dir
        t, sec = self.translate(text.replace("gfdda_inname = 'wrffdda_d<domain>',", ""))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["real"]["wrffdda"], "gfdda_d01")
        self.assertEqual(sec["d02"]["wrffdda"], "gfdda_d02")
        # grid_fdda = 1 on the nest only
        t, sec = self.translate(text.replace("grid_fdda = 1, 1", "grid_fdda = 0, 1"))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["fdda"]["grid_fdda"], sec["d02"]["fdda_grid_fdda"]), (0, 1))
        # gfdda_interval_m that is not a multiple of the time step (70 s): the AUXINPUT10 alarm rings at the first step
        # past the interval, input_wrf finds no analysis of that time in wrffdda and WRF stops (share/input_wrf.F,
        # 'Could not find matching time in input file'): an error, not nudging towards the first analyses for ever
        t, sec = self.translate(text.replace("time_step = 60,", "time_step = 70,"))
        self.assertTrue(any("gfdda_interval_m" in e and "time step" in e for e in t.errors), t.errors)
        # without grid_fdda the &fdda options have no effect (check_a_mundo zeroes the gfdda end and interval)
        t, sec = self.translate(text.replace("grid_fdda = 1, 1", "grid_fdda = 0, 0"))
        self.assertEqual(t.errors, [])
        self.assertNotIn("fdda", sec)

    SFDDA = ("&fdda grid_fdda = 1, 1, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, 360,"
             " gfdda_end_h = 6, 6, io_form_gfdda = 2, guv = 0.0003, 0.0003, gt = 0.0003, 0.0003, gq = 0.0003, 0.0003,"
             " grid_sfdda = 1, 1, sgfdda_inname = 'wrfsfdda_d<domain>', sgfdda_interval_m = 30, 30,"
             " sgfdda_end_h = 6, 3, io_form_sgfdda = 2, guv_sfc = 0.0005, 0.0008, gt_sfc = 0.0005, 0.0005,"
             " gq_sfc = 0.0005, 0.0005, rinblw = 250., -1 X /\n")

    def test_grid_sfdda(self):
        # grid_sfdda = 1 (sfddagd): its &fdda options to [fdda], a nest's own entries to [d02] fdda_* (rinblw = -1 on
        # a nest: domain 1's, check_a_mundo), the auxinput9 file name from sgfdda_inname (WRF's default sgfdda_d<domain>)
        t, sec = self.translate(self.NEST + self.FDDA_PHYS + self.SFDDA.replace(" X", ""))
        self.assertEqual(t.errors, [])
        f = sec["fdda"]
        self.assertEqual((f["grid_sfdda"], f["sgfdda_interval_m"], f["sgfdda_end_h"], f["rinblw"]), (1, 30, 6, 250.0))
        self.assertEqual((f["guv_sfc"], f["gt_sfc"], f["gq_sfc"]), (0.0005, 0.0005, 0.0005))
        self.assertEqual((sec["d02"]["fdda_guv_sfc"], sec["d02"]["fdda_sgfdda_end_h"]), (0.0008, 3))
        self.assertNotIn("fdda_rinblw", sec["d02"])
        self.assertNotIn("wrfsfdda", sec.get("real", {}))
        # one patch only: the model refuses run.tiles / run.ranks with grid_sfdda; the translator says so
        self.assertTrue(any("grid_sfdda" in w and "run.tiles / run.ranks are refused" in w for w in t.warnings))
        t, sec = self.translate(self.NEST + self.FDDA_PHYS +
                                self.SFDDA.replace(" X", "").replace("sgfdda_inname = 'wrfsfdda_d<domain>',", ""))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["real"]["wrfsfdda"], sec["d02"]["wrfsfdda"]), ("sgfdda_d01", "sgfdda_d02"))
        # on the nest only
        t, sec = self.translate(self.NEST + self.FDDA_PHYS + self.SFDDA.replace(" X", "").replace(
            "grid_sfdda = 1, 1", "grid_sfdda = 0, 1"))
        self.assertEqual(t.errors, [])
        self.assertNotIn("grid_sfdda", sec["fdda"])
        self.assertEqual((sec["d02"]["fdda_grid_sfdda"], sec["d02"]["fdda_rinblw"]), (1, 250.0))
        # WRF's fatal checks (check_a_mundo, fddagd_driver, sfddagd) and FASDAS
        for extra, expected in [
                (", grid_sfdda = 2, 1", "grid_sfdda = 2 (FASDAS"),
                (", grid_fdda = 0, 1", "grid_fdda must also = 1"),
                (", sgfdda_begin_h = 1, 1", "sgfdda_begin_h"),
                (", sgfdda_end_m = 1, 1", "sgfdda_end_m is ignored"),
                (", sgfdda_interval_s = 6, 6", "sgfdda_interval_s is ignored"),
                (", sgfdda_interval_m = 0, 30", "sgfdda_interval_m must be > 0"),
                (", rinblw = 0., 250.", "rinblw"),
                (", rinblw = -1, -1", "rinblw needs to be set"),
                (", io_form_sgfdda = 0", "io_form_sgfdda = 2"),
                (", sgfdda_inname = 'sfc'", "without <domain>"),
                # fddagdinit (module_fdda_psufddagd.F:1461-1486): negative surface coefficients
                (", guv_sfc = -0.1, 0.0008", "Guv_sfc must be positive"),
                (", gt_sfc = 0.0005, -0.1", "Gt_sfc must be positive"),
                (", gq_sfc = -1e-4, 0.0005", "Gq_sfc must be positive")]:
            t, _ = self.translate(self.NEST + self.FDDA_PHYS + self.SFDDA.replace(" X", extra))
            self.assertTrue(any(expected in e for e in t.errors), (extra, t.errors))
        # sgfdda_interval_m not a multiple of the time step (70 s): the AUXINPUT9 alarm finds no record (WRF stops)
        t, _ = self.translate(self.NEST.replace("time_step = 60,", "time_step = 70,") + self.FDDA_PHYS +
                              self.SFDDA.replace(" X", ""))
        self.assertTrue(any("sgfdda_interval_m" in e and "time step" in e for e in t.errors), t.errors)
        # grid_sfdda without grid_fdda anywhere
        t, _ = self.translate(self.NEST + self.FDDA_PHYS + "&fdda grid_sfdda = 1, 0, rinblw = 250. /\n")
        self.assertTrue(any("grid_fdda must also = 1" in e for e in t.errors), t.errors)

    def test_spectral_nudging(self):
        # grid_fdda = 2 (module_fdda_spnudging.F) on domain 1: the &fdda options of PSUFDDAGD and the spectral ones
        # (gph, xwavenum, ywavenum, the ph / dk_zfac weights, ktrop) to [fdda]; nests, negative Gph and dk_zfac = 0
        # are errors
        single = self.NEST.replace("max_dom = 2", "max_dom = 1")
        phys = self.FDDA_PHYS.replace("2*", "")
        text = single + phys + (
            "&fdda grid_fdda = 2, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, gfdda_end_h = 12,"
            " io_form_gfdda = 2, guv = 0.0003, gt = 0.0003, gph = 0.0003, gq = 0.0001, xwavenum = 5, ywavenum = 4,"
            " if_no_pbl_nudging_ph = 1, dk_zfac_uv = 3, dk_zfac_q = 2, ktrop = 30, if_zfac_ph = 1, k_zfac_ph = 6 /\n")
        t, sec = self.translate(text)
        self.assertEqual(t.errors, [])
        f = sec["fdda"]
        self.assertEqual((f["grid_fdda"], f["gph"], f["xwavenum"], f["ywavenum"], f["ktrop"]), (2, 0.0003, 5, 4, 30))
        self.assertEqual((f["if_no_pbl_nudging_ph"], f["dk_zfac_uv"], f["dk_zfac_t"], f["dk_zfac_q"], f["k_zfac_ph"]),
                         (1, 3, 1, 2, 6))
        self.assertFalse(any("xwavenum" in n or "gph" in n for n in t.notices), t.notices)
        for extra, expected in [(", gph = -1.", "Gph must be positive"), (", dk_zfac_t = 0", "divides by zero"),
                                # fddaspnudginginit (module_fdda_spnudging.F:1228-1289): dk_zfac < 1 where it ramps;
                                # the water vapour no-PBL branch tests dk_zfac_t (WRF's own)
                                (", if_zfac_uv = 1, k_zfac_uv = 5, dk_zfac_uv = -1",
                                 "dk_zfac_uv must be greater or equal than 1"),
                                (", if_no_pbl_nudging_q = 1, dk_zfac_t = -2",
                                 "dk_zfac_t must be greater or equal than 1")]:
            t, _ = self.translate(text[:-3] + extra + " /\n")
            self.assertTrue(any(expected in e for e in t.errors), (extra, t.errors))
        # dk_zfac < 1 where no ramp uses it: WRF runs
        t, _ = self.translate(text[:-3] + ", dk_zfac_t = -2 /\n")
        self.assertEqual(t.errors, [])
        # ktrop above e_vert (KTROP is set above the model top)
        e_vert = int(re.search(r"e_vert *= *(\d+)", text).group(1))
        t, _ = self.translate(text.replace("ktrop = 30", f"ktrop = {e_vert + 1}"))
        self.assertTrue(any("KTROP is set above the model top" in e for e in t.errors), t.errors)
        t, _ = self.translate(text.replace("ktrop = 30", f"ktrop = {e_vert}"))
        self.assertEqual(t.errors, [])
        t, _ = self.translate(self.NEST + self.FDDA_PHYS + (
            "&fdda grid_fdda = 2, 0, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, 360,"
            " gfdda_end_h = 6, 6 /\n"))
        self.assertTrue(any("with nests is not supported" in e for e in t.errors), t.errors)

    def test_stoch(self):
        # &stoch (module_stoch.F): the schemes of domain 1 and their parameters away from WRF's defaults to [stoch];
        # spp sets the three SPP patterns in the model (check_a_mundo); nests and the adaptive time step are errors;
        # the SKEBS-only bounds kminforc etc. and the noise variances are not used by WRF 4.8
        single = self.NEST.replace("max_dom = 2", "max_dom = 1")
        phys = self.FDDA_PHYS.replace("2*", "")
        text = single + phys + ("&stoch skebs = 1, sppt = 1, rand_perturb = 1, spp = 1, nens = 3, skebs_vertstruc = 1,"
                                " iseed_skebs = 5, tot_backscat_psi = 2.0e-5, gridpt_stddev_sppt = 0.5,"
                                " kmaxforc = 10, zsigma2_eps = 0.1 /\n")
        t, sec = self.translate(text)
        self.assertEqual(t.errors, [])
        st = sec["stoch"]
        self.assertEqual((st["skebs"], st["sppt"], st["rand_perturb"], st["spp"]), (1, 1, 1, 1))
        self.assertEqual((st["nens"], st["skebs_vertstruc"], st["iseed_skebs"], st["tot_backscat_psi"]),
                         (3, 1, 5, 2.0e-5))
        self.assertNotIn("gridpt_stddev_sppt", st)  # the default
        self.assertTrue(any("FP32 build only" in n for n in t.notices), t.notices)
        t, sec = self.translate(single + phys + "&stoch nens = 3, iseed_sppt = 7 /\n")  # no scheme: no effect
        self.assertEqual(t.errors, [])
        self.assertNotIn("stoch", sec)
        t, _ = self.translate(self.NEST + self.FDDA_PHYS + "&stoch skebs = 1, 0 /\n")
        self.assertTrue(any("with nests is not supported" in e for e in t.errors), t.errors)
        t, _ = self.translate(single + "&stoch sppt = 1 /\n")
        self.assertTrue(any("needs a real-data case with the physics suite" in e for e in t.errors), t.errors)
        for k in ("multi_perturb = 1", "perturb_bdy = 1"):
            t, _ = self.translate(single + phys + f"&stoch {k} /\n")
            self.assertTrue(t.errors, k)
        # spp_pbl perturbs the NOAA/GSL drag in WRF (not ported): refused with gwd_opt = 3, accepted with gwd_opt 0
        for k in ("spp = 1", "spp_pbl = 1"):
            t, _ = self.translate(single + phys.replace("&physics", "&dynamics gwd_opt = 3 /\n&physics", 1)
                                  + f"&stoch {k} /\n")
            self.assertTrue(any("with gwd_opt = 3 (NOAA/GSL drag) is not supported" in e for e in t.errors),
                            (k, t.errors))
        # hrrr_cycling = .false. on a restart: WRF re-seeds SKEBS / SPPT / RAND_PERTURB from the namelist, CPPWRF
        # keeps the restart file's seeds: an error; on a fresh start, with hrrr_cycling = .true. or with SPP only fine
        msg = "hrrr_cycling = .false. with restart = .true."
        rst = single.replace("&time_control ", "&time_control restart = .true., ") + phys
        self.assertIn("restart = .true.", rst)
        for k in ("skebs = 1", "stoch_force_opt = 1", "sppt = 1", "rand_perturb = 1"):
            t, _ = self.translate(rst + f"&stoch {k}, hrrr_cycling = .false. /\n")
            self.assertTrue(any(msg in e for e in t.errors), (k, t.errors))
        for text in (rst + "&stoch sppt = 1, hrrr_cycling = .true. /\n", rst + "&stoch spp = 1, hrrr_cycling = .false. /\n",
                     single + phys + "&stoch sppt = 1, hrrr_cycling = .false. /\n"):
            t, _ = self.translate(text)
            self.assertFalse(any(msg in e or "hrrr_cycling" in e for e in t.errors), (text, t.errors))
        # a fresh start with hrrr_cycling = .false. and a seeded scheme: written to [stoch] so that the model refuses a
        # later resume of the run (run.restart_file); the default (.true.) and SPP alone write nothing
        for k in ("skebs = 1", "stoch_force_opt = 1", "sppt = 1", "rand_perturb = 1"):
            t, sec = self.translate(single + phys + f"&stoch {k}, hrrr_cycling = .false. /\n")
            self.assertEqual(t.errors, [])
            self.assertIs(sec["stoch"].get("hrrr_cycling"), False, (k, sec["stoch"]))
        for text in (single + phys + "&stoch sppt = 1, hrrr_cycling = .true. /\n", single + phys + "&stoch sppt = 1 /\n",
                     single + phys + "&stoch spp = 1, hrrr_cycling = .false. /\n"):
            t, sec = self.translate(text)
            self.assertNotIn("hrrr_cycling", sec["stoch"], text)

    def test_grid_fdda_errors(self):
        base = ("&fdda grid_fdda = 1, 1, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, 360,"
                " gfdda_end_h = 6, 6, guv = 0.0003, 0.0003 X /\n")
        for extra, expected in [
                (", grid_fdda = 2, 1", "grid_fdda = 2 (spectral nudging)"),
                (", grid_sfdda = 2, 1", "grid_sfdda = 2 (FASDAS"),
                (", gfdda_begin_h = 1, 1", "gfdda_begin_h"),
                (", gfdda_end_d = 1, 1", "gfdda_end_d is ignored"),
                (", gfdda_interval_h = 6, 6", "gfdda_interval_h is ignored"),
                (", gfdda_interval_m = 0, 360", "gfdda_interval_m must be > 0"),
                (", gt = -0.1, 0.0003", "Gt must be positive"),
                (", io_form_gfdda = 0", "io_form_gfdda = 2"),
                (", gfdda_end = 360, 360", "gfdda_end = 360"),
                (", gfdda_inname = 'analyses'", "without <domain>")]:
            t, _ = self.translate(self.NEST + self.FDDA_PHYS + base.replace(" X", extra))
            self.assertTrue(any(expected in e for e in t.errors), (extra, t.errors))
        # the physics suite and no adaptive time step
        t, _ = self.translate(self.NEST + base.replace(" X", ""))
        self.assertTrue(any("needs a real-data case with the physics suite" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST.replace("time_step = 60,", "time_step = 60, use_adaptive_time_step = .true.,")
                              + self.FDDA_PHYS + base.replace(" X", ""))
        self.assertTrue(any("grid_fdda = 1 with use_adaptive_time_step" in e for e in t.errors), t.errors)

    OBS = ("&fdda obs_nudge_opt = 1, 1, max_obs = 1000, fdda_end = 360., 360., obs_nudge_wind = 1, 1,"
           " obs_coef_wind = 6.E-4, 6.E-4, obs_nudge_temp = 1, 1, obs_coef_temp = 6.E-4, 6.E-4, obs_nudge_mois = 1, 1,"
           " obs_coef_mois = 6.E-4, 3.E-4, obs_rinxy = 240., 80., obs_twindo = 0.6666667, 0., obs_ionf = 2, 2,"
           " obs_ipf_errob = .true., obs_rinsig = 0.1, obs_npfi = 10, obs_sfc_scheme_horiz = 1,"
           " obs_nudgezfullr1_uv = 100. X /\n")

    def test_obs_nudging(self):
        # obs_nudge_opt = 1: the &fdda obs options to [fdda], a nest's own max_domains entries to [d02] fdda_obs_*;
        # printouts and options WRF 4.8 does not use are notices
        t, sec = self.translate(self.NEST + self.FDDA_PHYS + self.OBS.replace(" X", ""))
        self.assertEqual(t.errors, [])
        f = sec["fdda"]
        self.assertEqual((f["obs_nudge_opt"], f["max_obs"], f["fdda_end"], f["obs_ionf"]), (1, 1000, 360.0, 2))
        self.assertEqual((f["obs_rinxy"], f["obs_twindo"], f["obs_sfc_scheme_horiz"]), (240.0, 0.6666667, 1))
        self.assertEqual((f["obs_nudgezfullr1_uv"], f["obs_nudgezfullr4_t"], f["obs_dpsmx"]), (100.0, -5000.0, 7.5))
        self.assertEqual((sec["d02"]["fdda_obs_rinxy"], sec["d02"]["fdda_obs_twindo"]), (80.0, 0.0))
        self.assertEqual(sec["d02"]["fdda_obs_coef_mois"], 0.0003)
        self.assertNotIn("fdda_obs_coef_wind", sec["d02"])
        # without obs_nudge_opt the obs options have no effect
        t, sec = self.translate(self.NEST + self.FDDA_PHYS + self.OBS.replace("obs_nudge_opt = 1, 1", "obs_nudge_opt = 0, 0").replace(" X", ""))
        self.assertEqual(t.errors, [])
        self.assertNotIn("fdda", sec)

    def test_obs_nudging_errors(self):
        for extra, expected in [
                (", obs_nudge_opt = 2, 1", "obs_nudge_opt = 2"),
                (", max_obs = 0", "max_obs > 0"),
                (", obs_dpsmx = 12.", "obs_dpsmx"),
                (", obs_idynin = 1", "obs_dtramp = 0"),
                (", obs_scl_neg_qv_innov = 2", "obs_scl_neg_qv_innov = 2"),
                (", obs_nudge_pstr = 1, 1", "obs_nudge_pstr"),
                (", obs_prt_freq = 0, 0", "obs_prt_freq"),
                (", obs_ionf = 0, 0", "obs_ionf"),
                (", obs_nudgezmax = 50.", "obs_nudgezmax"),
                (", obs_sfc_scheme_vert = 3", "obs_sfc_scheme_vert = 3")]:
            t, _ = self.translate(self.NEST + self.FDDA_PHYS + self.OBS.replace(" X", extra))
            self.assertTrue(any(expected in e for e in t.errors), (extra, t.errors))
        t, _ = self.translate(self.NEST + self.OBS.replace(" X", ""))
        self.assertTrue(any("obs_nudge_opt = 1 needs a real-data case" in e for e in t.errors), t.errors)

    def test_buckets_and_prec_acc(self):
        # diagnostic_output_calc: bucket_mm, bucket_J (one entry) and prec_acc_dt (every domain's entry; check_a_mundo's
        # prec_acc_opt = 1 when some domain has prec_acc_dt > 0); a nest's missing entry is the Registry default 0
        phys = ("&physics mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, bl_pbl_physics = 2*1,"
                " bucket_mm = 1., bucket_J = 1.e7, prec_acc_dt = 10. /\n")
        t, sec = self.translate(self.NEST + phys.replace(" /\n", ", ra_lw_physics = 2*4, ra_sw_physics = 2*4 /\n"))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["bucket_mm"], sec["phys"]["bucket_j"]), (1.0, 1.e7))
        self.assertEqual((sec["phys"]["prec_acc_dt"], sec["phys"]["prec_acc_opt"]), (10.0, 1))
        self.assertEqual(sec["d02"]["phys_prec_acc_dt"], 0.0)
        t, sec = self.translate(self.NEST + phys.replace("prec_acc_dt = 10.", "prec_acc_dt = 0., 5.").replace(
            "bucket_J = 1.e7, ", ""))
        self.assertEqual(t.errors, [])
        self.assertNotIn("prec_acc_dt", sec["phys"])
        self.assertEqual((sec["phys"]["prec_acc_opt"], sec["d02"]["phys_prec_acc_dt"]), (1, 5.0))
        t, sec = self.translate(self.NEST + phys.replace(" bucket_mm = 1., bucket_J = 1.e7, prec_acc_dt = 10.",
                                                         " bucket_mm = -1., prec_acc_dt = 0."))
        self.assertEqual(t.errors, [])
        self.assertFalse({"bucket_mm", "bucket_j", "prec_acc_dt", "prec_acc_opt"} & set(sec["phys"]))
        # ra_init: bucket_J without RRTMG radiation stops wrf.exe
        t, sec = self.translate(self.NEST + phys)
        self.assertTrue(any("Need CAM or RRTMG" in e for e in t.errors))
        rad = phys.replace(" /\n", ", ra_lw_physics = 2*4, ra_sw_physics = 2*4 /\n")
        t, sec = self.translate(self.NEST + rad)
        self.assertEqual(t.errors, [])
        t, sec = self.translate(self.NEST + rad.replace("ra_sw_physics = 2*4", "ra_sw_physics = 4, 0"))
        self.assertTrue(any("Need CAM or RRTMG" in e for e in t.errors))
        # without the column physics (microphysics only) CPPWRF has no port: an error
        for opt in ("bucket_mm = 1.", "bucket_J = 1.e7", "prec_acc_dt = 10."):
            t, sec = self.translate(self.NEST + f"&physics mp_physics = 2*6, {opt} /\n")
            self.assertTrue(any("bucket_mm / bucket_J / prec_acc_dt" in e for e in t.errors), opt)

    def test_stream_alarms(self):
        # history windows and auxiliary history streams: refused without &cppwrf allow_unverified, else
        # output.stream_alarms = "N:interval:begin:end:write" in seconds (set_timekeeping_alarms.inc)
        one = ("&domains time_step = 60, dx = 15000, dy = 15000 /\n&bdy_control specified = .true. /\n"
               "&physics mp_physics = 6, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1 /\n")

        def run(tc, text=one, allow=True):
            nml = complete(f"&time_control {tc} /\n" + text) + ("&cppwrf allow_unverified = .true. /\n" if allow else "")
            t = WrfTranslator(parse_namelist(nml), output_format="wrfout")
            return t, t.translate()
        t, _ = run("history_interval = 3, history_begin = 3, history_end = 9", one + "&dfi_control dfi_opt=3 /\n")
        self.assertTrue(any("history in output.stream_alarms with a digital filter" in e for e in t.errors), t.errors)
        for allow in (False, True):
            t, _ = run("history_interval_s = 20, restart_interval_s = 60", allow=allow)
            self.assertTrue(any("shorter than the step" in e for e in t.errors), t.errors)
        h7 = "history_interval = 10, auxhist7_interval_s = 150, auxhist7_begin_s = 95, auxhist7_end = 7, io_form_auxhist7 = 2"
        for tc, word in ((h7, "auxhist7 output"), ("history_interval = 10, history_begin = 1", "history_begin")):
            t, _ = run(tc, allow=False)
            self.assertTrue(any(word in e and "unverified" in e for e in t.errors), t.errors)
        # without the switch: the alarms of streams without files alone, a frame at a begin refused
        t, sec = run("history_interval = 10, auxhist9_interval = 5", allow=False)
        self.assertEqual((t.errors, sec["output"].get("alarm_only_streams"), sec["output"].get("stream_alarms")),
                         ([], "9:300:0:-1:0", None))
        # auxiliary input streams without a reader (25 + N): their alarms, (s)gfdda_begin without nudging too, whose
        # interval and end check_a_mundo zeroes
        t, sec = run("history_interval = 10, auxinput8_interval = 10, auxinput8_begin = 60 /\n&fdda gfdda_begin_m = 3, "
                     "gfdda_interval_m = 5, sgfdda_begin_h = 1", allow=False)
        self.assertEqual((t.errors, sec["output"].get("alarm_only_streams")), ([], "33:600:3600:-1:0,34:0:3600:-1:0,35:0:180:-1:0"))
        # input 11 without obs_nudge_opt: no interval and no end either, the begin stays (alarm 37); a nest without the
        # nudging of its parent keeps its begin's alarm alone
        t, sec = run("history_interval = 10, auxinput11_interval = 2, auxinput11_begin = 60, auxinput11_end = 90", allow=False)
        self.assertEqual((t.errors, sec["output"].get("alarm_only_streams")), ([], "36:0:3600:-1:0"))
        t, sec = run("history_interval = 10, auxinput11_interval = 2", allow=False)
        self.assertEqual((t.errors, sec["output"].get("alarm_only_streams")), ([], None))
        t = WrfTranslator(parse_namelist("&domains max_dom = 2 /\n&fdda grid_fdda = 1, 0, obs_nudge_opt = 0, 1 /"))
        t._max_dom = 2
        self.assertEqual([[n in t.idle_input_streams(d) for n in (35, 36)] for d in (0, 1)], [[False, True], [True, False]])
        for enabled, expected in (("1,0", ("36:120:0:-1:0", "none")), ("0,1", ("none", "36:120:0:-1:0"))):
            nl = f"&time_control auxinput11_interval=2,2 /\n&domains max_dom=2 /\n&fdda obs_nudge_opt={enabled} /"
            t = WrfTranslator(parse_namelist(nl), output_format="wrfout")
            t._max_dom = 2
            sections = {"output": {}, "d02": {}}
            t.translate_streams(sections)
            self.assertEqual(tuple(sections[k].get("alarm_only_streams") for k in sections), expected)
        # intervals past WRF's forever one (1.7e9 s) stay as they are; past an integer's seconds they are refused
        t, sec = run("history_interval_s = 1800000000", allow=False)
        self.assertEqual((t.errors, sec["output"]["out_interval"]), ([], 30000000))
        for tc in ("history_interval_d = 30000", "history_interval = 10, auxhist9_interval_d = 30000"):
            t, _ = run(tc, allow=False)
            self.assertTrue(any("4-byte integer" in e for e in t.errors), t.errors)
        adaptive = one.replace("&domains ", "&domains use_adaptive_time_step=.true., step_to_output_time=.false., ")
        t, _ = run("history_interval=0, history_interval_d=30000, restart_interval=3", adaptive)
        self.assertTrue(any("2592000000" in e and "4-byte integer" in e for e in t.errors), t.errors)
        # inputout_interval (52); a file of an input stream without a reader, or write_input's, stays refused
        t, sec = run("history_interval = 10, inputout_interval = 2, inputout_begin_s = 30", allow=False)
        self.assertEqual((t.errors, sec["output"].get("alarm_only_streams")), ([], "52:120:30:-1:0"))
        for tc, word in (("auxinput8_interval = 2, io_form_auxinput8 = 2", "io_form_auxinput8"),
                         ("inputout_interval = 2, write_input = .true.", "write_input")):
            t, _ = run("history_interval = 10, " + tc, allow=False)
            self.assertTrue(any(word in e and "not supported" in e for e in t.errors), t.errors)
        t, _ = run("history_interval = 10, auxhist8_begin_s = 125, io_form_auxhist8 = 2", allow=False)
        self.assertTrue(any("auxhist8_begin" in e and "unverified" in e for e in t.errors), t.errors)
        # a history interval between two steps is WRF's alarm (run_IEV_r8), not rounded: native output (the snapshots, the
        # radar diagnostic's flag) and WRF-format output, with restart files too (P03F)
        for fmt, tc in (("native", ""), ("wrfout", ""), ("wrfout", ", restart_interval_s = 120")):
            t = WrfTranslator(parse_namelist(complete(f"&time_control history_interval_s = 90{tc} /\n" + one)), output_format=fmt)
            self.assertEqual((t.translate()["output"].get("history_alarm_s"), t.errors), (90, []))
        # and without an interval WRF's history alarm never rings, whatever the snapshots do
        for tc, want in (("history_interval = 0", True), ("history_interval = 10", None)):
            t = WrfTranslator(parse_namelist(complete(f"&time_control {tc} /\n" + one)), output_format="native")
            self.assertEqual((t.translate()["output"].get("no_history_alarm"), t.errors), (want, []))
        for tc, want in (
                (h7, "7:150:95:420:1"),
                ("history_interval = 10", None),
                ("history_interval = 2, history_begin = 1, history_end = 7", "0:120:60:420:1"),
                ("history_interval_s = 90", "0:90:0:-1:1"),                       # not a multiple of the step
                ("history_interval = 10, auxhist8_begin_s = 125, io_form_auxhist8 = 2", "8:0:125:-1:1"),  # one frame
                # _m wins over the bare minutes; a year only as a component greater than 0
                ("history_interval = 10, auxhist24_interval = 2, auxhist24_interval_m = 1, auxhist24_end_y = 1, "
                 "io_form_auxhist24 = 2", "24:60:0:0:1"),
                # an alarm without files goes with the written ones (the restart file's attributes)
                (h7 + ", auxhist9_interval = 5", "7:150:95:420:1,9:300:0:-1:0"),
                ("history_interval = 10, auxhist9_interval = 5", "9:300:0:-1:0")):
            t, sec = run(tc)
            self.assertEqual(t.errors, [], tc)
            self.assertEqual(sec["output"].get("stream_alarms"), want, tc)
        for tc, word in ((h7.replace("io_form_auxhist7 = 2", "io_form_auxhist7 = 11"), "io_form_auxhist7 = 11"),
                         (h7 + ", auxhist7_outname = 'wrfout_d<domain>_<date>'", "two streams in one file"),
                         (h7 + ", auxhist7_interval_h = -1", "both signs"),
                         ("history_interval = 10, auxhist7_interval = 1, auxhist7_end_m = 1, auxhist7_end_s = -61, "
                          "io_form_auxhist7 = 2", "both signs")):  # an end one second before the start
            t, _ = run(tc)
            self.assertTrue(any(word in e for e in t.errors), (tc, t.errors))
        for extra in ("auxhist7_interval=1, io_form_auxhist7=2, auxhist7_outname='same_d01_<date>'",
                      "output_diagnostics=1, auxhist3_interval=3, io_form_auxhist3=2, auxhist3_outname='same_d01_<date>'",
                      "restart_interval=1, rst_outname='same_d01_<date>'"):
            t, _ = run("history_interval=3, history_outname='same_d<domain>_<date>', " + extra)
            self.assertTrue(any("two streams in one file" in e for e in t.errors), t.errors)
        # a resumed run: a stream with files and no interval has the restart file's alarm (input_wrf)
        for resuming, want in ((True, "7:0:0:-1:1"), (False, None)):
            nml = complete("&time_control history_interval = 10, io_form_auxhist7 = 2 /\n" + one)
            t = WrfTranslator(parse_namelist(nml + "&cppwrf allow_unverified = .true. /\n"), output_format="wrfout",
                              resuming=resuming)
            self.assertEqual(t.translate()["output"].get("stream_alarms"), want, t.errors)
        # nests: each domain's own entries (a missing one is the Registry default 0)
        nest = self.NEST.replace("&time_control ", "&time_control history_interval = 2*60, auxhist7_interval_s = 0, 30, io_form_auxhist7 = 2, ")
        t = WrfTranslator(parse_namelist(complete(nest) + "&cppwrf allow_unverified = .true. /\n"), output_format="wrfout")
        sec = t.translate()
        self.assertEqual((sec["output"].get("stream_alarms"), sec["d02"].get("stream_alarms")), ("none", "7:30:0:-1:1"), t.errors)

    def test_history_interval_shorter_than_the_step(self):
        # WRF's alarm rings at every step (run_N2S1_r8, run_N2S2_r8: history_interval_s = 20, 20, d01's step 60 s, d02's
        # 20 s): every step in native and WRF-format output, without allow_unverified
        nest = self.NEST.replace("&time_control ", "&time_control history_interval_s = 20, 20, ")

        def run(fmt, tc="", text=nest):
            t = WrfTranslator(parse_namelist(complete(text.replace("&time_control ", "&time_control " + tc))), output_format=fmt)
            return t, t.translate()
        t, sec = run("native")
        self.assertEqual((sec["time"]["dt"], t.errors, sec["output"]["out_interval"], sec["d02"]["out_interval"]), (60, [], 1, 1))
        t, sec = run("wrfout")
        self.assertEqual((t.errors, sec["output"]["out_interval"], sec["output"].get("history_alarm_s"),
                          sec["d02"].get("history_alarm_s"), sec["output"].get("alarm_only_streams")),
                         ([], 1, 20, 0, None))
        # next to an alarm without files, each in its own list
        t, sec = run("wrfout", "auxhist9_interval = 5, 0, ")
        self.assertEqual((t.errors, sec["output"].get("history_alarm_s"), sec["output"].get("alarm_only_streams")),
                         ([], 20, "9:300:0:-1:0"))
        # with restart files the alarm behind the clock is in them, and nests' files between two steps: no WRF run
        for text in (nest, nest.replace("history_interval_s = 20, 20", "history_interval_s = 90, 20")):
            t, _ = run("wrfout", "restart_interval_s = 60, ", text)
            self.assertTrue(any("not a multiple of the time step" in e for e in t.errors), t.errors)
            self.assertEqual(run("native", "restart_interval_s = 60, ", text)[0].errors, [])
            t, _ = run("wrfout", "restart_interval_s = 60, ", text + "&cppwrf allow_unverified=.true. /\n")
            self.assertTrue(any("not a multiple of the time step" in e for e in t.errors), t.errors)
        # d01 between two steps, the nest every step
        for fmt in ("native", "wrfout"):
            t, sec = run(fmt, text=nest.replace("history_interval_s = 20, 20", "history_interval_s = 90, 20"))
            self.assertEqual((t.errors, sec["output"]["history_alarm_s"], sec["d02"]["history_alarm_s"]), ([], 90, 0))

    def test_level_diagnostics(self):
        # p_lev_diags = 1 / z_lev_diags = 1 (pld / zld) on auxhist23 / auxhist22: [diags] with the levels and the
        # non-default options, [output] auxhistN and its interval (minutes); check_a_mundo's stop without the stream
        one = ("&domains time_step = 60, dx = 15000, dy = 15000 /\n&bdy_control specified = .true. /\n"
               "&physics mp_physics = 6, sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1 /\n")

        def run(tc, diags, text=one, fmt="wrfout"):
            t = WrfTranslator(parse_namelist(complete(f"&time_control history_interval = 2*10, {tc} /\n&diags {diags} /\n" + text)),
                              output_format=fmt)
            return t, t.translate()
        p_ok = "p_lev_diags = 1, num_press_levels = 3, press_levels = 85000, 50000, 20000, 10000"
        tc23 = "auxhist23_interval = 10, io_form_auxhist23 = 2"
        t, sec = run(tc23, p_ok)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["diags"], {"p_lev_diags": 1, "press_levels": "85000,50000,20000"})
        self.assertFalse(any("p_lev_diags = 1" in w and "FP64 only" in w for w in t.warnings), t.warnings)
        self.assertEqual((sec["output"]["auxhist23"], sec["output"]["auxhist23_interval"]), (True, 10))
        t, sec = run(tc23, p_ok + ", use_tot_or_hyd_p = 1, extrap_below_grnd = 2, p_lev_missing = -888.")
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["diags"]["use_tot_or_hyd_p"], sec["diags"]["extrap_below_grnd"],
                          sec["diags"]["p_lev_missing"]), (1, 2, -888.0))
        z_ok = "z_lev_diags = 1, num_z_levels = 2, z_levels = -10, 1500, z_lev_missing = -777."
        t, sec = run("auxhist22_interval = 30, io_form_auxhist22 = 2, auxhist22_outname = 'zlev_d<domain>_<date>'",
                     z_ok)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["diags"], {"z_lev_diags": 1, "z_levels": "-10,1500", "z_lev_missing": -777.0})
        self.assertFalse(any("z_lev_diags = 1" in w and "FP64 only" in w for w in t.warnings), t.warnings)
        self.assertEqual(sec["output"]["auxhist22_interval"], 30)
        for tc, diags, err in (
                ("io_form_auxhist23 = 2", p_ok, "requires auxhist23 file information"),
                ("auxhist23_interval = 10", p_ok, "requires auxhist23 file information"),
                (tc23.replace("= 2", "= 11"), p_ok, "io_form_auxhist23 = 11"),
                (tc23 + ", auxhist23_interval_s = 30", p_ok, "auxhist23_interval_s"),
                (tc23 + ", auxhist23_begin_m = 10", p_ok, "auxhist23_begin_m"),
                (tc23.replace("= 10", "= 1"), p_ok, None),  # 1 min = 1 step: fine
                (tc23, p_ok.replace("num_press_levels = 3", "num_press_levels = 5"), "num_press_levels"),
                (tc23, p_ok + ", use_tot_or_hyd_p = 3", "use_tot_or_hyd_p = 3"),
                (tc23, p_ok.replace("p_lev_diags = 1", "p_lev_diags = 2"), "p_lev_diags = 2"),
                ("auxhist22_interval = 10, io_form_auxhist22 = 2", "z_lev_diags = 1, num_z_levels = 0", "num_z_levels"),
                # another stream without the diagnostics is not ported
                ("auxhist22_interval = 10, io_form_auxhist22 = 2", "", "auxhist22 output")):
            t, _ = run(tc, diags)
            if err is None:
                self.assertEqual(t.errors, [], tc)
            else:
                self.assertTrue(any(err in e for e in t.errors), (tc, diags, t.errors))
        # a 90 s interval of a 60 s step; native output; no column physics; a nest
        t, _ = run(tc23, p_ok, text=one.replace("time_step = 60", "time_step = 40"))
        self.assertEqual(t.errors, [])
        t, _ = run(tc23.replace("= 10", "= 1"), p_ok, text=one.replace("time_step = 60", "time_step = 45"))
        self.assertTrue(any("not a multiple of the time step" in e for e in t.errors), t.errors)
        t, _ = run(tc23, p_ok, fmt="native")
        self.assertTrue(any("needs --format wrfout" in e for e in t.errors), t.errors)
        t, _ = run(tc23, p_ok, text=one.replace("sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1", ""))
        self.assertTrue(any("needs the column physics" in e for e in t.errors), t.errors)
        # nests: each domain's interval ([d0N] auxhist23_interval when it differs from d01's); one time step of
        # a nested run and moving nests are refused
        nest = (self.NEST.replace("&time_control input_from_file = .true., .true. /\n", "")
                + "&physics mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, bl_pbl_physics = 2*1 /\n")
        t, sec = run("auxhist23_interval = 2*10, io_form_auxhist23 = 2, input_from_file = 2*.true.", p_ok, text=nest)
        self.assertEqual(t.errors, [])
        self.assertNotIn("auxhist23_interval", sec["d02"])
        t, sec = run("auxhist23_interval = 10, 20, io_form_auxhist23 = 2, input_from_file = 2*.true.", p_ok, text=nest)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["d02"]["auxhist23_interval"], 20)
        # every key the translator writes is one the model's INI reader takes (src/io/config.cpp is_valid_ident: no
        # dot in a key; a dotted [d02] output.auxhist23_interval stopped the run)
        for name, keys in sec.items():
            for k in keys:
                self.assertRegex(k, r"^[a-z0-9_]+$", (name, k))
        t, _ = run("auxhist22_interval = 2*10, io_form_auxhist22 = 2, input_from_file = 2*.true.", z_ok, text=nest)
        self.assertEqual(t.errors, [])
        t, _ = run("auxhist23_interval = 10, io_form_auxhist23 = 2, input_from_file = 2*.true.", p_ok, text=nest)
        self.assertTrue(any("d02" in e and "auxhist23_interval" in e for e in t.errors), t.errors)

    def test_wrf_diags_namelist_ini_keys(self):
        """WRF's test/em_real/namelist.input.diags (auxhist23_interval = 30, 15): d02's interval goes to [d02]
        auxhist23_interval, a key the model's INI reader takes (src/io/config.cpp: no dot in a key; the dotted
        output.auxhist23_interval made cppwrf-check pass a namelist whose run then stopped). With $CPPWRF_BIN the
        model reads the written INI (--check-combination: a verdict, not a key error)."""
        path = os.path.join(REPO_ROOT, "tests", "tools", "suggest_namelists", "em_real_diags.input")
        with open(path) as f:
            t = WrfTranslator(parse_namelist(f.read()), output_format="wrfout")
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["output"]["auxhist23_interval"], sec["d02"]["auxhist23_interval"]), (30, 15))
        for name, keys in sec.items():
            self.assertRegex(name, r"^[a-z0-9_]+$")
            for k in keys:
                self.assertRegex(k, r"^[a-z0-9_]+$", (name, k))
        exe = os.environ.get("CPPWRF_BIN", os.path.join(REPO_ROOT, "build", "cppwrf"))
        if not os.path.isfile(exe):
            return
        with tempfile.TemporaryDirectory() as d:
            ini = os.path.join(d, "diags.ini")
            with open(ini, "w") as f:
                f.write(t.format_ini(sec))
            r = subprocess.run([exe, "--check-combination", ini], capture_output=True, text=True)
            out = r.stdout + r.stderr
            self.assertIn(r.returncode, (0, 1), out)
            self.assertRegex(out, r"(^|\n)(not )?verified: ", out)

    def test_output_and_nwp_diagnostics(self):
        # output_diagnostics = 1 (clwrf_output_calc): every domain's auxhist3_interval (minutes; a domain without one
        # stops wrf.exe), the auxhist3 files with io_form_auxhist3 = 2 (wrfout format only); nwp_diagnostics = 1
        phys = "&physics mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, bl_pbl_physics = 2*1 /\n"

        def run(tc, physics=phys, fmt="wrfout"):
            text = self.NEST.replace("&time_control ", f"&time_control history_interval = 2*10, {tc}, ") + physics
            t = WrfTranslator(parse_namelist(complete(text)), output_format=fmt)
            return t, t.translate()
        ok = "output_diagnostics = 1, auxhist3_interval = 10, 20, io_form_auxhist3 = 2"
        t, sec = run(ok)
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["output_diagnostics"], sec["phys"]["auxhist3_interval"]), (1, 10))
        self.assertEqual(sec["d02"]["phys_auxhist3_interval"], 20)
        self.assertTrue(sec["output"]["auxhist3"])
        # io_form_auxhist3 = 0: the statistics (restart fields) without auxhist3 files
        t, sec = run("output_diagnostics = 1, auxhist3_interval = 2*10")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["output_diagnostics"], 1)
        self.assertNotIn("auxhist3", sec["output"])
        self.assertNotIn("phys_auxhist3_interval", sec["d02"])
        for tc, err in (("output_diagnostics = 1, auxhist3_interval = 10", "NO 'auxhist3_interval'"),  # d02: none
                        (ok + ", auxhist3_interval_s = 30", "auxhist3_interval_s"),
                        (ok + ", auxhist3_begin_m = 30", "auxhist3_begin_m"),
                        (ok.replace("io_form_auxhist3 = 2", "io_form_auxhist3 = 11"), "io_form_auxhist3 = 11"),
                        (ok.replace("output_diagnostics = 1", "output_diagnostics = 2"), "output_diagnostics = 2")):
            t, _ = run(tc)
            self.assertTrue(any(err in e for e in t.errors), (tc, t.errors))
        # auxhist3 files need WRF-format output; the statistics need the column physics
        t, _ = run(ok, fmt="native")
        self.assertTrue(any("io_form_auxhist3 = 2" in e for e in t.errors), t.errors)
        t, _ = run(ok, physics="&physics mp_physics = 2*6 /\n")
        self.assertTrue(any("output_diagnostics = 1 needs the column physics" in e for e in t.errors), t.errors)
        # nwp_diagnostics = 1: [phys] nwp_diagnostics, the namelist history_interval (minutes, WRF's
        # grid%history_interval: the maxima's period) and do_radar_ref = 1 (check_a_mundo); a nest's other interval
        t, sec = run("nwp_diagnostics = 1")
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["nwp_diagnostics"], sec["phys"]["nwp_history_interval"], sec["phys"]["do_radar_ref"]),
                         (1, 10, 1))
        # WSM6: proven in FP32 (NWP1 FP32); Thompson: FP64 only
        self.assertFalse(any("nwp_diagnostics = 1" in w and "FP64 only" in w for w in t.warnings), t.warnings)
        self.assertNotIn("phys_nwp_history_interval", sec["d02"])
        t, _ = run("nwp_diagnostics = 1", physics=phys.replace("mp_physics = 2*6", "mp_physics = 2*8"))
        self.assertTrue(any("nwp_diagnostics = 1 with mp_physics = 8" in w and "FP64 only" in w for w in t.warnings),
                        t.warnings)
        # do_radar_ref = 1 with Thompson: the FP32 build needs allow_unverified (a warning); WSM6: none
        t, _ = run("restart = .false.", physics=phys.replace("mp_physics = 2*6", "mp_physics = 2*8, do_radar_ref = 1"))
        self.assertTrue(any("do_radar_ref = 1 with mp_physics = 8" in w and "allow_unverified" in w for w in t.warnings),
                        t.warnings)
        t, _ = run("restart = .false.", physics=phys.replace("mp_physics = 2*6", "mp_physics = 2*6, do_radar_ref = 1"))
        self.assertFalse(any("do_radar_ref = 1 with" in w for w in t.warnings), t.warnings)
        text = self.NEST.replace("&time_control ", "&time_control history_interval = 10, 20, nwp_diagnostics = 1, ") + phys
        t = WrfTranslator(parse_namelist(complete(text)), output_format="wrfout")
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["d02"]["phys_nwp_history_interval"], 20)
        # history_interval 0 (the interval from history_interval_m): WRF's idump = 0, wrf.exe stops
        text = self.NEST.replace("&time_control ", "&time_control history_interval = 2*0, history_interval_m = 2*10, "
                                 "nwp_diagnostics = 1, ") + phys
        t = WrfTranslator(parse_namelist(complete(text)), output_format="wrfout")
        t.translate()
        self.assertTrue(any("nwp_diagnostics = 1 with history_interval = 0" in e for e in t.errors), t.errors)
        # AUD2: one history_interval entry (d02's keeps the Registry default 0; history_interval_m gives its history)
        text = self.NEST.replace("&time_control ", "&time_control history_interval = 10, history_interval_m = 10, 20, "
                                 "nwp_diagnostics = 1, ") + phys
        t = WrfTranslator(parse_namelist(complete(text)), output_format="wrfout")
        t.translate()
        self.assertTrue(any("d02" in e and "history_interval = 0" in e for e in t.errors), t.errors)
        t, _ = run("nwp_diagnostics = 1", physics="&physics mp_physics = 2*6 /\n")
        self.assertTrue(any("nwp_diagnostics = 1 needs the column physics" in e for e in t.errors), t.errors)

    def test_lightning_option(self):
        # lightning_option 1, 2, 3, 11 (module_lightning_driver.F): [phys] lightning_option and the settings away
        # from WRF's defaults; lightning_init's checks, the unported combinations are errors
        one = ("&time_control /\n&domains time_step = 60, dx = 12000, dy = 12000 /\n&bdy_control specified = .true. /\n"
               "&physics sf_sfclay_physics = 1, sf_surface_physics = 2, bl_pbl_physics = 1, ")

        def run(physics):
            return self.translate(one + physics + " /\n")
        t, sec = run("mp_physics = 8, do_radar_ref = 1, lightning_option = 2")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["lightning_option"], 2)
        self.assertNotIn("lightning_dt", sec["phys"])
        self.assertTrue(any("lightning_option" in w and "(FP64 and FP32)" in w and "FP64 only" not in w
                            for w in t.warnings), t.warnings)
        t, sec = run("mp_physics = 8, do_radar_ref = 1, lightning_option = 1, iccg_method = 2, iccg_prescribed_num = 2.,"
                     " flashrate_factor = 0.5, lightning_dt = 120., lightning_start_seconds = 600.")
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["iccg_method"], sec["phys"]["iccg_prescribed_num"], sec["phys"]["flashrate_factor"],
                          sec["phys"]["lightning_dt"], sec["phys"]["lightning_start_seconds"]), (2, 2.0, 0.5, 120.0, 600.0))
        t, sec = run("mp_physics = 8, lightning_option = 3")
        self.assertEqual((t.errors, sec["phys"]["lightning_option"]), ([], 3))
        t, sec = run("mp_physics = 6, cu_physics = 5, lightning_option = 11")
        self.assertEqual((t.errors, sec["phys"]["lightning_option"]), ([], 11))
        for physics, err in (("mp_physics = 8, lightning_option = 2", "do_radar_ref = 1"),
                             ("mp_physics = 8, do_radar_ref = 1, lightning_option = 4", "lightning_option = 4"),
                             ("mp_physics = 6, cu_physics = 1, lightning_option = 11", "Grell-3D"),
                             ("mp_physics = 8, do_radar_ref = 1, lightning_option = 2, iccg_method = 3", "iccg_method = 3"),
                             ("mp_physics = 8, do_radar_ref = 1, lightning_option = 2, iccg_method = 1", "80 characters"),
                             ("mp_physics = 8, do_radar_ref = 1, lightning_option = 2, iccg_prescribed_den = 0.",
                              "0 / 0")):
            t, _ = run(physics)
            self.assertTrue(any(err in e for e in t.errors), (physics, t.errors))
        text = self.NEST + ("&physics mp_physics = 2*8, sf_sfclay_physics = 2*1, sf_surface_physics = 2*2,"
                            " bl_pbl_physics = 2*1, do_radar_ref = 1, lightning_option = 2*2 /\n")
        t, _ = self.translate(text)
        self.assertTrue(any("lightning_option with nests" in e for e in t.errors), t.errors)

    def test_mynn_options_of_every_domain(self):
        text = self.NEST + ("&physics mp_physics = 2*8, sf_sfclay_physics = 2*5, sf_surface_physics = 2*2, bl_pbl_physics = 2*5,"
                            " bl_mynn_edmf_dd = 0, 1 /\n")
        t, _ = self.translate(text)
        self.assertTrue(any("bl_mynn_edmf_dd = 1" in e for e in t.errors), t.errors)
        # a ported option must be the same on all domains
        text = self.NEST + ("&physics mp_physics = 2*8, sf_sfclay_physics = 2*5, sf_surface_physics = 2*2, bl_pbl_physics = 2*5,"
                            " bl_mynn_edmf = 1, 0 /\n")
        t, _ = self.translate(text)
        self.assertTrue(any("bl_mynn_edmf with different values per domain" in e for e in t.errors), t.errors)
        text = self.NEST + ("&physics mp_physics = 2*8, sf_sfclay_physics = 2*5, sf_surface_physics = 2*2, bl_pbl_physics = 2*5,"
                            " bl_mynn_edmf = 2*0, bl_mynn_mixlength = 2 /\n")
        t, sec = self.translate(text)
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["bl_mynn_edmf"], sec["phys"]["bl_mynn_mixlength"]), (0, 2))

    def test_mynn_ported_options(self):
        """module_bl_mynnedmf.F90: the ported option values reach [phys]; unported ones are errors."""
        base = "&physics mp_physics = 8, sf_sfclay_physics = 5, sf_surface_physics = 2, bl_pbl_physics = 5, "
        for opt, val, key, want in (("bl_mynn_cloudpdf", "0", "bl_mynn_cloudpdf", 0),
                                    ("bl_mynn_cloudpdf", "-1", "bl_mynn_cloudpdf", -1),
                                    ("bl_mynn_mixlength", "0", "bl_mynn_mixlength", 0),
                                    ("bl_mynn_edmf_mom", "0", "bl_mynn_edmf_mom", 0),
                                    ("bl_mynn_edmf_tke", "1", "bl_mynn_edmf_tke", 1),
                                    ("bl_mynn_cloudmix", "0", "bl_mynn_cloudmix", 0),
                                    ("bl_mynn_mixqt", "1", "bl_mynn_mixqt", 1),
                                    ("bl_mynn_ess", "0", "bl_mynn_ess", 0),
                                    ("bl_mynn_mixscalars", "1", "bl_mynn_mixscalars", 1),
                                    ("bl_mynn_output", "1", "bl_mynn_output", 1),
                                    ("tke_budget", "1", "tke_budget", 1),
                                    ("bl_mynn_tkeadvect", ".true.", "bl_mynn_tkeadvect", True),
                                    ("bl_mynn_closure", "2.5", "bl_mynn_closure", 2.5),
                                    ("bl_mynn_closure", "3.0", "bl_mynn_closure", 3.0),
                                    ("sf_mynn_sfcflux_land", "2", "sf_mynn_sfcflux_land", 2),
                                    ("sf_mynn_sfcflux_water", "0", "sf_mynn_sfcflux_water", 0),
                                    ("isftcflx", "1", "isftcflx", 1), ("iz0tlnd", "2", "iz0tlnd", 2)):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{base}{opt} = {val} /\n")))
            cfg = t.translate()
            self.assertEqual(t.errors, [], (opt, val))
            self.assertEqual(cfg["phys"][key], want, (opt, val))
        for opt, val, err in (("bl_mynn_edmf", "2", "bl_mynn_edmf = 2"), ("bl_mynn_edmf_dd", "1", "bl_mynn_edmf_dd = 1"),
                              ("bl_mynn_mixlength", "3", "bl_mynn_mixlength = 3"),
                              ("bl_mynn_closure", "2.7", "bl_mynn_closure = 2.7"),
                              ("bl_mynn_mixnumcon", "1", "bl_mynn_mixnumcon = 1"),
                              ("sf_mynn_sfcflux_water", "5", "sf_mynn_sfcflux_water = 5"),
                              ("sf_mynn_sfcflux_land", "4", "sf_mynn_sfcflux_land = 4")):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{base}{opt} = {val} /\n")))
            t.translate()
            self.assertIn(err, " ".join(t.errors), (opt, val))

    def test_grav_settling(self):
        """module_sf_fogdes.F / module_bl_fogdes.F: grav_settling 1, 2 reach [phys]; 3, per-domain values and
        a run without a PBL scheme are errors."""
        base = "&physics mp_physics = 8, sf_sfclay_physics = 1, sf_surface_physics = 2, "
        for pbl, val, want in (("1", "1", 1), ("5", "2", 2)):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control /\n&domains time_step = 60 /\n{base}bl_pbl_physics = {pbl}, grav_settling = {val} /\n")))
            cfg = t.translate()
            self.assertEqual(t.errors, [], val)
            self.assertEqual(cfg["phys"]["grav_settling"], want)
        t = WrfTranslator(parse_namelist(real_case(
            f"&time_control /\n&domains time_step = 60 /\n{base}bl_pbl_physics = 1 /\n")))
        self.assertNotIn("grav_settling", t.translate()["phys"])
        for nl, err in ((f"{base}bl_pbl_physics = 1, grav_settling = 3 /", "grav_settling = [3]"),
                        (f"{base}bl_pbl_physics = 0, grav_settling = 1 /", "needs a microphysics scheme")):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control /\n&domains time_step = 60 /\n{nl}\n")))
            t.translate()
            self.assertIn(err, " ".join(t.errors), nl)


    def test_adjust_output_times(self):
        """adjust_output_times reaches [output] of a run that writes WRF files; the Registry default does not."""
        for val, want in ((".true.", True), (".false.", None)):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control history_interval = 1, adjust_output_times = {val} /\n&domains time_step = 60 /\n"
                "&physics /\n")))
            t.output_format = "wrfout"
            cfg = t.translate()
            self.assertEqual(t.errors, [], val)
            self.assertEqual(cfg["output"].get("adjust_output_times"), want, val)

    def test_adaptive_time_step(self):
        """use_adaptive_time_step (adapt_timestep_em.F): d01's options and the history / boundary intervals reach
        [time]; sst_update is an error (nests: test_adaptive_time_step_nest)."""
        t = WrfTranslator(parse_namelist(real_case(
            "&time_control history_interval_s = 600 /\n&domains time_step = 60, use_adaptive_time_step = .true., "
            "target_cfl = 1.1, max_time_step = 90, step_to_output_time = .false. /\n&physics /\n")))
        cfg = t.translate()
        self.assertEqual(t.errors, [])
        tm = cfg["time"]
        self.assertTrue(tm["adaptive"])
        self.assertEqual((tm["target_cfl"], tm["max_time_step"], tm["step_to_output_time"]), (1.1, 90, False))
        # interval_seconds: the Registry default 10800 (real_case checks it against the wrfbdy interval)
        self.assertEqual((tm["history_interval_s"], tm["interval_seconds"]), (600, 10800))
        self.assertNotIn("target_hcfl", tm)
        # time.dt: adapt_timestep's first time step, starting_time_step (/ its _den) between max_time_step and
        # min_time_step (-1: NINT(4, 8, 3 * MIN(dx, dy) / 1000), dx, dy Registry 200 m), whatever time_step is
        for dom, want in (("time_step = 0", 1),  # without dx, dy: NINT(0.8) = 1 s
                          ("time_step = 0, dx = 100, dy = 100, min_time_step = 1", 1),  # NINT(0.4) = 0 -> 1 s
                          ("time_step = 0, starting_time_step = 1, starting_time_step_den = 2, min_time_step = 0", 0.5),
                          ("time_step = 60, starting_time_step = 50", 50),
                          ("time_step = 60", 60)):
            nl = real_case(f"&time_control history_interval_s = 600 /\n&domains {dom}, use_adaptive_time_step = .true."
                           " /\n&physics /\n")
            if dom == "time_step = 0":
                nl = re.sub(r"\bd[xy] = 15000,", "", nl)
            t = WrfTranslator(parse_namelist(nl))
            cfg = t.translate()
            self.assertEqual((t.errors, cfg["time"]["dt"]), ([], want), dom)
        # adapt_timestep rounds the starting time step to 1/100 s before the limits: 1/3 s is 0.33 s; 1/250 s is 0
        for dom, want in (("starting_time_step = 1, starting_time_step_den = 3, min_time_step = 0", 0.33),
                          ("starting_time_step = 1, starting_time_step_den = 200, min_time_step = 0", 0.01)):
            t = WrfTranslator(parse_namelist(real_case(
                f"&time_control history_interval_s = 600 /\n&domains time_step = 0, {dom}, use_adaptive_time_step = "
                ".true. /\n&physics /\n")))
            cfg = t.translate()
            self.assertEqual((t.errors, cfg["time"]["dt"]), ([], want), dom)
        for nl, err in (("&domains time_step = 60, use_adaptive_time_step = .true. /\n&physics sst_update = 1 /",
                         "sst_update"),
                        ("&domains time_step = 0, starting_time_step = 1, starting_time_step_den = 250, min_time_step "
                         "= 0, use_adaptive_time_step = .true. /\n&physics /", "not positive"),
                        ("&domains time_step = 0, max_time_step = 60, max_time_step_den = -2, min_time_step = 45, "
                         "use_adaptive_time_step = .true. /\n&physics /", "max_time_step_den = -2"),
                        ("&domains time_step = 0 /\n&physics /", "time_step = 0 without use_adaptive_time_step")):
            t = WrfTranslator(parse_namelist(real_case(f"&time_control history_interval_s = 600 /\n{nl}\n")))
            t.translate()
            self.assertIn(err, " ".join(t.errors), nl)

    def test_adaptive_time_step_nest(self):
        """use_adaptive_time_step with a two-way nest (adaptation_domain 1): a nest's own max_domains values (a missing
        entry: the Registry default) go to [d02] time_<key> where they differ from d01's, its history interval to
        [d02] time_history_interval_s; more than two domains, adaptation_domain > 1 and a one-way nest are errors."""
        nest = self.NEST.replace("input_from_file = .true., .true.", "input_from_file = .true., .true., "
                                 "history_interval_s = 600, 300, run_days = 0, run_hours = 1")
        adapt = "time_step = 60, use_adaptive_time_step = .true., "
        t, sec = self.translate(nest.replace("time_step = 60,", adapt + "target_cfl = 1.0, 0.9, "
                                                         "max_step_increase_pct = 5, 51, starting_time_step = 60, "
                                                         "max_time_step = 90, 30,"))
        self.assertEqual(t.errors, [])
        self.assertTrue(sec["time"]["adaptive"])
        self.assertEqual((sec["time"]["target_cfl"], sec["time"]["starting_time_step"]), (1.0, 60))
        d2 = sec["d02"]
        # starting_time_step has no nest entry: the Registry default -1 (NINT(4 * dx / 1000) of the nest)
        self.assertEqual((d2["time_target_cfl"], d2["time_max_step_increase_pct"], d2["time_starting_time_step"],
                          d2["time_max_time_step"], d2["time_history_interval_s"], d2["out_interval"]),
                         (0.9, 51, -1, 30, 300, 10**9))
        self.assertNotIn("time_target_hcfl", d2)
        # a run as long as interval_seconds reaches a boundary time (the shortened step: not proven on nests)
        t, _ = self.translate(nest.replace("run_hours = 1", "run_hours = 3").replace("time_step = 60,", adapt))
        self.assertIn("with a nest over a lateral boundary time (run length 10800 s >= interval_seconds = 10800)",
                      " ".join(t.errors))
        for extra, err in (("adaptation_domain = 2,", "adaptation_domain > 1"),
                           ("feedback = 0,", "one-way nest"),
                           ("max_dom = 3,", "more than two domains")):
            nl = nest.replace("time_step = 60,", adapt + extra)
            if extra.startswith("max_dom"):
                nl = nl.replace("max_dom = 2,", "").replace("input_from_file = .true., .true.,",
                                                             "input_from_file = .true., .true., .true.,").replace(
                    "e_we = 120, 121,", "e_we = 120, 121, 121,").replace(
                    "e_sn = 90, 91,", "e_sn = 90, 91, 91,").replace("parent_id = 0, 1,", "parent_id = 0, 1, 2,").replace(
                    "i_parent_start = 1, 40,", "i_parent_start = 1, 40, 40,").replace(
                    "j_parent_start = 1, 30,", "j_parent_start = 1, 30, 30,").replace(
                    "parent_grid_ratio = 1, 3,", "parent_grid_ratio = 1, 3, 3,").replace(
                    "parent_time_step_ratio = 1, 3 ", "parent_time_step_ratio = 1, 3, 3 ")
            t, _ = self.translate(nl)
            self.assertIn(err, " ".join(t.errors), extra)

    def test_scalar_adv_opt_without_physics(self):
        # module_em.F rk_tendency: scalar_adv_opt 3 / 4 advect theta with WENO on the last RK stage, also in dry runs
        ideal = ("&time_control run_minutes = 10 /\n&domains time_step = 3, e_we = 202, e_sn = 3, e_vert = 81, dx = 250,"
                 " dy = 250, ztop = 20000 /\n&dynamics scalar_adv_opt = {v} /\n&bdy_control periodic_x = .true.,"
                 " periodic_y = .true. /\n&ideal ideal_case = 1 /\n")
        for v in (0, 2, 3, 4):
            t, sec = self.translate(ideal.format(v=v))
            self.assertEqual(t.errors, [])
            self.assertEqual(sec["dyn"]["scalar_adv_opt"], v)
        t, sec = self.translate(ideal.format(v=1))
        self.assertNotIn("scalar_adv_opt", sec["dyn"])  # the model's default 1
        t, sec = self.translate(self.FULL.replace("mp_physics = 0", "mp_physics = 8")
                                .replace("&dynamics ", "&dynamics scalar_adv_opt = 2, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["dyn"]["scalar_adv_opt"], 2)

    def test_nest_diff_6th_factor(self):
        # each domain diffuses with its own diff_6th_factor when its diff_6th_opt /= 0 (domain 1 has none here)
        t, sec = self.translate(self.NEST + "&dynamics diff_6th_opt = 0, 2, diff_6th_factor = 0.25, 0.25 /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("diff_6th_factor", sec["dyn"])
        self.assertEqual((sec["d02"]["diff_6th_opt"], sec["d02"]["diff_6th_factor"]), (2, 0.25))
        t, sec = self.translate(self.NEST + "&dynamics diff_6th_opt = 2, 2, diff_6th_factor = 0.25, 0.25 /\n")
        self.assertEqual(sec["dyn"]["diff_6th_factor"], 0.25)
        self.assertNotIn("diff_6th_factor", sec["d02"])
        t, sec = self.translate(self.NEST + "&dynamics diff_6th_opt = 0, 2 /\n")
        self.assertNotIn("diff_6th_factor", sec["d02"])  # the Registry default 0.12, the model's

    def test_nest_scalar_advection_orders(self):
        # module_advect_em.F: each domain's h_sca_adv_order / v_sca_adv_order (Registry 5 / 3) for theta and scalars
        for dyn, err in (("h_mom_adv_order = 5, 6", "h_sca_adv_order = 5 differs from h_mom_adv_order = 6"),
                         ("h_mom_adv_order = 5, 6, h_sca_adv_order = 5, 5", "h_sca_adv_order = 5 differs"),
                         ("v_mom_adv_order = 3, 4", "v_sca_adv_order = 3 differs from v_mom_adv_order = 4")):
            t, _ = self.translate(self.NEST + f"&dynamics {dyn} /\n")
            self.assertTrue(any(err in e and "d02" in e for e in t.errors), (dyn, t.errors))
        t, _ = self.translate(self.NEST + "&dynamics h_mom_adv_order = 5, 5, v_mom_adv_order = 3, 3 /\n")
        self.assertEqual(t.errors, [])

    def test_nest_start_and_end_dates(self):
        # set_timekeeping: run_* sets domain 1's stop time only, a nest stops at its end_*; a missing entry is the
        # Registry default (start 1993-03-13_12, end 1993-03-14_12), not domain 1's value
        dates = ("run_hours = 6, start_year = 2024, 2024, start_month = 7, 7, start_day = 1, 1, start_hour = {sh} "
                 "end_year = 2024, 2024, end_month = 7, 7, end_day = 1, 1, end_hour = {eh} ")

        def nest(sh, eh):
            return self.NEST.replace("&time_control ", "&time_control " + dates.format(sh=sh, eh=eh))
        t, _ = self.translate(nest("0, 0,", "6, 6,"))
        self.assertEqual(t.errors, [])
        t, _ = self.translate(nest("0, 0,", "12, 12,"))  # the nest's end after domain 1's stop: WRF's run
        self.assertEqual(t.errors, [])
        t, _ = self.translate(nest("0, 0,", "3, 3,"))
        self.assertTrue(any("end date of domain 2" in e for e in t.errors), t.errors)
        t, _ = self.translate(nest("0,", "6, 6,"))
        self.assertTrue(any("start_hour = [0, 12]" in e for e in t.errors), t.errors)
        t, _ = self.translate(nest("0, 0,", "6,"))
        self.assertTrue(any("end_hour = [6, 12]" in e for e in t.errors), t.errors)

    def test_run_length_from_registry_dates(self):
        # without run_*: end_*(1) - start_*(1), a component the namelist leaves out the Registry default
        t, sec = self.translate(self.FULL)
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["run"]["run_time"], 86400)  # 1993-03-13_12 to 1993-03-14_12
        t, sec = self.translate(self.FULL.replace("&time_control ", "&time_control start_hour = 0, end_day = 13, "))
        self.assertEqual(sec["run"]["run_time"], 12 * 3600)
        t, sec = self.translate(self.FULL.replace("&time_control ", "&time_control end_day = 13, "))
        self.assertTrue(any("run length 0 s" in e for e in t.errors), t.errors)
        t, sec = self.translate(self.FULL.replace("&time_control ", "&time_control end_day = 13, end_hour = 0, "
                                                  "end_minute = 900, "))  # WRFU_TimeSet carries the minutes over
        self.assertEqual(sec["run"]["run_time"], 3 * 3600)

    def test_sst_update_without_column_physics(self):
        # WRF reads wrflowinp (auxinput4) in every run with sst_update = 1; CPPWRF with the column physics only
        text = self.FULL.replace("mp_physics = 0", "mp_physics = 6").replace(
            "&time_control ", "&time_control auxinput4_interval = 360, io_form_auxinput4 = 2, ").replace(
            "&physics ", "&physics sst_update = 1, ")
        t, _ = self.translate(text)
        self.assertTrue(any("sst_update = 1 without" in e for e in t.errors), t.errors)

    def test_ghg_input_non_binary(self):
        # check_a_mundo:974-1004 & radiation_driver: CAM GHG tables only for ghg_input == 1; other values use 0
        rad = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
               " sf_surface_physics = 2, bl_pbl_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, ghg_input = 2 /\n")
        t, sec = self.translate(real_case(rad))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["ghg_input"], 0)
        self.assertTrue(any("ghg_input = 2" in n for n in t.notices), t.notices)
        t, sec = self.translate(self.FULL.replace("&physics ", "&physics ghg_input = 2, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("phys", sec)
        self.assertTrue(any("ghg_input = 2" in n for n in t.notices), t.notices)

    def test_tice2tsk_if2cold_with_fractional_seaice_0(self):
        # check_a_mundo:1010-1016: warning only when fractional_seaice = 0 and tice2tsk_if2cold = .true.
        noah = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0",
                                 "sf_sfclay_physics = 1, sf_surface_physics = 2")
        for base in (noah, self.FULL):
            t, sec = self.translate(base.replace("&physics ", "&physics fractional_seaice = 0, tice2tsk_if2cold = .true., "))
            self.assertEqual(t.errors, [])
            self.assertNotIn("tice2tsk_if2cold", sec.get("phys", {}))
            self.assertTrue(any("You set tice2tsk_if2cold = .true.,  but fractional_seaice = 0" in n
                                for n in t.notices), t.notices)
        t, sec = self.translate(noah.replace("&physics ", "&physics fractional_seaice = 1, tice2tsk_if2cold = .true., "))
        self.assertEqual(t.errors, [])
        self.assertTrue(sec["phys"]["tice2tsk_if2cold"])

    def test_sf_urban_physics_innermost_domain_copy(self):
        # check_a_mundo:1063-1077: every domain adopts sf_urban_physics(max_dom)
        sfc = "sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, bl_pbl_physics = 2*1, "
        for vals in ("1, 0", "1"):
            t, sec = self.translate(self.NEST + f"&physics {sfc}sf_urban_physics = {vals} /\n")
            self.assertEqual(t.errors, [], vals)
            self.assertNotIn("sf_urban_physics", sec["phys"])
            self.assertTrue(any("sf_urban_physics option must be identical in each domain" in n
                                for n in t.notices), (vals, t.notices))
        for vals in ("0, 1", "1, 1"):  # the UCM on every domain: translated (FP64 and FP32, suite case UCN3)
            t, sec = self.translate(self.NEST + f"&physics {sfc}sf_urban_physics = {vals} /\n")
            self.assertEqual(t.errors, [], vals)
            self.assertEqual(sec["phys"]["sf_urban_physics"], 1)
            self.assertFalse(any("sf_urban_physics = 1 with nests" in w for w in t.warnings), (vals, t.warnings))
            t, _ = self.translate(self.NEST + f"&physics {sfc}sf_urban_physics = {vals}, use_wudapt_lcz = 1 /\n")
            self.assertTrue(any("use_wudapt_lcz = 1 is not supported" in e for e in t.errors), (vals, t.errors))

    def test_icloud_2_3(self):
        # cal_cldfra2 / cal_cldfra3: one domain, RRTMG LW and SW, no cumulus / BMJ / MYNN subgrid clouds in the radiation
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = {mp}, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = {pbl}, cu_physics = 1, ra_lw_physics = {ra},"
                " ra_sw_physics = {ra}, icloud = {ic}{opts} /\n")
        def tr(mp=6, pbl=1, ra=4, ic=3, opts=""):
            return self.translate(real_case(base.format(mp=mp, pbl=pbl, ra=ra, ic=ic, opts=opts)))
        for ic in (2, 3):
            t, sec = tr(ic=ic)
            self.assertEqual(t.errors, [], ic)
            self.assertEqual(sec["phys"]["icloud"], ic)
            for kw, msg in (({"ra": 1}, "RRTMG longwave and shortwave"), ({"mp": 0}, "need a microphysics scheme"),
                            ({"mp": 5}, "need a microphysics scheme"),
                            ({"opts": ", cu_rad_feedback = .true."}, "cu_rad_feedback or bmj_rad_feedback"),
                            ({"pbl": 5, "opts": ", sf_sfclay_physics = 5"}, "MYNN subgrid clouds")):
                t, _ = tr(ic=ic, **kw)
                self.assertTrue(any(msg in e for e in t.errors), (ic, kw, t.errors))
        t, _ = tr(ic=3, mp=3)  # check_a_mundo: WSM3 / Kessler have no QICE
        self.assertTrue(any("Need microphysics schemes with QICE array for icloud = 3" in e for e in t.errors), t.errors)
        t, sec = tr(ic=2, mp=3)
        self.assertEqual(t.errors, [])
        t, _ = self.translate(real_case(base.format(mp=6, pbl=1, ra=4, ic=3, opts=", bmj_rad_feedback = .true.").replace(
            "cu_physics = 1", "cu_physics = 2")))
        self.assertTrue(any("cu_rad_feedback or bmj_rad_feedback" in e for e in t.errors), t.errors)
        t, _ = tr(ic=3, pbl=5, opts=", icloud_bl = 0")
        self.assertFalse(any("MYNN subgrid clouds" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, mp_physics = 2*6,"
                              " cu_physics = 1, 0, icloud = 3, ra_lw_physics = 4, 4, ra_sw_physics = 4, 4 /\n")
        self.assertTrue(any("icloud = 3 on nested domains" in e for e in t.errors), t.errors)

    def test_swint_opt(self):
        # swint_opt = 1: RRTMG shortwave, one domain, the fixed time step; 2 (FARMS) is not ported
        base = ("&time_control /\n&domains time_step = 60{dom} /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, ra_lw_physics = 4,"
                " ra_sw_physics = {sw}, swint_opt = {si} /\n")
        def tr(sw=4, si=1, dom=""):
            return self.translate(real_case(base.format(sw=sw, si=si, dom=dom)))
        t, sec = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["swint_opt"], 1)
        t, sec = tr(si=0)
        self.assertNotIn("swint_opt", sec["phys"])
        for kw, msg in (({"si": 2}, "swint_opt = 2 (FARMS) is not supported"), ({"sw": 1}, "RRTMG shortwave"),
                        ({"dom": ", use_adaptive_time_step = .true."}, "swint_opt = 1 with use_adaptive_time_step")):
            t, _ = tr(**kw)
            self.assertTrue(any(msg in e for e in t.errors), (kw, t.errors))
        t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, mp_physics = 2*6,"
                              " cu_physics = 1, 0, swint_opt = 1, ra_lw_physics = 4, 4, ra_sw_physics = 4, 4 /\n")
        self.assertTrue(any("swint_opt = 1 on nested domains" in e for e in t.errors), t.errors)

    def test_aer_opt(self):
        # aer_opt = 1 (Tegen climatology): RRTMG shortwave, one domain, the fixed time step; 2 and 3 are not ported
        base = ("&time_control /\n&domains time_step = 60{dom} /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, ra_lw_physics = 4,"
                " ra_sw_physics = {sw}, aer_opt = {a} /\n")
        def tr(sw=4, a=1, dom=""):
            return self.translate(real_case(base.format(sw=sw, a=a, dom=dom)))
        t, sec = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["aer_opt"], 1)
        t, sec = tr(a=0)
        self.assertNotIn("aer_opt", sec["phys"])
        for kw, msg in (({"a": 3}, "aer_opt = 3 is supported by CPPWRF with mp_physics = 28"),
                        ({"a": 4}, "aer_opt = 4 is not supported"), ({"a": -1}, "aer_opt = -1 is not supported"),
                        ({"sw": 1}, "aer_opt = 1 is supported by CPPWRF with the RRTMG shortwave"),
                        ({"sw": 1, "a": 2}, "aer_opt = 2 is supported by CPPWRF with the RRTMG shortwave"),
                        ({"dom": ", use_adaptive_time_step = .true."}, "aer_opt = 1 with use_adaptive_time_step"),
                        ({"a": 2, "dom": ", use_adaptive_time_step = .true."},
                         "aer_opt = 2 with use_adaptive_time_step")):
            t, _ = tr(**kw)
            self.assertTrue(any(msg in e for e in t.errors), (kw, t.errors))
        for a in (1, 2):
            t, _ = self.translate(self.NEST + "&physics sf_sfclay_physics = 2*1, sf_surface_physics = 2*2, mp_physics = 2*6,"
                                  f" cu_physics = 1, 0, aer_opt = {a}, ra_lw_physics = 4, 4, ra_sw_physics = 4, 4 /\n")
            self.assertTrue(any(f"aer_opt = {a} on nested domains" in e for e in t.errors), t.errors)

    def test_aer_opt_3(self):
        # aer_opt = 3: the aerosol-aware Thompson (mp_physics = 28), RRTMG shortwave, one domain
        t, sec = self.translate(real_case(
            "&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 28, sf_sfclay_physics = 1,"
            " sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4,"
            " aer_opt = 3 /\n"))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["aer_opt"], 3)
        # FP32 against WRF real*4 since FP32 parity 3 (AER3): no FP64-only warning
        self.assertFalse(any("aer_opt = 3" in w for w in t.warnings), t.warnings)

    def test_aer_keys_inactive_without_aer_opt_2(self):
        # calc_aerosol_rrtmg_sw reads aer_type / aer_*_opt / aer_*_val with aer_opt = 2 only (aer_opt = 3 passes its
        # own taer_* options): with aer_opt 0, 1 or 3 they have no effect in WRF, a notice here, not an error
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = {mp}, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4"
                "{x} /\n")
        for mp, x in ((6, ", aer_type = 2"), (6, ", aer_opt = 0, aer_type = 2, aer_aod550_val = 0.2"),
                      (6, ", aer_opt = 1, aer_ssa_opt = 3, aer_asy_val = 0.7"),
                      (28, ", aer_opt = 3, aer_aod550_val = 0.2, aer_angexp_opt = 3")):
            t, sec = self.translate(real_case(base.format(mp=mp, x=x)))
            self.assertEqual(t.errors, [], x)
            self.assertFalse(any(k.startswith("aer_") and k != "aer_opt" for k in sec.get("phys", {})), (x, sec))
            self.assertTrue(any("inactive (read with aer_opt = 2 only" in n for n in t.notices), (x, t.notices))

    def test_aer_opt_2(self):
        # aer_opt = 2 (calc_aerosol_rrtmg_sw): aer_aod550_opt 1; aer_angexp/ssa/asy_opt 1 or 3; aer_type 1-3; the *_val
        # in calc_aerosol_rrtmg_sw's ranges; defaults are not written
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, cu_physics = 1, ra_lw_physics = 4,"
                " ra_sw_physics = 4, aer_opt = 2{x} /\n")
        def tr(x=""):
            return self.translate(real_case(base.format(x=x)))
        t, sec = tr()
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["aer_opt"], 2)
        for k in ("aer_type", "aer_angexp_opt", "aer_ssa_opt", "aer_asy_opt", "aer_aod550_val"):
            self.assertNotIn(k, sec["phys"])
        t, sec = tr(", aer_type = 3, aer_angexp_opt = 3, aer_ssa_opt = 3, aer_asy_opt = 3, aer_aod550_val = 0.3,"
                    " aer_angexp_val = 1.1, aer_ssa_val = 0.9, aer_asy_val = 0.7")
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["aer_type"], sec["phys"]["aer_angexp_opt"], sec["phys"]["aer_ssa_opt"],
                          sec["phys"]["aer_asy_opt"]), (3, 3, 3, 3))
        self.assertEqual((sec["phys"]["aer_aod550_val"], sec["phys"]["aer_angexp_val"], sec["phys"]["aer_ssa_val"],
                          sec["phys"]["aer_asy_val"]), (0.3, 1.1, 0.9, 0.7))
        for x, msg in ((", aer_aod550_opt = 2", "aer_aod550_opt = 2 is not supported"),
                       (", aer_angexp_opt = 2", "aer_angexp_opt = 2 is not supported"),
                       (", aer_ssa_opt = 2", "aer_ssa_opt = 2 is not supported"),
                       (", aer_asy_opt = 2", "aer_asy_opt = 2 is not supported"),
                       (", aer_type = 4", "aer_type = 4 is not supported"),
                       (", aer_aod550_val = -0.1", "aer_aod550_val = -0.1 is out of its range"),
                       (", aer_ssa_val = 1.2", "aer_ssa_val = 1.2 is out of its range"),
                       (", aer_asy_val = -0.2", "aer_asy_val = -0.2 is out of its range")):
            t, _ = tr(x)
            self.assertTrue(any(msg in e for e in t.errors), (x, t.errors))

    def test_mskf_icloud_and_cu_diag_order(self):
        # check_a_mundo:1390-1398 runs before L2198-2239: MSKF sets icloud = 1 and cu_rad_feedback = .true.
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, {opts} /\n")
        for ic in (2, 3):
            t, sec = self.translate(real_case(base.format(opts=f"cu_physics = 11, icloud = {ic}")))
            self.assertEqual(t.errors, [], ic)
            self.assertNotIn("icloud", sec["phys"])
            self.assertTrue(any("cu_physics is 11, setting icloud = 1 and cu_rad_feedback = T" in n
                                for n in t.notices), t.notices)
        t, _ = self.translate(real_case(base.format(opts="cu_physics = 1, icloud = 4")))
        self.assertTrue(any("icloud = 4 is not supported" in e for e in t.errors), t.errors)
        t, _ = self.translate(real_case(base.format(opts="cu_physics = 11, cu_rad_feedback = .false., cu_diag = 1")))
        self.assertEqual(t.errors, [])
        t, _ = self.translate(real_case(base.format(opts="cu_physics = 1, cu_rad_feedback = .false., cu_diag = 1")))
        self.assertTrue(any("Using cu_diag=1 requires use of one of the following CU schemes" in e
                            for e in t.errors), t.errors)

    def test_sst_update_0_zeroes_auxinput4(self):
        # check_a_mundo:1446-1459: sst_update = 0 zeroes io_form_auxinput4 and auxinput4_interval{,_y,_d,_h,_m,_s}
        noah = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0",
                                 "sf_sfclay_physics = 1, sf_surface_physics = 2")
        tc = "&time_control io_form_auxinput4 = 2, auxinput4_interval_h = 6, auxinput4_interval_m = 30, auxinput4_interval_s = 10 /"
        for base in (noah, self.FULL):
            t, sec = self.translate(base.replace("&time_control /", tc).replace("&physics ", "&physics sst_update = 0, "))
            self.assertEqual(t.errors, [])
            self.assertNotIn("sst_update", sec.get("phys", {}))
            self.assertTrue(any("sst_update is 0, setting io_form_auxinput4 = 0 and auxinput4_interval = 0" in n
                                for n in t.notices), t.notices)

    def test_mynn_edmf_reset_with_non_mynn_pbl(self):
        # check_a_mundo:1775-1782: non-MYNN PBL resets bl_mynn_edmf, bl_mynn_edmf_dd and bl_mynn_output to 0
        opts = "bl_mynn_edmf = 0, bl_mynn_edmf_dd = 1, bl_mynn_output = 1"
        for pbl, sfc in ((1, 1), (0, 5), (0, 0)):
            lsm = 2 if (pbl or sfc) else 0
            text = (f"&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6,"
                    f" sf_sfclay_physics = {sfc}, sf_surface_physics = {lsm}, bl_pbl_physics = {pbl}, {opts} /\n")
            t, sec = self.translate(real_case(text))
            self.assertEqual(t.errors, [], (pbl, sfc))
            for k in ("bl_mynn_edmf", "bl_mynn_edmf_dd", "bl_mynn_output"):
                self.assertNotIn(k, sec.get("phys", {}))
            self.assertTrue(any("bl_mynn_output" in n and "reset to 0" in n for n in t.notices), t.notices)

    def test_mynn_edmf_0_allows_ishallow(self):
        # check_a_mundo:1788-1800: bl_mynn_edmf > 0 forbids ishallow/shcu_physics; bl_mynn_edmf = 0 allows ishallow = 1
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 5,"
                " sf_surface_physics = 2, bl_pbl_physics = 5, cu_physics = 3, {opts} /\n")
        t, sec = self.translate(real_case(base.format(opts="bl_mynn_edmf = 0, ishallow = 1")))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["phys"]["bl_mynn_edmf"], sec["phys"]["ishallow"]), (0, 1))
        t, _ = self.translate(real_case(base.format(opts="bl_mynn_edmf = 1, ishallow = 1")))
        self.assertTrue(any("bl_mynn_edmf > 0 requires both shcu_physics=0 & ishallow=0" in e
                            for e in t.errors), t.errors)
        t, _ = self.translate(real_case(base.format(opts="bl_mynn_edmf = 0, shcu_physics = 2")))
        self.assertTrue(any("shcu_physics = 2" in e for e in t.errors), t.errors)

    def test_icloud_bl_non_mynn_and_positive(self):
        # check_a_mundo:1806-1821 & radiation_driver:1404: non-MYNN resets icloud_bl = 1 to 0 and accepts 0;
        # MYNN tests icloud_bl > 0
        noah = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = {sfc},"
                " sf_surface_physics = 2, bl_pbl_physics = {pbl}, icloud_bl = {val} /\n")
        t, sec = self.translate(real_case(noah.format(sfc=1, pbl=1, val=0)))
        self.assertEqual(t.errors, [])
        self.assertNotIn("icloud_bl", sec["phys"])
        t, sec = self.translate(real_case(noah.format(sfc=1, pbl=1, val=1)))
        self.assertEqual(t.errors, [])
        self.assertNotIn("icloud_bl", sec["phys"])
        self.assertTrue(any("Need MYNN PBL for icloud_bl = 1, resetting to 0" in n for n in t.notices), t.notices)
        t, sec = self.translate(self.FULL.replace("&physics ", "&physics icloud_bl = 0, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("phys", sec)
        t, sec = self.translate(real_case(noah.format(sfc=5, pbl=5, val=2)))
        self.assertEqual(t.errors, [])
        self.assertNotIn("icloud_bl", sec["phys"])
        self.assertTrue(any("icloud_bl = 2" in n for n in t.notices), t.notices)
        t, sec = self.translate(real_case(noah.format(sfc=5, pbl=5, val=0)))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["icloud_bl"], 0)
        # icloud_bl > 1 without MYNN: WRF keeps it (no reset) and its radiation driver takes CLDFRA_BL: refused
        t, _ = self.translate(real_case(noah.format(sfc=1, pbl=1, val=2)))
        self.assertTrue(any("icloud_bl = 2 with bl_pbl_physics = 1 is not supported" in e for e in t.errors), t.errors)

    def test_lagday_ignored_when_tmn_update_0(self):
        # check_a_mundo:2325-2330: lagday only checked/used when tmn_update = 1
        noah = self.FULL.replace("sf_sfclay_physics = 0, sf_surface_physics = 0",
                                 "sf_sfclay_physics = 1, sf_surface_physics = 2")
        for base in (noah, self.FULL):
            for ld in (1, 30):
                t, sec = self.translate(base.replace("&physics ", f"&physics tmn_update = 0, lagday = {ld}, "))
                self.assertEqual(t.errors, [], ld)
                self.assertNotIn("lagday", sec.get("phys", {}))
                self.assertTrue(any(f"lagday = {ld}" in n and "tmn_update = 0" in n for n in t.notices), t.notices)

    def test_grav_settling_reset_for_mp28_before_validation(self):
        # check_a_mundo:2477-2490: mp_physics = 28 resets any non-zero grav_settling to 0
        text = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 28, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, grav_settling = 3 /\n")
        t, sec = self.translate(real_case(text))
        self.assertEqual(t.errors, [])
        self.assertNotIn("grav_settling", sec["phys"])
        self.assertTrue(any("mp_physics == 28, already has gravitational fog settling; resetting grav_settling to 0"
                            in n for n in t.notices), t.notices)

    def test_scalar_pblmix_wsm3_wsm5_and_mynn(self):
        # module_pbl_driver: WSM3 (3) and WSM5 (4) have no 4-D scalars; MYNN turns scalar_pblmix off (check_a_mundo)
        base = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = {mp}, sf_sfclay_physics = {sfc},"
                " sf_surface_physics = 2, bl_pbl_physics = {pbl}, scalar_pblmix = 1 /\n")
        for mp in (3, 4):
            t, _ = self.translate(real_case(base.format(mp=mp, sfc=1, pbl=1)))
            self.assertEqual(t.errors, [], mp)
            self.assertTrue(any("scalar_pblmix" in n for n in t.notices), t.notices)
        t, _ = self.translate(real_case(base.format(mp=8, sfc=1, pbl=1)))
        self.assertTrue(any("scalar_pblmix = 1" in e for e in t.errors), t.errors)
        t, _ = self.translate(real_case(base.format(mp=8, sfc=5, pbl=5)))
        self.assertEqual(t.errors, [])
        self.assertTrue(any("MYNN is set to mix scalars, turning off scalar_pblmix" in n for n in t.notices), t.notices)
        t, _ = self.translate(self.FULL.replace("mp_physics = 0", "mp_physics = 8, scalar_pblmix = 1"))
        self.assertEqual(t.errors, [])

    def test_vert_refine_fact_zero_rejected(self):
        # Registry default vert_refine_fact = 1; any value != 1 is ndown-specific and unported
        t, _ = self.translate(self.FULL.replace("&domains ", "&domains vert_refine_fact = 0, "))
        self.assertTrue(any("vert_refine_fact = [0]" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.FULL.replace("&domains ", "&domains vert_refine_fact = 1, "))
        self.assertEqual(t.errors, [])

    def test_o3input_reset_for_non_rrtmg(self):
        # check_a_mundo:2948-2962: non-RRTMG radiation resets o3input = 0
        base = ("&time_control /\n&domains time_step = 60 /\n&physics sf_sfclay_physics = 1, sf_surface_physics = 2,"
                " bl_pbl_physics = 1, ra_lw_physics = {lw}, ra_sw_physics = {sw}, o3input = 1 /\n")
        t, sec = self.translate(real_case(base.format(lw=1, sw=1)))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["o3input"], 0)
        self.assertTrue(any("RRTMG radiation is not used, setting:  o3input=0 to avoid data pre-processing" in n
                            for n in t.notices), t.notices)
        t, sec = self.translate(self.FULL.replace("&physics ", "&physics o3input = 1, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("phys", sec)
        self.assertTrue(any("o3input=0" in n for n in t.notices), t.notices)
        t, _ = self.translate(real_case(base.format(lw=4, sw=4)))
        self.assertTrue(any("o3input = 1 is not supported" in e for e in t.errors), t.errors)

    def test_nssl_negative_flags_accepted(self):
        # check_a_mundo:3485-3509: any < 0 value of the four NSSL flags selects mp_physics = 18's defaults
        text = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 18, sf_sfclay_physics = 1,"
                " sf_surface_physics = 2, bl_pbl_physics = 1, nssl_2moment_on = -2, nssl_hail_on = -3,"
                " nssl_ccn_on = -4, nssl_density_on = -5 /\n")
        t, sec = self.translate(real_case(text))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["phys"]["mp_physics"], 18)
        for k in ("nssl_2moment_on", "nssl_hail_on", "nssl_ccn_on", "nssl_density_on"):
            self.assertTrue(any(k in n and "< 0" in n for n in t.notices), (k, t.notices))

    def test_zdamp_vs_ztop_damp_opt(self):
        # Only damp_opt = 2 (rk_rayleigh_damp) crashes when zdamp >= ztop; damp_opt = 1 and 3 are bounded
        ideal = ("&time_control run_minutes = 10 /\n&domains time_step = 3, e_we = 202, e_sn = 3, e_vert = 81,"
                 " dx = 250, dy = 250{ztop} /\n&dynamics damp_opt = {opt}, zdamp = 20000. /\n"
                 "&bdy_control periodic_x = .true., periodic_y = .true. /\n&ideal ideal_case = 1 /\n")
        t, _ = self.translate(ideal.format(opt=2, ztop=""))  # omitted ztop defaults to 15000 m
        self.assertTrue(any("damp_opt = 2" in e and "zdamp = 20000" in e for e in t.errors), t.errors)
        for opt in (1, 3):
            t, sec = self.translate(ideal.format(opt=opt, ztop=", ztop = 15000"))
            self.assertEqual(t.errors, [], opt)
            self.assertEqual((sec["dyn"]["damp_opt"], sec["dyn"]["zdamp"]), (opt, 20000))

    def test_mynn_and_acm2_mp_whitelists(self):
        # MYNN accepts every ported MP carrying qc, qi and qs (4, 6, 8, 10, 14, 16, 17, 18);
        # ACM2 accepts every ported MP carrying qc and qi (4, 6, 8, 10, 14, 16, 17, 18, 28, 50, 51)
        def tr(pbl, sfc, mp):
            text = (f"&time_control /\n&domains time_step = 60 /\n&physics mp_physics = {mp},"
                    f" sf_sfclay_physics = {sfc}, sf_surface_physics = 2, bl_pbl_physics = {pbl} /\n")
            return self.translate(real_case(text))
        for mp in (4, 6, 8, 10, 14, 16, 17, 18):
            t, _ = tr(5, 5, mp)
            self.assertEqual(t.errors, [], ("MYNN", mp, t.errors))
        for mp in (0, 1, 3, 28, 50, 51):
            t, _ = tr(5, 5, mp)
            self.assertTrue(len(t.errors) > 0, ("MYNN", mp))
        for mp in (4, 6, 8, 10, 14, 16, 17, 18, 28, 50, 51):
            t, _ = tr(7, 1, mp)
            self.assertEqual(t.errors, [], ("ACM2", mp, t.errors))
        for mp in (0, 1, 3):
            t, _ = tr(7, 1, mp)
            self.assertTrue(any("needs a microphysics with qc and qi" in e for e in t.errors), ("ACM2", mp, t.errors))

    def test_idcor_and_hail_opt_non_binary(self):
        # WRF treats idcor /= 1 as 0 (Zo_default = 2500 m) and hail_opt /= 1 as 0 (graupel)
        rad = ("&time_control /\n&domains time_step = 60 /\n&physics mp_physics = {mp}, sf_sfclay_physics = 1,"
               " sf_surface_physics = 2, bl_pbl_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4,"
               " idcor = 2, hail_opt = 2 /\n")
        for mp in (6, 16):
            t, sec = self.translate(real_case(rad.format(mp=mp)))
            self.assertEqual(t.errors, [], mp)
            self.assertNotIn("idcor", sec["phys"])
            self.assertNotIn("hail_opt", sec["phys"])
            self.assertTrue(any("idcor = 2" in n and "2500 m" in n for n in t.notices), t.notices)
            self.assertTrue(any("hail_opt = 2" in n and "graupel" in n for n in t.notices), t.notices)

    def test_ideal_hypsometric_opt_reset_to_1(self):
        # share/input_wrf.F:1032-1040: ideal cases always use hypsometric_opt = 1
        ideal = ("&time_control run_minutes = 10 /\n&domains time_step = 3, e_we = 202, e_sn = 3, e_vert = 81,"
                 " dx = 250, dy = 250, ztop = 20000, hypsometric_opt = 2 /\n"
                 "&bdy_control periodic_x = .true., periodic_y = .true. /\n&ideal ideal_case = 1 /\n")
        t, sec = self.translate(ideal)
        self.assertEqual(t.errors, [])
        self.assertNotIn("hypsometric_opt", sec["dyn"])
        self.assertTrue(any("Ideal cases always use hypsometric_opt=1" in n for n in t.notices), t.notices)
        t = WrfTranslator(parse_namelist(complete(ideal)), override_case="straka")
        sec = t.translate()
        self.assertEqual(t.errors, [])
        self.assertNotIn("hypsometric_opt", sec["dyn"])
        self.assertTrue(any("Ideal cases always use hypsometric_opt=1" in n for n in t.notices), t.notices)
        t, sec = self.translate(self.FULL.replace("&domains ", "&domains hypsometric_opt = 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["dyn"]["hypsometric_opt"], 1)

    def test_non_max_domains_array_options_checked_beyond_index_0(self):
        # Non-max_domains array options (max_plevs, max_zlevs, max_ocean) must check every supplied element
        # ocean_z (max_ocean): the 3-D PWP ocean's profile, read only with sf_ocean_physics = 2 (not ported)
        t, _ = self.translate(self.FULL.replace("&domains ", "&domains ocean_z = -1, 10., 20., "))
        self.assertEqual(t.errors, [])
        self.assertTrue(any("ocean_z" in n and "no effect" in n for n in t.notices), t.notices)
        t, _ = self.translate(self.FULL + "&diags z_levels = 0, 0, 0 /\n")
        self.assertEqual(t.errors, [])
        # the levels of p_lev_diags / z_lev_diags = 0 are inactive (wrf.exe reads them only with the diagnostics on):
        # notices, not errors (WRF's test/em_real namelists set them with the diagnostics off)
        for extra, key in (("&diags press_levels = 0, 85000, 50000 /\n", "press_levels"),
                           ("&diags z_levels = 0, 500, 1000 /\n", "z_levels")):
            t, _ = self.translate(self.FULL + extra)
            self.assertEqual(t.errors, [], key)
            self.assertTrue(any(key in n and "inactive" in n for n in t.notices), (key, t.notices))

    def test_digital_filter_initialisation(self):
        # &dfi_control (wrf_dfi): dfi_opt = 0 leaves every other key and the *_dfi options inactive (WRF's
        # test/em_real namelist.input.jan00 / ndown_*); 1 / 2 / 3 as [dfi] for one domain with the physics phy_init_dfi
        # runs again
        jan00 = ("&dfi_control dfi_opt = 0, dfi_nfilter = 7, dfi_write_filtered_input = .false., dfi_cutoff_seconds = "
                 "3600, dfi_time_dim = 1000, dfi_bckstop_year = 2000, dfi_bckstop_month = 1, dfi_bckstop_day = 24, "
                 "dfi_bckstop_hour = 11, dfi_fwdstop_year = 2000, dfi_fwdstop_month = 1, dfi_fwdstop_day = 24, "
                 "dfi_fwdstop_hour = 12, dfi_fwdstop_minute = 30 /\n")
        t, sec = self.translate(self.FULL.replace("time_step = 60", "time_step = 60, time_step_dfi = 30") + jan00)
        self.assertEqual(t.errors, [])
        self.assertNotIn("dfi", sec)
        self.assertTrue(any("dfi_nfilter" in n and "inactive" in n for n in t.notices), t.notices)
        self.assertTrue(any("time_step_dfi" in n and "inactive" in n for n in t.notices), t.notices)
        start = "&time_control run_hours = 1, start_year = 2026, start_month = 10, start_day = 12, start_hour = 0 /\n"
        p4 = ("&physics mp_physics = 6, cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, bl_pbl_physics = 1,"
              " sf_sfclay_physics = 1, sf_surface_physics = 2, num_soil_layers = 4 /\n")
        base = self.FULL.replace("&time_control /\n", start).replace("&physics mp_physics = 0, cu_physics = 0, "
                                 "ra_lw_physics = 0, ra_sw_physics = 0, bl_pbl_physics = 0, sf_sfclay_physics = 0, "
                                 "sf_surface_physics = 0 /\n", p4)

        def dfi(opt, extra=""):
            return (f"&dfi_control dfi_opt = {opt}, dfi_bckstop_year = 2026, dfi_bckstop_month = 10, dfi_bckstop_day "
                    "= 11, dfi_bckstop_hour = 23, dfi_bckstop_minute = 40, dfi_fwdstop_year = 2026, dfi_fwdstop_month = "
                    f"10, dfi_fwdstop_day = 12, dfi_fwdstop_hour = 0, dfi_fwdstop_minute = 20 {extra}/\n")
        t, sec = self.translate(base + dfi(3))
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["dfi"], {"opt": 3, "nfilter": 7, "cutoff_seconds": 3600,
                                      "bckstop": "2026-10-11_23:40:00", "fwdstop": "2026-10-12_00:20:00"})
        self.assertTrue(any("dfi_opt = 3" in w and "FP64 only" in w for w in t.warnings), t.warnings)
        t, sec = self.translate(base + dfi(2, ", dfi_nfilter = 2, dfi_cutoff_seconds = 1800"))
        self.assertEqual(t.errors, [])
        self.assertEqual((sec["dfi"]["opt"], sec["dfi"]["nfilter"], sec["dfi"]["cutoff_seconds"]), (2, 2, 1800))
        t, _ = self.translate(base.replace("diff_opt = 0,", "diff_opt = 0, moist_adv_dfi_opt = 1,") + dfi(2))
        self.assertTrue(any("moist_adv_dfi_opt = 1" in e for e in t.errors), t.errors)
        # DFL: its forecast's clock and output (half the forward window late) are not ported
        t, _ = self.translate(base + dfi(1))
        self.assertTrue(any("dfi_opt = 1 (DFL)" in e for e in t.errors), t.errors)
        # a restart runs no DFI (check_a_mundo)
        t, sec = self.translate(base.replace("start_hour = 0", "start_hour = 0, restart = .true.") + dfi(3))
        self.assertEqual(sec["dfi"], {"opt": 3})  # mp_physics_dfi: the restart files' DFI_Q* fields
        self.assertTrue(any("dfi_opt" in n and "restart" in n for n in t.notices), t.notices)
        for text, err in ((base + dfi(4), "dfi_opt = 4"),
                          (base + dfi(3, ", dfi_nfilter = 8"), "dfi_nfilter = 8"),
                          (base + dfi(3, ", dfi_savehydmeteors = 1"), "dfi_savehydmeteors"),
                          (base + dfi(3, ", dfi_write_dfi_history = .true."), "dfi_write_dfi_history"),
                          (base.replace("mp_physics = 6", "mp_physics = 8") + dfi(3), "mp_physics = 8"),
                          (base.replace("time_step = 60", "time_step = 60, time_step_dfi = 30") + dfi(3), "time_step_dfi"),
                          (base + dfi(3).replace("dfi_bckstop_minute = 40", "dfi_bckstop_minute = 40, "
                                                 "dfi_bckstop_second = 30"), "dfi_bckstop_*"),
                          (base + dfi(3).replace("dfi_bckstop_hour = 23", "dfi_bckstop_day = 12, dfi_bckstop_hour = 1"),
                           "dfi_bckstop_*"),
                          (base.replace("km_opt = 1", "km_opt = 2") + dfi(3), "km_opt = 2"),
                          (base.replace("km_opt = 1", "km_opt = 5") + dfi(3), "km_opt = 5 (SMS-3DTKE)"),
                          (base.replace("ra_sw_physics = 4,", "ra_sw_physics = 4, swint_opt = 1,") + dfi(3),
                           "with swint_opt = 1"),
                          (base.replace("ra_sw_physics = 4,", "ra_sw_physics = 4, aer_opt = 1,") + dfi(3),
                           "with aer_opt = 1"),
                          (base.replace("ra_sw_physics = 4,", "ra_sw_physics = 4, icloud = 2,") + dfi(2),
                           "with icloud = 2"),
                          (base.replace("ra_sw_physics = 4,", "ra_sw_physics = 4, icloud = 3,") + dfi(3),
                           "with icloud = 3"),
                          (base.replace("&physics ", "&physics sf_ocean_physics = 1, ") + dfi(3),
                           "dfi_opt = 3 with the ocean models"),
                          (base.replace("&physics ", "&physics sf_ocean_physics = 2, ") + dfi(3),
                           "dfi_opt = 3 with the ocean models")):
            t, _ = self.translate(text)
            self.assertTrue(any(err in e for e in t.errors), (err, t.errors))
        t, _ = self.translate(self.NEST + "&physics mp_physics = 2*6, sf_sfclay_physics = 2*1, sf_surface_physics = "
                              "2*2, bl_pbl_physics = 2*1 /\n" + dfi(3))
        self.assertTrue(any("nested run" in e for e in t.errors), t.errors)

    @staticmethod
    def dropin_check(text):
        """cppwrf-check / cppwrf-wrf's verdict on a namelist (python/cppwrf/namelist.py check, restart = .true.
        resumed from the wrfrst files)."""
        sys.path.insert(0, os.path.join(REPO_ROOT, "python"))
        from cppwrf import namelist as nlm
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "namelist.input")
            if "history_interval" not in text:  # wrfout files (the drop-in's output format) need an interval
                text = text.replace("&time_control ", "&time_control history_interval = 60, ", 1)
            with open(p, "w") as f:
                f.write(complete(text))
            return nlm.check(p)

    def test_dropin_restart_keeps_restart_rules(self):
        # cppwrf-wrf resumes restart = .true. itself: the translation keeps every restart rule (resuming=True) and
        # leaves out only the "restart = .true. is not translated" error of the direct translation
        single = self.NEST.replace("max_dom = 2", "max_dom = 1")
        phys = self.FDDA_PHYS.replace("2*", "")
        rst = single.replace("&time_control ", "&time_control restart = .true., ") + phys
        t, _ = self.translate(rst)
        self.assertTrue(any("restart = .true. is not translated" in e for e in t.errors), t.errors)
        t, _ = self.translate(rst, resuming=True)
        self.assertEqual(t.errors, [])
        # override_restart_timers / write_hist_at_0h_rst = .true. in the resumed run: WRF resets the file's alarms /
        # writes history frames at the restart time, limited WRF coverage: refused, allowed (and passed on to the model,
        # which marks the files) with &cppwrf allow_unverified
        for key in ("override_restart_timers", "write_hist_at_0h_rst"):
            on = rst.replace("restart = .true., ", f"restart = .true., {key} = .true., ")
            t, _ = self.translate(on, resuming=True)
            self.assertTrue(any(f"{key} = .true. in a resumed run is unverified" in e for e in t.errors), t.errors)
            t, sec = self.translate(on + "&cppwrf allow_unverified = .true. /\n", resuming=True)
            self.assertEqual(t.errors, [])
            self.assertIs(sec["restart"][key], True)
            t, sec = self.translate(on.replace(f"{key} = .true.", f"{key} = .false."), resuming=True)
            self.assertEqual(t.errors, [])
            self.assertNotIn(key, sec.get("restart", {}))
        # hrrr_cycling = .false. with seeded stochastic schemes on a restart: WRF re-seeds, refused in the drop-in path
        msg = "hrrr_cycling = .false. with restart = .true."
        for k in ("skebs = 1", "sppt = 1", "rand_perturb = 1"):
            res = self.dropin_check(rst + f"&stoch {k}, hrrr_cycling = .false. /\n")
            self.assertFalse(res.ok, k)
            self.assertTrue(any(msg in e for e in res.translation.errors), (k, res.translation.errors))
        res = self.dropin_check(rst + "&stoch sppt = 1, hrrr_cycling = .true. /\n")
        self.assertTrue(res.ok, res.translation.errors)
        # a restart runs no DFI (check_a_mundo): a DFI setting WRF ignores there is not refused
        start = "&time_control run_hours = 1, start_year = 2026, start_month = 10, start_day = 12, start_hour = 0 /\n"
        p8 = ("&physics mp_physics = 8, cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, bl_pbl_physics = 1,"
              " sf_sfclay_physics = 1, sf_surface_physics = 2, num_soil_layers = 4 /\n")
        base = self.FULL.replace("&time_control /\n", start).replace("&physics mp_physics = 0, cu_physics = 0, "
                                 "ra_lw_physics = 0, ra_sw_physics = 0, bl_pbl_physics = 0, sf_sfclay_physics = 0, "
                                 "sf_surface_physics = 0 /\n", p8)
        dfi = ("&dfi_control dfi_opt = 3, dfi_bckstop_year = 2026, dfi_bckstop_month = 10, dfi_bckstop_day = 11, "
               "dfi_bckstop_hour = 23, dfi_bckstop_minute = 40, dfi_fwdstop_year = 2026, dfi_fwdstop_month = 10, "
               "dfi_fwdstop_day = 12, dfi_fwdstop_hour = 0, dfi_fwdstop_minute = 20 /\n")
        self.assertFalse(self.dropin_check(base + dfi).ok)  # mp_physics = 8 with DFI on a fresh start
        res = self.dropin_check(base.replace("start_hour = 0", "start_hour = 0, restart = .true.") + dfi)
        self.assertTrue(res.ok, res.translation.errors)
        self.assertEqual(res.translation.sections["dfi"], {"opt": 3})
        self.assertTrue(any("dfi_opt" in n and "inactive in a restart" in n for n in res.translation.notices))

    def test_chem_adv_opt_ignored(self):
        # Registry default chem_adv_opt = 1; stock non-Chem wrf.exe ignores chem_adv_opt
        for val in (0, 1):
            t, _ = self.translate(self.FULL.replace("&dynamics ", f"&dynamics chem_adv_opt = {val}, "))
            self.assertEqual(t.errors, [], val)
            self.assertEqual(t.warnings, [], val)
        t, _ = self.translate(self.NEST + "&dynamics chem_adv_opt = 0 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(t.warnings, [])

    def test_model_refusals_known_to_the_translator(self):
        # what the model refuses (src/cases/dfi.cpp, stoch_setup.cpp, nest_driver.cpp) is an error of the translator
        # too: DFI with do_radar_ref / nwp_diagnostics; &stoch scheme switches other than 0 / 1, spp (or spp_pbl) with
        # MYNN, spp (or spp_lsm) with RUC; fine_input_stream = 2 with urban, the lake model, Noah-MP / RUC, MYNN,
        # mp_physics 28 / 38
        start = "&time_control run_hours = 1, start_year = 2026, start_month = 10, start_day = 12, start_hour = 0 /\n"
        p4 = ("&physics mp_physics = 6, cu_physics = 1, ra_lw_physics = 4, ra_sw_physics = 4, bl_pbl_physics = 1,"
              " sf_sfclay_physics = 1, sf_surface_physics = 2, num_soil_layers = 4 X/\n")
        base = self.FULL.replace("&time_control /\n", start).replace("&physics mp_physics = 0, cu_physics = 0, "
                                 "ra_lw_physics = 0, ra_sw_physics = 0, bl_pbl_physics = 0, sf_sfclay_physics = 0, "
                                 "sf_surface_physics = 0 /\n", p4)
        dfi = ("&dfi_control dfi_opt = 3, dfi_bckstop_year = 2026, dfi_bckstop_month = 10, dfi_bckstop_day = 11,"
               " dfi_bckstop_hour = 23, dfi_bckstop_minute = 40, dfi_fwdstop_year = 2026, dfi_fwdstop_month = 10,"
               " dfi_fwdstop_day = 12, dfi_fwdstop_hour = 0, dfi_fwdstop_minute = 20 /\n")
        t, _ = self.translate(base.replace(" X/", " /") + dfi)
        self.assertEqual(t.errors, [])
        t, _ = self.translate(base.replace(" X/", ", do_radar_ref = 1 /") + dfi)
        self.assertTrue(any("dfi_opt = 3 with do_radar_ref" in e for e in t.errors), t.errors)
        t, _ = self.translate(base.replace(" X/", " /").replace("start_hour = 0", "start_hour = 0, nwp_diagnostics = 1")
                              + dfi)
        self.assertTrue(any("dfi_opt = 3 with nwp_diagnostics" in e for e in t.errors), t.errors)

        single = self.NEST.replace("max_dom = 2", "max_dom = 1")
        phys = self.FDDA_PHYS.replace("2*", "")
        t, _ = self.translate(single + phys + "&stoch spp = 1 /\n")
        self.assertEqual(t.errors, [])
        for k in ("skebs", "sppt", "rand_perturb", "spp", "spp_conv", "spp_pbl", "spp_lsm", "stoch_force_opt"):
            t, _ = self.translate(single + phys + f"&stoch {k} = 2 /\n")
            self.assertTrue(any(f"{k} = 2 is not supported by CPPWRF (0 or 1)" in e for e in t.errors), (k, t.errors))
        mynn = phys.replace("sf_sfclay_physics = 1", "sf_sfclay_physics = 5").replace("bl_pbl_physics = 1",
                                                                                     "bl_pbl_physics = 5")
        ruc = phys.replace("sf_surface_physics = 2", "sf_surface_physics = 3, num_soil_layers = 6")
        for ph, st, msg in ((mynn, "spp = 1", "spp_pbl (or spp) with MYNN"),
                            (ruc, "spp = 1", "spp_lsm (or spp) with the RUC"),
                            (ruc, "spp_lsm = 1", "spp_lsm (or spp) with the RUC")):
            t, _ = self.translate(single + ph + f"&stoch {st} /\n")
            self.assertTrue(any(msg in e for e in t.errors), (st, t.errors))
        t, _ = self.translate(single + ruc + "&stoch spp_conv = 1 /\n")
        self.assertFalse(any("spp_lsm (or spp)" in e for e in t.errors), t.errors)

        def fis(phys):
            t = WrfTranslator(parse_namelist(real_case(
                "&time_control input_from_file = .true., .true. fine_input_stream = 0, 2, io_form_auxinput2 = 2 /\n"
                "&domains time_step = 60, max_dom = 2, e_we = 100, 61, e_sn = 100, 61, e_vert = 45, 45,"
                " parent_id = 0, 1, i_parent_start = 1, 30, j_parent_start = 1, 30, parent_grid_ratio = 1, 3,"
                " parent_time_step_ratio = 1, 3 /\n" + f"&physics {phys} /\n")))
            t.translate()
            return t.errors
        for ph, why in (("sf_urban_physics = 1, 1", "sf_urban_physics /= 0"),
                        ("sf_lake_physics = 1, 1", "sf_lake_physics /= 0"),
                        ("sf_surface_physics = 4, 4", "sf_surface_physics other than 2 (Noah)"),
                        ("bl_pbl_physics = 5, 5", "bl_pbl_physics = 5 / 6"),
                        ("mp_physics = 28, 28", "mp_physics = 28 / 38")):
            self.assertIn(f"fine_input_stream = 2 with {why}", " ".join(fis(ph)), ph)

    def test_moving_nest_registry_defaults_accepted(self):
        # Moving-nest options at WRF Registry defaults must not be rejected
        defaults = ("vortex_interval = 15, max_vortex_speed = 40, corral_dist = 8, track_level = 50000,"
                    " time_to_move = 0., move_id = 0, move_interval = 999999999, move_cd_x = 0, move_cd_y = 0, ")
        t, _ = self.translate(self.FULL.replace("&domains ", "&domains " + defaults))
        self.assertEqual(t.errors, [])
        for bad in ("vortex_interval = 10, ", "max_vortex_speed = 30, ", "time_to_move = 0., 5., "):
            t, _ = self.translate(self.NEST.replace("&domains ", "&domains " + bad))
            self.assertTrue(any("moving nest option" in e for e in t.errors), (bad, t.errors))
        # the move lists without num_moves: WRF's time_for_move2 does not read them
        t, _ = self.translate(self.NEST.replace("&domains ", "&domains move_id = 2, move_interval = 60, "))
        self.assertEqual(t.errors, [])

    # a moving nest needs the column physics of phy_init_moved (the P4 physics of the MV references)
    MOVEPHYS = ("&physics mp_physics = 6, 6, ra_lw_physics = 4, 4, ra_sw_physics = 4, 4, radt = 1, 1,"
                " sf_sfclay_physics = 1, 1, sf_surface_physics = 2, 2, bl_pbl_physics = 1, 1, cu_physics = 1, 1,"
                " num_soil_layers = 4 /\n")

    def test_prescribed_moves_translated(self):
        # num_moves > 0 (WRF "preset moves"): [domains] lists of num_moves entries, missing entries the Registry
        # defaults; a non-default corral_dist goes to [d02]; verified (MV1, MV2): no tier warning, no allow_unverified
        moves = ("num_moves = 3, move_id = 2, 2, 2, move_interval = 15, 30, move_cd_x = 1, -1, 0,"
                 " move_cd_y = 0, 1, -1, corral_dist = 8, 10, ")
        t, gen = self.translate((self.NEST + self.MOVEPHYS).replace("&domains ", "&domains " + moves))
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["domains"]["num_moves"], 3)
        self.assertEqual(gen["domains"]["move_id"], "2,2,2")
        self.assertEqual(gen["domains"]["move_interval"], "15,30,999999999")
        self.assertEqual(gen["domains"]["move_cd_x"], "1,-1,0")
        self.assertEqual(gen["domains"]["move_cd_y"], "0,1,-1")
        self.assertEqual(gen["d02"]["corral_dist"], 10)
        self.assertFalse(any("verification tier" in w for w in t.warnings), t.warnings)
        self.assertNotIn("cppwrf", gen)
        for bad, msg in (("num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 2, ", "invalid move"),
                         ("num_moves = 51, ", "num_moves = 51"),
                         ("num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, corral_dist = 8, 0, ",
                          "corral_dist = 0"),
                         ("num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, vortex_interval = 5, ",
                          "moving nest option")):
            t, _ = self.translate((self.NEST + self.MOVEPHYS).replace("&domains ", "&domains " + bad))
            self.assertTrue(any(msg in e for e in t.errors), (bad, t.errors))
        # a nest of a nest
        three = ("&time_control input_from_file = .true., .true., .true. /\n"
                 "&domains time_step = 60, max_dom = 3, e_we = 120, 121, 61, e_sn = 90, 91, 61, e_vert = 45, 45, 45,"
                 " dx = 15000, parent_id = 0, 1, 2, i_parent_start = 1, 40, 30, j_parent_start = 1, 30, 30,"
                 " parent_grid_ratio = 1, 3, 3, parent_time_step_ratio = 1, 3, 3,"
                 " num_moves = 1, move_id = 3, move_interval = 5, move_cd_x = 1 /\n"
                 "&bdy_control specified = .true., .false., .false. /\n")
        t, _ = self.translate(three + self.MOVEPHYS.replace("6, 6,", "6, 6, 6,"))
        self.assertTrue(any("nests of domain 1 only" in e for e in t.errors), t.errors)

    def test_prescribed_moves_edge_cases(self):
        # a skipped entry takes the Registry default; move_interval >= 999999999 is inactive; no active move: not
        # translated; bool values, a negative move_interval, a ratio > 3 and a nest near domain 1's edge are errors
        t, gen = self.translate((self.NEST + self.MOVEPHYS).replace(
            "&domains ", "&domains num_moves = 3, move_id = 2, , 2, move_interval = 5, 7, 9, move_cd_x = 1, 1, 1, "))
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["domains"]["move_id"], "2,0,2")
        t, gen = self.translate((self.NEST + self.MOVEPHYS).replace(
            "&domains ", "&domains num_moves = 2, move_id = 2, 2, move_interval = 1000000000, 999999999, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("num_moves", gen.get("domains", {}))
        self.assertTrue(any("no move is active" in w for w in t.warnings), t.warnings)
        for bad, msg in (("num_moves = .true., ", "num_moves = True"),
                         ("num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, corral_dist = 8, .true., ",
                          "corral_dist = True"),
                         ("num_moves = 1, move_id = 2, move_interval = -1, move_cd_x = 1, ", "must be >= 0"),
                         ("num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = .true., ", "integers expected")):
            t, _ = self.translate((self.NEST + self.MOVEPHYS).replace("&domains ", "&domains " + bad))
            self.assertTrue(any(msg in e for e in t.errors), (bad, t.errors))
        near = (self.NEST + self.MOVEPHYS).replace("&domains ", "&domains num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, ")
        t, _ = self.translate(near.replace("i_parent_start = 1, 40,", "i_parent_start = 1, 4,"))
        self.assertTrue(any("too near domain 1's edge" in e for e in t.errors), t.errors)
        t, _ = self.translate(near.replace("parent_grid_ratio = 1, 3,", "parent_grid_ratio = 1, 5,")
                              .replace("e_we = 120, 121,", "e_we = 120, 121,"))
        self.assertTrue(any("parent_grid_ratio = 5 > 3" in e for e in t.errors), t.errors)

    def test_vortex_following_translated(self):
        # --vortex-following (a wrf.exe built with configure nesting 3): [domains] vortex_following (and a
        # non-default track_level), [d02] the non-default vortex_interval, max_vortex_speed, time_to_move,
        # corral_dist; the prescribed moves are ignored with a warning
        nest = self.NEST + self.MOVEPHYS
        keys = ("vortex_interval = 15, 1, max_vortex_speed = 40, 20, track_level = 70000, time_to_move = 0., 2.,"
                " corral_dist = 8, 28, ")
        t, gen = self.translate(nest.replace("&domains ", "&domains " + keys), vortex_following=True)
        self.assertEqual(t.errors, [])
        self.assertIs(gen["domains"]["vortex_following"], True)
        self.assertEqual(gen["domains"]["track_level"], 70000)
        mv_keys = ("vortex_interval", "max_vortex_speed", "time_to_move", "corral_dist")
        self.assertEqual({k: v for k, v in gen["d02"].items() if k in mv_keys},
                         {"vortex_interval": 1, "max_vortex_speed": 20, "time_to_move": 2.0, "corral_dist": 28})
        # the defaults: only the switch
        t, gen = self.translate(nest, vortex_following=True)
        self.assertEqual(t.errors, [])
        self.assertEqual({k: v for k, v in gen["domains"].items() if k in ("vortex_following", "track_level")},
                         {"vortex_following": True})
        self.assertFalse(set(gen.get("d02", {})) & set(mv_keys))
        # the preset moves are not compiled into a vortex build
        t, gen = self.translate(nest.replace(
            "&domains ", "&domains num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, "),
            vortex_following=True)
        self.assertEqual(t.errors, [])
        self.assertNotIn("num_moves", gen["domains"])
        self.assertTrue(any("ignores the prescribed moves" in w for w in t.warnings), t.warnings)
        # without the switch the vortex keys stay errors, zero values too
        for bad in ("vortex_interval = 15, 1, ", "vortex_interval = 0, 0, ", "max_vortex_speed = 0, 0, ",
                    "track_level = 0, "):
            t, _ = self.translate(self.NEST.replace("&domains ", "&domains " + bad))
            self.assertTrue(any("--vortex-following" in e for e in t.errors), (bad, t.errors))
        # a moved nest's phy_init is ported for the column physics of a set of options only
        t, _ = self.translate(nest.replace("mp_physics = 6, 6,", "mp_physics = 28, 28,"), vortex_following=True)
        self.assertTrue(any("moving nest d02 with" in e and "mp_physics = 28" in e for e in t.errors), t.errors)
        t, _ = self.translate(self.NEST, vortex_following=True)
        self.assertTrue(any("moving nest d02 without surface-layer" in e for e in t.errors), t.errors)
        for bad, msg in (("vortex_interval = 15, -1, ", "vortex_interval = -1"),
                         ("max_vortex_speed = 40, .true., ", "max_vortex_speed = True"),
                         ("vortex_interval = 15, 100000, max_vortex_speed = 40, 1000, ", "overflows"),
                         ("vortex_interval = 15, 40000000, max_vortex_speed = 40, 0, ", "overflows"),
                         ("track_level = 0, ", "track_level = 0"),
                         ("track_level = 20000000, ", "track_level = 20000000"),
                         ("time_to_move = 0., .true., ", "time_to_move = True"),
                         ("corral_dist = 8, 0, ", "corral_dist = 0")):
            t, _ = self.translate(nest.replace("&domains ", "&domains " + bad), vortex_following=True)
            self.assertTrue(any(msg in e for e in t.errors), (bad, t.errors))
        # geometry: near domain 1's edge, a ratio > 3, a nest of a nest
        t, _ = self.translate(self.NEST.replace("i_parent_start = 1, 40,", "i_parent_start = 1, 4,"),
                              vortex_following=True)
        self.assertTrue(any("too near domain 1's edge" in e for e in t.errors), t.errors)
        three = ("&time_control input_from_file = .true., .true., .true. /\n"
                 "&domains time_step = 60, max_dom = 3, e_we = 120, 121, 61, e_sn = 90, 91, 61, e_vert = 45, 45, 45,"
                 " dx = 15000, parent_id = 0, 1, 2, i_parent_start = 1, 40, 30, j_parent_start = 1, 30, 30,"
                 " parent_grid_ratio = 1, 3, 3, parent_time_step_ratio = 1, 3, 3 /\n"
                 "&bdy_control specified = .true., .false., .false. /\n")
        t, _ = self.translate(three, vortex_following=True)
        self.assertTrue(any("max_dom = 2" in e for e in t.errors), t.errors)
        # one domain: nothing moves
        t, gen = self.translate(self.FULL, vortex_following=True)
        self.assertEqual(t.errors, [])
        self.assertNotIn("vortex_following", gen.get("domains", {}))

    def test_prescribed_moves_physics(self):
        # the physics of the moved nest's phy_init: column physics, the ported options only, no grid_fdda
        mv = (self.NEST + self.MOVEPHYS).replace(
            "&domains ", "&domains num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, ")
        t, gen = self.translate(mv)
        self.assertEqual(t.errors, [])
        self.assertEqual(gen["domains"]["num_moves"], 1)
        t, _ = self.translate(self.NEST.replace(
            "&domains ", "&domains num_moves = 1, move_id = 2, move_interval = 5, move_cd_x = 1, "))
        self.assertTrue(any("moving nest d02 without surface-layer" in e for e in t.errors), t.errors)
        for old, new, msg in (("mp_physics = 6, 6,", "mp_physics = 28, 28,", "mp_physics = 28"),
                              ("bl_pbl_physics = 1, 1,", "bl_pbl_physics = 5, 5,", "bl_pbl_physics = 5"),
                              ("sf_sfclay_physics = 1, 1,", "sf_sfclay_physics = 5, 5,", "sf_sfclay_physics = 5"),
                              ("cu_physics = 1, 1,", "cu_physics = 2, 2,", "cu_physics = 2"),
                              ("cu_physics = 1, 1,", "cu_physics = 3, 3,", "cu_physics = 3"),
                              ("ra_lw_physics = 4, 4,", "ra_lw_physics = 1, 1,", "ra_lw_physics = 1")):
            t, _ = self.translate(mv.replace(old, new))
            self.assertTrue(any("moving nest d02 with" in e and msg in e for e in t.errors), (new, t.errors))
        # WRF's CONUS suite (Thompson, Tiedtke, MYJ / Eta) with gwd_opt on domain 1 only and the tropical suite (New
        # Tiedtke): verified in FP64 (MNC, MNT), a warning that the FP32 build refuses them; gwd_opt on the moving nest
        # stays an error (one gwd_opt value: the nest has the Registry's 0)
        conus = mv.replace("mp_physics = 6, 6,", "mp_physics = 8, 8,").replace(
            "cu_physics = 1, 1,", "cu_physics = 6, 6,").replace("bl_pbl_physics = 1, 1,", "bl_pbl_physics = 2, 2,").replace(
            "sf_sfclay_physics = 1, 1,", "sf_sfclay_physics = 2, 2,")
        for gwd, ok in (("1, 0", True), ("1, 1", False), ("1", True), ("0, 1", False)):
            t, gen = self.translate(conus + f"&dynamics gwd_opt = {gwd} /\n")
            if ok:
                self.assertEqual(t.errors, [], gwd)
                self.assertTrue(any("moving nest d02 with mp_physics = 8, cu_physics = 6, bl_pbl_physics = 2, "
                                    "sf_sfclay_physics = 2: CPPWRF matches WRF in FP64 only" in w for w in t.warnings),
                                t.warnings)
            else:
                self.assertTrue(any("moving nest d02 with gwd_opt = 1" in e for e in t.errors), (gwd, t.errors))
        t, _ = self.translate(mv.replace("cu_physics = 1, 1,", "cu_physics = 16, 16,"))
        self.assertEqual(t.errors, [])
        self.assertTrue(any("moving nest d02 with cu_physics = 16: CPPWRF matches WRF in FP64 only" in w
                            for w in t.warnings), t.warnings)
        t, _ = self.translate(mv)  # the P4 physics: proven in FP32 too (MV1)
        self.assertFalse(any("FP64 only" in w for w in t.warnings), t.warnings)
        fdda = ("&fdda grid_fdda = 1, {}, gfdda_inname = 'wrffdda_d<domain>', gfdda_interval_m = 360, 360,"
                " gfdda_end_h = 6, 6, io_form_gfdda = 2 /\n")
        t, _ = self.translate(mv + fdda.format(1))
        self.assertTrue(any("moving nest d02 with grid_fdda = 1" in e for e in t.errors), t.errors)
        t, _ = self.translate(mv + fdda.format(0))  # nudging of domain 1 only
        self.assertEqual(t.errors, [])
        t, _ = self.translate(mv.replace("&physics ", "&physics usemonalb = .true., "))
        self.assertTrue(any("moving nest d02 with usemonalb" in e for e in t.errors), t.errors)
        # the lake model: bl_init's lakeini on a moved nest's new points is not ported
        t, _ = self.translate(mv.replace("&physics ", "&physics sf_lake_physics = 1, 1, use_lakedepth = 0, 0, "))
        self.assertTrue(any("moving nest d02 with" in e and "sf_lake_physics = 1" in e for e in t.errors), t.errors)
        # branches of the move no case reaches (MNC / MNT: prescribed moves, the same cumulus on both domains, cudt 0,
        # rdmaxalb .true.): errors, as the model refuses them
        for old, new, msg in (("cu_physics = 1, 1,", "cu_physics = 1, 0,", "cu_physics = 0 differing from domain 1's"),
                              ("cu_physics = 1, 1,", "cu_physics = 16, 16, cudt = 5, 5,",
                               "cu_physics = 16 and cudt > 0"),
                              ("&physics ", "&physics rdmaxalb = .false., ", "Noah and rdmaxalb = .false.")):
            t, _ = self.translate(mv.replace(old, new))
            self.assertTrue(any(msg in e for e in t.errors), (new, t.errors))
        vx = self.NEST + self.MOVEPHYS
        t, _ = self.translate(vx, vortex_following=True)  # vortex following with the P4 physics (VX1)
        self.assertEqual(t.errors, [])
        t, _ = self.translate(vx.replace("cu_physics = 1, 1,", "cu_physics = 16, 16,"), vortex_following=True)
        self.assertTrue(any("vortex following with cu_physics = 16" in e for e in t.errors), t.errors)
        # a nest that does not move: no check
        t, _ = self.translate((self.NEST + self.MOVEPHYS.replace("mp_physics = 6, 6,", "mp_physics = 8, 8,")))
        self.assertFalse(any("moving nest" in e for e in t.errors), t.errors)

    def test_omitted_nest_parent_id_rejected(self):
        # Registry default parent_id = 0; omitted nest parent_id must not be inferred as dom_id - 1
        three = ("&time_control input_from_file = .true., .true., .true. /\n"
                 "&domains time_step = 60, max_dom = 3, e_we = 120, 121, 91, e_sn = 90, 91, 61, e_vert = 45, 45, 45,"
                 " dx = 15000, 5000, 1000, dy = 15000, 5000, 1000, parent_id = 0, 1,"
                 " i_parent_start = 1, 40, 30, j_parent_start = 1, 30, 20,"
                 " parent_grid_ratio = 1, 3, 5, parent_time_step_ratio = 1, 3, 5 /\n"
                 "&bdy_control specified = .true., .false., .false. /\n")
        t, _ = self.translate(three)
        self.assertTrue(any("Domain d03: invalid parent_id = 0" in e for e in t.errors), t.errors)
        no_pid = self.NEST.replace("parent_id = 0, 1, ", "")
        t, _ = self.translate(no_pid)
        self.assertTrue(any("Domain d02: invalid parent_id = 0" in e for e in t.errors), t.errors)

    def test_nest_s_we_s_sn_no_d0_fallback(self):
        # Registry default s_we / s_sn = 1: a child omitting its entry gets 1, not d01's value
        t, _ = self.translate(self.NEST.replace("e_we = 120, 121,", "s_we = 2, e_we = 120, 121,"))
        self.assertTrue(any("s_we other than 1" in e for e in t.errors), t.errors)
        self.assertFalse(any("not divisible by parent_grid_ratio" in e for e in t.errors), t.errors)

    def test_inactive_options_accepted_with_notice(self):
        # Inactive options ignored by WRF: opt_thcnd outside Noah, cugd_avedx outside G3, shadlen with
        # topo_shading = 0, gwd_dx_factor on domains with gwd_opt = 0
        for lsm in (1, 3, 4):
            text = (f"&time_control /\n&domains time_step = 60 /\n&physics mp_physics = 6, sf_sfclay_physics = 1,"
                    f" sf_surface_physics = {lsm}, bl_pbl_physics = 1, opt_thcnd = 2 /\n")
            t, sec = self.translate(real_case(text))
            self.assertEqual(t.errors, [], lsm)
            self.assertNotIn("opt_thcnd", sec["phys"])
            self.assertTrue(any("opt_thcnd = 2" in n for n in t.notices), (lsm, t.notices))
        t, sec = self.translate(self.FULL.replace("&physics ", "&physics opt_thcnd = 2, "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("phys", sec)

        for text in (real_case("&time_control /\n&domains time_step = 60 /\n&physics sf_sfclay_physics = 1,"
                               " sf_surface_physics = 2, cu_physics = 1, cugd_avedx = 3 /\n"),
                     self.FULL.replace("&physics ", "&physics cugd_avedx = 3, maxens3 = 12, ")):
            t, sec = self.translate(text)
            self.assertEqual(t.errors, [], text)
            self.assertNotIn("cugd_avedx", sec.get("phys", {}))
            self.assertTrue(any("cugd_avedx = 3" in n for n in t.notices), t.notices)

        t, sec = self.translate(self.FULL.replace("&physics ", "&physics topo_shading = 0, shadlen = 50000., "))
        self.assertEqual(t.errors, [])
        self.assertNotIn("phys", sec)
        self.assertTrue(any("shadlen = 50000.0" in n for n in t.notices), t.notices)

        t, sec = self.translate(self.NEST + "&dynamics gwd_opt = 1, 0, gwd_dx_factor = 3.0 /\n")
        self.assertEqual(t.errors, [])
        self.assertEqual(sec["dyn"]["gwd_dx_factor"], 3.0)
        t, _ = self.translate(self.NEST + "&dynamics gwd_opt = 1, 1, gwd_dx_factor = 3.0 /\n")
        self.assertTrue(any("gwd_dx_factor" in e for e in t.errors), t.errors)
        t, sec = self.translate(self.NEST + "&dynamics gwd_opt = 0, 0, gwd_dx_factor = 3.0 /\n")
        self.assertEqual(t.errors, [])
        self.assertNotIn("gwd_dx_factor", sec["dyn"])
        self.assertTrue(any("gwd_dx_factor" in n for n in t.notices), t.notices)

    def test_grid_allowed_false_default_only_error(self):
        # grid_allowed = .false. hits DEFAULT_ONLY_OPTIONS with its specific message
        t, _ = self.translate(self.NEST.replace("max_dom = 2,", "max_dom = 2, grid_allowed = .true., .false.,"))
        self.assertTrue(any("domains that are not integrated (grid_allowed)" in e for e in t.errors), t.errors)


def fp32_allow(exe):
    """--set cppwrf.allow_unverified=true for an FP32 build (`exe --version`: float32), else nothing: an FP32 build stops
    on option values no FP32 suite case runs (data/verified_options.txt; R0's damp_opt = 0, hybrid_opt = 0 are none),
    and these runs check the translated configuration, not that rule"""
    v = subprocess.run([exe, "--version"], capture_output=True, text=True).stdout.split()
    return ["--set", "cppwrf.allow_unverified=true"] if "float32" in v else []


class TestExecution2Steps(unittest.TestCase):
    """Verify that generated INI executes for 2 steps (binary: $CPPWRF_BIN, default build/cppwrf)."""

    def test_run_r0_2steps(self):
        exe = os.environ.get("CPPWRF_BIN", os.path.join(REPO_ROOT, "build", "cppwrf"))
        if not os.path.exists(exe):
            self.skipTest(f"{exe} not found (set CPPWRF_BIN)")

        nml_path = wrf_runs_path("run_R0_r8/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")

        with tempfile.NamedTemporaryFile(suffix=".ini", mode="w", delete=False) as tf:
            ini_path = tf.name

        try:
            # Generate INI using translator CLI
            cmd_trans = [sys.executable, os.path.join(REPO_ROOT, "tools", "wrf2cppwrf.py"),
                         nml_path, "-o", ini_path]
            ret_trans = subprocess.run(cmd_trans, capture_output=True, text=True)
            self.assertEqual(ret_trans.returncode, 0, f"Translator failed: {ret_trans.stderr}")

            # Run 2 steps with heavy.sh
            cmd_run = [os.path.join(REPO_ROOT, "tools", "heavy.sh"), exe, ini_path,
                       "--set", "run.run_time=120"] + fp32_allow(exe)
            ret_run = subprocess.run(cmd_run, capture_output=True, text=True, cwd=REPO_ROOT)
            self.assertEqual(ret_run.returncode, 0, f"Run failed: {ret_run.stderr}\n{ret_run.stdout}")
            self.assertIn("done, 2 steps", ret_run.stdout)
        finally:
            if os.path.exists(ini_path):
                os.remove(ini_path)

    def test_run_n1_2steps(self):
        exe = os.environ.get("CPPWRF_BIN", os.path.join(REPO_ROOT, "build", "cppwrf"))
        if not os.path.exists(exe):
            self.skipTest(f"{exe} not found (set CPPWRF_BIN)")

        nml_path = wrf_runs_path("run_N1_r8/steps/namelist.input")
        if not os.path.exists(nml_path):
            self.skipTest(f"Namelist not found: {nml_path}")

        with tempfile.NamedTemporaryFile(suffix=".ini", mode="w", delete=False) as tf:
            ini_path = tf.name

        try:
            cmd_trans = [sys.executable, os.path.join(REPO_ROOT, "tools", "wrf2cppwrf.py"),
                         nml_path, "-o", ini_path]
            ret_trans = subprocess.run(cmd_trans, capture_output=True, text=True)
            self.assertEqual(ret_trans.returncode, 0, f"Translator failed: {ret_trans.stderr}")

            cmd_run = [os.path.join(REPO_ROOT, "tools", "heavy.sh"), exe, ini_path,
                       "--set", "run.run_time=120"] + fp32_allow(exe)
            ret_run = subprocess.run(cmd_run, capture_output=True, text=True, cwd=REPO_ROOT)
            self.assertEqual(ret_run.returncode, 0, f"Nested run failed: {ret_run.stderr}\n{ret_run.stdout}")
        finally:
            if os.path.exists(ini_path):
                os.remove(ini_path)


if __name__ == "__main__":
    unittest.main()
