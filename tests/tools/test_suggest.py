#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""cppwrf-check --suggest (python/cppwrf/suggest.py) on the WRF namelists of tests/tools/suggest_namelists: WRF
4.8.0's test/em_real namelists (the CONUS physics suite, the tropical suite, the 4 km, Jan 2000, diags, ndown and
LES ones) and tutorial / forum-style ones (a hurricane tutorial domain, Morrison + Grell-Freitas + MYNN on three
domains with the adaptive time step, Thompson + urban + DFI, RUC + Goddard radiation resumed from a restart, Kessler
with an unported Kain-Fritsch trigger, the Jan 2000 case with an FP32 option value without a real*4 case:
momentum_adv_opt 3).

For every namelist and build (cpu_dp, cuda_dp, cpu_sp, cuda_sp_id):
- the tool's "verified already" agrees with an independent check: the namelist translated (tools/wrf2cppwrf.py), its
  INI read back (tools/verified_combos.py read_ini) and checked with verified_combos.combination_verdict and, for an
  FP32 build, verified_options.option_misses;
- every suggestion's edited namelist (as --write writes it) passes that check and, with CPPWRF_BIN, the model's own
  `cppwrf --check-combination --build B` (exit 0); its selectors keep WRF's rules between domains; every new selector
  value is one the translator ports and a row of the build runs; the suggestions are ranked by cost.
Mutants: an edited namelist with one selector changed to a value the build does not verify fails the check (and the
model's); a suggestion without one of its FP32 option edits fails; the tool with its final check switched off (every
translated run taken as verified) or with the combination rule switched off is caught.

  CPPWRF_BIN=<build>/cppwrf CPPWRF_TEST_DIR=<dir> python3 -m unittest tests/tools/test_suggest.py
Without CPPWRF_BIN the model's check is skipped (the independent Python check still runs)."""
import glob
import json
import os
import re
import subprocess
import sys
import unittest
from unittest import mock

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "python"))
sys.path.insert(0, os.path.join(REPO, "tools"))
from cppwrf import namelist as nlm  # noqa: E402
from cppwrf import suggest as sg  # noqa: E402
import verified_combos as vc  # noqa: E402
import verified_options as vo  # noqa: E402

FIXTURES = sorted(glob.glob(os.path.join(REPO, "tests", "tools", "suggest_namelists", "*.input")))
BUILDS = ("cpu_dp", "cuda_dp", "cpu_sp", "cuda_sp_id")
CHECK = os.path.join(REPO, "tools", "cppwrf-check")
BIN = os.environ.get("CPPWRF_BIN", "")
WORK = os.path.join(os.environ.get("CPPWRF_TEST_DIR", os.path.join(REPO, "build")), "suggest_test")
RESTART_FILE = "/nonexistent/wrfrst_d01_2016-10-06_00:00:00"
# the rules as the tables give them, bound before any mutant patches the modules
_VERDICT = vc.combination_verdict
_MISSES = vo.option_misses
_COMBOS = vc.load_table()
_OPTIONS = vo.load_table()
_IDENT = re.compile(r"[a-z0-9_]+")

_results = {}


def result(path, build):
    if (path, build) not in _results:
        _results[(path, build)] = sg.suggest(path, build)
    return _results[(path, build)]


def text_of(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def translate(text, path):
    """(the translator's errors, the INI text, restart) of a namelist text, as cppwrf-check translates it."""
    nml = nlm.parse(text)
    restart = bool(nlm.get(nml, "time_control", "restart", False))
    tr = nlm.translate(nml, namelist_path=path, resuming=restart)
    errors = list(tr.errors) + (nlm.restart_errors(nml) if restart else [])
    return errors, tr.ini, restart


def independent_reasons(text, path, build, name):
    """Why the namelist text is not verified in the build ([] when it is), without suggest.py: the translation's
    errors, INI keys the model's reader refuses, the combination rule and the FP32 option rule on the INI read back."""
    errors, ini, restart = translate(text, path)
    if errors:
        return errors, None, restart
    os.makedirs(WORK, exist_ok=True)
    ini_path = os.path.join(WORK, name + ".ini")
    with open(ini_path, "w", encoding="utf-8") as f:
        f.write(ini)
    bad = []
    for line in ini.splitlines():
        t = re.split(r"[#;]", line, maxsplit=1)[0].strip()
        if t and not t.startswith("[") and not _IDENT.fullmatch(t.partition("=")[0].strip()):
            bad.append(f"INI key refused by the model's reader: {t}")
    if bad:
        return bad, ini_path, restart
    cfg = vc.configuration(ini_path, [f"run.restart_file={RESTART_FILE}"] if restart else [])
    feats, doms = frozenset(vc.run_features(cfg)), vc.domain_tuples(cfg)
    v = _VERDICT(_COMBOS, build, feats, doms)
    reasons = list(v[0]) if v else []
    if vo.applies(build):
        reasons += [f"{k} = {x} on {ds}" for k, x, ds in _MISSES(_OPTIONS, build, vo.domain_configs(cfg))]
    return reasons, ini_path, restart


def model_check(ini_path, build, restart):
    """(exit status, output) of the model's cppwrf --check-combination --build B on the translated INI."""
    cmd = [BIN, "--check-combination", "--build", build, ini_path]
    if restart:
        cmd += ["--set", f"run.restart_file={RESTART_FILE}"]
    env = dict(os.environ)
    env.setdefault("CPPWRF_WRF_RUNS", "/nonexistent")
    env.setdefault("CPPWRF_WRF_REF", "/nonexistent")
    r = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, env=env)
    return r.returncode, r.stdout + r.stderr


class SuggestCase(unittest.TestCase):
    def assert_verified(self, text, path, build, name):
        """The namelist text is verified in the build: the independent Python check, and the model's with
        CPPWRF_BIN."""
        reasons, ini_path, restart = independent_reasons(text, path, build, name)
        self.assertEqual(reasons, [], f"{name}: not verified in {build}")
        if BIN:
            rc, out = model_check(ini_path, build, restart)
            self.assertEqual(rc, 0, f"{name}: the model refuses it in {build}: {out[-800:]}")
            self.assertNotIn("not verified", out, name)

    def assert_refused(self, text, path, build, name):
        """The namelist text is not verified in the build (a mutant): the Python check, and the model's."""
        reasons, ini_path, restart = independent_reasons(text, path, build, name)
        self.assertNotEqual(reasons, [], f"{name}: the mutant passes the check in {build}")
        with self.assertRaises(AssertionError):
            self.assert_verified(text, path, build, name)
        if BIN and ini_path:
            rc, out = model_check(ini_path, build, restart)
            self.assertNotEqual(rc, 0, f"{name}: the model accepts the mutant in {build}: {out[-400:]}")


class Fixtures(SuggestCase):
    def test_fixtures(self):
        self.assertGreaterEqual(len(FIXTURES), 10)
        for p in FIXTURES:
            nlm.parse(text_of(p))

    def test_suggestions_verified(self):
        """Every suggestion of every namelist and build passes the checks; the tool's verdict on the original is the
        independent one; each namelist gets a suggestion or is verified already."""
        n = 0
        for p in FIXTURES:
            name = os.path.basename(p)[:-6]
            text = text_of(p)
            for b in BUILDS:
                with self.subTest(namelist=name, build=b):
                    res = result(p, b)
                    reasons, _, _ = independent_reasons(text, p, b, f"{name}_{b}_orig")
                    self.assertEqual(res.original.verified, not reasons, f"{name} {b}: {reasons}")
                    if res.original.verified:
                        self.assertEqual(res.suggestions, [])
                        continue
                    self.assertTrue(res.suggestions, f"{name} {b}: no suggestion: {res.message}")
                    costs = [s.cost for s in res.suggestions]
                    self.assertEqual(costs, sorted(costs))
                    for i, s in enumerate(res.suggestions, 1):
                        edited = sg.edited_text(text, nlm.parse(text), s.namelist)
                        self.assertEqual(nlm.parse(edited), s.namelist)
                        self.assert_verified(edited, p, b, f"{name}_{b}_{i}")
                        self.check_selectors(s, b, f"{name} {b} {i}")
                        self.assertTrue(s.evidence)
                        n += 1
        print(f"{n} suggestions verified")
        self.assertGreaterEqual(n, 60)

    def check_selectors(self, s, build, label):
        t = nlm.translator()
        mine = [r for r in _COMBOS if r[0] in vc.LOOKUP[build]]
        runs = {(k, u[k]) for r in mine for u in r[2] for k in range(len(vc.SELECTORS))}
        keys = [k for _, k in vc.SELECTORS]
        for e in s.edits:
            if e.kind == "physics":
                if e.key in t.SUPPORTED_OPTIONS:  # (the others: the translation without an error is the port)
                    self.assertIn(e.new, t.SUPPORTED_OPTIONS[e.key], f"{label}: {e.key} = {e.new} is not ported")
                self.assertTrue(e.new == 0 or (keys.index(e.key), e.new) in runs,
                                f"{label}: no {build} row runs {e.key} = {e.new}")
        doms = s.state.domains
        for d in doms[1:]:
            for k, key in enumerate(keys):
                if key in sg.EQUAL_ON_ALL:
                    self.assertEqual(d[k], doms[0][k], f"{label}: {key} differs between domains")
                if key in sg.EQUAL_OR_ZERO:
                    self.assertIn(d[k], (doms[0][k], 0), f"{label}: {key} on a nest")

    def test_selector_mutants(self):
        """The first suggestion with mp_physics set to a ported value the build does not verify fails the check and
        the model's."""
        t = nlm.translator()
        killed = 0
        for p in FIXTURES:
            name = os.path.basename(p)[:-6]
            for b in BUILDS:
                res = result(p, b)
                if not res.suggestions:
                    continue
                s = res.suggestions[0]
                n = max(1, len(s.state.domains))
                for v in t.SUPPORTED_OPTIONS["mp_physics"]:
                    mut = {g: {k: list(x) for k, x in kv.items()} for g, kv in s.namelist.items()}
                    mut["physics"]["mp_physics"] = [v] * n
                    text = nlm.dumps(mut)
                    reasons, _, _ = independent_reasons(text, p, b, f"{name}_{b}_probe")
                    if reasons and not translate(text, p)[0]:
                        with self.subTest(namelist=name, build=b, mp_physics=v):
                            self.assert_refused(text, p, b, f"{name}_{b}_mut")
                        killed += 1
                        break
        print(f"{killed} selector mutants refused")
        self.assertGreaterEqual(killed, 20)

    def test_option_mutant(self):
        """An FP32 suggestion without one of its option edits (smdiv back to 0.2) fails."""
        p = os.path.join(REPO, "tests", "tools", "suggest_namelists", "forum_jan00_smdiv.input")
        for b in ("cpu_sp", "cuda_sp_id"):
            s = result(p, b).suggestions[0]
            self.assertIn(("dynamics", "smdiv", 0.1), {(e.group, e.key, e.new) for e in s.edits})
            mut = {g: {k: list(x) for k, x in kv.items()} for g, kv in s.namelist.items()}
            mut["dynamics"]["smdiv"] = [0.2, 0.2, 0.2]
            self.assert_refused(nlm.dumps(mut), p, b, f"jan00_smdiv_{b}_mut")
            self.assertEqual(result(p, "cpu_dp").suggestions, [])  # FP64: no option rule, verified already

    def test_tool_mutants(self):
        """The tool with its final check off (any translated run taken as verified), or with the combination rule
        off, gives a result the checks above catch."""
        p = os.path.join(REPO, "tests", "tools", "suggest_namelists", "em_real_conus.input")
        text = text_of(p)
        truth = not independent_reasons(text, p, "cpu_sp", "mut_t0")[0]
        with mock.patch.object(sg.State, "verified", property(lambda self: not self.errors)):
            claimed = sg.suggest(p, "cpu_sp").original.verified  # (read while the mutant is in place)
        with self.assertRaises(AssertionError):
            self.assertEqual(claimed, truth)
        # the combination mutant on CONUS with smooth_option 2 (feedback 1): there the combination rule (cu=6 with
        # nests) is the only reason, while smooth_option 0, unproven in the FP32 builds, would refuse CONUS anyway
        p2 = os.path.join(WORK, "conus_smooth2.input")
        os.makedirs(WORK, exist_ok=True)
        text2 = re.sub(r"(?m)^( smooth_option\s*=\s*)0$", r"\g<1>2", text)
        self.assertNotEqual(text2, text)
        with open(p2, "w", encoding="utf-8") as f:
            f.write(text2)
        reasons2 = independent_reasons(text2, p2, "cpu_sp", "mut_t1")[0]
        self.assertTrue(reasons2)
        self.assertFalse(any(r.startswith("smooth_option") for r in reasons2), reasons2)
        tb = sg.Tables()
        with mock.patch.object(tb.vc, "combination_verdict", lambda *a, **k: None):
            claimed = sg.suggest(p2, "cpu_sp").original.verified
        with self.assertRaises(AssertionError):
            self.assertEqual(claimed, not reasons2)
        self.assertFalse(sg.suggest(p2, "cpu_sp").original.verified)
        self.assertEqual(sg.suggest(p, "cpu_sp").original.verified, truth)
        # a suggestion that changes a selector the build does not verify with nests (cu_physics 6 kept)
        res = result(p, "cpu_sp")
        s = res.suggestions[0]
        mut = {g: {k: list(x) for k, x in kv.items()} for g, kv in s.namelist.items()}
        mut["physics"]["cu_physics"] = [6, 6]
        self.assert_refused(nlm.dumps(mut), p, "cpu_sp", "conus_cu6_mut")


class ModelRefusals(SuggestCase):
    """PRETAG182 1.6: a suggestion (and "already verified") is a run the model accepts without &cppwrf
    allow_unverified: the restart timers that the switch turns into warnings, a decomposed run's refusals that the
    verified combinations do not name (lightning, grid_sfdda, fine_input_stream = 2, ...), the FP32 pairs (lightning
    resumed: tools/verified_options.py PAIRED, also in the model's --check-combination); the fast CUDA FP32 build's
    output says what its rows are. Mutants: the tool without each of these checks declares the runs verified."""
    P = os.path.join(REPO, "tests", "tools", "suggest_namelists", "em_real_jan00.input")
    LTN = {("physics", "lightning_option"): [1], ("physics", "do_radar_ref"): [1], ("physics", "mp_physics"): [6]}

    def nml(self, mod):
        n = nlm.parse(text_of(self.P))
        for (g, k), v in mod.items():
            n.setdefault(g, {})[k] = v
        return n

    def strict_ok(self, n, build, decomposed=False, name="x"):
        """The namelist without &cppwrf allow_unverified passes the independent check (and the model's with
        CPPWRF_BIN), and has no decomposed refusal when decomposed."""
        n = {g: dict(kv) for g, kv in n.items() if g != "cppwrf"}
        if decomposed:
            self.assertEqual(nlm.decomposed_errors(n), [], name)
        self.assert_verified(nlm.dumps(n), self.P, build, name)

    def test_allow_unverified_ignored(self):
        mod = {("time_control", "restart"): [True], ("time_control", "override_restart_timers"): [True],
               ("cppwrf", "allow_unverified"): [True]}
        res = sg.suggest(self.P, "cpu_dp", nml=self.nml(mod))
        self.assertFalse(res.original.verified)
        self.assertTrue(res.suggestions)
        for i, s in enumerate(res.suggestions):  # (without the switch: the timers off, or no resumed run)
            self.assertFalse(nlm.get(s.namelist, "time_control", "override_restart_timers", False) is True and
                             nlm.get(s.namelist, "time_control", "restart", False) is True)
            self.strict_ok(s.namelist, "cpu_dp", name=f"timers_{i}")
        with mock.patch.object(sg, "_strict", lambda n: n):  # mutant: the switch taken into account
            self.assertTrue(sg.suggest(self.P, "cpu_dp", nml=self.nml(mod)).original.verified)

    def test_decomposed_refusals(self):
        for b in ("cpu_dp", "cpu_sp"):
            res = sg.suggest(self.P, b, decomposed=True, nml=self.nml(self.LTN))
            self.assertFalse(res.original.verified, b)
            self.assertIn("lightning_option in a decomposed run", " ".join(sg.why_not(res.original)))
            self.assertTrue(res.suggestions, b)
            for i, s in enumerate(res.suggestions):
                self.strict_ok(s.namelist, b, decomposed=True, name=f"ltn_dec_{b}_{i}")
            # in one patch the same namelist is verified
            self.assertTrue(sg.suggest(self.P, b, nml=self.nml(self.LTN)).original.verified, b)
        with mock.patch.object(nlm, "decomposed_errors", lambda n: []):  # mutant
            self.assertTrue(sg.suggest(self.P, "cpu_dp", decomposed=True, nml=self.nml(self.LTN)).original.verified)
        # every mirrored refusal is still in the model's sources
        for src, frag, _, _ in nlm.DECOMPOSED_REFUSALS:
            self.assertIn(frag, text_of(os.path.join(REPO, src)), src)
        for mod in ({("fdda", "grid_sfdda"): [1]}, {("dynamics", "km_opt"): [5]}, {("stoch", "sppt"): [1]}):
            self.assertNotEqual(nlm.decomposed_errors(self.nml(mod)), [], mod)

    def test_fp32_pairs(self):
        mod = {**self.LTN, ("time_control", "restart"): [True]}
        res = sg.suggest(self.P, "cpu_sp", nml=self.nml(mod))
        self.assertFalse(res.original.verified)
        self.assertIn("feature.restart = 1,phys.lightning_option=1", " ".join(sg.why_not(res.original)))
        # the model's own rule refuses the original (the independent check and --check-combination)
        self.assert_refused(nlm.dumps(self.nml(mod)), self.P, "cpu_sp", "ltn_rst")
        self.assertTrue(res.suggestions)
        for i, s in enumerate(res.suggestions):
            self.strict_ok(s.namelist, "cpu_sp", name=f"ltn_rst_{i}")
        self.assertTrue(sg.suggest(self.P, "cpu_dp", nml=self.nml(mod)).original.verified)  # FP64: no pairs

    def test_cuda_fast_wording(self):
        res = sg.suggest(self.P, "cuda_fast", nml=self.nml({("dynamics", "smdiv"): [0.2]}))
        out = sg.format_result(res, self.P)
        self.assertTrue(res.suggestions)
        self.assertIn("relative L2", out)
        self.assertNotIn("the suite cases above verify the edited run against WRF", out)
        self.assertIn("a cuda_fast case or a cuda_sp_id one", " ".join(res.suggestions[0].evidence))
        out = sg.format_result(sg.suggest(self.P, "cpu_sp", nml=self.nml({("dynamics", "smdiv"): [0.2]})), self.P)
        self.assertIn("the suite cases above verify the edited run against WRF", out)


class Behaviour(SuggestCase):
    def test_unported_values_replaced(self):
        """RRTM / Goddard radiation 5 (not ported) and kfeta_trigger 2 are replaced by values CPPWRF ports."""
        d = os.path.join(REPO, "tests", "tools", "suggest_namelists")
        s = result(os.path.join(d, "forum_wsm6_bmj_ruc_restart.input"), "cpu_dp").suggestions[0]
        new = {(e.key, e.new) for e in s.edits}
        self.assertIn(("ra_lw_physics", 4), new)
        self.assertIn(("ra_sw_physics", 4), new)
        self.assertEqual(s.state.features, frozenset({"restart"}))
        s = result(os.path.join(d, "forum_kessler_kf_shinhong.input"), "cpu_dp").suggestions[0]
        self.assertIn(("kfeta_trigger", 1), {(e.key, e.new) for e in s.edits})
        # per-domain auxhist23_interval (WRF's namelist.input.diags): the translation writes [d02] auxhist23_interval,
        # a key the model reads, so no suggestion changes the intervals
        p = os.path.join(d, "em_real_diags.input")
        tr = nlm.translate(nlm.parse(text_of(p)), namelist_path=p, output_format="wrfout")
        self.assertEqual(sg.ini_errors(tr.ini), [])
        s = result(p, "cpu_dp").suggestions[0]
        self.assertNotIn("auxhist23_interval", {e.key for e in s.edits})
        # a key the model's configuration reader refuses (a dotted key in a domain section) is still reported
        self.assertEqual(len(sg.ini_errors("[d02]\noutput.auxhist23_interval = 15\n")), 1)
        self.assertEqual(sg.ini_errors("[d02]\nauxhist23_interval = 15\n"), [])

    def test_cli(self):
        p = os.path.join(REPO, "tests", "tools", "suggest_namelists", "em_real_conus.input")
        os.makedirs(WORK, exist_ok=True)
        out = os.path.join(WORK, "conus_cpu_sp.input")
        r = subprocess.run([CHECK, p, "--suggest", "--build", "cpu_sp", "--write", out, "--pick", "2"],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("Now: not verified in cpu_sp: cu=6 has not run with feature nest", r.stdout)
        self.assertIn("verified by: ", r.stdout)
        self.assertIn("Note: an edited namelist is a different configuration", r.stdout)
        self.assertIn(f"wrote {out} (suggestion 2)", r.stdout)
        written = text_of(out)
        self.assertIn("(cppwrf-check --suggest)", written)
        self.assertEqual(nlm.parse(written), result(p, "cpu_sp").suggestions[1].namelist)
        self.assert_verified(written, p, "cpu_sp", "conus_written")
        # the original's untouched lines are kept: four lines change (cu, pbl and sfclay for cu=6 with nests, and
        # smooth_option 0 -> 2, since smooth_option 0 with feedback 1 is unproven in the FP32 builds)
        orig = text_of(p).splitlines()
        self.assertEqual(sum(1 for ln in written.splitlines() if ln in orig), len(orig) - 4)
        edits = {(e.group, e.key, e.new) for e in result(p, "cpu_sp").suggestions[1].edits}
        self.assertIn(("domains", "smooth_option", 2), edits)
        r = subprocess.run([CHECK, p, "--suggest", "--build", "cpu_sp", "--json"], capture_output=True, text=True)
        js = json.loads(r.stdout)
        self.assertEqual(js["build"], "cpu_sp")
        self.assertFalse(js["verified"])
        self.assertEqual(len(js["suggestions"]), 3)
        r = subprocess.run([CHECK, p, "--suggest", "--build", "cpu_dp"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0)
        self.assertIn("already verified in cpu_dp: nothing to change", r.stdout)
        r = subprocess.run([CHECK, p, "--suggest", "--build", "cpu_sp", "--write", out, "--pick", "99"],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 2)
        r = subprocess.run([CHECK, p, "--write", out], capture_output=True, text=True)
        self.assertEqual(r.returncode, 2)


if __name__ == "__main__":
    unittest.main()
