# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline reference-factory checks. No workflow, release or model access."""
import contextlib
import gzip
import io
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.reffactory import HERE, plan, wrf
from tools.reffactory import __main__ as cli
from tools.reffactory import publish

EXAMPLES = ["--yaml", str(HERE / "examples.yaml")]
MYJ = ["--base", "P4", "--set", "physics.bl_pbl_physics=2", "--set", "physics.sf_sfclay_physics=2"]


class Factory(unittest.TestCase):
    def setUp(self):
        self.work = self.enterContext(tempfile.TemporaryDirectory(dir=ROOT))
        self.out = io.StringIO()
        self.enterContext(contextlib.redirect_stdout(self.out))
        self.enterContext(contextlib.redirect_stderr(self.out))
        self.run = self.enterContext(patch("subprocess.run"))
        self.publish = self.enterContext(patch.object(cli, "publish"))

    def test_preview(self):
        target = Path(self.work) / "out"
        cli.main(EXAMPLES + ["--preview", str(target)])
        self.run.assert_not_called()
        self.publish.assert_not_called()
        files = sorted((target / "tests/verify/cases").glob("*.py"))
        self.assertEqual(len(files), 3)
        groups = [runpy.run_path(str(f)) for f in files]
        rows = [row for g in groups for row in g["CASES"]]
        self.assertEqual([c[1] for c in rows], ["cpu_dp", "cuda_dp", "cpu_sp", "cpu_sp", "cpu_dp", "cuda_dp"])
        self.assertEqual(rows[0][3:], rows[1][3:])
        self.assertIn("phys.bl_pbl_physics=2", rows[0][3])
        self.assertIn("phys.sf_sfclay_physics=2", rows[2][3])
        self.assertIn("/run_RFMYJ_r4/", rows[2][4])
        self.assertIn("/run_RFWENO_r8d8/", rows[-1][4])
        for group in groups:
            self.assertEqual(set(group["DATA"]), {c[0] for c in group["CASES"]})
        nml = wrf.parse_namelist((target / "RFMYJ.input").read_text())
        self.assertEqual(nml["physics"]["bl_pbl_physics"], [2])
        self.assertEqual(nml["time_control"]["run_seconds"], [3600])
        self.assertNotIn("history_interval", nml["time_control"])
        for s in ("--ref refs-github", "data-v3", "--no-wait", "real_rfmyj_fp32_cuda_id_1h"):
            self.assertIn(s, self.out.getvalue())

    def test_alias(self):
        cli.main(["--spec", EXAMPLES[1]])
        self.assertIn("# DRY RUN", self.out.getvalue())
        self.run.assert_not_called()

    def test_adaptive_tiles(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"domains.use_adaptive_time_step": True,
                      "domains.starting_time_step": 119, "domains.starting_time_step_den": 2,
                      "run.tiles": "2x2", "time_control.restart_interval": 30}))
        for item in ("run.tiles=2x2", "time.adaptive=true", "time.starting_time_step_den=2",
                     "time.history_interval_s=600", "suite.restart_at=1800", "output.out_interval=1000000000"):
            self.assertIn(item, p.source)
        self.assertIn("run.segment=1800", p.refs[0])
        self.assertNotIn("run.tiles", p.refs[0])
        self.assertNotIn("tiles", p.namelist)

    def test_stoch(self):
        settings = {"stoch.sppt": 1, "stoch.iseed_sppt": 71}
        p = plan(dict(base="P4", builds="cpu_sp", set=settings))
        for key, value in settings.items():
            self.assertIn(f"{key}={value}", p.refs[0])
            self.assertIn(f"{key}={value}", p.source)
        with self.assertRaises(ValueError):
            plan(dict(base="P4", builds="cpu_dp", set=settings))

    def test_obs(self):
        obs = "tests/data/obs/OBS_DOMAIN101_P4"
        settings = {"fdda.obs_nudge_opt": 1, "fdda.obs_nudge_wind": 1, "fdda.obs_coef_wind": 0.0006,
                    "fdda.obs_nudgezrampmin": 100, "fdda.obs_rinxy": 240, "fdda.obs_twindo": 0.6666667,
                    "fdda.fdda_end": 360, "fdda.max_obs": 1000}
        p = plan(dict(base="P4", observations=obs, set=settings))
        self.assertIn("OBS_DOMAIN101", p.inputs)
        self.assertIn("fdda.obs_nudgezrampmin=100", p.source)
        for ref in p.refs:
            self.assertIn(f"run.copy={obs}:OBS_DOMAIN101", ref)
        for bad in (None, "../file"):
            with self.assertRaises(ValueError):
                plan(dict(base="P4", observations=bad, set=settings))

    def test_diagnostics(self):
        p = plan(dict(base="P4", set={"physics.mp_physics": 8, "time_control.history_interval": 10,
                                     "time_control.nwp_diagnostics": 1}, compare=["QNRAIN"]))
        for var in ("REFL_10CM", "UP_HELI_MAX", "REFD_MAX", "QNRAIN"):
            self.assertIn(repr(var) + ": 0.0", p.source)
        self.assertIn("time_control.history_interval_s=0", p.refs[0])
        self.assertIn("phys.nwp_history_interval=10", p.source)
        p = plan(dict(base="P4", set={"domains.max_ts_locs": 8,
                                     "output.tslist": "tests/data/tslist/tslist_p4_latlon"}))
        self.assertIn("output.tslist={WR}/run_", p.source)
        self.assertIn("run.copy=tests/data/tslist/tslist_p4_latlon:tslist", p.refs[0])

    def test_ideal_inputs(self):
        for base, dt in [("em_quarter_ss", 12), ("em_squall2d_x", 3)]:
            settings = {"run.tiles": "2x1"} if dt == 3 else {
                "bdy_control.periodic_x": False, "bdy_control.open_xs": True, "bdy_control.open_xe": True}
            p = plan(dict(base=base, builds="cpu_sp", set=settings))
            self.assertIn("input_sounding", p.inputs)
            self.assertNotIn("wrfbdy_d01", p.inputs)
            self.assertIn("case.sounding_file=", p.source)
            self.assertIn(f"output.out_interval={600 // dt}", p.source)
            self.assertIn("run.tiles=2x1" if dt == 3 else "domain.bc_x=open", p.source)
            self.assertIn("0001-01-01", p.outputs[0])
            self.assertIn("_prep.sh", " ".join(cli.dispatch([p], "rf-test")))

    def test_guard_scope(self):
        for guard, settings in (
                ("U87", {"dynamics.zadvect_implicit": 1, "dynamics.moist_adv_opt": 3}),
                ("U89", {"physics.bl_pbl_physics": 5, "physics.fractional_seaice": 1}),
                ("U90", {"physics.bl_pbl_physics": 5, "physics.sf_sfclay_physics": 5, "physics.mp_physics": 2})):
            with self.assertRaises(ValueError):
                plan(dict(base="P4", set=settings))
            p = plan(dict(base="P4", set=settings, preview_guard=guard))
            self.assertIn(guard, p.restrictions[0])
            with self.assertRaises(ValueError):
                plan(dict(base="P4", set={**settings, "physics.mp_physics": 999}, preview_guard=guard))

    def test_nest(self):
        p = plan(dict(base="N3", builds="cpu_sp", set={"domains.max_dom": 2, "physics.cu_physics": "6,0",
                                                      "physics.mp_physics": 8, "run.tiles": "2x2"}))
        self.assertIn("physics.mp_physics=8,8", p.refs[0])
        self.assertIn("physics.cu_physics=6,0", p.refs[0])
        self.assertIn("history_interval_s=600,600", p.refs[0])
        self.assertIn("d02.phys_cu_physics=0", p.source)
        path = Path(self.work) / "nest.py"
        path.write_text(p.source)
        row = runpy.run_path(str(path))["CASES"][0]
        self.assertEqual(set(row[4]), {"d01", "d02"})
        self.assertEqual(row[6]["d02.W"], 0.0)
        self.assertTrue(p.restrictions)

    def test_dfi(self):
        settings = {"dfi_control.dfi_opt": 3, "dfi_control.dfi_nfilter": 0}
        for end, values in (("bckstop", [2026, 10, 11, 23, 40, 0]), ("fwdstop", [2026, 10, 12, 0, 10, 0])):
            for key, value in zip("year month day hour minute second".split(), values):
                settings[f"dfi_control.dfi_{end}_{key}"] = value
        p = plan(dict(base="P4", builds="cpu_dp", set=settings))
        self.assertIn("dfi.nfilter=0", p.source)
        self.assertIn("dfi.bckstop=2026-10-11_23:40:00", p.source)
        self.assertIn("dfi.fwdstop=2026-10-12_00:10:00", p.source)
        self.assertIn("'HFX': 0.0", p.source)

    def test_lightning_resume(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"physics.mp_physics": 8,
                      "physics.do_radar_ref": 1, "physics.lightning_option": 2, "time_control.restart_interval": 30}))
        self.assertIn("suite.restart_at=1800", p.source)
        self.assertIn("run.segment=1800", p.refs[0])
        self.assertIn("'IC_FLASHCOUNT': 0.0", p.source)
        self.assertIn("'CG_FLASHCOUNT': 0.0", p.source)

    def test_guard_batch(self):
        path = Path(self.work) / "guard.yaml"
        path.write_text("- base: P4\n  preview_guard: U87\n"
                        "  set: {dynamics.zadvect_implicit: 1, dynamics.moist_adv_opt: 3}\n")
        cli.main(["--spec", str(path)])
        self.assertIn("PREVIEW ONLY", self.out.getvalue())
        self.assertNotIn("gh workflow", self.out.getvalue())
        with self.assertRaises(SystemExit):
            cli.main(["--spec", str(path), "--finish", "rf-test"])
        self.run.assert_not_called()
        self.publish.assert_not_called()

    def test_limits(self):
        for settings in ({"run.tiles": "2x2;bad"}, {"output.tslist": "../tslist"},
                         {"time_control.restart_interval": 0}, {"domains.max_dom": 2},
                         {"physics.mp_physics": "6,8"}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                plan(dict(base="P4", set=settings))
        with self.assertRaisesRegex(ValueError, "sibling"):
            plan(dict(base="N3", set={"domains.max_dom": 3, "domains.parent_id": "1,1,1"}))
        with self.assertRaisesRegex(ValueError, "cannot resume"):
            plan(dict(base="N3", set={"domains.max_dom": 2, "domains.vortex_interval": "15,10",
                                     "time_control.restart_interval": 30}))

    def test_special_inputs(self):
        p = plan(dict(base="BP4", set={"run.tiles": "2x2"}))
        self.assertIn("wrf_runs/run_BP4_r4", p.refs[1])
        self.assertIn("configs/real_bp4_r8.ini", p.source)
        p = plan(dict(base="G2", set={"dynamics.gwd_dx_factor": 1.5}))
        self.assertIn("wrf_runs/run_G2_r8", p.refs[0])
        self.assertIn("dyn.gwd_dx_factor=1.5", p.source)

    def test_dispatch_only(self):
        cli.main(MYJ + ["--go"])
        self.run.assert_called_once()
        cmd = self.run.call_args.args[0]
        self.assertEqual(cmd[:4], ["gh", "workflow", "run", "wrfref.yml"])
        self.assertIn("portable=true", cmd)
        self.assertIn("flavors=r8 r4", cmd)
        refs = next(x for x in cmd if x.startswith("refs="))
        self.assertIn("wrf_runs/run_P4_cpu_sp r4", refs)
        self.assertIn("wrf_runs/run_P4_r8 r8", refs)
        self.publish.assert_not_called()

    def test_finish_requires_go(self):
        args = MYJ + ["--finish", "rf-test"]
        cli.main(args)
        self.publish.assert_not_called()
        cli.main(args + ["--go"])
        self.publish.assert_called_once()
        self.run.assert_not_called()

    def test_reject(self):
        for extra in (["--set", "physics.not_an_option=5"], ["--set", "run.wrf=foo"],
                      ["--set", "physics.radt=1;bad"], ["--builds", "bad"], ["--name", "../bad"],
                      ["--name", "P4"], ["--set", "physics.bl_pbl_physics=1"], ["--g"]):
            with self.subTest(extra=extra), self.assertRaises(SystemExit):
                cli.main(MYJ + extra + ["--go"])
        self.run.assert_not_called()

    def test_batch_validated_before_dispatch(self):
        path = Path(self.work) / "bad.yaml"
        path.write_text("- {base: P4, set: {physics.radt: 7}}\n" * 2)
        with self.assertRaises(SystemExit):
            cli.main(["--yaml", str(path), "--go"])
        self.run.assert_not_called()

    def test_other_base_and_flavor(self):
        p = plan({"base": "P8", "set": {"physics.cudt": 5}, "builds": ["cpu_dp"]})
        self.assertIn("wrf_runs/run_P8_r8 r8d8", p.refs[0])
        self.assertIn("phys.cudt=5", p.source)
        with self.assertRaises(ValueError):
            plan({"base": "P8", "set": {"physics.cudt": 5}, "builds": ["cpu_sp"]})

    def test_staged_listing_and_rollback(self):
        p = plan({"name": "RFTEST", "base": "P4", "set": {"physics.radt": 7}})
        root = Path(self.work)
        verify = root / "tests/verify"
        for folder in (verify / "cases", verify / "refs", root / "data", root / "docs"):
            folder.mkdir(parents=True)
        for f in ("tests/verify/vm_data.txt", "data/claims.tsv", "data/verified_options.txt",
                  "data/verified_combos.txt", "docs/STATUS.md", "docs/USER_GUIDE.md"):
            (root / f).write_text("original\n")
        members = {}
        for output in p.outputs:
            for path in (Path(output), Path(output).with_name("namelist.input")):
                members["wrf_runs/" + str(path)] = ("0", "")
        port = Mock()
        port.pack.return_value = (["abc  rftest_data.tar.part000\n"], "rftest_data.tar 1 abc 1\n", members)
        with patch.object(publish, "ROOT", root), patch.object(publish, "VERIFY", verify), \
                patch.object(publish, "stage", return_value=(root, port)), \
                patch.object(publish, "register", side_effect=ValueError("changed")) as register:
            with self.assertRaisesRegex(ValueError, "changed"):
                publish.publish([p], "rf-test", root)
            register.assert_called_once()
        self.assertEqual((verify / "vm_data.txt").read_text(), "original\n")
        self.assertEqual((root / "data/claims.tsv").read_text(), "original\n")
        self.assertFalse(any((root / f).exists() for f in p.files()))

    def test_registration(self):
        work = Path(self.work)
        (work / "new.tar.part000").write_bytes(b"x")
        live = ["old.tar\t0\tfile\t\n", "old.tar 1 abc 1\n", "abc  old.tar.part000\n"]
        new = ["new.tar\t0\tfile\t\n", "new.tar 1 xyz 1\n", "xyz  new.tar.part000\n"]
        merged = [a + b for a, b in zip(live, new)]
        with patch.object(publish, "metadata", side_effect=[live, live, merged]):
            publish.register(work, {"new.tar": new}, work)
        self.assertEqual(gzip.decompress((work / "INDEX.tsv.gz").read_bytes()).decode(), merged[0])
        self.assertEqual((work / "SHA256SUMS").read_text(), merged[2])
        self.assertEqual(self.run.call_count, 4)
        self.assertNotIn("--clobber", self.run.call_args_list[0].args[0])
        self.run.reset_mock()
        with patch.object(publish, "metadata", return_value=merged), self.assertRaises(ValueError):
            publish.register(work, {"new.tar": new}, work)
        self.run.assert_not_called()
        with patch.object(publish, "metadata", side_effect=[live, merged]), self.assertRaises(ValueError):
            publish.register(work, {"new.tar": new}, work)
        self.run.assert_called_once()


if __name__ == "__main__":
    unittest.main()
