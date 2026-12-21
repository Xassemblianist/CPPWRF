# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline reference-factory checks. No workflow, release or model access."""
import contextlib
import errno
import gzip
import hashlib
import os
import io
import runpy
import sys
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.reffactory import HERE, plan, wrf
from tools.reffactory import __main__ as cli
from tools.reffactory import publish

P4_TABLES = ("LANDUSE.TBL", "GENPARM.TBL", "VEGPARM.TBL", "SOILPARM.TBL", "RRTMG_SW_DATA",
             "RRTMG_LW_DATA", "CAMtr_volume_mixing_ratio", "ozone.formatted", "ozone_lat.formatted",
             "ozone_plev.formatted")
OUTFIELDS = b"""+:h:0:RUBLTEN,RVBLTEN,RTHBLTEN,RQVBLTEN,RQCBLTEN,RQIBLTEN
+:h:0:RTHCUTEN,RQVCUTEN,RQCCUTEN,RQRCUTEN,RQICUTEN,RQSCUTEN
+:h:0:RTHRATEN,RTHRATLW,RTHRATSW
+:h:0:HFX,QFX,LH,UST,ZNT,PBLH,TSK,TSLB,SMOIS,SH2O
+:h:0:GRDFLX,CHS,CHS2,CQS2,FLHC,FLQC,QSFC
+:h:0:GLW,SWDOWN,GSW
+:h:0:RAINC,RAINCV,RAINNC,NCA,W0AVG
"""
P6_FIELDS = OUTFIELDS + b'+:h:0:QCLOUD,QRAIN,QICE,QSNOW,QGRAUP,RAINNCV,SNOWNC,GRAUPELNC,SR,EXCH_H,FM,FH,BR,WSPD,KPBL\n'
EXAMPLES = ["--yaml", str(HERE / "examples.yaml")]
MYJ = ["--base", "P4", "--set", "physics.bl_pbl_physics=2", "--set", "physics.sf_sfclay_physics=2"]


class Factory(unittest.TestCase):
    def setUp(self):
        self.work = self.enterContext(tempfile.TemporaryDirectory(dir=ROOT))
        self.out = io.StringIO()
        self.enterContext(contextlib.redirect_stdout(self.out))
        self.enterContext(contextlib.redirect_stderr(self.out))
        self.run = self.enterContext(patch("subprocess.run"))
        self.enterContext(patch("subprocess.check_output", side_effect=AssertionError("unexpected subprocess")))
        self.trusted = publish.ANCILLARY.copy()
        self.enterContext(patch.dict(publish.ANCILLARY, {n: {hashlib.sha256(b"x").hexdigest()} for n in (*P4_TABLES, "RRTMG_LW_DATA_DBL", "RRTMG_SW_DATA_DBL")}))
        self.publish = self.enterContext(patch.object(cli, "publish"))

    def test_ccn_table(self):
        physics = wrf.parse_namelist((HERE / "bases/P4.input").read_text())["physics"]
        name = "CCN_ACTIVATE.BIN"
        self.assertIn(name, publish.required_tables(dict(physics, mp_physics=[28])))
        self.assertNotIn(name, publish.required_tables(dict(physics, mp_physics=[8])))
        self.assertEqual(publish.ANCILLARY[name],
                         {"f2b8d3916560f9046f89f8ac5f32c5292a1800498fd75301e422f147c82a3dbd"})

    def test_adnwp(self):
        for override in ({}, {"domains.max_time_step": -1}):
            with self.subTest(override=override), self.assertRaisesRegex(
                    ValueError, "blocked: max_time_step=-1 not resolved in NWP diagnostics, see AUD backlog"):
                plan(dict(base="P4", builds="cpu_dp", set={"time_control.nwp_diagnostics": 1,
                          "time_control.history_interval": 10, "domains.use_adaptive_time_step": True, **override}))

    def test_fp32_nwp(self):
        with self.assertRaisesRegex(ValueError, "FP32"):
            plan(dict(base="P4", set={"physics.mp_physics": 8, "time_control.history_interval": 10,
                                      "time_control.nwp_diagnostics": 1}))

    def test_tiled_obs(self):
        with self.assertRaisesRegex(ValueError, "tiles"):
            plan(dict(base="P4", observations="tests/data/obs/OBS_DOMAIN101_P4",
                      set={"run.tiles": "2x2", "fdda.obs_nudge_opt": 1, "fdda.obs_nudge_wind": 1,
                           "fdda.obs_coef_wind": 0.0006, "fdda.obs_rinxy": 240, "fdda.obs_twindo": 0.67,
                           "fdda.fdda_end": 360, "fdda.max_obs": 1000}))

    def test_undefined_closure(self):
        with self.assertRaisesRegex(ValueError, "clos_choice"):
            plan(dict(base="P8", builds="cpu_dp", set={"physics.cu_physics": 5, "physics.clos_choice": 16}))

    def test_required_comparisons(self):
        p = plan(dict(base="P4", set={"physics.radt": 7}, compare=["T2", "RAINC"]))
        self.assertEqual(p.source.count("'suite.require_vars=T2,RAINC'"), 3)

    def test_restart_comparison(self):
        with self.assertRaisesRegex(ValueError, "compare"):
            plan(dict(base="P4", set={"time_control.restart_interval": 30}, compare=["RAINC"]))

    def test_external_free_text(self):
        folder = Path(self.work) / "run_G2_cpu_sp"
        folder.mkdir()
        with patch.dict(os.environ, CPPWRF_WRF_RUNS=self.work):
            for tail in ("private text\n", "&physics\n private = 1,\n/\n"):
                (folder / "namelist.input").write_text((HERE / "bases/run_G2_r8.input").read_text() + tail)
                with self.subTest(tail=tail), self.assertRaisesRegex(ValueError, "unreviewed snapshot"):
                    plan(dict(base="G2", builds="cpu_sp", set={"dynamics.gwd_dx_factor": 1.5}))

    def test_short_p8(self):
        p = plan(dict(base="P8", builds="cpu_dp", set={"physics.clos_choice": 2,
                                                       "time_control.run_seconds": 600}))
        self.assertIn("run.run_time=600", p.source)
        self.assertIn(", 600, {", p.source)
        self.assertIn("time_control.run_seconds=600", p.refs[0])
        self.assertTrue(p.cpu[0].endswith("_10m"))
        self.assertEqual(wrf.parse_namelist(p.namelist)["time_control"]["run_seconds"], [600])

    def model(self, minutes, restart=False, winds=True, *, kind="history", spec=None,
              missing=None, width=None, origin="2026-10-12_00:00:00", interval=360,
              xtime=None, cu=None, gwd=False, precision="f4", title=" OUTPUT FROM WRF V4.8.0 MODEL",
              masked=None, c1f=1, mixed=None, theta=1):
        import netCDF4
        import numpy as np

        parsed = wrf.parse_namelist(spec or (HERE / "bases/P4.input").read_text())
        domain = parsed["domains"]
        path = Path(self.work) / "fixture.nc"
        with netCDF4.Dataset(path, "w") as nc:
            nc.createDimension("Time", None)
            nc.createDimension("DateStrLen", 19)
            nc.START_DATE = nc.SIMULATION_START_DATE = origin
            nc.DX, nc.DY = domain["dx"][0], domain["dy"][0]
            z, y, x = "bottom_top", "south_north", "west_east"
            zs, ys, xs = (d + "_stag" for d in (z, y, x))
            for dim, size in ((z, domain["e_vert"][0]), (y, domain["e_sn"][0]), (x, width or domain["e_we"][0])):
                nc.setncattr(dim.upper().replace("_", "-") + "_GRID_DIMENSION", size)
                nc.createDimension(dim, size - 1)
                nc.createDimension(dim + "_stag", size)

            def clock(name, offsets):
                if name != missing:
                    var = nc.createVariable(name, "S1", ("Time", "DateStrLen"))
                    for i, minute in enumerate(offsets):
                        stamp = f"{origin[:10]}_{minute // 60:02d}:{minute % 60:02d}:00"
                        var[i] = np.frombuffer(stamp.encode(), dtype="S1")

            def fields(names, *dims, dtype=precision):
                for name in names.split():
                    if name != missing:
                        var = nc.createVariable(name, "f4" if name == mixed else dtype,
                                                ("Time", *dims), zlib=True, complevel=1)
                        var[:] = 1
                        if name == masked:
                            var[(-1,) + (0,) * len(dims)] = np.ma.masked

            clock("Times", minutes)
            if kind == "boundary":
                nc.createDimension("bdy_width", 5)
                clock("md___thisbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", minutes)
                clock("md___nextbdytimee_x_t_d_o_m_a_i_n_m_e_t_a_data_", [m + interval for m in minutes])
                for axis, along, stagger, wind in (("X", y, ys, "V"), ("Y", x, xs, "U")):
                    for prefix in ("B", "BT"):
                        for side in ("S", "E"):
                            for v in ("U", "V", "W", "PH", "T", "MU", "QVAPOR"):
                                levels = [] if v == "MU" else [zs if v in ("W", "PH") else z]
                                fields(f"{v}_{prefix}{axis}{side}", "bdy_width", *levels,
                                       stagger if v == wind else along)
            elif winds:
                for suffix in ("_1", "_2") if restart else ("",):
                    fields("U" + suffix, z, y, xs)
                    fields("V" + suffix, z, ys, x)
                    fields("W" + suffix, zs, y, x)
                if kind == "input":
                    nc.GWD_OPT = int(gwd)
                    nc.SF_SURFACE_PHYSICS = parsed["physics"]["sf_surface_physics"][0]
                    nc.USE_THETA_M = theta
                    nc.NUM_LAND_CAT = 21
                    nc.MAP_PROJ = 1
                    fields("T00 P00 TLP TISO TLP_STRAT P_STRAT P_TOP CF1 CF2 CF3 CFN CFN1")
                    for name, value in (("T00", 290), ("P00", 100000), ("TISO", 200), ("P_TOP", 5000)):
                        if name != missing:
                            nc[name][:] = value
                    fields("ZNW C1F C2F C3F C4F", zs)
                    if c1f != 1:
                        nc["C1F"][0, 0] = c1f
                    fields("ZNU DN DNW RDN RDNW FNM FNP C1H C2H C3H C4H", z)
                    fields("MUB MU HGT XLAT XLONG F E SINALPHA COSALPHA MAPFAC_MX MAPFAC_MY "
                           "LU_INDEX SEAICE SNOW SNOWC SNOALB TSK TMN VEGFRA SHDMAX SHDMIN LAI ALBBCK SST", y, x)
                    fields("ISLTYP", y, x, dtype="i4")
                    fields("MAPFAC_UX MAPFAC_UY", y, xs)
                    fields("MAPFAC_VX MAPFAC_VY MF_VX_INV", ys, x)
                    fields("T THM P PB ALB QVAPOR T_INIT", z, y, x)
                    fields("PH PHB", zs, y, x)
                    nc.createDimension("soil_layers_stag", 4)
                    fields("DZS ZS", "soil_layers_stag")
                    fields("TSLB SMOIS SH2O", "soil_layers_stag", y, x)
                    if gwd:
                        fields("CON OA1 OA2 OA3 OA4 OL1 OL2 OL3 OL4 VAR ELVMAX", y, x)
                        if missing != "VAR":
                            nc["VAR"][:] = 20
                        if missing != "ELVMAX":
                            nc["ELVMAX"][:] = 61
                elif restart:
                    fields("THM_1 THM_2 QVAPOR", z, y, x)
                    fields("PH_1 PH_2", zs, y, x)
                    fields("MU_1 MU_2", y, x)
                else:
                    if parsed["dynamics"].get("gwd_opt") == [1]:
                        fields("DUSFCG DVSFCG", y, x)
                    nc.DT = float(domain["time_step"][0])
                    if title is not None:
                        nc.TITLE = title
                    fields("T THM P PB QVAPOR", z, y, x)
                    fields("PH PHB", zs, y, x)
                    fields("MU MUB", y, x)
                    for group in ("physics", "dynamics"):
                        for key, value in parsed[group].items():
                            if key.upper() != missing and (key.endswith("_physics") or key in (
                                    "radt", "bldt", "cudt", "diff_opt", "km_opt", "gwd_opt", "tke_adv_opt")):
                                nc.setncattr(key.upper(), value[0])
                    if cu is not None:
                        nc.CU_PHYSICS = cu
                    if missing != "XTIME":
                        nc.createVariable("XTIME", "f4" if mixed == "XTIME" else precision, ("Time",))[:] = minutes if xtime is None else xtime
        return path.read_bytes()

    def workflow(self, p, good, invalid, repack=()):
        first = Path(p.outputs[0])
        pins = {(p.base_dirs[first.parent.name], path.name): hashlib.sha256(data).hexdigest()
                for path, data in good.items() if path.name in publish.NETCDF_INPUTS}
        self.enterContext(patch.object(publish, "BASE_INPUTS", pins, create=True))
        tables = {}
        if source := os.environ.get("REFFACTORY_TEST_TABLES"):
            tables = {n: (Path(source) / n).read_bytes() for n in (*P4_TABLES, "CCN_ACTIVATE.BIN")}
            self.enterContext(patch.dict(publish.ANCILLARY, self.trusted))
        work = Path(self.work)
        port = Mock()
        manifest = work / "manifest"
        port.inputs.return_value = ([], manifest)

        def unpack(parts, manifest, runs):
            folder = (runs / first).parent
            folder.mkdir()
            (folder / "namelist.input").write_text(p.namelist)
            for name, data in files.items():
                (runs / name).write_bytes(data)

        port.unpack.side_effect = unpack
        with patch.object(publish.importlib.util, "module_from_spec", return_value=port), \
                patch.object(publish.importlib.util, "spec_from_file_location", return_value=Mock()):
            for i, (name, bad) in enumerate([(None, None), *invalid]):
                files = good.copy()
                if bad is not None:
                    files[name] = bad
                manifest.write_text("".join(f"MD5 {n} {hashlib.md5(data).hexdigest()}\n"
                                            for n, data in files.items() if n != name or bad is not None))
                tmp = work / str(i)
                tmp.mkdir()
                with self.subTest(i=i), self.assertRaises(ValueError) if i else contextlib.nullcontext():
                    publish.stage([p], "rf-test", tmp, work)
                if not i and repack:
                    members = self.members(p)
                    members.update({"wrf_runs/" + str(n): ("0", "") for n in good})
                    members.update({"wrf_runs/" + str(first.with_name(n)): ("0", "") for n in tables})
                    payloads = {n.name: data for n, data in good.items()}
                    payloads.update(tables)
                    self.archive(tmp, p, members, payloads)
                    publish.audit(p, tmp, members)
                    for name in repack:
                        self.archive(tmp, p, members, {**payloads, name: b"x"})
                        with self.subTest(repacked=name), self.assertRaises(ValueError):
                            publish.audit(p, tmp, members)

    def split_case(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"domains.use_adaptive_time_step": True,
                                                       "time_control.restart_interval": 30}))
        first = Path(p.outputs[0])
        rst = first.with_name("wrfrst_d01_2026-10-12_00:30:00")
        tail = first.with_name("wrfout_d01_2026-10-12_00:40:00")
        good = {first: self.model([0, 10, 20, 30]), rst: self.model([30], True), tail: self.model([40, 50, 60]),
                first.with_name("wrfinput_d01"): self.model([0], kind="input"),
                first.with_name("wrfbdy_d01"): self.model([0], kind="boundary")}
        return p, good, first, rst, tail

    def test_workflow_inventory(self):
        p, good, first, rst, tail = self.split_case()
        self.workflow(p, good, [(rst, None), (tail, None), (first, b"x"),
                                (first, self.model([0, 10, 20])), (rst, self.model([31], True)),
                                (tail, self.model([40, 40, 60])), (tail, self.model([40, 50, 60], winds=False))],
                      [tail.name])

    def test_history_xtime(self):
        p, good, first, _, tail = self.split_case()
        self.workflow(p, good, [(first, self.model([0, 10, 20, 30], missing="XTIME")),
                                (tail, self.model([40, 50, 60], xtime=[40, 51, 60])),
                                (tail, self.model([40, 50, 60], xtime=[0, 10, 20]))])

    def test_real_inputs(self):
        p, good, first, _, _ = self.split_case()
        ini, bdy = (first.with_name(n) for n in p.inputs)
        bad = []
        for path, kind, field in ((ini, "input", "PB"), (bdy, "boundary", "QVAPOR_BTYE")):
            bad.extend([(path, b""), (path, good[first]), (path, self.model([0], kind=kind, width=121)),
                        (path, self.model([0], kind=kind, missing=field)), (path, self.model([10], kind=kind)),
                        (path, self.model([0], kind=kind, origin="2026-10-12_01:00:00"))])
        bad.extend((ini, self.model([0], kind="input", missing=n)) for n in ("THM", "MF_VX_INV", "T00"))
        bad.append((bdy, self.model([0], kind="boundary", interval=180)))
        bad.append((bdy, self.model([0, 370], kind="boundary")))
        self.workflow(p, good, bad)

    def test_packed_inputs(self):
        p, good, *_ = self.split_case()
        self.workflow(p, good, [], p.inputs)

    def test_substituted_inputs(self):
        import netCDF4

        p, good, first, _, _ = self.split_case()
        invalid = []
        for name in publish.NETCDF_INPUTS:
            path = first.with_name(name)
            copy = Path(self.work) / name
            copy.write_bytes(good[path])
            with netCDF4.Dataset(copy, "r+") as nc:
                nc.HYPSOMETRIC_OPT = 1
            invalid.append((path, copy.read_bytes()))
        self.workflow(p, good, invalid)
        for path, data in invalid:
            p.output_digests[str(path)] = hashlib.sha256(data).hexdigest()
            with self.subTest(path=path), self.assertRaises(ValueError):
                publish.expected_digests(p, Path("wrf_runs") / path)

    def test_initial_physics(self):
        import netCDF4

        p = plan(dict(base="G2", builds="cpu_dp", set={"dynamics.gwd_if_nonhyd": False}))
        path = Path(self.work) / "wrfinput_d01"
        good = self.model([0], kind="input", precision="f8", gwd=True)
        for key, value in (("GWD_OPT", 0), ("SF_SURFACE_PHYSICS", 3), ("SF_SURFACE_PHYSICS", 4)):
            path.write_bytes(good)
            with netCDF4.Dataset(path, "r+") as nc:
                nc.setncattr(key, value)
            with self.subTest(key=key, value=value), (contextlib.nullcontext() if value == 4
                                                      else self.assertRaises(ValueError)):
                publish.validate_records(path, [], wrf.parse_namelist(p.namelist),
                                         real=True, build="cpu_dp", compare=[])

    def test_g2_stress(self):
        import netCDF4

        p = plan(dict(base="G2", builds="cpu_dp", set={"dynamics.gwd_dx_factor": 1.0}))
        path = Path(self.work) / Path(p.outputs[0]).name
        stamps = ["2026-10-12_00:00:00", "2026-10-12_00:10:00"]
        for missing, stress in (("DUSFCG", 1), (None, 0), (None, -1)):
            path.write_bytes(self.model([0, 10], spec=p.namelist, precision="f8", missing=missing))
            with netCDF4.Dataset(path, "r+") as nc:
                if not missing:
                    nc["DUSFCG"][1] = 0
                    nc["DVSFCG"][1] = stress
            with self.subTest(missing=missing, stress=stress), (self.assertRaises(ValueError)
                    if missing or not stress else contextlib.nullcontext()):
                publish.validate_records(path, stamps, wrf.parse_namelist(p.namelist),
                                         real=True, build="cpu_dp", compare=[])
        self.assertEqual(" ".join(cli.dispatch([p, p], "rf-test")).count("+:h:0:DUSFCG,DVSFCG"), 1)
        digest = hashlib.sha256(OUTFIELDS + b"+:h:0:DUSFCG,DVSFCG\n").hexdigest()
        fields = Path("wrf_runs", Path(p.outputs[0]).parent, "myoutfields.txt")
        self.assertEqual(publish.expected_digests(p, fields), {digest})

    def test_unconfirmed_activation(self):
        for name, base, changes in (
                ("MYNNM0", "P6", {"bl_pbl_physics": 5, "sf_sfclay_physics": 5, "bl_mynn_edmf_mom": 0}),
                ("GFC2", "P8", {"clos_choice": 2}),
                ("G3C2", "P8", {"clos_choice": 2, "cu_physics": 5}),
                ("MPLIM01", "P4", {"mp_tend_lim": 0.01})):
            with self.subTest(name=name):
                p = plan(dict(name=name, base=base, builds="cpu_dp",
                              set={"physics." + key: val for key, val in changes.items()}))
                self.assertIn("activation unconfirmed", " ".join(p.restrictions))
                with patch.object(publish, "stage") as stage, self.assertRaisesRegex(ValueError, "activation unconfirmed"):
                    publish.publish([p], "rf-test", Path(self.work))
                stage.assert_not_called()

    def test_initial_ranges(self):
        import netCDF4

        p = plan(dict(base="G2", builds="cpu_dp", set={"dynamics.gwd_if_nonhyd": False}))
        parsed = wrf.parse_namelist(p.namelist)
        path = Path(self.work) / "wrfinput_d01"
        good = self.model([0], kind="input", precision="f8", gwd=True)
        for change in ({"VAR": None}, {"ELVMAX": 70}, {"VAR": 16, "ELVMAX": 49},
                       {"VAR": 0, "HGT": 61}, {"ISLTYP": 0}, {"ISLTYP": 17},
                       {"LU_INDEX": -1}, {"LU_INDEX": 22}):
            path.write_bytes(good)
            with netCDF4.Dataset(path, "r+") as nc:
                for name, value in change.items():
                    if value is None:
                        nc.renameVariable(name, "unused")
                    else:
                        nc[name][:] = value
            with self.subTest(change=change), self.assertRaises(ValueError):
                publish.validate_records(path, [], parsed, real=True, build="cpu_dp", compare=[])

    def test_history_clock(self):
        import netCDF4

        p, good, _, _, tail = self.split_case()
        path = Path(self.work) / tail.name
        stamps = ["2026-10-12_" + t for t in ("00:40:00", "00:50:00", "01:00:00")]
        for name in ("DT", "START_DATE", "SIMULATION_START_DATE"):
            wrong = {"DT": 30.0, "START_DATE": stamps[0]}
            for value in ([None, wrong[name]] if name in wrong else [None]):
                path.write_bytes(good[tail])
                with netCDF4.Dataset(path, "r+") as nc:
                    if value is None:
                        nc.delncattr(name)
                    else:
                        nc.setncattr(name, value)
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    publish.validate_records(path, stamps, wrf.parse_namelist(p.namelist),
                                             real=True, build="cpu_sp", compare=[])

    def test_rrtmg_precision(self):
        p = plan(dict(base="P4", set={"physics.radt": 7}))
        with patch.dict(publish.ANCILLARY, self.trusted):
            for run, build in p.builds.items():
                for table in ("RRTMG_LW_DATA", "RRTMG_SW_DATA"):
                    path = Path("wrf_runs", run, table)
                    double = self.trusted[table + "_DBL"]
                    with self.subTest(build=build, table=table):
                        allowed = publish.expected_digests(p, path)
                        self.assertEqual(len(allowed), 1)
                        self.assertEqual(allowed == double, build == "cpu_dp")

    def test_g2_fields(self):
        p = plan(dict(base="G2", builds="cpu_dp", set={"dynamics.gwd_dx_factor": 1.0}))
        first = Path(p.outputs[0])
        ini, bdy = (first.with_name(n) for n in p.inputs)
        good = {first: self.model(range(0, 61, 10), spec=p.namelist, precision="f8"),
                ini: self.model([0], kind="input", precision="f8", gwd=True),
                bdy: self.model([0], kind="boundary", precision="f8")}
        self.workflow(p, good, [(ini, self.model([0], kind="input", precision="f8", gwd=True, missing=n))
                                for n in "CON OA1 OA2 OA3 OA4 OL1 OL2 OL3 OL4 ELVMAX".split()])

    def test_history_plan(self):
        p = plan(dict(base="P8", builds="cpu_dp", set={"time_control.run_seconds": 600,
                                                       "physics.cu_physics": 5, "physics.clos_choice": 2}))
        first = Path(p.outputs[0])
        ini, bdy = (first.with_name(n) for n in p.inputs)
        good = {first: self.model([0, 10], spec=p.namelist, precision="f8"),
                ini: self.model([0], kind="input", precision="f8"),
                bdy: self.model([0], kind="boundary", precision="f8")}
        self.workflow(p, good, [(first, self.model([0, 10], spec=p.namelist, precision="f8", **change))
                                for change in (dict(width=119), dict(cu=3), dict(missing="CU_PHYSICS"))])

    def test_history_integrity(self):
        p = plan(dict(base="P8", builds="cpu_dp", set={"time_control.run_seconds": 600,
                                                       "physics.clos_choice": 2}))
        first = Path(p.outputs[0])

        def history(**changes):
            return self.model([0, 10], spec=p.namelist, **{"precision": "f8", **changes})

        good = {first: history(),
                first.with_name("wrfinput_d01"): self.model([0], kind="input", precision="f8"),
                first.with_name("wrfbdy_d01"): self.model([0], kind="boundary", precision="f8")}
        changes = [dict(precision="f4"), dict(mixed="V"), dict(mixed="XTIME"), dict(mixed="PB"),
                   dict(title=None), dict(title="model"), dict(title="OUTPUT FROM WRF by CppWrf"),
                   dict(masked="U"), dict(masked="THM"), dict(missing="QVAPOR"), dict(missing="PHB")]
        self.workflow(p, good, [(first, history(**change)) for change in changes])

    def test_initial_and_split_integrity(self):
        p, good, first, rst, tail = self.split_case()
        ini, bdy = (first.with_name(n) for n in p.inputs)
        bad = [(ini, self.model([0], kind="input", **change)) for change in
               (dict(masked="C1F"), dict(c1f=0), dict(masked="PB"), dict(missing="DZS"), dict(theta=0))]
        bad.extend([(bdy, self.model([0], kind="boundary", masked="QVAPOR_BTYE")),
                    (rst, self.model([30], True, masked="W_2")),
                    (rst, self.model([30], True, missing="THM_2")),
                    (tail, self.model([40, 50, 60], precision="f8"))])
        self.workflow(p, good, bad)

    def test_output_fields(self):
        work = Path(self.work)
        for base, correct, wrong in (("P4", OUTFIELDS, P6_FIELDS), ("P6", P6_FIELDS, OUTFIELDS)):
            p = plan(dict(base=base, builds="cpu_dp", set={"physics.radt": 7, "physics.mp_physics": 6}))
            members = self.members(p)
            for data in (correct, wrong, None):
                with self.subTest(base=base, size=len(data or b"")):
                    if data is None:
                        del members["wrf_runs/" + str(Path(p.outputs[0]).with_name("myoutfields.txt"))]
                    self.archive(work, p, members, {"myoutfields.txt": data})
                    with contextlib.nullcontext() if data == correct else self.assertRaises(ValueError):
                        publish.audit(p, work, members)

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

    def test_empty_finish(self):
        for flags in ([], ["--go"]):
            with self.assertRaises(SystemExit):
                cli.main(MYJ + ["--finish", ""] + flags)
        self.run.assert_not_called()
        self.publish.assert_not_called()

    def test_guarded_finish(self):
        for flags in ([], ["--finish", "rf-test"]):
            cli.main(EXAMPLES + ["--data-repo=" + self.work] + flags)
        log = self.out.getvalue()
        for secret in (self.work, str(ROOT), sys.executable, "--clobber", "gh release upload"):
            self.assertNotIn(secret, log)
        self.assertIn("--yaml SPEC.yaml --data-repo DATA_CHECKOUT --finish rf-test --go", log)
        with self.assertRaises(SystemExit):
            cli.main(["--yaml", self.work + "/missing"])
        self.assertNotIn(self.work, self.out.getvalue())

    def test_special_rejections(self):
        for base, key, values, message in (
                ("P4", "physics.bl_pbl_physics", ["11", "+11", "011"], "Shin-Hong"),
                ("G2", "dynamics.gwd_opt", ["3", "+3", "03"], "GSL"),
                ("P4", "fdda.grid_sfdda", ["1"], "SF1"),
                ("SF1", "physics.radt", ["7"], "SF1"), ("SF1S", "physics.radt", ["7"], "SF1")):
            for value in values:
                for restart in ({}, {"time_control.restart_interval": 30}):
                    with self.subTest(base=base, value=value), self.assertRaisesRegex(ValueError, message):
                        plan(dict(base=base, set={key: value, **restart}))

    def test_ideal_restart(self):
        for base in ("em_quarter_ss", "em_squall2d_x"):
            with self.assertRaisesRegex(ValueError, "ideal restart"):
                plan(dict(base=base, builds="cpu_sp", set={"run.tiles": "2x1", "time_control.restart_interval": 30}))

    def test_domain_controls(self):
        for base, count in (("N3", 2), ("N3T", 3)):
            settings = {"domains.max_dom": f"+0{count}", "physics.num_soil_layers": 4,
                        "dynamics.moist_adv_opt": 3, "time_control.history_interval": "+010",
                        "time_control.restart_interval": "030", "physics.radt": 7}
            p = plan(dict(base=base, set=settings))
            for text in p.namelists.values():
                nml = wrf.parse_namelist(text)
                self.assertEqual(nml["physics"]["num_soil_layers"], [4])
                self.assertEqual(nml["physics"]["radt"], [7] * count)
                self.assertEqual(nml["dynamics"]["moist_adv_opt"], [3] * count)
                tc = nml["time_control"]
                self.assertEqual([tc["run_" + k] for k in ("days", "hours", "minutes", "seconds")],
                                 [[0], [0], [0], [3600]])
                for k, v in dict(history_interval=[10] * count, history_interval_s=[0] * count,
                                 frames_per_outfile=[10000] * count, restart=[False],
                                 restart_interval=[30], restart_interval_s=[0]).items():
                    self.assertEqual(tc[k], v)
            with self.assertRaises(ValueError):
                plan(dict(base=base, set={**settings, "physics.num_soil_layers": "4,4"}))

    def test_domain_cardinality(self):
        p = plan(dict(base="N3", set={"domains.max_dom": 2, "physics.num_soil_layers": 4,
                                      "dynamics.moist_adv_opt": 3, "time_control.history_interval": 10}))
        nml = wrf.parse_namelist(p.namelist)
        self.assertEqual(nml["physics"]["num_soil_layers"], [4])
        self.assertEqual(nml["dynamics"]["moist_adv_opt"], [3, 3])
        self.assertEqual(nml["time_control"]["history_interval"], [10, 10])
        self.assertEqual(nml["time_control"]["history_interval_s"], [0, 0])

    def test_series(self):
        for i in range(1, 10):
            with self.subTest(base=i):
                builds = "cpu_dp" if i in (5, 7, 8) else "cpu_dp,cpu_sp"
                p = plan(dict(base=f"P{i}", builds=builds, set={"run.tiles": "2x2"}))
                self.assertFalse(p.restrictions)
                for text in p.namelists.values():
                    tc = wrf.parse_namelist(text)["time_control"]
                    self.assertEqual([tc["run_" + k] for k in ("days", "hours", "minutes", "seconds")],
                                     [[0], [0], [0], [3600]])
                    self.assertEqual(tc["history_interval_s"], [600])
                    self.assertNotIn("history_interval", tc)
                    self.assertEqual(tc["frames_per_outfile"], [10000])
                    self.assertEqual(tc["restart"], [False])

    def test_build_snapshots(self):
        p = plan(dict(base="P6", set={"physics.radt": 7}))
        self.assertIn("iofields_filename", p.namelists["run_" + p.name + "_r8d8"])
        self.assertNotIn("iofields_filename", p.namelists["run_" + p.name + "_r4"])
        cli.main(MYJ)
        self.assertIn("notice:", self.out.getvalue())

    def test_external_snapshot(self):
        snapshot = Path(self.work) / "run_G2_cpu_sp"
        snapshot.mkdir()
        spec = dict(base="G2", builds="cpu_sp", set={"dynamics.gwd_dx_factor": 1.5})
        with patch.dict("os.environ", CPPWRF_WRF_RUNS=self.work):
            self.assertTrue(plan(spec).restrictions)
            (snapshot / "namelist.input").write_text((HERE / "bases/run_G2_r8.input").read_text())
            self.assertEqual(plan(spec).restrictions, ["run_G2_cpu_sp has no trusted input digests"])
            with patch.dict(publish.BASE_INPUTS, {("run_G2_cpu_sp", n): "0" * 64 for n in publish.NETCDF_INPUTS}):
                self.assertFalse(plan(spec).restrictions)

    def test_alias(self):
        cli.main(["--spec", EXAMPLES[1]])
        self.assertIn("# DRY RUN", self.out.getvalue())
        self.run.assert_not_called()

    def test_station_limits(self):
        settings = {"domains.max_ts_locs": 8, "output.tslist": "tests/data/tslist/tslist_p4_latlon"}
        for builds, extra in [("cpu_sp", {}), ("cpu_dp,cpu_sp", {}), ("cpu_dp", {"run.tiles": "2x2"})]:
            with self.subTest(builds=builds), self.assertRaisesRegex(ValueError, "untiled FP64"):
                plan(dict(base="P4", builds=builds, set={**settings, **extra}))

    def test_adaptive_clock(self):
        with self.assertRaisesRegex(ValueError, "step_to_output_time"):
            plan(dict(base="P4", set={"domains.use_adaptive_time_step": True,
                                      "domains.step_to_output_time": False}))

    def test_segment_overlap(self):
        with self.assertRaisesRegex(ValueError, "history_interval.*overlap"):
            plan(dict(base="P4", set={"domains.use_adaptive_time_step": True,
                                      "time_control.restart_interval": 30, "time_control.history_interval": 10}))

    def test_urban_inputs(self):
        for urban in (1, 2, 3):
            with self.subTest(urban=urban), self.assertRaisesRegex(ValueError, "urban-prepared"):
                plan(dict(base="P4", set={"physics.sf_urban_physics": urban}))
        with self.assertRaisesRegex(ValueError, "urban-prepared"):
            plan(dict(base="BP4", set={"physics.sf_urban_physics": 3}))

    def test_unsupported_tiles(self):
        for base, extra in [("BP4", {}), ("P4", {"physics.mp_physics": 8, "physics.do_radar_ref": 1,
                                                 "physics.lightning_option": 2})]:
            with self.subTest(base=base), self.assertRaisesRegex(ValueError, "run.tiles"):
                plan(dict(base=base, set={"run.tiles": "2x2", **extra}))

    def test_ieva_restart(self):
        p = plan(dict(base="P4", builds="cpu_dp", set={"dynamics.zadvect_implicit": 1,
                                                       "time_control.restart_interval": 30}))
        self.assertIn("run.segment=1800", p.refs[0])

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
        for cadence in (7, 5, None):
            restart = {**settings, "time_control.restart_interval": 30}
            if cadence:
                restart["fdda.obs_ionf"] = cadence
            with self.subTest(cadence=cadence):
                self.assertTrue(all("run.segment=1800" in ref for ref in
                                    plan(dict(base="P4", observations=obs, set=restart)).refs))
        for bad in (None, "../file"):
            with self.assertRaises(ValueError):
                plan(dict(base="P4", observations=bad, set=settings))

    def test_diagnostics(self):
        p = plan(dict(base="P4", builds="cpu_dp", set={"physics.mp_physics": 8, "time_control.history_interval": 10,
                                     "time_control.nwp_diagnostics": 1}, compare=["QNRAIN"]))
        for var in ("REFL_10CM", "UP_HELI_MAX", "REFD_MAX", "QNRAIN"):
            self.assertIn(repr(var) + ": 0.0", p.source)
        self.assertIn("time_control.history_interval_s=0", p.refs[0])
        self.assertIn("phys.nwp_history_interval=10", p.source)
        p = plan(dict(base="P4", builds="cpu_dp", set={"domains.max_ts_locs": 8,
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

    def test_lightning_spellings(self):
        for value in ("02", "+2"):
            p = plan(dict(base="P4", set={"physics.mp_physics": 8, "physics.do_radar_ref": 1,
                                         "physics.lightning_option": value, "time_control.restart_interval": 30}))
            for ref in p.refs:
                self.assertIn("run.segment=1800", ref.split())

    def test_guard_batch(self):
        path = Path(self.work) / "guard.yaml"
        path.write_text("- {base: P4, set: {physics.radt: 7}}\n- base: P4\n  preview_guard: U87\n"
                        "  set: {dynamics.zadvect_implicit: 1, dynamics.moist_adv_opt: 3}\n")
        cli.main(["--spec", str(path)])
        self.assertIn("PREVIEW ONLY", self.out.getvalue())
        self.assertNotIn("gh workflow", self.out.getvalue())
        for flags in (["--go"], ["--finish", "rf-test"], ["--finish", "rf-test", "--go"]):
            with self.assertRaises(SystemExit):
                cli.main(["--spec", str(path)] + flags)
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
        p = plan(dict(base="BP4", set={"physics.radt": 7}))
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

    def test_partial_case_write(self):
        self.interrupt_install("tests/verify/cases/91_rftest.py")

    def test_partial_claims_write(self):
        self.interrupt_install("data/claims.tsv")

    def test_partial_generator_write(self):
        self.interrupt_install("docs/STATUS.md")

    def test_interrupt_after_manifest_install(self):
        self.interrupt_install("tests/verify/vm_data.txt", after=True)

    def publication_fixture(self):
        root = Path(self.work)
        verify = root / "tests/verify"
        for folder in (verify / "cases", verify / "refs", root / "data", root / "docs", root / "locks"):
            folder.mkdir(parents=True)
        metadata = [verify / "vm_data.txt", root / "data/claims.tsv",
                    *(root / f for files in publish.GENERATORS.values() for f in files)]
        for path in metadata:
            path.write_bytes(b"original\n")
        p = plan({"name": "RFTEST", "base": "P4", "set": {"physics.radt": 7}})
        self.enterContext(patch.object(publish, "ROOT", root))
        self.enterContext(patch.object(publish, "VERIFY", verify))
        self.enterContext(patch.object(publish, "SCRATCH", root))
        self.enterContext(patch.object(publish, "stage", return_value=(root, None)))
        return root, metadata, p

    def test_disk_full_through_rollback(self):
        root, metadata, p = self.publication_fixture()
        real_open, real_replace = io.open, os.replace
        full = OSError(errno.ENOSPC, "packing")
        restored = []

        def read_only(file, mode="r", *args, **kwargs):
            if any(flag in mode for flag in "wax+"):
                raise OSError(errno.ENOSPC, "write during rollback")
            return real_open(file, mode, *args, **kwargs)

        def pack(plans, work, runs, port):
            self.assertTrue(all((root / f).exists() for f in p.files()))
            for path in metadata[:2]:
                self.assertNotEqual(path.read_bytes(), b"original\n")
            for i in range(2):
                (work / f"{p.tar}.part{i:03d}").write_bytes(b"partial")

            def restore(src, dst):
                self.assertFalse(list(work.glob("*.tar.part*")))
                real_replace(src, dst)
                restored.append(dst)

            stack.enter_context(patch.object(os, "mkdir", side_effect=OSError(errno.ENOSPC, "mkdir")))
            stack.enter_context(patch.object(io, "open", read_only))
            stack.enter_context(patch.object(os, "replace", restore))
            raise full

        with contextlib.ExitStack() as stack, patch.object(publish, "pack", pack), \
                patch.object(publish, "register") as register, self.assertRaises(OSError) as caught:
            publish.publish([p], "rf-test", root)
        register.assert_not_called()
        self.assertIs(caught.exception, full)
        self.assertCountEqual(restored, metadata[:2])
        for path in metadata:
            self.assertEqual(path.read_bytes(), b"original\n", path)
        self.assertFalse(any((root / f).exists() for f in p.files()))

    def interrupt_install(self, rel, after=False):
        root, metadata, p = self.publication_fixture()
        target = root / rel
        real_open, real_replace = Path.open, os.replace
        fired = False

        def interrupt():
            nonlocal fired
            fired = True
            raise KeyboardInterrupt

        def open_file(path, mode="r", *args, **kwargs):
            stream = real_open(path, mode, *args, **kwargs)
            if (not fired and path.name == target.name and target.parent in path.parents
                    and mode in ("ab", "wb", "xb")):
                write = stream.write

                def partial(data):
                    write(data[:3])
                    interrupt()

                if not after:
                    stream.write = partial
                elif mode == "ab":
                    close = stream.close

                    def interrupted_close():
                        close()
                        if not fired:
                            interrupt()

                    stream.close = interrupted_close
            return stream

        def replace(src, dst):
            real_replace(src, dst)
            if after and not fired and dst == target:
                interrupt()

        with patch.object(Path, "open", open_file), \
                patch.object(os, "replace", replace), patch.object(publish, "pack"), \
                patch.object(publish, "generate", return_value=[(root / "docs/STATUS.md", b"generated")]), \
                patch.object(publish, "register") as register, self.assertRaises(KeyboardInterrupt):
            publish.publish([p], "rf-test", root)
        register.assert_not_called()
        self.assertTrue(fired)
        for path in metadata:
            self.assertEqual(path.read_bytes(), b"original\n", path)
        self.assertFalse(any((root / f).exists() for f in p.files()))
        self.assertNotIn("Preserved concurrent edit", self.out.getvalue())

    def test_worktree_backup_and_lock(self):
        root = Path(self.work)
        (root / "locks").mkdir()

        def interrupted(*args):
            with contextlib.ExitStack() as stack:
                fd = os.open(root, os.O_RDONLY)
                stack.callback(os.close, fd)
                with self.assertRaises(BlockingIOError):
                    publish.fcntl.flock(fd, publish.fcntl.LOCK_EX | publish.fcntl.LOCK_NB)
            (root / "docs/STATUS.md").write_text("concurrent edit")
            raise ValueError("interrupted")

        with patch.object(publish, "SCRATCH", root):
            self.rollback(interrupted)
        self.assertNotIn(str(root), self.out.getvalue())
        backups = list((root / "locks").glob("rf-worktree-*"))
        self.assertEqual(len(backups), 3)  # two incomplete packs, then failed registration
        for backup in backups:
            for name in ("docs/STATUS.md", "docs/USER_GUIDE.md", "data/claims.tsv", "tests/verify/vm_data.txt",
                         "data/verified_combos.txt", "data/verified_options.txt"):
                self.assertEqual((backup / name).read_text(), "original\n")
        self.assertEqual((root / "docs/STATUS.md").read_text(), "concurrent edit")

    def test_generator_foreign_edit(self):
        root = Path(self.work)
        (root / "locks").mkdir()
        target = root / "data/verified_combos.txt"

        def edit(cmd, **kwargs):
            target.write_text("editor")
            raise ValueError("interrupted")

        self.run.side_effect = edit
        with patch.object(publish, "SCRATCH", root):
            self.rollback(ValueError("changed"), generator_failure=True)
        self.assertEqual(target.read_text(), "editor")

    def test_generator_success_with_foreign_edit(self):
        root = Path(self.work)
        (root / "locks").mkdir()
        target = root / "data/verified_combos.txt"

        def edit(cmd, **kwargs):
            target.write_text("editor")

        self.run.side_effect = edit
        with patch.object(publish, "SCRATCH", root):
            self.rollback(ValueError("changed"), generator_failure=True)
        self.assertEqual(target.read_text(), "editor")

    def test_staged_listing_and_rollback(self):
        root = Path(self.work)
        (root / "locks").mkdir()
        with patch.object(publish, "SCRATCH", root):
            self.rollback(ValueError("changed"))

    def rollback(self, failure, generator_failure=False):
        p = plan({"name": "RFTEST", "base": "P4", "set": {"physics.radt": 7}})
        root = Path(self.work)
        verify = root / "tests/verify"
        for folder in (verify / "cases", verify / "refs", root / "data", root / "docs"):
            folder.mkdir(parents=True)
        for f in ("tests/verify/vm_data.txt", "data/claims.tsv", "data/verified_options.txt",
                  "data/verified_combos.txt", "docs/STATUS.md", "docs/USER_GUIDE.md"):
            (root / f).write_text("original\n")
        members = self.members(p)
        port = Mock()

        def pack(cmd, tar, work, args, env):
            self.archive(work, p, members)
            return ["abc  rftest_data.tar.part000\n"], "rftest_data.tar 1 abc 1\n", members

        port.pack.side_effect = pack
        with patch.object(publish, "ROOT", root), patch.object(publish, "VERIFY", verify), \
                patch.object(publish, "stage", return_value=(root, port)), \
                patch.object(publish, "register", side_effect=failure) as register:
            for key in ("wrfinput_d01", "wrfbdy_d01"):
                missing = next(n for n in members if n.endswith(key))
                entry = members.pop(missing)
                with self.assertRaisesRegex(ValueError, "missing packed"):
                    publish.publish([p], "rf-test", root)
                register.assert_not_called()
                members[missing] = entry
            with self.assertRaisesRegex(ValueError, "changed|interrupted|concurrent edit"):
                publish.publish([p], "rf-test", root)
            if generator_failure:
                register.assert_not_called()
            else:
                register.assert_called_once()
        self.assertEqual((verify / "vm_data.txt").read_text(), "original\n")
        self.assertEqual((root / "data/claims.tsv").read_text(), "original\n")
        self.assertFalse(any((root / f).exists() for f in p.files()))

    def members(self, p):
        return {"wrf_runs/" + str(Path(output).with_name(n)): ("0", "")
                for output in p.outputs for n in (Path(output).name, "namelist.input", "myoutfields.txt", *p.inputs, *P4_TABLES)}

    def archive(self, work, p, members, payloads=None, **fields):
        if not payloads or "wrfinput_d01" not in payloads:
            self.enterContext(patch.dict(publish.BASE_INPUTS, {
                (base, n): hashlib.sha256(b"x").hexdigest()
                for base in p.base_dirs.values() for n in publish.NETCDF_INPUTS}))
        data = io.BytesIO()
        with tarfile.open(fileobj=data, mode="w", format=tarfile.GNU_FORMAT) as tar:
            for name in members:
                info = tarfile.TarInfo(name)
                for key, value in fields.items():
                    setattr(info, key, value)
                path = Path(name)
                content = {"myoutfields.txt": OUTFIELDS,
                           "namelist.input": p.namelists[path.parent.name].encode(),
                           "tslist": (ROOT / "tests/data/tslist/tslist_p4_latlon").read_bytes()}
                content.update(payloads or {})
                payload = content.get(path.name, b"x")
                if path.name.startswith(("wrfout_", "wrfrst_", "wrfinput_", "wrfbdy_")) and path.name not in content:
                    p.output_digests.setdefault(str(path.relative_to("wrf_runs")), hashlib.sha256(payload).hexdigest())
                info.size = len(payload)
                tar.addfile(info, io.BytesIO(payload))
        for i, piece in enumerate((data.getvalue()[:700], data.getvalue()[700:])):
            (work / f"{p.tar}.part{i:03d}").write_bytes(piece)

    def test_required_tables(self):
        p = plan(dict(base="P4", builds="cpu_dp", set={"physics.radt": 7}))
        work = Path(self.work)
        for table in P4_TABLES:
            with self.subTest(table=table):
                members = self.members(p)
                del members["wrf_runs/" + str(Path(p.outputs[0]).with_name(table))]
                self.archive(work, p, members)
                with self.assertRaisesRegex(ValueError, table):
                    publish.audit(p, work, members)

    def test_scheme_tables(self):
        physics = wrf.parse_namelist((HERE / "bases/P4.input").read_text())["physics"]
        for land, mp, tables in [(3, 5, {"GENPARM.TBL", "ETAMPNEW_DATA.expanded_rain"}),
                                 (4, 8, {"NoahmpTable.TBL", "freezeH2O.dat", "qr_acr_qg_V4.dat", "qr_acr_qsV2.dat"}),
                                 (7, 51, {"VEGPARM.TBL", "p3_lookupTable_1.dat-v5.4_2momI"})]:
            with self.subTest(land=land, mp=mp):
                required = publish.required_tables(dict(physics, sf_surface_physics=[land], mp_physics=[mp],
                                                        ra_lw_physics=[0], ra_sw_physics=[0]))
                self.assertTrue(tables <= required <= publish.TABLES)
                self.assertNotIn("RRTMG_SW_DATA", required)
                self.assertNotIn("ozone.formatted", required)
        self.assertIn("URBPARM.TBL", publish.required_tables(dict(physics, sf_urban_physics=[2])))

    def test_archive_privacy(self):
        p = plan(dict(base="P4", set={"physics.radt": 7}))
        work = Path(self.work)
        members = self.members(p)
        self.archive(work, p, members)
        publish.audit(p, work, members)
        for fields in (dict(uid=7), dict(gid=8), dict(uname="me"), dict(gname="staff"),
                       dict(type=tarfile.SYMTYPE, linkname="/outside"), dict(name="../x"),
                       dict(name="/absolute"), dict(name=next(iter(members)).replace("wrfout", "private"))):
            self.archive(work, p, members, **fields)
            with self.assertRaisesRegex(ValueError, "unsafe"):
                publish.audit(p, work, members)

    def test_restart_archive(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"time_control.restart_interval": 30}))
        work = Path(self.work)
        members = self.members(p)
        with self.assertRaisesRegex(ValueError, "wrfrst_d01"):
            publish.audit(p, work, members)
        members["wrf_runs/run_" + p.name + "_r4/wrfrst_d01_2026-10-12_00:30:00"] = ("0", "")
        self.archive(work, p, members)
        publish.audit(p, work, members)

    def test_recovery_cli(self):
        with patch.object(publish, "recover") as recover:
            for flags in ([], ["--g"], ["--go"]):
                with patch.object(sys, "argv", ["recover", "rf-backup-abc", *flags]):
                    with contextlib.nullcontext() if flags == ["--go"] else self.assertRaises(SystemExit):
                        runpy.run_module("tools.reffactory.recover", run_name="__main__")
                if flags != ["--go"]:
                    recover.assert_not_called()
            recover.assert_called_once_with("rf-backup-abc", publish.SCRATCH / "locks")

    def test_split_restarts(self):
        for base, extra in [("BP4", {}), ("P4", {"fdda.obs_nudge_opt": 1, "fdda.obs_ionf": 4,
                            "fdda.obs_rinxy": 240, "fdda.obs_twindo": 0.67, "fdda.fdda_end": 360,
                            "fdda.max_obs": 1000, "fdda.obs_nudge_wind": 1, "fdda.obs_coef_wind": 0.0006})]:
            with self.subTest(base=base):
                spec = dict(base=base, set={"time_control.restart_interval": 30, **extra})
                if extra:
                    spec["observations"] = "tests/data/obs/OBS_DOMAIN101_P4"
                self.assertTrue(all("run.segment=1800" in ref for ref in plan(spec).refs))

    def test_ideal_links(self):
        p = plan(dict(base="em_squall2d_x", builds="cpu_sp", set={"run.tiles": "2x1"}))
        work = Path(self.work)
        port = Mock()
        manifest = work / "manifest"
        manifest.write_text(f"MD5 {p.outputs[0]} checked\n")
        port.inputs.return_value = ([], manifest)

        def unpack(parts, manifest, runs):
            folder = (runs / p.outputs[0]).parent
            folder.mkdir()
            (runs / "base_SQXR4").mkdir()
            (runs / "base_SQXR4/input_sounding").write_bytes(b"data")
            (folder / "input_sounding").symlink_to(target)
            (runs / p.outputs[0]).write_bytes(
                self.model(range(0, 61, 10), spec=p.namelist, origin="0001-01-01_00:00:00"))
            (folder / "wrfinput_d01").write_bytes(
                self.model([0], kind="input", spec=p.namelist, origin="0001-01-01_00:00:00"))
            self.enterContext(patch.dict(publish.BASE_INPUTS, {
                ("base_SQXR4", "wrfinput_d01"): hashlib.sha256((folder / "wrfinput_d01").read_bytes()).hexdigest()}))
            (folder / "namelist.input").write_text(p.namelist + "! private comment\n")

        port.unpack.side_effect = unpack
        with patch.object(publish.importlib.util, "module_from_spec", return_value=port), \
                patch.object(publish.importlib.util, "spec_from_file_location", return_value=Mock()):
            for i, target in enumerate(("../base_SQXR4/input_sounding", str(manifest), "../../manifest",
                                        "../missing", "../base_SQXR4", "input_sounding")):
                with self.subTest(target=target):
                    tmp = work / str(i)
                    tmp.mkdir()
                    with self.assertRaises(ValueError) if i else contextlib.nullcontext():
                        runs, _ = publish.stage([p], "rf-test", tmp, work)
                    if not i:
                        path = (runs / p.outputs[0]).with_name("input_sounding")
                        self.assertEqual(path.with_name("namelist.input").read_text(), p.namelist)
                        self.assertFalse(path.is_symlink())
                        self.assertEqual(path.read_bytes(), b"data")

    def test_adaptive_archive(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"domains.use_adaptive_time_step": True,
                      "time_control.restart_interval": 30}))
        self.check_stream(p, ["wrfout_d01_2026-10-12_00:40:00"], ["wrfout_d01_2026-10-12_00:41:00"])

    def test_ts1_archive(self):
        p = plan(dict(base="P4", builds="cpu_dp", set={"domains.max_ts_locs": 8,
                      "output.tslist": "tests/data/tslist/tslist_p4_latlon"}))
        self.check_stream(p, [f"{sta}.d01.{ext}" for sta in "ank ayt ist erz tzx izm".split()
                              for ext in "TS UU VV WW PH TH QV PR".split()],
                          ["cai.d01.TS", "ank.d02.TS", "ist.d01.LOG", "bad.d01.PR"])

    def check_stream(self, p, expected, extras):
        members = self.members(p)
        folder = "wrf_runs/" + str(Path(p.outputs[0]).parent) + "/"
        if p.restart:
            members[folder + "wrfrst_d01_2026-10-12_00:30:00"] = ("0", "")
        for name in expected:
            members[folder + name] = ("0", "")
        work = Path(self.work)
        self.archive(work, p, members)
        publish.audit(p, work, members)
        for name in extras:
            bad = {**members, folder + name: ("0", "")}
            self.archive(work, p, bad)
            with self.assertRaises(ValueError):
                publish.audit(p, work, bad)
        del members[folder + expected[0]]
        self.archive(work, p, members)
        with self.assertRaises(ValueError):
            publish.audit(p, work, members)

    def test_private_payloads(self):
        p = plan(dict(base="P4", builds="cpu_sp", set={"physics.radt": 7}))
        work = Path(self.work)
        for name, data in [("namelist.input", p.namelist.encode() + b"! private comment"),
                           ("GENPARM.TBL", b"private payload")]:
            with self.subTest(name=name):
                members = self.members(p)
                members["wrf_runs/" + str(Path(p.outputs[0]).with_name(name))] = ("0", "")
                self.archive(work, p, members, {name: data})
                with self.assertRaises(ValueError):
                    publish.audit(p, work, members)

    def test_invalid_backup(self):
        root = Path(self.work)
        backup = root / "rf-backup-bad"
        (backup / "live").mkdir(parents=True)
        for folder in (backup, backup / "live"):
            for name in publish.META:
                (folder / name).write_bytes(gzip.compress(b"bad") if name.endswith(".gz") else b"bad")
        with patch.object(publish, "asset_ids", return_value={}), patch.object(publish, "upload") as upload:
            with self.assertRaisesRegex(ValueError, "metadata"):
                publish.recover(backup.name, root)
            upload.assert_not_called()
        self.assertFalse((root / "rf-pending").exists())

    def test_durable_registration(self):
        synced = []

        def sync(fd):
            synced.append(Path(os.readlink(f"/proc/self/fd/{fd}")))

        with patch.object(os, "fsync", sync):
            self.registration(None)
        root = Path(self.work) / "None"
        backup, = root.glob("rf-backup-*")
        for folder in (backup, backup / "live"):
            for name in publish.META:
                self.assertIn(folder / name, synced)
            self.assertIn(folder, synced)
        self.assertIn(backup / "key", synced)
        self.assertGreaterEqual(synced.count(root), 2)

    def test_mixed_baseline(self):
        for kind in ("index", "tars", "sums", "digest", "gap", "index+tars", "duplicate_part"):
            with self.subTest(kind=kind):
                self.registration(kind)

    def test_rotating_ids_interrupted_recovery(self):
        self.registration("pending")

    def test_registration(self):
        for failure in (None, *publish.META, "drift", "duplicate"):
            with self.subTest(failure=failure):
                self.registration(failure)

    def registration(self, failure):
        work = Path(self.work) / str(failure)
        work.mkdir()
        part = work / "new.tar.part000"
        part.write_bytes(b"x")

        def rows(name, payload):
            digest = hashlib.sha256(payload).hexdigest()
            return [f"{name}.tar\t0\tfile\t\n", f"{name}.tar 1 {digest} 1\n", f"{digest}  {name}.tar.part000\n"]

        live, new = rows("old", b"o"), rows("new", b"x")
        names = publish.META
        original = dict(zip(names, [gzip.compress(live[0].encode()), live[1].encode(), live[2].encode()]))
        remote = original.copy()
        if failure == "duplicate":
            remote[names[0]] = gzip.compress((live[0] + new[0]).encode())
            remote[names[1]] += new[1].encode()
            remote[names[2]] += new[2].encode()
        mixed = failure in ("index", "tars", "sums", "digest", "gap", "index+tars", "duplicate_part")
        other = rows("other", b"z")
        if failure in ("index", "index+tars"):
            remote[names[0]] = gzip.compress((live[0] + other[0]).encode())
        if failure in ("tars", "index+tars"):
            remote[names[1]] += other[1].encode()
        if failure == "sums":
            remote[names[2]] += other[2].encode()
        if failure == "duplicate_part":
            remote[names[2]] += live[2].encode()
        if failure == "digest":
            remote[names[2]] = new[2].replace("new", "old").encode()
        if failure == "gap":
            remote[names[2]] = live[2].replace("000\n", "001\n").encode()
        held, uploads = [], []
        interrupt = [True]
        next_id = iter(range(4, 100))
        ids = dict(zip(names, (1, 2, 3)))
        prefix = ["gh", "release", "upload", "data-v3", "-R", "Xassemblianist/cppwrf-data"]

        def flock(file, mode):
            self.assertEqual(mode, publish.fcntl.LOCK_EX)
            held.append(file)

        def check():
            self.assertEqual([Path(f.name) for f in held if not f.closed],
                             [work / "data-v1.lock", work / "data-v3.lock"])

        def run(cmd):
            check()
            if cmd[1] == "api":
                name = next(n for n in names if cmd[-2].startswith("name=" + n + "."))
                self.assertEqual(cmd, ["gh", "api", "--method", "PATCH",
                                       f"repos/Xassemblianist/cppwrf-data/releases/assets/{ids[name]}",
                                       "-f", cmd[-2], "--silent"])
                del remote[name]
                del ids[name]
            elif cmd[2] == "download":
                target = Path(cmd[7])
                target.mkdir(exist_ok=True)
                for n in cmd[9::2]:
                    (target / n).write_bytes(remote[n])
            else:
                uploads.append(cmd)
                path = Path(cmd[-1])
                if path == part and failure == "drift":
                    remote[names[1]] += b"other\n"
                if path.name == failure and path.parent == work:
                    raise OSError("interrupted")
                self.assertNotIn(path.name, remote)
                if failure == "pending" and path.parent.name == "live" and path.name == names[1] and interrupt:
                    interrupt.pop()
                    raise OSError("recovery interrupted")
                remote[path.name] = path.read_bytes()
                ids[path.name] = next(next_id)
                if failure == "pending" and path == work / names[-1]:
                    raise OSError("lost response")

        def assets():
            check()
            return {n: i for n, i in ids.items() if n in remote and n in names}

        with patch.object(publish.fcntl, "flock", flock), patch.object(publish, "run", run), \
                patch.object(publish, "asset_ids", assets):
            with self.assertRaises(ValueError) if failure else contextlib.nullcontext():
                publish.register(work, {"new.tar": new}, work)
            self.assertEqual(len(held), 2)
            self.assertTrue(all(f.closed for f in held))
            if mixed:
                self.assertEqual(uploads, [])
                return
            if failure == "pending":
                backup, = work.glob("rf-backup-*")

                def blocked():
                    retry = work / "retry"
                    retry.mkdir(exist_ok=True)
                    (retry / "other.tar.part000").write_bytes(b"z")
                    before = uploads.copy()
                    with self.assertRaisesRegex(ValueError, "pending"):
                        publish.register(retry, {"other.tar": other}, work)
                    self.assertEqual(uploads, before)

                blocked()
                self.assertTrue(all(ids[n] > 3 for n in names))
                with self.assertRaisesRegex(OSError, "recovery interrupted"):
                    publish.recover(backup.name, work)
                self.assertEqual(remote[names[0]], original[names[0]])
                restored_id = ids[names[0]]
                self.assertNotIn(names[1], remote)
                blocked()
                publish.recover(backup.name, work)
                self.assertEqual({n: remote[n] for n in names}, original)
                self.assertEqual(ids[names[0]], restored_id)
                self.assertIn(backup.name + " --go", self.out.getvalue())
                self.assertFalse((work / "rf-pending").exists())
                return
            count = names.index(failure) + 1 if failure in names else 0 if failure else 3
            paths = [] if failure == "duplicate" else [part, *(work / n for n in names[:count])]
            self.assertEqual(uploads, [prefix + [str(path)] for path in paths])
            if failure in names:
                backup, = work.glob("rf-backup-*")
                self.assertEqual({n: (backup / "live" / n).read_bytes() for n in names}, original)
                remote[failure] = b"unrelated edit"
                ids[failure] = next(next_id)
                before = remote.copy()
                with self.assertRaisesRegex(ValueError, "unrelated"):
                    publish.recover(backup.name, work)
                self.assertEqual(remote, before)
                del remote[failure]
                del ids[failure]
                publish.recover(backup.name, work)
                self.assertEqual({n: remote[n] for n in names}, original)
                self.assertTrue(all(f.closed for f in held))
            elif not failure:
                for i, n in enumerate(names):
                    payload = gzip.decompress(remote[n]) if i == 0 else remote[n]
                    self.assertEqual(payload.decode(), live[i] + new[i])


if __name__ == "__main__":
    unittest.main()
