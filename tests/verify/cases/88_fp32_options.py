# SPDX-License-Identifier: GPL-3.0-or-later
"""CPU FP32 against WRF real*4, bit for bit, for option values that had FP64 cases only (each also a cuda_sp_id case,
cases/__init__.py), several per configuration; with them the FP32 builds accept these values
(data/verified_options.txt):
  OPA   P4 with cudt 5, bldt 3, cu_rad_feedback, time_step_sound 6, dampcoef 0.3, diff_6th_opt 2, cldovrlp 4 with
        idcor 1; radt 10, 6 h (past sunrise at 03:50 UTC), history every hour;
  OPB   P4 with bucket_mm 0.5, bucket_J 1e6, prec_acc_dt 30, diff_6th_opt 1, cldovrlp 3, slope_rad, topo_shading,
        ysu_topdown_pblmix 0, hail_opt 1, isftcflx 1, iz0tlnd 1, usemonalb, rdlai2d; radt 10, 6 h;
  GFSH  P4 with Grell-Freitas and ishallow 1, 1 h;
  ADS   the two-way nest N3 with smooth_option 1 and the adaptive time step with target_cfl 1.0 / 0.9, target_hcfl
        0.8 / 0.7, max_step_increase_pct 25 / 51, starting_time_step 50 / 15, max_time_step 90 / 30, min_time_step
        30 / 8, 1 h (steps/: 3 minutes, history every minute);
  MYO1  MYNN with bl_mynn_tkeadvect, bl_mynn_cloudpdf 1, bl_mynn_mixlength 2, bl_mynn_closure 3.0, bl_mynn_edmf_tke
        1, bl_mynn_mixqt 1, bl_mynn_output 1, tke_budget 1, sf_mynn_sfcflux_land 2, sf_mynn_sfcflux_water 3,
        grav_settling 2 (MYNNX1's options) and cldovrlp 1, 1 h;
  MYO2  MYNN with bl_mynn_edmf 0, bl_mynn_cloudmix 0, bl_mynn_cloudpdf 0, bl_mynn_mixlength 0, bl_mynn_closure 2.5,
        bl_mynn_ess 0, bl_mynn_mixscalars 1, sf_mynn_sfcflux_land 3, sf_mynn_sfcflux_water 4, grav_settling 1
        (MYNNX2's options), icloud_bl 0 and cldovrlp 5, 1 h;
  X4L   X4 (NMP1's inputs with P4's physics, radt 10, and Noah-MP) with Noah-MP's default options, 6 h;
  X4OA  X4 with dveg 5, opt_crs 2, opt_runsrf / opt_runsub 1, opt_rad 1, opt_alb 1, opt_tbot 1, opt_stc 2,
        opt_snf 4, 6 h;
  X4OB  X4 with dveg 2, opt_sfc 2, opt_btr 2, opt_frz 2, opt_inf 2, opt_rsf 2, opt_stc 3, opt_runsrf / opt_runsub
        4, opt_snf 2, 6 h.
References: WRF v4.8.0 real*4 runs of the wrfref workflow (tests/verify/refs/fp32cov2_refs.txt with fp32cov2_prep.sh;
data fp32cov2_data.tar) on the real*4 inputs of run_P4_cpu_sp, run_N3_cpu_sp, run_MYNN_cpu_sp and run_NMP1.
run_NAME_r4/steps: 3 steps, history every step; run_NAME_r4: the long run.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = ("U", "V", "W", "PH", "MU", "THM", "QV")
_MP = ("QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP")
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_6H = ["run.run_time=21600", "output.out_interval=60", "output.diag_interval=60"]
_P4 = "configs/real_p4_r8.ini"

_OPA = ["phys.radt=10", "phys.cudt=5", "phys.bldt=3", "phys.cu_rad_feedback=true", "time.time_step_sound=6",
        "dyn.dampcoef=0.3", "dyn.diff_6th_opt=2", "phys.cldovrlp=4", "phys.idcor=1"]
_OPB = ["phys.radt=10", "phys.bucket_mm=0.5", "phys.bucket_j=1e6", "phys.prec_acc_dt=30", "dyn.diff_6th_opt=1",
        "phys.cldovrlp=3", "phys.slope_rad=1", "phys.topo_shading=1", "phys.ysu_topdown_pblmix=0", "phys.hail_opt=1",
        "phys.isftcflx=1", "phys.iz0tlnd=1", "phys.usemonalb=true", "phys.rdlai2d=true"]
_GFSH = ["phys.cu_physics=3", "phys.ishallow=1"]
_MYO1 = ["phys.bl_mynn_tkeadvect=true", "phys.bl_mynn_cloudpdf=1", "phys.bl_mynn_mixlength=2",
         "phys.bl_mynn_closure=3.0", "phys.bl_mynn_edmf_tke=1", "phys.bl_mynn_mixqt=1", "phys.bl_mynn_output=1",
         "phys.tke_budget=1", "phys.sf_mynn_sfcflux_land=2", "phys.sf_mynn_sfcflux_water=3", "phys.grav_settling=2",
         "phys.cldovrlp=1"]
_MYO2 = ["phys.bl_mynn_edmf=0", "phys.bl_mynn_cloudmix=0", "phys.bl_mynn_cloudpdf=0", "phys.bl_mynn_mixlength=0",
         "phys.bl_mynn_closure=2.5", "phys.bl_mynn_ess=0", "phys.bl_mynn_mixscalars=1", "phys.sf_mynn_sfcflux_land=3",
         "phys.sf_mynn_sfcflux_water=4", "phys.grav_settling=1", "phys.icloud_bl=0", "phys.cldovrlp=5",
         "cppwrf.allow_unverified=true"]
_X4OA = ["phys.dveg=5", "phys.opt_crs=2", "phys.opt_runsrf=1", "phys.opt_runsub=1", "phys.opt_rad=1",
         "phys.opt_alb=1", "phys.opt_tbot=1", "phys.opt_stc=2", "phys.opt_snf=4"]
_X4OB = ["phys.dveg=2", "phys.opt_sfc=2", "phys.opt_btr=2", "phys.opt_frz=2", "phys.opt_inf=2", "phys.opt_rsf=2",
         "phys.opt_stc=3", "phys.opt_runsrf=4", "phys.opt_runsub=4", "phys.opt_snf=2", "cppwrf.allow_unverified=true"]
# MYO2's bl_mynn_mixscalars 1 (read by no physics: WRF reads it nowhere else either) and X4OB's opt_stc 3 (its snow
# is too thin to reach the code) are unproven (tools/verified_options.py DATA_ACTIVE): both cases set
# cppwrf.allow_unverified
_SFC = ("TSK", "HFX", "LH", "PBLH")
_LND = _SFC + ("T2", "SMOIS", "TSLB", "SWDOWN", "GLW")
_MY = _V + _MP + ("QNICE", "QNRAIN", "QKE") + _SFC


def _one(tag, ref, cfg, sets, var, long, t, suffix):
    """3 steps and the long run of a one-domain FP32 case against run_<ref>_r4 (/steps)."""
    run = f"{WR}/run_{ref}_r4"
    return [
        (f"real_{tag}_fp32_cpu", "cpu_sp", cfg, sets + [f"real.dir={run}/steps", "run.run_time=180",
                                                         "output.out_interval=1", "output.diag_interval=1"],
         f"{run}/steps/wrfout_d01_{_D}", 180, {v: 0.0 for v in var}),
        (f"real_{tag}_fp32_cpu_{suffix}", "cpu_sp", cfg, sets + [f"real.dir={run}"] + long,
         f"{run}/wrfout_d01_{_D}", t, {v: 0.0 for v in var}),
    ]


CASES = []
for _tag, _ref, _cfg, _sets, _var, _long in (
        ("opa", "OPA", _P4, _OPA, _V + _MP + _SFC + ("RAINC", "RAINNC", "GLW", "SWDOWN"), _6H),
        ("opb", "OPB", _P4, _OPB, _V + _MP + _SFC + ("RAINC", "RAINNC", "I_RAINNC", "PREC_ACC_NC", "ACLWDNB",
                                                      "I_ACLWDNB", "ALBEDO", "SWDOWN"), _6H),
        ("gfsh", "GFSH", _P4, _GFSH, _V + ("RAINC",), _1H),
        ("myo1", "MYO1", "configs/real_mynn_r8.ini", _MYO1, _MY, _1H),
        ("myo2", "MYO2", "configs/real_mynn_r8.ini", _MYO2, _MY, _1H),
        ("x4l", "X4L", "configs/real_nmp4_r8.ini", [], _V + _MP + _LND, _6H),
        ("x4oa", "X4OA", "configs/real_nmp4_r8.ini", _X4OA, _V + _MP + _LND, _6H),
        ("x4ob", "X4OB", "configs/real_nmp4_r8.ini", _X4OB, _V + _MP + _LND, _6H)):
    CASES += _one(_tag, _ref, _cfg, _sets, _var, _long, 21600 if _long is _6H else 3600, "6h" if _long is _6H else "1h")

# ADS: ADN3B's configuration (the adaptive time step's limits per domain) with target_hcfl 0.8 on domain 1 and
# smooth_option 1; ADN3B's min_time_step 30 / 8 is unproven in FP32 (tools/verified_options.py DATA_ACTIVE: no case
# reaches it), so ADS and ADSC / ADSH / ADSM run with cppwrf.allow_unverified
_ADS = ["time.target_hcfl=0.8", "domains.smooth_option=1", "cppwrf.allow_unverified=true"]
_ADSV = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in _V + _MP + ("TSK", "HFX", "RAINC", "RAINNC")}


def _ads(steps=False):
    d = f"{WR}/run_ADS_r4" + ("/steps" if steps else "")
    return ["real.dir=" + d, "phys.table_dir=" + d] + _ADS


def _adsref(steps=False):
    return {dm: f"{WR}/run_ADS_r4" + ("/steps" if steps else "") + f"/wrfout_{dm}_{_D}" for dm in ("d01", "d02")}


CASES += [
    ("real_ads_fp32_cpu", "cpu_sp", "configs/real_adn3b_r8.ini", _ads(True), _adsref(True), 180, _ADSV),
    ("real_ads_fp32_cpu_1h", "cpu_sp", "configs/real_adn3b_r8.ini",
     _ads() + ["run.run_time=3600", "time.history_interval_s=600"], _adsref(), 3600, _ADSV),
]

DATA = {c[0]: "fp32cov2_data.tar" for c in CASES}

# ADSC / ADSH / ADSM (tests/verify/refs/fp32par4_refs.txt; data fp32par4_data.tar): ADS with domain 1's targets below
# the run's CFL, so that the adaptive step's limits bind (RULES 15: ADS's targets stay above its CFL and the step only
# grows): target_cfl 0.15 (the vertical limit) / target_hcfl 0.1 (the horizontal one) / target_hcfl 0.05 with
# min_time_step 45 (the lower clamp); the target values' mutants fail ADSC / ADSH (tools/verified_options.py
# DATA_ACTIVE); min_time_step's mutant passes ADSM (GitLab 3184048343: the step never falls to 45 s), so it stays
# unproven
_ADS4 = []
for _tag, _ref, _sets in (("adsc", "ADSC", ["time.target_cfl=0.15"]),
                          ("adsh", "ADSH", ["time.target_hcfl=0.1"]),
                          ("adsm", "ADSM", ["time.target_hcfl=0.05", "time.min_time_step=45"])):
    _r = f"{WR}/run_{_ref}_r4"
    _ADS4 += [
        (f"real_{_tag}_fp32_cpu", "cpu_sp", "configs/real_adn3b_r8.ini",
         [f"real.dir={_r}/steps", f"phys.table_dir={_r}/steps", "domains.smooth_option=1",
          "cppwrf.allow_unverified=true"] + _sets,
         {dm: f"{_r}/steps/wrfout_{dm}_{_D}" for dm in ("d01", "d02")}, 180, _ADSV),
        (f"real_{_tag}_fp32_cpu_1h", "cpu_sp", "configs/real_adn3b_r8.ini",
         [f"real.dir={_r}", f"phys.table_dir={_r}", "domains.smooth_option=1", "cppwrf.allow_unverified=true"] + _sets
         + ["run.run_time=3600", "time.history_interval_s=600"],
         {dm: f"{_r}/wrfout_{dm}_{_D}" for dm in ("d01", "d02")}, 3600, _ADSV),
    ]
CASES += _ADS4
DATA.update({c[0]: "fp32par4_data.tar" for c in _ADS4})
