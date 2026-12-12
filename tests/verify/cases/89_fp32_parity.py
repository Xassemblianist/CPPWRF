# SPDX-License-Identifier: GPL-3.0-or-later
"""CPU FP32 against WRF real*4, bit for bit, for option values that had FP64 cases only (each also a cuda_sp_id case,
cases/__init__.py), several per configuration; with them the FP32 builds accept these values
(data/verified_options.txt):
  QSS   WRF's em_quarter_ss supercell (ideal_case 2) initialised by the port of WRF real*4's ideal.exe: Kessler,
        diff_opt 1 / km_opt 1 with khdif = kvdif = 500, mix_full_fields, hybrid_opt 0, periodic x and y, damp_opt 3;
        2 h, history every 10 min (the namelist of the FP64 case ideal_quarter_ss_fp64_cpu);
  OPC   P4 with damp_opt 0, moist / scalar_adv_opt 3 (WENO), hypsometric_opt 1, o3input 0, ghg_input 0, use_mp_re
        0, isftcflx 2, iz0tlnd 2, kfeta_trigger 3, topo_wind 2, slope_rad / topo_shading with shadlen 50000,
        output_diagnostics 1 (auxhist3 every hour); radt 10, 6 h (past sunrise at 03:50 UTC), history every hour;
  OPD   P4 with damp_opt 1 (dampcoef 0.01), moist / scalar_adv_opt 0, the centered advection orders 6 / 4, cldovrlp
        0, p_lev_diags with total pressure (use_tot_or_hyd_p 1), extrapolation below the ground (extrap_below_grnd 2)
        and p_lev_missing -888 (auxhist23 every 10 min); 1 h;
  OPE   P4 with moist / scalar_adv_opt 4 (positive-definite WENO), icloud 0, isfflx 0; 1 h.
References: WRF v4.8.0 real*4 runs of the wrfref workflow (tests/verify/refs/fp32par1_refs.txt with
fp32par1_prep.sh; data fp32par1_data.tar): run_QSS_r4 on the wrfinput of WRF real*4's ideal.exe (base_QSSR4), the
others on run_P4_cpu_sp's real*4 inputs with the r4 build's RRTMG tables (base_CP4R4). run_NAME_r4/steps: 3 steps,
history every step; run_NAME_r4: the long run.
Part 2 (tests/verify/refs/fp32par2_refs.txt with fp32par2_prep.sh; data fp32par2_data.tar):
  QK2   QSS with diff_opt 2 / km_opt 2 (TKE), isfflx 0 with tke_heat_flux 0.05 / tke_drag_coefficient 0.0015,
        tke_adv_opt 0; 1 h;
  SQX / SQY / GRV / HIL   WRF's em_squall2d_x / em_squall2d_y (Kessler, TKE, damp_opt 2, open boundaries; 10 min),
        em_grav2d_x (15 min) and em_hill2d_x (1 h), each initialised by WRF real*4's ideal.exe with the namelist of
        its FP64 case;
  OPF   P4 (VAR_SSO = VAR**2) with momentum_adv_opt 3, top_lid, topo_wind 1, BMJ with bmj_rad_feedback, opt_thcnd 2,
        z_lev_diags (z_lev_missing at its default; auxhist22 every 10 min); 1 h;
  OPG   P4 with diff_opt 2 / km_opt 2, tke_adv_opt 2 (moist / scalar_adv_opt 2), Grell-Freitas clos_choice 1; 1 h;
  OPH   P4 with diff_opt 2 / km_opt 2, tke_adv_opt 4 (moist / scalar 3), mix_isotropic, moist / scalar /
        tke_mix2_off and _mix6_off with diff_6th_opt 2, Grell-Freitas clos_choice 4; 1 h;
  OPI   P4 with the Dudhia shortwave and swrad_scat 1.5 (radt 10), Grell-Freitas clos_choice 7; 6 h;
  OPJ   P4 with the QNSE surface layer and PBL (mfshconv 1), Grell-Freitas clos_choice 10; 1 h;
  RUC6 / PXR   P4 with RUC on 6 soil levels / Pleim-Xiu (surface layer, PBL, LSM) on 2, inputs from WRF real*4's
        real.exe; 1 h;
  X4OC-X4OH   X4 (part 1's Noah-MP base, radt 10) with dveg 1 / 3 / 6 / 7 / 8 / 9 and opt_btr 3, opt_rad 2, opt_rsf 3 /
        4, opt_runsrf / opt_runsub 2 / 6 / 7, opt_scf 2, opt_snf 3 / 5, opt_tksno 2-5, opt_compact 1, opt_wetland
        1 (X4OD's reference also ran opt_gla 2, inert there: no glacier cells), soiltstep 180; 6 h;
  MYO3 / MYO4   MYNN with bl_mynn_cloudpdf -1 / -2, sf_mynn_sfcflux_land 1, sf_mynn_sfcflux_water 0 / 2; 1 h;
  OML2 / PWP2 / LK2   the ocean mixed layer with oml_hml0 / oml_gamma / oml_relaxation_time (and isftcflx 1), PWP
        with 20 levels and omdt 3, the lake model with lakedepth_default 10; 1 h;
  OBX / OBY / OBZ   observation nudging with the options of the FP64 cases OB2 / OB3 / OB4; 1 h;
  FDX / FDY   grid and surface nudging (SF1) with fgdt 2 / fgdtzero 1, and with guv = gt = gq = 0, gfdda_end_h 1,
        ramping with dtramp_min -30 (1 h / 100 min);
  P4D6C / G3L   P4 with WDM6 and ccn_conc 3e8; with Grell-3D, cugd_avedx 3 and lightning_option 11; 1 h;
  LT1 / LT1B / LT2   P4 with do_radar_ref 1 (WSM6) and lightning_option 1 (defaults), 1 with iccg_method 2 and the
        IC:CG / rate / timing options, and 2; LT3: P6 (Morrison, no cumulus, no radiation) with lightning_option 3 (LPI);
        1 h;
  PXM   PXR with pxlsm_modis_veg 1; 1 h.
FP32NOMINAL (tests/verify/refs/fp32nominal_refs.txt with fp32par2_prep.sh; data fp32nominal_data.tar): values whose
rows had come from cases that never reached their code (tools/verified_options.py ACTS_WHEN / DATA_ACTIVE):
  OPK / OPL   P4D6C (WDM6: QNN, QNC, QNR are WRF scalars) with diff_6th_opt 2 and scalar_mix2_off / scalar_mix6_off
        (OPH's WSM6 has no scalars); 1 h;
  OBW   OBX with the PBL nudged (obs_no_pbl_nudge_* 0): obs_sfc_scheme_vert 1, obs_sfcfact, obs_dpsmx act; 1 h;
  OBV   OBY with obs_nudgezmax 500 (OBY's 2000 m is above every PBL top of its run: the cap never acts); 1 h.
Part 3 (tests/verify/refs/fp32par3_refs.txt with fp32par3_prep.sh; data fp32par3_data.tar): the last values with
FP64 cases only (the moving nests' MV2 / VX2 in FP32 are in 62_nest_move.py / 63_nest_vortex.py):
  SLAB0 / KTOFD / AER3   P4 in daylight (06 UTC, inputs from WRF real*4's real.exe): the 5-layer thermal diffusion
        LSM (WRF ran ifsnow 0, inert without snow cover: the case runs the default 1 and ifsnow 0 stays unproven);
        sfclayrev with kim_tofd; the aerosol-aware Thompson (mp_physics 28) with aer_opt 3; 1 h;
  U4L   U4 with use_wudapt_lcz 1 (URBPARM_LCZ.TBL); 1 h;
  X4GL  X4 with 60 glacier cells (the highest land points set to ISICE, soil category 16) and opt_gla 2; 1 h;
  OBN   N3 with observation nudging on both domains, d02 with obs_twindo 0 (domain 1's window); 1 h.

CASES: see tests/verify/cases/__init__.py."""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = ("U", "V", "W", "PH", "MU", "THM", "QV")
_MP = ("QCLOUD", "QRAIN", "QICE", "QSNOW", "QGRAUP")
_SFC = ("TSK", "HFX", "LH", "PBLH")
_1H = ["run.run_time=3600", "output.out_interval=10", "output.diag_interval=10"]
_6H = ["run.run_time=21600", "output.out_interval=60", "output.diag_interval=60"]
_P4 = "configs/real_p4_r8.ini"

_OPC = ["phys.radt=10", "dyn.damp_opt=0", "dyn.moist_adv_opt=3", "dyn.scalar_adv_opt=3", "dyn.hypsometric_opt=1",
        "phys.o3input=0", "phys.ghg_input=0", "phys.use_mp_re=0", "phys.isftcflx=2", "phys.iz0tlnd=2",
        "phys.kfeta_trigger=3", "phys.topo_wind=2", "phys.slope_rad=1", "phys.topo_shading=1", "phys.shadlen=50000",
        "phys.output_diagnostics=1", "phys.auxhist3_interval=60", "output.auxhist3=true"]
_OPD = ["dyn.damp_opt=1", "dyn.dampcoef=0.01", "dyn.moist_adv_opt=0", "dyn.scalar_adv_opt=0", "dyn.h_adv_order=6",
        "dyn.v_adv_order=4", "phys.cldovrlp=0", "diags.p_lev_diags=1",
        "diags.press_levels=101000,95000,85000,60000,40000,10000", "diags.use_tot_or_hyd_p=1",
        "diags.extrap_below_grnd=2", "diags.p_lev_missing=-888", "output.auxhist23=true", "output.auxhist23_interval=10"]
_OPE = ["dyn.moist_adv_opt=4", "dyn.scalar_adv_opt=4", "phys.icloud=0", "phys.isfflx=0"]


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
for _tag, _ref, _sets, _var, _long in (
        ("opc", "OPC", _OPC, _V + _MP + _SFC + ("RAINC", "RAINNC", "GLW", "SWDOWN"), _6H),
        ("opd", "OPD", _OPD, _V + _MP + _SFC + ("RAINC", "RAINNC"), _1H),
        ("ope", "OPE", _OPE, _V + _MP + ("TSK", "HFX", "PBLH", "RAINC", "RAINNC", "CLDFRA"), _1H)):
    CASES += _one(_tag, _ref, _P4, _sets, _var, _long, 21600 if _long is _6H else 3600, "6h" if _long is _6H else "1h")

# QSS: the ideal supercell (the FP64 case's configuration; the sounding is the one WRF real*4's ideal.exe read).
# NTASKS_X / NTASKS_Y: the r4 reference is from WRF's dmpar build (1 x 1 tasks), CPPWRF's ideal history writes the
# serial ideal build's -1 that the FP64 ideal references (r8, serial) carry; they describe the build, not the run.
_QR = f"{WR}/run_QSS_r4"
_QA = "suite.ignore_atts=NTASKS_X,NTASKS_Y"
_QV = {v: 0.0 for v in ("U", "V", "W", "PH", "MU", "P", "THM", "QV", "QCLOUD", "QRAIN", "RAINNC")}
CASES += [
    ("ideal_quarter_ss_fp32_cpu", "cpu_sp", "configs/wrf_quarter_ss.ini",
     [f"case.sounding_file={_QR}/steps/input_sounding", "run.run_time=36", "output.out_interval=1",
      "output.diag_interval=1", _QA],
     f"{_QR}/steps/wrfout_d01_0001-01-01_00:00:00", 36, _QV),
    ("ideal_quarter_ss_fp32_cpu_2h", "cpu_sp", "configs/wrf_quarter_ss.ini",
     [f"case.sounding_file={_QR}/input_sounding", "run.run_time=7200", "output.out_interval=50",
      "output.diag_interval=50", _QA],
     f"{_QR}/wrfout_d01_0001-01-01_00:00:00", 7200, _QV),
]

DATA = {c[0]: "fp32par1_data.tar" for c in CASES}

# Part 2
_LND = _SFC + ("T2", "SMOIS", "TSLB", "SWDOWN", "GLW")
_6HS = ["run.run_time=21600", "output.out_interval=60", "output.diag_interval=60"]
_OPF = ["dyn.momentum_adv_opt=3", "dyn.top_lid=true", "phys.topo_wind=1", "phys.cu_physics=2",
        "phys.bmj_rad_feedback=true", "phys.opt_thcnd=2", "diags.z_lev_diags=1",
        "diags.z_levels=250,500,1000,2000,5000,10000", "output.auxhist22=true", "output.auxhist22_interval=10"]
_OPG = ["dyn.diff_opt=2", "dyn.km_opt=2", "dyn.moist_adv_opt=2", "dyn.scalar_adv_opt=2", "dyn.tke_adv_opt=2",
        "phys.cu_physics=3", "phys.clos_choice=1"]
_OPH = ["dyn.diff_opt=2", "dyn.km_opt=2", "dyn.moist_adv_opt=3", "dyn.scalar_adv_opt=3", "dyn.tke_adv_opt=4",
        "dyn.mix_isotropic=1", "dyn.moist_mix2_off=true", "dyn.scalar_mix2_off=true", "dyn.tke_mix2_off=true",
        "dyn.diff_6th_opt=2", "dyn.diff_6th_factor=0.12", "dyn.moist_mix6_off=true", "dyn.scalar_mix6_off=true",
        "dyn.tke_mix6_off=true", "phys.cu_physics=3", "phys.clos_choice=4"]
_OPI = ["phys.ra_sw_physics=1", "phys.swrad_scat=1.5", "phys.radt=10", "phys.cu_physics=3", "phys.clos_choice=7"]
_OPJ = ["phys.sf_sfclay_physics=4", "phys.bl_pbl_physics=4", "phys.cu_physics=3", "phys.clos_choice=10"]
_RUC6 = ["phys.sf_surface_physics=3", "phys.num_soil_layers=6"]
_PXR = ["phys.sf_sfclay_physics=7", "phys.bl_pbl_physics=7", "phys.sf_surface_physics=7", "phys.num_soil_layers=2"]
_X4 = {"X4OC": ["phys.dveg=1", "phys.opt_btr=3", "phys.opt_rad=2", "phys.opt_rsf=3", "phys.opt_runsrf=2",
                "phys.opt_runsub=2", "phys.opt_scf=2", "phys.opt_snf=3", "phys.opt_tksno=2", "phys.opt_compact=1"],
       # (run_X4OD_r4 ran opt_gla 2, which acts only at glacier cells, IVGTYP == ISICE: X4's domain has none, so the
       # case runs the default opt_gla 1 with the same outputs and opt_gla 2 stays unproven in the FP32 builds,
       # tools/verified_options.py DATA_ACTIVE; the reference's global attribute OPT_GLA = 2 aside)
       # X4OD / X4OE (opt_runsub 6 / 7) and LT1B (iccg_method 2) run values with no code path of their own (opt_runsub
       # 3's branch, iccg_method 0's formula): unproven (tools/verified_options.py DATA_ACTIVE), so the cases set
       # cppwrf.allow_unverified
       "X4OD": ["cppwrf.allow_unverified=true", "suite.ignore_atts=OPT_GLA", "phys.dveg=3", "phys.opt_rsf=4", "phys.opt_runsrf=6", "phys.opt_runsub=6", "phys.opt_snf=5",
                "phys.opt_tksno=3", "phys.opt_wetland=1"],
       "X4OE": ["cppwrf.allow_unverified=true", "phys.dveg=6", "phys.opt_runsrf=7", "phys.opt_runsub=7", "phys.opt_tksno=4", "phys.soiltstep=180"],
       "X4OF": ["phys.dveg=7", "phys.opt_tksno=5"],
       "X4OG": ["phys.dveg=8"],
       "X4OH": ["phys.dveg=9"]}
_MY = _V + _MP + ("QNICE", "QNRAIN", "QKE") + _SFC
_OCN = _V + ("TSK", "HFX", "LH", "T2", "Q2", "UST", "TML", "HML", "HUML", "HVML")
_OB1 = "configs/real_ob1_r8.ini"
_P2 = []
for _tag, _ref, _cfg, _sets, _var, _long in (
        ("opf", "OPF", _P4, _OPF, _V + _MP + _SFC + ("RAINC", "RAINNC", "TSLB", "SMOIS"), _1H),
        ("opg", "OPG", _P4, _OPG, _V + _MP + _SFC + ("RAINC", "RAINNC", "TKE"), _1H),
        ("oph", "OPH", _P4, _OPH, _V + _MP + _SFC + ("RAINC", "RAINNC", "TKE"), _1H),
        ("opi", "OPI", _P4, _OPI, _V + _MP + _SFC + ("RAINC", "RAINNC", "GLW", "SWDOWN"), _6HS),
        ("opj", "OPJ", _P4, _OPJ, _V + _MP + _SFC + ("RAINC", "RAINNC"), _1H),
        ("ruc6", "RUC6", _P4, _RUC6, _V + _MP + _LND, _1H),
        ("pxr", "PXR", _P4, _PXR, _V + _MP + _LND, _1H),
        *((_r.lower(), _r, "configs/real_nmp4_r8.ini", _s, _V + _MP + _LND, _6HS) for _r, _s in _X4.items()),
        ("p4d6c", "P4D6C", "configs/real_p4d6c_r8.ini", [], _V + _MP + ("QNCCN", "QNCLOUD", "QNRAIN", "RAINNC") + _SFC, _1H),
        ("g3l", "G3L", _P4, ["phys.cu_physics=5", "phys.cugd_avedx=3", "phys.lightning_option=11"],
         _V + _MP + _SFC + ("RAINC", "RAINNC", "IC_FLASHCOUNT", "CG_FLASHCOUNT"), _1H),
        *((_t.lower(), _t, _P4, ["phys.do_radar_ref=1"] + _s,
           _V + _MP + _SFC + ("RAINNC", "REFL_10CM", "IC_FLASHCOUNT", "CG_FLASHCOUNT"), _1H) for _t, _s in (
            ("LT1", ["phys.lightning_option=1"]),
            ("LT1B", ["cppwrf.allow_unverified=true", "phys.lightning_option=1", "phys.iccg_method=2", "phys.iccg_prescribed_num=2.",
                      "phys.iccg_prescribed_den=3.", "phys.flashrate_factor=0.5", "phys.lightning_dt=120.",
                      "phys.lightning_start_seconds=300."]),
            ("LT2", ["phys.lightning_option=2"]))),
        ("lt3", "LT3", "configs/real_p6_r8.ini", ["phys.lightning_option=3"],
         _V + _MP + ("QNICE", "QNRAIN", "RAINNC", "IC_FLASHCOUNT", "CG_FLASHCOUNT"), _1H),
        ("pxm", "PXM", _P4, _PXR + ["phys.pxlsm_modis_veg=1"], _V + _MP + _LND, _1H),
        ("myo3", "MYO3", "configs/real_mynn_r8.ini",
         ["phys.bl_mynn_cloudpdf=-1", "phys.sf_mynn_sfcflux_land=1", "phys.sf_mynn_sfcflux_water=0"], _MY, _1H),
        ("myo4", "MYO4", "configs/real_mynn_r8.ini", ["phys.bl_mynn_cloudpdf=-2", "phys.sf_mynn_sfcflux_water=2"],
         _MY, _1H),
        ("oml2", "OML2", "configs/real_oml1_r8.ini",
         ["phys.isftcflx=1", "phys.oml_hml0=20", "phys.oml_gamma=0.2", "phys.oml_relaxation_time=3600"], _OCN, _1H),
        ("pwp2", "PWP2L", "configs/real_pwp1_r8.ini", ["phys.isftcflx=1", "phys.omdt=3", "phys.ocean_levels=20"],
         _OCN + ("OM_TMP", "OM_S", "OM_U", "OM_V", "OM_ML"), _1H),
        ("lk2", "LK2", "configs/real_lk1_r8.ini", ["phys.lakedepth_default=10"],
         _V + _SFC + ("T2", "Q2", "T_LAKE3D", "T_SOISNO3D", "LAKE_ICEFRAC3D"), _1H),
        ("obx", "OBX", _OB1, ["fdda.obs_ionf=1", "fdda.obs_sfc_scheme_horiz=1", "fdda.obs_sfc_scheme_vert=1",
                              "fdda.obs_no_pbl_nudge_uv=1", "fdda.obs_no_pbl_nudge_t=1", "fdda.obs_no_pbl_nudge_q=1",
                              "fdda.obs_scl_neg_qv_innov=1", "fdda.obs_sfcfact=1.5", "fdda.obs_sfcfacr=0.8",
                              "fdda.obs_dpsmx=5", "fdda.obs_max_sndng_gap=10"], _V + _MP, _1H),
        ("oby", "OBY", _OB1, ["fdda.fdda_end=60", "fdda.obs_coef_wind=4.E-4", "fdda.obs_coef_temp=8.E-4",
                              "fdda.obs_coef_mois=1.E-3", "fdda.obs_rinxy=150", "fdda.obs_twindo=1.0", "fdda.obs_ionf=3",
                              "fdda.obs_idynin=1", "fdda.obs_dtramp=30", "fdda.obs_scl_neg_qv_innov=1",
                              "fdda.obs_nudgezfullr1_uv=-4900", "fdda.obs_nudgezrampr1_t=-4800",
                              "fdda.obs_nudgezfullr1_q=0", "fdda.obs_nudgezfullmin=0", "fdda.obs_nudgezmax=2000"],
         _V + _MP, _1H),
        ("obz", "OBZ", _OB1, ["fdda.obs_nudge_temp=0", "fdda.obs_coef_temp=0", "fdda.obs_nudge_mois=0",
                              "fdda.obs_coef_mois=0", "fdda.obs_coef_wind=1.E-3", "fdda.obs_rinxy=300",
                              "fdda.obs_twindo=0.5", "fdda.obs_ionf=1", "fdda.obs_sfc_scheme_horiz=1",
                              "fdda.obs_sfcfacr=2"], _V + _MP, _1H)):
    _P2 += _one(_tag, _ref, _cfg, _sets, _var, _long, 21600 if _long is _6HS else 3600,
                "6h" if _long is _6HS else "1h")
# FDX / FDY: drop-in runs of the references' namelists (as the SF1 cases), grid nudging's diagnostics compared too;
# DROPIN_LIKE / DROPIN_SETS: SF1's FP64 configuration and the options the references add to it
_FDS = {"fdx": ["fdda.fgdt=2", "fdda.fgdtzero=1"],
        "fdy": ["fdda.guv=0", "fdda.gt=0", "fdda.gq=0", "fdda.gfdda_end_h=1", "fdda.sgfdda_end_h=1",
                "fdda.if_ramping=1", "fdda.dtramp_min=-30"]}
_FV = {v: 0.0 for v in _V + ("HFX_FDDA",)}
for _tag, _ref, _t, _sfx in (("fdx", "FDX", 3600, "1h"), ("fdy", "FDY", 6000, "100m")):
    _run = f"{WR}/run_{_ref}_r4"
    _P2 += [(f"real_{_tag}_fp32_cpu", "cpu_sp", f"dropin:{_run}/steps", [], f"{_run}/steps/wrfout_d01_{_D}", 180, _FV),
            (f"real_{_tag}_fp32_cpu_{_sfx}", "cpu_sp", f"dropin:{_run}", [], f"{_run}/wrfout_d01_{_D}", _t, _FV)]
# the idealized cases: the sounding WRF real*4's ideal.exe read (the run directory's input_sounding), NTASKS_X /
# NTASKS_Y aside (as QSS)
_I = {"QK2": ("configs/wrf_quarter_ss.ini", 12, 3600, 600, ["dyn.diff_opt=2", "dyn.km_opt=2", "phys.isfflx=0",
                                                          "dyn.tke_heat_flux=0.05", "dyn.tke_drag_coefficient=0.0015",
                                                          "dyn.tke_adv_opt=0"],
              ("U", "V", "W", "PH", "MU", "P", "THM", "QV", "QCLOUD", "QRAIN", "RAINNC")),
      "SQX": ("configs/wrf_squall2d_x.ini", 3, 600, 60, [], ("U", "W", "PH", "MU", "P", "THM", "QV", "QCLOUD", "QRAIN")),
      "SQY": ("configs/wrf_squall2d_y.ini", 3, 600, 60, [],
              ("U", "V", "W", "PH", "MU", "P", "THM", "QV", "QCLOUD", "QRAIN")),
      "GRV": ("configs/wrf_grav2d_x.ini", 1, 900, 300, [], ("U", "W", "PH", "MU", "P", "THM")),
      "HIL": ("configs/wrf_hill2d_x.ini", 20, 3600, 600, [], ("U", "W", "PH", "MU", "P", "THM"))}
_ICASE = {"QK2": "quarter_ss_k2", "SQX": "squall2d_x", "SQY": "squall2d_y", "GRV": "grav2d_x", "HIL": "hill2d_x"}
for _ref, (_cfg, _dt, _t, _h, _sets, _var) in _I.items():
    _run = f"{WR}/run_{_ref}_r4"
    _n = f"ideal_{_ICASE[_ref]}_fp32_cpu"
    _sfx = f"{_t // 60}m" if _t < 3600 else f"{_t // 3600}h"
    _P2 += [(_n, "cpu_sp", _cfg, [f"case.sounding_file={_run}/steps/input_sounding", f"run.run_time={3 * _dt}",
                                  "output.out_interval=1", "output.diag_interval=1", _QA] + _sets,
             f"{_run}/steps/wrfout_d01_0001-01-01_00:00:00", 3 * _dt, {v: 0.0 for v in _var}),
            (f"{_n}_{_sfx}", "cpu_sp", _cfg, [f"case.sounding_file={_run}/input_sounding", f"run.run_time={_t}",
                                             f"output.out_interval={_h // _dt}", f"output.diag_interval={_h // _dt}",
                                             _QA] + _sets,
             f"{_run}/wrfout_d01_0001-01-01_00:00:00", _t, {v: 0.0 for v in _var})]
CASES += _P2
DATA.update({c[0]: "fp32par2_data.tar" for c in _P2})
# PWP2: run_PWP2L_r4, WRF real*4's real.exe with 20 ocean levels (fp32par2_refs.txt; run_PWP2_r4 of fp32par2_data.tar
# ran wrf.exe with ocean_levels 20 on PWP1_r4's 30-level wrfinput and is not used)
DATA.update({c[0]: "fp32par2pwp_data.tar" for c in _P2 if c[0].startswith("real_pwp2_")})
DROPIN_LIKE = {c[0]: "real_sf1_r8_fp64_cpu" for c in _P2 if c[0].startswith(("real_fdx", "real_fdy"))}
DROPIN_SETS = {n: _FDS[n[len("real_"):len("real_fdx")]] for n in DROPIN_LIKE}

# FP32NOMINAL: the scalars' mix switches on WDM6, the surface observations with the PBL nudged, the VIH cap reached
_D6 = ["dyn.diff_6th_opt=2", "dyn.diff_6th_factor=0.12"]
_D6V = _V + _MP + ("QNCCN", "QNCLOUD", "QNRAIN", "RAINNC") + _SFC
_OBXS = ["fdda.obs_ionf=1", "fdda.obs_sfc_scheme_horiz=1", "fdda.obs_sfc_scheme_vert=1", "fdda.obs_scl_neg_qv_innov=1",
         "fdda.obs_sfcfact=1.5", "fdda.obs_sfcfacr=0.8", "fdda.obs_dpsmx=5", "fdda.obs_max_sndng_gap=10"]
_OBYS = ["fdda.fdda_end=60", "fdda.obs_coef_wind=4.E-4", "fdda.obs_coef_temp=8.E-4", "fdda.obs_coef_mois=1.E-3",
         "fdda.obs_rinxy=150", "fdda.obs_twindo=1.0", "fdda.obs_ionf=3", "fdda.obs_idynin=1", "fdda.obs_dtramp=30",
         "fdda.obs_scl_neg_qv_innov=1", "fdda.obs_nudgezfullr1_uv=-4900", "fdda.obs_nudgezrampr1_t=-4800",
         "fdda.obs_nudgezfullr1_q=0", "fdda.obs_nudgezfullmin=0", "fdda.obs_nudgezmax=500"]
_P3 = []
for _tag, _ref, _cfg, _sets, _var in (
        ("opk", "OPK", "configs/real_p4d6c_r8.ini", _D6 + ["dyn.scalar_mix2_off=true"], _D6V),
        ("opl", "OPL", "configs/real_p4d6c_r8.ini", _D6 + ["dyn.scalar_mix6_off=true"], _D6V),
        ("obw", "OBW", _OB1, _OBXS, _V + _MP),
        ("obv", "OBV", _OB1, _OBYS, _V + _MP)):
    _P3 += _one(_tag, _ref, _cfg, _sets, _var, _1H, 3600, "1h")
CASES += _P3
DATA.update({c[0]: "fp32nominal_data.tar" for c in _P3})

# Part 3 (tests/verify/refs/fp32par3_refs.txt with fp32par3_prep.sh; data fp32par3_data.tar): the last option values
# that had FP64 cases only
_D06 = "2026-10-12_06:00:00"
_P3B = []
for _tag, _ref, _cfg, _sets, _var, _date in (
        # in daylight (06 UTC, WRF real*4's real.exe on run_P4_r8's met_em files)
        # SLAB0: the slab with the default ifsnow 1. WRF real*4 ran ifsnow 0, which acts only under snow cover
        # (SNOWC > 0) and the input has none (SNOW < 10 kg m-2 everywhere: real.exe's SNOWC 0): the same outputs, ifsnow
        # 0 stays unproven in FP32 (tools/verified_options.py DATA_ACTIVE; GitLab 3175622699: a model without ifsnow
        # 0 passed this case)
        ("slab0", "SLAB0", "configs/real_slab0_r8.ini", ["suite.namelist_waive=phys.ifsnow", "phys.ifsnow=1"], _V + _MP + _SFC + ("UST", "RAINC", "RAINNC", "TSLB",
                                                                             "SWDOWN", "GLW"), _D06),
        ("ktofd", "KTOFD", "configs/real_ktofd_r8.ini", [], _V + _MP + _SFC + ("UST", "ZNT", "SWDOWN"), _D06),
        # AER3: aer_opt 3 stays unproven in FP32 (a mutant halving gt_aod's shortwave AOD passes it, GitLab
        # 3176095261: tools/verified_options.py DATA_INERT); the case runs it with cppwrf.allow_unverified
        ("aer3", "AER3", "configs/real_aer3_r8d8.ini", ["cppwrf.allow_unverified=true"],
         _V + ("QCLOUD", "QRAIN", "QICE", "QNWFA", "QNIFA", "CLDFRA", "SWDOWN", "GLW", "TSK", "HFX", "RAINNC",
               "TAOD5502D"), _D06),
        ("u4l", "U4L", "configs/real_p4ul_r8.ini", [],
         _V + ("QCLOUD", "QRAIN", "TSK", "HFX", "LH", "T2", "U10", "RAINNC"), _D),
        # glacier cells (base_CX4GL) with opt_gla 2, which stays unproven in FP32: the cells sit under snow below
        # freezing and no opt_gla 2 branch is taken (tools/verified_options.py DATA_ACTIVE); run with
        # cppwrf.allow_unverified (opt_gla 1 differs by a 1-ULP LH round trip, GitLab 3176095261)
        ("x4gl", "X4GL", "configs/real_nmp4_r8.ini", ["phys.opt_gla=2", "cppwrf.allow_unverified=true"], _V + _MP + _LND + ("SNOW", "SNOWH"), _D)):
    _run = f"{WR}/run_{_ref}_r4"
    _tl = {v: 0.0 for v in _var}
    _P3B += [
        (f"real_{_tag}_fp32_cpu", "cpu_sp", _cfg, _sets + [f"real.dir={_run}/steps", "run.run_time=180",
                                                         "output.out_interval=1", "output.diag_interval=1"],
         f"{_run}/steps/wrfout_d01_{_date}", 180, _tl),
        (f"real_{_tag}_fp32_cpu_1h", "cpu_sp", _cfg, _sets + [f"real.dir={_run}"] + _1H,
         f"{_run}/wrfout_d01_{_date}", 3600, _tl),
    ]
# OBN: N3 with observation nudging on both domains, d02's obs_twindo 0 (domain 1's window)
_ON = f"{WR}/run_OBN_r4"
_ONV = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in ("U", "V", "W", "PH", "MU", "THM", "QV", "QCLOUD", "QRAIN")}
_P3B += [
    ("real_obn_fp32_cpu", "cpu_sp", "configs/real_obn_r8.ini", [f"real.dir={_ON}/steps", f"phys.table_dir={_ON}/steps"],
     {d: f"{_ON}/steps/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180, _ONV),
    ("real_obn_fp32_cpu_1h", "cpu_sp", "configs/real_obn_r8.ini",
     [f"real.dir={_ON}", f"phys.table_dir={_ON}", "run.run_time=3600", "output.out_interval=10",
      "output.diag_interval=10", "d02.out_interval=30", "d02.diag_interval=30"],
     {d: f"{_ON}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _ONV),
]
CASES += _P3B
DATA.update({c[0]: "fp32par3_data.tar" for c in _P3B})

# Part 4 (tests/verify/refs/fp32par4_refs.txt with fp32par4_prep.sh; data fp32par4_data.tar): cases that reach option
# values the earlier cases ran without reaching their code (RULES 15: a mutant of the value fails the case;
# tools/verified_options.py ACTS_WHEN / DATA_ACTIVE)
#   OPDM  OPD with extrap_below_grnd 1: p_lev_missing -888 below the ground (OPD extrapolates there);
#   TSA0 / TSA3 / TSA4  P4 with Thompson (mp_physics 8: QNICE / QNRAIN are WRF scalars), moist_adv_opt 1 and
#         scalar_adv_opt 0 / 3 / 4 (OPC / OPD / OPE have WSM6: no scalars);
#   N2S0  N1 with two-way feedback and smooth_option 0 (N1's feedback 0 never reaches the smoother); smooth_option 0
#         stays unproven (no mutant has failed N2S0 on its results: GitLab 3184048343's stopped at the run-wide
#         check), so N2S0 runs it with cppwrf.allow_unverified.
_P4B = []
for _tag, _ref, _cfg, _sets, _var in (
        ("opdm", "OPDM", _P4, [s.replace("extrap_below_grnd=2", "extrap_below_grnd=1") for s in _OPD],
         _V + _MP + _SFC + ("RAINC", "RAINNC")),
        *((f"tsa{n}", f"TSA{n}", _P4, ["phys.mp_physics=8", "moist.species=qv,qc,qr,qi,qs,qg,qni,qnr",
                                         "dyn.moist_adv_opt=1", f"dyn.scalar_adv_opt={n}"],
           _V + _MP + ("QNICE", "QNRAIN", "RAINNC")) for n in (0, 3, 4))):
    _P4B += _one(_tag, _ref, _cfg, _sets, _var, _1H, 3600, "1h")
_NS = f"{WR}/run_N2S0_r4"
_NSV = {f"{d}.{x}": 0.0 for d in ("d01", "d02") for x in ("U", "V", "W", "PH", "MU", "THM", "QV")}
_P4B += [
    ("real_n2s0_fp32_cpu", "cpu_sp", "configs/real_n1_steps.ini",
     # the steps reference writes d02 every 60 s (history_interval_s 60, d02 dt 20 s): every 3 d02 steps
     [f"real.dir={_NS}/steps", "domains.feedback=1", "domains.smooth_option=0", "d02.out_interval=3",
      "d02.diag_interval=3", "cppwrf.allow_unverified=true"],
     {d: f"{_NS}/steps/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 180, _NSV),
    ("real_n2s0_fp32_cpu_1h", "cpu_sp", "configs/real_n1.ini",
     [f"real.dir={_NS}", "domains.feedback=1", "domains.smooth_option=0", "cppwrf.allow_unverified=true"],
     {d: f"{_NS}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 3600, _NSV),
]
CASES += _P4B
DATA.update({c[0]: "fp32par4_data.tar" for c in _P4B})
