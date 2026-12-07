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
