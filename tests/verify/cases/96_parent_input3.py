# SPDX-License-Identifier: GPL-3.0-or-later
"""Nests without an input file, third set: drop-in runs of WRF's own namelist.input (tests/verify/refs/parent_input3_refs.txt,
parent_input4_refs.txt), every variable of every frame of every domain at tolerance 0; the steps/ run (3 steps of domain 1,
a frame each) and 20 min.
  q3a, q3b, q3c  three domains: d02 / d03 / both without a file (d03 is interpolated from d02 as it is when d03 opens)
  qr4 ... qr15   ratios 4, 6, 7, 10, 13, 15; real*4 also of 11 and 12        qe  2 parent cells from the east and north edges
  qh   one domain, .false., HGT 10 m above the terrain of MUB / PHB: .true. gives another run
  qw3, qwm, qwa  domain 1 .false. with three domains / Morrison / the adaptive time step
  qu, qpb, qj    real*4 of 95_parent_input2.py's
  qi   sea ice under the nest                qun  one domain, Noah-MP, wrfbdy_d01 with other land-use attributes
  qssw em_quarter_ss without column physics (periodic, open): P_HYD_W of WRF's restart file at 2 h, phy_prep's of every step;
       qssw ends at 2 h (WRF_ALARM_ISRINGING_01 = 1 in the last step's file), qsswo at 2 h 20 min (0 at 2 h)
  qur  95's qu (wrfbdy_d01 with other land-use attributes) resumed at 10 min: the domains' restart files name different
       land-use data sets, and Noah's tables are those of the domain started last
  rni  a run resumed from WRF's restart files with no wrfinput file at all"""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = "U,V,W,PH,THM,T,MU,P,PB,PHB,MUB,QVAPOR,HGT,LU_INDEX,XLAND,TSLB,SMOIS,SH2O,TSK,ALBEDO"
_DOMS = {"qh": 1, "qun": 1, "q3a": 3, "q3b": 3, "q3c": 3, "qw3": 3}
_BOTH = ("q3a", "q3b", "q3c", "qr4", "qr6", "qr7", "qr10", "qe", "qh", "qw3")
_R8 = _BOTH + ("qr13", "qr15", "qwm", "qwa", "qi", "qun")
_R4 = _BOTH + ("qr11", "qr12", "qu", "qpb", "qj")


def _case(tag, fl, steps):
    run = f"{WR}/run_{tag.upper()}_{fl}" + ("/steps" if steps else "")
    n = _DOMS.get(tag, 2)
    build, fp = ("cpu_dp", "r8_fp64_cpu") if fl == "r8" else ("cpu_sp", "fp32_cpu")
    return (f"dropin_{tag}_{fp}" + ("" if steps else "_20m"), build, f"dropin:{run}", ["suite.require_vars=" + _V],
            {f"d{d:02d}": f"{run}/wrfout_d{d:02d}_{_D}" for d in range(1, n + 1)},
            # (real*4 of three domains: 3 steps of 20 s, as real_n3t20)
            (60 if fl == "r4" and n == 3 else 180) if steps else 1200,
            {f"d{d:02d}.{v}": 0.0 for d in range(1, n + 1) for v in _V.split(",")})


CASES = [_case(t, f, s) for f, ts in (("r8", _R8), ("r4", _R4)) for t in ts for s in (True, False)]
_R = f"{WR}/run_RNI_r8"
CASES.append(("dropin_rni_r8_fp64_cpu", "cpu_dp", f"dropin:{_R}", ["suite.require_vars=" + _V],
              {d: f"{_R}/wrfout_{d}_2026-10-12_00:40:00" for d in ("d01", "d02")}, 3600,
              {f"{d}.{v}": 0.0 for d in ("d01", "d02") for v in _V.split(",")}))
_U = f"{WR}/run_QUR_r8"
CASES.append(("dropin_qur_r8_fp64_cpu", "cpu_dp", f"dropin:{_U}",
              # WRF's history file is the one opened at the cold start: its attributes are the start's (wrfinput_d01's land
              # use); the resumed run's are compared in the wrfrst files
              ["suite.ignore_atts=START_DATE,MMINLU,ISWATER,ISICE,ISURBAN",
               "suite.require_vars=" + _V, "suite.wrfrst", "suite.after_restart", f"suite.dropin_namelist={WR}/run_QURR_r8"] +
              [f"suite.dropin_link={_U}/wrfrst_{d}_2026-10-12_00:10:00" for d in ("d01", "d02")],
              {d: f"{_U}/wrfout_{d}_{_D}" for d in ("d01", "d02")}, 1200,
              {f"{d}.{v}": 0.0 for d in ("d01", "d02") for v in _V.split(",")}))
for _t, _fl, _bc in (("qssw", "r8", []), ("qsswo", "r8", ["domain.bc_x=open", "domain.bc_y=open"]), ("qssw", "r4", [])):
    _r = f"{WR}/run_{_t.upper()}_{_fl}"
    _end = 8400 if _t == "qsswo" else 7200  # the WRF run's length: the alarms of its restart file depend on it
    CASES.append((f"ideal_{_t}_" + ("fp64_cpu" if _fl == "r8" else "fp32_cpu"), "cpu_dp" if _fl == "r8" else "cpu_sp",
                  "configs/wrf_quarter_ss.ini",
                  [f"case.sounding_file={_r}/input_sounding"] + _bc +
                  [f"run.run_time={_end}", f"output.out_interval={10 if _t == 'qsswo' else 50}", "output.diag_interval=50",
                   "restart.interval=7200", f"output.wrf_namelist={_r}/namelist.input",
                   "suite.wrfrst", "suite.require_vars=P_HYD_W,U,THM"] +
                  (["suite.ignore_atts=NTASKS_X,NTASKS_Y"] if _fl == "r4" else []),
                  f"{_r}/wrfout_d01_0001-01-01_00:00:00", _end, {"U": 0.0, "W": 0.0, "THM": 0.0, "PH": 0.0}))
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_20m")]
STATUS = []
DATA = {c[0]: "parent_input3_r4_data.tar" if c[1] == "cpu_sp" else "parent_input3_data.tar" for c in CASES}


def _like(tag, fl):
    base = {"qh": "p4", "qwm": "n3m", "qwa": "adn3", "qun": "p4"}.get(tag) or (
        "p01a" if _DOMS.get(tag, 2) == 2 else "n3t" if fl == "r8" else "n3t20")
    return f"real_{base}_" + ("r8_fp64_cpu" if fl == "r8" else "fp32_cpu")


# the suite case of each drop-in case's physics and domains, and the options its namelist.input changes
DROPIN_LIKE = {c[0]: _like(c[0].split("_")[1], "r4" if c[1] == "cpu_sp" else "r8") for c in CASES if c[0].startswith("dropin_")}
_SETS = {"qh": ["real.input_from_file=false"], "qw3": ["real.input_from_file=false"], "qwm": ["real.input_from_file=false"],
         "qwa": ["real.input_from_file=false"], "qpb": ["d02.phys_bl_pbl_physics=0"],
         "qun": ["phys.sf_surface_physics=4"]}
DROPIN_SETS = {c[0]: _SETS[t] for c in CASES if (t := c[0].split("_")[1]) in _SETS}

# THROWAWAY BRANCH: every case with its deliberate bug (CPPWRF_MUT): each must FAIL against WRF's files
def _bug(name):
    tag = name.split("_")[1]
    if name.startswith("real_p01") and name.endswith("_rst"):
        return "lag"
    return {"qr12": "round", "qu": "bdylu", "qz": "thm", "qt0": "lag", "qtp": "again" if name.endswith("_20m") else "plz",
            "qk": "frozen", "qpb": "nestpbl", "qcu": "nestcu", "qe": "edge", "qj": "edge", "qh": "d01file", "q3a": "again",
            "q3b": "late", "q3c": "late", "rni": "rst", "qur": "tables", "qi": "ice", "qun": "bdylu", "qssw": "phydw", "qsswo": "phydw"}.get(
                tag, "ratio" if tag.startswith("qr") else "base")


CASES = [tuple(c[:3]) + (list(c[3]) + [f"suite.env=CPPWRF_MUT={_bug(c[0])}"],) + tuple(c[4:]) for c in CASES]
