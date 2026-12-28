# SPDX-License-Identifier: GPL-3.0-or-later
"""Nests without an input file, second set, and the start of three domains: drop-in runs of WRF's own namelist.input
(tests/verify/refs/parent_input2_refs.txt), every variable of every frame of every domain at tolerance 0; the steps/ run
(3 steps of domain 1, a frame each) and 20 min.
  qs   one domain, no input_from_file entry (.false.)       qw   .false., .true. with both files
  qr5 ... qr12  a nest without a file at ratio 5 ... 12     qj   the same at parent cell (4, 3)
  qu   USGS input without ISWATER / ISICE / ISURBAN, the boundary file with MODIS's: domain 1's physics takes the latter
  qk   frozen soil    qz   fine_input_stream = 2 with THM = 0 at the corner WRF tests
  qcu, qpb  the nest without cumulus / without PBL          qt0, qtp  three ordinary domains: one-way; p_lev_diags (its auxhist23 files:
       d02's first frame reads the state of its second start, when d03 opens; 1.8.6 did not)"""
from cases.common import WR  # noqa: F401

_D = "2026-10-12_00:00:00"
_V = "U,V,W,PH,THM,T,MU,P,PB,PHB,MUB,QVAPOR,HGT,LU_INDEX,XLAND,TSLB,SMOIS,SH2O,TSK,ALBEDO"
_START = "P_HYD_W,P_HYD,ALB,AL,ALT,T_INIT,XICEM"  # written through iof.txt, except by the three-domain runs
_DOMS = {"qs": 1, "qt0": 3, "qtp": 3}
_ONLY_R8 = ("qr11", "qr12", "qu", "qpb", "qj")  # no real*4 reference
_Q = ("qs", "qw", "qr5", "qr8", "qr9", "qk", "qz", "qcu", "qt0", "qtp") + _ONLY_R8


def _case(tag, fl, steps):
    run = f"{WR}/run_{tag.upper()}_{fl}" + ("/steps" if steps else "")
    n = _DOMS.get(tag, 2)
    req = _V + ("," + _START if n < 3 else "")
    build, fp = ("cpu_dp", "r8_fp64_cpu") if fl == "r8" else ("cpu_sp", "fp32_cpu")
    return (f"dropin_{tag}_{fp}" + ("" if steps else "_20m"), build, f"dropin:{run}",
            ["suite.require_vars=" + req] +
            (["output.auxhist23=true"] if tag == "qtp" else []),
            {f"d{d:02d}": f"{run}/wrfout_d{d:02d}_{_D}" for d in range(1, n + 1)},
            # (real*4 of qt0 and qtp: 3 steps of 20 s, as real_n3t20)
            (60 if fl == "r4" and tag in ("qt0", "qtp") else 180) if steps else 1200,
            {f"d{d:02d}.{v}": 0.0 for d in range(1, n + 1) for v in req.split(",")})


CASES = [_case(t, f, s) for f in ("r8", "r4") for t in _Q if f == "r8" or t not in _ONLY_R8 for s in (True, False)]
CASES += [(c[0].replace("_fp64_cpu", "_fp64_cuda"), "cuda_dp") + tuple(c[2:]) for c in list(CASES)
          if c[1] == "cpu_dp" and not c[0].endswith("_20m")]
STATUS = []
DATA = {c[0]: "parent_input2_r4_data.tar" if c[1] == "cpu_sp" else "parent_input2_data.tar" for c in CASES}


def _like(tag, fl):
    base = {"qs": "p4", "qw": "n3", "qz": "n3", "qt0": "n3t" if fl == "r8" else "n3t20",
            "qtp": "n3t" if fl == "r8" else "n3t20"}.get(tag, "p01a")
    return f"real_{base}_" + ("r8_fp64_cpu" if fl == "r8" else "fp32_cpu")


# the suite case of each drop-in case's physics and domains, and the options its namelist.input changes
DROPIN_LIKE = {c[0]: _like(c[0].split("_")[1], "r4" if c[1] == "cpu_sp" else "r8") for c in CASES}
_SETS = {"qs": ["real.input_from_file=false"], "qw": ["real.input_from_file=false"], "qcu": ["d02.phys_cu_physics=0"],
         "qpb": ["d02.phys_bl_pbl_physics=0"], "qt0": ["domains.feedback=0"],
         "qtp": ["diags.p_lev_diags=1", "diags.press_levels=85000,70000,50000"]}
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
