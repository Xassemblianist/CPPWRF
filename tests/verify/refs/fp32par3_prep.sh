# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 parity references, part 3 (tests/verify/refs/fp32par3_refs.txt, dispatch 1), run in
# /w/wrf_runs. BASES (set by a line before this script in the dispatch's prep) names the bases; every base holds
# copies (cp -L) of its files with the r4 build's RRTM / RRTMG tables and without the -r8 builds' tables (as
# tests/verify/refs/fp32par2_prep.sh):
#   P4:   base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar) with WRF's CCN_ACTIVATE.BIN (the
#         aerosol-aware Thompson's activation table, which run_P4_cpu_sp lacks)
#   N3:   base_CN3R4 = run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar; it has no RRTMG tables of its own)
#   U4:   base_CU4R4 = run_U4_r4 (U4's real*4 inputs, v17fp32lu_data.tar) with WRF's URBPARM_LCZ.TBL
#   X4GL: base_CX4GL = fp32par2_prep.sh's base_CX4R4 (run_NMP1 of suite_data.tar with run_P4_cpu_sp's namelist) with
#         glacier cells in wrfinput_d01: the 60 highest land points (LANDMASK 1, not urban / lake) get IVGTYP =
#         LU_INDEX = ISICE (the file's attribute), ISLTYP 16 (land ice) and LANDUSEF all in the ISICE category, so
#         that Noah-MP's glacier branch (IVGTYP == ISICE: NoahmpMainGlacier, opt_gla) runs there; X4's domain has
#         no glacier cells of its own
set -e
D=/w/data/wrf_runs
R4=${R4:-/w/wrf/WRF-4.8.0-r4}  # the tree whose run/ tables the bases take (dispatch 2: the r4dmmove build)
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs, executables and steps/
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
  rm -f "$2"/*_DBL "$2"/freezeH2O.dat "$2"/qr_acr_qg_V4.dat "$2"/qr_acr_qsV2.dat
  for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$2/$t"; cp -L $R4/run/$t "$2"/; done
}
glacier() {  # base_CX4GL
  copy_base $D/run_NMP1 base_CX4GL
  cp -L $D/run_P4_cpu_sp/namelist.input base_CX4GL/namelist.input
  test -f base_CX4GL/NoahmpTable.TBL
  python3 - base_CX4GL/wrfinput_d01 <<'PY'
import sys
import netCDF4
import numpy as np
d = netCDF4.Dataset(sys.argv[1], "a")
d.set_auto_maskandscale(False)
isice, isurban, islake = (int(d.getncattr(a)) for a in ("ISICE", "ISURBAN", "ISLAKE"))
iv = np.asarray(d["IVGTYP"][0])
hgt = np.asarray(d["HGT"][0], dtype=np.float64)
land = (np.asarray(d["LANDMASK"][0]) == 1) & (iv != isurban) & (iv != islake) & (iv != isice)
order = np.argsort(np.where(land, -hgt, np.inf), axis=None, kind="stable")[:60]
jj, ii = np.unravel_index(order, hgt.shape)
assert land[jj, ii].all()
iv[jj, ii] = isice
d["IVGTYP"][0] = iv
lu = np.asarray(d["LU_INDEX"][0])
lu[jj, ii] = isice
d["LU_INDEX"][0] = lu
st = np.asarray(d["ISLTYP"][0])
st[jj, ii] = 16
d["ISLTYP"][0] = st
luf = np.asarray(d["LANDUSEF"][0])
luf[:, jj, ii] = 0
luf[isice - 1, jj, ii] = 1
d["LANDUSEF"][0] = luf
print("ISICE", isice, "glacier cells", len(jj), "HGT", float(hgt[jj, ii].min()), "-", float(hgt[jj, ii].max()))
d.close()
PY
}
for b in $BASES; do
  case $b in
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4; cp -L $R4/run/CCN_ACTIVATE.BIN base_CP4R4/ ;;
    N3) copy_base $D/run_N3_cpu_sp base_CN3R4; test -f base_CN3R4/wrfinput_d02 ;;
    U4) copy_base $D/run_U4_r4 base_CU4R4; cp -L $R4/run/URBPARM_LCZ.TBL base_CU4R4/ ;;
    X4GL) glacier ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
for d in base_*; do echo "== $d"; ls -la $d; cat $d/namelist.input 2>/dev/null; done | head -1500
