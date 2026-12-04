# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 coverage references (tests/verify/refs/covfp32_refs.txt), run in /w/wrf_runs. BASES (set by
# a line before this script in the dispatch's prep) names the bases of a dispatch; every base holds copies (cp -L) of
# its files, so that the references are self-contained, with the r4 build's RRTM / RRTMG tables and without the
# -r8 builds' tables (the *_DBL files and the Thompson .dat tables: WRF real*4 computes those, as CPPWRF does):
#   D0:  base_CD0R4 = run_D0_r8's namelist and tables (WRF's default em_real namelist, physics_suite CONUS) with the
#        inputs of real.exe real*4 on the P2 met_em files (wrf_runs/real/run_P2_r8) and that namelist
#   SU1: base_CSU1R4 = run_SU1_r8's namelist and tables (D0V with sst_update 1) with real.exe real*4's inputs and
#        wrflowinp_d01 from the V2 met_em files (wrf_runs/real/run_SU1_r8)
#        (both: when the -r8 run's ELVMAX is HGT + 3 VAR, as the FP64 inputs with gwd_opt 1, the real*4 wrfinput
#        gets ELVMAX = HGT + 3 VAR in REAL as well)
#   N3:  base_CN3R4 = run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar)
#   P4:  base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar)
#   FD1: base_CFD1R4 = base_CP4R4 (P4 made first) with gfdda_inname = 'wrffdda_d<domain>' and io_form_gfdda = 2 in
#        &fdda, as run_FD1_r8's namelist: WRF's default gfdda_inname is 'gfdda_d<domain>', while real.exe writes
#        wrffdda_d01 (with the default, wrf.exe stops at its first nudging read: input_wrf "Possibly missing file")
set -e
D=/w/data/wrf_runs
R4=/w/wrf/WRF-4.8.0-r4
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs, executables and steps/
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
  rm -f "$2"/*_DBL "$2"/freezeH2O.dat "$2"/qr_acr_qg_V4.dat "$2"/qr_acr_qsV2.dat
  for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$2/$t"; cp -L $R4/run/$t "$2"/; done
}
real4() {  # real4 BASE METDIR R8RUN: real.exe real*4 in BASE on METDIR's met_em files; ELVMAX as R8RUN's wrfinput
  ( cd "$1"
    rm -f wrfinput_d0* wrfbdy_d0* wrflowinp_d0* wrffdda_d0*
    for f in "$D/real/$2"/met_em*; do ln -sf "$(readlink -f "$f")" .; done
    ln -sf $R4/main/real.exe real.exe
    OMP_NUM_THREADS=1 ./real.exe > real.log 2>&1 || true
    cat rsl.error.0000 >> real.log 2>/dev/null || true
    grep -q "SUCCESS COMPLETE REAL_EM" real.log || { tail -30 real.log; exit 1; }
    rm -f met_em* real.exe rsl.* )
  python3 - "$D/$3/wrfinput_d01" "$1/wrfinput_d01" <<'PY'
import sys
import netCDF4
import numpy as np
with netCDF4.Dataset(sys.argv[1]) as a:
    h, v, e = (np.asarray(a[k][0], dtype=np.float64) for k in ("HGT", "VAR", "ELVMAX"))
same = np.array_equal(e, h + 3.0 * v)
print(sys.argv[1], "ELVMAX == HGT + 3 VAR:", same, "max |ELVMAX - HGT - 3 VAR|", float(np.abs(e - h - 3.0 * v).max()))
if same:
    with netCDF4.Dataset(sys.argv[2], "a") as b:
        h4, v4 = np.asarray(b["HGT"][0]), np.asarray(b["VAR"][0])
        assert h4.dtype == np.float32 and v4.dtype == np.float32, h4.dtype
        b["ELVMAX"][0] = h4 + np.float32(3) * v4  # REAL: one rounding per operation
        print(sys.argv[2], "ELVMAX = HGT + 3 VAR in REAL, max", float(b["ELVMAX"][0].max()))
PY
}
for b in $BASES; do
  case $b in
    D0) copy_base $D/run_D0_r8 base_CD0R4; real4 base_CD0R4 run_P2_r8 run_D0_r8 ;;
    SU1) copy_base $D/run_SU1_r8 base_CSU1R4; real4 base_CSU1R4 run_SU1_r8 run_SU1_r8 ;;
    N3) copy_base $D/run_N3_cpu_sp base_CN3R4 ;;
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4 ;;
    FD1) [ -d base_CP4R4 ] || copy_base $D/run_P4_cpu_sp base_CP4R4
         rm -rf base_CFD1R4; cp -a base_CP4R4 base_CFD1R4
         python3 - base_CFD1R4/namelist.input <<'PY'
import re, sys
p = sys.argv[1]
nl = open(p).read()
add = " gfdda_inname = 'wrffdda_d<domain>',\n io_form_gfdda = 2,\n"
m = re.search(r"&fdda\b[^\n]*\n", nl, re.I)
nl = nl[:m.end()] + add + nl[m.end():] if m else nl.rstrip("\n") + "\n\n&fdda\n" + add + "/\n"
for k in ("gfdda_inname", "io_form_gfdda"):
    assert len(re.findall(rf"^\s*{k}\s*=", nl, re.M | re.I)) == 1, k
open(p, "w").write(nl)
PY
         sed -n '/&fdda/,/^ *\//p' base_CFD1R4/namelist.input ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
ls -la base_C* | head -300
