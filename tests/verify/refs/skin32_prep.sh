# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 skin SST / tmn_update references (tests/verify/refs/skin32_refs.txt), run in /w/wrf_runs.
# BASES (set by a line before this script in the dispatch's prep) names the bases of a dispatch; every base holds
# copies (cp -L) of its files, so that the references are self-contained, with the r4 build's RRTM / RRTMG tables and
# without the -r8 builds' tables (as tests/verify/refs/covfp32_prep.sh, whose SU1 and N3 bases these are):
#   SKV: base_SKVR4 = run_SKV_r8's namelist and tables with every NC_DOUBLE variable and attribute of wrfinput_d01 /
#        wrfbdy_d01 rounded to NC_FLOAT (no V1 met_em files on data-v1, so no real.exe real*4: WRF real*4 and the
#        CPPWRF FP32 build read the same float files)
#   SU1: base_CSU1R4 = run_SU1_r8's namelist and tables with real.exe real*4's inputs and wrflowinp_d01 from the V2
#        met_em files (wrf_runs/real/run_SU1_r8); ELVMAX as covfp32_prep.sh
#   N3:  base_CN3R4 = run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar)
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
to_float() {  # to_float FILE...: every NC_DOUBLE variable and attribute to NC_FLOAT, in place
  python3 - "$@" <<'PY'
import os
import sys
import netCDF4
import numpy as np
for src in sys.argv[1:]:
    tmp = src + ".tmp"
    nd = na = 0
    with netCDF4.Dataset(src) as a, netCDF4.Dataset(tmp, "w", format=a.data_model) as b:
        a.set_auto_maskandscale(False)
        b.set_auto_maskandscale(False)
        for k in a.ncattrs():
            v = a.getncattr(k)
            if np.asarray(v).dtype == np.float64:
                v = np.asarray(v).astype(np.float32)
                na += 1
            b.setncattr(k, v)
        for n, d in a.dimensions.items():
            b.createDimension(n, None if d.isunlimited() else len(d))
        for n, v in a.variables.items():
            t = np.float32 if v.dtype == np.float64 else v.dtype
            nd += v.dtype == np.float64
            w = b.createVariable(n, t, v.dimensions)
            w.set_auto_maskandscale(False)
            v.set_auto_maskandscale(False)
            atts = {}
            for k in v.ncattrs():
                x = v.getncattr(k)
                atts[k] = np.asarray(x).astype(np.float32) if np.asarray(x).dtype == np.float64 else x
            w.setncatts(atts)
            w[:] = v[:].astype(t)
    os.replace(tmp, src)
    with netCDF4.Dataset(src) as c:
        print(src, c.data_model, "double variables to float:", nd, "attributes:", na,
              "left double:", sum(x.dtype == np.float64 for x in c.variables.values()))
PY
}
for b in $BASES; do
  case $b in
    SKV) copy_base $D/run_SKV_r8 base_SKVR4; to_float base_SKVR4/wrfinput_d01 base_SKVR4/wrfbdy_d01 ;;
    SU1) copy_base $D/run_SU1_r8 base_CSU1R4; real4 base_CSU1R4 run_SU1_r8 run_SU1_r8 ;;
    N3) copy_base $D/run_N3_cpu_sp base_CN3R4 ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
ls -la base_* | head -300
