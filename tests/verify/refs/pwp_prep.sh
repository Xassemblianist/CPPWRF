# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the 3-D PWP ocean references (tests/verify/refs/pwp_refs.txt), run in /w/wrf_runs. BASES (set by a
# line before this script in the dispatch's prep) names the bases of a dispatch:
#   R4: base_PWPR4 = copies of run_P4_cpu_sp's tables and namelist (P4's real*4 run) with the r4 build's RRTMG LW / SW
#       tables; real.exe (run.real) makes the inputs
#   V1: base_PWPV1 = copies of run_V1_r8's inputs, tables and namelist; its wrfinput gets the OM_* fields of
#       real.exe's PWP block (dyn_em/module_initialize_real.F:4445-4492 with an SST: OM_DEPTH, OM_S, OM_SINI = the
#       namelist profile, OM_TMP = OM_TINI = SST - (ocean_t(1) - ocean_t(k)), OM_U = OM_V = 0, OM_ML = 5,
#       OM_LAT / OM_LON = XLAT / XLONG) and the global attribute SF_OCEAN_PHYSICS = 2 (input_wrf.F:775-795)
set -e
D=/w/data/wrf_runs
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs and executables
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
}
for b in $BASES; do
  case $b in
    R4)
      copy_base $D/run_P4_cpu_sp base_PWPR4
      for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t base_PWPR4/; done ;;
    V1)
      copy_base $D/run_V1_r8 base_PWPV1
      python3 - base_PWPV1/wrfinput_d01 <<'PY'
import sys
import netCDF4
import numpy as np
z = [5., 15., 25., 35., 45., 55., 65., 75., 85., 95., 105., 115., 125., 135., 145., 155., 165., 175., 185., 195.,
     210., 230., 250., 270., 290., 310., 330., 350., 370., 390.]
t = [302.3493, 302.3493, 302.3493, 302.1055, 301.9763, 301.6818, 301.2220, 300.7531, 300.1200, 299.4778, 298.7443,
     297.9194, 297.0883, 296.1443, 295.1941, 294.1979, 293.1558, 292.1136, 291.0714, 290.0293, 288.7377, 287.1967,
     285.6557, 284.8503, 284.0450, 283.4316, 283.0102, 282.5888, 282.1674, 281.7461]
s = [34.0127, 34.0127, 34.0127, 34.3217, 34.2624, 34.2632, 34.3240, 34.3824, 34.3980, 34.4113, 34.4220, 34.4303,
     34.6173, 34.6409, 34.6535, 34.6550, 34.6565, 34.6527, 34.6490, 34.6446, 34.6396, 34.6347, 34.6297, 34.6247,
     34.6490, 34.6446, 34.6396, 34.6347, 34.6297, 34.6247]
with netCDF4.Dataset(sys.argv[1], "a") as d:
    sst = d["SST"]
    ty = sst.dtype
    nl = len(z)
    d.createDimension("ocean_layer_stag", nl)
    # in the build's REAL: the namelist values as real.exe reads them, the SST expression in that precision
    zt, tt, st = (np.array(a, dtype=ty) for a in (z, t, s))
    sv = np.asarray(sst[0], dtype=ty)
    tmp = np.empty((nl,) + sv.shape, dtype=ty)
    for k in range(nl):
        tmp[k] = sv - (tt[0] - tt[k])
    assert (tmp[0] > 0).all(), "OM_TMP <= 0"
    def var(name, data, desc, units, three):
        dims = ("Time", "ocean_layer_stag", "south_north", "west_east") if three else sst.dimensions
        v = d.createVariable(name, ty, dims)
        for a in ("FieldType", "coordinates"):
            if a in sst.ncattrs():
                v.setncattr(a, sst.getncattr(a))
        v.setncattr("MemoryOrder", "XYZ" if three else "XY ")
        v.setncattr("description", desc)
        v.setncattr("units", units)
        v.setncattr("stagger", "Z" if three else "")
        v[0] = data
    full = lambda prof: np.broadcast_to(prof[:, None, None], tmp.shape)
    var("OM_TMP", tmp, "temperature", "k", True)
    var("OM_S", full(st), "salinity", "degree", True)
    var("OM_DEPTH", full(zt), "depth", "m", True)
    var("OM_U", np.zeros_like(tmp), "u current", "m/s", True)
    var("OM_V", np.zeros_like(tmp), "v current", "m/s", True)
    var("OM_TINI", tmp, "temperature init", "k", True)
    var("OM_SINI", full(st), "salinity init", "degree", True)
    var("OM_LAT", np.asarray(d["XLAT"][0], dtype=ty), "om lat", "degree", False)
    var("OM_LON", np.asarray(d["XLONG"][0], dtype=ty), "om lon", "degree", False)
    var("OM_ML", np.full(sv.shape, 5, dtype=ty), "om ml", "m", False)
    d.setncattr("SF_OCEAN_PHYSICS", np.int32(2))
    print(sys.argv[1], "OM_* added, OM_TMP(1)", float(tmp[0].min()), float(tmp[0].max()), ty)
PY
      ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
ls -la base_PWP* | head -200
