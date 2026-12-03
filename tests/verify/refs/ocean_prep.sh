# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the ocean mixed layer references (tests/verify/refs/ocean_refs.txt), run in /w/wrf_runs. Each
# base_OML* holds copies of a suite run's inputs, tables and namelist with the global attribute SF_OCEAN_PHYSICS = 1
# in its wrfinput files (WRF's input_wrf.F:775-795 stops when the attribute differs from the namelist's
# sf_ocean_physics; real.exe writes the namelist's value and nothing else for sf_ocean_physics = 1, the H0ML / TMOML
# inputs come from met_em fields these runs lack). base_OMLR4: run_P4_cpu_sp (P4's real*4 inputs) with the r4
# build's RRTMG LW / SW tables. BASES (set by a line before this script in the dispatch's prep) names the bases of a
# dispatch (each base in one dispatch only: the data tar takes each directory from one wrfref asset):
#   dispatch 1: BASES="P4_r8:OMLP4 P4_cpu_sp:OMLR4"   dispatch 2: BASES="V1_r8:OMLV1 NMP1_r8:OMLNMP N3h_r8:OMLN3"
set -e
D=/w/data/wrf_runs
for p in $BASES; do
  S=$D/run_${p%%:*} B=base_${p##*:}
  for f in namelist.input wrfinput_d01 wrfbdy_d01; do [ -f "$S/$f" ] || { echo "$B: no $S/$f"; exit 1; }; done
  rm -rf $B; mkdir $B
  for f in "$S"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" $B/; fi ;; esac
  done
  if [ "$B" = base_OMLR4 ]; then
    for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
  fi
  python3 - $B/wrfinput_d0* <<'PY'
import sys
import netCDF4
import numpy as np
for p in sys.argv[1:]:
    with netCDF4.Dataset(p, "a") as d:
        old = d.getncattr("SF_OCEAN_PHYSICS") if "SF_OCEAN_PHYSICS" in d.ncattrs() else None
        d.setncattr("SF_OCEAN_PHYSICS", np.int32(1))
    print(p, "SF_OCEAN_PHYSICS", old, "-> 1")
PY
done
ls -la base_OML* | head -200
