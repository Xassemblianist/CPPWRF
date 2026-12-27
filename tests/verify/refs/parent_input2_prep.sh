# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/parent_input2_refs.txt, run in /w/wrf_runs: bases made from run_N3h_r8 (r8) or
# run_N3_cpu_sp (r4: real*4 inputs, the r4 build's RRTMG tables). Only for the WRF builds of the dispatch.
# base_Q<k>F  as it is, with wrfinput_d02;  base_Q<k>P  without wrfinput_d02;  base_Q<k>N  P without the namelist's
# input_from_file line;  base_Q<k>U  P with a USGS input that has no ISWATER / ISICE / ISURBAN attributes (the MODIS
# categories 17, 21 -> 16, 15 -> 24, 13 -> 1);  base_Q<k>K  P with a colder soil and skin (frozen soil on land);
# base_Q<k>Z  F with THM = 0 at the first point of the top level of wrfinput_d02. All: iof.txt adds fields of the
# start to the history. base_Q<k>T: the three domains of run_N3T_r8 (r8) / run_N3T20_r4 (r4).
# WRFREF_DATA, WRFREF_WRF: other places of the data and the builds, for a local check.
set -e
D=${WRFREF_DATA:-/w/data}/wrf_runs
W=${WRFREF_WRF:-/w/wrf}
mk() {  # NAME SOURCE_DIR
  rm -rf "$1"; mkdir "$1"
  for f in "$2"/*; do if [ -f "$f" ]; then cp -L "$f" "$1"/; fi; done
  rm -f "$1"/wrfout_* "$1"/wrfrst_* "$1"/rsl.* "$1"/wrf.log "$1"/auxhist*
  test -f "$1/wrfinput_d01"; test -f "$1/wrfbdy_d01"
}
n=0
for k in 8 4; do
  [ -d "$W/WRF-4.8.0-r$k" ] || continue
  n=$((n + 1)); q=base_Q$k
  if [ $k = 8 ]; then mk ${q}F "$D/run_N3h_r8"; else mk ${q}F "$D/run_N3_cpu_sp"; fi
  if [ $k = 8 ]; then t=run_N3T_r8; else t=run_N3T20_r4; fi
  if [ -d "$D/$t" ]; then mk ${q}T "$D/$t"; fi
  if [ $k = 4 ]; then
    for f in RRTMG_LW_DATA RRTMG_SW_DATA; do
      for b in ${q}F ${q}T; do if [ -d $b ]; then cp -L "$W/WRF-4.8.0-r4/run/$f" $b/; fi; done
    done
  fi
  echo "+:h:0:P_HYD_W,P_HYD,ALB,PB,SH2O,AL,ALT,T_INIT,XICEM,XLAND" > ${q}F/iof.txt
  sed -i "/^[[:space:]]*input_from_file[[:space:]]*=/a\\ iofields_filename = 'iof.txt', 'iof.txt',\\n ignore_iofields_warning = .true.," ${q}F/namelist.input
  grep -q iofields_filename ${q}F/namelist.input
  test -f ${q}F/wrfinput_d02
  for v in P Z; do rm -rf $q$v; cp -r ${q}F $q$v; done
  rm ${q}P/wrfinput_d02
  for v in N U K; do rm -rf $q$v; cp -r ${q}P $q$v; done
  sed -i '/^[[:space:]]*input_from_file[[:space:]]*=/d' ${q}N/namelist.input
  if grep -qi input_from_file ${q}N/namelist.input; then echo "input_from_file still there"; exit 1; fi
  python3 - $q <<'PY'
import sys
import netCDF4
import numpy as np
q = sys.argv[1]
def opened(f):
    d = netCDF4.Dataset(f, "a")
    d.set_auto_mask(False)
    return d
with opened(q + "U/wrfinput_d01") as d:
    for a in ("ISWATER", "ISICE", "ISURBAN"):
        d.delncattr(a)
    d.MMINLU = "USGS"
    for v in ("LU_INDEX", "IVGTYP"):
        x = d[v][:]
        y = x.copy()
        for old, new in ((17, 16), (21, 16), (15, 24), (13, 1)):
            y[x == old] = new
        d[v][:] = y
with opened(q + "K/wrfinput_d01") as d:
    land = d["XLAND"][:] < 1.5
    t = d["TSLB"][:]
    d["TSLB"][:] = np.where(land[:, None], t - t.dtype.type(18), t)
    t = d["TSK"][:]
    d["TSK"][:] = np.where(land, t - t.dtype.type(18), t)
with opened(q + "Z/wrfinput_d02") as d:
    d["THM"][0, -1, 0, 0] = 0
PY
done
if [ $n = 0 ]; then echo "no WRF build r8 or r4 in $W"; exit 1; fi
ls -d base_Q*
