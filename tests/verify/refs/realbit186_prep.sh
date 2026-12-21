# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/realbit186_refs.txt, run in /w/wrf_runs: the base directories (links to the data
# tars' inputs and tables)
#   base_HGTP, base_HGTF: run_P4_r8 with heights.txt (iofields_filename), HGTF also with the Ferrier-Aligo table;
#   base_NOQC: run_N3h_r8 with a cloud in wrfinput_d01 and wrfinput_d02 without QCLOUD;
#   base_PXSS, base_ALMX: run_PX1_r8 with its wrfrst of 00:30, SST + 1 K at the water points / MAX_WRF_ALARMS 54 (the
#   runner links no wrfrst file: rst_inname names it by a path from the run directory, short because WRF writes it into
#   an 80-character message, share/mediation_wrfmain.F: a longer one stops wrf.exe with "End of record").
set -e
D=${WRFREF_DATA:-/w/data}/wrf_runs
W=${WRFREF_WRF:-/w/wrf}
links() {  # links DIR BASE: BASE's inputs and tables linked into DIR
  mkdir -p "$1"
  for f in "$2"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|steps) ;; *) ln -s "$(readlink -f "$f")" "$1"/ ;; esac
  done
}
links base_HGTP "$D/run_P4_r8"
links base_HGTF "$D/run_P4_r8"
for b in base_HGTP base_HGTF; do echo '+:h:0:Z,Z_AT_W,LOWLYR' > $b/heights.txt; done
cp "$W/WRF-4.8.0-r8/run/ETAMPNEW_DATA.expanded_rain_DBL" base_HGTF/ETAMPNEW_DATA.expanded_rain
links base_NOQC "$D/run_N3h_r8"
links base_PXSS "$D/run_PX1_r8"
links base_ALMX "$D/run_PX1_r8"
ln -s base_PXSS s
ln -s base_ALMX a
rm base_NOQC/wrfinput_d01 base_NOQC/wrfinput_d02
python3 - "$D" <<'PY'
import shutil
import sys

import netCDF4
import numpy as np

data = sys.argv[1]
shutil.copy(f"{data}/run_N3h_r8/wrfinput_d01", "base_NOQC/wrfinput_d01")
with netCDF4.Dataset("base_NOQC/wrfinput_d01", "a") as nc:
    v = nc["QCLOUD"]
    k, j, i = np.meshgrid(*(np.arange(n) for n in v.shape[1:]), indexing="ij")
    v[0] = 1e-4 * (1 + np.sin(0.7 * i) * np.cos(0.9 * j)) * (k < 20)
with netCDF4.Dataset(f"{data}/run_N3h_r8/wrfinput_d02") as a, \
        netCDF4.Dataset("base_NOQC/wrfinput_d02", "w", format=a.data_model) as b:
    a.set_auto_maskandscale(False)
    for n, d in a.dimensions.items():
        b.createDimension(n, None if d.isunlimited() else len(d))
    b.setncatts({n: a.getncattr(n) for n in a.ncattrs()})
    for n, v in a.variables.items():
        if n != "QCLOUD":
            w = b.createVariable(n, v.dtype, v.dimensions)
            w.setncatts({x: v.getncattr(x) for x in v.ncattrs()})
            w[:] = v[:]
seed = "2026-10-12_00:30:00"
for base in ("base_PXSS", "base_ALMX"):
    shutil.copy(f"{data}/run_PX1_r8/wrfrst_d01_{seed}", f"{base}/wrfrst_d01_{seed}")
with netCDF4.Dataset(f"base_PXSS/wrfrst_d01_{seed}", "a") as nc:
    sst = nc["SST"][0]
    nc["SST"][0] = np.where(nc["XLAND"][0] >= 1.5, sst + 1, sst)
with netCDF4.Dataset(f"base_ALMX/wrfrst_d01_{seed}", "a") as nc:
    nc.setncattr("MAX_WRF_ALARMS", np.int32(54))
PY
ls -la base_HGTP base_HGTF base_NOQC base_PXSS base_ALMX | head -80
