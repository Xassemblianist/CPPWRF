# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/gslgwd_refs.txt (run in /w/wrf_runs): base_GS = run_G2_r8 (P2 with GWDO, real*8
# inputs) and base_GSR4 = run_G2_cpu_sp (its real*4 inputs) with the GSL drag's static fields added to wrfinput_d01
# and the global attribute GWD_OPT = 3 (input_wrf.F checks it against the namelist). WPS's low-resolution dataset
# has no orogwd3 statistics, so the fields are synthetic: the large-scale set is WPS's own GWDO statistics
# (VARLS = VAR, CONLS = CON, OAnLS = OAn, OLnLS = OLn; WRF's data names are upper case), the small-scale set half
# the standard deviation and asymmetry (VARSS = VAR / 2, CONSS = CON, OAnSS = OAn / 2, OLnSS = OLn): exact in both
# precisions, values on both sides of the small-scale limits varmax_ss = 35 m and varmax_fd = 160 m.
D=/w/data/wrf_runs
for p in "run_G2_r8 GS" "run_G2_cpu_sp GSR4"; do
  set -- $p
  B=base_$2; rm -rf $B; mkdir $B
  for f in "$D/$1"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
  rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.* $B/wrf*.log
  python3 - "$B/wrfinput_d01" <<'PY'
import sys
import netCDF4
import numpy as np
with netCDF4.Dataset(sys.argv[1], "r+") as f:
    ref = f["VAR"]
    def add(name, val, desc):
        v = f.createVariable(name, ref.dtype, ref.dimensions)
        for a in ref.ncattrs():
            v.setncattr(a, ref.getncattr(a))
        v.setncattr("description", desc)
        v[:] = val.astype(ref.dtype)
    for n, src in [("VAR", "VAR"), ("CON", "CON")] + [(f"O{x}{k}", f"O{x}{k}") for x in "AL" for k in range(1, 5)]:
        a = np.asarray(f[src][:])
        add(n.upper() + "LS", a, f"{src} (synthetic large-scale statistics)")
        add(n.upper() + "SS", a * 0.5 if n == "VAR" or n.startswith("OA") else a, f"{src} (synthetic small-scale statistics)")
    f.setncattr("GWD_OPT", np.int32(3))
    vs = np.asarray(f["VARSS"][:])
    print(sys.argv[1], "GSL fields added; VARss > 35:", int((vs > 35).sum()), "> 160:", int((vs > 160).sum()),
          "max", float(vs.max()))
PY
done
ls -la base_G*
