# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/parent_input6_refs.txt, run in /w/wrf_runs after parent_input2_prep.sh in the same shell.
# base_Q<k>HN  base_Q<k>T without HYPSOMETRIC_OPT in wrfinput_d01; base_Q<k>HM  base_Q<k>F without it in wrfinput_d02;
# base_Q<k>NL  base_Q<k>F without MMINLU in wrfinput_d01 and wrfbdy_d01; base_Q<k>T2  base_Q<k>F without TRUELAT2 in
# wrfinput_d01; base_Q<k>AT  base_Q<k>T with TRUELAT1 + 1 in wrfinput_d02 and ISLAKE + 1 in wrfbdy_d01.
for k in 8 4; do
  q=base_Q$k
  [ -d ${q}N ] || continue
  rm -rf ${q}HN ${q}HM ${q}NL ${q}T2 ${q}AT
  cp -rL ${q}T ${q}HN; cp -rL ${q}F ${q}HM; cp -rL ${q}F ${q}NL; cp -rL ${q}F ${q}T2; cp -rL ${q}T ${q}AT
  python3 - $q <<'PY'
import sys
import netCDF4
q = sys.argv[1]
def drop(f, a):
    with netCDF4.Dataset(q + f, "a") as d:
        print(q + f, a, "was", repr(d.getncattr(a)))
        d.delncattr(a)
def add(f, a):
    with netCDF4.Dataset(q + f, "a") as d:
        v = d.getncattr(a)
        d.setncattr(a, v + type(v)(1))
        print(q + f, a, v, d.getncattr(a))
drop("HN/wrfinput_d01", "HYPSOMETRIC_OPT")
drop("HM/wrfinput_d02", "HYPSOMETRIC_OPT")
drop("NL/wrfinput_d01", "MMINLU")
drop("NL/wrfbdy_d01", "MMINLU")
drop("T2/wrfinput_d01", "TRUELAT2")
add("AT/wrfinput_d02", "TRUELAT1")
add("AT/wrfbdy_d01", "ISLAKE")
PY
done
ls -d base_Q*
