# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/parent_input4_refs.txt, run in /w/wrf_runs after parent_input2_prep.sh in the same shell.
# base_Q<k>H  base_Q<k>N with HGT + 10 m; base_Q<k>I  base_Q<k>P with SEAICE = 1 on every water point.
for k in 8 4; do
  q=base_Q$k
  [ -d ${q}N ] || continue
  rm -rf ${q}H ${q}I; cp -r ${q}N ${q}H; cp -r ${q}P ${q}I
  python3 - $q <<'PY'
import sys
import netCDF4
q = sys.argv[1]
def opened(f):
    d = netCDF4.Dataset(f, "a")
    d.set_auto_mask(False)
    return d
with opened(q + "H/wrfinput_d01") as d:
    h = d["HGT"][:]
    d["HGT"][:] = h + h.dtype.type(10)
with opened(q + "I/wrfinput_d01") as d:
    water = d["XLAND"][:] > 1.5
    n = int(water[0, 29:59, 39:79].sum())  # under the 120 x 90 nest at (40, 30)
    print(q, "water points", int(water.sum()), "under the nest", n)
    if not n:
        raise SystemExit("no water under the nest")
    s = d["SEAICE"][:]
    s[water] = 1
    d["SEAICE"][:] = s
PY
done
ls -d base_Q*
