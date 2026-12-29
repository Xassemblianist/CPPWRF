# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/parent_input5_refs.txt, run in /w/wrf_runs after parent_input2_prep.sh in the same shell.
# base_Q<k>C  base_Q<k>T, G  base_Q<k>P, both with HT_COARSE and P_HYD_W in the history of every domain;
# base_Q<k>W  base_Q<k>F with HGT + 10 m in wrfinput_d01; base_Q<k>L  base_Q<k>F with other projection attributes in wrfbdy_d01;
# base_Q<k>M  base_Q<k>P with 180 degrees longitude through the nest; base_Q<k>O  the nest beyond 85 degrees north.
for k in 8 4; do
  q=base_Q$k
  [ -d ${q}F ] || continue
  rm -rf ${q}C ${q}G ${q}W ${q}L ${q}M ${q}O
  cp -r ${q}T ${q}C; cp -r ${q}P ${q}G; cp -r ${q}F ${q}W; cp -r ${q}F ${q}L; cp -r ${q}P ${q}M; cp -r ${q}P ${q}O
  echo "+:h:0:HT_COARSE,P_HYD_W" > ${q}C/iof.txt
  echo "+:h:0:HT_COARSE,P_HYD_W" > ${q}G/iof.txt
  sed -i "/^[[:space:]]*input_from_file[[:space:]]*=/a\\ iofields_filename = 'iof.txt', 'iof.txt', 'iof.txt',\\n ignore_iofields_warning = .true.," ${q}C/namelist.input
  grep -q iofields_filename ${q}C/namelist.input
  python3 - $q <<'PY'
import sys
import netCDF4
q = sys.argv[1]
with netCDF4.Dataset(q + "W/wrfinput_d01", "a") as d:
    d.set_auto_mask(False)
    h = d["HGT"][:]
    d["HGT"][:] = h + h.dtype.type(10)
with netCDF4.Dataset(q + "L/wrfbdy_d01", "a") as d:
    for a in ("TRUELAT1", "STAND_LON", "MOAD_CEN_LAT"):
        v = d.getncattr(a)
        d.setncattr(a, v + type(v)(1))
        print(q, a, v, d.getncattr(a))
with netCDF4.Dataset(q + "M/wrfinput_d01", "a") as d:  # 180 degrees through the nest (parent cells 40 to 50, 30 to 40)
    d.set_auto_mask(False)
    shift = 180 - float(d["XLONG"][0, 34, 44])
    for v in ("XLONG", "XLONG_U", "XLONG_V", "CLONG"):
        if v in d.variables:
            x = d[v][:].astype("f8") + shift
            x[x > 180] -= 360
            d[v][:] = x.astype(d[v].dtype)
    print(q, "XLONG", d["XLONG"][0, 34, 40:50])
with netCDF4.Dataset(q + "O/wrfinput_d01", "a") as d:  # the nest beyond 85 degrees north
    d.set_auto_mask(False)
    shift = 87 - float(d["XLAT"][0, 34, 44])
    for v in ("XLAT", "XLAT_U", "XLAT_V", "CLAT"):
        if v in d.variables:
            d[v][:] = (d[v][:].astype("f8") + shift).clip(-89.9, 89.9).astype(d[v].dtype)
    print(q, "XLAT", d["XLAT"][0, 34, 40:50])
PY
done
ls -d base_Q*
