# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the references of a nest without an input file (tests/verify/refs/parent_input_refs.txt), run in
# /w/wrf_runs: base_P01R8 = run_N3h_r8 and base_P01R4 = run_N3_cpu_sp (real*4 inputs, the r4 build's RRTMG tables)
# WITHOUT wrfinput_d02, so that a run that reads one stops; base_P01NR8 / base_P01NR4: the same without the namelist's
# input_from_file line (every domain at the Registry default .false.).
set -e
D=/w/data/wrf_runs
mk() {  # NAME SOURCE
  rm -rf "$1"; mkdir "$1"
  for f in "$D/$2"/*; do if [ -f "$f" ]; then cp -L "$f" "$1"/; fi; done
  rm -f "$1"/wrfinput_d02 "$1"/wrfout_* "$1"/wrfrst_* "$1"/rsl.*
  test -f "$1/wrfinput_d01"; test -f "$1/wrfbdy_d01"; test ! -e "$1/wrfinput_d02"
}
mk base_P01R8 run_N3h_r8
mk base_P01R4 run_N3_cpu_sp
for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t base_P01R4/; done
for k in R8 R4; do
  cp -r base_P01$k base_P01N$k
  sed -i '/^[[:space:]]*input_from_file[[:space:]]*=/d' base_P01N$k/namelist.input
  if grep -qi input_from_file base_P01N$k/namelist.input; then echo "input_from_file still there"; exit 1; fi
done
