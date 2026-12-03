# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the fine_input_stream = 2 references (tests/verify/refs/fis_refs.txt), run in /w/wrf_runs: base_FIS3R4 =
# run_N3_cpu_sp (N3's real*4 inputs and tables) with the r4 build's RRTMG LW / SW tables. The r8 references run on
# run_N3h_r8 itself.
set -e
D=/w/data/wrf_runs
B=base_FIS3R4; rm -rf $B; mkdir $B
for f in "$D/run_N3_cpu_sp"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.*
for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
ls -la $B | head -40
