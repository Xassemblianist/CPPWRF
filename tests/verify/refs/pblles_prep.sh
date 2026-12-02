# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/pblles_refs.txt (run in /w/wrf_runs).
# base_PLR4: run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar) with the r4 build's RRTMG tables, for WRF real*4's
# PBL -> LES nest runs (as base_N3R4 of v17fp32n)
D=/w/data/wrf_runs
B=base_PLR4; rm -rf $B; mkdir $B
for f in "$D/run_N3_cpu_sp"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.* $B/*.log $B/auxhist*
for t in RRTMG_LW_DATA RRTMG_SW_DATA NoahmpTable.TBL; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
ls -la $B | head -60
