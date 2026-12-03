# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/mp28n_refs.txt, run in /w/wrf_runs
# base_TAN3W: run_N3h_r8 (the N3 namelist and tables; real.exe makes the inputs) with run_P6_r8's CCN_ACTIVATE.BIN;
# base_TAN3WR4: run_N3_cpu_sp (N3's real*4 namelist and tables) with the r4 build's RRTMG / Noah-MP tables and
# run_C01_cpu_sp's CCN_ACTIVATE.BIN
set -e
D=/w/data/wrf_runs
B=base_TAN3W; rm -rf $B; mkdir $B
for f in "$D/run_N3h_r8"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.*
cp -L $D/run_P6_r8/CCN_ACTIVATE.BIN $B/
B=base_TAN3WR4; rm -rf $B; mkdir $B
for f in "$D/run_N3_cpu_sp"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.*
for t in RRTMG_LW_DATA RRTMG_SW_DATA NoahmpTable.TBL; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
cp -L $D/run_C01_cpu_sp/CCN_ACTIVATE.BIN $B/
ls -la base_TAN3W base_TAN3WR4
ls $D/met_N3 | grep -c met_em
grep -n -i "mp_physics\|gwd_opt\|num_metgrid\|max_dom" base_TAN3W/namelist.input base_TAN3WR4/namelist.input
