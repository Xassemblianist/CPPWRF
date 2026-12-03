# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/shinhong_refs.txt (run in /w/wrf_runs): base_SHR4 = run_P4_cpu_sp (P4's real*4
# inputs, fp32id_data.tar) with the real*4 build's own RRTMG tables (RRTMG_LW_DATA / RRTMG_SW_DATA of WRF's run/
# directory; the real*8 runs' tables are the double-precision ones, which WRF real*4 cannot read)
D=/w/data/wrf_runs
B=base_SHR4; rm -rf $B; mkdir $B
for f in "$D/run_P4_cpu_sp"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.* $B/*.log $B/auxhist*
for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4shfix/run/$t $B/; done
ls -la $B
