# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the surface analysis nudging references (tests/verify/refs/sfdda_refs.txt), run in /w/wrf_runs:
# base_SF1 / base_SF9 / base_SFN = the grid nudging runs run_FD1_r8 / run_FD9_r8 / run_FDN_r8 (port_b03_data.tar,
# port_b03n_data.tar: real.exe's wrfinput / wrfbdy / wrffdda, tables, namelist) with wrfsfdda_d0N, the surface
# analyses of tools/fdda/make_wrfsfdda.py (from each domain's wrffdda and wrfinput: 7 records every 30 min; WRF reads
# them through auxinput9 as it reads OBSGRID's file). base_SF1R4: WRF real*4 inputs as run_SN4 of the spectral nudging
# references (FD7's tables with the r4 build's RRTMG tables, WRF r4 real.exe with grid_fdda = 1 on P4's met_em files,
# real_exe_data.tar) and its own float wrfsfdda_d01. Each base is made when its data is there.
set -e
D=/w/data/wrf_runs
S=/w/src/tools/fdda/make_wrfsfdda.py
mk() {  # base directory, data run
  local B=$1 R=$2
  rm -rf "$B"; mkdir "$B"
  for f in "$D/$R"/*; do if [ -f "$f" ]; then cp -L "$f" "$B"/; fi; done
  rm -f "$B"/wrfout_* "$B"/wrfrst_* "$B"/rsl.* "$B"/*.log
  for d in 01 02 03; do
    if [ -f "$B/wrffdda_d$d" ]; then
      python3 -I "$S" "$B/wrffdda_d$d" "$B/wrfinput_d$d" "$B/wrfsfdda_d$d" --interval 30 --records 7
    fi
  done
}
if [ -d "$D/run_FD1_r8" ]; then mk base_SF1 run_FD1_r8; fi
if [ -d "$D/run_FD9_r8" ]; then mk base_SF9 run_FD9_r8; fi
if [ -d "$D/run_FDN_r8" ]; then mk base_SFN run_FDN_r8; fi
W=/w/wrf/WRF-4.8.0-r4
if [ -d "$D/run_FD7_r8" ] && [ -d "$D/real/run_P3" ] && [ -x "$W/main/real.exe" ]; then
  B=base_SF1R4
  rm -rf $B; mkdir $B
  for f in "$D/run_FD7_r8"/*; do
    b=$(basename "$f")
    case $b in wrfout*|wrfrst*|wrfinput*|wrfbdy*|wrffdda*|namelist.input|RRTMG_*|rsl.*|steps) ;; *) cp -L "$f" $B/ ;; esac
  done
  for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L "$W/run/$t" $B/; done
  cp "$D/run_FD7_r8/namelist.input" $B/
  grep -q "^ *grid_fdda *= *1," $B/namelist.input
  (cd $B
   for m in "$D"/real/run_P3/met_em.d01.*; do ln -sfn "$m" .; done
   "$W/main/real.exe" > real.log 2>&1
   grep -q "SUCCESS COMPLETE REAL_EM" real.log
   rm -f met_em.d01.* rsl.out.0000 rsl.error.0000 real.log)
  python3 -I "$S" $B/wrffdda_d01 $B/wrfinput_d01 $B/wrfsfdda_d01 --interval 30 --records 7
fi
ls -la base_SF* | head -80
