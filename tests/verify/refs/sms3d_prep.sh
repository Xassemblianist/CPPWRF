# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the SMS-3DTKE references (tests/verify/refs/sms3d_refs.txt), run in /w/wrf_runs. base_SMR4 = copies
# of run_P4_cpu_sp's inputs, tables and namelist (P4's real*4 run, fp32id_data.tar) with the r4 build's RRTMG LW / SW
# tables (run_P4_cpu_sp holds none; the r8 run directories' tables are real*8 records)
set -e
D=/w/data/wrf_runs
B=base_SMR4; rm -rf $B; mkdir $B
for f in "$D/run_P4_cpu_sp"/*; do
  case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" $B/; fi ;; esac
done
for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
ls -la $B | head -60
