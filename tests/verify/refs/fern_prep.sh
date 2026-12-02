# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the Ferrier-Aligo references on nests and in real*4 (tests/verify/refs/fern_refs.txt), run in
# /w/wrf_runs. base_FEN3: run_N3h_r8's inputs, tables and namelist (links) with WRF's ETAMPNEW_DATA.expanded_rain_DBL as
# ETAMPNEW_DATA.expanded_rain (the -r8 build reads REAL*8 records). base_FER1R4 / base_FEN3R4: run_P4_cpu_sp /
# run_N3_cpu_sp (P4's / N3's real*4 inputs and tables) with the r4 build's RRTMG LW / SW tables and its REAL*4
# ETAMPNEW_DATA.expanded_rain.
set -e
D=/w/data/wrf_runs
rm -rf base_FEN3; mkdir base_FEN3
for f in "$D"/run_N3h_r8/*; do
  case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe) ;; *) ln -s "$(readlink -f "$f")" base_FEN3/ ;; esac
done
cp /w/wrf/WRF-4.8.0-r8/run/ETAMPNEW_DATA.expanded_rain_DBL base_FEN3/ETAMPNEW_DATA.expanded_rain
for p in "P4 FER1R4" "N3 FEN3R4"; do
  set -- $p; B=base_$2; rm -rf $B; mkdir $B
  for f in "$D/run_$1_cpu_sp"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
  rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.* $B/ETAMPNEW_DATA*
  for t in RRTMG_LW_DATA RRTMG_SW_DATA ETAMPNEW_DATA.expanded_rain; do cp -L /w/wrf/WRF-4.8.0-r4/run/$t $B/; done
done
ls -la base_FEN3 base_FER1R4 base_FEN3R4 | head -120
