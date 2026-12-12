# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 references of the option rule's active cases (tests/verify/refs/fp32par4_refs.txt), run
# in /w/wrf_runs. BASES (set by a line before this script in the dispatch's prep) names the bases; every base holds
# copies (cp -L) of its files with the r4 build's RRTM / RRTMG tables and without the -r8 builds' tables (as
# tests/verify/refs/fp32par3_prep.sh):
#   P4:  base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar)
#   N1:  base_CN1R4 = run_N1_cpu_sp (N1's real*4 inputs, fp32id4_data.tar)
#   N3:  base_CN3R4 = run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar)
#   R3:  base_CR3R4 = run_R3 (WRF real*4's real.exe inputs of the dry case R3 and its namelist, suite_data.tar)
#   SN4: base_SN4 = run_SN4 of ~/cppwrf_scratch/audfix/v17sn_prep.sh as copies: FD7's tables and namelist with
#        grid_fdda = 2 (port_b03_data.tar), WRF r4 real.exe on P4's met_em files (real_exe_data.tar: real/run_P3)
set -e
D=/w/data/wrf_runs
R4=/w/wrf/WRF-4.8.0-r4
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs, executables and steps/
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
  rm -f "$2"/*_DBL "$2"/freezeH2O.dat "$2"/qr_acr_qg_V4.dat "$2"/qr_acr_qsV2.dat
  for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$2/$t"; cp -L $R4/run/$t "$2"/; done
}
sn4() {  # base_SN4
  rm -rf base_SN4; mkdir base_SN4
  for f in $D/run_FD7_r8/*; do
    b=$(basename "$f")
    case $b in wrfout*|wrfrst*|wrfinput*|wrfbdy*|wrffdda*|namelist.input|RRTMG_*|*_DBL|rsl.*|*.log|*.exe|steps) ;;
      *) if [ -f "$f" ]; then cp -L "$f" base_SN4/; fi ;; esac
  done
  for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L $R4/run/$t base_SN4/; done
  cp $D/run_FD7_r8/namelist.input base_SN4/
  sed -i 's/^ *grid_fdda *=.*/ grid_fdda = 2,/' base_SN4/namelist.input
  grep -q "^ *grid_fdda = 2," base_SN4/namelist.input
  ( cd base_SN4
    for m in $D/real/run_P3/met_em.d01.*; do ln -sfn "$m" .; done
    ls met_em.d01.* | wc -l
    $R4/main/real.exe > real.out 2>&1
    grep -q "SUCCESS COMPLETE REAL_EM" real.out
    rm -f met_em.d01.* rsl.out.0000 rsl.error.0000 real.out
    ls -la wrfinput_d01 wrfbdy_d01 wrffdda_d01 )
}
for b in $BASES; do
  case $b in
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4 ;;
    N1) copy_base $D/run_N1_cpu_sp base_CN1R4; test -f base_CN1R4/wrfinput_d02 ;;
    N3) copy_base $D/run_N3_cpu_sp base_CN3R4; test -f base_CN3R4/wrfinput_d02 ;;
    R3) copy_base $D/run_R3 base_CR3R4 ;;
    SN4) sn4 ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
for d in base_*; do echo "== $d"; ls -la $d; cat $d/namelist.input 2>/dev/null; done | head -1500
