# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 option references (tests/verify/refs/fp32cov2_refs.txt), run in /w/wrf_runs. BASES (set by
# a line before this script in the dispatch's prep) names the bases of a dispatch; every base holds copies (cp -L) of
# its files, so that the references are self-contained, with the r4 build's RRTM / RRTMG tables and without the
# -r8 builds' tables (the *_DBL files and the Thompson .dat tables: WRF real*4 computes those, as CPPWRF does):
#   P4: base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar)
#   N3: base_CN3R4 = run_N3_cpu_sp (N3's real*4 inputs, fp32id4_data.tar)
#   MY: base_CMYR4 = run_MYNN_cpu_sp (MYNN's real*4 inputs, fp32id3_data.tar)
#   X4: base_CX4R4 = run_NMP1 (WRF real*4's Noah-MP run on P1: its inputs and tables, suite_data.tar) with
#       run_P4_cpu_sp's namelist (the reference lines set sf_surface_physics 4 and radt 10: X4 of
#       tests/verify/cases/57_noahmp_opts.py)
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
for b in $BASES; do
  case $b in
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4 ;;
    N3) copy_base $D/run_N3_cpu_sp base_CN3R4 ;;
    MY) copy_base $D/run_MYNN_cpu_sp base_CMYR4 ;;
    X4) copy_base $D/run_NMP1 base_CX4R4
        cp -L $D/run_P4_cpu_sp/namelist.input base_CX4R4/namelist.input
        test -f base_CX4R4/NoahmpTable.TBL ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
for d in base_C*; do echo "== $d"; ls -la $d; cat $d/namelist.input; done | head -700
