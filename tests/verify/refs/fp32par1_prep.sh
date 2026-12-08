# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 parity references (tests/verify/refs/fp32par1_refs.txt), run in /w/wrf_runs. BASES (set by
# a line before this script in the dispatch's prep) names the bases of a dispatch; every base holds copies (cp -L) of
# its files, so that the references are self-contained:
#   P4:  base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar) with the r4 build's RRTM / RRTMG tables and
#        without the -r8 builds' tables (as tests/verify/refs/fp32cov2_prep.sh)
#   QSS: base_QSSR4 = WRF's em_quarter_ss (ideal_case 2) initialised by WRF real*4's ideal.exe: the r4 build tree
#        compiled once more with `./compile em_quarter_ss` (in a copy, so that the r4 wrf.exe of the runs stays the
#        cached build's), the namelist of the FP64 reference run_qss (fp32par1_qss_namelist.input) and WRF's
#        test/em_quarter_ss/input_sounding; ideal.exe's wrfinput_d01 is the reference's input
set -e
D=/w/data/wrf_runs
R4=/w/wrf/WRF-4.8.0-r4
SRC=/w/src
copy_base() {  # copy_base SRC DEST: the run directory's files but outputs, logs, executables and steps/
  rm -rf "$2"; mkdir "$2"
  for f in "$1"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|rsl.*|*.log|*.exe|auxhist*) ;; *) if [ -f "$f" ]; then cp -L "$f" "$2"/; fi ;; esac
  done
  rm -f "$2"/*_DBL "$2"/freezeH2O.dat "$2"/qr_acr_qg_V4.dat "$2"/qr_acr_qsV2.dat
  for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do rm -f "$2/$t"; cp -L $R4/run/$t "$2"/; done
}
ideal_qss() {  # base_QSSR4: ideal.exe of WRF real*4 (em_quarter_ss)
  apt-get -qq install -y build-essential gfortran m4 perl tcsh file libnetcdf-dev libnetcdff-dev > /dev/null
  mkdir -p /opt/netcdf && for d in bin include; do ln -sfn /usr/$d /opt/netcdf/$d; done
  ln -sfn /usr/lib/x86_64-linux-gnu /opt/netcdf/lib
  export NETCDF=/opt/netcdf WRFIO_NCD_LARGE_FILE_SUPPORT=1
  T=/w/wrf/WRF-4.8.0-r4-qss
  rm -rf $T; cp -a $R4 $T
  grep -E '^(PROMOTION|RWORDSIZE|FCOPTIM)\b' $T/configure.wrf
  (cd $T && ./compile em_quarter_ss -j "$(nproc)" > compile_qss.log 2>&1 || ./compile em_quarter_ss -j 1 >> compile_qss.log 2>&1 || true)
  test -x $T/main/ideal.exe || { tail -40 $T/compile_qss.log; exit 1; }
  md5sum $T/main/ideal.exe $T/main/wrf.exe $R4/main/wrf.exe
  rm -rf base_QSSR4; mkdir base_QSSR4
  cp $SRC/tests/verify/refs/fp32par1_qss_namelist.input base_QSSR4/namelist.input
  cp -L $T/test/em_quarter_ss/input_sounding base_QSSR4/
  (cd base_QSSR4 && $T/main/ideal.exe > ideal.log 2>&1; grep -q 'SUCCESS COMPLETE IDEAL' ideal.log || { tail -20 ideal.log; exit 1; })
  rm -f base_QSSR4/rsl.* ; mv base_QSSR4/ideal.log base_QSSR4/ideal_r4.txt
}
for b in $BASES; do
  case $b in
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4 ;;
    QSS) ideal_qss ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
for d in base_*; do echo "== $d"; ls -la $d; cat $d/namelist.input; done | head -700
