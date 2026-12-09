# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the FP32 parity references, part 2 (tests/verify/refs/fp32par2_refs.txt), run in /w/wrf_runs. BASES
# (set by a line before this script in the dispatch's prep) names the bases of a dispatch; every base holds copies
# (cp -L) of its files, so that the references are self-contained, with the r4 build's RRTM / RRTMG tables and without
# the -r8 builds' tables (as tests/verify/refs/fp32cov2_prep.sh and fp32par1_prep.sh):
#   P4:    base_CP4R4 = run_P4_cpu_sp (P4's real*4 inputs, fp32id_data.tar)
#   P4SSO: base_CP4SSO = base_CP4R4 with VAR_SSO = VAR**2 (in REAL) and GOT_VAR_SSO = 1 in wrfinput_d01, which
#          topo_wind = 1 requires (start_em.F); the FP64 TW1 / TW4 inputs are made the same way
#   PXMET: base_PXMET = run_P4_r8's met_em files at 00 and 06 UTC with IMPERV and CANFRA (tests/verify/refs/px_prep.sh,
#          real_exe_data.tar) for WRF real*4's real.exe (Pleim-Xiu and RUC with 2 and 6 soil levels)
#   X4:    base_CX4R4 = run_NMP1 (suite_data.tar) with run_P4_cpu_sp's namelist (fp32cov2_prep.sh's X4)
#   MY:    base_CMYR4 = run_MYNN_cpu_sp (fp32id3_data.tar);  P6: base_CP6R4 = run_P6_cpu_sp (fp32id2_data.tar)
#   OML:   base_COMLR4 = run_OML1_r4 (ocean_data.tar);   PWP: base_CPWPR4 = run_PWP1_r4 (pwp_data.tar)
#   SF:    base_CSF1R4 = run_SF1_r4 (sfdda_data.tar);    LK:  base_CLK1R4 = run_LK1_r4 (v17fp32lu_data.tar)
#   IDEAL: WRF's idealized cases initialised by WRF real*4's ideal.exe: the r4 build tree compiled once more (in a
#          copy) with `./compile em_quarter_ss`, then (WRF builds its 2D cases only without nesting) in a second copy
#          configured as the r4 build but with nesting 0 (`configure` option 32, nesting 0, as the FP64 references'
#          ideal builds) em_squall2d_x / em_squall2d_y / em_grav2d_x / em_hill2d_x, each case's wrf.exe kept as
#          /w/wrf/WRF-4.8.0-r4-ideal0/wrf_<case>.exe (the references' run.wrf); each
#          base holds the case's ideal.exe output from the namelist of its FP64 reference (fp32par1_qss_namelist.input,
#          fp32par2_{sqx,sqy,grv,hil}_namelist.input) and WRF's test/<case>/input_sounding (the FP64 references'
#          soundings, byte for byte): base_QSSR4 (as fp32par1_prep.sh), base_SQXR4, base_SQYR4, base_GRVR4, base_HILR4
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
sso() {  # base_CP4SSO: base_CP4R4 with VAR_SSO = VAR**2 and GOT_VAR_SSO = 1
  copy_base $D/run_P4_cpu_sp base_CP4SSO
  python3 - base_CP4SSO/wrfinput_d01 <<'PY'
import sys
import netCDF4
import numpy as np
d = netCDF4.Dataset(sys.argv[1], "a")
d.set_auto_maskandscale(False)
var = np.asarray(d["VAR"][:], dtype=np.float32)
d["VAR_SSO"][:] = var * var
d["GOT_VAR_SSO"][:] = 1
print("VAR_SSO max", float((var * var).max()))
d.close()
PY
}
pxmet() {  # base_PXMET (tests/verify/refs/px_prep.sh)
  (cd /w/wrf_runs && bash -e $SRC/tests/verify/refs/px_prep.sh)
}
ideal_case() {  # ideal_case TREE TAG CASE NAMELIST: ./compile CASE in TREE, ideal.exe in base_<TAG>R4
  local T=$1 tag=$2 case=$3 nml=$4 b
  rm -f $T/main/ideal.exe $T/main/wrf.exe
  (cd $T && ./compile $case -j "$(nproc)" > compile_$case.log 2>&1 || ./compile $case -j 1 >> compile_$case.log 2>&1 || true)
  test -x $T/main/ideal.exe || { tail -40 $T/compile_$case.log; exit 1; }
  cp $T/main/wrf.exe $T/wrf_$case.exe
  md5sum $T/main/ideal.exe $T/main/wrf.exe $R4/main/wrf.exe
  b=base_$(echo $tag | tr a-z A-Z)R4
  rm -rf $b; mkdir $b
  cp $SRC/tests/verify/refs/${nml}_namelist.input $b/namelist.input
  cp -L $T/test/$case/input_sounding $b/
  (cd $b && $T/main/ideal.exe > ideal.log 2>&1; grep -q 'SUCCESS COMPLETE IDEAL' ideal.log || { tail -20 ideal.log; exit 1; })
  rm -f $b/rsl.* ; mv $b/ideal.log $b/ideal_r4.txt
  md5sum $b/input_sounding $b/wrfinput_d01
}
ideal() {  # the IDEAL bases
  apt-get -qq install -y build-essential gfortran m4 perl tcsh file libnetcdf-dev libnetcdff-dev > /dev/null
  mkdir -p /opt/netcdf && for d in bin include; do ln -sfn /usr/$d /opt/netcdf/$d; done
  ln -sfn /usr/lib/x86_64-linux-gnu /opt/netcdf/lib
  export NETCDF=/opt/netcdf WRFIO_NCD_LARGE_FILE_SUPPORT=1
  T=/w/wrf/WRF-4.8.0-r4-ideal
  rm -rf $T; cp -a $R4 $T
  grep -E '^(PROMOTION|RWORDSIZE|FCOPTIM)\b' $T/configure.wrf
  ideal_case $T qss em_quarter_ss fp32par1_qss
  T0=/w/wrf/WRF-4.8.0-r4-ideal0
  rm -rf $T0; cp -a $R4 $T0
  (cd $T0 && ./clean -a > clean.log 2>&1 && printf '32\n0\n' | ./configure > configure.out 2>&1)
  grep -E '^(PROMOTION|RWORDSIZE|FCOPTIM|DMPARALLEL)\b' $T0/configure.wrf
  diff <(grep -E '^(PROMOTION|RWORDSIZE|FCOPTIM|FCBASEOPTS_NO_G)\b' $R4/configure.wrf) \
       <(grep -E '^(PROMOTION|RWORDSIZE|FCOPTIM|FCBASEOPTS_NO_G)\b' $T0/configure.wrf)
  for c in sqx:em_squall2d_x:fp32par2_sqx sqy:em_squall2d_y:fp32par2_sqy grv:em_grav2d_x:fp32par2_grv \
           hil:em_hill2d_x:fp32par2_hil; do
    IFS=: read -r tag case nml <<< "$c"
    ideal_case $T0 $tag $case $nml
  done
}
for b in $BASES; do
  case $b in
    P4) copy_base $D/run_P4_cpu_sp base_CP4R4 ;;
    P4SSO) sso ;;
    PXMET) pxmet ;;
    X4) copy_base $D/run_NMP1 base_CX4R4
        cp -L $D/run_P4_cpu_sp/namelist.input base_CX4R4/namelist.input
        test -f base_CX4R4/NoahmpTable.TBL ;;
    MY) copy_base $D/run_MYNN_cpu_sp base_CMYR4 ;;
    P6) copy_base $D/run_P6_cpu_sp base_CP6R4 ;;
    OML) copy_base $D/run_OML1_r4 base_COMLR4 ;;
    PWP) copy_base $D/run_PWP1_r4 base_CPWPR4 ;;
    SF) copy_base $D/run_SF1_r4 base_CSF1R4; test -f base_CSF1R4/wrffdda_d01; test -f base_CSF1R4/wrfsfdda_d01 ;;
    LK) copy_base $D/run_LK1_r4 base_CLK1R4 ;;
    IDEAL) ideal ;;
    *) echo "unknown base $b"; exit 1 ;;
  esac
done
for d in base_*; do echo "== $d"; ls -la $d; cat $d/namelist.input 2>/dev/null; done | head -1500
