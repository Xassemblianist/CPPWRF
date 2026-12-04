# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for the offline one-way nesting references (tests/verify/refs/ndown_refs.txt), run in /w/wrf_runs: WRF
# 4.8.0's run_1way workflow (test/em_real/run_1way.tar, namelist.input.ndown_1/2/3) on N3's domains, for each flavor
# (r8: run_N3h_r8 of n3_data.tar; r4: run_N3_cpu_sp of fp32id4_data.tar with the r4 build's RRTMG tables):
#   base_NDC_<fl>: the coarse run, N3's d01 alone (max_dom 1), 1 h, history every 20 min (and its 3-step run, steps/)
#   base_NDN_<fl>: ndown.exe on that wrfout_d01 and N3's real.exe wrfinput_d02 as wrfndi_d02 (max_dom 2,
#                  interval_seconds 1200, io_form_auxinput2 2): wrfinput_d02, wrfbdy_d02
#   base_NDF_<fl>: the fine run's inputs, ndown's wrfinput_d02 / wrfbdy_d02 as wrfinput_d01 / wrfbdy_d01, N3's d02
#                  grid as domain 1 (121 x 91, 5 km, time step 30 s); ndown_refs.txt runs it (run_NDF_<fl>).
set -e
D=/w/data/wrf_runs
RUN=/w/src/tools/gcp/wrf_ref_run.py
cat > /w/ndown_nl.py << 'EOF'
import re, sys
def setkey(nl, sec, key, val):  # as tools/gcp/wrf_ref_run.py
    m = re.search(rf"&{sec}\b(.*?)\n\s*/", nl, re.S | re.I)
    body = m.group(1)
    pat = re.compile(rf"^[ \t]*{key}\s*=.*$", re.M | re.I)
    line = f" {key} = {val},"
    body = pat.sub(line, body) if pat.search(body) else body + "\n" + line
    return nl[:m.start(1)] + body + nl[m.end(1):]
src, dst = sys.argv[1:3]
nl = open(src).read()
nl = re.sub(r"^\s*history_interval\s*=.*\n", "", nl, flags=re.M)
for a in sys.argv[3:]:
    k, v = a.split("=", 1)
    sec, key = k.split(".", 1)
    nl = setkey(nl, sec, key, v)
open(dst, "w").write(nl)
EOF
COMMON="time_control.run_days=0 time_control.run_hours=0 time_control.run_minutes=0 time_control.run_seconds=3600
 time_control.end_year=2026,2026 time_control.end_month=10,10 time_control.end_day=12,12 time_control.end_hour=01,01
 time_control.end_minute=00,00 time_control.end_second=00,00 time_control.interval_seconds=1200"
for fl in r8 r4; do
  if [ $fl = r8 ]; then src=$D/run_N3h_r8; else src=$D/run_N3_cpu_sp; fi
  W=/w/wrf/WRF-4.8.0-$fl
  ls -la $W/main/ndown.exe $W/main/wrf.exe
  if [ $fl = r8 ] && [ ! -f $W/main/ndown.exe.orig ]; then
    # WRF 4.8.0's -r8 ndown.exe stops at its first time (ndown_em.F:432, "Fortran runtime error: End of record"): the
    # list-directed WRITE of the debug message 'CFV' (ten REAL*8 values) overflows CHARACTER(LEN=256) message. The
    # reference ndown.exe of the r8 build has that buffer 512 long: ndown_em.f90 of the build recompiled and relinked with
    # the build's own commands (its compile.log); the object code of every subroutine but the main program unchanged
    # (compared below)
    apt-get -qq install -y gfortran libnetcdf-dev libnetcdff-dev > /dev/null 2>&1
    mkdir -p /opt/netcdf && ln -sfn /usr/include /opt/netcdf/include && ln -sfn /usr/lib/x86_64-linux-gnu /opt/netcdf/lib
    gfortran --version | head -1
    (
      cd $W/main
      cp ndown_em.o ndown_em.o.orig; cp ndown.exe ndown.exe.orig
      grep -n 'CHARACTER (LEN=256)     :: message$' ndown_em.f90
      sed -i 's/^   CHARACTER (LEN=256)     :: message$/   CHARACTER (LEN=512)     :: message/' ndown_em.f90
      gfortran -o ndown_em.o -c -O2 -ftree-vectorize -funroll-loops -w -ffree-form -ffree-line-length-none \
        -fconvert=big-endian -frecord-marker=4 -fallow-argument-mismatch -fallow-invalid-boz -I../dyn_em \
        -I$W/external/esmf_time_f90 -I$W/main -I$W/external/io_netcdf -I$W/external/io_int -I$W/frame -I$W/share \
        -I$W/phys -I$W/wrftladj -I$W/chem -I$W/inc -I/opt/netcdf/include -fdefault-real-8 ndown_em.f90
      gfortran -o ndown.exe -O2 -ftree-vectorize -funroll-loops -w -ffree-form -ffree-line-length-none \
        -fconvert=big-endian -frecord-marker=4 -fallow-argument-mismatch -fallow-invalid-boz ndown_em.o \
        ../dyn_em/module_initialize_real.o libwrflib.a $W/external/fftpack/fftpack5/libfftpack.a \
        $W/external/io_grib1/libio_grib1.a $W/external/io_grib_share/libio_grib_share.a \
        $W/external/io_int/libwrfio_int.a -L$W/external/esmf_time_f90 -lesmf_time $W/external/RSL_LITE/librsl_lite.a \
        $W/frame/module_internal_header_util.o $W/frame/pack_utils.o -L$W/external/io_netcdf -lwrfio_nf \
        -L/opt/netcdf/lib -lnetcdff -lnetcdf -L/usr/lib/x86_64-linux-gnu -L/usr/lib/x86_64-linux-gnu/hdf5/serial \
        -lnetcdf -L/usr/lib/x86_64-linux-gnu -lnetcdff -Wl,-z,relro -Wl,-z,now -lnetcdf -lnetcdf -lm
      for fn in vert_cor_ vertical_interp_ inter_ coeff_mon_ land_percentages_ check_consistency_ check_consistency2_ \
                init_domain_constants_em_ptr_; do
        a=$(objdump -d --no-show-raw-insn ndown_em.o.orig | awk -v f="<$fn>:" '$2==f{p=1;next} /^[0-9a-f]+ </{p=0} p' | sed -e 's/^ *[0-9a-f]*://' -e 's/[0-9a-f]\{2,\} </</g' -e 's/#.*//' | md5sum)
        b=$(objdump -d --no-show-raw-insn ndown_em.o | awk -v f="<$fn>:" '$2==f{p=1;next} /^[0-9a-f]+ </{p=0} p' | sed -e 's/^ *[0-9a-f]*://' -e 's/[0-9a-f]\{2,\} </</g' -e 's/#.*//' | md5sum)
        echo "CODE $fn $([ "$a" = "$b" ] && echo same || echo DIFFERENT)"
      done
      md5sum ndown.exe.orig ndown.exe
    )
  fi
  # the inputs and tables of the base (and the r4 build's RRTMG tables)
  B=base_NDI_$fl; rm -rf $B; mkdir $B
  for f in "$src"/*; do if [ -f "$f" ]; then cp -L "$f" $B/; fi; done
  rm -f $B/wrfout_* $B/wrfrst_* $B/rsl.* $B/*.log $B/auxhist*
  if [ $fl = r4 ]; then for t in RRTMG_LW_DATA RRTMG_SW_DATA; do cp -L $W/run/$t $B/; done; fi
  # 1. the coarse run (namelist.input.ndown_1)
  mkdir -p prep_$fl
  python3 $RUN /w/wrf_runs prep_$fl /w/wrf/wrf_$fl.exe NDC_$fl base_NDI_$fl domains.max_dom=1 \
    time_control.run_seconds=3600 time_control.history_interval_s=1200
  rm -rf base_NDC_$fl; mv prep_$fl/run_NDC_$fl base_NDC_$fl
  # 2. ndown.exe (namelist.input.ndown_2)
  N=base_NDN_$fl; rm -rf $N; mkdir $N
  for f in $B/*; do case ${f##*/} in wrf*|namelist*) ;; *) ln -s "$(readlink -f "$f")" $N/;; esac; done
  cp base_NDC_$fl/wrfout_d01_2026-10-12_00:00:00 $N/
  cp $B/wrfinput_d02 $N/wrfndi_d02
  python3 /w/ndown_nl.py $B/namelist.input $N/namelist.input $COMMON domains.max_dom=2 \
    time_control.io_form_auxinput2=2
  (cd $N && ulimit -s unlimited && $W/main/ndown.exe > ndown.log 2>&1) || true
  grep -v '^ *$' $N/ndown.log | tail -60
  if ! grep -q 'SUCCESS COMPLETE NDOWN_EM INIT' $N/ndown.log; then  # again with WRF's debug messages
    sed -i 's/^ *debug_level *=.*/ debug_level = 300,/' $N/namelist.input
    (cd $N && ulimit -s unlimited && $W/main/ndown.exe > ndown_debug.log 2>&1) || true
    grep -v '^ *$' $N/ndown_debug.log | tail -120
    exit 1
  fi
  ls -la $N
  # 3. the fine run's inputs (namelist.input.ndown_3)
  F=base_NDF_$fl; rm -rf $F; mkdir $F
  for f in $B/*; do case ${f##*/} in wrf*|namelist*) ;; *) ln -s "$(readlink -f "$f")" $F/;; esac; done
  cp $N/wrfinput_d02 $F/wrfinput_d01
  cp $N/wrfbdy_d02 $F/wrfbdy_d01
  python3 /w/ndown_nl.py $B/namelist.input $F/namelist.input $COMMON domains.max_dom=1 domains.time_step=30 \
    domains.e_we=121 domains.e_sn=91 domains.dx=5000 domains.dy=5000
  rm -rf prep_$fl
done
