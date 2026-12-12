# SPDX-License-Identifier: GPL-3.0-or-later
# LONGRUN stage A (tools/longrun/README.md) (wrfref workflow `prep`, run with `bash -e` in /w/wrf_runs, Debian 13 container, no refs lines):
# GFS 0.25 degree cycle 2026101200 f000..f168 every 6 h from NOAA open data -> WPS 4.6.0 ungrib + metgrid (the very
# binaries, geo_em, Vtable and METGRID.TBL that made the suite's 24 h / 72 h met_em files, from LR-wpskit.tar.gz)
# -> base_LRMET (29 met_em files; the 13 of f000..f072 must equal the existing ones byte for byte) -> real.exe of
# WRF-4.8.0-r8 and -r4 for 7 days (run_P4_72h_r8's namelist: P4, radt 1) -> base_LR7_r8 / base_LR7_r4 (tables of that build, the
# real*8 ones from the _DBL files as run_P4_r8 has them, wrfinput_d01, wrfbdy_d01, namelist.input, myoutfields.txt).
# Refuses to start after a failed workflow setup (setup.out), without the libmvec_intel.so preload or when the
# CPPWRF checkout is not SRC (filled by tools/longrun/dispatch.sh). Each base directory gets contents.json (the
# sha256 of its files, which stages B and C and make_data_tar.py check), base_LR7_FL also stage_a.json (the record).
set -euo pipefail
SRC=@SRC@
[ ! -s /w/out/setup.out ] || { echo "workflow setup failed:"; cat /w/out/setup.out; exit 1; }
[ -n "${LD_PRELOAD:-}" ] && [ -f "$LD_PRELOAD" ] || { echo "LD_PRELOAD ${LD_PRELOAD:-unset}: missing"; exit 1; }
python3 /w/src/tools/longrun/lrcommon.py head /w/src $SRC
KIT_URL=https://github.com/Xassemblianist/cppwrf-data/releases/download/wrfref/LR-wpskit.tar.gz
KIT_SHA=391b5a09725cb71a1e18cb93acd10af4d448c04a6b71149cfad1f44ea161a260
apt-get -qq install -y libpng16-16t64 libgomp1 > /dev/null 2>&1 || apt-get -qq install -y libpng16-16 libgomp1 > /dev/null
W=/w/wrf_runs T=/w/lrtmp; mkdir -p $T /w/lrin
# the base namelist: run_P4_72h_r8's (long72_data.tar), the reference line's settings below change it
cat > /w/lrin/namelist.input <<'NL'
&time_control
 run_days = 0,
 run_hours = 0,
 run_minutes = 0,
 run_seconds = 259200,
 start_year                          = 2026,
 start_month                         = 10,
 start_day                           = 12,
 start_hour                          = 00,
 end_year                            = 2026,
 end_month                           = 10,
 end_day = 15,
 end_hour = 00,
 interval_seconds                    = 21600,
 input_from_file                     = .true.,
 frames_per_outfile = 10000,
 restart = .false.,
 restart_interval = 2160,
 io_form_history                     = 2,
 io_form_restart                     = 2,
 io_form_input                       = 2,
 io_form_boundary                    = 2,
 debug_level                         = 0,
 iofields_filename                   = "myoutfields.txt",
 history_interval_s = 10800,
/

&domains
 time_step                           = 60,
 time_step_fract_num                 = 0,
 time_step_fract_den                 = 1,
 max_dom                             = 1,
 e_we                                = 120,
 e_sn                                = 90,
 e_vert                              = 45,
 p_top_requested                     = 5000,
 num_metgrid_levels                  = 34,
 num_metgrid_soil_levels             = 4,
 dx                                  = 15000,
 dy                                  = 15000,
 grid_id                             = 1,
 parent_id                           = 0,
 i_parent_start                      = 1,
 j_parent_start                      = 1,
 parent_grid_ratio                   = 1,
 parent_time_step_ratio              = 1,
 feedback                            = 1,
 smooth_option                       = 0,
/

&physics
 mp_physics                          = 6,
 ra_lw_physics                       = 4,
 ra_sw_physics                       = 4,
 radt                                = 1,
 sf_sfclay_physics                   = 1,
 sf_surface_physics                  = 2,
 bl_pbl_physics                      = 1,
 bldt                                = 0,
 cu_physics                          = 1,
 cudt                                = 0,
 isfflx                              = 1,
 ifsnow                              = 1,
 icloud                              = 1,
 num_soil_layers                     = 4,
 sf_urban_physics                    = 0,
/

&fdda
/

&dynamics
 hybrid_opt                          = 2,
 w_damping                           = 1,
 diff_opt                            = 1,
 km_opt                              = 4,
 diff_6th_opt                        = 0,
 diff_6th_factor                     = 0.12,
 base_temp                           = 290.,
 damp_opt                            = 3,
 zdamp                               = 5000.,
 dampcoef                            = 0.2,
 khdif                               = 0,
 kvdif                               = 0,
 non_hydrostatic                     = .true.,
 moist_adv_opt                       = 1,
 scalar_adv_opt                      = 1,
 h_mom_adv_order                     = 5,
 v_mom_adv_order                     = 3,
 h_sca_adv_order                     = 5,
 v_sca_adv_order                     = 3,
 use_theta_m                         = 1,
 epssm                               = 0.1,
 gwd_opt                             = 0,
/

&bdy_control
 spec_bdy_width                      = 5,
 specified                           = .true.,
/

&grib2
/

&namelist_quilt
 nio_tasks_per_group = 0,
 nio_groups = 1,
/
NL
cat > /w/lrin/myoutfields.txt <<'MO'
+:h:0:RUBLTEN,RVBLTEN,RTHBLTEN,RQVBLTEN,RQCBLTEN,RQIBLTEN
+:h:0:RTHCUTEN,RQVCUTEN,RQCCUTEN,RQRCUTEN,RQICUTEN,RQSCUTEN
+:h:0:RTHRATEN,RTHRATLW,RTHRATSW
+:h:0:HFX,QFX,LH,UST,ZNT,PBLH,TSK,TSLB,SMOIS,SH2O
+:h:0:GRDFLX,CHS,CHS2,CQS2,FLHC,FLQC,QSFC
+:h:0:GLW,SWDOWN,GSW
+:h:0:RAINC,RAINCV,RAINNC,NCA,W0AVG
MO
curl -fsSL --retry 5 -o $T/kit.tgz "$KIT_URL"
echo "$KIT_SHA  $T/kit.tgz" | sha256sum -c -
tar xzf $T/kit.tgz -C $T
# --- WPS, one time at a time (ungrib and metgrid treat each time on its own; disk stays < 2 GB) ---
cd $T/wps
url=https://noaa-gfs-bdp-pds.s3.amazonaws.com/gfs.20261012/00/atmos
for ((h = 0; h <= 168; h += 6)); do
  d=$(date -ud "2026-10-12 00:00 UTC + $h hours" +%Y-%m-%d_%H:00:00)
  f=gfs.t00z.pgrb2.0p25.f$(printf %03d $h)
  curl -fsS --retry 5 -o $T/$f "$url/$f"
  rm -f GRIBFILE.* FILE:*; ln -s $T/$f GRIBFILE.AAA
  sed -i -E -e "s/^ *start_date *=.*/ start_date = '$d',/" -e "s/^ *end_date *=.*/ end_date   = '$d',/" namelist.wps
  ./ungrib.exe > $T/ungrib_$h.log 2>&1; grep -q "Successful completion of ungrib" $T/ungrib_$h.log
  rm -f $T/$f
  ./metgrid.exe > $T/metgrid_$h.log 2>&1; grep -q "Successful completion of metgrid" $T/metgrid_$h.log
  echo "WPS f$h $d $(md5sum met_em.d01.$d.nc | cut -c1-32)"
done
rm -f FILE:* GRIBFILE.*
P=$T/pub  # published (moved to $W) only at the end, when every step passed
mkdir -p $P/base_LRMET && mv met_em.d01.*.nc $P/base_LRMET/
cd $P/base_LRMET
[ "$(ls met_em.d01.* | wc -l)" = 29 ]
md5sum -c $T/known_met_em.md5  # f000..f072: identical to the suite's met_em files (fails the prep otherwise)
# --- real.exe, both precisions, through wrf_ref_run.py --prepare-only (the namelist exactly as a reference line) ---
SETS="time_control.run_seconds=604800 time_control.history_interval_s=10800 time_control.restart_interval=720
  time_control.end_day=19 time_control.end_hour=00 run.steps=0"
for fl in r8 r4; do
  B=$T/tbl_$fl; mkdir -p $B
  R=/w/wrf/WRF-4.8.0-$fl/run
  for x in $R/*.TBL* $R/*.tbl $R/CAMtr_volume_mixing_ratio* $R/ozone*.formatted $R/RRTM_DATA* $R/RRTMG_LW_DATA* $R/RRTMG_SW_DATA*; do
    cp -L "$x" $B/
  done
  if [ $fl = r8 ]; then for x in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do cp $B/${x}_DBL $B/$x; done; fi
  cp /w/lrin/namelist.input /w/lrin/myoutfields.txt $B/
  python3 /w/src/tools/gcp/wrf_ref_run.py /w/data $T/pre /w/wrf/wrf_$fl.exe LR7_$fl $B $SETS \
    run.real=WRF-4.8.0-$fl/main/real.exe:$P/base_LRMET --prepare-only
  ( cd $T/pre/run_LR7_$fl && OMP_NUM_THREADS=1 ./real.exe > real.log 2>&1 )
  grep -q "SUCCESS COMPLETE REAL_EM" $T/pre/run_LR7_$fl/real.log $T/pre/run_LR7_$fl/rsl.error.0000 2>/dev/null
  O=$P/base_LR7_$fl; mkdir -p $O
  cp $B/* $O/
  cp $T/pre/run_LR7_$fl/namelist.input $T/pre/run_LR7_$fl/wrfinput_d01 $T/pre/run_LR7_$fl/wrfbdy_d01 $O/
  cp $T/pre/run_LR7_$fl/real.log $O/real.log.txt
  echo "REAL $fl $(md5sum $O/wrfinput_d01 $O/wrfbdy_d01 | cut -c1-32 | tr '\n' ' ')"
done
# --- the Kaggle fallback (tools/longrun/kaggle_straight.sh): wrf.exe of both builds with the Debian 13 libraries it
# loads (glibc 2.41's libm / libmvec included: bit identity needs them) and libmvec_intel.so, run through this ld.so ---
K=$P/base_LRKAGGLE; mkdir -p $K/lib
for fl in r8 r4; do cp -L /w/wrf/WRF-4.8.0-$fl/main/wrf.exe $K/wrf_$fl.exe; done
cp -L /w/libmvec_intel.so $K/lib/
for f in $(ldd $K/wrf_r8.exe $K/wrf_r4.exe /w/libmvec_intel.so | awk '/=> \// {print $3}' | sort -u); do cp -L "$f" $K/lib/; done
cp -L /lib64/ld-linux-x86-64.so.2 $K/
ldd $K/wrf_r8.exe | awk '{print $1}' > $K/LIBS.txt
# the stage's record (tools/longrun/README.md): the tools' commit, the kit, the builds, the met_em files
for fl in r8 r4; do
  python3 - $P $fl $T/kit.tgz /w/wrf/WRF-4.8.0-$fl/main > $P/base_LR7_$fl/stage_a.json <<'EOF'
import json, os, sys
sys.path.insert(0, "/w/src/tools/longrun")
from lrcommon import head, sha256 as sha
p, fl, kit, main = sys.argv[1:]
src = head("/w/src")
assert src, "the tools' commit cannot be read"
met = os.path.join(p, "base_LRMET")
print(json.dumps({"flavor": fl, "src": src, "kit": sha(kit), "real_exe": sha(os.path.join(main, "real.exe")),
                  "wrf_exe": sha(os.path.join(main, "wrf.exe")), "preload": sha(os.environ["LD_PRELOAD"]),
                  "met_em": {f: sha(os.path.join(met, f)) for f in sorted(os.listdir(met))}}, indent=1, sort_keys=True))
EOF
done
for d in $P/base_*; do python3 /w/src/tools/longrun/lrcommon.py contents $d; done
mv $P/base_* $W/
rm -rf $T
