# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the 1.8.7 fixes on main, run in /w/wrf_runs with no reference lines (flavors r8 r4; data
# suite_data.tar,fp32id_data.tar,n3_data.tar,nest3_data.tar,port_b03n_data.tar,stoch_data.tar,v17rucn_met.tar).
# All in base_M187<FL>/ (FL r8 or r4):
#   run_MY    P4 with MYJ and bldt 5, 3 min, a frame each minute;  run_MYR: resumed at 3 min for 6 min: U10E / V10E of the
#             frame at 4 min, before the surface layer's first call (module_physics_init.F:1247-1439)
#   run_MQ, run_MQR   the same with QNSE
#   run_HL    P4 with bucket_mm 1, 3 min;  run_HLR: resumed with HAILNC, HAILNCV and I_RAINNC = 16777217 written into the
#             wrfrst file (WSM6 has no hail; an integer above 2**24)
#   run_KS    P4 with Kessler, 3 min;  run_KSR: resumed with SNOWNC, SNOWNCV, GRAUPELNC, GRAUPELNCV in the file
#   run_UB    N3 with sf_urban_physics = 1, 0 (r8): SF_URBAN_PHYSICS and the variables of d01
#   run_RB    FDN with surface nudging, rinblw = 250, -1 (r8): RINBLW of d02
#   run_SV    STK with stoch_vertstruc_opt = 1, skebs_vertstruc = 0 (r4): SKEBS_VERTSTRUC
#   run_TW    P4 with a wrfinput_d01 whose first record is 6 h before the start and 1 K warmer (r8)
#   run_LC    P4 with a wrfinput_d01 without NUM_LAND_CAT, num_land_cat = 20 (r8; WRF may stop: MAY_FAIL)
#   real_NML  real.exe (r8, r4): three domains, dt 20 s with ratios 3, 3, start 01:03:01, dx 15000.0002 m,
#             base_temp 290.000015258789063: DT, DX, DY, GMT, RDX, RDY, base state of wrfinput_d01 ... d03
#   run_QS    em_quarter_ss (r4: ideal.exe) with hypsometric_opt = 2, num_land_cat = 24, 2 min, wrfrst each minute
#   run_QI    the same with s_we = 2 (MAY_FAIL: whether WRF's ideal.exe and wrf.exe run it)
# M187_SET=B (data suite_data.tar,n3_data.tar,port_b04_data.tar,fp32nb_data.tar,port_c23_data.tar,v17px_data.tar) makes
# instead, in base_M187B<FL>/:
#   run_IN    P4 with input_inname = ' wrfinput_named_d<domain>', bdy_inname = ' wrfbdy_named_d<domain>' (r8): the files of these
#             names and the ordinary defaults are P4's. Only the named files without the leading blank are 1 K warmer
#             and have other boundary values. Ignoring either substitution now reads a different file.
#   run_ON    OBN with grid_id = 1, 1; run_OS: grid_id = 2, 1 (r8; MAY_FAIL): file and nest level of the obs nudging
#   run_KN, run_KNR   KS / KSR with Noah-MP;  run_KR, run_KRR: with RUC;  run_KX, run_KXR: with Pleim-Xiu;
#   run_KA, run_KAR   with prec_acc_dt 2 min (r8): SNOWNCV, GRAUPELNCV, HAILNCV of the file, which Kessler does not set
#   run_L9    N3T20 with dt 34 s, time step ratios 3, 4 and p_lev_diags / z_lev_diags each minute (r4): the step of the
#             diagnostics in the frames of d03 (the clock's seconds: step 21, 59.5 s; steps times REAL dt: none)
#   run_TX    TW with wrfrst each minute;  run_TXR: resumed at 1 min (r8)
#   run_TN    N3 whose wrfinput_d01 and wrfinput_d02 have a record 6 h before the start, 1 K warmer (r8)
# A leg that fails is named at the end, the others are kept.
set -uo pipefail
D=${WRFREF_DATA:-/w/data} W=${WRFREF_RUNS:-/w/wrf_runs} WX=${WRFREF_WRF:-/w/wrf} SRC=${WRFREF_SRC:-/w/src}
R=$SRC/tools/gcp/wrf_ref_run.py PREP=${WRFREF_PREPARE_ONLY:+--prepare-only}
T=time_control S=2026-10-12 MAY_FAIL="run_QI" SET=${M187_SET:-}
copies() {  # copies DIR BASE FL: BASE's inputs and tables; real*4 takes its own build's radiation tables
  local f t
  mkdir -p "$1"
  for f in "$2"/*; do
    case $(basename "$f") in wrfout*|wrfrst*|auxhist*|rsl.*|*.log|*.exe|steps) ;; *) cp -L "$f" "$1"/ ;; esac
  done
  [ "$3" != r4 ] || for t in RRTM_DATA RRTMG_LW_DATA RRTMG_SW_DATA; do
    rm -f "$1/$t"; cp -L "$WX/WRF-4.8.0-r4/run/$t" "$1/" 2>/dev/null || true
  done
}
leg() {  # leg FL NAME BASE section.key=value ...
  local fl=$1 name=$2 base=$3; shift 3
  python3 "$R" "$D" "$W/base_M187$SET$fl" "$WX/wrf_$fl.exe" "$name" "$W/base_M187$SET$fl/$base" "$@" run.steps=0 $PREP
}
resume() {  # resume FL NAME FIRST DATE section.key=value ... (PATCH: python statements on the copied wrfrst file `d`)
  local fl=$1 name=$2 first=$3 at=$4 B=$W/base_M187$SET$1 f; shift 4
  python3 "$R" "$D" "$B" "$WX/wrf_$fl.exe" "$name" "$B/run_$first" "$@" $T.restart=.true. run.steps=0 --prepare-only
  find "$B/run_$name" -type l -lname "*/run_$first/*" -delete  # the first run's output, linked as if inputs
  [ -z "$PREP" ] || return 0
  for f in "$B/run_$first"/wrfrst_d0?_"$at"; do
    if [ -z "${PATCH:-}" ]; then ln -s "../run_$first/${f##*/}" "$B/run_$name/"; continue; fi
    cp -L "$f" "$B/run_$name/"
    python3 -c "
import sys, netCDF4, numpy as np
with netCDF4.Dataset(sys.argv[1], 'a') as d:
    d.set_auto_mask(False)
    pat = (np.arange(d['RAINNC'][:].size).reshape(d['RAINNC'].shape) % 7 + 1) * 0.25
$PATCH" "$B/run_$name/${f##*/}" || return
  done
  (cd "$B/run_$name" && MALLOC_PERTURB_=128 OMP_NUM_THREADS=1 ./wrf.exe > wrf.log 2>&1) || true
  if grep -q 'SUCCESS COMPLETE WRF' "$B/run_$name/wrf.log"; then echo "$name $fl SUCCESS"
  else echo "$name $fl FAILED"; tail -20 "$B/run_$name/wrf.log"; fi
}
M1="$T.run_seconds=180 $T.history_interval_s=60 $T.restart_interval=3"
M2="$T.start_minute=3 $T.run_seconds=360 $T.history_interval_s=60 $T.restart_interval=3"
real_nml() {  # real.exe on three fabricated domains (d03: d02's fields)
  local fl=$1 B=$W/base_M187$SET$1 r=$W/base_M187$SET$1/real_NML
  leg $fl NML src_N3T $T.run_seconds=0 $T.history_interval_s=60,60,60 domains.max_dom=3 domains.time_step=20 \
    domains.parent_time_step_ratio=1,3,3 domains.parent_grid_ratio=1,3,3 domains.parent_id=1,1,2 domains.grid_id=1,2,3 \
    domains.dx=15000.0002 domains.dy=15000.0002 dynamics.base_temp=290.000015258789063 \
    domains.num_metgrid_levels=34 domains.num_metgrid_soil_levels=4 $T.input_from_file=.true.,.true.,.true. \
    $T.start_hour=1,1,1 $T.start_minute=3,3,3 $T.start_second=1,1,1 $T.end_day=12,12,12 $T.end_hour=1,1,1 \
    $T.end_minute=3,3,3 $T.end_second=1,1,1 --prepare-only
  rm -rf "$r"; mkdir "$r"; cp -L "$B/run_NML/namelist.input" "$r/"; rm -rf "$B/run_NML"
  [ -z "$PREP" ] || return 0
  python3 - "$D/wrf_runs/met_N3" "$r" <<'PY' || return
import re, shutil, sys
import netCDF4
src, dst = sys.argv[1:]
t = "2026-10-12_01:03:01"
nl = open(dst + "/namelist.input").read()
n = {}
for dom in (1, 2, 3):
    out = f"{dst}/met_em.d0{dom}.{t}.nc"
    shutil.copy(f"{src}/met_em.d0{min(dom, 2)}.2026-10-12_00:00:00.nc", out)
    with netCDF4.Dataset(out, "a") as d:
        d["Times"][0] = netCDF4.stringtochar(__import__("numpy").array([t], "S19"))[0]
        n[dom] = (len(d.dimensions["west_east_stag"]), len(d.dimensions["south_north_stag"]))
        if dom == 3:
            d.grid_id, d.parent_id = 3, 2
            d.DX, d.DY = d.DX / 3, d.DY / 3
            ij = [(a - (a - 1) // 3) // 2 for a in n[2]]
            d.i_parent_start, d.j_parent_start = ij
        else:
            p = [int(getattr(d, "i_parent_start")), int(getattr(d, "j_parent_start"))]
            if dom == 2:
                ij2 = p
def put(k, v):
    global nl
    nl, c = re.subn(rf"(?mi)^(\s*{k}\s*=).*$", lambda m: m.group(1) + " " + ", ".join(map(str, v)) + ",", nl)
    assert c == 1, k
put("e_we", [n[i][0] for i in (1, 2, 3)]); put("e_sn", [n[i][1] for i in (1, 2, 3)])
put("i_parent_start", [1, ij2[0], ij[0]]); put("j_parent_start", [1, ij2[1], ij[1]])
open(dst + "/namelist.input", "w").write(nl)
open(dst + "/precision", "w").write("double\n" if "M187r8" in dst else "float\n")
print(n, ij2, ij)
PY
  (cd "$r" && for t in "$WX/WRF-4.8.0-$fl"/run/*.TBL; do ln -sf "$t" .; done
   OMP_NUM_THREADS=1 "$WX/WRF-4.8.0-$fl/main/real.exe" > wrf.log 2>&1; cat rsl.error.0000 >> wrf.log 2>/dev/null || true
   grep -q 'SUCCESS COMPLETE REAL_EM' wrf.log && echo 'SUCCESS COMPLETE WRF (real.exe)' >> wrf.log
   find . -type l -delete; rm -f rsl.*; tail -3 wrf.log)
}
ideal() {  # ideal NAME section.key=value ...: WRF real*4's ideal.exe and wrf.exe (tree of fp32par1_prep.sh)
  local name=$1 B=$W/base_M187${SET}r4 I=$WX/WRF-4.8.0-r4-qss/main/ideal.exe; shift
  leg r4 "$name" src_QSS "$@" --prepare-only
  [ -z "$PREP" ] || return 0
  (cd "$B/run_$name" && rm -f wrfinput_d01 && "$I" > ideal.txt 2>&1; tail -2 ideal.txt
   MALLOC_PERTURB_=128 OMP_NUM_THREADS=1 ./wrf.exe > wrf.log 2>&1; tail -2 wrf.log)
}
kessler() {  # kessler NAME BASE section.key=value ...: Kessler 3 min, resumed with the frozen step values in the file
  local name=$1 base=$2; shift 2
  leg $fl $name $base $M1 physics.mp_physics=1 "$@"
  PATCH="    d['SNOWNC'][:] = pat; d['SNOWNCV'][:] = pat / 8; d['GRAUPELNC'][:] = pat * 2; d['GRAUPELNCV'][:] = pat / 4
    d['HAILNC'][:] = pat * 3; d['HAILNCV'][:] = pat / 16" resume $fl ${name}R $name ${S}_00:03:00 $M2 "$@"
}
group() {  # group NAME FL
  local fl=$2
  case $1 in
  MY) leg $fl MY src_P4 $M1 physics.bl_pbl_physics=2 physics.sf_sfclay_physics=2 physics.bldt=5
      resume $fl MYR MY ${S}_00:03:00 $M2 ;;
  MQ) leg $fl MQ src_P4 $M1 physics.bl_pbl_physics=4 physics.sf_sfclay_physics=4 physics.mfshconv=0 physics.bldt=5
      resume $fl MQR MQ ${S}_00:03:00 $M2 ;;
  HL) leg $fl HL src_P4 $M1 physics.bucket_mm=1.
      PATCH="    d['HAILNC'][:] = pat; d['HAILNCV'][:] = pat / 8; d['I_RAINNC'][:] = 16777217" \
        resume $fl HLR HL ${S}_00:03:00 $M2 ;;
  KS) leg $fl KS src_P4 $M1 physics.mp_physics=1
      PATCH="    d['SNOWNC'][:] = pat; d['SNOWNCV'][:] = pat / 8; d['GRAUPELNC'][:] = pat * 2; d['GRAUPELNCV'][:] = pat / 4" \
        resume $fl KSR KS ${S}_00:03:00 $M2 ;;
  UB) leg $fl UB src_N3 $T.run_seconds=120 $T.history_interval_s=60,60 $T.restart_interval=2 physics.sf_urban_physics=1,0 ;;
  RB) python3 -I "$SRC/tools/fdda/make_wrfsfdda.py" "$D/wrf_runs/run_FDN_r8/wrffdda_d01" \
        "$W/base_M187$SET$fl/src_FDN/wrfinput_d01" "$W/base_M187$SET$fl/src_FDN/wrfsfdda_d01" --interval 30 --records 7
      python3 -I "$SRC/tools/fdda/make_wrfsfdda.py" "$D/wrf_runs/run_FDN_r8/wrffdda_d02" \
        "$W/base_M187$SET$fl/src_FDN/wrfinput_d02" "$W/base_M187$SET$fl/src_FDN/wrfsfdda_d02" --interval 30 --records 7
      leg $fl RB src_FDN fdda.grid_sfdda=1,1 "fdda.sgfdda_inname='wrfsfdda_d<domain>'" fdda.sgfdda_interval_m=30,30 \
        fdda.sgfdda_end_h=6,6 fdda.io_form_sgfdda=2 fdda.guv_sfc=0.0005,0.0008 fdda.gt_sfc=0.0005,0.0005 \
        fdda.gq_sfc=0.0005,0.0005 fdda.rinblw=250.,-1. $T.run_seconds=300 $T.history_interval_s=60,60 ;;
  SV) leg $fl SV src_STK $T.run_seconds=180 $T.history_interval_s=60 stoch.skebs=1 stoch.stoch_vertstruc_opt=1 \
        stoch.skebs_vertstruc=0 ;;
  TW) leg $fl TW src_TW $T.run_seconds=120 $T.history_interval_s=60 ;;
  LC) leg $fl LC src_LC $T.run_seconds=120 $T.history_interval_s=60 physics.num_land_cat=20 ;;
  RE) real_nml $fl ;;
  IN) leg $fl IN src_IN $T.run_seconds=120 $T.history_interval_s=60 "$T.input_inname=' wrfinput_named_d<domain>'" \
        "$T.bdy_inname=' wrfbdy_named_d<domain>'" ;;
  ON) leg $fl ON src_OBN $T.run_seconds=600 $T.history_interval_s=60,60 domains.grid_id=1,1 ;;
  OS) leg $fl OS src_OBN $T.run_seconds=600 $T.history_interval_s=60,60 domains.grid_id=2,1 ;;
  KN) kessler KN src_P4 physics.sf_surface_physics=4 ;;
  KR) kessler KR src_RUC ;;
  KX) kessler KX src_PX ;;
  KA) kessler KA src_P4 physics.prec_acc_dt=2. ;;
  L9) leg $fl L9 src_N3T20 domains.time_step=34 domains.parent_time_step_ratio=1,3,4 $T.run_seconds=340 \
        $T.history_interval_s=60,60,60 $T.restart_interval=1000 diags.p_lev_diags=1 diags.num_press_levels=3 \
        diags.press_levels=85000,50000,20000 diags.z_lev_diags=1 diags.num_z_levels=2 diags.z_levels=1000,5000 \
        $T.auxhist23_interval=1,1,1 $T.io_form_auxhist23=2 $T.frames_per_auxhist23=1000,1000,1000 \
        $T.auxhist22_interval=1,1,1 $T.io_form_auxhist22=2 $T.frames_per_auxhist22=1000,1000,1000 ;;
  TX) leg $fl TX src_TW $T.run_seconds=120 $T.history_interval_s=60 $T.restart_interval=1
      resume $fl TXR TX ${S}_00:01:00 $T.start_minute=1 $T.run_seconds=120 $T.history_interval_s=60 $T.restart_interval=1 ;;
  TN) leg $fl TN src_TN $T.run_seconds=120 $T.history_interval_s=60,60 ;;
  QS) [ -n "$PREP" ] || (cd "$W" && BASES=QSS bash "$SRC/tests/verify/refs/fp32par1_prep.sh" > "$W/qss.log" 2>&1) ||
        { echo "QSS FAILED (ideal.exe)"; tail -20 "$W/qss.log"; return; }
      [ -n "$PREP" ] || mv "$W/base_QSSR4" "$W/base_M187$SET$fl/src_QSS"
      [ -d "$W/base_M187$SET$fl/src_QSS" ] || return
      ideal QS $T.run_seconds=120 $T.history_interval_s=60 $T.restart_interval=1 domains.hypsometric_opt=2 physics.num_land_cat=24
      ideal QI $T.run_seconds=120 $T.history_interval_s=60 $T.restart_interval=1 domains.s_we=2 ;;
  esac 2>&1 | sed "s/^/$1 $fl: /"
}
for FL in ${M187_FLAVORS:-r8 r4}; do
  B=$W/base_M187$SET$FL
  rm -rf "$B"; mkdir -p "$B"
  if [ "$SET$FL" = Br4 ]; then copies "$B/src_N3T20" "$D/wrf_runs/base_N3T20R4" $FL; continue; fi
  case $FL in r8) P4=run_P4_r8 ;; r4) P4=run_P4_cpu_sp ;; esac
  copies "$B/src_P4" "$D/wrf_runs/$P4" $FL
  if [ -n "$SET" ]; then
    copies "$B/src_N3" "$D/wrf_runs/run_N3h_r8" $FL; copies "$B/src_OBN" "$D/wrf_runs/run_OBN_r8" $FL
    copies "$B/src_RUC" "$D/wrf_runs/run_RUC4_r8" $FL; copies "$B/src_PX" "$D/wrf_runs/run_PX1_r8" $FL
    cp -r "$B/src_P4" "$B/src_TW"; cp -r "$B/src_P4" "$B/src_IN"; cp -r "$B/src_N3" "$B/src_TN"
    for f in wrfinput wrfbdy; do
      cp "$B/src_IN/${f}_d01" "$B/src_IN/ ${f}_named_d01"
      cp "$B/src_IN/${f}_d01" "$B/src_IN/${f}_named_d01"
    done
    [ -n "$PREP" ] || python3 - "$B" <<'PY'
import sys
import netCDF4
import numpy as np
B = sys.argv[1]
def warmer(d, r):
    for k in ("T", "THM", "TSK"):
        if k in d.variables:
            d[k][r] = d[k][r] + 1
for f in ("src_TW/wrfinput_d01", "src_TN/wrfinput_d01", "src_TN/wrfinput_d02"):
    with netCDF4.Dataset(f"{B}/{f}", "a") as d:
        d.set_auto_mask(False)
        for v in d.variables.values():
            if v.dimensions and v.dimensions[0] == "Time":
                v[1] = v[0]
        d["Times"][0] = np.array(list("2026-10-11_18:00:00"), "S1")
        warmer(d, 0)
        print(f, [b"".join(x) for x in d["Times"][:]])
with netCDF4.Dataset(B + "/src_IN/wrfinput_named_d01", "a") as d:
    warmer(d, 0)
with netCDF4.Dataset(B + "/src_IN/wrfbdy_named_d01", "a") as d:
    for k in ("T_BXS", "T_BXE", "T_BYS", "T_BYE"):
        d[k][:] = d[k][:] * 1.01
PY
    continue
  fi
  mkdir "$B/src_N3T"; cp -L "$D/wrf_runs/run_N3T_r8/namelist.input" "$B/src_N3T/"
  if [ $FL = r4 ]; then copies "$B/src_STK" "$D/wrf_runs/run_STK_r4" $FL; continue; fi
  copies "$B/src_N3" "$D/wrf_runs/run_N3h_r8" $FL; copies "$B/src_FDN" "$D/wrf_runs/run_FDN_r8" $FL
  for v in TW LC; do cp -r "$B/src_P4" "$B/src_$v"; done
  [ -n "$PREP" ] || python3 - "$B" <<'PY'
import sys
import netCDF4
import numpy as np
B = sys.argv[1]
with netCDF4.Dataset(B + "/src_LC/wrfinput_d01", "a") as d:
    d.delncattr("NUM_LAND_CAT")
with netCDF4.Dataset(B + "/src_TW/wrfinput_d01", "a") as d:
    d.set_auto_mask(False)
    for v in d.variables.values():
        if v.dimensions and v.dimensions[0] == "Time":
            v[1] = v[0]
    d["Times"][0] = np.array(list("2026-10-11_18:00:00"), "S1")
    for k in ("T", "THM", "TSK"):
        if k in d.variables:
            d[k][0] = d[k][0] + 1
    print("TW", [b"".join(x) for x in d["Times"][:]])
PY
done
[ -z "$SET" ] || M187_GROUPS=${M187_GROUPS:-INr8 ONr8 OSr8 KNr8 KRr8 KXr8 KAr8 L9r4 TXr8 TNr8}
for g in ${M187_GROUPS:-QSr4 MYr8 MYr4 MQr8 MQr4 HLr8 HLr4 KSr8 KSr4 UBr8 RBr8 SVr4 TWr8 LCr8 REr8 REr4}; do
  while [ "$(jobs -rp | wc -l)" -ge "${M187_JOBS:-4}" ]; do sleep 1; done
  group "${g%r?}" "${g#??}" &
done
wait
rm -f "$W"/base_M187*/run_*/wrf.exe "$W"/base_M187*/run_*/*_DBL "$W"/base_M187*/src_*/*_DBL
find "$W"/base_M187* -xtype l -delete
find "$W"/base_M187* -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
[ -n "$PREP" ] || (cd "$W" && ls -la base_M187*/run_*/ base_M187*/real_NML/ | grep -E 'run_|real_|wrfout|wrfrst|wrfinput')
bad=
# every requested leg must be there: a leg that was never made has no directory to look into
[ -n "$PREP" ] || for g in ${M187_GROUPS:-QSr4 MYr8 MYr4 MQr8 MQr4 HLr8 HLr4 KSr8 KSr4 UBr8 RBr8 SVr4 TWr8 LCr8 REr8 REr4}; do
  n=${g%r?} b=$W/base_M187$SET${g#??}
  case $n in RE) want=real_NML ;; MY|MQ|HL|KS|KN|KR|KX|KA|TX) want="run_$n run_${n}R" ;; QS) want="run_QS run_QI" ;; *) want=run_$n ;; esac
  for d in $want; do [ -d "$b/$d" ] || bad="$bad ${b##*base_}/$d(missing)"; done
done
[ -n "$PREP" ] || for d in "$W"/base_M187*/run_* "$W"/base_M187*/real_NML; do
  [ -d "$d" ] || continue
  grep -q 'SUCCESS COMPLETE WRF' "$d/wrf.log" && continue
  case " $MAY_FAIL " in *" ${d##*/} "*) echo "MAY_FAIL, stopped: ${d##*base_}"; tail -15 "$d/wrf.log" ;; *) bad="$bad ${d##*base_}" ;; esac
done
[ -z "$bad" ] || { echo "WITHOUT SUCCESS:$bad"; exit 1; }
