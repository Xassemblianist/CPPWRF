# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep of the plain nested history (no output stream option), run in /w/wrf_runs with no reference lines; FL (set
# by a line before this script in the dispatch's prep): r8 or r4. base_P03H<FL>/run_P03H: N3T20's inputs with d01's step
# 60 s, 2 min, history every 60 / 20 / 20 s, four records per file on d02 and d03. In d01's last step the grandchild's
# records of 100 s are written twice by WRF (med_last_solve_io, then med_before_solve_io), across a file change of d03.
set -euo pipefail
D=${WRFREF_DATA:-/w/data} X=${WRFREF_WRF:-/w/wrf}/wrf_$FL.exe W=${WRFREF_RUNS:-/w/wrf_runs}
R=${WRFREF_SRC:-/w/src}/tools/gcp/wrf_ref_run.py B=$W/base_P03H$FL
PREP=${WRFREF_PREPARE_ONLY:+--prepare-only}
rm -rf "$B"
mkdir -p "$B/src_N3"
for f in "$D/wrf_runs/run_N3T20_$FL"/*; do
  case $(basename "$f") in wrfout*|wrfrst*|auxhist*|rsl.*|*.log|*.exe|steps) ;; *) cp -L "$f" "$B/src_N3/" ;; esac
done
T=time_control
python3 "$R" "$D" "$B" "$X" P03H "$B/src_N3" $T.run_seconds=120 $T.history_interval_s=60,20,20 \
  $T.frames_per_outfile=1000,4,4 domains.time_step=60 run.steps=0 $PREP || { tail -20 "$B/run_P03H/wrf.log"; exit 1; }
rm -f "$B/run_P03H/wrf.exe"
find "$B" -type l | while read -r f; do ln -sfnr "$(readlink -f "$f")" "$f"; done
f=$(find "$B" -type l ! -lname '../*'; find "$B" -xtype l)
[ -z "$f" ] || { echo "links out of $B: $f"; exit 1; }
