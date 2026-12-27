# SPDX-License-Identifier: GPL-3.0-or-later
# wrfref prep for tests/verify/refs/restart_noinput_refs.txt, run in /w/wrf_runs: run_P01HR_r8 without its wrfinput and
# history files, its wrfrst files under a name the runner links (rst_inname); base_RNP: its inputs and tables alone. WRFREF_DATA: another place of the data.
set -e
S=${WRFREF_DATA:-/w/data}/wrf_runs/run_P01HR_r8
rm -rf base_RNI; mkdir base_RNI
for f in "$S"/*; do
  case ${f##*/} in wrfinput_*|wrfout_*|wrfrst_*|rsl.*|*.log) ;; *) if [ -f "$f" ]; then cp -L "$f" base_RNI/; fi ;; esac
done
for d in 01 02; do cp -L "$S/wrfrst_d${d}_2026-10-12_00:30:00" "base_RNI/seed_d${d}_2026-10-12_00:30:00"; done
sed -i "/^[[:space:]]*&time_control/a\\ rst_inname = 'seed_d<domain>_<date>'," base_RNI/namelist.input
grep -q "seed_d<domain>_<date>" base_RNI/namelist.input
test -f base_RNI/wrfbdy_d01
if ls base_RNI/wrfinput* 2> /dev/null; then echo "wrfinput still there"; exit 1; fi
rm -rf base_RNP; mkdir base_RNP
for f in "$S"/*; do
  case ${f##*/} in wrfinput_d02|wrfout_*|wrfrst_*|rsl.*|*.log) ;; *) if [ -f "$f" ]; then cp -L "$f" base_RNP/; fi ;; esac
done
test -f base_RNP/wrfinput_d01
