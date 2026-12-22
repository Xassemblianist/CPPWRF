#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# after_build.sh pack ROOT KIND OUT TOOLKIT: check the programs of the build ROOT/KIND/b and write the bundle to OUT
# after_build.sh compare NEW BASE OUT TOOLKIT_BIN: min/max forms of the program NEW; its kernels against BASE's (BASE may be empty)
# Needs no GPU. gpubuild.sh calls both.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
pack() {
  local ROOT=$1 KIND=$2 OUT=$3 C=$4 TOP=$1/$2 p n=0 bad=0 l
  # every program: its libraries are the system's, except the CUDA runtime, which the bundle carries (b/cudalib, the programs' RUNPATH)
  : > "$OUT/libs.txt"
  while IFS= read -r -d '' p; do
    [ "$(head -c 4 "$p" | tail -c 3)" = ELF ] || continue
    l=$(env -u LD_LIBRARY_PATH ldd "$p" 2>&1) || { echo "ldd fails: $p: $l"; bad=1; continue; }
    if grep -F 'not found' <<< "$l" || grep -F "$C/" <<< "$l" || grep -F libcudart <<< "$l" | grep -vF " => $TOP/b/cudalib/"; then echo "a library of the build host is needed: $p"; bad=1; fi
    awk '$2 == "=>" && $3 ~ /^\// {print $1, $3}' <<< "$l" >> "$OUT/libs.txt"; n=$((n + 1))
  done < <(find "$TOP/b" -type f -perm -u+x -not -path '*/CMakeFiles/*' -print0)
  LC_ALL=C sort -u -o "$OUT/libs.txt" "$OUT/libs.txt"; echo "$n programs, $(wc -l < "$OUT/libs.txt") libraries"
  [ $bad = 0 ] && [ $n -gt 10 ] || { echo "the bundle would not run elsewhere"; return 1; }
  (cd "$TOP/b" && ctest -N) > "$OUT/ctest_list.txt"
  # everything of the build tree except objects and archives of objects
  find "$TOP/b" \( -name '*.o' -o -name '*.a' \) -type f -delete
  (cd "$TOP" && find b -type f \( -perm -u+x -o -path 'b/cudalib/*' \) -not -path '*/CMakeFiles/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/binaries.sha256"
  cp "$OUT/binaries.sha256" "$OUT/build_info.txt" "$TOP/"
  du -sh "$TOP/src" "$TOP/b"
  tar cf - --owner=0 --group=0 -C "$ROOT" "$KIND" | zstd -q -T0 -12 --long=30 -o "$OUT/cuda_$KIND.tar.zst"
  (cd "$OUT" && sha256sum "cuda_$KIND.tar.zst" > "cuda_$KIND.tar.zst.sha256"); ls -l "$OUT"
}
compare() {
  local NEW=$1 BASE=$2 OUT=$3 BIN=$4 T; T=$(mktemp -d)
  "$BIN/cuobjdump" -sass "$NEW" > "$T/new"
  python3 "$HERE/mmcount.py" "$T/new" > "$OUT/minmax.txt"; head -n 1 "$OUT/minmax.txt"; grep zero "$OUT/minmax.txt" || echo "no zero-operand min/max"
  if [ -n "$BASE" ]; then
    "$BIN/cuobjdump" -sass "$BASE" > "$T/old"
    python3 "$HERE/sassdiff.py" "$T/old" "$T/new" "$BIN/cu++filt" > "$OUT/sassdiff.txt"; head -n 40 "$OUT/sassdiff.txt" | cut -c1-300
  fi
  rm -r "$T"
}
"$@"
