#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The VM side of tools/gcp/buildbox.sh (an on-demand GCP spot VM that builds CPPWRF). Subcommands:
#   sudo buildbox_vm.sh setup         bake: Debian 13 packages (gcc 14, CMake, Ninja, ccache, NetCDF, Open MPI),
#                                     CUDA 13.1.115 nvcc from NVIDIA's debian13 repository (ptxas 13.0 miscompiles
#                                     sm_120), this script as /usr/local/bin/buildbox_vm, the idle timer
#   buildbox_vm.sh idle               (root, systemd timer every minute) no build / transfer for IDLE minutes
#                                     (metadata buildbox-idle-min, default 20) since boot or the last activity:
#                                     the VM deletes itself through the Compute API (poweroff if that fails)
#   buildbox_vm.sh recv JOB           (stdin: zstd tar) unpack a job (job.env, source bundle / patch) to ~/bb/JOB
#   buildbox_vm.sh build JOB          (detached) source checkout + configure + build of every config in parallel
#   buildbox_vm.sh wait JOB           follow the job's log until it ends; exit status = the build's
#   buildbox_vm.sh send JOB           (stdout: zstd tar) the products of every config (see products())
set -uo pipefail
cmd=${1:-}; shift || true
BB=${HOME:-/root}/bb
STAMP=/var/lib/buildbox/last

products() {  # build dir -> the file list shipped back: binaries, shared libraries (static ones with WITH_LIBS=1),
  # CMake / CTest metadata, generated files; no object files
  local b=$1 x=(); [ "${WITH_LIBS:-0}" = 1 ] || x=(-name '*.a' -prune -o)
  ( cd "$b" && find . -path '*/CMakeFiles' -prune -o "${x[@]}" -type f \( -perm -u+x -o -name '*.so*' -o -name '*.a' \
      -o -name CMakeCache.txt -o -name CTestTestfile.cmake -o -name '*.inc' -o -name '*.json' -o -name '*.cmake' \
      -o -name '*.txt' -o -name '*.py' \) ! -name '*.o' -print -o -type l -path './cudart/*' -print )
  # (the cudart symlinks too: libcudart.so.13 -> libcudart.so.13.x.y is the name the binaries load)
}

case $cmd in
setup)
  set -e
  export DEBIAN_FRONTEND=noninteractive
  apt-get -qq update
  apt-get -qq install -y build-essential g++ gfortran cmake ninja-build ccache git zstd rsync python3 pkg-config curl \
    libnetcdf-dev libnetcdff-dev libopenmpi-dev openmpi-bin > /dev/null
  cd /var/tmp
  curl -fsSLO https://developer.download.nvidia.com/compute/cuda/repos/debian13/x86_64/cuda-keyring_1.1-1_all.deb
  dpkg -i cuda-keyring_1.1-1_all.deb > /dev/null
  apt-get -qq update
  V=13.1.115-1
  apt-get -qq install -y cuda-nvcc-13-1=$V cuda-crt-13-1=$V cuda-cccl-13-1=$V cuda-nvtx-13-1=$V \
    cuda-culibos-dev-13-1=$V cuda-profiler-api-13-1=$V cuda-cudart-dev-13-1 cuda-driver-dev-13-1 cuda-cuobjdump-13-1 > /dev/null
  apt-mark hold cuda-nvcc-13-1 cuda-crt-13-1 cuda-cccl-13-1 > /dev/null
  ln -sfn /usr/local/cuda-13.1 /usr/local/cuda
  apt-get -qq clean
  install -m 755 "$0" /usr/local/bin/buildbox_vm
  mkdir -p /var/lib/buildbox
  cat > /etc/systemd/system/buildbox-idle.service << 'EOF'
[Unit]
Description=buildbox idle check (deletes the VM after the idle time)
[Service]
Type=oneshot
ExecStart=/usr/local/bin/buildbox_vm idle
EOF
  cat > /etc/systemd/system/buildbox-idle.timer << 'EOF'
[Unit]
Description=buildbox idle check every minute
[Timer]
OnBootSec=1min
OnUnitActiveSec=1min
[Install]
WantedBy=timers.target
EOF
  # a fresh boot starts the idle clock (the stamp is from the bake otherwise)
  cat > /etc/systemd/system/buildbox-boot.service << 'EOF'
[Unit]
Description=buildbox idle clock starts at boot
[Service]
Type=oneshot
ExecStart=/bin/sh -c 'mkdir -p /var/lib/buildbox && touch /var/lib/buildbox/last'
[Install]
WantedBy=multi-user.target
EOF
  systemctl daemon-reload
  systemctl enable buildbox-idle.timer buildbox-boot.service > /dev/null 2>&1
  echo 'export PATH=/usr/local/cuda/bin:$PATH' > /etc/profile.d/cuda.sh
  /usr/local/cuda/bin/nvcc --version | tail -2
  gcc --version | head -1; cmake --version | head -1
  ;;
idle)
  md() { curl -fs -H Metadata-Flavor:Google "http://metadata.google.internal/computeMetadata/v1/$1"; }
  mkdir -p /var/lib/buildbox; [ -f $STAMP ] || touch $STAMP
  if pgrep -f 'buildbox_vm(\.sh)? (recv|build|wait|send)' > /dev/null || pgrep -x ninja > /dev/null \
     || pgrep -x cmake > /dev/null; then
    touch $STAMP; exit 0
  fi
  lim=$(md instance/attributes/buildbox-idle-min || echo 20); lim=${lim:-20}
  age=$(( ($(date +%s) - $(stat -c %Y $STAMP)) / 60 ))
  [ "$age" -ge "$lim" ] || exit 0
  logger "buildbox: idle ${age} min >= ${lim}: deleting this VM"
  tok=$(md instance/service-accounts/default/token | python3 -c 'import json,sys; print(json.load(sys.stdin)["access_token"])')
  p=$(md project/project-id); z=$(md instance/zone); z=${z##*/}; n=$(md instance/name)
  curl -fs -X DELETE -H "Authorization: Bearer $tok" \
    "https://compute.googleapis.com/compute/v1/projects/$p/zones/$z/instances/$n" > /dev/null || poweroff
  ;;
recv)
  J=$BB/$1; rm -rf "$J"; mkdir -p "$J"
  zstd -dc | tar -xf - -C "$J"
  ;;
build)
  J=$BB/$1
  # shellcheck disable=SC1091
  . "$J/job.env"   # SHA SRC OUT CONFIGS ARCH TARGETS CMAKE_ARGS JOBS REPO_URL HAVE_BUNDLE HAVE_PATCH HAVE_UNTRACKED
                   # [PROFILE BASE_ARGS CARGS_<config> TGT_<config>] (buildbox.sh --profile)
  export PATH=/usr/local/cuda/bin:$PATH CCACHE_DIR=$HOME/.ccache
  exec > "$J/build.log" 2>&1
  t() { date +%s.%N; }
  el() { awk -v a="$1" -v b="$(t)" 'BEGIN { printf "%.0f", b - a }'; }
  rc=0; T0=$(t)
  echo "[vm] $(nproc) vCPUs, $(awk '/MemTotal/{printf "%.0f GB", $2/1048576}' /proc/meminfo), $(nvcc --version | tail -1)"
  # the source at the caller's own path (CMake / CTest files then name local paths)
  sudo mkdir -p "$SRC" "$OUT"; sudo chown "$(id -u):$(id -g)" "$SRC" "$OUT"
  # a blobless clone of the public repository at the source path (ingress is free; blobs come with the checkout)
  # (a kept VM may hold another repository's clone at this path: then clone again)
  if [ -d "$SRC/.git" ] && [ "$(git -C "$SRC" remote get-url origin 2> /dev/null)" != "$REPO_URL" ]; then rm -rf "$SRC"; mkdir -p "$SRC"; fi
  if [ ! -d "$SRC/.git" ]; then git clone -q --filter=blob:none --no-checkout "$REPO_URL" "$SRC" || rc=1
  else git -C "$SRC" fetch -q origin || rc=1; fi
  if [ "$HAVE_BUNDLE" = 1 ]; then git -C "$SRC" fetch -q "$J/src.bundle" 'refs/buildbox/*:refs/buildbox/*' || rc=1; fi
  git -C "$SRC" checkout -q -f --detach "$SHA" || { echo "[vm] commit $SHA not found"; rc=1; }
  git -C "$SRC" clean -qfdx
  if [ "$HAVE_PATCH" = 1 ] && [ $rc = 0 ]; then git -C "$SRC" apply --binary "$J/worktree.patch" || rc=1; fi
  if [ "$HAVE_UNTRACKED" = 1 ] && [ $rc = 0 ]; then tar -xf "$J/untracked.tar" -C "$SRC" || rc=1; fi
  echo "[vm] TIME source $(el $T0) s ($SHA$([ "$HAVE_PATCH$HAVE_UNTRACKED" = 00 ] || echo ' + worktree changes'))"
  if [ $rc != 0 ]; then echo "[vm] SOURCE FAILED"; echo 1 > "$J/rc"; exit 1; fi
  # CPPMPAS's CUDA configure needs cuobjdump (tests/CMakeLists.txt find_program REQUIRED)
  # (image cppwrf-buildbox-20261202-0848 lacks it; setup now installs it at the next bake): install it from the image's NVIDIA repository (a few seconds)
  if [ -n "${PROFILE:-}" ] && [ ! -x /usr/local/cuda/bin/cuobjdump ] && grep -q '^CARGS_.*CUDA_ARCHITECTURES' "$J/job.env"; then
    { sudo DEBIAN_FRONTEND=noninteractive apt-get -qq install -y cuda-cuobjdump-13-1 > /dev/null 2>&1 \
      || { sudo apt-get -qq update && sudo DEBIAN_FRONTEND=noninteractive apt-get -qq install -y cuda-cuobjdump-13-1 > /dev/null; }; } \
      && echo "[vm] installed $(/usr/local/cuda/bin/cuobjdump --version | tail -1)" || echo "[vm] cuobjdump install failed"
  fi
  for c in $CONFIGS; do
    if [ -n "${PROFILE:-}" ]; then  # another project (buildbox.sh --profile): its options and targets per config
      v=${c//[^A-Za-z0-9]/_}; a=${BASE_ARGS:-}; eval "a=\"\$a \$CARGS_$v\" tg=\$TGT_$v"
      ( s=$(t); b=$OUT/$c
        # shellcheck disable=SC2086
        cmake -S "$SRC" -B "$b" -G Ninja -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DCMAKE_CUDA_COMPILER_LAUNCHER=ccache \
          $a $CMAKE_ARGS > "$J/cmake_$c.log" 2>&1 \
          && echo "[vm] TIME configure $c $(el $s) s" \
          && cmake --build "$b" -- -j"$JOBS" -l"$JOBS" $tg >> "$J/cmake_$c.log" 2>&1
        r=$?; echo $r > "$J/rc_$c"
        if grep -q '^CMAKE_CUDA_COMPILER:[A-Z]*=.*nvcc' "$b/CMakeCache.txt" 2> /dev/null; then
          mkdir -p "$b/cudart"; cp -a /usr/local/cuda/lib64/libcudart.so.13* "$b/cudart/"; fi
        echo "[vm] TIME build $c $(el $s) s rc=$r"
        [ $r = 0 ] || tail -40 "$J/cmake_$c.log" | sed "s/^/[$c] /" ) &
      continue
    fi
    case $c in
      cpu-fp64)  a="-DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=ON" ;;
      cpu-fp32)  a="-DCPPWRF_ENABLE_CUDA=OFF -DCPPWRF_DOUBLE=OFF" ;;
      cuda-dp)   a="-DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=ON" ;;
      cuda-id)   a="-DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF -DCPPWRF_CUDA_FP32_IDENTITY=ON" ;;
      cuda-fast) a="-DCPPWRF_ENABLE_CUDA=ON -DCPPWRF_DOUBLE=OFF -DCPPWRF_CUDA_FP32_IDENTITY=OFF" ;;
    esac
    case $c in cuda-*) a="$a -DCMAKE_CUDA_ARCHITECTURES=$ARCH" ;; esac
    ( s=$(t); b=$OUT/$c
      # shellcheck disable=SC2086
      cmake -S "$SRC" -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCPPWRF_NATIVE=OFF \
        -DCMAKE_CXX_FLAGS="-march=skylake -mtune=skylake" -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
        -DCMAKE_CUDA_COMPILER_LAUNCHER=ccache $a $CMAKE_ARGS > "$J/cmake_$c.log" 2>&1 \
        && echo "[vm] TIME configure $c $(el $s) s" \
        && cmake --build "$b" -- -j"$JOBS" -l"$JOBS" ${TARGETS} >> "$J/cmake_$c.log" 2>&1
      r=$?; echo $r > "$J/rc_$c"
      # the CUDA runtime the binaries link (the workstation's toolkit may be older): LD_LIBRARY_PATH=<build>/cudart
      case $c in cuda-*) mkdir -p "$b/cudart"; cp -a /usr/local/cuda/lib64/libcudart.so.13* "$b/cudart/" ;; esac
      echo "[vm] TIME build $c $(el $s) s rc=$r"
      [ $r = 0 ] || tail -40 "$J/cmake_$c.log" | sed "s/^/[$c] /" ) &
  done
  wait
  for c in $CONFIGS; do [ "$(cat "$J/rc_$c" 2> /dev/null)" = 0 ] || rc=1; done
  echo "[vm] TIME total $(el $T0) s"
  echo $rc > "$J/rc"
  ;;
wait)
  J=$BB/$1
  while [ ! -f "$J/build.log" ]; do sleep 1; done
  tail -n +1 -F "$J/build.log" 2> /dev/null & tp=$!
  while [ ! -f "$J/rc" ]; do sleep 2; done
  sleep 1; kill $tp 2> /dev/null
  exit "$(cat "$J/rc")"
  ;;
send)
  J=$BB/$1
  . "$J/job.env"
  { for c in $CONFIGS; do products "$OUT/$c" | sed "s|^\./|$c/|"; done
    for c in $CONFIGS; do [ -f "$J/cmake_$c.log" ] && echo "logs/cmake_$c.log"; done; echo logs/build.log
  } > "$J/list"
  ln -sfn "$J" "$OUT/logs"
  tar -C "$OUT" -cf - -T "$J/list" | zstd -T0 -10 -q
  rm -f "$OUT/logs"
  ;;
*) echo "usage: buildbox_vm.sh setup|idle|recv|build|wait|send ..." >&2; exit 2 ;;
esac
