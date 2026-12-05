#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Verify CPPWRF on your own machine: build this source tree, run a small curated set of cases and compare their
# output with WRF v4.8.0's own output files at tolerance 0 (docs/VERIFY.md; options: --help).
#   bash tools/verify/verify_my_machine.sh [--quick] [--work DIR] ...
# Exit 0: verified; 1: a case differs from WRF; 2: not verified (the tool refused: never a pass).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if ! command -v python3 > /dev/null 2>&1; then
  echo "verify_my_machine: python3 is missing (with numpy and netCDF4); this is not a pass" >&2
  echo "On Debian 13 or Ubuntu 24.04: sudo apt-get install -y build-essential cmake libnetcdf-dev libhdf5-dev zlib1g-dev python3 python3-numpy python3-netcdf4 git ca-certificates" >&2
  exit 2
fi
exec python3 "$HERE/verify_my_machine.py" "$@"
