#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# The hashes of tests/unit/test_nest_from_parent.cpp from WRF's own Fortran: share/sint.F, interp_fcn_sint
# (share/interp_fcn.F) and the base-state lines of dyn_em/start_em.F, compiled with gfortran in real*8 and real*4.
#   tests/unit/nest_from_parent_oracle.sh WRF_4.8.0_SOURCE [gfortran options]
set -euo pipefail
W=$(realpath "$1"); shift
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT; cd "$T"
sed -n '874,993p' "$W/share/interp_fcn.F" | grep -v 'USE module_configure' > ifs.F
sed -n '1,198p' "$W/share/sint.F" > sint.F
sed -n '703,709p' "$W/dyn_em/start_em.F" > se.inc
cat > drv.F <<'F90'
program drv
  implicit none
  call base
  call edges
contains
  subroutine base
  type g_t
    real :: pb(1,200,1), t_init(1,200,1), alb(1,200,1), c3h(200), c4h(200), mub(1,1), p_top
  end type
  type(g_t) :: grid
  real, parameter :: r_d = 287., cp = 7.*r_d/2., cv = cp-r_d, cvpm = -cv/cp, p1000mb = 100000., t0 = 300.
  real :: tiso, t00, a, p00, p_strat, a_strat, temp, c3
  integer :: i, j, k
  t00 = 290.; p00 = 100000.; a = 50.; tiso = 200.; a_strat = -11.; p_strat = 5500.; grid%p_top = 5000.
  i = 1; j = 1; grid%mub = 93217.3
  do k = 1, 200
    c3 = 1. - real(k-1)/200.
    grid%c3h(k) = c3; grid%c4h(k) = 12.*c3*(1.-c3)
  end do
  do k = 1, 200
#include "se.inc"
  end do
  open(10, file='base.bin', access='stream', form='unformatted', status='replace')
  do k = 1, 200
    write(10) grid%pb(1,k,1), grid%t_init(1,k,1), grid%alb(1,k,1)
  end do
  close(10)
  end subroutine
  subroutine edges
  integer :: r, s, i, j, ide, ime
  real, allocatable :: n(:,:,:)
  integer, allocatable :: m(:,:)
  real :: c(-4:26,1:1,-4:26)
  character(len=20) :: fn
  do j = -4, 26
    do i = -4, 26
      c(i,1,j) = real(modulo((i-1)**2*7 + (j-1)**3*5 + (i-1)*(j-1)*11, 101)) / 8.
    end do
  end do
  do r = 2, 12
    ide = 4*r + 1
    ime = (ide + 5 + r - 1) / r * r  ! external/RSL_LITE/module_dm.F:356-361
    do s = 0, 2
      allocate(n(-4:ime,1:1,-4:ime), m(-4:ime,-4:ime))
      n = -999.; m = 1
      call interp_fcn_sint(c, 1,21,1,1,1,21, -4,26,1,1,-4,26, 4,17,1,1,4,17, &
                           n, 1,ide,1,1,1,ide, -4,ime,1,1,-4,ime, 1,ide,1,1,1,ide, &
                           2, m, s==1, s==2, 8, 8, r, r)
      write(fn,'(a,i0,a,i0,a)') 'e', r, '_', s, '.bin'
      open(10, file=fn, access='stream', form='unformatted', status='replace')
      do j = 1, merge(ide, ide-1, s==2)
        do i = 1, merge(ide, ide-1, s==1)
          write(10) n(i,1,j)
        end do
      end do
      close(10)
      deallocate(n, m)
    end do
  end do
  end subroutine
end program
F90
cat > h.py <<'PY'
import sys
import numpy as np
def fnv(f, t):
    h = 0xcbf29ce484222325
    for v in np.fromfile(f, t):
        h = ((h ^ int(v)) * 0x100000001b3) & (2**64 - 1)
    return f"{h:#x}"
t = sys.argv[1]
print("base", fnv("base.bin", t))
for s in range(3):
    print("sint", s, " ".join(fnv(f"e{r}_{s}.bin", t) for r in range(2, 13)))
PY
for k in 8 4; do
  opt=; [ $k = 8 ] && opt=-fdefault-real-8
  gfortran "$@" $opt -ffree-form -ffree-line-length-none -w -cpp drv.F ifs.F sint.F -o d
  ./d; echo "real*$k"; python3 h.py u$k
done
