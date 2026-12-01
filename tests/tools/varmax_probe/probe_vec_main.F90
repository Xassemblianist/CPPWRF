! SPDX-License-Identifier: GPL-3.0-or-later
! prints, for each vector probe, the argument (1-based) each element returns when the operands are NaNs of their own
! payloads (maxps / maxpd / maxsd return the second operand on a NaN as on a tie); n = 7 covers the vector body and
! the scalar epilogue for 2 and 4 lanes
program varmax_vec_main
  use varmax_probe_vec
  implicit none
  integer, parameter :: n = 7
  real :: a(n), b(n), r(n), s
  a = nanp(1)
  b = nanp(2)
  call vtwo(n, a, b, r); print '(a,1x,7i1)', 'vtwo', which(r)
  call vacc(n, a, b, r); print '(a,1x,7i1)', 'vacc', which(r)
  call vparam(n, a, r); print '(a,1x,7i1)', 'vparam', which(r)
  call vauto(n, a, b, r); print '(a,1x,7i1)', 'vauto', which(r)
  call sacc(a(1), b(1), s); print '(a,1x,i1)', 'sacc', which1(s)
contains
  real function nanp(k)
    integer :: k
#if RK == 8
    nanp = transfer(int(z'7FF8000000000000', 8) + k, nanp)
#else
    nanp = transfer(int(z'7FC00000', 4) + k, nanp)
#endif
  end function
  function which(x) result(w)
    real :: x(n)
    integer :: w(n), i
    do i = 1, n
      w(i) = which1(x(i))
    end do
  end function
  integer function which1(x)
    real :: x
    integer :: k
    which1 = 0  ! 0: neither NaN (the constant)
    do k = 1, 2
#if RK == 8
      if (transfer(x, 0_8) == transfer(nanp(k), 0_8)) which1 = k
#else
      if (transfer(x, 0) == transfer(nanp(k), 0)) which1 = k
#endif
    end do
  end function
end program
