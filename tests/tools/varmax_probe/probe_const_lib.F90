! SPDX-License-Identifier: GPL-3.0-or-later
! MAX / MIN of a variable and a constant in shapes of the WRF sources (test_varmax: the tie side tools/varmax.py reads
! from the final RTL against the side the compiled code returns)
module varmax_probe_const
  implicit none
  real, parameter :: epsq = 1.e-12
contains
  subroutine lit2(x, r)                 ! qx = MAX(qx, 0.)
    real, intent(in) :: x
    real, intent(out) :: r
    r = max(x, 0.)
  end subroutine
  subroutine lit1(x, r)                 ! MAX(0., x)
    real, intent(in) :: x
    real, intent(out) :: r
    r = min(0., x)
  end subroutine
  subroutine arr(n, x, r)               ! USTAR = MAX(UST(I,J), 0.005): the array element in operand 2
    integer, intent(in) :: n
    real, intent(in) :: x(n)
    real, intent(out) :: r(n)
    integer :: i
    do i = 1, n
      r(i) = 2.0 * max(x(i), 0.005)
    end do
  end subroutine
  subroutine param(x, r)                ! a PARAMETER
    real, intent(in) :: x
    real, intent(out) :: r
    r = max(epsq, x)
  end subroutine
  subroutine cond(n, x, r)              ! praci(i) = max(dd(i), 0.0) under an IF
    integer, intent(in) :: n
    real, intent(in) :: x(n)
    real, intent(out) :: r(n)
    integer :: i
    do i = 1, n
      r(i) = 0.
      if (x(i) > -1.) r(i) = max(x(i) * 3.0, 0.0)
    end do
  end subroutine
end module
