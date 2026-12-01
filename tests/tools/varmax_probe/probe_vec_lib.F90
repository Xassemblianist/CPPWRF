! SPDX-License-Identifier: GPL-3.0-or-later
! MAX / MIN of variables in vectorised loops and in the shapes the scalar-only reading of the final RTL got wrong
! (test_varmax: the tie side tools/varmax.py reads from the final RTL, maxpd / maxps included, against the side the
! compiled code returns, element by element: the vector body and the scalar epilogue may differ)
module varmax_probe_vec
  implicit none
  real, parameter :: pmx = 3.0, pmn = 1.5
contains
  subroutine vtwo(n, a, b, r)            ! r(i) = MAX(a(i), b(i)) in a vectorised loop
    integer, intent(in) :: n
    real, intent(in) :: a(n), b(n)
    real, intent(out) :: r(n)
    integer :: i
    do i = 1, n
      r(i) = max(a(i), b(i))
    end do
  end subroutine
  subroutine vacc(n, a, b, r)            ! praut(i) = MIN(praut(i), qc(i) / dt): the first operand computed before
    integer, intent(in) :: n
    real, intent(in) :: a(n), b(n)
    real, intent(out) :: r(n)
    integer :: i
    do i = 1, n
      r(i) = a(i) * 2.0
      r(i) = min(r(i), b(i) * 0.5)
    end do
  end subroutine
  subroutine vparam(n, a, r)             ! MIN(x, n0smax / n0s): PARAMETERs folded to a constant
    integer, intent(in) :: n
    real, intent(in) :: a(n)
    real, intent(out) :: r(n)
    integer :: i
    do i = 1, n
      r(i) = min(a(i) * 2.0, pmx / pmn)
    end do
  end subroutine
  subroutine vauto(n, a, b, r)           ! an automatic array (malloc'd, its name only at the declaration)
    integer, intent(in) :: n
    real, intent(in) :: a(n), b(n)
    real, intent(out) :: r(n)
    real :: zw(n)
    integer :: i
    do i = 1, n
      zw(i) = a(i) * 2.0
    end do
    do i = 1, n
      r(i) = min(zw(i), b(i))
    end do
  end subroutine
  subroutine sacc(x, y, r)               ! scalar: the first operand computed by the statement before
    real, intent(in) :: x, y
    real, intent(out) :: r
    real :: t
    t = x * 2.0
    r = min(t, y * 0.5)
  end subroutine
end module
