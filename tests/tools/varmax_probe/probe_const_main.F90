! SPDX-License-Identifier: GPL-3.0-or-later
! prints, for each constant-operand probe call, C when it returns the constant for a NaN variable (maxss / maxsd
! return their source operand on a NaN as on a tie: the constant is operand 2) and V when it returns the NaN
program varmax_const_main
  use varmax_probe_const
  implicit none
  real :: n1, r, x(3), y(3)
#if RK == 8
  n1 = transfer(int(z'7FF8000000000001', 8), n1)
#else
  n1 = transfer(int(z'7FC00001', 4), n1)
#endif
  call lit2(n1, r); print '(a,1x,a)', 'lit2', w(r)
  call lit1(n1, r); print '(a,1x,a)', 'lit1', w(r)
  x = n1; call arr(3, x, y); print '(a,1x,a)', 'arr', w(y(1))
  call param(n1, r); print '(a,1x,a)', 'param', w(r)
  x = n1; call cond(3, x, y); print '(a,1x,a)', 'cond', w(y(1))
contains
  character(1) function w(r)
    real :: r
    w = merge('V', 'C', r /= r)
  end function
end program
