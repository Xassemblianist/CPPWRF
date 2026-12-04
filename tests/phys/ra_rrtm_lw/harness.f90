! SPDX-License-Identifier: GPL-3.0-or-later
! Runs WRF's RRTMLWRAD (module_ra_rrtm; rrtminit reads RRTM_DATA of the working directory, read_CAMgases its
! CAMtr_volume_mixing_ratio with ghg_input = 1) on the columns of driver_rrtm.cpp's output file and compares
! RTHRATEN, RTHRATENC, GLW, OLR with CPPWRF's, bit for bit, in the build's REAL (-r8: real(8); real*4: real(4), the
! file's real(8) values rounded; the FP32 driver's hold floats, so nothing is lost). R = 287, G = 9.81, F_QV, F_QC,
! F_QR passed true, F_QI and F_QS as the file says, QI3D always passed (0 without ice), F_QG false.
! usage: harness file.bin
program harness
  use module_ra_rrtm, only: rrtmlwrad, rrtminit
  use module_ra_clwrf_support, only: read_camgases
  implicit none
  integer :: h(8), n, nz, yr, icloud, ghg, i, k, nbad, nb3
  logical :: warm_rain, has_qi, has_qs
  real(8) :: hd(2), gas(5)
  real(8), allocatable :: b3w(:,:), b3(:,:), b2(:)
  real, allocatable, dimension(:,:,:) :: p8w, t8w, p, t, dz, pi, qv, qc, qr, qi, qs, qg, cf, rho, rth, rthc, &
       c_rth, c_rthc
  real, allocatable, dimension(:,:) :: tsk, emiss, glw, olr, c_glw, c_olr
  real :: p_top, julian
  character(len=256) :: fn

  call get_command_argument(1, fn)
  open(10, file=trim(fn), access='stream', form='unformatted', status='old', convert='little_endian')
  read(10) h, hd
  n = h(1); nz = h(2); yr = h(3); icloud = h(4); warm_rain = h(5) /= 0; has_qi = h(6) /= 0; has_qs = h(7) /= 0
  ghg = h(8)
  p_top = real(hd(1)); julian = real(hd(2))
  allocate(b3w(n, nz+1), b3(n, nz), b2(n))
  allocate(p8w(n, nz+1, 1)); p8w = 0
  t8w = p8w; p = p8w; t = p8w; dz = p8w; pi = p8w; qv = p8w; qc = p8w; qr = p8w; qi = p8w; qs = p8w; qg = p8w
  cf = p8w; rho = p8w; rth = p8w; rthc = p8w; c_rth = p8w; c_rthc = p8w
  allocate(tsk(n, 1)); tsk = 0
  emiss = tsk; glw = tsk; olr = tsk; c_glw = tsk; c_olr = tsk
  call r3w(p8w); call r3w(t8w)
  call r3(p); call r3(t); call r3(dz); call r3(pi); call r3(qv); call r3(qc); call r3(qr); call r3(qi); call r3(qs)
  call r3(cf)
  call r2(tsk); call r2(emiss)
  call r3(c_rth); call r3(c_rthc); call r2(c_glw); call r2(c_olr)
  close(10)
  rho = 1.

  ! phy_init reads CAMtr_volume_mixing_ratio once (READtrFILE true); RRTMLWRAD then interpolates the saved table
  if (ghg == 1) call read_camgases(yr, julian, .true., "RRTM", gas(1), gas(2), gas(3), gas(4), gas(5))
  call rrtminit(p_top, .true., 1, n+1, 1, 2, 1, nz+1, 1, n, 1, 1, 1, nz+1, 1, n, 1, 1, 1, nz)
  call rrtmlwrad(p_top=p_top, rthraten=rth, rthratenc=rthc, glw=glw, olr=olr, emiss=emiss, &
       p8w=p8w, p3d=p, pi3d=pi, dz8w=dz, tsk=tsk, t3d=t, t8w=t8w, rho3d=rho, r=287., g=9.81, &
       icloud=icloud, warm_rain=warm_rain, &
       ids=1, ide=n+1, jds=1, jde=2, kds=1, kde=nz+1, ims=1, ime=n, jms=1, jme=1, kms=1, kme=nz+1, &
       its=1, ite=n, jts=1, jte=1, kts=1, kte=nz, &
       qv3d=qv, qc3d=qc, qr3d=qr, qi3d=qi, qs3d=qs, qg3d=qg, cldfra3d=cf, &
       f_qv=.true., f_qc=.true., f_qr=.true., f_qi=has_qi, f_qs=has_qs, f_qg=.false., &
       yr=yr, julian=julian, ghg_input=ghg)

  nbad = 0
  nb3 = 0
  do i = 1, n
    if (.not. same(glw(i,1), c_glw(i,1)) .or. .not. same(olr(i,1), c_olr(i,1))) then
      nbad = nbad + 1
      if (nbad <= 5) print '(a,i5,4es24.15)', ' column glw olr (WRF, CPPWRF)', i, glw(i,1), c_glw(i,1), olr(i,1), &
           c_olr(i,1)
    end if
    do k = 1, nz
      if (.not. same(rth(i,k,1), c_rth(i,k,1)) .or. .not. same(rthc(i,k,1), c_rthc(i,k,1))) then
        nb3 = nb3 + 1
        if (nb3 <= 5) print '(a,2i5,4es24.15)', ' rthraten rthratenc (WRF, CPPWRF)', i, k, rth(i,k,1), &
             c_rth(i,k,1), rthc(i,k,1), c_rthc(i,k,1)
      end if
    end do
  end do
  print '(a,i6,a,i4,a,i6,a,i8,a,es12.4,a,es12.4)', 'columns ', n, ' levels ', nz, ' bad_2d ', nbad, ' bad_3d ', nb3, &
       ' glw_mean ', sum(glw) / n, ' rth_absmax ', maxval(abs(rth(:, 1:nz, :)))
  if (nbad /= 0 .or. nb3 /= 0) stop 1
contains
  logical function same(a, b)
    real, intent(in) :: a, b
    same = a == b .and. (sign(1., a) == sign(1., b))
  end function
  subroutine r3w(a)
    real, intent(inout) :: a(:,:,:)
    read(10) b3w
    a(:, 1:nz+1, 1) = real(b3w)
  end subroutine
  subroutine r3(a)
    real, intent(inout) :: a(:,:,:)
    read(10) b3
    a(:, 1:nz, 1) = real(b3)
  end subroutine
  subroutine r2(a)
    real, intent(inout) :: a(:,:)
    read(10) b2
    a(:, 1) = real(b2)
  end subroutine
end program harness
