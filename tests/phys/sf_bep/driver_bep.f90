! SPDX-License-Identifier: GPL-3.0-or-later
! BEP column driver: WRF v4.8.0's urban_param_init (sf_urban_physics = 2) and SUBROUTINE BEP (module_sf_bep.o of the
! WRF build this test links, -r8 or real*4) on a row of points (generate_inputs.py), the state initialised as
! urban_var_init does without NUDAPT morphology and carried over NSTEP steps. Writes per step the outputs and the
! state of every point (the order driver_bep.cpp writes).
!   driver_bep_fortran INPUT OUTPUT      (URBPARM.TBL in the working directory)
program driver_bep_fortran
  use module_sf_urban, only: urban_param_init, tblend_tbl
  use module_bep_bem_helper, only: nurbm
  use module_sf_bep, only: bep
  implicit none
  character(len=256) :: infile, outfile
  integer :: npts, nz, nstep, ip, istep, k, u_in, u_out
  integer, parameter :: nl = 4, nhi = 15, mzwd = 360, mgd = 20, mzd = 36
  real :: dzr(nl), dzb(nl), dzg(nl), dt, declin
  integer, allocatable :: utype(:,:)
  real, allocatable :: frc(:,:), tsoil1(:), swdown(:,:), glw(:,:), cosz(:,:), omg(:,:), xlat(:,:), xlong(:,:)
  real, allocatable :: dz8w(:,:,:), u(:,:,:), v(:,:,:), th(:,:,:), rho(:,:,:), p(:,:,:)
  real, allocatable :: trb(:,:,:), tw1(:,:,:), tw2(:,:,:), tgb(:,:,:), sfw1(:,:,:), sfw2(:,:,:), sfr(:,:,:), sfg(:,:,:)
  real, allocatable :: lp(:,:), hi(:,:,:), lb(:,:), hgt(:,:)
  real, allocatable :: a_u(:,:,:), a_v(:,:,:), a_t(:,:,:), a_e(:,:,:), b_u(:,:,:), b_v(:,:,:), b_t(:,:,:), &
                       b_e(:,:,:), b_q(:,:,:), dlg(:,:,:), dl_u(:,:,:), sf(:,:,:), vl(:,:,:)
  real, allocatable :: rl_up(:,:), rs_abs(:,:), emiss(:,:), grdflx(:,:)

  call get_command_argument(1, infile)
  call get_command_argument(2, outfile)
  open(newunit=u_in, file=trim(infile), access='stream', form='unformatted', status='old')
  read(u_in) npts, nz, nstep
  read(u_in) dt
  nurbm = 3
  call urban_param_init(dzr, dzb, dzg, nl, 2, 0, .false.)
  allocate(utype(npts,1), frc(npts,1), tsoil1(npts), swdown(npts,1), glw(npts,1), cosz(npts,1), omg(npts,1))
  allocate(xlat(npts,1), xlong(npts,1))
  allocate(dz8w(npts,nz+1,1), u(npts,nz+1,1), v(npts,nz+1,1), th(npts,nz+1,1), rho(npts,nz+1,1), p(npts,nz+1,1))
  allocate(trb(npts,mzwd,1), tw1(npts,mzwd,1), tw2(npts,mzwd,1), tgb(npts,mgd,1))
  allocate(sfw1(npts,mzd,1), sfw2(npts,mzd,1), sfr(npts,mzd,1), sfg(npts,2,1))
  allocate(lp(npts,1), hi(npts,nhi,1), lb(npts,1), hgt(npts,1))
  allocate(a_u(npts,nz+1,1), a_v(npts,nz+1,1), a_t(npts,nz+1,1), a_e(npts,nz+1,1), b_u(npts,nz+1,1), &
           b_v(npts,nz+1,1), b_t(npts,nz+1,1), b_e(npts,nz+1,1), b_q(npts,nz+1,1), dlg(npts,nz+1,1), &
           dl_u(npts,nz+1,1), sf(npts,nz+1,1), vl(npts,nz+1,1))
  allocate(rl_up(npts,1), rs_abs(npts,1), emiss(npts,1), grdflx(npts,1))
  do ip = 1, npts
    read(u_in) utype(ip,1)
    read(u_in) frc(ip,1), tsoil1(ip)
  end do
  ! urban_var_init (not a restart): the multi-layer state
  do ip = 1, npts
    if (utype(ip,1) > 0) then
      trb(ip,:,1) = tblend_tbl(utype(ip,1))
      tw1(ip,:,1) = tblend_tbl(utype(ip,1))
      tw2(ip,:,1) = tblend_tbl(utype(ip,1))
    else
      trb(ip,:,1) = tsoil1(ip)
      tw1(ip,:,1) = tsoil1(ip)
      tw2(ip,:,1) = tsoil1(ip)
    end if
    tgb(ip,:,1) = tsoil1(ip)
  end do
  sfw1 = 0.; sfw2 = 0.; sfr = 0.; sfg = 0.
  lp = 0.; hi = 0.; lb = 0.; hgt = 0.; xlat = 40.; xlong = 30.
  a_u = 0.; a_v = 0.; a_t = 0.; a_e = 0.; b_u = 0.; b_v = 0.; b_t = 0.; b_e = 0.; b_q = 0.
  dlg = 0.; dl_u = 0.; sf = 1.; vl = 1.
  rl_up = 0.; rs_abs = 0.; emiss = 0.; grdflx = 0.
  dz8w = 0.; u = 0.; v = 0.; th = 0.; rho = 0.; p = 0.
  open(newunit=u_out, file=trim(outfile), access='stream', form='unformatted', status='replace')
  do istep = 1, nstep
    read(u_in) declin
    do ip = 1, npts
      read(u_in) swdown(ip,1), glw(ip,1), cosz(ip,1), omg(ip,1)
      read(u_in) (dz8w(ip,k,1), k = 1, nz)
      read(u_in) (u(ip,k,1), k = 1, nz)
      read(u_in) (v(ip,k,1), k = 1, nz)
      read(u_in) (th(ip,k,1), k = 1, nz)
      read(u_in) (rho(ip,k,1), k = 1, nz)
      read(u_in) (p(ip,k,1), k = 1, nz)
    end do
    call bep(frc, utype, istep, dz8w, dt, u, v, th, rho, p, swdown, glw, 0., 280, xlong, xlat, &
             declin, cosz, omg, 2, mzwd, mzwd, mgd, mzd, mzd, 18, mzd, 2, 34, nhi, &
             trb, tw1, tw2, tgb, sfw1, sfw2, sfr, sfg, lp, hi, lb, hgt, &
             a_u, a_v, a_t, a_e, b_u, b_v, b_t, b_e, b_q, dlg, dl_u, sf, vl, &
             rl_up, rs_abs, emiss, grdflx, &
             1, npts+1, 1, 2, 1, nz+1, &
             1, npts, 1, 1, 1, nz+1, &
             1, npts, 1, 1, 1, nz)
    write(u_out) a_u(:,1:nz,1), a_v(:,1:nz,1), a_t(:,1:nz,1), a_e(:,1:nz,1), b_u(:,1:nz,1), b_v(:,1:nz,1), &
                 b_t(:,1:nz,1), b_e(:,1:nz,1), b_q(:,1:nz,1), dlg(:,1:nz,1), dl_u(:,1:nz,1), sf(:,1:nz+1,1), &
                 vl(:,1:nz,1), rl_up, rs_abs, emiss, grdflx, trb, tw1, tw2, tgb, sfw1, sfw2, sfr, sfg
  end do
  close(u_in)
  close(u_out)
end program driver_bep_fortran
