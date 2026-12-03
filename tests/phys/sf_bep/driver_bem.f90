! SPDX-License-Identifier: GPL-3.0-or-later
! BEP+BEM column driver: WRF v4.8.0's urban_param_init (sf_urban_physics = 3) and SUBROUTINE BEP_BEM
! (module_sf_bep_bem.o of the WRF build this test links, -r8 or real*4) on a row of points (generate_inputs.py --bem),
! the state initialised as urban_var_init does without NUDAPT morphology (the indoor temperature and humidity and the
! road water depth from the inputs) and carried over NSTEP steps. Writes per step the outputs and the state of every
! point (the order driver_bem.cpp writes).
!   driver_bem_fortran INPUT OUTPUT      (URBPARM.TBL in the working directory)
program driver_bem_fortran
  use module_sf_urban, only: urban_param_init, tblend_tbl
  use module_bep_bem_helper, only: nurbm
  use module_sf_bep_bem, only: bep_bem
  implicit none
  character(len=256) :: infile, outfile
  integer :: npts, nz, nstep, ip, istep, k, u_in, u_out
  integer, parameter :: nl = 4, nhi = 15
  integer, parameter :: mzrd = 360, mzwd = 5400, mgd = 20, mzd = 540, mzdf = 36, mbd = 270, mwd = 540, &
                        mgbd = 300, mfbd = 5100, mzgrd = 360
  real :: dzr(nl), dzb(nl), dzg(nl), dt, declin
  integer, allocatable :: utype(:,:)
  real, allocatable :: frc(:,:), tsoil1(:), tlev0(:), qlev0(:), dg0(:), swdown(:,:), glw(:,:), cosz(:,:), omg(:,:)
  real, allocatable :: xlat(:,:), xlong(:,:), swddir(:,:), swddif(:,:), rainbl(:,:)
  real, allocatable :: dz8w(:,:,:), u(:,:,:), v(:,:,:), th(:,:,:), rho(:,:,:), p(:,:,:), qv(:,:,:)
  real, allocatable :: trb(:,:,:), tw1(:,:,:), tw2(:,:,:), tgb(:,:,:), tlev(:,:,:), qlev(:,:,:), tw1lev(:,:,:), &
                       tw2lev(:,:,:), tglev(:,:,:), tflev(:,:,:), sfwin1(:,:,:), sfwin2(:,:,:), sfw1(:,:,:), &
                       sfw2(:,:,:), sfr(:,:,:), sfg(:,:,:), t_pv(:,:,:), trv(:,:,:), qr(:,:,:), drain(:,:,:), &
                       sfrv(:,:,:), lfrv(:,:,:), dgr(:,:,:), dg(:,:,:), lfr(:,:,:), lfg(:,:,:)
  real, allocatable :: sf_ac(:,:), lf_ac(:,:), cm_ac(:,:), sfvent(:,:), lfvent(:,:), ep_pv(:,:), qgr(:,:), tgr(:,:), &
                       draingr(:,:)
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
  call urban_param_init(dzr, dzb, dzg, nl, 3, 0, .false.)
  allocate(utype(npts,1), frc(npts,1), tsoil1(npts), tlev0(npts), qlev0(npts), dg0(npts))
  allocate(swdown(npts,1), glw(npts,1), cosz(npts,1), omg(npts,1), xlat(npts,1), xlong(npts,1))
  allocate(swddir(npts,1), swddif(npts,1), rainbl(npts,1))
  allocate(dz8w(npts,nz+1,1), u(npts,nz+1,1), v(npts,nz+1,1), th(npts,nz+1,1), rho(npts,nz+1,1), p(npts,nz+1,1), &
           qv(npts,nz+1,1))
  allocate(trb(npts,mzrd,1), tw1(npts,mzwd,1), tw2(npts,mzwd,1), tgb(npts,mgd,1), tlev(npts,mbd,1), &
           qlev(npts,mbd,1), tw1lev(npts,mwd,1), tw2lev(npts,mwd,1), tglev(npts,mgbd,1), tflev(npts,mfbd,1), &
           sfwin1(npts,mwd,1), sfwin2(npts,mwd,1), sfw1(npts,mzd,1), sfw2(npts,mzd,1), sfr(npts,mzdf,1), &
           sfg(npts,2,1), t_pv(npts,mzdf,1), trv(npts,mzgrd,1), qr(npts,mzgrd,1), drain(npts,mzdf,1), &
           sfrv(npts,mzdf,1), lfrv(npts,mzdf,1), dgr(npts,mzdf,1), dg(npts,2,1), lfr(npts,mzdf,1), lfg(npts,2,1))
  allocate(sf_ac(npts,1), lf_ac(npts,1), cm_ac(npts,1), sfvent(npts,1), lfvent(npts,1), ep_pv(npts,1), &
           qgr(npts,1), tgr(npts,1), draingr(npts,1))
  allocate(lp(npts,1), hi(npts,nhi,1), lb(npts,1), hgt(npts,1))
  allocate(a_u(npts,nz+1,1), a_v(npts,nz+1,1), a_t(npts,nz+1,1), a_e(npts,nz+1,1), b_u(npts,nz+1,1), &
           b_v(npts,nz+1,1), b_t(npts,nz+1,1), b_e(npts,nz+1,1), b_q(npts,nz+1,1), dlg(npts,nz+1,1), &
           dl_u(npts,nz+1,1), sf(npts,nz+1,1), vl(npts,nz+1,1))
  allocate(rl_up(npts,1), rs_abs(npts,1), emiss(npts,1), grdflx(npts,1))
  do ip = 1, npts
    read(u_in) utype(ip,1)
    read(u_in) frc(ip,1), tsoil1(ip), xlat(ip,1), tlev0(ip), qlev0(ip), dg0(ip)
  end do
  ! urban_var_init (not a restart): the multi-layer and BEM state
  do ip = 1, npts
    if (utype(ip,1) > 0) then
      trb(ip,:,1) = tblend_tbl(utype(ip,1))
      tw1(ip,:,1) = tblend_tbl(utype(ip,1))
      tw2(ip,:,1) = tblend_tbl(utype(ip,1))
      trv(ip,:,1) = tblend_tbl(utype(ip,1))
    else
      trb(ip,:,1) = tsoil1(ip)
      tw1(ip,:,1) = tsoil1(ip)
      tw2(ip,:,1) = tsoil1(ip)
      trv(ip,:,1) = tsoil1(ip)
    end if
    tgb(ip,:,1) = tsoil1(ip)
    t_pv(ip,:,1) = tsoil1(ip)
    tlev(ip,:,1) = tlev0(ip)
    tw1lev(ip,:,1) = tsoil1(ip)
    tw2lev(ip,:,1) = tsoil1(ip)
    tglev(ip,:,1) = tsoil1(ip)
    tflev(ip,:,1) = tsoil1(ip)
    qlev(ip,:,1) = qlev0(ip)
    dg(ip,:,1) = dg0(ip)
    dgr(ip,:,1) = dg0(ip)
  end do
  sfw1 = 0.; sfw2 = 0.; sfr = 0.; sfg = 0.; sfwin1 = 0.; sfwin2 = 0.
  qr = 0.2; drain = 0.; sfrv = 0.; lfrv = 0.; lfr = 0.; lfg = 0.
  sf_ac = 0.; lf_ac = 0.; cm_ac = 0.; sfvent = 0.; lfvent = 0.; ep_pv = 0.; qgr = 0.2; tgr = 0.; draingr = 0.
  lp = 0.; hi = 0.; lb = 0.; hgt = 0.; xlong = 30.
  a_u = 0.; a_v = 0.; a_t = 0.; a_e = 0.; b_u = 0.; b_v = 0.; b_t = 0.; b_e = 0.; b_q = 0.
  dlg = 0.; dl_u = 0.; sf = 1.; vl = 1.
  rl_up = 0.; rs_abs = 0.; emiss = 0.; grdflx = 0.
  dz8w = 0.; u = 0.; v = 0.; th = 0.; rho = 0.; p = 0.; qv = 0.
  open(newunit=u_out, file=trim(outfile), access='stream', form='unformatted', status='replace')
  do istep = 1, nstep
    read(u_in) declin
    do ip = 1, npts
      read(u_in) swdown(ip,1), glw(ip,1), cosz(ip,1), omg(ip,1), swddir(ip,1), swddif(ip,1), rainbl(ip,1)
      read(u_in) (dz8w(ip,k,1), k = 1, nz)
      read(u_in) (u(ip,k,1), k = 1, nz)
      read(u_in) (v(ip,k,1), k = 1, nz)
      read(u_in) (th(ip,k,1), k = 1, nz)
      read(u_in) (rho(ip,k,1), k = 1, nz)
      read(u_in) (p(ip,k,1), k = 1, nz)
      read(u_in) (qv(ip,k,1), k = 1, nz)
    end do
    call bep_bem(frc, utype, istep, dz8w, dt, u, v, th, rho, p, swdown, glw, 0., 280, xlong, xlat, &
                 declin, cosz, omg, 2, mzrd, mzwd, mgd, mzd, mzdf, mbd, mwd, mgbd, mfbd, mzgrd, nhi, &
                 trb, tw1, tw2, tgb, tlev, qlev, tw1lev, tw2lev, tglev, tflev, sf_ac, lf_ac, cm_ac, &
                 sfvent, lfvent, sfwin1, sfwin2, sfw1, sfw2, sfr, sfg, ep_pv, t_pv, &
                 trv, qr, qgr, tgr, drain, draingr, sfrv, lfrv, dgr, dg, lfr, lfg, rainbl, swddir, swddif, &
                 lp, hi, lb, hgt, a_u, a_v, a_t, a_e, b_u, b_v, b_t, b_e, b_q, dlg, dl_u, sf, vl, &
                 rl_up, rs_abs, emiss, grdflx, qv, &
                 1, npts+1, 1, 2, 1, nz+1, &
                 1, npts, 1, 1, 1, nz+1, &
                 1, npts, 1, 1, 1, nz)
    write(u_out) a_u(:,1:nz,1), a_v(:,1:nz,1), a_t(:,1:nz,1), a_e(:,1:nz,1), b_u(:,1:nz,1), b_v(:,1:nz,1), &
                 b_t(:,1:nz,1), b_e(:,1:nz,1), b_q(:,1:nz,1), dlg(:,1:nz,1), dl_u(:,1:nz,1), sf(:,1:nz+1,1), &
                 vl(:,1:nz,1), rl_up, rs_abs, emiss, grdflx, sf_ac, lf_ac, cm_ac, sfvent, lfvent, ep_pv, &
                 trb, tw1, tw2, tgb, tlev, qlev, tw1lev, tw2lev, tglev, tflev, sfwin1, sfwin2, sfw1, sfw2, sfr, &
                 sfg, t_pv, dgr, dg, lfr, lfg
  end do
  close(u_in)
  close(u_out)
end program driver_bem_fortran
