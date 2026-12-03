! SPDX-License-Identifier: GPL-3.0-or-later
! WRF v4.8.0's bl_shinhong_run (physics_mmm/bl_shinhong.o of the -r8 or the real*4 build) for the columns of
! generate_inputs.py, as module_bl_shinhong.F's shinhong calls it (nmix = 0, uox / vox = UOCE / VOCE, ctopo / ctopo2,
! flag_bep = .false., dxmeter = DX2D) with the generated TKE as its input tke; RTHBLTEN = the theta tendency / pi3d as
! the wrapper (NEED_B4B_DURING_CCPP_TESTING). Writes RUBLTEN .. RQIBLTEN, EXCH_H, EXCH_M, TKE, EL_PBL, then HPBL,
! WSTAR, DELTA, KPBL, U10, V10 (driver_shinhong.cpp's order).
program driver_shinhong_fortran
  use bl_shinhong, only: bl_shinhong_run
  implicit none
  integer, parameter :: r8 = kind(1.0)  ! the build's REAL (-r8: 8 bytes, real*4: 4)
  character(len=256) :: infile, outfile, errmsg
  integer :: n, nz, i, k, iunit, errflg
  integer :: flags(5)
  real(r8) :: dt, cst(10)
  real(r8), allocatable, dimension(:,:) :: u, v, t, qv, qc, qi, p, p8w, pi3d, dz, rthr, tke, el, &
       rub, rvb, rthb, rqvb, rqcb, rqib, exh, exm
  real(r8), allocatable :: qmix(:,:,:), rqmix(:,:,:)
  real(r8), allocatable, dimension(:) :: psfc, znt, ust, psim, psih, xland, hfx, qfx, wspd, br, u10, v10, uoce, voce, &
       corf, dx, ctopo, ctopo2, hpbl, wstar, delta
  integer, allocatable :: kpbl(:)
  call get_command_argument(1, infile)
  call get_command_argument(2, outfile)
  open(newunit=iunit, file=trim(infile), status='old', access='stream', form='unformatted', convert='little_endian')
  read(iunit) n, nz
  read(iunit) dt
  read(iunit) flags
  read(iunit) cst
  allocate(u(n,nz), v(n,nz), t(n,nz), qv(n,nz), qc(n,nz), qi(n,nz), p(n,nz), p8w(n,nz+1), pi3d(n,nz), dz(n,nz), &
           rthr(n,nz), tke(n,nz), el(n,nz), rub(n,nz), rvb(n,nz), rthb(n,nz), rqvb(n,nz), rqcb(n,nz), rqib(n,nz), &
           exh(n,nz), exm(n,nz), qmix(n,nz,0), rqmix(n,nz,0))
  allocate(psfc(n), znt(n), ust(n), psim(n), psih(n), xland(n), hfx(n), qfx(n), wspd(n), br(n), u10(n), v10(n), &
           uoce(n), voce(n), corf(n), dx(n), ctopo(n), ctopo2(n), hpbl(n), wstar(n), delta(n), kpbl(n))
  rub = 0; rvb = 0; rthb = 0; rqvb = 0; rqcb = 0; rqib = 0; exh = 0; exm = 0; el = 0
  hpbl = 0; wstar = 0; delta = 0; kpbl = 0
  read(iunit) ((u(i,k), i=1,n), k=1,nz)
  read(iunit) ((v(i,k), i=1,n), k=1,nz)
  read(iunit) ((t(i,k), i=1,n), k=1,nz)
  read(iunit) ((qv(i,k), i=1,n), k=1,nz)
  read(iunit) ((qc(i,k), i=1,n), k=1,nz)
  read(iunit) ((qi(i,k), i=1,n), k=1,nz)
  read(iunit) ((p(i,k), i=1,n), k=1,nz)
  read(iunit) ((p8w(i,k), i=1,n), k=1,nz+1)
  read(iunit) ((pi3d(i,k), i=1,n), k=1,nz)
  read(iunit) ((dz(i,k), i=1,n), k=1,nz)
  read(iunit) ((rthr(i,k), i=1,n), k=1,nz)
  read(iunit) ((tke(i,k), i=1,n), k=1,nz)
  read(iunit) psfc
  read(iunit) znt
  read(iunit) ust
  read(iunit) psim
  read(iunit) psih
  read(iunit) xland
  read(iunit) hfx
  read(iunit) qfx
  read(iunit) wspd
  read(iunit) br
  read(iunit) u10
  read(iunit) v10
  read(iunit) uoce
  read(iunit) voce
  read(iunit) corf
  read(iunit) dx
  read(iunit) ctopo
  read(iunit) ctopo2
  close(iunit)
  call bl_shinhong_run(ux=u, vx=v, tx=t, qvx=qv, qcx=qc, qix=qi, nmix=0, qmix=qmix, p2d=p, p2di=p8w, pi2d=pi3d, &
       f_qc=flags(1) == 1, f_qi=flags(2) == 1, &
       utnp=rub, vtnp=rvb, ttnp=rthb, qvtnp=rqvb, qctnp=rqcb, qitnp=rqib, qmixtnp=rqmix, &
       cp=cst(1), g=cst(2), rovcp=cst(3), rd=cst(4), rovg=cst(5), ep1=cst(6), ep2=cst(7), karman=cst(8), &
       xlv=cst(9), rv=cst(10), dz8w2d=dz, psfcpa=psfc, &
       znt=znt, ust=ust, hpbl=hpbl, psim=psim, psih=psih, xland=xland, hfx=hfx, qfx=qfx, wspd=wspd, br=br, &
       dt=dt, kpbl1d=kpbl, exch_hx=exh, exch_mx=exm, wstar=wstar, delta=delta, &
       if_shinhong_nonlocal_flux=flags(3) == 1, tke=tke, el_pbl=el, corf=corf, u10=u10, v10=v10, &
       uox=uoce, vox=voce, rthraten=rthr, if_scu_mixing=flags(4) == 1, if_dissipative_heating=flags(5) == 1, &
       ctopo=ctopo, ctopo2=ctopo2, dxmeter=dx, flag_bep=.false., its=1, ite=n, kte=nz, kme=nz+1, &
       errmsg=errmsg, errflg=errflg)
  rthb = rthb / pi3d
  open(newunit=iunit, file=trim(outfile), status='replace', access='stream', form='unformatted', &
       convert='little_endian')
  write(iunit) rub, rvb, rthb, rqvb, rqcb, rqib, exh, exm, tke, el
  write(iunit) hpbl, wstar, delta, real(kpbl, r8), u10, v10
  close(iunit)
end program driver_shinhong_fortran
