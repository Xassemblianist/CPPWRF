! SPDX-License-Identifier: GPL-3.0-or-later
! WRF v4.8.0's gwdo_gsl (module_bl_gwdo_gsl.o of the -r8 or the real*4 build) for the columns of generate_inputs.py,
! as module_pbl_driver.F calls it for gwd_opt = 3 with gwd_diags = 1 (spp_pbl = 0); writes RUBLTEN, RVBLTEN,
! RTHBLTEN, the eight DTAUX3D_* / DTAUY3D_* and the eight DUSFCG_* / DVSFCG_* (driver_gsl.cpp's order).
program driver_gsl_fortran
  use module_bl_gwdo_gsl, only: gwdo_gsl
  implicit none
  character(len=256) :: infile, outfile
  integer :: n, nz, i, k, iunit, m
  real :: sc(8), ptop
  real, allocatable :: znu(:), znw(:)
  real, allocatable, dimension(:,:,:) :: u, v, t, qv, p, pi3d, z, dz, p8w, rub, rvb, rthb, d3(:,:,:,:)
  real, allocatable :: s2(:,:,:), d2(:,:,:)
  integer, allocatable :: kpbl(:,:)
  call get_command_argument(1, infile)
  call get_command_argument(2, outfile)
  open(newunit=iunit, file=trim(infile), status='old', access='stream', form='unformatted', convert='little_endian')
  read(iunit) n, nz
  read(iunit) sc
  allocate(znu(nz+1), znw(nz+1))
  znu = 0; znw = 0
  read(iunit) (znu(k), k=1,nz)
  allocate(u(n,nz+1,1), v(n,nz+1,1), t(n,nz+1,1), qv(n,nz+1,1), p(n,nz+1,1), pi3d(n,nz+1,1), z(n,nz+1,1), &
           dz(n,nz+1,1), p8w(n,nz+1,1), rub(n,nz+1,1), rvb(n,nz+1,1), rthb(n,nz+1,1), d3(n,nz+1,1,8), &
           s2(n,1,25), d2(n,1,8), kpbl(n,1))
  u = 0; v = 0; t = 0; qv = 0; p = 0; pi3d = 0; z = 0; dz = 0; p8w = 0; rub = 0; rvb = 0; rthb = 0; d3 = 0; d2 = 0
  read(iunit) ((u(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((v(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((t(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((qv(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((p(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((pi3d(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((z(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((dz(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((p8w(i,k,1), i=1,n), k=1,nz+1)
  read(iunit) ((rub(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((rvb(i,k,1), i=1,n), k=1,nz)
  read(iunit) ((rthb(i,k,1), i=1,n), k=1,nz)
  do m = 1, 25
    read(iunit) (s2(i,1,m), i=1,n)
  end do
  read(iunit) (kpbl(i,1), i=1,n)
  close(iunit)
  ptop = 5000.
  call gwdo_gsl(u3d=u, v3d=v, t3d=t, qv3d=qv, p3d=p, p3di=p8w, pi3d=pi3d, z=z, &
       rublten=rub, rvblten=rvb, rthblten=rthb, &
       dtaux3d_ls=d3(:,:,:,1), dtauy3d_ls=d3(:,:,:,2), dtaux3d_bl=d3(:,:,:,3), dtauy3d_bl=d3(:,:,:,4), &
       dtaux3d_ss=d3(:,:,:,5), dtauy3d_ss=d3(:,:,:,6), dtaux3d_fd=d3(:,:,:,7), dtauy3d_fd=d3(:,:,:,8), &
       dusfcg_ls=d2(:,:,1), dvsfcg_ls=d2(:,:,2), dusfcg_bl=d2(:,:,3), dvsfcg_bl=d2(:,:,4), &
       dusfcg_ss=d2(:,:,5), dvsfcg_ss=d2(:,:,6), dusfcg_fd=d2(:,:,7), dvsfcg_fd=d2(:,:,8), &
       xland=s2(:,:,1), br=s2(:,:,2), &
       var2d=s2(:,:,6), oc12d=s2(:,:,7), oa2d1=s2(:,:,8), oa2d2=s2(:,:,9), oa2d3=s2(:,:,10), oa2d4=s2(:,:,11), &
       ol2d1=s2(:,:,12), ol2d2=s2(:,:,13), ol2d3=s2(:,:,14), ol2d4=s2(:,:,15), &
       var2dss=s2(:,:,16), oc12dss=s2(:,:,17), oa2d1ss=s2(:,:,18), oa2d2ss=s2(:,:,19), oa2d3ss=s2(:,:,20), &
       oa2d4ss=s2(:,:,21), ol2d1ss=s2(:,:,22), ol2d2ss=s2(:,:,23), ol2d3ss=s2(:,:,24), ol2d4ss=s2(:,:,25), &
       sina=s2(:,:,4), cosa=s2(:,:,5), znu=znu, znw=znw, p_top=ptop, dz=dz, pblh=s2(:,:,3), &
       cp=sc(3), g=sc(4), rd=sc(5), rv=sc(6), ep1=sc(7), pi=sc(8), dt=sc(2), dx=sc(1), kpbl2d=kpbl, &
       itimestep=1, gwd_opt=3, gwd_diags=1, spp_pbl=0, &
       ids=1, ide=n+1, jds=1, jde=2, kds=1, kde=nz+1, ims=1, ime=n, jms=1, jme=1, kms=1, kme=nz+1, &
       its=1, ite=n, jts=1, jte=1, kts=1, kte=nz)
  open(newunit=iunit, file=trim(outfile), status='replace', access='stream', form='unformatted', &
       convert='little_endian')
  write(iunit) ((rub(i,k,1), i=1,n), k=1,nz)
  write(iunit) ((rvb(i,k,1), i=1,n), k=1,nz)
  write(iunit) ((rthb(i,k,1), i=1,n), k=1,nz)
  do m = 1, 8
    write(iunit) ((d3(i,k,1,m), i=1,n), k=1,nz)
  end do
  do m = 1, 8
    write(iunit) (d2(i,1,m), i=1,n)
  end do
  close(iunit)
end program driver_gsl_fortran
