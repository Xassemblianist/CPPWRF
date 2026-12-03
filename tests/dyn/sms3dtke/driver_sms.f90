! SPDX-License-Identifier: GPL-3.0-or-later
! driver_sms.f90: WRF v4.8.0's own SMS-3DTKE routines (module_diffusion_em: nonlocal_flux, free_atmos_length,
! meso_length_scale, calculate_km_kh with km_opt 5, tke_rhs with km_opt 5, vertical_diffusion_implicit) on the
! inputs of generate_inputs.py, in first_rk_step_part2's order, one specified-boundary patch. REAL is the build's
! kind (-r8: 8 bytes; real*4: 4); the outputs are written as REAL(8).
PROGRAM driver_sms
  USE module_configure, ONLY: grid_config_rec_type
  USE module_state_description, ONLY: P_QV, P_QC, P_QI
  USE module_diffusion_em
  USE module_model_constants, ONLY: ep_1, ep_2, karman
  IMPLICIT NONE
  INTEGER :: nx, ny, nz, i, j, k
  INTEGER :: ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, kts, kte
  REAL(8) :: dx8, dy8, dt8
  REAL :: dx, dy, dt, cf1, cf2, cf3
  INTEGER :: in_unit, out_unit
  CHARACTER(LEN=256) :: in_path, out_path
  TYPE(grid_config_rec_type) :: config_flags
  REAL, ALLOCATABLE, DIMENSION(:) :: dn, dnw, fnm, fnp, c1h, c2h, c1f, c2f, t_base, qv_base, u_base, v_base
  REAL, ALLOCATABLE, DIMENSION(:,:) :: mut, msftx, msfty, ust, ustm, hfx, qfx, br, wspd, rmol, pblh, u10, v10, &
                                       gamu, gamv
  INTEGER, ALLOCATABLE :: kpbl(:,:)
  REAL, ALLOCATABLE, DIMENSION(:,:,:) :: rdzw, rdz, th, tphy, pphy, p8w, t8w, rho, uphy, vphy, u2, v2, wvel, t2, &
       tke, zx, zy, d11, d22, d33, d12, d13, d23, div, nlflux, elmin, dlk, bn2, xkmh, xkmv, xkhh, xkhv, &
       xkmv_meso, l_diss, ru_t, rv_t, rw_t, rt_t, tke_t, z
  REAL, ALLOCATABLE :: moist(:,:,:,:), moist_t(:,:,:,:), dummy4(:,:,:,:)

  CALL GET_COMMAND_ARGUMENT(1, in_path)
  CALL GET_COMMAND_ARGUMENT(2, out_path)
  OPEN(NEWUNIT=in_unit, FILE=TRIM(in_path), ACCESS='STREAM', STATUS='OLD', FORM='UNFORMATTED')
  READ(in_unit) nx, ny, nz
  READ(in_unit) dx8, dy8
  READ(in_unit) dt8
  dx = dx8; dy = dy8; dt = dt8
  ids = 1; ide = nx + 1; jds = 1; jde = ny + 1; kds = 1; kde = nz + 1
  ims = 0; ime = nx + 2; jms = 0; jme = ny + 2; kms = 1; kme = nz + 1
  its = ids; ite = ide; jts = jds; jte = jde; kts = kds; kte = kde
  P_QV = 2; P_QC = 3; P_QI = 4
  cf1 = 0.; cf2 = 0.; cf3 = 0.

  ALLOCATE(dn(kms:kme), dnw(kms:kme), fnm(kms:kme), fnp(kms:kme), c1h(kms:kme), c2h(kms:kme), c1f(kms:kme), &
           c2f(kms:kme), t_base(kms:kme), qv_base(kms:kme), u_base(kms:kme), v_base(kms:kme))
  u_base = 0.; v_base = 0.
  CALL ri1(dn); CALL ri1(dnw); CALL ri1(fnm); CALL ri1(fnp); CALL ri1(c1h); CALL ri1(c2h); CALL ri1(c1f); CALL ri1(c2f)
  CALL ri1(t_base); CALL ri1(qv_base)
  ALLOCATE(mut(ims:ime,jms:jme), msftx(ims:ime,jms:jme), msfty(ims:ime,jms:jme), ust(ims:ime,jms:jme), &
           ustm(ims:ime,jms:jme), hfx(ims:ime,jms:jme), qfx(ims:ime,jms:jme), br(ims:ime,jms:jme), &
           wspd(ims:ime,jms:jme), rmol(ims:ime,jms:jme), pblh(ims:ime,jms:jme), u10(ims:ime,jms:jme), &
           v10(ims:ime,jms:jme), gamu(ims:ime,jms:jme), gamv(ims:ime,jms:jme), kpbl(ims:ime,jms:jme))
  CALL ri2(mut); CALL ri2(msftx); CALL ri2(msfty); CALL ri2(ust); CALL ri2(ustm); CALL ri2(hfx); CALL ri2(qfx); CALL ri2(br)
  CALL ri2(wspd); CALL ri2(rmol); CALL ri2(pblh); CALL ri2(u10); CALL ri2(v10); CALL ri2(gamu); CALL ri2(gamv)
  kpbl = 0
  ALLOCATE(rdzw(ims:ime,kms:kme,jms:jme), rdz(ims:ime,kms:kme,jms:jme), th(ims:ime,kms:kme,jms:jme), &
           tphy(ims:ime,kms:kme,jms:jme), pphy(ims:ime,kms:kme,jms:jme), p8w(ims:ime,kms:kme,jms:jme), &
           t8w(ims:ime,kms:kme,jms:jme), rho(ims:ime,kms:kme,jms:jme), uphy(ims:ime,kms:kme,jms:jme), &
           vphy(ims:ime,kms:kme,jms:jme), u2(ims:ime,kms:kme,jms:jme), v2(ims:ime,kms:kme,jms:jme), &
           wvel(ims:ime,kms:kme,jms:jme), t2(ims:ime,kms:kme,jms:jme), tke(ims:ime,kms:kme,jms:jme), &
           zx(ims:ime,kms:kme,jms:jme), zy(ims:ime,kms:kme,jms:jme), d11(ims:ime,kms:kme,jms:jme), &
           d22(ims:ime,kms:kme,jms:jme), d33(ims:ime,kms:kme,jms:jme), d12(ims:ime,kms:kme,jms:jme), &
           d13(ims:ime,kms:kme,jms:jme), d23(ims:ime,kms:kme,jms:jme), div(ims:ime,kms:kme,jms:jme))
  ALLOCATE(moist(ims:ime,kms:kme,jms:jme,4), moist_t(ims:ime,kms:kme,jms:jme,4), dummy4(ims:ime,kms:kme,jms:jme,1))
  moist = 0.; moist_t = 0.; dummy4 = 0.
  CALL ri3(rdzw); CALL ri3(rdz); CALL ri3(th); CALL ri3(tphy); CALL ri3(pphy); CALL ri3(p8w); CALL ri3(t8w); CALL ri3(rho)
  CALL ri3(uphy); CALL ri3(vphy); CALL ri3(u2); CALL ri3(v2); CALL ri3(wvel); CALL ri3(t2)
  CALL ri3(moist(:,:,:,2)); CALL ri3(moist(:,:,:,3)); CALL ri3(moist(:,:,:,4))
  CALL ri3(tke); CALL ri3(zx); CALL ri3(zy); CALL ri3(d11); CALL ri3(d22); CALL ri3(d33); CALL ri3(d12); CALL ri3(d13)
  CALL ri3(d23); CALL ri3(div)
  ALLOCATE(ru_t(ims:ime,kms:kme,jms:jme), rv_t(ims:ime,kms:kme,jms:jme), rw_t(ims:ime,kms:kme,jms:jme), &
           rt_t(ims:ime,kms:kme,jms:jme), tke_t(ims:ime,kms:kme,jms:jme))
  CALL ri3(ru_t); CALL ri3(rv_t); CALL ri3(rw_t); CALL ri3(rt_t); CALL ri3(tke_t)
  CALL ri3(moist_t(:,:,:,2)); CALL ri3(moist_t(:,:,:,3)); CALL ri3(moist_t(:,:,:,4))
  CLOSE(in_unit)
  ALLOCATE(nlflux(ims:ime,kms:kme,jms:jme), elmin(ims:ime,kms:kme,jms:jme), dlk(ims:ime,kms:kme,jms:jme), &
           bn2(ims:ime,kms:kme,jms:jme), xkmh(ims:ime,kms:kme,jms:jme), xkmv(ims:ime,kms:kme,jms:jme), &
           xkhh(ims:ime,kms:kme,jms:jme), xkhv(ims:ime,kms:kme,jms:jme), xkmv_meso(ims:ime,kms:kme,jms:jme), &
           l_diss(ims:ime,kms:kme,jms:jme), z(ims:ime,kms:kme,jms:jme))
  nlflux = 0.; elmin = 0.; dlk = 0.; bn2 = 0.; xkmh = 0.; xkmv = 0.; xkhh = 0.; xkhv = 0.; xkmv_meso = 0.
  l_diss = 0.; z = 0.

  config_flags%periodic_x = .FALSE.; config_flags%periodic_y = .FALSE.
  config_flags%specified = .TRUE.; config_flags%nested = .FALSE.
  config_flags%open_xs = .FALSE.; config_flags%open_xe = .FALSE.
  config_flags%open_ys = .FALSE.; config_flags%open_ye = .FALSE.
  config_flags%symmetric_xs = .FALSE.; config_flags%symmetric_xe = .FALSE.
  config_flags%symmetric_ys = .FALSE.; config_flags%symmetric_ye = .FALSE.
  config_flags%polar = .FALSE.
  config_flags%km_opt = 5; config_flags%diff_opt = 2; config_flags%isfflx = 1; config_flags%bl_pbl_physics = 0
  config_flags%c_k = 0.15; config_flags%c_s = 0.25; config_flags%mix_full_fields = .FALSE.
  config_flags%use_theta_m = 1; config_flags%tke_heat_flux = 0.; config_flags%tke_drag_coefficient = 0.
  config_flags%damp_opt = 0; config_flags%sfs_opt = 0; config_flags%m_opt = 0

  OPEN(NEWUNIT=out_unit, FILE=TRIM(out_path), ACCESS='STREAM', STATUS='REPLACE', FORM='UNFORMATTED')

  CALL nonlocal_flux(config_flags, nlflux, gamu, gamv, pblh, kpbl, dx, dy, dt, ust, hfx, qfx, br, ep_1, ep_2, &
                     karman, uphy, vphy, th, rho, moist, 4, msftx, msfty, rdzw, u10, v10, wspd, &
                     ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, kts, kte)
  CALL wo3(nlflux, nz + 1); CALL wo2(gamu); CALL wo2(gamv); CALL wo2(pblh); CALL wo2(REAL(kpbl))
  CALL free_atmos_length(config_flags, dx, dy, rdzw, rdz, tke, th, elmin, hfx, qfx, moist, 4, &
                         ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, kts, kte)
  CALL wo3(elmin, nz)
  CALL meso_length_scale(config_flags, dx, dy, rdzw, rdz, tke, p8w, t8w, th, dlk, pblh, elmin, rmol, rho, hfx, qfx, &
                         moist, 4, ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, &
                         kts, kte)
  CALL wo3(dlk, nz)
  CALL calculate_km_kh(config_flags, dt, 0.2, 5000., 0, xkmh, xkmv, xkhh, xkhv, bn2, 0., 0., div, &
                       d11, d22, d33, d12, d13, d23, tke, p8w, t8w, th, tphy, pphy, moist, dn, dnw, dx, dy, rdz, &
                       rdzw, 0, 4, cf1, cf2, cf3, .FALSE., 0.1, msftx, msfty, zx, zy, pblh, dlk, xkmv_meso, &
                       ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, kts, kte)
  CALL wo3(bn2, nz); CALL wo3(xkmh, nz); CALL wo3(xkmv, nz); CALL wo3(xkhh, nz); CALL wo3(xkhv, nz)
  CALL wo3(xkmv_meso, nz)
  CALL tke_rhs(tke_t, bn2, config_flags, d11, d22, d33, d12, d13, d23, u2, v2, wvel, div, tke, mut, c1h, c2h, &
               th, pphy, p8w, t8w, z, fnm, fnp, cf1, cf2, cf3, msftx, msfty, xkmh, xkmv, xkhv, 1./dx, 1./dy, &
               dx, dy, dt, zx, zy, rdz, rdzw, dn, dnw, 0, hfx, qfx, moist(:,:,:,2), ustm, rho, &
               l_diss, nlflux, pblh, dlk, &
               ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, kts, kte)
  CALL wo3(tke_t, nz); CALL wo3(l_diss, nz)
  CALL vertical_diffusion_implicit(ru_t, rv_t, rw_t, rt_t, tke_t, moist_t, 4, dummy4, 1, dummy4, 1, dummy4, 1, &
                                   u2, v2, wvel, dt, t2, u_base, v_base, t_base, qv_base, mut, tke, th, config_flags, &
                                   moist, dummy4, dummy4, dummy4, xkmv, xkhv, xkmh, 5, fnm, fnp, dn, dnw, rdz, rdzw, &
                                   hfx, qfx, ustm, rho, nlflux, gamu, gamv, xkmv_meso, l_diss, c1h, c2h, c1f, c2f, &
                                   ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, its, ite, jts, jte, &
                                   kts, kte)
  CALL wo3u(ru_t); CALL wo3v(rv_t); CALL wo3(rw_t, nz + 1); CALL wo3(rt_t, nz); CALL wo3(tke_t, nz)
  CALL wo3(moist_t(:,:,:,2), nz); CALL wo3(moist_t(:,:,:,3), nz); CALL wo3(moist_t(:,:,:,4), nz); CALL wo2(hfx)
  CLOSE(out_unit)

CONTAINS
  SUBROUTINE ri1(a)
    REAL, INTENT(OUT) :: a(kms:kme)
    REAL(8) :: b(kms:kme)
    READ(in_unit) b
    a = b
  END SUBROUTINE
  SUBROUTINE ri2(a)
    REAL, INTENT(OUT) :: a(ims:ime,jms:jme)
    REAL(8) :: b(ims:ime,jms:jme)
    READ(in_unit) b
    a = b
  END SUBROUTINE
  SUBROUTINE ri3(a)
    REAL, INTENT(OUT) :: a(ims:ime,kms:kme,jms:jme)
    REAL(8) :: b(ims:ime,kms:kme,jms:jme)
    READ(in_unit) b
    a = b
  END SUBROUTINE
  SUBROUTINE wo2(a)
    REAL, INTENT(IN) :: a(ims:ime,jms:jme)
    WRITE(out_unit) REAL(a(1:nx,1:ny), 8)
  END SUBROUTINE
  SUBROUTINE wo3(a, nk)
    REAL, INTENT(IN) :: a(ims:ime,kms:kme,jms:jme)
    INTEGER, INTENT(IN) :: nk
    WRITE(out_unit) REAL(a(1:nx,1:nk,1:ny), 8)
  END SUBROUTINE
  SUBROUTINE wo3u(a)
    REAL, INTENT(IN) :: a(ims:ime,kms:kme,jms:jme)
    WRITE(out_unit) REAL(a(1:nx+1,1:nz,1:ny), 8)
  END SUBROUTINE
  SUBROUTINE wo3v(a)
    REAL, INTENT(IN) :: a(ims:ime,kms:kme,jms:jme)
    WRITE(out_unit) REAL(a(1:nx,1:nz,1:ny+1), 8)
  END SUBROUTINE
END PROGRAM driver_sms
