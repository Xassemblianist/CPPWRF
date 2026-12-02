! Stochastic physics oracle: WRF 4.8.0's own module_stoch objects (INITIALIZE_STOCH, RAND_PERT_UPDATE,
! UPDATE_STOCH_TEN, perturb_physics_tend; FFTPACK5 cfft1i / cfft1b; gfortran's random_seed / random_number) on a
! small domain, in first_rk_step_part2's order. Binary output: oracle.bin (see the C++ test for the layout).
program stoch_oracle
  USE module_configure, ONLY : grid_config_rec_type
  USE module_domain_type, ONLY : domain
  USE module_stoch
  IMPLICIT NONE
  INTEGER :: nx, ny, nz, nsteps, vs, nens_in, iarg
  CHARACTER(len=32) :: arg
  INTEGER :: ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme
  TYPE(grid_config_rec_type) :: cf
  TYPE(domain), TARGET :: grid
  INTEGER :: step, i, j, k, u_out, nsl, seed_dim
  REAL, ALLOCATABLE :: ru(:,:,:), rv(:,:,:), tt(:,:,:), qv(:,:,:), mu(:,:), mub(:,:), c1h(:), c2h(:)

  CALL get_command_argument(1, arg); READ(arg,*) nx
  CALL get_command_argument(2, arg); READ(arg,*) ny
  CALL get_command_argument(3, arg); READ(arg,*) nz
  CALL get_command_argument(4, arg); READ(arg,*) nsteps
  CALL get_command_argument(5, arg); READ(arg,*) vs
  CALL get_command_argument(6, arg); READ(arg,*) nens_in
  ids = 1; ide = nx; jds = 1; jde = ny; kds = 1; kde = nz
  ims = -2; ime = ide + 3; jms = -2; jme = jde + 3; kms = 1; kme = kde
  nsl = kde
  CALL random_seed(size=seed_dim)

  cf%restart = .false.
  cf%hrrr_cycling = .true.
  cf%seed_dim = seed_dim
  cf%nens = nens_in
  cf%start_year = 2026; cf%start_month = 10; cf%start_day = 12; cf%start_hour = 0
  cf%multi_perturb = 0
  cf%num_pert_3d = 15

  grid%id = 1
  grid%itimestep = 0
  grid%num_tiles = 1
  ALLOCATE(grid%i_start(1), grid%i_end(1), grid%j_start(1), grid%j_end(1))
  grid%i_start(1) = ids; grid%i_end(1) = ide; grid%j_start(1) = jds; grid%j_end(1) = jde
  grid%skebs_on = 1; grid%sppt_on = 1; grid%rand_perturb_on = 1
  grid%spp_conv = 1; grid%spp_pbl = 1; grid%spp_lsm = 1
  grid%num_stoch_levels = nsl
  grid%skebs_vertstruc = vs; grid%sppt_vertstruc = 0; grid%rand_pert_vertstruc = vs
  grid%vertstruc_spp_conv = 0; grid%vertstruc_spp_pbl = vs; grid%vertstruc_spp_lsm = 0
  grid%time_step = 90
  grid%dx = 15000.; grid%dy = 15000.
  grid%kminforct = 1; grid%lminforct = 1; grid%kmaxforct = 1000000; grid%lmaxforct = 1000000
  grid%kmaxforcth = 0; grid%lmaxforcth = 0
  grid%tot_backscat_psi = 1.0E-05; grid%tot_backscat_t = 1.0E-06
  grid%ztau_psi = 10800.0; grid%ztau_t = 10800.0
  grid%rexponent_psi = -1.83; grid%rexponent_t = -1.83
  grid%iseed_skebs = 811; grid%iseed_sppt = 53; grid%iseed_rand_pert = 17
  grid%iseed_spp_conv = 171; grid%iseed_spp_pbl = 217; grid%iseed_spp_lsm = 317
  grid%gridpt_stddev_sppt = 0.5; grid%stddev_cutoff_sppt = 2.0
  grid%lengthscale_sppt = 150000.0; grid%timescale_sppt = 21600.0
  grid%gridpt_stddev_rand_pert = 0.03; grid%stddev_cutoff_rand_pert = 3.0
  grid%lengthscale_rand_pert = 500000.0; grid%timescale_rand_pert = 21600.0
  grid%gridpt_stddev_spp_conv = 0.3; grid%stddev_cutoff_spp_conv = 3.0
  grid%lengthscale_spp_conv = 150000.0; grid%timescale_spp_conv = 21600.0
  grid%gridpt_stddev_spp_pbl = 0.15; grid%stddev_cutoff_spp_pbl = 2.0
  grid%lengthscale_spp_pbl = 700000.0; grid%timescale_spp_pbl = 21600.0
  grid%gridpt_stddev_spp_lsm = 0.3; grid%stddev_cutoff_spp_lsm = 3.0
  grid%lengthscale_spp_lsm = 50000.0; grid%timescale_spp_lsm = 86400.0

  CALL a2(grid%spstream_amp); CALL a2(grid%spstreamforcs); CALL a2(grid%spstreamforcc)
  CALL a2(grid%spt_amp); CALL a2(grid%sptforcs); CALL a2(grid%sptforcc)
  CALL a2(grid%sppt_amp); CALL a2(grid%spptforcs); CALL a2(grid%spptforcc)
  CALL a2(grid%sp_amp); CALL a2(grid%spforcs); CALL a2(grid%spforcc)
  CALL a2(grid%sp_amp2); CALL a2(grid%spforcs2); CALL a2(grid%spforcc2)
  CALL a2(grid%sp_amp3); CALL a2(grid%spforcs3); CALL a2(grid%spforcc3)
  CALL a2(grid%sp_amp4); CALL a2(grid%spforcs4); CALL a2(grid%spforcc4)
  ALLOCATE(grid%vertstrucc(ims:ime,kms:kme,jms:jme), grid%vertstrucs(ims:ime,kms:kme,jms:jme))
  grid%vertstrucc = 0.; grid%vertstrucs = 0.
  ALLOCATE(grid%vertampuv(kms:kme), grid%vertampt(kms:kme))
  grid%vertampuv = 0.; grid%vertampt = 0.
  CALL a3(grid%rand_real); CALL a3(grid%rand_imag)
  CALL a3(grid%ru_tendf_stoch); CALL a3(grid%rv_tendf_stoch); CALL a3(grid%rt_tendf_stoch)
  CALL a3(grid%rstoch); CALL a3(grid%rand_pert)
  CALL a3(grid%pattern_spp_conv); CALL a3(grid%pattern_spp_pbl); CALL a3(grid%pattern_spp_lsm)
  ALLOCATE(grid%iseedarr_skebs(seed_dim), grid%iseedarr_sppt(seed_dim), grid%iseedarr_rand_pert(seed_dim), &
           grid%iseedarr_spp_conv(seed_dim), grid%iseedarr_spp_pbl(seed_dim), grid%iseedarr_spp_lsm(seed_dim))
  grid%iseedarr_skebs = 0; grid%iseedarr_sppt = 0; grid%iseedarr_rand_pert = 0
  grid%iseedarr_spp_conv = 0; grid%iseedarr_spp_pbl = 0; grid%iseedarr_spp_lsm = 0

  OPEN(newunit=u_out, file='oracle.bin', access='stream', form='unformatted', status='replace')
  WRITE(u_out) seed_dim

  grid%num_tiles = 0  ! start_em runs before solve_em's first set_tiles
  CALL INITIALIZE_STOCH(grid, cf, .true., &
       ids, ide, jds, jde, kds, kde, ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, &
       ids, ide, jds, jde, kds, kde, ims, ime, jms, jme, kms, kme, ids, ide, jds, jde, kds, kde, &
       ims, ime, jms, jme, kms, kme, ids, ide, jds, jde, kds, kde)
  ! after the initialisation: the amplitudes, the vertical structure, the spun-up rand_perturb state, the seeds
  CALL w2(grid%spstream_amp); CALL w2(grid%spt_amp); CALL w2(grid%sppt_amp); CALL w2(grid%sp_amp)
  CALL w2(grid%sp_amp2); CALL w2(grid%sp_amp3); CALL w2(grid%sp_amp4)
  WRITE(u_out) grid%vertstrucc(ids:ide,kds:kde,jds:jde), grid%vertstrucs(ids:ide,kds:kde,jds:jde)
  WRITE(u_out) grid%alph_psi, grid%alph_t, grid%alph_sppt, grid%alph_rand, grid%alph_rand2, grid%alph_rand3, &
               grid%alph_rand4
  CALL w2(grid%spforcc); CALL w2(grid%spforcs); CALL w3(grid%rand_pert)
  CALL wseeds()
  grid%num_tiles = 1

  ALLOCATE(ru(ims:ime,kms:kme,jms:jme), rv(ims:ime,kms:kme,jms:jme), tt(ims:ime,kms:kme,jms:jme), &
           qv(ims:ime,kms:kme,jms:jme), mu(ims:ime,jms:jme), mub(ims:ime,jms:jme), c1h(kms:kme), c2h(kms:kme))
  DO k = kms, kme
    c1h(k) = 1.0 - REAL(k) * 0.0625
    c2h(k) = REAL(k) * 512.0
  END DO
  DO j = jms, jme
    DO i = ims, ime
      mu(i,j) = REAL(MOD(i * 37 + j * 101, 257) - 128) * 0.25
      mub(i,j) = 80000.0 + REAL(MOD(i * 13 + j * 7, 1001)) * 4.0
    END DO
  END DO

  DO step = 1, nsteps
    ! module_first_rk_step_part2.F:155-381 (domain 1)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPTFORCS,grid%SPTFORCC, grid%SPT_AMP,grid%ALPH_T, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_skebs, seed_dim, grid%DX,grid%DY,grid%skebs_vertstruc, &
         grid%rt_tendf_stoch, grid%stddev_cutoff_sppt,grid%gridpt_stddev_sppt, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPUV)
    CALL RAND_PERT_UPDATE(grid,'U', grid%SPSTREAMFORCS,grid%SPSTREAMFORCC, grid%SPSTREAM_AMP,grid%ALPH_PSI, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_skebs, seed_dim, grid%DX,grid%DY,grid%skebs_vertstruc, &
         grid%ru_tendf_stoch, grid%stddev_cutoff_sppt,grid%gridpt_stddev_sppt, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPUV)
    CALL RAND_PERT_UPDATE(grid,'V', grid%SPSTREAMFORCS,grid%SPSTREAMFORCC, grid%SPSTREAM_AMP,grid%ALPH_PSI, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_skebs, seed_dim, grid%DX,grid%DY,grid%skebs_vertstruc, &
         grid%rv_tendf_stoch, grid%stddev_cutoff_sppt,grid%gridpt_stddev_sppt, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPPTFORCS,grid%SPPTFORCC, grid%SPPT_AMP,grid%ALPH_SPPT, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_sppt, seed_dim, grid%DX,grid%DY,grid%sppt_vertstruc, &
         grid%rstoch, grid%stddev_cutoff_sppt,grid%gridpt_stddev_sppt, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPFORCS,grid%SPFORCC, grid%SP_AMP,grid%ALPH_RAND, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_rand_pert, seed_dim, grid%DX,grid%DY,grid%rand_pert_vertstruc, &
         grid%RAND_PERT, grid%stddev_cutoff_rand_pert,grid%gridpt_stddev_rand_pert, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPFORCS2,grid%SPFORCC2, grid%SP_AMP2,grid%ALPH_RAND2, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_spp_conv, seed_dim, grid%DX,grid%DY,grid%vertstruc_spp_conv, &
         grid%pattern_spp_conv, grid%stddev_cutoff_spp_conv,grid%gridpt_stddev_spp_conv, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPFORCS3,grid%SPFORCC3, grid%SP_AMP3,grid%ALPH_RAND3, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_spp_pbl, seed_dim, grid%DX,grid%DY,grid%vertstruc_spp_pbl, &
         grid%pattern_spp_pbl, grid%stddev_cutoff_spp_pbl,grid%gridpt_stddev_spp_pbl, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL RAND_PERT_UPDATE(grid,'T', grid%SPFORCS4,grid%SPFORCC4, grid%SP_AMP4,grid%ALPH_RAND4, &
         ids,ide,jds,jde,kds,kde, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, kds,kde, &
         ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, &
         nsl,nsl,nsl,nsl, cf%restart, grid%iseedarr_spp_lsm, seed_dim, grid%DX,grid%DY,grid%vertstruc_spp_lsm, &
         grid%pattern_spp_lsm, grid%stddev_cutoff_spp_lsm,grid%gridpt_stddev_spp_lsm, &
         grid%VERTSTRUCC,grid%VERTSTRUCS,grid%VERTAMPT)
    CALL w3(grid%rt_tendf_stoch); CALL w3(grid%ru_tendf_stoch); CALL w3(grid%rv_tendf_stoch)
    CALL w3(grid%rstoch); CALL w3(grid%rand_pert)
    CALL w3(grid%pattern_spp_conv); CALL w3(grid%pattern_spp_pbl); CALL w3(grid%pattern_spp_lsm)
    CALL w2(grid%spstreamforcc); CALL w2(grid%spstreamforcs); CALL w2(grid%sptforcc); CALL w2(grid%sptforcs)
    CALL w2(grid%spptforcc); CALL w2(grid%spptforcs)
    CALL wseeds()
    ! module_first_rk_step_part2.F:833-868 on deterministic tendencies
    DO j = jms, jme
      DO k = kms, kme
        DO i = ims, ime
          ru(i,k,j) = REAL(MOD(i * 7 + k * 3 + j * 11 + step, 61) - 30) * 2.0**(-12)
          rv(i,k,j) = REAL(MOD(i * 5 + k * 13 + j * 3 + step, 59) - 29) * 2.0**(-12)
          tt(i,k,j) = REAL(MOD(i * 3 + k * 7 + j * 5 + step, 53) - 26) * 2.0**(-14)
          qv(i,k,j) = REAL(MOD(i * 11 + k * 5 + j * 7 + step, 47) - 23) * 2.0**(-20)
        END DO
      END DO
    END DO
    CALL update_stoch_ten(ru, rv, tt, grid%ru_tendf_stoch, grid%rv_tendf_stoch, grid%rt_tendf_stoch, &
         mu, mub, c1h, c2h, ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, nsl, nsl)
    CALL perturb_physics_tend(grid%gridpt_stddev_sppt, grid%stddev_cutoff_sppt, grid%rstoch, ru, rv, tt, qv, &
         ids,ide,jds,jde,kds,kde, ims,ime,jms,jme,kms,kme, ids,ide,jds,jde,kds,kde, nsl, nsl)
    WRITE(u_out) ru(ids:ide,kds:kde,jds:jde), rv(ids:ide,kds:kde,jds:jde), tt(ids:ide,kds:kde,jds:jde), &
                 qv(ids:ide,kds:kde,jds:jde)
  END DO
  CLOSE(u_out)

CONTAINS
  SUBROUTINE a2(p)
    REAL, POINTER :: p(:,:)
    ALLOCATE(p(ims:ime,jms:jme)); p = 0.
  END SUBROUTINE
  SUBROUTINE a3(p)
    REAL, POINTER :: p(:,:,:)
    ALLOCATE(p(ims:ime,1:nsl,jms:jme)); p = 0.
  END SUBROUTINE
  SUBROUTINE w2(p)
    REAL, POINTER :: p(:,:)
    WRITE(u_out) p(ids:ide,jds:jde)
  END SUBROUTINE
  SUBROUTINE w3(p)
    REAL, POINTER :: p(:,:,:)
    WRITE(u_out) p(ids:ide,1:nsl,jds:jde)
  END SUBROUTINE
  SUBROUTINE wseeds()
    WRITE(u_out) grid%iseedarr_skebs, grid%iseedarr_sppt, grid%iseedarr_rand_pert, grid%iseedarr_spp_conv, &
                 grid%iseedarr_spp_pbl, grid%iseedarr_spp_lsm
  END SUBROUTINE
end program stoch_oracle
