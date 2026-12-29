! SPDX-License-Identifier: GPL-3.0-or-later
! Rings of WRF 4.8.0's own alarms (external/esmf_time_f90/libesmf_time.a) for tests/unit/test_wrf_alarm.cpp.
! Build and run (E = WRF's external/esmf_time_f90, compiled):
!   gfortran -ffree-line-length-none -I$E gen_alarms.F90 $E/libesmf_time.a -o gen_alarms
!   ./gen_alarms | sed 1d > alarms.txt
! One case: a clock of nstep steps of S + Sn/Sd seconds; a history alarm as set_timekeeping_alarms.inc creates it
! (domain_alarm_create, then WRFU_AlarmRingerOn); after every step output_wrf's seconds to the next ring; the ringer
! turned off (med_before_solve_io). Then a run resumed after step nrst from those attributes (input_wrf.F:287-337).
! The saved ringer precedes RingerOff. This fixture checks clock arithmetic only. Driver ordering is in nest_guard_test.
!   C <S> <Sn> <Sd> <nstep> <nrst> <interval> <begin> <end>     seconds; 0: no interval; -1: no end
!   A <seconds to the next ring>[*] ...    after 0, 1, ..., nstep steps; *: ringing
!   B <seconds to the next ring>[*] ...    the resumed run: as restored, then after steps nrst + 1, ..., nstep
program gen_alarms
  use esmf_mod
  implicit none
  integer, parameter :: ndt = 7, nst = 17
  integer :: dts(3, ndt), st(3, nst), i, k, rst
  data dts / 60,0,1,  20,0,1,  50,0,1,  20,2,3,  2,2,9,  54,6,11,  7,1,2 /
  data st / 120,0,-1,  120,60,420,  150,95,420,  0,125,-1,  45,25,180,  0,65,-1,  60,0,-1,  50,0,-1,  30,0,-1, &
            7,0,-1,  120,0,480,  120,0,0,  100,200,100,  73,31,175,  0,0,-1,  600,0,240,  60,0,300 /
  call ESMF_Initialize(defaultCalKind=ESMF_CAL_GREGORIAN)
  do i = 1, ndt
    ! a restart at a whole second, after about a third and two thirds of the steps
    do k = 1, nst
      do rst = 1, 2
        call one(dts(1,i), dts(2,i), dts(3,i), merge(225, 36, dts(3,i) == 9), &
                 rst*merge(90, merge(11, 12, dts(3,i) == 11), dts(3,i) == 9), st(1,k), st(2,k), st(3,k))
      end do
    end do
  end do
contains
  subroutine make(clk, al, t0, dt, iv, bg, en, nam)
    type(ESMF_Clock) :: clk
    type(ESMF_Alarm) :: al
    type(ESMF_Time) :: t0, far
    type(ESMF_TimeInterval) :: dt, i_iv, i_bg, i_en, forever, zero
    integer :: iv, bg, en, rc
    character(len=*) :: nam
    call ESMF_TimeIntervalSet(zero, rc=rc)
    call ESMF_TimeIntervalSet(forever, S=1700000000, rc=rc)
    call ESMF_TimeIntervalSet(i_en, D=1, rc=rc)
    far = t0 + i_en
    clk = ESMF_ClockCreate(TimeStep=dt, StartTime=t0, StopTime=far, rc=rc)
    i_iv = forever
    if (iv > 0) call ESMF_TimeIntervalSet(i_iv, S=iv, rc=rc)
    i_bg = zero
    if (bg > 0) call ESMF_TimeIntervalSet(i_bg, S=bg, rc=rc)
    if (en >= 0) then
      call ESMF_TimeIntervalSet(i_en, S=en, rc=rc)
    else
      i_en = i_en + forever                       ! run_length + padding_interval
    end if
    al = ESMF_AlarmCreate(clock=clk, RingTime=t0 + i_bg, RingInterval=i_iv, StopTime=t0 + i_en, rc=rc)
    call ESMF_AlarmRingerOff(al, rc=rc)
    if (i_iv /= forever .and. i_bg == zero) call ESMF_AlarmRingerOn(al, rc=rc)
  end subroutine
  subroutine show(tag, clk, al, iring, secs)
    character(len=1) :: tag
    integer :: iring, secs, s2, rc
    type(ESMF_Clock) :: clk
    type(ESMF_Alarm) :: al
    type(ESMF_Time) :: cur, prev
    type(ESMF_TimeInterval) :: iv, d
    iring = merge(1, 0, ESMF_AlarmIsRinging(al, rc=rc))
    call ESMF_ClockGet(clk, CurrTime=cur, rc=rc)
    call ESMF_AlarmGet(al, PrevRingTime=prev, RingInterval=iv, rc=rc)
    d = cur - prev
    call ESMF_TimeIntervalGet(iv, S=secs)
    call ESMF_TimeIntervalGet(d, S=s2)
    if (secs < 1700000000 .and. secs > -1700000000) secs = secs - s2
    if (tag /= ' ') write(*, '(/,a)', advance='no') tag
    write(*, '(1x,i0,a)', advance='no') secs, trim(merge('*', ' ', iring == 1))
  end subroutine
  subroutine one(s, sn, sd, nstep, nrst, iv, bg, en)
    integer :: s, sn, sd, nstep, nrst, iv, bg, en, n, rc, iring, secs, kring, ksecs
    type(ESMF_Clock) :: c1, c2
    type(ESMF_Alarm) :: a1, a2
    type(ESMF_Time) :: t0, t1
    type(ESMF_TimeInterval) :: dt, d
    if (mod((s*sd + sn)*nrst, sd) /= 0) return
    write(*, '(/,a,8(1x,i0))', advance='no') 'C', s, sn, sd, nstep, nrst, iv, bg, en
    call ESMF_TimeSet(t0, YY=2024, MM=12, DD=31, H=23, M=57, S=0, rc=rc)
    call ESMF_TimeIntervalSet(dt, S=s, Sn=sn, Sd=sd, rc=rc)
    call make(c1, a1, t0, dt, iv, bg, en, 'a')
    call show('A', c1, a1, iring, secs)
    call ESMF_AlarmRingerOff(a1, rc=rc)
    do n = 1, nstep
      call ESMF_ClockAdvance(c1, rc=rc)
      call show(' ', c1, a1, iring, secs)
      if (n == nrst) then
        kring = iring; ksecs = secs
        call ESMF_ClockGet(c1, CurrTime=t1, rc=rc)
      end if
      call ESMF_AlarmRingerOff(a1, rc=rc)
    end do
    call make(c2, a2, t1, dt, iv, bg, en, 'b')
    if (ksecs >= 0) then
      call ESMF_TimeIntervalSet(d, S=ksecs)
      call ESMF_AlarmSet(a2, RingInterval=d, RingTime=t1 + d)
    end if
    if (kring == 1) then
      call ESMF_AlarmRingerOn(a2, rc=rc)
    else
      call ESMF_AlarmRingerOff(a2, rc=rc)
    end if
    call show('B', c2, a2, iring, secs)
    call ESMF_AlarmRingerOff(a2, rc=rc)
    do n = nrst + 1, nstep
      call ESMF_ClockAdvance(c2, rc=rc)
      call show(' ', c2, a2, iring, secs)
      call ESMF_AlarmRingerOff(a2, rc=rc)
    end do
  end subroutine
end program
subroutine wrf_error_fatal(m)
  character(len=*) :: m
  write(0, *) trim(m); stop 1
end subroutine
subroutine wrf_message(m)
  character(len=*) :: m
  write(0, *) trim(m)
end subroutine
subroutine wrf_debug(l, m)
  integer :: l
  character(len=*) :: m
end subroutine
