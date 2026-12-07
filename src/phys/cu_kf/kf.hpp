// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "core/backend.hpp"
#include "core/column_work.hpp"
#include "core/field.hpp"
#include "phys/phys_constants.hpp"
#include "phys/cu_kf/kf_tables.hpp"
#include <cmath>
#include <cassert>
#include <cstdint>

namespace cppwrf::phys::cu_kf {

inline constexpr int kMaxLevels = 128;

// kf_eta_cps's column arrays (KFKernel::compute). CUDA FP64 and FP32 identity builds keep them in the column work
// buffer (core/column_work.hpp) instead of the thread's stack, which the GPU reserves for every thread it can hold
// (29 KB per thread at 48 levels in FP64); the stored values and the arithmetic are the same. The fast CUDA FP32
// build keeps the local arrays: kf.cpp contracts multiply-adds there, and the contraction follows the code around it
// (in the buffer its P2 / P4 values differed); the HIP FP32 builds keep them too (CPPWRF_SPLIT_PATHS,
// core/precision.hpp). CPU builds: local arrays either way (column_work.hpp).
#if defined(CPPWRF_SPLIT_PATHS)
#define CPPWRF_KF_ARRAY CPPWRF_COLUMN_ARRAY
#define CPPWRF_KF_SLOTS(work, i, j) CPPWRF_COLUMN_SLOTS(work, i, j)
#else
#define CPPWRF_KF_ARRAY(T, name, n) T name[n];
#define CPPWRF_KF_SLOTS(work, i, j)
#endif
// the input column
#define CPPWRF_KF_COLUMN_IN(X) \
    X(T, u0, MaxLevels) X(T, v0, MaxLevels) X(T, t0, MaxLevels) X(T, qv0, MaxLevels) \
    X(T, p0, MaxLevels) X(T, dzq, MaxLevels)
// KF_eta_PARA's column arrays
#define CPPWRF_KF_COLUMN(X) \
    X(T, q0, MaxLevels) X(T, z0, MaxLevels) X(T, tv0, MaxLevels) X(T, tu, MaxLevels) \
    X(T, tvu, MaxLevels) X(T, qu, MaxLevels) X(T, tz, MaxLevels) X(T, tvd, MaxLevels) \
    X(T, qd, MaxLevels) X(T, qes, MaxLevels) X(T, tg, MaxLevels) X(T, tvg, MaxLevels) \
    X(T, qg, MaxLevels) X(T, wu, MaxLevels) X(T, wd, MaxLevels) X(T, ems, MaxLevels) \
    X(T, emsd, MaxLevels) X(T, umf, MaxLevels) X(T, uer, MaxLevels) X(T, udr, MaxLevels) \
    X(T, dmf, MaxLevels) X(T, der, MaxLevels) X(T, ddr, MaxLevels) X(T, umf2, MaxLevels) \
    X(T, uer2, MaxLevels) X(T, udr2, MaxLevels) X(T, dmf2, MaxLevels) X(T, der2, MaxLevels) \
    X(T, ddr2, MaxLevels) X(T, dza, MaxLevels) X(T, thta0, MaxLevels) X(T, thetee, MaxLevels) \
    X(T, thtau, MaxLevels) X(T, theteu, MaxLevels) X(T, thtad, MaxLevels) X(T, theted, MaxLevels) \
    X(T, qliq, MaxLevels) X(T, qice, MaxLevels) X(T, qlqout, MaxLevels) X(T, qicout, MaxLevels) \
    X(T, pptliq, MaxLevels) X(T, pptice, MaxLevels) X(T, detlq, MaxLevels) X(T, detic, MaxLevels) \
    X(T, detlq2, MaxLevels) X(T, detic2, MaxLevels) X(T, ratio2, MaxLevels) X(T, domgdp, MaxLevels) \
    X(T, tvqu, MaxLevels) X(T, dp, MaxLevels) X(T, rh, MaxLevels) X(T, eqfrc, MaxLevels) \
    X(T, wspd, MaxLevels) X(T, qdt, MaxLevels) X(T, fxm, MaxLevels) X(T, thtag, MaxLevels) \
    X(T, thpa, MaxLevels) X(T, thfxout, MaxLevels) X(T, thfxin, MaxLevels) X(T, qpa, MaxLevels) \
    X(T, qfxout, MaxLevels) X(T, qfxin, MaxLevels) X(T, ql0, MaxLevels) X(T, qlg, MaxLevels) \
    X(T, qi0, MaxLevels) X(T, qig, MaxLevels) X(T, qr0, MaxLevels) X(T, qrg, MaxLevels) \
    X(T, qs0, MaxLevels) X(T, qsg, MaxLevels) X(T, rainfb, MaxLevels) X(T, snowfb, MaxLevels) \
    X(T, cldhgt, MaxLevels) X(T, qsd, MaxLevels) X(T, dilfrc, MaxLevels) X(T, ddilfrc, MaxLevels) \
    X(T, tgu, MaxLevels) X(T, qgu, MaxLevels) X(T, thteeg, MaxLevels) X(T, omg, MaxLevels + 1) \
    X(int, kcheck, MaxLevels)

// the bytes of one column's arrays
template <typename T, int MaxLevels>
inline constexpr std::size_t kColumnBytes =
    0 CPPWRF_KF_COLUMN_IN(CPPWRF_COLUMN_BYTES) CPPWRF_KF_COLUMN(CPPWRF_COLUMN_BYTES);

// KF's sweep forms (KFKernel::compute<MaxLevels, Opt>): the same operations on the same operands in the same order
// as the plain form (Opt = 0), with fewer loads and stores of the column arrays and the loads of several levels
// issued before their first use. Bits of Opt (each form needs the ones below it):
//   kKfSweepClosure (1): the closure iteration's omega, flux and update loops as one sweep per pass and sub-step,
//     the fluxes in registers (assigned at their own interface, one addition at the next, as the plain loops do),
//     the scalings of the closure's mass fluxes applied in the next omega sweep (udr, uer, der, ddr) or once after
//     the iteration with the last applied factor (umf, detlq, detic; dmf is not read after its scaling), the
//     negative-moisture scan only when a qg < 0 was stored, the hydrometeor advection as the same sweep;
//   kKfSweepMemo (2): thetee(k) computed once per column (envirtht of the column's unchanged p0, t0, q0), p00 / p0(k)
//     computed once per column, the adjusted-ABE loop with its environment terms loaded and computed ahead of the
//     theteu recurrence (theteu, tvqu, tgu, qgu, thteeg, tvg kept in registers: no reader outside the loop);
//   kKfSweepPrologue (4): the W0AVG update, the zeroing of the outputs and the column setup as chunked sweeps
//     (u, v read where they are used; qv0, dzq and the zero hydrometeor columns ql0 .. qs0 not stored).
// Builds: the CPU builds and the CUDA FP64 and FP32 identity builds (every operation rounded on its own:
// CPPWRF_LOCAL_ROUNDING), default all forms (CPPWRF_KF_SWEEP=0 / 1 / 3 / 7 selects one, kf.cpp); the fast CUDA FP32
// build and the HIP builds keep the plain form.
inline constexpr int kKfSweepClosure = 1;
inline constexpr int kKfSweepMemo = 2;
inline constexpr int kKfSweepPrologue = 4;
inline constexpr int kKfSweepAll = 7;
#if defined(CPPWRF_LOCAL_ROUNDING) && !defined(CPPWRF_USE_HIP) && !defined(__HIP__)
#define CPPWRF_KF_SWEEP_FORMS 1
#endif
// the selected form (CPPWRF_KF_SWEEP, read once; set_kf_sweep: tests); 0 where the sweep forms are not built
int kf_sweep();
void set_kf_sweep(int opt);
// levels per chunk of the sweeps (their values in registers): FP32 4, FP64 2
template <typename T>
inline constexpr int kKfChunk = sizeof(T) == 4 ? 4 : 2;
#if defined(__CUDACC__) || defined(__HIPCC__)
#define CPPWRF_KF_UNROLL _Pragma("unroll")
#else
#define CPPWRF_KF_UNROLL _Pragma("GCC unroll 8")
#endif

template <typename T>
CPPWRF_HD inline void envirtht(const KFTables<T>& tables, T p1, T t1, T q1, T& tht1,
                               T aliq, T bliq, T cliq, T dliq) {
    using std::exp;
    using std::pow;

    const T t00 = static_cast<T>(273.16);
    const T p00 = static_cast<T>(1.0e5);
    const T c1 = static_cast<T>(3374.6525);
    const T c2 = static_cast<T>(2.5403);

    T ee = q1 * p1 / (static_cast<T>(0.622) + q1);
    const T astrt = static_cast<T>(1.0e-3);
    const T ainc = static_cast<T>(0.075);
    T a1 = ee / aliq;
    T tp = (a1 - astrt) / ainc;
    int indlu = static_cast<int>(tp) + 1; // 1-based Fortran
    if (indlu < 1) indlu = 1;
    if (indlu > 199) indlu = 199;
    T value = static_cast<T>(indlu - 1) * ainc + astrt;
    T aintrp = (a1 - value) / ainc;
    T tlog = aintrp * tables.alu[indlu] + (static_cast<T>(1.0) - aintrp) * tables.alu[indlu - 1];

    T tdpt = (cliq - dliq * tlog) / (bliq - tlog);
    T tsat = tdpt - (static_cast<T>(0.212) + static_cast<T>(1.571e-3) * (tdpt - t00) -
                     static_cast<T>(4.36e-4) * (t1 - t00)) * (t1 - tdpt);
    T tht = t1 * libm::pow(p00 / p1, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * q1));
    tht1 = tht * libm::exp((c1 / tsat - c2) * q1 * (static_cast<T>(1.0) + static_cast<T>(0.81) * q1));
}

template <typename T>
CPPWRF_HD inline void tpmix2(const KFTables<T>& tables, T p, T thes, T& tu, T& qu,
                             T& qliq, T& qice, T& qnewlq, T& qnewic, T xlv1, T xlv0) {
    T tp = (p - tables.plutop) * tables.rdpr;
    int ip = static_cast<int>(tp);
    if (ip < 0) ip = 0;
    if (ip > KFNP - 2) ip = KFNP - 2;
    T qq = tp - static_cast<T>(static_cast<int>(tp));

    T bth = (tables.the0k[ip + 1] - tables.the0k[ip]) * qq + tables.the0k[ip];
    T tth = (thes - bth) * tables.rdthk;
    int it = static_cast<int>(tth);
    if (it < 0) it = 0;
    if (it > KFNT - 2) it = KFNT - 2;
    T pp = tth - static_cast<T>(static_cast<int>(tth));

    T t00 = tables.ttab[ip][it];
    T t10 = tables.ttab[ip][it + 1];
    T t01 = tables.ttab[ip + 1][it];
    T t11 = tables.ttab[ip + 1][it + 1];

    T q00 = tables.qstab[ip][it];
    T q10 = tables.qstab[ip][it + 1];
    T q01 = tables.qstab[ip + 1][it];
    T q11 = tables.qstab[ip + 1][it + 1];

    T temp = (t00 + (t10 - t00) * pp + (t01 - t00) * qq + (t00 - t10 - t01 + t11) * pp * qq);
    T qs = (q00 + (q10 - q00) * pp + (q01 - q00) * qq + (q00 - q10 - q01 + q11) * pp * qq);

    T dq = qs - qu;
    T qnew;
    if (dq <= static_cast<T>(0.0)) {
        qnew = qu - qs;
        qu = qs;
    } else {
        qnew = static_cast<T>(0.0);
        T qtot = qliq + qice;
        if (qtot >= dq) {
            qliq = qliq - dq * qliq / (qtot + static_cast<T>(1.0e-10));
            qice = qice - dq * qice / (qtot + static_cast<T>(1.0e-10));
            qu = qs;
        } else {
            T rll = xlv0 - xlv1 * temp;
            T cpp = static_cast<T>(1004.5) * (static_cast<T>(1.0) + static_cast<T>(0.89) * qu);
            if (qtot < static_cast<T>(1.0e-10)) {
                temp = temp + rll * (dq / (static_cast<T>(1.0) + dq)) / cpp;
            } else {
                temp = temp + rll * ((dq - qtot) / (static_cast<T>(1.0) + dq - qtot)) / cpp;
                qu = qu + qtot;
                qtot = static_cast<T>(0.0);
                qliq = static_cast<T>(0.0);
                qice = static_cast<T>(0.0);
            }
        }
    }
    tu = temp;
    qnewlq = qnew;
    qnewic = static_cast<T>(0.0);
}

template <typename T>
CPPWRF_HD inline void tpmix2dd(const KFTables<T>& tables, T p, T thes, T& ts, T& qs) {
    T tp = (p - tables.plutop) * tables.rdpr;
    int ip = static_cast<int>(tp);
    if (ip < 0) ip = 0;
    if (ip > KFNP - 2) ip = KFNP - 2;
    T qq = tp - static_cast<T>(static_cast<int>(tp));

    T bth = (tables.the0k[ip + 1] - tables.the0k[ip]) * qq + tables.the0k[ip];
    T tth = (thes - bth) * tables.rdthk;
    int it = static_cast<int>(tth);
    if (it < 0) it = 0;
    if (it > KFNT - 2) it = KFNT - 2;
    T pp = tth - static_cast<T>(static_cast<int>(tth));

    T t00 = tables.ttab[ip][it];
    T t10 = tables.ttab[ip][it + 1];
    T t01 = tables.ttab[ip + 1][it];
    T t11 = tables.ttab[ip + 1][it + 1];

    T q00 = tables.qstab[ip][it];
    T q10 = tables.qstab[ip][it + 1];
    T q01 = tables.qstab[ip + 1][it];
    T q11 = tables.qstab[ip + 1][it + 1];

    ts = (t00 + (t10 - t00) * pp + (t01 - t00) * qq + (t00 - t10 - t01 + t11) * pp * qq);
    qs = (q00 + (q10 - q00) * pp + (q01 - q00) * qq + (q00 - q10 - q01 + q11) * pp * qq);
}

// tpmix2dd in two parts (the sweep forms): its pressure terms, then the rest; the same statements
template <typename T>
CPPWRF_HD inline void tpmix2dd_p(const KFTables<T>& tables, T p, int& ip, T& qq, T& bth) {
    T tp = (p - tables.plutop) * tables.rdpr;
    ip = static_cast<int>(tp);
    if (ip < 0) ip = 0;
    if (ip > KFNP - 2) ip = KFNP - 2;
    qq = tp - static_cast<T>(static_cast<int>(tp));
    bth = (tables.the0k[ip + 1] - tables.the0k[ip]) * qq + tables.the0k[ip];
}

template <typename T>
CPPWRF_HD inline void tpmix2dd_t(const KFTables<T>& tables, int ip, T qq, T bth, T thes, T& ts, T& qs) {
    T tth = (thes - bth) * tables.rdthk;
    int it = static_cast<int>(tth);
    if (it < 0) it = 0;
    if (it > KFNT - 2) it = KFNT - 2;
    T pp = tth - static_cast<T>(static_cast<int>(tth));

    T t00 = tables.ttab[ip][it];
    T t10 = tables.ttab[ip][it + 1];
    T t01 = tables.ttab[ip + 1][it];
    T t11 = tables.ttab[ip + 1][it + 1];

    T q00 = tables.qstab[ip][it];
    T q10 = tables.qstab[ip][it + 1];
    T q01 = tables.qstab[ip + 1][it];
    T q11 = tables.qstab[ip + 1][it + 1];

    ts = (t00 + (t10 - t00) * pp + (t01 - t00) * qq + (t00 - t10 - t01 + t11) * pp * qq);
    qs = (q00 + (q10 - q00) * pp + (q01 - q00) * qq + (q00 - q10 - q01 + q11) * pp * qq);
}

template <typename T>
CPPWRF_HD inline void dtfrznew(T& tu, T p, T& thteu, T& qu, T qfrz, T& qice,
                               T aliq, T bliq, T cliq, T dliq) {
    using std::exp;
    using std::pow;

    T rlc = static_cast<T>(2.5e6) - static_cast<T>(2369.276) * (tu - static_cast<T>(273.16));
    T rls = static_cast<T>(2833922.0) - static_cast<T>(259.532) * (tu - static_cast<T>(273.16));
    T rlf = rls - rlc;
    T cpp = static_cast<T>(1004.5) * (static_cast<T>(1.0) + static_cast<T>(0.89) * qu);

    T a = (cliq - bliq * dliq) / ((tu - dliq) * (tu - dliq));
    T dtfrz = rlf * qfrz / (cpp + rls * qu * a);
    tu = tu + dtfrz;

    T es = aliq * libm::exp((bliq * tu - cliq) / (tu - dliq));
    T qs = es * static_cast<T>(0.622) / (p - es);

    T dqevap = qs - qu;
    qice = qice - dqevap;
    qu = qu + dqevap;
    T pii = libm::pow(static_cast<T>(1.0e5) / p, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qu));
    thteu = tu * pii * libm::exp((static_cast<T>(3374.6525) / tu - static_cast<T>(2.5403)) * qu * (static_cast<T>(1.0) + static_cast<T>(0.81) * qu));
}

template <typename T>
CPPWRF_HD inline void condload(T& qliq, T& qice, T& wtw, T dz, T boterm, T enterm,
                               T rate, T& qnewlq, T& qnewic, T& qlqout, T& qicout, T g) {
    using std::sqrt;
    using std::exp;
    using std::abs;

    T qtot = qliq + qice;
    T qnew = qnewlq + qnewic;
    T qest = static_cast<T>(0.5) * (qtot + qnew);
    T g1 = wtw + boterm - enterm - static_cast<T>(2.0) * g * dz * qest / static_cast<T>(1.5);
    if (g1 < static_cast<T>(0.0)) g1 = static_cast<T>(0.0);
    T wavg = static_cast<T>(0.5) * (sqrt(wtw) + sqrt(g1));
    T conv = rate * dz / wavg;

    T ratio3 = qnewlq / (qnew + static_cast<T>(1.0e-8));
    qtot = qtot + static_cast<T>(0.6) * qnew;
    T oldq = qtot;
    T ratio4 = (static_cast<T>(0.6) * qnewlq + qliq) / (qtot + static_cast<T>(1.0e-8));
    qtot = qtot * libm::exp(-conv);

    T dq = oldq - qtot;
    qlqout = ratio4 * dq;
    qicout = (static_cast<T>(1.0) - ratio4) * dq;

    T pptdrg = static_cast<T>(0.5) * (oldq + qtot - static_cast<T>(0.2) * qnew);
    wtw = wtw + boterm - enterm - static_cast<T>(2.0) * g * dz * pptdrg / static_cast<T>(1.5);
    if (abs(wtw) < static_cast<T>(1.0e-4)) wtw = static_cast<T>(1.0e-4);

    qliq = ratio4 * qtot + ratio3 * static_cast<T>(0.4) * qnew;
    qice = (static_cast<T>(1.0) - ratio4) * qtot + (static_cast<T>(1.0) - ratio3) * static_cast<T>(0.4) * qnew;
    qnewlq = static_cast<T>(0.0);
    qnewic = static_cast<T>(0.0);
}

template <typename T>
CPPWRF_HD inline void prof5(T eq, T& ee, T& ud) {
    using std::exp;
    using std::abs;

    const T sqrt2p = static_cast<T>(2.506628);
    const T a1 = static_cast<T>(0.4361836);
    const T a2 = static_cast<T>(-0.1201676);
    const T a3 = static_cast<T>(0.9372980);
    const T p = static_cast<T>(0.33267);
    const T sigma = static_cast<T>(0.166666667);
    const T fe = static_cast<T>(0.202765151);

    T y = static_cast<T>(6.0) * eq - static_cast<T>(3.0);
    T ey = libm::exp(y * y / static_cast<T>(-2.0));
    T e45 = libm::exp(static_cast<T>(-4.5));
    T t2 = static_cast<T>(1.0) / (static_cast<T>(1.0) + p * abs(y));
    T t1 = static_cast<T>(0.500498);
    T c1 = a1 * t1 + a2 * t1 * t1 + a3 * t1 * t1 * t1;
    T c2 = a1 * t2 + a2 * t2 * t2 + a3 * t2 * t2 * t2;

    if (y >= static_cast<T>(0.0)) {
        ee = sigma * (static_cast<T>(0.5) * (sqrt2p - e45 * c1 - ey * c2) + sigma * (e45 - ey)) -
             e45 * eq * eq / static_cast<T>(2.0);
        ud = sigma * (static_cast<T>(0.5) * (ey * c2 - e45 * c1) + sigma * (e45 - ey)) -
             e45 * (static_cast<T>(0.5) + eq * eq / static_cast<T>(2.0) - eq);
    } else {
        ee = sigma * (static_cast<T>(0.5) * (ey * c2 - e45 * c1) + sigma * (e45 - ey)) -
             e45 * eq * eq / static_cast<T>(2.0);
        ud = sigma * (static_cast<T>(0.5) * (sqrt2p - e45 * c1 - ey * c2) + sigma * (e45 - ey)) -
             e45 * (static_cast<T>(0.5) + eq * eq / static_cast<T>(2.0) - eq);
    }
    ee = ee / fe;
    ud = ud / fe;
}

template <typename T>
struct KFKernel {
    // WRF shall (WRFCuP): the shallow-convection flag of the last call per column (may be unset)
    View2<T> shall{};
    // Grid sizes
    int nx;
    int ny;
    int nz;

    // Scalars
    T dt;
    T dx;
    T cudt;
    int stepcu;
    bool adapt_step_flag;  // adaptive time step: W0AVG averages over 2*MAX(CUDT*60,DT) seconds
    int ktau;
    int trigger;
    bool warm_rain;
    bool flag_qi;
    bool flag_qs;
    bool flag_qr;

    // Physical constants
    T xlv0;
    T xlv1;
    T xls0;
    T xls1;
    T cp;
    T r;
    T g;
    T ep1;
    T ep2;
    T svp1;
    T svp2;
    T svp3;
    T svpt0;

    // Lookup tables
    const KFTables<T>* tables;

    // 3D Inputs (nx, ny, nz)
    View3<const T> u;
    View3<const T> v;
    View3<const T> w; // (nx, ny, nz+1)
    View3<const T> th;
    View3<const T> t;
    View3<const T> qv;
    View3<const T> dz8w;
    View3<const T> pcps;
    View3<const T> rho;
    View3<const T> pi;

    // 3D Inout
    View3<T> w0avg;

    // 2D Inout
    View2<T> raincv;
    View2<T> pratec;
    View2<T> nca;

    // 2D Out
    View2<T> cutop;
    View2<T> cubot;

    // 3D Tendency Outputs
    View3<T> rthcuten;
    View3<T> rqvcuten;
    View3<T> rqccuten;
    View3<T> rqrcuten;
    View3<T> rqicuten;
    View3<T> rqscuten;

    // Diagnostics
    View3<T> cldfra_dp_kf;
    View3<T> cldfra_sh_kf;
    View3<T> qc_kf;
    View3<T> qi_kf;

#if defined(CPPWRF_SPLIT_PATHS)
    // the GPU's column arrays (column_for_work through KFRunner)
    ColumnWork work{};
#endif

    CPPWRF_HD void operator()(int i, int j) const { compute<kMaxLevels>(i, j); }

    template <int MaxLevels = kMaxLevels, int Opt = 0>
    CPPWRF_HD void compute(int i, int j) const {
        using std::sqrt;
        using std::exp;
        using std::log;
        using std::pow;
        using std::abs;
        constexpr bool kClosure = (Opt & kKfSweepClosure) != 0;
        constexpr bool kMemo = (Opt & kKfSweepMemo) != 0;
        constexpr bool kPrologue = (Opt & kKfSweepPrologue) != 0;
        static_assert(!kMemo || kClosure, "kKfSweepMemo keeps p00 / p0 in a slot of the closure form");
        static_assert(!kPrologue || kClosure, "kKfSweepPrologue's zero hydrometeor columns are read by the plain form");
        constexpr int CH = kKfChunk<T>;

        const int kx = nz;
        const int kl = nz;
        const T dxsq = dx * dx;

        // 1. Running mean vertical velocity W0AVG
        const T ntst = static_cast<T>(stepcu);
        const T tst = ntst * static_cast<T>(2.0);
        T w0avgfctr, w0fctr, w0den;
        if (adapt_step_flag) {  // module_cu_kfeta.F:222-225
            const T m = cudt * static_cast<T>(60) > dt ? cudt * static_cast<T>(60) : dt;
            w0avgfctr = static_cast<T>(2) * m - dt;
            w0fctr = dt;
            w0den = static_cast<T>(2) * m;
        } else {
            w0avgfctr = tst - static_cast<T>(1.0);
            w0fctr = static_cast<T>(1.0);
            w0den = tst;
        }

        if constexpr (kPrologue) {
            // chunks of 8 levels: the loads first, then the same statements, then the stores
            int k = 0;
            for (; k + 8 <= kx; k += 8) {
                T wv[9], wa[8];
                CPPWRF_KF_UNROLL
                for (int c = 0; c < 9; ++c) wv[c] = w(i, j, k + c);
                CPPWRF_KF_UNROLL
                for (int c = 0; c < 8; ++c) wa[c] = w0avg(i, j, k + c);
                CPPWRF_KF_UNROLL
                for (int c = 0; c < 8; ++c) {
                    T w0 = static_cast<T>(0.5) * (wv[c] + wv[c + 1]);
                    wa[c] = (wa[c] * w0avgfctr + w0 * w0fctr) / w0den;
                }
                CPPWRF_KF_UNROLL
                for (int c = 0; c < 8; ++c) w0avg(i, j, k + c) = wa[c];
            }
            for (; k < kx; ++k) {
                T w0 = static_cast<T>(0.5) * (w(i, j, k) + w(i, j, k + 1));
                w0avg(i, j, k) = (w0avg(i, j, k) * w0avgfctr + w0 * w0fctr) / w0den;
            }
        } else {
            for (int k = 0; k < kx; ++k) {
                T w0 = static_cast<T>(0.5) * (w(i, j, k) + w(i, j, k + 1));
                w0avg(i, j, k) = (w0avg(i, j, k) * w0avgfctr + w0 * w0fctr) / w0den;
            }
        }

        // 2. Check NCA relaxation condition
        if (nca(i, j) >= static_cast<T>(0.5) * dt) {
            // Convection active from prior steps, skip new initiation
            return;
        }

        // Initialize tendencies and outputs (kPrologue: in the column setup sweep below)
        auto zero_outputs = [&](int k) {
            rthcuten(i, j, k) = static_cast<T>(0.0);
            rqvcuten(i, j, k) = static_cast<T>(0.0);
            rqccuten(i, j, k) = static_cast<T>(0.0);
            rqrcuten(i, j, k) = static_cast<T>(0.0);
            if (flag_qi) rqicuten(i, j, k) = static_cast<T>(0.0);
            if (flag_qs) rqscuten(i, j, k) = static_cast<T>(0.0);
            cldfra_dp_kf(i, j, k) = static_cast<T>(0.0);
            cldfra_sh_kf(i, j, k) = static_cast<T>(0.0);
            qc_kf(i, j, k) = static_cast<T>(0.0);
            qi_kf(i, j, k) = static_cast<T>(0.0);
        };
        if constexpr (!kPrologue) {
            for (int k = 0; k < kx; ++k) zero_outputs(k);
        }
        raincv(i, j) = static_cast<T>(0.0);
        pratec(i, j) = static_cast<T>(0.0);
        cutop(i, j) = static_cast<T>(1.0);          // KTS = 1
        cubot(i, j) = static_cast<T>(kx + 1);       // KTE + 1

        // Local column scratch arrays
        CPPWRF_KF_SLOTS(work, i, j)
        CPPWRF_KF_COLUMN_IN(CPPWRF_KF_ARRAY)

        if constexpr (!kPrologue) {
            for (int k = 0; k < kx; ++k) {
                u0[k] = u(i, j, k);
                v0[k] = v(i, j, k);
                t0[k] = t(i, j, k);
                qv0[k] = qv(i, j, k);
                p0[k] = pcps(i, j, k);
                dzq[k] = dz8w(i, j, k);
            }
        }

        // --- Call KF_eta_PARA logic ---
        const T p00 = static_cast<T>(1.0e5);
        const T t00 = static_cast<T>(273.16);
        const T rlf = static_cast<T>(3.339e5);
        const T ttfrz = static_cast<T>(268.16);
        const T tbfrz = static_cast<T>(248.16);
        const T rate = static_cast<T>(0.03);

        const T gdry = -g / cp;
        const T rocp = r / cp;
        const T aliq = svp1 * static_cast<T>(1000.0);
        const T bliq = svp2;
        const T cliq = svp2 * svpt0;
        const T dliq = svp3;

        T fbfrc = static_cast<T>(0.0);
        int ishall = 0;
        // kf_eta_cps: shall(i,j) = ishall after KF_eta_PARA returns (any of its exits)
        struct ShallOut {
            const View2<T>& v;
            const int& ish;
            int i, j;
            CPPWRF_HD ~ShallOut() { if (v.p) v(i, j) = static_cast<T>(ish); }
        } shall_out{shall, ishall, i, j};
        const T dpmin = static_cast<T>(5.0e3);
        const T p0s = kPrologue ? pcps(i, j, 0) : p0[0];  // p0[0]
        const T p300 = p0s - static_cast<T>(30000.0);

        CPPWRF_KF_COLUMN(CPPWRF_KF_ARRAY)

        int l5 = 0;
        int llfc = 0;
        if constexpr (kPrologue) {
            // the zeroing, the copies and the setup loops below as one sweep in chunks of 4 levels (the loads of a
            // chunk first); qv0 and dzq stay in registers, z0 and dza by the same recurrence
            constexpr int CP = 4;
            T z0m = static_cast<T>(0.0), dzqm = static_cast<T>(0.0);
            for (int k0 = 0; k0 < kx; k0 += CP) {
                T tc[CP], qvc[CP], pc[CP], dzc[CP], rhoc[CP];
                CPPWRF_KF_UNROLL
                for (int c = 0; c < CP; ++c) {
                    const int k = k0 + c;
                    if (k < kx) {
                        tc[c] = t(i, j, k);
                        qvc[c] = qv(i, j, k);
                        pc[c] = pcps(i, j, k);
                        dzc[c] = dz8w(i, j, k);
                        rhoc[c] = rho(i, j, k);
                    }
                }
                CPPWRF_KF_UNROLL
                for (int c = 0; c < CP; ++c) {
                    const int k = k0 + c;
                    if (k < kx) {
                        zero_outputs(k);
                        t0[k] = tc[c];
                        p0[k] = pc[c];
                        T es = aliq * vm::exp((bliq * tc[c] - cliq) / (tc[c] - dliq), k, kx);  // vectorised in WRF (libmvec)
                        const T qes_k = static_cast<T>(0.622) * es / (pc[c] - es);
                        qes[k] = qes_k;
                        T q0_k = (qes_k < qvc[c]) ? qes_k : qvc[c];
                        if (q0_k < static_cast<T>(0.000001)) q0_k = static_cast<T>(0.000001);
                        q0[k] = q0_k;
                        rh[k] = q0_k / qes_k;
                        dilfrc[k] = static_cast<T>(1.0);
                        tv0[k] = tc[c] * (static_cast<T>(1.0) + static_cast<T>(0.608) * q0_k);
                        dp[k] = rhoc[c] * g * dzc[c];
                        cldhgt[k] = static_cast<T>(0.0);
                        if (pc[c] >= static_cast<T>(0.5) * p0s) l5 = k;
                        if (pc[c] >= p300) llfc = k;
                        T z0_k;
                        if (k == 0) {
                            z0_k = static_cast<T>(0.5) * dzc[c];
                        } else {
                            z0_k = z0m + static_cast<T>(0.5) * (dzc[c] + dzqm);
                            dza[k - 1] = z0_k - z0m;
                        }
                        z0[k] = z0_k;
                        z0m = z0_k;
                        dzqm = dzc[c];
                    }
                }
            }
            dza[kl - 1] = static_cast<T>(0.0);
        } else {
        for (int k = 0; k < kx; ++k) {
            T es = aliq * vm::exp((bliq * t0[k] - cliq) / (t0[k] - dliq), k, kx);  // vectorised in WRF (libmvec)
            qes[k] = static_cast<T>(0.622) * es / (p0[k] - es);
            q0[k] = (qes[k] < qv0[k]) ? qes[k] : qv0[k];
            if (q0[k] < static_cast<T>(0.000001)) q0[k] = static_cast<T>(0.000001);
            ql0[k] = static_cast<T>(0.0);
            qi0[k] = static_cast<T>(0.0);
            qr0[k] = static_cast<T>(0.0);
            qs0[k] = static_cast<T>(0.0);
            rh[k] = q0[k] / qes[k];
            dilfrc[k] = static_cast<T>(1.0);
            tv0[k] = t0[k] * (static_cast<T>(1.0) + static_cast<T>(0.608) * q0[k]);
            dp[k] = rho(i, j, k) * g * dzq[k];
            cldhgt[k] = static_cast<T>(0.0);
            if (p0[k] >= static_cast<T>(0.5) * p0[0]) l5 = k;
            if (p0[k] >= p300) llfc = k;
        }

        z0[0] = static_cast<T>(0.5) * dzq[0];
        for (int k = 1; k < kl; ++k) {
            z0[k] = z0[k - 1] + static_cast<T>(0.5) * (dzq[k] + dzq[k - 1]);
            dza[k - 1] = z0[k] - z0[k - 1];
        }
        dza[kl - 1] = static_cast<T>(0.0);
        }

        int ncheck = 1;
        kcheck[0] = 0;
        T pm15 = p0[0] - static_cast<T>(15.0e2);
        for (int k = 1; k <= llfc; ++k) {
            if (p0[k] < pm15) {
                kcheck[ncheck] = k;
                ncheck++;
                pm15 -= static_cast<T>(15.0e2);
            }
        }

        int nu = -1;
        int nuchm = -1;
        int lc = 0;
        int kpbl = 0;
        int klcl = 0;
        int ltop = 0;
        int let = 0;
        int lcl = 0;
        T zlcl = static_cast<T>(0.0);
        T tlcl = static_cast<T>(0.0);
        T tvlcl = static_cast<T>(0.0);
        T plcl = static_cast<T>(0.0);
        T wlcl = static_cast<T>(0.0);
        T wkl = static_cast<T>(0.0);
        T dpthmx = static_cast<T>(0.0);
        T vmflcl = static_cast<T>(0.0);
        T upold = static_cast<T>(0.0);
        T upnew = static_cast<T>(0.0);
        T trppt = static_cast<T>(0.0);
        T au0 = static_cast<T>(0.0);
        T tmix = static_cast<T>(0.0);
        T qmix = static_cast<T>(0.0);
        T zmix = static_cast<T>(0.0);
        T pmix = static_cast<T>(0.0);
        T abe = static_cast<T>(0.0);
        // kMemo: the levels whose thetee (envirtht of p0, t0, q0: unchanged after the setup) is stored
        std::uint64_t thetee_m0 = 0, thetee_m1 = 0;
        auto thetee_env = [&](int k) {
            if constexpr (kMemo) {
                const bool have = (k < 64) ? ((thetee_m0 >> k) & 1u) != 0 : ((thetee_m1 >> (k - 64)) & 1u) != 0;
                if (have) return;
                if (k < 64) thetee_m0 |= std::uint64_t(1) << k; else thetee_m1 |= std::uint64_t(1) << (k - 64);
            }
            envirtht(*tables, p0[k], t0[k], q0[k], thetee[k], aliq, bliq, cliq, dliq);
        };

        // USL search loop
        while (true) {
            nu++;
            if (nu >= ncheck) {
                if (ishall == 1) {
                    T chmax = static_cast<T>(0.0);
                    for (int nk = 0; nk < ncheck; ++nk) {
                        int nnn = kcheck[nk];
                        if (cldhgt[nnn] > chmax) {
                            nuchm = nk;
                            chmax = cldhgt[nnn];
                        }
                    }
                    nu = nuchm - 1;
                    fbfrc = static_cast<T>(1.0);
                    continue;
                } else {
                    ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                    return; // No convection occurs
                }
            }

            int kmix = kcheck[nu];
            lc = kmix;

            int nlayrs = 0;
            dpthmx = static_cast<T>(0.0);
            if constexpr (kPrologue) {
                // the depth loop and the mixing sums as one loop (both visit nk = lc .. kpbl in order), the levels
                // loaded 4 at a time
                T st = static_cast<T>(0.0), sq = static_cast<T>(0.0), sz = static_cast<T>(0.0),
                  sp = static_cast<T>(0.0);
                bool deep = false;
                for (int nk0 = lc; nk0 < kx && !deep; nk0 += 4) {
                    T dpc[4], tc[4], qc[4], zc[4], pc[4];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < 4; ++c) {
                        if (nk0 + c < kx) {
                            dpc[c] = dp[nk0 + c];
                            tc[c] = t0[nk0 + c];
                            qc[c] = q0[nk0 + c];
                            zc[c] = z0[nk0 + c];
                            pc[c] = p0[nk0 + c];
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < 4; ++c) {
                        if (nk0 + c < kx && !deep) {
                            dpthmx += dpc[c];
                            nlayrs++;
                            st += dpc[c] * tc[c];
                            sq += dpc[c] * qc[c];
                            sz += dpc[c] * zc[c];
                            sp += dpc[c] * pc[c];
                            if (dpthmx > dpmin) deep = true;
                        }
                    }
                }
                if (dpthmx < dpmin) {
                    ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                    return;
                }
                kpbl = lc + nlayrs - 1;
                tmix = st;
                qmix = sq;
                zmix = sz;
                pmix = sp;
            } else {
            for (int nk = lc; nk < kx; ++nk) {
                dpthmx += dp[nk];
                nlayrs++;
                if (dpthmx > dpmin) break;
            }
            if (dpthmx < dpmin) {
                ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                return;
            }
            kpbl = lc + nlayrs - 1;

            tmix = static_cast<T>(0.0);
            qmix = static_cast<T>(0.0);
            zmix = static_cast<T>(0.0);
            pmix = static_cast<T>(0.0);
            for (int nk = lc; nk <= kpbl; ++nk) {
                tmix += dp[nk] * t0[nk];
                qmix += dp[nk] * q0[nk];
                zmix += dp[nk] * z0[nk];
                pmix += dp[nk] * p0[nk];
            }
            }
            tmix /= dpthmx;
            qmix /= dpthmx;
            zmix /= dpthmx;
            pmix /= dpthmx;
            T emix = qmix * pmix / (static_cast<T>(0.622) + qmix);

            const T astrt = static_cast<T>(1.0e-3);
            const T ainc_lut = static_cast<T>(0.075);
            T a1 = emix / aliq;
            T tp = (a1 - astrt) / ainc_lut;
            int indlu = static_cast<int>(tp) + 1;
            if (indlu < 1) indlu = 1;
            if (indlu > 199) indlu = 199;
            T value = static_cast<T>(indlu - 1) * ainc_lut + astrt;
            T aintrp = (a1 - value) / ainc_lut;
            T tlog = aintrp * tables->alu[indlu] + (static_cast<T>(1.0) - aintrp) * tables->alu[indlu - 1];
            T tdpt = (cliq - dliq * tlog) / (bliq - tlog);
            tlcl = tdpt - (static_cast<T>(0.212) + static_cast<T>(1.571e-3) * (tdpt - t00) -
                           static_cast<T>(4.36e-4) * (tmix - t00)) * (tmix - tdpt);
            if (tlcl > tmix) tlcl = tmix;
            tvlcl = tlcl * (static_cast<T>(1.0) + static_cast<T>(0.608) * qmix);
            zlcl = zmix + (tlcl - tmix) / gdry;

            klcl = lc;
            if constexpr (kPrologue) {  // z0 loaded 4 levels at a time, compared in order
                bool found = false;
                for (int nk0 = lc; nk0 < kl && !found; nk0 += 4) {
                    T zc[4];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < 4; ++c) {
                        if (nk0 + c < kl) zc[c] = z0[nk0 + c];
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < 4; ++c) {
                        if (nk0 + c < kl && !found) {
                            klcl = nk0 + c;
                            if (zlcl <= zc[c]) found = true;
                        }
                    }
                }
            } else {
                for (int nk = lc; nk < kl; ++nk) {
                    klcl = nk;
                    if (zlcl <= z0[nk]) break;
                }
            }
            // klcl = 0 (an LCL at or below the lowest level: a one-layer source at k = 1 that is saturated): WRF's
            // K = KLCL-1 = 0 is outside its 1:KX arrays and W0AVG; the lowest two levels are used instead
            if (klcl < 1) klcl = 1;
            if (zlcl > z0[kl - 1]) {
                ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                return;
            }

            int k_lcl = klcl - 1;
            T dlp = (zlcl - z0[k_lcl]) / (z0[klcl] - z0[k_lcl]);
            T tenv = t0[k_lcl] + (t0[klcl] - t0[k_lcl]) * dlp;
            T qenv = q0[k_lcl] + (q0[klcl] - q0[k_lcl]) * dlp;
            T tven = tenv * (static_cast<T>(1.0) + static_cast<T>(0.608) * qenv);

            T wklcl = (zlcl < static_cast<T>(2.0e3)) ? static_cast<T>(0.02) * zlcl / static_cast<T>(2.0e3)
                                                     : static_cast<T>(0.02);
            const T w0_klclm1 = w0avg(i, j, k_lcl);
            const T w0_klcl = w0avg(i, j, klcl);
            wkl = (w0_klclm1 + (w0_klcl - w0_klclm1) * dlp) * dx / static_cast<T>(25.0e3) - wklcl;
            T dtlcl = (wkl < static_cast<T>(0.0001)) ? static_cast<T>(0.0) : static_cast<T>(4.64) * libm::pow(wkl, static_cast<T>(0.33));
            T dtrh = static_cast<T>(0.0);
            if (trigger == 3) {
                T qslcl = qes[k_lcl] + (qes[klcl] - qes[k_lcl]) * dlp;
                T rhlcl = qenv / qslcl;
                T dqssdt = qmix * (cliq - bliq * dliq) / ((tlcl - dliq) * (tlcl - dliq));
                if (rhlcl >= static_cast<T>(0.75) && rhlcl <= static_cast<T>(0.95)) {
                    dtrh = static_cast<T>(0.25) * (rhlcl - static_cast<T>(0.75)) * qmix / dqssdt;
                } else if (rhlcl > static_cast<T>(0.95)) {
                    dtrh = (static_cast<T>(1.0) / rhlcl - static_cast<T>(1.0)) * qmix / dqssdt;
                }
            }

            // Check trigger condition
            if (tlcl + dtlcl + dtrh < tenv) {
                continue; // Not buoyant
            }

            // Parcel buoyant
            envirtht(*tables, pmix, tmix, qmix, theteu[k_lcl], aliq, bliq, cliq, dliq);
            T dttot = dtlcl + dtrh;
            if (dttot > static_cast<T>(1.0e-4)) {
                T gdt = static_cast<T>(2.0) * g * dttot * static_cast<T>(500.0) / tven;
                wlcl = static_cast<T>(1.0) + static_cast<T>(0.5) * sqrt(gdt);
                if (wlcl > static_cast<T>(3.0)) wlcl = static_cast<T>(3.0);
            } else {
                wlcl = static_cast<T>(1.0);
            }
            plcl = p0[k_lcl] + (p0[klcl] - p0[k_lcl]) * dlp;
            T wtw = wlcl * wlcl;
            tvlcl = tlcl * (static_cast<T>(1.0) + static_cast<T>(0.608) * qmix);
            T rholcl = plcl / (r * tvlcl);

            lcl = klcl;
            let = lcl;
            T rad = (wkl < static_cast<T>(0.0)) ? static_cast<T>(1000.0) :
                    (wkl > static_cast<T>(0.1)) ? static_cast<T>(2000.0) :
                    (static_cast<T>(1000.0) + static_cast<T>(1000.0) * wkl / static_cast<T>(0.1));

            wu[k_lcl] = wlcl;
            au0 = static_cast<T>(0.01) * dxsq;
            umf[k_lcl] = rholcl * au0;
            vmflcl = umf[k_lcl];
            upold = vmflcl;
            upnew = upold;

            ratio2[k_lcl] = static_cast<T>(0.0);
            uer[k_lcl] = static_cast<T>(0.0);
            abe = static_cast<T>(0.0);
            trppt = static_cast<T>(0.0);
            tu[k_lcl] = tlcl;
            tvu[k_lcl] = tvlcl;
            qu[k_lcl] = qmix;
            eqfrc[k_lcl] = static_cast<T>(1.0);
            qliq[k_lcl] = static_cast<T>(0.0);
            qice[k_lcl] = static_cast<T>(0.0);
            qlqout[k_lcl] = static_cast<T>(0.0);
            qicout[k_lcl] = static_cast<T>(0.0);
            detlq[k_lcl] = static_cast<T>(0.0);
            detic[k_lcl] = static_cast<T>(0.0);
            pptliq[k_lcl] = static_cast<T>(0.0);
            pptice[k_lcl] = static_cast<T>(0.0);

            T ttemp = ttfrz;
            T ee1 = static_cast<T>(1.0);
            T ud1 = static_cast<T>(0.0);
            T rei = static_cast<T>(0.0);
            T dilbe = static_cast<T>(0.0);

            // Updraft loop
            ltop = kl - 1;
            for (int nk = k_lcl; nk < kl - 1; ++nk) {
                int nk1 = nk + 1;
                ratio2[nk1] = ratio2[nk];
                T frc1 = static_cast<T>(0.0);
                tu[nk1] = t0[nk1];
                theteu[nk1] = theteu[nk];
                qu[nk1] = qu[nk];
                qliq[nk1] = qliq[nk];
                qice[nk1] = qice[nk];
                T qnewlq, qnewic;
                tpmix2(*tables, p0[nk1], theteu[nk1], tu[nk1], qu[nk1], qliq[nk1],
                       qice[nk1], qnewlq, qnewic, xlv1, xlv0);

                if (tu[nk1] <= ttfrz) {
                    if (tu[nk1] > tbfrz) {
                        if (ttemp > ttfrz) ttemp = ttfrz;
                        frc1 = (ttemp - tu[nk1]) / (ttemp - tbfrz);
                    } else {
                        frc1 = static_cast<T>(1.0);
                    }
                    ttemp = tu[nk1];
                    T qfrz = (qliq[nk1] + qnewlq) * frc1;
                    qnewic = qnewic + qnewlq * frc1;
                    qnewlq = qnewlq - qnewlq * frc1;
                    qice[nk1] = qice[nk1] + qliq[nk1] * frc1;
                    qliq[nk1] = qliq[nk1] - qliq[nk1] * frc1;
                    dtfrznew(tu[nk1], p0[nk1], theteu[nk1], qu[nk1], qfrz, qice[nk1],
                             aliq, bliq, cliq, dliq);
                }
                tvu[nk1] = tu[nk1] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qu[nk1]);

                T be, boterm, dzz;
                if (nk == k_lcl) {
                    be = (tvlcl + tvu[nk1]) / (tven + tv0[nk1]) - static_cast<T>(1.0);
                    boterm = static_cast<T>(2.0) * (z0[nk1] - zlcl) * g * be / static_cast<T>(1.5);
                    dzz = z0[nk1] - zlcl;
                } else {
                    be = (tvu[nk] + tvu[nk1]) / (tv0[nk] + tv0[nk1]) - static_cast<T>(1.0);
                    boterm = static_cast<T>(2.0) * dza[nk] * g * be / static_cast<T>(1.5);
                    dzz = dza[nk];
                }
                T enterm = static_cast<T>(2.0) * rei * wtw / upold;

                condload(qliq[nk1], qice[nk1], wtw, dzz, boterm, enterm, rate,
                         qnewlq, qnewic, qlqout[nk1], qicout[nk1], g);

                if (wtw < static_cast<T>(1.0e-3)) {
                    ltop = nk;
                    break;
                } else {
                    wu[nk1] = sqrt(wtw);
                }

                if constexpr (kMemo) {
                    thetee_env(nk1);
                } else {
                    envirtht(*tables, p0[nk1], t0[nk1], q0[nk1], thetee[nk1], aliq, bliq, cliq, dliq);
                }
                rei = vmflcl * dp[nk1] * static_cast<T>(0.03) / rad;
                tvqu[nk1] = tu[nk1] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qu[nk1] - qliq[nk1] - qice[nk1]);
                if (nk == k_lcl) {
                    dilbe = ((tvlcl + tvqu[nk1]) / (tven + tv0[nk1]) - static_cast<T>(1.0)) * dzz;
                } else {
                    dilbe = ((tvqu[nk] + tvqu[nk1]) / (tv0[nk] + tv0[nk1]) - static_cast<T>(1.0)) * dzz;
                }
                if (dilbe > static_cast<T>(0.0)) abe += dilbe * g;

                T ee2, ud2;
                if (tvqu[nk1] <= tv0[nk1]) {
                    ee2 = static_cast<T>(0.5);
                    ud2 = static_cast<T>(1.0);
                    eqfrc[nk1] = static_cast<T>(0.0);
                } else {
                    let = nk1;
                    T ttmp = tvqu[nk1];
                    T f1 = static_cast<T>(0.95);
                    T f2 = static_cast<T>(1.0) - f1;
                    T thttmp = f1 * thetee[nk1] + f2 * theteu[nk1];
                    T qtmp = f1 * q0[nk1] + f2 * qu[nk1];
                    T tmpliq = f2 * qliq[nk1];
                    T tmpice = f2 * qice[nk1];
                    T dummy1, dummy2;
                    tpmix2(*tables, p0[nk1], thttmp, ttmp, qtmp, tmpliq, tmpice, dummy1, dummy2, xlv1, xlv0);
                    T tu95 = ttmp * (static_cast<T>(1.0) + static_cast<T>(0.608) * qtmp - tmpliq - tmpice);
                    if (tu95 > tv0[nk1]) {
                        ee2 = static_cast<T>(1.0);
                        ud2 = static_cast<T>(0.0);
                        eqfrc[nk1] = static_cast<T>(1.0);
                    } else {
                        f1 = static_cast<T>(0.10);
                        f2 = static_cast<T>(1.0) - f1;
                        thttmp = f1 * thetee[nk1] + f2 * theteu[nk1];
                        qtmp = f1 * q0[nk1] + f2 * qu[nk1];
                        tmpliq = f2 * qliq[nk1];
                        tmpice = f2 * qice[nk1];
                        tpmix2(*tables, p0[nk1], thttmp, ttmp, qtmp, tmpliq, tmpice, dummy1, dummy2, xlv1, xlv0);
                        T tu10 = ttmp * (static_cast<T>(1.0) + static_cast<T>(0.608) * qtmp - tmpliq - tmpice);
                        T tvdiff = abs(tu10 - tvqu[nk1]);
                        if (tvdiff < static_cast<T>(1.0e-3)) {
                            ee2 = static_cast<T>(1.0);
                            ud2 = static_cast<T>(0.0);
                            eqfrc[nk1] = static_cast<T>(1.0);
                        } else {
                            eqfrc[nk1] = (tv0[nk1] - tvqu[nk1]) * f1 / (tu10 - tvqu[nk1]);
                            if (eqfrc[nk1] < static_cast<T>(0.0)) eqfrc[nk1] = static_cast<T>(0.0);
                            if (eqfrc[nk1] > static_cast<T>(1.0)) eqfrc[nk1] = static_cast<T>(1.0);
                            if (eqfrc[nk1] == static_cast<T>(1.0)) {
                                ee2 = static_cast<T>(1.0);
                                ud2 = static_cast<T>(0.0);
                            } else if (eqfrc[nk1] == static_cast<T>(0.0)) {
                                ee2 = static_cast<T>(0.0);
                                ud2 = static_cast<T>(1.0);
                            } else {
                                prof5(eqfrc[nk1], ee2, ud2);
                            }
                        }
                    }
                }

                if (ee2 < static_cast<T>(0.5)) ee2 = static_cast<T>(0.5);
                ud2 = static_cast<T>(1.5) * ud2;
                uer[nk1] = static_cast<T>(0.5) * rei * (ee1 + ee2);
                udr[nk1] = static_cast<T>(0.5) * rei * (ud1 + ud2);

                if (umf[nk] - udr[nk1] < static_cast<T>(10.0)) {
                    if (dilbe > static_cast<T>(0.0)) {
                        abe -= dilbe * g;
                    }
                    let = nk;
                    ltop = nk;
                    break;
                } else {
                    ee1 = ee2;
                    ud1 = ud2;
                    upold = umf[nk] - udr[nk1];
                    upnew = upold + uer[nk1];
                    umf[nk1] = upnew;
                    dilfrc[nk1] = upnew / upold;
                    detlq[nk1] = qliq[nk1] * udr[nk1];
                    detic[nk1] = qice[nk1] * udr[nk1];
                    qdt[nk1] = qu[nk1];
                    qu[nk1] = (upold * qu[nk1] + uer[nk1] * q0[nk1]) / upnew;
                    theteu[nk1] = (theteu[nk1] * upold + thetee[nk1] * uer[nk1]) / upnew;
                    qliq[nk1] = qliq[nk1] * upold / upnew;
                    qice[nk1] = qice[nk1] * upold / upnew;
                    pptliq[nk1] = qlqout[nk1] * umf[nk];
                    pptice[nk1] = qicout[nk1] * umf[nk];
                    trppt = trppt + pptliq[nk1] + pptice[nk1];  // WRF order (TRPPT+PPTLIQ)+PPTICE
                    if (nk1 <= kpbl) uer[nk1] += vmflcl * dp[nk1] / dpthmx;
                }
            } // updraft loop

            cldhgt[lc] = z0[ltop] - zlcl;
            T chmin;
            if (tlcl > static_cast<T>(293.0)) {
                chmin = static_cast<T>(4.0e3);
            } else if (tlcl >= static_cast<T>(273.0)) {
                chmin = static_cast<T>(2.0e3) + static_cast<T>(100.0) * (tlcl - static_cast<T>(273.0));
            } else {
                chmin = static_cast<T>(2.0e3);
            }

            for (int nk = k_lcl; nk <= ltop; ++nk) {
                qc_kf(i, j, nk) = qliq[nk];
                qi_kf(i, j, nk) = qice[nk];
            }

            if (ltop <= klcl || ltop <= kpbl || let + 1 <= kpbl) {
                cldhgt[lc] = static_cast<T>(0.0);
                for (int nk = k_lcl; nk <= ltop; ++nk) {
                    umf[nk] = static_cast<T>(0.0);
                    udr[nk] = static_cast<T>(0.0);
                    uer[nk] = static_cast<T>(0.0);
                    detlq[nk] = static_cast<T>(0.0);
                    detic[nk] = static_cast<T>(0.0);
                    pptliq[nk] = static_cast<T>(0.0);
                    pptice[nk] = static_cast<T>(0.0);
                    cldfra_dp_kf(i, j, nk) = static_cast<T>(0.0);
                    cldfra_sh_kf(i, j, nk) = static_cast<T>(0.0);
                    qc_kf(i, j, nk) = static_cast<T>(0.0);
                    qi_kf(i, j, nk) = static_cast<T>(0.0);
                }
            } else if (cldhgt[lc] > chmin && abe > static_cast<T>(1.0)) {
                ishall = 0;
                for (int nk = k_lcl; nk <= ltop; ++nk) {
                    cldfra_sh_kf(i, j, nk) = static_cast<T>(0.0);
                }
                break; // Deep convection found
            } else {
                ishall = 1;
                for (int nk = k_lcl; nk <= ltop; ++nk) {
                    cldfra_dp_kf(i, j, nk) = static_cast<T>(0.0);
                }
                if (nu == nuchm) {
                    break; // Shallow convection found
                } else {
                    for (int nk = k_lcl; nk <= ltop; ++nk) {
                        umf[nk] = static_cast<T>(0.0);
                        udr[nk] = static_cast<T>(0.0);
                        uer[nk] = static_cast<T>(0.0);
                        detlq[nk] = static_cast<T>(0.0);
                        detic[nk] = static_cast<T>(0.0);
                        pptliq[nk] = static_cast<T>(0.0);
                        pptice[nk] = static_cast<T>(0.0);
                        cldfra_dp_kf(i, j, nk) = static_cast<T>(0.0);
                        cldfra_sh_kf(i, j, nk) = static_cast<T>(0.0);
                        qc_kf(i, j, nk) = static_cast<T>(0.0);
                        qi_kf(i, j, nk) = static_cast<T>(0.0);
                    }
                }
            }
        } // end usl while loop

        if (ishall == 1) {
            int kstart = (kpbl > klcl) ? kpbl : klcl;
            let = kstart;
        }

        if (let == ltop) {
            udr[ltop] = umf[ltop] + udr[ltop] - uer[ltop];
            detlq[ltop] = qliq[ltop] * udr[ltop] * upnew / upold;
            detic[ltop] = qice[ltop] * udr[ltop] * upnew / upold;
            uer[ltop] = static_cast<T>(0.0);
            umf[ltop] = static_cast<T>(0.0);
        } else {
            T dptt = static_cast<T>(0.0);
            for (int nj = let + 1; nj <= ltop; ++nj) {
                dptt += dp[nj];
            }
            T dumfdp = umf[let] / dptt;
            for (int nk = let + 1; nk <= ltop; ++nk) {
                if (nk == ltop) {
                    udr[nk] = umf[nk - 1];
                    uer[nk] = static_cast<T>(0.0);
                    detlq[nk] = udr[nk] * qliq[nk] * dilfrc[nk];
                    detic[nk] = udr[nk] * qice[nk] * dilfrc[nk];
                } else {
                    umf[nk] = umf[nk - 1] - dp[nk] * dumfdp;
                    uer[nk] = umf[nk] * (static_cast<T>(1.0) - static_cast<T>(1.0) / dilfrc[nk]);
                    udr[nk] = umf[nk - 1] - umf[nk] + uer[nk];
                    detlq[nk] = udr[nk] * qliq[nk] * dilfrc[nk];
                    detic[nk] = udr[nk] * qice[nk] * dilfrc[nk];
                }
                if (nk >= let + 2) {
                    trppt = trppt - pptliq[nk] - pptice[nk];
                    pptliq[nk] = umf[nk - 1] * qlqout[nk];
                    pptice[nk] = umf[nk - 1] * qicout[nk];
                    trppt = trppt + pptliq[nk] + pptice[nk];
                }
            }
        }

        int ml = -1;  // WRF ML = 0: no level up to LTOP warmer than T00
        for (int nk = 0; nk <= ltop; ++nk) {
            if (t0[nk] > t00) ml = nk;
        }

        int k_lcl = klcl - 1;
        for (int nk = 0; nk <= k_lcl; ++nk) {
            if (nk >= lc) {
                if (nk == lc) {
                    umf[nk] = vmflcl * dp[nk] / dpthmx;
                    uer[nk] = vmflcl * dp[nk] / dpthmx;
                } else if (nk <= kpbl) {
                    uer[nk] = vmflcl * dp[nk] / dpthmx;
                    umf[nk] = umf[nk - 1] + uer[nk];
                } else {
                    umf[nk] = vmflcl;
                    uer[nk] = static_cast<T>(0.0);
                }
                tu[nk] = tmix + (z0[nk] - zmix) * gdry;
                qu[nk] = qmix;
                wu[nk] = wlcl;
            } else {
                tu[nk] = static_cast<T>(0.0);
                qu[nk] = static_cast<T>(0.0);
                umf[nk] = static_cast<T>(0.0);
                wu[nk] = static_cast<T>(0.0);
                uer[nk] = static_cast<T>(0.0);
                cldfra_dp_kf(i, j, nk) = static_cast<T>(0.0);
                cldfra_sh_kf(i, j, nk) = static_cast<T>(0.0);
                qc_kf(i, j, nk) = static_cast<T>(0.0);
                qi_kf(i, j, nk) = static_cast<T>(0.0);
            }
            udr[nk] = static_cast<T>(0.0);
            qdt[nk] = static_cast<T>(0.0);
            qliq[nk] = static_cast<T>(0.0);
            qice[nk] = static_cast<T>(0.0);
            qlqout[nk] = static_cast<T>(0.0);
            qicout[nk] = static_cast<T>(0.0);
            pptliq[nk] = static_cast<T>(0.0);
            pptice[nk] = static_cast<T>(0.0);
            detlq[nk] = static_cast<T>(0.0);
            detic[nk] = static_cast<T>(0.0);
            ratio2[nk] = static_cast<T>(0.0);
            if constexpr (kMemo) {
                thetee_env(nk);
            } else {
                envirtht(*tables, p0[nk], t0[nk], q0[nk], thetee[nk], aliq, bliq, cliq, dliq);
            }
            eqfrc[nk] = static_cast<T>(1.0);
        }

        int ltop1 = ltop + 1;
        int ltopm1 = ltop - 1;
        for (int nk = ltop1; nk < kx; ++nk) {
            umf[nk] = static_cast<T>(0.0);
            udr[nk] = static_cast<T>(0.0);
            uer[nk] = static_cast<T>(0.0);
            qdt[nk] = static_cast<T>(0.0);
            qliq[nk] = static_cast<T>(0.0);
            qice[nk] = static_cast<T>(0.0);
            qlqout[nk] = static_cast<T>(0.0);
            qicout[nk] = static_cast<T>(0.0);
            detlq[nk] = static_cast<T>(0.0);
            detic[nk] = static_cast<T>(0.0);
            pptliq[nk] = static_cast<T>(0.0);
            pptice[nk] = static_cast<T>(0.0);
            if (nk > ltop1) {
                tu[nk] = static_cast<T>(0.0);
                qu[nk] = static_cast<T>(0.0);
                wu[nk] = static_cast<T>(0.0);
                cldfra_dp_kf(i, j, nk) = static_cast<T>(0.0);
                cldfra_sh_kf(i, j, nk) = static_cast<T>(0.0);
                qc_kf(i, j, nk) = static_cast<T>(0.0);
                qi_kf(i, j, nk) = static_cast<T>(0.0);
            }
            thta0[nk] = static_cast<T>(0.0);
            thtau[nk] = static_cast<T>(0.0);
            ems[nk] = static_cast<T>(0.0);
            emsd[nk] = static_cast<T>(0.0);
            tg[nk] = t0[nk];
            qg[nk] = q0[nk];
            qlg[nk] = static_cast<T>(0.0);
            qig[nk] = static_cast<T>(0.0);
            qrg[nk] = static_cast<T>(0.0);
            qsg[nk] = static_cast<T>(0.0);
            omg[nk] = static_cast<T>(0.0);
        }
        omg[kx] = static_cast<T>(0.0);

        // kMemo: p00 / p0(k) once per column (in domgdp's slot: the closure sweep does not store domgdp)
        auto rpk = domgdp;
        for (int nk = 0; nk <= ltop; ++nk) {
            ems[nk] = dp[nk] * dxsq / g;
            emsd[nk] = static_cast<T>(1.0) / ems[nk];
            if constexpr (kMemo) {
                const T rp_nk = p00 / p0[nk];
                rpk[nk] = rp_nk;
                T exn_nk = vm::pow(rp_nk, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qdt[nk]), nk, ltop + 1);
                thtau[nk] = tu[nk] * exn_nk;
                exn_nk = vm::pow(rp_nk, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * q0[nk]), nk, ltop + 1);
                thta0[nk] = t0[nk] * exn_nk;
            } else {
            T exn_nk = vm::pow(p00 / p0[nk], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qdt[nk]), nk, ltop + 1);
            thtau[nk] = tu[nk] * exn_nk;
            exn_nk = vm::pow(p00 / p0[nk], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * q0[nk]), nk, ltop + 1);
            thta0[nk] = t0[nk] * exn_nk;
            }
            ddilfrc[nk] = static_cast<T>(1.0) / dilfrc[nk];
            omg[nk] = static_cast<T>(0.0);
        }

        // Convective timescale (kPrologue: u, v read here; KF does not write them)
        auto U = [&](int k) -> T { if constexpr (kPrologue) return u(i, j, k); else return u0[k]; };
        auto V = [&](int k) -> T { if constexpr (kPrologue) return v(i, j, k); else return v0[k]; };
        wspd[klcl] = sqrt(U(klcl) * U(klcl) + V(klcl) * V(klcl));
        wspd[l5] = sqrt(U(l5) * U(l5) + V(l5) * V(l5));
        wspd[ltop] = sqrt(U(ltop) * U(ltop) + V(ltop) * V(ltop));
        T vconv = static_cast<T>(0.5) * (wspd[klcl] + wspd[l5]);
        T timec = dx / vconv;
        T tadvec = timec;
        if (timec < static_cast<T>(1800.0)) timec = static_cast<T>(1800.0);
        if (timec > static_cast<T>(3600.0)) timec = static_cast<T>(3600.0);
        if (ishall == 1) timec = static_cast<T>(2400.0);
        int nic = static_cast<int>(std::round(timec / dt));
        timec = static_cast<T>(nic) * dt;

        T shsign = (wspd[ltop] > wspd[klcl]) ? static_cast<T>(1.0) : static_cast<T>(-1.0);
        T vws = (U(ltop) - U(klcl)) * (U(ltop) - U(klcl)) + (V(ltop) - V(klcl)) * (V(ltop) - V(klcl));
        vws = static_cast<T>(1.0e3) * shsign * sqrt(vws) / (z0[ltop] - z0[lcl]);
        T pef = static_cast<T>(1.591) + vws * (static_cast<T>(-0.639) + vws * (static_cast<T>(9.53e-2) - vws * static_cast<T>(4.96e-3)));
        if (pef < static_cast<T>(0.2)) pef = static_cast<T>(0.2);
        if (pef > static_cast<T>(0.9)) pef = static_cast<T>(0.9);

        T cbh = (zlcl - z0[0]) * static_cast<T>(3.281e-3);
        T rcbh;
        if (cbh < static_cast<T>(3.0)) {
            rcbh = static_cast<T>(0.02);
        } else {
            rcbh = static_cast<T>(0.96729352) + cbh * (static_cast<T>(-0.70034167) + cbh * (static_cast<T>(0.162179896) +
                   cbh * (static_cast<T>(-1.2569798e-2) + cbh * (static_cast<T>(4.2772e-4) - cbh * static_cast<T>(5.44e-6)))));
        }
        if (cbh > static_cast<T>(25.0)) rcbh = static_cast<T>(2.4);
        T pefcbh = static_cast<T>(1.0) / (static_cast<T>(1.0) + rcbh);
        if (pefcbh > static_cast<T>(0.9)) pefcbh = static_cast<T>(0.9);
        T peff = static_cast<T>(0.5) * (pef + pefcbh);

        // Downdraft properties
        T tder = static_cast<T>(0.0);
        int lfs = 0;
        int ldt = 0;
        int ldb = 0;
        int kstart = kpbl + 1;
        T dmffrc = static_cast<T>(0.0);

        if (ishall == 1) {
            lfs = 0;
        } else {
            int klfs = let - 1;
            for (int nk = kstart + 1; nk < kl; ++nk) {
                T dppp = p0[kstart] - p0[nk];
                if (dppp > static_cast<T>(150.0e2)) {
                    klfs = nk;
                    break;
                }
            }
            if (klfs > let - 1) klfs = let - 1;
            lfs = klfs;

            if (p0[kstart] - p0[lfs] > static_cast<T>(50.0e2)) {
                theted[lfs] = thetee[lfs];
                qd[lfs] = q0[lfs];
                T qss;
                tpmix2dd(*tables, p0[lfs], theted[lfs], tz[lfs], qss);
                thtad[lfs] = tz[lfs] * libm::pow(kMemo ? rpk[lfs] : p00 / p0[lfs], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qss));
                tvd[lfs] = tz[lfs] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qss);
                T rdd = p0[lfs] / (r * tvd[lfs]);
                T a1 = (static_cast<T>(1.0) - peff) * au0;
                dmf[lfs] = -a1 * rdd;
                der[lfs] = dmf[lfs];
                ddr[lfs] = static_cast<T>(0.0);
                T rhbar = rh[lfs] * dp[lfs];
                T dptt = dp[lfs];
                for (int nd = lfs - 1; nd >= kstart; --nd) {
                    int nd1 = nd + 1;
                    der[nd] = der[lfs] * ems[nd] / ems[lfs];
                    ddr[nd] = static_cast<T>(0.0);
                    dmf[nd] = dmf[nd1] + der[nd];
                    theted[nd] = (theted[nd1] * dmf[nd1] + thetee[nd] * der[nd]) / dmf[nd];
                    qd[nd] = (qd[nd1] * dmf[nd1] + q0[nd] * der[nd]) / dmf[nd];
                    dptt += dp[nd];
                    rhbar += rh[nd] * dp[nd];
                }
                rhbar /= dptt;
                dmffrc = static_cast<T>(2.0) * (static_cast<T>(1.0) - rhbar);
                T dpdd = static_cast<T>(0.0);
                T pptmlt = static_cast<T>(0.0);
                for (int nk = klcl; nk <= ltop; ++nk) {
                    pptmlt += pptice[nk];
                }
                T dtmelt = static_cast<T>(0.0);
                if (lc < ml) {
                    dtmelt = rlf * pptmlt / (cp * umf[klcl]);
                }
                ldt = (lfs - 1 < kstart - 1) ? (lfs - 1) : (kstart - 1);
                tpmix2dd(*tables, p0[kstart], theted[kstart], tz[kstart], qss);
                tz[kstart] -= dtmelt;
                T es = aliq * libm::exp((bliq * tz[kstart] - cliq) / (tz[kstart] - dliq));
                qss = static_cast<T>(0.622) * es / (p0[kstart] - es);
                theted[kstart] = tz[kstart] * libm::pow(static_cast<T>(1.0e5) / p0[kstart], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qss)) *
                                libm::exp((static_cast<T>(3374.6525) / tz[kstart] - static_cast<T>(2.5403)) * qss * (static_cast<T>(1.0) + static_cast<T>(0.81) * qss));

                ldt = (lfs - 1 < kstart - 1) ? (lfs - 1) : (kstart - 1);
                ldb = 0;
                for (int nd = ldt; nd >= 0; --nd) {
                    dpdd += dp[nd];
                    theted[nd] = theted[kstart];
                    qd[nd] = qd[kstart];
                    tpmix2dd(*tables, p0[nd], theted[nd], tz[nd], qss);
                    qsd[nd] = qss;
                    T rhh = static_cast<T>(1.0) - static_cast<T>(0.2) / static_cast<T>(1000.0) * (z0[kstart] - z0[nd]);
                    if (rhh < static_cast<T>(1.0)) {
                        T dssdt = (cliq - bliq * dliq) / ((tz[nd] - dliq) * (tz[nd] - dliq));
                        T rl = xlv0 - xlv1 * tz[nd];
                        T dtmp = rl * qss * (static_cast<T>(1.0) - rhh) / (cp + rl * rhh * qss * dssdt);
                        T t1rh = tz[nd] + dtmp;
                        es = rhh * aliq * libm::exp((bliq * t1rh - cliq) / (t1rh - dliq));
                        T qsrh = static_cast<T>(0.622) * es / (p0[nd] - es);
                        if (qsrh < qd[nd]) {
                            qsrh = qd[nd];
                            t1rh = tz[nd] + (qss - qsrh) * rl / cp;
                        }
                        tz[nd] = t1rh;
                        qss = qsrh;
                        qsd[nd] = qss;
                    }
                    tvd[nd] = tz[nd] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qsd[nd]);
                    if (tvd[nd] > tv0[nd] || nd == 0) {
                        ldb = nd;
                        break;
                    }
                }
                if (p0[ldb] - p0[lfs] > static_cast<T>(50.0e2)) {
                    for (int nd = ldt; nd >= ldb; --nd) {
                        int nd1 = nd + 1;
                        ddr[nd] = -dmf[kstart] * dp[nd] / dpdd;
                        der[nd] = static_cast<T>(0.0);
                        dmf[nd] = dmf[nd1] + ddr[nd];
                        tder += (qsd[nd] - qd[nd]) * ddr[nd];
                        qd[nd] = qsd[nd];
                        thtad[nd] = tz[nd] * libm::pow(kMemo ? rpk[nd] : p00 / p0[nd], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qd[nd]));
                    }
                }
            }
        }

        T cpr = trppt;
        T pptflx = trppt;
        if (tder < static_cast<T>(1.0)) {
            pptflx = trppt;
            cpr = trppt;
            tder = static_cast<T>(0.0);
            ldb = lfs;
            for (int ndk = 0; ndk <= ltop; ++ndk) {
                dmf[ndk] = static_cast<T>(0.0);
                der[ndk] = static_cast<T>(0.0);
                ddr[ndk] = static_cast<T>(0.0);
                thtad[ndk] = static_cast<T>(0.0);
                wd[ndk] = static_cast<T>(0.0);
                tz[ndk] = static_cast<T>(0.0);
                qd[ndk] = static_cast<T>(0.0);
            }
        } else {
            T ddinc = -dmffrc * umf[klcl] / dmf[kstart];
            if (tder * ddinc > trppt) {
                ddinc = trppt / tder;
            }
            tder *= ddinc;
            for (int nk = ldb; nk <= lfs; ++nk) {
                dmf[nk] *= ddinc;
                der[nk] *= ddinc;
                ddr[nk] *= ddinc;
            }
            cpr = trppt;
            pptflx = trppt - tder;  // WRF: no clip (TDER*DDINC <= TRPPT; can round to a tiny negative)
            peff = pptflx / trppt;

            if (ldb > 0) {
                for (int nk = 0; nk < ldb; ++nk) {
                    dmf[nk] = static_cast<T>(0.0);
                    der[nk] = static_cast<T>(0.0);
                    ddr[nk] = static_cast<T>(0.0);
                    wd[nk] = static_cast<T>(0.0);
                    tz[nk] = static_cast<T>(0.0);
                    qd[nk] = static_cast<T>(0.0);
                    thtad[nk] = static_cast<T>(0.0);
                }
            }
            for (int nk = lfs + 1; nk < kx; ++nk) {
                dmf[nk] = static_cast<T>(0.0);
                der[nk] = static_cast<T>(0.0);
                ddr[nk] = static_cast<T>(0.0);
                wd[nk] = static_cast<T>(0.0);
                tz[nk] = static_cast<T>(0.0);
                qd[nk] = static_cast<T>(0.0);
                thtad[nk] = static_cast<T>(0.0);
            }
            for (int nk = ldt + 1; nk < lfs; ++nk) {
                tz[nk] = static_cast<T>(0.0);
                qd[nk] = static_cast<T>(0.0);
                thtad[nk] = static_cast<T>(0.0);
            }
        }

        T aincmx = static_cast<T>(1000.0);
        int lmax = (klcl > lfs) ? klcl : lfs;
        for (int nk = lc; nk <= lmax; ++nk) {
            if ((uer[nk] - der[nk]) > static_cast<T>(1.0e-3)) {
                T aincm1 = ems[nk] / ((uer[nk] - der[nk]) * timec);
                if (aincm1 < aincmx) aincmx = aincm1;
            }
        }
        T ainc = static_cast<T>(1.0);
        if (aincmx < ainc) ainc = aincmx;

        if constexpr (kClosure) {
        T tder2 = tder;
        T pptfl2 = pptflx;
        for (int nk = 0; nk <= ltop; ++nk) {  // dmf2: dmf is not read after its scalings (not done here)
            detlq2[nk] = detlq[nk];
            detic2[nk] = detic[nk];
            udr2[nk] = udr[nk];
            uer2[nk] = uer[nk];
            ddr2[nk] = ddr[nk];
            der2[nk] = der[nk];
            umf2[nk] = umf[nk];
        }
        T fabe = static_cast<T>(1.0);
        const T stab = static_cast<T>(0.95);
        int noitr = 0;
        // WRF scales the mass fluxes in place (X = X2 * AINC). Here udr, uer, der, ddr are scaled in the next omega
        // sweep (scale_pending) and umf, detlq, detic once after the iteration, each by the same multiply with the
        // factor of the last scaling done (ainc_s: the noitr exits reset ainc without scaling)
        bool scale_pending = false;
        bool scaled = false;
        T ainc_s = static_cast<T>(0.0);

        if (ishall == 1) {
            T tkemax = static_cast<T>(5.0);
            T evac = static_cast<T>(0.5) * tkemax * static_cast<T>(0.1);
            ainc = evac * dpthmx * dxsq / (vmflcl * g * timec);
            tder = tder2 * ainc;
            pptflx = pptfl2 * ainc;
            scale_pending = true;
            scaled = true;
            ainc_s = ainc;
        }

        // Iterative closure loop
        T aincold = static_cast<T>(0.0);
        T fabeold = static_cast<T>(0.0);
        int nstep = 0;
        T dtime = static_cast<T>(0.0);

        // the flux at interface k + 1 (WRF's THFXIN(K+1) if OMG(K+1) <= 0, else THFXOUT(K+1)) from the old values
        auto flux_next = [](bool down, T fxm_n, T pa_k, T pa_n) -> T { return down ? -fxm_n * pa_k : fxm_n * pa_n; };
        // FXIN(K), FXOUT(K): assigned at interface k (k >= 1), then one addition from interface k + 1 (zero-initialised
        // as in WRF: the addition to a zero is kept)
        auto fin_fout = [](bool has_k, bool down_k, T f_k, bool has_n, bool down_n, T f_n, T& fin, T& fout) {
            fin = static_cast<T>(0.0);
            fout = static_cast<T>(0.0);
            if (has_k) {
                if (down_k) fin = f_k; else fout = f_k;
            }
            if (has_n) {
                if (down_n) fout = fout + f_n; else fin = fin + f_n;
            }
        };

        for (int ncount = 1; ncount <= 10; ++ncount) {
            T dtt = timec;
            {  // omega sweep: the pending scaling, domgdp, omg, the dtt minimum and fxm, CH levels at a time
                T omg_m = omg[0], dom_m = static_cast<T>(0.0), dp_m = static_cast<T>(0.0);
                for (int k0 = 0; k0 <= ltop; k0 += CH) {
                    T a_udr[CH], a_uer[CH], a_der[CH], a_ddr[CH], a_emsd[CH], a_dp[CH], a_omg[CH];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            if (scale_pending) {
                                a_udr[c] = udr2[k];
                                a_uer[c] = uer2[k];
                                a_der[c] = der2[k];
                                a_ddr[c] = ddr2[k];
                            } else {
                                a_udr[c] = udr[k];
                                a_uer[c] = uer[k];
                                a_der[c] = der[k];
                                a_ddr[c] = ddr[k];
                            }
                            a_emsd[c] = emsd[k];
                            a_dp[c] = dp[k];
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            if (scale_pending) {
                                a_udr[c] = a_udr[c] * ainc_s;
                                a_uer[c] = a_uer[c] * ainc_s;
                                a_der[c] = a_der[c] * ainc_s;
                                a_ddr[c] = a_ddr[c] * ainc_s;
                            }
                            const T dom = -(a_uer[c] - a_der[c] - a_udr[c] - a_ddr[c]) * a_emsd[c];
                            T omg_k = omg_m;
                            if (k > 0) {
                                omg_k = omg_m - dp_m * dom_m;
                                T absomg = abs(omg_k);
                                T absomgtc = absomg * timec;
                                T frdp = static_cast<T>(0.75) * dp_m;
                                if (absomgtc > frdp) {
                                    T dtt1 = frdp / absomg;
                                    if (dtt1 < dtt) dtt = dtt1;
                                }
                            }
                            a_omg[c] = omg_k;
                            omg_m = omg_k;
                            dom_m = dom;
                            dp_m = a_dp[c];
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            if (scale_pending) {
                                udr[k] = a_udr[c];
                                uer[k] = a_uer[c];
                                der[k] = a_der[c];
                                ddr[k] = a_ddr[c];
                            }
                            if (k > 0) omg[k] = a_omg[c];
                            fxm[k] = a_omg[c] * dxsq / g;
                        }
                    }
                }
                scale_pending = false;
            }
            nstep = static_cast<int>(std::round(timec / dtt + static_cast<T>(1.0)));
            dtime = timec / static_cast<T>(nstep);

            // sub-steps: fluxes and update as one sweep (sub-step 1 starts from thta0, q0: WRF's THPA, QPA copies)
            bool neg = false;
            for (int ntc = 1; ntc <= nstep; ++ntc) {
                const bool first = ntc == 1;
                const bool last = ntc == nstep;
                T th_k = first ? thta0[0] : thpa[0];
                T q_k = first ? q0[0] : qpa[0];
                T fth_k = static_cast<T>(0.0), fq_k = static_cast<T>(0.0), omg_k = static_cast<T>(0.0);
                for (int k0 = 0; k0 <= ltop; k0 += CH) {
                    T a_udr[CH], a_thtau[CH], a_ddr[CH], a_thtad[CH], a_uer[CH], a_der[CH], a_thta0[CH], a_qdt[CH],
                      a_qd[CH], a_q0[CH], a_emsd[CH], n_fxm[CH], n_omg[CH], n_th[CH], n_q[CH], o_th[CH], o_q[CH];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            a_udr[c] = udr[k];
                            a_thtau[c] = thtau[k];
                            a_ddr[c] = ddr[k];
                            a_thtad[c] = thtad[k];
                            a_uer[c] = uer[k];
                            a_der[c] = der[k];
                            a_thta0[c] = thta0[k];
                            a_qdt[c] = qdt[k];
                            a_qd[c] = qd[k];
                            a_q0[c] = q0[k];
                            a_emsd[c] = emsd[k];
                            if (k + 1 <= ltop) {
                                n_fxm[c] = fxm[k + 1];
                                n_omg[c] = omg[k + 1];
                                n_th[c] = first ? thta0[k + 1] : thpa[k + 1];
                                n_q[c] = first ? q0[k + 1] : qpa[k + 1];
                            }
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            const bool has_n = k + 1 <= ltop;
                            bool down_n = false;
                            T fth_n = static_cast<T>(0.0), fq_n = static_cast<T>(0.0);
                            if (has_n) {
                                down_n = n_omg[c] <= static_cast<T>(0.0);
                                fth_n = flux_next(down_n, n_fxm[c], th_k, n_th[c]);
                                fq_n = flux_next(down_n, n_fxm[c], q_k, n_q[c]);
                            }
                            const bool down_k = omg_k <= static_cast<T>(0.0);
                            T thfxin, thfxout, qfxin, qfxout;
                            fin_fout(k >= 1, down_k, fth_k, has_n, down_n, fth_n, thfxin, thfxout);
                            fin_fout(k >= 1, down_k, fq_k, has_n, down_n, fq_n, qfxin, qfxout);
                            o_th[c] = th_k + (thfxin + a_udr[c] * a_thtau[c] + a_ddr[c] * a_thtad[c] -
                                              thfxout - (a_uer[c] - a_der[c]) * a_thta0[c]) * dtime * a_emsd[c];
                            o_q[c] = q_k + (qfxin + a_udr[c] * a_qdt[c] + a_ddr[c] * a_qd[c] -
                                            qfxout - (a_uer[c] - a_der[c]) * a_q0[c]) * dtime * a_emsd[c];
                            if (has_n) {
                                th_k = n_th[c];
                                q_k = n_q[c];
                                fth_k = fth_n;
                                fq_k = fq_n;
                                omg_k = n_omg[c];
                            }
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int k = k0 + c;
                        if (k <= ltop) {
                            thpa[k] = o_th[c];
                            qpa[k] = o_q[c];
                            if (last) {
                                qg[k] = o_q[c];
                                if (o_q[c] < static_cast<T>(0.0)) neg = true;
                            }
                        }
                    }
                }
            }

            if (neg) {  // the scan's body runs only where a qg < 0 was stored
                for (int nk = 0; nk <= ltop; ++nk) {
                    if (qg[nk] < static_cast<T>(0.0)) {
                        if (nk == 0) {  // WRF: wrf_error_fatal('QG, QG(NK).LT.0')
                            raise_fatal(kFatalKfQgSurface);
                            return;
                        }
                        int nk1 = (nk == ltop) ? klcl : (nk + 1);
                        T tma = qg[nk1] * ems[nk1];
                        T tmb = qg[nk - 1] * ems[nk - 1];
                        T tmm = (qg[nk] - static_cast<T>(1.0e-9)) * ems[nk];
                        T bcoeff = -tmm / ((tma * tma) / tmb + tmb);
                        T acoeff = bcoeff * tma / tmb;
                        tmb *= (static_cast<T>(1.0) - bcoeff);
                        tma *= (static_cast<T>(1.0) - acoeff);
                        qg[nk] = static_cast<T>(1.0e-9);
                        qg[nk1] = tma * emsd[nk1];
                        qg[nk - 1] = tmb * emsd[nk - 1];
                    }
                }

            }

            T topomg = (udr[ltop] - uer[ltop]) * dp[ltop] * emsd[ltop];
            if (abs(topomg - omg[ltop]) > static_cast<T>(1.0e-3)) {
                // WRF: ISTOP = 1, EXIT iter, then wrf_error_fatal('KAIN-FRITSCH, istop=1, diags')
                raise_fatal(kFatalKfIstop);
                return;
            }

            {  // tg from thpa (WRF's THTAG copy), CH levels at a time
                for (int k0 = 0; k0 <= ltop; k0 += CH) {
                    T a_rp[CH], a_qg[CH], a_th[CH], o_tg[CH];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltop) {
                            if constexpr (kMemo) a_rp[c] = rpk[nk]; else a_rp[c] = p0[nk];
                            a_qg[c] = qg[nk];
                            a_th[c] = thpa[nk];
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltop) {
                            const T rp = kMemo ? a_rp[c] : p00 / a_rp[c];
                            T exn_nk = vm::pow(rp, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * a_qg[c]), nk, ltop + 1);
                            o_tg[c] = a_th[c] / exn_nk;
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltop) {
                            tg[nk] = o_tg[c];
                            if constexpr (!kMemo) tvg[nk] = o_tg[c] * (static_cast<T>(1.0) + static_cast<T>(0.608) * a_qg[c]);
                        }
                    }
                }
            }
            if (ishall == 1) {
                break;
            }

            if constexpr (kMemo) {
                // Adjusted ABE
                tmix = static_cast<T>(0.0);
                qmix = static_cast<T>(0.0);
                for (int nk = lc; nk <= kpbl; ++nk) {
                    tmix += dp[nk] * tg[nk];
                    qmix += dp[nk] * qg[nk];
                }
                tmix /= dpthmx;
                qmix /= dpthmx;
                T es = aliq * libm::exp((tmix * bliq - cliq) / (tmix - dliq));
                T qss = static_cast<T>(0.622) * es / (pmix - es);
                if (qmix > qss) {
                    T rl = xlv0 - xlv1 * tmix;
                    T cpm = cp * (static_cast<T>(1.0) + static_cast<T>(0.887) * qmix);
                    T dssdt = qss * (cliq - bliq * dliq) / ((tmix - dliq) * (tmix - dliq));
                    T dq = (qmix - qss) / (static_cast<T>(1.0) + rl * dssdt / cpm);
                    tmix += rl / cp * dq;
                    qmix -= dq;
                    tlcl = tmix;
                } else {
                    if (qmix < static_cast<T>(0.0)) qmix = static_cast<T>(0.0);
                    T emix = qmix * pmix / (static_cast<T>(0.622) + qmix);
                    const T astrt = static_cast<T>(1.0e-3);
                    const T binc = static_cast<T>(0.075);
                    T a1 = emix / aliq;
                    T tp = (a1 - astrt) / binc;
                    int indlu = static_cast<int>(tp) + 1;
                    if (indlu < 1) indlu = 1;
                    if (indlu > 199) indlu = 199;
                    T value = static_cast<T>(indlu - 1) * binc + astrt;
                    T aintrp = (a1 - value) / binc;
                    T tlog = aintrp * tables->alu[indlu] + (static_cast<T>(1.0) - aintrp) * tables->alu[indlu - 1];
                    T tdpt = (cliq - dliq * tlog) / (bliq - tlog);
                    tlcl = tdpt - (static_cast<T>(0.212) + static_cast<T>(1.571e-3) * (tdpt - t00) -
                                   static_cast<T>(4.36e-4) * (tmix - t00)) * (tmix - tdpt);
                    if (tlcl > tmix) tlcl = tmix;
                }
                tvlcl = tlcl * (static_cast<T>(1.0) + static_cast<T>(0.608) * qmix);
                zlcl = zmix + (tlcl - tmix) / gdry;
                for (int nk = lc; nk < kl; ++nk) {
                    klcl = nk;
                    if (zlcl <= z0[nk]) break;
                }
                if (klcl < 1) klcl = 1;
                int k_lcl_adj = klcl - 1;
                T dlp = (zlcl - z0[k_lcl_adj]) / (z0[klcl] - z0[k_lcl_adj]);
                T tenv = tg[k_lcl_adj] + (tg[klcl] - tg[k_lcl_adj]) * dlp;
                T qenv = qg[k_lcl_adj] + (qg[klcl] - qg[k_lcl_adj]) * dlp;
                T tven = tenv * (static_cast<T>(1.0) + static_cast<T>(0.608) * qenv);
                const T theteu_adj = tmix * libm::pow(static_cast<T>(1.0e5) / pmix, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qmix)) *
                                   libm::exp((static_cast<T>(3374.6525) / tlcl - static_cast<T>(2.5403)) * qmix * (static_cast<T>(1.0) + static_cast<T>(0.81) * qmix));

                // the environment terms of CH levels (envirtht of tg, qg; tpmix2dd's pressure terms; tvg) ahead of
                // the theteu recurrence; theteu, tvqu, tgu, qgu, thteeg, tvg in registers (no reader after the loop)
                T abeg = static_cast<T>(0.0);
                T thu = theteu_adj;
                T tvqu_m = static_cast<T>(0.0), tvg_m = static_cast<T>(0.0);
                for (int k0 = k_lcl_adj; k0 <= ltopm1; k0 += CH) {
                    T a_p0[CH], a_tg[CH], a_qg[CH], a_ql[CH], a_qi[CH], a_ddil[CH], a_dza[CH], a_thteeg[CH], a_qq[CH],
                      a_bth[CH], a_tvg[CH];
                    int a_ip[CH];
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltopm1) {
                            a_p0[c] = p0[nk + 1];
                            a_tg[c] = tg[nk + 1];
                            a_qg[c] = qg[nk + 1];
                            a_ql[c] = qliq[nk + 1];
                            a_qi[c] = qice[nk + 1];
                            a_ddil[c] = ddilfrc[nk + 1];
                            a_dza[c] = dza[nk];
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltopm1) {
                            envirtht(*tables, a_p0[c], a_tg[c], a_qg[c], a_thteeg[c], aliq, bliq, cliq, dliq);
                            tpmix2dd_p(*tables, a_p0[c], a_ip[c], a_qq[c], a_bth[c]);
                            a_tvg[c] = a_tg[c] * (static_cast<T>(1.0) + static_cast<T>(0.608) * a_qg[c]);
                        }
                    }
                    CPPWRF_KF_UNROLL
                    for (int c = 0; c < CH; ++c) {
                        const int nk = k0 + c;
                        if (nk <= ltopm1) {
                            T tgu, qgu;
                            tpmix2dd_t(*tables, a_ip[c], a_qq[c], a_bth[c], thu, tgu, qgu);
                            const T tvqu_n = tgu * (static_cast<T>(1.0) + static_cast<T>(0.608) * qgu - a_ql[c] - a_qi[c]);
                            T dzz = (nk == k_lcl_adj) ? (z0[klcl] - zlcl) : a_dza[c];
                            T dilbe = ((nk == k_lcl_adj) ? ((tvlcl + tvqu_n) / (tven + a_tvg[c]) - static_cast<T>(1.0))
                                                         : ((tvqu_m + tvqu_n) / (tvg_m + a_tvg[c]) - static_cast<T>(1.0))) * dzz;
                            if (dilbe > static_cast<T>(0.0)) abeg += dilbe * g;
                            thu = thu * a_ddil[c] + a_thteeg[c] * (static_cast<T>(1.0) - a_ddil[c]);
                            tvqu_m = tvqu_n;
                            tvg_m = a_tvg[c];
                        }
                    }
                }

                if (noitr == 1) {
                    break;
                }
                T dabe = (abe - abeg > static_cast<T>(0.1) * abe) ? (abe - abeg) : (static_cast<T>(0.1) * abe);
                fabe = abeg / abe;
                if (fabe > static_cast<T>(1.0) && ishall == 0) {
                    ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                    return;
                }
                if (ncount != 1) {
                    if (abs(ainc - aincold) < static_cast<T>(0.0001)) {
                        noitr = 1;
                        ainc = aincold;
                        continue;
                    }
                    T dfda = (fabe - fabeold) / (ainc - aincold);
                    if (dfda > static_cast<T>(0.0)) {
                        noitr = 1;
                        ainc = aincold;
                        continue;
                    }
                }
                aincold = ainc;
                fabeold = fabe;
                if (ainc / aincmx > static_cast<T>(0.999) && fabe > static_cast<T>(1.05) - stab) {
                    break;
                }
                if ((fabe <= static_cast<T>(1.05) - stab && fabe >= static_cast<T>(0.95) - stab) || ncount == 10) {
                    break;
                } else {
                    if (fabe == static_cast<T>(0.0)) {
                        ainc *= static_cast<T>(0.5);
                    } else {
                        if (dabe < static_cast<T>(1.0e-4)) {
                            noitr = 1;
                            ainc = aincold;
                            continue;
                        } else {
                            ainc = ainc * stab * abe / dabe;
                        }
                    }
                    if (ainc > aincmx) ainc = aincmx;
                    if (ainc < static_cast<T>(0.05)) {
                        ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                        return;
                    }
                    tder = tder2 * ainc;
                    pptflx = pptfl2 * ainc;
                    scale_pending = true;
                    scaled = true;
                    ainc_s = ainc;
                }
            } else {
                // Adjusted ABE
                tmix = static_cast<T>(0.0);
                qmix = static_cast<T>(0.0);
                for (int nk = lc; nk <= kpbl; ++nk) {
                    tmix += dp[nk] * tg[nk];
                    qmix += dp[nk] * qg[nk];
                }
                tmix /= dpthmx;
                qmix /= dpthmx;
                T es = aliq * libm::exp((tmix * bliq - cliq) / (tmix - dliq));
                T qss = static_cast<T>(0.622) * es / (pmix - es);
                if (qmix > qss) {
                    T rl = xlv0 - xlv1 * tmix;
                    T cpm = cp * (static_cast<T>(1.0) + static_cast<T>(0.887) * qmix);
                    T dssdt = qss * (cliq - bliq * dliq) / ((tmix - dliq) * (tmix - dliq));
                    T dq = (qmix - qss) / (static_cast<T>(1.0) + rl * dssdt / cpm);
                    tmix += rl / cp * dq;
                    qmix -= dq;
                    tlcl = tmix;
                } else {
                    if (qmix < static_cast<T>(0.0)) qmix = static_cast<T>(0.0);
                    T emix = qmix * pmix / (static_cast<T>(0.622) + qmix);
                    const T astrt = static_cast<T>(1.0e-3);
                    const T binc = static_cast<T>(0.075);
                    T a1 = emix / aliq;
                    T tp = (a1 - astrt) / binc;
                    int indlu = static_cast<int>(tp) + 1;
                    if (indlu < 1) indlu = 1;
                    if (indlu > 199) indlu = 199;
                    T value = static_cast<T>(indlu - 1) * binc + astrt;
                    T aintrp = (a1 - value) / binc;
                    T tlog = aintrp * tables->alu[indlu] + (static_cast<T>(1.0) - aintrp) * tables->alu[indlu - 1];
                    T tdpt = (cliq - dliq * tlog) / (bliq - tlog);
                    tlcl = tdpt - (static_cast<T>(0.212) + static_cast<T>(1.571e-3) * (tdpt - t00) -
                                   static_cast<T>(4.36e-4) * (tmix - t00)) * (tmix - tdpt);
                    if (tlcl > tmix) tlcl = tmix;
                }
                tvlcl = tlcl * (static_cast<T>(1.0) + static_cast<T>(0.608) * qmix);
                zlcl = zmix + (tlcl - tmix) / gdry;
                for (int nk = lc; nk < kl; ++nk) {
                    klcl = nk;
                    if (zlcl <= z0[nk]) break;
                }
                if (klcl < 1) klcl = 1;
                int k_lcl_adj = klcl - 1;
                T dlp = (zlcl - z0[k_lcl_adj]) / (z0[klcl] - z0[k_lcl_adj]);
                T tenv = tg[k_lcl_adj] + (tg[klcl] - tg[k_lcl_adj]) * dlp;
                T qenv = qg[k_lcl_adj] + (qg[klcl] - qg[k_lcl_adj]) * dlp;
                T tven = tenv * (static_cast<T>(1.0) + static_cast<T>(0.608) * qenv);
                theteu[k_lcl_adj] = tmix * libm::pow(static_cast<T>(1.0e5) / pmix, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qmix)) *
                                   libm::exp((static_cast<T>(3374.6525) / tlcl - static_cast<T>(2.5403)) * qmix * (static_cast<T>(1.0) + static_cast<T>(0.81) * qmix));

                T abeg = static_cast<T>(0.0);
                for (int nk = k_lcl_adj; nk <= ltopm1; ++nk) {
                    int nk1 = nk + 1;
                    theteu[nk1] = theteu[nk];
                    tpmix2dd(*tables, p0[nk1], theteu[nk1], tgu[nk1], qgu[nk1]);
                    tvqu[nk1] = tgu[nk1] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qgu[nk1] - qliq[nk1] - qice[nk1]);
                    T dzz = (nk == k_lcl_adj) ? (z0[klcl] - zlcl) : dza[nk];
                    T dilbe = ((nk == k_lcl_adj) ? ((tvlcl + tvqu[nk1]) / (tven + tvg[nk1]) - static_cast<T>(1.0))
                                                 : ((tvqu[nk] + tvqu[nk1]) / (tvg[nk] + tvg[nk1]) - static_cast<T>(1.0))) * dzz;
                    if (dilbe > static_cast<T>(0.0)) abeg += dilbe * g;
                    envirtht(*tables, p0[nk1], tg[nk1], qg[nk1], thteeg[nk1], aliq, bliq, cliq, dliq);
                    theteu[nk1] = theteu[nk1] * ddilfrc[nk1] + thteeg[nk1] * (static_cast<T>(1.0) - ddilfrc[nk1]);
                }

                if (noitr == 1) {
                    break;
                }
                T dabe = (abe - abeg > static_cast<T>(0.1) * abe) ? (abe - abeg) : (static_cast<T>(0.1) * abe);
                fabe = abeg / abe;
                if (fabe > static_cast<T>(1.0) && ishall == 0) {
                    ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                    return;
                }
                if (ncount != 1) {
                    if (abs(ainc - aincold) < static_cast<T>(0.0001)) {
                        noitr = 1;
                        ainc = aincold;
                        continue;
                    }
                    T dfda = (fabe - fabeold) / (ainc - aincold);
                    if (dfda > static_cast<T>(0.0)) {
                        noitr = 1;
                        ainc = aincold;
                        continue;
                    }
                }
                aincold = ainc;
                fabeold = fabe;
                if (ainc / aincmx > static_cast<T>(0.999) && fabe > static_cast<T>(1.05) - stab) {
                    break;
                }
                if ((fabe <= static_cast<T>(1.05) - stab && fabe >= static_cast<T>(0.95) - stab) || ncount == 10) {
                    break;
                } else {
                    if (fabe == static_cast<T>(0.0)) {
                        ainc *= static_cast<T>(0.5);
                    } else {
                        if (dabe < static_cast<T>(1.0e-4)) {
                            noitr = 1;
                            ainc = aincold;
                            continue;
                        } else {
                            ainc = ainc * stab * abe / dabe;
                        }
                    }
                    if (ainc > aincmx) ainc = aincmx;
                    if (ainc < static_cast<T>(0.05)) {
                        ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                        return;
                    }
                    tder = tder2 * ainc;
                    pptflx = pptfl2 * ainc;
                    scale_pending = true;
                    scaled = true;
                    ainc_s = ainc;
                }
            }
        } // iteration loop
        if (scaled) {  // umf, detlq, detic as WRF's last scaling left them
            for (int nk = 0; nk <= ltop; ++nk) {
                umf[nk] = umf2[nk] * ainc_s;
                detlq[nk] = detlq2[nk] * ainc_s;
                detic[nk] = detic2[nk] * ainc_s;
            }
        }

        // Cloud fractions
        int k_start = (klcl - 1 < 0) ? 0 : (klcl - 1);
        int k_end = (ltop1 >= kl) ? (kl - 1) : ltop1;
        const int n_lanes = ltop1 - k_start + 1;  // WRF's trip count NK = KLCL-1..LTOP1 (libmvec pairs)
        if (ishall == 1) {
            for (int nk = k_start; nk <= k_end; ++nk) {
                T umf_new = umf[nk] / dxsq;
                T xcldfra = static_cast<T>(0.07) * vm::log(static_cast<T>(1.0) + (static_cast<T>(500.0) * umf_new), nk - k_start, n_lanes);
                if (xcldfra < static_cast<T>(0.01)) xcldfra = static_cast<T>(0.01);
                if (xcldfra > static_cast<T>(0.2)) xcldfra = static_cast<T>(0.2);
                cldfra_sh_kf(i, j, nk) = xcldfra;
            }
        } else {
            for (int nk = k_start; nk <= k_end; ++nk) {
                T umf_new = umf[nk] / dxsq;
                T xcldfra = static_cast<T>(0.14) * vm::log(static_cast<T>(1.0) + (static_cast<T>(500.0) * umf_new), nk - k_start, n_lanes);
                if (xcldfra < static_cast<T>(0.01)) xcldfra = static_cast<T>(0.01);
                if (xcldfra > static_cast<T>(0.6)) xcldfra = static_cast<T>(0.6);
                cldfra_dp_kf(i, j, nk) = xcldfra;
            }
        }

        // Hydrometeor tendencies: the advection as the closure's sweep (q*pa in dead closure scratch arrays)
        auto qlpa = umf2;
        auto qipa = dmf2;
        auto qrpa = detlq2;
        auto qspa = detic2;

        T frc2 = (cpr > static_cast<T>(0.0)) ? (pptflx / (cpr * ainc)) : static_cast<T>(0.0);
        for (int nk = 0; nk <= ltop; ++nk) {
            qlpa[nk] = kPrologue ? static_cast<T>(0.0) : ql0[nk];
            qipa[nk] = kPrologue ? static_cast<T>(0.0) : qi0[nk];
            qrpa[nk] = kPrologue ? static_cast<T>(0.0) : qr0[nk];
            qspa[nk] = kPrologue ? static_cast<T>(0.0) : qs0[nk];
            rainfb[nk] = pptliq[nk] * ainc * fbfrc * frc2;
            snowfb[nk] = pptice[nk] * ainc * fbfrc * frc2;
        }

        for (int ntc = 1; ntc <= nstep; ++ntc) {
            const bool last = ntc == nstep;
            T l_k = qlpa[0], i_k = qipa[0], r_k = qrpa[0], s_k = qspa[0];
            T fl_k = static_cast<T>(0.0), fi_k = static_cast<T>(0.0), fr_k = static_cast<T>(0.0), fs_k = static_cast<T>(0.0);
            T omg_k = static_cast<T>(0.0);
            for (int k0 = 0; k0 <= ltop; k0 += CH) {
                T a_dl[CH], a_di[CH], a_rfb[CH], a_sfb[CH], a_emsd[CH], n_fxm[CH], n_omg[CH], n_l[CH], n_i[CH], n_r[CH],
                  n_s[CH], o_l[CH], o_i[CH], o_r[CH], o_s[CH];
                CPPWRF_KF_UNROLL
                for (int c = 0; c < CH; ++c) {
                    const int k = k0 + c;
                    if (k <= ltop) {
                        a_dl[c] = detlq[k];
                        a_di[c] = detic[k];
                        a_rfb[c] = rainfb[k];
                        a_sfb[c] = snowfb[k];
                        a_emsd[c] = emsd[k];
                        if (k + 1 <= ltop) {
                            n_fxm[c] = fxm[k + 1];
                            n_omg[c] = omg[k + 1];
                            n_l[c] = qlpa[k + 1];
                            n_i[c] = qipa[k + 1];
                            n_r[c] = qrpa[k + 1];
                            n_s[c] = qspa[k + 1];
                        }
                    }
                }
                CPPWRF_KF_UNROLL
                for (int c = 0; c < CH; ++c) {
                    const int k = k0 + c;
                    if (k <= ltop) {
                        const bool has_n = k + 1 <= ltop;
                        bool down_n = false;
                        T fl_n = static_cast<T>(0.0), fi_n = static_cast<T>(0.0), fr_n = static_cast<T>(0.0),
                          fs_n = static_cast<T>(0.0);
                        if (has_n) {
                            down_n = n_omg[c] <= static_cast<T>(0.0);
                            fl_n = flux_next(down_n, n_fxm[c], l_k, n_l[c]);
                            fi_n = flux_next(down_n, n_fxm[c], i_k, n_i[c]);
                            fr_n = flux_next(down_n, n_fxm[c], r_k, n_r[c]);
                            fs_n = flux_next(down_n, n_fxm[c], s_k, n_s[c]);
                        }
                        const bool down_k = omg_k <= static_cast<T>(0.0);
                        T qlfxin, qlfxout, qifxin, qifxout, qrfxin, qrfxout, qsfxin, qsfxout;
                        fin_fout(k >= 1, down_k, fl_k, has_n, down_n, fl_n, qlfxin, qlfxout);
                        fin_fout(k >= 1, down_k, fi_k, has_n, down_n, fi_n, qifxin, qifxout);
                        fin_fout(k >= 1, down_k, fr_k, has_n, down_n, fr_n, qrfxin, qrfxout);
                        fin_fout(k >= 1, down_k, fs_k, has_n, down_n, fs_n, qsfxin, qsfxout);
                        o_l[c] = l_k + (qlfxin + a_dl[c] - qlfxout) * dtime * a_emsd[c];
                        o_i[c] = i_k + (qifxin + a_di[c] - qifxout) * dtime * a_emsd[c];
                        o_r[c] = r_k + (qrfxin - qrfxout + a_rfb[c]) * dtime * a_emsd[c];
                        o_s[c] = s_k + (qsfxin - qsfxout + a_sfb[c]) * dtime * a_emsd[c];
                        if (has_n) {
                            l_k = n_l[c];
                            i_k = n_i[c];
                            r_k = n_r[c];
                            s_k = n_s[c];
                            fl_k = fl_n;
                            fi_k = fi_n;
                            fr_k = fr_n;
                            fs_k = fs_n;
                            omg_k = n_omg[c];
                        }
                    }
                }
                CPPWRF_KF_UNROLL
                for (int c = 0; c < CH; ++c) {
                    const int k = k0 + c;
                    if (k <= ltop) {
                        qlpa[k] = o_l[c];
                        qipa[k] = o_i[c];
                        qrpa[k] = o_r[c];
                        qspa[k] = o_s[c];
                        if (last) {
                            qlg[k] = o_l[c];
                            qig[k] = o_i[c];
                            qrg[k] = o_r[c];
                            qsg[k] = o_s[c];
                        }
                    }
                }
            }
        }
        } else {
        T tder2 = tder;
        T pptfl2 = pptflx;
        for (int nk = 0; nk <= ltop; ++nk) {
            detlq2[nk] = detlq[nk];
            detic2[nk] = detic[nk];
            udr2[nk] = udr[nk];
            uer2[nk] = uer[nk];
            ddr2[nk] = ddr[nk];
            der2[nk] = der[nk];
            umf2[nk] = umf[nk];
            dmf2[nk] = dmf[nk];
        }
        T fabe = static_cast<T>(1.0);
        const T stab = static_cast<T>(0.95);
        int noitr = 0;

        if (ishall == 1) {
            T tkemax = static_cast<T>(5.0);
            T evac = static_cast<T>(0.5) * tkemax * static_cast<T>(0.1);
            ainc = evac * dpthmx * dxsq / (vmflcl * g * timec);
            tder = tder2 * ainc;
            pptflx = pptfl2 * ainc;
            for (int nk = 0; nk <= ltop; ++nk) {
                umf[nk] = umf2[nk] * ainc;
                dmf[nk] = dmf2[nk] * ainc;
                detlq[nk] = detlq2[nk] * ainc;
                detic[nk] = detic2[nk] * ainc;
                udr[nk] = udr2[nk] * ainc;
                uer[nk] = uer2[nk] * ainc;
                der[nk] = der2[nk] * ainc;
                ddr[nk] = ddr2[nk] * ainc;
            }
        }

        // Iterative closure loop
        T aincold = static_cast<T>(0.0);
        T fabeold = static_cast<T>(0.0);
        int nstep = 0;
        T dtime = static_cast<T>(0.0);

        for (int ncount = 1; ncount <= 10; ++ncount) {
            T dtt = timec;
            for (int nk = 0; nk <= ltop; ++nk) {
                domgdp[nk] = -(uer[nk] - der[nk] - udr[nk] - ddr[nk]) * emsd[nk];
                if (nk > 0) {
                    omg[nk] = omg[nk - 1] - dp[nk - 1] * domgdp[nk - 1];
                    T absomg = abs(omg[nk]);
                    T absomgtc = absomg * timec;
                    T frdp = static_cast<T>(0.75) * dp[nk - 1];
                    if (absomgtc > frdp) {
                        T dtt1 = frdp / absomg;
                        if (dtt1 < dtt) dtt = dtt1;
                    }
                }
            }
            nstep = static_cast<int>(std::round(timec / dtt + static_cast<T>(1.0)));
            dtime = timec / static_cast<T>(nstep);
            for (int nk = 0; nk <= ltop; ++nk) {
                thpa[nk] = thta0[nk];
                qpa[nk] = q0[nk];
                fxm[nk] = omg[nk] * dxsq / g;
            }

            for (int ntc = 1; ntc <= nstep; ++ntc) {
                for (int nk = 0; nk <= ltop; ++nk) {
                    thfxin[nk] = static_cast<T>(0.0);
                    thfxout[nk] = static_cast<T>(0.0);
                    qfxin[nk] = static_cast<T>(0.0);
                    qfxout[nk] = static_cast<T>(0.0);
                }
                for (int nk = 1; nk <= ltop; ++nk) {
                    if (omg[nk] <= static_cast<T>(0.0)) {
                        thfxin[nk] = -fxm[nk] * thpa[nk - 1];
                        qfxin[nk] = -fxm[nk] * qpa[nk - 1];
                        thfxout[nk - 1] += thfxin[nk];
                        qfxout[nk - 1] += qfxin[nk];
                    } else {
                        thfxout[nk] = fxm[nk] * thpa[nk];
                        qfxout[nk] = fxm[nk] * qpa[nk];
                        thfxin[nk - 1] += thfxout[nk];
                        qfxin[nk - 1] += qfxout[nk];
                    }
                }
                for (int nk = 0; nk <= ltop; ++nk) {
                    thpa[nk] += (thfxin[nk] + udr[nk] * thtau[nk] + ddr[nk] * thtad[nk] -
                                 thfxout[nk] - (uer[nk] - der[nk]) * thta0[nk]) * dtime * emsd[nk];
                    qpa[nk] += (qfxin[nk] + udr[nk] * qdt[nk] + ddr[nk] * qd[nk] -
                                qfxout[nk] - (uer[nk] - der[nk]) * q0[nk]) * dtime * emsd[nk];
                }
            }
            for (int nk = 0; nk <= ltop; ++nk) {
                thtag[nk] = thpa[nk];
                qg[nk] = qpa[nk];
            }

            // Check non-negative moisture
            for (int nk = 0; nk <= ltop; ++nk) {
                if (qg[nk] < static_cast<T>(0.0)) {
                    if (nk == 0) {  // WRF: wrf_error_fatal('QG, QG(NK).LT.0')
                        raise_fatal(kFatalKfQgSurface);
                        return;
                    }
                    int nk1 = (nk == ltop) ? klcl : (nk + 1);
                    T tma = qg[nk1] * ems[nk1];
                    T tmb = qg[nk - 1] * ems[nk - 1];
                    T tmm = (qg[nk] - static_cast<T>(1.0e-9)) * ems[nk];
                    T bcoeff = -tmm / ((tma * tma) / tmb + tmb);
                    T acoeff = bcoeff * tma / tmb;
                    tmb *= (static_cast<T>(1.0) - bcoeff);
                    tma *= (static_cast<T>(1.0) - acoeff);
                    qg[nk] = static_cast<T>(1.0e-9);
                    qg[nk1] = tma * emsd[nk1];
                    qg[nk - 1] = tmb * emsd[nk - 1];
                }
            }

            T topomg = (udr[ltop] - uer[ltop]) * dp[ltop] * emsd[ltop];
            if (abs(topomg - omg[ltop]) > static_cast<T>(1.0e-3)) {
                // WRF: ISTOP = 1, EXIT iter, then wrf_error_fatal('KAIN-FRITSCH, istop=1, diags')
                raise_fatal(kFatalKfIstop);
                return;
            }

            for (int nk = 0; nk <= ltop; ++nk) {
                T exn_nk = vm::pow(p00 / p0[nk], static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qg[nk]), nk, ltop + 1);
                tg[nk] = thtag[nk] / exn_nk;
                tvg[nk] = tg[nk] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qg[nk]);
            }
            if (ishall == 1) {
                break;
            }

            // Adjusted ABE
            tmix = static_cast<T>(0.0);
            qmix = static_cast<T>(0.0);
            for (int nk = lc; nk <= kpbl; ++nk) {
                tmix += dp[nk] * tg[nk];
                qmix += dp[nk] * qg[nk];
            }
            tmix /= dpthmx;
            qmix /= dpthmx;
            T es = aliq * libm::exp((tmix * bliq - cliq) / (tmix - dliq));
            T qss = static_cast<T>(0.622) * es / (pmix - es);
            if (qmix > qss) {
                T rl = xlv0 - xlv1 * tmix;
                T cpm = cp * (static_cast<T>(1.0) + static_cast<T>(0.887) * qmix);
                T dssdt = qss * (cliq - bliq * dliq) / ((tmix - dliq) * (tmix - dliq));
                T dq = (qmix - qss) / (static_cast<T>(1.0) + rl * dssdt / cpm);
                tmix += rl / cp * dq;
                qmix -= dq;
                tlcl = tmix;
            } else {
                if (qmix < static_cast<T>(0.0)) qmix = static_cast<T>(0.0);
                T emix = qmix * pmix / (static_cast<T>(0.622) + qmix);
                const T astrt = static_cast<T>(1.0e-3);
                const T binc = static_cast<T>(0.075);
                T a1 = emix / aliq;
                T tp = (a1 - astrt) / binc;
                int indlu = static_cast<int>(tp) + 1;
                if (indlu < 1) indlu = 1;
                if (indlu > 199) indlu = 199;
                T value = static_cast<T>(indlu - 1) * binc + astrt;
                T aintrp = (a1 - value) / binc;
                T tlog = aintrp * tables->alu[indlu] + (static_cast<T>(1.0) - aintrp) * tables->alu[indlu - 1];
                T tdpt = (cliq - dliq * tlog) / (bliq - tlog);
                tlcl = tdpt - (static_cast<T>(0.212) + static_cast<T>(1.571e-3) * (tdpt - t00) -
                               static_cast<T>(4.36e-4) * (tmix - t00)) * (tmix - tdpt);
                if (tlcl > tmix) tlcl = tmix;
            }
            tvlcl = tlcl * (static_cast<T>(1.0) + static_cast<T>(0.608) * qmix);
            zlcl = zmix + (tlcl - tmix) / gdry;
            for (int nk = lc; nk < kl; ++nk) {
                klcl = nk;
                if (zlcl <= z0[nk]) break;
            }
            if (klcl < 1) klcl = 1;
            int k_lcl_adj = klcl - 1;
            T dlp = (zlcl - z0[k_lcl_adj]) / (z0[klcl] - z0[k_lcl_adj]);
            T tenv = tg[k_lcl_adj] + (tg[klcl] - tg[k_lcl_adj]) * dlp;
            T qenv = qg[k_lcl_adj] + (qg[klcl] - qg[k_lcl_adj]) * dlp;
            T tven = tenv * (static_cast<T>(1.0) + static_cast<T>(0.608) * qenv);
            theteu[k_lcl_adj] = tmix * libm::pow(static_cast<T>(1.0e5) / pmix, static_cast<T>(0.2854) * (static_cast<T>(1.0) - static_cast<T>(0.28) * qmix)) *
                               libm::exp((static_cast<T>(3374.6525) / tlcl - static_cast<T>(2.5403)) * qmix * (static_cast<T>(1.0) + static_cast<T>(0.81) * qmix));

            T abeg = static_cast<T>(0.0);
            for (int nk = k_lcl_adj; nk <= ltopm1; ++nk) {
                int nk1 = nk + 1;
                theteu[nk1] = theteu[nk];
                tpmix2dd(*tables, p0[nk1], theteu[nk1], tgu[nk1], qgu[nk1]);
                tvqu[nk1] = tgu[nk1] * (static_cast<T>(1.0) + static_cast<T>(0.608) * qgu[nk1] - qliq[nk1] - qice[nk1]);
                T dzz = (nk == k_lcl_adj) ? (z0[klcl] - zlcl) : dza[nk];
                T dilbe = ((nk == k_lcl_adj) ? ((tvlcl + tvqu[nk1]) / (tven + tvg[nk1]) - static_cast<T>(1.0))
                                             : ((tvqu[nk] + tvqu[nk1]) / (tvg[nk] + tvg[nk1]) - static_cast<T>(1.0))) * dzz;
                if (dilbe > static_cast<T>(0.0)) abeg += dilbe * g;
                envirtht(*tables, p0[nk1], tg[nk1], qg[nk1], thteeg[nk1], aliq, bliq, cliq, dliq);
                theteu[nk1] = theteu[nk1] * ddilfrc[nk1] + thteeg[nk1] * (static_cast<T>(1.0) - ddilfrc[nk1]);
            }

            if (noitr == 1) {
                break;
            }
            T dabe = (abe - abeg > static_cast<T>(0.1) * abe) ? (abe - abeg) : (static_cast<T>(0.1) * abe);
            fabe = abeg / abe;
            if (fabe > static_cast<T>(1.0) && ishall == 0) {
                ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                return;
            }
            if (ncount != 1) {
                if (abs(ainc - aincold) < static_cast<T>(0.0001)) {
                    noitr = 1;
                    ainc = aincold;
                    continue;
                }
                T dfda = (fabe - fabeold) / (ainc - aincold);
                if (dfda > static_cast<T>(0.0)) {
                    noitr = 1;
                    ainc = aincold;
                    continue;
                }
            }
            aincold = ainc;
            fabeold = fabe;
            if (ainc / aincmx > static_cast<T>(0.999) && fabe > static_cast<T>(1.05) - stab) {
                break;
            }
            if ((fabe <= static_cast<T>(1.05) - stab && fabe >= static_cast<T>(0.95) - stab) || ncount == 10) {
                break;
            } else {
                if (fabe == static_cast<T>(0.0)) {
                    ainc *= static_cast<T>(0.5);
                } else {
                    if (dabe < static_cast<T>(1.0e-4)) {
                        noitr = 1;
                        ainc = aincold;
                        continue;
                    } else {
                        ainc = ainc * stab * abe / dabe;
                    }
                }
                if (ainc > aincmx) ainc = aincmx;
                if (ainc < static_cast<T>(0.05)) {
                    ishall = 2;  // KF_eta_PARA: no convection (WRFCuP accounting)
                    return;
                }
                tder = tder2 * ainc;
                pptflx = pptfl2 * ainc;
                for (int nk = 0; nk <= ltop; ++nk) {
                    umf[nk] = umf2[nk] * ainc;
                    dmf[nk] = dmf2[nk] * ainc;
                    detlq[nk] = detlq2[nk] * ainc;
                    detic[nk] = detic2[nk] * ainc;
                    udr[nk] = udr2[nk] * ainc;
                    uer[nk] = uer2[nk] * ainc;
                    der[nk] = der2[nk] * ainc;
                    ddr[nk] = ddr2[nk] * ainc;
                }
            }
        } // iteration loop

        // Cloud fractions
        int k_start = (klcl - 1 < 0) ? 0 : (klcl - 1);
        int k_end = (ltop1 >= kl) ? (kl - 1) : ltop1;
        const int n_lanes = ltop1 - k_start + 1;  // WRF's trip count NK = KLCL-1..LTOP1 (libmvec pairs)
        if (ishall == 1) {
            for (int nk = k_start; nk <= k_end; ++nk) {
                T umf_new = umf[nk] / dxsq;
                T xcldfra = static_cast<T>(0.07) * vm::log(static_cast<T>(1.0) + (static_cast<T>(500.0) * umf_new), nk - k_start, n_lanes);
                if (xcldfra < static_cast<T>(0.01)) xcldfra = static_cast<T>(0.01);
                if (xcldfra > static_cast<T>(0.2)) xcldfra = static_cast<T>(0.2);
                cldfra_sh_kf(i, j, nk) = xcldfra;
            }
        } else {
            for (int nk = k_start; nk <= k_end; ++nk) {
                T umf_new = umf[nk] / dxsq;
                T xcldfra = static_cast<T>(0.14) * vm::log(static_cast<T>(1.0) + (static_cast<T>(500.0) * umf_new), nk - k_start, n_lanes);
                if (xcldfra < static_cast<T>(0.01)) xcldfra = static_cast<T>(0.01);
                if (xcldfra > static_cast<T>(0.6)) xcldfra = static_cast<T>(0.6);
                cldfra_dp_kf(i, j, nk) = xcldfra;
            }
        }

        // Hydrometeor tendencies (alias dead closure scratch arrays)
        auto qlpa = umf2;
        auto qipa = dmf2;
        auto qrpa = detlq2;
        auto qspa = detic2;
        auto qlfxin = thfxin;
        auto qlfxout = thfxout;
        auto qifxin = qfxin;
        auto qifxout = qfxout;
        auto qrfxin = udr2;
        auto qrfxout = uer2;
        auto qsfxin = der2;
        auto qsfxout = ddr2;

        T frc2 = (cpr > static_cast<T>(0.0)) ? (pptflx / (cpr * ainc)) : static_cast<T>(0.0);
        for (int nk = 0; nk <= ltop; ++nk) {
            qlpa[nk] = ql0[nk];
            qipa[nk] = qi0[nk];
            qrpa[nk] = qr0[nk];
            qspa[nk] = qs0[nk];
            rainfb[nk] = pptliq[nk] * ainc * fbfrc * frc2;
            snowfb[nk] = pptice[nk] * ainc * fbfrc * frc2;
        }

        for (int ntc = 1; ntc <= nstep; ++ntc) {
            for (int nk = 0; nk <= ltop; ++nk) {
                qlfxin[nk] = static_cast<T>(0.0);
                qlfxout[nk] = static_cast<T>(0.0);
                qifxin[nk] = static_cast<T>(0.0);
                qifxout[nk] = static_cast<T>(0.0);
                qrfxin[nk] = static_cast<T>(0.0);
                qrfxout[nk] = static_cast<T>(0.0);
                qsfxin[nk] = static_cast<T>(0.0);
                qsfxout[nk] = static_cast<T>(0.0);
            }
            for (int nk = 1; nk <= ltop; ++nk) {
                if (omg[nk] <= static_cast<T>(0.0)) {
                    qlfxin[nk] = -fxm[nk] * qlpa[nk - 1];
                    qifxin[nk] = -fxm[nk] * qipa[nk - 1];
                    qrfxin[nk] = -fxm[nk] * qrpa[nk - 1];
                    qsfxin[nk] = -fxm[nk] * qspa[nk - 1];
                    qlfxout[nk - 1] += qlfxin[nk];
                    qifxout[nk - 1] += qifxin[nk];
                    qrfxout[nk - 1] += qrfxin[nk];
                    qsfxout[nk - 1] += qsfxin[nk];
                } else {
                    qlfxout[nk] = fxm[nk] * qlpa[nk];
                    qifxout[nk] = fxm[nk] * qipa[nk];
                    qrfxout[nk] = fxm[nk] * qrpa[nk];
                    qsfxout[nk] = fxm[nk] * qspa[nk];
                    qlfxin[nk - 1] += qlfxout[nk];
                    qifxin[nk - 1] += qifxout[nk];
                    qrfxin[nk - 1] += qrfxout[nk];
                    qsfxin[nk - 1] += qsfxout[nk];
                }
            }
            for (int nk = 0; nk <= ltop; ++nk) {
                qlpa[nk] += (qlfxin[nk] + detlq[nk] - qlfxout[nk]) * dtime * emsd[nk];
                qipa[nk] += (qifxin[nk] + detic[nk] - qifxout[nk]) * dtime * emsd[nk];
                qrpa[nk] += (qrfxin[nk] - qrfxout[nk] + rainfb[nk]) * dtime * emsd[nk];
                qspa[nk] += (qsfxin[nk] - qsfxout[nk] + snowfb[nk]) * dtime * emsd[nk];
            }
        }
        for (int nk = 0; nk <= ltop; ++nk) {
            qlg[nk] = qlpa[nk];
            qig[nk] = qipa[nk];
            qrg[nk] = qrpa[nk];
            qsg[nk] = qspa[nk];
        }
        }

        // Convective timescale & NCA
        if (tadvec < timec) {
            nic = static_cast<int>(std::round(tadvec / dt));
        }
        nca(i, j) = static_cast<T>(nic) * dt;
        if (ishall == 1) {
            timec = static_cast<T>(2400.0);
            nca(i, j) = cudt * static_cast<T>(60.0);
        }

        // WRF: PRATEC = PPTFLX*(1.-FBFRC)/DXSQ, RAINCV = DT*PRATEC, unclipped (can be a tiny negative)
        pratec(i, j) = pptflx * (static_cast<T>(1.0) - fbfrc) / dxsq;
        raincv(i, j) = dt * pratec(i, j);
        cutop(i, j) = static_cast<T>(ltop + 1); // 1-based level
        cubot(i, j) = static_cast<T>(lcl + 1);  // 1-based level

        for (int k_idx = 0; k_idx < kx; ++k_idx) {
            T dqcdt_k, dqidt_k, dqrdt_k, dqsdt_k;
            // kPrologue: the zero hydrometeor columns as the literal zero (x - (+0) is x for every x)
            const T ql0_k = kPrologue ? static_cast<T>(0.0) : ql0[k_idx];
            const T qi0_k = kPrologue ? static_cast<T>(0.0) : qi0[k_idx];
            const T qr0_k = kPrologue ? static_cast<T>(0.0) : qr0[k_idx];
            const T qs0_k = kPrologue ? static_cast<T>(0.0) : qs0[k_idx];
            if (warm_rain) {
                T cpm = cp * (static_cast<T>(1.0) + static_cast<T>(0.887) * qg[k_idx]);
                tg[k_idx] -= (qig[k_idx] + qsg[k_idx]) * rlf / cpm;
                dqcdt_k = (qlg[k_idx] + qig[k_idx] - ql0_k - qi0_k) / timec;
                dqidt_k = static_cast<T>(0.0);
                dqrdt_k = (qrg[k_idx] + qsg[k_idx] - qr0_k - qs0_k) / timec;
                dqsdt_k = static_cast<T>(0.0);
            } else if (!flag_qs) {
                T cpm = cp * (static_cast<T>(1.0) + static_cast<T>(0.887) * qg[k_idx]);
                if (k_idx <= ml) {
                    tg[k_idx] -= (qig[k_idx] + qsg[k_idx]) * rlf / cpm;
                } else {
                    tg[k_idx] += (qlg[k_idx] + qrg[k_idx]) * rlf / cpm;
                }
                dqcdt_k = (qlg[k_idx] + qig[k_idx] - ql0_k - qi0_k) / timec;
                dqidt_k = static_cast<T>(0.0);
                dqrdt_k = (qrg[k_idx] + qsg[k_idx] - qr0_k - qs0_k) / timec;
                dqsdt_k = static_cast<T>(0.0);
            } else {
                dqcdt_k = (qlg[k_idx] - ql0_k) / timec;
                dqsdt_k = (qsg[k_idx] - qs0_k) / timec;
                dqrdt_k = (qrg[k_idx] - qr0_k) / timec;
                if (flag_qi) {
                    dqidt_k = (qig[k_idx] - qi0_k) / timec;
                } else {
                    dqsdt_k += (qig[k_idx] - qi0_k) / timec;
                }
            }
            T dtdt_k = (tg[k_idx] - t0[k_idx]) / timec;
            T dqdt_k = (qg[k_idx] - q0[k_idx]) / timec;

            rthcuten(i, j, k_idx) = dtdt_k / pi(i, j, k_idx);
            rqvcuten(i, j, k_idx) = dqdt_k;
            if (flag_qr) {
                rqrcuten(i, j, k_idx) = dqrdt_k;
                rqccuten(i, j, k_idx) = dqcdt_k;
            } else {
                rqrcuten(i, j, k_idx) = static_cast<T>(0.0);
                rqccuten(i, j, k_idx) = dqrdt_k + dqcdt_k;
            }
            if (flag_qi) rqicuten(i, j, k_idx) = dqidt_k;
            if (flag_qs) rqscuten(i, j, k_idx) = dqsdt_k;
        }
    }
};

template <typename T, int MaxLevels, int Opt = 0>
struct KFRunner {
    KFKernel<T> k;
    static constexpr std::size_t kWorkBytes = kColumnBytes<T, MaxLevels>;
    CPPWRF_HD void operator()(int i, int j) const { k.template compute<MaxLevels, Opt>(i, j); }
#if defined(CPPWRF_SPLIT_PATHS)
    void set_work(const ColumnWork& w) { k.work = w; }
#endif
};

// The GPU work buffer of run_kf over range (outside the time loop; CPU build: no-op)
template <typename T>
void kf_reserve(const Range2D& range, int nz);

template <typename T>
void run_kf(KFKernel<T> kernel, const Range2D& range);

} // namespace cppwrf::phys::cu_kf
