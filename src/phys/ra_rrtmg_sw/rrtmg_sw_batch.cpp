// SPDX-License-Identifier: GPL-3.0-or-later AND LicenseRef-AER-RRTMG
#include "phys/ra_rrtmg_sw/rrtmg_sw_batch.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <type_traits>

#include "core/backend.hpp"
#include "phys/ra_rrtmg_common/parkind.hpp"
#include "phys/ra_rrtmg_lw/rrtmg_lw.hpp"

namespace cppwrf::phys {

namespace {

// chunk column ci on threadIdx.x (GPU) or as the outer collapsed loop (OpenMP)
#if defined(CPPWRF_USE_GPU)
#define SW_CI(a, c) (a)
#define SW_X(b, c) (c)
inline Range3D sw_range(int n, int nx) { return Range3D{0, n, 0, 1, 0, nx}; }
// the per-column kernels (one thread per column). CUDA: column_for, blocks of one warp (column_block(), 32 x 1)
// spread the few columns of a chunk over more SMs than parallel_for's 64-thread blocks. HIP keeps parallel_for's 64
// (a 32 x 1 block would leave half of each wave64 idle). Each thread's work is unchanged.
#if defined(CPPWRF_USE_HIP)
template <class K> void sw_per_column(int n, const K& k) { parallel_for(sw_range(n, 1), k); }
#else
template <class K> struct SwPerColumn {
  K k;
  CPPWRF_HD void operator()(int a, int) const { k(a, 0, 0); }
};
template <class K> void sw_per_column(int n, const K& k) { column_for(Range2D{0, n, 0, 1}, SwPerColumn<K>{k}); }
#endif
#else
#define SW_CI(a, c) (c)
#define SW_X(b, c) (b)
inline Range3D sw_range(int n, int nx) { return Range3D{0, 1, 0, nx, 0, n}; }
template <class K> void sw_per_column(int n, const K& k) { parallel_for(sw_range(n, 1), k); }
#endif

// S: the layout's sfc (CPPWRF_SW_SFCDIR) at compile time, so that the default kernels (S false) compute the views'
// offsets as before
template <bool S = false>
struct SwChunk {
  SwLayout lay;
  rb* d;
  int* ip;
  int n;
  int col0;
  CPPWRF_FORCEINLINE SwViews views(int ci) const { return lay.template views_t<S>(d, ip, ci, n); }
};

template <bool S = false>
struct KSwPrep {
  SwChunk<S> ch;
  RrtmgSwCallConfig c;
  SwBatchInput in;
  const RrtmgSwTables* t;
  const RrtmgLwConsts* k;
  CPPWRF_HD void operator()(int a, int, int cc) const {
    const int ci = SW_CI(a, cc);
    const int col = ch.col0 + ci, nc = in.ncol;
    SwColumnIn x{};
    x.coszen = in.coszen[col]; x.albedo = in.albedo[col]; x.xland = in.xland[col]; x.xice = in.xice[col];
    x.snow = in.snow[col]; x.xlat = in.xlat[col]; x.dz8w = col_view(in.dz8w, col, nc);
    x.p8w = col_view(in.p8w, col, nc); x.t8w = col_view(in.t8w, col, nc); x.p3d = col_view(in.p3d, col, nc);
    x.pi3d = col_view(in.pi3d, col, nc); x.t3d = col_view(in.t3d, col, nc); x.qv3d = col_view(in.qv, col, nc);
    x.cldfra3d = col_view(in.cldfra, col, nc); x.o33d = col_view(in.o3, col, nc);
    x.has_qc = in.qc != nullptr; x.has_qi = in.qi != nullptr; x.has_qs = in.qs != nullptr;
    x.qc3d = x.has_qc ? col_view(in.qc, col, nc) : SD{nullptr, 0};
    x.qi3d = x.has_qi ? col_view(in.qi, col, nc) : SD{nullptr, 0};
    x.qs3d = x.has_qs ? col_view(in.qs, col, nc) : SD{nullptr, 0};
    x.split3 = in.split3;
    x.qr3d = in.split3 ? col_view(in.qr, col, nc) : SD{nullptr, 0};
    x.re_cloud = in.re_cloud ? col_view(in.re_cloud, col, nc) : SD{nullptr, 0};
    x.re_ice = in.re_ice ? col_view(in.re_ice, col, nc) : SD{nullptr, 0};
    x.re_snow = in.re_snow ? col_view(in.re_snow, col, nc) : SD{nullptr, 0};
    x.ecaer = in.ecaer ? col_view(in.ecaer, col, nc) : SD{nullptr, 0};
    x.aerp = in.aerp ? col_view(in.aerp, col, nc) : SD{nullptr, 0};
    rrtmg_sw_prep(c, x, ch.views(ci), *t, *k, false);
  }
};

// McICA per (column, subcolumn) from the generator checkpoints (mcica_par)
template <bool S = false>
struct KSwMcica {
  SwChunk<S> ch;
  RrtmgSwCallConfig c;
  McicaJumps jumps;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_sw_mcica_stage(c, SW_X(b, cc), ch.views(SW_CI(a, cc)), jumps);
  }
};

// inatm_sw and setcoef_sw per (column, layer), taumol_sw's solar-source layers per column, taumol_sw per (column,
// layer): the column prep's serial layer loops (KSwPrep was latency-bound) in parallel, the same operations per value
template <bool S = false>
struct KSwSetcoef {
  SwChunk<S> ch;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const { rrtmg_sw_setcoef_stage(SW_X(b, cc), ch.views(SW_CI(a, cc)), *t); }
};

template <bool S = false>
struct KSwSolfr {
  SwChunk<S> ch;
  int nlayers;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int, int cc) const { rrtmg_sw_solfr_stage(nlayers, ch.views(SW_CI(a, cc)), *t); }
};

template <bool S = false>
struct KSwLayer {
  SwChunk<S> ch;
  int nlayers;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_sw_layer(nlayers, SW_X(b, cc), ch.views(SW_CI(a, cc)), *t);
  }
};

// F: the optional forms (kSwSfcDir, kSwReuse; rrtmg_sw_stages.hpp), 0 the default
template <int ML, int F = 0>
struct KSwGpoint {
  SwChunk<(F & kSwSfcDir) != 0> ch;
  RrtmgSwCallConfig c;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_sw_gpoint<ML, F>(c, SW_X(b, cc), ch.views(SW_CI(a, cc)), *t);
  }
};

// The g-point kernel's form when CPPWRF_SW_GATHER / CPPWRF_SW_GPOINT_PAD are unset. The CUDA FP32 identity build: the
// layer-chunk gathers with 16 KB of launch padding (the same bits as KSwGpoint, tests/unit/test_sw_gather.cpp; faster
// on the Colab G4, sm_120: C4 -4.6 %). Every other build (CPU, CUDA FP64, the fast CUDA FP32 build, HIP): KSwGpoint
// without padding (CUDA FP64 on the G4: the gathers +2.9 % on C4).
#if defined(CPPWRF_USE_CUDA) && defined(CPPWRF_FP32_IDENTITY) && !defined(CPPWRF_DOUBLE)
constexpr bool kSwGatherDefault = true;
constexpr int kSwGpointPadDefault = 16;
#else
constexpr bool kSwGatherDefault = false;
constexpr int kSwGpointPadDefault = 0;
#endif

// CPPWRF_SW_GATHER=1: the g-point kernel with layer-chunk gathers (rrtmg_sw_gpoint_gather; the same bits,
// tests/unit/test_sw_gather.cpp), same launch
template <int ML, int F = 0>
struct KSwGpointGather {
  SwChunk<(F & kSwSfcDir) != 0> ch;
  RrtmgSwCallConfig c;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_sw_gpoint_gather<ML, F>(c, SW_X(b, cc), ch.views(SW_CI(a, cc)), *t);
  }
};

template <bool SFC = false>
struct KSwLevel {
  SwChunk<SFC> ch;
  const RrtmgSwTables* t;
  CPPWRF_HD void operator()(int a, int b, int cc) const {
    rrtmg_sw_level<SFC>(SW_X(b, cc), ch.views(SW_CI(a, cc)), *t);
  }
};

// the optional forms' g-point kernels: the launch pad of 16 KB or none (other CPPWRF_SW_GPOINT_PAD values: none), so
// that each form adds two kernels, not parallel_for_pad's five
template <class K> void sw_launch_pad16(const Range3D& r, const K& k, int pad_kb) {
#if defined(CPPWRF_USE_GPU) && !defined(CPPWRF_HIP_KSLOT)
  if (pad_kb == 16) {
    detail::parallel_for_pad_launch<K, 16>(r, k);
    return;
  }
#endif
  (void)pad_kb;
  parallel_for(r, k);
}

// CPPWRF_SW_SFCDIR=1 / CPPWRF_SW_REUSE=1: the g-point and level stages' optional forms (rrtmg_sw_speed_flags: up to
// 48 layers; kSwReuse without aerosols, in the builds with CPPWRF_LOCAL_ROUNDING); unset or 0: the default forms
bool sw_env_on(const char* name) {
  const char* e = std::getenv(name);
  return e && e[0] == '1';
}
int sw_speed_flags_env(int nlayers, bool aer, int forced) {
  static const bool sfc = sw_env_on("CPPWRF_SW_SFCDIR"), reuse = sw_env_on("CPPWRF_SW_REUSE");
  if (forced >= 0) return rrtmg_sw_speed_flags((forced & kSwSfcDir) != 0, (forced & kSwReuse) != 0, aer, nlayers);
  return rrtmg_sw_speed_flags(sfc, reuse, aer, nlayers);
}
// CPPWRF_SW_GPOINT_PAD: fewer resident blocks per SM (the threads' stack arrays nearer to fitting L2); unset: the
// build's default (kSwGpointPadDefault), set (also to 0): that value
int sw_pad_env() {
  static const int pad_kb = [] {
    const char* e = std::getenv("CPPWRF_SW_GPOINT_PAD");
    return e && *e ? launch_pad_kb("CPPWRF_SW_GPOINT_PAD") : kSwGpointPadDefault;
  }();
  return pad_kb;
}
// CPPWRF_SW_GATHER=1: KSwGpointGather, =0: KSwGpoint; unset: the build's default (kSwGatherDefault)
bool sw_gather_env() {
  static const bool gather = [] {
    const char* e = std::getenv("CPPWRF_SW_GATHER");
    return e && *e ? e[0] == '1' : kSwGatherDefault;
  }();
  return gather;
}

template <bool S = false>
struct KSwFinish {
  SwChunk<S> ch;
  RrtmgSwCallConfig c;
  SwBatchInput in;
  SwBatchOutput out;
  CPPWRF_HD void operator()(int a, int, int cc) const {
    const int ci = SW_CI(a, cc);
    const int col = ch.col0 + ci, nc = in.ncol;
    const SwColumnOut o =
        rrtmg_sw_finish(c, ch.views(ci), col_view(in.pi3d, col, nc), SD{out.rthraten + col, nc},
                        out.rthratenc ? SD{out.rthratenc + col, nc} : SD{nullptr, 0});
    out.gsw[col] = o.gsw;
    if (out.cf) out.cf[col] = o.swcf;
    if (out.diag) {
      const rb d[8] = {o.swupt, o.swuptc, o.swdnt, o.swdntc, o.swupb, o.swupbc, o.swdnb, o.swdnbc};
      for (int q = 0; q < 8; ++q) out.diag[std::size_t(q) * nc + col] = d[q];
    }
    if (out.sfc) {
      const rb d[7] = {o.swvisdir, o.swvisdif, o.swnirdir, o.swnirdif, o.swddir, o.swddif, o.swddirc};
      for (int q = 0; q < 7; ++q) out.sfc[std::size_t(q) * nc + col] = d[q];
    }
  }
};

}  // namespace

RrtmgSwBatch::RrtmgSwBatch(const RrtmgSwTables& tables, int nlayers, int ncol, bool aer, SwBatchForms forms)
    : flags_(sw_speed_flags_env(nlayers, aer, forms.speed)),
      gather_(forms.gather < 0 ? sw_gather_env() : forms.gather != 0),
      pad_kb_(forms.pad_kb < 0 ? sw_pad_env() : forms.pad_kb),
      lay_(nlayers, aer, (flags_ & kSwSfcDir) != 0),
      chunk_(rrtmg_chunk_columns(ncol, lay_.nd * sizeof(rb) + lay_.ni * sizeof(int))) {
  if (nlayers > RRTMG_SW_COL_MAX) throw std::runtime_error("RRTMG SW: too many layers");
  d_tables_ = static_cast<RrtmgSwTables*>(rrtmg_shared_dev_copy(&tables, sizeof(RrtmgSwTables)));
  d_consts_ = static_cast<RrtmgLwConsts*>(rrtmg_shared_dev_copy(&rrtmg_lw_consts(), sizeof(RrtmgLwConsts)));
  work_ = std::make_unique<RrtmgScratch>(lay_.nd * std::size_t(chunk_), lay_.ni * std::size_t(chunk_));
}

RrtmgSwBatch::~RrtmgSwBatch() {
  rrtmg_shared_dev_release(d_tables_);
  rrtmg_shared_dev_release(d_consts_);
}

void RrtmgSwBatch::run(const RrtmgSwCallConfig& c, const SwBatchInput& in, const SwBatchOutput& out) {
  if (c.nlayers != lay_.nl) throw std::runtime_error("RrtmgSwBatch: nlayers differs from the constructor's");
  rb* const d = work_->d();
  int* const ip = work_->i();
  const tile::Whole whole;  // (chunk column, x) index space
  const int col_end = in.col_end < 0 ? in.ncol : in.col_end;
  McicaJumps jumps{};
  if (c.mcica_par) jumps = mcica_jumps(mcica_draws(c.icld, c.nlayers));
  const int pad_kb = pad_kb_;
  const bool gather = gather_;
  // one chunk of columns; S: the layout's sfc (flags_ & kSwSfcDir)
  auto run_chunk = [&](auto s_c, int n, int col0) {
    constexpr bool S = decltype(s_c)::value;
    const SwChunk<S> ch{lay_, d, ip, n, col0};
    sw_per_column(n, KSwPrep<S>{ch, c, in, d_tables_, d_consts_});
    if (c.mcica_par) parallel_for(sw_range(n, 112), KSwMcica<S>{ch, c, jumps});
    parallel_for(sw_range(n, c.nlayers), KSwSetcoef<S>{ch, d_tables_});
    sw_per_column(n, KSwSolfr<S>{ch, c.nlayers, d_tables_});
    parallel_for(sw_range(n, c.nlayers), KSwLayer<S>{ch, c.nlayers, d_tables_});
    // flags_ (CPPWRF_SW_SFCDIR / CPPWRF_SW_REUSE, only for nlayers <= 48): the optional forms, else the default ones
    auto opt = [&](auto f) {
      constexpr int FF = decltype(f)::value;
      static_assert(kSwSpeedMaxLayers == 48, "the optional forms run the <48> stages");
      if (gather)
        sw_launch_pad16(sw_range(n, 112), KSwGpointGather<48, FF>{ch, c, d_tables_}, pad_kb);
      else
        sw_launch_pad16(sw_range(n, 112), KSwGpoint<48, FF>{ch, c, d_tables_}, pad_kb);
    };
    // kSwReuse only with CPPWRF_LOCAL_ROUNDING (rrtmg_sw_speed_flags): its kernels not built otherwise
#if defined(CPPWRF_LOCAL_ROUNDING)
    constexpr int RU = kSwReuse;
#else
    constexpr int RU = 0;
#endif
    if constexpr (S) {
      if constexpr (RU != 0) {
        if (flags_ & kSwReuse)
          opt(std::integral_constant<int, kSwSfcDir | RU>{});
        else
          opt(std::integral_constant<int, kSwSfcDir>{});
      } else {
        opt(std::integral_constant<int, kSwSfcDir>{});
      }
    } else if (RU != 0 && flags_ == kSwReuse) {
      opt(std::integral_constant<int, RU>{});
    } else if (gather) {
      if (c.nlayers <= 48)
        parallel_for_pad(sw_range(n, 112), KSwGpointGather<48>{ch, c, d_tables_}, pad_kb);
      else
        parallel_for(sw_range(n, 112), KSwGpointGather<RRTMG_SW_COL_MAX>{ch, c, d_tables_});
    } else if (c.nlayers <= 48) {
      parallel_for_pad(sw_range(n, 112), KSwGpoint<48>{ch, c, d_tables_}, pad_kb);
    } else {
      parallel_for(sw_range(n, 112), KSwGpoint<RRTMG_SW_COL_MAX>{ch, c, d_tables_});
    }
    parallel_for(sw_range(n, c.nlayers + 1), KSwLevel<S>{ch, d_tables_});
    sw_per_column(n, KSwFinish<S>{ch, c, in, out});
  };
  for (int col0 = in.col_begin; col0 < col_end; col0 += chunk_) {
    const int n = CPPWRF_STD_MIN(chunk_, col_end - col0);
    if (flags_ & kSwSfcDir)
      run_chunk(std::true_type{}, n, col0);
    else
      run_chunk(std::false_type{}, n, col0);
  }
}

}  // namespace cppwrf::phys
