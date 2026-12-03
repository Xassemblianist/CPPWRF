// SPDX-License-Identifier: GPL-3.0-or-later
#include "kf.hpp"
#include "core/limits.hpp"

#include <cstdlib>

namespace cppwrf::phys::cu_kf {

#if defined(CPPWRF_SPLIT_PATHS) && defined(CPPWRF_USE_GPU)
namespace {
// The staged path (KFMode, kf.hpp): on unless CPPWRF_KF_STAGED=0 (the single kernel KFRunner, as before)
bool staged_on() {
    static const bool on = [] {
        const char* e = std::getenv("CPPWRF_KF_STAGED");
        return !e || std::atoi(e) != 0;
    }();
    return on;
}
// CPPWRF_KF_LIN=1: the column arrays contiguous per column (ColumnSlotsLin) instead of warp-interleaved
bool lin_on() {
    static const bool on = [] {
        const char* e = std::getenv("CPPWRF_KF_LIN");
        return e && std::atoi(e) != 0;
    }();
    return on;
}
// the calling thread's active list: [0] its length, then up to n entries (kf_reserve, outside the time loop)
struct StageList {
    int* p = nullptr;
    std::size_t n = 0;
};
thread_local StageList stage_list;

template <typename T, int MaxLevels, bool Lin>
void run_staged(KFKernel<T> kernel, const Range2D& r) {
    const tile::Whole whole;  // r is the worker's own columns already
    kernel.stage_count = stage_list.p;
    kernel.stage_list = stage_list.p + 1;
    kernel.stage_i0 = r.i0;
    kernel.stage_j0 = r.j0;
    parallel_for(Range3D{r.i0, r.i1, r.j0, r.j1, 0, kernel.nz}, KFPre<T>{kernel});
    column_for_work(r, KFScreenRunner<T, MaxLevels, Lin>{kernel});
    // the active columns in whole warps, in launches whose threads' work slots fit the buffer
    const int n = (r.i1 - r.i0) * (r.j1 - r.j0);
    const std::size_t bpc = detail::column_work_bpc(kColumnBytes<T, MaxLevels>);
    const ColumnBlock cb = column_block();
    std::size_t have = 0;
    char* buf = detail::column_work_buffer(0, &have);
    std::size_t cap = have / (bpc * std::size_t(cb.y)) / std::size_t(cb.x) * std::size_t(cb.x);
    if (cap < std::size_t(cb.x)) {
        buf = detail::column_work_buffer(std::size_t(cb.x) * std::size_t(cb.y) * bpc, &have);
        cap = std::size_t(cb.x);
    }
    KFHeavyRunner<T, MaxLevels, Lin> h{kernel};
    h.k.work = ColumnWork{buf, bpc};
    for (int t0 = 0; t0 < n; t0 += int(cap)) {
        const int t1 = n - t0 > int(cap) ? t0 + int(cap) : n;
        column_for(Range2D{t0, t1, 0, 1}, h);
    }
}

// the worker's own columns, when the staged path can take them
bool staged_range(const Range2D& range, Range2D& r) {
    if (!staged_on() || !stage_list.p) return false;
    r = range;
    tile::clip(r);
    if (r.i1 <= r.i0 || r.j1 <= r.j0) return false;
    const std::size_t ni = std::size_t(r.i1 - r.i0), nj = std::size_t(r.j1 - r.j0);
    return ni <= 0xffff && nj <= 0x7fff && ni * nj <= stage_list.n;
}
}  // namespace
#endif

template <typename T>
void run_kf(KFKernel<T> kernel, const Range2D& range) {
    check_limit("Kain-Fritsch", "nz", kernel.nz, kMaxLevels);
#if defined(CPPWRF_SPLIT_PATHS)  // the column arrays in the work buffer (kf.hpp)
#if defined(CPPWRF_USE_GPU)
    Range2D r{};
    if (staged_range(range, r)) {
        if (kernel.nz <= 48) {
            if (lin_on()) run_staged<T, 48, true>(kernel, r);
            else run_staged<T, 48, false>(kernel, r);
        } else {
            if (lin_on()) run_staged<T, kMaxLevels, true>(kernel, r);
            else run_staged<T, kMaxLevels, false>(kernel, r);
        }
        fatal_check();
        return;
    }
    if (lin_on()) {
        if (kernel.nz <= 48) {
            column_for_work(range, KFRunner<T, 48, true>{kernel});
        } else {
            column_for_work(range, KFRunner<T, kMaxLevels, true>{kernel});
        }
        fatal_check();
        return;
    }
#endif
    if (kernel.nz <= 48) {
        column_for_work(range, KFRunner<T, 48>{kernel});
    } else {
        column_for_work(range, KFRunner<T, kMaxLevels>{kernel});
    }
#else
    if (kernel.nz <= 48) {
        column_for(range, KFRunner<T, 48>{kernel});
    } else {
        column_for(range, KFRunner<T, kMaxLevels>{kernel});
    }
#endif
    fatal_check();
}

template <typename T>
void kf_reserve([[maybe_unused]] const Range2D& range, [[maybe_unused]] int nz) {
#if defined(CPPWRF_SPLIT_PATHS)
    column_work_reserve(range, nz <= 48 ? kColumnBytes<T, 48> : kColumnBytes<T, kMaxLevels>);
#if defined(CPPWRF_USE_GPU)
    Range2D r = range;
    tile::clip(r);
    const std::size_t n = r.i1 > r.i0 && r.j1 > r.j0 ? std::size_t(r.i1 - r.i0) * std::size_t(r.j1 - r.j0) : 0;
    if (staged_on() && n > stage_list.n) {
        if (stage_list.p) dev_free(stage_list.p);
        stage_list.p = static_cast<int*>(dev_alloc((n + 1) * sizeof(int)));
        stage_list.n = n;
    }
#endif
#endif
}

template void run_kf<double>(KFKernel<double>, const Range2D&);
template void run_kf<float>(KFKernel<float>, const Range2D&);
template void kf_reserve<double>(const Range2D&, int);
template void kf_reserve<float>(const Range2D&, int);

} // namespace cppwrf::phys::cu_kf
